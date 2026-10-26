#include <stdint.h>
#include <string.h>

#include "flight_core/frame.h"
#include "unity.h"

#define MAX_SEEN 64
#define STREAM_CAPACITY 4096
#define MAX_SENT 16

void setUp(void) {}

void tearDown(void) {}

/* A result as the test keeps it: the payload by its length and CRC, since it lives only until the
   parser's next call. */
typedef struct {
    FrameResultKind kind;
    FrameFault fault;
    uint32_t bytes;
    uint32_t type;
    uint32_t sequence;
    uint32_t timestamp_us;
    uint32_t length;
    uint32_t payload_crc;
} Seen;

typedef struct {
    uint8_t bytes[STREAM_CAPACITY];
    size_t length;
    /* Where each frame appended with add_frame starts, and its size. */
    size_t at[MAX_SENT];
    size_t size[MAX_SENT];
    size_t frames;
} Stream;

static Seen seen[MAX_SEEN];
static size_t seen_count;
static FrameParser parser;

static void append(Stream *stream, const uint8_t *bytes, size_t length) {
    TEST_ASSERT_LESS_OR_EQUAL_size_t(STREAM_CAPACITY, stream->length + length);
    memcpy(stream->bytes + stream->length, bytes, length);
    stream->length += length;
}

static void append_text(Stream *stream, const char *text) {
    append(stream, (const uint8_t *)text, strlen(text));
}

static void note_frame(Stream *stream, size_t at, size_t size) {
    TEST_ASSERT_LESS_THAN_size_t(MAX_SENT, stream->frames);
    stream->at[stream->frames] = at;
    stream->size[stream->frames] = size;
    stream->frames++;
}

/* By hand from the layout table, so it can carry what frame_encode refuses. */
static void add_raw(Stream *stream, uint8_t version, uint8_t type, uint32_t sequence, const uint8_t *payload, uint16_t length) {
    size_t at = stream->length;
    uint8_t header[FRAME_HEADER_SIZE] = {0xF5, 0xC1, version, type, (uint8_t)length, (uint8_t)(length >> 8),
                                         (uint8_t)sequence, (uint8_t)(sequence >> 8), (uint8_t)(sequence >> 16), (uint8_t)(sequence >> 24),
                                         0, 0, 0, 0};
    append(stream, header, sizeof header);
    append(stream, payload, length);
    uint32_t crc = frame_crc32(0, stream->bytes + at + 2, FRAME_HEADER_SIZE - 2u + length);
    uint8_t tail[FRAME_CRC_SIZE] = {(uint8_t)crc, (uint8_t)(crc >> 8), (uint8_t)(crc >> 16), (uint8_t)(crc >> 24)};
    append(stream, tail, sizeof tail);
    note_frame(stream, at, stream->length - at);
}

static void add_frame(Stream *stream, uint32_t type, uint32_t sequence, uint32_t timestamp_us, const uint8_t *payload, size_t length) {
    size_t at = stream->length;
    size_t written = frame_encode(stream->bytes + at, STREAM_CAPACITY - at, type, sequence, timestamp_us, payload, length);
    TEST_ASSERT_EQUAL_size_t(FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE, written);
    stream->length += written;
    note_frame(stream, at, written);
}

static void fill(uint8_t *bytes, size_t length, uint32_t seed) {
    for (size_t i = 0; i < length; i++) bytes[i] = (uint8_t)(seed * 37u + i * 11u);
}

/* One tick as the sim writes it: SENSOR_FRAME 90, FLIGHT_OUTPUT 206 and SIM_TRUTH 94 bytes. */
static void add_tick(Stream *stream, uint32_t tick) {
    const uint32_t types[3] = {MESSAGE_TYPE_SENSOR_FRAME, MESSAGE_TYPE_FLIGHT_OUTPUT, MESSAGE_TYPE_SIM_TRUTH};
    const size_t sizes[3] = {sizeof(TickInput), sizeof(TickOutput), sizeof(SimTruth)};
    uint8_t payload[FRAME_MAX_PAYLOAD];
    for (uint32_t i = 0; i < 3; i++) {
        fill(payload, sizes[i], tick * 3 + i);
        add_frame(stream, types[i], tick * 3 + i, tick * 2000, payload, sizes[i]);
    }
}

static uint32_t u32_at(const uint8_t *bytes) {
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 | (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

/* What the parser should give for the frame at `bytes`. */
static Seen as_frame(const uint8_t *bytes) {
    uint32_t length = (uint32_t)bytes[4] | (uint32_t)bytes[5] << 8;
    return (Seen){.kind = FRAME_RESULT_FRAME,
                  .type = bytes[3],
                  .sequence = u32_at(bytes + 6),
                  .timestamp_us = u32_at(bytes + 10),
                  .length = length,
                  .payload_crc = frame_crc32(0, bytes + FRAME_HEADER_SIZE, length)};
}

static Seen sent_frame(const Stream *stream, size_t i) {
    return as_frame(stream->bytes + stream->at[i]);
}

static Seen fault(FrameFault kind, uint32_t bytes) {
    return (Seen){.kind = FRAME_RESULT_FAULT, .fault = kind, .bytes = bytes};
}

static Seen truncated(uint32_t bytes) {
    return (Seen){.kind = FRAME_RESULT_TRUNCATED, .bytes = bytes};
}

static void drain(void) {
    FrameResult result;
    while (frame_parser_next(&parser, &result)) {
        TEST_ASSERT_LESS_THAN_size_t(MAX_SEEN, seen_count);
        Seen s = {.kind = result.kind};
        if (result.kind == FRAME_RESULT_FRAME) {
            s = (Seen){.kind = FRAME_RESULT_FRAME,
                       .type = result.frame.type,
                       .sequence = result.frame.sequence,
                       .timestamp_us = result.frame.timestamp_us,
                       .length = result.frame.length,
                       .payload_crc = frame_crc32(0, result.frame.payload, result.frame.length)};
        } else if (result.kind == FRAME_RESULT_FAULT) {
            s = fault(result.fault, result.bytes);
        } else {
            s = truncated(result.bytes);
        }
        seen[seen_count++] = s;
    }
}

/* Each byte pushed and drained, as an interrupt handler would, then the end; the parser carries over
   from the stream before. */
static void run(const uint8_t *bytes, size_t length) {
    seen_count = 0;
    for (size_t i = 0; i < length; i++) {
        TEST_ASSERT_TRUE(frame_parser_push(&parser, bytes[i]));
        drain();
    }
    frame_parser_finish(&parser);
    drain();
}

static void parse(const uint8_t *bytes, size_t length) {
    frame_parser_init(&parser);
    run(bytes, length);
}

static void assert_seen_is(const Seen *expected, size_t count) {
    TEST_ASSERT_EQUAL_size_t(count, seen_count);
    for (size_t i = 0; i < count; i++) {
        TEST_ASSERT_EQUAL_MESSAGE(expected[i].kind, seen[i].kind, "kind");
        TEST_ASSERT_EQUAL_MESSAGE(expected[i].fault, seen[i].fault, "fault");
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected[i].bytes, seen[i].bytes, "bytes");
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected[i].type, seen[i].type, "type");
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected[i].sequence, seen[i].sequence, "sequence");
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected[i].timestamp_us, seen[i].timestamp_us, "timestamp");
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected[i].length, seen[i].length, "length");
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(expected[i].payload_crc, seen[i].payload_crc, "payload");
    }
}

/* Only the frames among the results. */
static void assert_frames_are(const Seen *expected, size_t count) {
    Seen frames[MAX_SEEN];
    size_t n = 0;
    for (size_t i = 0; i < seen_count; i++) {
        if (seen[i].kind == FRAME_RESULT_FRAME) frames[n++] = seen[i];
    }
    memcpy(seen, frames, n * sizeof frames[0]);
    seen_count = n;
    assert_seen_is(expected, count);
}

static void assert_counters(uint32_t frames, uint32_t skipped, uint32_t bad_version, uint32_t bad_length, uint32_t bad_crc,
                            uint32_t truncated_bytes) {
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(frames, parser.counters.frames, "frames");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(skipped, parser.counters.skipped_bytes, "skipped bytes");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(bad_version, parser.counters.bad_version, "bad version");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(bad_length, parser.counters.bad_length, "bad length");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(bad_crc, parser.counters.bad_crc, "bad CRC");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(truncated_bytes, parser.counters.truncated_bytes, "truncated bytes");
}

static void test_the_crc_is_zlibs_and_runs_incrementally(void) {
    const uint8_t check[] = "123456789";
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, frame_crc32(0, check, 9));
    TEST_ASSERT_EQUAL_HEX32(0u, frame_crc32(0, check, 0));
    for (size_t cut = 0; cut <= 9; cut++) {
        TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, frame_crc32(frame_crc32(0, check, cut), check + cut, 9 - cut));
    }
}

static void test_a_frame_encodes_to_the_bytes_the_layout_table_gives_and_parses_back(void) {
    /* A MARKER: tick 7, a kick of (1, -2, 0.5) rad/s, sequence 0x01020304 at 0x0a0b0c0d us. */
    const uint8_t golden[] = {
        0xf5, 0xc1, 0x01, 0x0b, 0x14, 0x00, 0x04, 0x03, 0x02, 0x01, 0x0d, 0x0c, 0x0b, 0x0a, 0x07, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0x00, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x00, 0x3f, 0xd6, 0xcf, 0x3e, 0x74,
    };
    const Marker marker = {.tick = 7, .kind = MARKER_KIND_KICK, .delta_body_rate_rad_s = {1.0f, -2.0f, 0.5f}};
    uint8_t out[sizeof golden];
    TEST_ASSERT_EQUAL_size_t(sizeof golden, frame_encode(out, sizeof out, MESSAGE_TYPE_MARKER, 0x01020304u, 0x0a0b0c0du,
                                                         (const uint8_t *)&marker, sizeof marker));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden, out, sizeof golden);

    parse(golden, sizeof golden);
    const Seen expected[] = {as_frame(golden)};
    assert_seen_is(expected, 1);
    TEST_ASSERT_EQUAL_UINT32(MESSAGE_TYPE_MARKER, seen[0].type);
    TEST_ASSERT_EQUAL_HEX32(0x01020304u, seen[0].sequence);
    TEST_ASSERT_EQUAL_HEX32(0x0a0b0c0du, seen[0].timestamp_us);
    TEST_ASSERT_EQUAL_UINT32(sizeof marker, seen[0].length);
    assert_counters(1, 0, 0, 0, 0, 0);
}

static void test_a_frame_takes_a_sequence_and_a_timestamp_of_up_to_2_32_minus_1(void) {
    Stream stream = {0};
    uint8_t payload[sizeof(Marker)] = {0};
    add_frame(&stream, MESSAGE_TYPE_MARKER, UINT32_MAX, UINT32_MAX, payload, sizeof payload);
    parse(stream.bytes, stream.length);
    TEST_ASSERT_EQUAL_size_t(1, seen_count);
    TEST_ASSERT_EQUAL_HEX32(UINT32_MAX, seen[0].sequence);
    TEST_ASSERT_EQUAL_HEX32(UINT32_MAX, seen[0].timestamp_us);
}

static void test_the_parser_delivers_every_frame_and_skips_and_counts_the_garbage_around_them(void) {
    static Stream stream;
    memset(&stream, 0, sizeof stream);
    const uint8_t lone_syncs[] = {0xF5, 0x00, 0xF5};
    append_text(&stream, "boot banner\r\n");
    add_tick(&stream, 0);
    append_text(&stream, "x");
    add_tick(&stream, 1);
    append(&stream, lone_syncs, sizeof lone_syncs);
    add_tick(&stream, 2);
    append_text(&stream, "trailing");
    parse(stream.bytes, stream.length);

    Seen expected[13];
    size_t n = 0;
    expected[n++] = fault(FRAME_FAULT_NO_SYNC, 13);
    for (size_t i = 0; i < 3; i++) expected[n++] = sent_frame(&stream, i);
    expected[n++] = fault(FRAME_FAULT_NO_SYNC, 1);
    for (size_t i = 3; i < 6; i++) expected[n++] = sent_frame(&stream, i);
    expected[n++] = fault(FRAME_FAULT_NO_SYNC, 3);
    for (size_t i = 6; i < 9; i++) expected[n++] = sent_frame(&stream, i);
    expected[n++] = fault(FRAME_FAULT_NO_SYNC, 8);
    assert_seen_is(expected, n);
    assert_counters(9, 13 + 12, 0, 0, 0, 0);
}

static void test_a_flipped_bit_anywhere_in_a_frame_loses_that_frame_only_the_last_in_the_stream_included(void) {
    static Stream sent;
    static uint8_t copy[STREAM_CAPACITY];
    memset(&sent, 0, sizeof sent);
    add_tick(&sent, 0);
    add_tick(&sent, 1);
    for (size_t victim = 3; victim < 6; victim++) {
        Seen expected[5];
        size_t n = 0;
        for (size_t i = 0; i < 6; i++) {
            if (i != victim) expected[n++] = sent_frame(&sent, i);
        }
        for (size_t bit = 0; bit < 8 * sent.size[victim]; bit++) {
            memcpy(copy, sent.bytes, sent.length);
            copy[sent.at[victim] + bit / 8] ^= (uint8_t)(1u << (bit % 8));
            parse(copy, sent.length);
            assert_frames_are(expected, n);
        }
    }
}

static void test_a_corrupt_frame_whose_payload_holds_the_sync_pair_loses_no_later_frame(void) {
    static Stream stream;
    memset(&stream, 0, sizeof stream);
    /* A false header in the payload claiming 256 bytes swallows the frames after it until its CRC
       fails. */
    const uint8_t chunk[] = {0, 0, 0, 0, 8, 0, 0, 0, 0x41, 0xF5, 0xC1, 0x01, 0x08, 0x00, 0x01, 0x42};
    add_frame(&stream, MESSAGE_TYPE_SCHEMA, 0, 0, chunk, sizeof chunk);
    stream.bytes[stream.length - 1] ^= 0x80;
    add_tick(&stream, 1);
    add_tick(&stream, 2);
    parse(stream.bytes, stream.length);
    Seen expected[6];
    for (size_t i = 0; i < 6; i++) expected[i] = sent_frame(&stream, i + 1);
    TEST_ASSERT_EQUAL_UINT32(2, parser.counters.bad_crc);
    assert_frames_are(expected, 6);
}

static void test_the_byte_that_ends_a_bad_crc_candidate_yields_the_bad_crc_then_every_frame_the_rescan_finds(void) {
    static Stream inner;
    static Stream outer;
    memset(&inner, 0, sizeof inner);
    memset(&outer, 0, sizeof outer);
    add_tick(&inner, 4);
    /* A schema chunk carrying the tick's SENSOR_FRAME and FLIGHT_OUTPUT whole. */
    uint8_t chunk[sizeof(SchemaChunk) + 90 + 206] = {0};
    size_t carried = inner.size[0] + inner.size[1];
    memcpy(chunk + sizeof(SchemaChunk), inner.bytes, carried);
    add_frame(&outer, MESSAGE_TYPE_SCHEMA, 0, 0, chunk, sizeof(SchemaChunk) + carried);
    outer.bytes[outer.length - 1] ^= 1;

    frame_parser_init(&parser);
    seen_count = 0;
    for (size_t i = 0; i + 1 < outer.length; i++) {
        TEST_ASSERT_TRUE(frame_parser_push(&parser, outer.bytes[i]));
        drain();
    }
    TEST_ASSERT_EQUAL_size_t(0, seen_count);
    TEST_ASSERT_TRUE(frame_parser_push(&parser, outer.bytes[outer.length - 1]));
    drain();
    const Seen expected[] = {fault(FRAME_FAULT_BAD_CRC, 1), fault(FRAME_FAULT_NO_SYNC, FRAME_HEADER_SIZE + sizeof(SchemaChunk) - 1),
                             sent_frame(&inner, 0), sent_frame(&inner, 1)};
    assert_seen_is(expected, 4);
}

static void test_a_length_over_the_maximum_resyncs_at_once_and_a_wrong_version_is_counted(void) {
    const uint8_t oversize[] = {0xF5, 0xC1, 1, 8, (FRAME_MAX_PAYLOAD + 1) & 0xFF, (FRAME_MAX_PAYLOAD + 1) >> 8};
    frame_parser_init(&parser);
    for (size_t i = 0; i < sizeof oversize; i++) TEST_ASSERT_TRUE(frame_parser_push(&parser, oversize[i]));
    seen_count = 0;
    FrameResult result;
    TEST_ASSERT_TRUE(frame_parser_next(&parser, &result));
    TEST_ASSERT_EQUAL(FRAME_RESULT_FAULT, result.kind);
    TEST_ASSERT_EQUAL(FRAME_FAULT_BAD_LENGTH, result.fault);
    TEST_ASSERT_EQUAL_UINT32(1, result.bytes);
    TEST_ASSERT_EQUAL_UINT32(1, parser.counters.bad_length);

    const uint8_t versions[] = {0, 2};
    for (size_t v = 0; v < 2; v++) {
        static Stream stream;
        memset(&stream, 0, sizeof stream);
        uint8_t zeros[sizeof(TickInput)] = {0};
        add_raw(&stream, versions[v], MESSAGE_TYPE_SENSOR_FRAME, 0, zeros, sizeof zeros);
        add_tick(&stream, 1);
        parse(stream.bytes, stream.length);
        TEST_ASSERT_EQUAL(FRAME_RESULT_FAULT, seen[0].kind);
        TEST_ASSERT_EQUAL(FRAME_FAULT_BAD_VERSION, seen[0].fault);
        TEST_ASSERT_EQUAL_UINT32(1, seen[0].bytes);
        TEST_ASSERT_EQUAL_UINT32(1, parser.counters.bad_version);
        TEST_ASSERT_EQUAL_UINT32(0, parser.counters.bad_length);
        TEST_ASSERT_EQUAL_UINT32(0, parser.counters.bad_crc);
        const Seen expected[] = {sent_frame(&stream, 1), sent_frame(&stream, 2), sent_frame(&stream, 3)};
        assert_frames_are(expected, 3);
    }
}

static void test_the_parser_passes_up_a_frame_of_any_type_and_any_length_within_the_maximum(void) {
    static Stream stream;
    static uint8_t sevens[FRAME_MAX_PAYLOAD];
    memset(&stream, 0, sizeof stream);
    memset(sevens, 7, sizeof sevens);
    const uint8_t three[] = {1, 2, 3};
    uint8_t longer_output[sizeof(TickOutput) + 4] = {0};
    add_raw(&stream, 1, 0, 0, three, 0);
    add_raw(&stream, 1, 0xEE, 0, sevens, FRAME_MAX_PAYLOAD);
    add_raw(&stream, 1, MESSAGE_TYPE_HEARTBEAT, 0, three, sizeof three);
    add_raw(&stream, 1, MESSAGE_TYPE_FLIGHT_OUTPUT, 0, longer_output, sizeof longer_output);
    parse(stream.bytes, stream.length);
    Seen expected[4];
    for (size_t i = 0; i < 4; i++) expected[i] = sent_frame(&stream, i);
    assert_seen_is(expected, 4);
}

static void test_a_finished_stream_refuses_a_byte_until_drained_then_the_parser_takes_another(void) {
    static Stream first;
    static Stream second;
    memset(&first, 0, sizeof first);
    memset(&second, 0, sizeof second);
    add_tick(&first, 0);
    add_tick(&second, 1);
    frame_parser_init(&parser);
    for (size_t i = 0; i < first.length; i++) TEST_ASSERT_TRUE(frame_parser_push(&parser, first.bytes[i]));
    frame_parser_finish(&parser);
    TEST_ASSERT_FALSE(frame_parser_push(&parser, 1));
    seen_count = 0;
    drain();
    TEST_ASSERT_EQUAL_size_t(3, seen_count);
    run(second.bytes, second.length);
    const Seen expected[] = {sent_frame(&second, 0), sent_frame(&second, 1), sent_frame(&second, 2)};
    assert_seen_is(expected, 3);
}

static void test_a_full_parser_refuses_a_byte_until_drained(void) {
    static Stream stream;
    static uint8_t chunk[FRAME_MAX_PAYLOAD];
    memset(&stream, 0, sizeof stream);
    fill(chunk, sizeof chunk, 5);
    add_frame(&stream, MESSAGE_TYPE_SCHEMA, 0, 0, chunk, sizeof chunk);
    TEST_ASSERT_EQUAL_size_t(FRAME_PARSER_CAPACITY, stream.length);
    frame_parser_init(&parser);
    for (size_t i = 0; i < stream.length; i++) TEST_ASSERT_TRUE(frame_parser_push(&parser, stream.bytes[i]));
    TEST_ASSERT_FALSE(frame_parser_push(&parser, 0xF5));
    FrameResult result;
    TEST_ASSERT_TRUE(frame_parser_next(&parser, &result));
    TEST_ASSERT_EQUAL(FRAME_RESULT_FRAME, result.kind);
    /* The next call releases the frame it returned, a push included. */
    TEST_ASSERT_TRUE(frame_parser_push(&parser, 0xF5));
    frame_parser_init(&parser);
    run(stream.bytes, stream.length);
    const Seen expected[] = {sent_frame(&stream, 0)};
    assert_seen_is(expected, 1);
}

static void test_a_candidate_claiming_the_most_bytes_holds_the_buffer_full_and_loses_no_frame_after_it(void) {
    static Stream stream;
    memset(&stream, 0, sizeof stream);
    add_tick(&stream, 0);
    /* Its SENSOR_FRAME claims 1024 bytes, so the parser fills its buffer before the CRC fails, and the
       frames found in it are followed by one that runs past its end. */
    stream.bytes[4] = FRAME_MAX_PAYLOAD & 0xFF;
    stream.bytes[5] = FRAME_MAX_PAYLOAD >> 8;
    for (uint32_t tick = 1; tick <= 3; tick++) add_tick(&stream, tick);
    TEST_ASSERT_GREATER_THAN_size_t(FRAME_PARSER_CAPACITY + 100, stream.length);
    parse(stream.bytes, stream.length);
    Seen expected[11];
    for (size_t i = 0; i < 11; i++) expected[i] = sent_frame(&stream, i + 1);
    assert_counters(11, 90, 0, 0, 1, 0);
    assert_frames_are(expected, 11);
}

static void test_the_last_tick_survives_a_sensor_frame_whose_flipped_length_claims_602_bytes_where_390_remain(void) {
    static Stream stream;
    memset(&stream, 0, sizeof stream);
    add_tick(&stream, 0);
    add_tick(&stream, 1);
    /* 72 becomes 584: a 602-byte frame. */
    stream.bytes[stream.at[3] + 5] ^= 0x02;
    parse(stream.bytes, stream.length);
    const Seen expected[] = {sent_frame(&stream, 0), sent_frame(&stream, 1), sent_frame(&stream, 2), sent_frame(&stream, 4),
                             sent_frame(&stream, 5)};
    for (size_t i = 0; i < seen_count; i++) TEST_ASSERT_NOT_EQUAL(FRAME_RESULT_TRUNCATED, seen[i].kind);
    assert_counters(5, 90, 0, 0, 0, 0);
    assert_frames_are(expected, 5);
}

static void test_a_frame_that_ends_the_stream_counts_as_one_that_still_follows(void) {
    static Stream tick;
    static Stream stream;
    memset(&tick, 0, sizeof tick);
    memset(&stream, 0, sizeof stream);
    add_tick(&tick, 1);
    append(&stream, tick.bytes + tick.at[0], tick.size[0]);
    stream.bytes[5] ^= 0x02;
    append(&stream, tick.bytes + tick.at[2], tick.size[2]);
    parse(stream.bytes, stream.length);
    const Seen expected[] = {sent_frame(&tick, 2)};
    assert_counters(1, 90, 0, 0, 0, 0);
    assert_frames_are(expected, 1);

    /* The smallest frame, its last byte the stream's. */
    stream.length = tick.size[0];
    stream.frames = 0;
    add_frame(&stream, MESSAGE_TYPE_RESET, 9, 0, NULL, 0);
    parse(stream.bytes, stream.length);
    const Seen reset[] = {fault(FRAME_FAULT_INCOMPLETE, 1), fault(FRAME_FAULT_NO_SYNC, 89), sent_frame(&stream, 0)};
    assert_seen_is(reset, 3);
}

static void test_a_corrupt_or_wrong_version_frame_after_a_candidate_that_cannot_complete_is_part_of_the_truncated_tail(void) {
    static Stream tick;
    memset(&tick, 0, sizeof tick);
    add_tick(&tick, 1);
    for (int after = 0; after < 2; after++) {
        static Stream stream;
        memset(&stream, 0, sizeof stream);
        add_tick(&stream, 0);
        size_t sensor_at = stream.length;
        append(&stream, tick.bytes + tick.at[0], tick.size[0]);
        stream.bytes[sensor_at + 5] ^= 0x02;
        size_t after_at = stream.length;
        if (after == 0) {
            append(&stream, tick.bytes + tick.at[1], tick.size[1]);
            stream.bytes[after_at + 20] ^= 0x01;
        } else {
            uint8_t zeros[sizeof(SimTruth)] = {0};
            add_raw(&stream, 2, MESSAGE_TYPE_SIM_TRUTH, 0, zeros, sizeof zeros);
        }
        parse(stream.bytes, stream.length);
        const Seen expected[] = {sent_frame(&stream, 0), sent_frame(&stream, 1), sent_frame(&stream, 2),
                                 truncated((uint32_t)(stream.length - sensor_at))};
        assert_seen_is(expected, 4);
    }
}

static void test_a_later_header_claiming_more_than_remains_reads_no_byte_past_the_end(void) {
    static Stream tick;
    static Stream first;
    static Stream second;
    memset(&tick, 0, sizeof tick);
    memset(&first, 0, sizeof first);
    memset(&second, 0, sizeof second);
    add_tick(&tick, 1);
    const uint8_t sensor_length = 90;
    /* A whole header and the CRC's worth of bytes, so the candidate after the sensor's is scanned. */
    const uint8_t kept = FRAME_HEADER_SIZE + FRAME_CRC_SIZE + 2;

    /* The stream before leaves a whole SIM_TRUTH in the buffer just past where this one ends: read
       past the end, it would pass for a frame. */
    append(&first, tick.bytes + tick.at[0], sensor_length);
    first.bytes[5] ^= 0x02;
    append(&first, tick.bytes + tick.at[2], tick.size[2]);
    append(&second, first.bytes, sensor_length);
    append(&second, tick.bytes + tick.at[2], kept);
    frame_parser_init(&parser);
    run(first.bytes, first.length);
    const Seen before[] = {fault(FRAME_FAULT_INCOMPLETE, 1), fault(FRAME_FAULT_NO_SYNC, sensor_length - 1), sent_frame(&tick, 2)};
    assert_seen_is(before, 3);
    run(second.bytes, second.length);
    const Seen stale[] = {truncated(sensor_length + kept)};
    assert_seen_is(stale, 1);

    /* One claiming the most a u16 can. */
    const uint8_t claim[] = {0xF5, 0xC1, 0x01, 0x08, 0xFF, 0xFF, 0x00, 0x00};
    memcpy(second.bytes + sensor_length, claim, sizeof claim);
    parse(second.bytes, second.length);
    const Seen longest[] = {truncated(sensor_length + kept)};
    assert_seen_is(longest, 1);
}

static void test_the_bytes_left_that_hold_no_complete_frame_are_a_truncated_tail_however_few(void) {
    static Stream cut;
    memset(&cut, 0, sizeof cut);
    uint8_t truth[sizeof(SimTruth)];
    fill(truth, sizeof truth, 9);
    add_frame(&cut, MESSAGE_TYPE_SIM_TRUTH, 9, 0, truth, sizeof truth);
    for (size_t kept = 1; kept < cut.length; kept++) {
        static Stream stream;
        memset(&stream, 0, sizeof stream);
        add_tick(&stream, 0);
        append_text(&stream, "zz");
        append(&stream, cut.bytes, kept);
        parse(stream.bytes, stream.length);
        const Seen expected[] = {sent_frame(&stream, 0), sent_frame(&stream, 1), sent_frame(&stream, 2), fault(FRAME_FAULT_NO_SYNC, 2),
                                 truncated((uint32_t)kept)};
        assert_seen_is(expected, 5);
        TEST_ASSERT_EQUAL_UINT32(kept, parser.counters.truncated_bytes);
    }
}

static void test_a_clean_end_has_no_truncated_tail(void) {
    static Stream stream;
    memset(&stream, 0, sizeof stream);
    add_tick(&stream, 0);
    add_tick(&stream, 1);
    parse(stream.bytes, stream.length);
    Seen expected[6];
    for (size_t i = 0; i < 6; i++) expected[i] = sent_frame(&stream, i);
    assert_seen_is(expected, 6);
    TEST_ASSERT_EQUAL_UINT32(0, parser.counters.truncated_bytes);
}

static void test_the_message_check_follows_the_generated_table(void) {
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_OK, frame_check_message(MESSAGE_TYPE_LOG_START, sizeof(LogStart)));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_WRONG_LENGTH, frame_check_message(MESSAGE_TYPE_LOG_START, sizeof(LogStart) - 1));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_WRONG_LENGTH, frame_check_message(MESSAGE_TYPE_LOG_START, sizeof(LogStart) + 1));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_OK, frame_check_message(MESSAGE_TYPE_SENSOR_FRAME, sizeof(TickInput)));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_OK, frame_check_message(MESSAGE_TYPE_FLIGHT_OUTPUT, sizeof(TickOutput)));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_WRONG_LENGTH, frame_check_message(MESSAGE_TYPE_FLIGHT_OUTPUT, sizeof(TickOutput) + 4));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_OK, frame_check_message(MESSAGE_TYPE_RESET, 0));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_WRONG_LENGTH, frame_check_message(MESSAGE_TYPE_RESET, 1));

    /* Items: a whole number of them, up to the table's maximum. */
    for (size_t n = 0; n <= FLIGHT_MISSION_CAPACITY; n++) {
        TEST_ASSERT_EQUAL(FRAME_MESSAGE_OK, frame_check_message(MESSAGE_TYPE_MISSION_LOAD, sizeof(MissionLoad) + n * sizeof(Waypoint)));
    }
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_WRONG_LENGTH,
                      frame_check_message(MESSAGE_TYPE_MISSION_LOAD, sizeof(MissionLoad) + (FLIGHT_MISSION_CAPACITY + 1) * sizeof(Waypoint)));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_WRONG_LENGTH, frame_check_message(MESSAGE_TYPE_MISSION_LOAD, sizeof(MissionLoad) + 5));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_WRONG_LENGTH, frame_check_message(MESSAGE_TYPE_MISSION_LOAD, sizeof(MissionLoad) - 1));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_OK, frame_check_message(MESSAGE_TYPE_SCHEMA, sizeof(SchemaChunk)));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_OK, frame_check_message(MESSAGE_TYPE_SCHEMA, sizeof(SchemaChunk) + FRAME_SCHEMA_CHUNK_MAX));
    TEST_ASSERT_EQUAL(FRAME_MESSAGE_WRONG_LENGTH, frame_check_message(MESSAGE_TYPE_SCHEMA, sizeof(SchemaChunk) + FRAME_SCHEMA_CHUNK_MAX + 1));

    const uint32_t reserved[] = {MESSAGE_TYPE_HEARTBEAT, MESSAGE_TYPE_ARM,           MESSAGE_TYPE_DISARM, MESSAGE_TYPE_PARAMETER_GET,
                                 MESSAGE_TYPE_PARAMETER_SET, MESSAGE_TYPE_LOG, MESSAGE_TYPE_ERROR};
    for (size_t i = 0; i < sizeof reserved / sizeof reserved[0]; i++) {
        TEST_ASSERT_EQUAL(FRAME_MESSAGE_RESERVED, frame_check_message(reserved[i], 0));
        TEST_ASSERT_EQUAL(FRAME_MESSAGE_RESERVED, frame_check_message(reserved[i], 3));
    }
    const uint32_t unknown[] = {0, 0x0C, 0x0F, 0x16, 0xFF, 0x100};
    for (size_t i = 0; i < sizeof unknown / sizeof unknown[0]; i++) {
        TEST_ASSERT_EQUAL(FRAME_MESSAGE_UNKNOWN, frame_check_message(unknown[i], 0));
    }
}

static void test_frame_encode_writes_nothing_for_a_frame_it_refuses(void) {
    static uint8_t payload[FRAME_MAX_PAYLOAD + 1];
    static uint8_t out[FRAME_PARSER_CAPACITY + 16];
    fill(payload, sizeof payload, 3);
    const size_t truth = FRAME_HEADER_SIZE + sizeof(SimTruth) + FRAME_CRC_SIZE;
    const struct {
        const char *what;
        size_t capacity;
        uint32_t type;
        const uint8_t *payload;
        size_t length;
    } refused[] = {
        {"a buffer one byte short", truth - 1, MESSAGE_TYPE_SIM_TRUTH, payload, sizeof(SimTruth)},
        {"an oversize payload", sizeof out, MESSAGE_TYPE_SCHEMA, payload, FRAME_MAX_PAYLOAD + 1},
        {"a wrong length", sizeof out, MESSAGE_TYPE_SENSOR_FRAME, payload, sizeof(TickInput) - 1},
        {"a reserved type", sizeof out, MESSAGE_TYPE_ARM, payload, 0},
        {"an unknown type", sizeof out, 0x0C, payload, 0},
        {"type 0", sizeof out, 0, payload, 0},
        {"a type over a byte", sizeof out, 0x100 | MESSAGE_TYPE_RESET, payload, 0},
        {"no payload", sizeof out, MESSAGE_TYPE_SIM_TRUTH, NULL, sizeof(SimTruth)},
    };
    for (size_t i = 0; i < sizeof refused / sizeof refused[0]; i++) {
        memset(out, 0xAA, sizeof out);
        TEST_ASSERT_EQUAL_size_t_MESSAGE(0, frame_encode(out, refused[i].capacity, refused[i].type, 1, 2, refused[i].payload, refused[i].length),
                                         refused[i].what);
        for (size_t b = 0; b < sizeof out; b++) TEST_ASSERT_EQUAL_HEX8_MESSAGE(0xAA, out[b], refused[i].what);
    }
}

static void test_frame_encode_fills_a_buffer_of_exactly_the_frame_size(void) {
    uint8_t payload[sizeof(SimTruth)];
    uint8_t out[FRAME_HEADER_SIZE + sizeof(SimTruth) + FRAME_CRC_SIZE];
    fill(payload, sizeof payload, 4);
    TEST_ASSERT_EQUAL_size_t(sizeof out, frame_encode(out, sizeof out, MESSAGE_TYPE_SIM_TRUTH, 9, 18000, payload, sizeof payload));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, out + FRAME_HEADER_SIZE, sizeof payload);
    uint8_t empty[FRAME_HEADER_SIZE + FRAME_CRC_SIZE];
    TEST_ASSERT_EQUAL_size_t(sizeof empty, frame_encode(empty, sizeof empty, MESSAGE_TYPE_RESET, 0, 0, NULL, 0));
    parse(empty, sizeof empty);
    const Seen expected[] = {as_frame(empty)};
    assert_seen_is(expected, 1);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_the_crc_is_zlibs_and_runs_incrementally);
    RUN_TEST(test_a_frame_encodes_to_the_bytes_the_layout_table_gives_and_parses_back);
    RUN_TEST(test_a_frame_takes_a_sequence_and_a_timestamp_of_up_to_2_32_minus_1);
    RUN_TEST(test_the_parser_delivers_every_frame_and_skips_and_counts_the_garbage_around_them);
    RUN_TEST(test_a_flipped_bit_anywhere_in_a_frame_loses_that_frame_only_the_last_in_the_stream_included);
    RUN_TEST(test_a_corrupt_frame_whose_payload_holds_the_sync_pair_loses_no_later_frame);
    RUN_TEST(test_the_byte_that_ends_a_bad_crc_candidate_yields_the_bad_crc_then_every_frame_the_rescan_finds);
    RUN_TEST(test_a_length_over_the_maximum_resyncs_at_once_and_a_wrong_version_is_counted);
    RUN_TEST(test_the_parser_passes_up_a_frame_of_any_type_and_any_length_within_the_maximum);
    RUN_TEST(test_a_finished_stream_refuses_a_byte_until_drained_then_the_parser_takes_another);
    RUN_TEST(test_a_full_parser_refuses_a_byte_until_drained);
    RUN_TEST(test_a_candidate_claiming_the_most_bytes_holds_the_buffer_full_and_loses_no_frame_after_it);
    RUN_TEST(test_the_last_tick_survives_a_sensor_frame_whose_flipped_length_claims_602_bytes_where_390_remain);
    RUN_TEST(test_a_frame_that_ends_the_stream_counts_as_one_that_still_follows);
    RUN_TEST(test_a_corrupt_or_wrong_version_frame_after_a_candidate_that_cannot_complete_is_part_of_the_truncated_tail);
    RUN_TEST(test_a_later_header_claiming_more_than_remains_reads_no_byte_past_the_end);
    RUN_TEST(test_the_bytes_left_that_hold_no_complete_frame_are_a_truncated_tail_however_few);
    RUN_TEST(test_a_clean_end_has_no_truncated_tail);
    RUN_TEST(test_the_message_check_follows_the_generated_table);
    RUN_TEST(test_frame_encode_writes_nothing_for_a_frame_it_refuses);
    RUN_TEST(test_frame_encode_fills_a_buffer_of_exactly_the_frame_size);
    return UNITY_END();
}
