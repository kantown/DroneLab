#include "flight_core/frame.h"

#include <string.h>

/* Header offsets: the sync pair, version, type, u16 payload length, u32 sequence and u32 timestamp in
   us, little-endian. */
#define VERSION_AT 2u
#define TYPE_AT 3u
#define LENGTH_AT 4u
#define SEQUENCE_AT 6u
#define TIMESTAMP_AT 10u

/* The zlib CRC-32 (ISO-HDLC): polynomial 0x04C11DB7, reflected, init and final XOR 0xFFFFFFFF. */
#define CRC32_POLYNOMIAL_REFLECTED 0xEDB88320u

/* A payload is the struct's memory image, and frames carry it little-endian. */
_Static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "frames carry payloads little-endian");

static uint32_t read_u16(const uint8_t *bytes) {
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8;
}

static uint32_t read_u32(const uint8_t *bytes) {
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 | (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

static void write_u32(uint8_t *bytes, uint32_t value) {
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
    bytes[2] = (uint8_t)(value >> 16);
    bytes[3] = (uint8_t)(value >> 24);
}

/* Bitwise: a table would be file-scope data, which MUST 1 rules out. About 3000 bit steps a tick,
   0.15 to 0.2 ms on the STM32F411 at 100 MHz. */
uint32_t frame_crc32(uint32_t crc, const uint8_t *bytes, size_t length) {
    uint32_t c = ~crc;
    for (size_t i = 0; i < length; i++) {
        c ^= (uint32_t)bytes[i];
        for (int bit = 0; bit < 8; bit++) c = (c & 1u) ? CRC32_POLYNOMIAL_REFLECTED ^ (c >> 1) : c >> 1;
    }
    return ~c;
}

static FrameMessageVerdict check_row(size_t length, size_t size, size_t item_size, size_t max_items, bool reserved) {
    if (reserved) return FRAME_MESSAGE_RESERVED;
    if (length < size) return FRAME_MESSAGE_WRONG_LENGTH;
    size_t extra = length - size;
    if (item_size == 0) return extra == 0 ? FRAME_MESSAGE_OK : FRAME_MESSAGE_WRONG_LENGTH;
    return extra % item_size == 0 && extra / item_size <= max_items ? FRAME_MESSAGE_OK : FRAME_MESSAGE_WRONG_LENGTH;
}

FrameMessageVerdict frame_check_message(uint32_t type, size_t length) {
#define CHECK_ROW(id, size, item_size, max_items, reserved) \
    if (type == (id)) return check_row(length, size, item_size, max_items, (reserved) != 0u);
    CONTRACT_MESSAGES(CHECK_ROW)
#undef CHECK_ROW
    return FRAME_MESSAGE_UNKNOWN;
}

size_t frame_encode(uint8_t *out, size_t capacity, uint32_t type, uint32_t sequence, uint32_t timestamp_us,
                    const uint8_t *payload, size_t length) {
    if (frame_check_message(type, length) != FRAME_MESSAGE_OK) return 0;
    if (length > 0 && payload == NULL) return 0;
    size_t size = FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE;
    if (capacity < size) return 0;
    out[0] = FRAME_SYNC_FIRST;
    out[1] = FRAME_SYNC_SECOND;
    out[VERSION_AT] = FRAME_VERSION;
    out[TYPE_AT] = (uint8_t)type;
    out[LENGTH_AT] = (uint8_t)length;
    out[LENGTH_AT + 1] = (uint8_t)(length >> 8);
    write_u32(out + SEQUENCE_AT, sequence);
    write_u32(out + TIMESTAMP_AT, timestamp_us);
    if (length > 0) memcpy(out + FRAME_HEADER_SIZE, payload, length);
    write_u32(out + FRAME_HEADER_SIZE + length, frame_crc32(0, out + VERSION_AT, FRAME_HEADER_SIZE - VERSION_AT + length));
    return size;
}

void frame_parser_init(FrameParser *parser) {
    memset(parser, 0, sizeof *parser);
}

static void release(FrameParser *parser) {
    parser->start += parser->returned;
    parser->returned = 0;
}

bool frame_parser_push(FrameParser *parser, uint8_t byte) {
    if (parser->finished) return false;
    release(parser);
    if (parser->end == FRAME_PARSER_CAPACITY) {
        if (parser->start == 0) return false;
        memmove(parser->buffer, parser->buffer + parser->start, parser->end - parser->start);
        parser->end -= parser->start;
        parser->start = 0;
    }
    parser->buffer[parser->end++] = byte;
    return true;
}

void frame_parser_finish(FrameParser *parser) {
    parser->finished = true;
}

static bool drop(FrameParser *parser, FrameResult *result, FrameFault fault, uint32_t *counter) {
    parser->start++;
    parser->counters.skipped_bytes++;
    if (counter != NULL) (*counter)++;
    result->kind = FRAME_RESULT_FAULT;
    result->fault = fault;
    result->bytes = 1;
    return true;
}

static bool crc_holds(const FrameParser *parser, uint32_t at, uint32_t length) {
    uint32_t end = at + FRAME_HEADER_SIZE + length;
    return frame_crc32(0, parser->buffer + at + VERSION_AT, end - at - VERSION_AT) == read_u32(parser->buffer + end);
}

/* Whether a complete frame starts anywhere after the candidate at `at`. That one cannot complete, so
   fewer than a largest frame's bytes follow it; the bound still keeps a later header's length from
   reading past the end. */
static bool frame_after(const FrameParser *parser, uint32_t at) {
    const uint8_t *buf = parser->buffer;
    for (uint32_t p = at + 1; p + FRAME_HEADER_SIZE + FRAME_CRC_SIZE <= parser->end; p++) {
        if (buf[p] != FRAME_SYNC_FIRST || buf[p + 1] != FRAME_SYNC_SECOND || buf[p + VERSION_AT] != FRAME_VERSION) continue;
        uint32_t length = read_u16(buf + p + LENGTH_AT);
        if (p + FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE <= parser->end && crc_holds(parser, p, length)) return true;
    }
    return false;
}

bool frame_parser_next(FrameParser *parser, FrameResult *result) {
    release(parser);
    const uint8_t *buf = parser->buffer;
    /* A first sync byte last in the buffer may start a frame. */
    while (parser->start < parser->end) {
        if (buf[parser->start] == FRAME_SYNC_FIRST &&
            (parser->end - parser->start == 1 || buf[parser->start + 1] == FRAME_SYNC_SECOND)) {
            break;
        }
        parser->start++;
        parser->garbage++;
    }
    uint32_t available = parser->end - parser->start;
    if (parser->garbage > 0 && (available >= 2 || parser->finished)) {
        result->kind = FRAME_RESULT_FAULT;
        result->fault = FRAME_FAULT_NO_SYNC;
        result->bytes = parser->garbage;
        parser->counters.skipped_bytes += parser->garbage;
        parser->garbage = 0;
        return true;
    }
    if (available == 0) {
        parser->start = 0;
        parser->end = 0;
        parser->finished = false;
        return false;
    }

    uint32_t at = parser->start;
    if (available > VERSION_AT && buf[at + VERSION_AT] != FRAME_VERSION) {
        return drop(parser, result, FRAME_FAULT_BAD_VERSION, &parser->counters.bad_version);
    }
    if (available >= SEQUENCE_AT) {
        uint32_t length = read_u16(buf + at + LENGTH_AT);
        if (length > FRAME_MAX_PAYLOAD) return drop(parser, result, FRAME_FAULT_BAD_LENGTH, &parser->counters.bad_length);
        if (available >= FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE) {
            if (!crc_holds(parser, at, length)) return drop(parser, result, FRAME_FAULT_BAD_CRC, &parser->counters.bad_crc);
            parser->returned = FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE;
            parser->counters.frames++;
            result->kind = FRAME_RESULT_FRAME;
            result->frame.type = buf[at + TYPE_AT];
            result->frame.sequence = read_u32(buf + at + SEQUENCE_AT);
            result->frame.timestamp_us = read_u32(buf + at + TIMESTAMP_AT);
            result->frame.payload = buf + at + FRAME_HEADER_SIZE;
            result->frame.length = (uint16_t)length;
            return true;
        }
    }
    if (!parser->finished) return false;
    if (frame_after(parser, at)) return drop(parser, result, FRAME_FAULT_INCOMPLETE, NULL);
    parser->start = parser->end;
    parser->counters.truncated_bytes += available;
    result->kind = FRAME_RESULT_TRUNCATED;
    result->bytes = available;
    return true;
}
