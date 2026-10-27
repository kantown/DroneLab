#ifndef DIAG_TEST_BENCH_H
#define DIAG_TEST_BENCH_H

#include <string.h>

#include "diag/diag.h"
#include "flight_core/frame.h"

#define BENCH_STEP_US 2000u
#define BENCH_CLOCK_HZ 100000000u
/* Two whole chunks and a short one, so a copy is LOG_START, three SCHEMA frames and DEVICE_INFO. */
#define BENCH_DESCRIPTION_LENGTH (2u * FRAME_SCHEMA_CHUNK_MAX + 100u)
#define BENCH_COPY_FRAMES 5u
#define BENCH_SESSION_ID 0x5E55100Du
#define BENCH_MAX_FRAMES 64u

typedef struct {
    uint32_t type;
    uint32_t sequence;
    uint32_t length;
    uint8_t payload[FRAME_MAX_PAYLOAD];
} BoardFrame;

/* A host on a fake clock driving a DiagCore a step at a time, and the frames each step wrote, parsed
   back. */
typedef struct {
    DiagCore core;
    uint8_t description[BENCH_DESCRIPTION_LENGTH];
    uint32_t now_us;
    uint32_t host_sequence;
    size_t tx_room;
    bool button_down;
    bool imu_read;
    uint8_t imu_raw[DIAG_MPU6050_SAMPLE_BYTES];
    DiagStepOut out;
    BoardFrame frames[BENCH_MAX_FRAMES];
    uint32_t frame_count;
    /* By type, since bench_init. */
    uint32_t totals[256];
    FrameParser parser;
    uint8_t wire[DIAG_STEP_BYTES_MAX];
} Bench;

static inline void bench_init(Bench *bench, ResetCause reset_cause) {
    memset(bench, 0, sizeof *bench);
    for (uint32_t i = 0; i < BENCH_DESCRIPTION_LENGTH; i++) bench->description[i] = (uint8_t)(i * 7u + 3u);
    DiagIdentity identity = {
        .description = bench->description,
        .description_length = BENCH_DESCRIPTION_LENGTH,
        .core_id = 0xC0DE0001u,
        .source_id = 0x5011CE02u,
        .session_id = BENCH_SESSION_ID,
        .info =
            {
                .board = BOARD_NUCLEO_F411RE,
                .mcu_id_code = 0x10006431u,
                .unique_id_0 = 1u,
                .unique_id_1 = 2u,
                .unique_id_2 = 3u,
                .clock_hz = BENCH_CLOCK_HZ,
                .reset_cause = reset_cause,
                .boot_count = 4u,
            },
    };
    diag_init(&bench->core, &identity);
    bench->tx_room = DIAG_STEP_BYTES_MAX;
    frame_parser_init(&bench->parser);
}

static inline void bench_put_u32(uint8_t *at, uint32_t value) {
    for (uint32_t i = 0; i < 4u; i++) at[i] = (uint8_t)(value >> (8u * i));
}

/* Any type and any length, as a host of another contract might send them. The frame's sequence. */
static inline uint32_t bench_send(Bench *bench, uint32_t type, const void *payload, uint32_t length) {
    uint8_t frame[FRAME_PARSER_CAPACITY];
    uint32_t sequence = bench->host_sequence++;
    frame[0] = FRAME_SYNC_FIRST;
    frame[1] = FRAME_SYNC_SECOND;
    frame[2] = FRAME_VERSION;
    frame[3] = (uint8_t)type;
    frame[4] = (uint8_t)length;
    frame[5] = (uint8_t)(length >> 8);
    bench_put_u32(frame + 6, sequence);
    bench_put_u32(frame + 10, bench->now_us);
    if (length > 0u) memcpy(frame + FRAME_HEADER_SIZE, payload, length);
    bench_put_u32(frame + FRAME_HEADER_SIZE + length, frame_crc32(0u, frame + 2, FRAME_HEADER_SIZE - 2u + length));
    diag_receive(&bench->core, frame, FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE, bench->now_us);
    return sequence;
}

static inline uint32_t bench_heartbeat(Bench *bench, uint32_t contract_hash) {
    Heartbeat heartbeat = {.contract_hash = contract_hash};
    return bench_send(bench, MESSAGE_TYPE_HEARTBEAT, &heartbeat, sizeof heartbeat);
}

static inline uint32_t bench_arm(Bench *bench) {
    Arm arm = {.mode = ARM_MODE_BENCH};
    return bench_send(bench, MESSAGE_TYPE_ARM, &arm, sizeof arm);
}

static inline uint32_t bench_servo(Bench *bench, uint32_t channel, uint32_t pulse_us) {
    ServoSet servo = {.channel = channel, .pulse_us = pulse_us};
    return bench_send(bench, MESSAGE_TYPE_SERVO_SET, &servo, sizeof servo);
}

static inline uint32_t bench_imu_stream(Bench *bench, uint32_t rate_hz) {
    ImuStream stream = {.rate_hz = rate_hz};
    return bench_send(bench, MESSAGE_TYPE_IMU_STREAM, &stream, sizeof stream);
}

/* One step at the bench's clock, which then moves on by a step. */
static inline void bench_step(Bench *bench) {
    DiagStepIn in = {
        .now_us = bench->now_us,
        .start_cycles = bench->now_us * (BENCH_CLOCK_HZ / 1000000u),
        .ticks = 1u,
        .button_down = bench->button_down,
        .imu_read = bench->imu_read,
        .tx_room = bench->tx_room,
    };
    memcpy(in.imu_raw, bench->imu_raw, sizeof in.imu_raw);
    diag_step(&bench->core, &in, bench->wire, sizeof bench->wire, &bench->out);
    diag_step_end(&bench->core, in.start_cycles + 1000u);
    bench->now_us += BENCH_STEP_US;

    bench->frame_count = 0u;
    FrameResult result;
    for (size_t i = 0; i < bench->out.length; i++) {
        (void)frame_parser_push(&bench->parser, bench->wire[i]);
        while (frame_parser_next(&bench->parser, &result)) {
            if (result.kind != FRAME_RESULT_FRAME || bench->frame_count == BENCH_MAX_FRAMES) continue;
            BoardFrame *frame = &bench->frames[bench->frame_count++];
            frame->type = result.frame.type;
            frame->sequence = result.frame.sequence;
            frame->length = result.frame.length;
            memcpy(frame->payload, result.frame.payload, result.frame.length);
            bench->totals[result.frame.type]++;
        }
    }
}

static inline void bench_run(Bench *bench, uint32_t steps) {
    for (uint32_t i = 0; i < steps; i++) bench_step(bench);
}

/* The last step's first frame of `type`, or NULL. */
static inline const BoardFrame *bench_find(const Bench *bench, uint32_t type) {
    for (uint32_t i = 0; i < bench->frame_count; i++) {
        if (bench->frames[i].type == type) return &bench->frames[i];
    }
    return NULL;
}

/* The ERROR the last step wrote. */
static inline ErrorReport bench_error(const Bench *bench) {
    ErrorReport report = {0};
    const BoardFrame *frame = bench_find(bench, MESSAGE_TYPE_ERROR);
    if (frame != NULL) memcpy(&report, frame->payload, sizeof report);
    return report;
}

#endif
