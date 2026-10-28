#ifndef HIL_TEST_RIG_H
#define HIL_TEST_RIG_H

#include <string.h>

#include "flight_core/frame.h"
#include "hil/hil.h"
#include "unity.h"

#define RIG_STEP_US 2000u
#define RIG_CLOCK_HZ 100000000u
/* Two whole chunks and a short one, so a copy is LOG_START, three SCHEMA frames and DEVICE_INFO. */
#define RIG_DESCRIPTION_LENGTH (2u * FRAME_SCHEMA_CHUNK_MAX + 100u)
#define RIG_COPY_FRAMES 5u
#define RIG_SESSION_ID 0x5E55100Du
#define RIG_MAX_FRAMES 32u

typedef struct {
    uint32_t type;
    uint32_t sequence;
    uint32_t length;
    uint8_t payload[FRAME_MAX_PAYLOAD];
} RigFrame;

/* A host on a fake clock driving a HilCore, and the frames the board wrote since the rig's last call,
   parsed back. */
typedef struct {
    HilCore core;
    uint8_t description[RIG_DESCRIPTION_LENGTH];
    uint32_t now_us;
    uint32_t host_sequence;
    /* The cycle counter moves on by `update_cycles` at each read, so an update takes that many. */
    uint32_t cycles;
    uint32_t update_cycles;
    bool button_down;
    HilStepOut out;
    RigFrame frames[RIG_MAX_FRAMES];
    uint32_t frame_count;
    FrameParser parser;
    uint8_t wire[HIL_WRITE_BYTES_MAX];
} Rig;

static inline uint32_t rig_cycles(void *context) {
    Rig *rig = context;
    uint32_t now = rig->cycles;
    rig->cycles += rig->update_cycles;
    return now;
}

static inline void rig_init(Rig *rig, ResetCause reset_cause) {
    memset(rig, 0, sizeof *rig);
    for (uint32_t i = 0; i < RIG_DESCRIPTION_LENGTH; i++) rig->description[i] = (uint8_t)(i * 7u + 3u);
    HilIdentity identity = {
        .description = rig->description,
        .description_length = RIG_DESCRIPTION_LENGTH,
        .core_id = 0xC0DE0001u,
        .source_id = 0x5011CE02u,
        .session_id = RIG_SESSION_ID,
        /* Servo limits the core must clear: the HIL firmware drives no servo. */
        .info = {.board = BOARD_NUCLEO_F411RE, .clock_hz = RIG_CLOCK_HZ, .reset_cause = reset_cause,
                 .servo_min_us = 1000u, .servo_max_us = 2000u},
        .cycles = rig_cycles,
        .cycles_context = rig,
    };
    hil_init(&rig->core, &identity);
    frame_parser_init(&rig->parser);
}

static inline void rig_parse(Rig *rig, size_t length) {
    FrameResult result;
    for (size_t i = 0; i < length; i++) {
        (void)frame_parser_push(&rig->parser, rig->wire[i]);
        while (frame_parser_next(&rig->parser, &result)) {
            if (result.kind != FRAME_RESULT_FRAME || rig->frame_count == RIG_MAX_FRAMES) continue;
            RigFrame *frame = &rig->frames[rig->frame_count++];
            frame->type = result.frame.type;
            frame->sequence = result.frame.sequence;
            frame->length = result.frame.length;
            memcpy(frame->payload, result.frame.payload, result.frame.length);
        }
    }
}

static inline void rig_put_u32(uint8_t *at, uint32_t value) {
    for (uint32_t i = 0; i < 4u; i++) at[i] = (uint8_t)(value >> (8u * i));
}

/* Any type and any length, as a host of another contract might send them, then whatever the board writes
   at once. The frame's sequence. */
static inline uint32_t rig_send_raw(Rig *rig, uint32_t type, const void *payload, uint32_t length) {
    uint8_t frame[FRAME_PARSER_CAPACITY];
    uint32_t sequence = rig->host_sequence++;
    frame[0] = FRAME_SYNC_FIRST;
    frame[1] = FRAME_SYNC_SECOND;
    frame[2] = FRAME_VERSION;
    frame[3] = (uint8_t)type;
    frame[4] = (uint8_t)length;
    frame[5] = (uint8_t)(length >> 8);
    rig_put_u32(frame + 6, sequence);
    rig_put_u32(frame + 10, rig->now_us);
    if (length > 0u) memcpy(frame + FRAME_HEADER_SIZE, payload, length);
    rig_put_u32(frame + FRAME_HEADER_SIZE + length, frame_crc32(0u, frame + 2, FRAME_HEADER_SIZE - 2u + length));
    hil_receive(&rig->core, frame, FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE, rig->now_us);
    rig->frame_count = 0u;
    rig_parse(rig, hil_flush(&rig->core, rig->wire, sizeof rig->wire, rig->now_us));
    return sequence;
}

/* A frame of this contract, which the encoder must take: one it refused would leave a gap in the host's
   sequence. */
static inline uint32_t rig_send(Rig *rig, uint32_t type, const void *payload, uint32_t length) {
    uint8_t frame[FRAME_PARSER_CAPACITY];
    TEST_ASSERT_TRUE_MESSAGE(frame_encode(frame, sizeof frame, type, 0u, 0u, payload, length) > 0u,
                             "not a frame of this contract: use rig_send_raw");
    return rig_send_raw(rig, type, payload, length);
}

/* A frame the host sent that never arrived. Its sequence. */
static inline uint32_t rig_lose(Rig *rig) {
    return rig->host_sequence++;
}

static inline uint32_t rig_heartbeat(Rig *rig, uint32_t contract_hash) {
    Heartbeat heartbeat = {.contract_hash = contract_hash};
    return rig_send(rig, MESSAGE_TYPE_HEARTBEAT, &heartbeat, sizeof heartbeat);
}

static inline uint32_t rig_arm(Rig *rig, ArmMode mode) {
    Arm arm = {.mode = mode};
    return rig_send(rig, MESSAGE_TYPE_ARM, &arm, sizeof arm);
}

static inline uint32_t rig_params(Rig *rig, const FlightParams *params) {
    return rig_send(rig, MESSAGE_TYPE_PARAMS, params, sizeof *params);
}

static inline uint32_t rig_reset(Rig *rig) {
    return rig_send(rig, MESSAGE_TYPE_RESET, NULL, 0u);
}

static inline uint32_t rig_target(Rig *rig, const ControlTarget *target) {
    return rig_send(rig, MESSAGE_TYPE_CONTROL_TARGET, target, sizeof *target);
}

static inline uint32_t rig_mission(Rig *rig, const Waypoint *items, uint32_t count, uint32_t current) {
    uint8_t payload[sizeof(MissionLoad) + FLIGHT_MISSION_CAPACITY * sizeof(Waypoint)];
    MissionLoad head = {.current = current};
    memcpy(payload, &head, sizeof head);
    memcpy(payload + sizeof head, items, count * sizeof(Waypoint));
    return rig_send(rig, MESSAGE_TYPE_MISSION_LOAD, payload, (uint32_t)(sizeof head + count * sizeof(Waypoint)));
}

static inline uint32_t rig_sensors(Rig *rig, uint32_t tick, float dt_s, const SensorFrame *sensors) {
    TickInput input = {.tick = tick, .dt_s = dt_s, .sensors = *sensors};
    return rig_send(rig, MESSAGE_TYPE_SENSOR_FRAME, &input, sizeof input);
}

/* One loop step at the rig's clock, which then moves on by a step. */
static inline void rig_step(Rig *rig) {
    HilStepIn in = {
        .now_us = rig->now_us,
        .start_cycles = rig->now_us * (RIG_CLOCK_HZ / 1000000u),
        .ticks = 1u,
        .button_down = rig->button_down,
    };
    hil_step(&rig->core, &in, rig->wire, sizeof rig->wire, &rig->out);
    hil_step_end(&rig->core, in.start_cycles + 1000u);
    rig->now_us += RIG_STEP_US;
    rig->frame_count = 0u;
    rig_parse(rig, rig->out.length);
}

static inline void rig_run(Rig *rig, uint32_t steps) {
    for (uint32_t i = 0; i < steps; i++) rig_step(rig);
}

/* The first frame of `type` the board wrote in the rig's last call, or NULL. */
static inline const RigFrame *rig_find(const Rig *rig, uint32_t type) {
    for (uint32_t i = 0; i < rig->frame_count; i++) {
        if (rig->frames[i].type == type) return &rig->frames[i];
    }
    return NULL;
}

/* The ERROR the board wrote in the rig's last call, or one with code 0. */
static inline ErrorReport rig_error(const Rig *rig) {
    ErrorReport report = {0};
    const RigFrame *frame = rig_find(rig, MESSAGE_TYPE_ERROR);
    if (frame != NULL) memcpy(&report, frame->payload, sizeof report);
    return report;
}

/* The FLIGHT_OUTPUT the board wrote in the rig's last call; NULL when it wrote none. */
static inline const TickOutput *rig_output(const Rig *rig, TickOutput *into) {
    const RigFrame *frame = rig_find(rig, MESSAGE_TYPE_FLIGHT_OUTPUT);
    if (frame == NULL) return NULL;
    memcpy(into, frame->payload, sizeof *into);
    return into;
}

/* The HIL_TICK the board wrote in the rig's last call; NULL when it wrote none. */
static inline const HilTick *rig_tick(const Rig *rig, HilTick *into) {
    const RigFrame *frame = rig_find(rig, MESSAGE_TYPE_HIL_TICK);
    if (frame == NULL) return NULL;
    memcpy(into, frame->payload, sizeof *into);
    return into;
}

#endif
