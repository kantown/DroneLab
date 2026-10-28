#include "hil/hil.h"

#include <string.h>

_Static_assert(sizeof(TickOutput) <= HIL_PENDING_PAYLOAD_MAX, "FLIGHT_OUTPUT outgrew a pending frame");
_Static_assert(sizeof(HilStatus) <= HIL_PENDING_PAYLOAD_MAX, "HIL_STATUS outgrew a pending frame");
_Static_assert(sizeof(HilTick) <= HIL_PENDING_PAYLOAD_MAX, "HIL_TICK outgrew a pending frame");
_Static_assert(HIL_PENDING_PAYLOAD_MAX <= UINT8_MAX, "a pending frame's length is one byte");
_Static_assert(HIL_WRITE_BYTES_MAX >= FRAME_PARSER_CAPACITY, "a header copy's largest frame outgrew a write");

#define HIL_ARM_MODES ((1u << ARM_MODE_HIL_LOCKSTEP) | (1u << ARM_MODE_HIL_REAL_TIME))

static uint32_t description_chunks(const HilCore *core) {
    return (core->identity.description_length + FRAME_SCHEMA_CHUNK_MAX - 1u) / FRAME_SCHEMA_CHUNK_MAX;
}

static void new_compute_window(HilCompute *compute) {
    *compute = (HilCompute){.min = UINT32_MAX};
}

static uint32_t to_ns(uint64_t cycles, uint32_t clock_hz) {
    return (uint32_t)(cycles * 1000000000u / clock_hz);
}

void hil_init(HilCore *core, const HilIdentity *identity) {
    memset(core, 0, sizeof *core);
    core->identity = *identity;
    core->identity.info.capabilities = DEVICE_CAPABILITY_BUTTON | DEVICE_CAPABILITY_HIL;
    core->identity.info.loop_rate_hz = HIL_LOOP_HZ;
    core->identity.info.servo_min_us = 0u;
    core->identity.info.servo_max_us = 0u;
    core->start = (LogStart){
        .format_version = LOG_FORMAT_VERSION,
        .contract_hash = CONTRACT_HASH,
        .core_id = identity->core_id,
        .source_id = identity->source_id,
        .session_id = identity->session_id,
        .platform = CORE_PLATFORM_STM32,
        .source = LOG_SOURCE_HIL,
        .control_dt_s = HIL_CONTROL_DT_S,
    };
    safety_init(&core->gate, HIL_ARM_MODES, identity->info.reset_cause == RESET_CAUSE_WATCHDOG);
    diag_loop_init(&core->loop, identity->info.clock_hz);
    frame_parser_init(&core->parser);
    flight_reset(&core->flight);
    core->any_tick = true;
    new_compute_window(&core->compute);
}

HilState hil_state(const HilCore *core) {
    if (core->gate.mode == ARM_MODE_HIL_LOCKSTEP) return HIL_STATE_LOCKSTEP;
    if (core->gate.mode == ARM_MODE_HIL_REAL_TIME) return HIL_STATE_REAL_TIME;
    return HIL_STATE_DISARMED;
}

static void enqueue(HilCore *core, uint32_t type, const void *payload, size_t length) {
    if (core->pending_count == HIL_PENDING_CAPACITY) {
        core->frames_dropped++;
        return;
    }
    HilPending *frame = &core->pending[(core->pending_head + core->pending_count) % HIL_PENDING_CAPACITY];
    frame->type = (uint8_t)type;
    frame->length = (uint8_t)length;
    memcpy(frame->payload, payload, length);
    core->pending_count++;
}

static void refuse(HilCore *core, uint32_t sequence, SafetyRefusal refusal) {
    if (refusal.code == 0u) return;
    ErrorReport report = {.code = refusal.code, .sequence = sequence, .detail = refusal.detail};
    enqueue(core, MESSAGE_TYPE_ERROR, &report, sizeof report);
}

static bool is_call(uint32_t type) {
    return type == MESSAGE_TYPE_ARM || type == MESSAGE_TYPE_PARAMS || type == MESSAGE_TYPE_RESET ||
           type == MESSAGE_TYPE_MISSION_LOAD || type == MESSAGE_TYPE_CONTROL_TARGET ||
           type == MESSAGE_TYPE_SENSOR_FRAME;
}

/* flight_update on `input`, timed on the cycle counter. Its time, in cycles. */
static uint32_t run(HilCore *core, const TickInput *input, float dt_s, FlightOutput *output) {
    HilCycles cycles = core->identity.cycles;
    uint32_t begin = cycles(core->identity.cycles_context);
    *output = flight_update(&core->flight, &core->params, &input->sensors, &core->target, dt_s);
    uint32_t spent = cycles(core->identity.cycles_context) - begin;

    HilCompute *compute = &core->compute;
    if (spent < compute->min) compute->min = spent;
    if (spent > compute->max) compute->max = spent;
    compute->sum += spent;
    compute->count++;
    core->updates++;
    core->last_tick = input->tick;
    return spent;
}

static SafetyRefusal hold(HilCore *core, const TickInput *input, uint32_t now_us) {
    if (!core->any_tick && input->tick <= core->last_received_tick) {
        return (SafetyRefusal){ERROR_TICK_ORDER, core->last_received_tick};
    }
    if (core->input_held && !core->input_used) core->skipped_inputs++;
    core->input = *input;
    core->input_held = true;
    core->input_used = false;
    core->input_at_us = now_us;
    core->last_received_tick = input->tick;
    core->any_tick = false;
    return (SafetyRefusal){0u, 0u};
}

static SafetyRefusal update(HilCore *core, const Frame *frame, uint32_t now_us) {
    /* The heartbeat may have lapsed since the last step: no update runs on it. */
    safety_step(&core->gate, now_us);
    bool lockstep = core->gate.mode == ARM_MODE_HIL_LOCKSTEP;
    if (!lockstep && core->gate.mode != ARM_MODE_HIL_REAL_TIME) return (SafetyRefusal){ERROR_NOT_ARMED, 0u};
    if (core->gap) return (SafetyRefusal){ERROR_SEQUENCE_GAP, core->gap_first_missing};
    TickInput input;
    memcpy(&input, frame->payload, sizeof input);
    if (!lockstep) return hold(core, &input, now_us);
    if (!core->any_tick && input.tick != core->last_tick + 1u) {
        return (SafetyRefusal){ERROR_TICK_ORDER, core->last_tick};
    }

    TickOutput answer = {.tick = input.tick};
    (void)run(core, &input, input.dt_s, &answer.output);
    core->any_tick = false;
    enqueue(core, MESSAGE_TYPE_FLIGHT_OUTPUT, &answer, sizeof answer);
    return (SafetyRefusal){0u, 0u};
}

/* `in_sequence`: the frame followed the host's last one, which only a RESET reads. */
static SafetyRefusal call(HilCore *core, const Frame *frame, bool in_sequence, uint32_t now_us) {
    switch (frame->type) {
    case MESSAGE_TYPE_ARM: {
        Arm arm;
        memcpy(&arm, frame->payload, sizeof arm);
        bool was_armed = core->gate.mode != 0u;
        SafetyRefusal refusal = safety_arm(&core->gate, arm.mode, now_us);
        /* An input held from an earlier run is no input for this one. */
        if (!was_armed) core->input_held = false;
        return refusal;
    }
    case MESSAGE_TYPE_PARAMS:
        memcpy(&core->params, frame->payload, sizeof core->params);
        return (SafetyRefusal){0u, 0u};
    case MESSAGE_TYPE_RESET:
        flight_reset(&core->flight);
        core->target = (ControlTarget){0};
        core->any_tick = true;
        core->input_held = false;
        /* Out of sequence, the frame lost just before it may have been this run's PARAMS. */
        if (in_sequence) core->gap = false;
        return (SafetyRefusal){0u, 0u};
    case MESSAGE_TYPE_MISSION_LOAD: {
        MissionLoad head;
        memcpy(&head, frame->payload, sizeof head);
        uint32_t count = (uint32_t)((frame->length - sizeof head) / sizeof(Waypoint));
        memcpy(core->mission, frame->payload + sizeof head, count * sizeof(Waypoint));
        /* The detail is the waypoint count: the core does not say which one it refused. */
        if (!flight_load_mission(&core->flight, core->mission, count, head.current)) {
            return (SafetyRefusal){ERROR_OUT_OF_RANGE, count};
        }
        return (SafetyRefusal){0u, 0u};
    }
    case MESSAGE_TYPE_CONTROL_TARGET:
        memcpy(&core->target, frame->payload, sizeof core->target);
        return (SafetyRefusal){0u, 0u};
    case MESSAGE_TYPE_SENSOR_FRAME:
        return update(core, frame, now_us);
    default:
        return (SafetyRefusal){ERROR_UNKNOWN_TYPE, frame->type};
    }
}

static void handle(HilCore *core, const Frame *frame, uint32_t now_us) {
    bool in_sequence = !core->host_seen || frame->sequence == core->host_sequence + 1u;
    if (!in_sequence) {
        core->sequence_gaps++;
        if (!core->gap) {
            core->gap = true;
            core->gap_first_missing = core->host_sequence + 1u;
        }
    }
    core->host_seen = true;
    core->host_sequence = frame->sequence;

    FrameMessageVerdict verdict = frame_check_message(frame->type, frame->length);
    if (verdict == FRAME_MESSAGE_WRONG_LENGTH) {
        refuse(core, frame->sequence, (SafetyRefusal){ERROR_WRONG_LENGTH, frame->length});
        return;
    }
    if (verdict != FRAME_MESSAGE_OK) {
        refuse(core, frame->sequence, (SafetyRefusal){ERROR_UNKNOWN_TYPE, frame->type});
        return;
    }
    if (frame->type == MESSAGE_TYPE_HEARTBEAT) {
        Heartbeat heartbeat;
        memcpy(&heartbeat, frame->payload, sizeof heartbeat);
        safety_heartbeat(&core->gate, heartbeat.contract_hash, now_us);
    } else if (frame->type == MESSAGE_TYPE_DISARM) {
        safety_disarm(&core->gate, DISARM_REASON_HOST);
    } else if (frame->type == MESSAGE_TYPE_HEADER_REQUEST) {
        core->copy_requested = true;
    } else if (!is_call(frame->type)) {
        refuse(core, frame->sequence, (SafetyRefusal){ERROR_UNKNOWN_TYPE, frame->type});
    } else if (!core->gate.contract_match) {
        refuse(core, frame->sequence, (SafetyRefusal){ERROR_CONTRACT, CONTRACT_HASH});
    } else {
        refuse(core, frame->sequence, call(core, frame, in_sequence, now_us));
    }
}

void hil_receive(HilCore *core, const uint8_t *bytes, size_t length, uint32_t now_us) {
    FrameResult result;
    for (size_t i = 0; i < length; i++) {
        (void)frame_parser_push(&core->parser, bytes[i]);
        while (frame_parser_next(&core->parser, &result)) {
            if (result.kind == FRAME_RESULT_FRAME) handle(core, &result.frame, now_us);
        }
    }
}

static void debounce(HilCore *core, bool down, uint32_t now_us) {
    if (down == core->button_down) {
        core->button_candidate = down;
        return;
    }
    if (down != core->button_candidate) {
        core->button_candidate = down;
        core->button_since_us = now_us;
        return;
    }
    if (now_us - core->button_since_us < HIL_BUTTON_DEBOUNCE_US) return;
    core->button_down = down;
    if (down) {
        core->button_presses++;
        safety_disarm(&core->gate, DISARM_REASON_BUTTON);
    }
}

static void queue_status(HilCore *core, uint32_t now_us) {
    DiagLoopReport loop = diag_loop_report(&core->loop);
    const FrameCounters *link = &core->parser.counters;
    uint32_t clock_hz = core->identity.info.clock_hz;
    const HilCompute *compute = &core->compute;
    uint32_t flags = 0u;
    if (safety_heartbeat_fresh(&core->gate, now_us)) flags |= HIL_FLAG_HEARTBEAT_FRESH;
    if (core->gate.contract_match) flags |= HIL_FLAG_CONTRACT_MATCH;
    if (core->gap) flags |= HIL_FLAG_SEQUENCE_GAP;
    HilStatus status = {
        .state = hil_state(core),
        .disarm_reason = core->gate.disarm_reason,
        .flags = flags,
        .uptime_ms = (uint32_t)(core->uptime_us / 1000u),
        .updates = core->updates,
        .last_tick = core->last_tick,
        .loop_steps = loop.steps,
        .period_min_ns = loop.period_min_ns,
        .period_max_ns = loop.period_max_ns,
        .period_mean_ns = loop.period_mean_ns,
        .busy_max_ns = loop.busy_max_ns,
        .overruns = loop.overruns,
        .stale_ticks = core->stale_ticks,
        .skipped_inputs = core->skipped_inputs,
        .frames_received = link->frames,
        .bad_crc = link->bad_crc,
        .skipped_bytes = link->skipped_bytes,
        .uart_overruns = core->uart_overruns,
        .sequence_gaps = core->sequence_gaps,
        .frames_dropped = core->frames_dropped,
        .button_presses = core->button_presses,
    };
    if (compute->count > 0u) {
        status.compute_min_ns = to_ns(compute->min, clock_hz);
        status.compute_mean_ns = to_ns(compute->sum / compute->count, clock_hz);
        status.compute_max_ns = to_ns(compute->max, clock_hz);
    }
    if (core->ages.count > 0u) {
        status.input_age_mean_us = (uint32_t)(core->ages.sum / core->ages.count);
        status.input_age_max_us = core->ages.max;
    }
    new_compute_window(&core->compute);
    core->ages = (HilAges){0};
    enqueue(core, MESSAGE_TYPE_HIL_STATUS, &status, sizeof status);
}

typedef struct {
    uint8_t *out;
    size_t length;
    size_t room;
    uint32_t now_us;
} Writer;

/* Whole or not at all, and a frame not written takes no sequence number, so a header copy stays
   contiguous. */
static bool write_frame(HilCore *core, Writer *writer, uint32_t type, const void *payload, size_t length) {
    size_t n = frame_encode(writer->out + writer->length, writer->room - writer->length, type, core->sequence,
                            writer->now_us, (const uint8_t *)payload, length);
    if (n == 0u) return false;
    writer->length += n;
    core->sequence++;
    return true;
}

static bool write_copy_frame(HilCore *core, Writer *writer) {
    uint32_t chunks = description_chunks(core);
    if (core->copy_next == 0u) {
        return write_frame(core, writer, MESSAGE_TYPE_LOG_START, &core->start, sizeof core->start);
    }
    if (core->copy_next > chunks) {
        return write_frame(core, writer, MESSAGE_TYPE_DEVICE_INFO, &core->identity.info, sizeof core->identity.info);
    }
    uint32_t offset = (core->copy_next - 1u) * FRAME_SCHEMA_CHUNK_MAX;
    uint32_t left = core->identity.description_length - offset;
    uint32_t length = left < FRAME_SCHEMA_CHUNK_MAX ? left : FRAME_SCHEMA_CHUNK_MAX;
    SchemaChunk head = {.offset = offset, .total_length = core->identity.description_length};
    memcpy(core->chunk, &head, sizeof head);
    memcpy(core->chunk + sizeof head, core->identity.description + offset, length);
    return write_frame(core, writer, MESSAGE_TYPE_SCHEMA, core->chunk, sizeof head + length);
}

static void write_pending(HilCore *core, Writer *writer) {
    while (core->pending_count > 0u) {
        HilPending *frame = &core->pending[core->pending_head];
        if (!write_frame(core, writer, frame->type, frame->payload, frame->length)) return;
        core->pending_head = (core->pending_head + 1u) % HIL_PENDING_CAPACITY;
        core->pending_count--;
    }
}

size_t hil_flush(HilCore *core, uint8_t *out, size_t capacity, uint32_t now_us) {
    Writer writer = {.out = out, .room = capacity, .now_us = now_us};
    if (!core->copying) write_pending(core, &writer);
    return writer.length;
}

/* A header copy goes one frame a step, since a whole one CRCs for longer than a step, and nothing is
   written between its frames. Armed, a copy would hold the run's outputs for its 110 ms on the
   line, so only HEADER_REQUEST starts one. */
static void write_due(HilCore *core, Writer *writer) {
    bool periodic = core->gate.mode == 0u && core->step % HIL_HEADER_EVERY_STEPS == 0u;
    if (!core->copying && (core->copy_requested || periodic)) {
        core->copying = true;
        core->copy_next = 0u;
        core->copy_requested = false;
    }
    if (core->copying) {
        if (write_copy_frame(core, writer) && ++core->copy_next > description_chunks(core) + 1u) core->copying = false;
        return;
    }
    write_pending(core, writer);
}

static bool led_on(const HilCore *core) {
    if (core->gate.mode != 0u) return true;
    return (core->uptime_us / HIL_BLINK_HALF_US) % 2u == 0u;
}

/* Real-time: the step's update, on the newest input, whether or not an earlier step used it. */
static void tick(HilCore *core, float dt_s, uint32_t now_us) {
    if (core->gate.mode != ARM_MODE_HIL_REAL_TIME || !core->input_held) return;
    if (core->input_used) core->stale_ticks++;
    core->input_used = true;
    uint32_t age = now_us - core->input_at_us;
    if (age > core->ages.max) core->ages.max = age;
    core->ages.sum += age;
    core->ages.count++;

    FlightOutput output;
    uint32_t spent = run(core, &core->input, dt_s, &output);
    HilTick report = {
        .step = core->step,
        .input_tick = core->input.tick,
        .input_age_us = age,
        .dt_s = dt_s,
        .compute_ns = to_ns(spent, core->identity.info.clock_hz),
        .motor_front_left = output.motor_front_left,
        .motor_front_right = output.motor_front_right,
        .motor_rear_right = output.motor_rear_right,
        .motor_rear_left = output.motor_rear_left,
        .flags = output.flags,
    };
    enqueue(core, MESSAGE_TYPE_HIL_TICK, &report, sizeof report);
}

void hil_step(HilCore *core, const HilStepIn *in, uint8_t *out, size_t capacity, HilStepOut *result) {
    if (core->clock_started) core->uptime_us += in->now_us - core->last_us;
    core->clock_started = true;
    core->last_us = in->now_us;
    /* The period on the board's own clock, as a flight's dt would be; the first step has none. */
    float dt_s = core->loop.started
                     ? (float)(in->start_cycles - core->loop.last_start) / (float)core->identity.info.clock_hz
                     : HIL_CONTROL_DT_S;
    diag_loop_begin(&core->loop, in->start_cycles, in->ticks);
    core->uart_overruns = in->uart_overruns;

    debounce(core, in->button_down, in->now_us);
    safety_step(&core->gate, in->now_us);
    tick(core, dt_s, in->now_us);
    if (core->step % HIL_STATUS_EVERY_STEPS == 0u) queue_status(core, in->now_us);

    Writer writer = {.out = out, .room = capacity, .now_us = in->now_us};
    write_due(core, &writer);

    *result = (HilStepOut){.led_on = led_on(core), .length = writer.length};
    core->step++;
}

void hil_step_end(HilCore *core, uint32_t end_cycles) {
    diag_loop_end(&core->loop, end_cycles);
}

void hil_busy(HilCore *core, uint32_t start_cycles, uint32_t end_cycles) {
    diag_loop_busy(&core->loop, start_cycles, end_cycles);
}
