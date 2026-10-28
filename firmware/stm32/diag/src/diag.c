#include "diag/diag.h"

#include <string.h>

_Static_assert(sizeof(DiagStatus) <= DIAG_PENDING_PAYLOAD_MAX, "DIAG_STATUS outgrew a pending frame");
_Static_assert(sizeof(ImuSample) <= DIAG_PENDING_PAYLOAD_MAX, "IMU_SAMPLE outgrew a pending frame");
_Static_assert(DIAG_STEP_BYTES_MAX >= FRAME_PARSER_CAPACITY, "a header copy's largest frame outgrew a step");

static uint32_t description_chunks(const DiagCore *core) {
    return (core->identity.description_length + FRAME_SCHEMA_CHUNK_MAX - 1u) / FRAME_SCHEMA_CHUNK_MAX;
}

void diag_init(DiagCore *core, const DiagIdentity *identity) {
    memset(core, 0, sizeof *core);
    core->identity = *identity;
    core->identity.info.loop_rate_hz = DIAG_LOOP_HZ;
    core->identity.info.servo_min_us = DIAG_SERVO_MIN_US;
    core->identity.info.servo_max_us = DIAG_SERVO_MAX_US;
    core->start = (LogStart){
        .format_version = LOG_FORMAT_VERSION,
        .contract_hash = CONTRACT_HASH,
        .core_id = identity->core_id,
        .source_id = identity->source_id,
        .session_id = identity->session_id,
        .platform = CORE_PLATFORM_STM32,
        .source = LOG_SOURCE_BENCH,
        .control_dt_s = DIAG_CONTROL_DT_S,
    };
    diag_safety_init(&core->safety, identity->info.reset_cause == RESET_CAUSE_WATCHDOG);
    diag_loop_init(&core->loop, identity->info.clock_hz);
    frame_parser_init(&core->parser);
    core->led_mode = LED_MODE_BLINK;
}

static bool is_imu(const DiagPending *frame) {
    return frame->type == MESSAGE_TYPE_IMU_SAMPLE;
}

static DiagPending *pending_at(DiagCore *core, uint32_t index) {
    return &core->pending[(core->pending_head + index) % DIAG_PENDING_CAPACITY];
}

static void pending_remove(DiagCore *core, uint32_t index) {
    for (uint32_t i = index; i + 1u < core->pending_count; i++) *pending_at(core, i) = *pending_at(core, i + 1u);
    core->pending_count--;
}

/* Queued in time order. A full queue makes room by dropping its oldest IMU sample; with none, the new
   frame is dropped, so the samples are always the first to go. */
static void enqueue(DiagCore *core, uint32_t type, const void *payload, size_t length) {
    if (core->pending_count == DIAG_PENDING_CAPACITY) {
        uint32_t imu = 0u;
        while (imu < core->pending_count && !is_imu(pending_at(core, imu))) imu++;
        core->frames_dropped++;
        if (imu == core->pending_count) return;
        pending_remove(core, imu);
    }
    DiagPending *frame = pending_at(core, core->pending_count);
    frame->type = (uint8_t)type;
    frame->length = (uint8_t)length;
    memcpy(frame->payload, payload, length);
    core->pending_count++;
}

static void refuse(DiagCore *core, uint32_t sequence, DiagRefusal refusal) {
    if (refusal.code == 0u) return;
    ErrorReport report = {.code = refusal.code, .sequence = sequence, .detail = refusal.detail};
    enqueue(core, MESSAGE_TYPE_ERROR, &report, sizeof report);
}

static bool is_command(uint32_t type) {
    return type == MESSAGE_TYPE_ARM || type == MESSAGE_TYPE_SERVO_SET || type == MESSAGE_TYPE_LED_SET ||
           type == MESSAGE_TYPE_IMU_STREAM || type == MESSAGE_TYPE_I2C_SCAN;
}

static bool valid_imu_rate(uint32_t rate_hz) {
    return rate_hz == 0u || rate_hz == 50u || rate_hz == 100u || rate_hz == 250u || rate_hz == 500u;
}

static DiagRefusal command(DiagCore *core, const Frame *frame, uint32_t now_us) {
    switch (frame->type) {
    case MESSAGE_TYPE_ARM: {
        Arm arm;
        memcpy(&arm, frame->payload, sizeof arm);
        return diag_safety_arm(&core->safety, arm.mode, now_us);
    }
    case MESSAGE_TYPE_SERVO_SET: {
        ServoSet servo;
        memcpy(&servo, frame->payload, sizeof servo);
        return diag_safety_servo(&core->safety, servo.channel, servo.pulse_us);
    }
    case MESSAGE_TYPE_LED_SET: {
        LedSet led;
        memcpy(&led, frame->payload, sizeof led);
        if (led.mode != LED_MODE_OFF && led.mode != LED_MODE_ON && led.mode != LED_MODE_BLINK) {
            return (DiagRefusal){ERROR_OUT_OF_RANGE, led.mode};
        }
        core->led_mode = led.mode;
        return (DiagRefusal){0u, 0u};
    }
    case MESSAGE_TYPE_IMU_STREAM: {
        ImuStream stream;
        memcpy(&stream, frame->payload, sizeof stream);
        if (!valid_imu_rate(stream.rate_hz)) return (DiagRefusal){ERROR_OUT_OF_RANGE, stream.rate_hz};
        core->imu_rate_hz = stream.rate_hz;
        return (DiagRefusal){0u, 0u};
    }
    default:
        core->scan_requested = true;
        return (DiagRefusal){0u, 0u};
    }
}

static void handle(DiagCore *core, const Frame *frame, uint32_t now_us) {
    if (core->host_seen && frame->sequence != core->host_sequence + 1u) core->sequence_gaps++;
    core->host_seen = true;
    core->host_sequence = frame->sequence;

    FrameMessageVerdict verdict = frame_check_message(frame->type, frame->length);
    if (verdict == FRAME_MESSAGE_WRONG_LENGTH) {
        refuse(core, frame->sequence, (DiagRefusal){ERROR_WRONG_LENGTH, frame->length});
        return;
    }
    if (verdict != FRAME_MESSAGE_OK) {
        refuse(core, frame->sequence, (DiagRefusal){ERROR_UNKNOWN_TYPE, frame->type});
        return;
    }
    if (frame->type == MESSAGE_TYPE_HEARTBEAT) {
        Heartbeat heartbeat;
        memcpy(&heartbeat, frame->payload, sizeof heartbeat);
        diag_safety_heartbeat(&core->safety, heartbeat.contract_hash, now_us);
    } else if (frame->type == MESSAGE_TYPE_DISARM) {
        diag_safety_disarm(&core->safety, DISARM_REASON_HOST);
    } else if (frame->type == MESSAGE_TYPE_HEADER_REQUEST) {
        core->copy_requested = true;
    } else if (!is_command(frame->type)) {
        refuse(core, frame->sequence, (DiagRefusal){ERROR_UNKNOWN_TYPE, frame->type});
    } else if (!core->safety.gate.contract_match) {
        refuse(core, frame->sequence, (DiagRefusal){ERROR_CONTRACT, CONTRACT_HASH});
    } else {
        refuse(core, frame->sequence, command(core, frame, now_us));
    }
}

void diag_receive(DiagCore *core, const uint8_t *bytes, size_t length, uint32_t now_us) {
    FrameResult result;
    for (size_t i = 0; i < length; i++) {
        (void)frame_parser_push(&core->parser, bytes[i]);
        while (frame_parser_next(&core->parser, &result)) {
            if (result.kind == FRAME_RESULT_FRAME) handle(core, &result.frame, now_us);
        }
    }
}

void diag_scan_done(DiagCore *core, const uint32_t answered[4], uint32_t who_am_i) {
    core->scan_requested = false;
    I2cScanResult scan = {answered[0], answered[1], answered[2], answered[3], who_am_i};
    enqueue(core, MESSAGE_TYPE_I2C_SCAN_RESULT, &scan, sizeof scan);
}

static void debounce(DiagCore *core, bool down, uint32_t now_us) {
    if (down == core->button_down) {
        core->button_candidate = down;
        return;
    }
    if (down != core->button_candidate) {
        core->button_candidate = down;
        core->button_since_us = now_us;
        return;
    }
    if (now_us - core->button_since_us < DIAG_BUTTON_DEBOUNCE_US) return;
    core->button_down = down;
    if (down) {
        core->button_presses++;
        diag_safety_disarm(&core->safety, DISARM_REASON_BUTTON);
    }
}

static bool led_on(const DiagCore *core) {
    if (core->led_mode == LED_MODE_BLINK) return (core->uptime_us / DIAG_BLINK_HALF_US) % 2u == 0u;
    return core->led_mode == LED_MODE_ON;
}

static void queue_status(DiagCore *core, uint32_t now_us) {
    DiagLoopReport loop = diag_loop_report(&core->loop);
    const FrameCounters *link = &core->parser.counters;
    uint32_t flags = 0u;
    if (diag_safety_heartbeat_fresh(&core->safety, now_us)) flags |= DIAG_FLAG_HEARTBEAT_FRESH;
    if (core->safety.gate.contract_match) flags |= DIAG_FLAG_CONTRACT_MATCH;
    if (core->imu_answering) flags |= DIAG_FLAG_IMU_ANSWERING;
    if (core->button_down) flags |= DIAG_FLAG_BUTTON_DOWN;
    if (led_on(core)) flags |= DIAG_FLAG_LED_ON;
    DiagStatus status = {
        .state = diag_safety_state(&core->safety),
        .disarm_reason = core->safety.gate.disarm_reason,
        .flags = flags,
        .uptime_ms = (uint32_t)(core->uptime_us / 1000u),
        .loop_steps = loop.steps,
        .period_min_ns = loop.period_min_ns,
        .period_max_ns = loop.period_max_ns,
        .period_mean_ns = loop.period_mean_ns,
        .busy_max_ns = loop.busy_max_ns,
        .overruns = loop.overruns,
        .frames_received = link->frames,
        .bad_crc = link->bad_crc,
        .skipped_bytes = link->skipped_bytes,
        .uart_overruns = core->uart_overruns,
        .sequence_gaps = core->sequence_gaps,
        .frames_dropped = core->frames_dropped,
        .button_presses = core->button_presses,
        .servo_pulse_us = core->safety.pulse_us,
        .i2c_errors = core->i2c_errors,
        .imu_rate_hz = core->imu_rate_hz,
    };
    enqueue(core, MESSAGE_TYPE_DIAG_STATUS, &status, sizeof status);
}

static void queue_imu(DiagCore *core, const DiagStepIn *in) {
    ImuSample sample = {.flags = IMU_SAMPLE_FLAG_READ_FAILED};
    if (in->imu_read) diag_mpu6050_convert(in->imu_raw, &sample);
    sample.step = core->step;
    enqueue(core, MESSAGE_TYPE_IMU_SAMPLE, &sample, sizeof sample);
}

typedef struct {
    uint8_t *out;
    size_t length;
    size_t room;
    uint32_t now_us;
} Writer;

/* Whole or not at all, and a frame not written takes no sequence number, so a header copy stays
   contiguous. */
static bool write_frame(DiagCore *core, Writer *writer, uint32_t type, const void *payload, size_t length) {
    size_t n = frame_encode(writer->out + writer->length, writer->room - writer->length, type, core->sequence,
                            writer->now_us, (const uint8_t *)payload, length);
    if (n == 0u) return false;
    writer->length += n;
    core->sequence++;
    return true;
}

static bool write_copy_frame(DiagCore *core, Writer *writer) {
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

/* A header copy goes one frame a step, since a whole one CRCs for longer than a step, and nothing is
   written between its frames; what falls due meanwhile waits behind it. */
static void write_due(DiagCore *core, Writer *writer) {
    if (!core->copying && (core->copy_requested || core->step % DIAG_HEADER_EVERY_STEPS == 0u)) {
        core->copying = true;
        core->copy_next = 0u;
        core->copy_requested = false;
    }
    if (core->copying) {
        if (write_copy_frame(core, writer) && ++core->copy_next > description_chunks(core) + 1u) core->copying = false;
        return;
    }
    uint32_t i = 0u;
    while (i < core->pending_count) {
        DiagPending *frame = pending_at(core, i);
        if (write_frame(core, writer, frame->type, frame->payload, frame->length)) {
            core->pending_head = (core->pending_head + 1u) % DIAG_PENDING_CAPACITY;
            core->pending_count--;
        } else if (is_imu(frame)) {
            core->frames_dropped++;
            pending_remove(core, i);
        } else {
            return;
        }
    }
}

void diag_step(DiagCore *core, const DiagStepIn *in, uint8_t *out, size_t capacity, DiagStepOut *result) {
    if (core->clock_started) core->uptime_us += in->now_us - core->last_us;
    core->clock_started = true;
    core->last_us = in->now_us;
    diag_loop_begin(&core->loop, in->start_cycles, in->ticks);
    core->uart_overruns = in->uart_overruns;
    core->i2c_errors = in->i2c_errors;
    core->imu_answering = in->imu_read;

    debounce(core, in->button_down, in->now_us);
    diag_safety_step(&core->safety, in->now_us);

    if (core->imu_rate_hz > 0u && core->step % (DIAG_LOOP_HZ / core->imu_rate_hz) == 0u) queue_imu(core, in);
    if (core->step % DIAG_STATUS_EVERY_STEPS == 0u) queue_status(core, in->now_us);

    Writer writer = {.out = out, .room = capacity < in->tx_room ? capacity : in->tx_room, .now_us = in->now_us};
    write_due(core, &writer);

    *result = (DiagStepOut){
        .servo_pulse_us = diag_safety_state(&core->safety) == BENCH_STATE_BENCH ? core->safety.pulse_us : 0u,
        .led_on = led_on(core),
        .scan_requested = core->scan_requested,
        .length = writer.length,
    };
    core->step++;
}

void diag_step_end(DiagCore *core, uint32_t end_cycles) {
    diag_loop_end(&core->loop, end_cycles);
}
