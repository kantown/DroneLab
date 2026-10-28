#include "rig.h"
#include "unity.h"

#define DT_S 0.002f
#define G_M_S2 9.80665f

static Rig rig;

/* A one-sample alignment window, so the core flies from its first update. */
static const FlightParams gains = {
    .angle_kp = 4.0f,
    .tilt_rate_limit_rad_s = 3.0f,
    .roll_rate = {.kp = 0.1f, .ki = 0.5f, .kd = 0.002f, .i_limit = 0.2f, .out_limit = 0.4f},
    .pitch_rate = {.kp = 0.12f, .ki = 0.6f, .kd = 0.003f, .i_limit = 0.2f, .out_limit = 0.4f},
    .yaw_rate = {.kp = 0.2f, .ki = 0.1f, .kd = 0.001f, .i_limit = 0.1f, .out_limit = 0.3f},
    .attitude = {.bias_limit_rad_s = 1.0f, .align_samples = 1, .align_accel_spread_m_s2 = 0.5f,
                 .align_gyro_spread_rad_s = 0.05f, .align_timeout_s = 1.0f, .mag_timeout_s = 1e9f},
};
static const ControlTarget hover = {.roll_rad = 0.1f, .throttle = 0.5f};
static const SensorFrame turning = {.gyro_rad_s = {0.2f, -0.1f, 0.05f}, .accel_m_s2 = {0.0f, 0.0f, -G_M_S2}};
static const SensorFrame level = {.accel_m_s2 = {0.0f, 0.0f, -G_M_S2}};

/* The same calls on a native core, which the board's answers must equal. */
typedef struct {
    FlightState state;
    FlightParams params;
    ControlTarget target;
} Native;

static Native native;

void setUp(void) {
    rig_init(&rig, RESET_CAUSE_POWER);
    rig_run(&rig, RIG_COPY_FRAMES);
    memset(&native, 0, sizeof native);
    flight_reset(&native.state);
}

void tearDown(void) {}

static FlightOutput native_update(void) {
    return flight_update(&native.state, &native.params, &turning, &native.target, DT_S);
}

static void arm_as(ArmMode mode, HilState state) {
    rig_heartbeat(&rig, CONTRACT_HASH);
    rig_arm(&rig, mode);
    TEST_ASSERT_EQUAL_UINT32(0u, rig_error(&rig).code);
    TEST_ASSERT_EQUAL_UINT32(state, hil_state(&rig.core));
}

static void arm(void) {
    arm_as(ARM_MODE_HIL_LOCKSTEP, HIL_STATE_LOCKSTEP);
}

static void take_gains(void) {
    rig_heartbeat(&rig, CONTRACT_HASH);
    rig_params(&rig, &gains);
    TEST_ASSERT_EQUAL_UINT32(0u, rig_error(&rig).code);
    native.params = gains;
}

/* Armed, with the gains taken on both cores. */
static void fly(void) {
    take_gains();
    arm();
}

static void fly_real_time(void) {
    take_gains();
    arm_as(ARM_MODE_HIL_REAL_TIME, HIL_STATE_REAL_TIME);
}

/* The real-time update of the rig's next step, which must be there. */
static HilTick real_time_step(void) {
    HilTick tick;
    rig_step(&rig);
    TEST_ASSERT_NOT_NULL(rig_tick(&rig, &tick));
    return tick;
}

/* The board's answer to a SENSOR_FRAME, which must be there. */
static TickOutput update(uint32_t tick) {
    TickOutput answer;
    rig_sensors(&rig, tick, DT_S, &turning);
    TEST_ASSERT_EQUAL_UINT32(0u, rig_error(&rig).code);
    TEST_ASSERT_NOT_NULL(rig_output(&rig, &answer));
    TEST_ASSERT_EQUAL_UINT32(tick, answer.tick);
    return answer;
}

static void assert_native(FlightOutput expected, const TickOutput *answer) {
    TEST_ASSERT_EQUAL_MEMORY(&expected, &answer->output, sizeof expected);
}

static void assert_refused(uint32_t sequence, ErrorCode code, uint32_t detail) {
    ErrorReport error = rig_error(&rig);
    TEST_ASSERT_EQUAL_UINT32(code, error.code);
    TEST_ASSERT_EQUAL_UINT32(sequence, error.sequence);
    TEST_ASSERT_EQUAL_UINT32(detail, error.detail);
    TEST_ASSERT_NULL(rig_find(&rig, MESSAGE_TYPE_FLIGHT_OUTPUT));
}

static HilStatus next_status(void) {
    HilStatus status = {0};
    for (uint32_t i = 0; i < HIL_STATUS_EVERY_STEPS; i++) {
        rig_step(&rig);
        const RigFrame *frame = rig_find(&rig, MESSAGE_TYPE_HIL_STATUS);
        if (frame == NULL) continue;
        TEST_ASSERT_EQUAL_UINT32(0u, (rig.core.step - 1u) % HIL_STATUS_EVERY_STEPS);
        memcpy(&status, frame->payload, sizeof status);
        return status;
    }
    TEST_FAIL_MESSAGE("no HIL_STATUS in a status period");
    return status;
}

static void test_boot_is_disarmed(void) {
    TEST_ASSERT_EQUAL_UINT32(HIL_STATE_DISARMED, hil_state(&rig.core));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_BOOT, rig.core.gate.disarm_reason);
    rig_init(&rig, RESET_CAUSE_WATCHDOG);
    TEST_ASSERT_EQUAL_UINT32(HIL_STATE_DISARMED, hil_state(&rig.core));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_WATCHDOG_RESET, rig.core.gate.disarm_reason);
}

static void test_arm_takes_only_hil_modes_and_only_with_a_fresh_matching_heartbeat(void) {
    uint32_t sequence = rig_arm(&rig, ARM_MODE_HIL_LOCKSTEP);
    assert_refused(sequence, ERROR_CONTRACT, CONTRACT_HASH);
    rig_heartbeat(&rig, CONTRACT_HASH);
    rig.now_us += SAFETY_HEARTBEAT_TIMEOUT_US + 1u;
    sequence = rig_arm(&rig, ARM_MODE_HIL_LOCKSTEP);
    assert_refused(sequence, ERROR_NO_HEARTBEAT, 0u);

    rig_heartbeat(&rig, CONTRACT_HASH);
    const ArmMode refused[] = {ARM_MODE_BENCH, 0u};
    for (uint32_t i = 0; i < 2u; i++) {
        sequence = rig_arm(&rig, refused[i]);
        assert_refused(sequence, ERROR_OUT_OF_RANGE, refused[i]);
        TEST_ASSERT_EQUAL_UINT32(HIL_STATE_DISARMED, hil_state(&rig.core));
    }
    arm();
}

static void test_heartbeat_loss_disarms_refuses_later_updates_and_does_not_rearm(void) {
    fly();
    update(0u);
    /* Lost by the time the frame comes, though no step has run since. */
    rig.now_us += SAFETY_HEARTBEAT_TIMEOUT_US + 1u;
    uint32_t sequence = rig_sensors(&rig, 1u, DT_S, &turning);
    assert_refused(sequence, ERROR_NOT_ARMED, 0u);
    TEST_ASSERT_EQUAL_UINT32(HIL_STATE_DISARMED, hil_state(&rig.core));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HEARTBEAT_LOST, rig.core.gate.disarm_reason);

    rig_heartbeat(&rig, CONTRACT_HASH);
    rig_step(&rig);
    sequence = rig_sensors(&rig, 1u, DT_S, &turning);
    assert_refused(sequence, ERROR_NOT_ARMED, 0u);
    TEST_ASSERT_EQUAL_UINT32(HIL_STATE_DISARMED, hil_state(&rig.core));
}

static void test_disarm_and_the_button_disarm_under_any_contract(void) {
    arm();
    rig_heartbeat(&rig, CONTRACT_HASH ^ 1u);
    rig_send(&rig, MESSAGE_TYPE_DISARM, NULL, 0u);
    TEST_ASSERT_EQUAL_UINT32(0u, rig_error(&rig).code);
    TEST_ASSERT_EQUAL_UINT32(HIL_STATE_DISARMED, hil_state(&rig.core));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HOST, rig.core.gate.disarm_reason);

    arm();
    rig_heartbeat(&rig, CONTRACT_HASH ^ 1u);
    rig.button_down = true;
    while (rig.core.button_presses == 0u) {
        TEST_ASSERT_EQUAL_UINT32(HIL_STATE_LOCKSTEP, hil_state(&rig.core));
        rig_step(&rig);
    }
    TEST_ASSERT_EQUAL_UINT32(HIL_STATE_DISARMED, hil_state(&rig.core));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_BUTTON, rig.core.gate.disarm_reason);
}

static void test_the_calls_reach_the_core_in_order_and_are_taken_while_disarmed(void) {
    FlightParams other = gains;
    other.roll_rate.kp = 0.3f;
    const Waypoint mission[] = {{1 << 28, 0, 10.0f}, {1 << 28, 1000, 12.0f}};
    rig_heartbeat(&rig, CONTRACT_HASH);
    rig_params(&rig, &other);
    rig_params(&rig, &gains);
    rig_mission(&rig, mission, 2u, 1u);
    rig_target(&rig, &hover);
    TEST_ASSERT_EQUAL_UINT32(0u, rig_error(&rig).code);
    uint32_t sequence = rig_sensors(&rig, 7u, DT_S, &turning);
    assert_refused(sequence, ERROR_NOT_ARMED, 0u);

    native.params = gains;
    native.target = hover;
    TEST_ASSERT_TRUE(flight_load_mission(&native.state, mission, 2u, 1u));
    arm();
    TickOutput answer = update(7u);
    assert_native(native_update(), &answer);
    TEST_ASSERT_EQUAL_UINT32(1u, answer.output.mission_index);

    rig_params(&rig, &other);
    FlightState before = native.state;
    FlightOutput with_gains = flight_update(&before, &gains, &turning, &native.target, DT_S);
    native.params = other;
    FlightOutput expected = native_update();
    TEST_ASSERT_TRUE(with_gains.motor_front_left != expected.motor_front_left);
    answer = update(8u);
    assert_native(expected, &answer);
}

static void test_reset_zeroes_the_held_target_and_so_does_boot(void) {
    fly();
    TickOutput answer = update(0u);
    assert_native(native_update(), &answer);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, answer.output.collective);

    rig_target(&rig, &hover);
    native.target = hover;
    answer = update(1u);
    assert_native(native_update(), &answer);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, answer.output.collective);

    rig_reset(&rig);
    flight_reset(&native.state);
    native.target = (ControlTarget){0};
    answer = update(40u);
    assert_native(native_update(), &answer);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, answer.output.collective);
}

static void test_a_refused_mission_answers_out_of_range(void) {
    const Waypoint mission[] = {{1 << 28, 0, 10.0f}, {(1 << 30) + 1, 0, 10.0f}, {0, 0, 5.0f}};
    rig_heartbeat(&rig, CONTRACT_HASH);
    uint32_t sequence = rig_mission(&rig, mission, 3u, 0u);
    assert_refused(sequence, ERROR_OUT_OF_RANGE, 3u);
}

static void test_an_unknown_type_or_a_wrong_length_answers_error_and_runs_no_update(void) {
    fly();
    uint8_t payload[sizeof(TickInput)] = {0};
    const struct {
        uint32_t type;
        uint32_t length;
        ErrorCode code;
        uint32_t detail;
    } refused[] = {
        {0x7Fu, 0u, ERROR_UNKNOWN_TYPE, 0x7Fu},
        {MESSAGE_TYPE_PARAMETER_GET, 4u, ERROR_UNKNOWN_TYPE, MESSAGE_TYPE_PARAMETER_GET},
        /* The diagnostics firmware's command, at its own length. */
        {MESSAGE_TYPE_SERVO_SET, sizeof(ServoSet), ERROR_UNKNOWN_TYPE, MESSAGE_TYPE_SERVO_SET},
        {MESSAGE_TYPE_FLIGHT_OUTPUT, sizeof(TickInput), ERROR_WRONG_LENGTH, sizeof(TickInput)},
        {MESSAGE_TYPE_SENSOR_FRAME, sizeof(TickInput) - 1u, ERROR_WRONG_LENGTH, sizeof(TickInput) - 1u},
        {MESSAGE_TYPE_HEARTBEAT, 3u, ERROR_WRONG_LENGTH, 3u},
    };
    for (uint32_t i = 0; i < sizeof refused / sizeof refused[0]; i++) {
        uint32_t sequence = rig_send_raw(&rig, refused[i].type, payload, refused[i].length);
        assert_refused(sequence, refused[i].code, refused[i].detail);
    }
    TEST_ASSERT_EQUAL_UINT32(0u, rig.core.updates);
    update(0u);
}

static void test_a_tick_out_of_order_is_refused(void) {
    fly();
    update(3u);
    uint32_t sequence = rig_sensors(&rig, 5u, DT_S, &turning);
    assert_refused(sequence, ERROR_TICK_ORDER, 3u);
    sequence = rig_sensors(&rig, 3u, DT_S, &turning);
    assert_refused(sequence, ERROR_TICK_ORDER, 3u);
    update(4u);
}

static void test_after_a_gap_updates_are_refused_until_a_reset_in_sequence(void) {
    fly();
    update(0u);
    uint32_t lost = rig_lose(&rig);
    uint32_t sequence = rig_sensors(&rig, 1u, DT_S, &turning);
    assert_refused(sequence, ERROR_SEQUENCE_GAP, lost);
    rig_target(&rig, &hover);
    rig_lose(&rig);
    sequence = rig_sensors(&rig, 1u, DT_S, &turning);
    assert_refused(sequence, ERROR_SEQUENCE_GAP, lost);
    TEST_ASSERT_BITS_HIGH(HIL_FLAG_SEQUENCE_GAP, next_status().flags);

    rig_reset(&rig);
    update(0u);
}

static void test_a_reset_that_comes_after_a_lost_frame_does_not_clear_the_gap(void) {
    fly();
    update(0u);
    uint32_t lost = rig_lose(&rig);
    rig_reset(&rig);
    uint32_t sequence = rig_sensors(&rig, 0u, DT_S, &turning);
    assert_refused(sequence, ERROR_SEQUENCE_GAP, lost);

    rig_params(&rig, &gains);
    rig_reset(&rig);
    TEST_ASSERT_EQUAL_UINT32(0u, rig_error(&rig).code);
    update(0u);
}

static void test_a_header_copy_names_stm32_and_hil_and_its_device_info_the_hil_capability(void) {
    rig_init(&rig, RESET_CAUSE_POWER);
    uint32_t types[RIG_COPY_FRAMES];
    uint8_t description[RIG_DESCRIPTION_LENGTH];
    LogStart start = {0};
    DeviceInfo info = {0};
    for (uint32_t i = 0; i < RIG_COPY_FRAMES; i++) {
        rig_step(&rig);
        TEST_ASSERT_EQUAL_UINT32(1u, rig.frame_count);
        const RigFrame *frame = &rig.frames[0];
        TEST_ASSERT_EQUAL_UINT32(i, frame->sequence);
        types[i] = frame->type;
        if (frame->type == MESSAGE_TYPE_LOG_START) memcpy(&start, frame->payload, sizeof start);
        if (frame->type == MESSAGE_TYPE_DEVICE_INFO) memcpy(&info, frame->payload, sizeof info);
        if (frame->type == MESSAGE_TYPE_SCHEMA) {
            SchemaChunk head;
            memcpy(&head, frame->payload, sizeof head);
            memcpy(description + head.offset, frame->payload + sizeof head, frame->length - sizeof head);
        }
    }
    const uint32_t expected[] = {MESSAGE_TYPE_LOG_START, MESSAGE_TYPE_SCHEMA, MESSAGE_TYPE_SCHEMA, MESSAGE_TYPE_SCHEMA,
                                 MESSAGE_TYPE_DEVICE_INFO};
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected, types, RIG_COPY_FRAMES);
    TEST_ASSERT_EQUAL_UINT32(CORE_PLATFORM_STM32, start.platform);
    TEST_ASSERT_EQUAL_UINT32(LOG_SOURCE_HIL, start.source);
    TEST_ASSERT_EQUAL_UINT32(CONTRACT_HASH, start.contract_hash);
    TEST_ASSERT_EQUAL_UINT32(RIG_SESSION_ID, start.session_id);
    TEST_ASSERT_EQUAL_MEMORY(rig.description, description, RIG_DESCRIPTION_LENGTH);
    TEST_ASSERT_EQUAL_UINT32(DEVICE_CAPABILITY_BUTTON | DEVICE_CAPABILITY_HIL, info.capabilities);
    TEST_ASSERT_EQUAL_UINT32(HIL_LOOP_HZ, info.loop_rate_hz);
    TEST_ASSERT_EQUAL_UINT32(0u, info.servo_min_us);
    TEST_ASSERT_EQUAL_UINT32(0u, info.servo_max_us);
}

static void test_armed_a_header_copy_comes_only_on_header_request(void) {
    arm();
    uint32_t copies = 0u;
    for (uint32_t step = 0; step <= HIL_HEADER_EVERY_STEPS; step++) {
        if (step % 50u == 0u) rig_heartbeat(&rig, CONTRACT_HASH);
        rig_step(&rig);
        if (rig_find(&rig, MESSAGE_TYPE_LOG_START) != NULL) copies++;
    }
    TEST_ASSERT_EQUAL_UINT32(HIL_STATE_LOCKSTEP, hil_state(&rig.core));
    TEST_ASSERT_EQUAL_UINT32(0u, copies);

    rig_send(&rig, MESSAGE_TYPE_HEADER_REQUEST, NULL, 0u);
    rig_step(&rig);
    TEST_ASSERT_NOT_NULL(rig_find(&rig, MESSAGE_TYPE_LOG_START));
}

static void test_an_output_waits_for_a_header_copy_on_the_wire(void) {
    fly();
    rig_send(&rig, MESSAGE_TYPE_HEADER_REQUEST, NULL, 0u);
    rig_step(&rig);
    TEST_ASSERT_EQUAL_UINT32(1u, rig.frame_count);
    TEST_ASSERT_EQUAL_UINT32(MESSAGE_TYPE_LOG_START, rig.frames[0].type);
    uint32_t first = rig.frames[0].sequence;
    rig_sensors(&rig, 0u, DT_S, &turning);
    TEST_ASSERT_EQUAL_UINT32(0u, rig.frame_count);
    for (uint32_t i = 1; i < RIG_COPY_FRAMES; i++) {
        rig_step(&rig);
        TEST_ASSERT_EQUAL_UINT32(1u, rig.frame_count);
        TEST_ASSERT_EQUAL_UINT32(first + i, rig.frames[0].sequence);
    }
    rig_step(&rig);
    TickOutput answer;
    TEST_ASSERT_NOT_NULL(rig_output(&rig, &answer));
    TEST_ASSERT_EQUAL_UINT32(0u, answer.tick);
}

static void test_the_status_comes_at_10_hz_with_the_compute_times(void) {
    fly();
    next_status();
    /* 10, 30 and 20 µs at 100 MHz. */
    const uint32_t cycles[] = {1000u, 3000u, 2000u};
    for (uint32_t i = 0; i < 3u; i++) {
        rig.update_cycles = cycles[i];
        update(i);
    }
    HilStatus status = next_status();
    TEST_ASSERT_EQUAL_UINT32(HIL_STATE_LOCKSTEP, status.state);
    TEST_ASSERT_EQUAL_UINT32(HIL_FLAG_HEARTBEAT_FRESH | HIL_FLAG_CONTRACT_MATCH, status.flags);
    TEST_ASSERT_EQUAL_UINT32(3u, status.updates);
    TEST_ASSERT_EQUAL_UINT32(2u, status.last_tick);
    TEST_ASSERT_EQUAL_UINT32(10000u, status.compute_min_ns);
    TEST_ASSERT_EQUAL_UINT32(20000u, status.compute_mean_ns);
    TEST_ASSERT_EQUAL_UINT32(30000u, status.compute_max_ns);

    HilStatus later = next_status();
    TEST_ASSERT_EQUAL_UINT32(HIL_STATUS_EVERY_STEPS, later.loop_steps - status.loop_steps);
    TEST_ASSERT_EQUAL_UINT32(0u, later.compute_max_ns);
}

static void test_a_real_time_step_updates_on_the_newest_input_with_its_age_and_the_measured_period(void) {
    fly_real_time();
    rig.update_cycles = 1000u;
    rig_sensors(&rig, 3u, DT_S, &level);
    rig.now_us += 500u;
    rig_sensors(&rig, 4u, DT_S, &turning);
    TEST_ASSERT_EQUAL_UINT32(0u, rig.frame_count);
    rig.now_us += 700u;
    /* The last step began a step and the 1.2 ms above ago. */
    float dt_s = (float)((RIG_STEP_US + 1200u) * (RIG_CLOCK_HZ / 1000000u)) / (float)RIG_CLOCK_HZ;
    uint32_t step = rig.core.step;

    HilTick tick = real_time_step();
    FlightOutput expected = flight_update(&native.state, &native.params, &turning, &native.target, dt_s);
    TEST_ASSERT_EQUAL_UINT32(step, tick.step);
    TEST_ASSERT_EQUAL_UINT32(4u, tick.input_tick);
    TEST_ASSERT_EQUAL_UINT32(700u, tick.input_age_us);
    TEST_ASSERT_EQUAL_MEMORY(&dt_s, &tick.dt_s, sizeof dt_s);
    TEST_ASSERT_EQUAL_UINT32(10000u, tick.compute_ns);
    TEST_ASSERT_EQUAL_MEMORY(&expected.motor_front_left, &tick.motor_front_left, 4u * sizeof(float));
    TEST_ASSERT_EQUAL_UINT32(expected.flags, tick.flags);
    TEST_ASSERT_NULL(rig_find(&rig, MESSAGE_TYPE_FLIGHT_OUTPUT));

    uint32_t sequence = rig_sensors(&rig, 4u, DT_S, &turning);
    assert_refused(sequence, ERROR_TICK_ORDER, 4u);
}

static void test_real_time_counts_stale_ticks_skipped_inputs_and_the_inputs_ages(void) {
    fly_real_time();
    rig_sensors(&rig, 0u, DT_S, &turning);
    rig.now_us += 400u;
    TEST_ASSERT_EQUAL_UINT32(0u, real_time_step().input_tick);
    TEST_ASSERT_EQUAL_UINT32(0u, real_time_step().input_tick);
    rig_sensors(&rig, 1u, DT_S, &turning);
    rig.now_us += 100u;
    rig_sensors(&rig, 2u, DT_S, &turning);
    rig.now_us += 300u;
    TEST_ASSERT_EQUAL_UINT32(2u, real_time_step().input_tick);
    rig_send(&rig, MESSAGE_TYPE_DISARM, NULL, 0u);

    HilStatus status = next_status();
    TEST_ASSERT_EQUAL_UINT32(1u, status.stale_ticks);
    TEST_ASSERT_EQUAL_UINT32(1u, status.skipped_inputs);
    TEST_ASSERT_EQUAL_UINT32((400u + 400u + RIG_STEP_US + 300u) / 3u, status.input_age_mean_us);
    TEST_ASSERT_EQUAL_UINT32(400u + RIG_STEP_US, status.input_age_max_us);
}

static void test_real_time_runs_no_update_without_an_input_nor_after_a_reset(void) {
    fly_real_time();
    rig_run(&rig, 3u);
    TEST_ASSERT_EQUAL_UINT32(0u, rig.core.updates);
    rig_sensors(&rig, 0u, DT_S, &turning);
    real_time_step();
    rig_reset(&rig);
    rig_step(&rig);
    TEST_ASSERT_NULL(rig_find(&rig, MESSAGE_TYPE_HIL_TICK));
    TEST_ASSERT_EQUAL_UINT32(1u, rig.core.updates);
}

static void test_a_real_time_arm_drops_the_input_of_the_run_before(void) {
    fly_real_time();
    rig_sensors(&rig, 0u, DT_S, &turning);
    real_time_step();
    rig_send(&rig, MESSAGE_TYPE_DISARM, NULL, 0u);
    arm_as(ARM_MODE_HIL_REAL_TIME, HIL_STATE_REAL_TIME);
    rig_step(&rig);
    TEST_ASSERT_NULL(rig_find(&rig, MESSAGE_TYPE_HIL_TICK));
    TEST_ASSERT_EQUAL_UINT32(1u, rig.core.updates);
}

static void test_in_real_time_after_a_gap_inputs_are_refused_until_a_reset_in_sequence(void) {
    fly_real_time();
    rig_sensors(&rig, 0u, DT_S, &turning);
    uint32_t lost = rig_lose(&rig);
    uint32_t sequence = rig_sensors(&rig, 1u, DT_S, &turning);
    assert_refused(sequence, ERROR_SEQUENCE_GAP, lost);
    TEST_ASSERT_EQUAL_UINT32(0u, real_time_step().input_tick);

    rig_reset(&rig);
    rig_sensors(&rig, 5u, DT_S, &turning);
    TEST_ASSERT_EQUAL_UINT32(0u, rig_error(&rig).code);
    TEST_ASSERT_EQUAL_UINT32(5u, real_time_step().input_tick);
}

static void test_a_heartbeat_loss_stops_real_time_updates_in_the_step_it_is_found(void) {
    fly_real_time();
    uint32_t beat_us = rig.now_us;
    rig_sensors(&rig, 0u, DT_S, &turning);
    real_time_step();
    rig.now_us = beat_us + SAFETY_HEARTBEAT_TIMEOUT_US + 1u;
    rig_step(&rig);
    TEST_ASSERT_NULL(rig_find(&rig, MESSAGE_TYPE_HIL_TICK));
    TEST_ASSERT_EQUAL_UINT32(HIL_STATE_DISARMED, hil_state(&rig.core));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HEARTBEAT_LOST, rig.core.gate.disarm_reason);
    TEST_ASSERT_EQUAL_UINT32(1u, rig.core.updates);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_boot_is_disarmed);
    RUN_TEST(test_arm_takes_only_hil_modes_and_only_with_a_fresh_matching_heartbeat);
    RUN_TEST(test_heartbeat_loss_disarms_refuses_later_updates_and_does_not_rearm);
    RUN_TEST(test_disarm_and_the_button_disarm_under_any_contract);
    RUN_TEST(test_the_calls_reach_the_core_in_order_and_are_taken_while_disarmed);
    RUN_TEST(test_reset_zeroes_the_held_target_and_so_does_boot);
    RUN_TEST(test_a_refused_mission_answers_out_of_range);
    RUN_TEST(test_an_unknown_type_or_a_wrong_length_answers_error_and_runs_no_update);
    RUN_TEST(test_a_tick_out_of_order_is_refused);
    RUN_TEST(test_after_a_gap_updates_are_refused_until_a_reset_in_sequence);
    RUN_TEST(test_a_reset_that_comes_after_a_lost_frame_does_not_clear_the_gap);
    RUN_TEST(test_a_header_copy_names_stm32_and_hil_and_its_device_info_the_hil_capability);
    RUN_TEST(test_armed_a_header_copy_comes_only_on_header_request);
    RUN_TEST(test_an_output_waits_for_a_header_copy_on_the_wire);
    RUN_TEST(test_the_status_comes_at_10_hz_with_the_compute_times);
    RUN_TEST(test_a_real_time_step_updates_on_the_newest_input_with_its_age_and_the_measured_period);
    RUN_TEST(test_real_time_counts_stale_ticks_skipped_inputs_and_the_inputs_ages);
    RUN_TEST(test_real_time_runs_no_update_without_an_input_nor_after_a_reset);
    RUN_TEST(test_a_real_time_arm_drops_the_input_of_the_run_before);
    RUN_TEST(test_in_real_time_after_a_gap_inputs_are_refused_until_a_reset_in_sequence);
    RUN_TEST(test_a_heartbeat_loss_stops_real_time_updates_in_the_step_it_is_found);
    return UNITY_END();
}
