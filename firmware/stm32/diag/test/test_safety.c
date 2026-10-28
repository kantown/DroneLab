#include "bench.h"
#include "unity.h"

static Bench bench;

void setUp(void) {
    bench_init(&bench, RESET_CAUSE_POWER);
    bench_run(&bench, BENCH_COPY_FRAMES);
}

void tearDown(void) {}

static void arm_with_pulse(uint32_t pulse_us) {
    bench_heartbeat(&bench, CONTRACT_HASH);
    bench_arm(&bench);
    bench_servo(&bench, 0u, pulse_us);
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_BENCH, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(pulse_us, bench.out.servo_pulse_us);
}

static void test_boot_is_disarmed(void) {
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_BOOT, bench.core.safety.gate.disarm_reason);
    TEST_ASSERT_EQUAL_UINT32(0u, bench.out.servo_pulse_us);

    bench_init(&bench, RESET_CAUSE_WATCHDOG);
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_WATCHDOG_RESET, bench.core.safety.gate.disarm_reason);
    TEST_ASSERT_EQUAL_UINT32(0u, bench.out.servo_pulse_us);
}

static void test_arm_needs_a_fresh_matching_heartbeat(void) {
    DiagSafety safety;
    diag_safety_init(&safety, false);
    TEST_ASSERT_EQUAL_UINT32(ERROR_NO_HEARTBEAT, diag_safety_arm(&safety, ARM_MODE_BENCH, 0u).code);

    diag_safety_heartbeat(&safety, CONTRACT_HASH ^ 1u, 0u);
    TEST_ASSERT_EQUAL_UINT32(ERROR_NO_HEARTBEAT, diag_safety_arm(&safety, ARM_MODE_BENCH, 0u).code);

    diag_safety_heartbeat(&safety, CONTRACT_HASH, 1000u);
    diag_safety_heartbeat(&safety, CONTRACT_HASH ^ 1u, 2000u);
    TEST_ASSERT_EQUAL_UINT32(ERROR_NO_HEARTBEAT, diag_safety_arm(&safety, ARM_MODE_BENCH, 3000u).code);

    diag_safety_heartbeat(&safety, CONTRACT_HASH, 10000u);
    TEST_ASSERT_EQUAL_UINT32(ERROR_NO_HEARTBEAT,
                             diag_safety_arm(&safety, ARM_MODE_BENCH, 10000u + DIAG_HEARTBEAT_TIMEOUT_US + 1u).code);
    DiagRefusal mode = diag_safety_arm(&safety, 0u, 10000u);
    TEST_ASSERT_EQUAL_UINT32(ERROR_OUT_OF_RANGE, mode.code);
    TEST_ASSERT_EQUAL_UINT32(0u, mode.detail);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&safety));

    TEST_ASSERT_EQUAL_UINT32(0u, diag_safety_arm(&safety, ARM_MODE_BENCH, 10000u + DIAG_HEARTBEAT_TIMEOUT_US).code);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_BENCH, diag_safety_state(&safety));
    TEST_ASSERT_EQUAL_UINT32(0u, safety.pulse_us);
}

static void test_heartbeat_loss_turns_the_output_off_that_step_and_a_resumed_one_does_not_rearm(void) {
    arm_with_pulse(1500u);
    uint32_t matched_us = bench.now_us - BENCH_STEP_US;
    /* Another contract's heartbeats keep the link alive, not the bench. */
    while (bench.now_us - matched_us <= DIAG_HEARTBEAT_TIMEOUT_US) {
        if ((bench.now_us - matched_us) % 100000u == 0u) bench_heartbeat(&bench, CONTRACT_HASH ^ 1u);
        bench_step(&bench);
        TEST_ASSERT_EQUAL_UINT32(1500u, bench.out.servo_pulse_us);
    }
    bench.now_us = matched_us + DIAG_HEARTBEAT_TIMEOUT_US + 1u;
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(0u, bench.out.servo_pulse_us);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HEARTBEAT_LOST, bench.core.safety.gate.disarm_reason);

    bench_heartbeat(&bench, CONTRACT_HASH);
    bench_servo(&bench, 0u, 1500u);
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(ERROR_NOT_ARMED, bench_error(&bench).code);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(0u, bench.out.servo_pulse_us);

    /* Armed again, it drives nothing until a pulse is set. */
    bench_arm(&bench);
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_BENCH, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(0u, bench.out.servo_pulse_us);
}

static void test_a_lost_heartbeat_does_not_turn_fresh_again_when_the_clock_wraps(void) {
    DiagSafety safety;
    diag_safety_init(&safety, false);
    const uint32_t heard_us = 1000u;
    diag_safety_heartbeat(&safety, CONTRACT_HASH, heard_us);
    TEST_ASSERT_EQUAL_UINT32(0u, diag_safety_arm(&safety, ARM_MODE_BENCH, heard_us).code);

    /* The host goes quiet, and the loop runs on until the µs clock comes round past the heartbeat. */
    uint32_t now_us = heard_us;
    for (uint64_t elapsed = BENCH_STEP_US; elapsed <= (1ull << 32) + BENCH_STEP_US; elapsed += BENCH_STEP_US) {
        now_us = heard_us + (uint32_t)elapsed;
        diag_safety_step(&safety, now_us);
    }
    TEST_ASSERT_TRUE(now_us - heard_us <= DIAG_HEARTBEAT_TIMEOUT_US);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&safety));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HEARTBEAT_LOST, safety.gate.disarm_reason);
    TEST_ASSERT_FALSE(diag_safety_heartbeat_fresh(&safety, now_us));
    TEST_ASSERT_EQUAL_UINT32(ERROR_NO_HEARTBEAT, diag_safety_arm(&safety, ARM_MODE_BENCH, now_us).code);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&safety));
}

static void test_disarm_and_the_button_work_from_any_contract_and_so_does_header_request(void) {
    arm_with_pulse(1200u);
    bench_heartbeat(&bench, CONTRACT_HASH ^ 1u);
    bench.button_down = true;
    while (bench.core.button_presses == 0u) {
        TEST_ASSERT_EQUAL_UINT32(1200u, bench.out.servo_pulse_us);
        bench_step(&bench);
    }
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_BUTTON, bench.core.safety.gate.disarm_reason);
    TEST_ASSERT_EQUAL_UINT32(0u, bench.out.servo_pulse_us);
    bench.button_down = false;

    bench_send(&bench, MESSAGE_TYPE_DISARM, NULL, 0u);
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_BUTTON, bench.core.safety.gate.disarm_reason);
    TEST_ASSERT_NULL(bench_find(&bench, MESSAGE_TYPE_ERROR));

    arm_with_pulse(1500u);
    bench_heartbeat(&bench, CONTRACT_HASH ^ 1u);
    bench_send(&bench, MESSAGE_TYPE_DISARM, NULL, 0u);
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(DISARM_REASON_HOST, bench.core.safety.gate.disarm_reason);
    TEST_ASSERT_EQUAL_UINT32(0u, bench.out.servo_pulse_us);
    TEST_ASSERT_NULL(bench_find(&bench, MESSAGE_TYPE_ERROR));

    /* Arming again moves nothing until a pulse is set. */
    bench_heartbeat(&bench, CONTRACT_HASH);
    bench_arm(&bench);
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_BENCH, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(0u, bench.out.servo_pulse_us);

    bench_heartbeat(&bench, CONTRACT_HASH ^ 1u);
    bench_send(&bench, MESSAGE_TYPE_HEADER_REQUEST, NULL, 0u);
    bench_step(&bench);
    TEST_ASSERT_NOT_NULL(bench_find(&bench, MESSAGE_TYPE_LOG_START));
}

static void test_a_pulse_out_of_range_or_while_disarmed_is_refused_and_leaves_the_output(void) {
    bench_heartbeat(&bench, CONTRACT_HASH);
    uint32_t disarmed = bench_servo(&bench, 0u, 1500u);
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(ERROR_NOT_ARMED, bench_error(&bench).code);
    TEST_ASSERT_EQUAL_UINT32(disarmed, bench_error(&bench).sequence);
    TEST_ASSERT_EQUAL_UINT32(0u, bench.out.servo_pulse_us);

    arm_with_pulse(DIAG_SERVO_MIN_US);
    bench_servo(&bench, 0u, DIAG_SERVO_MAX_US);
    bench_step(&bench);
    TEST_ASSERT_EQUAL_UINT32(DIAG_SERVO_MAX_US, bench.out.servo_pulse_us);

    const uint32_t refused[][2] = {{0u, DIAG_SERVO_MIN_US - 1u}, {0u, DIAG_SERVO_MAX_US + 1u}, {1u, 1500u}};
    for (uint32_t i = 0; i < 3u; i++) {
        bench_heartbeat(&bench, CONTRACT_HASH);
        uint32_t sequence = bench_servo(&bench, refused[i][0], refused[i][1]);
        bench_step(&bench);
        ErrorReport error = bench_error(&bench);
        TEST_ASSERT_EQUAL_UINT32(ERROR_OUT_OF_RANGE, error.code);
        TEST_ASSERT_EQUAL_UINT32(sequence, error.sequence);
        TEST_ASSERT_EQUAL_UINT32(refused[i][0] != 0u ? refused[i][0] : refused[i][1], error.detail);
        TEST_ASSERT_EQUAL_UINT32(DIAG_SERVO_MAX_US, bench.out.servo_pulse_us);
    }
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_boot_is_disarmed);
    RUN_TEST(test_arm_needs_a_fresh_matching_heartbeat);
    RUN_TEST(test_heartbeat_loss_turns_the_output_off_that_step_and_a_resumed_one_does_not_rearm);
    RUN_TEST(test_a_lost_heartbeat_does_not_turn_fresh_again_when_the_clock_wraps);
    RUN_TEST(test_disarm_and_the_button_work_from_any_contract_and_so_does_header_request);
    RUN_TEST(test_a_pulse_out_of_range_or_while_disarmed_is_refused_and_leaves_the_output);
    return UNITY_END();
}
