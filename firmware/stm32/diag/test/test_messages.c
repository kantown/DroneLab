#include "bench.h"
#include "unity.h"

static Bench bench;

void setUp(void) {
    bench_init(&bench, RESET_CAUSE_POWER);
    bench_run(&bench, BENCH_COPY_FRAMES);
}

void tearDown(void) {}

static void expect_error(uint32_t sequence, ErrorCode code, uint32_t detail) {
    bench_step(&bench);
    ErrorReport error = bench_error(&bench);
    TEST_ASSERT_EQUAL_UINT32(code, error.code);
    TEST_ASSERT_EQUAL_UINT32(sequence, error.sequence);
    TEST_ASSERT_EQUAL_UINT32(detail, error.detail);
}

static void test_an_unknown_type_or_wrong_length_answers_error_with_the_frames_sequence(void) {
    bench_heartbeat(&bench, CONTRACT_HASH);
    bench.host_sequence = 41u;
    uint8_t payload[sizeof(DiagStatus)] = {0};

    expect_error(bench_send(&bench, 0x7Fu, NULL, 0u), ERROR_UNKNOWN_TYPE, 0x7Fu);
    expect_error(bench_send(&bench, MESSAGE_TYPE_PARAMETER_GET, payload, 4u), ERROR_UNKNOWN_TYPE,
                 MESSAGE_TYPE_PARAMETER_GET);
    expect_error(bench_send(&bench, MESSAGE_TYPE_DIAG_STATUS, payload, sizeof payload), ERROR_UNKNOWN_TYPE,
                 MESSAGE_TYPE_DIAG_STATUS);
    expect_error(bench_send(&bench, MESSAGE_TYPE_HEARTBEAT, payload, 3u), ERROR_WRONG_LENGTH, 3u);
    expect_error(bench_send(&bench, MESSAGE_TYPE_DISARM, payload, 1u), ERROR_WRONG_LENGTH, 1u);
}

static void test_a_command_under_a_mismatched_contract_is_refused(void) {
    LedSet led = {.mode = LED_MODE_OFF};
    expect_error(bench_send(&bench, MESSAGE_TYPE_LED_SET, &led, sizeof led), ERROR_CONTRACT, CONTRACT_HASH);
    TEST_ASSERT_EQUAL_UINT32(LED_MODE_BLINK, bench.core.led_mode);

    bench_heartbeat(&bench, CONTRACT_HASH ^ 1u);
    expect_error(bench_arm(&bench), ERROR_CONTRACT, CONTRACT_HASH);
    expect_error(bench_imu_stream(&bench, 100u), ERROR_CONTRACT, CONTRACT_HASH);
    expect_error(bench_send(&bench, MESSAGE_TYPE_I2C_SCAN, NULL, 0u), ERROR_CONTRACT, CONTRACT_HASH);
    TEST_ASSERT_EQUAL_UINT32(BENCH_STATE_DISARMED, diag_safety_state(&bench.core.safety));
    TEST_ASSERT_EQUAL_UINT32(0u, bench.core.imu_rate_hz);
    TEST_ASSERT_FALSE(bench.out.scan_requested);

    bench_heartbeat(&bench, CONTRACT_HASH);
    bench_send(&bench, MESSAGE_TYPE_LED_SET, &led, sizeof led);
    bench_step(&bench);
    TEST_ASSERT_NULL(bench_find(&bench, MESSAGE_TYPE_ERROR));
    TEST_ASSERT_FALSE(bench.out.led_on);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_an_unknown_type_or_wrong_length_answers_error_with_the_frames_sequence);
    RUN_TEST(test_a_command_under_a_mismatched_contract_is_refused);
    return UNITY_END();
}
