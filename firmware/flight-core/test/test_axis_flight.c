#include <math.h>
#include <string.h>

#include "flight_core/axis_flight.h"
#include "unity.h"

#define PI_F 3.14159265f
#define G_M_S2 9.80665f
#define DT 0.002f

static const AxisFlightParams params = {
    .roll = {.kp = 2.0f, .ki = 0.5f, .kd = 0.1f, .i_limit = 0.3f, .out_limit = 0.4f},
    .base_throttle = 0.5f,
    /* A one-sample window aligns on the first frame; ki = 0 keeps a bias a test sets where it is. */
    .attitude = {.kp = 2.0f, .ki = 0.0f, .bias_limit_rad_s = 1.0f, .align_samples = 1,
                 .align_accel_spread_m_s2 = 0.5f, .align_gyro_spread_rad_s = 0.05f,
                 .align_timeout_s = 1.0f},
};

static AxisFlightState state;

void setUp(void) {
    axis_flight_reset(&state);
}

void tearDown(void) {}

/* What an ideal IMU reads at this roll and roll rate on the fixed pivot. */
static SensorFrame imu_at(float roll, float rate) {
    SensorFrame frame = {.gyro_rad_s = {rate, 0.0f, 0.0f},
                         .accel_m_s2 = {0.0f, -G_M_S2 * sinf(roll), -G_M_S2 * cosf(roll)}};
    return frame;
}

static AxisFlightOutput update(const AxisFlightParams *p, SensorFrame frame, float target_roll) {
    AxisControlTarget target = {.roll_rad = target_roll};
    return axis_flight_update(&state, p, &frame, &target, DT);
}

static AxisFlightOutput step(float roll, float rate, float target_roll) {
    return update(&params, imu_at(roll, rate), target_roll);
}

static AxisFlightParams with_window(uint32_t samples) {
    AxisFlightParams p = params;
    p.attitude.align_samples = samples;
    return p;
}

static void test_level_and_still_gives_base_throttle(void) {
    AxisFlightOutput out = step(0.0f, 0.0f, 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(params.base_throttle, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(params.base_throttle, out.motor_right);
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
}

static void test_positive_roll_lifts_right_side(void) {
    AxisFlightOutput out = step(0.1f, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(out.motor_right > out.motor_left);
}

static void test_motors_are_base_plus_minus_pid_output(void) {
    AxisFlightOutput out = step(0.05f, 0.2f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, params.base_throttle + out.roll_pid.out, out.motor_left);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, params.base_throttle - out.roll_pid.out, out.motor_right);
}

static void test_motors_clamped_to_unit_range(void) {
    AxisFlightParams p = params;
    p.base_throttle = 0.9f;
    p.roll.out_limit = 1.0f;

    AxisFlightOutput out = update(&p, imu_at(-1.0f, 0.0f), 0.0f);

    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_right);
}

static void test_non_finite_base_throttle_gives_zero_motors(void) {
    AxisFlightParams p = params;
    p.base_throttle = NAN;

    AxisFlightOutput out = update(&p, imu_at(0.0f, 0.0f), 0.0f);

    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_right);
}

static void test_pid_sees_the_wrapped_error_to_the_estimated_roll(void) {
    AxisFlightOutput out = step(-3.1f, 0.0f, 3.1f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -3.1f, estimator_roll_rad(&out.attitude));
    /* 3.1 - (-3.1) = 6.2 rad, which is -0.08 rad the short way round. */
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, params.roll.kp * (6.2f - 2.0f * PI_F), out.roll_pid.p);

    axis_flight_reset(&state);
    out = step(3.1f, 0.0f, -3.1f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, params.roll.kp * (2.0f * PI_F - 6.2f), out.roll_pid.p);
}

static void test_half_a_turn_of_error_wraps_to_plus_pi(void) {
    AxisFlightOutput out = step(0.0f, 0.0f, -PI_F);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, params.roll.kp * PI_F, out.roll_pid.p);
}

static void test_pid_damps_the_bias_corrected_rate(void) {
    step(0.0f, 0.0f, 0.0f);
    state.attitude.gyro_bias_rad_s.x = 0.3f;

    AxisFlightOutput out = step(0.0f, 1.0f, 0.0f);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -params.roll.kd * 0.7f, out.roll_pid.d);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, out.gyro_bias_rad_s.x);
}

static void test_a_still_window_never_seeds_the_bias_on_the_pivot(void) {
    /* The pivot can turn slowly through a window that passes the tolerances (M3 Decisions). */
    AxisFlightParams p = with_window(10);
    for (int i = 0; i < 10; i++) update(&p, imu_at(0.0f, 0.02f), 0.0f);
    TEST_ASSERT_TRUE(state.attitude.aligned);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.attitude.gyro_bias_rad_s.x);
}

static void test_motors_stay_off_until_aligned(void) {
    AxisFlightParams p = with_window(3);
    for (int i = 0; i < 2; i++) {
        AxisFlightOutput out = update(&p, imu_at(0.2f, 0.0f), 0.0f);
        TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_UNALIGNED, out.flags);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_left);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_right);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.roll_pid.out);
        TEST_ASSERT_EQUAL_FLOAT(1.0f, out.attitude.w);
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.roll.i_term);

    AxisFlightOutput out = update(&p, imu_at(0.2f, 0.0f), 0.0f);
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
    TEST_ASSERT_TRUE(out.motor_right > out.motor_left);
}

static void assert_failsafe(AxisFlightOutput out) {
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE, out.flags);
    TEST_ASSERT_EQUAL_FLOAT(params.base_throttle, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(params.base_throttle, out.motor_right);
}

static void test_non_finite_input_triggers_failsafe(void) {
    step(0.0f, 0.0f, 0.0f);
    for (int axis = 0; axis < 6; axis++) {
        SensorFrame frame = imu_at(0.0f, 0.0f);
        float *values[] = {&frame.gyro_rad_s.x,  &frame.gyro_rad_s.y,  &frame.gyro_rad_s.z,
                           &frame.accel_m_s2.x, &frame.accel_m_s2.y, &frame.accel_m_s2.z};
        *values[axis] = NAN;
        assert_failsafe(update(&params, frame, 0.0f));
    }
    assert_failsafe(step(0.0f, INFINITY, 0.0f));
    assert_failsafe(step(0.0f, 0.0f, NAN));

    SensorFrame frame = imu_at(0.0f, 0.0f);
    AxisControlTarget target = {.roll_rad = 0.0f};
    assert_failsafe(axis_flight_update(&state, &params, &frame, &target, 0.0f));
    assert_failsafe(axis_flight_update(&state, &params, &frame, &target, NAN));
}

static void test_step_that_would_not_be_finite_triggers_failsafe(void) {
    step(0.0f, 0.0f, 0.0f);
    assert_failsafe(step(0.0f, 1e30f, 0.0f));
    TEST_ASSERT_EQUAL_UINT32(0, step(0.0f, 0.0f, 0.0f).flags);
}

static void test_failsafe_while_unaligned_keeps_motors_off(void) {
    SensorFrame frame = imu_at(0.0f, 0.0f);
    frame.accel_m_s2.z = NAN;
    AxisFlightOutput out = update(&params, frame, 0.0f);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_UNALIGNED, out.flags);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_right);
}

/* The IMU frame is good, so the estimator keeps track of the attitude through a bad target. */
static void test_bad_target_still_feeds_the_estimator(void) {
    AxisFlightParams p = with_window(3);
    AxisFlightOutput out = update(&p, imu_at(0.0f, 0.0f), NAN);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_UNALIGNED, out.flags);
    update(&p, imu_at(0.0f, 0.0f), NAN);
    assert_failsafe(update(&p, imu_at(0.0f, 0.0f), NAN));
}

static void test_failsafe_motors_stay_in_unit_range(void) {
    AxisFlightParams p = params;
    SensorFrame frame = imu_at(0.0f, NAN);
    AxisControlTarget target = {.roll_rad = 0.0f};
    step(0.0f, 0.0f, 0.0f);

    p.base_throttle = 1.5f;
    AxisFlightOutput out = axis_flight_update(&state, &p, &frame, &target, DT);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.motor_right);

    p.base_throttle = NAN;
    out = axis_flight_update(&state, &p, &frame, &target, DT);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_right);
}

static void test_failsafe_leaves_state_untouched(void) {
    step(0.2f, 0.0f, 0.0f);
    AxisFlightState before = state;

    /* The error to the held estimate is finite, so only axis_flight_update's own guard keeps the
       integrator still. */
    step(0.2f, INFINITY, 0.0f);
    TEST_ASSERT_EQUAL_MEMORY(&before, &state, sizeof state);
}

static void test_reset_clears_pid_and_estimator(void) {
    AxisFlightParams p = with_window(2);
    update(&p, imu_at(0.2f, 0.0f), 0.0f);
    update(&p, imu_at(0.2f, 0.0f), 0.0f);
    state.attitude.gyro_bias_rad_s.x = 0.3f;
    TEST_ASSERT_NOT_EQUAL_FLOAT(0.0f, state.roll.i_term);

    axis_flight_reset(&state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.roll.i_term);
    AxisFlightOutput out = update(&p, imu_at(0.2f, 0.0f), 0.0f);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_UNALIGNED, out.flags);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.attitude.w);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.gyro_bias_rad_s.x);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_level_and_still_gives_base_throttle);
    RUN_TEST(test_positive_roll_lifts_right_side);
    RUN_TEST(test_motors_are_base_plus_minus_pid_output);
    RUN_TEST(test_motors_clamped_to_unit_range);
    RUN_TEST(test_non_finite_base_throttle_gives_zero_motors);
    RUN_TEST(test_pid_sees_the_wrapped_error_to_the_estimated_roll);
    RUN_TEST(test_half_a_turn_of_error_wraps_to_plus_pi);
    RUN_TEST(test_pid_damps_the_bias_corrected_rate);
    RUN_TEST(test_a_still_window_never_seeds_the_bias_on_the_pivot);
    RUN_TEST(test_motors_stay_off_until_aligned);
    RUN_TEST(test_non_finite_input_triggers_failsafe);
    RUN_TEST(test_step_that_would_not_be_finite_triggers_failsafe);
    RUN_TEST(test_failsafe_while_unaligned_keeps_motors_off);
    RUN_TEST(test_bad_target_still_feeds_the_estimator);
    RUN_TEST(test_failsafe_motors_stay_in_unit_range);
    RUN_TEST(test_failsafe_leaves_state_untouched);
    RUN_TEST(test_reset_clears_pid_and_estimator);
    return UNITY_END();
}
