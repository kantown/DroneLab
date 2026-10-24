#include <math.h>

#include "flight_core/flight.h"
#include "unity.h"

static const FlightParams params = {
    .roll = {.kp = 2.0f, .ki = 0.5f, .kd = 0.1f, .i_limit = 0.3f, .out_limit = 0.4f},
    .base_throttle = 0.5f,
};

static FlightState state;

void setUp(void) {
    flight_reset(&state);
}

void tearDown(void) {}

static FlightOutput step(float roll, float rate, float target_roll) {
    SensorFrame sensors = {.roll_rad = roll, .roll_rate_rad_s = rate};
    ControlTarget target = {.roll_rad = target_roll};
    return flight_update(&state, &params, &sensors, &target, 0.002f);
}

static void test_level_and_still_gives_base_throttle(void) {
    FlightOutput out = step(0.0f, 0.0f, 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(params.base_throttle, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(params.base_throttle, out.motor_right);
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
}

static void test_positive_roll_lifts_right_side(void) {
    FlightOutput out = step(0.1f, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(out.motor_right > out.motor_left);
}

static void test_motors_are_base_plus_minus_pid_output(void) {
    FlightOutput out = step(0.05f, 0.2f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, params.base_throttle + out.roll_pid.out, out.motor_left);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, params.base_throttle - out.roll_pid.out, out.motor_right);
}

static void test_motors_clamped_to_unit_range(void) {
    FlightParams p = params;
    p.base_throttle = 0.9f;
    p.roll.out_limit = 1.0f;
    SensorFrame sensors = {.roll_rad = -1.0f, .roll_rate_rad_s = 0.0f};
    ControlTarget target = {.roll_rad = 0.0f};

    FlightOutput out = flight_update(&state, &p, &sensors, &target, 0.002f);

    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_right);
}

static void test_non_finite_base_throttle_gives_zero_motors(void) {
    FlightParams p = params;
    p.base_throttle = NAN;
    SensorFrame sensors = {.roll_rad = 0.0f, .roll_rate_rad_s = 0.0f};
    ControlTarget target = {.roll_rad = 0.0f};

    FlightOutput out = flight_update(&state, &p, &sensors, &target, 0.002f);

    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_right);
}

static void assert_failsafe(FlightOutput out) {
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE, out.flags);
    TEST_ASSERT_EQUAL_FLOAT(params.base_throttle, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(params.base_throttle, out.motor_right);
}

static void test_non_finite_input_triggers_failsafe(void) {
    assert_failsafe(step(NAN, 0.0f, 0.0f));
    assert_failsafe(step(0.0f, INFINITY, 0.0f));
    assert_failsafe(step(0.0f, 0.0f, NAN));
}

static void test_failsafe_motors_stay_in_unit_range(void) {
    FlightParams p = params;
    SensorFrame sensors = {.roll_rad = NAN, .roll_rate_rad_s = 0.0f};
    ControlTarget target = {.roll_rad = 0.0f};

    p.base_throttle = 1.5f;
    FlightOutput out = flight_update(&state, &p, &sensors, &target, 0.002f);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.motor_right);

    p.base_throttle = NAN;
    out = flight_update(&state, &p, &sensors, &target, 0.002f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.motor_right);
}

static void test_failsafe_leaves_pid_state_untouched(void) {
    step(0.2f, 0.0f, 0.0f);
    float before = state.roll.i_term;

    /* finite error, so only flight_update's own guard keeps the integrator still */
    step(0.2f, INFINITY, 0.0f);

    TEST_ASSERT_EQUAL_FLOAT(before, state.roll.i_term);
}

static void test_reset_clears_pid_state(void) {
    step(0.2f, 0.0f, 0.0f);
    flight_reset(&state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.roll.i_term);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_level_and_still_gives_base_throttle);
    RUN_TEST(test_positive_roll_lifts_right_side);
    RUN_TEST(test_motors_are_base_plus_minus_pid_output);
    RUN_TEST(test_motors_clamped_to_unit_range);
    RUN_TEST(test_non_finite_base_throttle_gives_zero_motors);
    RUN_TEST(test_non_finite_input_triggers_failsafe);
    RUN_TEST(test_failsafe_motors_stay_in_unit_range);
    RUN_TEST(test_failsafe_leaves_pid_state_untouched);
    RUN_TEST(test_reset_clears_pid_state);
    return UNITY_END();
}
