#include <math.h>

#include "flight_core/pid.h"
#include "unity.h"

static const PidParams params = {
    .kp = 2.0f,
    .ki = 0.5f,
    .kd = 0.1f,
    .i_limit = 0.3f,
    .out_limit = 1.0f,
};

static PidState state;

void setUp(void) {
    pid_reset(&state);
}

void tearDown(void) {}

static void test_positive_error_gives_positive_p(void) {
    PidOutput out = pid_update(&state, &params, 0.1f, 0.0f, 0.002f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, out.p);
    TEST_ASSERT_TRUE(out.out > 0.0f);
}

static void test_d_opposes_rate(void) {
    PidOutput out = pid_update(&state, &params, 0.0f, 1.0f, 0.002f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.1f, out.d);
    TEST_ASSERT_TRUE(out.out < 0.0f);
}

static void test_integral_accumulates_ki_error_dt(void) {
    for (int i = 0; i < 10; i++) {
        pid_update(&state, &params, 0.2f, 0.0f, 0.01f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 10.0f * params.ki * 0.2f * 0.01f, state.i_term);
}

static void test_integral_clamped_to_i_limit(void) {
    for (int i = 0; i < 10000; i++) {
        pid_update(&state, &params, 1.0f, 0.0f, 0.01f);
    }
    TEST_ASSERT_EQUAL_FLOAT(params.i_limit, state.i_term);

    for (int i = 0; i < 10000; i++) {
        pid_update(&state, &params, -1.0f, 0.0f, 0.01f);
    }
    TEST_ASSERT_EQUAL_FLOAT(-params.i_limit, state.i_term);
}

static void test_output_clamped_to_out_limit(void) {
    PidOutput out = pid_update(&state, &params, 10.0f, 0.0f, 0.002f);
    TEST_ASSERT_EQUAL_FLOAT(params.out_limit, out.out);

    out = pid_update(&state, &params, -10.0f, 0.0f, 0.002f);
    TEST_ASSERT_EQUAL_FLOAT(-params.out_limit, out.out);
}

static void test_invalid_dt_leaves_integral_untouched(void) {
    pid_update(&state, &params, 0.2f, 0.0f, 0.01f);
    float before = state.i_term;

    pid_update(&state, &params, 0.2f, 0.0f, 0.0f);
    pid_update(&state, &params, 0.2f, 0.0f, -0.01f);
    pid_update(&state, &params, 0.2f, 0.0f, NAN);

    TEST_ASSERT_EQUAL_FLOAT(before, state.i_term);
}

static void test_non_finite_error_does_not_poison_integral(void) {
    pid_update(&state, &params, 0.2f, 0.0f, 0.01f);
    float before = state.i_term;

    pid_update(&state, &params, NAN, 0.0f, 0.01f);
    pid_update(&state, &params, INFINITY, 0.0f, 0.01f);

    TEST_ASSERT_EQUAL_FLOAT(before, state.i_term);
}

static void test_i_term_reaches_output(void) {
    for (int i = 0; i < 10; i++) {
        pid_update(&state, &params, 0.2f, 0.0f, 0.01f);
    }
    PidOutput out = pid_update(&state, &params, 0.0f, 0.0f, 0.01f);

    TEST_ASSERT_TRUE(state.i_term > 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(state.i_term, out.out);
}

static void test_ki_change_does_not_step_output(void) {
    PidParams p = params;
    for (int i = 0; i < 10; i++) {
        pid_update(&state, &p, 0.2f, 0.0f, 0.01f);
    }
    float before = state.i_term;

    p.ki *= 10.0f;
    PidOutput out = pid_update(&state, &p, 0.0f, 0.0f, 0.01f);

    TEST_ASSERT_EQUAL_FLOAT(before, out.i);
}

static void test_reset_clears_integral(void) {
    pid_update(&state, &params, 1.0f, 0.0f, 0.01f);
    pid_reset(&state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.i_term);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_positive_error_gives_positive_p);
    RUN_TEST(test_d_opposes_rate);
    RUN_TEST(test_integral_accumulates_ki_error_dt);
    RUN_TEST(test_integral_clamped_to_i_limit);
    RUN_TEST(test_output_clamped_to_out_limit);
    RUN_TEST(test_invalid_dt_leaves_integral_untouched);
    RUN_TEST(test_non_finite_error_does_not_poison_integral);
    RUN_TEST(test_i_term_reaches_output);
    RUN_TEST(test_ki_change_does_not_step_output);
    RUN_TEST(test_reset_clears_integral);
    return UNITY_END();
}
