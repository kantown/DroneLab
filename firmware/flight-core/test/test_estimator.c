#include <math.h>
#include <stdint.h>
#include <string.h>

#include "flight_core/estimator.h"
#include "unity.h"

#define G 9.80665f
#define DT 0.002f
#define PI_F 3.14159265f
#define DEG (PI_F / 180.0f)

static const EstimatorParams defaults = {
    .kp = 2.0f,
    .ki = 1.0f,
    .bias_limit_rad_s = 0.2f,
    .align_samples = 50,
    .align_accel_spread_m_s2 = 0.5f,
    .align_gyro_spread_rad_s = 0.05f,
    .align_timeout_s = 1.0f,
};

static EstimatorParams params;
static EstimatorState state;
static uint32_t rng;

void setUp(void) {
    params = defaults;
    estimator_reset(&state);
    rng = 2463534242u;
}

void tearDown(void) {}

/* What an ideal accelerometer reads at rest at this roll (body FRD). */
static Vec3 accel_at(float roll) {
    Vec3 a = {0.0f, -G * sinf(roll), -G * cosf(roll)};
    return a;
}

static Vec3 vec(float x, float y, float z) {
    Vec3 v = {x, y, z};
    return v;
}

static EstimatorInput imu(Vec3 gyro, Vec3 accel) {
    EstimatorInput input = {.gyro_rad_s = gyro, .accel_m_s2 = accel};
    return input;
}

static EstimatorStatus update(EstimatorInput input, float dt) {
    return estimator_update(&state, &params, &input, dt);
}

/* Sensors are read at the start of the step, as the sim reads the IMU before the controller runs, so
   afterwards the estimate stands for the truth one step on. */
static EstimatorStatus step(Vec3 gyro, Vec3 accel) {
    return update(imu(gyro, accel), DT);
}

/* Roll of the estimate, ZYX convention, in (-pi, pi]. */
static float roll(void) {
    const Quat *q = &state.attitude;
    return atan2f(2.0f * (q->w * q->x + q->y * q->z), 1.0f - 2.0f * (q->x * q->x + q->y * q->y));
}

static float wrap(float angle) {
    while (angle > PI_F) angle -= 2.0f * PI_F;
    while (angle <= -PI_F) angle += 2.0f * PI_F;
    return angle;
}

/* xorshift32, and a sum of 12 uniforms for an approximately standard normal draw. */
static float normal(void) {
    float sum = 0.0f;
    for (int i = 0; i < 12; i++) {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        sum += (float)(rng >> 8) / 16777216.0f;
    }
    return sum - 6.0f;
}

static Vec3 noisy(Vec3 v, float sigma) {
    return vec(v.x + sigma * normal(), v.y + sigma * normal(), v.z + sigma * normal());
}

/* Feeds a still IMU at this roll until aligned; fails if it does not align within the window. */
static void align_still(float at_roll) {
    for (uint32_t i = 0; i < params.align_samples; i++) step(vec(0.0f, 0.0f, 0.0f), accel_at(at_roll));
    TEST_ASSERT_TRUE(state.aligned);
}

static void test_still_and_level_aligns_after_the_window_then_holds_identity(void) {
    for (uint32_t i = 1; i < params.align_samples; i++) {
        TEST_ASSERT_EQUAL_INT(ESTIMATOR_UNALIGNED, step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f)));
    }
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f)));

    for (int i = 0; i < 1000; i++) TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f)));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, state.attitude.w);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.attitude.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.attitude.y);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.attitude.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
}

static void test_noisy_tilt_aligns_to_the_window_mean_well_inside_one_sample_noise(void) {
    const float sigma = 0.06f;
    const float tilt = 20.0f * PI_F / 180.0f;
    params.align_samples = 100;
    while (!state.aligned) step(noisy(vec(0.0f, 0.0f, 0.0f), 0.001f), noisy(accel_at(tilt), sigma));

    /* One sample's tilt noise is sigma / g; a mean of 100 has a tenth of it. */
    TEST_ASSERT_FLOAT_WITHIN(0.5f * sigma / G, tilt, roll());
}

static void test_alignment_takes_the_window_mean_not_its_last_sample(void) {
    /* Alternating 1 deg either side of 20 deg, within the spread limit, ending on the high side: the
       mean points at 20 deg exactly, the last sample at 21. */
    const float tilt = 20.0f * PI_F / 180.0f;
    const float off = 1.0f * PI_F / 180.0f;
    params.align_samples = 10;
    for (int i = 1; i <= 10; i++) step(vec(0.0f, 0.0f, 0.0f), accel_at(i % 2 == 0 ? tilt + off : tilt - off));
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, tilt, roll());
}

/* The same alternating window, after a first window that moved: still, so it keeps its mean although
   the timeout has passed, and an outage longer than the timeout loses none of the averaging. */
static void test_a_still_window_past_the_timeout_still_aligns_to_its_mean(void) {
    const float tilt = 20.0f * PI_F / 180.0f;
    const float off = 1.0f * PI_F / 180.0f;
    params.align_samples = 10;
    params.align_timeout_s = 15.0f * DT;
    for (int i = 1; i <= 10; i++) step(vec(i == 5 ? 1.0f : 0.0f, 0.0f, 0.0f), accel_at(tilt));
    TEST_ASSERT_FALSE(state.aligned);
    for (int i = 1; i <= 10; i++) step(vec(0.0f, 0.0f, 0.0f), accel_at(i % 2 == 0 ? tilt + off : tilt - off));
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, tilt, roll());
}

static void test_motion_inside_the_window_restarts_it(void) {
    params.align_samples = 10;
    for (int i = 1; i <= 10; i++) step(vec(i == 5 ? 1.0f : 0.0f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_FALSE(state.aligned);
    for (int i = 1; i <= 10; i++) step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);

    estimator_reset(&state);
    for (int i = 1; i <= 10; i++) step(vec(0.0f, 0.0f, 0.0f), i == 5 ? vec(0.0f, 1.0f, -G) : accel_at(0.0f));
    TEST_ASSERT_FALSE(state.aligned);
    for (int i = 1; i <= 10; i++) step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);
    /* Aligned on the second window alone, which was level. */
    TEST_ASSERT_EQUAL_FLOAT(1.0f, state.attitude.w);
}

static void test_a_rotation_that_never_settles_aligns_at_the_timeout_to_its_latest_sample(void) {
    /* At 1 rad/s the accelerometer sweeps about 1 m/s^2 over a 0.1 s window, twice its spread limit. */
    const float rate = 1.0f;
    float truth = 0.0f;
    float t = 0.0f;
    while (!state.aligned) {
        step(vec(rate, 0.0f, 0.0f), accel_at(truth));
        truth += rate * DT;
        t += DT;
        TEST_ASSERT_TRUE(t < 1.2f);
    }
    TEST_ASSERT_TRUE(t > 0.99f);
    /* The latest sample was read one step before the truth moved on; the window's mean would be half
       a window, 0.05 rad, behind. */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -rate * DT, wrap(roll() - truth));

    /* Ten of the loop's 1 s time constants. */
    for (int i = 0; i < 5000; i++) {
        step(vec(rate, 0.0f, 0.0f), accel_at(truth));
        truth += rate * DT;
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, wrap(roll() - truth));
}

static void test_frames_with_an_unusable_vector_still_count_towards_the_timeout(void) {
    /* Turning too fast to ever be still, with every other accelerometer read failing: the timeout is
       time since reset, so it still aligns about 1 s in rather than after 1 s of usable frames. */
    const float rate = 1.0f;
    float truth = 0.0f;
    float t = 0.0f;
    for (int i = 0; !state.aligned; i++) {
        step(vec(rate, 0.0f, 0.0f), i % 2 == 0 ? accel_at(truth) : vec(0.0f, 0.0f, 0.0f));
        truth += rate * DT;
        t += DT;
        TEST_ASSERT_TRUE(t < 1.3f);
    }
    TEST_ASSERT_TRUE(t > 0.99f);
}

static void test_an_unusable_accelerometer_vector_never_counts_towards_the_window(void) {
    params.align_samples = 10;
    const Vec3 unusable[] = {vec(0.0f, 0.0f, 0.0f), vec(0.0f, 0.0f, 1e-30f), vec(0.0f, 1e20f, 0.0f),
                             vec(0.0f, 0.0f, -0.4f * G), vec(0.0f, 0.0f, -2.1f * G)};
    /* Interleaved with usable ones, which still fill the window and align at the tenth: counted,
       the unusable ones would widen its spread past any tolerance and restart it. */
    for (int i = 1; i < 10; i++) {
        TEST_ASSERT_EQUAL_INT(ESTIMATOR_UNALIGNED, step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f)));
        TEST_ASSERT_EQUAL_INT(ESTIMATOR_UNALIGNED, step(vec(0.0f, 0.0f, 0.0f), unusable[i % 5]));
    }
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f)));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, state.attitude.w);
}

static void test_an_unusable_vector_after_alignment_integrates_the_gyro_only(void) {
    const Vec3 unusable[] = {vec(0.0f, 0.0f, 0.0f), vec(0.0f, 0.0f, 1e-30f), vec(0.0f, 1e20f, 0.0f),
                             vec(0.0f, 0.0f, -0.4f * G), vec(0.0f, 0.0f, -2.1f * G)};
    for (size_t k = 0; k < sizeof unusable / sizeof unusable[0]; k++) {
        estimator_reset(&state);
        align_still(0.0f);
        for (int i = 0; i < 250; i++) TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, step(vec(1.0f, 0.0f, 0.0f), unusable[k]));
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, roll());
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
    }

    /* A level accelerometer would have pulled the estimate back towards 0. */
    estimator_reset(&state);
    align_still(0.0f);
    for (int i = 0; i < 250; i++) step(vec(1.0f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_TRUE(roll() < 0.4f);
}

static void test_a_zero_window_counts_as_one_sample(void) {
    params.align_samples = 0;
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, step(vec(0.0f, 0.0f, 0.0f), accel_at(0.3f)));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f, roll());
}

static void test_a_negative_or_nan_spread_is_never_still_but_the_timeout_still_aligns(void) {
    const float limits[] = {-1.0f, NAN};
    for (size_t k = 0; k < 2; k++) {
        estimator_reset(&state);
        params = defaults;
        params.align_samples = 10;
        params.align_timeout_s = 0.1f;
        params.align_accel_spread_m_s2 = limits[k];
        for (int i = 0; i < 40; i++) step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f));
        TEST_ASSERT_FALSE(state.aligned);
        for (int i = 0; i < 30; i++) step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f));
        TEST_ASSERT_TRUE(state.aligned);
    }

    /* A NaN timeout counts as passed, so the first full window aligns. */
    estimator_reset(&state);
    params.align_timeout_s = NAN;
    for (int i = 0; i < 10; i++) step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);
}

static void test_a_constant_rate_is_tracked_and_the_quaternion_stays_unit(void) {
    const float rate = 0.5f;
    align_still(0.0f);
    float truth = 0.0f;
    for (int i = 0; i < 100000; i++) {
        step(vec(rate, 0.0f, 0.0f), accel_at(truth));
        truth += rate * DT;
        if (i % 1000 == 0) TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, wrap(roll() - truth));
    }
    const Quat *q = &state.attitude;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, state.gyro_bias_rad_s.x);
}

static void test_a_gyro_bias_is_pulled_in_by_the_integral_term(void) {
    const float bias = 2.0f * PI_F / 180.0f;
    align_still(0.0f);
    /* kp = 2, ki = 1: a critically damped loop with a 1 s time constant. */
    for (int i = 0; i < 15000; i++) step(vec(bias, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f * bias, bias, state.gyro_bias_rad_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, roll());
}

static void test_without_ki_the_bias_is_not_learned_and_offsets_the_estimate(void) {
    const float bias = 2.0f * PI_F / 180.0f;
    params.ki = 0.0f;
    align_still(0.0f);
    for (int i = 0; i < 15000; i++) step(vec(bias, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
    /* The drift b and the correction kp * sin(error) balance. */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, asinf(bias / params.kp), roll());
}

static void test_the_bias_estimate_never_passes_its_limit(void) {
    params.bias_limit_rad_s = 0.1f;
    align_still(0.0f);
    float largest = 0.0f;
    for (int i = 0; i < 15000; i++) {
        step(vec(0.3f, 0.0f, 0.0f), accel_at(0.0f));
        largest = fmaxf(largest, fabsf(state.gyro_bias_rad_s.x));
    }
    TEST_ASSERT_EQUAL_FLOAT(0.1f, largest);
    TEST_ASSERT_EQUAL_FLOAT(0.1f, state.gyro_bias_rad_s.x);

    /* A NaN limit learns nothing rather than everything. */
    estimator_reset(&state);
    params.bias_limit_rad_s = NAN;
    align_still(0.0f);
    for (int i = 0; i < 1000; i++) step(vec(0.3f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
}

static const Vec3 still_bias = {0.01f, -0.02f, 0.03f};

static void test_seeding_a_still_window_sets_the_bias_to_its_mean_gyro_on_all_three_axes(void) {
    params.align_samples = 10;
    /* Alternating 0.004 rad/s either side of the bias: the mean is the bias, the last sample is not. */
    for (int i = 1; i <= 10; i++) {
        float off = i % 2 == 0 ? 0.004f : -0.004f;
        step(vec(still_bias.x + off, still_bias.y - off, still_bias.z + off), accel_at(0.0f));
    }
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, still_bias.x, state.gyro_bias_rad_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, still_bias.y, state.gyro_bias_rad_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, still_bias.z, state.gyro_bias_rad_s.z);

    /* Seeded, the estimate holds level from the first step instead of drifting while it learns. */
    for (int i = 0; i < 1000; i++) step(still_bias, accel_at(0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, roll());
}

static void test_seeding_a_still_window_past_the_timeout_seeds_it_too(void) {
    params.align_samples = 10;
    params.align_timeout_s = 15.0f * DT;
    for (int i = 1; i <= 10; i++) step(vec(i == 5 ? 1.0f : 0.0f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_FALSE(state.aligned);
    for (int i = 1; i <= 10; i++) step(still_bias, accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, still_bias.x, state.gyro_bias_rad_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, still_bias.y, state.gyro_bias_rad_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, still_bias.z, state.gyro_bias_rad_s.z);
}

static void test_seeding_a_window_that_aligns_to_its_latest_sample_seeds_nothing(void) {
    params.align_samples = 10;
    params.align_timeout_s = 5.0f * DT;
    /* A gyro x jumping between 0 and 0.2 rad/s, wider than the spread allows: never still, so the
       timeout aligns the first full window to its latest sample, whose mean of 0.1 is no bias. */
    for (int i = 0; i < 10; i++) step(vec(i % 2 == 0 ? 0.2f : 0.0f, 0.02f, 0.03f), accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.y);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.z);
}

static void test_seeding_stays_within_the_bias_limit_and_a_nan_or_negative_limit_seeds_nothing(void) {
    params.align_samples = 10;
    params.align_gyro_spread_rad_s = 1.0f;
    params.bias_limit_rad_s = 0.1f;
    for (int i = 0; i < 10; i++) step(vec(0.3f, -0.3f, 0.05f), accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_EQUAL_FLOAT(0.1f, state.gyro_bias_rad_s.x);
    TEST_ASSERT_EQUAL_FLOAT(-0.1f, state.gyro_bias_rad_s.y);
    TEST_ASSERT_EQUAL_FLOAT(0.05f, state.gyro_bias_rad_s.z);

    const float limits[] = {NAN, -0.1f};
    for (int k = 0; k < 2; k++) {
        estimator_reset(&state);
        params.bias_limit_rad_s = limits[k];
        for (int i = 0; i < 10; i++) step(vec(0.3f, -0.3f, 0.05f), accel_at(0.0f));
        TEST_ASSERT_TRUE(state.aligned);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.y);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.z);
    }
}

static void test_seeding_a_window_whose_gyro_sum_overflows_seeds_nothing(void) {
    params.align_samples = 2;
    params.align_gyro_spread_rad_s = INFINITY;
    params.bias_limit_rad_s = INFINITY;
    step(vec(3e38f, 0.0f, 0.0f), accel_at(0.0f));
    step(vec(3e38f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
}

static void test_a_new_window_sums_the_gyro_afresh(void) {
    params.align_samples = 10;
    for (int i = 1; i <= 10; i++) step(vec(i == 5 ? 1.0f : 0.0f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_FALSE(state.aligned);
    for (int i = 0; i < 10; i++) step(still_bias, accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, still_bias.x, state.gyro_bias_rad_s.x);
}

static void test_accelerometer_noise_in_the_estimate_is_far_below_the_accelerometer_tilt_alone(void) {
    const float sigma = 0.06f;
    const float tilt = 20.0f * PI_F / 180.0f;
    params.align_samples = 100;
    while (!state.aligned) step(noisy(vec(0.0f, 0.0f, 0.0f), 0.001f), noisy(accel_at(tilt), sigma));

    float estimate_sq = 0.0f;
    float accel_sq = 0.0f;
    const int n = 5000;
    for (int i = 0; i < n; i++) {
        Vec3 a = noisy(accel_at(tilt), sigma);
        step(noisy(vec(0.0f, 0.0f, 0.0f), 0.001f), a);
        float e = roll() - tilt;
        float t = atan2f(-a.y, -a.z) - tilt;
        estimate_sq += e * e;
        accel_sq += t * t;
    }
    TEST_ASSERT_TRUE(sqrtf(estimate_sq / (float)n) < 0.2f * sqrtf(accel_sq / (float)n));
}

static void test_a_non_finite_input_or_dt_leaves_the_state_untouched(void) {
    align_still(0.3f);
    for (int i = 0; i < 100; i++) step(vec(0.01f, 0.0f, 0.0f), accel_at(0.3f));
    EstimatorState before;
    memcpy(&before, &state, sizeof state);

    const Vec3 good_gyro = vec(0.01f, 0.0f, 0.0f);
    const Vec3 good_accel = accel_at(0.3f);
    const Vec3 bad_gyro = vec(NAN, 0.0f, 0.0f);
    const Vec3 bad_accel = vec(0.0f, 0.0f, -INFINITY);
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, update(imu(bad_gyro, good_accel), DT));
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, update(imu(good_gyro, bad_accel), DT));
    const float bad_dts[] = {NAN, INFINITY, 0.0f, -DT};
    for (size_t i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, update(imu(good_gyro, good_accel), bad_dts[i]));
    }
    TEST_ASSERT_EQUAL_MEMORY(&before, &state, sizeof state);

    TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, step(good_gyro, good_accel));

    /* Nor does a rejected frame move the alignment window or its clock along. */
    estimator_reset(&state);
    step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f));
    memcpy(&before, &state, sizeof state);
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, update(imu(bad_gyro, good_accel), DT));
    for (size_t i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, update(imu(good_gyro, good_accel), bad_dts[i]));
    }
    TEST_ASSERT_EQUAL_MEMORY(&before, &state, sizeof state);
}

static void test_a_step_that_would_not_be_finite_is_dropped(void) {
    align_still(0.3f);
    EstimatorState before;
    memcpy(&before, &state, sizeof state);

    TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, step(vec(1e30f, 0.0f, 0.0f), accel_at(0.3f)));
    TEST_ASSERT_EQUAL_MEMORY(&before, &state, sizeof state);

    /* The accelerometer disagrees with the estimate, so the correction is kp * sin(0.3 rad). */
    params.kp = 3e38f;
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f)));
    TEST_ASSERT_EQUAL_MEMORY(&before, &state, sizeof state);

    /* A NaN gain carries through the bias into the attitude step, which is dropped. */
    params = defaults;
    params.ki = NAN;
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f)));
    TEST_ASSERT_EQUAL_MEMORY(&before, &state, sizeof state);

    params = defaults;
    for (int i = 0; i < 100; i++) TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, step(vec(0.0f, 0.0f, 0.0f), accel_at(0.3f)));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.3f, roll());
}

/* One full turn per window, so the window's accelerometer vectors sum to about zero. */
static void turn_a_circle_per_window_until_aligned(void) {
    const float rate = 2.0f * PI_F / ((float)params.align_samples * DT);
    float truth = 0.0f;
    float t = 0.0f;
    while (!state.aligned) {
        step(vec(rate, 0.0f, 0.0f), accel_at(truth));
        truth += rate * DT;
        t += DT;
        TEST_ASSERT_TRUE(t < 1.2f);
    }
    TEST_ASSERT_TRUE(t > 0.99f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -rate * DT, wrap(roll() - truth));
}

static void test_a_window_whose_vectors_cancel_aligns_to_its_latest_sample_past_the_timeout(void) {
    turn_a_circle_per_window_until_aligned();
}

/* Tolerances this loose pass a full turn as still, but its mean is too short to align to. */
static void test_a_still_window_with_an_unusable_mean_waits_for_the_timeout(void) {
    params.align_accel_spread_m_s2 = 100.0f;
    params.align_gyro_spread_rad_s = 100.0f;
    turn_a_circle_per_window_until_aligned();
}

static void test_upside_down_aligns_to_a_half_turn(void) {
    params.align_samples = 1;
    step(vec(0.0f, 0.0f, 0.0f), vec(0.0f, 0.0f, G));
    TEST_ASSERT_EQUAL_FLOAT(PI_F, roll());

    estimator_reset(&state);
    const float near = 179.0f * PI_F / 180.0f;
    step(vec(0.0f, 0.0f, 0.0f), accel_at(near));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, near, roll());
    step(vec(0.0f, 0.0f, 0.0f), accel_at(-near));
    estimator_reset(&state);
    step(vec(0.0f, 0.0f, 0.0f), accel_at(-near));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -near, roll());
}

static void test_reset_clears_the_attitude_bias_and_alignment(void) {
    align_still(0.3f);
    for (int i = 0; i < 1000; i++) step(vec(0.05f, 0.0f, 0.0f), accel_at(0.3f));
    estimator_reset(&state);
    TEST_ASSERT_FALSE(state.aligned);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, state.attitude.w);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.unaligned_s);
    TEST_ASSERT_EQUAL_UINT32(0, state.window_count);
}

/* A field with 20 uT horizontal and 45 uT down, as at mid latitudes, magnetic north at the
   declination. */
static Vec3 earth_field(float declination) {
    return vec(20.0f * cosf(declination), 20.0f * sinf(declination), 45.0f);
}

static void with_magnetometer(void) {
    params.mag_kp = 1.0f;
    params.mag_min_horizontal_ut = 5.0f;
    params.mag_timeout_s = 0.1f;
}

static Quat mul(Quat a, Quat b) {
    Quat q = {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
    return q;
}

/* A turn about world down. */
static Quat twist(float heading) {
    Quat q = {cosf(0.5f * heading), 0.0f, 0.0f, sinf(0.5f * heading)};
    return q;
}

/* A heading, then a tilt with rotation vector (roll, pitch, 0) on the heading's forward and right
   axes. */
static Quat attitude(float heading, float roll, float pitch) {
    float angle = sqrtf(roll * roll + pitch * pitch);
    Quat swing = {1.0f, 0.0f, 0.0f, 0.0f};
    if (angle > 0.0f) {
        float s = sinf(0.5f * angle) / angle;
        swing = (Quat){cosf(0.5f * angle), roll * s, pitch * s, 0.0f};
    }
    return mul(twist(heading), swing);
}

/* A heading, and body down along this tilted world direction. */
static Quat attitude_down(float heading, Vec3 down) {
    float n = sqrtf(down.x * down.x + down.y * down.y + down.z * down.z);
    float c = cosf(heading);
    float s = sinf(heading);
    Vec3 d = {(c * down.x + s * down.y) / n, (c * down.y - s * down.x) / n, down.z / n};
    float horizontal = sqrtf(d.x * d.x + d.y * d.y);
    float angle = atan2f(horizontal, d.z);
    return attitude(heading, -d.y / horizontal * angle, d.x / horizontal * angle);
}

/* World to body for the body-to-world q. */
static Vec3 to_body(Quat q, Vec3 v) {
    Quat r = mul(mul((Quat){q.w, -q.x, -q.y, -q.z}, (Quat){0.0f, v.x, v.y, v.z}), q);
    return vec(r.x, r.y, r.z);
}

/* World down in the body, which the heading does not change. */
static Vec3 down_of(Quat q) {
    return vec(2.0f * (q.x * q.z - q.w * q.y), 2.0f * (q.y * q.z + q.w * q.x),
               q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z);
}

/* The tilt between the estimate and this attitude. */
static float tilt_error(Quat truth) {
    Vec3 a = down_of(state.attitude);
    Vec3 b = down_of(truth);
    Vec3 c = vec(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    return atan2f(sqrtf(c.x * c.x + c.y * c.y + c.z * c.z), a.x * b.x + a.y * b.y + a.z * b.z);
}

/* The turn about world down of q = twist * swing. */
static float heading(Quat q) {
    return 2.0f * atan2f(q.z, q.w);
}

static float heading_error_of(Quat truth) {
    return wrap(heading(state.attitude) - heading(truth));
}

/* What ideal sensors read at rest at this attitude, with the world field fresh. */
static EstimatorInput at_rest(Quat truth, Vec3 field) {
    EstimatorInput input = imu(vec(0.0f, 0.0f, 0.0f), to_body(truth, vec(0.0f, 0.0f, -G)));
    input.mag_ut = to_body(truth, field);
    input.mag_fresh = true;
    return input;
}

static EstimatorInput without_field(EstimatorInput input) {
    input.mag_fresh = false;
    return input;
}

/* At rest for n steps, the field fresh every fifth, as a 100 Hz magnetometer beside the IMU. */
static void rest(Quat truth, Vec3 field, int n) {
    for (int i = 0; i < n; i++) {
        EstimatorInput input = at_rest(truth, field);
        input.mag_fresh = i % 5 == 0;
        update(input, DT);
    }
}

static void align_at(Quat truth, Vec3 field) {
    rest(truth, field, (int)params.align_samples);
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_TRUE(state.has_heading);
}

static void test_the_window_field_sets_the_heading_under_any_heading_and_declination(void) {
    const float headings[] = {-179.5f * DEG, 179.5f * DEG, 0.0f, 90.0f * DEG, -90.0f * DEG, 135.0f * DEG};
    const float declinations[] = {-0.3f, 0.0f, 0.25f};
    for (int h = 0; h < 6; h++) {
        for (int d = 0; d < 3; d++) {
            setUp();
            with_magnetometer();
            params.declination_rad = declinations[d];
            Quat truth = attitude(headings[h], 10.0f * DEG, -15.0f * DEG);
            align_at(truth, earth_field(declinations[d]));
            TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, heading_error_of(truth));
            TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, tilt_error(truth));
        }
    }
}

static void test_alignment_takes_the_window_mean_field_not_its_latest(void) {
    with_magnetometer();
    params.align_samples = 10;
    Quat truth = attitude(0.5f, 0.0f, 0.0f);
    /* Fields 2 deg either side of the true bearing, fresh every sample, the last on the high side. */
    for (int i = 1; i <= 10; i++) update(at_rest(truth, earth_field(i % 2 == 0 ? 2.0f * DEG : -2.0f * DEG)), DT);
    TEST_ASSERT_TRUE(state.has_heading);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, heading_error_of(truth));
}

static void test_a_window_aligned_at_the_timeout_without_being_still_takes_its_latest_fresh_field(void) {
    with_magnetometer();
    const float rate = 1.0f;
    const float truth_heading = 1.0f;
    float roll_rad = 0.0f;
    for (int i = 0; !state.aligned; i++) {
        EstimatorInput input = at_rest(attitude(truth_heading, roll_rad, 0.0f), earth_field(0.0f));
        input.gyro_rad_s = vec(rate, 0.0f, 0.0f);
        /* Fresh every other step; the reads in between hold a field that is not there. */
        if (i % 2 == 1) input = without_field(input), input.mag_ut = vec(0.0f, -40.0f, 0.0f);
        update(input, DT);
        roll_rad += rate * DT;
        TEST_ASSERT_TRUE(i < 600);
    }
    TEST_ASSERT_TRUE(state.has_heading);
    /* The latest field is at most a step older than the latest sample; the window's mean field,
       half a window behind, would be about 0.1 rad out. */
    TEST_ASSERT_FLOAT_WITHIN(0.015f, 0.0f, wrap(heading(state.attitude) - truth_heading));
}

static void test_without_a_fresh_field_the_estimate_is_m3s_and_has_no_heading(void) {
    with_magnetometer();
    Quat truth = attitude(1.0f, 0.2f, 0.1f);
    EstimatorState plain;
    for (int run = 0; run < 2; run++) {
        estimator_reset(&state);
        for (int i = 0; i < 2000; i++) {
            EstimatorInput input = without_field(at_rest(truth, earth_field(0.0f)));
            if (run == 0) input.mag_ut = vec(0.0f, 0.0f, 0.0f);
            input.gyro_rad_s = vec(0.01f, -0.02f, 0.3f);
            update(input, DT);
            TEST_ASSERT_FALSE(state.has_heading);
        }
        if (run == 0) memcpy(&plain, &state, sizeof state);
    }
    TEST_ASSERT_EQUAL_MEMORY(&plain.attitude, &state.attitude, sizeof state.attitude);
    TEST_ASSERT_EQUAL_MEMORY(&plain.gyro_bias_rad_s, &state.gyro_bias_rad_s, sizeof state.gyro_bias_rad_s);
}

static void test_the_first_fresh_field_snaps_the_heading_and_keeps_the_tilt(void) {
    with_magnetometer();
    Quat truth = attitude(2.5f, 0.3f, -0.2f);
    for (uint32_t i = 0; i < params.align_samples; i++) update(without_field(at_rest(truth, earth_field(0.0f))), DT);
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_FALSE(state.has_heading);
    TEST_ASSERT_TRUE(fabsf(heading_error_of(truth)) > 2.0f);
    Quat before = state.attitude;

    TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, update(at_rest(truth, earth_field(0.0f)), DT));
    TEST_ASSERT_TRUE(state.has_heading);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, heading_error_of(truth));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tilt_error(before));
}

/* Sends one tick's frame with and without the field from the same state, and compares. */
static void assert_left_out(EstimatorInput input) {
    EstimatorState before;
    memcpy(&before, &state, sizeof state);
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, update(input, DT));
    EstimatorState with_field;
    memcpy(&with_field, &state, sizeof state);
    memcpy(&state, &before, sizeof state);
    update(without_field(input), DT);
    TEST_ASSERT_EQUAL_MEMORY(&state, &with_field, sizeof state);
}

static void test_a_field_that_is_not_finite_is_left_out_without_rejecting_the_frame(void) {
    const float bad[] = {NAN, INFINITY, -INFINITY};
    /* Rotated to world, an infinite component can come out as a finite bearing. */
    const Quat truths[] = {attitude(0.7f, 0.3f, -0.4f), attitude(-2.0f, -0.5f, 0.2f), attitude(2.8f, 0.4f, 0.6f),
                           attitude(-0.9f, -0.3f, -0.7f)};
    for (int t = 0; t < 4; t++) {
        setUp();
        with_magnetometer();
        align_at(truths[t], earth_field(0.0f));
        rest(truths[t], earth_field(0.0f), 7);
        for (int b = 0; b < 3; b++) {
            for (int axis = 0; axis < 3; axis++) {
                EstimatorInput input = at_rest(truths[t], earth_field(0.0f));
                float *component[] = {&input.mag_ut.x, &input.mag_ut.y, &input.mag_ut.z};
                *component[axis] = bad[b];
                assert_left_out(input);
            }
        }
    }

    /* Nor does one count towards the window: a mean with it would not be finite. */
    setUp();
    with_magnetometer();
    params.align_samples = 10;
    for (int i = 1; i <= 10; i++) {
        EstimatorInput input = at_rest(truths[0], earth_field(0.0f));
        if (i < 10) input.mag_ut.y = bad[i % 3];
        update(input, DT);
    }
    TEST_ASSERT_TRUE(state.has_heading);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, heading_error_of(truths[0]));
}

static void test_a_declination_that_is_not_finite_gives_no_heading_and_no_failsafe(void) {
    const float bad[] = {NAN, INFINITY};
    Quat truth = attitude(0.7f, 0.3f, -0.4f);
    for (int b = 0; b < 2; b++) {
        setUp();
        with_magnetometer();
        params.declination_rad = bad[b];
        rest(truth, earth_field(0.0f), (int)params.align_samples);
        TEST_ASSERT_TRUE(state.aligned);
        TEST_ASSERT_FALSE(state.has_heading);
        for (int i = 0; i < 20; i++) TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, update(at_rest(truth, earth_field(0.0f)), DT));
        TEST_ASSERT_FALSE(state.has_heading);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tilt_error(truth));

        /* Nor once there is a heading. */
        setUp();
        with_magnetometer();
        align_at(truth, earth_field(0.0f));
        params.declination_rad = bad[b];
        assert_left_out(at_rest(truth, earth_field(0.0f)));
    }
}

static void test_a_lost_field_coasts_on_the_gyro_until_the_next_snaps_it(void) {
    with_magnetometer();
    params.mag_timeout_s = 9.5f * DT;
    /* So the gyro the estimate coasts on is the reading, with no bias learned from the error. */
    params.ki = 0.0f;
    Quat truth = attitude(0.4f, 0.0f, 0.0f);
    align_at(truth, earth_field(0.0f));
    /* An error the last field measured and the gain had no time to correct. */
    state.attitude = mul(twist(0.5f), state.attitude);
    update(at_rest(truth, earth_field(0.0f)), DT);
    for (int i = 0; i < 9; i++) {
        update(without_field(at_rest(truth, earth_field(0.0f))), DT);
        TEST_ASSERT_TRUE(state.has_heading);
    }
    update(without_field(at_rest(truth, earth_field(0.0f))), DT);
    TEST_ASSERT_FALSE(state.has_heading);

    /* A z gyro reading the truth does not have turns the estimate by its integral and nothing else. */
    float start = heading(state.attitude);
    for (int i = 0; i < 500; i++) {
        EstimatorInput input = without_field(at_rest(truth, earth_field(0.0f)));
        input.gyro_rad_s = vec(0.0f, 0.0f, 0.2f);
        update(input, DT);
    }
    TEST_ASSERT_FALSE(state.has_heading);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.2f, wrap(heading(state.attitude) - start));

    /* The snap leaves nothing of the error measured before the loss to correct. */
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, update(at_rest(truth, earth_field(0.0f)), DT));
    TEST_ASSERT_TRUE(state.has_heading);
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, heading_error_of(truth));
        update(without_field(at_rest(truth, earth_field(0.0f))), DT);
    }

    /* A field that stays weak or not finite is lost the same way. */
    const Vec3 unusable[] = {vec(1.0f, 1.0f, 45.0f), vec(NAN, 20.0f, 45.0f)};
    for (int k = 0; k < 2; k++) {
        update(at_rest(truth, earth_field(0.0f)), DT);
        for (int i = 0; i < 10; i++) {
            TEST_ASSERT_TRUE(state.has_heading);
            update(at_rest(truth, unusable[k]), DT);
        }
        TEST_ASSERT_FALSE(state.has_heading);
    }
}

static void test_the_hard_iron_offset_comes_off_before_anything_reads_the_field(void) {
    const Vec3 offset = {8.0f, -6.0f, 12.0f};
    Quat truth = attitude(-2.0f, 0.25f, 0.15f);
    for (int run = 0; run < 2; run++) {
        setUp();
        with_magnetometer();
        params.mag_offset_ut = offset;
        if (run == 1) params.mag_offset_ut = vec(0.0f, 0.0f, 0.0f);
        for (uint32_t i = 0; i < params.align_samples; i++) {
            EstimatorInput input = at_rest(truth, earth_field(0.0f));
            input.mag_ut = vec(input.mag_ut.x + offset.x, input.mag_ut.y + offset.y, input.mag_ut.z + offset.z);
            update(input, DT);
        }
        TEST_ASSERT_TRUE(state.has_heading);
        if (run == 0) {
            TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, heading_error_of(truth));
        } else {
            TEST_ASSERT_TRUE(fabsf(heading_error_of(truth)) > 0.05f);
        }
    }
}

static void test_a_weak_horizontal_field_neither_aligns_nor_corrects_the_heading(void) {
    with_magnetometer();
    params.mag_min_horizontal_ut = 10.0f;
    Quat level = attitude(0.0f, 0.0f, 0.0f);
    rest(level, vec(9.9f, 0.0f, 45.0f), (int)params.align_samples);
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_FALSE(state.has_heading);

    estimator_reset(&state);
    align_at(level, vec(10.0f, 0.0f, 45.0f));

    /* Turned away from the field, a weak one does not turn it back. */
    state.attitude = mul(twist(0.3f), state.attitude);
    float before = heading(state.attitude);
    for (int i = 0; i < 40; i++) update(at_rest(level, vec(9.9f, 0.0f, 45.0f)), DT);
    TEST_ASSERT_TRUE(state.has_heading);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, before, heading(state.attitude));

    /* A field with no horizontal part has no bearing even with no minimum, and a NaN minimum passes
       none. */
    const float minimums[] = {0.0f, NAN};
    const Vec3 fields[] = {vec(0.0f, 0.0f, 45.0f), vec(20.0f, 0.0f, 45.0f)};
    for (int k = 0; k < 2; k++) {
        estimator_reset(&state);
        params.mag_min_horizontal_ut = minimums[k];
        rest(level, fields[k], (int)params.align_samples);
        TEST_ASSERT_TRUE(state.aligned);
        TEST_ASSERT_FALSE(state.has_heading);
    }
}

static void test_an_injected_heading_error_converges(void) {
    const float errors[] = {0.5f, -2.5f, 3.0f, 0.2f};
    /* The last with the field's bearing as the estimate sees it just past +-pi, so the error must be
       wrapped to take the short way. */
    const float declinations[] = {0.0f, 0.0f, 0.0f, 3.0f};
    for (int k = 0; k < 4; k++) {
        setUp();
        with_magnetometer();
        params.declination_rad = declinations[k];
        Quat truth = attitude(1.0f, 0.2f, -0.1f);
        align_at(truth, earth_field(declinations[k]));
        state.attitude = mul(twist(errors[k]), state.attitude);
        /* Corrected through the gain, not snapped. */
        update(at_rest(truth, earth_field(declinations[k])), DT);
        TEST_ASSERT_TRUE(fabsf(heading_error_of(truth)) > 0.99f * fabsf(errors[k]));
        for (int i = 0; i < 10000; i++) {
            rest(truth, earth_field(declinations[k]), 1);
            TEST_ASSERT_TRUE(fabsf(heading_error_of(truth)) < 1.01f * fabsf(errors[k]));
        }
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, heading_error_of(truth));
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, tilt_error(truth));
    }
}

static void test_a_nan_or_negative_heading_gain_corrects_nothing_and_a_huge_one_all_at_once(void) {
    const float gains[] = {NAN, -1.0f, 1e9f};
    for (int k = 0; k < 3; k++) {
        setUp();
        with_magnetometer();
        params.ki = 0.0f;
        Quat truth = attitude(1.0f, 0.2f, -0.1f);
        align_at(truth, earth_field(0.0f));
        params.mag_kp = gains[k];
        state.attitude = mul(twist(0.5f), state.attitude);
        /* Fresh every fifth step: a huge gain corrects once per field, and no more in between. */
        for (int i = 0; i < 500; i++) {
            EstimatorInput input = at_rest(truth, earth_field(0.0f));
            input.mag_fresh = i % 5 == 0;
            TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, update(input, DT));
            TEST_ASSERT_TRUE(state.has_heading);
            TEST_ASSERT_FLOAT_WITHIN(1e-4f, k == 2 ? 0.0f : 0.5f, heading_error_of(truth));
        }
    }
}

static void test_a_field_turned_about_a_horizontal_axis_turns_the_heading_and_keeps_the_tilt(void) {
    with_magnetometer();
    /* A limit the bias does not reach: clamped axis by axis, the bias it learns would leave the world
       vertical and tilt the estimate. */
    params.bias_limit_rad_s = 1.0f;
    Quat truth = attitude(0.0f, 20.0f * DEG, 15.0f * DEG);
    Vec3 field = earth_field(0.0f);
    align_at(truth, field);
    const float a = 30.0f * DEG;
    Vec3 turned = vec(field.x, field.y * cosf(a) - field.z * sinf(a), field.y * sinf(a) + field.z * cosf(a));
    float worst = 0.0f;
    for (int i = 0; i < 10000; i++) {
        rest(truth, turned, 1);
        worst = fmaxf(worst, tilt_error(truth));
    }
    /* The estimate turns until the turned field's horizontal part points north. */
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -atan2f(turned.y, turned.x), heading(state.attitude));
    TEST_ASSERT_TRUE(worst < 1e-4f);
}

static void test_a_z_gyro_bias_after_alignment_is_learned_while_level(void) {
    const float bias = 0.02f;
    Quat truth = attitude(0.8f, 0.0f, 0.0f);
    for (int fields = 1; fields >= 0; fields--) {
        setUp();
        with_magnetometer();
        align_at(truth, earth_field(0.0f));
        for (int i = 0; i < 15000; i++) {
            EstimatorInput input = at_rest(truth, earth_field(0.0f));
            input.gyro_rad_s = vec(0.0f, 0.0f, bias);
            input.mag_fresh = fields && i % 5 == 0;
            update(input, DT);
        }
        if (fields) {
            TEST_ASSERT_FLOAT_WITHIN(0.02f * bias, bias, state.gyro_bias_rad_s.z);
            TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, heading_error_of(truth));
        } else {
            /* As in M3: level, the accelerometer cannot see it. */
            TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.z);
            TEST_ASSERT_FLOAT_WITHIN(1e-3f, 30.0f * bias, heading_error_of(truth));
        }
    }
}

/* Body down along the thrust that gives this acceleration with gravity. */
static Quat thrusting(float heading_rad, Vec3 a) {
    return attitude_down(heading_rad, vec(-a.x, -a.y, G - a.z));
}

/* What ideal sensors read accelerating at a, world NED, given the acceleration too. */
static EstimatorInput accelerating(Quat truth, Vec3 a, Vec3 field) {
    EstimatorInput input = at_rest(truth, field);
    input.accel_m_s2 = to_body(truth, vec(a.x, a.y, a.z - G));
    input.acceleration_m_s2 = a;
    input.has_acceleration = true;
    return input;
}

enum { COMPENSATED, NO_ACCELERATION, NO_HEADING, NO_GAIN, NAN_GAIN, NAN_ACCELERATION };

/* Aligned at rest on a slope at the thrust's tilt, then 5 s at 3 m/s^2 along the heading: the
   largest tilt error. */
static float accelerate(int how, bool given) {
    setUp();
    with_magnetometer();
    params.compensated_kp = how == NO_GAIN ? 0.0f : how == NAN_GAIN ? NAN : 1.0f;
    const float h = 0.6f;
    Vec3 a = vec(3.0f * cosf(h), 3.0f * sinf(h), 0.0f);
    Quat truth = thrusting(h, a);
    for (uint32_t i = 0; i < params.align_samples; i++) {
        EstimatorInput input = at_rest(truth, earth_field(0.0f));
        input.mag_fresh = how != NO_HEADING && i % 5 == 0;
        update(input, DT);
    }
    TEST_ASSERT_TRUE(state.aligned);
    float worst = 0.0f;
    for (int i = 0; i < 2500; i++) {
        EstimatorInput input = accelerating(truth, a, earth_field(0.0f));
        input.mag_fresh = how != NO_HEADING && i % 5 == 0;
        input.has_acceleration = given && how != NO_ACCELERATION;
        if (how == NAN_ACCELERATION) input.acceleration_m_s2.y = NAN;
        TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, update(input, DT));
        worst = fmaxf(worst, tilt_error(truth));
    }
    return worst;
}

static void test_compensating_the_acceleration_keeps_the_tilt_while_accelerating(void) {
    TEST_ASSERT_TRUE(accelerate(COMPENSATED, true) < 0.1f * DEG);
}

static void test_without_the_acceleration_a_heading_or_the_gain_the_estimate_errs_towards_the_thrust_axis(void) {
    /* The thrust axis is atan(3 / g) = 17 deg from the truth's down. */
    const int hows[] = {NO_ACCELERATION, NO_HEADING, NO_GAIN, NAN_GAIN, NAN_ACCELERATION};
    for (int k = 0; k < 5; k++) {
        TEST_ASSERT_TRUE(accelerate(hows[k], true) > 10.0f * DEG);
        EstimatorState plain;
        memcpy(&plain, &state, sizeof state);
        accelerate(hows[k], false);
        TEST_ASSERT_EQUAL_MEMORY(&plain.attitude, &state.attitude, sizeof state.attitude);
        TEST_ASSERT_EQUAL_MEMORY(&plain.gyro_bias_rad_s, &state.gyro_bias_rad_s, sizeof state.gyro_bias_rad_s);
    }
}

static void test_the_compensated_correction_runs_on_its_own_gain(void) {
    for (int given = 1; given >= 0; given--) {
        setUp();
        with_magnetometer();
        params.kp = 0.0f;
        params.ki = 0.0f;
        params.compensated_kp = 2.0f;
        Quat truth = attitude(0.3f, 0.0f, 0.0f);
        align_at(truth, earth_field(0.0f));
        state.attitude = mul(state.attitude, attitude(0.0f, 0.1f, 0.0f));
        for (int i = 0; i < 1000; i++) {
            EstimatorInput input = accelerating(truth, vec(0.0f, 0.0f, 0.0f), earth_field(0.0f));
            input.mag_fresh = i % 5 == 0;
            input.has_acceleration = given;
            update(input, DT);
        }
        /* Two time constants of 0.5 s, or none at all with kp = 0. */
        if (given) {
            TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.1f * expf(-4.0f), tilt_error(truth));
        } else {
            TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.1f, tilt_error(truth));
        }
    }
}

static void test_compensated_the_accelerometer_must_be_usable_before_and_after(void) {
    with_magnetometer();
    params.compensated_kp = 2.0f;
    Quat truth = attitude(0.3f, 0.0f, 0.0f);
    align_at(truth, earth_field(0.0f));
    state.attitude = mul(state.attitude, attitude(0.0f, 0.1f, 0.0f));
    Quat before = state.attitude;
    /* A failed read of zero, which less the acceleration would look like one; and a reading the
       acceleration cancels. */
    const Vec3 reads[] = {vec(0.0f, 0.0f, 0.0f), vec(0.0f, 0.0f, -G)};
    const Vec3 accelerations[] = {vec(0.0f, 8.0f, 0.0f), vec(0.0f, 0.0f, -G)};
    for (int k = 0; k < 2; k++) {
        for (int i = 0; i < 250; i++) {
            EstimatorInput input = at_rest(truth, earth_field(0.0f));
            input.mag_fresh = i % 5 == 0;
            input.accel_m_s2 = reads[k];
            input.acceleration_m_s2 = accelerations[k];
            input.has_acceleration = true;
            TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, update(input, DT));
        }
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, tilt_error(before));
    }
}

static void test_a_new_window_takes_its_field_afresh(void) {
    with_magnetometer();
    params.align_samples = 10;
    params.align_timeout_s = 15.0f * DT;
    Quat truth = attitude(-1.2f, 0.0f, 0.0f);
    /* A first window that moves, its fields a quarter turn off. */
    for (int i = 1; i <= 10; i++) {
        EstimatorInput input = at_rest(truth, earth_field(PI_F / 2.0f));
        if (i == 5) input.gyro_rad_s = vec(1.0f, 0.0f, 0.0f);
        update(input, DT);
    }
    TEST_ASSERT_FALSE(state.aligned);
    for (int i = 1; i <= 10; i++) update(at_rest(truth, earth_field(0.0f)), DT);
    TEST_ASSERT_TRUE(state.has_heading);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, heading_error_of(truth));

    /* Aligned at the timeout to a window with no field, the last window's latest is gone too. */
    estimator_reset(&state);
    for (int i = 1; i <= 10; i++) {
        EstimatorInput input = at_rest(truth, earth_field(0.0f));
        if (i == 5) input.gyro_rad_s = vec(1.0f, 0.0f, 0.0f);
        update(input, DT);
    }
    for (int i = 1; !state.aligned; i++) {
        EstimatorInput input = without_field(at_rest(truth, earth_field(0.0f)));
        input.gyro_rad_s = vec(i % 2 == 0 ? 1.0f : 0.0f, 0.0f, 0.0f);
        update(input, DT);
        TEST_ASSERT_TRUE(i < 20);
    }
    TEST_ASSERT_FALSE(state.has_heading);
}

static void test_reset_clears_the_heading_and_the_window_field(void) {
    with_magnetometer();
    Quat truth = attitude(1.0f, 0.0f, 0.0f);
    align_at(truth, earth_field(0.0f));
    state.attitude = mul(twist(0.5f), state.attitude);
    update(at_rest(truth, earth_field(0.0f)), DT);
    update(without_field(at_rest(truth, earth_field(0.0f))), DT);
    TEST_ASSERT_TRUE(state.heading_error_rad != 0.0f);
    TEST_ASSERT_TRUE(state.mag_age_s > 0.0f);
    TEST_ASSERT_TRUE(state.mag_count > 0);
    estimator_reset(&state);
    TEST_ASSERT_FALSE(state.has_heading);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.heading_error_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.mag_age_s);
    TEST_ASSERT_EQUAL_UINT32(0, state.mag_count);
    const Vec3 zero = {0.0f, 0.0f, 0.0f};
    TEST_ASSERT_EQUAL_MEMORY(&zero, &state.mag_sum_ut, sizeof zero);
    TEST_ASSERT_EQUAL_MEMORY(&zero, &state.mag_latest_ut, sizeof zero);
}

static void test_a_magnetometer_timeout_that_is_not_positive_and_finite_turns_it_off(void) {
    const float timeouts[] = {0.0f, -1.0f, NAN, INFINITY};
    Quat truth = attitude(1.3f, 0.2f, -0.1f);
    for (int k = 0; k < 4; k++) {
        EstimatorState m3;
        for (int fields = 0; fields < 2; fields++) {
            setUp();
            with_magnetometer();
            params.compensated_kp = 1.0f;
            params.mag_timeout_s = timeouts[k];
            for (int i = 0; i < 1000; i++) {
                EstimatorInput input = accelerating(truth, vec(0.0f, 0.0f, 0.0f), earth_field(0.0f));
                input.gyro_rad_s = vec(0.0f, 0.0f, 0.05f);
                input.mag_fresh = fields;
                update(input, DT);
                TEST_ASSERT_FALSE(state.has_heading);
            }
            if (!fields) memcpy(&m3, &state, sizeof state);
        }
        /* The yaw drifts with the gyro, as in M3, whatever the field says. */
        TEST_ASSERT_EQUAL_MEMORY(&m3.attitude, &state.attitude, sizeof state.attitude);
        TEST_ASSERT_EQUAL_MEMORY(&m3.gyro_bias_rad_s, &state.gyro_bias_rad_s, sizeof state.gyro_bias_rad_s);
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, tilt_error(truth));

        /* Turned off with a heading, it has none from the next tick. */
        setUp();
        with_magnetometer();
        align_at(truth, earth_field(0.0f));
        params.mag_timeout_s = timeouts[k];
        update(at_rest(truth, earth_field(0.0f)), DT);
        TEST_ASSERT_FALSE(state.has_heading);
    }
}

static void test_the_magnetometer_timeout_runs_from_the_windows_last_field(void) {
    /* A 50-sample window aligns 49 steps after its first. */
    const int last_fields[] = {0, 0, 45};
    const float timeouts[] = {50.5f * DT, 40.5f * DT, 40.5f * DT};
    const bool aligned_with_heading[] = {true, false, true};
    Quat truth = attitude(0.6f, 0.0f, 0.0f);
    for (int k = 0; k < 3; k++) {
        setUp();
        with_magnetometer();
        params.mag_timeout_s = timeouts[k];
        for (int i = 0; i < 50; i++) {
            EstimatorInput input = at_rest(truth, earth_field(0.0f));
            input.mag_fresh = i == 0 || i == last_fields[k];
            update(input, DT);
        }
        TEST_ASSERT_TRUE(state.aligned);
        TEST_ASSERT_EQUAL(aligned_with_heading[k], state.has_heading);
        if (!aligned_with_heading[k]) continue;
        /* Lost once the last field is a timeout old: 51 or 41 steps after it. */
        int lost = (k == 0 ? 51 : 41) - (49 - last_fields[k]);
        for (int i = 1; i <= lost; i++) {
            TEST_ASSERT_TRUE(state.has_heading);
            update(without_field(at_rest(truth, earth_field(0.0f))), DT);
        }
        TEST_ASSERT_FALSE(state.has_heading);
    }
}

/* Steps of a quarter second add up exactly, so the field's age can equal the timeout. */
static void test_a_field_exactly_a_timeout_old_is_too_old(void) {
    Quat truth = attitude(0.6f, 0.0f, 0.0f);
    const float timeouts[] = {0.5f, 0.75f};
    for (int k = 0; k < 2; k++) {
        setUp();
        with_magnetometer();
        params.align_samples = 3;
        params.mag_timeout_s = timeouts[k];
        update(at_rest(truth, earth_field(0.0f)), 0.25f);
        update(without_field(at_rest(truth, earth_field(0.0f))), 0.25f);
        update(without_field(at_rest(truth, earth_field(0.0f))), 0.25f);
        TEST_ASSERT_TRUE(state.aligned);
        /* Aligned with the field 0.5 s old. */
        TEST_ASSERT_EQUAL(k == 1, state.has_heading);
    }
    update(without_field(at_rest(truth, earth_field(0.0f))), 0.25f);
    TEST_ASSERT_FALSE(state.has_heading);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_still_and_level_aligns_after_the_window_then_holds_identity);
    RUN_TEST(test_noisy_tilt_aligns_to_the_window_mean_well_inside_one_sample_noise);
    RUN_TEST(test_alignment_takes_the_window_mean_not_its_last_sample);
    RUN_TEST(test_a_still_window_past_the_timeout_still_aligns_to_its_mean);
    RUN_TEST(test_motion_inside_the_window_restarts_it);
    RUN_TEST(test_a_rotation_that_never_settles_aligns_at_the_timeout_to_its_latest_sample);
    RUN_TEST(test_frames_with_an_unusable_vector_still_count_towards_the_timeout);
    RUN_TEST(test_an_unusable_accelerometer_vector_never_counts_towards_the_window);
    RUN_TEST(test_an_unusable_vector_after_alignment_integrates_the_gyro_only);
    RUN_TEST(test_a_zero_window_counts_as_one_sample);
    RUN_TEST(test_a_negative_or_nan_spread_is_never_still_but_the_timeout_still_aligns);
    RUN_TEST(test_a_constant_rate_is_tracked_and_the_quaternion_stays_unit);
    RUN_TEST(test_a_gyro_bias_is_pulled_in_by_the_integral_term);
    RUN_TEST(test_without_ki_the_bias_is_not_learned_and_offsets_the_estimate);
    RUN_TEST(test_the_bias_estimate_never_passes_its_limit);
    RUN_TEST(test_seeding_a_still_window_sets_the_bias_to_its_mean_gyro_on_all_three_axes);
    RUN_TEST(test_seeding_a_still_window_past_the_timeout_seeds_it_too);
    RUN_TEST(test_seeding_a_window_that_aligns_to_its_latest_sample_seeds_nothing);
    RUN_TEST(test_seeding_stays_within_the_bias_limit_and_a_nan_or_negative_limit_seeds_nothing);
    RUN_TEST(test_seeding_a_window_whose_gyro_sum_overflows_seeds_nothing);
    RUN_TEST(test_a_new_window_sums_the_gyro_afresh);
    RUN_TEST(test_accelerometer_noise_in_the_estimate_is_far_below_the_accelerometer_tilt_alone);
    RUN_TEST(test_a_non_finite_input_or_dt_leaves_the_state_untouched);
    RUN_TEST(test_a_step_that_would_not_be_finite_is_dropped);
    RUN_TEST(test_a_window_whose_vectors_cancel_aligns_to_its_latest_sample_past_the_timeout);
    RUN_TEST(test_a_still_window_with_an_unusable_mean_waits_for_the_timeout);
    RUN_TEST(test_upside_down_aligns_to_a_half_turn);
    RUN_TEST(test_reset_clears_the_attitude_bias_and_alignment);
    RUN_TEST(test_the_window_field_sets_the_heading_under_any_heading_and_declination);
    RUN_TEST(test_alignment_takes_the_window_mean_field_not_its_latest);
    RUN_TEST(test_a_window_aligned_at_the_timeout_without_being_still_takes_its_latest_fresh_field);
    RUN_TEST(test_without_a_fresh_field_the_estimate_is_m3s_and_has_no_heading);
    RUN_TEST(test_the_first_fresh_field_snaps_the_heading_and_keeps_the_tilt);
    RUN_TEST(test_a_field_that_is_not_finite_is_left_out_without_rejecting_the_frame);
    RUN_TEST(test_a_declination_that_is_not_finite_gives_no_heading_and_no_failsafe);
    RUN_TEST(test_a_lost_field_coasts_on_the_gyro_until_the_next_snaps_it);
    RUN_TEST(test_a_magnetometer_timeout_that_is_not_positive_and_finite_turns_it_off);
    RUN_TEST(test_the_magnetometer_timeout_runs_from_the_windows_last_field);
    RUN_TEST(test_a_field_exactly_a_timeout_old_is_too_old);
    RUN_TEST(test_the_hard_iron_offset_comes_off_before_anything_reads_the_field);
    RUN_TEST(test_a_weak_horizontal_field_neither_aligns_nor_corrects_the_heading);
    RUN_TEST(test_an_injected_heading_error_converges);
    RUN_TEST(test_a_nan_or_negative_heading_gain_corrects_nothing_and_a_huge_one_all_at_once);
    RUN_TEST(test_a_field_turned_about_a_horizontal_axis_turns_the_heading_and_keeps_the_tilt);
    RUN_TEST(test_a_z_gyro_bias_after_alignment_is_learned_while_level);
    RUN_TEST(test_compensating_the_acceleration_keeps_the_tilt_while_accelerating);
    RUN_TEST(test_without_the_acceleration_a_heading_or_the_gain_the_estimate_errs_towards_the_thrust_axis);
    RUN_TEST(test_the_compensated_correction_runs_on_its_own_gain);
    RUN_TEST(test_compensated_the_accelerometer_must_be_usable_before_and_after);
    RUN_TEST(test_a_new_window_takes_its_field_afresh);
    RUN_TEST(test_reset_clears_the_heading_and_the_window_field);
    return UNITY_END();
}
