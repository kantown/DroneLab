#include <math.h>
#include <stdint.h>
#include <string.h>

#include "flight_core/estimator.h"
#include "unity.h"

#define G 9.80665f
#define DT 0.002f
#define PI_F 3.14159265f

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
static EstimatorBiasSeeding seeding;
static uint32_t rng;

void setUp(void) {
    params = defaults;
    seeding = ESTIMATOR_NO_BIAS_SEED;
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

/* Sensors are read at the start of the step, as the sim reads the IMU before the controller runs, so
   afterwards the estimate stands for the truth one step on. */
static EstimatorStatus step(Vec3 gyro, Vec3 accel) {
    return estimator_update(&state, &params, &gyro, &accel, DT, seeding);
}

static float roll(void) {
    return estimator_roll_rad(&state.attitude);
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
    seeding = ESTIMATOR_SEED_BIAS;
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
    seeding = ESTIMATOR_SEED_BIAS;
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
    seeding = ESTIMATOR_SEED_BIAS;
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
    seeding = ESTIMATOR_SEED_BIAS;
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
    seeding = ESTIMATOR_SEED_BIAS;
    params.align_samples = 2;
    params.align_gyro_spread_rad_s = INFINITY;
    params.bias_limit_rad_s = INFINITY;
    step(vec(3e38f, 0.0f, 0.0f), accel_at(0.0f));
    step(vec(3e38f, 0.0f, 0.0f), accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
}

static void test_without_seeding_a_still_window_leaves_the_bias_at_zero(void) {
    params.align_samples = 10;
    for (int i = 0; i < 10; i++) step(still_bias, accel_at(0.0f));
    TEST_ASSERT_TRUE(state.aligned);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.y);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gyro_bias_rad_s.z);
}

static void test_a_new_window_sums_the_gyro_afresh(void) {
    seeding = ESTIMATOR_SEED_BIAS;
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
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, estimator_update(&state, &params, &bad_gyro, &good_accel, DT, seeding));
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, estimator_update(&state, &params, &good_gyro, &bad_accel, DT, seeding));
    const float bad_dts[] = {NAN, INFINITY, 0.0f, -DT};
    for (size_t i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, estimator_update(&state, &params, &good_gyro, &good_accel, bad_dts[i], seeding));
    }
    TEST_ASSERT_EQUAL_MEMORY(&before, &state, sizeof state);

    TEST_ASSERT_EQUAL_INT(ESTIMATOR_OK, step(good_gyro, good_accel));

    /* Nor does a rejected frame move the alignment window or its clock along. */
    estimator_reset(&state);
    step(vec(0.0f, 0.0f, 0.0f), accel_at(0.0f));
    memcpy(&before, &state, sizeof state);
    TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, estimator_update(&state, &params, &bad_gyro, &good_accel, DT, seeding));
    for (size_t i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_INT(ESTIMATOR_REJECTED, estimator_update(&state, &params, &good_gyro, &good_accel, bad_dts[i], seeding));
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

static void test_roll_of_an_attitude_is_in_minus_pi_to_pi(void) {
    const float angles[] = {0.0f, 0.3f, -1.2f, 3.0f, -3.0f};
    for (size_t i = 0; i < 5; i++) {
        Quat q = {cosf(0.5f * angles[i]), sinf(0.5f * angles[i]), 0.0f, 0.0f};
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, angles[i], estimator_roll_rad(&q));
    }
    /* A full turn and a bit wraps back to the bit. */
    Quat q = {cosf(0.5f * (2.0f * PI_F + 0.2f)), sinf(0.5f * (2.0f * PI_F + 0.2f)), 0.0f, 0.0f};
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, estimator_roll_rad(&q));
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
    RUN_TEST(test_without_seeding_a_still_window_leaves_the_bias_at_zero);
    RUN_TEST(test_a_new_window_sums_the_gyro_afresh);
    RUN_TEST(test_accelerometer_noise_in_the_estimate_is_far_below_the_accelerometer_tilt_alone);
    RUN_TEST(test_a_non_finite_input_or_dt_leaves_the_state_untouched);
    RUN_TEST(test_a_step_that_would_not_be_finite_is_dropped);
    RUN_TEST(test_a_window_whose_vectors_cancel_aligns_to_its_latest_sample_past_the_timeout);
    RUN_TEST(test_a_still_window_with_an_unusable_mean_waits_for_the_timeout);
    RUN_TEST(test_upside_down_aligns_to_a_half_turn);
    RUN_TEST(test_roll_of_an_attitude_is_in_minus_pi_to_pi);
    RUN_TEST(test_reset_clears_the_attitude_bias_and_alignment);
    return UNITY_END();
}
