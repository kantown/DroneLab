#include <math.h>
#include <string.h>

#include "flight_core/position.h"
#include "unity.h"

/* A power of two, so ages and timeouts in whole ticks add up exactly. */
#define DT (1.0f / 512.0f)
#define G_M_S2 9.80665f
/* 45 degrees north. */
#define HOME_LAT (INT32_C(1) << 29)
#define HOME_LON INT32_C(-123456789)
#define HOME_AMSL_M 250.0f
#define GPS_EVERY 51
#define BARO_EVERY 10

static const PositionParams defaults = {
    .horizontal_tau_s = 2.5f,
    .vertical_tau_s = 5.0f,
    .gps_timeout_s = 128.0f * DT,
    .baro_timeout_s = 32.0f * DT,
    .acceleration_cutoff_hz = 2.0f,
};

static PositionParams params;
static PositionState state;
static PositionInput input;
static GeoReference home;

static Vec3 vec(float x, float y, float z) {
    Vec3 v = {x, y, z};
    return v;
}

void setUp(void) {
    params = defaults;
    position_reset(&state);
    PositionInput level = {.attitude = {1.0f, 0.0f, 0.0f, 0.0f}, .aligned = true, .accel_m_s2 = {0.0f, 0.0f, -G_M_S2}};
    input = level;
    TEST_ASSERT_TRUE(geo_reference(&home, HOME_LAT, HOME_LON));
}

void tearDown(void) {}

static void step(void) {
    position_update(&state, &params, &input, DT);
    input.gps_fresh = false;
    input.pressure_fresh = false;
}

static void steps(int n) {
    for (int i = 0; i < n; i++) step();
}

/* What the simulated barometer reads at this altitude above sea level, without noise. */
static float isa_pa(float altitude_m) {
    const double exponent = (9.80665 * 0.0289644) / (8.31432 * 0.0065);
    return (float)(101325.0 * pow(1.0 - 0.0065 * (double)altitude_m / 288.15, exponent));
}

/* A fix north and east of home in binary-angle units, and where that is in world NED. */
static Vec3 give_fix(int32_t north_bam, int32_t east_bam, Vec3 velocity) {
    input.gps_fresh = true;
    input.gps.latitude_bam = HOME_LAT + north_bam;
    input.gps.longitude_bam = HOME_LON + east_bam;
    input.gps.velocity_m_s = velocity;
    return geo_ned(&home, input.gps.latitude_bam, input.gps.longitude_bam, 0.0f);
}

static void give_pressure(float altitude_above_home_m) {
    input.pressure_fresh = true;
    input.pressure_pa = isa_pa(HOME_AMSL_M + altitude_above_home_m);
}

/* At rest at home: home from a fix, the reference from a pressure, both valid. */
static void at_home(void) {
    give_fix(0, 0, vec(0.0f, 0.0f, 0.0f));
    give_pressure(0.0f);
    step();
    TEST_ASSERT_TRUE(state.estimate.has_home);
    TEST_ASSERT_TRUE(state.has_reference);
}

/* n ticks at rest, a fix every GPS_EVERY and a pressure every BARO_EVERY ticks, the first now. */
static void rest(int n, int32_t north_bam, float altitude_m) {
    for (int i = 0; i < n; i++) {
        if (i % GPS_EVERY == 0) give_fix(north_bam, 0, vec(0.0f, 0.0f, 0.0f));
        if (i % BARO_EVERY == 0) give_pressure(altitude_m);
        step();
    }
}

static uint32_t rng_state = 1u;

static float uniform(void) {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return ((float)(rng_state >> 8) + 0.5f) / 16777216.0f;
}

static float normal(void) {
    return sqrtf(-2.0f * logf(uniform())) * cosf(6.2831853f * uniform());
}

/* (s + c)^3 with e(0) = D, as the filter starts at rest against a fix stepped by D: e' = -k1 e and
   e'' = (k1^2 - k2) e at 0, so e(t) = D (1 - 2 c t + c^2 t^2 / 2) e^(-c t). */
static float step_error(float d, float c, float t) {
    return d * (1.0f - 2.0f * c * t + 0.5f * c * c * t * t) * expf(-c * t);
}

static void test_home_is_the_first_good_fix_after_alignment(void) {
    input.aligned = false;
    give_fix(100, 100, vec(0.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_FALSE(state.estimate.has_home);
    input.aligned = true;
    input.accel_m_s2 = vec(1.0f, 2.0f, -G_M_S2);
    steps(10);
    TEST_ASSERT_FALSE(state.estimate.has_home);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.position_m.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.velocity_m_s.y);
    input.accel_m_s2 = vec(0.0f, 0.0f, -G_M_S2);
    give_fix(300, -200, vec(1.0f, -2.0f, 0.5f));
    step();
    TEST_ASSERT_TRUE(state.estimate.has_home);
    TEST_ASSERT_EQUAL_INT32(HOME_LAT + 300, state.estimate.home.latitude_bam);
    TEST_ASSERT_EQUAL_INT32(HOME_LON - 200, state.estimate.home.longitude_bam);
    TEST_ASSERT_TRUE(state.estimate.horizontal_valid);
    /* The fix is home itself, and the estimate starts on it, without a step past it. */
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.position_m.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.position_m.y);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, state.estimate.velocity_m_s.x);
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, state.estimate.velocity_m_s.y);
    give_fix(900, 900, vec(0.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_EQUAL_INT32(HOME_LAT + 300, state.estimate.home.latitude_bam);
}

static void test_a_fix_with_a_bad_velocity_or_latitude_is_ignored_and_the_next_good_one_taken(void) {
    const Vec3 velocities[] = {{NAN, 0.0f, 0.0f}, {0.0f, INFINITY, 0.0f}, {0.0f, 0.0f, -INFINITY}};
    const int32_t latitudes[] = {(INT32_C(1) << 30) + 1, -(INT32_C(1) << 30) - 1, INT32_MIN};
    for (int before = 0; before < 2; before++) {
        for (int i = 0; i < 6; i++) {
            setUp();
            if (before) at_home();
            PositionState was = state;
            give_fix(1000, 1000, i < 3 ? velocities[i] : vec(0.0f, 0.0f, 0.0f));
            if (i >= 3) input.gps.latitude_bam = latitudes[i - 3];
            step();
            TEST_ASSERT_EQUAL(was.estimate.has_home, state.estimate.has_home);
            TEST_ASSERT_EQUAL_FLOAT(was.fix_north_m, state.fix_north_m);
            TEST_ASSERT_EQUAL_FLOAT(was.gps_age_s + DT, state.gps_age_s);
            TEST_ASSERT_TRUE(isfinite(state.estimate.position_m.x) && isfinite(state.estimate.velocity_m_s.x));
            TEST_ASSERT_TRUE(isfinite(state.acceleration_m_s2.x) && isfinite(state.acceleration_m_s2.y));
            Vec3 ned = give_fix(1000, 1000, vec(0.0f, 0.0f, 0.0f));
            step();
            TEST_ASSERT_TRUE(state.estimate.has_home);
            TEST_ASSERT_EQUAL_FLOAT(before ? ned.x : 0.0f, state.fix_north_m);
            TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gps_age_s);
        }
    }
}

static void test_after_a_step_in_the_fix_the_horizontal_error_decays_as_three_poles_at_minus_one_over_tau(void) {
    at_home();
    Vec3 to = give_fix(1100, 0, vec(0.0f, 0.0f, 0.0f));
    float d = to.x;
    TEST_ASSERT_TRUE(d > 9.0f);
    float c = 1.0f / params.horizontal_tau_s;
    int checked = 0;
    for (int m = 1; m <= 20 * 512; m++) {
        if (m > 1 && (m - 1) % GPS_EVERY == 0) give_fix(1100, 0, vec(0.0f, 0.0f, 0.0f));
        step();
        if (m % 256 == 0) {
            float t = (float)m * DT;
            TEST_ASSERT_FLOAT_WITHIN(2e-3f * d, step_error(d, c, t), d - state.estimate.position_m.x);
            checked++;
        }
    }
    TEST_ASSERT_EQUAL_INT(40, checked);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, state.estimate.position_m.y);
}

static void test_after_a_step_in_the_pressure_the_altitude_error_decays_as_three_poles_at_minus_one_over_tau(void) {
    at_home();
    give_pressure(5.0f);
    step();
    float d = state.baro_altitude_m;
    TEST_ASSERT_FLOAT_WITHIN(5e-3f, 5.0f, d);
    float c = 1.0f / params.vertical_tau_s;
    for (int m = 2; m <= 30 * 512; m++) {
        if ((m - 1) % BARO_EVERY == 0) give_pressure(5.0f);
        step();
        if (m % 512 == 0) {
            float t = (float)m * DT;
            TEST_ASSERT_FLOAT_WITHIN(2e-3f * d, step_error(d, c, t), d + state.estimate.position_m.z);
        }
    }
}

static void test_a_constant_accelerometer_bias_leaves_no_steady_position_error(void) {
    at_home();
    input.accel_m_s2 = vec(0.2f, -0.1f, -G_M_S2 + 0.15f);
    rest(120 * 512, 0, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, state.estimate.position_m.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, state.estimate.position_m.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, state.estimate.position_m.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.2f, state.correction_m_s2.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.1f, state.correction_m_s2.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.15f, state.correction_m_s2.z);
}

/* MPU6050-like accelerometer noise, a NEO-M8's white position and velocity noise and an MS5611's
   pressure noise. Measured: within 0.57 m horizontally and 0.032 m vertically. */
static void test_at_rest_under_sensor_noise_the_estimate_stays_within_a_bound(void) {
    at_home();
    rng_state = 7u;
    float worst_horizontal = 0.0f;
    float worst_vertical = 0.0f;
    GeoReference *h = &state.estimate.home;
    for (int i = 0; i < 120 * 512; i++) {
        input.accel_m_s2 = vec(0.04f * normal(), 0.04f * normal(), -G_M_S2 + 0.04f * normal());
        if (i % GPS_EVERY == 0) {
            int32_t north = (int32_t)lroundf(0.5f * normal() / h->north_m_per_bam);
            int32_t east = (int32_t)lroundf(0.5f * normal() / h->east_m_per_bam);
            give_fix(north, east, vec(0.04f * normal(), 0.04f * normal(), 0.04f * normal()));
        }
        if (i % BARO_EVERY == 0) {
            give_pressure(0.0f);
            input.pressure_pa += 1.2f * normal();
        }
        step();
        if (i < 10 * 512) continue;
        const Vec3 *p = &state.estimate.position_m;
        worst_horizontal = fmaxf(worst_horizontal, sqrtf(p->x * p->x + p->y * p->y));
        worst_vertical = fmaxf(worst_vertical, fabsf(p->z));
    }
    TEST_ASSERT_TRUE(worst_horizontal < 0.75f);
    TEST_ASSERT_TRUE(worst_vertical < 0.06f);
    TEST_ASSERT_TRUE(worst_horizontal > 0.05f);
}

static void test_the_estimate_follows_a_steady_motion_on_its_fixes_without_lag(void) {
    give_fix(0, 0, vec(5.0f, -3.0f, 0.0f));
    step();
    float north = 0.0f;
    float east = 0.0f;
    float worst = 0.0f;
    for (int i = 1; i < 20 * 512; i++) {
        north += 5.0f * DT;
        east -= 3.0f * DT;
        if (i % GPS_EVERY == 0) {
            int32_t n = (int32_t)lroundf(north / home.north_m_per_bam);
            int32_t e = (int32_t)lroundf(east / home.east_m_per_bam);
            give_fix(n, e, vec(5.0f, -3.0f, 0.0f));
        }
        step();
        worst = fmaxf(worst, fabsf(state.estimate.position_m.x - north) + fabsf(state.estimate.position_m.y - east));
    }
    /* Measured: 1.3 mm, the fixes rounded to a binary-angle unit; held without their velocity,
       0.48 m. */
    TEST_ASSERT_TRUE(worst < 0.005f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5.0f, state.estimate.velocity_m_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -3.0f, state.estimate.velocity_m_s.y);
}

static void test_the_altitude_is_relative_to_the_reference_so_a_pressure_offset_from_the_start_cancels(void) {
    input.pressure_fresh = true;
    input.pressure_pa = isa_pa(HOME_AMSL_M) + 300.0f;
    step();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.position_m.z);
    input.pressure_fresh = true;
    input.pressure_pa = isa_pa(HOME_AMSL_M + 10.0f) + 300.0f;
    step();
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 10.0f, state.baro_altitude_m);
    input.pressure_fresh = true;
    input.pressure_pa = isa_pa(HOME_AMSL_M - 3.0f) + 300.0f;
    step();
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -3.0f, state.baro_altitude_m);
}

/* At 3 km a pascal is more metres than at sea level, by the reference's own (p/P0)^n. */
static void test_the_altitude_follows_the_standard_atmosphere_above_a_high_reference(void) {
    input.pressure_fresh = true;
    input.pressure_pa = isa_pa(3000.0f);
    step();
    input.pressure_fresh = true;
    input.pressure_pa = isa_pa(3020.0f);
    step();
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 20.0f, state.baro_altitude_m);
}

/* The aligning tick's pressure is the window's last; pressures that are not good are skipped. */
static void test_the_reference_is_the_mean_pressure_of_the_alignment_window(void) {
    const float last[] = {98025.0f, NAN};
    const float means[] = {98010.0f, 98005.0f};
    for (int run = 0; run < 2; run++) {
        setUp();
        input.aligned = false;
        const float pressures[] = {98000.0f, NAN, 98004.0f, 0.0f, -INFINITY, 98011.0f};
        for (int i = 0; i < 6; i++) {
            input.pressure_fresh = true;
            input.pressure_pa = pressures[i];
            step();
            step();
        }
        TEST_ASSERT_FALSE(state.has_reference);
        TEST_ASSERT_FALSE(state.estimate.vertical_valid);
        input.aligned = true;
        input.pressure_fresh = true;
        input.pressure_pa = last[run];
        step();
        TEST_ASSERT_TRUE(state.has_reference);
        TEST_ASSERT_EQUAL_FLOAT(means[run], state.reference_pa);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.position_m.z);
        TEST_ASSERT_TRUE(state.estimate.vertical_valid);
    }
}

static void test_a_window_whose_mean_overflows_takes_the_first_pressure_after_it(void) {
    input.aligned = false;
    const float pressures[] = {1.0f, 3e38f, 3e38f};
    for (int i = 0; i < 3; i++) {
        input.pressure_fresh = true;
        input.pressure_pa = pressures[i];
        step();
    }
    input.aligned = true;
    step();
    TEST_ASSERT_FALSE(state.has_reference);
    TEST_ASSERT_FALSE(state.estimate.vertical_valid);
    give_pressure(0.0f);
    step();
    TEST_ASSERT_EQUAL_FLOAT(isa_pa(HOME_AMSL_M), state.reference_pa);
}

static void test_a_window_that_starts_again_drops_the_pressures_before_it(void) {
    input.aligned = false;
    input.pressure_fresh = true;
    input.pressure_pa = 90000.0f;
    step();
    input.pressure_fresh = true;
    input.pressure_pa = 91000.0f;
    input.window_empty = true;
    step();
    input.window_empty = false;
    input.aligned = true;
    step();
    TEST_ASSERT_FALSE(state.has_reference);
    TEST_ASSERT_FALSE(state.estimate.vertical_valid);

    setUp();
    input.aligned = false;
    input.pressure_fresh = true;
    input.pressure_pa = 91000.0f;
    input.window_empty = true;
    step();
    input.window_empty = false;
    input.pressure_fresh = true;
    input.pressure_pa = 98000.0f;
    step();
    input.aligned = true;
    step();
    TEST_ASSERT_EQUAL_FLOAT(98000.0f, state.reference_pa);
}

static void test_a_window_without_a_pressure_takes_the_first_after_it_with_no_altitude_until_then(void) {
    input.aligned = false;
    steps(5);
    input.aligned = true;
    input.accel_m_s2 = vec(0.0f, 0.0f, -G_M_S2 - 1.0f);
    steps(5);
    TEST_ASSERT_FALSE(state.has_reference);
    TEST_ASSERT_FALSE(state.estimate.vertical_valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.position_m.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.velocity_m_s.z);
    input.accel_m_s2 = vec(0.0f, 0.0f, -G_M_S2);
    input.pressure_fresh = true;
    input.pressure_pa = NAN;
    step();
    TEST_ASSERT_FALSE(state.has_reference);
    give_pressure(7.0f);
    step();
    TEST_ASSERT_TRUE(state.has_reference);
    TEST_ASSERT_EQUAL_FLOAT(isa_pa(HOME_AMSL_M + 7.0f), state.reference_pa);
    TEST_ASSERT_TRUE(state.estimate.vertical_valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.position_m.z);
}

/* As the magnetometer's: the timeout runs from the window's last pressure, not from alignment. */
static void test_a_window_pressure_older_than_the_timeout_leaves_no_altitude_until_the_next(void) {
    input.aligned = false;
    give_pressure(0.0f);
    step();
    steps(31);
    input.aligned = true;
    step();
    TEST_ASSERT_TRUE(state.has_reference);
    TEST_ASSERT_FALSE(state.estimate.vertical_valid);
    give_pressure(2.0f);
    step();
    TEST_ASSERT_TRUE(state.estimate.vertical_valid);
    TEST_ASSERT_EQUAL_FLOAT(-state.baro_altitude_m, state.estimate.position_m.z);

    setUp();
    input.aligned = false;
    give_pressure(0.0f);
    step();
    steps(30);
    input.aligned = true;
    step();
    TEST_ASSERT_TRUE(state.estimate.vertical_valid);

    setUp();
    input.aligned = false;
    give_pressure(0.0f);
    step();
    steps(40);
    input.aligned = true;
    give_pressure(0.0f);
    step();
    TEST_ASSERT_TRUE(state.estimate.vertical_valid);
    TEST_ASSERT_EQUAL_FLOAT(isa_pa(HOME_AMSL_M), state.reference_pa);
}

/* A reading as old as the timeout is the first after it; one a tick younger is not. */
static void test_a_reading_the_timeout_after_the_last_resets_and_one_a_tick_sooner_does_not(void) {
    for (int late = 0; late < 2; late++) {
        setUp();
        at_home();
        steps(126 + late);
        state.estimate.velocity_m_s.x = 1.0f;
        give_fix(0, 0, vec(0.0f, 0.0f, 0.0f));
        step();
        TEST_ASSERT_TRUE(state.estimate.horizontal_valid);
        TEST_ASSERT_TRUE(late ? state.estimate.velocity_m_s.x == 0.0f : state.estimate.velocity_m_s.x > 0.9f);

        setUp();
        at_home();
        steps(30 + late);
        state.estimate.position_m.z = -5.0f;
        give_pressure(0.0f);
        step();
        TEST_ASSERT_TRUE(state.estimate.vertical_valid);
        TEST_ASSERT_TRUE(late ? state.estimate.position_m.z == 0.0f : state.estimate.position_m.z < -4.9f);
    }
}

static void test_a_gps_outage_coasts_sets_no_position_after_the_timeout_and_the_next_fix_resets(void) {
    at_home();
    rest(GPS_EVERY * 20, 0, 0.0f);
    give_fix(0, 0, vec(0.0f, 0.0f, 0.0f));
    step();
    input.accel_m_s2 = vec(0.5f, -0.25f, -G_M_S2);
    for (int i = 1; i < 128; i++) {
        step();
        TEST_ASSERT_TRUE(state.estimate.horizontal_valid);
    }
    Vec3 b = state.correction_m_s2;
    float v = state.estimate.velocity_m_s.x;
    float p = state.estimate.position_m.x;
    step();
    TEST_ASSERT_FALSE(state.estimate.horizontal_valid);
    float v0 = state.estimate.velocity_m_s.x;
    float p0 = state.estimate.position_m.x;
    for (int i = 0; i < 300; i++) {
        float dv = (0.5f + b.x) * DT;
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, v + dv, state.estimate.velocity_m_s.x);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, p + (v + 0.5f * dv) * DT, state.estimate.position_m.x);
        v = state.estimate.velocity_m_s.x;
        p = state.estimate.position_m.x;
        step();
        TEST_ASSERT_FALSE(state.estimate.horizontal_valid);
    }
    TEST_ASSERT_EQUAL_FLOAT(b.x, state.correction_m_s2.x);
    TEST_ASSERT_EQUAL_FLOAT(b.y, state.correction_m_s2.y);
    /* A constant acceleration, which the coast integrates exactly. */
    float t = 300.0f * DT;
    TEST_ASSERT_FLOAT_WITHIN(2e-5f, p0 + v0 * t + 0.5f * (0.5f + b.x) * t * t, state.estimate.position_m.x);
    TEST_ASSERT_TRUE(state.estimate.position_m.x > 0.1f);

    Vec3 at = give_fix(-500, 700, vec(-1.0f, 2.0f, 3.0f));
    step();
    TEST_ASSERT_TRUE(state.estimate.horizontal_valid);
    TEST_ASSERT_EQUAL_FLOAT(at.x, state.estimate.position_m.x);
    TEST_ASSERT_EQUAL_FLOAT(at.y, state.estimate.position_m.y);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, state.estimate.velocity_m_s.x);
    TEST_ASSERT_EQUAL_FLOAT(2.0f, state.estimate.velocity_m_s.y);
    TEST_ASSERT_EQUAL_INT32(HOME_LAT, state.estimate.home.latitude_bam);
}

static void test_pressures_that_stop_or_are_not_finite_set_no_altitude_and_the_next_resets_it(void) {
    const float bad[] = {0.0f, NAN, INFINITY, -1.0f, 0.0f};
    for (int kind = 0; kind < 5; kind++) {
        setUp();
        at_home();
        rest(200, 0, 0.0f);
        give_pressure(0.0f);
        step();
        state.estimate.velocity_m_s.z = -0.5f;
        for (int i = 1; i < 32; i++) {
            if (kind < 4 && i % BARO_EVERY == 0) {
                input.pressure_fresh = true;
                input.pressure_pa = bad[kind];
            }
            step();
            TEST_ASSERT_TRUE(state.estimate.vertical_valid);
        }
        step();
        TEST_ASSERT_FALSE(state.estimate.vertical_valid);
        float z0 = state.estimate.position_m.z;
        float vz = state.estimate.velocity_m_s.z;
        float b = state.correction_m_s2.z;
        steps(100);
        float t = 100.0f * DT;
        TEST_ASSERT_FLOAT_WITHIN(2e-5f, z0 + vz * t + 0.5f * b * t * t, state.estimate.position_m.z);
        vz = state.estimate.velocity_m_s.z;
        give_pressure(12.0f);
        step();
        TEST_ASSERT_TRUE(state.estimate.vertical_valid);
        TEST_ASSERT_EQUAL_FLOAT(-state.baro_altitude_m, state.estimate.position_m.z);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, -12.0f, state.estimate.position_m.z);
        TEST_ASSERT_EQUAL_FLOAT(vz, state.estimate.velocity_m_s.z);
    }
}

/* Three fixes 51 and then 77 ticks apart. */
static void test_the_acceleration_follows_the_velocity_change_between_fixes_through_its_low_pass(void) {
    give_fix(0, 0, vec(1.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_FALSE(state.acceleration_valid);
    steps(50);
    give_fix(0, 0, vec(2.0f, -1.0f, 0.5f));
    step();
    float first = 51.0f * DT;
    TEST_ASSERT_TRUE(state.acceleration_valid);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f / first, state.acceleration_m_s2.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -1.0f / first, state.acceleration_m_s2.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f / first, state.acceleration_m_s2.z);
    steps(76);
    TEST_ASSERT_EQUAL_FLOAT(1.0f / first, state.acceleration_m_s2.x);
    give_fix(0, 0, vec(2.0f, 3.0f, 0.5f));
    step();
    float second = 77.0f * DT;
    float k = 1.0f - expf(-2.0f * 3.14159265f * params.acceleration_cutoff_hz * second);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, (1.0f - k) / first, state.acceleration_m_s2.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -(1.0f - k) / first + k * 4.0f / second, state.acceleration_m_s2.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, (1.0f - k) * 0.5f / first, state.acceleration_m_s2.z);
}

static void test_a_cutoff_that_is_not_positive_leaves_the_acceleration_unfiltered(void) {
    const float cutoffs[] = {0.0f, -1.0f, NAN, INFINITY};
    for (int i = 0; i < 4; i++) {
        setUp();
        params.acceleration_cutoff_hz = cutoffs[i];
        give_fix(0, 0, vec(0.0f, 0.0f, 0.0f));
        step();
        steps(50);
        give_fix(0, 0, vec(1.0f, 0.0f, 0.0f));
        step();
        steps(50);
        give_fix(0, 0, vec(3.0f, 0.0f, 0.0f));
        step();
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f / (51.0f * DT), state.acceleration_m_s2.x);
    }
}

static void test_the_acceleration_is_absent_after_the_gps_timeout_and_back_from_the_second_fix_after_it(void) {
    give_fix(0, 0, vec(0.0f, 0.0f, 0.0f));
    step();
    steps(50);
    give_fix(0, 0, vec(1.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_TRUE(state.acceleration_valid);
    steps(127);
    TEST_ASSERT_TRUE(state.acceleration_valid);
    step();
    TEST_ASSERT_FALSE(state.acceleration_valid);
    give_fix(0, 0, vec(5.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_FALSE(state.acceleration_valid);
    steps(50);
    give_fix(0, 0, vec(6.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_TRUE(state.acceleration_valid);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f / (51.0f * DT), state.acceleration_m_s2.x);
}

/* The first fix after the timeout comes on the very tick it runs out. */
static void test_a_fix_on_the_tick_the_timeout_runs_out_drops_the_acceleration_until_the_second_after_it(void) {
    give_fix(0, 0, vec(0.0f, 0.0f, 0.0f));
    step();
    steps(50);
    give_fix(0, 0, vec(1.0f, 0.0f, 0.0f));
    step();
    steps(127);
    TEST_ASSERT_TRUE(state.acceleration_valid);
    give_fix(0, 0, vec(5.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_TRUE(state.estimate.horizontal_valid);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, state.estimate.velocity_m_s.x);
    TEST_ASSERT_FALSE(state.acceleration_valid);
    steps(50);
    give_fix(0, 0, vec(5.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_TRUE(state.acceleration_valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.acceleration_m_s2.x);
}

/* The velocity change overflows, and the fix still counts. */
static void test_a_velocity_change_that_overflows_leaves_the_acceleration_as_it_was(void) {
    give_fix(0, 0, vec(-3e38f, 0.0f, 0.0f));
    step();
    steps(50);
    give_fix(0, 0, vec(3e38f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_FALSE(state.acceleration_valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.acceleration_m_s2.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.gps_age_s);
}

static void test_before_alignment_nothing_but_the_window_is_taken(void) {
    input.aligned = false;
    for (int i = 0; i < 200; i++) {
        if (i % GPS_EVERY == 0) give_fix(10, 10, vec(1.0f, 1.0f, 1.0f));
        if (i % BARO_EVERY == 0) give_pressure(0.0f);
        input.accel_m_s2 = vec(1.0f, 2.0f, 3.0f);
        step();
    }
    TEST_ASSERT_FALSE(state.estimate.has_home);
    TEST_ASSERT_FALSE(state.has_reference);
    TEST_ASSERT_FALSE(state.has_fix);
    TEST_ASSERT_FALSE(state.acceleration_valid);
    const float *p = &state.estimate.position_m.x;
    for (int i = 0; i < 3; i++) TEST_ASSERT_EQUAL_FLOAT(0.0f, p[i]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.velocity_m_s.x);
}

/* Tilted and still, the accelerometer reads gravity on the body's axes: rotated into NED with
   gravity added it is nothing, and the estimate stays. */
static void test_the_accelerometer_is_rotated_into_world_ned(void) {
    at_home();
    float s = sinf(0.25f);
    float c = cosf(0.25f);
    Quat rolled = {c, s, 0.0f, 0.0f};
    input.attitude = rolled;
    /* A roll of 0.5 rad: world down in the body is (0, sin, cos). */
    input.accel_m_s2 = vec(0.0f, -G_M_S2 * sinf(0.5f), -G_M_S2 * cosf(0.5f));
    steps(1000);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, state.estimate.velocity_m_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, state.estimate.velocity_m_s.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, state.correction_m_s2.y);
}

static void test_a_side_with_a_tau_or_timeout_not_positive_and_finite_is_off_and_sets_nothing(void) {
    const float values[] = {0.0f, -1.0f, NAN, INFINITY};
    for (int field = 0; field < 4; field++) {
        for (int v = 0; v < 4; v++) {
            setUp();
            float *f[] = {&params.horizontal_tau_s, &params.gps_timeout_s, &params.vertical_tau_s,
                          &params.baro_timeout_s};
            *f[field] = values[v];
            bool gps = field < 2;
            /* What a test or a caller set by hand stays. */
            state.estimate.position_m = vec(1.0f, 2.0f, 3.0f);
            state.estimate.velocity_m_s = vec(4.0f, 5.0f, 6.0f);
            input.aligned = false;
            give_pressure(0.0f);
            step();
            input.aligned = true;
            input.accel_m_s2 = vec(1.0f, 1.0f, -G_M_S2 + 1.0f);
            for (int i = 0; i < 300; i++) {
                if (i % GPS_EVERY == 0) give_fix(100, 100, vec(1.0f, 1.0f, 1.0f));
                if (i % BARO_EVERY == 0) give_pressure(3.0f);
                step();
            }
            if (gps) {
                TEST_ASSERT_FALSE(state.estimate.has_home);
                TEST_ASSERT_FALSE(state.estimate.horizontal_valid);
                TEST_ASSERT_FALSE(state.has_fix);
                TEST_ASSERT_FALSE(state.acceleration_valid);
                TEST_ASSERT_EQUAL_FLOAT(1.0f, state.estimate.position_m.x);
                TEST_ASSERT_EQUAL_FLOAT(5.0f, state.estimate.velocity_m_s.y);
                TEST_ASSERT_TRUE(state.estimate.vertical_valid);
            } else {
                TEST_ASSERT_FALSE(state.has_reference);
                TEST_ASSERT_FALSE(state.estimate.vertical_valid);
                TEST_ASSERT_FALSE(state.has_pressure);
                TEST_ASSERT_EQUAL_UINT32(0u, state.window_count);
                TEST_ASSERT_EQUAL_FLOAT(3.0f, state.estimate.position_m.z);
                TEST_ASSERT_EQUAL_FLOAT(6.0f, state.estimate.velocity_m_s.z);
                TEST_ASSERT_TRUE(state.estimate.horizontal_valid);
            }
        }
    }
}

static void test_turning_a_side_off_withdraws_it_and_on_again_the_next_reading_resets_it(void) {
    at_home();
    rest(GPS_EVERY * 2, 0, 0.0f);
    give_fix(0, 0, vec(1.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_TRUE(state.acceleration_valid);
    params.gps_timeout_s = 0.0f;
    params.vertical_tau_s = NAN;
    step();
    TEST_ASSERT_FALSE(state.estimate.horizontal_valid);
    TEST_ASSERT_FALSE(state.estimate.vertical_valid);
    TEST_ASSERT_FALSE(state.acceleration_valid);
    TEST_ASSERT_TRUE(state.estimate.has_home);
    params = defaults;
    step();
    TEST_ASSERT_FALSE(state.estimate.horizontal_valid);
    TEST_ASSERT_FALSE(state.estimate.vertical_valid);
    Vec3 at = give_fix(300, 0, vec(0.0f, 2.0f, 0.0f));
    give_pressure(4.0f);
    step();
    TEST_ASSERT_TRUE(state.estimate.horizontal_valid);
    TEST_ASSERT_TRUE(state.estimate.vertical_valid);
    TEST_ASSERT_EQUAL_FLOAT(at.x, state.estimate.position_m.x);
    TEST_ASSERT_EQUAL_FLOAT(2.0f, state.estimate.velocity_m_s.y);
    TEST_ASSERT_EQUAL_FLOAT(-state.baro_altitude_m, state.estimate.position_m.z);
    TEST_ASSERT_FALSE(state.acceleration_valid);
}

static void test_a_window_dropped_by_turning_the_barometer_off_is_not_the_reference(void) {
    input.aligned = false;
    input.pressure_fresh = true;
    input.pressure_pa = 90000.0f;
    step();
    params.baro_timeout_s = 0.0f;
    step();
    params = defaults;
    input.aligned = true;
    give_pressure(0.0f);
    step();
    TEST_ASSERT_EQUAL_FLOAT(isa_pa(HOME_AMSL_M), state.reference_pa);
}

/* Below 2 dt the filter would be unstable; taken as 2 dt it is the same as at 2 dt, and above it
   tau counts. */
static void test_a_tau_under_two_ticks_is_taken_as_two_ticks(void) {
    PositionState runs[3];
    const float taus[] = {1e-6f, 2.0f * DT, 2.5f * DT};
    for (int r = 0; r < 3; r++) {
        setUp();
        params.horizontal_tau_s = params.vertical_tau_s = taus[r];
        at_home();
        rest(2000, 300, 2.0f);
        runs[r] = state;
    }
    TEST_ASSERT_EQUAL_MEMORY(&runs[0], &runs[1], sizeof runs[0]);
    TEST_ASSERT_TRUE(memcmp(&runs[1], &runs[2], sizeof runs[0]) != 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, runs[0].fix_north_m, runs[0].estimate.position_m.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -runs[0].baro_altitude_m, runs[0].estimate.position_m.z);
}

static void test_a_step_that_would_not_be_finite_leaves_the_axis_as_it_was(void) {
    at_home();
    rest(100, 0, 0.0f);
    state.estimate.velocity_m_s = vec(3e38f, -3e38f, 3e38f);
    input.accel_m_s2 = vec(3e38f, -3e38f, 3e38f);
    for (int i = 0; i < 100; i++) {
        step();
        const Vec3 *p = &state.estimate.position_m;
        const Vec3 *v = &state.estimate.velocity_m_s;
        TEST_ASSERT_TRUE(isfinite(p->x) && isfinite(p->y) && isfinite(p->z));
        TEST_ASSERT_TRUE(isfinite(v->x) && isfinite(v->y) && isfinite(v->z));
        TEST_ASSERT_TRUE(isfinite(state.correction_m_s2.x) && isfinite(state.correction_m_s2.z));
    }

    /* Coasting, only the position would overflow. */
    setUp();
    at_home();
    steps(200);
    state.estimate.position_m.x = 3.4028e38f;
    state.estimate.velocity_m_s.x = 1e37f;
    step();
    TEST_ASSERT_EQUAL_FLOAT(3.4028e38f, state.estimate.position_m.x);
    TEST_ASSERT_EQUAL_FLOAT(1e37f, state.estimate.velocity_m_s.x);
    input.rejected = true;
    step();
    TEST_ASSERT_EQUAL_FLOAT(3.4028e38f, state.estimate.position_m.x);
    input.rejected = false;

    /* Corrected 1e32 m off at tau = 2 dt, only the correction would: by (1 / 2 dt)^3 e dt. */
    setUp();
    params.horizontal_tau_s = 2.0f * DT;
    at_home();
    state.estimate.position_m.x = -1e32f;
    give_fix(0, 0, vec(0.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_TRUE(state.estimate.horizontal_valid);
    TEST_ASSERT_EQUAL_FLOAT(-1e32f, state.estimate.position_m.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.correction_m_s2.x);
}

static void test_a_rejected_tick_runs_the_timeouts_and_carries_the_estimate_on_at_its_velocity(void) {
    input.aligned = false;
    input.rejected = true;
    give_pressure(0.0f);
    step();
    TEST_ASSERT_EQUAL_UINT32(0u, state.window_count);
    TEST_ASSERT_FALSE(state.has_pressure);

    setUp();
    at_home();
    rest(GPS_EVERY * 4, 0, 0.0f);
    give_fix(0, 0, vec(0.0f, 0.0f, 0.0f));
    give_pressure(0.0f);
    step();
    state.estimate.velocity_m_s = vec(1.0f, -2.0f, 0.5f);
    PositionState before = state;
    input.rejected = true;
    input.accel_m_s2 = vec(NAN, NAN, NAN);
    for (int i = 1; i <= 128; i++) {
        give_fix(900, 900, vec(3.0f, 0.0f, 0.0f));
        give_pressure(30.0f);
        step();
        TEST_ASSERT_TRUE(state.estimate.vertical_valid == (i < 32));
        TEST_ASSERT_TRUE(state.estimate.horizontal_valid == (i < 128));
    }
    float t = 128.0f * DT;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, before.estimate.position_m.x + t, state.estimate.position_m.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, before.estimate.position_m.y - 2.0f * t, state.estimate.position_m.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, before.estimate.position_m.z + 0.5f * t, state.estimate.position_m.z);
    TEST_ASSERT_EQUAL_MEMORY(&before.estimate.velocity_m_s, &state.estimate.velocity_m_s, sizeof(Vec3));
    TEST_ASSERT_EQUAL_MEMORY(&before.correction_m_s2, &state.correction_m_s2, sizeof(Vec3));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.fix_velocity_m_s.x);
    TEST_ASSERT_EQUAL_FLOAT(before.baro_altitude_m, state.baro_altitude_m);
    TEST_ASSERT_FALSE(state.acceleration_valid);
}

/* The interval to the next fix runs over the rejected ticks too. */
static void test_rejected_ticks_count_in_the_interval_between_fixes(void) {
    give_fix(0, 0, vec(0.0f, 0.0f, 0.0f));
    step();
    input.rejected = true;
    steps(40);
    input.rejected = false;
    steps(10);
    give_fix(0, 0, vec(1.0f, 0.0f, 0.0f));
    step();
    TEST_ASSERT_TRUE(state.acceleration_valid);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f / (51.0f * DT), state.acceleration_m_s2.x);
}

static void test_a_dt_that_is_not_positive_and_finite_does_nothing(void) {
    const float dts[] = {0.0f, -DT, NAN, INFINITY};
    at_home();
    rest(100, 0, 0.0f);
    state.estimate.velocity_m_s = vec(1.0f, 1.0f, 1.0f);
    params.gps_timeout_s = 0.0f;
    for (int i = 0; i < 4; i++) {
        PositionState before = state;
        give_fix(300, 0, vec(1.0f, 0.0f, 0.0f));
        give_pressure(5.0f);
        position_update(&state, &params, &input, dts[i]);
        TEST_ASSERT_EQUAL_MEMORY(&before, &state, sizeof before);
    }
}

/* Far enough above a reference near 0 Pa, the altitude overflows. */
static void test_a_pressure_whose_altitude_overflows_is_ignored(void) {
    input.pressure_fresh = true;
    input.pressure_pa = 0.5f;
    step();
    TEST_ASSERT_TRUE(state.has_reference);
    for (int late = 0; late < 2; late++) {
        steps(late ? 40 : 5);
        input.pressure_fresh = true;
        input.pressure_pa = 3e38f;
        step();
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.estimate.position_m.z);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.baro_altitude_m);
    }
    TEST_ASSERT_FALSE(state.estimate.vertical_valid);
}

static void test_reset_clears_everything(void) {
    at_home();
    rest(200, 300, 1.0f);
    position_reset(&state);
    PositionState zero;
    memset(&zero, 0, sizeof zero);
    TEST_ASSERT_EQUAL_MEMORY(&zero, &state, sizeof zero);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_home_is_the_first_good_fix_after_alignment);
    RUN_TEST(test_a_fix_with_a_bad_velocity_or_latitude_is_ignored_and_the_next_good_one_taken);
    RUN_TEST(test_after_a_step_in_the_fix_the_horizontal_error_decays_as_three_poles_at_minus_one_over_tau);
    RUN_TEST(test_after_a_step_in_the_pressure_the_altitude_error_decays_as_three_poles_at_minus_one_over_tau);
    RUN_TEST(test_a_constant_accelerometer_bias_leaves_no_steady_position_error);
    RUN_TEST(test_at_rest_under_sensor_noise_the_estimate_stays_within_a_bound);
    RUN_TEST(test_the_estimate_follows_a_steady_motion_on_its_fixes_without_lag);
    RUN_TEST(test_the_altitude_is_relative_to_the_reference_so_a_pressure_offset_from_the_start_cancels);
    RUN_TEST(test_the_altitude_follows_the_standard_atmosphere_above_a_high_reference);
    RUN_TEST(test_the_reference_is_the_mean_pressure_of_the_alignment_window);
    RUN_TEST(test_a_window_whose_mean_overflows_takes_the_first_pressure_after_it);
    RUN_TEST(test_a_window_that_starts_again_drops_the_pressures_before_it);
    RUN_TEST(test_a_window_without_a_pressure_takes_the_first_after_it_with_no_altitude_until_then);
    RUN_TEST(test_a_window_pressure_older_than_the_timeout_leaves_no_altitude_until_the_next);
    RUN_TEST(test_a_reading_the_timeout_after_the_last_resets_and_one_a_tick_sooner_does_not);
    RUN_TEST(test_a_gps_outage_coasts_sets_no_position_after_the_timeout_and_the_next_fix_resets);
    RUN_TEST(test_pressures_that_stop_or_are_not_finite_set_no_altitude_and_the_next_resets_it);
    RUN_TEST(test_the_acceleration_follows_the_velocity_change_between_fixes_through_its_low_pass);
    RUN_TEST(test_a_cutoff_that_is_not_positive_leaves_the_acceleration_unfiltered);
    RUN_TEST(test_the_acceleration_is_absent_after_the_gps_timeout_and_back_from_the_second_fix_after_it);
    RUN_TEST(test_a_fix_on_the_tick_the_timeout_runs_out_drops_the_acceleration_until_the_second_after_it);
    RUN_TEST(test_a_velocity_change_that_overflows_leaves_the_acceleration_as_it_was);
    RUN_TEST(test_before_alignment_nothing_but_the_window_is_taken);
    RUN_TEST(test_the_accelerometer_is_rotated_into_world_ned);
    RUN_TEST(test_a_side_with_a_tau_or_timeout_not_positive_and_finite_is_off_and_sets_nothing);
    RUN_TEST(test_turning_a_side_off_withdraws_it_and_on_again_the_next_reading_resets_it);
    RUN_TEST(test_a_window_dropped_by_turning_the_barometer_off_is_not_the_reference);
    RUN_TEST(test_a_tau_under_two_ticks_is_taken_as_two_ticks);
    RUN_TEST(test_a_step_that_would_not_be_finite_leaves_the_axis_as_it_was);
    RUN_TEST(test_a_rejected_tick_runs_the_timeouts_and_carries_the_estimate_on_at_its_velocity);
    RUN_TEST(test_rejected_ticks_count_in_the_interval_between_fixes);
    RUN_TEST(test_a_dt_that_is_not_positive_and_finite_does_nothing);
    RUN_TEST(test_a_pressure_whose_altitude_overflows_is_ignored);
    RUN_TEST(test_reset_clears_everything);
    return UNITY_END();
}
