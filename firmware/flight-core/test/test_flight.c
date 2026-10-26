#include <math.h>
#include <string.h>

#include "flight_core/flight.h"
#include "unity.h"

#define PI_F 3.14159265f
#define DEG (PI_F / 180.0f)
#define G_M_S2 9.80665f
#define DT 0.002f
/* 45 degrees north. */
#define HOME_LAT (INT32_C(1) << 29)
#define HOME_LON INT32_C(-123456789)
/* The defaults leave the position estimate off, so outside the navigation tests nothing makes one. */
#define NO_ESTIMATE (FLIGHT_FLAG_NO_ALTITUDE | FLIGHT_FLAG_NO_POSITION)

static const FlightParams defaults = {
    .angle_kp = 4.0f,
    .tilt_rate_limit_rad_s = 3.0f,
    .roll_rate = {.kp = 0.1f, .ki = 0.5f, .kd = 0.002f, .i_limit = 0.2f, .out_limit = 0.4f},
    .pitch_rate = {.kp = 0.12f, .ki = 0.6f, .kd = 0.003f, .i_limit = 0.2f, .out_limit = 0.4f},
    .yaw_rate = {.kp = 0.2f, .ki = 0.1f, .kd = 0.001f, .i_limit = 0.1f, .out_limit = 0.3f},
    .d_cutoff_hz = 0.0f,
    /* A one-sample window aligns on the first frame; kp = ki = 0 holds an estimate a test sets, and
       with a magnetometer timeout no test reaches so does a heading. */
    .attitude = {.kp = 0.0f, .ki = 0.0f, .bias_limit_rad_s = 1.0f, .align_samples = 1,
                 .align_accel_spread_m_s2 = 0.5f, .align_gyro_spread_rad_s = 0.05f,
                 .align_timeout_s = 1.0f, .mag_timeout_s = 1e9f},
    .navigation = {.position_kp = 0.4f,
                   .velocity = {.kp = 1.5f, .ki = 0.5f, .i_limit = 3.0f, .out_limit = 5.0f},
                   .altitude_kp = 0.75f,
                   .climb = {.kp = 3.0f, .ki = 1.0f, .i_limit = 5.0f, .out_limit = 6.0f},
                   .hover_throttle = 0.5f,
                   .min_collective = 0.1f,
                   .max_speed_m_s = 5.0f,
                   .max_climb_m_s = 2.0f,
                   .max_descent_m_s = 1.0f,
                   .max_descent_acceleration_m_s2 = 5.0f,
                   .max_tilt_rad = 35.0f * DEG,
                   .heading_kp = 2.0f,
                   .max_yaw_rate_rad_s = 1.0f,
                   .acceptance_radius_m = 1.0f},
};

static FlightParams params;
static FlightState state;

void setUp(void) {
    params = defaults;
    flight_reset(&state);
}

void tearDown(void) {}

static Vec3 vec(float x, float y, float z) {
    Vec3 v = {x, y, z};
    return v;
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
static Quat heading(float rad) {
    Quat q = {cosf(0.5f * rad), 0.0f, 0.0f, sinf(0.5f * rad)};
    return q;
}

/* A tilt with rotation vector (roll, pitch, 0) on the heading's forward and right axes. */
static Quat tilt(float roll, float pitch) {
    float angle = sqrtf(roll * roll + pitch * pitch);
    if (angle == 0.0f) return heading(0.0f);
    float s = sinf(0.5f * angle) / angle;
    Quat q = {cosf(0.5f * angle), roll * s, pitch * s, 0.0f};
    return q;
}

static ControlTarget target(float roll, float pitch, float yaw_rate, float throttle) {
    ControlTarget t = {.roll_rad = roll, .pitch_rad = pitch, .yaw_rate_rad_s = yaw_rate, .throttle = throttle};
    return t;
}

static const ControlTarget hover = {.roll_rad = 0.0f, .pitch_rad = 0.0f, .yaw_rate_rad_s = 0.0f, .throttle = 0.5f};

/* What an ideal IMU reads level and turning at these body rates. */
static SensorFrame level_frame(Vec3 gyro) {
    SensorFrame frame = {.gyro_rad_s = gyro, .accel_m_s2 = {0.0f, 0.0f, -G_M_S2}};
    return frame;
}

static FlightOutput tick_at(SensorFrame frame, ControlTarget t, float dt) {
    return flight_update(&state, &params, &frame, &t, dt);
}

static FlightOutput tick(SensorFrame frame, ControlTarget t) {
    return tick_at(frame, t, DT);
}

static FlightOutput still(ControlTarget t) {
    return tick(level_frame(vec(0.0f, 0.0f, 0.0f)), t);
}

static void align_level(void) {
    still(hover);
    TEST_ASSERT_TRUE(state.attitude.aligned);
}

/* Sets the estimate, which the zero estimator gains then hold. */
static void hold_estimate(Quat q) {
    state.attitude.attitude = q;
    state.attitude.aligned = true;
}

static Vec3 setpoint(Quat estimate, ControlTarget t) {
    return flight_rate_setpoint(&estimate, &t, &params);
}

static FlightOutput mix(float throttle, Vec3 command) {
    FlightOutput out = {0};
    flight_mix(throttle, &command, &out);
    return out;
}

static void assert_motors(float fl, float fr, float rr, float rl, FlightOutput out) {
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, fl, out.motor_front_left);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, fr, out.motor_front_right);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, rr, out.motor_rear_right);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, rl, out.motor_rear_left);
}

static void assert_motors_in_range(FlightOutput out) {
    const float m[4] = {out.motor_front_left, out.motor_front_right, out.motor_rear_right, out.motor_rear_left};
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT_TRUE(isfinite(m[i]));
        TEST_ASSERT_TRUE(m[i] >= 0.0f && m[i] <= 1.0f);
    }
}

static void test_throttle_alone_moves_all_four_motors_equally(void) {
    assert_motors(0.4f, 0.4f, 0.4f, 0.4f, mix(0.4f, vec(0.0f, 0.0f, 0.0f)));
    assert_motors(0.7f, 0.7f, 0.7f, 0.7f, mix(0.7f, vec(0.0f, 0.0f, 0.0f)));
}

static void test_each_command_moves_the_motors_its_sign_says(void) {
    /* Roll raises the left pair, pitch the front pair, yaw the counter-clockwise front-right and
       rear-left pair. */
    assert_motors(0.6f, 0.4f, 0.4f, 0.6f, mix(0.5f, vec(0.1f, 0.0f, 0.0f)));
    assert_motors(0.6f, 0.6f, 0.4f, 0.4f, mix(0.5f, vec(0.0f, 0.1f, 0.0f)));
    assert_motors(0.4f, 0.6f, 0.4f, 0.6f, mix(0.5f, vec(0.0f, 0.0f, 0.1f)));
    assert_motors(0.4f, 0.6f, 0.6f, 0.4f, mix(0.5f, vec(-0.1f, 0.0f, 0.0f)));
}

static void test_a_command_past_the_range_keeps_its_difference_by_shifting_all_four(void) {
    assert_motors(1.0f, 0.8f, 0.8f, 1.0f, mix(0.95f, vec(0.1f, 0.0f, 0.0f)));
    assert_motors(0.2f, 0.2f, 0.0f, 0.0f, mix(0.05f, vec(0.0f, 0.1f, 0.0f)));
    /* Wider than the range: centred, so both ends clip alike and rear-left, 0.6 above the middle,
       still clips to 1 rather than landing at 0.6 below a top pinned at 1. */
    assert_motors(1.0f, 0.0f, 0.0f, 1.0f, mix(0.9f, vec(0.8f, 0.2f, 0.0f)));
    assert_motors(1.0f, 0.0f, 0.0f, 1.0f, mix(0.1f, vec(0.8f, 0.2f, 0.0f)));
}

static void test_a_throttle_at_or_below_zero_stops_all_four_whatever_the_commands(void) {
    const float throttles[] = {0.0f, -0.0f, -0.5f, -INFINITY, NAN};
    const Vec3 commands[] = {{1.0f, 1.0f, 1.0f}, {-1.0f, 0.5f, -0.3f}, {0.0f, 0.0f, 0.0f}};
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 3; j++) assert_motors(0.0f, 0.0f, 0.0f, 0.0f, mix(throttles[i], commands[j]));
    }
}

static void test_a_throttle_past_one_is_full_throttle_however_large(void) {
    assert_motors(1.0f, 1.0f, 1.0f, 1.0f, mix(1e30f, vec(0.0f, 0.0f, 0.0f)));
    assert_motors(1.0f, 0.8f, 0.8f, 1.0f, mix(1e30f, vec(0.1f, 0.0f, 0.0f)));
    assert_motors(1.0f, 1.0f, 1.0f, 1.0f, mix(INFINITY, vec(0.0f, 0.0f, 0.0f)));
}

static void test_the_mixer_is_finite_and_in_range_for_any_input(void) {
    const float values[] = {0.0f, 0.5f, 1.0f, -1.0f, 2.0f, 1e30f, -1e30f, INFINITY, -INFINITY, NAN};
    for (int t = 0; t < 10; t++) {
        for (int x = 0; x < 10; x++) {
            for (int y = 0; y < 10; y++) {
                for (int z = 0; z < 10; z++) {
                    assert_motors_in_range(mix(values[t], vec(values[x], values[y], values[z])));
                }
            }
        }
    }
}

static void test_a_roll_or_pitch_error_gives_angle_kp_times_it_as_rate_setpoint(void) {
    Vec3 sp = setpoint(heading(0.0f), target(0.1f, 0.0f, 0.0f, 0.5f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.4f, sp.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, sp.y);

    sp = setpoint(heading(0.0f), target(0.0f, -0.2f, 0.0f, 0.5f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, sp.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.8f, sp.y);

    sp = setpoint(tilt(0.3f, 0.0f), target(0.0f, 0.0f, 0.0f, 0.5f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.2f, sp.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, sp.y);
}

static void test_the_error_takes_the_short_way_round(void) {
    /* From 170 degrees of roll to -170 is 20 degrees more roll through upside down. */
    Vec3 sp = setpoint(tilt(170.0f * DEG, 0.0f), target(-170.0f * DEG, 0.0f, 0.0f, 0.5f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f * 20.0f * DEG, sp.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, sp.y);
}

static void test_the_tilt_rate_setpoint_is_limited_in_magnitude_keeping_its_direction(void) {
    Vec3 sp = setpoint(heading(0.0f), target(1.0f, 0.0f, 0.0f, 0.5f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, sp.x);

    sp = setpoint(heading(0.0f), target(1.0f, 1.0f, 0.0f, 0.5f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.0f, sqrtf(sp.x * sp.x + sp.y * sp.y));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, sp.x, sp.y);
}

static void test_a_gain_whose_product_overflows_still_asks_for_the_limit(void) {
    const float gains[] = {1e20f, 3e38f, INFINITY};
    for (int i = 0; i < 3; i++) {
        params.angle_kp = gains[i];
        Vec3 sp = setpoint(heading(0.0f), target(0.5f, 0.0f, 0.0f, 0.5f));
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, sp.x);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, sp.y);
        sp = setpoint(heading(0.0f), target(0.0f, 0.0f, 0.0f, 0.5f));
        TEST_ASSERT_EQUAL_FLOAT(0.0f, sp.x);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, sp.y);
    }
}

static void test_a_non_positive_or_nan_tilt_rate_limit_allows_no_tilt_rate(void) {
    const float limits[] = {0.0f, -1.0f, NAN};
    for (int i = 0; i < 3; i++) {
        params.tilt_rate_limit_rad_s = limits[i];
        Vec3 sp = setpoint(tilt(0.2f, -0.1f), target(0.0f, 0.0f, 0.5f, 0.5f));
        TEST_ASSERT_EQUAL_FLOAT(0.0f, sp.x);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, sp.y);
        TEST_ASSERT_EQUAL_FLOAT(0.5f, sp.z);
    }
}

static void test_an_estimate_at_the_target_tilt_gives_no_roll_or_pitch_setpoint(void) {
    const float headings[] = {0.0f, 1.0f, 2.5f, -3.0f};
    for (int i = 0; i < 4; i++) {
        Vec3 sp = setpoint(mul(heading(headings[i]), tilt(0.3f, -0.2f)), target(0.3f, -0.2f, 0.0f, 0.5f));
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, sp.x);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, sp.y);
    }
}

static void test_the_same_tilt_under_any_heading_gives_the_same_setpoint(void) {
    ControlTarget t = target(-0.1f, 0.3f, 0.0f, 0.5f);
    Vec3 level_heading = setpoint(tilt(0.2f, 0.1f), t);
    const float headings[] = {1.0f, 2.5f, -3.0f, PI_F};
    for (int i = 0; i < 4; i++) {
        Vec3 sp = setpoint(mul(heading(headings[i]), tilt(0.2f, 0.1f)), t);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, level_heading.x, sp.x);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, level_heading.y, sp.y);
    }
}

static void test_a_nose_up_pitch_past_vertical_stays_a_pitch(void) {
    /* A ZYX yaw relabels a pitch past 90 degrees as a half roll and a half yaw, which would jump the
       setpoint; the swing keeps it a pitch. */
    params.tilt_rate_limit_rad_s = 100.0f;
    const float headings[] = {0.0f, 0.7f};
    for (int i = 0; i < 2; i++) {
        Vec3 below = setpoint(mul(heading(headings[i]), tilt(0.0f, 89.9f * DEG)), hover);
        Vec3 above = setpoint(mul(heading(headings[i]), tilt(0.0f, 90.1f * DEG)), hover);
        Vec3 far = setpoint(mul(heading(headings[i]), tilt(0.0f, 120.0f * DEG)), hover);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, -4.0f * 89.9f * DEG, below.y);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, -4.0f * 90.1f * DEG, above.y);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, -4.0f * 120.0f * DEG, far.y);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, below.x);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, above.x);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, far.x);
    }
}

/* Upside down any way back is as good, but there must be one: the setpoint is the full tilt rate. */
static void test_an_upside_down_estimate_turns_back_at_the_tilt_rate_limit(void) {
    const Quat upside_down[] = {
        {0.0f, 1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f, 0.0f},
        {0.0f, 0.6f, 0.8f, 0.0f},
        {1e-8f, 0.6f, 0.8f, 1e-8f},
    };
    for (int i = 0; i < 4; i++) {
        Vec3 sp = setpoint(upside_down[i], target(0.1f, -0.1f, 0.2f, 0.5f));
        TEST_ASSERT_TRUE(isfinite(sp.x) && isfinite(sp.y));
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.0f, sqrtf(sp.x * sp.x + sp.y * sp.y));
        TEST_ASSERT_EQUAL_FLOAT(0.2f, sp.z);
    }
}

static void test_the_yaw_rate_setpoint_is_the_targets(void) {
    Vec3 sp = setpoint(mul(heading(1.0f), tilt(0.4f, 0.2f)), target(0.0f, 0.0f, -0.7f, 0.5f));
    TEST_ASSERT_EQUAL_FLOAT(-0.7f, sp.z);
}

static void test_until_aligned_every_motor_is_zero_even_on_failsafe(void) {
    params.attitude.align_samples = 3;
    FlightOutput out = still(hover);
    assert_motors(0.0f, 0.0f, 0.0f, 0.0f, out);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_UNALIGNED | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);

    out = still(target(NAN, 0.0f, 0.0f, 0.5f));
    assert_motors(0.0f, 0.0f, 0.0f, 0.0f, out);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_UNALIGNED | FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);

    out = still(hover);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
    assert_motors(0.5f, 0.5f, 0.5f, 0.5f, out);
}

static void test_level_and_still_runs_all_four_at_the_throttle(void) {
    FlightOutput out = still(hover);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
    assert_motors(0.5f, 0.5f, 0.5f, 0.5f, out);
}

static void test_a_right_roll_lowers_the_left_pair_to_roll_back(void) {
    align_level();
    hold_estimate(tilt(0.1f, 0.0f));
    FlightOutput out = still(hover);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.4f, out.rate_setpoint_rad_s.x);
    TEST_ASSERT_TRUE(out.roll_rate_pid.out < 0.0f);
    TEST_ASSERT_TRUE(out.motor_front_left < out.motor_front_right);
    TEST_ASSERT_TRUE(out.motor_rear_left < out.motor_rear_right);
}

static void test_the_rate_error_is_the_setpoint_less_the_bias_corrected_gyro(void) {
    align_level();
    state.attitude.gyro_bias_rad_s = vec(0.05f, -0.02f, 0.01f);
    FlightOutput out = tick(level_frame(vec(0.1f, 0.2f, -0.3f)), target(0.0f, 0.0f, 0.5f, 0.5f));
    /* The estimate turned with the gyro over the tick, so the tilt setpoint is small but not 0. */
    Vec3 sp = out.rate_setpoint_rad_s;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, params.roll_rate.kp * (sp.x - 0.05f), out.roll_rate_pid.p);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, params.pitch_rate.kp * (sp.y - 0.22f), out.pitch_rate_pid.p);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, sp.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, params.yaw_rate.kp * (0.5f + 0.31f), out.yaw_rate_pid.p);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, params.yaw_rate.ki * (0.5f + 0.31f) * DT, out.yaw_rate_pid.i);
}

static void test_d_acts_on_the_measured_rates_derivative_so_a_setpoint_step_does_not_move_it(void) {
    align_level();
    FlightOutput out = tick(level_frame(vec(0.1f, -0.2f, 0.3f)), hover);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -params.roll_rate.kd * 0.1f / DT, out.roll_rate_pid.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -params.pitch_rate.kd * -0.2f / DT, out.pitch_rate_pid.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -params.yaw_rate.kd * 0.3f / DT, out.yaw_rate_pid.d);

    FlightOutput same_rate = tick(level_frame(vec(0.1f, -0.2f, 0.3f)), target(0.2f, 0.1f, 1.0f, 0.5f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, same_rate.roll_rate_pid.d);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, same_rate.pitch_rate_pid.d);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, same_rate.yaw_rate_pid.d);
    TEST_ASSERT_TRUE(same_rate.roll_rate_pid.p != out.roll_rate_pid.p);
    TEST_ASSERT_TRUE(same_rate.yaw_rate_pid.i != out.yaw_rate_pid.i);
}

static void test_the_derivative_low_pass_has_its_cutoff(void) {
    /* RC = 1 / (2 pi fc) of ten ticks: a rate ramp's derivative reaches 1 - 1/e of itself in ten. */
    params.d_cutoff_hz = 1.0f / (2.0f * PI_F * 10.0f * DT);
    const float slope = 5.0f;
    align_level();
    FlightOutput out = {0};
    for (int i = 1; i <= 10; i++) out = tick(level_frame(vec(slope * DT * (float)i, 0.0f, 0.0f)), hover);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -params.roll_rate.kd * slope * (1.0f - expf(-1.0f)), out.roll_rate_pid.d);
    for (int i = 11; i <= 200; i++) out = tick(level_frame(vec(slope * DT * (float)i, 0.0f, 0.0f)), hover);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -params.roll_rate.kd * slope, out.roll_rate_pid.d);
}

static void test_a_nan_cutoff_leaves_the_derivative_unfiltered(void) {
    params.d_cutoff_hz = NAN;
    align_level();
    FlightOutput out = tick(level_frame(vec(0.1f, 0.0f, 0.0f)), hover);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -params.roll_rate.kd * 0.1f / DT, out.roll_rate_pid.d);
}

/* Rates ramping on all three axes, so the derivative D acts on is far from 0 going into a gap. */
static void ramp_rate(void) {
    tick(level_frame(vec(0.1f, 0.1f, 0.1f)), hover);
    tick(level_frame(vec(0.2f, 0.2f, 0.2f)), hover);
    TEST_ASSERT_TRUE(state.rate_derivative_rad_s2.x > 1.0f);
    TEST_ASSERT_TRUE(state.rate_derivative_rad_s2.z > 1.0f);
}

/* After the event, a rate unlike the last one measured: the first rate-loop tick gives D = 0, the
   next one D again, through the filter started afresh. */
static void assert_d_primes_afresh(void) {
    FlightOutput first = tick(level_frame(vec(0.3f, 0.3f, 0.3f)), hover);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, first.flags);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, first.roll_rate_pid.d);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, first.pitch_rate_pid.d);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, first.yaw_rate_pid.d);
    FlightOutput next = tick(level_frame(vec(0.4f, 0.4f, 0.4f)), hover);
    float k = params.d_cutoff_hz > 0.0f ? 1.0f - expf(-2.0f * PI_F * params.d_cutoff_hz * DT) : 1.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -params.roll_rate.kd * k * 0.1f / DT, next.roll_rate_pid.d);
}

static void test_the_first_rate_loop_tick_after_alignment_gives_no_d(void) {
    /* Seeded with a bias by a still window that moved, so the first rate differs from zero. */
    params.attitude.align_samples = 2;
    params.attitude.align_gyro_spread_rad_s = 1.0f;
    tick(level_frame(vec(0.2f, 0.0f, 0.0f)), hover);
    FlightOutput aligned = tick(level_frame(vec(0.0f, 0.1f, 0.0f)), hover);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, aligned.flags);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1f, aligned.gyro_bias_rad_s.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, aligned.roll_rate_pid.d);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, aligned.pitch_rate_pid.d);
}

static void test_the_first_rate_loop_tick_after_a_reset_gives_no_d(void) {
    align_level();
    tick(level_frame(vec(0.1f, 0.1f, 0.1f)), hover);
    flight_reset(&state);
    align_level();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.rate_derivative_rad_s2.x);
    flight_reset(&state);
    hold_estimate(heading(0.0f));
    assert_d_primes_afresh();
}

static void test_the_first_rate_loop_tick_after_failsafe_gives_no_d(void) {
    align_level();
    ramp_rate();
    SensorFrame bad = level_frame(vec(NAN, 0.0f, 0.0f));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, tick(bad, hover).flags);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, tick(bad, hover).flags);
    assert_d_primes_afresh();
}

static void test_the_first_rate_loop_tick_after_zero_throttle_gives_no_d(void) {
    align_level();
    ramp_rate();
    tick(level_frame(vec(0.0f, 0.0f, 0.0f)), target(0.0f, 0.0f, 0.0f, 0.0f));
    assert_d_primes_afresh();
}

static void test_a_filtered_derivative_restarts_from_zero_after_a_gap(void) {
    params.d_cutoff_hz = 20.0f;
    align_level();
    for (int i = 1; i <= 20; i++) tick(level_frame(vec(0.01f * i, 0.01f * i, 0.01f * i)), hover);
    TEST_ASSERT_TRUE(state.rate_derivative_rad_s2.x > 1.0f);
    tick(level_frame(vec(NAN, 0.0f, 0.0f)), hover);
    assert_d_primes_afresh();
}

static void test_a_dt_small_enough_to_overflow_the_derivative_primes_again(void) {
    align_level();
    ramp_rate();
    FlightOutput out = tick_at(level_frame(vec(1.0f, 0.0f, 0.0f)), hover, 1e-40f);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.roll_rate_pid.d);
    TEST_ASSERT_TRUE(isfinite(state.rate_derivative_rad_s2.x));
    FlightOutput next = tick(level_frame(vec(1.1f, 0.0f, 0.0f)), hover);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -params.roll_rate.kd * 0.1f / DT, next.roll_rate_pid.d);
}

/* Ticks with a constant roll rate error until the roll integrator holds something. */
static void wind_up(void) {
    align_level();
    for (int i = 0; i < 20; i++) tick(level_frame(vec(-0.5f, 0.5f, -0.5f)), hover);
    TEST_ASSERT_TRUE(state.roll_rate.i_term > 0.0f);
    TEST_ASSERT_TRUE(state.yaw_rate.i_term > 0.0f);
}

static void test_zero_throttle_stops_the_motors_skips_the_rate_loop_and_clears_its_integrators(void) {
    wind_up();
    const float throttles[] = {0.0f, -0.5f};
    for (int i = 0; i < 2; i++) {
        FlightOutput off = tick(level_frame(vec(-0.5f, 0.5f, -0.5f)), target(0.3f, 0.3f, 1.0f, throttles[i]));
        TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, off.flags);
        assert_motors(0.0f, 0.0f, 0.0f, 0.0f, off);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, off.roll_rate_pid.out);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, off.rate_setpoint_rad_s.x);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.roll_rate.i_term);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pitch_rate.i_term);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, state.yaw_rate.i_term);
    }
    FlightOutput back = tick(level_frame(vec(-0.5f, 0.0f, 0.0f)), hover);
    float error = back.rate_setpoint_rad_s.x + 0.5f;
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, params.roll_rate.ki * error * DT, back.roll_rate_pid.i);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, back.roll_rate_pid.d);
}

static void test_failsafe_runs_all_four_at_the_target_throttle_and_leaves_the_pids_untouched(void) {
    wind_up();
    float i_term = state.roll_rate.i_term;
    FlightOutput out = tick(level_frame(vec(NAN, 0.0f, 0.0f)), target(0.0f, 0.0f, 0.0f, 0.6f));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
    assert_motors(0.6f, 0.6f, 0.6f, 0.6f, out);
    TEST_ASSERT_EQUAL_FLOAT(i_term, state.roll_rate.i_term);

    out = tick(level_frame(vec(0.0f, 0.0f, 0.0f)), target(NAN, 0.0f, 0.0f, 1.5f));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
    assert_motors(1.0f, 1.0f, 1.0f, 1.0f, out);
    TEST_ASSERT_EQUAL_FLOAT(i_term, state.roll_rate.i_term);

    FlightOutput back = tick(level_frame(vec(-0.5f, 0.0f, 0.0f)), hover);
    float error = back.rate_setpoint_rad_s.x + 0.5f;
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, i_term + params.roll_rate.ki * error * DT, back.roll_rate_pid.i);
}

static void test_failsafe_with_a_throttle_that_is_not_finite_stops_the_motors(void) {
    align_level();
    const float throttles[] = {NAN, INFINITY, -INFINITY};
    for (int i = 0; i < 3; i++) {
        FlightOutput out = still(target(0.0f, 0.0f, 0.0f, throttles[i]));
        TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
        assert_motors(0.0f, 0.0f, 0.0f, 0.0f, out);
    }
}

static void test_failsafe_at_zero_throttle_still_leaves_the_pids_untouched(void) {
    wind_up();
    float i_term = state.roll_rate.i_term;
    FlightOutput out = tick(level_frame(vec(NAN, 0.0f, 0.0f)), target(0.0f, 0.0f, 0.0f, 0.0f));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
    assert_motors(0.0f, 0.0f, 0.0f, 0.0f, out);
    TEST_ASSERT_EQUAL_FLOAT(i_term, state.roll_rate.i_term);
}

static ControlTarget in_mode(FlightMode mode, ControlTarget t) {
    t.mode = mode;
    return t;
}

/* POSITION at home on the ground, heading north. */
static ControlTarget position_target(float throttle) {
    ControlTarget t = {.throttle = throttle, .mode = FLIGHT_MODE_POSITION, .latitude_bam = HOME_LAT,
                       .longitude_bam = HOME_LON};
    return t;
}

static ControlTarget mission_target(float throttle) {
    ControlTarget t = {.throttle = throttle, .mode = FLIGHT_MODE_MISSION};
    return t;
}

/* Outside ANGLE, and failing safe on a field the mode reads. */
static ControlTarget unflyable(float throttle) {
    ControlTarget t = position_target(throttle);
    t.heading_rad = NAN;
    return t;
}

static void test_a_mode_the_core_does_not_fly_fails_safe(void) {
    const FlightMode modes[] = {4u, UINT32_MAX};
    for (int i = 0; i < 2; i++) {
        wind_up();
        float i_term = state.roll_rate.i_term;
        FlightOutput out = tick(level_frame(vec(-0.5f, 0.0f, 0.0f)), in_mode(modes[i], hover));
        TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
        TEST_ASSERT_EQUAL_FLOAT(i_term, state.roll_rate.i_term);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.rate_setpoint_rad_s.x);
        flight_reset(&state);
    }
}

static void test_a_failsafe_outside_angle_holds_the_last_collective_whatever_the_throttle(void) {
    align_level();
    still(target(0.0f, 0.0f, 0.0f, 0.6f));
    FlightOutput out = still(unflyable(1.0f));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
    assert_motors(0.6f, 0.6f, 0.6f, 0.6f, out);
    TEST_ASSERT_EQUAL_FLOAT(0.6f, out.collective);
    out = still(unflyable(0.2f));
    assert_motors(0.6f, 0.6f, 0.6f, 0.6f, out);

    /* A failsafe in ANGLE runs at the target throttle, which is then the last collective. */
    out = still(target(NAN, 0.0f, 0.0f, 0.3f));
    assert_motors(0.3f, 0.3f, 0.3f, 0.3f, out);
    assert_motors(0.3f, 0.3f, 0.3f, 0.3f, still(unflyable(1.0f)));

    /* The throttle still switches the motors off, and they then stay off. */
    const float offs[] = {0.0f, -1.0f, NAN, INFINITY};
    for (int i = 0; i < 4; i++) {
        still(target(0.0f, 0.0f, 0.0f, 0.6f));
        out = still(unflyable(offs[i]));
        TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
        assert_motors(0.0f, 0.0f, 0.0f, 0.0f, out);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.collective);
        out = still(unflyable(1.0f));
        assert_motors(0.0f, 0.0f, 0.0f, 0.0f, out);
    }
}

static void test_a_failsafe_after_the_motors_stopped_keeps_them_stopped_outside_angle(void) {
    align_level();
    still(target(0.0f, 0.0f, 0.0f, 0.6f));
    still(target(0.0f, 0.0f, 0.0f, 0.0f));
    assert_motors(0.0f, 0.0f, 0.0f, 0.0f, still(unflyable(0.5f)));

    flight_reset(&state);
    params.attitude.align_samples = 2;
    still(target(0.0f, 0.0f, 0.0f, 0.6f));
    assert_motors(0.0f, 0.0f, 0.0f, 0.0f, still(unflyable(0.5f)));
}

/* Aligned level with a heading, home, and a position and altitude to fly on, at rest at home. */
static void navigable(void) {
    align_level();
    state.attitude.has_heading = true;
    PositionEstimate *estimate = &state.position.estimate;
    TEST_ASSERT_TRUE(geo_reference(&estimate->home, HOME_LAT, HOME_LON));
    estimate->has_home = true;
    estimate->horizontal_valid = true;
    estimate->vertical_valid = true;
}

static float motor_step(FlightOutput a, FlightOutput b) {
    float step = fabsf(a.motor_front_left - b.motor_front_left);
    step = fmaxf(step, fabsf(a.motor_front_right - b.motor_front_right));
    step = fmaxf(step, fabsf(a.motor_rear_right - b.motor_rear_right));
    return fmaxf(step, fabsf(a.motor_rear_left - b.motor_rear_left));
}

static void test_the_position_target_goes_through_the_conversion_from_home(void) {
    navigable();
    ControlTarget t = position_target(1.0f);
    t.latitude_bam = HOME_LAT + 300;
    t.longitude_bam = HOME_LON - 400;
    t.altitude_m = 1.0f;
    still(t);
    FlightOutput out = still(t);
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
    Vec3 ned = geo_ned(&state.position.estimate.home, t.latitude_bam, t.longitude_bam, t.altitude_m);
    TEST_ASSERT_TRUE(ned.x > 1.0f && ned.y < -1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.4f * ned.x, out.velocity_setpoint_m_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.4f * ned.y, out.velocity_setpoint_m_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.75f, out.velocity_setpoint_m_s.z);
}

static void test_without_home_position_still_holds_its_altitude(void) {
    navigable();
    state.position.estimate.has_home = false;
    ControlTarget t = position_target(1.0f);
    t.latitude_bam = HOME_LAT + 300;
    t.altitude_m = 1.0f;
    FlightOutput out = still(t);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity_setpoint_m_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.75f, out.velocity_setpoint_m_s.z);
}

static void test_the_navigation_command_drives_the_angle_loop_and_the_mixer(void) {
    navigable();
    ControlTarget t = position_target(1.0f);
    t.latitude_bam = HOME_LAT + 300;
    t.heading_rad = 0.2f;
    still(t);
    /* Past the priming, which cancels it, the P term shows. */
    state.navigation.velocity_north.i_term = 0.0f;
    FlightOutput out = still(t);
    TEST_ASSERT_TRUE(out.tilt_target_pitch_rad < -0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out.tilt_target_roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 4.0f * out.tilt_target_pitch_rad, out.rate_setpoint_rad_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.4f, out.rate_setpoint_rad_s.z);
    TEST_ASSERT_EQUAL_FLOAT(0.2f, out.heading_target_rad);
    TEST_ASSERT_TRUE(out.acceleration_setpoint_m_s2.x > 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, out.collective);
    TEST_ASSERT_EQUAL_FLOAT(state.collective, out.collective);
    TEST_ASSERT_EQUAL_FLOAT(state.tilt_target_pitch_rad, out.tilt_target_pitch_rad);
    /* Nose down: the front pair lowered. */
    TEST_ASSERT_TRUE(out.motor_front_left < out.motor_rear_left);
    float mean = 0.25f * (out.motor_front_left + out.motor_front_right + out.motor_rear_right + out.motor_rear_left);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, mean);
}

static void test_entering_navigation_from_a_held_angle_tilt_moves_no_motor_much(void) {
    for (int i = 0; i < 3; i++) {
        setUp();
        navigable();
        hold_estimate(tilt(10.0f * DEG, -5.0f * DEG));
        ControlTarget angle = target(10.0f * DEG, -5.0f * DEG, 0.0f, 0.5f);
        still(angle);
        FlightOutput before = still(angle);
        const ControlTarget entered[] = {position_target(1.0f), in_mode(FLIGHT_MODE_ALTITUDE, angle),
                                         mission_target(1.0f)};
        ControlTarget t = entered[i];
        t.throttle = 1.0f;
        FlightOutput after = still(t);
        TEST_ASSERT_EQUAL_UINT32(0, after.flags);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 10.0f * DEG, after.tilt_target_roll_rad);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, -5.0f * DEG, after.tilt_target_pitch_rad);
        TEST_ASSERT_TRUE(motor_step(before, after) < 1e-4f);
    }
}

static void test_entering_navigation_after_zero_throttle_starts_at_the_hover_throttle(void) {
    const FlightMode modes[] = {FLIGHT_MODE_ALTITUDE, FLIGHT_MODE_POSITION, FLIGHT_MODE_MISSION};
    for (int i = 0; i < 3; i++) {
        setUp();
        navigable();
        params.navigation.hover_throttle = 0.45f;
        still(target(10.0f * DEG, -5.0f * DEG, 0.0f, 0.7f));
        still(target(10.0f * DEG, -5.0f * DEG, 0.0f, 0.0f));
        ControlTarget t = position_target(1.0f);
        t.mode = modes[i];
        FlightOutput out = still(t);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.tilt_target_roll_rad);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.tilt_target_pitch_rad);
        assert_motors(0.45f, 0.45f, 0.45f, 0.45f, out);
    }
}

static void test_altitude_flies_the_pilots_tilt_yaw_rate_and_climb_rate(void) {
    navigable();
    ControlTarget t = in_mode(FLIGHT_MODE_ALTITUDE, target(0.1f, -0.2f, 0.3f, 1.0f));
    t.climb_rate_m_s = 1.0f;
    FlightOutput out = still(t);
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
    TEST_ASSERT_EQUAL_FLOAT(0.1f, out.tilt_target_roll_rad);
    TEST_ASSERT_EQUAL_FLOAT(-0.2f, out.tilt_target_pitch_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, out.rate_setpoint_rad_s.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.heading_target_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, DT, state.navigation.altitude_target_m);
}

static void test_upside_down_in_position_the_motors_keep_correcting(void) {
    navigable();
    still(position_target(1.0f));
    hold_estimate(tilt(PI_F, 0.0f));
    FlightOutput out = still(position_target(1.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.1f, out.collective);
    /* At exactly 180 degrees either roll rights it. */
    TEST_ASSERT_TRUE(fabsf(out.motor_front_right - out.motor_front_left) > 0.1f);
}

static void test_without_altitude_altitude_mode_levels_at_the_hover_throttle(void) {
    navigable();
    state.position.estimate.vertical_valid = false;
    FlightOutput out = still(in_mode(FLIGHT_MODE_ALTITUDE, target(30.0f * DEG, 0.0f, 0.0f, 1.0f)));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_ALTITUDE, out.flags);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.tilt_target_roll_rad);
    assert_motors(0.5f, 0.5f, 0.5f, 0.5f, out);
}

static void test_a_target_field_the_mode_reads_that_is_bad_fails_safe(void) {
    navigable();
    ControlTarget bad[11];
    for (int i = 0; i < 6; i++) bad[i] = position_target(1.0f);
    bad[0].latitude_bam = (INT32_C(1) << 30) + 1;
    bad[1].latitude_bam = INT32_MIN;
    bad[2].altitude_m = NAN;
    bad[3].altitude_m = -INFINITY;
    bad[4].heading_rad = NAN;
    bad[5].heading_rad = INFINITY;
    for (int i = 6; i < 11; i++) bad[i] = in_mode(FLIGHT_MODE_ALTITUDE, target(0.0f, 0.0f, 0.0f, 1.0f));
    bad[6].climb_rate_m_s = NAN;
    bad[7].climb_rate_m_s = INFINITY;
    bad[8].roll_rad = NAN;
    bad[9].pitch_rad = -INFINITY;
    bad[10].yaw_rate_rad_s = NAN;
    for (int i = 0; i < 11; i++) {
        FlightOutput out = still(bad[i]);
        TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE, out.flags);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.rate_setpoint_rad_s.x);
    }
}

static void test_each_navigation_mode_ignores_the_target_fields_it_does_not_read(void) {
    navigable();
    ControlTarget position = position_target(1.0f);
    position.latitude_bam = -(INT32_C(1) << 30);
    position.longitude_bam = INT32_MIN;
    position.roll_rad = NAN;
    position.pitch_rad = INFINITY;
    position.yaw_rate_rad_s = NAN;
    position.climb_rate_m_s = NAN;
    TEST_ASSERT_EQUAL_UINT32(0, still(position).flags);
    ControlTarget altitude = in_mode(FLIGHT_MODE_ALTITUDE, target(0.0f, 0.0f, 0.0f, 1.0f));
    altitude.latitude_bam = INT32_MIN;
    altitude.altitude_m = NAN;
    altitude.heading_rad = INFINITY;
    TEST_ASSERT_EQUAL_UINT32(0, still(altitude).flags);
}

static void assert_navigation_cleared(void) {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.navigation.climb.i_term);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.navigation.velocity_north.i_term);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_MODE_ANGLE, state.navigation.mode);
    TEST_ASSERT_FALSE(state.navigation.vertical_running);
    TEST_ASSERT_FALSE(state.navigation.horizontal_running);
}

/* POSITION climbing towards 5 m, so the climb integrator holds something. */
static ControlTarget navigate_up(void) {
    navigable();
    ControlTarget t = position_target(1.0f);
    t.altitude_m = 5.0f;
    t.latitude_bam = HOME_LAT + 300;
    still(t);
    still(t);
    TEST_ASSERT_TRUE(state.navigation.vertical_running);
    TEST_ASSERT_TRUE(state.navigation.climb.i_term != 0.0f);
    TEST_ASSERT_TRUE(state.navigation.velocity_north.i_term != 0.0f);
    return t;
}

static void test_zero_throttle_stops_every_mode_and_clears_the_navigation_loops(void) {
    const float offs[] = {0.0f, -1.0f};
    for (int m = 0; m < 2; m++) {
        for (int i = 0; i < 2; i++) {
            setUp();
            ControlTarget t = navigate_up();
            if (m == 1) t = in_mode(FLIGHT_MODE_ALTITUDE, target(0.0f, 0.0f, 0.0f, 1.0f));
            t.throttle = offs[i];
            FlightOutput out = still(t);
            TEST_ASSERT_EQUAL_UINT32(0, out.flags);
            assert_motors(0.0f, 0.0f, 0.0f, 0.0f, out);
            TEST_ASSERT_EQUAL_FLOAT(0.0f, out.collective);
            assert_navigation_cleared();
        }
    }
}

static void test_a_failsafe_tick_leaves_the_navigation_loops_as_they_were(void) {
    const float throttles[] = {1.0f, 0.0f, NAN};
    for (int i = 0; i < 3; i++) {
        setUp();
        ControlTarget t = navigate_up();
        NavigationState before = state.navigation;
        float collective = state.collective;
        t.throttle = throttles[i];
        FlightOutput out = tick(level_frame(vec(NAN, 0.0f, 0.0f)), t);
        TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE, out.flags);
        float motors = i == 0 ? collective : 0.0f;
        assert_motors(motors, motors, motors, motors, out);
        TEST_ASSERT_EQUAL_FLOAT(before.climb.i_term, state.navigation.climb.i_term);
        TEST_ASSERT_EQUAL_FLOAT(before.velocity_north.i_term, state.navigation.velocity_north.i_term);
        TEST_ASSERT_EQUAL_UINT32(before.mode, state.navigation.mode);
        TEST_ASSERT_TRUE(state.navigation.vertical_running);
        TEST_ASSERT_TRUE(state.navigation.horizontal_running);
    }
}

static void test_a_non_finite_throttle_fails_safe_in_altitude_and_position(void) {
    const float throttles[] = {NAN, INFINITY, -INFINITY};
    for (int m = 0; m < 2; m++) {
        for (int i = 0; i < 3; i++) {
            setUp();
            ControlTarget t = navigate_up();
            if (m == 1) t = in_mode(FLIGHT_MODE_ALTITUDE, target(0.0f, 0.0f, 0.0f, 1.0f));
            NavigationState before = state.navigation;
            t.throttle = throttles[i];
            FlightOutput out = still(t);
            TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE, out.flags);
            assert_motors(0.0f, 0.0f, 0.0f, 0.0f, out);
            TEST_ASSERT_EQUAL_FLOAT(before.climb.i_term, state.navigation.climb.i_term);
            TEST_ASSERT_EQUAL_FLOAT(before.velocity_north.i_term, state.navigation.velocity_north.i_term);
            TEST_ASSERT_EQUAL_UINT32(before.mode, state.navigation.mode);
            TEST_ASSERT_TRUE(state.navigation.vertical_running);
            TEST_ASSERT_TRUE(state.navigation.horizontal_running);
        }
    }
}

static void test_angle_clears_the_navigation_loops_so_entering_again_primes_them(void) {
    ControlTarget t = navigate_up();
    still(target(0.0f, 0.0f, 0.0f, 0.4f));
    assert_navigation_cleared();
    /* At its altitude, so the climb integrator can take the collective over. */
    t.altitude_m = 0.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.4f, still(t).collective);
}

static void test_navigation_outputs_are_finite_and_in_range_for_any_params(void) {
    const float values[] = {0.0f, 0.5f, -2.0f, 3e38f, -3e38f, INFINITY, NAN};
    for (int a = 0; a < 7; a++) {
        for (int b = 0; b < 7; b++) {
            setUp();
            params.navigation.hover_throttle = values[a];
            params.navigation.min_collective = values[b];
            params.navigation.max_tilt_rad = values[a];
            params.navigation.max_descent_acceleration_m_s2 = values[b];
            params.navigation.velocity.kp = values[b];
            params.navigation.climb.kp = values[a];
            params.navigation.heading_kp = values[b];
            params.navigation.acceptance_radius_m = values[a];
            navigable();
            const Waypoint route[2] = {{HOME_LAT + 300, HOME_LON, 2.0f}, {HOME_LAT, HOME_LON + 300, 1.0f}};
            TEST_ASSERT_TRUE(flight_load_mission(&state, route, 2, 0));
            ControlTarget t = position_target(1.0f);
            t.latitude_bam = HOME_LAT + 300;
            t.altitude_m = 2.0f;
            t.heading_rad = 1.0f;
            for (int c = 0; c < 3; c++) {
                assert_motors_in_range(still(t));
                assert_motors_in_range(still(in_mode(FLIGHT_MODE_ALTITUDE, target(values[c], 0.1f, 0.0f, 1.0f))));
                assert_motors_in_range(still(mission_target(1.0f)));
            }
        }
    }
}

static void test_mission_flies_its_waypoint_through_the_cascade_facing_along_the_leg(void) {
    navigable();
    const Waypoint route[1] = {{HOME_LAT + 300, HOME_LON - 400, 1.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, route, 1, 0));
    still(mission_target(1.0f));
    FlightOutput out = still(mission_target(1.0f));
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
    Vec3 ned = geo_ned(&state.position.estimate.home, route[0].latitude_bam, route[0].longitude_bam, 1.0f);
    TEST_ASSERT_TRUE(ned.x > 1.0f && ned.y < -1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.4f * ned.x, out.velocity_setpoint_m_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.4f * ned.y, out.velocity_setpoint_m_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.75f, out.velocity_setpoint_m_s.z);
    /* The leg starts where the quad entered MISSION, at home. */
    TEST_ASSERT_EQUAL_FLOAT(atan2f(ned.y, ned.x), out.heading_target_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, out.rate_setpoint_rad_s.z);
}

static void test_mission_output_carries_the_index_it_moves_on_to(void) {
    navigable();
    const Waypoint route[2] = {{HOME_LAT, HOME_LON, 0.0f}, {HOME_LAT + 300, HOME_LON, 1.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, route, 2, 0));
    FlightOutput out = still(mission_target(1.0f));
    TEST_ASSERT_EQUAL_UINT32(1, state.mission.index);
    TEST_ASSERT_EQUAL_UINT32(1, out.mission_index);
    TEST_ASSERT_TRUE(out.velocity_setpoint_m_s.x > 0.1f);
}

static void test_mission_reaches_a_waypoint_within_the_params_radius(void) {
    navigable();
    params.navigation.acceptance_radius_m = 3.0f;
    const Waypoint route[2] = {{HOME_LAT, HOME_LON, 2.0f}, {HOME_LAT + 300, HOME_LON, 1.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, route, 2, 0));
    TEST_ASSERT_EQUAL_UINT32(1, still(mission_target(1.0f)).mission_index);
}

static void test_an_empty_mission_holds_the_heading_the_quad_has(void) {
    navigable();
    hold_estimate(heading(0.6f));
    FlightOutput out = still(mission_target(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, out.heading_target_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, out.rate_setpoint_rad_s.z);
}

static void test_a_failsafe_or_stopped_tick_leaves_the_mission_index(void) {
    navigable();
    const Waypoint route[2] = {{HOME_LAT, HOME_LON, 0.0f}, {HOME_LAT + 300, HOME_LON, 1.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, route, 2, 0));
    FlightOutput out = tick(level_frame(vec(NAN, 0.0f, 0.0f)), mission_target(1.0f));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE, out.flags);
    TEST_ASSERT_EQUAL_UINT32(0, out.mission_index);
    out = still(mission_target(NAN));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE, out.flags);
    out = still(mission_target(0.0f));
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
    TEST_ASSERT_EQUAL_UINT32(0, state.mission.index);
    TEST_ASSERT_EQUAL_UINT32(1, still(mission_target(1.0f)).mission_index);
}

static void test_mission_reads_no_target_field_but_the_throttle(void) {
    navigable();
    const Waypoint route[1] = {{HOME_LAT + 300, HOME_LON - 400, 1.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, route, 1, 0));
    FlightOutput plain = still(mission_target(1.0f));
    setUp();
    navigable();
    TEST_ASSERT_TRUE(flight_load_mission(&state, route, 1, 0));
    ControlTarget t = mission_target(1.0f);
    t.roll_rad = NAN;
    t.pitch_rad = INFINITY;
    t.yaw_rate_rad_s = NAN;
    t.climb_rate_m_s = -INFINITY;
    t.latitude_bam = INT32_MIN;
    t.longitude_bam = INT32_MIN;
    t.altitude_m = NAN;
    t.heading_rad = INFINITY;
    FlightOutput out = still(t);
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
    TEST_ASSERT_EQUAL_MEMORY(&plain, &out, sizeof out);
}

static void test_entering_mission_again_starts_from_where_the_quad_is(void) {
    for (int i = 0; i < 2; i++) {
        setUp();
        navigable();
        /* Empty, so it holds where it was entered. */
        still(mission_target(1.0f));
        state.position.estimate.position_m = vec(5.0f, 0.0f, 0.0f);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f, still(mission_target(1.0f)).velocity_setpoint_m_s.x);
        still(i == 0 ? position_target(1.0f) : mission_target(0.0f));
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, still(mission_target(1.0f)).velocity_setpoint_m_s.x);
    }
}

static void test_a_mission_reload_continues_from_the_index_it_carries(void) {
    navigable();
    const Waypoint route[3] = {
        {HOME_LAT + 300, HOME_LON, 1.0f}, {HOME_LAT, HOME_LON + 400, 1.0f}, {HOME_LAT - 300, HOME_LON, 1.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, route, 3, 0));
    TEST_ASSERT_TRUE(still(mission_target(1.0f)).velocity_setpoint_m_s.x > 0.1f);
    TEST_ASSERT_TRUE(flight_load_mission(&state, route, 3, 2));
    FlightOutput out = still(mission_target(1.0f));
    TEST_ASSERT_EQUAL_UINT32(2, out.mission_index);
    TEST_ASSERT_TRUE(out.velocity_setpoint_m_s.x < -0.1f);
}

static void test_without_position_mission_holds_level_with_altitude_and_heading_held(void) {
    /* Empty without a horizontal estimate, then a mission without home. */
    for (int i = 0; i < 2; i++) {
        setUp();
        navigable();
        PositionEstimate *estimate = &state.position.estimate;
        if (i == 0) estimate->horizontal_valid = false;
        if (i == 1) {
            estimate->has_home = false;
            const Waypoint route[2] = {{HOME_LAT + 300, HOME_LON - 400, 5.0f}, {HOME_LAT, HOME_LON, 5.0f}};
            TEST_ASSERT_TRUE(flight_load_mission(&state, route, 2, 0));
        }
        hold_estimate(heading(0.6f));
        estimate->position_m = vec(0.0f, 0.0f, -5.0f);
        still(mission_target(1.0f));
        /* Sunk a metre and yawed right. */
        hold_estimate(heading(0.9f));
        estimate->position_m = vec(0.0f, 0.0f, -4.0f);
        FlightOutput out = still(mission_target(1.0f));
        TEST_ASSERT_EQUAL_UINT32(i == 0 ? FLIGHT_FLAG_NO_POSITION : 0, out.flags);
        TEST_ASSERT_EQUAL_UINT32(0, out.mission_index);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.tilt_target_roll_rad);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.tilt_target_pitch_rad);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity_setpoint_m_s.x);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.75f, out.velocity_setpoint_m_s.z);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, out.heading_target_rad);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.6f, out.rate_setpoint_rad_s.z);
    }
}

static void test_without_altitude_mission_levels_at_the_hover_throttle_and_keeps_its_index(void) {
    navigable();
    state.position.estimate.vertical_valid = false;
    const Waypoint route[2] = {{HOME_LAT, HOME_LON, 0.0f}, {HOME_LAT + 300, HOME_LON, 1.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, route, 2, 0));
    FlightOutput out = still(mission_target(1.0f));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_ALTITUDE, out.flags);
    TEST_ASSERT_EQUAL_UINT32(0, out.mission_index);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.tilt_target_pitch_rad);
    assert_motors(0.5f, 0.5f, 0.5f, 0.5f, out);
}

static void test_mission_holds_the_heading_the_quad_has_when_its_heading_becomes_known(void) {
    navigable();
    state.attitude.has_heading = false;
    hold_estimate(heading(0.3f));
    still(mission_target(1.0f));
    state.attitude.has_heading = true;
    hold_estimate(heading(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, still(mission_target(1.0f)).heading_target_rad);
    hold_estimate(heading(1.2f));
    FlightOutput out = still(mission_target(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, out.heading_target_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.4f, out.rate_setpoint_rad_s.z);
}

static void test_angle_ignores_the_target_fields_it_does_not_read(void) {
    align_level();
    ControlTarget t = target(0.1f, -0.1f, 0.2f, 0.5f);
    FlightOutput plain = still(t);
    flight_reset(&state);
    align_level();
    t.climb_rate_m_s = NAN;
    t.latitude_bam = INT32_MIN;
    t.altitude_m = INFINITY;
    t.heading_rad = NAN;
    FlightOutput out = still(t);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
    TEST_ASSERT_EQUAL_MEMORY(&plain, &out, sizeof out);
}

/* The field is not finite, so the magnetometer is left out like the others. */
static void test_a_fresh_barometer_and_gps_are_ignored_for_now(void) {
    align_level();
    FlightOutput plain = still(hover);
    flight_reset(&state);
    align_level();
    SensorFrame frame = level_frame(vec(0.0f, 0.0f, 0.0f));
    frame.mag_ut = vec(NAN, 20.0f, 40.0f);
    frame.pressure_pa = NAN;
    frame.gps = (GpsFix){.latitude_bam = INT32_MIN, .longitude_bam = 5, .velocity_m_s = {INFINITY, 0.0f, 0.0f}};
    frame.fresh = SENSOR_FRESH_MAG | SENSOR_FRESH_BARO | SENSOR_FRESH_GPS;
    FlightOutput out = tick(frame, hover);
    TEST_ASSERT_EQUAL_MEMORY(&plain, &out, sizeof out);
}

static void with_magnetometer(void) {
    params.attitude.mag_kp = 1.0f;
    params.attitude.mag_min_horizontal_ut = 5.0f;
    params.attitude.mag_timeout_s = 9.5f * DT;
}

/* Level and still, the field pointing right: north is to the right, so the quad faces west. */
static SensorFrame with_field(uint32_t fresh) {
    SensorFrame frame = level_frame(vec(0.0f, 0.0f, 0.0f));
    frame.mag_ut = vec(0.0f, 20.0f, 45.0f);
    frame.fresh = fresh;
    return frame;
}

static void test_a_fresh_field_gives_the_heading_until_the_magnetometer_times_out(void) {
    with_magnetometer();
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, tick(with_field(SENSOR_FRESH_BARO | SENSOR_FRESH_GPS), hover).flags);
    FlightOutput out = tick(with_field(SENSOR_FRESH_MAG), hover);
    TEST_ASSERT_EQUAL_UINT32(NO_ESTIMATE, out.flags);
    TEST_ASSERT_TRUE(state.attitude.has_heading);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -PI_F / 2.0f, 2.0f * atan2f(out.attitude.z, out.attitude.w));
    for (int i = 0; i < 9; i++) TEST_ASSERT_EQUAL_UINT32(NO_ESTIMATE, tick(with_field(0), hover).flags);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, tick(with_field(0), hover).flags);
    TEST_ASSERT_EQUAL_UINT32(NO_ESTIMATE, tick(with_field(SENSOR_FRESH_MAG), hover).flags);
}

static void test_a_magnetometer_timeout_of_0_keeps_no_heading_whatever_the_field(void) {
    with_magnetometer();
    params.attitude.mag_timeout_s = 0.0f;
    FlightOutput m3[20];
    for (int fields = 0; fields < 2; fields++) {
        flight_reset(&state);
        for (int i = 0; i < 20; i++) {
            SensorFrame frame = with_field(fields ? SENSOR_FRESH_MAG : 0);
            frame.gyro_rad_s = vec(0.0f, 0.0f, 0.1f);
            FlightOutput out = tick(frame, hover);
            TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
            if (fields) {
                TEST_ASSERT_EQUAL_MEMORY(&m3[i], &out, sizeof out);
            } else {
                m3[i] = out;
            }
        }
    }
}

static void test_the_estimator_compensates_the_acceleration_the_position_estimate_holds(void) {
    with_magnetometer();
    params.attitude.compensated_kp = 1.0f;
    for (int valid = 0; valid < 2; valid++) {
        flight_reset(&state);
        tick(with_field(SENSOR_FRESH_MAG), hover);
        /* Accelerating east, a level reading means a tilt; uncompensated, kp = 0 corrects nothing. */
        state.position.acceleration_m_s2 = vec(0.0f, 3.0f, 0.0f);
        state.position.acceleration_valid = valid;
        Quat before = state.attitude.attitude;
        FlightOutput out = tick(with_field(SENSOR_FRESH_MAG), hover);
        float moved = fabsf(out.attitude.x - before.x) + fabsf(out.attitude.y - before.y);
        if (valid) {
            TEST_ASSERT_TRUE(moved > 1e-4f);
        } else {
            TEST_ASSERT_EQUAL_FLOAT(0.0f, moved);
        }
    }
}

/* Timeouts between whole ticks, so float sums of DT cannot land on them. */
static void with_position(void) {
    PositionParams position = {.horizontal_tau_s = 2.5f, .vertical_tau_s = 5.0f, .gps_timeout_s = 0.101f,
                               .baro_timeout_s = 0.041f, .acceleration_cutoff_hz = 2.0f};
    params.position = position;
}

static SensorFrame with_fix(SensorFrame frame, int32_t north_bam, Vec3 velocity) {
    GpsFix fix = {HOME_LAT + north_bam, HOME_LON, velocity};
    frame.gps = fix;
    frame.fresh |= SENSOR_FRESH_GPS;
    return frame;
}

static SensorFrame with_pressure(SensorFrame frame, float pressure_pa) {
    frame.pressure_pa = pressure_pa;
    frame.fresh |= SENSOR_FRESH_BARO;
    return frame;
}

static void test_no_altitude_and_no_position_follow_the_reference_home_and_their_timeouts(void) {
    with_position();
    SensorFrame level = level_frame(vec(0.0f, 0.0f, 0.0f));
    const uint32_t neither = FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE;
    TEST_ASSERT_EQUAL_UINT32(neither, tick(level, hover).flags);
    SensorFrame unread = with_fix(with_pressure(level, 98000.0f), 0, vec(0.0f, 0.0f, 0.0f));
    unread.fresh = 0;
    TEST_ASSERT_EQUAL_UINT32(neither, tick(unread, hover).flags);
    FlightOutput out = tick(with_pressure(level, 98000.0f), hover);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | FLIGHT_FLAG_NO_POSITION, out.flags);
    out = tick(with_fix(with_pressure(level, 98000.0f), 0, vec(0.0f, 0.0f, 0.0f)), hover);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING, out.flags);
    TEST_ASSERT_EQUAL_INT32(HOME_LAT, out.home_latitude_bam);
    TEST_ASSERT_EQUAL_INT32(HOME_LON, out.home_longitude_bam);
    for (int i = 0; i < 20; i++) TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING, tick(level, hover).flags);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING | FLIGHT_FLAG_NO_ALTITUDE, tick(level, hover).flags);
    for (int i = 0; i < 29; i++) tick(level, hover);
    TEST_ASSERT_EQUAL_UINT32(neither, tick(level, hover).flags);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_NO_HEADING, tick(with_fix(with_pressure(level, 98000.0f), 0, vec(0.0f, 0.0f, 0.0f)), hover).flags);
}

/* The heading from the field, home and the reference all on the first, aligning, frame. */
static void test_position_flies_on_the_estimate_the_core_makes(void) {
    with_position();
    with_magnetometer();
    ControlTarget t = position_target(1.0f);
    t.latitude_bam = HOME_LAT + 300;
    t.heading_rad = -PI_F / 2.0f;
    FlightOutput out = tick(with_fix(with_pressure(with_field(SENSOR_FRESH_MAG), 98000.0f), 0, vec(0.0f, 0.0f, 0.0f)), t);
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
    Vec3 ned = geo_ned(&state.position.estimate.home, t.latitude_bam, t.longitude_bam, 0.0f);
    TEST_ASSERT_TRUE(ned.x > 2.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.4f * ned.x, out.velocity_setpoint_m_s.x);
    out = tick(with_field(SENSOR_FRESH_MAG), t);
    TEST_ASSERT_EQUAL_UINT32(0, out.flags);
    TEST_ASSERT_EQUAL_FLOAT(state.position.estimate.position_m.x, out.position_m.x);
    TEST_ASSERT_EQUAL_FLOAT(state.position.estimate.velocity_m_s.x, out.velocity_m_s.x);
    TEST_ASSERT_TRUE(out.velocity_setpoint_m_s.x > 1.0f);
}

/* A gyro reading that is not finite, which the attitude estimator rejects, with a fix and a pressure. */
static SensorFrame rejected_frame(void) {
    return with_fix(with_pressure(level_frame(vec(NAN, 0.0f, 0.0f)), 97000.0f), 900, vec(1.0f, 0.0f, 0.0f));
}

static void test_a_frame_the_estimator_rejects_carries_the_estimate_on_at_its_velocity_and_reads_nothing(void) {
    with_position();
    SensorFrame level = level_frame(vec(0.0f, 0.0f, 0.0f));
    tick(with_fix(with_pressure(level, 98000.0f), 0, vec(0.0f, 0.0f, 0.0f)), hover);
    tick(level, hover);
    state.position.estimate.velocity_m_s = vec(1.0f, -2.0f, 0.5f);
    PositionState before = state.position;
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING, tick(rejected_frame(), hover).flags);
    const PositionState *after = &state.position;
    TEST_ASSERT_EQUAL_FLOAT(before.estimate.position_m.x + 1.0f * DT, after->estimate.position_m.x);
    TEST_ASSERT_EQUAL_FLOAT(before.estimate.position_m.y - 2.0f * DT, after->estimate.position_m.y);
    TEST_ASSERT_EQUAL_FLOAT(before.estimate.position_m.z + 0.5f * DT, after->estimate.position_m.z);
    TEST_ASSERT_EQUAL_MEMORY(&before.estimate.velocity_m_s, &after->estimate.velocity_m_s, sizeof(Vec3));
    TEST_ASSERT_EQUAL_MEMORY(&before.correction_m_s2, &after->correction_m_s2, sizeof(Vec3));
    TEST_ASSERT_EQUAL_FLOAT(before.gps_age_s + DT, after->gps_age_s);
    TEST_ASSERT_EQUAL_FLOAT(before.baro_age_s + DT, after->baro_age_s);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, after->fix_velocity_m_s.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, after->baro_altitude_m);
}

/* 40 rejected frames and 10 taken between two fixes: the interval is 50 ticks, not 10. */
static void test_frames_the_estimator_rejects_count_in_the_interval_between_fixes(void) {
    with_position();
    SensorFrame level = level_frame(vec(0.0f, 0.0f, 0.0f));
    tick(with_fix(level, 0, vec(0.0f, 0.0f, 0.0f)), hover);
    for (int i = 0; i < 40; i++) tick(rejected_frame(), hover);
    for (int i = 0; i < 9; i++) tick(level, hover);
    tick(with_fix(level, 0, vec(0.5f, 0.0f, 0.0f)), hover);
    TEST_ASSERT_TRUE(state.position.acceleration_valid);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5.0f, state.position.acceleration_m_s2.x);
}

static void test_a_long_run_of_frames_the_estimator_rejects_sets_no_altitude_and_no_position(void) {
    with_position();
    tick(with_fix(with_pressure(level_frame(vec(0.0f, 0.0f, 0.0f)), 98000.0f), 0, vec(0.0f, 0.0f, 0.0f)), hover);
    for (int i = 1; i <= 60; i++) {
        uint32_t expected = FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | (i >= 21 ? FLIGHT_FLAG_NO_ALTITUDE : 0u) |
                            (i >= 51 ? FLIGHT_FLAG_NO_POSITION : 0u);
        TEST_ASSERT_EQUAL_UINT32(expected, tick(rejected_frame(), hover).flags);
    }
}

static void test_a_target_that_fails_safe_still_lets_the_position_estimate_take_the_frame(void) {
    with_position();
    FlightOutput out = tick(with_fix(with_pressure(level_frame(vec(0.0f, 0.0f, 0.0f)), 98000.0f), 0, vec(0.0f, 0.0f, 0.0f)),
                            target(NAN, 0.0f, 0.0f, 0.5f));
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING, out.flags);
    TEST_ASSERT_TRUE(state.position.estimate.has_home);
}

/* A window that is not still starts again, and with it the pressures it held. */
static void test_the_reference_is_the_mean_pressure_of_the_window_that_aligned(void) {
    with_position();
    params.attitude.align_samples = 2;
    SensorFrame level = level_frame(vec(0.0f, 0.0f, 0.0f));
    SensorFrame shoved = level;
    shoved.accel_m_s2.x = 3.0f;
    tick(with_pressure(level, 90000.0f), hover);
    tick(with_pressure(shoved, 91000.0f), hover);
    TEST_ASSERT_FALSE(state.attitude.aligned);
    tick(with_pressure(level, 98000.0f), hover);
    tick(with_pressure(level, 98010.0f), hover);
    TEST_ASSERT_TRUE(state.attitude.aligned);
    TEST_ASSERT_EQUAL_FLOAT(98005.0f, state.position.reference_pa);
}

/* Held tilted and still, the accelerometer reads gravity on the tilted axes; taken as level it would
   be 2.9 m/s^2 sideways. */
static void test_the_position_estimate_takes_the_accelerometer_through_the_attitude_estimate(void) {
    with_position();
    SensorFrame tilted = level_frame(vec(0.0f, 0.0f, 0.0f));
    tilted.accel_m_s2 = vec(0.0f, -G_M_S2 * sinf(0.3f), -G_M_S2 * cosf(0.3f));
    tick(with_fix(with_pressure(tilted, 98000.0f), 0, vec(0.0f, 0.0f, 0.0f)), hover);
    for (int i = 0; i < 100; i++) tick(tilted, hover);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, state.position.estimate.velocity_m_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, state.position.estimate.velocity_m_s.z);
}

static void test_the_core_makes_the_gps_acceleration_from_the_velocity_change_between_fixes(void) {
    with_position();
    SensorFrame level = level_frame(vec(0.0f, 0.0f, 0.0f));
    tick(with_fix(level, 0, vec(0.0f, 0.0f, 0.0f)), hover);
    for (int i = 0; i < 24; i++) tick(level, hover);
    tick(with_fix(level, 0, vec(0.5f, -0.25f, 0.0f)), hover);
    TEST_ASSERT_TRUE(state.position.acceleration_valid);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, state.position.acceleration_m_s2.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -5.0f, state.position.acceleration_m_s2.y);
}

static void test_the_collective_is_what_the_mixer_gets(void) {
    params.attitude.align_samples = 2;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, still(hover).collective);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, still(hover).collective);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, still(target(0.0f, 0.0f, 0.0f, 1.5f)).collective);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, still(target(0.0f, 0.0f, 0.0f, 0.0f)).collective);
    TEST_ASSERT_EQUAL_FLOAT(0.7f, still(target(NAN, 0.0f, 0.0f, 0.7f)).collective);
}

static void test_the_tilt_target_is_the_targets_while_the_rate_loop_runs(void) {
    align_level();
    FlightOutput out = still(target(0.1f, -0.2f, 0.0f, 0.5f));
    TEST_ASSERT_EQUAL_FLOAT(0.1f, out.tilt_target_roll_rad);
    TEST_ASSERT_EQUAL_FLOAT(-0.2f, out.tilt_target_pitch_rad);
    out = still(target(0.1f, -0.2f, 0.0f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.tilt_target_roll_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.tilt_target_pitch_rad);
}

static void test_the_output_carries_the_estimate_home_and_the_mission_index(void) {
    align_level();
    const Waypoint items[3] = {{0, 0, 1.0f}, {1, 1, 2.0f}, {2, 2, 3.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, items, 3, 1));
    PositionEstimate *estimate = &state.position.estimate;
    estimate->position_m = vec(1.0f, -2.0f, -3.0f);
    estimate->velocity_m_s = vec(0.5f, 0.25f, -0.125f);
    TEST_ASSERT_TRUE(geo_reference(&estimate->home, -1000, 2000));
    FlightOutput out = still(hover);
    TEST_ASSERT_EQUAL_UINT32(1, out.mission_index);
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, out.position_m.y);
    TEST_ASSERT_EQUAL_FLOAT(-0.125f, out.velocity_m_s.z);
    /* Until home exists, whatever the reference holds is not home. */
    TEST_ASSERT_EQUAL_INT32(0, out.home_latitude_bam);
    TEST_ASSERT_EQUAL_INT32(0, out.home_longitude_bam);
    estimate->has_home = true;
    out = still(hover);
    TEST_ASSERT_EQUAL_INT32(-1000, out.home_latitude_bam);
    TEST_ASSERT_EQUAL_INT32(2000, out.home_longitude_bam);
}

static void test_a_mission_load_goes_to_the_state_and_a_bad_one_is_refused(void) {
    const Waypoint items[2] = {{10, -20, 1.0f}, {30, -40, 2.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, items, 2, 5));
    TEST_ASSERT_EQUAL_UINT32(2, state.mission.count);
    TEST_ASSERT_EQUAL_UINT32(1, state.mission.index);
    TEST_ASSERT_EQUAL_INT32(-40, state.mission.items[1].longitude_bam);
    const Waypoint bad[1] = {{0, 0, NAN}};
    TEST_ASSERT_FALSE(flight_load_mission(&state, bad, 1, 0));
    TEST_ASSERT_EQUAL_UINT32(2, state.mission.count);
}

static void test_a_bad_target_still_lets_the_estimator_take_the_frame(void) {
    align_level();
    const ControlTarget bad[] = {
        target(NAN, 0.0f, 0.0f, 0.5f),
        target(0.0f, INFINITY, 0.0f, 0.5f),
        target(0.0f, 0.0f, NAN, 0.5f),
        target(0.0f, 0.0f, 0.0f, NAN),
    };
    for (int i = 0; i < 4; i++) {
        float before = state.attitude.attitude.x;
        FlightOutput out = tick(level_frame(vec(1.0f, 0.0f, 0.0f)), bad[i]);
        TEST_ASSERT_EQUAL_UINT32(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, out.flags);
        TEST_ASSERT_TRUE(state.attitude.attitude.x > before);
        TEST_ASSERT_EQUAL_FLOAT(state.attitude.attitude.x, out.attitude.x);
    }
}

static void test_the_quad_seeds_the_gyro_bias_from_a_still_window(void) {
    params.attitude.align_samples = 10;
    for (int i = 0; i < 10; i++) tick(level_frame(vec(0.01f, -0.02f, 0.03f)), hover);
    FlightOutput out = tick(level_frame(vec(0.01f, -0.02f, 0.03f)), hover);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.01f, out.gyro_bias_rad_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, -0.02f, out.gyro_bias_rad_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.03f, out.gyro_bias_rad_s.z);
    /* Seeded, a gyro reading only its bias leaves no rate error. */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out.roll_rate_pid.p);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out.yaw_rate_pid.p);
}

static void test_reset_clears_the_pids_the_rate_loop_and_the_estimator(void) {
    wind_up();
    tick(level_frame(vec(0.5f, 0.5f, 0.5f)), hover);
    TEST_ASSERT_TRUE(state.rate_derivative_rad_s2.x != 0.0f);
    flight_reset(&state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.roll_rate.i_term);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pitch_rate.i_term);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.yaw_rate.i_term);
    TEST_ASSERT_FALSE(state.rate_primed);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.last_rate_rad_s.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.rate_derivative_rad_s2.x);
    TEST_ASSERT_FALSE(state.attitude.aligned);
}

static void test_reset_clears_the_mission_the_estimate_and_the_collective(void) {
    align_level();
    const Waypoint items[2] = {{10, -20, 1.0f}, {30, -40, 2.0f}};
    TEST_ASSERT_TRUE(flight_load_mission(&state, items, 2, 1));
    state.position.estimate.has_home = true;
    state.position.estimate.horizontal_valid = true;
    state.position.estimate.position_m = vec(1.0f, 2.0f, 3.0f);
    state.position.acceleration_m_s2 = vec(1.0f, 0.0f, 0.0f);
    state.position.acceleration_valid = true;
    state.attitude.has_heading = true;
    still(target(0.1f, -0.2f, 0.0f, 0.5f));
    TEST_ASSERT_EQUAL_FLOAT(0.1f, state.tilt_target_roll_rad);
    TEST_ASSERT_EQUAL_FLOAT(-0.2f, state.tilt_target_pitch_rad);
    state.navigation.velocity_north.i_term = 0.5f;
    state.navigation.velocity_east.i_term = -0.5f;
    state.navigation.climb.i_term = 0.25f;
    state.navigation.vertical_running = true;
    flight_reset(&state);
    TEST_ASSERT_EQUAL_UINT32(0, state.mission.count);
    TEST_ASSERT_EQUAL_UINT32(0, state.mission.index);
    TEST_ASSERT_FALSE(state.position.estimate.has_home);
    TEST_ASSERT_FALSE(state.position.estimate.horizontal_valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.position.estimate.position_m.x);
    TEST_ASSERT_FALSE(state.position.acceleration_valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.position.acceleration_m_s2.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.navigation.velocity_north.i_term);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.navigation.velocity_east.i_term);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.navigation.climb.i_term);
    TEST_ASSERT_FALSE(state.navigation.vertical_running);
    TEST_ASSERT_FALSE(state.attitude.has_heading);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.collective);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.tilt_target_roll_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.tilt_target_pitch_rad);
}

static void test_outputs_are_finite_and_in_range_for_any_input(void) {
    const float values[] = {0.0f, 0.5f, -2.0f, 3e38f, -3e38f, INFINITY, NAN};
    for (int a = 0; a < 7; a++) {
        for (int b = 0; b < 7; b++) {
            flight_reset(&state);
            params = defaults;
            params.angle_kp = values[a];
            params.roll_rate.kd = values[b];
            params.roll_rate.out_limit = values[a];
            params.d_cutoff_hz = values[b];
            align_level();
            for (int c = 0; c < 7; c++) {
                assert_motors_in_range(tick(level_frame(vec(values[c], 0.1f, values[b])), target(values[a], 0.1f, values[c], 0.5f)));
                assert_motors_in_range(tick(level_frame(vec(0.1f, values[a], 0.0f)), target(0.2f, values[b], 0.0f, values[c])));
            }
        }
    }
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_throttle_alone_moves_all_four_motors_equally);
    RUN_TEST(test_each_command_moves_the_motors_its_sign_says);
    RUN_TEST(test_a_command_past_the_range_keeps_its_difference_by_shifting_all_four);
    RUN_TEST(test_a_throttle_at_or_below_zero_stops_all_four_whatever_the_commands);
    RUN_TEST(test_a_throttle_past_one_is_full_throttle_however_large);
    RUN_TEST(test_the_mixer_is_finite_and_in_range_for_any_input);
    RUN_TEST(test_a_roll_or_pitch_error_gives_angle_kp_times_it_as_rate_setpoint);
    RUN_TEST(test_the_error_takes_the_short_way_round);
    RUN_TEST(test_the_tilt_rate_setpoint_is_limited_in_magnitude_keeping_its_direction);
    RUN_TEST(test_a_gain_whose_product_overflows_still_asks_for_the_limit);
    RUN_TEST(test_a_non_positive_or_nan_tilt_rate_limit_allows_no_tilt_rate);
    RUN_TEST(test_an_estimate_at_the_target_tilt_gives_no_roll_or_pitch_setpoint);
    RUN_TEST(test_the_same_tilt_under_any_heading_gives_the_same_setpoint);
    RUN_TEST(test_a_nose_up_pitch_past_vertical_stays_a_pitch);
    RUN_TEST(test_an_upside_down_estimate_turns_back_at_the_tilt_rate_limit);
    RUN_TEST(test_the_yaw_rate_setpoint_is_the_targets);
    RUN_TEST(test_until_aligned_every_motor_is_zero_even_on_failsafe);
    RUN_TEST(test_level_and_still_runs_all_four_at_the_throttle);
    RUN_TEST(test_a_right_roll_lowers_the_left_pair_to_roll_back);
    RUN_TEST(test_the_rate_error_is_the_setpoint_less_the_bias_corrected_gyro);
    RUN_TEST(test_d_acts_on_the_measured_rates_derivative_so_a_setpoint_step_does_not_move_it);
    RUN_TEST(test_the_derivative_low_pass_has_its_cutoff);
    RUN_TEST(test_a_nan_cutoff_leaves_the_derivative_unfiltered);
    RUN_TEST(test_the_first_rate_loop_tick_after_alignment_gives_no_d);
    RUN_TEST(test_the_first_rate_loop_tick_after_a_reset_gives_no_d);
    RUN_TEST(test_the_first_rate_loop_tick_after_failsafe_gives_no_d);
    RUN_TEST(test_the_first_rate_loop_tick_after_zero_throttle_gives_no_d);
    RUN_TEST(test_a_filtered_derivative_restarts_from_zero_after_a_gap);
    RUN_TEST(test_a_dt_small_enough_to_overflow_the_derivative_primes_again);
    RUN_TEST(test_zero_throttle_stops_the_motors_skips_the_rate_loop_and_clears_its_integrators);
    RUN_TEST(test_failsafe_runs_all_four_at_the_target_throttle_and_leaves_the_pids_untouched);
    RUN_TEST(test_failsafe_with_a_throttle_that_is_not_finite_stops_the_motors);
    RUN_TEST(test_failsafe_at_zero_throttle_still_leaves_the_pids_untouched);
    RUN_TEST(test_a_mode_the_core_does_not_fly_fails_safe);
    RUN_TEST(test_a_failsafe_outside_angle_holds_the_last_collective_whatever_the_throttle);
    RUN_TEST(test_a_failsafe_after_the_motors_stopped_keeps_them_stopped_outside_angle);
    RUN_TEST(test_the_position_target_goes_through_the_conversion_from_home);
    RUN_TEST(test_without_home_position_still_holds_its_altitude);
    RUN_TEST(test_the_navigation_command_drives_the_angle_loop_and_the_mixer);
    RUN_TEST(test_entering_navigation_from_a_held_angle_tilt_moves_no_motor_much);
    RUN_TEST(test_entering_navigation_after_zero_throttle_starts_at_the_hover_throttle);
    RUN_TEST(test_altitude_flies_the_pilots_tilt_yaw_rate_and_climb_rate);
    RUN_TEST(test_upside_down_in_position_the_motors_keep_correcting);
    RUN_TEST(test_without_altitude_altitude_mode_levels_at_the_hover_throttle);
    RUN_TEST(test_a_target_field_the_mode_reads_that_is_bad_fails_safe);
    RUN_TEST(test_each_navigation_mode_ignores_the_target_fields_it_does_not_read);
    RUN_TEST(test_zero_throttle_stops_every_mode_and_clears_the_navigation_loops);
    RUN_TEST(test_a_failsafe_tick_leaves_the_navigation_loops_as_they_were);
    RUN_TEST(test_a_non_finite_throttle_fails_safe_in_altitude_and_position);
    RUN_TEST(test_angle_clears_the_navigation_loops_so_entering_again_primes_them);
    RUN_TEST(test_navigation_outputs_are_finite_and_in_range_for_any_params);
    RUN_TEST(test_mission_flies_its_waypoint_through_the_cascade_facing_along_the_leg);
    RUN_TEST(test_mission_output_carries_the_index_it_moves_on_to);
    RUN_TEST(test_mission_reaches_a_waypoint_within_the_params_radius);
    RUN_TEST(test_an_empty_mission_holds_the_heading_the_quad_has);
    RUN_TEST(test_a_failsafe_or_stopped_tick_leaves_the_mission_index);
    RUN_TEST(test_mission_reads_no_target_field_but_the_throttle);
    RUN_TEST(test_entering_mission_again_starts_from_where_the_quad_is);
    RUN_TEST(test_a_mission_reload_continues_from_the_index_it_carries);
    RUN_TEST(test_without_position_mission_holds_level_with_altitude_and_heading_held);
    RUN_TEST(test_without_altitude_mission_levels_at_the_hover_throttle_and_keeps_its_index);
    RUN_TEST(test_mission_holds_the_heading_the_quad_has_when_its_heading_becomes_known);
    RUN_TEST(test_angle_ignores_the_target_fields_it_does_not_read);
    RUN_TEST(test_a_fresh_barometer_and_gps_are_ignored_for_now);
    RUN_TEST(test_a_fresh_field_gives_the_heading_until_the_magnetometer_times_out);
    RUN_TEST(test_a_magnetometer_timeout_of_0_keeps_no_heading_whatever_the_field);
    RUN_TEST(test_the_estimator_compensates_the_acceleration_the_position_estimate_holds);
    RUN_TEST(test_no_altitude_and_no_position_follow_the_reference_home_and_their_timeouts);
    RUN_TEST(test_position_flies_on_the_estimate_the_core_makes);
    RUN_TEST(test_a_frame_the_estimator_rejects_carries_the_estimate_on_at_its_velocity_and_reads_nothing);
    RUN_TEST(test_frames_the_estimator_rejects_count_in_the_interval_between_fixes);
    RUN_TEST(test_a_long_run_of_frames_the_estimator_rejects_sets_no_altitude_and_no_position);
    RUN_TEST(test_a_target_that_fails_safe_still_lets_the_position_estimate_take_the_frame);
    RUN_TEST(test_the_reference_is_the_mean_pressure_of_the_window_that_aligned);
    RUN_TEST(test_the_position_estimate_takes_the_accelerometer_through_the_attitude_estimate);
    RUN_TEST(test_the_core_makes_the_gps_acceleration_from_the_velocity_change_between_fixes);
    RUN_TEST(test_the_collective_is_what_the_mixer_gets);
    RUN_TEST(test_the_tilt_target_is_the_targets_while_the_rate_loop_runs);
    RUN_TEST(test_the_output_carries_the_estimate_home_and_the_mission_index);
    RUN_TEST(test_a_mission_load_goes_to_the_state_and_a_bad_one_is_refused);
    RUN_TEST(test_a_bad_target_still_lets_the_estimator_take_the_frame);
    RUN_TEST(test_the_quad_seeds_the_gyro_bias_from_a_still_window);
    RUN_TEST(test_reset_clears_the_pids_the_rate_loop_and_the_estimator);
    RUN_TEST(test_reset_clears_the_mission_the_estimate_and_the_collective);
    RUN_TEST(test_outputs_are_finite_and_in_range_for_any_input);
    return UNITY_END();
}
