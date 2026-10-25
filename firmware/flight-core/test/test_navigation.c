#include <math.h>
#include <string.h>

#include "flight_core/navigation.h"
#include "unity.h"

#define PI_F 3.14159265f
#define DEG (PI_F / 180.0f)
#define G_M_S2 9.80665f
#define DT 0.002f

static const NavigationParams defaults = {
    .position_kp = 0.4f,
    .velocity = {.kp = 1.5f, .ki = 0.5f, .kd = 0.0f, .i_limit = 3.0f, .out_limit = 5.0f},
    .altitude_kp = 0.75f,
    .climb = {.kp = 3.0f, .ki = 1.0f, .kd = 0.0f, .i_limit = 5.0f, .out_limit = 6.0f},
    .hover_throttle = 0.5f,
    .min_collective = 0.1f,
    .max_speed_m_s = 5.0f,
    .max_climb_m_s = 2.0f,
    .max_descent_m_s = 1.0f,
    .max_descent_acceleration_m_s2 = 5.0f,
    .max_tilt_rad = 35.0f * DEG,
    .heading_kp = 2.0f,
    .max_yaw_rate_rad_s = 1.0f,
    .acceptance_radius_m = 1.0f,
};

static NavigationParams params;
static NavigationState state;
static NavigationTarget target;
static NavigationInput input;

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

void setUp(void) {
    params = defaults;
    navigation_reset(&state);
    target = (NavigationTarget){.mode = FLIGHT_MODE_POSITION};
    input = (NavigationInput){
        .attitude = heading(0.0f),
        .has_heading = true,
        .position = {.has_home = true, .horizontal_valid = true, .vertical_valid = true},
        .collective = 0.5f,
    };
}

void tearDown(void) {}

static NavigationCommand update(void) {
    return navigation_update(&state, &params, &target, &input, DT);
}

/* Primes at the target, at rest, level and at the hover throttle, which leaves every integrator at
   0 so the next tick shows the loops' gains. */
static void running(void) {
    update();
    TEST_ASSERT_TRUE(state.vertical_running);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.climb.i_term);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.velocity_north.i_term);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.velocity_east.i_term);
}

static float tilt_of(NavigationCommand out) {
    return sqrtf(out.roll_rad * out.roll_rad + out.pitch_rad * out.pitch_rad);
}

static void test_an_acceleration_north_pitches_the_nose_down_and_east_rolls_right(void) {
    running();
    target.position_m = vec(10.0f, 0.0f, 0.0f);
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(5.0f, out.acceleration_setpoint_m_s2.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -atan2f(5.0f, G_M_S2), out.pitch_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, out.roll_rad);

    setUp();
    running();
    target.position_m = vec(0.0f, 10.0f, 0.0f);
    out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, atan2f(5.0f, G_M_S2), out.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, out.pitch_rad);
}

static void test_at_heading_90_degrees_north_rolls_left(void) {
    input.attitude = heading(90.0f * DEG);
    target.heading_rad = 90.0f * DEG;
    running();
    target.position_m = vec(10.0f, 0.0f, 0.0f);
    NavigationCommand out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -atan2f(5.0f, G_M_S2), out.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out.pitch_rad);
}

static void test_the_speed_limit_keeps_the_velocity_setpoints_direction(void) {
    running();
    target.position_m = vec(3.0f, -4.0f, 0.0f);
    NavigationCommand out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.2f, out.velocity_setpoint_m_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.6f, out.velocity_setpoint_m_s.y);
    target.position_m = vec(300.0f, -400.0f, 0.0f);
    out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.0f, out.velocity_setpoint_m_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -4.0f, out.velocity_setpoint_m_s.y);
}

static void test_the_acceleration_limit_keeps_the_tilt_within_the_maximum(void) {
    params.velocity.out_limit = 100.0f;
    running();
    target.position_m = vec(300.0f, 400.0f, 0.0f);
    NavigationCommand out = update();
    float limit = G_M_S2 * tanf(35.0f * DEG);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.6f * limit, out.acceleration_setpoint_m_s2.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.8f * limit, out.acceleration_setpoint_m_s2.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 35.0f * DEG, tilt_of(out));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.8f * 35.0f * DEG, out.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.6f * 35.0f * DEG, out.pitch_rad);
}

static void test_the_acceleration_limit_follows_the_vertical_thrust(void) {
    params.velocity.out_limit = 100.0f;
    running();
    target.position_m = vec(300.0f, 0.0f, 0.0f);
    input.position.velocity_m_s = vec(0.0f, 0.0f, -0.5f);
    NavigationCommand out = update();
    float down = out.acceleration_setpoint_m_s2.z;
    TEST_ASSERT_TRUE(down > 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, (G_M_S2 - down) * tanf(35.0f * DEG), out.acceleration_setpoint_m_s2.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 35.0f * DEG, tilt_of(out));
}

static void test_the_collective_is_the_thrust_along_the_current_body_z(void) {
    running();
    target.position_m = vec(10.0f, 0.0f, 0.0f);
    NavigationCommand out = update();
    /* Level, short of the target tilt, the weight is still carried. */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, out.collective);
    input.attitude = tilt(out.roll_rad, out.pitch_rad);
    out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f * sqrtf(25.0f + G_M_S2 * G_M_S2) / G_M_S2, out.collective);
    input.attitude = tilt(0.0f, 2.0f * out.pitch_rad);
    out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f * sqrtf(25.0f + G_M_S2 * G_M_S2) / G_M_S2 * cosf(out.pitch_rad),
                             out.collective);
}

static void test_altitude_under_a_tilt_carries_the_weight_from_the_first_tick(void) {
    target.mode = FLIGHT_MODE_ALTITUDE;
    running();
    target.roll_rad = 30.0f * DEG;
    target.pitch_rad = 0.0f;
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(30.0f * DEG, out.roll_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.pitch_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, out.collective);
    input.attitude = tilt(30.0f * DEG, 0.0f);
    out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, out.collective * cosf(30.0f * DEG));

    target.roll_rad = 0.0f;
    target.pitch_rad = -30.0f * DEG;
    input.attitude = tilt(0.0f, -30.0f * DEG);
    out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, out.collective * cosf(30.0f * DEG));
}

static void test_near_90_degrees_the_cosine_floor_holds_the_collective_short_of_full(void) {
    target.mode = FLIGHT_MODE_ALTITUDE;
    running();
    target.roll_rad = 89.0f * DEG;
    input.attitude = tilt(89.0f * DEG, 0.0f);
    NavigationCommand out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f / cosf(35.0f * DEG), out.collective);
}

static void test_upside_down_the_collective_stays_at_the_minimum(void) {
    running();
    input.attitude = tilt(PI_F, 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.1f, update().collective);
    params.min_collective = 0.2f;
    TEST_ASSERT_EQUAL_FLOAT(0.2f, update().collective);
}

static void test_far_below_the_target_the_descent_stays_below_g_and_the_collective_at_the_minimum(void) {
    params.climb.out_limit = 50.0f;
    params.min_collective = 0.3f;
    running();
    target.position_m = vec(0.0f, 0.0f, 1000.0f);
    input.position.velocity_m_s = vec(0.0f, 0.0f, -5.0f);
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.velocity_setpoint_m_s.z);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, out.acceleration_setpoint_m_s2.z);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, out.collective);
    params.min_collective = 0.1f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f * (G_M_S2 - 5.0f) / G_M_S2, update().collective);
}

static void test_the_collective_is_at_most_full(void) {
    params.climb.out_limit = 50.0f;
    running();
    target.position_m = vec(0.0f, 0.0f, -1000.0f);
    input.position.velocity_m_s = vec(0.0f, 0.0f, 10.0f);
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, out.velocity_setpoint_m_s.z);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -36.0f, out.acceleration_setpoint_m_s2.z);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.collective);
}

static void test_climb_and_descent_are_limited_separately(void) {
    running();
    target.position_m = vec(0.0f, 0.0f, -100.0f);
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, update().velocity_setpoint_m_s.z);
    target.position_m = vec(0.0f, 0.0f, 100.0f);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, update().velocity_setpoint_m_s.z);
    target.position_m = vec(0.0f, 0.0f, -1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, -0.75f, update().velocity_setpoint_m_s.z);

    target.mode = FLIGHT_MODE_ALTITUDE;
    update();
    target.climb_rate_m_s = 10.0f;
    update();
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 2.0f * DT, state.altitude_target_m);
    target.climb_rate_m_s = -10.0f;
    update();
    update();
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, state.altitude_target_m);
}

static void test_the_velocity_error_drives_the_horizontal_acceleration(void) {
    running();
    input.position.velocity_m_s = vec(2.0f, -1.0f, 0.0f);
    NavigationCommand out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -(1.5f * 2.0f + 0.5f * 2.0f * DT), out.acceleration_setpoint_m_s2.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.5f * 1.0f + 0.5f * 1.0f * DT, out.acceleration_setpoint_m_s2.y);
}

static void test_the_climb_rate_error_drives_the_vertical_acceleration(void) {
    running();
    target.position_m = vec(0.0f, 0.0f, -1.0f);
    input.position.velocity_m_s = vec(0.0f, 0.0f, -0.25f);
    NavigationCommand out = update();
    /* Climb setpoint 0.75 m/s at 0.25 m/s up: 0.5 m/s short. */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -(3.0f * 0.5f + 1.0f * 0.5f * DT), out.acceleration_setpoint_m_s2.z);
}

static void test_at_a_climb_rate_of_zero_altitude_holds_where_it_went_to_zero(void) {
    target.mode = FLIGHT_MODE_ALTITUDE;
    input.position.position_m = vec(0.0f, 0.0f, -3.0f);
    running();
    TEST_ASSERT_EQUAL_FLOAT(3.0f, state.altitude_target_m);
    target.climb_rate_m_s = 1.0f;
    for (int i = 0; i < 100; i++) update();
    target.climb_rate_m_s = 0.0f;
    NavigationCommand out = {0};
    for (int i = 0; i < 100; i++) {
        input.position.position_m.z -= 0.01f;
        out = update();
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.2f, state.altitude_target_m);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.75f * (3.2f + input.position.position_m.z), -out.velocity_setpoint_m_s.z);
}

static void test_heading_hold_turns_the_short_way_and_within_the_limit(void) {
    input.attitude = heading(-179.0f * DEG);
    target.heading_rad = 179.0f * DEG;
    NavigationCommand out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f * 2.0f * DEG, out.yaw_rate_rad_s);
    TEST_ASSERT_EQUAL_FLOAT(179.0f * DEG, out.heading_target_rad);

    input.attitude = heading(0.0f);
    target.heading_rad = 0.3f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, update().yaw_rate_rad_s);
    target.heading_rad = 90.0f * DEG;
    TEST_ASSERT_EQUAL_FLOAT(1.0f, update().yaw_rate_rad_s);
    target.heading_rad = -90.0f * DEG;
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, update().yaw_rate_rad_s);
    target.heading_rad = 4.0f * PI_F + 0.1f;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, update().yaw_rate_rad_s);
}

static void test_the_heading_is_the_attitudes_turn_whatever_its_tilt(void) {
    input.attitude = mul(heading(30.0f * DEG), tilt(0.2f, -0.3f));
    target.heading_rad = 30.0f * DEG;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, update().yaw_rate_rad_s);
    input.attitude = mul(heading(150.0f * DEG), tilt(0.2f, -0.3f));
    target.heading_rad = 150.0f * DEG;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, update().yaw_rate_rad_s);
}

static void test_upside_down_any_heading_is_as_good_and_it_takes_north(void) {
    input.attitude = (Quat){1e-7f, 1.0f, 0.0f, 1e-7f};
    TEST_ASSERT_EQUAL_FLOAT(0.0f, update().yaw_rate_rad_s);
}

static void test_the_heading_alone_is_the_attitudes_turn(void) {
    Quat q = mul(heading(150.0f * DEG), tilt(0.2f, -0.3f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 150.0f * DEG, navigation_heading(&q));
    q = heading(-170.0f * DEG);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -170.0f * DEG, navigation_heading(&q));
    q = (Quat){1e-7f, 1.0f, 0.0f, 1e-7f};
    TEST_ASSERT_EQUAL_FLOAT(0.0f, navigation_heading(&q));
}

static void test_the_collective_compares_the_tilts_on_the_heading_axes(void) {
    target.mode = FLIGHT_MODE_ALTITUDE;
    input.attitude = heading(60.0f * DEG);
    running();
    target.roll_rad = 10.0f * DEG;
    target.pitch_rad = -20.0f * DEG;
    input.attitude = mul(heading(60.0f * DEG), tilt(10.0f * DEG, -20.0f * DEG));
    float angle = sqrtf(100.0f + 400.0f) * DEG;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f / cosf(angle), update().collective);
}

static void test_altitude_takes_the_pilots_yaw_rate_and_holds_no_heading(void) {
    target.mode = FLIGHT_MODE_ALTITUDE;
    target.yaw_rate_rad_s = 0.7f;
    target.heading_rad = 1.0f;
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(0.7f, out.yaw_rate_rad_s);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.heading_target_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity_setpoint_m_s.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.acceleration_setpoint_m_s2.y);
}

static void test_the_first_collective_is_the_last_ticks_or_the_hover_throttle(void) {
    input.collective = 0.6f;
    target.position_m = vec(0.0f, 0.0f, -5.0f);
    input.position.velocity_m_s = vec(0.0f, 0.0f, -1.5f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, update().collective);

    setUp();
    target.mode = FLIGHT_MODE_ALTITUDE;
    target.roll_rad = 20.0f * DEG;
    input.attitude = tilt(10.0f * DEG, 0.0f);
    input.collective = 0.45f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.45f, update().collective);

    setUp();
    input.collective = 0.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, update().collective);
}

static void test_the_first_tilt_is_the_last_target_tilt_within_the_maximum(void) {
    input.attitude = heading(60.0f * DEG);
    target.heading_rad = 60.0f * DEG;
    target.position_m = vec(-2.0f, 1.0f, 0.0f);
    input.position.velocity_m_s = vec(-0.5f, 0.2f, 0.0f);
    input.tilt_roll_rad = 10.0f * DEG;
    input.tilt_pitch_rad = -4.0f * DEG;
    NavigationCommand out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 10.0f * DEG, out.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -4.0f * DEG, out.pitch_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, out.collective);

    setUp();
    params.velocity.i_limit = 10.0f;
    params.velocity.out_limit = 10.0f;
    input.tilt_roll_rad = 30.0f * DEG;
    input.tilt_pitch_rad = 40.0f * DEG;
    out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f * 35.0f * DEG, out.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f * 35.0f * DEG, out.pitch_rad);
}

static void test_altitude_takes_the_estimate_and_position_its_commanded_altitude(void) {
    input.position.position_m = vec(0.0f, 0.0f, -3.0f);
    target.position_m = vec(0.0f, 0.0f, -10.0f);
    target.mode = FLIGHT_MODE_ALTITUDE;
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(3.0f, state.altitude_target_m);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity_setpoint_m_s.z);
    target.mode = FLIGHT_MODE_POSITION;
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, update().velocity_setpoint_m_s.z);
}

static void test_a_mode_change_primes_the_loops_again(void) {
    running();
    state.climb.i_term = 1.0f;
    state.velocity_north.i_term = 1.0f;
    input.collective = 0.55f;
    input.tilt_roll_rad = 0.1f;
    target.mode = FLIGHT_MODE_MISSION;
    NavigationCommand out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1f, out.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.55f, out.collective);
    input.collective = 0.6f;
    target.mode = FLIGHT_MODE_ALTITUDE;
    out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, out.collective);
}

static void test_a_running_loop_carries_on_rather_than_priming(void) {
    running();
    input.collective = 0.9f;
    input.tilt_roll_rad = 0.3f;
    NavigationCommand out = update();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, out.collective);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, out.roll_rad);
}

static void test_priming_goes_as_far_as_the_integrator_limit(void) {
    target.position_m = vec(0.0f, 0.0f, -5.0f);
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(-5.0f, state.climb.i_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, out.acceleration_setpoint_m_s2.z);
}

static void test_priming_upside_down_asks_for_no_vertical_acceleration(void) {
    input.attitude = tilt(PI_F, 0.0f);
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.acceleration_setpoint_m_s2.z);
    TEST_ASSERT_EQUAL_FLOAT(0.1f, out.collective);
}

static void test_priming_with_no_hover_throttle_leaves_the_integrator_at_zero(void) {
    params.hover_throttle = 0.0f;
    input.collective = 0.0f;
    state.climb.i_term = 1.0f;
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.climb.i_term);
    TEST_ASSERT_TRUE(isfinite(out.collective));
}

static void test_without_position_it_holds_level_with_altitude_and_heading_held(void) {
    for (int i = 0; i < 2; i++) {
        setUp();
        running();
        input.position.horizontal_valid = i != 0;
        input.position.has_home = i == 0;
        target.position_m = vec(10.0f, 10.0f, -1.0f);
        target.heading_rad = 0.2f;
        NavigationCommand out = update();
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.roll_rad);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.pitch_rad);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity_setpoint_m_s.x);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.acceleration_setpoint_m_s2.y);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.75f, out.velocity_setpoint_m_s.z);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.4f, out.yaw_rate_rad_s);
        TEST_ASSERT_EQUAL_FLOAT(0.2f, out.heading_target_rad);
        TEST_ASSERT_FALSE(state.horizontal_running);
    }
}

static void test_without_heading_it_holds_level_with_a_yaw_rate_of_zero(void) {
    running();
    input.has_heading = false;
    target.position_m = vec(10.0f, 10.0f, -1.0f);
    target.heading_rad = 0.2f;
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.roll_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.pitch_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.yaw_rate_rad_s);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.heading_target_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity_setpoint_m_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.75f, out.velocity_setpoint_m_s.z);

    target.mode = FLIGHT_MODE_ALTITUDE;
    target.roll_rad = 0.2f;
    target.yaw_rate_rad_s = 0.3f;
    out = update();
    TEST_ASSERT_EQUAL_FLOAT(0.2f, out.roll_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, out.yaw_rate_rad_s);
}

static void test_without_altitude_it_holds_level_at_the_hover_throttle(void) {
    running();
    input.position.vertical_valid = false;
    target.position_m = vec(10.0f, 0.0f, -5.0f);
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.pitch_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, out.collective);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity_setpoint_m_s.x);
    TEST_ASSERT_FALSE(state.horizontal_running);
    TEST_ASSERT_FALSE(state.vertical_running);

    setUp();
    target.mode = FLIGHT_MODE_ALTITUDE;
    running();
    input.position.vertical_valid = false;
    input.attitude = tilt(30.0f * DEG, 0.0f);
    input.collective = 0.8f;
    target.roll_rad = 30.0f * DEG;
    target.yaw_rate_rad_s = 0.3f;
    out = update();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.roll_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.pitch_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, out.collective);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, out.yaw_rate_rad_s);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity_setpoint_m_s.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.acceleration_setpoint_m_s2.z);
    TEST_ASSERT_FALSE(state.vertical_running);

    target.mode = FLIGHT_MODE_POSITION;
    target.position_m = vec(10.0f, 0.0f, -5.0f);
    target.heading_rad = 0.1f;
    input.attitude = heading(0.0f);
    out = update();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.pitch_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, out.collective);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, out.yaw_rate_rad_s);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity_setpoint_m_s.x);
    TEST_ASSERT_FALSE(state.horizontal_running);

    params.hover_throttle = 1.5f;
    TEST_ASSERT_EQUAL_FLOAT(1.0f, update().collective);
    params.hover_throttle = -0.5f;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, update().collective);
}

static void test_a_loop_that_comes_back_primes_from_the_fallback(void) {
    for (int i = 0; i < 2; i++) {
        setUp();
        running();
        input.position.horizontal_valid = i != 0;
        input.position.vertical_valid = i == 0;
        target.position_m = vec(2.0f, 0.0f, 0.0f);
        update();
        input.position.horizontal_valid = true;
        input.position.vertical_valid = true;
        NavigationCommand out = update();
        TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, out.pitch_rad);
        TEST_ASSERT_TRUE(update().pitch_rad < 0.0f);
    }

    setUp();
    target.mode = FLIGHT_MODE_ALTITUDE;
    running();
    input.position.vertical_valid = false;
    target.climb_rate_m_s = 1.0f;
    update();
    input.position.vertical_valid = true;
    input.position.position_m = vec(0.0f, 0.0f, -4.0f);
    input.collective = 0.5f;
    target.climb_rate_m_s = 0.0f;
    NavigationCommand out = update();
    TEST_ASSERT_EQUAL_FLOAT(4.0f, state.altitude_target_m);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, out.collective);
}

static void test_reset_clears_every_loop(void) {
    running();
    target.mode = FLIGHT_MODE_ALTITUDE;
    target.climb_rate_m_s = 1.0f;
    update();
    update();
    state.velocity_north.i_term = 1.0f;
    state.velocity_east.i_term = 1.0f;
    state.climb.i_term = 1.0f;
    navigation_reset(&state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.velocity_north.i_term);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.velocity_east.i_term);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.climb.i_term);
    TEST_ASSERT_EQUAL_UINT32(FLIGHT_MODE_ANGLE, state.mode);
    TEST_ASSERT_FALSE(state.horizontal_running);
    TEST_ASSERT_FALSE(state.vertical_running);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.altitude_target_m);
}

static void test_the_command_is_finite_and_in_range_for_any_estimate(void) {
    const float values[] = {0.0f, 0.5f, -2.0f, 3e38f, -3e38f, INFINITY, NAN};
    for (int a = 0; a < 7; a++) {
        for (int b = 0; b < 7; b++) {
            setUp();
            running();
            input.position.position_m = vec(values[a], values[b], values[a]);
            input.position.velocity_m_s = vec(values[b], values[a], values[b]);
            NavigationCommand out = update();
            TEST_ASSERT_TRUE(out.collective >= 0.0f && out.collective <= 1.0f);
        }
    }
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_an_acceleration_north_pitches_the_nose_down_and_east_rolls_right);
    RUN_TEST(test_at_heading_90_degrees_north_rolls_left);
    RUN_TEST(test_the_speed_limit_keeps_the_velocity_setpoints_direction);
    RUN_TEST(test_the_acceleration_limit_keeps_the_tilt_within_the_maximum);
    RUN_TEST(test_the_acceleration_limit_follows_the_vertical_thrust);
    RUN_TEST(test_the_collective_is_the_thrust_along_the_current_body_z);
    RUN_TEST(test_altitude_under_a_tilt_carries_the_weight_from_the_first_tick);
    RUN_TEST(test_near_90_degrees_the_cosine_floor_holds_the_collective_short_of_full);
    RUN_TEST(test_upside_down_the_collective_stays_at_the_minimum);
    RUN_TEST(test_far_below_the_target_the_descent_stays_below_g_and_the_collective_at_the_minimum);
    RUN_TEST(test_the_collective_is_at_most_full);
    RUN_TEST(test_climb_and_descent_are_limited_separately);
    RUN_TEST(test_the_velocity_error_drives_the_horizontal_acceleration);
    RUN_TEST(test_the_climb_rate_error_drives_the_vertical_acceleration);
    RUN_TEST(test_at_a_climb_rate_of_zero_altitude_holds_where_it_went_to_zero);
    RUN_TEST(test_heading_hold_turns_the_short_way_and_within_the_limit);
    RUN_TEST(test_the_heading_is_the_attitudes_turn_whatever_its_tilt);
    RUN_TEST(test_upside_down_any_heading_is_as_good_and_it_takes_north);
    RUN_TEST(test_the_heading_alone_is_the_attitudes_turn);
    RUN_TEST(test_the_collective_compares_the_tilts_on_the_heading_axes);
    RUN_TEST(test_altitude_takes_the_pilots_yaw_rate_and_holds_no_heading);
    RUN_TEST(test_the_first_collective_is_the_last_ticks_or_the_hover_throttle);
    RUN_TEST(test_the_first_tilt_is_the_last_target_tilt_within_the_maximum);
    RUN_TEST(test_altitude_takes_the_estimate_and_position_its_commanded_altitude);
    RUN_TEST(test_a_mode_change_primes_the_loops_again);
    RUN_TEST(test_a_running_loop_carries_on_rather_than_priming);
    RUN_TEST(test_priming_goes_as_far_as_the_integrator_limit);
    RUN_TEST(test_priming_upside_down_asks_for_no_vertical_acceleration);
    RUN_TEST(test_priming_with_no_hover_throttle_leaves_the_integrator_at_zero);
    RUN_TEST(test_without_position_it_holds_level_with_altitude_and_heading_held);
    RUN_TEST(test_without_heading_it_holds_level_with_a_yaw_rate_of_zero);
    RUN_TEST(test_without_altitude_it_holds_level_at_the_hover_throttle);
    RUN_TEST(test_a_loop_that_comes_back_primes_from_the_fallback);
    RUN_TEST(test_reset_clears_every_loop);
    RUN_TEST(test_the_command_is_finite_and_in_range_for_any_estimate);
    return UNITY_END();
}
