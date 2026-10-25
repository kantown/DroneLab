#include <math.h>
#include <stdint.h>

#include "flight_core/mission.h"
#include "unity.h"

#define LATITUDE_LIMIT_BAM (INT32_C(1) << 30)
#define PI_F 3.14159265f
/* 45 degrees north. */
#define HOME_LAT (INT32_C(1) << 29)
#define HOME_LON INT32_C(-123456789)
#define RADIUS 1.0f

static MissionState mission;
static Waypoint items[FLIGHT_MISSION_CAPACITY + 1];
static PositionEstimate estimate;

void setUp(void) {
    mission_reset(&mission);
    for (uint32_t i = 0; i < FLIGHT_MISSION_CAPACITY + 1; i++) {
        items[i] = (Waypoint){.latitude_bam = (int32_t)(1000 * i) - 7000, .longitude_bam = -(int32_t)(3000 * i), .altitude_m = 5.0f + (float)i};
    }
}

void tearDown(void) {}

static void assert_holds(const Waypoint *expected, uint32_t count) {
    TEST_ASSERT_EQUAL_UINT32(count, mission.count);
    for (uint32_t i = 0; i < count; i++) {
        TEST_ASSERT_EQUAL_INT32(expected[i].latitude_bam, mission.items[i].latitude_bam);
        TEST_ASSERT_EQUAL_INT32(expected[i].longitude_bam, mission.items[i].longitude_bam);
        TEST_ASSERT_EQUAL_FLOAT(expected[i].altitude_m, mission.items[i].altitude_m);
    }
}

static void test_a_load_copies_the_waypoints_and_the_current_index(void) {
    TEST_ASSERT_TRUE(mission_load(&mission, items, 3, 1));
    assert_holds(items, 3);
    TEST_ASSERT_EQUAL_UINT32(1, mission.index);
}

static void test_the_current_index_is_clamped_into_the_list(void) {
    TEST_ASSERT_TRUE(mission_load(&mission, items, 3, 3));
    TEST_ASSERT_EQUAL_UINT32(2, mission.index);
    TEST_ASSERT_TRUE(mission_load(&mission, items, 3, UINT32_MAX));
    TEST_ASSERT_EQUAL_UINT32(2, mission.index);
    TEST_ASSERT_TRUE(mission_load(&mission, items, 3, 2));
    TEST_ASSERT_EQUAL_UINT32(2, mission.index);
}

static void test_an_empty_load_clears_the_mission_without_reading_items(void) {
    TEST_ASSERT_TRUE(mission_load(&mission, items, 3, 2));
    TEST_ASSERT_TRUE(mission_load(&mission, NULL, 0, 5));
    TEST_ASSERT_EQUAL_UINT32(0, mission.count);
    TEST_ASSERT_EQUAL_UINT32(0, mission.index);
}

static void test_a_full_mission_loads(void) {
    TEST_ASSERT_TRUE(mission_load(&mission, items, FLIGHT_MISSION_CAPACITY, 0));
    assert_holds(items, FLIGHT_MISSION_CAPACITY);
}

static void test_a_count_over_capacity_keeps_the_old_mission(void) {
    TEST_ASSERT_TRUE(mission_load(&mission, items + 4, 2, 1));
    TEST_ASSERT_FALSE(mission_load(&mission, items, FLIGHT_MISSION_CAPACITY + 1, 0));
    TEST_ASSERT_FALSE(mission_load(&mission, items, UINT32_MAX, 0));
    assert_holds(items + 4, 2);
    TEST_ASSERT_EQUAL_UINT32(1, mission.index);
}

static void test_a_waypoint_that_does_not_check_keeps_the_old_mission(void) {
    TEST_ASSERT_TRUE(mission_load(&mission, items + 4, 2, 1));
    const Waypoint saved[2] = {items[4], items[5]};
    const int32_t latitudes[] = {LATITUDE_LIMIT_BAM + 1, -LATITUDE_LIMIT_BAM - 1, INT32_MIN};
    for (int i = 0; i < 3; i++) {
        items[2].latitude_bam = latitudes[i];
        TEST_ASSERT_FALSE(mission_load(&mission, items, 3, 0));
    }
    items[2].latitude_bam = LATITUDE_LIMIT_BAM;
    const float altitudes[] = {NAN, INFINITY, -INFINITY};
    for (int i = 0; i < 3; i++) {
        items[2].altitude_m = altitudes[i];
        TEST_ASSERT_FALSE(mission_load(&mission, items, 3, 0));
    }
    assert_holds(saved, 2);
    TEST_ASSERT_EQUAL_UINT32(1, mission.index);
}

static void test_a_waypoint_at_a_pole_loads(void) {
    items[0].latitude_bam = LATITUDE_LIMIT_BAM;
    items[1].latitude_bam = -LATITUDE_LIMIT_BAM;
    TEST_ASSERT_TRUE(mission_load(&mission, items, 2, 0));
    assert_holds(items, 2);
}

static Vec3 vec(float x, float y, float z) {
    Vec3 v = {x, y, z};
    return v;
}

static void assert_vec(Vec3 expected, Vec3 actual) {
    TEST_ASSERT_EQUAL_FLOAT(expected.x, actual.x);
    TEST_ASSERT_EQUAL_FLOAT(expected.y, actual.y);
    TEST_ASSERT_EQUAL_FLOAT(expected.z, actual.z);
}

/* Home, and a position to fly on, at home. */
static void known(void) {
    estimate = (PositionEstimate){.has_home = true, .horizontal_valid = true, .vertical_valid = true};
    TEST_ASSERT_TRUE(geo_reference(&estimate.home, HOME_LAT, HOME_LON));
}

/* About 9.3 m per 1000 units north and 6.6 m east, here. */
static Waypoint from_home(int32_t north_bam, int32_t east_bam, float altitude_m) {
    Waypoint w = {HOME_LAT + north_bam, HOME_LON + east_bam, altitude_m};
    return w;
}

static Vec3 ned(Waypoint w) {
    return geo_ned(&estimate.home, w.latitude_bam, w.longitude_bam, w.altitude_m);
}

static float bearing(Vec3 from, Vec3 to) {
    return atan2f(to.y - from.y, to.x - from.x);
}

static MissionGoal fly(float heading_rad) {
    return mission_update(&mission, &estimate, heading_rad, true, RADIUS, false);
}

static void test_the_goal_is_the_waypoint_flown_through_the_conversion_from_home(void) {
    known();
    const Waypoint route[3] = {from_home(300, -400, 2.0f), from_home(-500, 100, 3.0f), from_home(0, 900, 4.0f)};
    TEST_ASSERT_TRUE(mission_load(&mission, route, 3, 1));
    estimate.position_m = vec(50.0f, 50.0f, -10.0f);
    MissionGoal goal = fly(0.0f);
    TEST_ASSERT_EQUAL_UINT32(1, mission.index);
    assert_vec(ned(route[1]), goal.position_m);
    TEST_ASSERT_TRUE(goal.position_m.x < -1.0f && goal.position_m.y > 0.1f);
    TEST_ASSERT_EQUAL_FLOAT(-3.0f, goal.position_m.z);
}

static void test_the_index_moves_on_within_the_radius_in_three_dimensions_and_not_before(void) {
    known();
    const Waypoint route[2] = {from_home(0, 0, 2.0f), from_home(1000, 0, 2.0f)};
    TEST_ASSERT_TRUE(mission_load(&mission, route, 2, 0));
    /* The last is in the radius horizontally, not in three dimensions. */
    const Vec3 outside[] = {{1.5f, 0.0f, -2.0f}, {0.0f, -1.5f, -2.0f}, {0.0f, 0.0f, -0.5f}, {0.6f, 0.6f, -2.6f}};
    for (int i = 0; i < 4; i++) {
        estimate.position_m = outside[i];
        assert_vec(ned(route[0]), fly(0.0f).position_m);
        TEST_ASSERT_EQUAL_UINT32(0, mission.index);
    }
    estimate.position_m = vec(1.0f, 0.0f, -2.0f);
    MissionGoal goal = fly(0.0f);
    TEST_ASSERT_EQUAL_UINT32(1, mission.index);
    assert_vec(ned(route[1]), goal.position_m);
}

static void test_the_last_waypoint_is_held_once_reached(void) {
    known();
    const Waypoint route[2] = {from_home(0, 0, 2.0f), from_home(1000, 0, 2.0f)};
    TEST_ASSERT_TRUE(mission_load(&mission, route, 2, 1));
    estimate.position_m = ned(route[1]);
    for (int i = 0; i < 3; i++) {
        assert_vec(ned(route[1]), fly(0.0f).position_m);
        TEST_ASSERT_EQUAL_UINT32(1, mission.index);
    }
}

static void test_without_a_known_position_the_index_stays(void) {
    for (int i = 0; i < 3; i++) {
        setUp();
        known();
        const Waypoint route[2] = {from_home(0, 0, 2.0f), from_home(1000, 0, 2.0f)};
        TEST_ASSERT_TRUE(mission_load(&mission, route, 2, 0));
        estimate.position_m = ned(route[0]);
        if (i == 0) estimate.has_home = false;
        if (i == 1) estimate.horizontal_valid = false;
        if (i == 2) estimate.vertical_valid = false;
        fly(0.0f);
        TEST_ASSERT_EQUAL_UINT32(0, mission.index);
    }
}

static void test_an_empty_mission_entered_holds_where_the_quad_was_then(void) {
    known();
    estimate.position_m = vec(3.0f, -4.0f, -5.0f);
    MissionGoal goal = mission_update(&mission, &estimate, 0.7f, true, RADIUS, true);
    assert_vec(vec(3.0f, -4.0f, -5.0f), goal.position_m);
    TEST_ASSERT_EQUAL_FLOAT(0.7f, goal.heading_rad);
    estimate.position_m = vec(10.0f, 10.0f, -1.0f);
    goal = fly(1.2f);
    assert_vec(vec(3.0f, -4.0f, -5.0f), goal.position_m);
    TEST_ASSERT_EQUAL_FLOAT(0.7f, goal.heading_rad);
}

static void test_a_mission_emptied_in_flight_holds_where_the_quad_was_then(void) {
    known();
    const Waypoint route[2] = {from_home(0, 1000, 2.0f), from_home(1000, 0, 2.0f)};
    TEST_ASSERT_TRUE(mission_load(&mission, route, 2, 0));
    mission_update(&mission, &estimate, 0.0f, true, RADIUS, true);
    estimate.position_m = vec(6.0f, 7.0f, -8.0f);
    TEST_ASSERT_TRUE(mission_load(&mission, NULL, 0, 0));
    MissionGoal goal = fly(-0.4f);
    assert_vec(vec(6.0f, 7.0f, -8.0f), goal.position_m);
    TEST_ASSERT_EQUAL_FLOAT(-0.4f, goal.heading_rad);
    estimate.position_m = vec(1.0f, 1.0f, -1.0f);
    goal = fly(1.0f);
    assert_vec(vec(6.0f, 7.0f, -8.0f), goal.position_m);
    TEST_ASSERT_EQUAL_FLOAT(-0.4f, goal.heading_rad);
}

static void test_the_horizontal_start_is_held_from_when_it_is_first_known(void) {
    for (int i = 0; i < 2; i++) {
        setUp();
        known();
        if (i == 0) estimate.horizontal_valid = false;
        if (i == 1) estimate.has_home = false;
        estimate.position_m = vec(1.0f, 2.0f, -5.0f);
        mission_update(&mission, &estimate, 0.1f, true, RADIUS, true);
        estimate.position_m = vec(3.0f, 4.0f, -6.0f);
        assert_vec(vec(3.0f, 4.0f, -5.0f), fly(0.2f).position_m);
        estimate.horizontal_valid = true;
        estimate.has_home = true;
        estimate.position_m = vec(5.0f, 6.0f, -7.0f);
        assert_vec(vec(5.0f, 6.0f, -5.0f), fly(0.3f).position_m);
        estimate.position_m = vec(7.0f, 8.0f, -9.0f);
        MissionGoal goal = fly(0.4f);
        assert_vec(vec(5.0f, 6.0f, -5.0f), goal.position_m);
        TEST_ASSERT_EQUAL_FLOAT(0.1f, goal.heading_rad);
    }
}

static void test_the_altitude_start_is_held_from_when_it_is_first_known(void) {
    known();
    estimate.vertical_valid = false;
    estimate.position_m = vec(1.0f, 2.0f, -5.0f);
    mission_update(&mission, &estimate, 0.1f, true, RADIUS, true);
    estimate.position_m = vec(3.0f, 4.0f, -6.0f);
    assert_vec(vec(1.0f, 2.0f, -6.0f), fly(0.2f).position_m);
    estimate.vertical_valid = true;
    estimate.position_m = vec(5.0f, 6.0f, -7.0f);
    assert_vec(vec(1.0f, 2.0f, -7.0f), fly(0.3f).position_m);
    estimate.position_m = vec(7.0f, 8.0f, -9.0f);
    assert_vec(vec(1.0f, 2.0f, -7.0f), fly(0.4f).position_m);
}

static void test_the_heading_is_held_from_when_it_is_first_known(void) {
    known();
    TEST_ASSERT_EQUAL_FLOAT(0.3f, mission_update(&mission, &estimate, 0.3f, false, RADIUS, true).heading_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, mission_update(&mission, &estimate, 0.5f, false, RADIUS, false).heading_rad);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, fly(1.0f).heading_rad);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, fly(1.5f).heading_rad);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, mission_update(&mission, &estimate, 2.0f, false, RADIUS, false).heading_rad);
}

static void test_no_leg_turns_the_quad_until_the_start_is_known_horizontally(void) {
    /* East, then north. */
    const Waypoint route[2] = {from_home(0, 1000, 2.0f), from_home(1000, 1000, 2.0f)};
    const float bearings[2] = {0.5f * PI_F, 0.0f};
    for (uint32_t i = 0; i < 2; i++) {
        setUp();
        known();
        estimate.horizontal_valid = false;
        TEST_ASSERT_TRUE(mission_load(&mission, route, 2, i));
        TEST_ASSERT_EQUAL_FLOAT(0.3f, fly(0.3f).heading_rad);
        estimate.horizontal_valid = true;
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, bearings[i], fly(0.3f).heading_rad);
    }
}

static void test_a_restart_starts_again_from_where_the_quad_is(void) {
    known();
    estimate.position_m = vec(1.0f, 2.0f, -3.0f);
    mission_update(&mission, &estimate, 0.5f, true, RADIUS, true);
    estimate.position_m = vec(-4.0f, 5.0f, -6.0f);
    assert_vec(vec(1.0f, 2.0f, -3.0f), fly(0.6f).position_m);
    MissionGoal goal = mission_update(&mission, &estimate, 0.6f, true, RADIUS, true);
    assert_vec(vec(-4.0f, 5.0f, -6.0f), goal.position_m);
    TEST_ASSERT_EQUAL_FLOAT(0.6f, goal.heading_rad);
}

static void test_the_heading_follows_each_legs_bearing(void) {
    known();
    /* East, then north, then west. */
    const Waypoint route[3] = {from_home(0, 1000, 2.0f), from_home(1000, 1000, 2.0f), from_home(1000, 0, 2.0f)};
    TEST_ASSERT_TRUE(mission_load(&mission, route, 3, 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f * PI_F, fly(0.3f).heading_rad);
    estimate.position_m = ned(route[0]);
    MissionGoal goal = fly(0.3f);
    TEST_ASSERT_EQUAL_UINT32(1, mission.index);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, goal.heading_rad);
    estimate.position_m = ned(route[1]);
    goal = fly(0.3f);
    TEST_ASSERT_EQUAL_UINT32(2, mission.index);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.5f * PI_F, goal.heading_rad);
}

static void test_a_leg_no_longer_than_the_radius_keeps_the_heading_held(void) {
    known();
    /* A climb straight up from the first waypoint. */
    const Waypoint climb[2] = {from_home(0, 1000, 2.0f), from_home(0, 1000, 12.0f)};
    TEST_ASSERT_TRUE(mission_load(&mission, climb, 2, 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f * PI_F, fly(0.3f).heading_rad);
    estimate.position_m = ned(climb[0]);
    MissionGoal goal = fly(0.3f);
    TEST_ASSERT_EQUAL_UINT32(1, mission.index);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f * PI_F, goal.heading_rad);

    /* The first leg, from where the quad starts, short of the radius. */
    setUp();
    known();
    estimate.position_m = vec(0.5f, 0.0f, 0.0f);
    const Waypoint above[1] = {from_home(0, 0, 5.0f)};
    TEST_ASSERT_TRUE(mission_load(&mission, above, 1, 0));
    TEST_ASSERT_EQUAL_FLOAT(0.8f, fly(0.8f).heading_rad);

    /* A second leg north exactly as long as the radius, after one east. */
    setUp();
    known();
    const Waypoint step[2] = {from_home(0, 2000, 2.0f), from_home(150, 2000, 2.0f)};
    float north = ned(step[1]).x - ned(step[0]).x;
    float east = ned(step[1]).y - ned(step[0]).y;
    float radius = sqrtf(north * north + east * east);
    TEST_ASSERT_TRUE(radius > 0.5f && radius < 2.0f);
    TEST_ASSERT_TRUE(mission_load(&mission, step, 2, 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f * PI_F, mission_update(&mission, &estimate, 0.0f, true, radius, false).heading_rad);
    estimate.position_m = ned(step[0]);
    goal = mission_update(&mission, &estimate, 0.0f, true, radius, false);
    TEST_ASSERT_EQUAL_UINT32(1, mission.index);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f * PI_F, goal.heading_rad);
}

static void test_a_load_starts_the_first_leg_again_from_where_the_quad_is(void) {
    known();
    const Waypoint route[1] = {from_home(0, 1000, 2.0f)};
    TEST_ASSERT_TRUE(mission_load(&mission, route, 1, 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f * PI_F, fly(0.0f).heading_rad);
    /* Now past it to the east. */
    estimate.position_m = ned(route[0]);
    estimate.position_m.y += 10.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f * PI_F, fly(0.0f).heading_rad);
    TEST_ASSERT_TRUE(mission_load(&mission, route, 1, 0));
    MissionGoal goal = fly(0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.5f * PI_F, goal.heading_rad);
    TEST_ASSERT_EQUAL_FLOAT(bearing(estimate.position_m, ned(route[0])), goal.heading_rad);
}

static void test_reset_clears_the_mission(void) {
    known();
    TEST_ASSERT_TRUE(mission_load(&mission, items, 3, 2));
    estimate.position_m = vec(1.0f, 2.0f, 3.0f);
    mission_update(&mission, &estimate, 0.5f, true, RADIUS, true);
    mission_reset(&mission);
    TEST_ASSERT_EQUAL_UINT32(0, mission.count);
    TEST_ASSERT_EQUAL_UINT32(0, mission.index);
    TEST_ASSERT_FALSE(mission.horizontal_known);
    TEST_ASSERT_FALSE(mission.vertical_known);
    TEST_ASSERT_FALSE(mission.heading_known);
    assert_vec(vec(0.0f, 0.0f, 0.0f), mission.start_m);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mission.heading_rad);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_a_load_copies_the_waypoints_and_the_current_index);
    RUN_TEST(test_the_current_index_is_clamped_into_the_list);
    RUN_TEST(test_an_empty_load_clears_the_mission_without_reading_items);
    RUN_TEST(test_a_full_mission_loads);
    RUN_TEST(test_a_count_over_capacity_keeps_the_old_mission);
    RUN_TEST(test_a_waypoint_that_does_not_check_keeps_the_old_mission);
    RUN_TEST(test_a_waypoint_at_a_pole_loads);
    RUN_TEST(test_the_goal_is_the_waypoint_flown_through_the_conversion_from_home);
    RUN_TEST(test_the_index_moves_on_within_the_radius_in_three_dimensions_and_not_before);
    RUN_TEST(test_the_last_waypoint_is_held_once_reached);
    RUN_TEST(test_without_a_known_position_the_index_stays);
    RUN_TEST(test_an_empty_mission_entered_holds_where_the_quad_was_then);
    RUN_TEST(test_a_mission_emptied_in_flight_holds_where_the_quad_was_then);
    RUN_TEST(test_the_horizontal_start_is_held_from_when_it_is_first_known);
    RUN_TEST(test_the_altitude_start_is_held_from_when_it_is_first_known);
    RUN_TEST(test_the_heading_is_held_from_when_it_is_first_known);
    RUN_TEST(test_no_leg_turns_the_quad_until_the_start_is_known_horizontally);
    RUN_TEST(test_a_restart_starts_again_from_where_the_quad_is);
    RUN_TEST(test_the_heading_follows_each_legs_bearing);
    RUN_TEST(test_a_leg_no_longer_than_the_radius_keeps_the_heading_held);
    RUN_TEST(test_a_load_starts_the_first_leg_again_from_where_the_quad_is);
    RUN_TEST(test_reset_clears_the_mission);
    return UNITY_END();
}
