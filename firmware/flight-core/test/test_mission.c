#include <math.h>
#include <stdint.h>

#include "flight_core/mission.h"
#include "unity.h"

#define LATITUDE_LIMIT_BAM (INT32_C(1) << 30)

static MissionState mission;
static Waypoint items[FLIGHT_MISSION_CAPACITY + 1];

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

static void test_reset_clears_the_mission(void) {
    TEST_ASSERT_TRUE(mission_load(&mission, items, 3, 2));
    mission_reset(&mission);
    TEST_ASSERT_EQUAL_UINT32(0, mission.count);
    TEST_ASSERT_EQUAL_UINT32(0, mission.index);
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
    RUN_TEST(test_reset_clears_the_mission);
    return UNITY_END();
}
