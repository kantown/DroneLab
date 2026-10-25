#include <math.h>
#include <stdint.h>

#include "flight_core/geo.h"
#include "unity.h"

#define PI_F 3.14159265f
#define DEG (PI_F / 180.0f)
/* 2^31 / 180. */
#define BAM_PER_DEG 11930464.7111f
#define LATITUDE_LIMIT_BAM (INT32_C(1) << 30)

void setUp(void) {}

void tearDown(void) {}

static int32_t bam(float deg) {
    return (int32_t)lrintf(deg * BAM_PER_DEG);
}

/* The WGS-84 lengths of a degree, as series in the latitude. */
static float latitude_degree_m(float lat) {
    return 111132.92f - 559.82f * cosf(2.0f * lat) + 1.175f * cosf(4.0f * lat) - 0.0023f * cosf(6.0f * lat);
}

static float longitude_degree_m(float lat) {
    return 111412.84f * cosf(lat) - 93.5f * cosf(3.0f * lat) + 0.118f * cosf(5.0f * lat);
}

static GeoReference reference(int32_t latitude_bam, int32_t longitude_bam) {
    GeoReference r;
    TEST_ASSERT_TRUE(geo_reference(&r, latitude_bam, longitude_bam));
    return r;
}

static void test_a_point_off_home_is_its_angles_times_the_degree_lengths_there(void) {
    const float homes[][2] = {{45.0f, 7.5f}, {0.0f, 0.0f}, {-33.86f, 151.21f}, {52.23f, -70.6f}, {-60.0f, -120.0f}, {80.0f, 20.0f}};
    /* Each within 5 km of home, about 0.045 degrees north and up to 5 km east. */
    const int32_t steps[][2] = {{536871, 536871}, {-536871, 300000}, {400000, -536871}, {-1, 1}, {0, -536871}};
    for (int h = 0; h < 6; h++) {
        int32_t lat0 = bam(homes[h][0]);
        int32_t lon0 = bam(homes[h][1]);
        GeoReference r = reference(lat0, lon0);
        float lat = (float)lat0 / BAM_PER_DEG * DEG;
        for (int s = 0; s < 5; s++) {
            int32_t north = steps[s][0];
            int32_t east = steps[s][1];
            Vec3 ned = geo_ned(&r, lat0 + north, lon0 + east, 0.0f);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, (float)north / BAM_PER_DEG * latitude_degree_m(lat), ned.x);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, (float)east / BAM_PER_DEG * longitude_degree_m(lat), ned.y);
        }
    }
}

static void test_down_is_minus_the_altitude(void) {
    GeoReference r = reference(bam(45.0f), bam(7.5f));
    TEST_ASSERT_EQUAL_FLOAT(-12.5f, geo_ned(&r, r.latitude_bam, r.longitude_bam, 12.5f).z);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, geo_ned(&r, r.latitude_bam, r.longitude_bam, -3.0f).z);
}

static void test_home_itself_is_the_origin(void) {
    GeoReference r = reference(bam(-33.86f), bam(-70.6f));
    Vec3 ned = geo_ned(&r, r.latitude_bam, r.longitude_bam, 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ned.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ned.y);
}

static void test_east_is_continuous_across_the_antimeridian(void) {
    int32_t lat0 = bam(-17.0f);
    int32_t lon0 = INT32_MAX - 1000;
    GeoReference r = reference(lat0, lon0);
    float unit = geo_ned(&r, lat0, lon0 + 1, 0.0f).y;
    TEST_ASSERT_TRUE(unit > 0.0f);
    /* 3000 units east of home is past +180 degrees, so its longitude is near -180. */
    int32_t past = (int32_t)((int64_t)lon0 + 3000 - (INT64_C(1) << 32));
    TEST_ASSERT_TRUE(past < 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3000.0f * unit, geo_ned(&r, lat0, past, 0.0f).y);

    GeoReference west = reference(lat0, INT32_MIN);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -unit, geo_ned(&west, lat0, INT32_MAX, 0.0f).y);
    GeoReference east = reference(lat0, INT32_MAX);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, unit, geo_ned(&east, lat0, INT32_MIN, 0.0f).y);
}

static void test_a_half_turn_away_is_west(void) {
    int32_t lat0 = bam(10.0f);
    GeoReference at_zero = reference(lat0, 0);
    GeoReference at_minus_180 = reference(lat0, INT32_MIN);
    float half = 2147483648.0f * at_zero.east_m_per_bam;
    TEST_ASSERT_EQUAL_FLOAT(-half, geo_ned(&at_zero, lat0, INT32_MIN, 0.0f).y);
    TEST_ASSERT_EQUAL_FLOAT(-half, geo_ned(&at_minus_180, lat0, 0, 0.0f).y);
}

static void test_a_unit_east_is_the_same_length_at_any_longitude(void) {
    int32_t lat0 = bam(45.0f);
    const int32_t longitudes[] = {0, bam(7.5f), bam(-179.9f), INT32_MAX - 1, INT32_MIN};
    GeoReference first = reference(lat0, longitudes[0]);
    float unit = geo_ned(&first, lat0, 1, 0.0f).y;
    for (int i = 1; i < 5; i++) {
        GeoReference r = reference(lat0, longitudes[i]);
        TEST_ASSERT_EQUAL_FLOAT(unit, geo_ned(&r, lat0, longitudes[i] + 1, 0.0f).y);
    }
}

static void test_a_latitude_is_valid_within_a_quarter_turn(void) {
    TEST_ASSERT_TRUE(geo_latitude_valid(LATITUDE_LIMIT_BAM));
    TEST_ASSERT_TRUE(geo_latitude_valid(-LATITUDE_LIMIT_BAM));
    TEST_ASSERT_TRUE(geo_latitude_valid(0));
    TEST_ASSERT_FALSE(geo_latitude_valid(LATITUDE_LIMIT_BAM + 1));
    TEST_ASSERT_FALSE(geo_latitude_valid(-LATITUDE_LIMIT_BAM - 1));
    TEST_ASSERT_FALSE(geo_latitude_valid(INT32_MIN));
    TEST_ASSERT_FALSE(geo_latitude_valid(INT32_MAX));
}

static void test_a_reference_out_of_range_is_refused_and_leaves_the_old_one(void) {
    GeoReference r = reference(bam(45.0f), bam(7.5f));
    GeoReference before = r;
    TEST_ASSERT_FALSE(geo_reference(&r, LATITUDE_LIMIT_BAM + 1, 0));
    TEST_ASSERT_FALSE(geo_reference(&r, INT32_MIN, 0));
    TEST_ASSERT_EQUAL_INT32(before.latitude_bam, r.latitude_bam);
    TEST_ASSERT_EQUAL_INT32(before.longitude_bam, r.longitude_bam);
    TEST_ASSERT_EQUAL_FLOAT(before.north_m_per_bam, r.north_m_per_bam);
    TEST_ASSERT_EQUAL_FLOAT(before.east_m_per_bam, r.east_m_per_bam);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_a_point_off_home_is_its_angles_times_the_degree_lengths_there);
    RUN_TEST(test_down_is_minus_the_altitude);
    RUN_TEST(test_home_itself_is_the_origin);
    RUN_TEST(test_east_is_continuous_across_the_antimeridian);
    RUN_TEST(test_a_half_turn_away_is_west);
    RUN_TEST(test_a_unit_east_is_the_same_length_at_any_longitude);
    RUN_TEST(test_a_latitude_is_valid_within_a_quarter_turn);
    RUN_TEST(test_a_reference_out_of_range_is_refused_and_leaves_the_old_one);
    return UNITY_END();
}
