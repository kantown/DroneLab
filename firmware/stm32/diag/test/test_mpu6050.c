#include "diag/mpu6050.h"
#include "unity.h"

void setUp(void) {}

void tearDown(void) {}

static void put(uint8_t *raw, uint32_t index, int16_t value) {
    raw[2u * index] = (uint8_t)((uint16_t)value >> 8);
    raw[2u * index + 1u] = (uint8_t)value;
}

static void test_raw_to_si_temperature_saturation_and_who_am_i(void) {
    uint8_t raw[DIAG_MPU6050_SAMPLE_BYTES];
    put(raw, 0, 8192);
    put(raw, 1, -4096);
    put(raw, 2, 0);
    put(raw, 3, -3400);
    put(raw, 4, 655);
    put(raw, 5, -6550);
    put(raw, 6, 1);
    ImuSample sample;
    diag_mpu6050_convert(raw, &sample);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 9.80665f, sample.accel_m_s2.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -4.903325f, sample.accel_m_s2.y);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sample.accel_m_s2.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 26.53f, sample.temperature_c);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.17453293f, sample.gyro_rad_s.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.7453293f, sample.gyro_rad_s.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.00026646248f, sample.gyro_rad_s.z);
    TEST_ASSERT_EQUAL_UINT32(0u, sample.flags);

    put(raw, 3, INT16_MAX);
    diag_mpu6050_convert(raw, &sample);
    TEST_ASSERT_EQUAL_UINT32(0u, sample.flags);
    put(raw, 2, INT16_MAX);
    diag_mpu6050_convert(raw, &sample);
    TEST_ASSERT_EQUAL_UINT32(IMU_SAMPLE_FLAG_SATURATED, sample.flags);
    put(raw, 2, 0);
    put(raw, 6, INT16_MIN);
    diag_mpu6050_convert(raw, &sample);
    TEST_ASSERT_EQUAL_UINT32(IMU_SAMPLE_FLAG_SATURATED, sample.flags);

    TEST_ASSERT_TRUE(diag_mpu6050_is_genuine(0x68u));
    TEST_ASSERT_FALSE(diag_mpu6050_is_genuine(0x70u));
    TEST_ASSERT_FALSE(diag_mpu6050_is_genuine(0x72u));
    TEST_ASSERT_FALSE(diag_mpu6050_is_genuine(0x98u));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_raw_to_si_temperature_saturation_and_who_am_i);
    return UNITY_END();
}
