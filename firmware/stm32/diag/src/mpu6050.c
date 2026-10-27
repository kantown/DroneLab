#include "diag/mpu6050.h"

/* MPU-6000/6050 register map rev 4.2, §4.17-4.19: 8192 LSB/g at ±4 g, 65.5 LSB/(°/s) at ±500 °/s, and
   °C = raw / 340 + 36.53. */
#define ACCEL_M_S2_PER_LSB (9.80665f / 8192.0f)
#define GYRO_RAD_S_PER_LSB (0.0174532925f / 65.5f)
#define TEMPERATURE_C_PER_LSB (1.0f / 340.0f)
#define TEMPERATURE_OFFSET_C 36.53f

static int16_t word_at(const uint8_t *raw, uint32_t index) {
    return (int16_t)(uint16_t)((uint32_t)raw[2u * index] << 8 | raw[2u * index + 1u]);
}

void diag_mpu6050_convert(const uint8_t raw[DIAG_MPU6050_SAMPLE_BYTES], ImuSample *sample) {
    int16_t words[7];
    bool saturated = false;
    for (uint32_t i = 0; i < 7u; i++) {
        words[i] = word_at(raw, i);
        if (i != 3u && (words[i] == INT16_MIN || words[i] == INT16_MAX)) saturated = true;
    }
    sample->accel_m_s2 = (Vec3){(float)words[0] * ACCEL_M_S2_PER_LSB, (float)words[1] * ACCEL_M_S2_PER_LSB,
                                (float)words[2] * ACCEL_M_S2_PER_LSB};
    sample->temperature_c = (float)words[3] * TEMPERATURE_C_PER_LSB + TEMPERATURE_OFFSET_C;
    sample->gyro_rad_s = (Vec3){(float)words[4] * GYRO_RAD_S_PER_LSB, (float)words[5] * GYRO_RAD_S_PER_LSB,
                                (float)words[6] * GYRO_RAD_S_PER_LSB};
    sample->flags = saturated ? IMU_SAMPLE_FLAG_SATURATED : 0u;
}

bool diag_mpu6050_is_genuine(uint32_t who_am_i) {
    return who_am_i == DIAG_MPU6050_WHO_AM_I;
}
