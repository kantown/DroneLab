#ifndef DIAG_MPU6050_H
#define DIAG_MPU6050_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"

#define DIAG_MPU6050_ADDRESS 0x68u
#define DIAG_MPU6050_WHO_AM_I 0x68u
/* ACCEL_XOUT_H (0x3B) through GYRO_ZOUT_L (0x48): accel, temperature, gyro, each big-endian. */
#define DIAG_MPU6050_SAMPLE_BYTES 14u

/* The 14 bytes at ±500 °/s and ±4 g into `sample`'s axes, temperature and saturated flag, in the
   chip's own axes. */
void diag_mpu6050_convert(const uint8_t raw[DIAG_MPU6050_SAMPLE_BYTES], ImuSample *sample);

/* Clones answer 0x70, 0x72 or 0x98, and read otherwise. */
bool diag_mpu6050_is_genuine(uint32_t who_am_i);

#endif
