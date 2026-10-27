#include "board.h"
#include "diag/mpu6050.h"

/* MPU-6000/MPU-6050 Register Map and Descriptions, revision 4.2. */
#define SMPLRT_DIV 0x19u
#define CONFIG 0x1Au
#define GYRO_CONFIG 0x1Bu
#define ACCEL_CONFIG 0x1Cu
#define ACCEL_XOUT_H 0x3Bu
#define PWR_MGMT_1 0x6Bu
#define WHO_AM_I 0x75u

#define RETRY_US 1000000u

static bool ready;
static uint32_t retry_at_us;

uint32_t board_imu_who_am_i(void) {
    uint8_t value;
    return board_i2c_read(DIAG_MPU6050_ADDRESS, WHO_AM_I, &value, 1u) ? value : 0xFFFFFFFFu;
}

static bool set_up(void) {
    /* Another chip is left alone, and named by the scan. */
    if (!diag_mpu6050_is_genuine(board_imu_who_am_i())) return false;
    /* Awake, clocked from the X gyro's PLL; DLPF 2 (about 98 Hz) with the gyro at 1 kHz, so SMPLRT_DIV 1 gives 500
       samples a second; FS_SEL 1, ±500 °/s; AFS_SEL 1, ±4 g. */
    return board_i2c_write(DIAG_MPU6050_ADDRESS, PWR_MGMT_1, 0x01u) &&
           board_i2c_write(DIAG_MPU6050_ADDRESS, CONFIG, 0x02u) &&
           board_i2c_write(DIAG_MPU6050_ADDRESS, SMPLRT_DIV, 0x01u) &&
           board_i2c_write(DIAG_MPU6050_ADDRESS, GYRO_CONFIG, 0x08u) &&
           board_i2c_write(DIAG_MPU6050_ADDRESS, ACCEL_CONFIG, 0x08u);
}

bool board_imu_read(uint32_t now_us, uint8_t raw[DIAG_MPU6050_SAMPLE_BYTES]) {
    if (!ready) {
        if ((int32_t)(now_us - retry_at_us) < 0) return false;
        ready = set_up();
    }
    if (ready && board_i2c_read(DIAG_MPU6050_ADDRESS, ACCEL_XOUT_H, raw, DIAG_MPU6050_SAMPLE_BYTES)) return true;
    ready = false;
    retry_at_us = now_us + RETRY_US;
    return false;
}
