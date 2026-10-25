#ifndef FLIGHT_CORE_ESTIMATOR_H
#define FLIGHT_CORE_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"

typedef struct {
    Quat attitude;
    Vec3 gyro_bias_rad_s;
    bool aligned;
    /* The attitude's heading follows the magnetometer, not just the gyro since alignment. */
    bool has_heading;
    float unaligned_s;
    /* The alignment window: usable samples so far, their sums and per-axis extremes. */
    uint32_t window_count;
    Vec3 accel_sum_m_s2;
    Vec3 gyro_sum_rad_s;
    Vec3 accel_min_m_s2;
    Vec3 accel_max_m_s2;
    Vec3 gyro_min_rad_s;
    Vec3 gyro_max_rad_s;
} EstimatorState;

typedef enum {
    ESTIMATOR_OK,
    /* Still filling the alignment window: the attitude means nothing yet. */
    ESTIMATOR_UNALIGNED,
    /* Non-finite input or dt, or a step whose result would not be finite: the state is untouched. */
    ESTIMATOR_REJECTED,
} EstimatorStatus;

void estimator_reset(EstimatorState *state);

/* Mahony complementary filter. Gyro in rad/s and accelerometer specific force in m/s², body FRD.
   A still alignment window seeds the bias estimate with its mean gyro, within the limit, as a flight
   controller calibrates its gyro at rest. */
EstimatorStatus estimator_update(EstimatorState *state, const EstimatorParams *params,
                                 const Vec3 *gyro_rad_s, const Vec3 *accel_m_s2, float dt);

#endif
