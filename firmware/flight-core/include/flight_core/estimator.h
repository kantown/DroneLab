#ifndef FLIGHT_CORE_ESTIMATOR_H
#define FLIGHT_CORE_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"

typedef struct {
    Quat attitude;
    Vec3 gyro_bias_rad_s;
    bool aligned;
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

typedef enum {
    /* Alignment leaves the bias estimate at zero for the integral term to learn. */
    ESTIMATOR_NO_BIAS_SEED,
    /* A still window seeds the bias estimate with its mean gyro, within the limit, as a flight
       controller calibrates its gyro at rest. */
    ESTIMATOR_SEED_BIAS,
} EstimatorBiasSeeding;

void estimator_reset(EstimatorState *state);

/* Mahony complementary filter. Gyro in rad/s and accelerometer specific force in m/s², body FRD. */
EstimatorStatus estimator_update(EstimatorState *state, const EstimatorParams *params,
                                 const Vec3 *gyro_rad_s, const Vec3 *accel_m_s2, float dt,
                                 EstimatorBiasSeeding seeding);

/* Roll of a body-to-world attitude, ZYX convention, in (-pi, pi]. */
float estimator_roll_rad(const Quat *attitude);

#endif
