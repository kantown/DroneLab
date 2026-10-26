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
    /* Since the last usable fresh field; in the alignment window, since the last fresh finite one, as
       it has no tilt yet to judge one by. */
    float mag_age_s;
    /* About world down: what the last usable field measured of the heading error, less the
       correction applied since, so each reading corrects until the next whatever the rates. */
    float heading_error_rad;
    float unaligned_s;
    /* The alignment window: usable samples so far, their sums and per-axis extremes. */
    uint32_t window_count;
    Vec3 accel_sum_m_s2;
    Vec3 gyro_sum_rad_s;
    Vec3 accel_min_m_s2;
    Vec3 accel_max_m_s2;
    Vec3 gyro_min_rad_s;
    Vec3 gyro_max_rad_s;
    /* The window's fresh finite fields as read: how many, their sum and the latest. */
    uint32_t mag_count;
    Vec3 mag_sum_ut;
    Vec3 mag_latest_ut;
} EstimatorState;

typedef struct {
    Vec3 gyro_rad_s;
    /* Specific force: (0, 0, -g) level and at rest. */
    Vec3 accel_m_s2;
    /* As read, before the hard-iron offset; counts only when mag_fresh. */
    Vec3 mag_ut;
    bool mag_fresh;
    /* World NED: what the accelerometer reads on top of gravity, from the GPS velocity. Counts only
       when has_acceleration. */
    Vec3 acceleration_m_s2;
    bool has_acceleration;
} EstimatorInput;

typedef enum {
    ESTIMATOR_OK,
    /* Still filling the alignment window: the attitude means nothing yet. */
    ESTIMATOR_UNALIGNED,
    /* Non-finite input or dt, or a step whose result would not be finite: the state is untouched. */
    ESTIMATOR_REJECTED,
} EstimatorStatus;

void estimator_reset(EstimatorState *state);

/* Mahony complementary filter, body FRD, with the magnetometer correcting the heading only.
   A still alignment window seeds the bias estimate with its mean gyro, within the limit, as a flight
   controller calibrates its gyro at rest. Only a non-finite gyro, accelerometer or dt is rejected: a
   field that cannot be used, or an acceleration that is not finite, is left out. */
EstimatorStatus estimator_update(EstimatorState *state, const EstimatorParams *params,
                                 const EstimatorInput *input, float dt);

#endif
