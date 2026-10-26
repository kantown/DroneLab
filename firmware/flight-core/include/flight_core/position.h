#ifndef FLIGHT_CORE_POSITION_H
#define FLIGHT_CORE_POSITION_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"
#include "flight_core/geo.h"

/* What navigation reads of the position estimate. */
typedef struct {
    /* World NED from home; north and east zero until home, down until the barometer reference. */
    Vec3 position_m;
    Vec3 velocity_m_s;
    bool has_home;
    GeoReference home;
    /* North and east, and down, each with a fresh enough correction to fly on. */
    bool horizontal_valid;
    bool vertical_valid;
} PositionEstimate;

typedef struct {
    PositionEstimate estimate;
    /* World NED: the GPS velocity's low-passed change between fixes, which the attitude estimator
       takes off the accelerometer while valid. */
    Vec3 acceleration_m_s2;
    bool acceleration_valid;
    /* The filter's third state per world NED axis, added to the accelerometer: in time, a constant
       accelerometer bias. */
    Vec3 correction_m_s2;
    /* The last good fix, world NED from home, carried on by its own velocity between fixes. */
    float fix_north_m;
    float fix_east_m;
    Vec3 fix_velocity_m_s;
    /* Since the last good fix; counts only with has_fix, which turning the GPS side off clears. */
    float gps_age_s;
    bool has_fix;
    /* The last good pressure's altitude above the reference, and as gps_age_s and has_fix. */
    float baro_altitude_m;
    float baro_age_s;
    bool has_pressure;
    bool has_reference;
    float reference_pa;
    /* The alignment window's good pressures: how many, the first and the others' sum less it. */
    uint32_t window_count;
    float window_first_pa;
    float window_sum_pa;
    /* Aligned on an earlier update, so the window has been taken. */
    bool started;
    /* Each side was on at the last update, so turning it off withdraws what it set. */
    bool gps_on;
    bool baro_on;
} PositionState;

typedef struct {
    /* Body to world, as the attitude estimator has it after this tick. */
    Quat attitude;
    bool aligned;
    /* The attitude's alignment window holds no sample after this tick: it started again. */
    bool window_empty;
    /* Specific force, body FRD. */
    Vec3 accel_m_s2;
    /* Each counts only when fresh. */
    float pressure_pa;
    bool pressure_fresh;
    GpsFix gps;
    bool gps_fresh;
    /* The attitude estimator refused the frame: time passes, and nothing in the frame is read. */
    bool rejected;
} PositionInput;

/* No home, no reference and nothing valid, the acceleration included. */
void position_reset(PositionState *state);

/* One tick of the third-order complementary filter per world axis, from the accelerometer, the GPS
   on north and east and the barometer on down. A side whose tau or timeout is not positive and finite
   is off: it sets nothing, and turning it off withdraws its validity. A rejected tick runs the
   timeouts and carries the estimate on at its velocity; a dt that is not positive and finite does
   nothing. The accelerometer is finite unless the tick was rejected. */
void position_update(PositionState *state, const PositionParams *params, const PositionInput *input, float dt);

#endif
