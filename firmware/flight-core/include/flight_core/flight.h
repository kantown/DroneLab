#ifndef FLIGHT_CORE_FLIGHT_H
#define FLIGHT_CORE_FLIGHT_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"
#include "flight_core/estimator.h"
#include "flight_core/mission.h"
#include "flight_core/navigation.h"
#include "flight_core/pid.h"
#include "flight_core/position.h"

typedef struct {
    PidState roll_rate;
    PidState pitch_rate;
    PidState yaw_rate;
    /* What D needs: the rate at the last rate-loop tick and its low-passed derivative, both
       meaningful only once primed. */
    bool rate_primed;
    Vec3 last_rate_rad_s;
    Vec3 rate_derivative_rad_s2;
    EstimatorState attitude;
    PositionState position;
    NavigationState navigation;
    MissionState mission;
    /* The last tick's, 0 while the motors were stopped: what a failsafe tick outside ANGLE holds. */
    float collective;
    /* The last tick's tilt target, 0 while the motors were stopped: what a navigation loop that
       starts takes over. */
    float tilt_target_roll_rad;
    float tilt_target_pitch_rad;
} FlightState;

/* Also clears the mission. */
void flight_reset(FlightState *state);

/* See mission_load. */
bool flight_load_mission(FlightState *state, const Waypoint *items, uint32_t count, uint32_t current);

/* Motor outputs are always finite and within [0, 1]. */
FlightOutput flight_update(FlightState *state, const FlightParams *params, const SensorFrame *sensors,
                           const ControlTarget *target, float dt);

/* The angle loop alone: the body rate setpoint that turns this attitude towards the target. */
Vec3 flight_rate_setpoint(const Quat *attitude, const ControlTarget *target, const FlightParams *params);

/* The mixer alone: sets the four motors of `out` from a throttle and a roll, pitch and yaw command. */
void flight_mix(float throttle, const Vec3 *command, FlightOutput *out);

#endif
