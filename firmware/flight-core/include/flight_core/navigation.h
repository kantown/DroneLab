#ifndef FLIGHT_CORE_NAVIGATION_H
#define FLIGHT_CORE_NAVIGATION_H

#include <stdbool.h>

#include "flight_core/contract.h"
#include "flight_core/pid.h"
#include "flight_core/position.h"

/* The cascade above the angle loop: position to velocity to acceleration, per NED axis. */
typedef struct {
    PidState velocity_north;
    PidState velocity_east;
    PidState climb;
    /* The mode the loops last ran for: a change primes them. */
    FlightMode mode;
    /* Each loop ran on the last tick, so it carries on rather than priming. */
    bool horizontal_running;
    bool vertical_running;
    /* ALTITUDE: above home. */
    float altitude_target_m;
} NavigationState;

/* What the mode asks of the cascade. */
typedef struct {
    /* ALTITUDE flies the pilot's tilt, yaw rate and climb rate; any other mode the position and
       heading. */
    FlightMode mode;
    /* As ControlTarget's. */
    float roll_rad;
    float pitch_rad;
    float yaw_rate_rad_s;
    float climb_rate_m_s;
    /* World NED from home; only the altitude is read without home. */
    Vec3 position_m;
    /* From true north, clockwise seen from above. */
    float heading_rad;
} NavigationTarget;

/* What the cascade flies from. */
typedef struct {
    /* Body to world. */
    Quat attitude;
    bool has_heading;
    PositionEstimate position;
    /* The last tick's, which a loop that starts takes over: zero while the motors were stopped. */
    float collective;
    float tilt_roll_rad;
    float tilt_pitch_rad;
} NavigationInput;

typedef struct {
    /* For the angle loop, as ControlTarget's. */
    float roll_rad;
    float pitch_rad;
    float yaw_rate_rad_s;
    /* For the mixer, in [0, 1]. */
    float collective;
    /* World NED; zero on the axes of a loop that did not run. */
    Vec3 velocity_setpoint_m_s;
    Vec3 acceleration_setpoint_m_s2;
    /* Zero unless the mode holds a heading. */
    float heading_target_rad;
} NavigationCommand;

/* The attitude's turn about world down, from true north clockwise seen from above, in [-pi, pi];
   0 upside down, where any heading is as good. */
float navigation_heading(const Quat *attitude);

/* Nothing running, so the next update primes every loop. */
void navigation_reset(NavigationState *state);

/* One tick of ALTITUDE, POSITION or MISSION, any mode but ALTITUDE flying as POSITION does. dt is
   positive and finite, and every target field the mode reads finite. */
NavigationCommand navigation_update(NavigationState *state, const NavigationParams *params,
                                    const NavigationTarget *target, const NavigationInput *input, float dt);

#endif
