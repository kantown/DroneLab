#ifndef FLIGHT_CORE_MISSION_H
#define FLIGHT_CORE_MISSION_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"
#include "flight_core/position.h"

typedef struct {
    Waypoint items[FLIGHT_MISSION_CAPACITY];
    uint32_t count;
    /* The waypoint flown next; 0 while the mission is empty. */
    uint32_t index;
    /* Where the quad was when MISSION started, or the mission last loaded: the first leg's start and
       an empty mission's hold point. World NED from home. Each axis follows the estimate until it is
       known, and is held from then on. */
    Vec3 start_m;
    bool horizontal_known;
    bool vertical_known;
    /* From true north, clockwise seen from above: the bearing of the last leg long enough to have one,
       or the quad's own heading from when it was first known after the start. */
    float heading_rad;
    bool heading_known;
} MissionState;

/* What MISSION flies to this tick. */
typedef struct {
    /* World NED from home. */
    Vec3 position_m;
    float heading_rad;
} MissionGoal;

void mission_reset(MissionState *mission);

/* Copies `count` waypoints and flies items[current] next, clamped into the list. Only the caller
   knows which waypoint an edit removed or inserted, so it gives `current`. A count over capacity, or
   a waypoint whose latitude is out of range or whose altitude is not finite, keeps the old mission
   and returns false; `items` is not read then, nor when count is 0. A load starts the mission again
   from where the quad is. */
bool mission_load(MissionState *mission, const Waypoint *items, uint32_t count, uint32_t current);

/* One MISSION tick. With the position known, a waypoint reached within the radius in three
   dimensions moves the index on, unless it is the last, which is then held. The heading follows the
   bearing of the leg into the waypoint flown, from the one before or, for the first, from the start;
   a leg no longer than the radius horizontally keeps the heading held, and so does any leg until the
   start is known horizontally. `restart` starts again from where the quad is, as a load does;
   heading_rad is the quad's, known when has_heading. */
MissionGoal mission_update(MissionState *mission, const PositionEstimate *estimate, float heading_rad,
                           bool has_heading, float acceptance_radius_m, bool restart);

#endif
