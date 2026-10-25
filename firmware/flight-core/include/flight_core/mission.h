#ifndef FLIGHT_CORE_MISSION_H
#define FLIGHT_CORE_MISSION_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"

typedef struct {
    Waypoint items[FLIGHT_MISSION_CAPACITY];
    uint32_t count;
    /* The waypoint flown next; 0 while the mission is empty. */
    uint32_t index;
} MissionState;

void mission_reset(MissionState *mission);

/* Copies `count` waypoints and flies items[current] next, clamped into the list. Only the caller
   knows which waypoint an edit removed or inserted, so it gives `current`. A count over capacity, or
   a waypoint whose latitude is out of range or whose altitude is not finite, keeps the old mission
   and returns false; `items` is not read then, nor when count is 0. */
bool mission_load(MissionState *mission, const Waypoint *items, uint32_t count, uint32_t current);

#endif
