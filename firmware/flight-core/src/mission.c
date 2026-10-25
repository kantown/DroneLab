#include <math.h>

#include "flight_core/geo.h"
#include "flight_core/mission.h"

void mission_reset(MissionState *mission) {
    mission->count = 0;
    mission->index = 0;
}

bool mission_load(MissionState *mission, const Waypoint *items, uint32_t count, uint32_t current) {
    if (count > FLIGHT_MISSION_CAPACITY) return false;
    for (uint32_t i = 0; i < count; i++) {
        if (!geo_latitude_valid(items[i].latitude_bam) || !isfinite(items[i].altitude_m)) return false;
    }
    for (uint32_t i = 0; i < count; i++) mission->items[i] = items[i];
    mission->count = count;
    mission->index = count == 0 ? 0 : current < count ? current : count - 1;
    return true;
}
