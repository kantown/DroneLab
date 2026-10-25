#include <math.h>

#include "flight_core/geo.h"
#include "flight_core/mission.h"

void mission_reset(MissionState *mission) {
    mission->count = 0;
    mission->index = 0;
    mission->start_m = (Vec3){0.0f, 0.0f, 0.0f};
    mission->horizontal_known = false;
    mission->vertical_known = false;
    mission->heading_rad = 0.0f;
    mission->heading_known = false;
}

static void restart(MissionState *mission) {
    mission->horizontal_known = false;
    mission->vertical_known = false;
    mission->heading_known = false;
}

bool mission_load(MissionState *mission, const Waypoint *items, uint32_t count, uint32_t current) {
    if (count > FLIGHT_MISSION_CAPACITY) return false;
    for (uint32_t i = 0; i < count; i++) {
        if (!geo_latitude_valid(items[i].latitude_bam) || !isfinite(items[i].altitude_m)) return false;
    }
    for (uint32_t i = 0; i < count; i++) mission->items[i] = items[i];
    mission->count = count;
    mission->index = count == 0 ? 0 : current < count ? current : count - 1;
    restart(mission);
    return true;
}

static Vec3 waypoint_ned(const GeoReference *home, const Waypoint *waypoint) {
    return geo_ned(home, waypoint->latitude_bam, waypoint->longitude_bam, waypoint->altitude_m);
}

MissionGoal mission_update(MissionState *mission, const PositionEstimate *estimate, float heading_rad,
                           bool has_heading, float acceptance_radius_m, bool restarting) {
    if (restarting) restart(mission);
    if (!mission->horizontal_known) {
        mission->start_m.x = estimate->position_m.x;
        mission->start_m.y = estimate->position_m.y;
        mission->horizontal_known = estimate->has_home && estimate->horizontal_valid;
    }
    if (!mission->vertical_known) {
        mission->start_m.z = estimate->position_m.z;
        mission->vertical_known = estimate->vertical_valid;
    }
    if (!mission->heading_known) {
        mission->heading_rad = heading_rad;
        mission->heading_known = has_heading;
    }
    MissionGoal goal = {mission->start_m, mission->heading_rad};
    if (mission->count == 0) return goal;

    const GeoReference *home = &estimate->home;
    bool known = estimate->has_home && estimate->horizontal_valid && estimate->vertical_valid;
    if (known && mission->index + 1 < mission->count) {
        Vec3 at = waypoint_ned(home, &mission->items[mission->index]);
        Vec3 d = {at.x - estimate->position_m.x, at.y - estimate->position_m.y, at.z - estimate->position_m.z};
        if (sqrtf(d.x * d.x + d.y * d.y + d.z * d.z) <= acceptance_radius_m) mission->index++;
    }
    goal.position_m = waypoint_ned(home, &mission->items[mission->index]);
    Vec3 from = mission->index == 0 ? mission->start_m : waypoint_ned(home, &mission->items[mission->index - 1]);
    float north = goal.position_m.x - from.x;
    float east = goal.position_m.y - from.y;
    /* A bearing needs home, and the first leg its start: both are there once the start is known
       horizontally. */
    if (mission->horizontal_known && sqrtf(north * north + east * east) > acceptance_radius_m) {
        mission->heading_rad = atan2f(east, north);
    }
    goal.heading_rad = mission->heading_rad;
    return goal;
}
