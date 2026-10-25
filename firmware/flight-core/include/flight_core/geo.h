#ifndef FLIGHT_CORE_GEO_H
#define FLIGHT_CORE_GEO_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"

/* A point that world NED positions are measured from, with the flat-earth scale there. */
typedef struct {
    int32_t latitude_bam;
    int32_t longitude_bam;
    /* The WGS-84 radii of curvature at the reference latitude, the east one times its cosine, per
       binary-angle unit. */
    float north_m_per_bam;
    float east_m_per_bam;
} GeoReference;

/* Within +-2^30 units, +-pi/2. */
bool geo_latitude_valid(int32_t latitude_bam);

/* False, leaving the reference untouched, for a latitude out of range. */
bool geo_reference(GeoReference *reference, int32_t latitude_bam, int32_t longitude_bam);

/* World NED from the reference on its local tangent plane: north is dlat * R_N, east dlon * R_E *
   cos(lat0), the longitude difference taken the short way round, and down is -altitude. The
   difference is exact before it becomes a float, so the precision does not depend on where on Earth
   the reference is. The error is about d^2 / R * tan(lat0): 15 cm at 1 km at 45 degrees. */
Vec3 geo_ned(const GeoReference *reference, int32_t latitude_bam, int32_t longitude_bam, float altitude_m);

#endif
