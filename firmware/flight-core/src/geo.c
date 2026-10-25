#include <math.h>

#include "flight_core/geo.h"

/* WGS-84. */
#define SEMI_MAJOR_AXIS_M 6378137.0f
#define ECCENTRICITY_SQ 6.69437999014e-3f
/* pi / 2^31: a full turn is 2^32 units. */
#define RAD_PER_BAM 1.46291807927e-9f
#define LATITUDE_LIMIT_BAM (INT32_C(1) << 30)
#define HALF_TURN_BAM (INT64_C(1) << 31)

bool geo_latitude_valid(int32_t latitude_bam) {
    return latitude_bam >= -LATITUDE_LIMIT_BAM && latitude_bam <= LATITUDE_LIMIT_BAM;
}

bool geo_reference(GeoReference *reference, int32_t latitude_bam, int32_t longitude_bam) {
    if (!geo_latitude_valid(latitude_bam)) return false;
    float latitude = (float)latitude_bam * RAD_PER_BAM;
    float s = sinf(latitude);
    float w = sqrtf(1.0f - ECCENTRICITY_SQ * s * s);
    reference->latitude_bam = latitude_bam;
    reference->longitude_bam = longitude_bam;
    reference->north_m_per_bam = SEMI_MAJOR_AXIS_M * (1.0f - ECCENTRICITY_SQ) / (w * w * w) * RAD_PER_BAM;
    reference->east_m_per_bam = SEMI_MAJOR_AXIS_M / w * cosf(latitude) * RAD_PER_BAM;
    return true;
}

Vec3 geo_ned(const GeoReference *reference, int32_t latitude_bam, int32_t longitude_bam, float altitude_m) {
    int64_t north = (int64_t)latitude_bam - reference->latitude_bam;
    int64_t east = (int64_t)longitude_bam - reference->longitude_bam;
    if (east >= HALF_TURN_BAM) {
        east -= 2 * HALF_TURN_BAM;
    } else if (east < -HALF_TURN_BAM) {
        east += 2 * HALF_TURN_BAM;
    }
    Vec3 ned = {(float)north * reference->north_m_per_bam, (float)east * reference->east_m_per_bam, -altitude_m};
    return ned;
}
