#include "diag/session.h"

#define FNV_OFFSET 2166136261u
#define FNV_PRIME 16777619u

static uint32_t fnv1a(uint32_t hash, uint32_t word) {
    for (uint32_t i = 0; i < 4u; i++) {
        hash ^= (word >> (8u * i)) & 0xFFu;
        hash *= FNV_PRIME;
    }
    return hash;
}

uint32_t diag_session_id(const uint32_t unique_id[3], uint32_t boot_count, uint32_t noise) {
    uint32_t hash = FNV_OFFSET;
    for (uint32_t i = 0; i < 3u; i++) hash = fnv1a(hash, unique_id[i]);
    hash = fnv1a(hash, boot_count);
    return fnv1a(hash, noise);
}
