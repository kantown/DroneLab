#ifndef DIAG_SESSION_H
#define DIAG_SESSION_H

#include <stdint.h>

/* FNV-1a 32 over the 96-bit unique id, the boot count and `noise`, each word little-endian. The boot
   count tells resets apart while the board stays powered, and the noise (the F411 has no random number
   generator) the boots after a power cut, which clears the count. */
uint32_t diag_session_id(const uint32_t unique_id[3], uint32_t boot_count, uint32_t noise);

#endif
