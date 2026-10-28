#ifndef SAFETY_SAFETY_H
#define SAFETY_SAFETY_H

#include <stdbool.h>
#include <stdint.h>

#include "flight_core/contract.h"

#define SAFETY_HEARTBEAT_TIMEOUT_US 500000u

/* The arming, heartbeat and contract gate both firmwares share (MUST 8). Times are the board's µs clock,
   which wraps after 71.6 min: a heartbeat is aged by every step long before that, so a wrapped age never
   reads as fresh. */
typedef struct {
    /* The modes ARM takes, a bit each: 1u << mode. */
    uint32_t modes;
    /* 0 while disarmed. */
    ArmMode mode;
    DisarmReason disarm_reason;
    /* The last HEARTBEAT of any contract, and the last that carried this board's. */
    bool heartbeat_seen;
    uint32_t heartbeat_us;
    bool matched_seen;
    uint32_t matched_us;
    /* Whether the last HEARTBEAT carried this board's contract hash. */
    bool contract_match;
} SafetyGate;

typedef struct {
    /* 0 when accepted. */
    ErrorCode code;
    uint32_t detail;
} SafetyRefusal;

void safety_init(SafetyGate *gate, uint32_t modes, bool after_watchdog_reset);

void safety_heartbeat(SafetyGate *gate, uint32_t contract_hash, uint32_t now_us);

/* Before anything acts on the armed state: disarms once the last matching HEARTBEAT is older than
   SAFETY_HEARTBEAT_TIMEOUT_US. */
void safety_step(SafetyGate *gate, uint32_t now_us);

/* A HEARTBEAT of any contract came within the timeout. */
bool safety_heartbeat_fresh(const SafetyGate *gate, uint32_t now_us);

/* Arming picks the mode, so an ARM for another mode while armed is refused. */
SafetyRefusal safety_arm(SafetyGate *gate, ArmMode mode, uint32_t now_us);

/* Under any contract, armed or not; a disarm that changes the state records its reason. */
void safety_disarm(SafetyGate *gate, DisarmReason reason);

#endif
