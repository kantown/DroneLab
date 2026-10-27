#ifndef DIAG_DIAG_H
#define DIAG_DIAG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "diag/loop.h"
#include "diag/mpu6050.h"
#include "diag/safety.h"
#include "flight_core/contract.h"
#include "flight_core/frame.h"

#define DIAG_LOOP_HZ 500u
#define DIAG_CONTROL_DT_S 0.002f
#define DIAG_STATUS_EVERY_STEPS (DIAG_LOOP_HZ / 10u)
#define DIAG_HEADER_EVERY_STEPS (10u * DIAG_LOOP_HZ)
#define DIAG_BUTTON_DEBOUNCE_US 20000u
/* LD2's blink: on, then off, for this long each. */
#define DIAG_BLINK_HALF_US 500000u
/* Frames due while a header copy is on the wire, or while there is no room to send them. A copy takes
   one step per frame, about 13. */
#define DIAG_PENDING_CAPACITY 32u
/* The largest payload a frame other than a header copy's carries: DIAG_STATUS's. */
#define DIAG_PENDING_PAYLOAD_MAX 80u
/* The most a step writes: a whole pending queue, which outweighs a header copy's largest frame. A smaller
   `out` drops IMU samples a larger one would have sent. */
#define DIAG_STEP_BYTES_MAX (DIAG_PENDING_CAPACITY * (FRAME_HEADER_SIZE + DIAG_PENDING_PAYLOAD_MAX + FRAME_CRC_SIZE))

/* What the glue knows of the board at boot. */
typedef struct {
    /* The contract description the header copies carry, which the glue holds. */
    const uint8_t *description;
    uint32_t description_length;
    uint32_t core_id;
    uint32_t source_id;
    uint32_t session_id;
    /* All but the loop rate and the servo limits, which the core fills in. */
    DeviceInfo info;
} DiagIdentity;

typedef struct {
    /* The board's µs clock, which stamps the frames. */
    uint32_t now_us;
    /* The cycle counter at the step's start, and the loop ticks since the last step began. */
    uint32_t start_cycles;
    uint32_t ticks;
    /* B1, not debounced. */
    bool button_down;
    /* Whether the MPU6050 was read this step, and the bytes it gave. */
    bool imu_read;
    uint8_t imu_raw[DIAG_MPU6050_SAMPLE_BYTES];
    /* The glue's counts since boot. */
    uint32_t uart_overruns;
    uint32_t i2c_errors;
    /* Free bytes in the send ring: no frame is queued past them. */
    size_t tx_room;
} DiagStepIn;

typedef struct {
    /* 0: no pulses, the pin held low. */
    uint32_t servo_pulse_us;
    bool led_on;
    /* Until diag_scan_done. */
    bool scan_requested;
    /* The frames written into the step's buffer, whole. */
    size_t length;
} DiagStepOut;

typedef struct {
    uint8_t type;
    uint8_t length;
    uint8_t payload[DIAG_PENDING_PAYLOAD_MAX];
} DiagPending;

/* The diagnostics firmware's state, which the glue owns: the host's frames in, the safety state, and
   the board's stream out. */
typedef struct {
    DiagIdentity identity;
    LogStart start;
    DiagSafety safety;
    DiagLoop loop;
    FrameParser parser;
    bool host_seen;
    uint32_t host_sequence;
    uint32_t sequence_gaps;

    uint32_t step;
    bool clock_started;
    uint32_t last_us;
    uint64_t uptime_us;

    /* The header copy's next frame: 0 its LOG_START, 1 + i description chunk i, then DEVICE_INFO;
       none while `copying` is false. */
    bool copying;
    uint32_t copy_next;
    bool copy_requested;
    uint32_t sequence;
    uint32_t frames_dropped;
    DiagPending pending[DIAG_PENDING_CAPACITY];
    uint32_t pending_head;
    uint32_t pending_count;
    uint8_t chunk[FRAME_MAX_PAYLOAD];

    LedMode led_mode;
    bool button_down;
    bool button_candidate;
    uint32_t button_since_us;
    uint32_t button_presses;
    uint32_t imu_rate_hz;
    bool imu_answering;
    bool scan_requested;
    uint32_t uart_overruns;
    uint32_t i2c_errors;
} DiagCore;

void diag_init(DiagCore *core, const DiagIdentity *identity);

/* The host's bytes, as they came, at the board's `now_us`: each complete frame is acted on at once. */
void diag_receive(DiagCore *core, const uint8_t *bytes, size_t length, uint32_t now_us);

/* One loop step: the safety state, the outputs, and the frames due, written whole into `out` within
   `capacity` and `in->tx_room`. */
void diag_step(DiagCore *core, const DiagStepIn *in, uint8_t *out, size_t capacity, DiagStepOut *result);

/* The cycle counter at the step's end, for its busy time. */
void diag_step_end(DiagCore *core, uint32_t end_cycles);

/* The scan the last step asked for: the addresses that answered, a bit each, and WHO_AM_I at 0x68
   (0xFFFFFFFF when it did not answer). */
void diag_scan_done(DiagCore *core, const uint32_t answered[4], uint32_t who_am_i);

#endif
