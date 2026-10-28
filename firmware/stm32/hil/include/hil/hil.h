#ifndef HIL_HIL_H
#define HIL_HIL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "diag/loop.h"
#include "flight_core/contract.h"
#include "flight_core/flight.h"
#include "flight_core/frame.h"
#include "safety/safety.h"

#define HIL_LOOP_HZ 500u
#define HIL_CONTROL_DT_S 0.002f
#define HIL_STATUS_EVERY_STEPS (HIL_LOOP_HZ / 10u)
/* Disarmed only: while armed a copy waits for HEADER_REQUEST. */
#define HIL_HEADER_EVERY_STEPS (10u * HIL_LOOP_HZ)
#define HIL_BUTTON_DEBOUNCE_US 20000u
/* LD2's blink while disarmed: on, then off, for this long each. */
#define HIL_BLINK_HALF_US 500000u
/* Frames waiting to be written: a run's calls refused at once, or anything due while a header copy is on
   the wire. */
#define HIL_PENDING_CAPACITY 16u
/* The largest payload a frame other than a header copy's carries: FLIGHT_OUTPUT's. */
#define HIL_PENDING_PAYLOAD_MAX 188u
/* The most one write puts out: a whole pending queue, which outweighs a header copy's largest frame. */
#define HIL_WRITE_BYTES_MAX (HIL_PENDING_CAPACITY * (FRAME_HEADER_SIZE + HIL_PENDING_PAYLOAD_MAX + FRAME_CRC_SIZE))

/* A free-running cycle counter at the board's clock, which times each flight_update. */
typedef uint32_t (*HilCycles)(void *context);

/* What the glue knows of the board at boot. */
typedef struct {
    /* The contract description the header copies carry, which the glue holds. */
    const uint8_t *description;
    uint32_t description_length;
    uint32_t core_id;
    uint32_t source_id;
    uint32_t session_id;
    /* All but the capabilities, the loop rate and the servo limits, which the core fills in. */
    DeviceInfo info;
    HilCycles cycles;
    void *cycles_context;
} HilIdentity;

typedef struct {
    /* The board's µs clock, which stamps the frames. */
    uint32_t now_us;
    /* The cycle counter at the step's start, and the loop ticks since the last step began. */
    uint32_t start_cycles;
    uint32_t ticks;
    /* B1, not debounced. */
    bool button_down;
    /* The glue's count since boot. */
    uint32_t uart_overruns;
} HilStepIn;

typedef struct {
    bool led_on;
    /* The frames written into the step's buffer, whole. */
    size_t length;
} HilStepOut;

typedef struct {
    uint8_t type;
    uint8_t length;
    uint8_t payload[HIL_PENDING_PAYLOAD_MAX];
} HilPending;

/* flight_update's times over a status window, in cycles. */
typedef struct {
    uint32_t min;
    uint32_t max;
    uint64_t sum;
    uint32_t count;
} HilCompute;

/* Real-time inputs' ages at the updates that used them, over a status window, in µs. */
typedef struct {
    uint32_t max;
    uint64_t sum;
    uint32_t count;
} HilAges;

/* The HIL firmware's state, which the glue owns: the controller the host's calls drive, the safety gate,
   and the board's stream out. */
typedef struct {
    HilIdentity identity;
    LogStart start;
    SafetyGate gate;
    DiagLoop loop;
    FrameParser parser;

    FlightState flight;
    FlightParams params;
    ControlTarget target;
    Waypoint mission[FLIGHT_MISSION_CAPACITY];
    /* Any tick runs next: after boot and after a RESET. */
    bool any_tick;
    uint32_t last_tick;
    uint32_t updates;
    HilCompute compute;

    /* Real-time: the newest SENSOR_FRAME, which each loop step updates with; none after a RESET or an
       ARM. */
    bool input_held;
    bool input_used;
    TickInput input;
    uint32_t input_at_us;
    uint32_t last_received_tick;
    uint32_t stale_ticks;
    uint32_t skipped_inputs;
    HilAges ages;

    bool host_seen;
    uint32_t host_sequence;
    uint32_t sequence_gaps;
    /* Set by a gap in the host's sequence, and cleared only by a RESET that came in sequence. */
    bool gap;
    uint32_t gap_first_missing;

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
    HilPending pending[HIL_PENDING_CAPACITY];
    uint32_t pending_head;
    uint32_t pending_count;
    uint8_t chunk[FRAME_MAX_PAYLOAD];

    bool button_down;
    bool button_candidate;
    uint32_t button_since_us;
    uint32_t button_presses;
    uint32_t uart_overruns;
} HilCore;

void hil_init(HilCore *core, const HilIdentity *identity);

/* The host's bytes, as they came, at the board's `now_us`: each complete frame is acted on at once. In
   lockstep a SENSOR_FRAME runs flight_update before this returns; in real-time it becomes the input
   the next loop steps update with. */
void hil_receive(HilCore *core, const uint8_t *bytes, size_t length, uint32_t now_us);

/* The frames waiting, written whole into `out` within `capacity`, unless a header copy is on the wire;
   the bytes written. Called after hil_receive, so a lockstep output goes out without waiting for a
   step. */
size_t hil_flush(HilCore *core, uint8_t *out, size_t capacity, uint32_t now_us);

/* One loop step: the safety state, the real-time update, the LED, and the frames due, written whole
   into `out` within `capacity`. */
void hil_step(HilCore *core, const HilStepIn *in, uint8_t *out, size_t capacity, HilStepOut *result);

/* The cycle counter at the step's end, for its busy time. */
void hil_step_end(HilCore *core, uint32_t end_cycles);

/* A wake that ran no step, for received bytes alone, from its start to its end in cycles: its busy time counts in
   the loop's, since a lockstep flight_update mostly runs in one. */
void hil_busy(HilCore *core, uint32_t start_cycles, uint32_t end_cycles);

HilState hil_state(const HilCore *core);

#endif
