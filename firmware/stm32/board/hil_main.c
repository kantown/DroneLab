#include "board.h"
#include "flight_core/contract_schema.h"
#include "hil/hil.h"

typedef struct {
    uint32_t core_id;
    uint32_t source_id;
    uint32_t firmware_id;
} BoardIds;

/* The ids LOG_START names flight-core by, and DEVICE_INFO this build. Volatile, so they are read from this object,
   the one the ELF check holds against core_id.txt and hil_firmware_id.txt, rather than from constants folded into
   the code. */
const volatile BoardIds board_ids = {FLIGHT_CORE_ID, FLIGHT_CORE_SOURCE_ID, FIRMWARE_ID};

static const uint8_t description[] = {CONTRACT_SCHEMA_BYTES};

static HilCore core;
static uint8_t received[256];
static uint8_t out[HIL_WRITE_BYTES_MAX];

_Static_assert(BOARD_LOOP_HZ == HIL_LOOP_HZ, "the loop runs at the rate HilCore counts its steps in");

static uint32_t cycles(void *context) {
    (void)context;
    return board_cycles();
}

/* What fits in the send ring now: a frame the core writes is never dropped there, so a header copy stays
   contiguous and every sequence number it gives goes out. */
static size_t room(void) {
    size_t space = board_uart_room();
    return space < sizeof out ? space : sizeof out;
}

/* Each frame is acted on as it completes, and its answer goes out before the next bytes are read: a lockstep output
   leaves without waiting for a loop tick. */
static void receive(void) {
    size_t n;
    while ((n = board_uart_read(received, sizeof received)) > 0u) {
        hil_receive(&core, received, n, board_time_us());
        size_t length = hil_flush(&core, out, room(), board_time_us());
        if (length > 0u) (void)board_uart_send(out, length);
    }
}

/* No servo, I2C or IMU: PA6 is never configured, and stays the input it is out of reset (MUST 8). */
int main(void) {
    board_clock_init();
    board_gpio_init();
    board_timers_init();
    BoardIdentity identity;
    board_identity_read(&identity);
    board_uart_init();

    HilIdentity hil_identity = {
        .description = description,
        .description_length = (uint32_t)sizeof description,
        .core_id = board_ids.core_id,
        .source_id = board_ids.source_id,
        .session_id = identity.session_id,
        .info =
            {
                .board = BOARD_NUCLEO_F411RE,
                .mcu_id_code = identity.id_code,
                .unique_id_0 = identity.unique_id[0],
                .unique_id_1 = identity.unique_id[1],
                .unique_id_2 = identity.unique_id[2],
                .flash_size_kb = identity.flash_kb,
                .clock_hz = BOARD_SYSCLK_HZ,
                .firmware_id = board_ids.firmware_id,
                .reset_cause = identity.reset_cause,
                .boot_count = identity.boot_count,
                .baud_rate = BOARD_BAUD,
            },
        .cycles = cycles,
        .cycles_context = NULL,
    };
    hil_init(&core, &hil_identity);

    board_loop_start();
    board_watchdog_start();
    for (;;) {
        uint32_t ticks = board_loop_wait_or_receive();
        uint32_t start_cycles = board_cycles();
        /* Before the step, so a real-time update takes the newest SENSOR_FRAME that has come. */
        receive();
        if (ticks == 0u) {
            hil_busy(&core, start_cycles, board_cycles());
            continue;
        }

        BoardUartCounters uart = board_uart_counters();
        HilStepIn in = {
            .now_us = board_time_us(),
            .start_cycles = start_cycles,
            .ticks = ticks,
            .button_down = board_button_down(),
            /* Received bytes lost either way: the interrupt came late, or the ring was full. */
            .uart_overruns = uart.rx_overruns + uart.rx_dropped,
        };
        HilStepOut step;
        hil_step(&core, &in, out, room(), &step);
        board_led_set(step.led_on);
        if (step.length > 0u) (void)board_uart_send(out, step.length);
        board_watchdog_feed();
        hil_step_end(&core, board_cycles());
    }
}
