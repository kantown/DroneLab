#include "board.h"
#include "diag/diag.h"
#include "flight_core/contract_schema.h"

typedef struct {
    uint32_t core_id;
    uint32_t source_id;
} BoardIds;

/* The ids LOG_START names flight-core by. Volatile, so LOG_START reads them from this object, the one
   the ELF check holds against core_id.txt, rather than from constants folded into the code. */
const volatile BoardIds board_ids = {FLIGHT_CORE_ID, FLIGHT_CORE_SOURCE_ID};

static const uint8_t description[] = {CONTRACT_SCHEMA_BYTES};

static DiagCore core;
static uint8_t received[256];
static uint8_t out[DIAG_STEP_BYTES_MAX];

_Static_assert(BOARD_LOOP_HZ == DIAG_LOOP_HZ, "the loop runs at the rate DiagCore counts its steps in");

int main(void) {
    board_servo_pin_low();
    board_clock_init();
    board_gpio_init();
    board_timers_init();
    BoardIdentity identity;
    board_identity_read(&identity);
    board_uart_init();

    DiagIdentity diag_identity = {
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
                /* No servo, IMU or scan: PA6 stays a GPIO driven low, and nothing reads I2C1. */
                .capabilities = DEVICE_CAPABILITY_LED | DEVICE_CAPABILITY_BUTTON,
                .reset_cause = identity.reset_cause,
                .boot_count = identity.boot_count,
                .baud_rate = BOARD_BAUD,
            },
    };
    diag_init(&core, &diag_identity);

    board_loop_start();
    board_watchdog_start();
    for (;;) {
        DiagStepIn in = {.ticks = board_loop_wait()};
        in.start_cycles = board_cycles();
        in.now_us = board_time_us();
        size_t n;
        while ((n = board_uart_read(received, sizeof received)) > 0u) diag_receive(&core, received, n, in.now_us);
        in.button_down = board_button_down();
        in.uart_overruns = board_uart_counters().rx_overruns;
        in.tx_room = board_uart_room();

        DiagStepOut step;
        diag_step(&core, &in, out, sizeof out, &step);
        if (step.length > 0u) (void)board_uart_send(out, step.length);
        board_led_set(step.led_on);
        board_watchdog_feed();
        diag_step_end(&core, board_cycles());
    }
}
