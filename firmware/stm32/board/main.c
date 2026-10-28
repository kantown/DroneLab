#include "board.h"
#include "diag/diag.h"
#include "flight_core/contract_schema.h"
#include "servo.h"

typedef struct {
    uint32_t core_id;
    uint32_t source_id;
    uint32_t firmware_id;
} BoardIds;

/* The ids LOG_START names flight-core by, and DEVICE_INFO this build. Volatile, so they are read from this object,
   the one the ELF check holds against core_id.txt and firmware_id.txt, rather than from constants folded into the
   code. */
const volatile BoardIds board_ids = {FLIGHT_CORE_ID, FLIGHT_CORE_SOURCE_ID, FIRMWARE_ID};

static const uint8_t description[] = {CONTRACT_SCHEMA_BYTES};

static DiagCore core;
static uint8_t received[256];
static uint8_t out[DIAG_STEP_BYTES_MAX];

#define SCAN_FIRST 0x08u
#define SCAN_LAST 0x77u
/* Probes take about 30 µs each. With a step's 0.5 ms IMU read, this leaves the loop's 2 ms some room, and bounds
   the gap when a probe times out. */
#define SCAN_BUDGET_US 500u

typedef struct {
    uint32_t next;
    uint32_t answered[4];
} Scan;

static Scan scan = {.next = SCAN_FIRST};

/* The scan the core asked for, a part in each gap between steps, so the loop keeps its rate. */
static void scan_some(void) {
    uint32_t start = board_time_us();
    while (scan.next <= SCAN_LAST && board_time_us() - start < SCAN_BUDGET_US) {
        if (board_i2c_probe((uint8_t)scan.next)) scan.answered[scan.next / 32u] |= 1u << (scan.next % 32u);
        scan.next++;
    }
    if (scan.next <= SCAN_LAST) return;
    bool mpu6050 = (scan.answered[DIAG_MPU6050_ADDRESS / 32u] & 1u << (DIAG_MPU6050_ADDRESS % 32u)) != 0u;
    diag_scan_done(&core, scan.answered, mpu6050 ? board_imu_who_am_i() : 0xFFFFFFFFu);
    scan = (Scan){.next = SCAN_FIRST};
}

_Static_assert(BOARD_LOOP_HZ == DIAG_LOOP_HZ, "the loop runs at the rate DiagCore counts its steps in");

int main(void) {
    board_servo_off();
    board_clock_init();
    board_gpio_init();
    board_timers_init();
    board_servo_init();
    board_i2c_init();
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
                .firmware_id = board_ids.firmware_id,
                .capabilities = DEVICE_CAPABILITY_LED | DEVICE_CAPABILITY_BUTTON | DEVICE_CAPABILITY_SERVO |
                                DEVICE_CAPABILITY_IMU | DEVICE_CAPABILITY_I2C_SCAN,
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
        in.imu_read = board_imu_read(in.now_us, in.imu_raw);
        in.i2c_errors = board_i2c_errors();
        in.button_down = board_button_down();
        BoardUartCounters uart = board_uart_counters();
        /* Received bytes lost either way: the interrupt came late, or the ring was full. */
        in.uart_overruns = uart.rx_overruns + uart.rx_dropped;
        in.tx_room = board_uart_room();

        DiagStepOut step;
        diag_step(&core, &in, out, sizeof out, &step);
        board_servo_apply(step.servo_pulse_us);
        board_led_set(step.led_on);
        if (step.length > 0u) (void)board_uart_send(out, step.length);
        board_watchdog_feed();
        diag_step_end(&core, board_cycles());
        if (step.scan_requested) scan_some();
    }
}
