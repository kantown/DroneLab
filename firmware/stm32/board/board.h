#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The clock tree (RM0383, RCC): SYSCLK and AHB at 100 MHz, APB1 at 50 MHz, APB2 at 100 MHz. APB1's prescaler is not 1,
   so its timers run at twice APB1. */
#define BOARD_SYSCLK_HZ 100000000u
#define BOARD_APB1_HZ 50000000u
#define BOARD_APB2_HZ 100000000u
#define BOARD_APB1_TIMER_HZ 100000000u

#define BOARD_LOOP_HZ 500u
#define BOARD_BAUD 921600u

/* PA6, the servo's pin (D12), held low as a GPIO. The first thing main does: the pin floats from reset
   until it is driven. */
void board_servo_pin_low(void);

void board_clock_init(void);

/* LD2 on PA5 and B1 on PC13. */
void board_gpio_init(void);
void board_led_set(bool on);
bool board_button_down(void);

/* TIM2 counting µs for frame timestamps, and the DWT cycle counter. */
void board_timers_init(void);
uint32_t board_time_us(void);
uint32_t board_cycles(void);

/* TIM5's update at BOARD_LOOP_HZ. */
void board_loop_start(void);
/* Sleeps until the loop's next tick and returns the ticks that came since the last call: 1 when the
   step before finished in time. */
uint32_t board_loop_wait(void);

/* USART2 to the ST-Link's virtual COM port at BOARD_BAUD, 8N1. */
void board_uart_init(void);
/* The bytes received since the last call, up to `capacity`. */
size_t board_uart_read(uint8_t *out, size_t capacity);
/* Queues the bytes whole for DMA, or drops them whole when they do not fit. */
bool board_uart_send(const uint8_t *bytes, size_t length);

typedef struct {
    uint32_t rx_overruns;
    /* Received while the receive ring was full. */
    uint32_t rx_dropped;
    uint32_t tx_dropped_frames;
} BoardUartCounters;

BoardUartCounters board_uart_counters(void);

typedef enum {
    BOARD_RESET_OTHER,
    BOARD_RESET_WATCHDOG,
    BOARD_RESET_SOFTWARE,
    /* RM0383, RCC_CSR: a power-on sets the power-on and brown-out flags together, so the two are one
       cause. */
    BOARD_RESET_POWER_ON_OR_BROWN_OUT,
    BOARD_RESET_PIN,
} BoardResetCause;

typedef struct {
    uint32_t unique_id[3];
    /* DBGMCU->IDCODE: 0x431 in its low 12 bits on an F411. */
    uint32_t id_code;
    uint32_t flash_kb;
    /* Up by one on each reset while the board stays powered. */
    uint32_t boot_count;
    BoardResetCause reset_cause;
    uint32_t session_id;
} BoardIdentity;

/* Once, at boot: reads and clears the reset cause, counts the boot and draws the session id. */
void board_identity_read(BoardIdentity *identity);

void board_watchdog_start(void);
void board_watchdog_feed(void);

#endif
