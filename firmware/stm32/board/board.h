#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "diag/mpu6050.h"
#include "flight_core/contract.h"

/* The clock tree (RM0383, RCC): SYSCLK and AHB at 100 MHz, APB1 at 50 MHz, APB2 at 100 MHz. APB1's prescaler is not 1,
   so its timers run at twice APB1. */
#define BOARD_SYSCLK_HZ 100000000u
#define BOARD_APB1_HZ 50000000u
#define BOARD_APB2_HZ 100000000u
#define BOARD_APB1_TIMER_HZ 100000000u

#define BOARD_LOOP_HZ 500u
#define BOARD_BAUD 921600u

/* The servo's pulses stopped, TIM3's channel disabled, and PA6 (D12) held low as a GPIO, so the servo goes limp.
   The first thing main does, since the pin floats from reset until it is driven. */
void board_servo_off(void);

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
/* Free bytes in the send ring, which only grow until the next send. */
size_t board_uart_room(void);

typedef struct {
    uint32_t rx_overruns;
    /* Received while the receive ring was full. */
    uint32_t rx_dropped;
    uint32_t tx_dropped_frames;
} BoardUartCounters;

BoardUartCounters board_uart_counters(void);

typedef struct {
    uint32_t unique_id[3];
    /* DBGMCU->IDCODE: 0x431 in its low 12 bits on an F411. */
    uint32_t id_code;
    uint32_t flash_kb;
    /* Up by one on each reset while the board stays powered. */
    uint32_t boot_count;
    ResetCause reset_cause;
    uint32_t session_id;
} BoardIdentity;

/* Once, at boot: reads and clears the reset cause, counts the boot and draws the session id. */
void board_identity_read(BoardIdentity *identity);

/* TIM3 channel 1 on PA6 at 50 Hz, its channel left off. */
void board_servo_init(void);
/* The pulse for each period from now, clamped to the servo's range; 0 is board_servo_off. The one way the step
   drives the servo. */
void board_servo_apply(uint32_t pulse_us);

/* I2C1 on PB8 (SCL, D15) and PB9 (SDA, D14) at 400 kHz, master, polled. Each wait is bounded. A timeout, a bus
   error, or a NACK where an acknowledge was due counts an error and recovers the bus before returning false. */
void board_i2c_init(void);
/* The peripheral reset and the bus clocked free with nine pulses and a STOP. */
void board_i2c_recover(void);
bool board_i2c_write(uint8_t address, uint8_t reg, uint8_t value);
/* `length` is 1 or at least 3: RM0383 §18.3.3 ends a 2-byte read another way, which nothing here needs. */
bool board_i2c_read(uint8_t address, uint8_t reg, uint8_t *out, size_t length);
/* Whether a device acknowledges `address`; no answer is no error. */
bool board_i2c_probe(uint8_t address);
uint32_t board_i2c_errors(void);

/* The MPU6050's 14 bytes from ACCEL_XOUT_H. Sets the chip up first when it is not, and after a failure tries again a
   second later. */
bool board_imu_read(uint32_t now_us, uint8_t raw[DIAG_MPU6050_SAMPLE_BYTES]);
/* WHO_AM_I of the device at 0x68, 0xFFFFFFFF when it did not answer. */
uint32_t board_imu_who_am_i(void);

void board_watchdog_start(void);
void board_watchdog_feed(void);

#endif
