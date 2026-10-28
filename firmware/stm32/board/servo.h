#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

/* Apart from board.h, so an image that must never drive PWM (MUST 8) compiles nothing that names the servo: the HIL
   image's source check refuses any file that includes this. */

/* The servo's pulses stopped, TIM3's channel disabled, and PA6 (D12) held low as a GPIO, so the servo goes limp.
   The first thing main does, since the pin floats from reset until it is driven. */
void board_servo_off(void);

/* TIM3 channel 1 on PA6 at 50 Hz, its channel left off. */
void board_servo_init(void);
/* The pulse for each period from now, clamped to the servo's range; 0 is board_servo_off. The one way the step
   drives the servo. */
void board_servo_apply(uint32_t pulse_us);

#endif
