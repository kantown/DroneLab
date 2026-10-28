#include "board.h"
#include "diag/safety.h"
#include "servo.h"
#include "stm32f4xx.h"

/* TIM3 at 1 MHz from its 100 MHz clock, so the compare value is the pulse in µs, over a 20 ms (50 Hz) period. */
#define SERVO_PRESCALER (BOARD_APB1_TIMER_HZ / 1000000u - 1u)
#define SERVO_PERIOD_US 20000u

/* Out of line, so the ELF check can see main's first act and every off go through this one call. Before the clock
   init TIM3 is still unclocked, and the write to its CCER does nothing. */
__attribute__((noinline)) void board_servo_off(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;
    /* Low in the output register first, so the pin never drives high on its way to an output. */
    GPIOA->BSRR = GPIO_BSRR_BR6;
    GPIOA->MODER = (GPIOA->MODER & ~GPIO_MODER_MODER6) | GPIO_MODER_MODER6_0;
    TIM3->CCER &= ~TIM_CCER_CC1E;
}

void board_servo_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;
    TIM3->PSC = SERVO_PRESCALER;
    TIM3->ARR = SERVO_PERIOD_US - 1u;
    /* PWM mode 1, high while the count is below CCR1, with CCR1 preloaded so a new pulse starts on a period. */
    TIM3->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    TIM3->CR1 = TIM_CR1_ARPE;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 |= TIM_CR1_CEN;
    /* TIM3_CH1 is AF2 on PA6 (STM32F411 datasheet, alternate function mapping), taken only while the pin is an
       alternate function. */
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~GPIO_AFRL_AFSEL6) | (2u << GPIO_AFRL_AFSEL6_Pos);
}

void board_servo_apply(uint32_t pulse_us) {
    if (pulse_us == 0u) {
        board_servo_off();
        return;
    }
    if (pulse_us < DIAG_SERVO_MIN_US) pulse_us = DIAG_SERVO_MIN_US;
    if (pulse_us > DIAG_SERVO_MAX_US) pulse_us = DIAG_SERVO_MAX_US;
    TIM3->CCR1 = pulse_us;
    if ((TIM3->CCER & TIM_CCER_CC1E) == 0u) {
        /* A new period from 0, so the first pulse is whole rather than cut short by a count already under way. */
        TIM3->EGR = TIM_EGR_UG;
        TIM3->CCER |= TIM_CCER_CC1E;
        GPIOA->MODER = (GPIOA->MODER & ~GPIO_MODER_MODER6) | GPIO_MODER_MODER6_1;
    }
}
