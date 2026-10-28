#include "board.h"
#include "stm32f4xx.h"

#define MICROSECOND_PRESCALER (BOARD_APB1_TIMER_HZ / 1000000u - 1u)
#define LOOP_PERIOD_US (1000000u / BOARD_LOOP_HZ)

#define TIM5_PRIORITY 2u

/* Written by TIM5's interrupt; the loop reads how far it got. */
static volatile uint32_t loop_ticks;
static uint32_t loop_seen;

void board_timers_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    TIM2->PSC = MICROSECOND_PRESCALER;
    TIM2->ARR = 0xFFFFFFFFu;
    /* The prescaler loads on the next update; this is it. */
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t board_time_us(void) {
    return TIM2->CNT;
}

uint32_t board_cycles(void) {
    return DWT->CYCCNT;
}

void board_loop_start(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
    (void)RCC->APB1ENR;
    TIM5->PSC = MICROSECOND_PRESCALER;
    TIM5->ARR = LOOP_PERIOD_US - 1u;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->SR = 0u;
    TIM5->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM5_IRQn, TIM5_PRIORITY);
    NVIC_EnableIRQ(TIM5_IRQn);
    TIM5->CR1 = TIM_CR1_CEN;
}

static uint32_t wait(bool bytes_wake) {
    /* Masked, an interrupt between the check and the WFI still wakes it, as pending, rather than being slept
       through. */
    for (;;) {
        __disable_irq();
        if (loop_ticks != loop_seen || (bytes_wake && board_uart_received())) break;
        __WFI();
        __enable_irq();
    }
    __enable_irq();
    uint32_t now = loop_ticks;
    uint32_t came = now - loop_seen;
    loop_seen = now;
    return came;
}

uint32_t board_loop_wait(void) {
    return wait(false);
}

uint32_t board_loop_wait_or_receive(void) {
    return wait(true);
}

void TIM5_IRQHandler(void) {
    TIM5->SR = ~TIM_SR_UIF;
    /* The clear is a posted write across the APB1 bridge: returning before it lands leaves the
       interrupt asserted, and the handler would run again and count one tick twice. */
    __DSB();
    loop_ticks = loop_ticks + 1u;
}
