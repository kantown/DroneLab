#ifndef STM32F4XX_H
#define STM32F4XX_H

#include <stdint.h>

/* The host's stand-in for the CMSIS device header: the registers servo.c touches, as plain memory a test reads
   back, with the CMSIS bit values. A write keeps its value, so BSRR holds the last bits set or reset. */

typedef struct {
    volatile uint32_t AHB1ENR;
    volatile uint32_t APB1ENR;
} RCC_TypeDef;

typedef struct {
    volatile uint32_t MODER;
    volatile uint32_t BSRR;
    volatile uint32_t AFR[2];
} GPIO_TypeDef;

typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CCMR1;
    volatile uint32_t CCER;
    volatile uint32_t EGR;
    volatile uint32_t PSC;
    volatile uint32_t ARR;
    volatile uint32_t CCR1;
} TIM_TypeDef;

extern RCC_TypeDef fake_rcc;
extern GPIO_TypeDef fake_gpioa;
extern TIM_TypeDef fake_tim3;

#define RCC (&fake_rcc)
#define GPIOA (&fake_gpioa)
#define TIM3 (&fake_tim3)

#define RCC_AHB1ENR_GPIOAEN (1u << 0)
#define RCC_APB1ENR_TIM3EN (1u << 1)

#define GPIO_MODER_MODER6 (3u << 12)
#define GPIO_MODER_MODER6_0 (1u << 12)
#define GPIO_MODER_MODER6_1 (2u << 12)
#define GPIO_BSRR_BR6 (1u << 22)
#define GPIO_AFRL_AFSEL6_Pos 24u
#define GPIO_AFRL_AFSEL6 (0xFu << GPIO_AFRL_AFSEL6_Pos)

#define TIM_CR1_CEN (1u << 0)
#define TIM_CR1_ARPE (1u << 7)
#define TIM_CCMR1_OC1PE (1u << 3)
#define TIM_CCMR1_OC1M_1 (2u << 4)
#define TIM_CCMR1_OC1M_2 (4u << 4)
#define TIM_CCER_CC1E (1u << 0)
#define TIM_EGR_UG (1u << 0)

#endif
