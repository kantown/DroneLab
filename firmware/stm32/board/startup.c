#include <stdint.h>

#include "stm32f4xx.h"

/* From f411.ld. */
extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

int main(void);

void Reset_Handler(void);
void Default_Handler(void);
void TIM5_IRQHandler(void);
void USART2_IRQHandler(void);
void DMA1_Stream6_IRQHandler(void);

typedef union {
    void (*handler)(void);
    uint32_t *stack;
} Vector;

/* The F411's last interrupt is SPI5, 85 (RM0383, vector table). */
#define VECTOR_COUNT (16 + SPI5_IRQn + 1)
#define D {.handler = Default_Handler}
#define D10 D, D, D, D, D, D, D, D, D, D

/* Every vector defaults to Default_Handler, and the handlers in use are named over it by index. */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverride-init"
__attribute__((section(".isr_vector"), used)) const Vector vector_table[VECTOR_COUNT] = {
    {.stack = &_estack},
    {.handler = Reset_Handler},
    D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    D10, D10, D10, D10, D10, D10, D10, D10, D, D, D, D, D, D,
    [16 + TIM5_IRQn] = {.handler = TIM5_IRQHandler},
    [16 + USART2_IRQn] = {.handler = USART2_IRQHandler},
    [16 + DMA1_Stream6_IRQn] = {.handler = DMA1_Stream6_IRQHandler},
};
#pragma GCC diagnostic pop

void Reset_Handler(void) {
    /* CP10 and CP11, the FPU, fully on before any code touches a float register (PM0214, CPACR). */
    SCB->CPACR |= (3UL << 20) | (3UL << 22);
    __DSB();
    __ISB();

    for (uint32_t *from = &_sidata, *to = &_sdata; to < &_edata;) *to++ = *from++;
    for (uint32_t *to = &_sbss; to < &_ebss;) *to++ = 0u;

    main();
    for (;;) {
    }
}

/* A fault or a stray interrupt stops here, and the watchdog resets the board into its disarmed boot. */
void Default_Handler(void) {
    for (;;) {
    }
}
