#include "board.h"
#include "stm32f4xx.h"

void board_servo_pin_low(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;
    /* Low in the output register first, so the pin never drives high on its way to an output. */
    GPIOA->BSRR = GPIO_BSRR_BR6;
    GPIOA->MODER = (GPIOA->MODER & ~GPIO_MODER_MODER6) | GPIO_MODER_MODER6_0;
}

void board_gpio_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;
    GPIOA->BSRR = GPIO_BSRR_BR5;
    GPIOA->MODER = (GPIOA->MODER & ~GPIO_MODER_MODER5) | GPIO_MODER_MODER5_0;
    /* PC13 stays an input: the Nucleo pulls B1 up, and a press pulls it low. */
    GPIOC->MODER &= ~GPIO_MODER_MODER13;
}

void board_led_set(bool on) {
    GPIOA->BSRR = on ? GPIO_BSRR_BS5 : GPIO_BSRR_BR5;
}

bool board_button_down(void) {
    return (GPIOC->IDR & GPIO_IDR_ID13) == 0u;
}
