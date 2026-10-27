#include "board.h"
#include "stm32f4xx.h"

#define I2C_APB1_MHZ (BOARD_APB1_HZ / 1000000u)
/* Fast mode, duty 2:1 (RM0383 §18.6.8): SCL's period is 3 × CCR APB1 cycles, so 397 kHz. */
#define I2C_CCR_400KHZ 42u
/* Fast mode's 300 ns rise time in APB1 cycles, plus one (RM0383 §18.6.9). */
#define I2C_TRISE (I2C_APB1_MHZ * 300u / 1000u + 1u)
/* A byte takes 22.5 µs at 400 kHz, and the MPU6050 does not stretch the clock. */
#define I2C_TIMEOUT_US 500u
/* Half a period of the recovery clock, about 100 kHz. */
#define RECOVERY_HALF_US 5u

typedef enum { WAIT_OK, WAIT_NACK, WAIT_FAILED } Wait;

static uint32_t errors;

static void hold_us(uint32_t us) {
    uint32_t start = board_time_us();
    while (board_time_us() - start < us) {
    }
}

static bool wait_clear(volatile uint32_t *reg, uint32_t mask) {
    uint32_t start = board_time_us();
    while ((*reg & mask) != 0u) {
        if (board_time_us() - start > I2C_TIMEOUT_US) return false;
    }
    return true;
}

static Wait wait_sr1(uint32_t flags) {
    uint32_t start = board_time_us();
    for (;;) {
        uint32_t sr1 = I2C1->SR1;
        if ((sr1 & flags) != 0u) return WAIT_OK;
        if ((sr1 & I2C_SR1_AF) != 0u) return WAIT_NACK;
        if ((sr1 & (I2C_SR1_BERR | I2C_SR1_ARLO)) != 0u) return WAIT_FAILED;
        if (board_time_us() - start > I2C_TIMEOUT_US) return WAIT_FAILED;
    }
}

static Wait start(uint8_t address_byte) {
    I2C1->CR1 |= I2C_CR1_START;
    Wait wait = wait_sr1(I2C_SR1_SB);
    if (wait != WAIT_OK) return wait;
    I2C1->DR = address_byte;
    return wait_sr1(I2C_SR1_ADDR);
}

/* Reading SR1, then SR2, clears ADDR (RM0383 §18.6.6). */
static void clear_addr(void) {
    (void)I2C1->SR1;
    (void)I2C1->SR2;
}

static bool fail(void) {
    errors++;
    board_i2c_recover();
    return false;
}

void board_i2c_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;
    GPIOB->OTYPER |= GPIO_OTYPER_OT8 | GPIO_OTYPER_OT9;
    /* The GY-521 has its own pull-ups; these only keep the lines up with no module wired. */
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(GPIO_PUPDR_PUPD8 | GPIO_PUPDR_PUPD9)) | GPIO_PUPDR_PUPD8_0 | GPIO_PUPDR_PUPD9_0;
    /* I2C1 is AF4 on PB8 and PB9 (STM32F411 datasheet, alternate function mapping). */
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(GPIO_AFRH_AFSEL8 | GPIO_AFRH_AFSEL9)) | (4u << GPIO_AFRH_AFSEL8_Pos) |
                    (4u << GPIO_AFRH_AFSEL9_Pos);
    /* A reset in the middle of a read leaves the MPU6050 holding SDA low until it is clocked out. */
    board_i2c_recover();
}

void board_i2c_recover(void) {
    I2C1->CR1 = 0u;
    GPIOB->BSRR = GPIO_BSRR_BS8 | GPIO_BSRR_BS9;
    GPIOB->MODER = (GPIOB->MODER & ~(GPIO_MODER_MODER8 | GPIO_MODER_MODER9)) | GPIO_MODER_MODER8_0 | GPIO_MODER_MODER9_0;
    /* Nine clocks let a device caught in a byte finish it and its acknowledge, and let SDA go (UM10204 §3.1.16). */
    for (uint32_t i = 0; i < 9u; i++) {
        GPIOB->BSRR = GPIO_BSRR_BR8;
        hold_us(RECOVERY_HALF_US);
        GPIOB->BSRR = GPIO_BSRR_BS8;
        hold_us(RECOVERY_HALF_US);
    }
    /* Then a STOP, SDA rising while SCL is high. */
    GPIOB->BSRR = GPIO_BSRR_BR8;
    hold_us(RECOVERY_HALF_US);
    GPIOB->BSRR = GPIO_BSRR_BR9;
    hold_us(RECOVERY_HALF_US);
    GPIOB->BSRR = GPIO_BSRR_BS8;
    hold_us(RECOVERY_HALF_US);
    GPIOB->BSRR = GPIO_BSRR_BS9;
    hold_us(RECOVERY_HALF_US);
    GPIOB->MODER = (GPIOB->MODER & ~(GPIO_MODER_MODER8 | GPIO_MODER_MODER9)) | GPIO_MODER_MODER8_1 | GPIO_MODER_MODER9_1;
    /* The reset after the pins are back clears a BUSY the analog filter latched while they were toggled (ES0287,
       I2C analog filter may provide wrong value, locking BUSY). */
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0u;
    I2C1->CR2 = I2C_APB1_MHZ;
    I2C1->CCR = I2C_CCR_FS | I2C_CCR_400KHZ;
    I2C1->TRISE = I2C_TRISE;
    I2C1->CR1 = I2C_CR1_PE;
}

bool board_i2c_write(uint8_t address, uint8_t reg, uint8_t value) {
    if (!wait_clear(&I2C1->SR2, I2C_SR2_BUSY)) return fail();
    if (start((uint8_t)(address << 1)) != WAIT_OK) return fail();
    clear_addr();
    I2C1->DR = reg;
    if (wait_sr1(I2C_SR1_TXE) != WAIT_OK) return fail();
    I2C1->DR = value;
    if (wait_sr1(I2C_SR1_BTF) != WAIT_OK) return fail();
    I2C1->CR1 |= I2C_CR1_STOP;
    return wait_clear(&I2C1->CR1, I2C_CR1_STOP) || fail();
}

bool board_i2c_read(uint8_t address, uint8_t reg, uint8_t *out, size_t length) {
    if (!wait_clear(&I2C1->SR2, I2C_SR2_BUSY)) return fail();
    if (start((uint8_t)(address << 1)) != WAIT_OK) return fail();
    clear_addr();
    I2C1->DR = reg;
    if (wait_sr1(I2C_SR1_BTF) != WAIT_OK) return fail();
    I2C1->CR1 |= I2C_CR1_ACK;
    if (start((uint8_t)(address << 1 | 1u)) != WAIT_OK) return fail();
    /* RM0383 §18.3.3, master receiver. */
    if (length == 1u) {
        I2C1->CR1 &= ~I2C_CR1_ACK;
        /* The STOP must be set before the byte ends, so nothing may come between it and clearing ADDR. */
        __disable_irq();
        clear_addr();
        I2C1->CR1 |= I2C_CR1_STOP;
        __enable_irq();
        if (wait_sr1(I2C_SR1_RXNE) != WAIT_OK) return fail();
        out[0] = (uint8_t)I2C1->DR;
    } else {
        clear_addr();
        size_t i = 0;
        for (; i < length - 3u; i++) {
            if (wait_sr1(I2C_SR1_RXNE) != WAIT_OK) return fail();
            out[i] = (uint8_t)I2C1->DR;
        }
        /* Three left. BTF holds SCL low with one byte in DR and the next in the shift register, so the NACK and the
           STOP cannot come late. */
        if (wait_sr1(I2C_SR1_BTF) != WAIT_OK) return fail();
        I2C1->CR1 &= ~I2C_CR1_ACK;
        out[i++] = (uint8_t)I2C1->DR;
        if (wait_sr1(I2C_SR1_BTF) != WAIT_OK) return fail();
        I2C1->CR1 |= I2C_CR1_STOP;
        out[i++] = (uint8_t)I2C1->DR;
        if (wait_sr1(I2C_SR1_RXNE) != WAIT_OK) return fail();
        out[i] = (uint8_t)I2C1->DR;
    }
    return wait_clear(&I2C1->CR1, I2C_CR1_STOP) || fail();
}

bool board_i2c_probe(uint8_t address) {
    if (!wait_clear(&I2C1->SR2, I2C_SR2_BUSY)) return fail();
    Wait wait = start((uint8_t)(address << 1));
    if (wait == WAIT_FAILED) return fail();
    if (wait == WAIT_OK) {
        clear_addr();
    } else {
        /* SR1's flags clear on a 0 written, and its other bits ignore a 1. */
        I2C1->SR1 = (uint32_t)~I2C_SR1_AF;
    }
    I2C1->CR1 |= I2C_CR1_STOP;
    if (!wait_clear(&I2C1->CR1, I2C_CR1_STOP)) return fail();
    return wait == WAIT_OK;
}

uint32_t board_i2c_errors(void) {
    return errors;
}
