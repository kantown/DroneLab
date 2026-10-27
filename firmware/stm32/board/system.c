#include "board.h"
#include "stm32f4xx.h"

/* The LSI's nominal 32 kHz / 4 = 8 kHz, so 800 counts are 100 ms; 68 to 188 ms over the LSI's 17 to
   47 kHz (DS10314). */
#define WATCHDOG_RELOAD 799u

/* ADC1's internal channels on the F411: Vrefint 17, the temperature sensor 18 (RM0383, ADC). */
#define ADC_CHANNEL_VREFINT 17u
#define ADC_CHANNEL_TEMPERATURE 18u
#define NOISE_READINGS 16u
/* The temperature sensor's start-up and the ADC's stabilisation, at most 10 µs and 3 µs (DS10314). */
#define ADC_SETTLE_CYCLES (20u * (BOARD_SYSCLK_HZ / 1000000u))
/* A bound on waits for a peripheral, far past a conversion's 20 µs (480 + 12 ADC clocks at 25 MHz). */
#define TIMEOUT_CYCLES (5000u * (BOARD_SYSCLK_HZ / 1000000u))

#define FNV_OFFSET 2166136261u
#define FNV_PRIME 16777619u

static uint32_t fnv1a(uint32_t hash, uint32_t word) {
    for (uint32_t i = 0; i < 4u; i++) {
        hash ^= (word >> (8u * i)) & 0xFFu;
        hash *= FNV_PRIME;
    }
    return hash;
}

/* The flags overlap: a power-on also sets the brown-out flag, and the pin flag comes with every reset,
   so the first that applies in this order names the cause. */
static BoardResetCause reset_cause(uint32_t flags) {
    if ((flags & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) != 0u) return BOARD_RESET_WATCHDOG;
    if ((flags & RCC_CSR_SFTRSTF) != 0u) return BOARD_RESET_SOFTWARE;
    if ((flags & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) != 0u) return BOARD_RESET_POWER_ON_OR_BROWN_OUT;
    if ((flags & RCC_CSR_PINRSTF) != 0u) return BOARD_RESET_PIN;
    return BOARD_RESET_OTHER;
}

/* RTC backup register 0 survives every reset but a power cut: the backup domain runs from VDD on the
   Nucleo. */
static uint32_t count_boot(void) {
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_DBP;
    uint32_t count = RTC->BKP0R + 1u;
    RTC->BKP0R = count;
    return count;
}

static void wait_cycles(uint32_t cycles) {
    uint32_t start = board_cycles();
    while (board_cycles() - start < cycles) {
    }
}

/* The low two bits of 16 readings of the temperature sensor and Vrefint: the F411 has no random number
   generator, and these bits are noise. */
static uint32_t adc_noise(void) {
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;
    /* APB2 100 MHz / 4 = 25 MHz, within the ADC's 36 MHz. */
    ADC->CCR = (ADC->CCR & ~(ADC_CCR_ADCPRE | ADC_CCR_VBATE)) | ADC_CCR_ADCPRE_0 | ADC_CCR_TSVREFE;
    /* 480 cycles, above the temperature sensor's 10 µs least sampling time. */
    ADC1->SMPR1 |= ADC_SMPR1_SMP17 | ADC_SMPR1_SMP18;
    ADC1->CR2 = ADC_CR2_ADON;
    wait_cycles(ADC_SETTLE_CYCLES);

    uint32_t noise = 0u;
    for (uint32_t i = 0; i < NOISE_READINGS; i++) {
        ADC1->SQR3 = (i % 2u) == 0u ? ADC_CHANNEL_TEMPERATURE : ADC_CHANNEL_VREFINT;
        ADC1->CR2 |= ADC_CR2_SWSTART;
        uint32_t start = board_cycles();
        while ((ADC1->SR & ADC_SR_EOC) == 0u && board_cycles() - start < TIMEOUT_CYCLES) {
        }
        noise = (noise << 2) | (ADC1->DR & 3u);
    }

    ADC1->CR2 = 0u;
    ADC->CCR &= ~ADC_CCR_TSVREFE;
    RCC->APB2ENR &= ~RCC_APB2ENR_ADC1EN;
    return noise;
}

void board_identity_read(BoardIdentity *identity) {
    const volatile uint32_t *unique_id = (const volatile uint32_t *)UID_BASE;
    for (uint32_t i = 0; i < 3u; i++) identity->unique_id[i] = unique_id[i];
    identity->id_code = DBGMCU->IDCODE;
    identity->flash_kb = *(const volatile uint16_t *)FLASHSIZE_BASE;

    identity->reset_cause = reset_cause(RCC->CSR);
    RCC->CSR |= RCC_CSR_RMVF;
    identity->boot_count = count_boot();

    uint32_t hash = FNV_OFFSET;
    for (uint32_t i = 0; i < 3u; i++) hash = fnv1a(hash, identity->unique_id[i]);
    hash = fnv1a(hash, identity->boot_count);
    identity->session_id = fnv1a(hash, adc_noise());
}

void board_watchdog_start(void) {
    /* Stopped while a debugger halts the core. */
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 0u;
    IWDG->RLR = WATCHDOG_RELOAD;
    /* The new values cross into the LSI's clock domain; bounded, as the LSI may not yet run. */
    uint32_t start = board_cycles();
    while (IWDG->SR != 0u && board_cycles() - start < TIMEOUT_CYCLES) {
    }
    IWDG->KR = 0xAAAAu;
}

void board_watchdog_feed(void) {
    IWDG->KR = 0xAAAAu;
}
