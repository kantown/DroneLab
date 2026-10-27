#include "board.h"
#include "stm32f4xx.h"

/* HSI 16 MHz / M 8 = 2 MHz into the VCO, the input RM0383 recommends against jitter (RCC_PLLCFGR); × N 100
   = 200 MHz; / P 2 = 100 MHz. Q only feeds USB, which is off, and must stay in 2..15. */
#define PLL_M 8u
#define PLL_N 100u
#define PLL_Q 4u

void board_clock_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    /* Scale 1, which 100 MHz needs; it takes effect once the PLL runs (RM0383, PWR_CR). */
    PWR->CR |= PWR_CR_VOS;

    /* RM0383's wait-state table: 3 wait states from 90 to 100 MHz at 2.7 to 3.6 V. Raised before the clock is. */
    FLASH->ACR = FLASH_ACR_LATENCY_3WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_3WS) {
    }

    /* PLLP 0 divides by 2. The register's reserved bits keep their reset values. */
    uint32_t pll = RCC->PLLCFGR;
    pll &= ~(RCC_PLLCFGR_PLLM | RCC_PLLCFGR_PLLN | RCC_PLLCFGR_PLLP | RCC_PLLCFGR_PLLSRC | RCC_PLLCFGR_PLLQ);
    pll |= (PLL_M << RCC_PLLCFGR_PLLM_Pos) | (PLL_N << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLSRC_HSI |
           (PLL_Q << RCC_PLLCFGR_PLLQ_Pos);
    RCC->PLLCFGR = pll;
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0u) {
    }
    while ((PWR->CSR & PWR_CSR_VOSRDY) == 0u) {
    }

    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2 | RCC_CFGR_SW)) | RCC_CFGR_HPRE_DIV1 |
                RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1 | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
}
