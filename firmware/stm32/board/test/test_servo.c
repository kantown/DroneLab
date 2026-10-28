#include <string.h>

#include "board.h"
#include "servo.h"
#include "stm32f4xx.h"
#include "unity.h"

RCC_TypeDef fake_rcc;
GPIO_TypeDef fake_gpioa;
TIM_TypeDef fake_tim3;

#define PA6_OUTPUT GPIO_MODER_MODER6_0
#define PA6_ALTERNATE GPIO_MODER_MODER6_1

void setUp(void) {
    memset(&fake_rcc, 0, sizeof fake_rcc);
    memset(&fake_gpioa, 0, sizeof fake_gpioa);
    memset(&fake_tim3, 0, sizeof fake_tim3);
    board_servo_off();
    board_servo_init();
}

void tearDown(void) {}

static void test_a_pulse_enables_the_channel_on_pa6_from_a_new_period(void) {
    fake_tim3.EGR = 0u;
    board_servo_apply(1500u);
    TEST_ASSERT_EQUAL_UINT32(1500u, fake_tim3.CCR1);
    TEST_ASSERT_EQUAL_UINT32(TIM_CCER_CC1E, fake_tim3.CCER & TIM_CCER_CC1E);
    TEST_ASSERT_EQUAL_UINT32(TIM_EGR_UG, fake_tim3.EGR);
    TEST_ASSERT_EQUAL_UINT32(PA6_ALTERNATE, fake_gpioa.MODER & GPIO_MODER_MODER6);
}

static void test_pulse_0_disables_the_channel_and_drives_pa6_low(void) {
    board_servo_apply(1500u);
    fake_gpioa.BSRR = 0u;
    board_servo_apply(0u);
    TEST_ASSERT_EQUAL_UINT32(0u, fake_tim3.CCER & TIM_CCER_CC1E);
    TEST_ASSERT_EQUAL_UINT32(PA6_OUTPUT, fake_gpioa.MODER & GPIO_MODER_MODER6);
    TEST_ASSERT_EQUAL_UINT32(GPIO_BSRR_BR6, fake_gpioa.BSRR);
    TEST_ASSERT_EQUAL_UINT32(1500u, fake_tim3.CCR1);
}

static void test_the_compare_is_clamped_to_the_servo_range(void) {
    board_servo_apply(2500u);
    TEST_ASSERT_EQUAL_UINT32(2000u, fake_tim3.CCR1);
    board_servo_apply(1u);
    TEST_ASSERT_EQUAL_UINT32(1000u, fake_tim3.CCR1);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_a_pulse_enables_the_channel_on_pa6_from_a_new_period);
    RUN_TEST(test_pulse_0_disables_the_channel_and_drives_pa6_low);
    RUN_TEST(test_the_compare_is_clamped_to_the_servo_range);
    return UNITY_END();
}
