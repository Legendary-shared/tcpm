/* 执行生产TIM14驱动；仅替换寄存器、NVIC、GPIO边界。 */
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#define __MAIN_H
typedef struct { uint32_t CR1, DIER, PSC, ARR, CNT, EGR, SR; } tim_t;
typedef struct { uint32_t CFGR; } rcc_t;
static tim_t timer;
static rcc_t clock_regs;
static unsigned mask, pin_level, clock_enable, irq_enable;
#define TIM14 (&timer)
#define RCC (&clock_regs)
#define RCC_CFGR_PPRE 0x700u
#define TIM_EGR_UG 1u
#define TIM_SR_UIF 1u
#define TIM_DIER_UIE 1u
#define TIM_CR1_CEN 1u
#define TIM_CR1_OPM 8u
#define TIM14_IRQn 19
#define GPIOA 1u
#define GPIO_PIN_6 0x40u
#define GPIO_PIN_SET 1u
#define GPIO_PIN_RESET 0u
#define __HAL_RCC_TIM14_CLK_ENABLE() (clock_enable = 1u)
static uint32_t __get_PRIMASK(void) { return mask; }
static void __disable_irq(void) { mask = 1u; }
static void __set_PRIMASK(uint32_t v) { mask = v; }
static uint32_t HAL_RCC_GetPCLK1Freq(void) { return RCC->CFGR ? 4000000u : 8000000u; }
static void NVIC_ClearPendingIRQ(int irq) { assert(irq == TIM14_IRQn); }
static void NVIC_SetPriority(int irq, unsigned p) { assert(irq == TIM14_IRQn && p == 0u); }
static void NVIC_EnableIRQ(int irq) { assert(irq == TIM14_IRQn); irq_enable = 1u; }
static void HAL_GPIO_WritePin(unsigned port, unsigned pin, unsigned high)
{ assert(port == GPIOA && pin == GPIO_PIN_6); pin_level = high; }
#include "../Src/tcpm_hpd.c"

static void expire(unsigned us)
{
    assert(clock_enable && irq_enable && TIM14->PSC == 7u && TIM14->ARR == us - 1u);
    TIM14->CR1 &= ~TIM_CR1_CEN; TIM14->SR = TIM_SR_UIF;
    TIM14_IRQHandler();
}
int main(void)
{
    unsigned div;
    for (div=0u; div<2u; ++div) {
        RCC->CFGR = div ? 0x400u : 0u;
        mask = 1u;
        tcpm_hpd_output(false, false);
        assert(mask == 1u && !pin_level && !TIM14->DIER);
        mask = 0u;
        tcpm_hpd_output(true, true);
        assert(mask == 0u && pin_level);
        expire(2000u); assert(!pin_level);
        /* 高状态重复通知不能截断低脉冲；两个IRQ分别排队，不能合并或延长
           当前低脉冲。 */
        tcpm_hpd_output(true, false); assert(!pin_level);
        tcpm_hpd_output(true, true); assert(!pin_level);
        tcpm_hpd_output(true, true); assert(!pin_level);
        expire(750u); assert(pin_level);
        expire(2000u); assert(!pin_level);
        expire(750u); assert(pin_level);
        expire(2000u); assert(!pin_level);
        expire(750u); assert(pin_level);
        expire(2000u); assert(pin_level && !TIM14->DIER);
        tcpm_hpd_output(true, true); assert(!pin_level);
        tcpm_hpd_output(false, false);
        assert(!pin_level && !TIM14->DIER);
        TIM14->SR = TIM_SR_UIF; TIM14_IRQHandler();
        assert(!pin_level); /* 旧挂起中断不许重新拉高HPD。 */
    }
    puts("TCPM HPD production timer test: PASS");
    return 0;
}
