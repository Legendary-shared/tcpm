#include "main.h"
#include "tcpm_board_pins.h"
#include "tcpm_hpd.h"

/* TIM14专用于HPD：750us低脉冲，脉冲之间至少2ms高电平。
   不能用主循环延时产生IRQ：一次I2C超时可能阻塞25ms并被误识别为拔屏。
   中断只操作GPIO/定时器。Safe/断开先取消中断，禁止旧IRQ把HPD重新拉高。 */
static volatile bool hpd_high;
/* IRQ是脉冲事件，不能用单一bool合并；计数饱和可避免异常对端导致回绕。 */
static volatile uint8_t hpd_pending_count;
static volatile uint8_t hpd_phase; /* 0空闲，1低脉冲，2高电平间隔 */

static void hpd_timer_start(uint16_t us, uint8_t phase)
{
    uint32_t timer_hz = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE) != 0u) timer_hz *= 2u;
    TIM14->CR1 = 0u;
    TIM14->DIER = 0u;
    TIM14->PSC = timer_hz / 1000000u - 1u;
    TIM14->ARR = us - 1u;
    TIM14->CNT = 0u;
    TIM14->EGR = TIM_EGR_UG;
    TIM14->SR = 0u;
    NVIC_ClearPendingIRQ(TIM14_IRQn);
    hpd_phase = phase;
    TIM14->DIER = TIM_DIER_UIE;
    TIM14->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
}

void tcpm_hpd_output(bool high, bool irq)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    __HAL_RCC_TIM14_CLK_ENABLE();
    if (!high) {
        hpd_high = false;
        hpd_pending_count = 0u;
        hpd_phase = 0u;
        TIM14->DIER = 0u;
        TIM14->CR1 = 0u;
        TIM14->SR = 0u;
        NVIC_ClearPendingIRQ(TIM14_IRQn);
        HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_HPD_PIN, GPIO_PIN_RESET);
    } else {
        NVIC_SetPriority(TIM14_IRQn, 0u);
        NVIC_EnableIRQ(TIM14_IRQn);
        if (!hpd_high) {
            hpd_high = true;
            HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_HPD_PIN, GPIO_PIN_SET);
            /* 首次HPD高同时携带IRQ时，也先保证有效高电平间隔。 */
            hpd_timer_start(2000u, 2u);
        }
        if (irq && hpd_pending_count != 0xFFu) ++hpd_pending_count;
        if (hpd_pending_count != 0u && hpd_phase == 0u) {
            --hpd_pending_count;
            HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_HPD_PIN, GPIO_PIN_RESET);
            hpd_timer_start(750u, 1u);
        }
    }
    __set_PRIMASK(saved);
}

void TIM14_IRQHandler(void)
{
    if ((TIM14->SR & TIM_SR_UIF) == 0u || (TIM14->DIER & TIM_DIER_UIE) == 0u) return;
    TIM14->SR = 0u;
    TIM14->DIER = 0u;
    if (!hpd_high) { hpd_phase = 0u; return; }
    if (hpd_phase == 1u) {
        HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_HPD_PIN, GPIO_PIN_SET);
        hpd_timer_start(2000u, 2u);
    } else if (hpd_pending_count != 0u) {
        --hpd_pending_count;
        HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_HPD_PIN, GPIO_PIN_RESET);
        hpd_timer_start(750u, 1u);
    } else {
        hpd_phase = 0u;
    }
}
