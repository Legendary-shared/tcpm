/**
  ******************************************************************************
  * @file    py32f003_it.c
  * @author  MCU Application Team
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) Puya Semiconductor Co.
  * All rights reserved.</center></h2>
  *
  * <h2><center>&copy; Copyright (c) 2016 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "py32f003_it.h"

#include "tcpm/tcpm.h"


/* Private includes ----------------------------------------------------------*/
/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private user code ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/

/******************************************************************************/
/*          Cortex-M0+ Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  while (1)
  {
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* SysTick 固定以 1 ms 周期进入：先推进 HAL 公共时基，保证 HAL 超时语义不变；随后仅递增
     TCPM 单调毫秒计数，使前台状态机的通用截止时间和 100 ms CC 确认去抖共享同一真实节拍。
     中断内不得执行 I2C、Alert 处理或状态转换，这些工作仍由 tcpm_poll() 在前台完成。 */
  HAL_IncTick();
  tcpm_time_tick_isr();
}

void EXTI2_3_IRQHandler(void)
{
  /* PB2 是低有效 TCPC Alert# 输入。HAL 仅清除此 GPIO 的 EXTI 挂起标志；它不会
     访问 I2C 或清除 TCPCI ALERT/Fault 寄存器。 */
  /* Alert# 已改为 TCPM 前台直接读取 PB2 低电平，不再使用 EXTI2_3 中断。 */
  /* HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_2); */
}

void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin)
{
  if (gpio_pin == GPIO_PIN_2) {
    /* 中断上下文不得执行 TCPCI I2C 访问、告警 W1C 或状态转换，只锁存 Alert#。
       前台状态机根据 alert_pending 读取寄存器并延续原汇编的事件处理顺序。 */
    /* 历史 PB2 下降沿通知路径：Alert# 当前由 tcpm_poll() 电平轮询处理。 */
    /* tcpm_alert_exti_isr(); */
  }
}

/******************************************************************************/
/* PY32F003 Peripheral Interrupt Handlers                                     */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file.                                          */
/******************************************************************************/




/************************ (C) COPYRIGHT Puya *****END OF FILE******************/
