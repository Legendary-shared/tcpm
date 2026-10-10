#ifndef TCPM_PY32F003_HAL_CONF_H
#define TCPM_PY32F003_HAL_CONF_H

/* PY32F003编译配置：配合官方SystemInit的8MHz HSI，不能沿用002B的24MHz值。
   仅启用当前TCPM使用的模块；ADC测量来自TCPC，不使用MCU自身ADC。 */
#define HAL_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_I2C_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED /* 官方I2C驱动的链接依赖；本项目不启动DMA传输。 */
#define HAL_CORTEX_MODULE_ENABLED
#define HSI_VALUE 8000000U
#define HSE_VALUE 24000000U
#define HSE_STARTUP_TIMEOUT 200U
#define LSI_VALUE 32768U
#define LSE_VALUE 32768U
#define LSE_STARTUP_TIMEOUT 5000U
#define VDD_VALUE 3300U
#define TICK_INT_PRIORITY 3U
#define USE_RTOS 0U
#define PREFETCH_ENABLE 0U

#include "py32f0xx_hal_rcc.h"
#include "py32f0xx_hal_flash.h"
#include "py32f0xx_hal_gpio.h"
/* 官方I2C句柄包含DMA类型；当前仍是轮询I2C，不启动DMA。 */
#include "py32f0xx_hal_dma.h"
#include "py32f0xx_hal_i2c.h"
#include "py32f0xx_hal_cortex.h"
#define assert_param(expr) ((void)0U)
#endif
