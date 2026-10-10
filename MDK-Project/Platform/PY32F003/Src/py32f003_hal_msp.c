#include "main.h"
#include "tcpm_board_pins.h"

/* 20260909新板：PB6/PB7经电平转换连接LDR6021，外部已有上拉。 */
void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
}

void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef gpio = {0};
    if (hi2c->Instance != I2C) return;
    __HAL_RCC_I2C_CLK_ENABLE();
    TCPM_I2C_CLOCK_ENABLE();
    gpio.Pin = TCPM_I2C_PINS;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = TCPM_I2C_AF;
    HAL_GPIO_Init(TCPM_I2C_GPIO, &gpio);
    __HAL_RCC_I2C_FORCE_RESET();
    __HAL_RCC_I2C_RELEASE_RESET();
}
