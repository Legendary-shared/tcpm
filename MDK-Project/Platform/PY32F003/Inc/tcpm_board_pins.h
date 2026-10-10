#ifndef TCPM_BOARD_PINS_H
#define TCPM_BOARD_PINS_H

/* 原理图20260909T1807：U3=PY32F003F18P6-E，TSSOP20。
   初始化和I2C总线恢复共用本表，避免正常通信与故障恢复操作不同引脚。 */
#define TCPM_I2C_GPIO           GPIOB
#define TCPM_I2C_SCL_PIN        GPIO_PIN_6 /* U3 pin13 -> SCL */
#define TCPM_I2C_SDA_PIN        GPIO_PIN_7 /* U3 pin14 -> SDA */
#define TCPM_I2C_PINS           (TCPM_I2C_SCL_PIN | TCPM_I2C_SDA_PIN)
#define TCPM_I2C_AF             GPIO_AF6_I2C
#define TCPM_I2C_CLOCK_ENABLE() __HAL_RCC_GPIOB_CLK_ENABLE()
#define TCPM_ALERT_GPIO         GPIOB
#define TCPM_ALERT_PIN          GPIO_PIN_5 /* U3 pin12 -> INT，低有效输入 */
#define TCPM_PS8802_GPIO        GPIOA
#define TCPM_PS8802_USB_PIN     GPIO_PIN_3 /* U3 pin2 -> CE_USB */
#define TCPM_PS8802_DP_PIN      GPIO_PIN_4 /* U3 pin3 -> CE_DP */
#define TCPM_PS8802_FLIP_PIN    GPIO_PIN_5 /* U3 pin4 -> FLIP */
#define TCPM_PS8802_HPD_PIN     GPIO_PIN_6 /* U3 pin5 -> HPD */
#define TCPM_PS8802_CE_PINS     (TCPM_PS8802_USB_PIN | TCPM_PS8802_DP_PIN)
#define TCPM_PS8802_OUTPUT_PINS (TCPM_PS8802_CE_PINS | TCPM_PS8802_FLIP_PIN | TCPM_PS8802_HPD_PIN)
/* PA13/PA14保留SWD；PF0接VBUS分压，不得当输出。
   PA0(M_SDA)/PF2(M_SCL)/PA1(IRQ)为外部CPU接口，本轮不启用也不修改复位选项。 */
#endif
