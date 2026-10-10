/* 直接编译tcpm_app.c的MCU分支，只替换最底层HAL GPIO。
 * 捕捉错误引脚、先输出后预装低电平、切换方向前未关闭CE等硬件时序错误。
 * 与逻辑测试中的板级接口桩不同，本测试实际执行生产板级函数。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../User/tcpm/tcpm.h"

#define __MAIN_H
typedef struct { unsigned odr, outputs, clock; } GPIO_TypeDef;
typedef struct { unsigned Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
static GPIO_TypeDef ports[2];
#define GPIOA (&ports[0])
#define GPIOB (&ports[1])
#define GPIO_PIN_2 0x0004u
#define GPIO_PIN_3 0x0008u
#define GPIO_PIN_4 0x0010u
#define GPIO_PIN_5 0x0020u
#define GPIO_PIN_6 0x0040u
#define GPIO_PIN_7 0x0080u
#define GPIO_MODE_INPUT 0u
#define GPIO_MODE_OUTPUT_PP 1u
#define GPIO_NOPULL 0u
#define GPIO_SPEED_FREQ_LOW 0u
#define __HAL_RCC_GPIOA_CLK_ENABLE() (GPIOA->clock = 1u)
#define __HAL_RCC_GPIOB_CLK_ENABLE() (GPIOB->clock = 1u)
#define __HAL_RCC_SYSCFG_CLK_ENABLE() ((void)0)
#define __HAL_RCC_PWR_CLK_ENABLE() ((void)0)
#define __HAL_RCC_I2C_CLK_ENABLE() ((void)0)
#define __HAL_RCC_I2C_FORCE_RESET() ((void)0)
#define __HAL_RCC_I2C_RELEASE_RESET() ((void)0)
#define GPIO_MODE_AF_OD 2u
#define GPIO_AF6_I2C 6u
#define GPIO_SPEED_FREQ_VERY_HIGH 3u
static int i2c_instance;
#define I2C (&i2c_instance)
typedef struct { int *Instance; } I2C_HandleTypeDef;

typedef struct { GPIO_TypeDef *port; unsigned pins; GPIO_PinState value; } write_t;
static write_t writes[32];
static unsigned write_count, state_calls;

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState value)
{
    assert(port->clock);
    assert(GPIOA->clock && GPIOB->clock);
    assert(write_count < 32u);
    writes[write_count++] = (write_t){port, pins, value};
    if (value == GPIO_PIN_SET) { port->odr |= pins; }
    else { port->odr &= ~pins; }
}

static void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init)
{
    assert(port->clock);
    assert(init->Pull == GPIO_NOPULL);
    if (init->Mode == GPIO_MODE_OUTPUT_PP) {
        /* 首次切换任何一根输出前，四根控制线都应预装完毕。 */
        assert(port == GPIOA && init->Pin == 0x0078u);
        assert((GPIOA->odr & 0x0078u) == 0u);
        /* 每根输出在切换MODER前必须已预装低电平；不得触碰PF0分压、SWD及外部CPU接口。 */
        assert((port->odr & init->Pin) == 0u);
        assert(init->Speed == GPIO_SPEED_FREQ_LOW);
        port->outputs |= init->Pin;
    } else if (init->Mode == GPIO_MODE_AF_OD) {
        assert(port == GPIOB && init->Pin == 0x00C0u);
        assert(init->Alternate == 6u && init->Speed == GPIO_SPEED_FREQ_VERY_HIGH);
    } else {
        assert(port == GPIOB && init->Pin == 0x0020u);
    }
}

static GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pins)
{
    return (port->odr & pins) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

tcpm_status_t tcpc_read16(uint8_t reg, uint16_t *value)
{
    (void)reg; (void)value;
    assert(!"GPIO control must not read TCPC registers");
    return TCPM_ERR_BUS;
}

void tcpm_state_step(tcpm_context_t *ctx)
{
    (void)ctx;
    ++state_calls;
    /* 在首次TCPC/I2C初始化前就必须处于Safe。 */
    assert(GPIOA->outputs == 0x0078u);
    assert(GPIOB->outputs == 0u);
    assert((GPIOA->odr & 0x0018u) == 0u);
    assert((GPIOA->odr & 0x0060u) == 0u);
}

void tcpm_hpd_output(bool high, bool irq)
{
    (void)irq;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
#include "../../User/tcpm/tcpm_app.c"
#include "../../MDK-Project/Platform/PY32F003/Src/py32f003_hal_msp.c"

static void expect_write(unsigned n, GPIO_TypeDef *port, unsigned pins,
                         GPIO_PinState value)
{
    assert(n < write_count);
    assert(writes[n].port == port && writes[n].pins == pins && writes[n].value == value);
}

int main(void)
{
    unsigned orientation;
    memset(ports, 0, sizeof(ports));
    /* 模拟旧输出锁存值为高，不能依赖复位值碰巧为低。 */
    GPIOA->odr = GPIOB->odr = 0xFFFFu;
    tcpm_init();
    assert(state_calls == 1u);
    assert((GPIOA->odr & ~0x0078u) == (0xFFFFu & ~0x0078u));
    assert(GPIOB->odr == 0xFFFFu);
    { I2C_HandleTypeDef h = {I2C}; HAL_MspInit(); HAL_I2C_MspInit(&h); }
    GPIOB->odr &= ~GPIO_PIN_5;
    assert(tcpm_alert_line_is_asserted());
    GPIOB->odr |= GPIO_PIN_5;
    assert(!tcpm_alert_line_is_asserted());

    for (orientation = 0u; orientation < 2u; ++orientation) {
        write_count = 0u;
        assert(tcpm_board_enable_usb_host_path(orientation != 0u));
        /* 先HPD低，再同一笔关闭两个CE，之后才允许变更FLIP和开启USB。 */
        assert(write_count == 4u);
        expect_write(0u, GPIOA, 0x0040u, GPIO_PIN_RESET);
        expect_write(1u, GPIOA, 0x0018u, GPIO_PIN_RESET);
        expect_write(2u, GPIOA, 0x0020u, orientation ? GPIO_PIN_SET : GPIO_PIN_RESET);
        expect_write(3u, GPIOA, 0x0008u, GPIO_PIN_SET);
        assert((GPIOA->odr & 0x0018u) == 0x0008u);
        assert((GPIOA->odr & 0x0040u) == 0u);
    }
    write_count = 0u;
    tcpm_board_disable_usb_data_path();
    assert(write_count == 2u);
    expect_write(0u, GPIOA, 0x0040u, GPIO_PIN_RESET);
    expect_write(1u, GPIOA, 0x0018u, GPIO_PIN_RESET);
    assert((GPIOA->odr & 0x0018u) == 0u);
    assert((GPIOA->odr & 0x0020u) != 0u); /* Safe不必改变既有方向。 */
    for (orientation = 0u; orientation < 2u; ++orientation) {
        static const uint8_t pins[] = {TCPM_DP_PIN_C, TCPM_DP_PIN_D, TCPM_DP_PIN_E};
        unsigned i;
        for (i=0u; i<3u; ++i) {
            write_count = 0u;
            assert(tcpm_board_enable_dp_path(orientation != 0u, pins[i]));
            assert(write_count == 4u);
            expect_write(0u, GPIOA, 0x0040u, GPIO_PIN_RESET);
            expect_write(1u, GPIOA, 0x0018u, GPIO_PIN_RESET);
            expect_write(2u, GPIOA, 0x0020u, orientation ? GPIO_PIN_SET : GPIO_PIN_RESET);
            expect_write(3u, GPIOA, pins[i] == TCPM_DP_PIN_D ? 0x0018u : 0x0010u, GPIO_PIN_SET);
            assert((GPIOA->odr & 0x0018u) == (pins[i] == TCPM_DP_PIN_D ? 0x0018u : 0x0010u));
            assert((GPIOA->odr & 0x0040u) == 0u);
        }
    }
    assert(!tcpm_board_enable_dp_path(false, 0x0Cu)); /* 不接受多个pin同时置位。 */
    puts("TCPM PS8802 production GPIO test: PASS");
    return 0;
}
