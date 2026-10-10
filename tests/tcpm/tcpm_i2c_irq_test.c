/* 直接执行生产tcpm_i2c.c，不用协议测试中的I2C成功桩替代接收函数。
 * 只模拟寄存器标志、HAL和中断时基：从机在最后两个字节之间停顿时，
 * 必须仍允许SysTick推进并返回超时；不能因为全局关中断而无限等待。
 * 本测试不模拟真实移位寄存器，ACK/NACK的电气时序仍需上板抓波形。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../User/tcpm/tcpm.h"

/* 屏蔽main.h的MCU头文件，只替换本文件实际使用的硬件边界。 */
#define __MAIN_H
typedef enum { RESET = 0, SET = 1 } FlagStatus;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { uint32_t CR1, DR; } I2C_TypeDef;
typedef struct {
    unsigned ClockSpeed, DutyCycle, OwnAddress1, GeneralCallMode, NoStretchMode;
} I2C_InitTypeDef;
typedef struct {
    I2C_TypeDef *Instance;
    I2C_InitTypeDef Init;
    unsigned State, Mode, ErrorCode, Lock;
} I2C_HandleTypeDef;
typedef struct { unsigned Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
static I2C_TypeDef regs;
#define I2C (&regs)
#define GPIOB 0
#define GPIO_PIN_6 64u
#define GPIO_PIN_7 128u
#define GPIO_PIN_SET 1u
#define GPIO_PIN_RESET 0u
#define GPIO_MODE_OUTPUT_OD 1u
#define GPIO_NOPULL 0u
#define GPIO_SPEED_FREQ_LOW 0u
#define HAL_I2C_STATE_READY 1u
#define HAL_I2C_STATE_BUSY_RX 2u
#define HAL_I2C_STATE_BUSY_TX 3u
#define HAL_I2C_MODE_NONE 0u
#define HAL_I2C_MODE_MASTER 1u
#define HAL_I2C_MODE_MEM 2u
#define HAL_UNLOCKED 0u
#define HAL_LOCKED 1u
#define HAL_I2C_ERROR_NONE 0u
#define HAL_I2C_ERROR_AF 1u
#define HAL_I2C_ERROR_ARLO 2u
#define HAL_I2C_ERROR_TIMEOUT 4u
#define I2C_CR1_PE 1u
#define I2C_CR1_START 0x100u
#define I2C_CR1_STOP 0x200u
#define I2C_CR1_ACK 0x400u
#define I2C_CR1_POS 0x800u
#define I2C_DUTYCYCLE_2 0u
#define I2C_GENERALCALL_DISABLE 0u
#define I2C_NOSTRETCH_DISABLE 0u
#define I2C_7BIT_ADD_READ(a) ((a) | 1u)
#define I2C_7BIT_ADD_WRITE(a) ((a) & ~1u)
enum { I2C_FLAG_SB=1, I2C_FLAG_ADDR, I2C_FLAG_TXE, I2C_FLAG_RXNE,
       I2C_FLAG_BTF, I2C_FLAG_BUSY, I2C_FLAG_AF, I2C_FLAG_ARLO, I2C_FLAG_BERR };

static unsigned irq_mask, btf_calls, tick_calls, delayed_interrupts;
static unsigned deinit_calls, gpio_writes, stop_count, nack_count;
static unsigned injected_fault, stalled, stall_polls, recovery;
static uint32_t tick;
static uint8_t received_byte;
static unsigned addr_cleared, line_odr, scl_rises, sda_release_after;
static unsigned scl_hold_reads, scl_stuck_after, scl_reads;
/* 下列变量仅模拟恢复GPIO；255表示SDA永不释放，99表示不强制SCL卡低。 */

static void change_bits(uint32_t *reg, uint32_t bits, bool set)
{
    if (reg == &regs.CR1) {
        if (set && (bits & I2C_CR1_STOP)) {
            ++stop_count;
            /* 读事务发STOP前已经关闭ACK，不能在带ACK的情况下提前结束。 */
            if (!recovery) { assert((regs.CR1 & I2C_CR1_ACK) == 0u); }
            if (!recovery && !stalled && !injected_fault && btf_calls >= 2u) {
                /* 末两字节已就绪后，STOP及随后取数仍处于极短临界区。 */
                assert(irq_mask);
            }
        }
        if (!set && (bits & I2C_CR1_ACK)) {
            if (!recovery && (regs.CR1 & I2C_CR1_POS)) assert(addr_cleared);
            ++nack_count;
        }
    }
    if (set) { *reg |= bits; } else { *reg &= ~bits; }
}
#define SET_BIT(r,b) change_bits(&(r), (b), true)
#define CLEAR_BIT(r,b) change_bits(&(r), (b), false)
#define __disable_irq() (irq_mask = 1u)
#define __enable_irq() (irq_mask = 0u)
#define __NOP() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
static void clear_addr(I2C_HandleTypeDef *h)
{
    /* 两字节POS接收：清ADDR时ACK必须仍为1。 */
    if (h->Instance->CR1 & I2C_CR1_POS) {
        assert(irq_mask && (h->Instance->CR1 & I2C_CR1_ACK));
    }
    addr_cleared = 1u;
}
#define __HAL_I2C_CLEAR_ADDRFLAG(h) clear_addr(h)
#define __HAL_I2C_CLEAR_FLAG(h,f) ((void)(h), (void)(f))

static FlagStatus get_flag(I2C_HandleTypeDef *handle, unsigned flag)
{
    (void)handle;
    if (flag == I2C_FLAG_BUSY) { return RESET; }
    if ((flag == I2C_FLAG_AF) || (flag == I2C_FLAG_ARLO) ||
        (flag == I2C_FLAG_BERR)) {
        return (btf_calls >= 2u && flag == injected_fault) ? SET : RESET;
    }
    if (flag == I2C_FLAG_RXNE) { regs.DR = received_byte; }
    if (flag == I2C_FLAG_BTF) {
        ++btf_calls;
        regs.DR = received_byte;
        if (btf_calls >= 2u) {
            /* 最后三字节收尾的第二次BTF等待：应已NACK，但尚未STOP。 */
            assert((regs.CR1 & I2C_CR1_ACK) == 0u);
            assert(stop_count == 0u);
            if (stalled || injected_fault || stall_polls) {
                if (stall_polls) { --stall_polls; }
                return RESET;
            }
        }
    }
    return SET;
}
#define __HAL_I2C_GET_FLAG(h,f) get_flag((h),(f))

static uint32_t HAL_GetTick(void)
{
    /* 模拟SysTick：PRIMASK=1时真实硬件同样不能进入节拍ISR。
       100轮断言是测试的防挂死看门狗，不给生产代码虚假的时基。 */
    assert(++tick_calls < 100u && "I2C wait froze SysTick with IRQ masked");
    if (!irq_mask) { ++tick; ++delayed_interrupts; }
    return tick;
}
static HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *h)
{
    assert(!irq_mask);
    h->State = HAL_I2C_STATE_READY;
    h->Lock = HAL_UNLOCKED;
    h->Mode = HAL_I2C_MODE_NONE;
    return HAL_OK;
}
static HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h)
{
    (void)h; assert(!irq_mask); ++deinit_calls; recovery = 1u; return HAL_OK;
}
static unsigned HAL_I2C_GetError(I2C_HandleTypeDef *h) { return h->ErrorCode; }
static void HAL_GPIO_Init(unsigned p, GPIO_InitTypeDef *i)
{ assert(p == GPIOB && i->Pin == 0xC0u); assert(i->Mode == GPIO_MODE_OUTPUT_OD && i->Pull == GPIO_NOPULL); }
static void HAL_GPIO_WritePin(unsigned p, unsigned pins, unsigned v)
{
    assert(p == GPIOB && pins && !(pins & ~0xC0u));
    assert(!irq_mask);
    if (pins == GPIO_PIN_7 && v == GPIO_PIN_RESET) {
        assert(!(line_odr & GPIO_PIN_6)); /* SDA下降前必须已拉低SCL，不能伪造START。 */
    }
    if ((pins & GPIO_PIN_6) && v && !(line_odr & GPIO_PIN_6)) ++scl_rises;
    if (v) line_odr |= pins; else line_odr &= ~pins;
    ++gpio_writes;
}
static unsigned HAL_GPIO_ReadPin(unsigned p, unsigned pins)
{
    assert(p == GPIOB && (pins == GPIO_PIN_6 || pins == GPIO_PIN_7));
    if (pins == GPIO_PIN_6) {
        ++scl_reads;
        if (scl_hold_reads) { --scl_hold_reads; return GPIO_PIN_RESET; }
        if (scl_rises >= scl_stuck_after) return GPIO_PIN_RESET;
    } else if (scl_rises < sda_release_after) return GPIO_PIN_RESET;
    return (line_odr & pins) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

#include "../../User/tcpm/tcpm_i2c.c"

static void setup(uint8_t value)
{
    memset(&regs, 0, sizeof(regs));
    memset(&g_tcpm_i2c, 0, sizeof(g_tcpm_i2c));
    irq_mask = btf_calls = tick_calls = delayed_interrupts = 0u;
    deinit_calls = gpio_writes = stop_count = nack_count = 0u;
    injected_fault = stalled = stall_polls = recovery = tick = 0u;
    addr_cleared = scl_rises = scl_reads = scl_hold_reads = 0u;
    line_odr = 0xC0u;
    sda_release_after = 0u;
    scl_stuck_after = 99u;
    received_byte = value;
    assert(tcpm_i2c_init() == TCPM_OK);
}

static void test_stalled_tail(bool dynamic, unsigned fault)
{
    uint8_t data[8] = {0};
    uint16_t length = 0u;
    tcpm_status_t result;
    setup(3u);
    stalled = 1u;
    injected_fault = fault;
    result = dynamic ? tcpm_i2c_read_receive_buffer(data, sizeof(data), &length)
                     : tcpm_i2c_read(0x70u, data, 3u);
    assert(result == (fault == I2C_FLAG_AF ? TCPM_ERR_NACK :
                      fault == I2C_FLAG_ARLO ? TCPM_ERR_ARB :
                      fault == I2C_FLAG_BERR ? TCPM_ERR_BUS : TCPM_ERR_TIMEOUT));
    assert(!irq_mask);
    assert(g_tcpm_i2c.State == HAL_I2C_STATE_READY);
    assert(g_tcpm_i2c.Lock == HAL_UNLOCKED);
    if (fault != I2C_FLAG_AF) { assert(deinit_calls == 1u && gpio_writes > 0u); }
    else { assert(deinit_calls == 0u); }
    if (!fault) { assert(tick >= 26u && delayed_interrupts >= 26u); }
    if (dynamic) { assert(length == 2u); } /* 保存Count及倒数第三字节，尚未读末两字节。 */

    /* 模拟故障已解除、STOP已由硬件完成，不重新初始化生产句柄。
       下一笔普通读取必须能正常开始，不能残留BUSY_RX或锁导致永久拒绝。 */
    stalled = injected_fault = recovery = btf_calls = stop_count = nack_count = 0u;
    regs.CR1 &= ~I2C_CR1_STOP;
    received_byte = 0x5Au;
    assert(tcpm_i2c_read(0x70u, data, 2u) == TCPM_OK);
    assert(data[0] == 0x5Au && data[1] == 0x5Au);
    assert(!irq_mask && stop_count == 1u);
}

static void test_successful_reads(void)
{
    uint8_t data[10];
    uint16_t length;
    unsigned count, dynamic;
    for (dynamic = 0u; dynamic < 2u; ++dynamic) {
        for (count = dynamic ? 0u : 1u; count <= 8u; ++count) {
            setup((uint8_t)count);
            memset(data, 0xA5, sizeof(data));
            stall_polls = count >= 3u ? 3u : 0u;
            if (dynamic) {
                assert(tcpm_i2c_read_receive_buffer(data, 2u, &length) == TCPM_OK);
                assert(length == count + 1u);
                assert(data[0] == count && data[2] == 0xA5u);
            } else {
                assert(tcpm_i2c_read(0x70u, data, (uint8_t)count) == TCPM_OK);
                assert(data[0] == count && data[count] == 0xA5u);
            }
            assert(stop_count == 1u && nack_count == 1u);
            assert(!irq_mask && !deinit_calls);
            assert(g_tcpm_i2c.State == HAL_I2C_STATE_READY);
            assert(g_tcpm_i2c.Lock == HAL_UNLOCKED);
            if (count >= 3u) { assert(delayed_interrupts >= 4u); }
        }
    }
}

static void test_dynamic_max_count_and_tick_wrap(void)
{
    uint8_t data[4] = {0xA5u, 0xA5u, 0xA5u, 0xA5u};
    uint16_t length = 0u;
    setup(255u);
    stall_polls = 3u;
    assert(tcpm_i2c_read_receive_buffer(data, 2u, &length) == TCPM_OK);
    assert(length == 256u);
    assert(data[0] == 255u && data[1] == 255u && data[2] == 0xA5u);
    assert(stop_count == 1u && !irq_mask);

    /* 无符号毫秒计数回绕也必须在同一个25ms事务预算内超时。 */
    setup(3u);
    tick = 0xFFFFFFF0u;
    stalled = 1u;
    assert(tcpm_i2c_read(0x70u, data, 3u) == TCPM_ERR_TIMEOUT);
    assert(tick < 20u && deinit_calls == 1u && !irq_mask);
}

static void test_gpio_recovery(void)
{
    unsigned scenario;
    for (scenario = 0u; scenario < 6u; ++scenario) {
        setup(0u);
        if (scenario == 1u) sda_release_after = 3u;
        if (scenario == 2u) sda_release_after = 255u;
        if (scenario == 3u) scl_stuck_after = 0u;
        if (scenario == 4u) { sda_release_after = 255u; scl_stuck_after = 2u; }
        if (scenario == 5u) { scl_hold_reads = 2u; sda_release_after = 1u; tick = 0xFFFFFFFEu; }
        tcpm_i2c_release_stuck_bus_lines();
        assert(!irq_mask && line_odr == 0xC0u && tick_calls <= 7u);
        /* 正常空闲仅STOP占1拍；SDA释放即停止恢复；最多9拍加STOP。
           SCL初始/中途卡低时不得再盲目输出后续时钟。 */
        assert(scl_rises == (scenario == 0u ? 1u : scenario == 1u ? 4u :
                            scenario == 2u ? 10u : scenario == 3u ? 0u : 2u));
        assert(scl_reads > 0u);
    }
}

int main(int argc, char **argv)
{
    unsigned dynamic;
    /* 参数允许修改前分别复现两条接收路径，防止首条断言掩盖另一处。 */
    if (argc == 2) { test_stalled_tail(strcmp(argv[1], "dynamic") == 0, 0u); }
    else {
        for (dynamic = 0u; dynamic < 2u; ++dynamic) {
            test_stalled_tail(dynamic != 0u, 0u);
            test_stalled_tail(dynamic != 0u, I2C_FLAG_AF);
            test_stalled_tail(dynamic != 0u, I2C_FLAG_ARLO);
            test_stalled_tail(dynamic != 0u, I2C_FLAG_BERR);
        }
        test_successful_reads();
        test_dynamic_max_count_and_tick_wrap();
        test_gpio_recovery();
    }
    puts("TCPM I2C production IRQ/timeout test: PASS");
    return 0;
}
