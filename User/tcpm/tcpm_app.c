#include "tcpm.h"

#ifndef TCPM_HOST_TEST
#include "main.h"

#include "tcpm_board_pins.h"
#include "tcpm_hpd.h"
/* 20260909原理图：PA3/PA4/PA5/PA6控制PS8802，PF0为VBUS分压输入。 */
#endif

/* 全局 TCPM 上下文。它集中保存状态机的当前状态、定时器、最近读取的寄存器值和
   PD 协商缓存；其他模块通过 g_tcpm 协同，避免用很多难以追踪的全局变量。
   alert_pending仍声明为volatile，但当前PB5采用前台电平轮询，不使用EXTI。 */
tcpm_context_t g_tcpm;

#ifdef TCPM_HOST_TEST
/* 主机测试没有真实 USB MUX/PHY，使用这些变量记录板级接口调用。 */
bool g_tcpm_host_usb_path_enable_result = true;
bool g_tcpm_host_usb_path_orientation_cc2;
unsigned int g_tcpm_host_usb_path_enable_count;
unsigned int g_tcpm_host_usb_path_disable_count;
uint8_t g_tcpm_host_dp_pin;
bool g_tcpm_host_dp_hpd;
unsigned int g_tcpm_host_dp_irq_count;
#endif

bool tcpm_board_enable_dp_path(bool orientation_cc2, uint8_t pin)
{
    /* 只允许单一C/D/E，方向与lane分配分别控制；任何切换先经过Safe。 */
    if (pin != TCPM_DP_PIN_C && pin != TCPM_DP_PIN_D && pin != TCPM_DP_PIN_E)
        return false;
    tcpm_board_disable_usb_data_path();
#ifdef TCPM_HOST_TEST
    g_tcpm_host_dp_pin = pin;
    g_tcpm_host_usb_path_orientation_cc2 = orientation_cc2;
    return g_tcpm_host_usb_path_enable_result;
#else
    HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_FLIP_PIN,
                      orientation_cc2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TCPM_PS8802_GPIO,
        pin == TCPM_DP_PIN_D ? TCPM_PS8802_CE_PINS : TCPM_PS8802_DP_PIN, GPIO_PIN_SET);
    return true;
#endif
}

void tcpm_board_set_dp_hpd(bool high, bool irq)
{
#ifdef TCPM_HOST_TEST
    g_tcpm_host_dp_hpd = high && g_tcpm_host_dp_pin != 0u;
    if (g_tcpm_host_dp_hpd && irq) ++g_tcpm_host_dp_irq_count;
#else
    tcpm_hpd_output(high, irq);
#endif
}

bool tcpm_board_enable_usb_host_path(bool orientation_cc2)
{
#ifdef TCPM_HOST_TEST
    /* 测试桩记录状态机传入的 PlugOrientation，并由测试用例决定硬件是否就绪。 */
    g_tcpm_host_usb_path_orientation_cc2 = orientation_cc2;
    ++g_tcpm_host_usb_path_enable_count;
    return g_tcpm_host_usb_path_enable_result;
#else
    /* 调用者已确认DFP身份；板级函数只控制PS8802，不改PD/供电角色。
       先HPD低、两个CE同时低进入Safe，再切方向，最后只打开USB。
       尚未完成DP Configure，所以CE_DP与HPD始终保持低。
       true只表示USB3通路控制已执行，不代表外部Host已枚举或PHY已就绪。
       新图USB2 D+/D-直接连通，本接口不能物理隔离USB2，也不控制外部Host。 */
    tcpm_board_disable_usb_data_path();
    HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_FLIP_PIN,
                      orientation_cc2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_USB_PIN, GPIO_PIN_SET);
    return true;
#endif
}

void tcpm_board_disable_usb_data_path(void)
{
#ifdef TCPM_HOST_TEST
    ++g_tcpm_host_usb_path_disable_count;
    g_tcpm_host_dp_pin = 0u;
    g_tcpm_host_dp_hpd = false;
#else
    /* 先通知DP Source“无显示连接”，再把高速通路切Safe。
       HAL对两个CE使用一次GPIO置位/清零寄存器写入；不改变FLIP方向。
       此处不关闭VBUS或VCONN，也不能切断原理图中直连的USB2 D+/D-。 */
    tcpm_hpd_output(false, false);
    HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_CE_PINS, GPIO_PIN_RESET);
#endif
}

bool tcpm_board_read_vbus_mv(const tcpm_context_t *ctx, uint16_t *vbus_mv)
{
    uint16_t vbus_voltage;
    uint16_t measurement;
    uint8_t scale_code;
    uint32_t converted_mv;

    if ((ctx == NULL) || (vbus_mv == NULL)) {
        return false;
    }

    /* 读取标准TCPCI VBUS_VOLTAGE前必须先检查DEVICE_CAPABILITIES_1.B10。
       能力位为0时，70h~71h可能未实现，因此不得发起这笔I2C读取。 */
    if (!ctx->device_cap1_decoded.vbus_measurement_alarm ||
        !ctx->device_cap1_decoded.encoding_valid) {
        return false;
    }

    /* tcpc_read16()从70h开始连续读取低、高两个字节，不会把
       70h和71h拆成两笔寄存器事务。TCPCI保证这两个字节已同步。 */
    if (tcpc_read16(C_TCPCI_REG_VBUS_VOLTAGE, &vbus_voltage) != TCPM_OK) {
        return false;
    }

    /* B15:B12必须为0，B11:B10=11为保留量程。对保留编码直接
       返回失败，避免把TCPC异常值误换算为可用VBUS。 */
    if ((vbus_voltage & C_TCPCI_VBUS_VOLTAGE_RESERVED_MASK) != 0u) {
        return false;
    }
    scale_code = (uint8_t)((vbus_voltage & C_TCPCI_VBUS_VOLTAGE_SCALE_MASK) >>
                           C_TCPCI_VBUS_VOLTAGE_SCALE_SHIFT);
    if (scale_code >= 3u) {
        return false;
    }

    measurement =
        (uint16_t)(vbus_voltage & C_TCPCI_VBUS_VOLTAGE_MEASUREMENT_MASK);
    converted_mv = (uint32_t)measurement * C_TCPCI_VBUS_VOLTAGE_MV_PER_LSB *
                   (uint32_t)(1u << scale_code);
    if (converted_mv > 65535u) {
        return false;
    }

    *vbus_mv = (uint16_t)converted_mv;
    return true;
}

void tcpm_set_power_swap_conditions(bool can_source, bool can_sink, bool busy)
{
    /* 这里只更新板级电源路径条件，不直接操作TCPC。前台PD状态机收到PR_Swap
       后会读取这些值，决定手动回复Accept、Wait或Reject。 */
    g_tcpm.power_swap_can_source = can_source;
    g_tcpm.power_swap_can_sink = can_sink;
    g_tcpm.power_swap_busy = busy;
}

bool tcpm_alert_line_is_asserted(void)
{
#ifdef TCPM_HOST_TEST
    return g_tcpm_host_alert_line_low;
#else
    /* Alert# 为 TCPC 开漏低有效输出，原理图已由 TCPC 侧提供上拉。
       PB5初始化为无上下拉数字输入，此处只读取电平，不依赖EXTI。 */
    return HAL_GPIO_ReadPin(TCPM_ALERT_GPIO, TCPM_ALERT_PIN) == GPIO_PIN_RESET;
#endif
}

void tcpm_init(void)
{
    /* 本函数只在 main() 中调用一次。真正的长期工作由随后反复调用的 tcpm_poll()
       完成；不要在初始化函数里等待对端响应，否则会阻塞整个单片机。 */
    /* tcpm_init() 是板级启动与汇编 INIT 状态之间的唯一入口。先把全局毫秒时基归零并指定
       INIT，再把 PB5 配置为低有效 Alert# 普通输入；最后立即执行一次 INIT，使硬件 I2C 初始化、
       运行时缓存清零和 INIT->PROBE_TCPC 转换在函数返回前完成。后续前台轮询只需持续调用
       tcpm_state_step()/tcpm_poll()，无需重复初始化 OLED 软件 I2C 或旧 LED 示例资源。 */
    g_tcpm.now_ms = 0u;
    g_tcpm.state = C_TCPM_STATE_INIT;
    /* 项目选择“PR_Swap固定自动Accept”策略，硬件设计必须长期允许两个电源
       方向安全切换，所以备用手动条件初始化为双向可用且不忙。若产品以后出现
       电池欠压、升压未就绪等动态限制，不能只修改下面三个值；必须先把PR_Swap
       从自动Accept改为TCPM手动处理，才可能在回复前选择Wait或Reject。 */
    tcpm_set_power_swap_conditions(true, true, false);
    /* Alert# 改为前台电平轮询：PB5 只配置为普通数字输入（MODER=00），并关闭
       TCPM 内部上拉/下拉。原理图已经由 LDR6021 TCPC 端提供外部上拉，因此 MCU
       不能再打开内部上拉，也不能把 PB5 配成 EXTI，避免改变 Alert# 的空闲电平。
       主机测试不包含 HAL GPIO，故仅在实际 MCU 构建中执行这段硬件配置。 */
#ifndef TCPM_HOST_TEST
    GPIO_InitTypeDef gpio_init = {0};

    /* 必须在首次TCPC/I2C初始化前控制PS8802。先打开GPIOA/B端口时钟，并把
       输出锁存值预装为低，再切换推挽输出，避免软件接管时短暂打开通路。
       板上HPD/CE有外部上拉；MCU尚未运行或处于复位时，仍需硬件保证安全
       默认电平，软件不能消除这一时间段。PA3~PA6本项目用作控制输出。 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    tcpm_board_disable_usb_data_path();
    HAL_GPIO_WritePin(TCPM_PS8802_GPIO, TCPM_PS8802_FLIP_PIN, GPIO_PIN_RESET);
    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    /* 同一GPIOA端口：预装安全低电平后一次配置四根控制输出。 */
    gpio_init.Pin = TCPM_PS8802_OUTPUT_PINS;
    HAL_GPIO_Init(TCPM_PS8802_GPIO, &gpio_init);

    gpio_init.Pin = TCPM_ALERT_PIN;
    gpio_init.Mode = GPIO_MODE_INPUT;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(TCPM_ALERT_GPIO, &gpio_init);
#endif
    tcpm_state_step(&g_tcpm);
}
