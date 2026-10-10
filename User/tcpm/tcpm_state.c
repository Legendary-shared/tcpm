#include "tcpm.h"

#include <string.h>
#include <stddef.h>

/*
 * TCPM 主状态机。
 *
 * 初学者阅读顺序：tcpm_poll() 是总入口；它先检查 Alert#，再调用 CC 定时步骤，
 * 最后由 tcpm_state_step() 根据 ctx->state 选择一个状态处理函数。每个状态函数
 * 只完成可以立刻完成的工作；需要等待 TCPC、VBUS 或时间到期时，记录条件后返回。
 */


static void tcpm_clear_context_for_init(tcpm_context_t *ctx)
{
    uint32_t now_ms = ctx->now_ms;
    bool power_swap_can_source = ctx->power_swap_can_source;
    bool power_swap_can_sink = ctx->power_swap_can_sink;
    bool power_swap_busy = ctx->power_swap_busy;

    /* 完整重新初始化会放弃旧Type-C连接和PD会话。若DR_Swap曾经开放USB
       Host数据通路，必须先实际关闭板级MUX/PHY，再清软件标志；否则整体
       memset会使后续代码误以为硬件已经关闭。 */
    if (ctx->usb_data_path_enabled || ctx->altmode.mux_owned) {
        tcpm_board_disable_usb_data_path();
    }

    /* 除SysTick时间和板级PR_Swap实时条件外，其余成员在INIT中都应失效。
       一次整体清零比逐字段赋值更短，也能保证以后新增会话字段不会漏清。
       state由每个调用者在本函数返回后写入PROBE_TCPC或INIT。 */
    memset(ctx, 0, sizeof(*ctx));
    ctx->now_ms = now_ms;
    ctx->power_swap_can_source = power_swap_can_source;
    ctx->power_swap_can_sink = power_swap_can_sink;
    ctx->power_swap_busy = power_swap_busy;

    /* 非PD主状态机使用的截止时间仍对齐到当前毫秒值，保持计数器回绕时的
       原有语义；PD内部的MessageID、AMS、合同和其余截止时间由统一协议
       复位入口恢复为新会话默认值。 */
    ctx->deadline_ms = now_ms;
    ctx->tcpc_init_timeout_deadline_ms = now_ms;
    ctx->cc_confirm_deadline_ms = now_ms;
    ctx->source_vbus_deadline_ms = now_ms;
    ctx->source_discharge_deadline_ms = now_ms;
    ctx->source_discharge_poll_deadline_ms = now_ms;
    ctx->sink_vbus_deadline_ms = now_ms;
    ctx->vconn_stable_deadline_ms = now_ms;
    tcpm_pd_reset_protocol(ctx);
}

static bool tcpm_read_identity_and_capabilities(tcpm_context_t *ctx)
{
    /* 每行给出“TCPCI寄存器地址、对应uint16_t缓存成员的字节偏移”。
       offsetof由编译器计算真实位置，不能用&vendor_id加下标跨越独立成员，
       也不假设以后调整结构体时这些成员仍连续。循环只共享代码，I2C仍逐个
       寄存器连续读两个字节，读成功才提交该缓存，失败立即停止后续读取。 */
    static const uint16_t registers[][2] = {
        { C_TCPCI_REG_VENDOR_ID, offsetof(tcpm_context_t, vendor_id) },
        { C_TCPCI_REG_PRODUCT_ID, offsetof(tcpm_context_t, product_id) },
        { C_TCPCI_REG_DEVICE_ID, offsetof(tcpm_context_t, device_id) },
        { C_TCPCI_REG_USBTYPEC_REV, offsetof(tcpm_context_t, usb_typec_revision) },
        { C_TCPCI_REG_USBPD_REV, offsetof(tcpm_context_t, usb_pd_revision) },
        { C_TCPCI_REG_PD_IF_REV, offsetof(tcpm_context_t, pd_interface_revision) },
        { C_TCPCI_REG_DEVICE_CAP1, offsetof(tcpm_context_t, device_cap1) },
        { C_TCPCI_REG_DEVICE_CAP2, offsetof(tcpm_context_t, device_cap2) }
    };
    uint8_t i;

    /* 启动时读取身份和能力，而不是假设所有 TCPC 都支持本工程所需功能。读取成功
       后值保存在 ctx，后续配置阶段据此决定是否允许进入 DRP 模式。 */
    /* 顺序逐项对应 tcpm_read_tcpc_id_regs、tcpm_read_tcpc_rev_regs、
       tcpm_read_device_capabilities 和 tcpm_read_standard_io_capabilities。任何一步失败立即
       返回，使 CONFIG 保持原状态并禁止下发掩码、角色或 COMMAND。 */
    for (i = 0u; i < sizeof(registers) / sizeof(registers[0]); ++i) {
        if (tcpc_read16((uint8_t)registers[i][0],
                        (uint16_t *)((uint8_t *)ctx + registers[i][1])) != TCPM_OK) {
            return false;
        }
    }
    return (tcpc_read8(C_TCPCI_REG_STD_IN_CAP,
                       &ctx->standard_input_cap) == TCPM_OK) &&
           (tcpc_read8(C_TCPCI_REG_STD_OUT_CAP,
                       &ctx->standard_output_cap) == TCPM_OK);
}

static bool tcpm_decode_device_capabilities_1(tcpm_context_t *ctx)
{
    tcpm_device_capabilities_1_t *cap;
    uint16_t raw;

    raw = ctx->device_cap1;
    cap = &ctx->device_cap1_decoded;

    /* B15..B10是独立能力位。置1只表示TCPC实现了对应标准
       寄存器/状态，不代表TCPM必须立即启用该功能。 */
    cap->vbus_nondefault_target =
        (raw & C_TCPCI_DEVICE_CAP1_VBUS_NONDEFAULT_TARGET_MASK) != 0u;
    cap->vbus_ocp_reporting =
        (raw & C_TCPCI_DEVICE_CAP1_VBUS_OCP_REPORTING_MASK) != 0u;
    cap->vbus_ovp_reporting =
        (raw & C_TCPCI_DEVICE_CAP1_VBUS_OVP_REPORTING_MASK) != 0u;
    cap->bleed_discharge =
        (raw & C_TCPCI_DEVICE_CAP1_BLEED_DISCHARGE_MASK) != 0u;
    cap->force_discharge =
        (raw & C_TCPCI_DEVICE_CAP1_FORCE_DISCHARGE_MASK) != 0u;
    cap->vbus_measurement_alarm =
        (raw & C_TCPCI_DEVICE_CAP1_VBUS_MEASUREMENT_ALARM_MASK) != 0u;

    /* B9:B8和B7:B5是多bit编码。只观察某一bit会把保留11b/111b
       误当成有效能力，所以先用完整掩码取出再移位。 */
    cap->source_resistor_supported = (uint8_t)(
        (raw & C_TCPCI_DEVICE_CAP1_SOURCE_RESISTOR_MASK) >>
        C_TCPCI_DEVICE_CAP1_SOURCE_RESISTOR_SHIFT);
    cap->power_roles_supported = (uint8_t)(
        (raw & C_TCPCI_DEVICE_CAP1_POWER_ROLES_MASK) >>
        C_TCPCI_DEVICE_CAP1_POWER_ROLES_SHIFT);

    /* B4..B0继续按独立能力解码。SourceVconn(B3)决定初始Source在非活动
       CC检测到Ra时能否安全置POWER_CONTROL.EnableVCONN；没有声明时仍可
       保持原有普通线缆供电功能，但不会尝试VCONN或后续SOP'通信。 */
    cap->sop_debug_support =
        (raw & C_TCPCI_DEVICE_CAP1_SOP_DEBUG_SUPPORT_MASK) != 0u;
    cap->source_vconn =
        (raw & C_TCPCI_DEVICE_CAP1_SOURCE_VCONN_MASK) != 0u;
    cap->sink_vbus =
        (raw & C_TCPCI_DEVICE_CAP1_SINK_VBUS_MASK) != 0u;
    cap->source_nondefault_vbus =
        (raw & C_TCPCI_DEVICE_CAP1_SOURCE_NONDEFAULT_VBUS_MASK) != 0u;
    cap->source_vbus =
        (raw & C_TCPCI_DEVICE_CAP1_SOURCE_VBUS_MASK) != 0u;

    /* TCPCI规定：11b Source Resistor和111b Power Roles均为保留编码；
       且B1 SourceNondefaultVbus=1时B10必须同时为1。出现矛盾声明
       时不能继续尝试COMMAND，由CONFIG转CAP_UNSUPPORTED。 */
    cap->encoding_valid =
        (cap->source_resistor_supported != C_TCPM_SOURCE_RESISTOR_RESERVED) &&
        (cap->power_roles_supported != C_TCPM_POWER_ROLE_RESERVED) &&
        (!cap->source_nondefault_vbus || cap->vbus_measurement_alarm);
    return cap->encoding_valid;
}

static bool tcpm_capability_supports_project_drp(tcpm_context_t *ctx)
{
    const tcpm_device_capabilities_1_t *cap;
    bool drp_supported;

    if (!tcpm_decode_device_capabilities_1(ctx)) {
        return false;
    }
    cap = &ctx->device_cap1_decoded;
    /* B5:B4是门限精度编码：0/1/2分别允许忽略0/1/2个低位。
       实际寄存器单位始终是25mV，不能随精度改成另一种换算单位。
       有测量能力时11b属于非法声明；无测量能力时按规范忽略此字段。 */
    if (cap->vbus_measurement_alarm &&
        ((ctx->device_cap2 & C_TCPCI_DEVICE_CAP2_VOLTAGE_ALARM_LSB_MASK) ==
         C_TCPCI_DEVICE_CAP2_VOLTAGE_ALARM_LSB_MASK)) {
        return false;
    }

    drp_supported =
        (cap->power_roles_supported == C_TCPM_POWER_ROLE_DRP_ONLY) ||
        (cap->power_roles_supported ==
         C_TCPM_POWER_ROLE_SRC_SNK_DRP_ADAPTER) ||
        (cap->power_roles_supported == C_TCPM_POWER_ROLE_SRC_SNK_DRP);

    /* 本项目的硬件策略不是一般性单角色TCPM：未连接时固定写
       ROLE_CONTROL=65h（DRP+Rp 3A），连接后可以分别执行77h Source
       通路和55h Sink通路，并实现双向PR_Swap。因此下列四项是
       进入POLL的必要条件，任一缺失都禁止发送该TCPC未声明支持的命令。 */
    return drp_supported && cap->source_vbus && cap->sink_vbus &&
           (cap->source_resistor_supported == C_TCPM_SOURCE_RESISTOR_RP_3A);
}

bool tcpm_vbus_voltage_window(uint16_t voltage_50mv,
                              uint16_t *min_mv, uint16_t *max_mv)
{
    uint16_t voltage_mv;
    /* 当前仅支持5~20V的SPR Fixed PDO。先限制输入再乘50，防止溢出。 */
    if ((voltage_50mv < C_TCPM_PD_FIXED_5V_50MV) ||
        (voltage_50mv > C_TCPM_PD_FIXED_20V_50MV)) {
        return false;
    }
    voltage_mv = (uint16_t)(voltage_50mv * 50u);
    *min_mv = (uint16_t)(voltage_mv - C_TCPM_SINK_VBUS_ADC_FIXED_TOLERANCE_MV);
    *max_mv = (uint16_t)(voltage_mv + C_TCPM_SINK_VBUS_ADC_FIXED_TOLERANCE_MV);
    if (voltage_50mv == C_TCPM_PD_FIXED_20V_50MV) {
        *min_mv = C_TCPM_SINK_VBUS_ADC_20V_MIN_MV;
        *max_mv = C_TCPM_SINK_VBUS_ADC_20V_MAX_MV;
    }
    return true;
}

static bool tcpm_vbus_alarms_disable(tcpm_context_t *ctx)
{
    uint8_t control;
    if (!ctx->vbus_voltage_alarms_enabled) {
        return true;
    }
    /* 报警是电平条件：先置B5停报警，再W1C，否则越界时清掉就会重置位。
       保留B0 VCONN、B4自动放电、B6测量开关；测量继续服务PS_RDY确认。 */
    if (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &control) != TCPM_OK ||
        tcpc_write8(C_TCPCI_REG_POWER_CONTROL,
                    (uint8_t)(control | (1u <<
                     C_TCPCI_POWER_CONTROL_VOLTAGE_ALARMS_DISABLE_BIT))) != TCPM_OK ||
        tcpc_alert_w1c(C_TCPM_ALERT_MASK_DISABLED_VBUS_ALARMS) != TCPM_OK) {
        return false;
    }
    ctx->alert &= (uint16_t)~C_TCPM_ALERT_MASK_DISABLED_VBUS_ALARMS;
    ctx->vbus_voltage_alarms_enabled = false;
    return true;
}

bool tcpm_vbus_protection_reset(tcpm_context_t *ctx)
{
    if (!tcpm_vbus_alarms_disable(ctx)) {
        return false;
    }
    /* 旧20V合同的16V断开门限不可带入5V恢复、重新attach或降压过程。
       B7未声明该寄存器时绝不访问72h；仍沿用VBUSPresent断开机制。 */
    return ((ctx->device_cap2 & C_TCPCI_DEVICE_CAP2_SINK_DISCONNECT_MASK) == 0u) ||
           (tcpc_write16(C_TCPCI_REG_VBUS_SINK_DISCONNECT_THRESHOLD,
                          C_TCPCI_SINK_DISCONNECT_DEFAULT) == TCPM_OK);
}

bool tcpm_vbus_protection_activate(tcpm_context_t *ctx, uint16_t voltage_50mv)
{
    uint16_t min_mv, max_mv, alert_mask;
    uint16_t disconnect_raw;
    uint8_t control;
    uint8_t ignored_bits;
    uint16_t granularity;
    bool measurement = ctx->device_cap1_decoded.encoding_valid &&
                       ctx->device_cap1_decoded.vbus_measurement_alarm;

    if (!tcpm_vbus_voltage_window(voltage_50mv, &min_mv, &max_mv)) {
        return false;
    }
    ignored_bits = (uint8_t)((ctx->device_cap2 &
        C_TCPCI_DEVICE_CAP2_VOLTAGE_ALARM_LSB_MASK) >>
        C_TCPCI_DEVICE_CAP2_VOLTAGE_ALARM_LSB_SHIFT);
    if (measurement && ignored_bits == 3u) {
        return false;
    }
    granularity = measurement ? (uint16_t)(1u << ignored_bits) : 1u;
    /* 名义电压80%作为已签约Sink断开门限。输入50mV乘40/25即可转换
       到25mV寄存器编码；向下对齐，避免因TCPC忽略低位提高断开门限。 */
    disconnect_raw = (uint16_t)(((uint32_t)voltage_50mv * 40u) / 25u);
    disconnect_raw &= (uint16_t)~(granularity - 1u);

    if (measurement) {
        /* 先标记硬件可能启用：中途任何写失败，恢复入口仍会尝试关闭报警。 */
        ctx->vbus_voltage_alarms_enabled = true;
        if (!tcpm_vbus_alarms_disable(ctx)) {
            return false;
        }
    }
    if (((ctx->device_cap2 & C_TCPCI_DEVICE_CAP2_SINK_DISCONNECT_MASK) != 0u) &&
        (tcpc_write16(C_TCPCI_REG_VBUS_SINK_DISCONNECT_THRESHOLD,
                       disconnect_raw) != TCPM_OK)) {
        return false;
    }
    if (!measurement) {
        return true;
    }
    /* HI向下、LO向上对齐：硬件报警窗口不超过软件允许窗口。当前五档门限
       均为100mV的整数倍，25/50/100mV三种TCPC精度下写入值完全一致。 */
    max_mv = (uint16_t)((max_mv / 25u) & (uint16_t)~(granularity - 1u));
    min_mv = (uint16_t)(((min_mv + 24u) / 25u + granularity - 1u) &
                       (uint16_t)~(granularity - 1u));
    if (tcpc_write16(C_TCPCI_REG_VBUS_VOLTAGE_ALARM_HI_CFG, max_mv) != TCPM_OK ||
        tcpc_write16(C_TCPCI_REG_VBUS_VOLTAGE_ALARM_LO_CFG, min_mv) != TCPM_OK ||
        tcpc_read16(C_TCPCI_REG_ALERT_MASK, &alert_mask) != TCPM_OK ||
        tcpc_write16(C_TCPCI_REG_ALERT_MASK, (uint16_t)(alert_mask |
                      C_TCPM_ALERT_MASK_DISABLED_VBUS_ALARMS)) != TCPM_OK ||
        tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &control) != TCPM_OK) {
        return false;
    }
    /* 最后一次写才打开报警和电压测量。即使写超时，也保留标志供恢复关闭。 */
    ctx->vbus_voltage_alarms_enabled = true;
    return tcpc_write8(C_TCPCI_REG_POWER_CONTROL,
        (uint8_t)(control & (uint8_t)~((1u <<
        C_TCPCI_POWER_CONTROL_VOLTAGE_ALARMS_DISABLE_BIT) |
        (1u << C_TCPCI_POWER_CONTROL_VBUS_MONITOR_DISABLE_BIT)))) == TCPM_OK;
}

static bool tcpm_apply_runtime_masks(const tcpm_context_t *ctx)
{
    uint16_t alert_mask;
    uint8_t fault_mask;

    /* ALERT_MASK、POWER_STATUS_MASK 与 FAULT_STATUS_MASK 是运行期告警的总开关。
       初始化完成以及 Hard Reset 恢复后都必须经过同一个入口，避免两个路径的
       策略逐渐分叉。

       ALERT_MASK 不能直接写固定值覆盖 TCPC 原有配置：先读取 12h 的低、高字节，
       再 OR 本工程必须处理的告警位并写回。C_TCPM_INIT_ALERT_MASK 包含 DR_Swap
       所需的 007Ch（ReceiveSOP、ReceivedHardReset、TxFailed、TxDiscarded、
       TxSuccessful），也包含 CC、Power、Fault、RX overflow 和 Sink disconnect。
       初始化时B7/B8尚无当前合同门限，必须先屏蔽；待Sink合同物理确认后，
       由tcpm_vbus_protection_activate配置门限并单独放通两位。

       DR_Swap 是已连接端口内的消息交换，交换前不调用本函数；只有初始化或
       Hard Reset 恢复需要确认运行期掩码。 */
    if (tcpc_read16(C_TCPCI_REG_ALERT_MASK, &alert_mask) != TCPM_OK) {
        return false;
    }
    alert_mask |= C_TCPM_INIT_ALERT_MASK;
    alert_mask &= (uint16_t)~C_TCPM_ALERT_MASK_DISABLED_VBUS_ALARMS;

    /* VBUS OCP/OVP/ForceDischargeFailed由DEVICE_CAPABILITIES_1声明，
       VCONN过流检测则由DEVICE_CAPABILITIES_2.B0声明。掩码从A1h基础位开始，
       再根据已解码RAM快照逐项加入；不得固定写全部1，否则
       TCPC未实现的保留故障位可能造成无意义Alert#。 */
    fault_mask = C_TCPM_BASE_FAULT_STATUS_MASK;
    if ((ctx->device_cap2 & C_TCPCI_DEVICE_CAP2_VCONN_OVERCURRENT_MASK) != 0u) {
        /* 能输出VCONN不等于能检测过流。只有CAP2.B0=1才放通Fault.B1；
           没有检测能力仍允许按原策略提供VCONN，只是不具备此故障上报。 */
        fault_mask |=
            (uint8_t)(1u << C_TCPM_FAULT_VCONN_OVERCURRENT_BIT);
    }
    if (ctx->device_cap1_decoded.force_discharge) {
        fault_mask |= (uint8_t)(
            1u << C_TCPM_FAULT_FORCE_DISCHARGE_FAILED_BIT);
    }
    if (ctx->device_cap1_decoded.vbus_ocp_reporting) {
        fault_mask |= (uint8_t)(1u << C_TCPM_FAULT_VBUS_OCP_BIT);
    }
    if (ctx->device_cap1_decoded.vbus_ovp_reporting) {
        fault_mask |= (uint8_t)(1u << C_TCPM_FAULT_VBUS_OVP_BIT);
    }

    return (tcpc_write16(C_TCPCI_REG_ALERT_MASK, alert_mask) == TCPM_OK) &&
           (tcpc_write8(C_TCPCI_REG_POWER_STATUS_MASK,
                         C_TCPM_INIT_POWER_STATUS_MASK) == TCPM_OK) &&
           (tcpc_write8(C_TCPCI_REG_FAULT_STATUS_MASK,
                         fault_mask) == TCPM_OK);
}

static void tcpm_classify_power_control_failure(tcpm_context_t *ctx)
{
    uint8_t fault_status;

    /* 对应 tcpm_handle_power_control_failure：先锁存通用 POWER_CTRL_ERROR，再读 1Fh 分类。
       FAULT_STATUS.B7（全部寄存器复位）优先于 B0（I2C 接口错误）；若连故障寄存器也无法
       读取，则总线状态已不可判定，转入I2C_ERROR退避。POWER_CTRL_ERROR和
       TCPC_RESET_ERROR均由主分发表在下一轮统一转入安全恢复：先检查并关闭
       残留电源路径，再重新读取能力和完整配置TCPC，不再永久停机。 */
    ctx->state = C_TCPM_STATE_POWER_CTRL_ERROR;
    if (tcpc_read8(C_TCPCI_REG_FAULT_STATUS, &fault_status) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }

    ctx->fault_status = fault_status;
    if ((fault_status & (uint8_t)(1u << C_TCPM_FAULT_ALL_REGS_RESET_BIT)) != 0u) {
        ctx->state = C_TCPM_STATE_TCPC_RESET_ERROR;
    } else if ((fault_status &
                (uint8_t)(1u << C_TCPM_FAULT_I2C_INTERFACE_ERROR_BIT)) != 0u) {
        tcpm_enter_i2c_error(ctx);
    }
}

static bool tcpm_ensure_auto_discharge_clear(tcpm_context_t *ctx)
{
    uint8_t power_control;
    uint8_t target_control;
    uint8_t clear_mask =
        (uint8_t)(1u << C_TCPCI_POWER_CONTROL_AUTO_DISCHARGE_BIT);

    /* Look4Connection 的前置条件是 POWER_CONTROL.AutoDischargeDisconnect(B4)=0。
       严格保留汇编的读—必要时仅清 B4—写—回读确认流程：B4 原本为 0 时不产生多余写，
       B4 为 1 时保留 B0/B1/B5 等其它控制位，且回读仍为 1 必须进入故障分类。 */
    /* 若DEVICE_CAPABILITIES_1.B10=1，则TCPC实现了标准70h~71h
       VBUS_VOLTAGE。POWER_CONTROL.B6=1会禁用该监视器，所以在未连接
       配置阶段同时将B6清0；能力位为0时保留B6原值，且后续
       不会读取70h~71h。两个位仍通过同一次读改写保留其余位。 */
    if (ctx->device_cap1_decoded.vbus_measurement_alarm &&
        ctx->device_cap1_decoded.encoding_valid) {
        clear_mask |= (uint8_t)(
            1u << C_TCPCI_POWER_CONTROL_VBUS_MONITOR_DISABLE_BIT);
    }
    if (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &power_control) != TCPM_OK) {
        tcpm_classify_power_control_failure(ctx);
        return false;
    }

    target_control = (uint8_t)(power_control & (uint8_t)~clear_mask);
    if (ctx->device_cap1_decoded.vbus_measurement_alarm &&
        ctx->device_cap1_decoded.encoding_valid) {
        /* 尚未连接时没有合同窗口，关闭报警但保留电压测量用于建压确认。 */
        target_control |= (uint8_t)(1u <<
            C_TCPCI_POWER_CONTROL_VOLTAGE_ALARMS_DISABLE_BIT);
    }
    if (target_control == power_control) {
        return tcpm_vbus_protection_reset(ctx);
    }
    if (tcpc_write8(C_TCPCI_REG_POWER_CONTROL, target_control) != TCPM_OK) {
        tcpm_classify_power_control_failure(ctx);
        return false;
    }
    if (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &power_control) != TCPM_OK) {
        tcpm_classify_power_control_failure(ctx);
        return false;
    }
    if (power_control != target_control) {
        tcpm_classify_power_control_failure(ctx);
        return false;
    }

    return tcpm_vbus_protection_reset(ctx);
}

static bool tcpm_disable_sink_path_if_enabled(tcpm_context_t *ctx)
{
    /* 44h 是关闭已经打开的 Sink power path，不是每次退出连接都必须发送的
       固定命令。只有先前 55h 成功后 sink_path_enabled 才为 1；命令成功后
       再清标志，若 I2C 失败则保留为 1，允许错误恢复前仍知道通路可能开着。 */
    if (!ctx->sink_path_enabled) {
        return true;
    }
    if (tcpc_write8(C_TCPCI_REG_COMMAND,
                    C_TCPCI_CMD_DISABLE_SINK_VBUS) != TCPM_OK) {
        return false;
    }
    ctx->sink_path_enabled = false;
    return true;
}

static bool tcpm_read_fault_after_ready(tcpm_context_t *ctx)
{
    uint8_t fault_status;
    const uint8_t reset_mask =
        (uint8_t)(1u << C_TCPM_FAULT_ALL_REGS_RESET_BIT);

    /* TCPCInitializationStatus 清零后才读取锁存型 FAULT_STATUS。若 B7=1，按汇编只向 1Fh
       写 80h 做 W1C，不能把同一快照里的其它故障位一并误清；清除成功后才允许进入 CONFIG。
       返回 false 明确表示读取或 W1C 未完成，使 WAIT 调用者能够重新装载 1 ms 截止点；PROBE
       调用者则保持 PROBE，沿用原汇编下一轮重新探测的行为。 */
    if (tcpc_read8(C_TCPCI_REG_FAULT_STATUS, &fault_status) != TCPM_OK) {
        return false;
    }
    ctx->fault_status = fault_status;
    if ((fault_status & reset_mask) != 0u) {
        if (tcpc_fault_status_w1c(reset_mask) != TCPM_OK) {
            return false;
        }
        ctx->fault_status &= (uint8_t)~reset_mask;
    }

    ctx->state = C_TCPM_STATE_CONFIG;
    return true;
}

static void tcpm_state_init(tcpm_context_t *ctx)
{
    /* 原 tcpm_state_init 首先建立 TCPC I2C GPIO/控制器，再清运行时寄存器并转 PROBE_TCPC。
       C 传输层显式返回状态；初始化失败时锁存 I2C_ERROR，避免在未配置的总线上继续探测。 */
    if (tcpm_i2c_init() != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    if (!tcpm_vbus_protection_reset(ctx)) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    tcpm_clear_context_for_init(ctx);
    ctx->state = C_TCPM_STATE_PROBE_TCPC;
}

static void tcpm_state_i2c_error_recovery(tcpm_context_t *ctx)
{
    uint8_t power_control;
    uint8_t recovered_power_status;
    uint8_t updated_power_control;
    bool source_active;
    bool sink_active;

    /* I2C_ERROR 不是永久死锁：底层已对 BERR/ARLO、超时或忙状态执行 STOP、
       外设复位和引脚复用恢复；本状态机再以 10 ms 间隔尝试重新初始化控制器。
       这样既给 TCPC 和上拉总线留出恢复时间，也避免在故障期间每轮主循环都访问 I2C。 */
    if (!tcpm_deadline_expired(ctx->now_ms, ctx->deadline_ms)) {
        return;
    }
    if (tcpm_i2c_init() != TCPM_OK) {
        ctx->deadline_ms = ctx->now_ms + C_TCPM_I2C_RECOVERY_RETRY_MS;
        return;
    }

    /* MCU的I2C外设恢复成功不等于旧电源路径已经关闭。必须先读取TCPC真实
       POWER_STATUS；读取失败继续10ms退避，不能清掉软件中的旧连接事实。 */
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS,
                   &recovered_power_status) != TCPM_OK) {
        ctx->deadline_ms = ctx->now_ms + C_TCPM_I2C_RECOVERY_RETRY_MS;
        return;
    }
    ctx->power_status = recovered_power_status;
    /* 在清空软件能力/合同缓存之前撤销TCPC内仍可能保留的高压报警和门限。 */
    if (!tcpm_vbus_protection_reset(ctx)) {
        ctx->deadline_ms = ctx->now_ms + C_TCPM_I2C_RECOVERY_RETRY_MS;
        return;
    }
    source_active = ctx->i2c_recovery_source_cleanup ||
        ((recovered_power_status &
          (uint8_t)(1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT)) != 0u) ||
        ((!ctx->cc_result_sink && (ctx->attached || ctx->cc_connected)) &&
         ((recovered_power_status &
           (uint8_t)(1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT)) != 0u));
    sink_active = ctx->i2c_recovery_sink_cleanup ||
        ((recovered_power_status &
          (uint8_t)(1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT)) != 0u) ||
        ctx->sink_path_enabled;

    if (source_active || sink_active) {
        /* 发生总线故障前可能已打开Source或Sink MOS。先停止PD接收，再分别
           请求关闭真实仍活动的路径；两位异常同时为1时两条命令都要执行。 */
        if ((tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT, 0u) != TCPM_OK) ||
            (source_active &&
             (tcpc_write8(C_TCPCI_REG_COMMAND,
                          C_TCPCI_CMD_DISABLE_SRC_VBUS) != TCPM_OK)) ||
            (sink_active &&
             (tcpc_write8(C_TCPCI_REG_COMMAND,
                          C_TCPCI_CMD_DISABLE_SINK_VBUS) != TCPM_OK)) ||
            (tcpc_read8(C_TCPCI_REG_POWER_CONTROL,
                        &power_control) != TCPM_OK)) {
            ctx->deadline_ms = ctx->now_ms + C_TCPM_I2C_RECOVERY_RETRY_MS;
            return;
        }

        /* Source关断期间保留/开启AutoDischargeDisconnect，并关闭VCONN。
           读改写保留其余板级位，不能用固定10h覆盖POWER_CONTROL。 */
        updated_power_control =
            (uint8_t)((power_control |
                       (uint8_t)(1u <<
                                 C_TCPCI_POWER_CONTROL_AUTO_DISCHARGE_BIT)) &
                      (uint8_t)~(uint8_t)(1u <<
                                          C_TCPCI_POWER_CONTROL_ENABLE_VCONN_BIT));
        if ((updated_power_control != power_control) &&
            (tcpc_write8(C_TCPCI_REG_POWER_CONTROL,
                         updated_power_control) != TCPM_OK)) {
            ctx->deadline_ms = ctx->now_ms + C_TCPM_I2C_RECOVERY_RETRY_MS;
            return;
        }

        ctx->i2c_recovery_source_cleanup = source_active;
        ctx->i2c_recovery_sink_cleanup = sink_active;
        ctx->source_discharge_deadline_ms =
            ctx->now_ms + C_TCPM_SOURCE_DISCHARGE_TIMEOUT_MS;
        ctx->source_discharge_poll_deadline_ms = ctx->now_ms;
        ctx->state = C_TCPM_STATE_I2C_RECOVERY_DISCHARGE;
        return;
    }

    /* 没有残留活动MOS后才丢弃旧会话，从PROBE开始完整读取能力并重新配置。 */
    tcpm_clear_context_for_init(ctx);
    ctx->state = C_TCPM_STATE_PROBE_TCPC;
}

static void tcpm_state_i2c_recovery_discharge(tcpm_context_t *ctx)
{
    uint8_t active_mask;

    if (!tcpm_deadline_expired(ctx->now_ms,
                               ctx->source_discharge_poll_deadline_ms)) {
        return;
    }
    ctx->source_discharge_poll_deadline_ms =
        ctx->now_ms + C_TCPM_SOURCE_DISCHARGE_VSAFE0V_POLL_MS;

    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS,
                   &ctx->power_status) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }

    active_mask = 0u;
    if (ctx->i2c_recovery_source_cleanup) {
        active_mask |=
            (uint8_t)((1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT) |
                      (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT));
    }
    if (ctx->i2c_recovery_sink_cleanup) {
        active_mask |=
            (uint8_t)(1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT);
    }
    if ((ctx->power_status & active_mask) != 0u) {
        if (tcpm_deadline_expired(ctx->now_ms,
                                  ctx->source_discharge_deadline_ms)) {
            /* 电源路径仍活动时绝不写65h/99h。回到限速I2C恢复入口重新发关断
               命令；硬件故障消失后才能完成重新寻找连接。 */
            tcpm_enter_i2c_error(ctx);
        }
        return;
    }

    if (ctx->i2c_recovery_source_cleanup) {
        if (tcpc_read8(C_TCPCI_REG_EXTENDED_STATUS,
                       &ctx->extended_status) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
            return;
        }
        if ((ctx->extended_status &
             (uint8_t)(1u << C_TCPCI_EXTENDED_STATUS_VSAFE0V_BIT)) == 0u) {
            if (tcpm_deadline_expired(ctx->now_ms,
                                      ctx->source_discharge_deadline_ms)) {
                tcpm_enter_i2c_error(ctx);
            }
            return;
        }
    }

    /* Source已到vSafe0V，或Sink输入MOS已经关闭。现在才清空旧会话并重探测。 */
    tcpm_clear_context_for_init(ctx);
    ctx->state = C_TCPM_STATE_PROBE_TCPC;
}

static void tcpm_state_probe_tcpc(tcpm_context_t *ctx)
{
    uint8_t power_status;
    const uint8_t init_mask =
        (uint8_t)(1u << C_TCPM_POWER_STATUS_TCPC_INIT_BIT);

    /* PROBE_TCPC 先读 POWER_STATUS：成功 ACK 即记录 TCPC 存在。B6=1 表示芯片内部初始化
       尚未完成，切入 WAIT_TCPC_INIT 并从当前 now_ms 建立精确的下一毫秒截止点；B6=0 时
       立即执行复位故障检查，不提前读取任何身份或能力寄存器。 */
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &power_status) != TCPM_OK) {
        /* I2C控制器初始化成功不代表TCPC已经响应。若探测失败仍停在本状态，
           主循环会无间隔重复读取1Eh；统一进入10ms退避。 */
        tcpm_enter_i2c_error(ctx);
        return;
    }
    ctx->power_status = power_status;
    if ((power_status & init_mask) != 0u) {
        ctx->deadline_ms = ctx->now_ms + C_TCPM_INIT_POLL_MS;
        ctx->tcpc_init_timeout_deadline_ms =
            ctx->now_ms + C_TCPM_TCPC_INIT_TIMEOUT_MS;
        ctx->state = C_TCPM_STATE_WAIT_TCPC_INIT;
        return;
    }

    if (!tcpm_read_fault_after_ready(ctx)) {
        tcpm_enter_i2c_error(ctx);
    }
}

static void tcpm_state_wait_tcpc_init(tcpm_context_t *ctx)
{
    uint8_t power_status;
    const uint8_t init_mask =
        (uint8_t)(1u << C_TCPM_POWER_STATUS_TCPC_INIT_BIT);

    /* 替代汇编 b_tcpm_init_poll_due 的非阻塞 1 ms 门控：未到 deadline 不触发 I2C；
       到期后只读一次 POWER_STATUS。TCPC 仍忙或本次总线失败时把 deadline 后移 1 ms，
       防止主循环紧密轮询；B6 清零后沿用同一 FAULT_STATUS/W1C 检查路径，若该读取或
       B7 W1C 失败也必须重新装载 1 ms 截止点，不能在同一毫秒反复访问 1Fh。 */
    if (!tcpm_deadline_expired(ctx->now_ms, ctx->deadline_ms)) {
        return;
    }
    if (tcpm_deadline_expired(ctx->now_ms,
                              ctx->tcpc_init_timeout_deadline_ms)) {
        /* B6持续1秒说明TCPC内部初始化没有结束。停止1ms轮询，退避后重新
           初始化I2C并重新探测，避免永远到不了65h/99h。 */
        tcpm_enter_i2c_error(ctx);
        return;
    }
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &power_status) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    ctx->power_status = power_status;
    if ((power_status & init_mask) != 0u) {
        ctx->deadline_ms = ctx->now_ms + C_TCPM_INIT_POLL_MS;
        return;
    }

    if (!tcpm_read_fault_after_ready(ctx)) {
        tcpm_enter_i2c_error(ctx);
    }
}

static void tcpm_state_config(tcpm_context_t *ctx)
{
    /* 统一配置TCPCI掩码、DRP角色和保护性放电状态。这里任一I2C事务失败都不应
       宣布初始化完成；统一进入I2C_ERROR并至少退避10ms后重新探测。 */
    /* CONFIG的事务顺序是可观察的硬件契约。先读取并保存ID、版本和能力；
       DRP与Rp 3.0A能力通过后直接读改写标准ALERT_MASK（旧值OR 0E7Fh），
       再配置POWER_STATUS_MASK=1Fh（包含VCONNPresent）、按能力生成FAULT_STATUS_MASK、
       TCPC_CONTROL=00h。任一事务失败都禁止进入POLL。 */
    if (!tcpm_read_identity_and_capabilities(ctx)) {
        /* CONFIG 中的身份/能力读取同样是 I2C 事务。若 NACK、超时或总线错误
           后只 return，主循环下一轮会立刻从头重读全部寄存器并打满 I2C 总线。
           统一进入既有 I2C_ERROR，等待 10 ms 后再重新初始化 I2C 与 TCPC。 */
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }
    if (!tcpm_capability_supports_project_drp(ctx)) {
        ctx->deadline_ms = ctx->now_ms + C_TCPM_CAPABILITY_RETRY_MS;
        ctx->state = C_TCPM_STATE_CAP_UNSUPPORTED;
        return;
    }
    if (!tcpm_apply_runtime_masks(ctx) ||
        (tcpc_write8(C_TCPCI_REG_TCPC_CONTROL, 0x00u) != TCPM_OK)) {
        /* 标准掩码或TCPC_CONTROL任一步读取/写入失败时，不能停留在CONFIG
           满速重试；统一10ms非阻塞退避后重新初始化。 */
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }

    /* ROLE_CONTROL之前必须完成POWER_CONTROL的保护性读改写与回读。
       当前C_TCPM_UNATTACHED_ROLE_CONTROL的实际值为65h：DRP=1，
       RpValue=3A，CC1/CC2按DRP连接搜索规则配置。随后写Look4Connection=99h，
       TCPC可寻找外部Source或Sink。先前SNK-only的0Ah仍在tcpm_defs.h的
       禁用分支保留；VBUS检测继续留到CC去抖并确认本端为Sink后用33h开启。 */
    if (!tcpm_ensure_auto_discharge_clear(ctx)) {
        /* POWER_CONTROL失败已由内部分类；新增72h失败尚未改变state，
           必须补入10ms退避，不能让CONFIG满速重复整套初始化。 */
        if (ctx->state == C_TCPM_STATE_CONFIG) {
            tcpm_enter_i2c_error(ctx);
        }
        return;
    }
    if ((tcpc_write8(C_TCPCI_REG_ROLE_CONTROL,
                     C_TCPM_UNATTACHED_ROLE_CONTROL) != TCPM_OK) ||
        (tcpc_write8(C_TCPCI_REG_COMMAND,
                     C_TCPCI_CMD_LOOK4CONNECTION) != TCPM_OK)) {
        /* 最终角色或 Look4Connection 提交失败同样交给统一退避恢复，不能让
           CONFIG 状态每一轮重复写 1Ah/23h。 */
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }

    /* 只有能力、POWER_CONTROL 回读以及全部配置写均成功，才提交 POLL 状态。 */
    ctx->state = C_TCPM_STATE_POLL;
}

__attribute__((noinline))
void tcpm_schedule_i2c_recovery(tcpm_context_t *ctx)
{
    /* 多个状态原来重复这两条赋值。保留独立函数可让Flash只存一份机器码；
       noinline只是禁止编译器把它重新复制到每个调用点，不改变执行条件。
       此处不读写TCPC，也不清RX/TX、合同或连接标志；原调用点仍决定何时返回。 */
    ctx->deadline_ms = ctx->now_ms + C_TCPM_I2C_RECOVERY_RETRY_MS;
    ctx->state = C_TCPM_STATE_I2C_ERROR;
}

__attribute__((noinline))
void tcpm_enter_i2c_error(tcpm_context_t *ctx)
{
    /* 所有已经确认的TCPC事务失败统一从前台退避恢复。不能只重新锁存
       alert_pending：若10h本身仍可读、但后续状态寄存器或W1C持续失败，
       每轮重读10h会把入口失败计数清零，最终形成永不退出的I2C循环。 */
    ctx->alert_pending = false;
    tcpm_schedule_i2c_recovery(ctx);
}

static bool tcpm_clear_alert_bits(tcpm_context_t *ctx, uint16_t clear_mask)
{
    /* ALERT=10h 是 16 位 W1C；调用点必须先完成对应状态寄存器读取和策略更新，
       本辅助函数才写入精确位掩码。调用方没有来自ALERT快照的位时，直接成功
       返回，不能向10h写入0000h制造没有意义的I2C事务。W1C失败表示总线状态
       已经不可信，统一进入10ms退避恢复，不能在下一轮满速重读同一告警。 */
    if (clear_mask == 0u) {
        return true;
    }
    if (tcpc_alert_w1c(clear_mask) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return false;
    }
    ctx->alert &= (uint16_t)~clear_mask;
    return true;
}

static bool tcpm_clear_unhandled_alert_bits(tcpm_context_t *ctx)
{
    uint16_t unhandled_mask;

    /* ALERT 快照中 B0..B6、B9..B11 都已有专门分支：例如 ReceiveSOP 必须先
       完整读取 30h，Fault 必须先读取 1Fh。因此兜底绝不能清这些仍可能等待
       后续处理的标准位。本函数只清没有实现分支的位；B7/B8和B13已有专用处理，
       防止 TCPC 默认放通或厂商扩展位意外置位后使 Alert# 长期为低。

       clear_mask仅来自本轮已读取的ctx->alert快照；tcpm_clear_alert_bits()
       写入失败会转入I2C_ERROR并保留旧上下文，由恢复入口安全重建TCPC。 */
    unhandled_mask = (uint16_t)(ctx->alert &
        (uint16_t)~(C_TCPM_INIT_ALERT_MASK | C_TCPCI_ALERT_EXTENDED_STATUS |
                    C_TCPM_ALERT_MASK_DISABLED_VBUS_ALARMS));
    if (unhandled_mask == 0u) {
        return true;
    }

    return tcpm_clear_alert_bits(ctx, unhandled_mask);
}

static void tcpm_note_alert_read_failure(tcpm_context_t *ctx)
{
    /* 所有普通状态都会优先执行“alert_pending -> 处理ALERT -> return”。若10h
       连续读取失败，旧代码每轮都会重新置位alert_pending，从而让本应到期的
       VBUS/PD/放电安全定时器永远得不到执行机会。

       这里仅统计“读取ALERT(10h)本身失败”：一次成功读取即可证明最关键的告警
       入口已恢复，计数会在调用点清零；连续三次失败则清除本地抢占标志并切换到
       现有I2C_ERROR状态。该状态以10ms退避重初始化I2C和TCPC配置，不会在故障
       总线上满速重复访问。 */
    if (ctx->alert_i2c_failure_count < C_TCPM_ALERT_I2C_FAILURE_LIMIT) {
        ++ctx->alert_i2c_failure_count;
    }
    if (ctx->alert_i2c_failure_count < C_TCPM_ALERT_I2C_FAILURE_LIMIT) {
        return;
    }

    ctx->alert_pending = false;
    tcpm_schedule_i2c_recovery(ctx);
}

static bool tcpm_enable_auto_discharge_keep_power_control(void)
{
    uint8_t power_control;
    const uint8_t auto_discharge_mask =
        (uint8_t)(1u << C_TCPCI_POWER_CONTROL_AUTO_DISCHARGE_BIT);

    /* POWER_CONTROL 不能为了置 B4 而直接写固定 10h。TCPC 复位后的 B5/B6
       可能已按板级策略用于 VBUS 检测、监测或报警；固定写 10h 会把这些位
       清零，等价于在运行时悄悄改变原有电压监测配置。

       因此先读取 1Ch，只在 B4=0 时把 AutoDischargeDisconnect 置 1，再把
       原值的其他所有位原样写回。若 B4 原本已是 1，则不产生多余 I2C 写操作。 */
    if (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &power_control) != TCPM_OK) {
        return false;
    }
    if ((power_control & auto_discharge_mask) != 0u) {
        return true;
    }

    power_control |= auto_discharge_mask;
    return tcpc_write8(C_TCPCI_REG_POWER_CONTROL, power_control) == TCPM_OK;
}

static bool tcpm_write_final_cc_role(tcpm_context_t *ctx)
{
    uint8_t role_control;
    uint8_t tcpc_control;

    /* tCCDebounce 二次确认通过后先退出 DRP：Sink 仅在有效 CC 保留 Rd，Source
       仅在有效 CC 保留 Rp 3.0 A，未使用的另一根 CC 写 Open。随后才写
       TCPC_CONTROL.PlugOrientation，保持汇编 ROLE_CONTROL→TCPC_CONTROL 顺序。 */
    if (ctx->cc_result_sink) {
        role_control = ctx->cc_orientation_cc2 ? C_TCPCI_ROLE_SNK_CC2_RD
                                               : C_TCPCI_ROLE_SNK_CC1_RD;
    } else {
        role_control = ctx->cc_orientation_cc2 ? C_TCPCI_ROLE_SRC_CC2_RP_3A
                                               : C_TCPCI_ROLE_SRC_CC1_RP_3A;
    }
    tcpc_control = ctx->cc_orientation_cc2
                       ? (uint8_t)(1u << C_TCPCI_TCPC_CONTROL_PLUG_ORIENTATION_BIT)
                       : 0u;

    return ((tcpc_write8(C_TCPCI_REG_ROLE_CONTROL, role_control) == TCPM_OK) &&
            (tcpc_write8(C_TCPCI_REG_TCPC_CONTROL, tcpc_control) == TCPM_OK));
}

static bool tcpm_source_cable_requests_vconn(const tcpm_context_t *ctx)
{
    if (ctx->cc_result_sink ||
        !ctx->device_cap1_decoded.source_vconn ||
        !ctx->device_cap1_decoded.encoding_valid) {
        return false;
    }

    /* PlugOrientation指向承载USB-PD通信的有效CC。只有另一根非活动CC明确
       检测为Ra时才输出VCONN：CC1为有效Rd时检查CC2=Ra；CC2为有效Rd时
       检查CC1=Ra。普通Open线缆和初始Sink都保持VCONN关闭。 */
    return ctx->cc_orientation_cc2
               ? ((ctx->cc_status & C_TCPM_CC1_STATE_MASK) ==
                  C_TCPM_CC1_SRC_RA)
               : ((ctx->cc_status & C_TCPM_CC2_STATE_MASK) ==
                  C_TCPM_CC2_SRC_RA);
}

static bool tcpm_configure_vconn_for_attached_cc(tcpm_context_t *ctx)
{
    uint8_t power_control;
    uint8_t target_power_control;
    bool vconn_was_enabled;
    const uint8_t vconn_mask =
        (uint8_t)(1u << C_TCPCI_POWER_CONTROL_ENABLE_VCONN_BIT);

    if (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &power_control) != TCPM_OK) {
        return false;
    }

    vconn_was_enabled =
        ((power_control & vconn_mask) != 0u) && ctx->vconn_source;
    target_power_control = power_control;
    if (tcpm_source_cable_requests_vconn(ctx)) {
        target_power_control |= vconn_mask;
    } else {
        target_power_control &= (uint8_t)~vconn_mask;
    }

    /* 采用读改写保护B1~B7；目标值已经存在时不制造多余写事务。开启后的
       物理成功条件不是I2C ACK，而是后续POWER_STATUS.VCONNPresent=1。 */
    if ((target_power_control != power_control) &&
        (tcpc_write8(C_TCPCI_REG_POWER_CONTROL,
                     target_power_control) != TCPM_OK)) {
        return false;
    }
    ctx->vconn_source = (target_power_control & vconn_mask) != 0u;
    if (ctx->vconn_source) {
        /* USB Type-C允许电子标记在VCONN施加后最多使用50 ms进入SOP'可通信
           状态。无论本次是刚写B0，还是重新初始化时发现TCPC的B0已经为1，
           都从当前确认点保守地等待完整tVCONNStable，避免过早发送被误判为
           “线缆不支持PD”。普通Alert和SOP供电协商在等待期间照常运行。 */
        if (!vconn_was_enabled) {
            ctx->vconn_stable_deadline_ms =
                ctx->now_ms + C_TCPM_VCONN_STABLE_MS;
        }
    } else {
        ctx->vconn_stable_deadline_ms = ctx->now_ms;
    }
    return true;
}

static bool tcpm_write_message_delivery_by_role(tcpm_context_t *ctx)
{
    uint8_t message_header;

    /* AutoDischarge和VBUS path均确认后才配置GoodCRC身份。新连接默认PD3.0，
       Source/DFP写0Dh、Sink/UFP写04h；若后续收到PD2.0消息，接收层会同步
       降级此寄存器。紧接着RECEIVE_DETECT=21h，先开放SOP与Hard Reset；
       后续只有在VCONN与显式合同均确认且tVCONNStable到期后，线缆发现步骤
       才通过读改写追加SOP'，不会在初始供电尚未稳定时提前开放。 */
    /* 首次 Type-C 附着尚未发生 DR_Swap，因此使用工程默认配对：Source/DFP、
       Sink/UFP。PR_Swap 之后不会再次调用本初始化选择来覆盖数据角色。 */
    ctx->pd_data_role_dfp = !ctx->cc_result_sink;
    ctx->pd_data_role_initialized = true;
    message_header = tcpm_pd_message_header_info(ctx);
    if ((tcpc_write8(C_TCPCI_REG_MESSAGE_HEADER_INFO, message_header) !=
         TCPM_OK) ||
        (tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT,
                     C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET) != TCPM_OK)) {
        return false;
    }

    /* 此时新的角色、GoodCRC身份和SOP/Hard Reset接收已经齐备，可以继续
       进入当前连接对应的PD策略流程。 */
    return true;
}

static bool tcpm_restart_look4connection(tcpm_context_t *ctx)
{
    /* 假连接、VBUS超时或完成放电后，必须先以保护性读改写确认
       POWER_CONTROL.B4=0，再恢复未连接端口模式，最后发送99h。
       当前未连接模式已恢复为DRP的65h；初始化和所有恢复入口共用同一个
       宏，避免某条断开路径意外继续使用先前SNK-only的0Ah。 */
    /* 重新开始检测前，端口已经不属于任何已锁定连接。先关闭VCONN并清除
       自动断开放电，再执行65h/99h，防止未使用CC线上残留VCONN。 */
    if (!tcpm_disable_vconn_keep_auto_discharge(ctx) ||
        !tcpm_ensure_auto_discharge_clear(ctx)) {
        return false;
    }
    if ((tcpc_write8(C_TCPCI_REG_ROLE_CONTROL,
                     C_TCPM_UNATTACHED_ROLE_CONTROL) !=
         TCPM_OK) ||
        (tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_LOOK4CONNECTION) !=
         TCPM_OK)) {
        return false;
    }
    ctx->state = C_TCPM_STATE_POLL;
    return true;
}

static void tcpm_restart_look4connection_or_recover(tcpm_context_t *ctx)
{
    tcpm_state_t state_before_restart;

    /* 当前DRP的65h/99h是一次完整I2C事务链。旧代码在若干detach/假连接路径使用
       (void)忽略返回值：ROLE_CONTROL或COMMAND写失败后，下一轮会再次执行
       同一链路，形成满速重试。

       若tcpm_restart_look4connection()内部因POWER_CONTROL读改写失败已完成
       故障分类，它会改变state为POWER_CTRL_ERROR、TCPC_RESET_ERROR或I2C_ERROR；
       此处必须保留该更精确结论。只有state仍为调用前的状态时，才说明角色/99h
       的I2C事务直接失败，转入既有I2C_ERROR并装载10ms退避。 */
    state_before_restart = ctx->state;
    if (tcpm_restart_look4connection(ctx)) {
        return;
    }
    if (ctx->state != state_before_restart) {
        return;
    }

    tcpm_schedule_i2c_recovery(ctx);
}

/* Source启动失败和能力重试前电源异常共用同一关断/放电恢复顺序。 */
void tcpm_source_vbus_enable_failed(tcpm_context_t *ctx)
{
    /* POWER_STATUS 在安全上限内仍没有证明 VBUS 建立时，先用 66h 请求 TCPC
       关闭 Source path，再停止接收旧连接的 PD 报文。两笔写都完成之后才清除
       本地连接会话，防止 I2C 中途失败却把“仍需关电”的信息丢掉。

       这里最重要的变化是：不再紧接着写未连接角色和COMMAND=99h。
       66h 只是“开始关断”的命令，不是“VBUS 已经安全”的完成证明；后续必须在
       SOURCE_STARTUP_DISCHARGE 中依次看到 POWER_STATUS.B4/B2 均为 0 与
       EXTENDED_STATUS.vSafe0V=1。 */
    if ((tcpc_write8(C_TCPCI_REG_COMMAND,
                     C_TCPCI_CMD_DISABLE_SRC_VBUS) != TCPM_OK) ||
        (tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT, 0u) != TCPM_OK)) {
        /* 66h或2Fh任一笔失败时，不能留在原状态每轮满速重复关断命令。
           总线状态已经未知，转入统一10ms退避；下一轮完整初始化仍会重新
           配置TCPC。66h若已经被接受，TCPC会自行继续关断，软件不会把它
           错当作“可以立即重新开始DRP检测”。 */
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }
    tcpm_cc_clear_connection(ctx);
    ctx->source_discharge_deadline_ms =
        ctx->now_ms + C_TCPM_SOURCE_DISCHARGE_TIMEOUT_MS;
    ctx->source_discharge_poll_deadline_ms = ctx->now_ms;
    ctx->state = C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE;
}

/* 初始建压和Accept后共用同一实测判据。欠压仅在期限内等待；
   过压立即关断，读取失败按总线故障处理，不能把未知值当合格。 */
static bool tcpm_source_voltage_ready(tcpm_context_t *ctx, uint32_t deadline)
{
    uint16_t mv;
    if (!ctx->device_cap1_decoded.encoding_valid ||
        !ctx->device_cap1_decoded.vbus_measurement_alarm) {
        return true;
    }
    if (!tcpm_board_read_vbus_mv(ctx, &mv)) {
        tcpm_enter_i2c_error(ctx);
        return false;
    }
    if ((mv > C_TCPM_SOURCE_DEFAULT_5V_MAX_MV) ||
        ((mv < C_TCPM_SOURCE_DEFAULT_5V_MIN_MV) &&
         tcpm_deadline_expired(ctx->now_ms, deadline))) {
        tcpm_source_vbus_enable_failed(ctx);
        return false;
    }
    return mv >= C_TCPM_SOURCE_DEFAULT_5V_MIN_MV;
}

static bool tcpm_source_vbus_is_ready(const tcpm_context_t *ctx,
                                      uint8_t power_status)
{
    uint8_t ready_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT));

    /* 只有检测到Ra且TCPC声明VCONN能力的初始Source连接才要求B1。这样
       普通无电子标记线缆不需要VCONN，也不会因B1保持0而阻塞原有PD流程。 */
    if (ctx->vconn_source) {
        ready_mask |=
            (uint8_t)(1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT);
    }

    /* B2=VbusPresent 只代表 VBUS 已越过 TCPC 的检测阈值；同时确认 B3 和
       B4，避免把外部残留 VBUS 误当作本端 Source path 已经正常建立。 */
    return ((power_status & ready_mask) == ready_mask) &&
           ((power_status & (1u << C_TCPM_POWER_STATUS_SOURCING_NONDEFAULT_VOLTAGE_BIT)) == 0u);
}

/* Source VBUS 已由1Eh确认就绪后的共同完成动作。正常PowerStatus告警和275ms
   超时前的主动最终读取都会进入这里；区别仅在于前者必须W1C真实存在的告警，
   后者没有告警位可清，绝不能凭空写1清除 ALERT.PowerStatus。 */
static void tcpm_complete_source_vbus_ready(tcpm_context_t *ctx,
                                            bool power_status_alert_pending)
{
    /* Present不等于5V实测合格。欠压时清已读PowerStatus并每5ms补测，
       仍使用77h成功时装载的原275ms截止点，不能因新告警重新计时。 */
    if (!tcpm_source_voltage_ready(ctx, ctx->source_vbus_deadline_ms)) {
        if (ctx->state == C_TCPM_STATE_POLL) {
            ctx->source_vbus_adc_wait = true;
            ctx->source_discharge_poll_deadline_ms = ctx->now_ms + 5u;
            if (power_status_alert_pending) {
                (void)tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_POWER_STATUS);
            }
        }
        return;
    }

    /* 物理 VBUS 有效后只读改写置 POWER_CONTROL.B4，不覆盖 B5/B6 等 TCPC
       默认电压检测/报警配置；成功后才设置消息角色、开启接收。若当前由
       PowerStatus告警进入，则在提交前W1C该真实告警；若由超时最终读取进入，
       则不写ALERT，避免清掉后来刚到达的新告警。 */
    if (!tcpm_enable_auto_discharge_keep_power_control() ||
        !tcpm_write_message_delivery_by_role(ctx)) {
        /* 无论来自告警还是截止点主动确认，后续寄存器失败都必须退避。
           保留Alert#低并原地重放会形成10h成功、1Ch/2Eh失败的永久循环。 */
        ctx->source_vbus_wait = false;
        tcpm_enter_i2c_error(ctx);
        return;
    }

    if (power_status_alert_pending) {
        if (!tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_POWER_STATUS)) {
            return;
        }
    }

    ctx->power_status_from_alert = false;
    ctx->source_vbus_wait = false;
    ctx->source_vbus_adc_wait = false;
    ctx->cc_confirm_due = false;
    ctx->attached = true;
    ctx->cc_mos_allowed = true;
    /* 检测到Ra并已实际建立VCONN时，先进入非阻塞SOP'线缆发现。电子标记
       完成、NAK或有限失败回退后，PD层才发送首包5V/3A能力；普通无Ra线缆
       则保持原路径立即发送Source_Capabilities。 */
    if (tcpm_pd_begin_source_startup_cable_discovery(ctx)) {
        return;
    }

    /* POWER_STATUS 已 W1C，如果下面的发送缓冲区事务失败，就不能再依赖
       同一告警重试。转入 I2C 恢复并重新配置 TCPC，比静默地停在未发
       Source_Capabilities 的半初始化状态更安全。 */
    if (tcpm_pd_send_source_caps_5v(ctx) != TCPM_OK) {
        tcpm_schedule_i2c_recovery(ctx);
    } else {
        /* READY在这里仅是PD调度入口，显式合同仍为空。只有交给PD调度，
           首次能力发送的30ms最终TX超时才会执行；POLL没有该检查。 */
        ctx->state = C_TCPM_STATE_READY;
    }
}

static void tcpm_apply_source_vbus_alert(tcpm_context_t *ctx)
{
    if (!tcpm_source_vbus_is_ready(ctx, ctx->power_status)) {
        /* EnableVbusDetect 或 SourcingVbus 可能先变化，而带线缆/负载电容的
           VBUS 尚未充到 VbusPresent 阈值。这是正常中间状态：只确认本次
           PowerStatus 告警，保留 source_vbus_wait，等待 B2 后续变化再上报。 */
        ctx->power_status_from_alert = false;
        (void)tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_POWER_STATUS);
        return;
    }

    tcpm_complete_source_vbus_ready(ctx, true);
}

/* 截止时补读1Eh，兼顾告警丢失；只有已经确认Present但ADC欠压的短暂阶段，
   才额外按5ms调用此函数。正常建压等待和稳定连接不轮询1Eh。 */
static void tcpm_source_vbus_timeout_final_check(tcpm_context_t *ctx)
{
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK) {
        /* 最终确认的I2C读取失败时电源状态未知；不能把未知误判为18h而盲目
           写66h。进入既有I2C_ERROR恢复，10ms后重新完整初始化TCPC。 */
        ctx->source_vbus_wait = false;
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }

    if (tcpm_source_vbus_is_ready(ctx, ctx->power_status)) {
        /* 最终读取已确认1Ch：执行同一份ADC确认、消息头/接收配置和能力发布，
           但不W1C PowerStatus，因为本路径没有对应的ALERT快照。 */
        tcpm_complete_source_vbus_ready(ctx, false);
        return;
    }

    /* 最终仍为18h、08h或任何非就绪组合时，Source默认5V未能在275ms内建立。
       66h只开始关闭MOS；后续仍由SOURCE_STARTUP_DISCHARGE等待vSafe0V。 */
    if (tcpm_deadline_expired(ctx->now_ms, ctx->source_vbus_deadline_ms)) {
        tcpm_source_vbus_enable_failed(ctx);
    } else {
        /* ADC补测时Present又下降：回到告警等待，不把中间状态立即当故障。 */
        ctx->source_vbus_adc_wait = false;
    }
}

static void tcpm_handle_cc_confirm_due(tcpm_context_t *ctx)
{
    /* vSafe0V等待保留CC二次确认职责，但限速5ms，不在每个poll重读1Dh。 */
    if (ctx->source_safe0v_wait &&
        !tcpm_deadline_expired(ctx->now_ms, ctx->source_discharge_poll_deadline_ms) &&
        !tcpm_deadline_expired(ctx->now_ms, ctx->source_vbus_deadline_ms)) {
        return;
    }
    if (tcpc_read8(C_TCPCI_REG_CC_STATUS, &ctx->cc_status) != TCPM_OK) {
        /* CC二次确认失败时不能保留confirm_due并在POLL中每轮重读1Dh；统一
           进入10ms总线退避，恢复后重新从DRP检测开始，避免错误方向被半确认。 */
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }
    tcpm_cc_confirm_report(ctx);
    if (!ctx->cc_connected) {
        /* 二次快照角色或方向不一致时先清本地连接，再按B4→0Ah→99h顺序恢复
           DRP检测。confirm_due在清状态时撤销，避免假连接反复写最终角色。 */
        tcpm_cc_clear_connection(ctx);
        tcpm_restart_look4connection_or_recover(ctx);
        return;
    }
    if (!ctx->cc_result_sink) {
        /* 普通Source必须先见到vSafe0V才能开MOS；20h读数必须是当前值，
           不复用上一次连接留下的告警缓存。等待期间尚未写77h。 */
        if (!ctx->source_safe0v_wait) {
            ctx->source_safe0v_wait = true;
            ctx->source_vbus_deadline_ms =
                ctx->now_ms + C_TCPM_SOURCE_ATTACH_SAFE0V_TIMEOUT_MS;
        }
        ctx->source_discharge_poll_deadline_ms = ctx->now_ms + 5u;
        if (tcpc_read8(C_TCPCI_REG_EXTENDED_STATUS, &ctx->extended_status) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
            return;
        }
        if ((ctx->extended_status & (1u << C_TCPCI_EXTENDED_STATUS_VSAFE0V_BIT)) == 0u) {
            if (tcpm_deadline_expired(ctx->now_ms, ctx->source_vbus_deadline_ms)) {
                tcpm_pd_abort_power_role_swap(ctx);
            }
            return;
        }
        ctx->source_safe0v_wait = false;
    }
    if (!tcpm_write_final_cc_role(ctx)) {
        /* 1Ah/19h任一步失败，TCPC的实际CC终端状态不可判定；不得保持
           confirm_due反复紧写，改由I2C_ERROR完成控制器恢复。 */
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }
    /* ROLE_CONTROL和PlugOrientation锁定后才决定VCONN：初始Source仅在
       非活动CC为Ra且TCPC声明能力时置B0；普通Source以及初始Sink清B0。
       任一I2C失败都不得继续33h/55h/77h，避免方向尚不可信时向CC供电。 */
    if (!tcpm_configure_vconn_for_attached_cc(ctx)) {
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }

    if (ctx->cc_result_sink) {

        /* tCCDebounce 已完成，ROLE_CONTROL 与 PlugOrientation 也已经锁定。
           Sink 现在只打开 VBUS 检测，然后进入显式 WAIT_SINK_VBUS：正常期间
           只等 ALERT.PowerStatus，不主动轮询 1Eh。外部 Source 最多有 275 ms
           建立默认 VBUS；后续 Sink MOS 建路的 100 ms 是另一个阶段。 */
        if (tcpc_write8(C_TCPCI_REG_COMMAND,
                        C_TCPCI_CMD_ENABLE_VBUS_DET) == TCPM_OK) {
            ctx->sink_vbus_wait = true;
            ctx->sink_vbus_deadline_ms =
                ctx->now_ms + C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS;
            ctx->state = C_TCPM_STATE_WAIT_SINK_VBUS;
        } else {
            /* 33h提交失败后不能保留confirm_due在下一轮重放CC配置。 */
            tcpm_enter_i2c_error(ctx);
        }
        return;
    }

    /* Source 依次发 EnableVbusDetect(33h) 和 SourceVbusDefaultVoltage(77h)。
       之后禁止每 1 ms 主动读 POWER_STATUS：TCPC 在 B2/B3/B4 改变时通过
       Alert# 上报，前台只在告警处理中读取 1Eh。这样线缆和负载电容使
       VBUS 越过 VbusPresent 阈值晚于 5 ms 时，不会被误判为供电失败。 */
    if ((tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_ENABLE_VBUS_DET) !=
         TCPM_OK) ||
        (tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_SRC_VBUS_DEFAULT) !=
         TCPM_OK)) {
        /* 33h或77h的失败不允许留在confirm_due循环。尤其77h写入是否已经被
           TCPC接收无法从NACK/超时可靠判断，所以仍先尽力执行66h+2Fh关断；
           若关断事务也失败，辅助函数会进入同一个10ms I2C_ERROR。 */
        tcpm_source_vbus_enable_failed(ctx);
        return;
    }
    ctx->source_vbus_deadline_ms =
        ctx->now_ms + C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS;
    ctx->source_vbus_wait = true;
}

static bool tcpm_sink_vbus_is_present(uint8_t power_status)
{
    const uint8_t present_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT));

    return (power_status & present_mask) == present_mask;
}

static void tcpm_restart_sink_detection(tcpm_context_t *ctx)
{
    /* WAIT_SINK_VBUS 期间 PD 接收尚未开启，SinkVbus(55h) 也从未成功执行，
       因而不需要写 RECEIVE_DETECT=00h 或 DisableSinkVbus=44h。清除本地连接后，
       tcpm_restart_look4connection()会按顺序清AutoDischargeDisconnect、恢复
       ROLE_CONTROL=65h的DRP检测，并发送Look4Connection(99h)。 */
    tcpm_cc_clear_connection(ctx);
    tcpm_restart_look4connection_or_recover(ctx);
}

static void tcpm_sink_wait_vbus_timeout(tcpm_context_t *ctx)
{
    /* 275 ms 到期时只补读一次 POWER_STATUS(1Eh)。CC 是否仍连接由等待期间的
       CC_STATUS Alert 持续维护，不在截止点额外制造 1Dh 事务。典型无 VBUS
       返回值为 08h：DetectionEnabled=1、VbusPresent=0、SinkingVbus=0。 */
    if (!ctx->cc_connected || !ctx->cc_result_sink) {
        tcpm_restart_sink_detection(ctx);
        return;
    }
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK) {
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }

    if (!tcpm_sink_vbus_is_present(ctx->power_status)) {
        /* CC 仍为 Sink，但外部 Source 在 275 ms 内没有把 VBUS 建立到 Present
           阈值，当前连接不能进入 Attached.SNK；撤销本次锁定并重新检测。 */
        tcpm_restart_sink_detection(ctx);
        return;
    }

    /* POWER_STATUS 已证明 DetectionEnabled+VbusPresent，即使告警丢失也可以继续。
       此路径没有读到 ALERT.PowerStatus，所以不能凭空执行 W1C；直接提交一次
       SinkVbus(55h)，随后用独立的 100 ms 等待 SinkingVbus。 */
    if (tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_SINK_VBUS) != TCPM_OK) {
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }
    ctx->sink_path_enabled = true;
    ctx->sink_vbus_wait = false;
    ctx->sink_path_alert_only = false;
    ctx->sink_path_wait = true;
    ctx->sink_vbus_deadline_ms =
        ctx->now_ms + C_TCPM_SINK_VBUS_TIMEOUT_MS;
    ctx->state = C_TCPM_STATE_POLL;
}

static bool tcpm_sink_path_is_ready(uint8_t power_status)
{
    const uint8_t ready_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                  (1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT));

    return (power_status & ready_mask) == ready_mask;
}

static bool tcpm_sink_detach_power_is_ready(uint8_t power_status)
{
    /* 只要求：VBUS 检测仍开启(B3=1)、VBUS 已消失(B2=0)、Sink 通路已关(B0=0)。
       不能对整个 POWER_STATUS 精确比较 08h，因为 B1/B7 可能合法保持为 1。 */
    return (power_status & C_TCPM_POWER_STATUS_SINK_DETACH_MASK) ==
           C_TCPM_POWER_STATUS_SINK_DETACH_READY;
}

static bool tcpm_sink_vbus_loss_detected(uint8_t power_status)
{
    const uint8_t detection_and_present_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT));
    const uint8_t vbus_detection_enabled =
        (uint8_t)(1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT);

    /* “开始断开”和“断开完成”是两个不同条件：
       - 09h：B3=1、B2=0、B0=1，已经确认VBUS消失，但Sink MOS仍开启；
         此时必须立即发送DisableSinkVbus(44h)，不能等待B0自行清零。
       - 08h：B3=1、B2=0、B0=0，才表示44h后的硬件关断已经完成。

       本函数只判断前一个“VBUS丢失”条件，故意不检查B0；B1 VCONNPresent、
       B7 DebugAccessoryConnected等合法附加位同样不参与比较。检测本身未开启
       时不能依据B2=0判断物理电压，因此还要求B3保持为1。 */
    return (power_status & detection_and_present_mask) ==
           vbus_detection_enabled;
}

static void tcpm_apply_cached_sink_path_status(tcpm_context_t *ctx)
{
    if (!tcpm_sink_path_is_ready(ctx->power_status)) {
        /* SinkVbus 已发但 1Eh 尚未到典型 0Dh 时，不允许打开自动放电或宣告
           attached。先 W1C 已读取的 PowerStatus，再进入“只等下一次 Alert”模式，
           防止前台在同一未就绪快照上高速重复轮询。 */
        ctx->sink_path_alert_only = true;
        ctx->power_status_from_alert = false;
        (void)tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_POWER_STATUS);
        return;
    }

    /* 只有 DetectionEnabled+SinkingVbus+VBUSPresent 全部为 1 才置 B4；采用
       读改写保留 POWER_CONTROL.B5/B6。随后清已消费的 PowerStatus，按 Sink/UFP
       配置 GoodCRC，再开放 SOP/HardReset；attached 最后置位。 */
    if (!tcpm_enable_auto_discharge_keep_power_control()) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    if (!tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_POWER_STATUS)) {
        return;
    }
    if (!tcpm_write_message_delivery_by_role(ctx)) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    ctx->power_status_from_alert = false;
    ctx->sink_path_alert_only = false;
    ctx->sink_path_wait = false;
    ctx->cc_confirm_due = false;
    ctx->cc_mos_allowed = false;
    ctx->attached = true;
}

static void tcpm_check_sink_path_ready(tcpm_context_t *ctx)
{
    /* 无 Alert 且尚未进入 alert_only 时保留汇编的主动容错读取；读到的快照与
       Alert 路径统一交给同一 0Dh 校验函数，事务成功前不改变 path 状态。 */
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK) {
        /* 55h之后读1Eh失败时，不能在POLL路径每轮重读。进入10ms退避并从
           INIT恢复；由于Sink通路状态不再可信，恢复过程会重新建立连接。 */
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }
    ctx->power_status_from_alert = false;
    tcpm_apply_cached_sink_path_status(ctx);
}

static void tcpm_abort_power_wait_to_init(tcpm_context_t *ctx)
{
    bool shutdown_ok;

    /* VBUS/Hard Reset 等待超时后，旧连接状态已经不可信。先尽力停止消息接收并
       关闭当前角色确实已经打开的电源通路。任一事务失败都不能直接回INIT并
       清掉旧连接事实；必须保留上下文进入I2C_ERROR，让恢复入口读取真实
       POWER_STATUS并再次执行安全关断。 */
    shutdown_ok =
        tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT, 0u) == TCPM_OK;
    /* 此路径主动放弃旧连接并回 INIT，不是普通 Hard Reset 恢复，因此必须
       关闭无效连接上的VCONN。即使本次失败，仍继续尝试下面的VBUS关断命令。 */
    if (!tcpm_disable_vconn_keep_auto_discharge(ctx)) {
        shutdown_ok = false;
    }
    if (ctx->cc_result_sink) {
        if (!tcpm_disable_sink_path_if_enabled(ctx)) {
            shutdown_ok = false;
        }
    } else {
        if (tcpc_write8(C_TCPCI_REG_COMMAND,
                        C_TCPCI_CMD_DISABLE_SRC_VBUS) != TCPM_OK) {
            shutdown_ok = false;
        }
    }
    if (!shutdown_ok) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    tcpm_cc_clear_connection(ctx);
    ctx->state = C_TCPM_STATE_INIT;
}

static void tcpm_apply_sink_vbus_alert(tcpm_context_t *ctx)
{
    bool vbus_ready;

    vbus_ready = tcpm_sink_vbus_is_present(ctx->power_status);
    ctx->power_status_from_alert = false;
    /* 外部 VBUS 快照已经读取，必须先 W1C PowerStatus；只有 0Ch 条件成立且清除
       成功后才写 COMMAND.SinkVbus=55h，避免失败重试时重复开启 Sink MOS。 */
    if (!tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_POWER_STATUS) || !vbus_ready) {
        return;
    }
    ctx->sink_vbus_wait = false;
    /* PowerStatus 已被消费；即使下面的 55h 暂时 NACK，也必须退出显式等待状态，
       由仍为 true 的 cc_confirm_due 在 POLL 中重新确认 CC 并从 33h 开始重试。 */
    ctx->state = C_TCPM_STATE_POLL;
    if (tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_SINK_VBUS) != TCPM_OK) {
        /* PowerStatus已经W1C，且55h是否实际被TCPC接受不可判定。旧逻辑
           保留confirm_due并在下一轮重走1Dh/1Ah/33h，I2C故障时会形成满速
           重试；现统一退避10ms，随后从INIT重新配置并安全重建Sink路径。 */
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }
    ctx->sink_path_enabled = true;
    ctx->sink_path_alert_only = false;
    ctx->sink_path_wait = true;
    /* SinkVbus(55h) 已被 TCPC 接受后，给 SinkingVbus 最多 100 ms 建路时间。 */
    ctx->sink_vbus_deadline_ms =
        ctx->now_ms + C_TCPM_SINK_VBUS_TIMEOUT_MS;
}

static void tcpm_reset_pd_protocol_state(tcpm_context_t *ctx)
{
    /* ReceivedHardReset 只复位 PD 协议，不撤销已经确认的 Type-C attach、最终角色
       和 PlugOrientation。MessageID、retry、AMS、合同、RX/TX 待处理结果以及所有
       VBUS 建路等待均属于旧协议会话，必须在访问恢复电源前同步失效。 */
    ctx->source_vbus_wait = false;
    ctx->source_safe0v_wait = false;
    ctx->source_vbus_adc_wait = false;
    ctx->sink_vbus_wait = false;
    ctx->sink_path_wait = false;
    ctx->sink_path_alert_only = false;
    /* 上一次 Hard Reset 恢复可能已补发过 SinkVbus；新会话必须清除该锁存，
       否则本次恢复会跳过补发而永久等待 SinkingVbus。 */
    ctx->sink_rearm_sent = false;
    tcpm_pd_reset_protocol(ctx);
}

void tcpm_begin_hard_reset_recovery(tcpm_context_t *ctx, bool received_alert)
{
    uint8_t receive_detect;

    if (ctx == NULL) {
        return;
    }

    /* Hard Reset清除当前PD会话，之前“5V稳定5秒”的计时依据随之失效。该调用
       不直接改动电源MOS；后续仍由既有Hard Reset恢复路径安全处理。 */
    tcpm_pd_cancel_9v_upgrade(ctx);
    if (!tcpm_vbus_protection_reset(ctx)) {
        tcpm_enter_i2c_error(ctx);
        return;
    }

    /* Hard Reset 在同一 ALERT 快照中优先于 CC/Power/RX/TX。先无条件丢弃旧 PD
       会话，再读 2Fh；TCPC 按协议已自动清零时不写，异常实现仍为非零时才
       补写 00h。完成当前角色的电源恢复前置命令后就确认 ALERT.B3，
       不把它留到 vSafe5V 恢复末尾；否则 Alert# 会在电源恢复窗口内一直
       为低，既无法区分新告警，也会令统一调度重复处理同一 Hard Reset。 */
    ctx->hard_reset_received = received_alert;
    tcpm_reset_pd_protocol_state(ctx);
    if (tcpc_read8(C_TCPCI_REG_RECEIVE_DETECT, &receive_detect) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    if ((receive_detect != 0u) &&
        (tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT, 0u) != TCPM_OK)) {
        tcpm_enter_i2c_error(ctx);
        return;
    }

    /* Source先等tPSHardReset再关电；Sink先隔离输入，必须观察旧VBUS降到
       vSafe0V，才能等待新的5V。不能拿仍为20V时的VBUSPresent直接补发55h。 */
    ctx->extended_status_from_alert = false;
    ctx->hard_reset_poll_deadline_ms = ctx->now_ms;
    ctx->hard_reset_phase = ctx->cc_result_sink ?
        C_TCPM_HR_WAIT_SAFE0V : C_TCPM_HR_WAIT_OFF_DELAY;
    ctx->hard_reset_phase_deadline_ms = ctx->now_ms +
        (ctx->cc_result_sink ?
         C_TCPM_HR_SOURCE_OFF_DELAY_MS + C_TCPM_HR_SAFE0V_TIMEOUT_MS :
         C_TCPM_HR_SOURCE_OFF_DELAY_MS);
    if (ctx->cc_result_sink && !tcpm_disable_sink_path_if_enabled(ctx)) {
        tcpm_enter_i2c_error(ctx);
        return;
    }

    if (received_alert &&
        !tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_RECEIVED_HARD_RESET)) {
        /* W1C失败已统一进入I2C_ERROR；恢复入口会先检查并关闭残留电源路径，
           不能在这里重放Hard Reset前置命令并形成连续I2C循环。 */
        return;
    }
    ctx->hard_reset_received = false;
    ctx->state = C_TCPM_STATE_HARD_RESET_RECOVERY;
    /* 降压、恢复保持、升压各有截止点；2.5s总看门狗仅作最终保护。
       超时进入安全关断，而不是未确认电压就回INIT重新寻找连接。 */
    ctx->hard_reset_recovery_deadline_ms =
        ctx->now_ms + C_TCPM_HARD_RESET_RECOVERY_TIMEOUT_MS;
}

bool tcpm_disable_vconn_keep_auto_discharge(tcpm_context_t *ctx)
{
    uint8_t power_control;
    const uint8_t vconn_mask =
        (uint8_t)(1u << C_TCPCI_POWER_CONTROL_ENABLE_VCONN_BIT);

    /* 断开放电期间 POWER_CONTROL.B4 必须保持 1，TCPC 才能自动关闭/放电 VBUS；
       因此这里只读改写清 B0 EnableVCONN。B0 本来为 0 时不产生多余写事务，
       严禁用 00h 覆盖 B4。 */
    if ((ctx == NULL) ||
        (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &power_control) != TCPM_OK)) {
        return false;
    }
    if (((power_control & vconn_mask) != 0u) &&
        (tcpc_write8(C_TCPCI_REG_POWER_CONTROL,
                     power_control & (uint8_t)~vconn_mask) != TCPM_OK)) {
        return false;
    }
    ctx->vconn_source = false;
    ctx->vconn_stable_deadline_ms = ctx->now_ms;
    return true;
}

static bool tcpm_handle_sink_disconnect(tcpm_context_t *ctx, uint16_t pending,
                                        bool power_already_read,
                                        bool cc_already_read)
{
    uint16_t clear_mask;
    bool must_disable_sink_path;

    /* VbusSinkDisconnectDetected(B11) 优先于普通 CC/Power/RX：先把同一快照中
       声明有效的 POWER_STATUS、CC_STATUS 读入缓存，之后才停止旧合同。没有相应
       Alert 位时不额外读寄存器，保持原 0802h 可跳过 CC 的事务形状。 */
    if (((pending & C_TCPCI_ALERT_POWER_STATUS) != 0u) &&
        !power_already_read) {
        if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
            return false;
        }
        ctx->power_status_from_alert = true;
    }
    if (((pending & C_TCPCI_ALERT_CC_STATUS) != 0u) && !cc_already_read) {
        if (tcpc_read8(C_TCPCI_REG_CC_STATUS, &ctx->cc_status) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
            return false;
        }
    }

    /* 实际拔线常把B11/PowerStatus/CCStatus合并在同一ALERT快照。该路径会直接
       完成Sink关断并把CC告警一并W1C，不再调用普通tcpm_cc_handle_report()；
       因此只有本快照明确包含CC_STATUS、且读回CC1/CC2均Open时，必须在这里
       解除“本连接20V物理确认失败”锁定。仅VBUS掉电而CC仍连接时不清除。 */
    if (((pending & C_TCPCI_ALERT_CC_STATUS) != 0u) &&
        ((ctx->cc_status &
          (uint8_t)(C_TCPM_CC1_STATE_MASK | C_TCPM_CC2_STATE_MASK)) == 0u)) {
        ctx->sink_auto_target_voltage_fault_latched = false;
    }

    /* 通常由软件标志 sink_path_enabled 判断是否需要44h。若本次 ALERT 已带有
       POWER_STATUS，或调用方已经读取过该寄存器，且 B0=SinkingVbus 仍为1，
       则以硬件状态为准：即使软件标志意外丢失，也必须补发44h关断输入通路。 */
    must_disable_sink_path = ctx->sink_path_enabled;
    if ((power_already_read ||
         ((pending & C_TCPCI_ALERT_POWER_STATUS) != 0u)) &&
        ((ctx->power_status &
          (uint8_t)(1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT)) != 0u)) {
        must_disable_sink_path = true;
    }

    /* 先写 RECEIVE_DETECT=00h 停止 SOP/HardReset 与自动 GoodCRC；44h只在
       上面确认 Sink 通路确实可能开启时发送。66h 是 Source 命令，绝不能混用。
       软件连接状态要在关断命令成功后再清，避免丢失“通路可能仍开着”的事实。 */
    if (tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT, 0u) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return false;
    }
    if (must_disable_sink_path &&
        (tcpc_write8(C_TCPCI_REG_COMMAND,
                     C_TCPCI_CMD_DISABLE_SINK_VBUS) != TCPM_OK)) {
        tcpm_enter_i2c_error(ctx);
        return false;
    }
    if (!tcpm_disable_vconn_keep_auto_discharge(ctx)) {
        tcpm_enter_i2c_error(ctx);
        return false;
    }
    ctx->sink_path_enabled = false;
    /* MOS已关断后暂停报警，保留自动放电，恢复默认断开门限供下一次5V接入。 */
    if (!tcpm_vbus_protection_reset(ctx)) {
        tcpm_enter_i2c_error(ctx);
        return false;
    }
    tcpm_cc_clear_connection(ctx);

    clear_mask = pending &
                 (uint16_t)(C_TCPCI_ALERT_CC_STATUS |
                            C_TCPCI_ALERT_POWER_STATUS |
                            C_TCPCI_ALERT_VBUS_SINK_DISCONNECT);
    /* CC/Power 数据和关断动作完成后才一次 W1C 本快照的 B0/B1/B11；高字节只
       回写实际看到的 B11，不能无条件清掉稍后到达的新断开事件。 */
    if (!tcpm_clear_alert_bits(ctx, clear_mask)) {
        return false;
    }
    /* 正常Sink detach同样要等待自动放电和TCPC状态撤销。复用已有的1秒放电
       截止时间：期间只由新的PowerStatus Alert驱动，截止点才补读一次1Eh；
       外部倒灌或TCPC异常时不会永久停在本状态并满速轮询I2C。 */
    ctx->source_discharge_deadline_ms =
        ctx->now_ms + C_TCPM_SOURCE_DISCHARGE_TIMEOUT_MS;
    ctx->state = C_TCPM_STATE_SINK_DETACH_DISCHARGE;
    return true;
}

static void tcpm_handle_fault_alert(tcpm_context_t *ctx)
{
    uint8_t consumed_fault;
    uint8_t vbus_protection_fault_mask;
    uint8_t force_discharge_fault_mask;
    bool pr_swap_was_active;

    pr_swap_was_active = tcpm_pd_power_role_swap_active(ctx);

    if (tcpc_read8(C_TCPCI_REG_FAULT_STATUS, &ctx->fault_status) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    consumed_fault = ctx->fault_status;
    vbus_protection_fault_mask =
        (uint8_t)((1u << C_TCPM_FAULT_VCONN_OVERCURRENT_BIT) |
                  (1u << C_TCPM_FAULT_VBUS_OCP_BIT) |
                  (1u << C_TCPM_FAULT_VBUS_OVP_BIT));
    force_discharge_fault_mask =
        (uint8_t)(1u << C_TCPM_FAULT_FORCE_DISCHARGE_FAILED_BIT);

    /* B7=AllRegistersResetToDefault 表示 TCPC 已把角色、接收、掩码等全部恢复
       为默认值。此时不能像普通 W1C 故障一样只清标志，否则 C 侧仍误以为处于
       已连接/已签约状态而 TCPC 实际已失配；直接回到 INIT，重新读取能力并完整配置。 */
    if ((consumed_fault &
         (uint8_t)(1u << C_TCPM_FAULT_ALL_REGS_RESET_BIT)) != 0u) {
        tcpm_clear_context_for_init(ctx);
        ctx->state = C_TCPM_STATE_INIT;
        return;
    }

    /* FAULT_STATUS 本身也是 W1C：先读并缓存全部已置位故障，再把该快照逐位写回
       1Fh；只有内层故障锁存清除成功，才能清外层 ALERT.Fault(B9)。 */
    if (tcpc_fault_status_w1c(consumed_fault) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    ctx->fault_status = 0u;
    if (!tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_FAULT)) {
        return;
    }
    /* 原始锁存位已按“读1Fh→W1C 1Fh→W1C ALERT”消费。CAP2.B0=0时，
       B1不是本TCPC声明有效的故障，不能据此关闭VCONN或VBUS。
       从后续策略快照中排除它，连PR_Swap的通用Fault兜底也不能误用。
       同快照其它有效故障保持原来的处理，不因忽略B1而遗漏。 */
    if ((ctx->device_cap2 & C_TCPCI_DEVICE_CAP2_VCONN_OVERCURRENT_MASK) == 0u) {
        consumed_fault &= (uint8_t)~(1u << C_TCPM_FAULT_VCONN_OVERCURRENT_BIT);
    }
    if (consumed_fault == 0u) {
        return;
    }
    /* 确有有效故障才取消可选高压请求。单独的未支持位不改变当前供电策略。 */
    tcpm_pd_cancel_9v_upgrade(ctx);
    if ((consumed_fault & vbus_protection_fault_mask) != 0u) {
        /* B14/B13声明有效时，FAULT_STATUS.B3/B2分别表示VBUS OCP/OVP；
           CAP2.B0声明有效时，FAULT_STATUS.B1表示VCONN过流。
           先完成内外两层W1C，再使用统一Type-C ErrorRecovery关闭
           Receive/Sink/Source/VCONN路径并开放CC。该入口同时适用普通合同和
           PR_Swap，不允许在过流/过压后继续发PS_RDY。 */
        tcpm_pd_abort_power_role_swap(ctx);
        return;
    }
    if ((consumed_fault & force_discharge_fault_mask) != 0u) {
        /* 只有DEVICE_CAPABILITIES_1.B11=1时才会放通此位。强制放电
           失败意味着VBUS是否到达vSafe0V已不可信，因此转入
           POWER_CTRL_ERROR，由下一轮安全恢复先检查残留电源路径。 */
        ctx->state = C_TCPM_STATE_POWER_CTRL_ERROR;
        return;
    }
    if (pr_swap_was_active && (consumed_fault != 0u)) {
        /* PR_Swap正在关旧电源或开新电源时，任何TCPC硬件Fault都会使当前
           POWER_STATUS和MOS控制结果不再可信。内外两层W1C完成后立即关闭
           本端Source/Sink路径并进入Type-C ErrorRecovery，禁止清完故障后
           继续发送PS_RDY或打开相反方向电源。 */
        tcpm_pd_abort_power_role_swap(ctx);
        return;
    }
    if (((ctx->state == C_TCPM_STATE_SOURCE_DETACH_DISCHARGE) ||
         (ctx->state == C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE) ||
         (ctx->state == C_TCPM_STATE_SINK_DETACH_DISCHARGE)) &&
        ((consumed_fault &
          (uint8_t)(1u << C_TCPM_FAULT_AUTO_DISCHARGE_FAILED_BIT)) != 0u)) {
        /* Source/Sink 放电阶段 B5 都表示 tSafe0V 自动放电失败；内外两层 W1C
           已完成后进入POWER_CTRL_ERROR。本轮绝不恢复Rp/Look4Connection；下一轮
           由统一错误恢复回INIT，重新配置TCPC后再开始检测。 */
        ctx->state = C_TCPM_STATE_POWER_CTRL_ERROR;
    }
}

static void tcpm_handle_receive_alert(tcpm_context_t *ctx, uint16_t pending)
{
    const uint16_t receive_mask =
        (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                   C_TCPCI_ALERT_RX_BUFFER_OVERFLOW);

    if (!ctx->attached ||
        (ctx->state == C_TCPM_STATE_HARD_RESET_RECOVERY) ||
        (ctx->state == C_TCPM_STATE_SOURCE_DETACH_BEGIN) ||
        (ctx->state == C_TCPM_STATE_SOURCE_DETACH_DISCHARGE) ||
        (ctx->state == C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE) ||
        (ctx->state == C_TCPM_STATE_SINK_DETACH_DISCHARGE)) {
        /* 同一快照的 CC 可能已先触发物理断开；此时旧合同的 RX 不再具有策略
           意义，也不能重新置 rx_pending 阻塞放电。把“已判定为失效并丢弃”视为
           消费，只 W1C 本快照实际出现的 B2/B10，避免误清之后的新包。 */
        ctx->rx_pending = false;
        (void)tcpm_clear_alert_bits(ctx, pending & receive_mask);
        return;
    }

    /* RX 与 TX 结果同属一个 ALERT 快照时，必须先完整读取 30h；这既适用于
       主动 DR_Swap 的快速响应，也适用于 TCPC 自动 Reject 后上报的 DR_Swap。
       因此先锁存 TX 结果，待 RX 保存完成后一次性 W1C，避免清 B2 时丢失帧。 */
    if ((pending & C_TCPCI_ALERT_RECEIVE_SOP) != 0u) {
        /* Task 6 独占标准 RECEIVE_BUFFER 的动态长度读取与 Header/PDO 消费。这里
           只锁存“缓冲区待消费”，绝不在数据尚未读完时 W1C ReceiveSOP；这正是
           汇编“先完整读 30h、后清 B2/B10”的跨模块边界。 */
        ctx->rx_pending = true;
        return;
    }
    if ((pending & C_TCPCI_ALERT_RX_BUFFER_OVERFLOW) != 0u) {
        /* 单独 B10 没有可交付 SOP 数据，只消费溢出条件；汇编按 TCPCI 一次写
           B2+B10，B2 原为 0 时写 1 无副作用，并能解除持续 Alert#。 */
        (void)tcpm_clear_alert_bits(ctx, receive_mask);
    }
}

static void tcpm_handle_tx_alert(tcpm_context_t *ctx, uint16_t pending)
{
    uint8_t tx_events;

    tx_events = (uint8_t)(pending & C_TCPCI_ALERT_TX_EVENTS);
    if (tx_events == 0u) {
        return;
    }

    if (!ctx->attached ||
        (ctx->state == C_TCPM_STATE_HARD_RESET_RECOVERY) ||
        (ctx->state == C_TCPM_STATE_SOURCE_DETACH_BEGIN) ||
        (ctx->state == C_TCPM_STATE_SOURCE_DETACH_DISCHARGE) ||
        (ctx->state == C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE) ||
        (ctx->state == C_TCPM_STATE_SINK_DETACH_DISCHARGE)) {
        /* CC/Power 分支已撤销 attach 时，本快照 TX 结果属于旧合同。只清实际
           置位的结果，不把它重新交给 Task 6，防止跨 detach 污染下一次发送。 */
        ctx->tx_status = 0u;
        ctx->tx_result_pending = false;
        (void)tcpm_clear_alert_bits(ctx, tx_events);
        return;
    }

    /* DR_Swap 的 TX 结果可能和快速到达的响应共用同一个 ALERT 快照：
       0044h=TxSuccessful+ReceiveSOP，0024h=TxDiscarded+ReceiveSOP。
       RECEIVE_BUFFER 必须在清 B2 前由 Task 6 完整保存，所以这里不能提前单独
       W1C 0040h/0020h。只保存 TX 结果，等 RX 完整复制后由
       tcpm_pd_consume_receive_alert() 一次性清除 ReceiveSOP 和实际 TX 位。

       该延后规则统一适用于任何ReceiveSOP+TX结果组合快照；后续状态机仍按
       消息类型分别处理Request、Source_Capabilities、PR_Swap等事件。 */
    if ((pending & C_TCPCI_ALERT_RECEIVE_SOP) != 0u) {
        ctx->tx_status = tx_events;
        ctx->tx_result_pending = true;
        return;
    }

    /* Task 5 先把 TxFailed/TxDiscarded/TxSuccess 的完整低字节快照存入上下文，
       再精确 W1C 实际置位的结果。Task 6 可按 WAIT_REQUEST_TX/Source 状态消费
       tx_status；异常多 bit 快照也不会被压缩成“成功”。 */
    ctx->tx_status = tx_events;
    if (!tcpm_clear_alert_bits(ctx, tx_events)) {
        return;
    }
    ctx->tx_result_pending = true;
}

static void tcpm_discard_detached_tx_alert(tcpm_context_t *ctx,
                                           uint16_t pending)
{
    uint8_t tx_events;

    tx_events = (uint8_t)(pending & C_TCPCI_ALERT_TX_EVENTS);
    if (tx_events == 0u) {
        return;
    }

    /* Sink disconnect 已清除合同和发送状态；同一旧快照的 TX 结果只需 W1C，
       不能再次设置 tx_result_pending，否则 Task 6 或下一次 attach 会把旧合同的
       GoodCRC/失败结果误当成当前发送完成。 */
    ctx->tx_status = 0u;
    ctx->tx_result_pending = false;
    (void)tcpm_clear_alert_bits(ctx, tx_events);
}

static __attribute__((noinline)) void tcpm_finish_sink_disconnect_alert(
    tcpm_context_t *ctx, uint16_t pending)
{
    /* 保持原顺序：Fault → 失效 RX → 旧 TX；任一步失败立即停止收尾。 */
    if ((pending & C_TCPCI_ALERT_FAULT) != 0u) {
        tcpm_handle_fault_alert(ctx);
        if (ctx->alert_pending) {
            return;
        }
    }
    if ((pending & (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                              C_TCPCI_ALERT_RX_BUFFER_OVERFLOW)) != 0u) {
        if (!tcpm_clear_alert_bits(
                ctx, (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                                C_TCPCI_ALERT_RX_BUFFER_OVERFLOW))) {
            return;
        }
    }
    tcpm_discard_detached_tx_alert(ctx, pending);
}

void tcpm_handle_alert(tcpm_context_t *ctx)
{
    /* ALERT 是“发生了什么”的摘要。处理规则是：先读 ALERT，再读对应的详细状态
       寄存器/缓冲区，完成软件状态更新后才 W1C 清 ALERT 位。 */
    uint16_t pending;

    if ((ctx == NULL) || !ctx->alert_pending) {
        return;
    }
    /* 先消费本轮软件锁存，再读ALERT；若PB5仍低，下一轮poll会再次置位。
       不依赖下降沿/EXTI。读失败时显式恢复锁存，保证本轮事件也会重试。 */
    ctx->alert_pending = false;
    if (tcpc_read16(C_TCPCI_REG_ALERT, &pending) != TCPM_OK) {
        ctx->alert_pending = true;
        tcpm_note_alert_read_failure(ctx);
        return;
    }
    /* 只要10h本身读取成功，就说明上一轮的“入口I2C失败”已恢复；后续仍按
       原流程处理本快照的详细状态读取与W1C。 */
    ctx->alert_i2c_failure_count = 0u;

    if (pending == 0u) {
        if (tcpm_alert_line_is_asserted()) {
            if (ctx->alert_zero_while_low_count <
                C_TCPM_ALERT_ZERO_WHILE_LOW_LIMIT) {
                ++ctx->alert_zero_while_low_count;
            }
            if (ctx->alert_zero_while_low_count >=
                C_TCPM_ALERT_ZERO_WHILE_LOW_LIMIT) {
                /* 开漏Alert#保持低却没有任何锁存位，继续读10h无法推进状态。
                   退避并重新配置TCPC；若硬件仍拉低，恢复流程会继续限速处理。 */
                tcpm_enter_i2c_error(ctx);
            }
        } else {
            ctx->alert_zero_while_low_count = 0u;
        }
        return;
    }
    ctx->alert_zero_while_low_count = 0u;

    /* ALERT完整快照贯穿本轮分发，所有W1C只从这份快照选择已消费位；若
       后续事务失败，辅助函数转入I2C_ERROR。读取期间的新边沿仍由电平入口
       在恢复后重新发现，不会依赖一次性下降沿。 */
    ctx->alert = pending;
    if ((pending & C_TCPCI_ALERT_RECEIVED_HARD_RESET) != 0u) {
        tcpm_begin_hard_reset_recovery(ctx, true);
        return;
    }
    /* Fault必须先于任何CC/Power导致的开电、发能力动作。恢复/复位改变状态后
       不再把同一旧快照交给正常协议分支；未消费位保留给后续安全收尾。 */
    if ((pending & C_TCPCI_ALERT_FAULT) != 0u) {
        tcpm_state_t previous_state = ctx->state;
        tcpm_handle_fault_alert(ctx);
        if ((ctx->state != previous_state) || ctx->alert_pending) {
            return;
        }
        pending = ctx->alert; /* Fault已W1C，后续收尾不能重复消费旧B9。 */
    }
    if (ctx->state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY) {
        /* CC已Open，恢复阶段只读取详情、确认告警，不重新attach或推进旧AMS。 */
        if ((((pending & C_TCPCI_ALERT_CC_STATUS) != 0u) &&
             (tcpc_read8(C_TCPCI_REG_CC_STATUS, &ctx->cc_status) != TCPM_OK)) ||
            (((pending & C_TCPCI_ALERT_POWER_STATUS) != 0u) &&
             (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK)) ||
            (((pending & C_TCPCI_ALERT_EXTENDED_STATUS) != 0u) &&
             (tcpc_read8(C_TCPCI_REG_EXTENDED_STATUS, &ctx->extended_status) != TCPM_OK))) {
            tcpm_enter_i2c_error(ctx);
            return;
        }
        /* RX/TX属于已终止连接，在停用接收后明确丢弃，不执行成功后动作。 */
        (void)tcpm_clear_alert_bits(ctx, ctx->alert);
        return;
    }
    if (((pending & C_TCPCI_ALERT_VBUS_SINK_DISCONNECT) != 0u) &&
        (ctx->state != C_TCPM_STATE_HARD_RESET_RECOVERY) &&
        !tcpm_pd_power_role_swap_active(ctx)) {
        if (!tcpm_handle_sink_disconnect(ctx, pending, false, false)) {
            return;
        }
        tcpm_finish_sink_disconnect_alert(ctx, pending);
        return;
    }
    if ((pending & C_TCPCI_ALERT_CC_STATUS) != 0u) {
        if (tcpc_read8(C_TCPCI_REG_CC_STATUS, &ctx->cc_status) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
            return;
        }
        if (tcpm_pd_power_role_swap_active(ctx)) {
            if ((ctx->state ==
                 C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_PS_RDY_TX) &&
                (ctx->cc_status == C_TCPCI_CC_STATUS_PR_SWAP_ROLE_ERROR)) {
                /* Source->Sink交接中，本端第一个PS_RDY已交给TCPC、正在等待
                   TxSuccessful时，CC_STATUS=30h 是Rp/Rd切换后TCPC上报的
                   瞬态快照。此时该PD帧尚未由GoodCRC确认，不能因为这一份
                   快照启动普通CC attach/detach、10 ms去抖，或重新执行
                   Look4Connection。这里只保存已读的cc_status，并在下方按
                   ALERT.CC_STATUS的W1C规则清除事件；随后必须继续处理同一
                   ALERT快照中的TxSuccessful(0040h)。

                   注意：这里的“仅记录”只适用于本状态的精确30h。其他CC值
                   仍交给PR_Swap CC保护逻辑，以免真实拔线被永久忽略。 */
            } else {
                /* 交换中的其它CC变化不能直接走普通detach，因为本端和对端正在
                   交接Rp/Rd；但也不能永远忽略真正拔线。PD模块记录本次快照
                   并执行10 ms阶段去抖，持续Open才进入ErrorRecovery。 */
                tcpm_pd_note_pr_swap_cc_status(ctx);
            }
        } else if (ctx->attached && ctx->cc_result_sink &&
                   !tcpm_pd_power_role_swap_active(ctx) &&
                   ((ctx->cc_status &
                     (uint8_t)(C_TCPM_CC1_STATE_MASK |
                               C_TCPM_CC2_STATE_MASK)) == 0u)) {
            /* 本端已是 Sink 时，10h 这类“ConnectResult仍为Sink、但两根CC
               都没有有效状态”的快照是物理拔线。旧代码交给普通CC函数后只清了
               软件连接标志，遗漏了2Fh=00、44h以及等待 B0 清零的流程，因而不会
               走到65h/99h。这里直接复用完整的Sink detach路径；该函数会先关
               Sink MOS，再在SINK_DETACH_DISCHARGE状态等待POWER_STATUS变为
               B3=1、B2=0、B0=0（典型08h）后重启DRP。 */
            if (!tcpm_handle_sink_disconnect(ctx, pending, false, true)) {
                return;
            }
            return;
        } else if (ctx->state != C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE) {
            tcpm_cc_handle_report(ctx);
        }
        /* 关断等待期间即使插头仍在或重新插入，也只保存并确认 CC 快照；必须先
           完成上一轮 Source VBUS 的安全撤销，之后由新的 99h 重新开始检测。 */
        if (!tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_CC_STATUS)) {
            return;
        }
    }

    if ((pending & C_TCPCI_ALERT_POWER_STATUS) != 0u) {
        if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
            return;
        }
        ctx->power_status_from_alert = true;
        if (ctx->source_vbus_wait) {
            /* SourceVbusDefaultVoltage 后的唯一正常完成入口。即使这次只看到
               DetectionEnabled/SourcingVbus 而 VbusPresent 尚未置位，也只清本次
               告警并继续等待，不关断 Source path。 */
            tcpm_apply_source_vbus_alert(ctx);
        } else if (!ctx->sink_path_wait && ctx->attached &&
            ctx->cc_result_sink &&
            (ctx->state != C_TCPM_STATE_HARD_RESET_RECOVERY) &&
            !tcpm_pd_power_role_swap_active(ctx) &&
            tcpm_sink_vbus_loss_detected(ctx->power_status)) {
            /* 已attach的Sink看到B3=1、B2=0就已确认VBUS丢失。B0可以仍为1
               （实测09h），这正是必须发送44h关闭Sink通路的中间状态；只有
               进入SINK_DETACH_DISCHARGE后才用08h作为最终完成条件。

               Hard Reset恢复会按协议主动经历VBUS下降并自行管理44h/55h，
               PR_Swap也有独立电源交接状态机，两者都不得进入普通拔线流程。
               CC_STATUS若已在同一0003h快照中处理并W1C，ctx->alert会只剩
               尚未消费的PowerStatus位；把该剩余快照传入关断函数，可避免
               第二次写1误清读取1Dh以后才到达的新CC告警。 */
            if (!tcpm_handle_sink_disconnect(ctx, ctx->alert, true, true)) {
                return;
            }
            tcpm_finish_sink_disconnect_alert(ctx, pending);
            return;
        } else if (ctx->sink_path_wait) {
            tcpm_apply_cached_sink_path_status(ctx);
        } else if (ctx->sink_vbus_wait) {
            tcpm_apply_sink_vbus_alert(ctx);
        } else {
            /* CC 分支可能已把 Source 转入 0x15；该情况下保留本次 1Eh 快照给
               SOURCE_DETACH_BEGIN，W1C 只清 TCPC 位，不提前丢本地有效标记。 */
            if ((ctx->state != C_TCPM_STATE_SOURCE_DETACH_BEGIN) &&
                (ctx->state != C_TCPM_STATE_SOURCE_DETACH_DISCHARGE) &&
                (ctx->state != C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE) &&
                (ctx->state != C_TCPM_STATE_SINK_DETACH_DISCHARGE)) {
                ctx->power_status_from_alert = false;
            }
            if (!tcpm_clear_alert_bits(ctx, C_TCPCI_ALERT_POWER_STATUS)) {
                return;
            }
        }
    }

    if ((pending & C_TCPCI_ALERT_EXTENDED_STATUS) != 0u) {
        /* ALERT.B13不是可以直接丢弃的保留位。它表示EXTENDED_STATUS(20h)
           发生变化，必须先把详细寄存器完整保存，再W1C清2000h。这样即使
           清除后20h又发生下一次变化，新事件仍会重新置B13，不会被本轮
           “先清告警、后读详情”的旧顺序覆盖。 */
        if (tcpc_read8(C_TCPCI_REG_EXTENDED_STATUS,
                       &ctx->extended_status) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
            return;
        }
        ctx->extended_status_from_alert = true;
        if (!tcpm_clear_alert_bits(ctx,
                                   C_TCPCI_ALERT_EXTENDED_STATUS)) {
            return;
        }
    }


    if ((pending & C_TCPM_ALERT_MASK_DISABLED_VBUS_ALARMS) != 0u) {
        if (ctx->vbus_voltage_alarms_enabled) {
            bool measurement_ok;
            /* 合同外电压已由TCPC报警。即使70h读取失败也要尝试关闭电源，
               不能仅清告警后继续供电。此值保存供调试，恢复不依赖再一次越界。 */
            ctx->vbus_last_alarm_mv = 0u;
            measurement_ok = tcpm_board_read_vbus_mv(ctx, &ctx->vbus_last_alarm_mv);
            ctx->power_available = false;
            tcpm_pd_cancel_9v_upgrade(ctx);
            tcpm_pd_abort_power_role_swap(ctx);
            if (ctx->state == C_TCPM_STATE_I2C_ERROR) {
                return;
            }
            /* 电源/合同已撤销，同一快照的RX/TX不能推进旧AMS。RX缓冲区
               在此属于失效连接，连同已停用的报警一起精确清除。 */
            if (!tcpm_clear_alert_bits(ctx,
                    (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                    C_TCPCI_ALERT_RX_BUFFER_OVERFLOW | C_TCPCI_ALERT_TX_EVENTS |
                    C_TCPCI_ALERT_VBUS_SINK_DISCONNECT))) {
                return;
            }
            if (!measurement_ok) {
                tcpm_enter_i2c_error(ctx);
            }
            return;
        }
        /* 未启用合同报警时可能收到转换前的旧锁存位；不把它解释成新合同
           故障，只清本快照。转换期间B5保持1，故不会持续重新置位。 */
        if (!tcpm_clear_alert_bits(ctx, C_TCPM_ALERT_MASK_DISABLED_VBUS_ALARMS)) {
            return;
        }
    }
    if ((pending & (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                              C_TCPCI_ALERT_RX_BUFFER_OVERFLOW)) != 0u) {
        tcpm_handle_receive_alert(ctx, pending);
        if (ctx->alert_pending) {
            return;
        }
    }
    tcpm_handle_tx_alert(ctx, pending);
    if ((tcpm_pd_power_role_swap_active(ctx) ||
         (ctx->state == C_TCPM_STATE_HARD_RESET_RECOVERY)) &&
        ((pending & C_TCPCI_ALERT_VBUS_SINK_DISCONNECT) != 0u)) {
        /* Sink->Source 交换中主动写 44h 会产生预期的 B11。此时不能走物理
           detach 流程；电源状态已经由交换状态机管理，只精确清除此事件。 */
        (void)tcpm_clear_alert_bits(ctx,
                                   C_TCPCI_ALERT_VBUS_SINK_DISCONNECT);
    }

    /* 最后兜底消费本快照中没有任何状态机分支的 ALERT 位。已实现但被延后
       消费的 ReceiveSOP、Tx 结果等仍属于 C_TCPM_INIT_ALERT_MASK；B13也已在
       上方完成“读20h→W1C”，不会再作为未知高位被提前清除。 */
    (void)tcpm_clear_unhandled_alert_bits(ctx);
}

static void tcpm_source_detach_evaluate_power_status(tcpm_context_t *ctx)
{
    const uint8_t still_active_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT));

    /* 只要仍在 Sourcing 或 VBUSPresent=1 就保持 AutoDischarge B4 和0x16。
       两位均清零（典型08h）只说明 Source MOS 已关闭、VBUS 已跌破 Present
       阈值；它不是严格的 vSafe0V 完成证明。 */
    if ((ctx->power_status & still_active_mask) != 0u) {
        /* 正常拔线后的Source path若被外部倒灌维持、或TCPC没有撤销B4/B2，
           绝不能永久等待，更不能在本轮带电重启DRP。与SOURCE_STARTUP_DISCHARGE
           使用同一秒级安全上限；到期后先进入POWER_CTRL_ERROR，下一轮从INIT
           完整重配TCPC，而不是直接写Look4Connection。 */
        if (tcpm_deadline_expired(ctx->now_ms,
                                  ctx->source_discharge_deadline_ms)) {
            ctx->state = C_TCPM_STATE_POWER_CTRL_ERROR;
        }
        return;
    }
    /* 20h 没有独立 Alert。只有在 PowerStatus 已经确认“非 Source 且 VBUS
       不再 Present”后才按 5 ms 限速主动读它，避免正常放电期间每轮主循环
       形成连续 A0 20 A1 流量。 */
    if (!tcpm_deadline_expired(ctx->now_ms,
                               ctx->source_discharge_poll_deadline_ms)) {
        return;
    }
    ctx->source_discharge_poll_deadline_ms =
        ctx->now_ms + C_TCPM_SOURCE_DISCHARGE_VSAFE0V_POLL_MS;
    if (tcpc_read8(C_TCPCI_REG_EXTENDED_STATUS,
                   &ctx->extended_status) != TCPM_OK) {
        /* 对 20h 的读取失败属于总线事务故障，而非“VBUS 仍未放完”。交给
           既有 10 ms I2C_ERROR 退避恢复，不能在 0x16 中立即紧密重试。 */
        tcpm_schedule_i2c_recovery(ctx);
        return;
    }
    if ((ctx->extended_status &
         (uint8_t)(1u << C_TCPCI_EXTENDED_STATUS_VSAFE0V_BIT)) == 0u) {
        /* 新增硬件放电通路或 TCPC 自动放电仍在进行。总超时之前保持当前
           放电状态；超过1s则禁止带残余电压重新开始DRP检测。 */
        if (tcpm_deadline_expired(ctx->now_ms,
                                  ctx->source_discharge_deadline_ms)) {
            ctx->state = C_TCPM_STATE_POWER_CTRL_ERROR;
        }
        return;
    }

    /* 只有vSafe0V=1才能清本地连接并执行B4=0→0Ah→99h。这样无论实际
       放电由 TCPC 自动路径还是新增硬件通路完成，TCPM 都只依据端口安全
       电压状态推进。 */
    tcpm_cc_clear_connection(ctx);
    tcpm_restart_look4connection_or_recover(ctx);
}

/* 优先复用 PowerStatus 告警快照；无快照时只在放电总截止点补读一次。
   读失败保持原 POWER_CTRL_ERROR 出口，不能把未知电压视为安全。 */
static __attribute__((noinline)) bool tcpm_discharge_status_ready(
    tcpm_context_t *ctx)
{
    if (ctx->power_status_from_alert) {
        ctx->power_status_from_alert = false;
        return true;
    }
    if (!tcpm_deadline_expired(ctx->now_ms,
                               ctx->source_discharge_deadline_ms)) {
        return false;
    }
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK) {
        ctx->state = C_TCPM_STATE_POWER_CTRL_ERROR;
        return false;
    }
    return true;
}

static void tcpm_state_source_detach_begin(tcpm_context_t *ctx)
{
    if (ctx->alert_pending) {
        tcpm_handle_alert(ctx);
        if (ctx->state != C_TCPM_STATE_SOURCE_DETACH_BEGIN) {
            return;
        }
    }

    /* 0x15 先停止消息接收；PowerStatus Alert 已在上一轮保存时直接复用，否则
       主动读 1Eh。随后用 66h 关闭 Source path，只清 VCONN 并保留 B4，进入
       0x16 后立即评估首个快照，不强制多等一轮。 */
    if (tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT, 0u) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    if (ctx->power_status_from_alert) {
        ctx->power_status_from_alert = false;
    } else if (tcpc_read8(C_TCPCI_REG_POWER_STATUS,
                          &ctx->power_status) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }

    if ((tcpc_write8(C_TCPCI_REG_COMMAND,
                     C_TCPCI_CMD_DISABLE_SRC_VBUS) != TCPM_OK) ||
        !tcpm_disable_vconn_keep_auto_discharge(ctx) ||
        !tcpm_vbus_protection_reset(ctx)) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    /* 66h只是开始关闭Source path，不代表VBUS已经安全下降。装载绝对截止时间后
       才进入放电等待；后续状态正常情况下只等PowerStatus Alert，避免每个主循环
       都读取1Eh。 */
    ctx->source_discharge_deadline_ms =
        ctx->now_ms + C_TCPM_SOURCE_DISCHARGE_TIMEOUT_MS;
    ctx->source_discharge_poll_deadline_ms = ctx->now_ms;
    ctx->state = C_TCPM_STATE_SOURCE_DETACH_DISCHARGE;
    tcpm_source_detach_evaluate_power_status(ctx);
}

/* 三种放电等待共用告警、快照及超时入口；各自完成条件保持不变。 */
static void tcpm_state_discharge(tcpm_context_t *ctx)
{
    const uint8_t still_active_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT));

    tcpm_state_t waiting_state = ctx->state;
    if (ctx->alert_pending) {
        tcpm_handle_alert(ctx);
        if ((ctx->state != waiting_state) ||
            !tcpm_deadline_expired(ctx->now_ms, ctx->source_discharge_deadline_ms)) {
            return;
        }
        /* 无关告警即使持续成功，也不能推迟放电总超时。 */
    }
    /* 只有普通 Source 拔线已低于 Present 时，允许无新 PowerStatus 快照
       继续原 5ms vSafe0V 检查；启动放电和 Sink 拔线仍等快照或总截止点。 */
    if (((ctx->state != C_TCPM_STATE_SOURCE_DETACH_DISCHARGE) ||
         ctx->power_status_from_alert ||
         ((ctx->power_status & still_active_mask) != 0u)) &&
        !tcpm_discharge_status_ready(ctx)) {
        return;
    }
    if (ctx->state != C_TCPM_STATE_SINK_DETACH_DISCHARGE) {
        tcpm_source_detach_evaluate_power_status(ctx);
    } else if (tcpm_sink_detach_power_is_ready(ctx->power_status)) {
        /* Sink只比较B0/B2/B3；VCONN或Debug附加位不妨碍恢复。 */
        tcpm_restart_look4connection_or_recover(ctx);
    } else if (tcpm_deadline_expired(ctx->now_ms,
                                      ctx->source_discharge_deadline_ms)) {
        /* 到期仍有电压/通路残留时交安全恢复，不能带电重启DRP。 */
        ctx->state = C_TCPM_STATE_POWER_CTRL_ERROR;
    }
}

static void tcpm_state_hard_reset_recovery(tcpm_context_t *ctx)
{
    uint8_t required;
    uint16_t vbus_mv;
    bool ready;

    /* 告警在主分发入口处理后仍执行截止检查，避免无关告警令恢复无限延期。 */
    if (tcpm_deadline_expired(ctx->now_ms, ctx->hard_reset_recovery_deadline_ms)) {
        tcpm_pd_abort_power_role_swap(ctx);
        return;
    }
    if ((ctx->hard_reset_phase == C_TCPM_HR_WAIT_OFF_DELAY) ||
        (ctx->hard_reset_phase == C_TCPM_HR_SOURCE_HOLD)) {
        if (!tcpm_deadline_expired(ctx->now_ms, ctx->hard_reset_phase_deadline_ms)) {
            return;
        }
        if (ctx->hard_reset_phase == C_TCPM_HR_WAIT_OFF_DELAY) {
            if (tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_DISABLE_SRC_VBUS) != TCPM_OK) {
                tcpm_enter_i2c_error(ctx);
                return;
            }
            ctx->hard_reset_phase = C_TCPM_HR_WAIT_SAFE0V;
            ctx->hard_reset_phase_deadline_ms = ctx->now_ms + C_TCPM_HR_SAFE0V_TIMEOUT_MS;
        } else {
            /* 从vSafe0V确认起保持tSrcRecover后，才重新打开默认5V。 */
            if ((tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_ENABLE_VBUS_DET) != TCPM_OK) ||
                (tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_SRC_VBUS_DEFAULT) != TCPM_OK)) {
                tcpm_enter_i2c_error(ctx);
                return;
            }
            ctx->hard_reset_phase = C_TCPM_HR_WAIT_5V;
            ctx->hard_reset_phase_deadline_ms = ctx->now_ms + 275u;
        }
        ctx->hard_reset_poll_deadline_ms = ctx->now_ms;
        return;
    }
    if (!tcpm_deadline_expired(ctx->now_ms, ctx->hard_reset_poll_deadline_ms)) {
        return;
    }
    ctx->hard_reset_poll_deadline_ms = ctx->now_ms + C_TCPM_SOURCE_DISCHARGE_VSAFE0V_POLL_MS;
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    if (ctx->hard_reset_phase == C_TCPM_HR_WAIT_SAFE0V) {
        /* B4/B2/B0均清零才检查vSafe0V。Sink不主动给对端VBUS放电。 */
        ready = (ctx->power_status & 0x15u) == 0u;
        if (ready) {
            if (tcpc_read8(C_TCPCI_REG_EXTENDED_STATUS, &ctx->extended_status) != TCPM_OK) {
                tcpm_enter_i2c_error(ctx);
                return;
            }
            ready = (ctx->extended_status & (1u << C_TCPCI_EXTENDED_STATUS_VSAFE0V_BIT)) != 0u;
        }
        if (ready) {
            ctx->hard_reset_phase = ctx->cc_result_sink ? C_TCPM_HR_WAIT_5V : C_TCPM_HR_SOURCE_HOLD;
            ctx->hard_reset_phase_deadline_ms = ctx->now_ms +
                (ctx->cc_result_sink ? C_TCPM_HR_SINK_WAIT_ON_MS : C_TCPM_HR_SOURCE_RECOVER_MS);
            return;
        }
    } else {
        required = ctx->cc_result_sink ? 0x0Cu : 0x1Cu;
        ready = (ctx->power_status & required) == required;
        if (!ctx->cc_result_sink && (ctx->power_status & 0x20u)) {
            ready = false;
        }
        /* 有测量能力时必须实测默认5V。保留项目既有容差，不把20V残留
           或尚未升到位的Present状态当作可重新开启Sink MOS的依据。 */
        if (ready && ctx->device_cap1_decoded.encoding_valid &&
            ctx->device_cap1_decoded.vbus_measurement_alarm) {
            if (!tcpm_board_read_vbus_mv(ctx, &vbus_mv)) {
                tcpm_enter_i2c_error(ctx);
                return;
            }
            ready = (vbus_mv >= C_TCPM_SOURCE_DEFAULT_5V_MIN_MV) &&
                    (vbus_mv <= C_TCPM_SOURCE_DEFAULT_5V_MAX_MV);
        }
        if (ready && ctx->cc_result_sink && !(ctx->power_status & 1u)) {
            if (!ctx->sink_rearm_sent) {
                if (tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_SINK_VBUS) != TCPM_OK) {
                    tcpm_enter_i2c_error(ctx);
                    return;
                }
                ctx->sink_path_enabled = true;
                ctx->sink_rearm_sent = true;
                ctx->hard_reset_phase_deadline_ms = ctx->now_ms + C_TCPM_SINK_VBUS_TIMEOUT_MS;
            }
            ready = false;
        }
        if (ready) {
            ctx->sink_rearm_sent = false;
            goto power_ready;
        }
    }
    /* 截止点仍做一次最终实测；不达标才终止，不满速反复下发55h/77h。 */
    if (tcpm_deadline_expired(ctx->now_ms, ctx->hard_reset_phase_deadline_ms)) {
        tcpm_pd_abort_power_role_swap(ctx);
    }
    return;

power_ready:

    /* TCPCI 接收 Hard Reset 后部分掩码可能恢复默认值，因此先恢复本工程的掩码。
       ReceivedHardReset.B3 已在进入本状态时确认，本机主动发送 Hard Reset
       则从始至终不写 B3。配置成功后重写角色消息头并恢复 21h 接收。 */
    /* Hard Reset不再沿用旧身份查询的SinkTxNG；电源已确认恢复后才重建Rp。
       仅此恢复边界调用，普通Fault/断开放电不会因此追加Rp写入。 */
    if (!tcpm_pd_finish_partner_ams(ctx) ||
        !tcpm_apply_runtime_masks(ctx) ||
        !tcpm_write_message_delivery_by_role(ctx)) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    if (ctx->cc_result_sink) {
        ctx->state = C_TCPM_STATE_POLL;
    } else {
        /* 恢复末尾以MessageID=0重新发布Source_Capabilities。51h/50h任一
           失败都进入10ms退避，不能留在原状态紧重试或假造发送完成。 */
        if (tcpm_pd_send_source_caps_5v(ctx) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
            return;
        }
        ctx->state = C_TCPM_STATE_READY;
    }
    if (ctx->alert != 0u) {
        ctx->alert_pending = true;
    }
}

/* 每轮只推进一个已到达事件，保持 ALERT → RX → TX 的原优先级。 */
bool tcpm_handle_pending_event(
    tcpm_context_t *ctx)
{
    if (ctx->alert_pending) {
        tcpm_handle_alert(ctx);
    } else if (ctx->rx_pending) {
        tcpm_pd_handle_rx(ctx);
    } else if (ctx->tx_result_pending) {
        tcpm_pd_handle_tx_result(ctx);
    } else {
        return false;
    }
    return true;
}

static void tcpm_state_poll(tcpm_context_t *ctx)
{
    /* POLL 的调度原则：TCPC 主动上报的 ALERT 属于必须尽快处理的事件，
       Hard Reset、Fault、ReceiveSOP 和发送结果不能被 Type-C CC 去抖挡住。
       cc_debounce_active 的作用只是等待 100 ms 到期，延后一次由 TCPM 主动发起的
       CC_STATUS 二次确认读取，不是暂停整个状态机。 */
    if (ctx->source_vbus_wait) {
        /* 正常建压由PowerStatus告警推进，275ms截止时补读1Eh；仅实测欠压
           时按5ms补测。CC断开、Fault、Hard Reset仍由同一ALERT入口优先处理。 */
        if (ctx->alert_pending) {
            tcpm_handle_alert(ctx);
            if (ctx->source_vbus_wait && (ctx->state == C_TCPM_STATE_POLL) &&
                tcpm_deadline_expired(ctx->now_ms,
                                      ctx->source_vbus_deadline_ms)) {
                if (ctx->alert_pending) {
                    /* 截止时刻 ALERT 仍因I2C/W1C失败无法消费，无法安全取得
                       PowerStatus最终值；沿用原有保护性关断。 */
                    tcpm_source_vbus_enable_failed(ctx);
                } else {
                    tcpm_source_vbus_timeout_final_check(ctx);
                }
            }
        } else if (tcpm_deadline_expired(ctx->now_ms,
                                         ctx->source_vbus_deadline_ms)) {
            tcpm_source_vbus_timeout_final_check(ctx);
        } else if (ctx->source_vbus_adc_wait &&
                   tcpm_deadline_expired(ctx->now_ms, ctx->source_discharge_poll_deadline_ms)) {
            /* 只在首次实测欠压后补测，平常18h建压等待仍由告警驱动。 */
            tcpm_source_vbus_timeout_final_check(ctx);
        }
        return;
    }
    if (ctx->sink_path_wait) {
        if (ctx->alert_pending) {
            tcpm_handle_alert(ctx);
            if (ctx->sink_path_wait &&
                (ctx->state == C_TCPM_STATE_POLL) &&
                tcpm_deadline_expired(ctx->now_ms,
                                      ctx->sink_vbus_deadline_ms)) {
                /* 即使本次无关告警已成功清除，建路等待也不能越过截止点。 */
                tcpm_abort_power_wait_to_init(ctx);
            }
        } else if (tcpm_deadline_expired(ctx->now_ms,
                                         ctx->sink_vbus_deadline_ms)) {
            /* SinkVbus 已发送但 SinkingVbus 未在 100 ms 内建立。 */
            tcpm_abort_power_wait_to_init(ctx);
        } else if (!ctx->sink_path_alert_only) {
            tcpm_check_sink_path_ready(ctx);
        }
        return;
    }
    /* 先读一次当前 ALERT 快照。tcpm_handle_alert() 内部会优先检查
       ReceivedHardReset，所以去抖期间的 Hard Reset/Fault 可在本轮主循环开始处理，
       不再等待 cc_confirm_deadline_ms 到期。 */
    if (tcpm_handle_pending_event(ctx)) {
        if ((ctx->state != C_TCPM_STATE_POLL) || !ctx->source_safe0v_wait ||
            ctx->alert_pending || ctx->rx_pending || ctx->tx_result_pending ||
            !tcpm_deadline_expired(ctx->now_ms, ctx->source_vbus_deadline_ms)) {
            return;
        }
        /* 成功的无关告警不能无限推迟开电前残压等待的截止检查。 */
    }
    /* 只有所有已到达的告警及其派生 RX/TX 任务都处理完后，才进行主动
       CC 二次读取。若 100 ms 还没到，本轮什么也不做就返回主循环。 */
    if (ctx->cc_confirm_due) {
        tcpm_handle_cc_confirm_due(ctx);
        return;
    }
    if (ctx->cc_debounce_active) {
        return;
    }
}

static void tcpm_state_wait_sink_vbus(tcpm_context_t *ctx)
{
    /* WAIT_SINK_VBUS 是 tCCDebounce 后、Attached.SNK 前的独立阶段。
       Alert 优先级高于同一毫秒到期的 275 ms 定时器：如果 PowerStatus 恰好在
       截止点到达，必须先读取 10h/1Eh，而不能先宣告超时。 */
    if (ctx->alert_pending) {
        tcpm_handle_alert(ctx);
        if (ctx->state != C_TCPM_STATE_WAIT_SINK_VBUS) {
            return;
        }
        if (!ctx->sink_vbus_wait) {
            /* CC_STATUS 告警可能已经证明插头断开并清除了等待标志。 */
            tcpm_restart_sink_detection(ctx);
            return;
        }
        if (tcpm_deadline_expired(ctx->now_ms,
                                  ctx->sink_vbus_deadline_ms) &&
            ctx->alert_pending) {
            /* 截止点仍无法读/清告警说明 I2C 事务失败，交给总线恢复而非误判 VBUS。 */
            tcpm_schedule_i2c_recovery(ctx);
            return;
        }
        /* 无关告警成功W1C后仍要检查期限，不能被持续告警无限延期。 */
    }
    if (!tcpm_deadline_expired(ctx->now_ms, ctx->sink_vbus_deadline_ms)) {
        return;
    }
    tcpm_sink_wait_vbus_timeout(ctx);
}

static void tcpm_state_source_prepare_power(tcpm_context_t *ctx)
{
    uint8_t required;

    /* 对应汇编 13h SOURCE_PREPARE_POWER：任何新 ALERT、已缓存 RX 或 TX 结果
       都优先于主动读取 POWER_STATUS；只有 Accept 已收到匹配 GoodCRC、仍为
       attached Source 且 Source MOS 许可有效，才允许确认默认 5 V 并发送 PS_RDY。 */
    if (tcpm_handle_pending_event(ctx)) {
        if ((ctx->state != C_TCPM_STATE_SOURCE_PREPARE_POWER) ||
            ctx->alert_pending || ctx->rx_pending || ctx->tx_result_pending ||
            !tcpm_deadline_expired(ctx->now_ms, ctx->source_transition_deadline_ms)) {
            return;
        }
    }
    if (!ctx->source_contract_pending || !ctx->source_accept_confirmed ||
        !ctx->attached || !ctx->cc_connected || ctx->cc_result_sink ||
        !ctx->cc_mos_allowed) {
        /* 已经进入SOURCE_PREPARE_POWER却丢失任一前置条件，说明软件会话与
           TCPC真实电源状态不再一致。旧代码在这里直接return，会绕过下方
           250ms截止点；若CC告警又恰好丢失，端口将永久停在该状态。转入统一
           恢复入口，由POWER_STATUS决定是否需要66h/44h安全关断。 */
        tcpm_enter_i2c_error(ctx);
        return;
    }

    /* Accept已获GoodCRC后，至PS_RDY前的电压检查同样限速5ms；
       到期仍补读一次，不让ADC欠压变成满速1Eh/70h轮询。 */
    if (!tcpm_deadline_expired(ctx->now_ms, ctx->source_discharge_poll_deadline_ms) &&
        !tcpm_deadline_expired(ctx->now_ms, ctx->source_transition_deadline_ms)) {
        return;
    }
    ctx->source_discharge_poll_deadline_ms = ctx->now_ms + 5u;
    required =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                  (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT));
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS,
                   &ctx->power_status) != TCPM_OK) {
        /* 读失败不是“VBUS尚未到位”。若继续等到电源超时会把总线故障误判成
           电压转换失败；立即转入10ms退避并保留当前Source上下文。 */
        tcpm_enter_i2c_error(ctx);
        return;
    }
    if (((ctx->power_status & required) == required) &&
        ((ctx->power_status &
          (uint8_t)(1u <<
                    C_TCPM_POWER_STATUS_SOURCING_NONDEFAULT_VOLTAGE_BIT)) ==
         0u)) {
        if (!tcpm_source_voltage_ready(ctx, ctx->source_transition_deadline_ms)) {
            return;
        }
        /* POWER_STATUS 已确认 DetectionEnabled、Sourcing、Present 且非
           non-default；此时只记录 SOURCE_POWER_READY，显式合同仍必须等待
           PS_RDY 的 TxSuccess，不能在写 TRANSMIT 后提前提交。 */
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_SOURCE_POWER_READY;
        /* 普通SOP报头使用TCPM本地维护的MessageID。51h写入或50h写入任一步
           失败时都不会产生TxSuccess；因此不能忽略
           返回值并停在等待 PS_RDY 发送完成的状态，必须进入既有10 ms
           I2C_ERROR退避恢复。 */
        if (tcpm_pd_send_source_ps_rdy(ctx) != TCPM_OK) {
            tcpm_schedule_i2c_recovery(ctx);
        }
        return;
    }

    if (tcpm_deadline_expired(ctx->now_ms,
                              ctx->source_transition_deadline_ms)) {
        /* 汇编以 250 ms 为 Source 电源转换上限；超时复用既有安全恢复，依次
           关闭Source VBUS、停止PD接收并在确认自动放电状态后恢复DRP检测。 */
        tcpm_source_vbus_enable_failed(ctx);
    }
}

void tcpm_state_step(tcpm_context_t *ctx)
{
    /* C 的 switch 在这里充当状态分发表。不要从一个 case 直接 fall-through 到下一
       个状态；需要状态转换时写 ctx->state，然后返回，留给下一轮主循环继续。 */
    if (ctx == NULL) {
        return;
    }

    /* Hard Reset先处理告警；若仍处于恢复状态，本轮继续检查阶段/总期限。
       其他等待状态使用各自的同类入口，均不因成功的无关告警推迟超时。 */
    if (ctx->alert_pending &&
        (ctx->state == C_TCPM_STATE_HARD_RESET_RECOVERY)) {
        tcpm_handle_alert(ctx);
        if (ctx->state != C_TCPM_STATE_HARD_RESET_RECOVERY) {
            return;
        }
    }

    /* 状态值保持汇编跳转表的 00h..17h 编码；CC/VBUS 状态仍由本文件分发，
       SEND_REQUEST、合同等待、Source Accept/PS_RDY 与协议错误状态交给 tcpm_pd.c。
       CAP_UNSUPPORTED按1秒低频周期重新探测；硬件错误统一经过安全清理后恢复。 */
    switch (ctx->state) {
    case C_TCPM_STATE_INIT:
        tcpm_state_init(ctx);
        break;
    case C_TCPM_STATE_PROBE_TCPC:
        tcpm_state_probe_tcpc(ctx);
        break;
    case C_TCPM_STATE_WAIT_TCPC_INIT:
        tcpm_state_wait_tcpc_init(ctx);
        break;
    case C_TCPM_STATE_CONFIG:
        tcpm_state_config(ctx);
        break;
    case C_TCPM_STATE_POLL:
        tcpm_state_poll(ctx);
        break;
    case C_TCPM_STATE_WAIT_SINK_VBUS:
        tcpm_state_wait_sink_vbus(ctx);
        break;
    case C_TCPM_STATE_SEND_REQUEST:
    case C_TCPM_STATE_READY:
    case C_TCPM_STATE_WAIT_REQUEST_TX:
    case C_TCPM_STATE_SOURCE_CAP_UNSUPPORTED:
    case C_TCPM_STATE_REQUEST_TX_ERROR:
    case C_TCPM_STATE_WAIT_SOURCE_RESPONSE:
    case C_TCPM_STATE_WAIT_PS_RDY:
    case C_TCPM_STATE_WAIT_POWER_READY:
    case C_TCPM_STATE_PROTOCOL_ERROR:
    case C_TCPM_STATE_WAIT_SOURCE_PS_RDY_TX:
    case C_TCPM_STATE_WAIT_SINK_REQUEST_RETRY:
    case C_TCPM_STATE_WAIT_SOURCE_CAP_RETRY:
    case C_TCPM_STATE_WAIT_SOURCE_REQUEST:
    case C_TCPM_STATE_WAIT_PR_SWAP_RESPONSE_TX:
    case C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF:
    case C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_PS_RDY_TX:
    case C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON:
    case C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF:
    case C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_ON:
    case C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_PS_RDY_TX:
    case C_TCPM_STATE_PR_SWAP_WAIT_SOURCE_CAP_START:
    case C_TCPM_STATE_TYPEC_ERROR_RECOVERY:
    case C_TCPM_STATE_PR_SWAP_SNK_WAIT_SOURCE_CAP:
    case C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE:
    case C_TCPM_STATE_WAIT_DR_SWAP_RETRY:
    case C_TCPM_STATE_WAIT_DR_SWAP_ACCEPT_TX:
    case C_TCPM_STATE_WAIT_DR_SWAP_REJECT_TX:
    case C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED:
    /* 主动 Soft Reset 的发送结果、Accept 和超时都由 PD 层处理。
       两个等待状态必须转发，否则会落入 default，告警及定时器均无法推进。 */
    case C_TCPM_STATE_WAIT_SOFT_RESET_TX:
    case C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT:
    /* VCONN_Swap的收发、VCONNPresent确认、对端PS_RDY等待和有限重试全部
       属于PD策略层。这里必须逐项转发给tcpm_pd_state_step()；若只扩展枚举
       而遗漏本分发表，主循环进入这些状态后会落入default并永久不再推进。 */
    case C_TCPM_STATE_WAIT_VCONN_SWAP_ACCEPT_TX:
    case C_TCPM_STATE_VCONN_SWAP_WAIT_VCONN_ON:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_PS_RDY_TX:
    case C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_REJECT_TX:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_REQUEST_TX:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_RESPONSE:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_RETRY:
    case C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY:
        (void)tcpm_pd_state_step(ctx);
        break;
    case C_TCPM_STATE_SOURCE_PREPARE_POWER:
        tcpm_state_source_prepare_power(ctx);
        break;
    case C_TCPM_STATE_HARD_RESET_RECOVERY:
        tcpm_state_hard_reset_recovery(ctx);
        break;
    case C_TCPM_STATE_SOURCE_DETACH_BEGIN:
        tcpm_state_source_detach_begin(ctx);
        break;
    case C_TCPM_STATE_SOURCE_DETACH_DISCHARGE:
    case C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE:
    case C_TCPM_STATE_SINK_DETACH_DISCHARGE:
        tcpm_state_discharge(ctx);
        break;
    case C_TCPM_STATE_CAP_UNSUPPORTED:
        if (tcpm_deadline_expired(ctx->now_ms, ctx->deadline_ms)) {
            ctx->state = C_TCPM_STATE_INIT;
        }
        break;
    case C_TCPM_STATE_POWER_CTRL_ERROR:
    case C_TCPM_STATE_TCPC_RESET_ERROR:
        /* 这两个状态只作为“本轮不得继续使用当前TCPC配置”的安全边界，不能
           永久锁死，也不能直接回INIT丢失可能仍开启的Source/Sink路径。统一
           进入带10ms退避的恢复入口，先按真实POWER_STATUS完成关断，再重配TCPC。 */
        tcpm_enter_i2c_error(ctx);
        break;
    case C_TCPM_STATE_I2C_ERROR:
        tcpm_state_i2c_error_recovery(ctx);
        break;
    case C_TCPM_STATE_I2C_RECOVERY_DISCHARGE:
        tcpm_state_i2c_recovery_discharge(ctx);
        break;
    default:
        if (ctx->state >= C_TCPM_STATE_COUNT) {
            ctx->state = C_TCPM_STATE_INIT;
        }
        break;
    }
}

void tcpm_poll(void)
{
    /* Alert# 是 TCPC 的低有效电平信号。PB5 为低时需要锁存一次 ALERT 读取，
       但 ReceiveSOP 的 W1C 必须等到 RECEIVE_BUFFER 被完整读完。这段时间内
       Alert# 会合法地持续为低，不能每轮都重新读 ALERT，否则 rx_pending 永远
       排不到，形成“只读 10h、不读 30h”的饿饿。

       因此，已有本地 RX/TX 后续任务时，先让它完成一个有界 I2C 处理步骤；
       下一轮若 Alert# 仍低，说明还有未清或新到达的告警，再次读 ALERT。
       这样新 Hard Reset 最多只延后一个 RX/TX 处理步骤，不会被 CC 去抖延后 100 ms。 */
    if (tcpm_alert_line_is_asserted() && !g_tcpm.alert_pending &&
        !g_tcpm.rx_pending && !g_tcpm.tx_result_pending) {
        g_tcpm.alert_pending = true;
    }

    /* 时间步骤只把“去抖已到期”转换成 confirm_due；真正的 CC_STATUS 读取
       仍由上面的 POLL 优先级决定，因此同一轮新告警会先于二次 CC 读取。 */
    tcpm_cc_step(&g_tcpm);
    tcpm_state_step(&g_tcpm);
}
