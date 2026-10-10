#include "tcpm.h"

/*
 * CC（Configuration Channel）决定 Type-C 连接方向。
 * 对本 TCPM：检测到对端 Rd 表示本端应当作为 Source；检测到对端 Rp 表示本端
 * 应当作为 Sink。所有检测结果先保存，再等待 tCCDebounce 确认，防止插拔抖动。
 */

static bool tcpm_cc_is_sink_attached(uint8_t cc_status)
{
    /* Sink 结果必须同时满足 B5=0、B4=1；此时 CC1/CC2 的两位状态只要非
       SNK.Open(00b) 就表示看到了对端 Rp。与汇编相同，方向选择优先 CC1，
       只有 CC1 为 Open 时才检查 CC2。 */
    if ((cc_status & (uint8_t)(1u << C_TCPCI_CC_STATUS_LOOKING4CONNECTION_BIT)) !=
        0u) {
        return false;
    }
    if ((cc_status & (uint8_t)(1u << C_TCPCI_CC_STATUS_CONNECT_RESULT_BIT)) ==
        0u) {
        return false;
    }

    return (((cc_status & C_TCPM_CC1_STATE_MASK) != 0u) ||
            ((cc_status & C_TCPM_CC2_STATE_MASK) != 0u));
}

static void tcpm_cc_record_source(tcpm_context_t *ctx, uint8_t cc_status)
{
    ctx->cc_result_sink = false;
    ctx->pd_data_role_dfp = true;
    ctx->pd_data_role_initialized = true;
    if ((cc_status & C_TCPM_CC1_STATE_MASK) == C_TCPM_CC1_SRC_RD) {
        ctx->cc_orientation_cc2 = false;
        ctx->cc_connected = true;
    } else if ((cc_status & C_TCPM_CC2_STATE_MASK) == C_TCPM_CC2_SRC_RD) {
        ctx->cc_orientation_cc2 = true;
        ctx->cc_connected = true;
    }
}

static void tcpm_cc_record_sink(tcpm_context_t *ctx, uint8_t cc_status)
{
    ctx->cc_result_sink = true;
    ctx->pd_data_role_dfp = false;
    ctx->pd_data_role_initialized = true;
    /* Type-C 默认配对规定初始 Sink 必须是 UFP。在后续 DR_Swap 获得 Accept
       并完成角色更新之前，USB 数据通路许可必须保持关闭。这里仅维护 TCPM
       软件许可；外部 USB MUX/PHY/GPIO 的物理控制仍需板级接口。 */
    ctx->usb_data_path_enabled = false;
    if ((cc_status & C_TCPM_CC1_STATE_MASK) != 0u) {
        ctx->cc_orientation_cc2 = false;
        ctx->cc_connected = true;
    } else if ((cc_status & C_TCPM_CC2_STATE_MASK) != 0u) {
        ctx->cc_orientation_cc2 = true;
        ctx->cc_connected = true;
    }
}

bool tcpm_cc_is_source_attached(uint8_t cc_status)
{
    /* 原 tcpm_cc_check_source_cc 先拒绝 CC_STATUS.B5=Looking4Connection 和
       B4=ConnectResult(Sink)，再分别比较 B1:B0=SRC.Rd(10b) 与
       B3:B2=SRC.Rd(10b)。这里保留相同的 Source/CC1、Source/CC2 判定，
       避免把 TCPC 尚未完成 DRP 检测或本端实际为 Sink 的快照当成 Source attach。 */
    if ((cc_status & (uint8_t)(1u << C_TCPCI_CC_STATUS_LOOKING4CONNECTION_BIT)) !=
        0u) {
        return false;
    }
    if ((cc_status & (uint8_t)(1u << C_TCPCI_CC_STATUS_CONNECT_RESULT_BIT)) !=
        0u) {
        return false;
    }

    /* 普通附着只能有一根Rd，另一根允许Open/Ra。Rd/Rd是调试附件，
       本项目未实现该模式，不能按CC1优先误开普通Source路径；保留编码也拒绝。 */
    return ((((cc_status & C_TCPM_CC1_STATE_MASK) == C_TCPM_CC1_SRC_RD) &&
             ((cc_status & C_TCPM_CC2_STATE_MASK) <= C_TCPM_CC2_SRC_RA)) ||
            (((cc_status & C_TCPM_CC2_STATE_MASK) == C_TCPM_CC2_SRC_RD) &&
             ((cc_status & C_TCPM_CC1_STATE_MASK) <= C_TCPM_CC1_SRC_RA)));
}

bool tcpm_cc_confirmation_due(const tcpm_context_t *ctx)
{
    /* deadline 采用“当前时间减截止时间”的有符号比较，计数器从 0xFFFFFFFF 回绕到
       0 时仍可正常工作，初学者不要改为简单的 now >= deadline。 */
    if (ctx == NULL) {
        return false;
    }

    /* 汇编以 1 ms 计数器达到 C_TCPM_CC_DEBOUNCE_MS(100) 作为二次确认点；
       C 端保存绝对截止时刻，并沿用有符号差值比较，因此跨 32 位回绕时仍保持
       “满 100 ms 才到期”的语义，99 ms 绝不能提前读取第二次 CC_STATUS。 */
    return tcpm_deadline_expired(ctx->now_ms, ctx->cc_confirm_deadline_ms);
}

void tcpm_cc_step(tcpm_context_t *ctx)
{
    /* 该步骤不读取硬件，只把已经到期的 CC 去抖定时器转换成确认事件。实际读取
       CC_STATUS 由 ALERT 处理路径完成。 */
    if ((ctx == NULL) || ctx->cc_confirm_due ||
        !ctx->cc_debounce_active) {
        return;
    }

    /* tcpm_cc_state_machine 每个 1 ms 节拍比较 debounce 计数；到 100 ms 时
       只把 active 转成 confirm_due，不在计时路径访问 I2C。前台主状态机随后
       二次读取 CC_STATUS，避免 ISR/计时器中执行总线事务。 */
    if (tcpm_cc_confirmation_due(ctx)) {
        ctx->cc_debounce_active = false;
        ctx->cc_confirm_due = true;
    }
}

void tcpm_cc_clear_connection(tcpm_context_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    /* 对应 tcpm_cc_clear_state 的逐寄存器清零：物理断开会使本次 CC 方向、
       100 ms 确认、Source/Sink VBUS 等待以及 PD MessageID/AMS/合同缓存全部
       失效。保留 ALERT、CC_STATUS、POWER_STATUS 快照，供同一告警批次继续
       按顺序消费；不得在这里提前 W1C TCPC 寄存器。 */
    ctx->attached = false;
    ctx->cc_connected = false;
    ctx->cc_result_sink = false;
    ctx->pd_data_role_dfp = false;
    ctx->pd_data_role_initialized = false;
    ctx->cc_orientation_cc2 = false;
    /* 物理连接结束后VCONN角色也结束。所有正常调用者会先通过
       tcpm_disable_vconn_keep_auto_discharge()关闭硬件B0；这里清软件权威标志，
       防止下一次初始Sink误把上一连接当成仍由本端提供VCONN。 */
    ctx->vconn_source = false;
    ctx->vconn_stable_deadline_ms = ctx->now_ms;
    ctx->cc_debounce_active = false;
    ctx->cc_confirm_due = false;
    ctx->cc_mos_allowed = false;
    ctx->source_vbus_wait = false;
    ctx->source_safe0v_wait = false;
    ctx->source_vbus_adc_wait = false;
    ctx->sink_vbus_wait = false;
    ctx->sink_path_wait = false;
    ctx->sink_path_alert_only = false;
    ctx->cc_confirm_deadline_ms = ctx->now_ms;
    ctx->source_vbus_deadline_ms = ctx->now_ms;
    ctx->source_discharge_deadline_ms = ctx->now_ms;
    ctx->sink_vbus_deadline_ms = ctx->now_ms;
    /* 物理CC断开会终止当前PD连接。MessageID、AMS、收发状态、合同及接收
       缓冲区统一交给协议复位函数清除，下一次附着再重新配置角色和SOP接收。 */
    tcpm_pd_reset_protocol(ctx);
}

void tcpm_cc_begin_source_detach(tcpm_context_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    /* 已 attach 的 Source 只检查先前锁定的有效 CC；一旦该线不再是 SRC.Rd，
       立即撤销 attached/MOS/PD 等待，但保留 result_sink=0 和原方向直到
       SOURCE_DETACH_BEGIN 完成关 Source VBUS。完整 CC 标志要等放电完成后再清。 */
    ctx->attached = false;
    ctx->cc_connected = false;
    ctx->cc_mos_allowed = false;
    ctx->cc_debounce_active = false;
    ctx->cc_confirm_due = false;
    ctx->source_vbus_wait = false;
    ctx->source_safe0v_wait = false;
    ctx->source_vbus_adc_wait = false;
    ctx->sink_vbus_wait = false;
    ctx->sink_path_wait = false;
    ctx->cc_confirm_deadline_ms = ctx->now_ms;
    ctx->source_vbus_deadline_ms = ctx->now_ms;
    ctx->source_discharge_deadline_ms = ctx->now_ms;
    ctx->sink_vbus_deadline_ms = ctx->now_ms;
    /* 锁定的Source有效Rd已经消失，说明Type-C物理连接结束；若此前经过
       PR_Swap留下过Sink自动目标故障记录，新连接应允许重新评估。 */
    ctx->sink_auto_target_voltage_fault_latched = false;
    /* PD收发、MessageID、AMS和合同字段由协议复位函数一次性清除。 */
    tcpm_pd_reset_protocol(ctx);
    ctx->state = C_TCPM_STATE_SOURCE_DETACH_BEGIN;
}

void tcpm_cc_handle_report(tcpm_context_t *ctx)
{
    /* 收到 CC_STATUS 告警后的第一次判断：记录候选方向、方向所在 CC 引脚，并启动
       100 ms 去抖计时；确认前不能立刻打开 VBUS。 */
    bool active_line_present;
    bool candidate_was_pending;
    bool previous_connected;
    bool previous_role_is_sink;
    bool previous_orientation_cc2;

    if (ctx == NULL) {
        return;
    }

    /* Source已经执行77h、正在等待1Ch时，软件尚未把attached置1；因此不能
       依赖下方“已attached的Source”分支处理这段窗口中的CC断开。此时Source
       MOS可能已经打开，若锁定的Rd消失、角色翻转或方向切换，必须立即进入
       SOURCE_DETACH_BEGIN，由它按2Fh=00h -> 66h -> vSafe0V -> 65h/99h的
       顺序安全撤销，而不是仅清软件标志后遗留带电的非DRP端口。 */
    if (ctx->source_vbus_wait) {
        active_line_present = tcpm_cc_is_source_attached(ctx->cc_status) &&
                              (ctx->cc_orientation_cc2
                                   ? ((ctx->cc_status & C_TCPM_CC2_STATE_MASK) ==
                                      C_TCPM_CC2_SRC_RD)
                                   : ((ctx->cc_status & C_TCPM_CC1_STATE_MASK) ==
                                      C_TCPM_CC1_SRC_RD));
        if (!active_line_present) {
            tcpm_cc_begin_source_detach(ctx);
        }
        /* 建压窗口内同方向的重复CC告警只确认并W1C，不重新开始普通去抖。 */
        return;
    }

    /* Source attach 完成后禁止因非有效 CC 抖动切换方向；只核对锁定的 CC1/CC2
       是否仍为 SRC.Rd。该检查失败直接进入 0x15 SOURCE_DETACH_BEGIN。 */
    if (ctx->attached && !ctx->cc_result_sink) {
        active_line_present = ctx->cc_orientation_cc2
                                  ? ((ctx->cc_status & C_TCPM_CC2_STATE_MASK) ==
                                     C_TCPM_CC2_SRC_RD)
                                  : ((ctx->cc_status & C_TCPM_CC1_STATE_MASK) ==
                                     C_TCPM_CC1_SRC_RD);
        if (!active_line_present) {
            tcpm_cc_begin_source_detach(ctx);
        }
        return;
    }

    /* 已附着Sink同样必须保护已经锁定的CC方向。TCPC可能因Rp电平变化、
       线缆状态更新或普通CC_STATUS告警再次上报快照；只要先前锁定的有效
       CC仍非SNK.Open(00b)，这不是一次新的attach，绝不能重新调用
       tcpm_cc_record_sink()。后者会按“初始Sink/UFP”写回pd_data_role_dfp=false
       并关闭usb_data_path_enabled，进而静默撤销已经完成的DR_Swap(DFP)成果。

       此处不直接W1C：调用者tcpm_handle_alert()会在CC_STATUS已成功读取、
       本函数返回后统一写ALERT.CC_STATUS=1。因此这个return的总线效果是
       “读取1Dh、保持现有角色/去抖/数据通路、W1C B0”，不会遗漏Alert#。 */
    if (ctx->attached && ctx->cc_result_sink) {
        active_line_present = ctx->cc_orientation_cc2
                                  ? ((ctx->cc_status & C_TCPM_CC2_STATE_MASK) != 0u)
                                  : ((ctx->cc_status & C_TCPM_CC1_STATE_MASK) != 0u);
        if (active_line_present) {
            return;
        }
        /* 已附着Sink的锁定CC从非Open变为Open，才属于可解除高压故障锁定的
           真实物理拔线。普通Hard Reset、Soft Reset和仅VBUS波动不会经过这里。 */
        ctx->sink_auto_target_voltage_fault_latched = false;
        /* 锁定CC已经Open时不能静默忽略：由下面原有流程重新判断。两根CC都
           Open的常见物理拔线快照会更早在tcpm_handle_alert()进入完整Sink
           detach流程；保留此处回退可兼容异常CC状态组合。 */
    }

    /* 去抖窗口内的候选角色和方向属于“必须连续稳定100ms”的同一个物理
       条件。先保存旧候选，下面解析新快照后才能判断它是否发生变化。旧代码
       先覆盖候选、却保留第一次的截止时间，导致新的CC状态可能只稳定几十
       毫秒便被误确认。 */
    candidate_was_pending = ctx->cc_debounce_active || ctx->cc_confirm_due;
    previous_connected = ctx->cc_connected;
    previous_role_is_sink = ctx->cc_result_sink;
    previous_orientation_cc2 = ctx->cc_orientation_cc2;

    ctx->cc_connected = false;
    ctx->cc_result_sink = false;
    ctx->cc_orientation_cc2 = false;
    if (tcpm_cc_is_source_attached(ctx->cc_status)) {
        tcpm_cc_record_source(ctx, ctx->cc_status);
    } else if (tcpm_cc_is_sink_attached(ctx->cc_status)) {
        tcpm_cc_record_sink(ctx, ctx->cc_status);
    }

    if (!ctx->cc_connected) {
        /* 断开流程可能已经先因VBUS_SINK_DISCONNECT把attached清零，随后CC Open
           才单独上报。此时不会再进入上面的“已附着Sink”分支，因此必须在
           当前快照明确显示两根CC均Open时补做物理连接级故障解锁。B4/B5等
           状态位不能代替CC1/CC2，故这里只检查低四位的两根CC状态。 */
        if ((ctx->cc_status &
             (uint8_t)(C_TCPM_CC1_STATE_MASK | C_TCPM_CC2_STATE_MASK)) == 0u) {
            ctx->sink_auto_target_voltage_fault_latched = false;
        }
        tcpm_cc_clear_connection(ctx);
        return;
    }
    if (ctx->cc_mos_allowed) {
        return;
    }

    if (candidate_was_pending) {
        if (!previous_connected ||
            (previous_role_is_sink != ctx->cc_result_sink) ||
            (previous_orientation_cc2 != ctx->cc_orientation_cc2)) {
            ctx->source_safe0v_wait = false;
            /* 新候选从本次快照重新开始完整tCCDebounce；同时撤销已经到期、
               但尚未来得及前台二次读取的confirm_due，禁止下一轮提前确认。 */
            ctx->cc_confirm_deadline_ms =
                ctx->now_ms + C_TCPM_CC_DEBOUNCE_MS;
            ctx->cc_confirm_due = false;
            ctx->cc_debounce_active = true;
        }
        return;
    }

    /* 第一次有效报告从当前now_ms装载绝对截止点。仅完全相同的候选可保留
       原窗口；角色、方向或有效CC改变时已在上方明确重新开始，满足
       tCCDebounce“连续稳定”的要求。 */
    ctx->cc_confirm_deadline_ms = ctx->now_ms + C_TCPM_CC_DEBOUNCE_MS;
    ctx->cc_confirm_due = false;
    ctx->cc_debounce_active = true;
}

void tcpm_cc_confirm_report(tcpm_context_t *ctx)
{
    /* 去抖到期后第二次读取 CC_STATUS。两次结果必须一致才算真正插入，否则回到
       DRP 检测，避免因插头接触不稳误供电。 */
    bool role_is_sink;
    bool same_role;
    bool same_orientation;

    if (ctx == NULL) {
        return;
    }

    /* 二次确认先保存第一次锁存的角色/方向，再只接受完全相同的结果。B5 又变为
       Looking4Connection、B4 角色翻转或有效 CC1/CC2 翻转都属于假连接。 */
    role_is_sink = ctx->cc_result_sink;
    ctx->cc_connected = false;
    if ((ctx->cc_status &
         (uint8_t)(1u << C_TCPCI_CC_STATUS_LOOKING4CONNECTION_BIT)) != 0u) {
        return;
    }

    same_role = (((ctx->cc_status &
                   (uint8_t)(1u << C_TCPCI_CC_STATUS_CONNECT_RESULT_BIT)) != 0u) ==
                 role_is_sink);
    if (!same_role) {
        return;
    }

    if (role_is_sink) {
        same_orientation = ctx->cc_orientation_cc2
                               ? ((ctx->cc_status & C_TCPM_CC2_STATE_MASK) != 0u)
                               : ((ctx->cc_status & C_TCPM_CC1_STATE_MASK) != 0u);
    } else {
        if (!tcpm_cc_is_source_attached(ctx->cc_status)) {
            return;
        }
        same_orientation = ctx->cc_orientation_cc2
                               ? ((ctx->cc_status & C_TCPM_CC2_STATE_MASK) ==
                                  C_TCPM_CC2_SRC_RD)
                               : ((ctx->cc_status & C_TCPM_CC1_STATE_MASK) ==
                                  C_TCPM_CC1_SRC_RD);
    }
    ctx->cc_connected = same_orientation;
}
