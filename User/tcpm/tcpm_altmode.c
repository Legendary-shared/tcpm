#include "tcpm.h"

bool tcpm_altmode_svdm_version_supported(uint8_t pd_revision,
                                         uint8_t vdm_header_high)
{
    uint8_t major = vdm_header_high & TCPM_SVDM_MAJOR_MASK;
    uint8_t minor = vdm_header_high & TCPM_SVDM_MINOR_MASK;

    /* SVDM 1.0没有次版本；PD2会话不能使用2.x。 */
    if (major == TCPM_SVDM_VERSION_1_0) return minor == 0u;
    if ((pd_revision != C_TCPM_PD_SPEC_REV30) ||
        (major != TCPM_SVDM_VERSION_2_0)) return false;
    /* 本端实现2.0公共命令，并兼容接收2.1的公共发现请求/响应。其余编码保留。 */
    return (minor == 0u) || (minor == TCPM_SVDM_VERSION_2_1_MINOR);
}

uint8_t tcpm_altmode_svdm_reply_version(uint8_t pd_revision,
                                        uint8_t request_header_high)
{
    if ((pd_revision == C_TCPM_PD_SPEC_REV30) &&
        ((request_header_high & TCPM_SVDM_MAJOR_MASK) != 0u)) {
        /* 即使请求方宣告2.1，本端也只回复自己已经实现并验证的2.0。 */
        return TCPM_SVDM_VERSION_2_0;
    }
    return TCPM_SVDM_VERSION_1_0;
}

/* 所有多字节VDO按小端显式组装，不强转未对齐uint32_t指针。 */
static uint32_t alt_get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8u) |
           ((uint32_t)p[2] << 16u) | ((uint32_t)p[3] << 24u);
}

uint8_t tcpm_altmode_common_pins(uint32_t mode, uint8_t board_pins)
{
    uint8_t pins;
    /* 本机DP Source，伙伴须具备UFP_D能力和原生DP信号能力。
       Receptacle=1取UFP_D字段；Plug=0按规范交换字段解释，不能固定读B23:16。 */
    if ((mode & 0x05u) != 0x05u) return 0u;
    pins = (uint8_t)(mode >> ((mode & 0x40u) ? 16u : 8u));
    return (uint8_t)(pins & board_pins & TCPM_DP_BOARD_PINS);
}

uint8_t tcpm_altmode_choose_pin(uint8_t common, bool allow_two_lane,
                              bool prefer_usb)
{
    common &= TCPM_DP_BOARD_PINS;
    if (!allow_two_lane) common &= (uint8_t)~TCPM_DP_PIN_D;
    if (prefer_usb && (common & TCPM_DP_PIN_D)) return TCPM_DP_PIN_D;
    if (common & TCPM_DP_PIN_C) return TCPM_DP_PIN_C;
    if (common & TCPM_DP_PIN_E) return TCPM_DP_PIN_E;
    return (common & TCPM_DP_PIN_D) ? TCPM_DP_PIN_D : 0u;
}

bool tcpm_altmode_begin_discovery(tcpm_context_t *ctx)
{
    if (!C_TCPM_ALT_MODE_ENABLE ||
        ctx->state != C_TCPM_STATE_READY || !ctx->attached || !ctx->cc_connected ||
        !ctx->pd_data_role_initialized || !ctx->pd_data_role_dfp ||
        ctx->pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT ||
        ctx->partner_discovery_state != C_TCPM_PARTNER_DISCOVERY_VALID ||
        (ctx->altmode.stage != TCPM_ALT_IDENTITY &&
         ctx->altmode.stage != TCPM_ALT_CAPS_READY)) return false;
    if (ctx->altmode.stage == TCPM_ALT_CAPS_READY) {
        /* 有源线缆需要其独立的DP模式配置，不能只凭SOP伙伴能力开启通路。
           本阶段只接入被动链路；发现有源/VPD或明确USB2-only线缆时安全退出。 */
        if (ctx->cable_identity_valid &&
            (ctx->cable_product_type != C_TCPM_CABLE_PRODUCT_PASSIVE ||
             ctx->cable_usb_speed == 0u)) {
            ctx->altmode.stage = TCPM_ALT_UNSUPPORTED;
            return false;
        }
        ctx->altmode.stage = TCPM_ALT_ENTER;
        ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_IDLE;
        ctx->partner_discovery_attempt_count = 0u;
        return true;
    }
    /* Identity成功不等于支持Alt Mode；ID Header.B26须宣告Modal Operation。 */
    if (!(alt_get32(ctx->partner_identity_header) & (1UL << 26u))) {
        ctx->altmode.stage = TCPM_ALT_UNSUPPORTED;
        return false;
    }
    ctx->altmode.stage = TCPM_ALT_SVIDS;
    ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_IDLE;
    ctx->partner_discovery_attempt_count = 0u;
    return true; /* 本次只切阶段，下轮经过正常Ready/AMS仲裁再发送。 */
}

static uint8_t alt_command(uint8_t stage)
{
    switch (stage) {
    case TCPM_ALT_SVIDS: return 2u;
    case TCPM_ALT_MODES: return 3u;
    case TCPM_ALT_ENTER: return 4u;
    case TCPM_ALT_EXIT: return 5u;
    case TCPM_ALT_STATUS: return 16u;
    case TCPM_ALT_CONFIGURE:
    case TCPM_ALT_CONFIGURE_USB: return 17u;
    default: return 0u;
    }
}

uint8_t tcpm_altmode_discovery_header(const tcpm_context_t *ctx, uint8_t *vdm)
{
    uint8_t stage = ctx->altmode.stage;
    if (stage == TCPM_ALT_IDENTITY) return 4u;
    vdm[0] = alt_command(stage);
    vdm[1] = (uint8_t)(0x80u | ctx->altmode.svdm_version |
                      (stage >= TCPM_ALT_ENTER ? ctx->altmode.mode_position : 0u));
    vdm[2] = stage == TCPM_ALT_SVIDS ? 0u : 1u;
    vdm[3] = 0xFFu;
    if (stage == TCPM_ALT_STATUS || stage == TCPM_ALT_CONFIGURE ||
        stage == TCPM_ALT_CONFIGURE_USB) {
        /* Status：本端连接为DFP_D。Configure：对端作为UFP_D，原生DP信号，
           Pin Assignment为B15:8的单一位，不能填成多个pin或旧版B23:16。 */
        vdm[4] = stage == TCPM_ALT_STATUS ? 1u :
                 (stage == TCPM_ALT_CONFIGURE ? 6u : 0u);
        vdm[5] = stage == TCPM_ALT_CONFIGURE ? ctx->altmode.selected_pin : 0u;
        vdm[6] = 0u; vdm[7] = 0u;
        return 8u;
    }
    return 4u;
}

bool tcpm_altmode_discovery_matches(const tcpm_context_t *ctx)
{
    const uint8_t *p = &ctx->rx_packet[2];
    uint8_t response = p[0] & 0xC0u;
    uint8_t objects = (ctx->rx_packet[1] >> 4u) & 7u;
    uint8_t command = alt_command(ctx->altmode.stage);
    uint8_t opos = ctx->altmode.stage >= TCPM_ALT_ENTER ? ctx->altmode.mode_position : 0u;
    if (!C_TCPM_ALT_MODE_ENABLE || command == 0u) return false;
    /* 调用者先检查当前发送成功/响应窗口。再匹配SVID、OPOS、命令、版本和NDO，
       不以整个PD Header固定值匹配，防止MessageID变化或旧ACK误推进状态。 */
    if ((p[0] & 0x3Fu) != command || p[3] != 0xFFu ||
        p[2] != (ctx->altmode.stage == TCPM_ALT_SVIDS ? 0u : 1u) ||
        (p[1] & 0x80u) == 0u ||
        (p[1] & TCPM_SVDM_OPOS_MASK) != opos ||
        !tcpm_altmode_svdm_version_supported(ctx->pd_spec_revision, p[1]) ||
        (p[1] & TCPM_SVDM_MAJOR_MASK) > ctx->altmode.svdm_version) return false;
    if (response == 0x40u) {
        if (command == 2u || command == 3u) return objects >= 2u;
        return objects == (command == 16u ? 2u : 1u);
    }
    return (response == 0x80u || response == 0xC0u) && objects == 1u;
}

static void alt_queue(tcpm_context_t *ctx, uint8_t stage)
{
    ctx->altmode.stage = stage;
    ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_IDLE;
    ctx->partner_discovery_attempt_count = 0u;
}

static void alt_safe(tcpm_context_t *ctx)
{
    tcpm_board_disable_usb_data_path();
    ctx->usb_data_path_enabled = false;
    ctx->altmode.mux_owned = true;
    ctx->altmode.safe_deadline_ms = ctx->now_ms + 5u;
}

static void alt_usb(tcpm_context_t *ctx)
{
    tcpm_board_disable_usb_data_path();
    ctx->altmode.mux_owned = false;
    ctx->usb_data_path_enabled = tcpm_board_enable_usb_host_path(ctx->cc_orientation_cc2);
}

/* Enter未收到ACK时按PD6.4.4.3.4不进入模式，维持USB。
   已进入后的配置失败先Safe再Exit；退出失败走已有协议恢复，不无限循环VDM。 */
void tcpm_altmode_failed(tcpm_context_t *ctx)
{
    uint8_t stage = ctx->altmode.stage;
    if (stage == TCPM_ALT_EXIT) {
        alt_safe(ctx);
        ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
    } else if (ctx->altmode.entered) {
        alt_safe(ctx);
        alt_queue(ctx, TCPM_ALT_EXIT);
        return;
    } else {
        ctx->altmode.stage = TCPM_ALT_UNSUPPORTED;
    }
    ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_DONE;
}

static void alt_status(tcpm_context_t *ctx)
{
    uint32_t s = ctx->altmode.partner_status;
    bool hpd_high, hpd_irq;

    ctx->altmode.status_dirty = false;
    if (s & 0x60u) {
        /* 回USB或退出模式后，尚未输出的旧HPD IRQ已经失效。 */
        ctx->altmode.hpd_irq_pending_count = 0u;
        ctx->altmode.exit_requested = (s & 0x40u) != 0u;
        alt_safe(ctx);
        alt_queue(ctx, TCPM_ALT_CONFIGURE_USB);
    } else if (!(s & 2u)) {
        /* 对端DP接收端尚未连接：保持模式身份，但关闭高速通路/HPD等Attention。 */
        ctx->altmode.hpd_irq_pending_count = 0u;
        alt_safe(ctx);
        ctx->altmode.stage = TCPM_ALT_WAIT_STATUS;
        ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_VALID;
    } else if (ctx->altmode.stage != TCPM_ALT_ACTIVE) {
        ctx->altmode.selected_pin = tcpm_altmode_choose_pin(ctx->altmode.common_pins,
            C_TCPM_DP_2LANE_ALLOWED != 0u, (s & 0x10u) != 0u);
        if (!ctx->altmode.selected_pin) { tcpm_altmode_failed(ctx); return; }
        alt_safe(ctx);
        alt_queue(ctx, TCPM_ALT_CONFIGURE);
    } else {
        hpd_high = (s & 0x80u) != 0u;
        /* Status ACK中的B8本身代表一次IRQ；Attention入口还会累计其它AMS
           阻塞期间到达的IRQ。输出一次后清B8，禁止下一轮重复同一事件。 */
        hpd_irq = hpd_high && (((s & 0x100u) != 0u) ||
                              (ctx->altmode.hpd_irq_pending_count != 0u));
        if (hpd_irq && (ctx->altmode.hpd_irq_pending_count != 0u)) {
            --ctx->altmode.hpd_irq_pending_count;
        }
        ctx->altmode.partner_status &= ~0x100UL;
        tcpm_board_set_dp_hpd(hpd_high, hpd_irq);
        /* 多个Attention IRQ逐个交给板级TIM14队列，不重复任何PD/I2C事务。 */
        ctx->altmode.status_dirty =
            hpd_high && (ctx->altmode.hpd_irq_pending_count != 0u);
    }
}

bool tcpm_altmode_attention_matches(const tcpm_context_t *ctx)
{
    const uint8_t *p = &ctx->rx_packet[2];
    return C_TCPM_ALT_MODE_ENABLE && ctx->altmode.entered &&
        ((ctx->rx_packet[1] >> 4u) & 7u) == 2u && p[0] == 6u &&
        (p[1] & 0x80u) != 0u &&
        (p[1] & TCPM_SVDM_OPOS_MASK) == ctx->altmode.mode_position &&
        tcpm_altmode_svdm_version_supported(ctx->pd_spec_revision, p[1]) &&
        (p[1] & TCPM_SVDM_MAJOR_MASK) <= ctx->altmode.svdm_version &&
        p[2] == 1u && p[3] == 0xFFu;
}

void tcpm_altmode_attention(tcpm_context_t *ctx)
{
    ctx->altmode.partner_status = alt_get32(&ctx->rx_packet[6]);
    ctx->altmode.status_dirty = true;
    /* IRQ是事件而不是稳定电平，不能只靠“最新状态快照”保存。计数饱和后
       保持255个待处理事件；HPD Low会使此前尚未输出的IRQ全部失效。 */
    if ((ctx->altmode.partner_status & 0x180u) == 0x180u) {
        if (ctx->altmode.hpd_irq_pending_count != 0xFFu) {
            ++ctx->altmode.hpd_irq_pending_count;
        }
    } else if ((ctx->altmode.partner_status & 0x80u) == 0u) {
        ctx->altmode.hpd_irq_pending_count = 0u;
        tcpm_board_set_dp_hpd(false, false);
    }
}

void tcpm_altmode_ready(tcpm_context_t *ctx)
{
    if (!C_TCPM_ALT_MODE_ENABLE || !ctx->altmode.entered ||
        ctx->pd_tx_kind != C_TCPM_PD_TX_NONE || ctx->pr_swap_in_progress ||
        ctx->source_contract_pending || ctx->dr_swap_request_sent) return;
    if (ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_DONE) {
        /* 供电/Soft Reset等抢占了VDM：不重放旧ACK，不把未确认配置当成功。 */
        tcpm_altmode_failed(ctx);
    } else if (ctx->altmode.status_dirty &&
               ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_VALID) {
        alt_status(ctx);
    }
}

static void alt_discovery_stop(tcpm_context_t *ctx)
{
    ctx->altmode.stage = TCPM_ALT_UNSUPPORTED;
    ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_DONE;
}

void tcpm_altmode_discovery_ack(tcpm_context_t *ctx)
{
    uint8_t objects = (ctx->rx_packet[1] >> 4u) & 7u;
    uint8_t i, half;
    bool found = false, terminated = false;
    /* 只保存双方共同使用的主版本。本端没有发送2.1专属字段，因此即使对端
       ACK中带2.1次版本，后续命令仍按已验证的2.0格式发送。 */
    ctx->altmode.svdm_version =
        tcpm_altmode_svdm_reply_version(ctx->pd_spec_revision,
                                        ctx->rx_packet[3]);
    switch (ctx->altmode.stage) {
    case TCPM_ALT_ENTER:
        ctx->altmode.entered = true;
        alt_queue(ctx, TCPM_ALT_STATUS);
        return;
    case TCPM_ALT_STATUS:
        ctx->altmode.partner_status = alt_get32(&ctx->rx_packet[6]);
        alt_status(ctx);
        return;
    case TCPM_ALT_CONFIGURE:
        /* ACK之后才选择PS8802通路。失败时保持Safe并退出，不干扰VBUS。 */
        if (!tcpm_board_enable_dp_path(ctx->cc_orientation_cc2, ctx->altmode.selected_pin)) {
            tcpm_altmode_failed(ctx); return;
        }
        ctx->usb_data_path_enabled = ctx->altmode.selected_pin == TCPM_DP_PIN_D;
        ctx->altmode.stage = TCPM_ALT_ACTIVE;
        ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_VALID;
        alt_status(ctx);
        return;
    case TCPM_ALT_CONFIGURE_USB:
        alt_usb(ctx);
        if (ctx->altmode.exit_requested) alt_queue(ctx, TCPM_ALT_EXIT);
        else {
            ctx->altmode.stage = TCPM_ALT_WAIT_STATUS;
            ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_VALID;
        }
        return;
    case TCPM_ALT_EXIT:
        alt_usb(ctx);
        ctx->altmode.entered = false;
        ctx->altmode.stage = TCPM_ALT_UNSUPPORTED;
        ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_DONE;
        return;
    default: break;
    }
    if (ctx->altmode.stage == TCPM_ALT_SVIDS) {
        ++ctx->altmode.svid_pages;
        for (i = 1u; i < objects && !terminated; ++i) {
            uint32_t vdo = alt_get32(&ctx->rx_packet[2u + i * 4u]);
            /* 一个VDO先解释高16位的SVID，再解释低16位；0表示列表结束。 */
            for (half = 0u; half < 2u; ++half) {
                uint16_t svid = (uint16_t)(vdo >> (half ? 0u : 16u));
                if (svid == 0u) { terminated = true; break; }
                if (svid == 0xFF01u) found = true;
            }
        }
        if (found) ctx->altmode.stage = TCPM_ALT_MODES;
        else if (terminated || objects < 7u || ctx->altmode.svid_pages >= 4u) {
            alt_discovery_stop(ctx);
            return;
        }
        /* 满页未结束时再查下一页。每页重新计最多3次提交，但总页数也有限。 */
        ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_IDLE;
        ctx->partner_discovery_attempt_count = 0u;
        return;
    }
    if (ctx->altmode.stage == TCPM_ALT_MODES) {
        for (i = 1u; i < objects; ++i) {
            uint32_t mode = alt_get32(&ctx->rx_packet[2u + i * 4u]);
            uint8_t pins = tcpm_altmode_common_pins(mode, TCPM_DP_BOARD_PINS);
            if (!tcpm_altmode_choose_pin(pins, C_TCPM_DP_2LANE_ALLOWED != 0u, true))
                continue;
            ctx->altmode.mode_vdo = mode;
            ctx->altmode.mode_position = i;
            ctx->altmode.common_pins = pins;
            ctx->altmode.stage = TCPM_ALT_CAPS_READY;
            ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_VALID;
            return; /* 这里只保存能力，不能打开DP/HPD或认定已Enter Mode。 */
        }
        alt_discovery_stop(ctx);
    }
}
