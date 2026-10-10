/* DP第一阶段：使用真实PD收发/ALERT流程，不只测试纯解析。 */
static void alt_test_put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8u);
    p[2] = (uint8_t)(v >> 16u); p[3] = (uint8_t)(v >> 24u);
}

static void alt_test_receive(tcpm_context_t *ctx, const uint32_t *vdo,
                             uint8_t count, bool joint)
{
    uint8_t packet[32] = {0};
    uint8_t i;
    uint16_t header = (uint16_t)((ctx->pd_spec_revision == C_TCPM_PD_SPEC_REV30 ? 0x008Fu : 0x004Fu) |
        ((uint16_t)count << 12u) |
        ((uint16_t)((ctx->rx_last_message_id + 1u) & 7u) << 9u) |
        (ctx->cc_result_sink ? 0x0100u : 0u));
    packet[0] = (uint8_t)(3u + count * 4u);
    packet[2] = (uint8_t)header; packet[3] = (uint8_t)(header >> 8u);
    for (i = 0u; i < count; ++i) alt_test_put32(&packet[4u + i * 4u], vdo[i]);
    if (!joint) {
        fake_set16(0x10u, 0x40u); ctx->alert_pending = true;
        tcpm_state_step(ctx); tcpm_state_step(ctx);
    }
    fake_set_block(0x30u, packet, (uint8_t)(4u + count * 4u));
    fake_set16(0x10u, joint ? 0x44u : 4u); ctx->alert_pending = true;
    tcpm_state_step(ctx); tcpm_state_step(ctx);
}

static void alt_test_wait_query(tcpm_context_t *ctx, uint8_t command, uint16_t svid)
{
    unsigned i;
    for (i = 0u; i < 12u && ctx->pd_tx_kind == C_TCPM_PD_TX_NONE; ++i) {
        ctx->now_ms += 20u;
        tcpm_state_step(ctx);
    }
    assert(ctx->pd_tx_kind == C_TCPM_PD_TX_PARTNER_IDENTITY);
    assert(g_fake_regs[0x51u][0] == (command >= 16u ? 10u : 6u));
    assert(g_fake_regs[0x51u][3] == command);
    assert(g_fake_regs[0x51u][5] == (uint8_t)svid);
    assert(g_fake_regs[0x51u][6] == (uint8_t)(svid >> 8u));
}

static void test_altmode_discovery_and_selection(void)
{
    uint8_t raw, board;
    tcpm_context_t ctx;
    uint32_t identity[] = {0xFF00A041u, 0x2C001234u, 0u, 0u};
    uint32_t svids[] = {0xFF00A042u, 0x1234FF01u};
    uint32_t modes[] = {0xFF01A043u, 0x00000445u, 0x000C0045u};
    unsigned joint;
    /* Mode VDO.B7=1表示USB2不使用，并不表示“支持USB”。本板USB2直连，
       因此公开能力必须保持B7=0；Pin D继续通过Pin字段声明USB3共存。 */
    assert((TCPM_DP_LOCAL_MODE_VDO & 0x80u) == 0u);
    /* 128种伙伴集合乘128种本板集合，分别检查Plug和Receptacle。
       未宣告接收DP/原生DP能力时，即使pin bits相同也必须拒绝。 */
    for (raw = 0u; raw < 128u; ++raw)
    for (board = 0u; board < 128u; ++board) {
        uint8_t expected = (uint8_t)(raw & board & 0x1Cu);
        assert(tcpm_altmode_common_pins(0x45u | ((uint32_t)raw << 16u), board) == expected);
        assert(tcpm_altmode_common_pins(0x05u | ((uint32_t)raw << 8u), board) == expected);
    }
    assert(tcpm_altmode_common_pins(0x001C0046u, 0x1Cu) == 0u);
    assert(tcpm_altmode_common_pins(0x001C0041u, 0x1Cu) == 0u);
    assert(tcpm_altmode_choose_pin(0x1Cu, true, true) == 8u);
    assert(tcpm_altmode_choose_pin(0x1Cu, true, false) == 4u);
    assert(tcpm_altmode_choose_pin(0x1Cu, false, true) == 4u);
    assert(tcpm_altmode_choose_pin(0x18u, false, true) == 0x10u);
    assert(tcpm_altmode_choose_pin(8u, false, true) == 0u);
    assert(tcpm_altmode_choose_pin(0x23u, true, true) == 0u);

    for (joint = 0u; joint < 2u; ++joint) {
        prepare_partner_exchange(&ctx, false, true, false);
        alt_test_receive(&ctx, identity, 4u, joint != 0u);
        alt_test_wait_query(&ctx, 2u, 0xFF00u);
        alt_test_receive(&ctx, svids, 2u, joint != 0u);
        alt_test_wait_query(&ctx, 3u, 0xFF01u);
        alt_test_receive(&ctx, modes, 3u, joint != 0u);
        assert(ctx.altmode.stage == TCPM_ALT_CAPS_READY);
        assert(ctx.altmode.mode_position == 2u && ctx.altmode.common_pins == 0x0Cu);
        assert(ctx.pd_message_id == 3u && ctx.cable_tx_message_id == 0u);
        assert(ctx.state == C_TCPM_STATE_READY && ctx.usb_data_path_enabled);
        assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
        assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0u);
        tcpm_state_step(&ctx);
        assert(!ctx.partner_ams_rp_ng && ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
        tcpm_pd_reset_protocol(&ctx);
        assert(ctx.altmode.stage == TCPM_ALT_IDENTITY && ctx.altmode.mode_vdo == 0u);
    }
}

extern uint8_t g_tcpm_host_dp_pin;
extern bool g_tcpm_host_dp_hpd;
extern unsigned int g_tcpm_host_dp_irq_count;
static void alt_test_prepare_caps(tcpm_context_t *ctx, bool sink, bool pd3,
                                  bool cc2);
static void alt_test_activate(tcpm_context_t *ctx);

static void test_altmode_deferred_restart_and_hpd_irq_queue(void)
{
    tcpm_context_t ctx;
    unsigned int irq_count;

    /* 未发出的普通SOP发现被VCONN_Swap抢占后，先完整完成交换，再重新进行
       SinkTx仲裁；不得把本连接永久留在DONE。 */
    prepare_partner_ready(&ctx, false, true, false);
    ctx.altmode.stage = TCPM_ALT_IDENTITY;
    ctx.partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX;
    ctx.partner_ams_rp_ng = true;
    ctx.vconn_source = true;
    ctx.power_status = 0x1Eu;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.source_vconn = true;
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);
    fake_set8(C_TCPCI_REG_ROLE_CONTROL, 0x1Du);
    fake_set_sop_control(0x008Bu); /* Sink/UFP发起VCONN_Swap。 */
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.partner_discovery_restart_pending);
    assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_DONE);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_VCONN_SWAP_ACCEPT);
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY);
    fake_set_sop_control(0x0286u); /* 新VCONN Source的PS_RDY。 */
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY && !ctx.vconn_source);
    tcpm_state_step(&ctx);
    assert(!ctx.partner_discovery_restart_pending);
    assert(ctx.partner_discovery_state != C_TCPM_PARTNER_DISCOVERY_DONE);

    /* Soft Reset在Discover SVIDs等待响应期间终止旧AMS；Accept获得GoodCRC后
       应以复位后的MessageID重新发送当前发现命令，而不是永久停在DONE。 */
    prepare_partner_ready(&ctx, true, true, false);
    ctx.pd_data_role_dfp = true;
    ctx.altmode.stage = TCPM_ALT_SVIDS;
    ctx.altmode.svdm_version = TCPM_SVDM_VERSION_2_0;
    ctx.partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_WAIT_RESPONSE;
    fake_set_sop_control(0x018Du); /* Source/UFP发来Soft Reset。 */
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.partner_discovery_restart_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET_ACCEPT);
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    tcpm_state_step(&ctx);
    assert(!ctx.partner_discovery_restart_pending);
    assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_TX);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_PARTNER_IDENTITY);
    assert(g_fake_regs[C_TCPCI_REG_TX_BYTE_CNT][3] == 2u); /* Discover SVIDs */

    /* 两个IRQ Attention在其它AMS阻塞期间到达，随后又被普通HPD High状态
       覆盖；解除阻塞后仍必须输出两次IRQ，而不是只保留最后一份快照。 */
    alt_test_prepare_caps(&ctx, false, true, false);
    alt_test_activate(&ctx);
    irq_count = g_tcpm_host_dp_irq_count;
    ctx.pd_tx_kind = C_TCPM_PD_TX_NOT_SUPPORTED;
    alt_test_put32(&ctx.rx_packet[6], 0x19Au);
    tcpm_altmode_attention(&ctx);
    tcpm_altmode_attention(&ctx);
    alt_test_put32(&ctx.rx_packet[6], 0x9Au);
    tcpm_altmode_attention(&ctx);
    assert(ctx.altmode.hpd_irq_pending_count == 2u);
    ctx.pd_tx_kind = C_TCPM_PD_TX_NONE;
    tcpm_altmode_ready(&ctx);
    tcpm_altmode_ready(&ctx);
    assert(g_tcpm_host_dp_irq_count == irq_count + 2u);
    assert(ctx.altmode.hpd_irq_pending_count == 0u);
    alt_test_put32(&ctx.rx_packet[6], 0x1Au);
    tcpm_altmode_attention(&ctx);
    assert(!g_tcpm_host_dp_hpd && ctx.altmode.hpd_irq_pending_count == 0u);
}

static void test_altmode_svid_pages_and_guards(void)
{
    tcpm_context_t ctx;
    uint32_t page[] = {0xFF00A042u, 0x11112222u, 0x33334444u, 0x55556666u,
                       0x77778888u, 0x9999AAAAu, 0xBBBBCCCCu};
    uint32_t identity[] = {0xFF00A041u, 0x2C001234u, 0u, 0u};
    unsigned i;
    prepare_partner_exchange(&ctx, false, true, false);
    alt_test_receive(&ctx, identity, 4u, true);
    for (i = 0u; i < 4u; ++i) {
        alt_test_wait_query(&ctx, 2u, 0xFF00u);
        alt_test_receive(&ctx, page, 7u, true);
    }
    assert(ctx.altmode.stage == TCPM_ALT_UNSUPPORTED);
    assert(ctx.altmode.svid_pages == 4u && ctx.pd_message_id == 5u);
    assert(ctx.usb_data_path_enabled && ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);

    /* 中途UFP不能继续请求；非Modal身份不应盲目发现SVID。 */
    prepare_partner_ready(&ctx, true, true, false);
    ctx.pd_data_role_dfp = false;
    ctx.dr_swap_retry_blocked = true;
    ctx.partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_VALID;
    alt_test_put32(ctx.partner_identity_header, 0x2C001234u);
    tcpm_state_step(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE && ctx.altmode.stage == TCPM_ALT_IDENTITY);
    ctx.pd_data_role_dfp = true;
    alt_test_put32(ctx.partner_identity_header, 0u);
    tcpm_state_step(&ctx);
    assert(ctx.altmode.stage == TCPM_ALT_UNSUPPORTED);
}

extern uint8_t g_tcpm_host_dp_pin;
extern bool g_tcpm_host_dp_hpd;
extern unsigned int g_tcpm_host_dp_irq_count;

/* 从已经校验的Mode能力开始，随后走真实TX/RX/W1C，覆盖电源角色、版本、方向。 */
static void alt_test_prepare_caps(tcpm_context_t *ctx, bool sink, bool pd3, bool cc2)
{
    prepare_partner_ready(ctx, sink, pd3, cc2);
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT, 0x21u);
    ctx->altmode.stage = TCPM_ALT_CAPS_READY;
    ctx->altmode.mode_position = 2u;
    ctx->altmode.common_pins = 0x1Cu;
    ctx->altmode.svdm_version = pd3 ? 0x20u : 0u;
    ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_VALID;
    tcpm_board_disable_usb_data_path();
    ctx->usb_data_path_enabled = tcpm_board_enable_usb_host_path(cc2);
}

static uint32_t alt_test_ack(tcpm_context_t *ctx, uint8_t command)
{
    return 0xFF018040u | ((uint32_t)ctx->altmode.svdm_version << 8u) |
           ((uint32_t)ctx->altmode.mode_position << 8u) | command;
}

static void alt_test_activate(tcpm_context_t *ctx)
{
    uint32_t reply[2];
    alt_test_wait_query(ctx, 4u, 0xFF01u);
    assert(!ctx->altmode.entered && !g_tcpm_host_dp_hpd);
    reply[0] = alt_test_ack(ctx, 4u);
    alt_test_receive(ctx, reply, 1u, true);
    assert(ctx->altmode.entered && ctx->altmode.stage == TCPM_ALT_STATUS);
    alt_test_wait_query(ctx, 16u, 0xFF01u);
    assert((g_fake_regs[0x51u][4] & 7u) == 2u);
    assert(g_fake_regs[0x51u][7] == 1u);
    reply[0] = alt_test_ack(ctx, 16u); reply[1] = 0x9Au;
    alt_test_receive(ctx, reply, 2u, false);
    assert(ctx->altmode.stage == TCPM_ALT_CONFIGURE && ctx->altmode.mux_owned);
    assert(!g_tcpm_host_dp_pin && !g_tcpm_host_dp_hpd && !ctx->usb_data_path_enabled);
    alt_test_wait_query(ctx, 17u, 0xFF01u);
    assert(g_fake_regs[0x51u][7] == 6u);
    assert(g_fake_regs[0x51u][8] == (C_TCPM_DP_2LANE_ALLOWED ? 8u : 4u));
    assert(g_fake_regs[0x51u][9] == 0u && g_fake_regs[0x51u][10] == 0u);
    reply[0] = alt_test_ack(ctx, 17u);
    alt_test_receive(ctx, reply, 1u, true);
    assert(ctx->altmode.stage == TCPM_ALT_ACTIVE && g_tcpm_host_dp_hpd);
    assert(g_tcpm_host_dp_pin == (C_TCPM_DP_2LANE_ALLOWED ? 8u : 4u));
    assert(ctx->usb_data_path_enabled == (C_TCPM_DP_2LANE_ALLOWED != 0u));
}

static void alt_test_attention(tcpm_context_t *ctx, uint32_t status)
{
    uint32_t vdo[2] = {alt_test_ack(ctx, 6u) & ~0x40u, status};
    /* Attention无TCPC发送结果，只置ReceiveSOP，不能使用joint TX helper。 */
    uint8_t packet[12] = {11u, 0u};
    uint16_t hdr = (uint16_t)(0x200Fu |
        (ctx->pd_spec_revision == C_TCPM_PD_SPEC_REV30 ? 0x80u : 0x40u) |
        ((uint16_t)((ctx->rx_last_message_id + 1u) & 7u) << 9u) |
        (ctx->cc_result_sink ? 0x100u : 0u));
    packet[2] = (uint8_t)hdr; packet[3] = (uint8_t)(hdr >> 8u);
    alt_test_put32(&packet[4], vdo[0]); alt_test_put32(&packet[8], vdo[1]);
    fake_set_block(0x30u, packet, sizeof(packet));
    fake_set16(0x10u, 4u); ctx->alert_pending = true;
    tcpm_state_step(ctx); tcpm_state_step(ctx); tcpm_state_step(ctx);
}

static void test_altmode_full_link_and_exit(void)
{
    tcpm_context_t ctx;
    unsigned sink, pd3, cc2, irq;
    uint32_t reply;
    for (sink=0; sink<2; ++sink) for (pd3=0; pd3<2; ++pd3) for (cc2=0; cc2<2; ++cc2) {
        alt_test_prepare_caps(&ctx, sink != 0u, pd3 != 0u, cc2 != 0u);
        alt_test_activate(&ctx);
        assert(ctx.pd_message_id == 3u);
        assert(g_tcpm_host_usb_path_orientation_cc2 == (cc2 != 0u));
        irq = g_tcpm_host_dp_irq_count;
        alt_test_attention(&ctx, 0x19Au);
        assert(g_tcpm_host_dp_irq_count == irq + 1u);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
        alt_test_attention(&ctx, 0x1Au);
        assert(!g_tcpm_host_dp_hpd && ctx.altmode.stage == TCPM_ALT_ACTIVE);
        alt_test_attention(&ctx, 0xDAu); /* Exit请求，必须先Configure USB */
        assert(!g_tcpm_host_dp_hpd && !g_tcpm_host_dp_pin);
        alt_test_wait_query(&ctx, 17u, 0xFF01u);
        assert(g_fake_regs[0x51u][7] == 0u && g_fake_regs[0x51u][8] == 0u);
        reply = alt_test_ack(&ctx, 17u); alt_test_receive(&ctx, &reply, 1u, true);
        alt_test_wait_query(&ctx, 5u, 0xFF01u);
        reply = alt_test_ack(&ctx, 5u); alt_test_receive(&ctx, &reply, 1u, true);
        assert(!ctx.altmode.entered && ctx.usb_data_path_enabled && !ctx.altmode.mux_owned);
        assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
        assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0u);
        assert(count_command_writes(C_TCPCI_CMD_DISABLE_SINK_VBUS) == 0u);
    }
}

static void test_altmode_failure_and_reset(void)
{
    tcpm_context_t ctx;
    uint32_t reply[2];
    alt_test_prepare_caps(&ctx, false, true, false);
    alt_test_wait_query(&ctx, 4u, 0xFF01u);
    reply[0] = alt_test_ack(&ctx, 4u);
    alt_test_receive(&ctx, reply, 1u, true);
    alt_test_wait_query(&ctx, 16u, 0xFF01u);
    reply[0] = alt_test_ack(&ctx, 16u); reply[1] = 0x8Au;
    alt_test_receive(&ctx, reply, 2u, true);
    alt_test_wait_query(&ctx, 17u, 0xFF01u);
    /* 只有TxSuccess、Configure无ACK：不能打开通路，超时后退出。 */
    fake_set16(0x10u, 0x40u); ctx.alert_pending = true;
    tcpm_state_step(&ctx); tcpm_state_step(&ctx);
    ctx.now_ms += 50u; tcpm_state_step(&ctx);
    assert(ctx.altmode.stage == TCPM_ALT_EXIT && !g_tcpm_host_dp_pin);
    alt_test_wait_query(&ctx, 5u, 0xFF01u);
    reply[0] = alt_test_ack(&ctx, 5u);
    alt_test_receive(&ctx, reply, 1u, true);
    assert(ctx.usb_data_path_enabled && !ctx.altmode.entered);

    alt_test_prepare_caps(&ctx, true, true, true);
    alt_test_activate(&ctx);
    tcpm_pd_reset_protocol(&ctx);
    assert(!g_tcpm_host_dp_pin && !g_tcpm_host_dp_hpd && !ctx.altmode.entered);

    alt_test_prepare_caps(&ctx, false, true, false);
    ctx.cable_identity_valid = true;
    ctx.cable_product_type = C_TCPM_CABLE_PRODUCT_ACTIVE;
    tcpm_state_step(&ctx);
    assert(ctx.altmode.stage == TCPM_ALT_UNSUPPORTED && ctx.usb_data_path_enabled);
}

static void alt_test_control(tcpm_context_t *ctx, uint8_t type)
{
    fake_set_sop_control((uint16_t)(type | 0x80u |
        ((uint16_t)((ctx->rx_last_message_id + 1u) & 7u) << 9u) |
        (ctx->cc_result_sink ? 0x100u : 0u)));
    fake_set16(0x10u, 4u); ctx->alert_pending = true;
    tcpm_state_step(ctx); tcpm_state_step(ctx);
}

static void test_altmode_pd_interactions(void)
{
    tcpm_context_t ctx;
    unsigned sink;
    for (sink=0u; sink<2u; ++sink) {
        alt_test_prepare_caps(&ctx, sink != 0u, true, false);
        alt_test_activate(&ctx);
        alt_test_control(&ctx, C_TCPM_PD_MSG_SOFT_RESET);
        assert(ctx.altmode.entered && g_tcpm_host_dp_hpd);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET_ACCEPT);
        assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
        tcpm_cc_clear_connection(&ctx);
        assert(!ctx.altmode.entered && !g_tcpm_host_dp_pin && !g_tcpm_host_dp_hpd);

        alt_test_prepare_caps(&ctx, sink != 0u, true, true);
        alt_test_activate(&ctx);
        ctx.power_swap_can_source = true; ctx.power_swap_can_sink = true;
        ctx.power_swap_busy = false;
        alt_test_control(&ctx, C_TCPM_PD_MSG_PR_SWAP);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_PR_SWAP_ACCEPT);
        assert(ctx.altmode.entered && g_tcpm_host_dp_hpd);
        fake_set16(0x10u, 0x40u); ctx.alert_pending = true;
        tcpm_state_step(&ctx); tcpm_state_step(&ctx);
        assert(ctx.pr_swap_in_progress && ctx.altmode.entered && g_tcpm_host_dp_hpd);

        alt_test_prepare_caps(&ctx, sink != 0u, true, false);
        alt_test_activate(&ctx);
        alt_test_control(&ctx, C_TCPM_PD_MSG_DR_SWAP);
        assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
        assert(!g_tcpm_host_dp_hpd && !g_tcpm_host_dp_pin);
    }
    /* Enter超时前仍要等待完整45ms；未收到ACK不能声称已进入，也不发送PS_RDY。 */
    alt_test_prepare_caps(&ctx, false, true, false);
    alt_test_wait_query(&ctx, 4u, 0xFF01u);
    fake_set16(0x10u, 0x40u); ctx.alert_pending = true;
    tcpm_state_step(&ctx); tcpm_state_step(&ctx);
    ctx.now_ms += 35u; tcpm_state_step(&ctx);
    assert(ctx.altmode.stage == TCPM_ALT_ENTER);
    ctx.now_ms += 10u; tcpm_state_step(&ctx);
    assert(ctx.altmode.stage == TCPM_ALT_UNSUPPORTED && !ctx.altmode.entered);
    assert(ctx.usb_data_path_enabled && !g_tcpm_host_dp_hpd);
}

static void test_altmode_vconn_cable_resynchronization(void)
{
    tcpm_context_t ctx;
    unsigned joint, i;
    const uint8_t accept[] = {3u, 1u, 0x83u, 0x01u};
    for (joint=0u; joint<2u; ++joint) {
        prepare_partner_ready(&ctx, true, true, false);
        ctx.vconn_source = true; ctx.power_status = 0x0Fu;
        ctx.pd_message_id = 5u; ctx.cable_tx_message_id = 7u;
        ctx.pd_tx_kind = C_TCPM_PD_TX_VCONN_SWAP_PS_RDY;
        ctx.state = C_TCPM_STATE_WAIT_VCONN_SWAP_PS_RDY_TX;
        ctx.tx_result_pending = true; ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
        tcpm_state_step(&ctx);
        assert(ctx.altmode.cable_reset_required && ctx.pd_message_id == 6u);
        assert(ctx.state == C_TCPM_STATE_READY && ctx.cable_tx_message_id == 0u);
        ctx.now_ms += 100u; tcpm_state_step(&ctx);
        assert(g_fake_regs[0x51u][0] == 2u && g_fake_regs[0x51u][1] == 0x8Du);
        assert(g_fake_regs[0x51u][2] == 0u && (g_fake_regs[0x50u][0] & 7u) == 1u);
        if (!joint) {
            fake_set16(0x10u, 0x40u); ctx.alert_pending = true;
            tcpm_state_step(&ctx); tcpm_state_step(&ctx);
        }
        fake_set_block(0x30u, accept, sizeof(accept));
        fake_set16(0x10u, joint ? 0x44u : 4u); ctx.alert_pending = true;
        tcpm_state_step(&ctx); tcpm_state_step(&ctx);
        assert(!ctx.altmode.cable_reset_required && ctx.cable_tx_message_id == 0u);
        assert(ctx.cable_rx_last_message_id_valid && ctx.cable_rx_last_message_id == 0u);
        assert(ctx.pd_message_id == 6u && ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
        tcpm_state_step(&ctx);
        assert(g_fake_regs[0x51u][0] == 6u && g_fake_regs[0x51u][1] == 0x8Fu);
        assert((g_fake_regs[0x51u][2] & 0x0Eu) == 0u);
        assert(g_fake_regs[0x51u][3] == 1u); /* 同步后才是Discover Identity0 */
    }
    /* 线缆Soft Reset无GoodCRC最多提交三次，不影响普通SOP供电。 */
    prepare_partner_ready(&ctx, true, true, false);
    ctx.vconn_source = true; ctx.power_status = 0x0Fu;
    ctx.altmode.cable_reset_required = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_IDLE;
    for (i=0u; i<3u; ++i) {
        ctx.now_ms += 100u; tcpm_state_step(&ctx);
        assert(g_fake_regs[0x51u][0] == 2u);
        ctx.tx_status = C_TCPCI_ALERT_TX_FAILED; ctx.tx_result_pending = true;
        tcpm_state_step(&ctx);
    }
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
}
