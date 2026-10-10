/* 九项恢复缺陷的生产状态机回归：总线只由fake模拟，策略调用真实C实现。 */
static void test_recovery_i2c_failures_are_bounded(void)
{
    tcpm_context_t c;
    unsigned mode;
    size_t transactions;
    const uint8_t pdo[4] = {0xC8, 0x90, 0x01, 0x06};
    for (mode = 0; mode < 5; ++mode) {
        fake_reset(); memset(&c, 0, sizeof(c));
        c.now_ms = 100; c.attached = true; c.cc_connected = true;
        if (mode == 0) {
            c.state = C_TCPM_STATE_POLL; c.cc_confirm_due = true;
            c.cc_result_sink = true;
            fake_set8(C_TCPCI_REG_CC_STATUS, 0x13);
            g_fake_write_status[C_TCPCI_REG_COMMAND] = TCPM_ERR_NACK;
        } else if (mode == 1) {
            c.state = C_TCPM_STATE_SEND_REQUEST; c.cc_result_sink = true;
            c.got_source_cap = true; c.source_pdo_count = 1;
            memcpy(c.source_pdos[0], pdo, 4);
            g_fake_write_status[C_TCPCI_REG_TX_BYTE_CNT] = TCPM_ERR_NACK;
        } else if (mode < 4) {
            c.state = C_TCPM_STATE_READY; c.source_contract_pending = true;
            c.advertised_pdo_count = 1; c.selected_pdo = 1;
            memcpy(c.advertised_pdo, pdo, 4);
            c.source_request_current_10ma = mode == 2 ? 200 : 300;
            c.source_request_max_current_10ma = c.source_request_current_10ma;
            g_fake_write_status[C_TCPCI_REG_TX_BYTE_CNT] = TCPM_ERR_NACK;
        } else {
            fake_prepare_valid_config(); c.state = C_TCPM_STATE_CONFIG;
            g_fake_read_status[C_TCPCI_REG_POWER_CONTROL] = TCPM_ERR_NACK;
            fake_set8(C_TCPCI_REG_FAULT_STATUS, 1);
        }
        tcpm_state_step(&c);
        assert(c.state == C_TCPM_STATE_I2C_ERROR);
        assert(c.deadline_ms == 110);
        assert(c.pd_message_id == 0);
        transactions = g_fake_transaction_count;
        tcpm_state_step(&c); c.now_ms = 109; tcpm_state_step(&c);
        assert(g_fake_transaction_count == transactions);
    }
}

static void test_recovery_fault_precedes_power_ready(void)
{
    tcpm_context_t c = {0};
    fake_reset(); c.state = C_TCPM_STATE_POLL;
    c.cc_connected = true; c.source_vbus_wait = true;
    c.alert_pending = true; c.device_cap1_decoded.vbus_ocp_reporting = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS | C_TCPCI_ALERT_FAULT);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x1C);
    fake_set8(C_TCPCI_REG_FAULT_STATUS, 1u << C_TCPM_FAULT_VBUS_OCP_BIT);
    tcpm_state_step(&c);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_FAULT_STATUS, 1u, 0u, 0u);
    assert(c.state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY);
    assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0);
    assert(g_fake_write_attempts[C_TCPCI_REG_TX_BYTE_CNT] == 0);
    /* 故障后的PowerStatus只做详情/W1C，不重开路径、不发送能力。 */
    c.alert_pending = true;
    tcpm_state_step(&c);
    assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0);
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0);
}

static void test_recovery_does_not_restart_drp_above_safe0v(void)
{
    tcpm_context_t c = {0};
    fake_reset(); fake_prepare_valid_config();
    c.state = C_TCPM_STATE_READY; c.attached = true; c.cc_connected = true;
    c.now_ms = 100;
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x1C);
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 0);
    tcpm_pd_abort_power_role_swap(&c);
    assert(c.i2c_recovery_source_cleanup);
    c.now_ms = c.pr_swap_deadline_ms;
    tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_I2C_ERROR);
    c.now_ms = c.deadline_ms;
    tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_I2C_RECOVERY_DISCHARGE);
    tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_I2C_RECOVERY_DISCHARGE);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x08);
    c.now_ms = c.source_discharge_deadline_ms;
    tcpm_state_step(&c); /* Present已撤销但还没有vSafe0V，同样不能重探测。 */
    assert(c.state == C_TCPM_STATE_I2C_ERROR);
    c.now_ms = c.deadline_ms; tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_I2C_RECOVERY_DISCHARGE);
    assert(count_command_writes(C_TCPCI_CMD_LOOK4CONNECTION) == 0);
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 1);
    tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_PROBE_TCPC);
}

static void test_recovery_hard_reset_requires_power_cycle(void)
{
    tcpm_context_t c = {0};
    fake_reset(); c.attached = true; c.cc_connected = true;
    c.cc_result_sink = true; c.sink_path_enabled = true;
    c.device_cap1_decoded.encoding_valid = true;
    c.device_cap1_decoded.vbus_measurement_alarm = true;
    fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 800); /* 标准70h单位25mV：20V。 */
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0C);
    tcpm_begin_hard_reset_recovery(&c, false);
    tcpm_state_step(&c);
    assert(count_command_writes(C_TCPCI_CMD_SINK_VBUS) == 0);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 8);
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 1);
    c.now_ms += 5; tcpm_state_step(&c);
    assert(c.hard_reset_phase == C_TCPM_HR_WAIT_5V);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0C);
    c.now_ms += 5; tcpm_state_step(&c);
    assert(count_command_writes(C_TCPCI_CMD_SINK_VBUS) == 0);
    fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 200); /* 新5V实测合格才允许55h。 */
    c.now_ms += 5; tcpm_state_step(&c);
    assert(count_command_writes(C_TCPCI_CMD_SINK_VBUS) == 1);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0D);
    c.now_ms += 5; tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_POLL);

    fake_reset(); memset(&c, 0, sizeof(c));
    c.attached = true; c.cc_connected = true; c.cc_mos_allowed = true;
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x1C);
    tcpm_begin_hard_reset_recovery(&c, false);
    c.now_ms = C_TCPM_HR_SOURCE_OFF_DELAY_MS - 1; tcpm_state_step(&c);
    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0);
    ++c.now_ms; tcpm_state_step(&c);
    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 1);
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0);
    tcpm_state_step(&c);
    assert(c.hard_reset_phase == C_TCPM_HR_WAIT_SAFE0V);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 8);
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 1);
    c.now_ms += 5; tcpm_state_step(&c);
    assert(c.hard_reset_phase == C_TCPM_HR_SOURCE_HOLD);
    c.now_ms = c.hard_reset_phase_deadline_ms - 1; tcpm_state_step(&c);
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0);
    ++c.now_ms; tcpm_state_step(&c);
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 1);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x1C);
    tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_READY);
    assert(c.pd_tx_kind == C_TCPM_PD_TX_SOURCE_CAP);
}

static void test_recovery_deadlines_survive_unrelated_alerts(void)
{
    tcpm_context_t c;
    unsigned mode;
    const tcpm_state_t states[] = {
        C_TCPM_STATE_WAIT_SINK_VBUS, C_TCPM_STATE_SOURCE_DETACH_DISCHARGE,
        C_TCPM_STATE_SINK_DETACH_DISCHARGE, C_TCPM_STATE_HARD_RESET_RECOVERY,
        C_TCPM_STATE_WAIT_SOURCE_RESPONSE, C_TCPM_STATE_WAIT_REQUEST_TX,
        C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_ON,
        C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY,
        C_TCPM_STATE_TYPEC_ERROR_RECOVERY,
        C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT,
        C_TCPM_STATE_PROTOCOL_ERROR,
        C_TCPM_STATE_SOURCE_PREPARE_POWER
    };
    for (mode = 0; mode < sizeof(states)/sizeof(states[0]); ++mode) {
        fake_reset(); memset(&c, 0, sizeof(c));
        c.state = states[mode]; c.now_ms = 300;
        c.alert_pending = true; c.cc_connected = true;
        c.cc_result_sink = true; c.sink_vbus_wait = true;
        c.pd_wait_deadline_ms = c.sink_vbus_deadline_ms = 275;
        c.source_discharge_deadline_ms = 275;
        c.hard_reset_recovery_deadline_ms = 275;
        c.pr_swap_deadline_ms = c.vconn_swap_deadline_ms = 275;
        c.source_transition_deadline_ms = 275;
        fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_EXTENDED_STATUS);
        fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 1);
        fake_set8(C_TCPCI_REG_POWER_STATUS, mode == 0 ? 8 : 0x1C);
        if (mode == 5) {
            c.pd_tx_kind = C_TCPM_PD_TX_REQUEST; c.pd_tx_deadline_ms = 275;
        }
        if (mode == 6) { c.pr_swap_in_progress = true; }
        if (mode == 10) {
            c.pd_tx_kind = C_TCPM_PD_TX_HARD_RESET; c.hard_reset_tx_deadline_ms = 275;
        }
        if (mode == 11) {
            c.attached = true; c.cc_result_sink = false; c.cc_mos_allowed = true;
            c.source_contract_pending = true; c.source_accept_confirmed = true;
            fake_set8(C_TCPCI_REG_POWER_STATUS, 0x18);
        }
        tcpm_state_step(&c);
        assert(c.state != states[mode]);
        assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0);
    }
}

static void test_recovery_hard_reset_adc_timeout_and_time_wrap(void)
{
    tcpm_context_t c = {0};
    fake_reset(); c.attached = true; c.cc_connected = true; c.cc_result_sink = true;
    c.device_cap1_decoded.encoding_valid = true;
    c.device_cap1_decoded.vbus_measurement_alarm = true;
    tcpm_begin_hard_reset_recovery(&c, false);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 8);
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 1);
    tcpm_state_step(&c);
    assert(c.hard_reset_phase == C_TCPM_HR_WAIT_5V);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0C);
    fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 800);
    c.now_ms = c.hard_reset_phase_deadline_ms;
    tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY);
    assert(count_command_writes(C_TCPCI_CMD_SINK_VBUS) == 0);

    fake_reset(); memset(&c, 0, sizeof(c));
    c.attached = true; c.cc_connected = true; c.now_ms = UINT32_MAX - 10u;
    tcpm_begin_hard_reset_recovery(&c, false);
    c.now_ms = c.hard_reset_phase_deadline_ms - 1u;
    tcpm_state_step(&c);
    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0);
    ++c.now_ms; tcpm_state_step(&c);
    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 1);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x1C);
    c.now_ms = c.hard_reset_phase_deadline_ms;
    tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY);
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0);
}

static void test_recovery_regressions(void)
{
    test_recovery_i2c_failures_are_bounded();
    test_recovery_fault_precedes_power_ready();
    test_recovery_does_not_restart_drp_above_safe0v();
    test_recovery_hard_reset_requires_power_cycle();
    test_recovery_deadlines_survive_unrelated_alerts();
    test_recovery_hard_reset_adc_timeout_and_time_wrap();
}
