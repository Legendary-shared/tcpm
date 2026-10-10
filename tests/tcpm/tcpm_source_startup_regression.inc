/* CC去抖至PS_RDY：模拟寄存器，执行生产状态机，不用测试替身代替策略。 */
static void source_test_setup(tcpm_context_t *c, bool prepare)
{
    fake_reset(); memset(c, 0, sizeof(*c));
    c->state = prepare ? C_TCPM_STATE_SOURCE_PREPARE_POWER : C_TCPM_STATE_POLL;
    c->cc_connected = true; c->attached = prepare; c->cc_mos_allowed = prepare;
    c->source_contract_pending = prepare; c->source_accept_confirmed = prepare;
    c->source_vbus_wait = !prepare;
    c->source_vbus_deadline_ms = 275; c->source_transition_deadline_ms = 250;
    c->device_cap1_decoded.encoding_valid = true;
    c->device_cap1_decoded.vbus_measurement_alarm = true;
    fake_set8(C_TCPCI_REG_CC_STATUS, 2);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x1C);
    if (!prepare) {
        c->alert_pending = true;
        fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    }
}

static void test_source_voltage_settling_and_protection(void)
{
    tcpm_context_t c;
    unsigned prepare, mode;
    size_t count;
    for (prepare = 0; prepare < 2; ++prepare) {
        /* 初次建压与Accept后的PS_RDY准备都允许短时欠压，但不能满速读总线。 */
        source_test_setup(&c, prepare != 0);
        fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 159); /* 3975mV，略低于现有下限。 */
        tcpm_state_step(&c);
        assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0);
        assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0);
        count = g_fake_transaction_count;
        c.now_ms = 4; tcpm_state_step(&c);
        assert(g_fake_transaction_count == count);
        fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 200);
        c.now_ms = 5; tcpm_state_step(&c);
        assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 1);
        assert(c.pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT);

        for (mode = 0; mode < 3; ++mode) {
            source_test_setup(&c, prepare != 0);
            if (mode == 0) {
                fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 241); /* 6025mV立即过压保护。 */
            } else if (mode == 1) {
                fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 159);
                c.now_ms = prepare ? 250 : 275; /* 持续欠压不得刷新截止时间。 */
            } else {
                g_fake_read_status[C_TCPCI_REG_VBUS_VOLTAGE] = TCPM_ERR_NACK;
            }
            tcpm_state_step(&c);
            assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0);
            if (mode == 2) {
                assert(c.state == C_TCPM_STATE_I2C_ERROR);
                assert(c.deadline_ms == c.now_ms + 10);
            } else {
                assert(c.state == C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE);
                assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 1);
            }
        }
        /* 合格边界允许发送；无测量能力则不能访问70h，保留状态位判据。 */
        for (mode = 0; mode < 3; ++mode) {
            source_test_setup(&c, prepare != 0);
            fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, mode == 0 ? 160 : 240);
            if (mode == 2) {
                c.device_cap1_decoded.vbus_measurement_alarm = false;
                g_fake_read_status[C_TCPCI_REG_VBUS_VOLTAGE] = TCPM_ERR_NACK;
            }
            tcpm_state_step(&c);
            assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 1);
            assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0);
        }
    }
}

static void test_source_initial_caps_missing_tx_result_is_bounded(void)
{
    tcpm_context_t c;
    source_test_setup(&c, false);
    tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_READY);
    assert(c.pd_tx_kind == C_TCPM_PD_TX_SOURCE_CAP);
    assert(c.pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT);
    c.now_ms = c.pd_tx_deadline_ms;
    tcpm_state_step(&c);
    assert(c.state == C_TCPM_STATE_I2C_ERROR);
    assert(c.deadline_ms == c.now_ms + 10);
    assert(count_command_writes(C_TCPCI_CMD_RESET_TRANSMIT_BUFFER) == 1);
    assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 1);
}

static void test_source_safe0v_before_opening_mos(void)
{
    tcpm_context_t c;
    unsigned mode;
    size_t count;
    for (mode = 0; mode < 5; ++mode) {
        fake_reset(); memset(&c, 0, sizeof(c));
        c.state = C_TCPM_STATE_POLL; c.cc_confirm_due = true;
        c.cc_connected = true; c.now_ms = 100;
        fake_set8(C_TCPCI_REG_CC_STATUS, 2);
        fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 0);
        tcpm_state_step(&c);
        assert(c.source_safe0v_wait);
        assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0);
        count = g_fake_transaction_count;
        c.now_ms = 104; tcpm_state_step(&c);
        assert(count == g_fake_transaction_count);
        c.now_ms = 105;
        if (mode == 0) {
            fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 1);
        } else if (mode == 1) {
            fake_set8(C_TCPCI_REG_CC_STATUS, 0); /* 残压等待期间已拔线。 */
        } else if (mode == 2) {
            g_fake_read_status[C_TCPCI_REG_EXTENDED_STATUS] = TCPM_ERR_NACK;
        } else {
            c.now_ms = c.source_vbus_deadline_ms;
            if (mode == 4) { /* 无关告警不能绕过残压截止点。 */
                c.alert_pending = true;
                fake_set16(C_TCPCI_REG_ALERT, 0x2000);
            }
        }
        tcpm_state_step(&c);
        if (mode == 0) {
            assert(!c.source_safe0v_wait && c.source_vbus_wait);
            assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 1);
            assert(c.source_vbus_deadline_ms == 105 + 275);
        } else {
            assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0);
            if (mode == 1) assert(!c.cc_connected && !c.source_safe0v_wait);
            if (mode == 2) assert(c.state == C_TCPM_STATE_I2C_ERROR);
            if (mode >= 3) assert(c.state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY);
        }
    }
}

static void test_source_rejects_ambiguous_cc_and_nondefault_vbus(void)
{
    tcpm_context_t c;
    unsigned i;
    static const uint8_t valid[] = {2, 8, 6, 9}; /* 唯一Rd，另一侧Open/Ra。 */
    static const uint8_t invalid[] = {0x0A, 0x0E, 0x0B, 0x22, 0x12};
    for (i = 0; i < sizeof(valid); ++i) assert(tcpm_cc_is_source_attached(valid[i]));
    for (i = 0; i < sizeof(invalid); ++i) assert(!tcpm_cc_is_source_attached(invalid[i]));
    fake_reset(); memset(&c, 0, sizeof(c));
    c.state = C_TCPM_STATE_POLL; c.cc_confirm_due = true; c.cc_connected = true;
    fake_set8(C_TCPCI_REG_CC_STATUS, 0x0A);
    tcpm_state_step(&c);
    assert(!c.attached && !c.cc_connected);
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0);
    source_test_setup(&c, false);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x3C);
    tcpm_state_step(&c);
    assert(c.source_vbus_wait);
    assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0);
}

static void test_source_adc_wait_still_handles_detach_and_fault(void)
{
    tcpm_context_t c;
    unsigned mode;
    for (mode = 0; mode < 2; ++mode) {
        source_test_setup(&c, false);
        fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 159);
        tcpm_state_step(&c);
        assert(c.source_vbus_adc_wait);
        c.now_ms = 1; c.alert_pending = true; /* 尚未到5ms补测点。 */
        if (mode == 0) {
            fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_CC_STATUS);
            fake_set8(C_TCPCI_REG_CC_STATUS, 0);
        } else {
            c.device_cap1_decoded.vbus_ocp_reporting = true;
            fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_FAULT | C_TCPCI_ALERT_POWER_STATUS);
            fake_set8(C_TCPCI_REG_FAULT_STATUS, 1u << C_TCPM_FAULT_VBUS_OCP_BIT);
        }
        tcpm_state_step(&c);
        assert(c.state == (mode == 0 ? C_TCPM_STATE_SOURCE_DETACH_BEGIN :
                                      C_TCPM_STATE_TYPEC_ERROR_RECOVERY));
        assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0);
    }
}

static void test_source_startup_regressions(void)
{
    test_source_voltage_settling_and_protection();
    test_source_initial_caps_missing_tx_result_is_bounded();
    test_source_safe0v_before_opening_mos();
    test_source_rejects_ambiguous_cc_and_nondefault_vbus();
    test_source_adc_wait_still_handles_detach_and_fault();
}
