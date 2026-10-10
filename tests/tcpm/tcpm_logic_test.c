#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../../User/tcpm/tcpm.h"

typedef enum {
    FAKE_TX_READ = 0,
    FAKE_TX_WRITE
} fake_tx_kind_t;

typedef struct {
    fake_tx_kind_t kind;
    uint8_t reg;
    uint16_t len;
    uint8_t data[256];
} fake_transaction_t;

#define FAKE_TRANSACTION_CAPACITY 64u

static uint8_t g_fake_regs[256][256];
static tcpm_status_t g_fake_read_status[256];
static tcpm_status_t g_fake_write_status[256];
static fake_transaction_t g_fake_transactions[FAKE_TRANSACTION_CAPACITY];
static size_t g_fake_transaction_count;
static tcpm_status_t g_fake_init_status;
static unsigned int g_fake_init_count;
static bool g_fake_power_control_sticky;
static tcpm_context_t *g_fake_alert_race_ctx;
/* 主机测试以此变量模拟 TCPC 对 Alert#（PB2）的开漏驱动状态：true=拉低。 */
bool g_tcpm_host_alert_line_low;
static unsigned int g_fake_write_attempts[256];
/* 专用 RECEIVE_BUFFER 读取失败时，模拟总线出错前已经成功取走的字节数。
   0 表示在地址阶段即失败；大于 0 表示 TCPC 内部读指针已经部分前移。 */
static uint16_t g_fake_receive_bytes_before_error;

static void fake_reset(void)
{
    memset(g_fake_regs, 0, sizeof(g_fake_regs));
    /* 默认初次接入前VBUS已为vSafe0V；残压/放电用例必须显式覆盖20h。 */
    g_fake_regs[C_TCPCI_REG_EXTENDED_STATUS][0] = 1u;
    memset(g_fake_read_status, 0, sizeof(g_fake_read_status));
    memset(g_fake_write_status, 0, sizeof(g_fake_write_status));
    memset(g_fake_write_attempts, 0, sizeof(g_fake_write_attempts));
    memset(g_fake_transactions, 0, sizeof(g_fake_transactions));
    g_fake_transaction_count = 0u;
    g_fake_init_status = TCPM_OK;
    g_fake_init_count = 0u;
    g_fake_power_control_sticky = false;
    g_fake_alert_race_ctx = NULL;
    g_tcpm_host_alert_line_low = false;
    g_tcpm_host_usb_path_enable_result = true;
    g_tcpm_host_usb_path_orientation_cc2 = false;
    g_tcpm_host_usb_path_enable_count = 0u;
    g_tcpm_host_usb_path_disable_count = 0u;
    /* 默认模拟标准TCPCI VBUS_VOLTAGE(70h~71h)为5.00V：
       量程码00b、测量码200×25mV=5000mV，小端字节为C8h、00h。 */
    g_fake_regs[C_TCPCI_REG_VBUS_VOLTAGE][0] = 0xC8u;
    g_fake_regs[C_TCPCI_REG_VBUS_VOLTAGE][1] = 0x00u;
    g_fake_receive_bytes_before_error = 0u;
}

static void fake_set16(uint8_t reg, uint16_t value)
{
    g_fake_regs[reg][0] = (uint8_t)(value & 0x00FFu);
    g_fake_regs[reg][1] = (uint8_t)(value >> 8);
}

static void fake_set8(uint8_t reg, uint8_t value)
{
    g_fake_regs[reg][0] = value;
}

static void fake_set_block(uint8_t reg, const uint8_t *data, uint16_t len)
{
    memcpy(g_fake_regs[reg], data, len);
}

static void fake_prepare_valid_config(void)
{
    fake_set16(C_TCPCI_REG_VENDOR_ID, 0x2D79u);
    fake_set16(C_TCPCI_REG_PRODUCT_ID, 0x6021u);
    fake_set16(C_TCPCI_REG_DEVICE_ID, 0x0001u);
    fake_set16(C_TCPCI_REG_USBTYPEC_REV, 0x0120u);
    fake_set16(C_TCPCI_REG_USBPD_REV, 0x0330u);
    fake_set16(C_TCPCI_REG_PD_IF_REV, 0x0120u);
    /* B10=VBUSMeasurementAndAlarmCapable，使测试覆盖标准70h~71h路径。 */
    /* 在原有DRP、Rp 3A、Source/Sink VBUS和标准VBUS测量能力之外，
       B3=1明确声明本模拟TCPC能够向未使用CC输出VCONN。 */
    fake_set16(C_TCPCI_REG_DEVICE_CAP1, 0x06CDu);
    fake_set16(C_TCPCI_REG_DEVICE_CAP2, 0x0000u);
    /* 模拟 LDR6021 已经开启一个项目掩码之外的告警位，以及低字节 B7。
       初始化必须保留这些位，并在其基础上 OR 本工程所需的 0E7Fh。 */
    fake_set16(C_TCPCI_REG_ALERT_MASK, 0x4080u);
    g_fake_regs[C_TCPCI_REG_STD_IN_CAP][0] = 0x00u;
    g_fake_regs[C_TCPCI_REG_STD_OUT_CAP][0] = 0x00u;
    /* 复位值中B6=1表示VBUS电压监视已禁用；由于本模拟TCPC
       的DEVICE_CAPABILITIES_1.B10=1，CONFIG必须在保留其余位的同时
       将B6和Look4Connection要求的B4一起清0，最终写回03h。 */
    g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] = 0x53u;
}

static fake_transaction_t *fake_append_transaction(fake_tx_kind_t kind,
                                                    uint8_t reg, uint16_t len)
{
    fake_transaction_t *transaction;

    assert(g_fake_transaction_count < FAKE_TRANSACTION_CAPACITY);
    transaction = &g_fake_transactions[g_fake_transaction_count++];
    transaction->kind = kind;
    transaction->reg = reg;
    transaction->len = len;
    return transaction;
}

tcpm_status_t tcpm_i2c_init(void)
{
    ++g_fake_init_count;
    return g_fake_init_status;
}

tcpm_status_t tcpm_i2c_read(uint8_t reg, uint8_t *data, uint8_t len)
{
    fake_transaction_t *transaction;
    uint8_t index;

    transaction = fake_append_transaction(FAKE_TX_READ, reg, len);
    (void)transaction;
    if (g_fake_read_status[reg] != TCPM_OK) {
        return g_fake_read_status[reg];
    }

    for (index = 0u; index < len; ++index) {
        data[index] = g_fake_regs[reg][index];
    }
    if ((reg == C_TCPCI_REG_ALERT) && (g_fake_alert_race_ctx != NULL)) {
        g_fake_alert_race_ctx->alert_pending = true;
        g_fake_alert_race_ctx = NULL;
    }

    return TCPM_OK;
}

tcpm_status_t tcpm_i2c_read_block(uint8_t reg, uint8_t *data, uint16_t len)
{
    fake_transaction_t *transaction;
    uint16_t index;

    transaction = fake_append_transaction(FAKE_TX_READ, reg, len);
    (void)transaction;
    if (g_fake_read_status[reg] != TCPM_OK) {
        return g_fake_read_status[reg];
    }

    for (index = 0u; index < len; ++index) {
        data[index] = g_fake_regs[reg][index];
    }
    return TCPM_OK;
}

tcpm_status_t tcpm_i2c_read_receive_buffer(uint8_t *data,
                                           uint16_t capacity,
                                           uint16_t *received_len)
{
    fake_transaction_t *transaction;
    tcpm_status_t status;
    uint16_t total_len;
    uint16_t copy_len;
    uint16_t stored_len;

    assert(data != NULL);
    assert(received_len != NULL);
    total_len = (uint16_t)g_fake_regs[C_TCPCI_REG_RECEIVE_BUFFER][0] + 1u;

    /* 虽然模拟器直接从数组复制，但事务日志只记录一次动态长度读取，用来保证
       协议层不会退回“读 1 字节 Count + EEh + 再读完整块”的旧流程。 */
    transaction = fake_append_transaction(FAKE_TX_READ,
                                          C_TCPCI_REG_RECEIVE_BUFFER,
                                          total_len);
    (void)transaction;
    status = g_fake_read_status[C_TCPCI_REG_RECEIVE_BUFFER];
    if (status == TCPM_OK) {
        copy_len = total_len;
    } else {
        copy_len = g_fake_receive_bytes_before_error;
        if (copy_len > total_len) {
            copy_len = total_len;
        }
    }
    /* 生产I2C驱动允许调用者只保存可解析的短包前缀，同时在总线上继续排空
       超出capacity的长消息。模拟器也必须把“已读总长度”和“已保存长度”分开，
       才能验证小RAM缓冲不会导致ReceiveSOP永久保持。 */
    stored_len = (copy_len < capacity) ? copy_len : capacity;
    memcpy(data, g_fake_regs[C_TCPCI_REG_RECEIVE_BUFFER], stored_len);
    *received_len = copy_len;
    return status;
}

tcpm_status_t tcpm_i2c_write(uint8_t reg, const uint8_t *data, uint8_t len)
{
    fake_transaction_t *transaction;
    uint8_t index;

    transaction = fake_append_transaction(FAKE_TX_WRITE, reg, len);
    ++g_fake_write_attempts[reg];
    for (index = 0u; index < len; ++index) {
        transaction->data[index] = data[index];
    }
    if (g_fake_write_status[reg] != TCPM_OK) {
        return g_fake_write_status[reg];
    }

    if ((reg == C_TCPCI_REG_ALERT) || (reg == C_TCPCI_REG_FAULT_STATUS)) {
        for (index = 0u; index < len; ++index) {
            g_fake_regs[reg][index] &= (uint8_t)~data[index];
        }
    } else if (!((reg == C_TCPCI_REG_POWER_CONTROL) &&
                 g_fake_power_control_sticky)) {
        for (index = 0u; index < len; ++index) {
            g_fake_regs[reg][index] = data[index];
        }
    }

    return TCPM_OK;
}

static void assert_transaction(size_t index, fake_tx_kind_t kind,
                               uint8_t reg, uint16_t len,
                               uint8_t data0, uint8_t data1)
{
    const fake_transaction_t *transaction = &g_fake_transactions[index];

    assert(index < g_fake_transaction_count);
    assert(transaction->kind == kind);
    assert(transaction->reg == reg);
    assert(transaction->len == len);
    if ((kind == FAKE_TX_WRITE) &&
        ((transaction->data[0] != data0) ||
         ((len > 1u) && (transaction->data[1] != data1)))) {
        /* 事务断言由大量状态机用例共用；失败时输出索引和寄存器，避免只能
           看到本辅助函数的assert行而无法定位是哪一条I2C期望过期。 */
        printf("transaction[%u] reg=%02X actual=%02X %02X expected=%02X %02X\n",
               (unsigned int)index, transaction->reg,
               transaction->data[0], transaction->data[1], data0, data1);
        fflush(stdout);
    }
    if (kind == FAKE_TX_WRITE) {
        assert(transaction->data[0] == data0);
        if (len == 2u) {
            assert(transaction->data[1] == data1);
        }
    }
}

static void assert_transaction_data(size_t index, fake_tx_kind_t kind,
                                    uint8_t reg, const uint8_t *data,
                                    uint16_t len)
{
    const fake_transaction_t *transaction = &g_fake_transactions[index];

    assert(index < g_fake_transaction_count);
    assert(transaction->kind == kind);
    assert(transaction->reg == reg);
    assert(transaction->len == len);
    if (kind == FAKE_TX_WRITE) {
        assert(memcmp(transaction->data, data, len) == 0);
    }
}

static size_t count_command_writes(uint8_t command)
{
    size_t index;
    size_t count;

    count = 0u;
    for (index = 0u; index < g_fake_transaction_count; ++index) {
        if ((g_fake_transactions[index].kind == FAKE_TX_WRITE) &&
            (g_fake_transactions[index].reg == C_TCPCI_REG_COMMAND) &&
            (g_fake_transactions[index].len == 1u) &&
            (g_fake_transactions[index].data[0] == command)) {
            ++count;
        }
    }
    return count;
}

static size_t first_command_write_index(uint8_t command)
{
    size_t index;

    for (index = 0u; index < g_fake_transaction_count; ++index) {
        if ((g_fake_transactions[index].kind == FAKE_TX_WRITE) &&
            (g_fake_transactions[index].reg == C_TCPCI_REG_COMMAND) &&
            (g_fake_transactions[index].len == 1u) &&
            (g_fake_transactions[index].data[0] == command)) {
            return index;
        }
    }
    return g_fake_transaction_count;
}

static void assert_pr_swap_did_not_reinitialize_connection(void)
{
    size_t index;

    /* PR_Swap 是已连接端口内的 Power Role 交接，不是重新寻找连接。
       测试统一禁止 99h、MASK 重配以及 ROLE_CONTROL.DRP=1。 */
    assert(count_command_writes(C_TCPCI_CMD_LOOK4CONNECTION) == 0u);
    for (index = 0u; index < g_fake_transaction_count; ++index) {
        if (g_fake_transactions[index].kind != FAKE_TX_WRITE) {
            continue;
        }
        assert(g_fake_transactions[index].reg != C_TCPCI_REG_ALERT_MASK);
        assert(g_fake_transactions[index].reg !=
               C_TCPCI_REG_POWER_STATUS_MASK);
        assert(g_fake_transactions[index].reg !=
               C_TCPCI_REG_FAULT_STATUS_MASK);
        if (g_fake_transactions[index].reg == C_TCPCI_REG_ROLE_CONTROL) {
            assert((g_fake_transactions[index].data[0] &
                    (uint8_t)(1u << C_TCPCI_ROLE_CONTROL_DRP_BIT)) == 0u);
        }
    }
}

static void test_existing_definitions_and_tcpc_helpers(void)
{
    uint8_t buffer[1];
    uint16_t value;

    assert(C_TCPM_STATE_INIT == 0x00u);
    assert(C_TCPM_STATE_SINK_DETACH_DISCHARGE == 0x17u);
    assert(C_TCPM_TCPC_I2C_ADDR_7BIT == 0x50u);
    /* PD 3.0 普通 SOP：TransmitType=000b、RetryCounter=10b，因此 50h 必须写 20h。 */
    assert(C_TCPCI_TRANSMIT_SOP_RETRY2 == 0x20u);
    /* SourceCapabilityTimer 当前按需求使用协议窗口下限 100 ms。 */
    assert(C_TCPM_SOURCE_CAP_RETRY_MS == 100u);
    /* Sink 在 tCCDebounce 后等待外部 Source 默认 VBUS 的上限为 275 ms。 */
    assert(C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS == 275u);
    /* DR_Swap 依赖 ReceiveSOP、HardReset 与三个最终 TX 结果，必须全部包含
       在项目运行期 ALERT_MASK 中。 */
    assert((C_TCPM_INIT_ALERT_MASK & C_TCPCI_ALERT_PD_MODEM_EVENTS) ==
           C_TCPCI_ALERT_PD_MODEM_EVENTS);
    /* TCPCI ROLE_CONTROL：已确认连接后，未使用的 CC 必须为 Open(11b)，
       不能保留为 Ra(00b)。这四个常量直接决定 CC1/CC2 的物理终端。 */
    assert(C_TCPCI_ROLE_SRC_CC1_RP_3A == 0x2Du);
    assert(C_TCPCI_ROLE_SRC_CC2_RP_3A == 0x27u);
    assert(C_TCPCI_ROLE_SNK_CC1_RD == 0x0Eu);
    assert(C_TCPCI_ROLE_SNK_CC2_RD == 0x0Bu);
    /* 0Ah仍保留给已连接后的Sink终端配置；未连接阶段恢复为DRP后，实际
       初始化行为由下面各事务顺序测试验证为65h，而不是直接测试模式宏文本。 */
    assert(C_TCPCI_ROLE_SNK_RD == 0x0Au);
    assert((C_TCPCI_ROLE_SNK_RD &
            (uint8_t)(1u << C_TCPCI_ROLE_CONTROL_DRP_BIT)) == 0u);
    assert((C_TCPCI_ROLE_SRC_CC1_RP_3A &
            (uint8_t)(1u << C_TCPCI_ROLE_CONTROL_DRP_BIT)) == 0u);
    assert((C_TCPCI_ROLE_SRC_CC2_RP_3A &
            (uint8_t)(1u << C_TCPCI_ROLE_CONTROL_DRP_BIT)) == 0u);
    assert((C_TCPCI_ROLE_SNK_CC1_RD &
            (uint8_t)(1u << C_TCPCI_ROLE_CONTROL_DRP_BIT)) == 0u);
    assert((C_TCPCI_ROLE_SNK_CC2_RD &
            (uint8_t)(1u << C_TCPCI_ROLE_CONTROL_DRP_BIT)) == 0u);
    assert(tcpm_deadline_expired(2u, 0xFFFFFFFEu));
    assert(!tcpm_deadline_expired(99u, 100u));
    assert(tcpm_i2c_validate(0x50u, 0x10u, buffer, 1u) == TCPM_OK);
    assert(tcpm_i2c_validate(0x50u, 0x10u, NULL, 1u) == TCPM_ERR_PARAM);
    assert(tcpm_i2c_validate(0x50u, 0x10u, buffer, 0u) == TCPM_ERR_PARAM);
    assert(tcpm_i2c_status_from_bus_flags(true, false) == TCPM_ERR_ARB);
    assert(tcpm_i2c_status_from_bus_flags(false, true) == TCPM_ERR_BUS);
    assert(tcpm_i2c_status_from_bus_flags(false, false) == TCPM_OK);
    fake_reset();
    fake_set16(C_TCPCI_REG_VENDOR_ID, 0x2D79u);
    assert(tcpc_read16(C_TCPCI_REG_VENDOR_ID, &value) == TCPM_OK);
    assert(value == 0x2D79u);
    assert(tcpc_write16(C_TCPCI_REG_ALERT_MASK, 0x2D79u) == TCPM_OK);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT_MASK, 2u,
                       0x79u, 0x2Du);
    assert(tcpc_alert_w1c(0x0004u) == TCPM_OK);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x04u, 0x00u);
    assert(tcpc_fault_status_w1c(0xA5u) == TCPM_OK);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_FAULT_STATUS, 1u,
                       0xA5u, 0x00u);
}

static void test_alert_line_level_low_starts_alert_processing_without_exti(void)
{
    /* Alert# 不是边沿事件：TCPC 保持 PB2 为低时，TCPM 每轮轮询都必须读取
       ALERT。此测试不调用任何 EXTI ISR，以保证处理由实际引脚电平触发。 */
    fake_reset();
    memset(&g_tcpm, 0, sizeof(g_tcpm));
    g_tcpm.state = C_TCPM_STATE_POLL;
    g_tcpm_host_alert_line_low = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_CC_STATUS);
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_CC1_RD);

    tcpm_poll();

    assert(g_tcpm.cc_connected);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u, 0x01u, 0u);
}

static void test_one_millisecond_timebase_and_initial_transition(void)
{
    tcpm_context_t ctx = {0};

    ctx.now_ms = 4u;
    ctx.deadline_ms = 5u;
    assert(!tcpm_deadline_expired(ctx.now_ms, ctx.deadline_ms));

    g_tcpm.now_ms = 0u;
    tcpm_time_tick_isr();
    assert(g_tcpm.now_ms == 1u);
    g_tcpm.now_ms = 0xFFFFFFFFu;
    tcpm_time_tick_isr();
    assert(g_tcpm.now_ms == 0u);

    fake_reset();
    ctx.state = C_TCPM_STATE_INIT;
    ctx.now_ms = 27u;
    ctx.alert_pending = true;
    ctx.attached = true;
    ctx.power_swap_can_source = true;
    ctx.power_swap_can_sink = false;
    ctx.power_swap_busy = true;
    ctx.usb_data_path_enabled = true;
    ctx.vendor_id = 0xA5A5u;
    ctx.pending_pdo[0] = 0xA5u;
    tcpm_state_step(&ctx);
    assert(g_fake_init_count == 1u);
    assert(ctx.state == C_TCPM_STATE_PROBE_TCPC);
    assert(ctx.now_ms == 27u);
    assert(!ctx.alert_pending);
    assert(!ctx.attached);
    assert(ctx.power_swap_can_source);
    assert(!ctx.power_swap_can_sink);
    assert(ctx.power_swap_busy);
    assert(!ctx.usb_data_path_enabled);
    assert(g_tcpm_host_usb_path_disable_count == 1u);
    assert(ctx.vendor_id == 0u);
    assert(ctx.pending_pdo[0] == 0u);
    assert(ctx.pd_spec_revision == C_TCPM_PD_SPEC_REV30);
    assert(ctx.deadline_ms == 27u);
    assert(ctx.vconn_stable_deadline_ms == 27u);
}

static void test_cc_detection_and_confirmation_deadline(void)
{
    tcpm_context_t ctx = {0};

    assert(tcpm_cc_is_source_attached(TCPM_CC_STATUS_CC1_RD));
    assert(!tcpm_cc_is_source_attached(TCPM_CC_STATUS_OPEN));

    ctx.cc_confirm_deadline_ms = 100u;
    ctx.now_ms = 99u;
    assert(!tcpm_cc_confirmation_due(&ctx));
    ctx.now_ms = 100u;
    assert(tcpm_cc_confirmation_due(&ctx));
}

static void test_tcpm_init_prepares_global_context(void)
{
    fake_reset();
    g_tcpm.now_ms = 123u;
    g_tcpm.alert_pending = true;
    g_tcpm.vendor_id = 0xFFFFu;

    tcpm_init();

    assert(g_fake_init_count == 1u);
    assert(g_tcpm.state == C_TCPM_STATE_PROBE_TCPC);
    assert(g_tcpm.now_ms == 0u);
    assert(!g_tcpm.alert_pending);
    assert(g_tcpm.vendor_id == 0u);
}

static void test_probe_waits_one_millisecond_and_clears_reset_fault(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_PROBE_TCPC;
    ctx.now_ms = 10u;
    g_fake_regs[C_TCPCI_REG_POWER_STATUS][0] = 0x40u;

    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_TCPC_INIT);
    assert(ctx.deadline_ms == 11u);
    assert(g_fake_transaction_count == 1u);

    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 1u);

    ctx.now_ms = 11u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_TCPC_INIT);
    assert(ctx.deadline_ms == 12u);
    assert(g_fake_transaction_count == 2u);

    ctx.now_ms = 12u;
    g_fake_regs[C_TCPCI_REG_POWER_STATUS][0] = 0x00u;
    g_fake_regs[C_TCPCI_REG_FAULT_STATUS][0] = 0x80u;
    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_CONFIG);
    assert(ctx.fault_status == 0u);
    assert(g_fake_transaction_count == 5u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_FAULT_STATUS, 1u, 0u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_FAULT_STATUS, 1u,
                       0x80u, 0u);
}

static void test_wait_tcpc_init_fault_failures_enter_i2c_backoff(void)
{
    tcpm_context_t ctx = {0};

    /* 第一种失败发生在 POWER_STATUS 已报告 ready 之后读取 FAULT_STATUS 的阶段；
       必须进入统一I2C_ERROR并退避10ms，不能留在WAIT中反复访问1Fh。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_TCPC_INIT;
    ctx.now_ms = 50u;
    ctx.deadline_ms = 50u;
    ctx.tcpc_init_timeout_deadline_ms = 1000u;
    g_fake_regs[C_TCPCI_REG_POWER_STATUS][0] = 0x00u;
    g_fake_read_status[C_TCPCI_REG_FAULT_STATUS] = TCPM_ERR_NACK;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms == 60u);
    assert(g_fake_transaction_count == 2u);

    /* 第二种失败发生在FAULT_STATUS.B7=1后写80h W1C的阶段；同样进入10ms退避。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_TCPC_INIT;
    ctx.now_ms = 75u;
    ctx.deadline_ms = 75u;
    ctx.tcpc_init_timeout_deadline_ms = 1000u;
    g_fake_regs[C_TCPCI_REG_POWER_STATUS][0] = 0x00u;
    g_fake_regs[C_TCPCI_REG_FAULT_STATUS][0] = 0x80u;
    g_fake_write_status[C_TCPCI_REG_FAULT_STATUS] = TCPM_ERR_NACK;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms == 85u);
    assert(g_fake_transaction_count == 3u);
}

static void test_config_rejects_unsupported_capability_before_writes(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    fake_prepare_valid_config();
    fake_set16(C_TCPCI_REG_DEVICE_CAP1, 0x0200u);
    ctx.state = C_TCPM_STATE_CONFIG;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_CAP_UNSUPPORTED);
    assert(g_fake_transaction_count == 10u);
    assert_transaction(9u, FAKE_TX_READ, C_TCPCI_REG_STD_OUT_CAP, 1u, 0u, 0u);
}

static void test_config_preserves_register_transaction_order(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    fake_prepare_valid_config();
    ctx.state = C_TCPM_STATE_CONFIG;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(ctx.vendor_id == 0x2D79u);
    assert(ctx.product_id == 0x6021u);
    assert(ctx.device_id == 0x0001u);
    assert(ctx.usb_typec_revision == 0x0120u);
    assert(ctx.usb_pd_revision == 0x0330u);
    assert(ctx.pd_interface_revision == 0x0120u);
    assert(ctx.device_cap1 == 0x06CDu);
    assert(g_fake_transaction_count == 20u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_VENDOR_ID, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_PRODUCT_ID, 2u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_DEVICE_ID, 2u, 0u, 0u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_USBTYPEC_REV, 2u, 0u, 0u);
    assert_transaction(4u, FAKE_TX_READ, C_TCPCI_REG_USBPD_REV, 2u, 0u, 0u);
    assert_transaction(5u, FAKE_TX_READ, C_TCPCI_REG_PD_IF_REV, 2u, 0u, 0u);
    assert_transaction(6u, FAKE_TX_READ, C_TCPCI_REG_DEVICE_CAP1, 2u, 0u, 0u);
    assert_transaction(7u, FAKE_TX_READ, C_TCPCI_REG_DEVICE_CAP2, 2u, 0u, 0u);
    assert_transaction(8u, FAKE_TX_READ, C_TCPCI_REG_STD_IN_CAP, 1u, 0u, 0u);
    assert_transaction(9u, FAKE_TX_READ, C_TCPCI_REG_STD_OUT_CAP, 1u, 0u, 0u);
    /* 能力读取完成后必须直接配置标准TCPCI运行寄存器。 */
    assert_transaction(10u, FAKE_TX_READ, C_TCPCI_REG_ALERT_MASK, 2u,
                       0u, 0u);
    assert_transaction(11u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT_MASK, 2u,
                       0x7Fu, 0x4Eu);
    assert_transaction(12u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_STATUS_MASK, 1u,
                       C_TCPM_INIT_POWER_STATUS_MASK, 0u);
    assert_transaction(13u, FAKE_TX_WRITE, C_TCPCI_REG_FAULT_STATUS_MASK, 1u,
                       0xA1u, 0u); /* 默认CAP2.B0=0，不放通VCONN过流。 */
    assert_transaction(14u, FAKE_TX_WRITE, C_TCPCI_REG_TCPC_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(15u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(16u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x23u, 0u); /* B5=1：未连接先停报警，B6=0保留测量。 */
    assert_transaction(17u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(18u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       0x65u, 0u);
    assert_transaction(19u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       0x99u, 0u);
}

static void test_identity_read_failure_stops_before_next_register(void)
{
    /* 表驱动不能交换寄存器、跨地址拼读，或忽略中途失败继续配置。
       独立列出总线地址与宽度，逐笔注入NACK验证立即退出及10ms退避。 */
    static const uint8_t regs[] = {
        0x00u, 0x02u, 0x04u, 0x06u, 0x08u,
        0x0Au, 0x24u, 0x26u, 0x28u, 0x29u
    };
    size_t failed;
    size_t i;

    for (failed = 0u; failed < sizeof(regs); ++failed) {
        tcpm_context_t ctx = {0};
        fake_reset();
        fake_prepare_valid_config();
        ctx.state = C_TCPM_STATE_CONFIG;
        ctx.now_ms = 900u;
        ctx.device_cap2 = 0xFFFFu;
        g_fake_read_status[regs[failed]] = TCPM_ERR_NACK;

        tcpm_state_step(&ctx);

        assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
        assert(ctx.deadline_ms == 910u);
        assert(g_fake_transaction_count == failed + 1u);
        for (i = 0u; i <= failed; ++i) {
            assert_transaction(i, FAKE_TX_READ, regs[i],
                               (i < 8u) ? 2u : 1u, 0u, 0u);
        }
        /* 失败的16位读取不能覆盖原缓存；成功的CAP2必须写到正确成员。 */
        assert(ctx.device_cap2 == ((failed <= 7u) ? 0xFFFFu : 0u));
    }
}

static void test_config_enters_poll_only_after_all_writes_succeed(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    fake_prepare_valid_config();
    g_fake_write_status[C_TCPCI_REG_TCPC_CONTROL] = TCPM_ERR_NACK;
    ctx.state = C_TCPM_STATE_CONFIG;

    tcpm_state_step(&ctx);

    /* 配置期任一标准寄存器写失败必须进入已有I2C_ERROR并退避，不能留在
       CONFIG中满速重放全部专有/标准寄存器。 */
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(g_fake_transaction_count == 15u);
}

static void test_power_control_fault_classification_and_error_latching(void)
{
    tcpm_context_t ctx = {0};
    size_t transaction_count;

    fake_reset();
    fake_prepare_valid_config();
    g_fake_power_control_sticky = true;
    ctx.state = C_TCPM_STATE_CONFIG;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_POWER_CTRL_ERROR);
    transaction_count = g_fake_transaction_count;
    tcpm_state_step(&ctx);
    /* POWER_CTRL_ERROR是诊断中转态，下一轮进入I2C_ERROR；恢复入口必须先检查
       残留电源路径，不能直接回INIT清掉旧上下文。 */
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms == C_TCPM_I2C_RECOVERY_RETRY_MS);
    assert(g_fake_transaction_count == transaction_count);

    fake_reset();
    fake_prepare_valid_config();
    g_fake_power_control_sticky = true;
    g_fake_regs[C_TCPCI_REG_FAULT_STATUS][0] = 0x01u;
    ctx.state = C_TCPM_STATE_CONFIG;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);

    fake_reset();
    fake_prepare_valid_config();
    g_fake_power_control_sticky = true;
    g_fake_regs[C_TCPCI_REG_FAULT_STATUS][0] = 0x81u;
    ctx.state = C_TCPM_STATE_CONFIG;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_TCPC_RESET_ERROR);

    transaction_count = g_fake_transaction_count;
    tcpm_state_step(&ctx);
    /* TCPC_RESET_ERROR同样只保留一轮诊断状态，随后进入安全恢复。 */
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms == C_TCPM_I2C_RECOVERY_RETRY_MS);
    assert(g_fake_transaction_count == transaction_count);
}

static void test_all_register_reset_fault_restarts_tcpc_initialization(void)
{
    tcpm_context_t ctx = {0};

    /* FAULT_STATUS.B7 表示 TCPC 所有寄存器均已恢复默认值。TCPM 不能继续沿用
       “已附着/已协商”的本地缓存，必须回到 INIT 并重新下发完整配置。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_FAULT);
    fake_set8(C_TCPCI_REG_FAULT_STATUS, 0x80u);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_INIT);
    assert(!ctx.attached);
    assert(!ctx.cc_connected);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_FAULT_STATUS, 1u,
                       0u, 0u);
}

static void test_protocol_error_requests_tcpc_hard_reset(void)
{
    tcpm_context_t ctx = {0};

    /* 普通 PD 消息不可恢复地失败时，TCPM 必须请求 TCPC 在 CC 线上发送 Hard Reset，
       而不是无限停留在 PROTOCOL_ERROR。Hard Reset 的 TRANSMIT 值为 05h。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_PROTOCOL_ERROR;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;

    tcpm_state_step(&ctx);

    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       0x05u, 0u);
}

static void test_hard_reset_tx_result_timeout_restarts_tcpc(void)
{
    tcpm_context_t ctx = {0};

    /* TCPC 已接受 TRANSMIT=05h 但始终没有回报 TxSuccess/TxFailed 时，TCPM 不能
       永久停在 PROTOCOL_ERROR。到达发送结果等待上限后必须放弃旧会话并重新初始化。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_PROTOCOL_ERROR;
    ctx.now_ms = 100u;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;

    tcpm_state_step(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_HARD_RESET);

    ctx.now_ms = 129u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
    assert(g_fake_transaction_count == 1u);

    ctx.now_ms = 130u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
}

static void test_i2c_error_state_reinitializes_controller_after_delay(void)
{
    tcpm_context_t ctx = {0};

    /* 进入 I2C_ERROR 后先等待固定退避时间，再重新执行 I2C 初始化和 TCPC 探测。
       初始化仍失败时不得紧密循环访问总线；成功后才回到 PROBE_TCPC。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_I2C_ERROR;
    ctx.now_ms = 200u;
    ctx.deadline_ms = 210u;

    tcpm_state_step(&ctx);
    assert(g_fake_init_count == 0u);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);

    ctx.now_ms = 210u;
    g_fake_init_status = TCPM_ERR_BUS;
    tcpm_state_step(&ctx);
    assert(g_fake_init_count == 1u);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms == 220u);

    ctx.now_ms = 220u;
    g_fake_init_status = TCPM_OK;
    tcpm_state_step(&ctx);
    assert(g_fake_init_count == 2u);
    assert(ctx.state == C_TCPM_STATE_PROBE_TCPC);
}

static void test_tcpc_init_timeout_and_alert_low_zero_enter_backoff(void)
{
    tcpm_context_t ctx = {0};

    /* TCPCInitializationStatus.B6若持续超过1秒，不能永久每1ms读取1Eh。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_TCPC_INIT;
    ctx.now_ms = C_TCPM_TCPC_INIT_TIMEOUT_MS;
    ctx.deadline_ms = C_TCPM_TCPC_INIT_TIMEOUT_MS;
    ctx.tcpc_init_timeout_deadline_ms = C_TCPM_TCPC_INIT_TIMEOUT_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms ==
           C_TCPM_TCPC_INIT_TIMEOUT_MS + C_TCPM_I2C_RECOVERY_RETRY_MS);
    assert(g_fake_transaction_count == 0u);

    /* Alert#持续为低而ALERT=0000h是线路/TCPC状态矛盾。允许连续确认三次，
       第三次转入退避恢复，禁止主循环永远只读10h。 */
    fake_reset();
    memset(&g_tcpm, 0, sizeof(g_tcpm));
    g_tcpm.state = C_TCPM_STATE_POLL;
    g_tcpm_host_alert_line_low = true;
    tcpm_poll();
    assert(g_tcpm.state == C_TCPM_STATE_POLL);
    assert(g_tcpm.alert_zero_while_low_count == 1u);
    tcpm_poll();
    assert(g_tcpm.alert_zero_while_low_count == 2u);
    tcpm_poll();
    assert(g_tcpm.state == C_TCPM_STATE_I2C_ERROR);
    assert(g_tcpm.alert_zero_while_low_count ==
           C_TCPM_ALERT_ZERO_WHILE_LOW_LIMIT);
    assert(g_fake_transaction_count == C_TCPM_ALERT_ZERO_WHILE_LOW_LIMIT);
}

static void test_i2c_recovery_closes_residual_source_before_probe(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_I2C_ERROR;
    ctx.now_ms = 10u;
    ctx.deadline_ms = 10u;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x1Cu);
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x01u);

    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_I2C_RECOVERY_DISCHARGE);
    assert(ctx.i2c_recovery_source_cleanup);
    assert(!ctx.i2c_recovery_sink_cleanup);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0x00u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SRC_VBUS, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x10u, 0u);

    /* 只有POWER_STATUS确认Source/VBUS均撤销、20h确认vSafe0V后，才允许
       清旧上下文并回PROBE；不能带着残留Source路径直接重新Look4Connection。 */
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x08u);
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 0x01u);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROBE_TCPC);
    assert(!ctx.attached);
    assert_transaction(5u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(6u, FAKE_TX_READ, C_TCPCI_REG_EXTENDED_STATUS, 1u,
                       0u, 0u);
}

static void test_stable_attach_is_alert_driven_without_periodic_i2c(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.now_ms = 60000u;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_orientation_cc2 = false;

    /* TCPCI正常运行依赖Alert#上报CC/电源变化。稳定连接且没有告警、去抖、
       建压或放电等待时，即使已经运行很久，也不得主动轮询1Dh/1Eh。 */
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(g_fake_transaction_count == 0u);
}

static void test_source_cc_debounce_and_vbus_attach_order(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.now_ms = 10u;
    /* 本用例验证Source建压后的标准VBUS_VOLTAGE确认顺序。 */
    ctx.device_cap1 =
        (uint16_t)(C_TCPCI_DEVICE_CAP1_VBUS_MEASUREMENT_ALARM_MASK |
                   C_TCPCI_DEVICE_CAP1_SOURCE_VCONN_MASK);
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    ctx.device_cap1_decoded.source_vconn = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_CC_STATUS);
    /* CC1=Rd是有效通信线，CC2=Ra表示线缆需要由未使用CC2获得VCONN。
       最终方向锁定后必须先置POWER_CONTROL.B0，再建立Source VBUS。 */
    fake_set8(C_TCPCI_REG_CC_STATUS,
              (uint8_t)(TCPM_CC_STATUS_CC1_RD | C_TCPM_CC2_SRC_RA));
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x00u);

    tcpm_state_step(&ctx);

    assert(ctx.cc_connected);
    assert(!ctx.cc_result_sink);
    assert(!ctx.cc_orientation_cc2);
    assert(ctx.cc_debounce_active);
    assert(!ctx.cc_confirm_due);
    assert(ctx.cc_confirm_deadline_ms == 110u);
    assert(!ctx.alert_pending);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u, 0x01u, 0u);

    ctx.now_ms = 109u;
    tcpm_cc_step(&ctx);
    assert(ctx.cc_debounce_active);
    assert(!ctx.cc_confirm_due);

    ctx.now_ms = 110u;
    tcpm_cc_step(&ctx);
    assert(!ctx.cc_debounce_active);
    assert(ctx.cc_confirm_due);
    tcpm_state_step(&ctx);

    assert(ctx.source_vbus_wait);
    assert(ctx.vconn_source);
    assert(ctx.vconn_stable_deadline_ms ==
           (110u + C_TCPM_VCONN_STABLE_MS));
    assert(ctx.source_vbus_deadline_ms ==
           (110u + C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS));
    assert(g_fake_transaction_count == 11u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(4u, FAKE_TX_READ, C_TCPCI_REG_EXTENDED_STATUS, 1u, 0u, 0u);
    assert_transaction(5u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       C_TCPCI_ROLE_SRC_CC1_RP_3A, 0u);
    assert_transaction(6u, FAKE_TX_WRITE, C_TCPCI_REG_TCPC_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(7u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(8u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x01u, 0u);
    assert_transaction(9u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_ENABLE_VBUS_DET, 0u);
    assert_transaction(10u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_SRC_VBUS_DEFAULT, 0u);

    /* 77h 后没有 POWER_STATUS 告警时必须零事务等待，不得恢复原来
       每 1 ms 读 1Eh 的轮询。 */
    ctx.now_ms = 111u;
    tcpm_state_step(&ctx);
    assert(ctx.source_vbus_wait);
    assert(g_fake_transaction_count == 11u);

    /* TCPC 可能先报告 DetectionEnabled+SourcingVbus，而带容性负载的 VBUS
       尚未越过 VbusPresent 阈值。这次中间告警只能 W1C 并继续等待。 */
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u <<
                         C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT)));
    tcpm_state_step(&ctx);
    assert(ctx.source_vbus_wait);
    assert(!ctx.attached);
    assert(g_fake_transaction_count == 14u);
    assert_transaction(11u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(12u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(13u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_POWER_STATUS, 0u);

    /* VBUS先越过阈值、但VCONNPresent仍为0时，说明活动线缆供电尚未建立。
       只能W1C本次PowerStatus并继续等待，不能提前发送Source_Capabilities。 */
    ctx.now_ms = 200u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u <<
                         C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT)));
    tcpm_state_step(&ctx);
    assert(ctx.source_vbus_wait);
    assert(!ctx.attached);
    assert(g_fake_transaction_count == 17u);
    assert_transaction(14u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(15u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u,
                       0u, 0u);
    assert_transaction(16u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_POWER_STATUS, 0u);

    /* VBUS和VCONN都真正建立后 TCPC 再次上报PowerStatus，此时才允许
       打开自动放电保护、配置 GoodCRC 角色并进入启动期SOP'发现。
       测试故意把告警放在安全截止点，确保“告警优先”，不会边界误关断。 */
    ctx.now_ms = 110u + C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u <<
                        C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT)));
    tcpm_state_step(&ctx);

    assert(ctx.attached);
    assert(ctx.cc_mos_allowed);
    assert(!ctx.source_vbus_wait);
    assert(!ctx.cc_confirm_due);
    assert(ctx.state == C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(g_fake_transaction_count == 25u);
    assert_transaction(17u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(18u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u,
                       0u, 0u);
    assert_transaction(19u, FAKE_TX_READ, C_TCPCI_REG_VBUS_VOLTAGE, 2u,
                       0u, 0u);
    assert_transaction(20u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(21u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x11u, 0u);
    assert_transaction(22u, FAKE_TX_WRITE, C_TCPCI_REG_MESSAGE_HEADER_INFO, 1u,
                       C_TCPCI_MSG_HDR_SRC_DFP, 0u);
    assert_transaction(23u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET, 0u);
    assert_transaction(24u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_POWER_STATUS, 0u);
    /* VCONN在110ms已开启，当前时刻早已超过50ms稳定期。下一轮必须先把
       RECEIVE_DETECT扩展到SOP'，再发送Discover Identity，不能先发SourceCap。 */
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 29u);
    assert_transaction(25u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0u, 0u);
    assert_transaction(26u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       C_TCPCI_RECEIVE_DETECT_SOP_PRIME_HARD_RESET, 0u);
    assert_transaction_data(
        27u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
        (const uint8_t[]){0x06u, 0x8Fu, 0x10u,
                          0x01u, 0xA0u, 0x00u, 0xFFu},
        7u);
    assert_transaction(28u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_PRIME_RETRY2, 0u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY);

    /* 启动期只进行一次策略提交。TCPC内部重试后仍TxFailed时不Hard Reset，
       下一轮立即回退发送安全5V/3A能力，并把线缆子状态留给合同后再尝试。 */
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    assert(g_fake_transaction_count == 29u);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_IDLE);
    assert_transaction_data(
        29u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
        (const uint8_t[]){0x06u, 0xA1u, 0x11u, 0x2Cu,
                          0x91u, 0x01u, 0x26u},
        7u);
    assert_transaction(30u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
}

static void test_source_attach_without_ra_keeps_vconn_disabled(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.now_ms = 10u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_CC_STATUS);
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_CC1_RD);
    /* 模拟上次异常会话残留 EnableVCONN=1。普通线缆的非有效 CC2 为 Open，
       二次确认后必须先把 B0 清零，不能继续向未使用 CC 驱动 VCONN。 */
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x01u);

    tcpm_state_step(&ctx);
    ctx.now_ms = 110u;
    tcpm_cc_step(&ctx);
    tcpm_state_step(&ctx);

    assert(ctx.source_vbus_wait);
    assert(!ctx.vconn_source);
    assert(g_fake_transaction_count == 11u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(4u, FAKE_TX_READ, C_TCPCI_REG_EXTENDED_STATUS, 1u, 0u, 0u);
    assert_transaction(5u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       C_TCPCI_ROLE_SRC_CC1_RP_3A, 0u);
    assert_transaction(6u, FAKE_TX_WRITE, C_TCPCI_REG_TCPC_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(7u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(8u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(9u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_ENABLE_VBUS_DET, 0u);
    assert_transaction(10u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_SRC_VBUS_DEFAULT, 0u);
    assert(g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] == 0x00u);
}

static void test_cc_debounce_does_not_block_hard_reset_or_fault(void)
{
    tcpm_context_t ctx = {0};

    /* 第一次 CC_STATUS 已经启动 100 ms 去抖，但此时 TCPC 上报 Hard Reset。
       POLL 必须先读取 ALERT 并立即进入恢复，不能等到二次 CC_STATUS 读取时刻。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.now_ms = 10u;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_debounce_active = true;
    ctx.cc_confirm_deadline_ms = 110u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVED_HARD_RESET);
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT, 0u);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_HARD_RESET_RECOVERY);
    assert(!ctx.hard_reset_received);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_DETECT, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVED_HARD_RESET, 0u);
    assert(ctx.hard_reset_phase == C_TCPM_HR_WAIT_OFF_DELAY);
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0u);

    /* Fault 同样不受 CC 去抖影响。普通故障的正确顺序是读 ALERT、读并 W1C
       FAULT_STATUS，最后 W1C 外层 ALERT.Fault；处理后仍保留原去抖截止点。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_POLL;
    ctx.now_ms = 10u;
    ctx.cc_debounce_active = true;
    ctx.cc_confirm_deadline_ms = 110u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_FAULT);
    fake_set8(C_TCPCI_REG_FAULT_STATUS, 0x01u);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(ctx.cc_debounce_active);
    assert(ctx.cc_confirm_deadline_ms == 110u);
    assert(!ctx.alert_pending);
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_FAULT_STATUS, 1u,
                       0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_FAULT_STATUS, 1u,
                       0x01u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x00u, 0x02u);
}

static void test_level_low_alert_allows_receive_buffer_to_be_consumed(void)
{
    static const uint8_t goodcrc[] = {0x03u, 0x00u, 0x81u, 0x00u};

    /* ReceiveSOP 尚未 W1C 时 Alert# 会一直为低。第一轮只读 ALERT 并锁存
       rx_pending；第二轮必须读取 RECEIVE_BUFFER，不能因 PB2 仍低而再次只读
       ALERT。这里同时保持 cc_debounce_active，证明 RX 也不会被 CC 去抖阻塞。 */
    fake_reset();
    memset(&g_tcpm, 0, sizeof(g_tcpm));
    g_tcpm.state = C_TCPM_STATE_POLL;
    g_tcpm.attached = true;
    g_tcpm.cc_connected = true;
    g_tcpm.cc_debounce_active = true;
    g_tcpm.cc_confirm_deadline_ms = 100u;
    g_tcpm_host_alert_line_low = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVE_SOP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, goodcrc,
                   (uint8_t)sizeof(goodcrc));

    tcpm_poll();
    assert(g_tcpm.rx_pending);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);

    tcpm_poll();
    assert(!g_tcpm.rx_pending);
    assert(g_tcpm.cc_debounce_active);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 4u,
                       0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP,
                       0u);
}

static void test_sink_cc_vbus_and_path_attach_order(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.now_ms = 20u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_CC_STATUS);
    fake_set8(C_TCPCI_REG_CC_STATUS, 0x11u);
    /* 初始 Sink 是 VCONN Sink。即使上次会话异常残留 B0=1，也必须在
       EnableVbusDetect 之前清零；后续只允许把 B4 自动断开放电置 1。 */
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x01u);

    tcpm_state_step(&ctx);
    assert(ctx.cc_result_sink);
    assert(!ctx.cc_orientation_cc2);
    assert(ctx.cc_confirm_deadline_ms == 120u);

    ctx.now_ms = 120u;
    tcpm_cc_step(&ctx);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SINK_VBUS);
    assert(ctx.sink_vbus_wait);
    assert(ctx.sink_vbus_deadline_ms ==
           (120u + C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS));
    assert(g_fake_transaction_count == 9u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       C_TCPCI_ROLE_SNK_CC1_RD, 0u);
    assert_transaction(5u, FAKE_TX_WRITE, C_TCPCI_REG_TCPC_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(6u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(7u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(8u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_ENABLE_VBUS_DET, 0u);

    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT)));
    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(!ctx.sink_vbus_wait);
    assert(ctx.sink_path_wait);
    assert(ctx.sink_path_enabled);
    assert(g_fake_transaction_count == 13u);
    assert_transaction(9u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(10u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(11u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x02u, 0u);
    assert_transaction(12u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_SINK_VBUS, 0u);

    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT)));
    tcpm_state_step(&ctx);

    assert(ctx.attached);
    assert(ctx.cc_result_sink);
    assert(!ctx.cc_mos_allowed);
    assert(!ctx.sink_path_wait);
    assert(!ctx.cc_confirm_due);
    assert(g_fake_transaction_count == 19u);
    assert_transaction(13u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(14u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(15u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x10u, 0u);
    assert_transaction(16u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x02u, 0u);
    assert_transaction(17u, FAKE_TX_WRITE, C_TCPCI_REG_MESSAGE_HEADER_INFO, 1u,
                       C_TCPCI_MSG_HDR_SNK_UFP, 0u);
    assert_transaction(18u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET, 0u);
}

static void test_fault_and_tx_alerts_are_consumed_before_w1c(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT,
               (uint16_t)(C_TCPCI_ALERT_FAULT |
                          C_TCPCI_ALERT_TX_FAILED |
                          C_TCPCI_ALERT_TX_DISCARDED |
                          C_TCPCI_ALERT_TX_SUCCESS));
    fake_set8(C_TCPCI_REG_FAULT_STATUS, 0x21u);

    tcpm_state_step(&ctx);

    assert(ctx.fault_status == 0u);
    assert(ctx.tx_result_pending);
    assert(ctx.tx_status == C_TCPCI_ALERT_TX_EVENTS);
    assert(ctx.alert == 0u);
    assert(g_fake_transaction_count == 5u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_FAULT_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_FAULT_STATUS, 1u,
                       0x21u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x00u, 0x02u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_TX_EVENTS, 0u);
}

static void test_receive_sop_is_not_cleared_before_task6_consumes_buffer(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVE_SOP);

    tcpm_state_step(&ctx);

    assert(ctx.rx_pending);
    assert((ctx.alert & C_TCPCI_ALERT_RECEIVE_SOP) != 0u);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
}

static void test_sink_hard_reset_w1c_precedes_vbus_recovery(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.sink_path_enabled = true;
    ctx.rx_pending = true;
    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.pd_message_id = 3u;
    ctx.pd_message_id = 5u;
    ctx.pd_retry_count = 2u;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVED_HARD_RESET);
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT,
              C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_HARD_RESET_RECOVERY);
    assert(ctx.attached);
    assert(ctx.cc_result_sink);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.pd_retry_count == 0u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_NONE);
    assert(!ctx.sink_path_enabled);
    /* Sink 进入恢复状态前必须先用 DisableSinkVbus(44h) 断开旧 Sink 通路，
       随后立即 W1C ReceivedHardReset.B3，让 Alert# 释放并能报告恢复期的新事件。 */
    assert(g_fake_transaction_count == 5u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_DETECT, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0x00u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u, 0x44u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVED_HARD_RESET, 0u);

    /* 先观察旧电源下降；仅出现0Ch不能跳过该阶段。 */
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0Cu);
    tcpm_state_step(&ctx);
    assert(!ctx.sink_rearm_sent);
    assert(count_command_writes(C_TCPCI_CMD_SINK_VBUS) == 0u);
    ctx.now_ms += 5u;
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x08u);
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 1u);
    tcpm_state_step(&ctx);
    assert(ctx.hard_reset_phase == C_TCPM_HR_WAIT_5V);
    ctx.now_ms += 5u;
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0Cu);
    tcpm_state_step(&ctx);
    assert(ctx.sink_rearm_sent && ctx.sink_path_enabled);
    assert(count_command_writes(C_TCPCI_CMD_SINK_VBUS) == 1u);
    ctx.now_ms += 5u;
    tcpm_state_step(&ctx);
    assert(count_command_writes(C_TCPCI_CMD_SINK_VBUS) == 1u);
    ctx.now_ms += 5u;
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0Du);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(!ctx.sink_rearm_sent && ctx.sink_path_enabled);
    assert(g_fake_regs[C_TCPCI_REG_MESSAGE_HEADER_INFO][0] == C_TCPCI_MSG_HDR_SNK_UFP);
    assert(g_fake_regs[C_TCPCI_REG_RECEIVE_DETECT][0] == C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);

    /* 如果 Hard Reset 发生在 55h 从未成功的阶段，sink_path_enabled=0，必须
       省略 44h。此时只读 ALERT/RECEIVE_DETECT 并 W1C HardReset。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.sink_path_enabled = false;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVED_HARD_RESET);
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT, 0u);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_HARD_RESET_RECOVERY);
    assert(!ctx.sink_path_enabled);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_DETECT, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVED_HARD_RESET, 0u);
}

static void test_alert_line_is_serviced_during_hard_reset_recovery(void)
{
    /* Hard Reset 恢复以前只会每轮读 POWER_STATUS，导致 Fault/CC 等新告警
       在最长 1 s 内不读 ALERT。本测试从真实 PB2 电平入口 tcpm_poll()
       触发，要求本轮第一笔事务必须是 ALERT(10h)，而非 POWER_STATUS(1Eh)。 */
    fake_reset();
    memset(&g_tcpm, 0, sizeof(g_tcpm));
    g_tcpm.state = C_TCPM_STATE_HARD_RESET_RECOVERY;
    g_tcpm.attached = true;
    g_tcpm.cc_connected = true;
    g_tcpm.cc_result_sink = true;
    g_tcpm.hard_reset_recovery_deadline_ms = 1000u;
    g_tcpm.hard_reset_phase = C_TCPM_HR_WAIT_SAFE0V;
    g_tcpm.hard_reset_phase_deadline_ms = 500u;
    g_tcpm.hard_reset_poll_deadline_ms = 5u;
    g_tcpm_host_alert_line_low = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_FAULT);
    fake_set8(C_TCPCI_REG_FAULT_STATUS, 0x01u);

    tcpm_poll();

    assert(g_tcpm.state == C_TCPM_STATE_HARD_RESET_RECOVERY);
    assert(!g_tcpm.alert_pending);
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_FAULT_STATUS, 1u,
                       0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_FAULT_STATUS, 1u,
                       0x01u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x00u, 0x02u);
}

static void test_source_detach_disables_path_before_restart(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_orientation_cc2 = false;
    ctx.cc_mos_allowed = true;
    ctx.now_ms = 77u;
    ctx.cc_confirm_deadline_ms = 88u;
    ctx.source_vbus_deadline_ms = 100u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_CC_STATUS);
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_OPEN);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_SOURCE_DETACH_BEGIN);
    assert(!ctx.attached);
    assert(!ctx.cc_mos_allowed);
    assert(!ctx.cc_result_sink);
    assert(!ctx.cc_orientation_cc2);
    assert(ctx.cc_confirm_deadline_ms == 77u);
    assert(ctx.source_vbus_deadline_ms == 77u);
    assert(g_fake_transaction_count == 3u);

    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT)));
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);
    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_SOURCE_DETACH_DISCHARGE);
    assert(g_fake_transaction_count == 8u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0x00u, 0u);
    assert_transaction(4u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(5u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SRC_VBUS, 0u);
    assert_transaction(6u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(7u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x10u, 0u);

    /* Source MOS 已关闭且 VBUS 已跌破 Present 阈值（1Eh=08h）时，仍可能
       留有高于 vSafe0V 的残余电压。正常 Source 拔线不得仅凭 08h 就重新
       Look4Connection；必须读到 20h.bit0=1。旧实现会在下面这一步错误地
       进入 POLL，因此这个断言专门防止该回归。 */
    ctx.power_status =
        (uint8_t)(1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT);
    ctx.power_status_from_alert = true;
    fake_set8(C_TCPCI_REG_POWER_STATUS, ctx.power_status);
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 0x00u);
    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_SOURCE_DETACH_DISCHARGE);
    assert_transaction(8u, FAKE_TX_READ, C_TCPCI_REG_EXTENDED_STATUS, 1u,
                       0u, 0u);

    /* 新增硬件放电通路把 VBUS 拉到 vSafe0V 后，TCPM 才允许清 B4、恢复
       DRP 并发送 Look4Connection。 */
    ctx.now_ms += C_TCPM_SOURCE_DISCHARGE_VSAFE0V_POLL_MS;
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 0x01u);
    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_POLL);
    assert_transaction(9u, FAKE_TX_READ, C_TCPCI_REG_EXTENDED_STATUS, 1u,
                       0u, 0u);
    assert_transaction(10u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    /* 先由“关闭VCONN且保留B4”辅助函数读一次1Ch；随后“确保B4=0”辅助函数
       再读、写、读回，因此这里有两次连续的 POWER_CONTROL 读取。 */
    assert_transaction(11u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(12u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(13u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(14u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       0x65u, 0u);
    assert_transaction(15u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_LOOK4CONNECTION, 0u);
}

static void test_sink_disconnect_ignores_vconn_and_debug_accessory_bits(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.sink_path_enabled = true;
    /* 模拟上一轮20V物理确认失败。组合断开快照中的CC Open必须解除锁定，
       否则重新插入后不会再次启动5秒目标请求。 */
    ctx.sink_auto_target_voltage_fault_latched = true;
    ctx.rx_pending = true;
    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT,
               (uint16_t)(C_TCPCI_ALERT_VBUS_SINK_DISCONNECT |
                          C_TCPCI_ALERT_POWER_STATUS |
                          C_TCPCI_ALERT_CC_STATUS));
    /* B1 VconnPresent 和 B7 DebugAccessoryConnected 合法置位时，B0/B2/B3
       仍满足“Sink path 已关、VBUS 已消失、检测仍开”，detach 必须完成。 */
    fake_set8(
        C_TCPCI_REG_POWER_STATUS,
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT) |
                  (1u <<
                   C_TCPM_POWER_STATUS_DEBUG_ACCESSORY_CONNECTED_BIT)));
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_OPEN);
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT,
              C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_SINK_DETACH_DISCHARGE);
    assert(!ctx.attached);
    assert(!ctx.rx_pending);
    assert(!ctx.tx_result_pending);
    assert(ctx.tx_status == 0u);
    assert(!ctx.sink_auto_target_voltage_fault_latched);
    assert(ctx.power_status_from_alert);
    assert(g_fake_transaction_count == 8u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0x00u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SINK_VBUS, 0u);
    assert_transaction(5u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(6u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x10u, 0u);
    assert_transaction(7u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x03u, 0x08u);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(!ctx.power_status_from_alert);
    assert(g_fake_transaction_count == 14u);
    assert_transaction(8u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(9u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(10u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(11u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(12u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       0x65u, 0u);
    assert_transaction(13u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_LOOK4CONNECTION, 0u);
}

static void test_cc2_role_detection_and_confirmation_stability(void)
{
    tcpm_context_t ctx = {0};

    ctx.cc_status = TCPM_CC_STATUS_CC2_RD;
    tcpm_cc_handle_report(&ctx);
    assert(ctx.cc_connected);
    assert(!ctx.cc_result_sink);
    assert(ctx.cc_orientation_cc2);

    tcpm_cc_clear_connection(&ctx);
    ctx.cc_status = 0x14u;
    tcpm_cc_handle_report(&ctx);
    assert(ctx.cc_connected);
    assert(ctx.cc_result_sink);
    assert(ctx.cc_orientation_cc2);

    ctx.cc_status = 0x11u;
    tcpm_cc_confirm_report(&ctx);
    assert(!ctx.cc_connected);
    assert(ctx.cc_result_sink);
    assert(ctx.cc_orientation_cc2);
}

static void test_false_cc_confirmation_restarts_drp_in_order(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_orientation_cc2 = false;
    ctx.cc_confirm_due = true;
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_OPEN);
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x00u);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(!ctx.cc_connected);
    assert(!ctx.cc_confirm_due);
    assert(g_fake_transaction_count == 5u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       0x65u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_LOOK4CONNECTION, 0u);
}

static void test_source_vbus_wait_is_alert_driven_with_safety_timeout(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.source_vbus_wait = true;
    ctx.source_vbus_deadline_ms = C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS - 1u;
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x00u);
    /* 超时最终确认故意返回18h：Source MOS已经开通，但VBUS仍未达到
       VBUSPresent阈值。TCPM必须先读到这个结果，再执行66h关断，而不能
       在不读取1Eh的情况下直接判定失败。 */
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u <<
                         C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT)));

    /* 安全截止时间之前且没有 Alert# 时不产生任何 I2C 事务。 */
    tcpm_state_step(&ctx);
    assert(ctx.source_vbus_wait);
    assert(g_fake_transaction_count == 0u);

    ctx.now_ms = C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS;
    tcpm_state_step(&ctx);

    /* 275 ms 到期先主动读取1Eh作最终确认。18h仍非就绪状态，随后才发出
       66h关断；此时66h尚未证明执行完成，所以不能在同一轮直接写入当前
       DRP的65h/99h。 */
    assert(ctx.state == C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE);
    assert(!ctx.source_vbus_wait);
    assert(ctx.source_discharge_deadline_ms ==
           C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS +
               C_TCPM_SOURCE_DISCHARGE_TIMEOUT_MS);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u,
                       0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SRC_VBUS, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0x00u, 0u);

    /* B4 或 B2 仍为1时必须等待TCPC的PowerStatus告警，不在两次告警之间连续
       轮询1Eh。这里模拟“Source MOS已变化、但VBUS仍未下降”的第一次告警。 */
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u <<
                         C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT)));
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE);
    assert(ctx.power_status_from_alert);
    assert(g_fake_transaction_count == 6u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(4u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(5u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x02u, 0x00u);

    /* 消费第一次快照后仍未安全；没有新告警时不得继续读取1Eh。 */
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE);
    assert(!ctx.power_status_from_alert);
    assert(g_fake_transaction_count == 6u);

    /* 典型 08h 表示检测仍开，但 Source path 和 VbusPresent 都已经撤销。
       模拟ADC下降沿产生的第二次PowerStatus告警；普通Source关断还必须
       继续读取20h确认vSafe0V，才允许检查AutoDischargeDisconnect并写入
       当前DRP配置65h/99h。 */
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)(1u <<
                        C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT));
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE);
    assert(ctx.power_status_from_alert);
    assert(g_fake_transaction_count == 9u);

    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 0x01u);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(g_fake_transaction_count == 14u);
    assert_transaction(6u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(7u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(8u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x02u, 0x00u);
    assert_transaction(9u, FAKE_TX_READ, C_TCPCI_REG_EXTENDED_STATUS, 1u,
                       0u, 0u);
    assert_transaction(10u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(11u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(12u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       0x65u, 0u);
    assert_transaction(13u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_LOOK4CONNECTION, 0u);
}

static void test_cc_candidate_change_restarts_full_debounce_window(void)
{
    tcpm_context_t ctx = {0};

    /* 要防止的回归：第一次检测到CC1.Rd后，若100ms窗口内改为CC2.Rd，
       新方向不能沿用第一次的截止点；必须从第二次稳定快照重新等待完整100ms。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.now_ms = 10u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_CC_STATUS);
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_CC1_RD);
    tcpm_state_step(&ctx);
    assert(ctx.cc_confirm_deadline_ms == 110u);
    assert(!ctx.cc_orientation_cc2);

    ctx.now_ms = 50u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_CC_STATUS);
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_CC2_RD);
    tcpm_state_step(&ctx);

    assert(ctx.cc_debounce_active);
    assert(!ctx.cc_confirm_due);
    assert(ctx.cc_orientation_cc2);
    assert(ctx.cc_confirm_deadline_ms == 150u);
}

static void test_source_vbus_wait_cc_open_starts_safe_source_shutdown(void)
{
    tcpm_context_t ctx = {0};

    /* 要防止的回归：77h已经可能打开Source MOS、但1Ch尚未到达时发生CC断开，
       不能只清软件标志而遗留非DRP/带电端口；必须先进入Source关断序列。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.source_vbus_wait = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_orientation_cc2 = false;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_CC_STATUS);
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_OPEN);
    tcpm_state_step(&ctx);

    assert(!ctx.source_vbus_wait);
    assert(ctx.state == C_TCPM_STATE_SOURCE_DETACH_BEGIN);
}

static void test_cc_confirmation_i2c_failure_enters_backoff(void)
{
    tcpm_context_t ctx = {0};

    /* 要防止的回归：CC二次确认读1Dh失败后不能在POLL中满速重读；应进入统一
       I2C_ERROR并从当前时刻等待10ms。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.now_ms = 20u;
    ctx.cc_confirm_due = true;
    g_fake_read_status[C_TCPCI_REG_CC_STATUS] = TCPM_ERR_NACK;
    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms == 20u + C_TCPM_I2C_RECOVERY_RETRY_MS);
}

/* VCONN 清位只在确有需要时写硬件；任何 I2C 失败都保留软件角色。 */
static void test_disable_vconn_commit_boundaries(void)
{
    unsigned int mode;
    for (mode = 0u; mode < 4u; ++mode) {
        tcpm_context_t ctx = {0};
        fake_reset();
        ctx.vconn_source = true;
        ctx.vconn_stable_deadline_ms = 123u;
        ctx.now_ms = 456u;
        fake_set8(C_TCPCI_REG_POWER_CONTROL, mode == 0u ? 0x70u : 0x71u);
        if (mode == 2u) {
            g_fake_read_status[C_TCPCI_REG_POWER_CONTROL] = TCPM_ERR_NACK;
        } else if (mode == 3u) {
            g_fake_write_status[C_TCPCI_REG_POWER_CONTROL] = TCPM_ERR_NACK;
        }
        assert(tcpm_disable_vconn_keep_auto_discharge(&ctx) == (mode < 2u));
        assert(ctx.vconn_source == (mode >= 2u));
        assert(ctx.vconn_stable_deadline_ms == (mode < 2u ? 456u : 123u));
        assert(g_fake_write_attempts[C_TCPCI_REG_POWER_CONTROL] ==
               ((mode == 1u || mode == 3u) ? 1u : 0u));
        if (mode < 2u) {
            assert(g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] == 0x70u);
        }
    }
    fake_reset();
    assert(!tcpm_disable_vconn_keep_auto_discharge(NULL));
    assert(g_fake_transaction_count == 0u);
}

/* 精简放电状态前固定边界：无告警不轮询，到期读失败不能重启 DRP。 */
static void test_discharge_status_read_boundaries(void)
{
    static const tcpm_state_t states[] = {
        C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE,
        C_TCPM_STATE_SOURCE_DETACH_DISCHARGE,
        C_TCPM_STATE_SINK_DETACH_DISCHARGE
    };
    unsigned int i;

    for (i = 0u; i < sizeof(states) / sizeof(states[0]); ++i) {
        tcpm_context_t ctx = {0};
        fake_reset();
        ctx.state = states[i];
        ctx.power_status = 0x1Du;
        ctx.source_discharge_deadline_ms = 1000u;
        ctx.now_ms = 999u;
        tcpm_state_step(&ctx);
        assert(ctx.state == states[i]);
        assert(g_fake_transaction_count == 0u);

        /* 已保存的告警快照必须先消费；此轮不能再读一次 1Eh。 */
        ctx.power_status_from_alert = true;
        tcpm_state_step(&ctx);
        assert(!ctx.power_status_from_alert);
        assert(g_fake_transaction_count == 0u);

        /* 恰好到期且已有缓存时，复用快照判定超时，不额外读 1Eh。 */
        ctx.now_ms = 1000u;
        ctx.power_status_from_alert = true;
        tcpm_state_step(&ctx);
        assert(!ctx.power_status_from_alert);
        assert(ctx.state == C_TCPM_STATE_POWER_CTRL_ERROR);
        assert(g_fake_transaction_count == 0u);

        ctx.state = states[i];
        g_fake_read_status[C_TCPCI_REG_POWER_STATUS] = TCPM_ERR_NACK;
        tcpm_state_step(&ctx);
        assert(ctx.state == C_TCPM_STATE_POWER_CTRL_ERROR);
        assert(g_fake_transaction_count == 1u);
        assert_transaction(0u, FAKE_TX_READ,
                           C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    }
}

static void test_source_shutdown_timeout_never_restarts_drp(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE;
    ctx.source_discharge_deadline_ms = C_TCPM_SOURCE_DISCHARGE_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_SOURCE_DISCHARGE_TIMEOUT_MS;
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u <<
                         C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT)));

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_POWER_CTRL_ERROR);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
}

static void test_power_status_mask_enters_sink_detach_with_extra_bits(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.sink_path_enabled = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    /* 8Ah 的 B1/B7 是允许的附加状态；只要 B0=0、B2=0、B3=1，仍应判定
       Sink VBUS 已断开并进入 SINK_DETACH_DISCHARGE。 */
    fake_set8(
        C_TCPCI_REG_POWER_STATUS,
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT) |
                  (1u <<
                   C_TCPM_POWER_STATUS_DEBUG_ACCESSORY_CONNECTED_BIT)));
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x10u);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_SINK_DETACH_DISCHARGE);
    assert(ctx.power_status_from_alert);
    assert(g_fake_transaction_count == 6u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0x00u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SINK_VBUS, 0u);
    assert_transaction(4u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(5u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x02u, 0x00u);
}

static void test_sink_power_09_starts_disconnect_before_b0_clears(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.cc_orientation_cc2 = false;
    ctx.sink_path_enabled = true;
    ctx.alert_pending = true;
    /* 复现实测组合告警：B0=CCStatus、B1=PowerStatus同时置位。 */
    fake_set16(C_TCPCI_REG_ALERT,
               (uint16_t)(C_TCPCI_ALERT_CC_STATUS |
                          C_TCPCI_ALERT_POWER_STATUS));
    /* 锁定CC1仍暂时显示Rp，故CC分支只读取并确认本次快照，不自行断开。 */
    fake_set8(C_TCPCI_REG_CC_STATUS, 0x11u);
    /* 09h表示检测开启、VBUSPresent已清零，但SinkingVbus仍为1。 */
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u <<
                         C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT)));
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x10u);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_SINK_DETACH_DISCHARGE);
    assert(!ctx.attached);
    assert(!ctx.sink_path_enabled);
    assert(g_fake_transaction_count == 8u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    /* CC详情保存后先只清本快照的B0。 */
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_CC_STATUS, 0u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0x00u, 0u);
    /* B0仍为1，所以必须主动发送44h，不能只清PowerStatus后继续等待。 */
    assert_transaction(5u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SINK_VBUS, 0u);
    assert_transaction(6u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    /* 此处只清尚未消费的PowerStatus，禁止再次W1C已经处理过的CCStatus。 */
    assert_transaction(7u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_POWER_STATUS, 0u);
}

static void test_sink_power_09_is_not_detach_during_hard_reset_recovery(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_HARD_RESET_RECOVERY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.sink_path_enabled = true;
    ctx.hard_reset_recovery_deadline_ms = 1000u;
    ctx.hard_reset_phase = C_TCPM_HR_WAIT_SAFE0V;
    ctx.hard_reset_phase_deadline_ms = 650u;
    ctx.hard_reset_poll_deadline_ms = 5u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u <<
                         C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT)));

    tcpm_state_step(&ctx);

    /* Hard Reset期间的掉压由专用恢复状态管理，不能被普通09h逻辑覆盖。 */
    assert(ctx.state == C_TCPM_STATE_HARD_RESET_RECOVERY);
    assert(ctx.attached);
    assert(ctx.sink_path_enabled);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_POWER_STATUS, 0u);
}

static void test_sink_detach_mask_still_requires_b0_and_b2_clear(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_SINK_DETACH_DISCHARGE;
    ctx.source_discharge_deadline_ms = 1000u;
    ctx.power_status_from_alert = true;
    ctx.power_status =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT) |
                  (1u <<
                   C_TCPM_POWER_STATUS_DEBUG_ACCESSORY_CONNECTED_BIT));

    /* B1/B7 应被忽略，但 B0 SinkingVbus 仍为 1 时绝不能提前恢复 DRP。 */
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_SINK_DETACH_DISCHARGE);

    ctx.power_status_from_alert = true;
    ctx.power_status =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT) |
                  (1u <<
                   C_TCPM_POWER_STATUS_DEBUG_ACCESSORY_CONNECTED_BIT));
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_POLL);
}

static void test_auto_discharge_fault_latches_detach_error(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_SOURCE_DETACH_DISCHARGE;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_FAULT);
    fake_set8(C_TCPCI_REG_FAULT_STATUS,
              (uint8_t)(1u << C_TCPM_FAULT_AUTO_DISCHARGE_FAILED_BIT));

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_POWER_CTRL_ERROR);
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_FAULT_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_FAULT_STATUS, 1u,
                       (uint8_t)(1u << C_TCPM_FAULT_AUTO_DISCHARGE_FAILED_BIT),
                       0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x00u, 0x02u);
}

static void test_zero_fault_snapshot_is_still_consumed_before_alert(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_FAULT);
    fake_set8(C_TCPCI_REG_FAULT_STATUS, 0x00u);

    tcpm_state_step(&ctx);

    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_FAULT_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_FAULT_STATUS, 1u,
                       0x00u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x00u, 0x02u);
}

static void test_source_timeout_does_not_restart_if_disable_fails(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.source_vbus_wait = true;
    ctx.source_vbus_deadline_ms = C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS;
    g_fake_write_status[C_TCPCI_REG_COMMAND] = TCPM_ERR_NACK;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(!ctx.alert_pending);
    assert(ctx.deadline_ms ==
           (C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS +
            C_TCPM_I2C_RECOVERY_RETRY_MS));
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u,
                       0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SRC_VBUS, 0u);
}

static void test_sink_detach_discards_rx_with_combined_w1c_mask(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_result_sink = true;
    ctx.sink_path_enabled = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT,
               (uint16_t)(C_TCPCI_ALERT_VBUS_SINK_DISCONNECT |
                          C_TCPCI_ALERT_RX_BUFFER_OVERFLOW |
                          C_TCPCI_ALERT_TX_SUCCESS));
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x10u);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_SINK_DETACH_DISCHARGE);
    assert(!ctx.tx_result_pending);
    assert(ctx.tx_status == 0u);
    assert(g_fake_transaction_count == 7u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0x00u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SINK_VBUS, 0u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x00u, 0x08u);
    assert_transaction(5u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x04u, 0x04u);
    assert_transaction(6u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_TX_SUCCESS, 0u);
}

static void test_alert_arriving_during_snapshot_read_is_not_lost(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_TX_SUCCESS);
    g_fake_alert_race_ctx = &ctx;

    tcpm_state_step(&ctx);

    assert(ctx.tx_result_pending);
    assert(ctx.alert_pending);
    assert(g_fake_transaction_count == 2u);
}

static void test_sink_vbus_command_nack_enters_i2c_backoff(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_SINK_VBUS;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.cc_orientation_cc2 = false;
    ctx.cc_confirm_due = true;
    ctx.sink_vbus_wait = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_POWER_STATUS);
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT)));
    g_fake_write_status[C_TCPCI_REG_COMMAND] = TCPM_ERR_NACK;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(!ctx.sink_vbus_wait);
    assert(!ctx.sink_path_wait);
    assert(!ctx.sink_path_enabled);
    assert(ctx.cc_confirm_due);
    assert(ctx.deadline_ms == C_TCPM_I2C_RECOVERY_RETRY_MS);
    assert(g_fake_transaction_count == 4u);
}

static void test_pd_header_pdo_and_sink_contract_path(void)
{
    static const uint8_t source_caps[] = {
        /* PDO1 第4字节 06h：B26 USB通信能力=1，B25 DRD=1。 */
        0x07u, 0x00u, 0xA1u, 0x11u, 0xC8u, 0x90u, 0x01u, 0x06u
    };
    static const uint8_t request_tx[] = {
        0x06u, 0x82u, 0x10u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    static const uint8_t accept[] = {0x03u, 0x00u, 0xA3u, 0x03u};
    static const uint8_t ps_rdy[] = {0x03u, 0x00u, 0xA6u, 0x05u};
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_result_sink = true;
    ctx.device_cap1 = C_TCPCI_DEVICE_CAP1_VBUS_MEASUREMENT_ALARM_MASK;
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.rx_pending = true;
    ctx.alert = (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                           C_TCPCI_ALERT_RX_BUFFER_OVERFLOW);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, source_caps,
                   (uint8_t)sizeof(source_caps));

    tcpm_pd_handle_rx(&ctx);

    assert(ctx.state == C_TCPM_STATE_SEND_REQUEST);
    assert(ctx.got_source_cap);
    assert(!ctx.rx_pending);
    assert(memcmp(ctx.pending_pdo,
                  (const uint8_t[]){0xC8u, 0x90u, 0x01u, 0x06u}, 4u) == 0);
    assert(ctx.partner_usb_comm);
    assert(ctx.partner_drd);
    assert(!ctx.usb_data_path_enabled);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 8u,
                       0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP,
                       C_TCPCI_ALERT_RX_BUFFER_OVERFLOW_H);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_WAIT_REQUEST_TX);
    assert(ctx.request_sent);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_REQUEST);
    assert(g_fake_transaction_count == 4u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             request_tx, (uint8_t)sizeof(request_tx));
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);

    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_RESPONSE);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_REQUEST_DELIVERED);
    assert(ctx.pd_message_id == 1u);
    assert(!ctx.tx_result_pending);

    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, accept,
                   (uint8_t)sizeof(accept));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_PS_RDY);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_ACCEPT_RECEIVED);

    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, ps_rdy,
                   (uint8_t)sizeof(ps_rdy));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_POWER_READY);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_capability_valid);
    /* PS_RDY只表示对端声称完成转换；在POWER_STATUS和ADC确认前，候选合同
       只能保存在pending字段，不能提前提交为active合同。 */
    assert(ctx.pending_voltage_50mv == 100u);
    assert(ctx.active_voltage_50mv == 0u);

    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT)));
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_POWER_READY);
    assert(ctx.sink_vbus_adc_valid_samples == 1u);
    ctx.now_ms += C_TCPM_SINK_VBUS_ADC_SAMPLE_INTERVAL_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.power_available);
    assert(ctx.active_voltage_50mv == 100u);
    assert(ctx.active_current_10ma == 200u);
}

static void test_shared_i2c_recovery_keeps_original_context_side_effects(void)
{
    void (*const entries[])(tcpm_context_t *) = {
        tcpm_schedule_i2c_recovery, tcpm_enter_i2c_error
    };
    unsigned i;
    for (i = 0u; i < 2u; ++i) {
        tcpm_context_t ctx = {0}, expected;
        fake_reset();
        ctx.state = C_TCPM_STATE_READY;
        ctx.now_ms = 0xFFFFFFFCu;
        ctx.alert_pending = true;
        ctx.rx_pending = true;
        ctx.tx_result_pending = true;
        ctx.tx_status = 0x40u;
        ctx.pd_tx_kind = C_TCPM_PD_TX_REQUEST;
        ctx.pd_message_id = 5u;
        ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
        ctx.attached = true;
        ctx.sink_path_enabled = true;
        ctx.usb_data_path_enabled = true;
        ctx.active_voltage_50mv = 400u;
        memcpy(&expected, &ctx, sizeof(ctx));
        expected.state = C_TCPM_STATE_I2C_ERROR;
        expected.deadline_ms = 6u; /* FFFFFFFCh+10ms自然回绕到6，不是立即重试。 */
        if (i == 1u) { expected.alert_pending = false; }
        entries[i](&ctx);
        /* 两个入口仅这几处字段允许变化；RX/TX/MessageID/合同及MOS记录全部保留。
           可捕获把“仅退避”误换成“清告警再退避”，或提前清空协议会话的回归。 */
        assert(memcmp(&ctx, &expected, sizeof(ctx)) == 0);
        assert(g_fake_transaction_count == 0u);
        assert(g_tcpm_host_usb_path_disable_count == 0u);
    }
}

static void test_dr_swap_connection_guards_match_all_three_entries(void)
{
    /* 防止合并条件时漏掉任一门控：公开发送、Ready首次发起、到期重试三条
       路径都不能在角色/合同/供电/对端能力不符时发DR_Swap。0为允许发送的对照。 */
    unsigned entry, invalid;
    for (entry = 0u; entry < 3u; ++entry) {
        for (invalid = 0u; invalid <= 12u; ++invalid) {
            tcpm_context_t ctx = {0};
            fake_reset();
            ctx.state = entry == 2u ? C_TCPM_STATE_WAIT_DR_SWAP_RETRY
                                    : C_TCPM_STATE_READY;
            ctx.attached = true;
            ctx.cc_connected = true;
            ctx.cc_result_sink = true;
            ctx.pd_data_role_initialized = true;
            ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
            ctx.power_capability_valid = true;
            ctx.power_available = true;
            ctx.partner_usb_comm = true;
            ctx.partner_drd = true;
            ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_COMPLETE;
            /* 此矩阵只测试DR门控；身份查询已结束，避免另一合法AMS干扰计数。 */
            ctx.partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_DONE;
            switch (invalid) {
            case 1u: ctx.attached = false; break;
            case 2u: ctx.cc_connected = false; break;
            case 3u: ctx.cc_result_sink = false; break;
            case 4u: ctx.pd_data_role_initialized = false; break;
            case 5u: ctx.pd_data_role_dfp = true; break;
            case 6u: ctx.pd_contract_state = 0u; break;
            case 7u: ctx.power_capability_valid = false; break;
            case 8u: ctx.power_available = false; break;
            case 9u: ctx.partner_usb_comm = false; break;
            case 10u: ctx.partner_drd = false; break;
            case 11u: ctx.usb_data_path_enabled = true; break;
            case 12u: ctx.pr_swap_in_progress = true; break;
            default: break;
            }
            if (entry == 0u) {
                assert(tcpm_pd_send_dr_swap(&ctx) ==
                       (invalid == 0u ? TCPM_OK : TCPM_ERR_BUSY));
            } else {
                assert(tcpm_pd_state_step(&ctx));
            }
            assert((ctx.pd_tx_kind == C_TCPM_PD_TX_DR_SWAP) == (invalid == 0u));
            assert(g_fake_transaction_count == (invalid == 0u ? 3u : 0u));
            assert(count_command_writes(C_TCPCI_CMD_DISABLE_SINK_VBUS) == 0u);
        }
    }
}

static void test_pd_active_dr_swap_send_precheck_and_header(void)
{
    static const uint8_t dr_swap_id0[] = {0x02u, 0x89u, 0x00u};
    static const uint8_t dr_swap_id1[] = {0x02u, 0x89u, 0x02u};
    tcpm_context_t ctx = {0};

    /* 构造已经完成 Source_Capabilities -> Request -> Accept -> PS_RDY，
       并完成本地 VBUS 测量确认的 PE_SNK_Ready。初始 Data Role 必须为 UFP，
       且 USB 数据许可保持关闭。 */
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.partner_usb_comm = true;
    ctx.partner_drd = true;
    ctx.usb_data_path_enabled = false;

    fake_reset();
    assert(tcpm_pd_send_dr_swap(&ctx) == TCPM_OK);
    assert(ctx.dr_swap_request_sent);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_DR_SWAP);
    assert(!ctx.pd_data_role_dfp);
    assert(!ctx.usb_data_path_enabled);
    assert(g_fake_transaction_count == 3u);
    /* TRANSMIT前先确认ALERT为空，再用TCPM本地MessageID写入完整报文。 */
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction_data(1u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             dr_swap_id0, (uint8_t)sizeof(dr_swap_id0));
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
    assert(count_command_writes(C_TCPCI_CMD_RESET_TRANSMIT_BUFFER) == 0u);

    /* Header不能固定为0089h。当前MessageID=1时，高字节B3..1应变为02h。 */
    fake_reset();
    ctx.pd_tx_kind = C_TCPM_PD_TX_NONE;
    ctx.dr_swap_request_sent = false;
    ctx.pd_message_id = 1u;
    assert(tcpm_pd_send_dr_swap(&ctx) == TCPM_OK);
    assert_transaction_data(1u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             dr_swap_id1, (uint8_t)sizeof(dr_swap_id1));

    /* ALERT里仍有ReceiveSOP时，本轮只允许读10h并重新锁存告警任务；
       绝不能写51h/50h覆盖待处理消息。 */
    fake_reset();
    ctx.pd_tx_kind = C_TCPM_PD_TX_NONE;
    ctx.dr_swap_request_sent = false;
    ctx.alert_pending = false;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVE_SOP);
    assert(tcpm_pd_send_dr_swap(&ctx) == TCPM_ERR_BUSY);
    assert(ctx.alert_pending);
    assert(!ctx.dr_swap_request_sent);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);

    /* 已经锁存上一条发送结果时连10h都不抢读，必须先由既有前台任务清除。 */
    fake_reset();
    ctx.alert_pending = false;
    ctx.tx_result_pending = true;
    assert(tcpm_pd_send_dr_swap(&ctx) == TCPM_ERR_BUSY);
    assert(g_fake_transaction_count == 0u);
}

static void test_pd_active_dr_swap_first_tx_alerts(void)
{
    /* RECEIVE_BUFFER 内容依次为：ReadableByteCount=3、FrameType=SOP、
       Header=01A1h（一个意外上报、但结构完整的 GoodCRC 控制消息）。它只用于
       验证 TxDiscarded+ReceiveSOP 的读取/W1C 顺序，不参与 DR_Swap 响应策略。 */
    static const uint8_t unexpected_goodcrc[] = {
        0x03u, 0x00u, 0xA1u, 0x01u
    };
    tcpm_context_t ctx = {0};

    /* TxSuccessful：第一轮必须先读 ALERT=0040h 并精确 W1C 0040h；此时
       MessageID 仍不能提前变化。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.pd_tx_kind = C_TCPM_PD_TX_DR_SWAP;
    ctx.dr_swap_request_sent = true;
    ctx.pd_message_id = 0u;
    ctx.now_ms = 100u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_TX_SUCCESS);

    tcpm_state_step(&ctx);
    assert(ctx.tx_result_pending);
    assert(ctx.tx_status == C_TCPCI_ALERT_TX_SUCCESS);
    assert(ctx.pd_message_id == 0u);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_TX_SUCCESS, 0u);

    /* 第二轮才消费已经确认清除的成功结果。0040h 代表匹配 GoodCRC，故此时
       MessageID 加一并启动 SenderResponseTimer；角色和 USB 数据许可不变。 */
    tcpm_state_step(&ctx);
    assert(!ctx.tx_result_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.dr_swap_request_sent);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE);
    assert(ctx.pd_wait_deadline_ms ==
           100u + C_TCPM_SENDER_RESPONSE_TIMEOUT_MS);
    assert(!ctx.pd_data_role_dfp);
    assert(!ctx.usb_data_path_enabled);
    assert(g_fake_transaction_count == 2u);

    /* TxFailed：TCPC 已完成硬件重试仍没有 GoodCRC。W1C 后不得增加 MessageID，
       不得在同一处理函数内盲目重写 51h/50h。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.partner_usb_comm = true;
    ctx.partner_drd = true;
    ctx.pd_tx_kind = C_TCPM_PD_TX_DR_SWAP;
    ctx.dr_swap_request_sent = true;
    ctx.dr_swap_attempt_count = 1u;
    ctx.pd_message_id = 3u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_TX_FAILED);

    tcpm_state_step(&ctx);
    assert(ctx.tx_result_pending);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_TX_FAILED, 0u);
    tcpm_state_step(&ctx);
    assert(ctx.pd_message_id == 3u);
    assert(!ctx.dr_swap_request_sent);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_RETRY);
    assert(ctx.dr_swap_retry_deadline_ms == ctx.now_ms);
    assert(g_fake_transaction_count == 2u);

    /* ALERT=0024h：第一轮只读取 10h并锁存 RX/TX，不能提前单独清 0020h。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.partner_usb_comm = true;
    ctx.partner_drd = true;
    ctx.pd_tx_kind = C_TCPM_PD_TX_DR_SWAP;
    ctx.dr_swap_request_sent = true;
    ctx.dr_swap_attempt_count = 1u;
    ctx.pd_message_id = 5u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT,
               (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                          C_TCPCI_ALERT_TX_DISCARDED));
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, unexpected_goodcrc,
                   (uint16_t)sizeof(unexpected_goodcrc));

    tcpm_state_step(&ctx);
    assert(ctx.rx_pending);
    assert(ctx.tx_result_pending);
    assert(ctx.tx_status == C_TCPCI_ALERT_TX_DISCARDED);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);

    /* 第二轮单事务完整读取 30h 后，才把同一快照的 ReceiveSOP 和
       TxDiscarded 合并 W1C 为 0024h。 */
    tcpm_state_step(&ctx);
    assert(!ctx.rx_pending);
    assert(ctx.tx_result_pending);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(unexpected_goodcrc), 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       (uint8_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                                 C_TCPCI_ALERT_TX_DISCARDED),
                       0u);

    /* 第三轮先完成接收事件后的策略判断：保持原MessageID，并进入独立重试
       状态；不得在处理TxDiscarded的同一函数里立刻重写51h/50h。 */
    tcpm_state_step(&ctx);
    assert(!ctx.tx_result_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(ctx.pd_message_id == 5u);
    assert(!ctx.dr_swap_request_sent);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_RETRY);
    assert(ctx.dr_swap_retry_deadline_ms == ctx.now_ms);
    assert(g_fake_transaction_count == 3u);
}

static void test_pd_active_dr_swap_accept_is_saved_before_w1c(void)
{
    /* 对端 MessageID=5 时 Accept Header 为 0BA3h，而不是示例中的 01A3h。
       RECEIVE_BUFFER 按 Count、FrameType、Header低、高字节排列。 */
    static const uint8_t accept_id5[] = {
        0x03u, 0x00u, 0xA3u, 0x0Bu
    };
    static const uint8_t accept_id0[] = {
        0x03u, 0x00u, 0xA3u, 0x01u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.dr_swap_request_sent = true;
    ctx.dr_swap_accept_received = false;
    ctx.usb_data_path_enabled = false;
    ctx.now_ms = 110u;
    ctx.pd_wait_deadline_ms = 130u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVE_SOP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, accept_id5,
                   (uint16_t)sizeof(accept_id5));

    /* 第一轮只能读取 ALERT=0004h 并锁存 rx_pending。此时不能 W1C，
       否则 TCPC 可能连同 ReceiveSOP 一起清空尚未保存的接收缓冲区。 */
    tcpm_state_step(&ctx);
    assert(ctx.rx_pending);
    assert(!ctx.dr_swap_accept_received);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);

    /* 第二轮先用一次 I2C 事务完整读取 03 00 A3 0B，再精确 W1C 04 00。
       MessageID=5 必须通过字段解析被接受，不能固定比较整个 01A3h。 */
    tcpm_state_step(&ctx);
    assert(!ctx.rx_pending);
    assert(ctx.rx_frame_type == 0u);
    assert(ctx.rx_message_id == 5u);
    assert(ctx.rx_packet[0] == 0xA3u);
    assert(ctx.rx_packet[1] == 0x0Bu);
    assert(ctx.dr_swap_accept_received);
    assert(!ctx.dr_swap_request_sent);
    assert(ctx.state == C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED);
    assert(ctx.pd_wait_deadline_ms == ctx.now_ms);
    /* TCPC 自动 GoodCRC 使用的旧 Sink/UFP 身份在本步骤不能被修改。 */
    assert(!ctx.pd_data_role_dfp);
    assert(!ctx.usb_data_path_enabled);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(accept_id5), 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);

    /* 同样的Accept若不处于当前DR_Swap等待状态，不能误认为属于当前AMS；
       Ready中的非预期响应按PD3.x策略完整读取后主动发送Soft Reset重新同步。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, accept_id0,
                   (uint16_t)sizeof(accept_id0));

    tcpm_pd_handle_rx(&ctx);
    assert(!ctx.dr_swap_accept_received);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_TX);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET);
    assert(!ctx.rx_pending);
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(accept_id0), 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
}

static void test_pd_active_dr_swap_accept_updates_only_data_role(void)
{
    tcpm_context_t ctx = {0};
    uint8_t old_role_control;
    uint8_t old_power_control;
    uint8_t old_receive_detect;
    uint8_t old_message_id;

    fake_reset();
    ctx.state = C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.cc_orientation_cc2 = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.pd_message_id = 6u;
    ctx.dr_swap_accept_received = true;
    ctx.usb_data_path_enabled = false;

    /* 使用非零哨兵值，验证本步骤不会通过副作用改动电源、CC或接收配置。 */
    old_role_control = C_TCPCI_ROLE_SNK_CC2_RD;
    old_power_control = 0x10u;
    old_receive_detect = C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET;
    old_message_id = ctx.pd_message_id;
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_UFP);
    fake_set8(C_TCPCI_REG_ROLE_CONTROL, old_role_control);
    fake_set8(C_TCPCI_REG_POWER_CONTROL, old_power_control);
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT, old_receive_detect);

    tcpm_state_step(&ctx);

    /* PD3.0 Sink+DFP 必须只产生 A0 2E 0C。没有 ROLE_CONTROL、POWER_CONTROL、
       COMMAND、RECEIVE_DETECT 写入，也没有第二条 I2C 事务。 */
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_WRITE,
                       C_TCPCI_REG_MESSAGE_HEADER_INFO, 1u,
                       C_TCPCI_MSG_HDR_SNK_DFP, 0u);
    assert(g_fake_regs[C_TCPCI_REG_ROLE_CONTROL][0] == old_role_control);
    assert(g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] == old_power_control);
    assert(g_fake_regs[C_TCPCI_REG_RECEIVE_DETECT][0] == old_receive_detect);
    assert(count_command_writes(C_TCPCI_CMD_LOOK4CONNECTION) == 0u);
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0u);
    assert(count_command_writes(C_TCPCI_CMD_SINK_VBUS) == 0u);
    assert(ctx.pd_message_id == old_message_id);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.cc_result_sink);
    assert(ctx.pd_data_role_dfp);
    assert(!ctx.dr_swap_accept_received);
    assert(ctx.state == C_TCPM_STATE_READY);

    /* CC2方向必须传给板级 USB MUX/Host PHY 接口；只有接口返回成功才允许枚举。 */
    assert(g_tcpm_host_usb_path_enable_count == 1u);
    assert(g_tcpm_host_usb_path_orientation_cc2);
    assert(ctx.usb_data_path_enabled);

    /* 协议复位必须同步关闭已经开放的物理数据通路。 */
    tcpm_pd_reset_protocol(&ctx);
    assert(g_tcpm_host_usb_path_disable_count == 1u);
    assert(!ctx.usb_data_path_enabled);

    /* 板级硬件未就绪时，PD Data Role 仍按已接受的 DR_Swap 更新为 DFP，
       但软件许可保持关闭，Host不得枚举。默认产品实现正是该失败关闭行为。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.cc_orientation_cc2 = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.dr_swap_accept_received = true;
    g_tcpm_host_usb_path_enable_result = false;

    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_WRITE,
                       C_TCPCI_REG_MESSAGE_HEADER_INFO, 1u,
                       C_TCPCI_MSG_HDR_SNK_DFP, 0u);
    assert(ctx.pd_data_role_dfp);
    assert(!ctx.usb_data_path_enabled);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(g_tcpm_host_usb_path_enable_count == 1u);
    assert(!g_tcpm_host_usb_path_orientation_cc2);
}

static void test_pd_active_dr_swap_txsuccess_accept_combined_alert(void)
{
    /* Source/DFP/PD3、MessageID=2 的 Accept Header=05A3h。 */
    static const uint8_t accept_id2[] = {
        0x03u, 0x00u, 0xA3u, 0x05u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.cc_orientation_cc2 = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.pd_tx_kind = C_TCPM_PD_TX_DR_SWAP;
    ctx.dr_swap_request_sent = true;
    ctx.pd_message_id = 7u;
    ctx.alert_pending = true;
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_UFP);
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT,
              C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);
    fake_set16(C_TCPCI_REG_ALERT,
               (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                          C_TCPCI_ALERT_TX_SUCCESS));
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, accept_id2,
                   (uint16_t)sizeof(accept_id2));

    /* 第一轮读取 ALERT=0044h 后只能同时锁存 RX/TX。不能先单独 W1C 0040h，
       因为 ReceiveSOP 尚未保存。 */
    tcpm_state_step(&ctx);
    assert(ctx.rx_pending);
    assert(ctx.tx_result_pending);
    assert(ctx.tx_status == C_TCPCI_ALERT_TX_SUCCESS);
    assert(ctx.pd_message_id == 7u);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);

    /* 第二轮先完整读取 30h，再一次性 W1C 44 00。Accept 此时已经安全保存，
       但 TxSuccess 尚未进入策略层，所以发送 MessageID 仍为7。 */
    tcpm_state_step(&ctx);
    assert(!ctx.rx_pending);
    assert(ctx.tx_result_pending);
    assert(ctx.dr_swap_accept_received);
    assert(ctx.state == C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED);
    assert(ctx.pd_message_id == 7u);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(accept_id2), 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       (uint8_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                                 C_TCPCI_ALERT_TX_SUCCESS),
                       0u);

    /* 第三轮消费 TxSuccess：MessageID 7回绕到0，但不得把状态退回
       WAIT_DR_SWAP_RESPONSE，也不得重新启动已结束的响应定时器。 */
    tcpm_state_step(&ctx);
    assert(!ctx.tx_result_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.dr_swap_accept_received);
    assert(ctx.state == C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED);
    assert(g_fake_transaction_count == 3u);

    /* 第四轮才更新自动GoodCRC身份：TCPCI侧紧接着只出现2E 0C。 */
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 4u);
    assert_transaction(3u, FAKE_TX_WRITE,
                       C_TCPCI_REG_MESSAGE_HEADER_INFO, 1u,
                       C_TCPCI_MSG_HDR_SNK_DFP, 0u);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_data_role_dfp);
    assert(ctx.usb_data_path_enabled);
    assert(g_fake_regs[C_TCPCI_REG_RECEIVE_DETECT][0] ==
           C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);

    /* W1C 后 Alert# 若仍被 TCPC 拉低，不需要新的下降沿。每次 tcpm_poll()
       都会重新锁存电平并再次读取 ALERT(10h)。 */
    fake_reset();
    memset(&g_tcpm, 0, sizeof(g_tcpm));
    g_tcpm.state = C_TCPM_STATE_READY;
    g_tcpm_host_alert_line_low = true;
    fake_set16(C_TCPCI_REG_ALERT, 0u);

    tcpm_poll();
    tcpm_poll();
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
}

static void test_pd_active_dr_swap_wait_timeout_and_three_attempt_limit(void)
{
    static const uint8_t wait_id0[] = {
        0x03u, 0x00u, 0xACu, 0x01u
    };
    static const uint8_t dr_swap_id1[] = {
        0x02u, 0x89u, 0x02u
    };
    static const uint8_t dr_swap_id2[] = {
        0x02u, 0x89u, 0x04u
    };
    tcpm_context_t ctx = {0};

    /* 第一次主动请求已经提交并得到GoodCRC。TxSuccess必须先把MessageID从0
       加到1，再进入SenderResponseTimer；随后收到Wait时不能再次增加。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.partner_usb_comm = true;
    ctx.partner_drd = true;
    ctx.sink_path_enabled = true;
    ctx.pd_tx_kind = C_TCPM_PD_TX_DR_SWAP;
    ctx.dr_swap_request_sent = true;
    ctx.dr_swap_attempt_count = 1u;
    ctx.pd_message_id = 0u;
    ctx.now_ms = 10u;
    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;

    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE);

    /* 对端Wait Header=01ACh。完整读取和W1C后，本端至少等待100 ms，期间
       Sink合同、04h身份、Sink MOS和关闭的USB MUX全部保持不变。 */
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_UFP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, wait_id0,
                   (uint16_t)sizeof(wait_id0));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_RETRY);
    assert(ctx.dr_swap_response_received);
    assert(ctx.dr_swap_retry_deadline_ms ==
           10u + C_TCPM_DR_SWAP_WAIT_RETRY_MS);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.sink_path_enabled);
    assert(!ctx.usb_data_path_enabled);
    assert(g_fake_transaction_count == 2u);

    fake_reset();
    ctx.now_ms = 109u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_RETRY);
    assert(g_fake_transaction_count == 0u);

    /* 100 ms到期后重新写完整消息。MessageID=1，所以Header高字节为02h；
       提交成功后策略尝试数从1增加到2。 */
    ctx.now_ms = 110u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_DR_SWAP);
    assert(ctx.dr_swap_request_sent);
    assert(!ctx.dr_swap_response_received);
    assert(ctx.dr_swap_attempt_count == 2u);
    assert(ctx.pd_message_id == 1u);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction_data(1u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             dr_swap_id1, (uint16_t)sizeof(dr_swap_id1));
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);

    /* 第二次请求已得到GoodCRC但没有任何响应：MessageID已经加到2。
       SenderResponseTimer到期只能安排下一前台步骤重试，不发送Hard Reset。 */
    fake_reset();
    ctx.pd_tx_kind = C_TCPM_PD_TX_NONE;
    ctx.dr_swap_request_sent = true;
    ctx.pd_message_id = 2u;
    ctx.state = C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE;
    ctx.now_ms = 200u;
    ctx.pd_wait_deadline_ms = 200u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_RETRY);
    assert(ctx.dr_swap_retry_deadline_ms == 200u);
    assert(ctx.pd_message_id == 2u);
    assert(count_command_writes(C_TCPCI_CMD_RESET_TRANSMIT_BUFFER) == 0u);

    tcpm_state_step(&ctx);
    assert(ctx.dr_swap_attempt_count == 3u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_DR_SWAP);
    assert_transaction_data(1u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             dr_swap_id2, (uint16_t)sizeof(dr_swap_id2));

    /* 第三次最终TxFailed：MessageID仍为2，达到三次上限后锁定本连接。
       不进入PROTOCOL_ERROR，不写Hard Reset，不关闭Sink MOS。 */
    fake_reset();
    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.dr_swap_retry_blocked);
    assert(ctx.dr_swap_attempt_count == C_TCPM_DR_SWAP_MAX_ATTEMPTS);
    assert(ctx.pd_message_id == 2u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.sink_path_enabled);
    assert(!ctx.usb_data_path_enabled);
    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SINK_VBUS) == 0u);
    assert(g_fake_transaction_count == 0u);
    assert(tcpm_pd_send_dr_swap(&ctx) == TCPM_ERR_BUSY);
    assert(g_fake_transaction_count == 0u);
}

static void test_pd_active_dr_swap_reject_and_not_supported_stop_connection(void)
{
    static const uint8_t reject_id0[] = {
        0x03u, 0x00u, 0xA4u, 0x01u
    };
    static const uint8_t not_supported_id1[] = {
        0x03u, 0x00u, 0xB0u, 0x03u
    };
    tcpm_context_t ctx = {0};

    /* 本端主动DR_Swap已经TxSuccess，所以MessageID在进入响应等待前已经是1。
       Reject只结束本连接数据角色交换，不撤销供电合同。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.partner_usb_comm = true;
    ctx.partner_drd = true;
    ctx.sink_path_enabled = true;
    ctx.dr_swap_request_sent = true;
    ctx.dr_swap_attempt_count = 1u;
    ctx.pd_message_id = 1u;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_UFP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, reject_id0,
                   (uint16_t)sizeof(reject_id0));

    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.dr_swap_response_received);
    assert(ctx.dr_swap_retry_blocked);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.sink_path_enabled);
    assert(!ctx.pd_data_role_dfp);
    assert(!ctx.usb_data_path_enabled);
    assert(g_fake_regs[C_TCPCI_REG_MESSAGE_HEADER_INFO][0] ==
           C_TCPCI_MSG_HDR_SNK_UFP);
    assert(tcpm_pd_send_dr_swap(&ctx) == TCPM_ERR_BUSY);

    /* Not_Supported采用相同终止策略。对端MessageID不参与本端发送编号，
       本端仍保留此前TxSuccess已经推进后的MessageID=4。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.partner_usb_comm = true;
    ctx.partner_drd = true;
    ctx.sink_path_enabled = true;
    ctx.dr_swap_request_sent = true;
    ctx.dr_swap_attempt_count = 2u;
    ctx.pd_message_id = 4u;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_UFP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, not_supported_id1,
                   (uint16_t)sizeof(not_supported_id1));

    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.dr_swap_retry_blocked);
    assert(ctx.pd_message_id == 4u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.sink_path_enabled);
    assert(!ctx.pd_data_role_dfp);
    assert(!ctx.usb_data_path_enabled);
    assert(g_fake_transaction_count == 2u);
    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SINK_VBUS) == 0u);
}

static void test_pd_passive_dr_swap_sink_ufp_accept_waits_for_goodcrc(void)
{
    /* 对端为Source/DFP、PD3.0、MessageID=0的DR_Swap Header=01A9h。
       TCPCI RECEIVE_BUFFER顺序是Count、FrameType、Header低字节、高字节。 */
    static const uint8_t dr_swap_request[] = {
        0x03u, 0x00u, 0xA9u, 0x01u
    };
    /* 本端仍以旧角色Sink/UFP、PD3.0、MessageID=0回复Accept：Header=0083h。 */
    static const uint8_t accept_sink_ufp_id0[] = {
        0x02u, 0x83u, 0x00u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.cc_orientation_cc2 = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_UFP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, dr_swap_request,
                   (uint16_t)sizeof(dr_swap_request));

    tcpm_pd_handle_rx(&ctx);

    /* 必须先一次性读完30h，再W1C 04 00，最后写51h和50h。此时Accept只是
       提交给TCPC，尚未得到GoodCRC，所以Data Role和USB通路仍不能改变。 */
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(dr_swap_request), 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             accept_sink_ufp_id0,
                             (uint16_t)sizeof(accept_sink_ufp_id0));
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_DR_SWAP_ACCEPT);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_ACCEPT_TX);
    assert(!ctx.dr_swap_accept_received);
    assert(!ctx.pd_data_role_dfp);
    assert(!ctx.usb_data_path_enabled);
    assert(g_fake_regs[C_TCPCI_REG_MESSAGE_HEADER_INFO][0] ==
           C_TCPCI_MSG_HDR_SNK_UFP);

    /* TCPC收到对端对Accept的GoodCRC后上报0040h。第一轮读取并W1C告警；
       第二轮消费TxSuccessful、递增MessageID；第三轮才允许写2Eh=0Ch。 */
    fake_reset();
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_UFP);
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_TX_SUCCESS);

    tcpm_state_step(&ctx);
    assert(ctx.tx_result_pending);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_ACCEPT_TX);
    assert(!ctx.pd_data_role_dfp);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_TX_SUCCESS, 0u);

    tcpm_state_step(&ctx);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.dr_swap_accept_received);
    assert(ctx.state == C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED);
    assert(!ctx.pd_data_role_dfp);
    assert(!ctx.usb_data_path_enabled);
    assert(g_fake_transaction_count == 2u);

    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(2u, FAKE_TX_WRITE,
                       C_TCPCI_REG_MESSAGE_HEADER_INFO, 1u,
                       C_TCPCI_MSG_HDR_SNK_DFP, 0u);
    assert(ctx.pd_data_role_dfp);
    assert(ctx.usb_data_path_enabled);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(g_tcpm_host_usb_path_enable_count == 1u);
    assert(g_tcpm_host_usb_path_orientation_cc2);

    /* Accept若最终TxFailed，MessageID、2Eh和USB数据通路都必须保持旧值。
       供电合同仍有效，本端回到Sink/UFP Ready等待后续协议消息。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_WAIT_DR_SWAP_ACCEPT_TX;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.pd_tx_kind = C_TCPM_PD_TX_DR_SWAP_ACCEPT;
    ctx.pd_message_id = 3u;
    ctx.alert_pending = true;
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_UFP);
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_TX_FAILED);

    tcpm_state_step(&ctx);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 3u);
    assert(!ctx.dr_swap_accept_received);
    assert(!ctx.pd_data_role_dfp);
    assert(!ctx.usb_data_path_enabled);
    assert(g_tcpm_host_usb_path_enable_count == 0u);
    assert(g_fake_regs[C_TCPCI_REG_MESSAGE_HEADER_INFO][0] ==
           C_TCPCI_MSG_HDR_SNK_UFP);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_TX_FAILED, 0u);
}

static void test_pd_passive_vconn_swap_changes_only_vconn_role(void)
{
    /* 对端为Source/DFP、PD3.0、MessageID=0的VCONN_Swap Header=01ABh。
       本端当前为Sink/UFP且不是VCONN Source，应先用旧角色回复Accept。 */
    static const uint8_t vconn_swap_from_source[] = {
        0x03u, 0x00u, 0xABu, 0x01u
    };
    static const uint8_t accept_from_sink_ufp[] = {
        0x02u, 0x83u, 0x00u
    };
    static const uint8_t ps_rdy_from_new_vconn_source[] = {
        0x02u, 0x86u, 0x02u
    };
    /* 第二组覆盖相反方向：本端Source/DFP同时是原VCONN Source，对端
       Sink/UFP请求接管。对端成为新VCONN Source后使用ID=1发送PS_RDY。 */
    static const uint8_t vconn_swap_from_sink[] = {
        0x03u, 0x00u, 0x8Bu, 0x00u
    };
    static const uint8_t accept_from_source_dfp[] = {
        0x02u, 0xA3u, 0x01u
    };
    static const uint8_t ps_rdy_from_sink_ufp[] = {
        0x03u, 0x00u, 0x86u, 0x02u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.source_vconn = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x10u);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, vconn_swap_from_source,
                   (uint16_t)sizeof(vconn_swap_from_source));

    tcpm_pd_handle_rx(&ctx);

    /* 收包必须先完整读30h并W1C，随后才提交Accept；此时尚未收到Accept的
       GoodCRC，所以不得提前打开VCONN或改变任何Power/Data Role。 */
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(vconn_swap_from_source), 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            accept_from_sink_ufp,
                            (uint16_t)sizeof(accept_from_sink_ufp));
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_VCONN_SWAP_ACCEPT);
    assert(ctx.state == C_TCPM_STATE_WAIT_VCONN_SWAP_ACCEPT_TX);
    assert(!ctx.vconn_source);
    assert(ctx.cc_result_sink);
    assert(!ctx.pd_data_role_dfp);

    /* Accept获得GoodCRC后才能读改写POWER_CONTROL.B0。I2C ACK和回读只证明
       开关命令生效，仍要等待POWER_STATUS.VCONNPresent确认物理VCONN。 */
    ctx.now_ms = 100u;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.vconn_source);
    assert(ctx.state == C_TCPM_STATE_VCONN_SWAP_WAIT_VCONN_ON);
    assert((g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] & 0x01u) != 0u);
    assert(ctx.vconn_swap_deadline_ms ==
           (100u + C_TCPM_VCONN_SOURCE_ON_TIMEOUT_MS));

    /* VCONNPresent出现后由新的VCONN Source发送唯一一条PS_RDY；供电角色、
       数据角色、VBUS合同、ROLE_CONTROL和PlugOrientation均保持不变。 */
    ctx.power_status |=
        (uint8_t)(1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT);
    tcpm_state_step(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_VCONN_SWAP_PS_RDY);
    assert(ctx.state == C_TCPM_STATE_WAIT_VCONN_SWAP_PS_RDY_TX);
    assert_transaction_data(g_fake_transaction_count - 2u, FAKE_TX_WRITE,
                            C_TCPCI_REG_TX_BYTE_CNT,
                            ps_rdy_from_new_vconn_source,
                            (uint16_t)sizeof(ps_rdy_from_new_vconn_source));
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 2u);
    assert(ctx.vconn_source);
    assert(ctx.cc_result_sink);
    assert(!ctx.pd_data_role_dfp);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_available);

    /* 反方向：原VCONN Source必须Accept，规范不允许它回复Reject或Wait。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.vconn_source = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, vconn_swap_from_sink,
                   (uint16_t)sizeof(vconn_swap_from_sink));

    tcpm_pd_handle_rx(&ctx);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            accept_from_source_dfp,
                            (uint16_t)sizeof(accept_from_source_dfp));
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_VCONN_SWAP_ACCEPT);
    assert(ctx.vconn_source);

    /* Accept成功后仍保持VCONN，直到完整收到并W1C对端PS_RDY。 */
    ctx.now_ms = 200u;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY);
    assert(ctx.vconn_source);
    assert(ctx.pd_message_id == 1u);

    fake_reset();
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, ps_rdy_from_sink_ufp,
                   (uint16_t)sizeof(ps_rdy_from_sink_ufp));
    tcpm_pd_handle_rx(&ctx);

    /* 旧Source收到PS_RDY后只清POWER_CONTROL.B0，不发送第二条PS_RDY。 */
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(!ctx.vconn_source);
    assert((g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] & 0x01u) == 0u);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(!ctx.cc_result_sink);
    assert(ctx.pd_data_role_dfp);
    assert(g_fake_transaction_count == 5u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(ps_rdy_from_sink_ufp), 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x10u, 0u);
    assert_transaction(4u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
}

static void test_vconn_ps_rdy_header_guards_preserve_roles(void)
{
    /* 精简报头校验时，漏掉PowerRole/DataRole、版本、Extended、NDO或长度
       中任何一项，都不能让错误PS_RDY关闭本端VCONN。两种电源角色与两种
       数据角色交叉覆盖；VCONN交接不应依赖本机已是DFP。
       第一项为合法SOP PS_RDY，其余每项只破坏一个字段。 */
    static const struct {
        uint16_t header_xor;
        uint8_t count;
        uint8_t frame;
    } cases[] = {
        {0x0000u, 3u, 0u}, {0x0100u, 3u, 0u},
        {0x0020u, 3u, 0u}, {0x0080u, 3u, 0u},
        {0x8000u, 3u, 0u}, {0x1000u, 3u, 0u},
        {0x0000u, 7u, 0u}, {0x0000u, 3u, 2u}
    };
    /* 本机依次为Source/DFP、Sink/DFP、Source/UFP、Sink/UFP时，
       对端PS_RDY使用相反Power/Data Role，PD3.0、MessageID=0。 */
    static const uint16_t partner_headers[] = {
        0x0086u, 0x0186u, 0x00A6u, 0x01A6u
    };
    unsigned int role;
    unsigned int i;

    for (role = 0u; role < 4u; ++role) {
        for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
            tcpm_context_t ctx = {0};
            uint8_t packet[8] = {0};
            uint16_t header = partner_headers[role] ^
                              cases[i].header_xor;
            fake_reset();
            ctx.state = C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY;
            ctx.attached = true;
            ctx.cc_connected = true;
            ctx.cc_result_sink = (role & 1u) != 0u;
            ctx.pd_data_role_initialized = true;
            ctx.pd_data_role_dfp = role < 2u;
            ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
            ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
            ctx.pd_message_id = 5u;
            ctx.vconn_source = true;
            ctx.rx_pending = true;
            ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
            packet[0] = cases[i].count;
            packet[1] = cases[i].frame;
            packet[2] = (uint8_t)header;
            packet[3] = (uint8_t)(header >> 8u);
            fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);
            fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, packet,
                           (uint16_t)(cases[i].count + 1u));

            tcpm_pd_handle_rx(&ctx);

            assert(ctx.state == (i == 0u ? C_TCPM_STATE_READY :
                                         C_TCPM_STATE_PROTOCOL_ERROR));
            assert(ctx.vconn_source == (i != 0u));
            assert(g_fake_transaction_count == (i == 0u ? 5u : 2u));
            assert(ctx.cc_result_sink == ((role & 1u) != 0u));
            assert(ctx.pd_data_role_dfp == (role < 2u));
            assert(ctx.pd_message_id == 5u);
            assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
        }
    }
}

static void test_pd_active_vconn_swap_precedes_cable_discovery(void)
{
    /* 本端初始作为Sink完成合同并通过DR_Swap成为DFP后，若VCONN仍由对端
       提供，必须先通过普通SOP主动请求VCONN_Swap，不能直接在无VCONN时
       发送SOP' Discover Identity。PD3.0、Sink+DFP、MessageID=0的请求
       Header=00ABh；TxSuccess后MessageID才增加为1。 */
    static const uint8_t vconn_swap_from_sink_dfp[] = {
        0x02u, 0xABu, 0x00u
    };
    static const uint8_t accept_from_source_ufp[] = {
        0x03u, 0x00u, 0x83u, 0x01u
    };
    static const uint8_t ps_rdy_from_new_vconn_source[] = {
        0x02u, 0xA6u, 0x02u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.source_vconn = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_IDLE;
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x10u);

    tcpm_state_step(&ctx);

    /* 主动请求必须是本轮唯一发送：先写51h完整控制消息，再写50h=SOP；
       此时尚未获得GoodCRC，所以MessageID和VCONN角色都不能提前改变。 */
    assert(g_fake_transaction_count == 2u);
    assert_transaction_data(0u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            vconn_swap_from_sink_dfp,
                            (uint16_t)sizeof(vconn_swap_from_sink_dfp));
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
    assert(ctx.pd_tx_kind != C_TCPM_PD_TX_NONE);
    assert(ctx.state != C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 0u);
    assert(!ctx.vconn_source);

    /* TxSuccess只提交请求MessageID并开始SenderResponseTimer，不打开VCONN。 */
    ctx.now_ms = 100u;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.state != C_TCPM_STATE_READY);
    assert(!ctx.vconn_source);

    /* 收到Accept后才允许读改写B0。RX必须先完整读取30h并W1C，再执行
       POWER_CONTROL的读、写、回读；Power/Data Role和合同保持不变。 */
    fake_reset();
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x10u);
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, accept_from_source_ufp,
                   (uint16_t)sizeof(accept_from_source_ufp));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_VCONN_SWAP_WAIT_VCONN_ON);
    assert(ctx.vconn_source);
    assert((g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] & 0x01u) != 0u);
    assert(g_fake_transaction_count == 5u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(accept_from_source_ufp), 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);

    /* VCONNPresent确认后由新Source发送唯一PS_RDY；成功后回到Ready，
       cable_discovery_state重新保持IDLE，下一轮仍须等待tVCONNStable才会
       真正发送SOP'，不能在本轮连续占用发送缓冲区。 */
    ctx.power_status |=
        (uint8_t)(1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT);
    tcpm_state_step(&ctx);
    assert_transaction_data(g_fake_transaction_count - 2u, FAKE_TX_WRITE,
                            C_TCPCI_REG_TX_BYTE_CNT,
                            ps_rdy_from_new_vconn_source,
                            (uint16_t)sizeof(ps_rdy_from_new_vconn_source));
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 2u);
    assert(ctx.vconn_source);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_IDLE);
    assert(ctx.cc_result_sink);
    assert(ctx.pd_data_role_dfp);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_available);
}

static void test_pd_active_vconn_swap_reject_stops_this_connection(void)
{
    static const uint8_t reject_from_source_ufp[] = {
        0x03u, 0x00u, 0x84u, 0x01u
    };
    tcpm_context_t ctx = {0};
    uint16_t transaction_count_after_reject;
    uint8_t i;

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.source_vconn = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_IDLE;

    tcpm_state_step(&ctx);
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);

    fake_reset();
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, reject_from_source_ufp,
                   (uint16_t)sizeof(reject_from_source_ufp));
    tcpm_pd_handle_rx(&ctx);

    /* Reject明确结束本连接的主动VCONN请求。继续运行多个Ready周期也不得
       再写51h/50h；原显式供电合同和DFP角色必须保持。 */
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(!ctx.vconn_source);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    transaction_count_after_reject = g_fake_transaction_count;
    for (i = 0u; i < 5u; ++i) {
        ++ctx.now_ms;
        tcpm_state_step(&ctx);
    }
    /* VCONN交换不再重试，但现在允许转到普通SOP对端身份查询。 */
    /* 仅首次补读一次锁定CC检查SinkTxOK；未获许可不会写TX，也不会满速读。 */
    assert(g_fake_transaction_count == transaction_count_after_reject + 1u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.pd_data_role_dfp);
    assert(ctx.power_available);
}

static void test_vconn_discovery_uses_role_specific_power_ready(void)
{
    /* 抓住把Source误当Sink的回归：Source真实合同不会置power_available，
       应检查1Eh中的检测开启、Source通路及VBUS存在，而不是伪造受电许可。
       三种动作分别覆盖主动VCONN_Swap、已有VCONN的SOP'发现、无能力降级。 */
    static const struct {
        bool sink;
        bool available;
        uint8_t power;
        bool capability_valid;
        bool ready;
    } cases[] = {
        {false, false, 0x1Cu, true, true},
        {false, false, 0x9Cu, true, true}, /* DebugAccessory位不能干扰掩码比较。 */
        {false, true,  0x18u, true, false}, /* MOS开但VBUS未建立，不能被Sink标志放行。 */
        {false, true,  0x0Cu, true, false}, /* 只有外部VBUS，本端未Source。 */
        {false, true,  0x14u, true, false}, /* VBUS检测未开启。 */
        {true,  false, 0x0Du, true, false},
        {true,  true,  0x0Du, true, true},
        {false, false, 0x1Cu, false, false}, /* 两个角色都不得跳过合同参数确认。 */
        {true,  true,  0x0Du, false, false}
    };
    unsigned int i;
    uint8_t action;

    for (action = 0u; action < 3u; ++action) {
        for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
            tcpm_context_t ctx = {0};
            fake_reset();
            ctx.state = C_TCPM_STATE_READY;
            ctx.attached = true;
            ctx.cc_connected = true;
            ctx.cc_result_sink = cases[i].sink;
            ctx.pd_data_role_initialized = true;
            ctx.pd_data_role_dfp = true;
            ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
            ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
            ctx.power_capability_valid = cases[i].capability_valid;
            ctx.power_available = cases[i].available;
            ctx.power_status = cases[i].power;
            ctx.device_cap1_decoded.encoding_valid = true;
            ctx.device_cap1_decoded.source_vconn = (action != 2u);
            if (action == 1u) {
                ctx.vconn_source = true;
                ctx.power_status |= 0x02u; /* VCONN已建立且稳定等待已经到期。 */
            }
            assert(tcpm_pd_state_step(&ctx));
            if (!cases[i].ready) {
                assert(g_fake_transaction_count == 0u);
                assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
                assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_IDLE);
            } else if (action == 0u) {
                assert(g_fake_transaction_count == 2u);
                assert(ctx.state == C_TCPM_STATE_WAIT_VCONN_SWAP_REQUEST_TX);
                /* Source+DFP发送01ABh；Sink+DFP发送00ABh，均为MessageID=0。 */
                assert_transaction(0u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                                   3u, 0x02u, 0xABu);
                assert(g_fake_transactions[0].data[2] ==
                       (cases[i].sink ? 0x00u : 0x01u));
            } else if (action == 1u) {
                assert(g_fake_transaction_count == 4u);
                assert(ctx.pd_tx_kind == C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY);
                assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT,
                                   1u, C_TCPCI_TRANSMIT_SOP_PRIME_RETRY2, 0u);
            } else {
                assert(g_fake_transaction_count == 0u);
                assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
                assert(!ctx.cable_identity_valid);
            }
            assert(ctx.power_available == cases[i].available);
            assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
            assert(ctx.pd_data_role_dfp);
            assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0u);
            assert(count_command_writes(C_TCPCI_CMD_DISABLE_SINK_VBUS) == 0u);
        }
    }
}

static void test_pd_active_vconn_swap_txfailed_has_finite_retries(bool sink)
{
    tcpm_context_t ctx = {0};
    uint16_t transaction_count_after_limit;
    uint8_t attempt;

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = sink;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    /* Source不设置Sink受电许可，仍应执行原100ms退避及最多三次请求。 */
    ctx.power_available = sink;
    ctx.power_status = sink ? 0x0Du : 0x1Cu;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.source_vconn = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_IDLE;

    for (attempt = 0u; attempt < 3u; ++attempt) {
        tcpm_state_step(&ctx);
        assert(g_fake_transaction_count == (uint16_t)(2u * (attempt + 1u)));
        assert(ctx.pd_message_id == 0u);

        /* TCPC内部物理重试全部失败时，普通SOP MessageID不能递增。前两次
           进入100ms退避后重写完整51h/50h；第三次达到上限并停止本连接。 */
        ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
        ctx.tx_result_pending = true;
        tcpm_pd_handle_tx_result(&ctx);
        assert(ctx.pd_message_id == 0u);
        if (attempt < 2u) {
            assert(ctx.state != C_TCPM_STATE_READY);
            ctx.now_ms += 99u;
            tcpm_state_step(&ctx);
            assert(g_fake_transaction_count ==
                   (uint16_t)(2u * (attempt + 1u)));
            ++ctx.now_ms;
        }
    }

    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    transaction_count_after_limit = g_fake_transaction_count;
    ctx.now_ms += 1000u;
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == transaction_count_after_limit + 1u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.pd_data_role_dfp);
    assert(!ctx.vconn_source);
}

static void test_source_vconn_retry_stops_when_vbus_is_lost(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_status = 0x1Cu;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.source_vconn = true;
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 2u);
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_VCONN_SWAP_RETRY);

    /* 退避期间快照已经变为18h，即使误留Sink许可也不能再次发VCONN_Swap。
       此处只验证调度停止，不注入PowerStatus告警；真实电源恢复仍由原流程处理。 */
    ctx.power_status = 0x18u;
    ctx.power_available = true;
    ctx.now_ms = ctx.vconn_swap_deadline_ms;
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 2u);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(!ctx.vconn_swap_request_sent);
    assert(ctx.vconn_swap_attempt_count == 1u);
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 2u);
}

static void test_pd_drp_dfp_rejects_dr_swap_without_role_changes(void)
{
    /* 本端Sink+DFP时，对端必须是Source+UFP。MessageID=0、PD3.0的对端
       DR_Swap Header=0189h；本端按当前Sink+DFP生成Reject Header=00A4h。 */
    static const uint8_t source_ufp_dr_swap[] = {
        0x03u, 0x00u, 0x89u, 0x01u
    };
    static const uint8_t sink_dfp_reject[] = {
        0x02u, 0xA4u, 0x00u
    };
    /* 本端Source+DFP时，对端是Sink+UFP，DR_Swap Header=0089h；本端Reject
       必须保留Source Power Role位，所以Header=01A4h。 */
    static const uint8_t sink_ufp_dr_swap[] = {
        0x03u, 0x00u, 0x89u, 0x00u
    };
    static const uint8_t source_dfp_reject[] = {
        0x02u, 0xA4u, 0x01u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.usb_data_path_enabled = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_DFP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, source_ufp_dr_swap,
                   (uint16_t)sizeof(source_ufp_dr_swap));

    tcpm_pd_handle_rx(&ctx);

    /* Sink+DFP严格按“完整读30h→W1C 04 00→51h→50h”回复。
       Reject刚交给TCPC时仍不得改写2Eh或数据通路。 */
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(source_ufp_dr_swap), 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             sink_dfp_reject,
                             (uint16_t)sizeof(sink_dfp_reject));
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_DR_SWAP_REJECT);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_REJECT_TX);
    assert(ctx.pd_data_role_dfp);
    assert(ctx.usb_data_path_enabled);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(g_fake_regs[C_TCPCI_REG_MESSAGE_HEADER_INFO][0] ==
           C_TCPCI_MSG_HDR_SNK_DFP);

    /* Reject的TxSuccessful只递增MessageID并结束AMS，不得产生2Eh、板级USB、
       ROLE/POWER/COMMAND等任何额外事务。 */
    fake_reset();
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SNK_DFP);
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_TX_SUCCESS);
    tcpm_state_step(&ctx);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.pd_data_role_dfp);
    assert(ctx.usb_data_path_enabled);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(g_fake_regs[C_TCPCI_REG_MESSAGE_HEADER_INFO][0] ==
           C_TCPCI_MSG_HDR_SNK_DFP);
    assert(g_tcpm_host_usb_path_enable_count == 0u);
    assert(g_tcpm_host_usb_path_disable_count == 0u);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_TX_SUCCESS, 0u);

    /* 同一策略也必须覆盖Source+DFP，并由动态Header自动保留PowerRole=Source。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.usb_data_path_enabled = true;
    ctx.pd_message_id = 0u;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SRC_DFP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, sink_ufp_dr_swap,
                   (uint16_t)sizeof(sink_ufp_dr_swap));

    tcpm_pd_handle_rx(&ctx);
    assert(g_fake_transaction_count == 4u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             source_dfp_reject,
                             (uint16_t)sizeof(source_dfp_reject));
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_DR_SWAP_REJECT);
    assert(ctx.state == C_TCPM_STATE_WAIT_DR_SWAP_REJECT_TX);
    assert(g_fake_regs[C_TCPCI_REG_MESSAGE_HEADER_INFO][0] ==
           C_TCPCI_MSG_HDR_SRC_DFP);

    /* Reject若TxFailed，不增加MessageID；Source+DFP、Host数据和合同仍保持原状。 */
    fake_reset();
    fake_set8(C_TCPCI_REG_MESSAGE_HEADER_INFO, C_TCPCI_MSG_HDR_SRC_DFP);
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_TX_FAILED);
    tcpm_state_step(&ctx);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 0u);
    assert(!ctx.cc_result_sink);
    assert(ctx.pd_data_role_dfp);
    assert(ctx.usb_data_path_enabled);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(g_fake_regs[C_TCPCI_REG_MESSAGE_HEADER_INFO][0] ==
           C_TCPCI_MSG_HDR_SRC_DFP);
    assert(g_tcpm_host_usb_path_enable_count == 0u);
    assert(g_tcpm_host_usb_path_disable_count == 0u);
    assert(g_fake_transaction_count == 2u);
}

static void test_pd_sink_request_message_id_advances_only_after_goodcrc(void)
{
    static const uint8_t request_id0[] = {
        0x06u, 0x82u, 0x10u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    static const uint8_t request_id1[] = {
        0x06u, 0x82u, 0x12u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    static const uint8_t request_id7[] = {
        0x06u, 0x82u, 0x1Eu, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.cc_result_sink = true;
    ctx.source_pdo_count = 1u;
    memcpy(ctx.source_pdos[0],
           (const uint8_t[]){0xC8u, 0x90u, 0x01u, 0x06u}, 4u);

    /* 每次手动Request使用TCPM本地MessageID。TRANSMIT写成功只表示TCPC
       接受请求，尚未确认收到GoodCRC。 */
    assert(tcpm_pd_send_initial_target_request(&ctx) == TCPM_OK);
    assert(ctx.pd_message_id == 0u);
    assert_transaction_data(0u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            request_id0, (uint8_t)sizeof(request_id0));

    /* TCPC 上报 TxSuccess 才代表对端已经返回 GoodCRC，下一条新 Request
       必须改用 MessageID=1。 */
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.pd_message_id == 1u);

    ctx.request_sent = false;
    assert(tcpm_pd_send_initial_target_request(&ctx) == TCPM_OK);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            request_id1, (uint8_t)sizeof(request_id1));

    /* 最终发送失败表示没有收到 GoodCRC，编号不能递增。 */
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.pd_message_id == 1u);

    /* MessageID 只有 3 bit，7 成功发送后必须回到 0；协议复位也必须归零。 */
    ctx.pd_message_id = 7u;
    ctx.request_sent = false;
    assert(tcpm_pd_send_initial_target_request(&ctx) == TCPM_OK);
    assert_transaction_data(4u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            request_id7, (uint8_t)sizeof(request_id7));
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.pd_message_id == 0u);

    ctx.pd_message_id = 5u;
    tcpm_pd_reset_protocol(&ctx);
    assert(ctx.pd_message_id == 0u);
}

static void test_pd_receive_failure_and_oversize_do_not_w1c_unread_data(void)
{
    static const uint8_t partial_request[] = {
        0x07u, 0x00u, 0x82u, 0x10u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    uint8_t oversize[65] = {0};
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_result_sink = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    g_fake_read_status[C_TCPCI_REG_RECEIVE_BUFFER] = TCPM_ERR_NACK;

    tcpm_pd_handle_rx(&ctx);

    /* 地址阶段即NACK时尚未读取Count，所以不能发送ResetReceiveBuffer；但原
       I2C事务已经失败，必须进入10ms退避而不是下一轮立即重读30h。 */
    assert(ctx.rx_pending);
    assert(!ctx.alert_pending);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 1u,
                       0u, 0u);

    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_result_sink = false;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, partial_request,
                   (uint16_t)sizeof(partial_request));
    g_fake_read_status[C_TCPCI_REG_RECEIVE_BUFFER] = TCPM_ERR_NACK;
    g_fake_receive_bytes_before_error = 1u;

    tcpm_pd_handle_rx(&ctx);

    /* 只读到 READABLE_BYTE_COUNT 时没有进入 Header/RDO，不满足复位接收缓冲区的
       组合条件；本轮不得附加写23h=EEh，但仍进入I2C退避。 */
    assert(ctx.rx_pending);
    assert(!ctx.alert_pending);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 8u,
                       0u, 0u);

    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_result_sink = false;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, partial_request,
                   (uint16_t)sizeof(partial_request));
    g_fake_read_status[C_TCPCI_REG_RECEIVE_BUFFER] = TCPM_ERR_NACK;
    g_fake_receive_bytes_before_error = 2u;

    tcpm_pd_handle_rx(&ctx);

    /* Count+Frame Type 仍未读取 Header/RDO，同样不发送 EEh。 */
    assert(ctx.rx_pending);
    assert(!ctx.alert_pending);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 8u,
                       0u, 0u);

    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_result_sink = false;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, partial_request,
                   (uint16_t)sizeof(partial_request));
    g_fake_read_status[C_TCPCI_REG_RECEIVE_BUFFER] = TCPM_ERR_NACK;
    g_fake_receive_bytes_before_error = 4u;

    tcpm_pd_handle_rx(&ctx);

    /* Count、Frame和部分Header/RDO已经被取走后再失败，内部指针已经前移；
       此时先用EEh复位到消息首字节，再进入I2C退避，仍不得清ReceiveSOP或回答。 */
    assert(ctx.rx_pending);
    assert(!ctx.alert_pending);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 8u,
                       0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_RESET_RECEIVE_BUFFER, 0u);

    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    oversize[0] = 0x40u;
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_result_sink = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, oversize,
                   (uint8_t)sizeof(oversize));

    tcpm_pd_handle_rx(&ctx);

    assert(!ctx.rx_pending);
    assert(!ctx.alert_pending);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 65u,
                       0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP,
                       0u);
}

static void test_pd_sink_reject_finishes_request_ams(void)
{
    static const uint8_t reject[] = {0x03u, 0x00u, 0xA4u, 0x03u};
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_SOURCE_RESPONSE;
    ctx.attached = true;
    ctx.cc_result_sink = true;
    ctx.request_sent = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_REQUEST_DELIVERED;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, reject,
                   (uint16_t)sizeof(reject));

    tcpm_pd_handle_rx(&ctx);

    assert(ctx.state == C_TCPM_STATE_SOURCE_CAP_UNSUPPORTED);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_NONE);
    assert(!ctx.request_sent);
    assert(!ctx.power_capability_valid);
    assert(!ctx.rx_pending);
}

static void test_pd_request_tx_failure_enters_exact_error_state(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_REQUEST_TX;
    ctx.attached = true;
    ctx.cc_result_sink = true;
    ctx.request_sent = true;
    ctx.pd_tx_kind = C_TCPM_PD_TX_REQUEST;
    ctx.tx_status = (uint8_t)(C_TCPCI_ALERT_TX_SUCCESS |
                              C_TCPCI_ALERT_TX_DISCARDED);
    ctx.tx_result_pending = true;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_REQUEST_TX_ERROR);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_NONE);
    assert(!ctx.request_sent);
    assert(!ctx.tx_result_pending);
}

static void test_pd_transmit_write_failure_resets_staged_buffer(void)
{
    tcpm_context_t ctx = {0};

    /* 若 TX_BYTE_CNT 已成功写入而 TRANSMIT 写失败，TCPCI 的发送指针仍可能
       停在旧包尾部。下一次策略重试前必须用 COMMAND=DDh 恢复到缓冲区起点。 */
    fake_reset();
    g_fake_write_status[C_TCPCI_REG_TRANSMIT] = TCPM_ERR_NACK;

    assert(tcpm_pd_send_source_caps_5v(&ctx) == TCPM_ERR_NACK);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(0u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT, 7u,
                       0x06u, 0xA1u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       0xDDu, 0u);
}

static void test_tx_success_requires_success_without_failure_bits(void)
{
    unsigned int bits;

    /* TxSuccess与Failed/Discarded同置时不能误推进编号。
       穷举三个结果位的8种组合，只有单独40h允许ID从7回绕到0。 */
    for (bits = 0u; bits < 8u; ++bits) {
        tcpm_context_t ctx = {0};
        fake_reset();
        ctx.pd_message_id = 7u;
        ctx.pd_tx_kind = C_TCPM_PD_TX_SOURCE_CAP_RESPONSE;
        ctx.tx_result_pending = true;
        ctx.tx_status = (uint8_t)(bits << 4u);
        ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
        ctx.sink_path_enabled = true;

        tcpm_pd_handle_tx_result(&ctx);

        assert(ctx.pd_message_id == ((bits == 4u) ? 0u : 7u));
        assert(!ctx.tx_result_pending);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
        assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
        assert(ctx.sink_path_enabled);
        assert(ctx.state == C_TCPM_STATE_READY);
        assert(g_fake_transaction_count == 0u);
    }
}

static void test_sop_staging_failure_keeps_message_id_and_tx_deadline(void)
{
    unsigned int stage;

    /* 51h失败不得继续写50h；50h失败也只清理一次DDh。
       即使DDh再次失败，调用者收到的仍是原始NACK，不能伪造待TX结果状态。 */
    for (stage = 0u; stage < 2u; ++stage) {
        tcpm_context_t ctx = {0};
        fake_reset();
        ctx.pd_message_id = 7u;
        ctx.now_ms = 100u;
        ctx.pd_tx_deadline_ms = 42u;
        g_fake_write_status[stage == 0u ? 0x51u : 0x50u] = TCPM_ERR_NACK;
        g_fake_write_status[0x23u] = TCPM_ERR_TIMEOUT;

        assert(tcpm_pd_send_source_caps_5v(&ctx) == TCPM_ERR_NACK);
        assert(ctx.pd_message_id == 7u);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
        assert(ctx.pd_tx_deadline_ms == 42u);
        assert(g_fake_transaction_count == (size_t)(stage + 2u));
        assert_transaction(0u, FAKE_TX_WRITE, 0x51u, 7u, 0x06u, 0xA1u);
        assert(g_fake_transactions[0].data[2] == 0x1Fu);
        if (stage != 0u) {
            assert_transaction(1u, FAKE_TX_WRITE, 0x50u, 1u, 0x20u, 0u);
        }
        assert_transaction(stage + 1u, FAKE_TX_WRITE, 0x23u, 1u, 0xDDu, 0u);
    }
}

static void test_source_detach_discards_same_snapshot_receive_sop(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_mos_allowed = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT,
               (uint16_t)(C_TCPCI_ALERT_CC_STATUS |
                          C_TCPCI_ALERT_RECEIVE_SOP |
                          C_TCPCI_ALERT_TX_SUCCESS));
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_OPEN);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_SOURCE_DETACH_BEGIN);
    assert(!ctx.attached);
    assert(!ctx.rx_pending);
    assert(!ctx.tx_result_pending);
    assert(ctx.tx_status == 0u);
    assert((ctx.alert & C_TCPCI_ALERT_RECEIVE_SOP) == 0u);
    assert(g_fake_transaction_count == 5u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x01u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x04u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_TX_SUCCESS, 0u);
}

static void test_pd_source_accept_ps_rdy_and_reject_paths(void)
{
    static const uint8_t source_caps_tx[] = {
        0x06u, 0xA1u, 0x11u, 0x2Cu, 0x91u, 0x01u, 0x26u
    };
    static const uint8_t valid_request[] = {
        /* 对PDO1申请完整3A：RDO=1004B12Ch。 */
        0x07u, 0x00u, 0x82u, 0x10u, 0x2Cu, 0xB1u, 0x04u, 0x10u
    };
    static const uint8_t invalid_request[] = {
        /* 3.01A超过5V/3A PDO上限，必须Reject。 */
        0x07u, 0x00u, 0x82u, 0x10u, 0x2Du, 0xB5u, 0x04u, 0x10u
    };
    static const uint8_t accept_tx[] = {0x02u, 0xA3u, 0x03u};
    static const uint8_t reject_tx[] = {0x02u, 0xA4u, 0x03u};
    static const uint8_t ps_rdy_tx[] = {0x02u, 0xA6u, 0x05u};
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_mos_allowed = true;

    /* 本测试从PD阶段开始，补齐真实Source attach已经锁定的DFP身份。 */
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    assert(tcpm_pd_send_source_caps_5v(&ctx) == TCPM_OK);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOURCE_CAP);
    assert_transaction_data(0u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             source_caps_tx,
                             (uint8_t)sizeof(source_caps_tx));
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);

    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_REQUEST);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.advertised_pdo_count == 1u);
    assert(ctx.advertised_pdo[0] == C_TCPM_PD_FIXED_5V_3A_B0);
    assert(ctx.source_request_deadline_ms ==
           C_TCPM_SOURCE_SENDER_RESPONSE_TIMEOUT_MS);
    /* TxSuccess 后保持既有 RECEIVE_DETECT=21h，不应为了“SOP 继续为 1”重复写 2Fh。 */
    assert(g_fake_transaction_count == 2u);

    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, valid_request,
                   (uint8_t)sizeof(valid_request));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.source_contract_pending);
    assert(ctx.source_accept_sent);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_ACCEPT);
    assert_transaction_data(4u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             accept_tx, (uint8_t)sizeof(accept_tx));

    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_SOURCE_PREPARE_POWER);
    assert(ctx.pd_message_id == 2u);
    assert(ctx.source_accept_confirmed);

    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT)));
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_PS_RDY_TX);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_SOURCE_PS_RDY_SENT);
    assert_transaction_data(7u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             ps_rdy_tx, (uint8_t)sizeof(ps_rdy_tx));

    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PE_SRC_READY);
    assert(ctx.pd_message_id == 3u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(!ctx.source_contract_pending);
    assert(ctx.active_voltage_50mv == 100u);
    assert(ctx.active_current_10ma == 300u);

    /* 沿真实Source_Capabilities→Request→Accept→PS_RDY成功链继续推进。
       PS_RDY的TX结果处理轮只提交合同，下一轮Ready才配置USB3，不能把Sink
       受电许可power_available当成Source开启条件，也不额外访问TCPC。 */
    assert(!ctx.power_available);
    assert(!ctx.usb_data_path_enabled);
    {
        size_t previous_transactions = g_fake_transaction_count;
        tcpm_state_step(&ctx);
        assert(ctx.usb_data_path_enabled);
        assert(g_tcpm_host_usb_path_enable_count == 1u);
        assert(g_fake_transaction_count == previous_transactions);
    }

    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_mos_allowed = true;
    ctx.pd_message_id = 1u;
    ctx.advertised_pdo_count = 1u;
    memcpy(ctx.advertised_pdo,
           (const uint8_t[]){0x2Cu, 0x91u, 0x01u, 0x00u}, 4u);
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, invalid_request,
                   (uint8_t)sizeof(invalid_request));

    tcpm_pd_handle_rx(&ctx);

    assert(!ctx.source_contract_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_REJECT);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             reject_tx, (uint8_t)sizeof(reject_tx));
}

static void test_pd_source_ps_rdy_failure_keeps_pending_contract(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_SOURCE_PS_RDY_TX;
    ctx.attached = true;
    ctx.cc_result_sink = false;
    ctx.source_contract_pending = true;
    ctx.pd_message_id = 2u;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_SOURCE_PS_RDY_SENT;
    ctx.pd_tx_kind = C_TCPM_PD_TX_SOURCE_PS_RDY;
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    ctx.tx_result_pending = true;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
    assert(ctx.pd_message_id == 2u);
    assert(ctx.source_contract_pending);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_SOURCE_PS_RDY_SENT);
}

static void test_pd_source_retries_reject_staging_and_rejects_short_request(void)
{
    static const uint8_t short_request[] = {0x02u, 0x00u, 0x82u};
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_mos_allowed = true;
    ctx.pd_message_id = 1u;
    ctx.advertised_pdo_count = 1u;
    memcpy(ctx.advertised_pdo,
           (const uint8_t[]){0xC8u, 0x90u, 0x01u, 0x00u}, 4u);
    ctx.source_contract_pending = true;
    ctx.selected_pdo = 1u;
    ctx.source_request_current_10ma = 201u;
    ctx.source_request_max_current_10ma = 201u;
    memcpy(ctx.pending_rdo,
           (const uint8_t[]){0xC9u, 0x24u, 0x03u, 0x10u}, 4u);
    g_fake_write_status[C_TCPCI_REG_TX_BYTE_CNT] = TCPM_ERR_NACK;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.source_contract_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(ctx.deadline_ms == ctx.now_ms + C_TCPM_I2C_RECOVERY_RETRY_MS);
    /* 恢复期限以前即使NACK消失也不得紧重试，更不能假定Reject已成功。 */
    g_fake_write_status[C_TCPCI_REG_TX_BYTE_CNT] = TCPM_OK;
    tcpm_state_step(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);

    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_result_sink = false;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, short_request,
                   (uint16_t)sizeof(short_request));

    tcpm_pd_handle_rx(&ctx);

    /* 0~2字节截短帧可能来自一次I2C/RX毛刺；与Sink侧保持对称，完整消费后
       静默留在Ready，不能仅因截短读取就Hard Reset正常连接。 */
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(!ctx.source_contract_pending);
    assert(!ctx.rx_pending);
}

static void test_pd_source_classifies_control_messages_and_handles_soft_reset(void)
{
    static const uint8_t goodcrc[] = {0x03u, 0x00u, 0x81u, 0x00u};
    static const uint8_t get_source_cap[] = {0x03u, 0x00u, 0x87u, 0x00u};
    static const uint8_t unimplemented_control[] = {0x03u, 0x00u, 0x89u, 0x00u};
    static const uint8_t soft_reset[] = {0x03u, 0x00u, 0x8Du, 0x00u};
    static const uint8_t source_caps_id3[] = {
        0x06u, 0xA1u, 0x17u, 0x2Cu, 0x91u, 0x01u, 0x26u
    };
    static const uint8_t soft_reset_accept_id0[] = {0x02u, 0xA3u, 0x01u};
    static const uint8_t source_caps_id1[] = {
        0x06u, 0xA1u, 0x13u, 0x2Cu, 0x91u, 0x01u, 0x26u
    };
    static const uint8_t valid_request[] = {
        0x07u, 0x00u, 0x82u, 0x10u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    static const uint8_t request_accept_id2[] = {0x02u, 0xA3u, 0x05u};
    tcpm_context_t ctx = {0};

    /* TCPCI 可能把意外 GoodCRC 上报给 TCPM。它是长度正确的控制消息，只消费
       ReceiveSOP，不得清合同、发送 Reject 或进入 PROTOCOL_ERROR。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.pd_message_id = 3u;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_available = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, goodcrc,
                   (uint8_t)sizeof(goodcrc));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 3u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_available);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(g_fake_transaction_count == 2u);

    /* Get_Source_Cap 是已识别控制消息：先 W1C RX，再使用当前 ID=3 返回能力。 */
    fake_reset();
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, get_source_cap,
                   (uint8_t)sizeof(get_source_cap));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOURCE_CAP);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             source_caps_id3,
                            (uint8_t)sizeof(source_caps_id3));

    /* 当前未实现的其他控制消息同样只消费，不再把“非 Request”误判为损坏帧。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.pd_message_id = 2u;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, unimplemented_control,
                   (uint8_t)sizeof(unimplemented_control));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 2u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(g_fake_transaction_count == 2u);

    /* Soft Reset 保留显式供电合同，但清零协议编号并用 ID=0 回复 Accept。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_mos_allowed = true;
    ctx.pd_message_id = 5u;
    ctx.pd_message_id = 4u;
    ctx.rx_message_id = 6u;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, soft_reset,
                   (uint8_t)sizeof(soft_reset));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.rx_message_id == 0u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_available);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET_ACCEPT);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             soft_reset_accept_id0,
                            (uint8_t)sizeof(soft_reset_accept_id0));

    /* Accept 收到 GoodCRC 后编号变为 1，并立即重新发布 ID=1 的能力。 */
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOURCE_CAP);
    assert_transaction_data(4u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             source_caps_id1,
                            (uint8_t)sizeof(source_caps_id1));

    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.pd_message_id == 2u);
    assert(ctx.advertised_pdo_count == 1u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);

    /* Soft Reset 后计数已经来到 2；后续合法 Request 必须用当前 ID=2 回 Accept，
       不能再受旧代码“pd_message_id 必须等于 1”的限制。 */
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, valid_request,
                   (uint8_t)sizeof(valid_request));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.source_contract_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_ACCEPT);
    assert_transaction_data(8u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             request_accept_id2,
                            (uint8_t)sizeof(request_accept_id2));
}

static void test_pd_source_hard_reset_caps_failure_enters_i2c_backoff(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_mos_allowed = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVED_HARD_RESET);

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_HARD_RESET_RECOVERY);
    /* 单独注入恢复末尾发能力失败；完整电源阶段另有回归覆盖。 */
    ctx.hard_reset_phase = C_TCPM_HR_WAIT_5V;
    ctx.hard_reset_phase_deadline_ms = 1000u;
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                        (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT)));
    g_fake_write_status[C_TCPCI_REG_TX_BYTE_CNT] = TCPM_ERR_NACK;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
}

static void test_pd_tx_w1c_must_finish_before_contract_transition(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_REQUEST_TX;
    ctx.attached = true;
    ctx.cc_result_sink = true;
    ctx.request_sent = true;
    ctx.pd_tx_kind = C_TCPM_PD_TX_REQUEST;
    ctx.pd_tx_deadline_ms = C_TCPM_PD_TX_RESULT_TIMEOUT_MS;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_TX_SUCCESS);
    g_fake_write_status[C_TCPCI_REG_ALERT] = TCPM_ERR_NACK;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(!ctx.tx_result_pending);
    assert(!ctx.alert_pending);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_NONE);
}

static void test_short_receive_after_long_receive_has_no_stale_payload(void)
{
    /* 私有暂存区不预清零后，短帧不得把上一次长帧尾部带入公开RX缓存。 */
    unsigned int count;
    for (count = 0u; count <= 3u; ++count) {
        tcpm_context_t ctx = {0};
        uint8_t long_rx[32];
        uint8_t short_rx[4] = {(uint8_t)count, 0u, 5u, 0u};
        unsigned int i;
        memset(long_rx, 0xEE, sizeof(long_rx));
        long_rx[0] = 31u;
        long_rx[1] = 0u;
        fake_reset();
        ctx.rx_pending = true;
        ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, long_rx, sizeof(long_rx));
        tcpm_pd_handle_rx(&ctx);
        assert(ctx.rx_packet[0] == 0xEEu);

        fake_reset();
        ctx.rx_pending = true;
        ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, short_rx, (uint16_t)(count + 1u));
        tcpm_pd_handle_rx(&ctx);
        assert(g_fake_transaction_count == 2u);
        assert(!ctx.rx_pending);
        for (i = 0u; i < sizeof(ctx.rx_packet); ++i) {
            assert(ctx.rx_packet[i] == ((i == 0u && count >= 2u) ? 5u : 0u));
        }
    }
}

static void test_common_sop_tx_commit_only_on_unambiguous_success(void)
{
    /* 共用提交入口不能漏掉任一种普通SOP，也不能把失败/丢弃组合当成成功。
       从ID=7开始，只有单独TxSuccess可递增回绕；PR交接失败仍按原恢复规则
       复位编号（不是成功递增），未知种类不应改变编号。 */
    static const uint8_t kinds[] = {
        C_TCPM_PD_TX_REQUEST, C_TCPM_PD_TX_SOURCE_CAP,
        C_TCPM_PD_TX_ACCEPT, C_TCPM_PD_TX_REJECT,
        C_TCPM_PD_TX_SOURCE_PS_RDY, C_TCPM_PD_TX_SINK_CAP,
        C_TCPM_PD_TX_PR_SWAP_WAIT, C_TCPM_PD_TX_PR_SWAP_REJECT,
        C_TCPM_PD_TX_PR_SWAP_SRC_TO_SNK_PS_RDY,
        C_TCPM_PD_TX_PR_SWAP_SNK_TO_SRC_PS_RDY,
        C_TCPM_PD_TX_DR_SWAP, C_TCPM_PD_TX_DR_SWAP_ACCEPT,
        C_TCPM_PD_TX_DR_SWAP_REJECT, C_TCPM_PD_TX_VCONN_SWAP_ACCEPT,
        C_TCPM_PD_TX_NOT_SUPPORTED, C_TCPM_PD_TX_SOURCE_CAP_RESPONSE,
        C_TCPM_PD_TX_VCONN_SWAP_PS_RDY, C_TCPM_PD_TX_VCONN_SWAP_REJECT,
        C_TCPM_PD_TX_VCONN_SWAP_REQUEST, C_TCPM_PD_TX_SVDM_NAK,
        C_TCPM_PD_TX_SVDM_ACK,
        C_TCPM_PD_TX_NONE, 0xFFu
    };
    static const uint8_t results[] = {0x40u, 0x10u, 0x20u, 0x50u, 0x60u, 0u};
    unsigned int k;
    unsigned int r;
    for (k = 0u; k < sizeof(kinds); ++k) {
        for (r = 0u; r < sizeof(results); ++r) {
            tcpm_context_t ctx = {0};
            bool pr_failure_reset = (r != 0u) &&
                ((kinds[k] == C_TCPM_PD_TX_PR_SWAP_SRC_TO_SNK_PS_RDY) ||
                 (kinds[k] == C_TCPM_PD_TX_PR_SWAP_SNK_TO_SRC_PS_RDY));
            fake_reset();
            ctx.state = C_TCPM_STATE_READY;
            ctx.pd_message_id = 7u;
            ctx.cable_tx_message_id = 4u;
            ctx.vconn_source = true;
            ctx.pd_tx_kind = kinds[k];
            ctx.tx_result_pending = true;
            ctx.tx_status = results[r];
            tcpm_pd_handle_tx_result(&ctx);
            assert(ctx.pd_message_id ==
                   (((k < (sizeof(kinds) - 2u) && r == 0u) ||
                     pr_failure_reset) ? 0u : 7u));
            /* VCONN交接成功会重置线缆序列，其余普通SOP不得改写SOP'编号。 */
            if (kinds[k] != C_TCPM_PD_TX_VCONN_SWAP_PS_RDY) {
                assert(ctx.cable_tx_message_id == (pr_failure_reset ? 0u : 4u));
            }
        }
    }
}

static void test_pd_source_tx_result_classes_keep_message_id_rules(void)
{
    tcpm_context_t ctx = {0};

    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.pd_tx_kind = C_TCPM_PD_TX_SOURCE_CAP;
    ctx.tx_status = C_TCPCI_ALERT_TX_DISCARDED;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.advertised_pdo_count == 0u);
    assert(ctx.source_caps_counter == 1u);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_CAP_RETRY);

    ctx.pd_message_id = 1u;
    ctx.source_contract_pending = true;
    ctx.source_accept_sent = true;
    ctx.pd_tx_kind = C_TCPM_PD_TX_ACCEPT;
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
    assert(ctx.pd_message_id == 1u);
    assert(!ctx.source_accept_sent);

    ctx.state = C_TCPM_STATE_READY;
    ctx.source_contract_pending = false;
    ctx.pd_tx_kind = C_TCPM_PD_TX_REJECT;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_message_id == 2u);
}

static void test_source_caps_success_starts_request_wait_timer(void)
{
    static const uint8_t valid_request[] = {
        0x07u, 0x00u, 0x82u, 0x10u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.now_ms = 100u;
    ctx.source_caps_counter = 3u;
    ctx.source_cap_retry_deadline_ms = 250u;
    ctx.pd_tx_kind = C_TCPM_PD_TX_SOURCE_CAP;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;

    /* TxSuccess 对应 Source_Capabilities 已收到 GoodCRC。处理结果必须停止原来的
       100 ms 能力重发，标记 PD 对端，并建立 100+25=125 ms 的 Request 截止点。 */
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_REQUEST);
    assert(ctx.source_caps_counter == 0u);
    assert(ctx.source_cap_retry_deadline_ms == 100u);
    assert(ctx.source_request_deadline_ms ==
           (100u + C_TCPM_SOURCE_SENDER_RESPONSE_TIMEOUT_MS));
    assert(ctx.pd_message_id == 1u);
    assert(ctx.advertised_pdo_count == 1u);
    /* RECEIVE_DETECT.SOP 已在发送前开启，成功分支不得产生任何重复 I2C 写入。 */
    assert(g_fake_transaction_count == 0u);

    /* 124 ms 仍处于协议允许窗口，不能提前认定 Sink 没有发送 Request。 */
    ctx.now_ms = 100u + C_TCPM_SOURCE_SENDER_RESPONSE_TIMEOUT_MS - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_REQUEST);
    assert(g_fake_transaction_count == 0u);

    /* 25 ms 到期且没有任何 Alert/RX 时，本次协商失败；这里只切换状态，
       Hard Reset 由下一轮 PROTOCOL_ERROR 处理，避免一轮 tcpm_poll() 连续操作。 */
    ctx.now_ms = 100u + C_TCPM_SOURCE_SENDER_RESPONSE_TIMEOUT_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
    assert(g_fake_transaction_count == 0u);

    /* 协议会话复位必须撤销“对端支持 PD”的判断和旧 Request 定时器。 */
    tcpm_pd_reset_protocol(&ctx);
    assert(ctx.source_request_deadline_ms == ctx.now_ms);

    /* Request 的 ALERT 可以恰好在 25 ms 截止点被前台看到。第一轮读取 ALERT
       只生成 rx_pending，第二轮才一次性读取完整 Header+RDO；不能在两轮之间
       把这个正常接收过程误判成 I2C_ERROR 或“没有 Request”。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_WAIT_SOURCE_REQUEST;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_mos_allowed = true;
    ctx.pd_message_id = 1u;
    ctx.advertised_pdo_count = 1u;
    memcpy(ctx.advertised_pdo,
           (const uint8_t[]){0xC8u, 0x90u, 0x01u, 0x00u}, 4u);
    ctx.source_request_deadline_ms =
        C_TCPM_SOURCE_SENDER_RESPONSE_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_SOURCE_SENDER_RESPONSE_TIMEOUT_MS;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVE_SOP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, valid_request,
                   (uint8_t)sizeof(valid_request));

    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_REQUEST);
    assert(ctx.rx_pending);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.source_contract_pending);
    assert(ctx.source_accept_sent);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_ACCEPT);
}

static void test_initial_source_caps_tx_failed_is_cleared_without_hard_reset(void)
{
    static const uint8_t source_caps_tx[] = {
        0x06u, 0xA1u, 0x11u, 0x2Cu, 0x91u, 0x01u, 0x26u
    };
    tcpm_context_t ctx = {0};

    /* TCPC 已完成 Source_Capabilities 初发和两次硬件重试，均未收到 GoodCRC，
       因此只上报一次最终 TxFailed。模拟 Alert# 已被前台锁存。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_mos_allowed = true;
    ctx.pd_message_id = 0u;
    ctx.pd_tx_kind = C_TCPM_PD_TX_SOURCE_CAP;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_TX_FAILED);

    /* 第一轮只处理 TCPCI 告警：读到 10h 00h 后精确 W1C 10h 00h。
       W1C 成功之前不得改变 PD 策略状态。 */
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.tx_result_pending);
    assert(ctx.tx_status == C_TCPCI_ALERT_TX_FAILED);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_TX_FAILED, 0u);

    /* 第二轮消费已经确认清除的 TxFailed。必须保持 MessageID=0、PDO 未公布、
       VBUS/attach 不变，CapsCounter 加 1 并启动 100 ms 定时器；不得产生
       TRANSMIT=05h Hard Reset。 */
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_CAP_RETRY);
    assert(!ctx.tx_result_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.advertised_pdo_count == 0u);
    assert(ctx.source_caps_counter == 1u);
    assert(ctx.source_cap_retry_deadline_ms == C_TCPM_SOURCE_CAP_RETRY_MS);
    assert(ctx.attached);
    assert(ctx.cc_mos_allowed);
    assert(g_fake_transaction_count == 2u);

    /* 99 ms 时不能提前检查寄存器或重发，证明不是主循环无限广播。 */
    ctx.now_ms = C_TCPM_SOURCE_CAP_RETRY_MS - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_CAP_RETRY);
    assert(g_fake_transaction_count == 2u);

    /* 100 ms 到期后按 1Dh -> 1Eh 顺序确认 CC1.Rd 和正常 Source VBUS=1Ch，
       然后才使用相同 MessageID=0 重新写 Source_Capabilities 和 50h=20h。 */
    ctx.now_ms = C_TCPM_SOURCE_CAP_RETRY_MS;
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_CC1_RD);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x1Cu);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOURCE_CAP);
    assert(ctx.pd_message_id == 0u);
    assert(g_fake_transaction_count == 6u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction_data(4u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             source_caps_tx,
                             (uint16_t)sizeof(source_caps_tx));
    assert_transaction(5u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);

    /* 重发收到 GoodCRC 后，Source MessageID 才从 0 变为 1，并清零发现失败计数。 */
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_REQUEST);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.source_caps_counter == 0u);
    assert(ctx.advertised_pdo_count == 1u);
    assert(ctx.source_request_deadline_ms ==
           (C_TCPM_SOURCE_CAP_RETRY_MS +
            C_TCPM_SOURCE_SENDER_RESPONSE_TIMEOUT_MS));
}

static void test_source_caps_retry_checks_cc_and_vbus_before_resending(void)
{
    tcpm_context_t ctx = {0};

    /* 定时器到期时 CC 已 Open：只读 1Dh，然后立即进入 Source detach；
       不读 1Eh，也绝不能写 51h/50h。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_SOURCE_CAP_RETRY;
    ctx.now_ms = C_TCPM_SOURCE_CAP_RETRY_MS;
    ctx.source_cap_retry_deadline_ms = C_TCPM_SOURCE_CAP_RETRY_MS;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_orientation_cc2 = false;
    ctx.cc_mos_allowed = true;
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_OPEN);

    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_SOURCE_DETACH_BEGIN);
    assert(!ctx.attached);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);

    /* CC2 仍有 Rd，但 VBUSPresent 已清零（18h）：读完 1Dh/1Eh 后关闭 Source
       VBUS 和接收，进入电源错误放电恢复，不发送 Source_Capabilities。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_WAIT_SOURCE_CAP_RETRY;
    ctx.now_ms = C_TCPM_SOURCE_CAP_RETRY_MS;
    ctx.source_cap_retry_deadline_ms = C_TCPM_SOURCE_CAP_RETRY_MS;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_orientation_cc2 = true;
    ctx.cc_mos_allowed = true;
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_CC2_RD);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x18u);

    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE);
    assert(!ctx.attached);
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SRC_VBUS, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0u, 0u);
}

static void test_source_caps_retry_stops_at_ncaps_count_without_power_action(void)
{
    tcpm_context_t ctx = {0};

    /* 前 49 次策略层 Source_Capabilities 都已最终 TxFailed；本次是第 50 次。
       达到 nCapsCount 后必须停止自动广播，同时保持 Type-C Source 和 5 V。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_mos_allowed = true;
    ctx.power_status = 0x1Cu;
    ctx.pd_message_id = 0u;
    ctx.source_caps_counter = C_TCPM_SOURCE_CAP_RETRY_LIMIT - 1u;
    ctx.pd_tx_kind = C_TCPM_PD_TX_SOURCE_CAP;
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    ctx.tx_result_pending = true;

    tcpm_state_step(&ctx);

    assert(ctx.source_caps_counter == C_TCPM_SOURCE_CAP_RETRY_LIMIT);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.advertised_pdo_count == 0u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_NONE);
    assert(ctx.attached);
    assert(ctx.cc_connected);
    assert(ctx.cc_mos_allowed);
    assert(ctx.power_status == 0x1Cu);
    /* 处理结果不允许产生 51h/50h 重发、50h=05h Hard Reset、PS_RDY，或
       23h=66h 关闭 Source VBUS，因此事务数量必须保持为 0。 */
    assert(g_fake_transaction_count == 0u);

    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(g_fake_transaction_count == 0u);
}

static void test_pd_sink_wait_response_retries_with_next_message_id(void)
{
    static const uint8_t wait_message[] = {0x03u, 0x00u, 0xACu, 0x03u};
    static const uint8_t request_id1[] = {
        0x06u, 0x82u, 0x12u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_REQUEST_TX;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.got_source_cap = true;
    ctx.source_pdo_count = 1u;
    memcpy(ctx.source_pdos[0],
           (const uint8_t[]){0xC8u, 0x90u, 0x01u, 0x00u}, 4u);
    ctx.request_sent = true;
    ctx.pd_tx_kind = C_TCPM_PD_TX_REQUEST;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    memcpy(ctx.pending_pdo,
           (const uint8_t[]){0xC8u, 0x90u, 0x01u, 0x00u}, 4u);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, wait_message,
                   (uint8_t)sizeof(wait_message));

    /* Wait 可能紧跟 GoodCRC 到达，RX 会先于 TX 结果消费。状态必须保留为
       tSinkRequest 等待，随后消费 TxSuccess 只递增 MessageID，不能覆盖 Wait。 */
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SINK_REQUEST_RETRY);
    assert(ctx.pd_retry_count == 1u);
    assert(ctx.pd_wait_deadline_ms == C_TCPM_SINK_REQUEST_RETRY_MS);
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SINK_REQUEST_RETRY);
    assert(ctx.pd_message_id == 1u);

    ctx.now_ms = C_TCPM_SINK_REQUEST_RETRY_MS - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SINK_REQUEST_RETRY);
    ctx.now_ms = C_TCPM_SINK_REQUEST_RETRY_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_SEND_REQUEST);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_REQUEST_TX);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             request_id1, (uint8_t)sizeof(request_id1));

    /* 连续 Wait 达到上限后不再无限重发，而是交给协议错误状态发 Hard Reset。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_WAIT_SOURCE_RESPONSE;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_retry_count = C_TCPM_SINK_WAIT_RETRY_LIMIT;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, wait_message,
                   (uint8_t)sizeof(wait_message));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
}

static void test_repeated_source_capabilities_starts_a_new_request(void)
{
    static const uint8_t source_caps_id1[] = {
        0x07u, 0x00u, 0xA1u, 0x13u, 0xC8u, 0x90u, 0x01u, 0x00u
    };
    static const uint8_t request_id1[] = {
        0x06u, 0x82u, 0x12u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.request_sent = true;
    ctx.pd_message_id = 1u;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, source_caps_id1,
                   (uint8_t)sizeof(source_caps_id1));

    /* 显式合同期间 Source 可以重新发布能力。旧 request_sent 不得阻止新 AMS，
       新 Request 必须使用已经递增后的 MessageID=1。 */
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_SEND_REQUEST);
    assert(!ctx.request_sent);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_REQUEST_TX);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             request_id1, (uint8_t)sizeof(request_id1));
}

static void test_pd_sink_wait_state_deadlines_leave_every_wait(void)
{
    tcpm_context_t ctx = {0};

    /* TCPC 没有回报 Request 的最终 TX 结果：30 ms 时复位发送缓冲区并回 INIT。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_REQUEST_TX;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.request_sent = true;
    ctx.pd_tx_kind = C_TCPM_PD_TX_REQUEST;
    ctx.pd_tx_deadline_ms = C_TCPM_PD_TX_RESULT_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_PD_TX_RESULT_TIMEOUT_MS - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_REQUEST_TX);
    ctx.now_ms = C_TCPM_PD_TX_RESULT_TIMEOUT_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert_transaction(0u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_RESET_TRANSMIT_BUFFER, 0u);

    /* Request 已收到 GoodCRC，但 Source 在 SenderResponseTimer 内没有返回响应。 */
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_WAIT_SOURCE_RESPONSE;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_wait_deadline_ms = C_TCPM_SENDER_RESPONSE_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_SENDER_RESPONSE_TIMEOUT_MS - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOURCE_RESPONSE);
    ctx.now_ms = C_TCPM_SENDER_RESPONSE_TIMEOUT_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);

    /* Accept 已到达，但 550 ms 上限内没有 PS_RDY。 */
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_WAIT_PS_RDY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_ACCEPT_RECEIVED;
    ctx.pd_wait_deadline_ms = C_TCPM_PS_TRANSITION_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_PS_TRANSITION_TIMEOUT_MS - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_PS_RDY);
    ctx.now_ms = C_TCPM_PS_TRANSITION_TIMEOUT_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);

    /* PS_RDY 已收到后，POWER_STATUS 仍必须在 100 ms 内确认实际 Sink 通路。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_WAIT_POWER_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.device_cap1 = C_TCPCI_DEVICE_CAP1_VBUS_MEASUREMENT_ALARM_MASK;
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.power_capability_valid = true;
    ctx.sink_vbus_deadline_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_POWER_READY);
    ctx.now_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
    assert(!ctx.power_available);
}

static void test_sink_wait_vbus_timeout_and_power_recovery(void)
{
    tcpm_context_t ctx = {0};

    /* tCCDebounce 后进入显式 WAIT_SINK_VBUS。274 ms 时必须零事务等待；275 ms
       到期后只补读一次 1Eh。CC 缓存仍有效但读回 08h（VBUS 不存在）时，不写
       2Fh/44h，直接清 AutoDischarge、恢复 ROLE_CONTROL=65h 和 99h。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_SINK_VBUS;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.cc_orientation_cc2 = false;
    ctx.sink_vbus_wait = true;
    ctx.sink_vbus_deadline_ms = C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SINK_VBUS);
    assert(g_fake_transaction_count == 0u);

    ctx.now_ms = C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS;
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x08u);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(!ctx.cc_connected);
    assert(!ctx.sink_vbus_wait);
    assert(!ctx.sink_path_enabled);
    assert(g_fake_transaction_count == 5u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       0x65u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_LOOK4CONNECTION, 0u);

    /* 如果 PowerStatus 告警丢失，但 275 ms 兜底读取得到 0Ch，则不应误断开。
       直接发送 SinkVbus(55h) 并进入后续 100 ms MOS 建路等待；因为没有读到
       ALERT.PowerStatus，本路径不能写 ALERT W1C。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_WAIT_SINK_VBUS;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.sink_vbus_wait = true;
    ctx.sink_vbus_deadline_ms = C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS;
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)((1u <<
                         C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                        (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT)));
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_POLL);
    assert(!ctx.sink_vbus_wait);
    assert(ctx.sink_path_wait);
    assert(ctx.sink_path_enabled);
    assert(ctx.sink_vbus_deadline_ms ==
           (C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS +
            C_TCPM_SINK_VBUS_TIMEOUT_MS));
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_SINK_VBUS, 0u);

    /* SinkVbus 已发但 SinkingVbus 不置位时采用相同的 100 ms 安全退出。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_POLL;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.sink_path_wait = true;
    ctx.sink_path_alert_only = true;
    ctx.sink_path_enabled = true;
    ctx.sink_vbus_deadline_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_INIT);

    /* 恢复总看门狗到期退出至安全关断，不能未经电源验证直接INIT。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_HARD_RESET_RECOVERY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.hard_reset_recovery_deadline_ms =
        C_TCPM_HARD_RESET_RECOVERY_TIMEOUT_MS;
    ctx.hard_reset_phase = C_TCPM_HR_WAIT_5V;
    ctx.hard_reset_phase_deadline_ms = C_TCPM_HARD_RESET_RECOVERY_TIMEOUT_MS;
    ctx.now_ms = C_TCPM_HARD_RESET_RECOVERY_TIMEOUT_MS - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_HARD_RESET_RECOVERY);
    ctx.now_ms = C_TCPM_HARD_RESET_RECOVERY_TIMEOUT_MS;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY);
    assert(!ctx.attached);
}

static void test_pd_get_sink_cap_and_pr_swap_response_policy(void)
{
    static const uint8_t get_sink_cap_from_sink[] = {
        0x03u, 0x00u, 0x88u, 0x00u
    };
    static const uint8_t sink_caps_from_source[] = {
        0x16u, 0xA4u, 0x51u,
        0x2Cu, 0x91u, 0x01u, 0x26u,
        0x2Cu, 0xD1u, 0x02u, 0x26u,
        0x2Cu, 0xC1u, 0x03u, 0x26u,
        0x2Cu, 0xB1u, 0x04u, 0x26u,
        0x2Cu, 0x41u, 0x06u, 0x26u
    };
    static const uint8_t pr_swap_from_sink[] = {
        0x03u, 0x00u, 0x8Au, 0x00u
    };
    static const uint8_t wait_from_source[] = {0x02u, 0xACu, 0x01u};
    static const uint8_t reject_from_source[] = {0x02u, 0xA4u, 0x01u};
    tcpm_context_t ctx = {0};

    /* DRP 作为当前 Source 收到 Get_Sink_Cap 时，也必须返回本端的 Sink PDO；
       PDO.B29=1，但该位只声明可接受交换，不会令 TCPM 主动发送 PR_Swap。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, get_sink_cap_from_sink,
                   (uint8_t)sizeof(get_sink_cap_from_sink));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SINK_CAP);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            sink_caps_from_source,
                            (uint8_t)sizeof(sink_caps_from_source));

    /* 电源系统暂时忙时回复 Wait，发送成功后保持原 Source 角色和显式合同。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_swap_can_sink = true;
    ctx.power_swap_busy = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, pr_swap_from_sink,
                   (uint8_t)sizeof(pr_swap_from_sink));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_PR_SWAP_RESPONSE_TX);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_PR_SWAP_WAIT);
    assert(ctx.pr_swap_direction == C_TCPM_PR_SWAP_NONE);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             wait_from_source,
                            (uint8_t)sizeof(wait_from_source));
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);

    /* 目标 Sink 方向明确不可用时回复 Reject，不得关闭当前 Source VBUS。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_swap_can_sink = false;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, pr_swap_from_sink,
                   (uint8_t)sizeof(pr_swap_from_sink));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_PR_SWAP_REJECT);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             reject_from_source,
                            (uint8_t)sizeof(reject_from_source));
    assert(g_fake_write_attempts[C_TCPCI_REG_COMMAND] == 0u);
}

static void test_extended_status_alert_is_read_before_w1c_and_reused(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_orientation_cc2 = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pr_swap_in_progress = true;
    ctx.pr_swap_direction = C_TCPM_PR_SWAP_SOURCE_TO_SINK;
    ctx.power_status = 0x08u;
    ctx.pr_swap_poll_deadline_ms = 0u;
    ctx.pr_swap_deadline_ms = C_TCPM_PR_SWAP_SOURCE_OFF_TIMEOUT_MS;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_EXTENDED_STATUS);
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 0x01u);
    fake_set8(C_TCPCI_REG_CC_STATUS, C_TCPM_CC1_SRC_RD);
    fake_set8(C_TCPCI_REG_TCPC_CONTROL, 0x00u);

    tcpm_state_step(&ctx);

    /* B13必须严格执行“读ALERT→读20h详细状态→W1C 2000h”，禁止旧代码
       先写10h 00 20、随后才读取20h。 */
    assert(g_fake_transaction_count == 3u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_EXTENDED_STATUS, 1u,
                       0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       0x00u, 0x20u);
    assert(ctx.extended_status == 0x01u);
    assert(ctx.extended_status_from_alert);

    tcpm_state_step(&ctx);

    /* 下一轮PR_Swap直接消费已保存的vSafe0V快照，所以第4笔必须读取1Dh，
       不能再次读取20h；之后才切换Rd、方向和MESSAGE_HEADER_INFO。 */
    assert(g_fake_transaction_count == 8u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u, 0u, 0u);
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       C_TCPCI_ROLE_PR_SWAP_SNK_CC1_RD_CC2_RA, 0u);
    assert_transaction(5u, FAKE_TX_READ, C_TCPCI_REG_TCPC_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(6u, FAKE_TX_WRITE, C_TCPCI_REG_TCPC_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(7u, FAKE_TX_WRITE,
                       C_TCPCI_REG_MESSAGE_HEADER_INFO, 1u,
                       C_TCPCI_MSG_HDR_SNK_DFP, 0u);
    assert(!ctx.extended_status_from_alert);
    assert(ctx.pr_swap_cc_switched);
}

static void test_pd_pr_swap_source_to_sink_complete_sequence(void)
{
    static const uint8_t pr_swap_from_sink[] = {
        0x03u, 0x00u, 0x8Au, 0x00u
    };
    static const uint8_t accept_from_source[] = {0x02u, 0xA3u, 0x01u};
    static const uint8_t ps_rdy_from_new_sink[] = {0x02u, 0xA6u, 0x02u};
    static const uint8_t remote_ps_rdy[] = {
        /* 对端PR_Swap(ID=0)已收到GoodCRC，后续PS_RDY必须使用ID=1。 */
        0x03u, 0x00u, 0x86u, 0x03u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_orientation_cc2 = false;
    ctx.cc_mos_allowed = true;
    ctx.power_status = 0x1Cu;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_swap_can_sink = true;
    ctx.vconn_source = true;
    ctx.alert_pending = true;
    /* 旧Source同时是VCONN Source。PR_Swap只交换电源角色，VCONN角色必须
       保持不变；Accept成功后清B4时不能顺带清掉B0。 */
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_RECEIVE_SOP);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, pr_swap_from_sink,
                   (uint8_t)sizeof(pr_swap_from_sink));

    /* 第一轮读取 ALERT=0004h，只锁存 rx_pending；第二轮完整读取
       Count/Frame/Header，随后精确 W1C 0004h，最后才发送 Accept。 */
    tcpm_state_step(&ctx);
    assert(ctx.rx_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
    tcpm_state_step(&ctx);
    assert(ctx.pr_swap_direction == C_TCPM_PR_SWAP_SOURCE_TO_SINK);
    /* 只是把 Accept 交给 TCPC 时仍未获得 GoodCRC，不得提前撤销合同。 */
    assert(!ctx.pr_swap_in_progress);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_PR_SWAP_ACCEPT);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 4u,
                       0u, 0u);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);
    assert_transaction_data(3u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             accept_from_source,
                             (uint8_t)sizeof(accept_from_source));
    assert_transaction(4u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);

    /* Accept 获得 GoodCRC 后先撤销旧显式合同、清自动断开放电，
       再写 66h 关闭 Source 通路；此时 MessageID 从 0 变为 1。 */
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF);
    assert(ctx.pd_message_id == 1u);
    assert(ctx.pr_swap_in_progress);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_NONE);
    assert_transaction(5u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(6u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x01u, 0u);
    assert_transaction(7u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(8u, FAKE_TX_WRITE, C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SRC_VBUS, 0u);

    /* POWER_STATUS=08h 后还要读 EXTENDED_STATUS=01h 确认 vSafe0V。
       随后依次写 CC1=Rd/CC2=Ra(02h)、PlugOrientation(00h)和 Sink+DFP(0Ch)；
       本轮只完成 CC 切换，不立即发 PS_RDY。 */
    ctx.power_status = 0x08u;
    /* 先模拟 EXTENDED_STATUS.vSafe0V=0：即使 1Eh 已是 08h，
       也必须留在等待态，不得切 Rd 或发 PS_RDY。 */
    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 0x00u);
    tcpm_state_step(&ctx);
    assert(!ctx.cc_result_sink);
    assert(!ctx.pr_swap_cc_switched);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF);
    assert_transaction(9u, FAKE_TX_READ, C_TCPCI_REG_EXTENDED_STATUS, 1u,
                       0u, 0u);

    fake_set8(C_TCPCI_REG_EXTENDED_STATUS, 0x01u);
    ctx.now_ms = ctx.pr_swap_poll_deadline_ms;
    tcpm_state_step(&ctx);
    assert(ctx.cc_result_sink);
    assert(ctx.pr_swap_cc_switched);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF);
    assert_transaction(10u, FAKE_TX_READ, C_TCPCI_REG_EXTENDED_STATUS, 1u,
                       0u, 0u);
    assert_transaction(11u, FAKE_TX_READ, C_TCPCI_REG_CC_STATUS, 1u,
                       0u, 0u);
    assert_transaction(12u, FAKE_TX_WRITE, C_TCPCI_REG_ROLE_CONTROL, 1u,
                       C_TCPCI_ROLE_PR_SWAP_SNK_CC1_RD_CC2_RA, 0u);
    assert_transaction(13u, FAKE_TX_READ, C_TCPCI_REG_TCPC_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(14u, FAKE_TX_WRITE, C_TCPCI_REG_TCPC_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(15u, FAKE_TX_WRITE,
                       C_TCPCI_REG_MESSAGE_HEADER_INFO, 1u,
                       C_TCPCI_MSG_HDR_SNK_DFP, 0u);

    /* CC 稳定 1 ms 后才以 Sink+DFP Header 发第一个 PS_RDY；
       PR_Swap 不重置 MessageID，所以此处继续使用 ID=1。 */
    ctx.now_ms = ctx.pr_swap_poll_deadline_ms;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_PS_RDY_TX);
    assert_transaction_data(16u, FAKE_TX_WRITE,
                             C_TCPCI_REG_TX_BYTE_CNT,
                            ps_rdy_from_new_sink,
                            (uint8_t)sizeof(ps_rdy_from_new_sink));
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.pd_message_id == 2u);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON);

    /* 新 Source 的 PS_RDY 必须先完整读取并 W1C。即使已收到
       PS_RDY，POWER_STATUS 仍为 08h 时也不得提前写 55h。 */
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, remote_ps_rdy,
                   (uint8_t)sizeof(remote_ps_rdy));
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED);
    {
        size_t transaction_count_before_vbus = g_fake_transaction_count;

        tcpm_state_step(&ctx);
        assert(!ctx.sink_path_enabled);
        assert(g_fake_transaction_count == transaction_count_before_vbus);
    }

    /* 只有 POWER_STATUS 变为 0Ch（新 Source VBUS 已存在，本端尚未
       SinkingVbus）后才下发 55h。 */
    ctx.power_status = 0x0Cu;
    tcpm_state_step(&ctx);
    assert(ctx.sink_path_enabled);
    assert_transaction(g_fake_transaction_count - 1u, FAKE_TX_WRITE,
                       C_TCPCI_REG_COMMAND, 1u, C_TCPCI_CMD_SINK_VBUS, 0u);

    /* 55h 后等到 0Dh，再恢复 AutoDischargeDisconnect=1，最后以无显式
       合同的 Sink 身份等待新 Source_Capabilities。 */
    ctx.power_status = 0x0Du;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SNK_WAIT_SOURCE_CAP);
    assert(ctx.cc_result_sink);
    assert(ctx.pr_swap_direction == C_TCPM_PR_SWAP_NONE);
    assert(!ctx.pr_swap_in_progress);
    assert(ctx.pr_swap_sink_wait_cap_active);
    assert(ctx.power_available);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_NONE);
    assert(ctx.pd_data_role_dfp);
    assert(g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] == 0x11u);
    assert_transaction(g_fake_transaction_count - 3u, FAKE_TX_READ,
                       C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(g_fake_transaction_count - 2u, FAKE_TX_WRITE,
                       C_TCPCI_REG_POWER_CONTROL, 1u, 0x11u, 0u);
    assert_transaction(g_fake_transaction_count - 1u, FAKE_TX_READ,
                       C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    /* 本端 Source 已用 66h 关闭并确认 vSafe0V 后，才允许新 Sink
       通路用 55h 打开；整个过程不得使用 77h 或重新 99h。 */
    assert(first_command_write_index(C_TCPCI_CMD_DISABLE_SRC_VBUS) <
           first_command_write_index(C_TCPCI_CMD_SINK_VBUS));
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0u);
    assert_pr_swap_did_not_reinitialize_connection();
}

static void test_pd_pr_swap_sink_to_source_complete_sequence(void)
{
    static const uint8_t pr_swap_from_source[] = {
        /* 对端当前是 Source+UFP，本端是 Sink+DFP。 */
        0x03u, 0x00u, 0x8Au, 0x01u
    };
    static const uint8_t accept_from_sink[] = {0x02u, 0xA3u, 0x00u};
    static const uint8_t remote_ps_rdy[] = {
        /* 对端PR_Swap(ID=0)已收到GoodCRC，后续PS_RDY必须使用ID=1。 */
        0x03u, 0x00u, 0x86u, 0x03u
    };
    static const uint8_t ps_rdy_from_new_source[] = {0x02u, 0xA6u, 0x03u};
    static const uint8_t source_caps_id2[] = {
        0x06u, 0xA1u, 0x15u, 0x2Cu, 0x91u, 0x01u, 0x26u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_data_role_initialized = true;
    ctx.cc_orientation_cc2 = true;
    ctx.sink_path_enabled = true;
    ctx.power_available = true;
    ctx.power_status = 0x0Du;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_swap_can_source = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    /* 模拟初始Sink出现B4=AutoDischarge且异常残留B0=VCONN。软件权威角色
       vconn_source=false，所以PR_Swap第一次读改写必须同时清B4和B0，
       后续恢复时只重新置B4，避免形成双VCONN源。 */
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);
    /* CC2 在 attach 时已被锁定，PR_Swap 期间 PlugOrientation 必须保持 1。 */
    fake_set8(C_TCPCI_REG_TCPC_CONTROL, 0x01u);
    /* 模拟交换前 MessageDisableDisconnect(B7)=1，同时 SOP/HardReset
       已开启。代码应把 A1h 改为 21h，不能把 2Fh 整个写成 00h。 */
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT, 0xA1u);
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, pr_swap_from_source,
                   (uint8_t)sizeof(pr_swap_from_source));

    tcpm_pd_handle_rx(&ctx);
    assert(ctx.pr_swap_direction == C_TCPM_PR_SWAP_SINK_TO_SOURCE);
    assert(!ctx.pr_swap_in_progress);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    /* Accept 发送前：先清 AutoDischargeDisconnect 并回读，再仅清
       RECEIVE_DETECT.B7 并回读，最后才写 TX 缓冲区。 */
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0x00u, 0u);
    assert_transaction(4u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u,
                       0u, 0u);
    assert_transaction(5u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0u, 0u);
    assert_transaction(6u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET, 0u);
    assert_transaction(7u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       0u, 0u);
    assert_transaction_data(8u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                             accept_from_sink,
                            (uint8_t)sizeof(accept_from_sink));
    assert(g_fake_regs[C_TCPCI_REG_RECEIVE_DETECT][0] ==
           C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF);
    assert(ctx.pr_swap_in_progress);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_NONE);
    assert(!ctx.sink_path_enabled);
    assert_transaction(g_fake_transaction_count - 1u, FAKE_TX_WRITE,
                       C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_DISABLE_SINK_VBUS, 0u);

    /* 即使交换期间同时收到 CC、PowerStatus 和 VBUSPresent 1->0
       产生的 B11，也只读详细寄存器并 W1C，不得进入普通 detach。 */
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT,
               (uint16_t)(C_TCPCI_ALERT_CC_STATUS |
                          C_TCPCI_ALERT_POWER_STATUS |
                          C_TCPCI_ALERT_VBUS_SINK_DISCONNECT));
    fake_set8(C_TCPCI_REG_CC_STATUS, 0x00u);
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x08u);
    tcpm_state_step(&ctx);
    assert(ctx.attached);
    assert(ctx.pr_swap_in_progress);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF);
    assert(g_fake_regs[C_TCPCI_REG_ALERT][0] == 0u);
    assert(g_fake_regs[C_TCPCI_REG_ALERT][1] == 0u);
    assert(count_command_writes(C_TCPCI_CMD_SRC_VBUS_DEFAULT) == 0u);

    /* 旧 Source 用第一个 PS_RDY 声明已关电后，本端才把 Rd 改为
       Rp 3 A，并显式重写 PlugOrientation、Sink+DFP->Source+DFP(0Ch->0Dh)。 */
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, remote_ps_rdy,
                   (uint8_t)sizeof(remote_ps_rdy));
    tcpm_state_step(&ctx);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_ON);
    assert(!ctx.cc_result_sink);
    assert_transaction(g_fake_transaction_count - 5u, FAKE_TX_WRITE,
                       C_TCPCI_REG_ROLE_CONTROL, 1u,
                       C_TCPCI_ROLE_SRC_CC2_RP_3A, 0u);
    assert_transaction(g_fake_transaction_count - 4u, FAKE_TX_READ,
                       C_TCPCI_REG_TCPC_CONTROL, 1u, 0u, 0u);
    assert_transaction(g_fake_transaction_count - 3u, FAKE_TX_WRITE,
                       C_TCPCI_REG_TCPC_CONTROL, 1u, 0x01u, 0u);
    assert_transaction(g_fake_transaction_count - 2u, FAKE_TX_WRITE,
                       C_TCPCI_REG_MESSAGE_HEADER_INFO, 1u,
                       C_TCPCI_MSG_HDR_SRC_DFP, 0u);
    assert_transaction(g_fake_transaction_count - 1u, FAKE_TX_WRITE,
                       C_TCPCI_REG_COMMAND, 1u,
                       C_TCPCI_CMD_SRC_VBUS_DEFAULT, 0u);

    /* POWER_STATUS 关注位达到 1Ch 后才以 Source+DFP 的 Header 发第二个
       PS_RDY。此前不得仅因为已写 77h 就提前发送。 */
    ctx.power_status = 0x1Cu;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_PS_RDY_TX);
    assert_transaction_data(g_fake_transaction_count - 2u, FAKE_TX_WRITE,
                            C_TCPCI_REG_TX_BYTE_CNT,
                            ps_rdy_from_new_source,
                            (uint8_t)sizeof(ps_rdy_from_new_source));
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_WAIT_SOURCE_CAP_START);
    assert(ctx.pd_message_id == 2u);
    assert(!ctx.pr_swap_in_progress);
    assert(ctx.pd_data_role_dfp);
    assert(g_fake_regs[C_TCPCI_REG_TCPC_CONTROL][0] == 0x01u);
    assert(g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] == 0x10u);
    assert_transaction(g_fake_transaction_count - 3u, FAKE_TX_READ,
                       C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert_transaction(g_fake_transaction_count - 2u, FAKE_TX_WRITE,
                       C_TCPCI_REG_POWER_CONTROL, 1u, 0x10u, 0u);
    assert_transaction(g_fake_transaction_count - 1u, FAKE_TX_READ,
                       C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);

    ctx.now_ms = ctx.pr_swap_deadline_ms - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PR_SWAP_WAIT_SOURCE_CAP_START);
    ctx.now_ms = ctx.pr_swap_deadline_ms;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.pr_swap_direction == C_TCPM_PR_SWAP_NONE);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOURCE_CAP);
    assert_transaction_data(g_fake_transaction_count - 2u, FAKE_TX_WRITE,
                            C_TCPCI_REG_TX_BYTE_CNT, source_caps_id2,
                            (uint8_t)sizeof(source_caps_id2));
    /* 必须先 44h 关本端 Sink 通路，收到旧 Source PS_RDY 后才允许
       77h 开本端 Source。测试同时确认交换中没有 99h/MASK/DRP 重配。 */
    assert(first_command_write_index(C_TCPCI_CMD_DISABLE_SINK_VBUS) <
           first_command_write_index(C_TCPCI_CMD_SRC_VBUS_DEFAULT));
    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0u);
    assert_pr_swap_did_not_reinitialize_connection();
}

static void prepare_pd3_sink_ready(tcpm_context_t *ctx)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->state = C_TCPM_STATE_READY;
    ctx->attached = true;
    ctx->cc_connected = true;
    ctx->cc_result_sink = true;
    ctx->pd_data_role_initialized = true;
    ctx->pd_data_role_dfp = false;
    ctx->pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx->pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx->sink_path_enabled = true;
    ctx->power_available = true;
    ctx->rx_pending = true;
    ctx->alert = C_TCPCI_ALERT_RECEIVE_SOP;
}

static void prepare_pd3_source_ready(tcpm_context_t *ctx)
{
    prepare_pd3_sink_ready(ctx);
    ctx->cc_result_sink = false;
    ctx->pd_data_role_dfp = true;
    ctx->sink_path_enabled = false;
}

static void fake_set_sop_control(uint16_t header)
{
    const uint8_t packet[] = {
        0x03u, 0x00u, (uint8_t)(header & 0xFFu), (uint8_t)(header >> 8u)
    };

    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, packet,
                   (uint8_t)sizeof(packet));
}

static void fake_set_sop_data1(uint16_t header)
{
    const uint8_t packet[] = {
        0x07u, 0x00u, (uint8_t)(header & 0xFFu), (uint8_t)(header >> 8u),
        0x00u, 0x00u, 0x00u, 0x00u
    };

    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, packet,
                   (uint8_t)sizeof(packet));
}

static void assert_last_control_reply(uint8_t header_low, uint8_t header_high)
{
    const uint8_t expected[] = {0x02u, header_low, header_high};

    /* RX完整读取和ReceiveSOP W1C之后，手动回复使用本地MessageID连续写51h，
       最后写50h启动SOP发送；这同时防止错误地提前清RX Buffer。 */
    assert(g_fake_transaction_count == 4u);
    /* 控制消息读取4字节（ByteCount+FrameType+Header），一对象数据消息读取
       8字节；两者都必须是本轮第一笔对30h的完整连续读取。 */
    assert(g_fake_transactions[0].kind == FAKE_TX_READ);
    assert(g_fake_transactions[0].reg == C_TCPCI_REG_RECEIVE_BUFFER);
    assert((g_fake_transactions[0].len == 4u) ||
           (g_fake_transactions[0].len == 8u));
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            expected, (uint8_t)sizeof(expected));
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
}

static void test_pd3_unsupported_messages_reply_not_supported(void)
{
    /* 要防止的回归：PD3.x Ready状态不能继续静默丢弃已识别但本项目完全
       不支持的消息。每一项都应在消费RX后发送Not_Supported(Type16)。 */
    static const uint8_t unsupported_data_types[] = {
        0x03u, /* BIST */
        0x05u, /* Battery_Status */
        0x06u, /* Alert */
        0x07u, /* Get_Country_Info */
        0x08u, /* Enter_USB */
        0x0Fu  /* 这里的Data Object全零，表示UVDM；SVDM另有NAK专项测试。 */
    };
    tcpm_context_t ctx;
    size_t index;

    /* Sink Ready收到GotoMin；当前RDO不声明GiveBack，因此明确不支持。 */
    fake_reset();
    prepare_pd3_sink_ready(&ctx);
    fake_set_sop_control(0x01A2u);
    tcpm_pd_handle_rx(&ctx);
    assert_last_control_reply(0x90u, 0x00u); /* Sink/UFP Not_Supported */

    for (index = 0u; index < sizeof(unsupported_data_types); ++index) {
        fake_reset();
        prepare_pd3_source_ready(&ctx);
        fake_set_sop_data1((uint16_t)(0x1080u |
                                      unsupported_data_types[index]));
        tcpm_pd_handle_rx(&ctx);
        assert_last_control_reply(0xB0u, 0x01u); /* Source/DFP Not_Supported */
    }
}

static void test_partner_identity_pd3_source_waits_for_sink_tx_timer(void)
{
    tcpm_context_t ctx;
    const uint8_t query[] = {6u, 0xAFu, 0x11u, 1u, 0xA0u, 0u, 0xFFu};
    fake_reset();
    prepare_pd3_source_ready(&ctx);
    ctx.rx_pending = false;
    ctx.alert = 0u;
    ctx.power_status = 0x1Cu;
    ctx.power_available = false;
    ctx.power_capability_valid = true;
    ctx.usb_data_path_enabled = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_COMPLETE;
    fake_set8(C_TCPCI_REG_ROLE_CONTROL, 0x2Du);
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, 0x1Au, 1u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, 0x1Au, 1u, 0x1Du, 0u);
    ctx.now_ms = 17u;
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 2u);
    ctx.now_ms = 18u;
    tcpm_state_step(&ctx);
    assert_transaction_data(2u, FAKE_TX_WRITE, 0x51u, query, sizeof(query));
    assert_transaction(3u, FAKE_TX_WRITE, 0x50u, 1u, 0x20u, 0u);
    assert(ctx.usb_data_path_enabled && !ctx.power_available);
}

static void prepare_partner_ready(tcpm_context_t *ctx, bool sink,
                                     bool pd3, bool cc2)
{
    fake_reset();
    prepare_pd3_source_ready(ctx);
    ctx->cc_result_sink = sink;
    ctx->cc_orientation_cc2 = cc2;
    ctx->cc_mos_allowed = true;
    ctx->pd_spec_revision = pd3 ? C_TCPM_PD_SPEC_REV30 : C_TCPM_PD_SPEC_REV20;
    ctx->rx_pending = false;
    ctx->alert = 0u;
    ctx->power_capability_valid = true;
    ctx->power_available = sink;
    ctx->sink_path_enabled = sink;
    ctx->power_status = sink ? 0x0Du : 0x1Cu;
    ctx->usb_data_path_enabled = true;
    ctx->cable_discovery_state = C_TCPM_CABLE_DISCOVERY_COMPLETE;
    fake_set8(0x1Au, cc2 ? 0x27u : 0x2Du);
    fake_set8(0x1Du, cc2 ? 0x1Cu : 0x13u);
}

static void prepare_partner_exchange(tcpm_context_t *ctx, bool sink,
                                     bool pd3, bool cc2)
{
    prepare_partner_ready(ctx, sink, pd3, cc2);
    tcpm_state_step(ctx);
    if (pd3 && !sink) {
        ctx->now_ms += 18u;
        tcpm_state_step(ctx);
    }
    assert(ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_TX);
    assert(ctx->pd_tx_kind == C_TCPM_PD_TX_PARTNER_IDENTITY);
}

static void test_partner_identity_ack_matrix(void)
{
    unsigned int sink, pd3, cc2, joint;
    for (sink = 0u; sink < 2u; ++sink) {
        for (pd3 = 0u; pd3 < 2u; ++pd3) {
            for (cc2 = 0u; cc2 < 2u; ++cc2) {
                for (joint = 0u; joint < 2u; ++joint) {
                    tcpm_context_t ctx;
                    uint8_t ack[] = {19u, 0u, 0x8Fu, 0x46u, 0x41u, 0xA0u, 0u, 0xFFu,
                        0x34u, 0x12u, 0u, 0x2Cu, 0u, 0u, 0u, 0u, 1u, 0u, 2u, 0u};
                    uint8_t query[] = {6u, 0xAFu, 0x11u, 1u, 0xA0u, 0u, 0xFFu};
                    prepare_partner_exchange(&ctx, sink != 0u, pd3 != 0u, cc2 != 0u);
                    query[1] = pd3 ? 0xAFu : 0x6Fu;
                    query[2] = sink ? 0x10u : 0x11u;
                    query[4] = pd3 ? 0xA0u : 0x80u;
                    assert_transaction_data(g_fake_transaction_count - 2u,
                                             FAKE_TX_WRITE, 0x51u, query, sizeof(query));
                    ack[2] = pd3 ? 0x8Fu : 0x4Fu;
                    ack[3] = sink ? 0x47u : 0x46u;
                    ack[5] = pd3 ? 0xA0u : 0x80u;
                    ctx.alert_pending = true;
                    fake_set16(0x10u, joint ? 0x44u : 0x40u);
                    fake_set_block(0x30u, ack, sizeof(ack));
                    tcpm_state_step(&ctx);
                    if (!joint) {
                        tcpm_state_step(&ctx);
                        assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_RESPONSE);
                        ctx.alert_pending = true;
                        fake_set16(0x10u, 0x04u);
                        tcpm_state_step(&ctx);
                    }
                    g_fake_transaction_count = 0u;
                    tcpm_state_step(&ctx);
                    assert_transaction(0u, FAKE_TX_READ, 0x30u, sizeof(ack), 0u, 0u);
                    assert_transaction(1u, FAKE_TX_WRITE, 0x10u, 2u, joint ? 0x44u : 4u, 0u);
                    assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_VALID);
                    assert(memcmp(ctx.partner_identity_header, &ack[8], 4u) == 0);
                    assert(ctx.pd_message_id == 1u && ctx.cable_tx_message_id == 0u);
                    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
                    tcpm_state_step(&ctx); /* AMS真正结束后恢复Source Rp。 */
                    assert(!ctx.partner_ams_rp_ng);
                    assert(g_fake_regs[0x1Au][0] == (cc2 ? 0x27u : 0x2Du));
                    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
                    assert(ctx.usb_data_path_enabled && ctx.sink_path_enabled == (sink != 0u));
                    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0u);
                    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SINK_VBUS) == 0u);
                }
            }
        }
    }
}

static void test_partner_identity_failure_retry_is_bounded(void)
{
    unsigned int discarded;
    for (discarded = 0u; discarded < 2u; ++discarded) {
        tcpm_context_t ctx;
        unsigned int attempt;
        prepare_partner_exchange(&ctx, false, true, false);
        for (attempt = 0u; attempt < 3u; ++attempt) {
            ctx.alert_pending = true;
            fake_set16(0x10u, discarded ? 0x20u : 0x10u);
            tcpm_state_step(&ctx);
            tcpm_state_step(&ctx);
            assert(ctx.pd_message_id == 0u);
            tcpm_state_step(&ctx); /* 退避前释放NG。 */
            assert(!ctx.partner_ams_rp_ng);
            assert(ctx.usb_data_path_enabled && ctx.power_status == 0x1Cu);
            g_fake_transaction_count = 0u;
            if (attempt == 2u) { break; }
            ctx.now_ms = ctx.partner_discovery_deadline_ms - 1u;
            tcpm_state_step(&ctx);
            assert(g_fake_transaction_count == 0u);
            ++ctx.now_ms;
            tcpm_state_step(&ctx);
            assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX);
            ctx.now_ms += 18u;
            tcpm_state_step(&ctx);
            assert(ctx.pd_tx_kind == C_TCPM_PD_TX_PARTNER_IDENTITY);
        }
        assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_DONE);
        ctx.now_ms += 1000u;
        tcpm_state_step(&ctx);
        assert(g_fake_transaction_count == 0u);
    }
}

static void test_partner_identity_busy_nak_not_supported_and_timeout(void)
{
    unsigned int outcome;
    for (outcome = 0u; outcome < 4u; ++outcome) {
        tcpm_context_t ctx;
        uint8_t response[] = {7u, 0u, 0x8Fu, 0x10u, 0x81u, 0xA0u, 0u, 0xFFu};
        prepare_partner_exchange(&ctx, false, true, false);
        ctx.alert_pending = true;
        fake_set16(0x10u, 0x40u);
        tcpm_state_step(&ctx);
        tcpm_state_step(&ctx);
        g_fake_transaction_count = 0u;
        if (outcome < 3u) {
            if (outcome == 0u) { response[4] = 0xC1u; } /* BUSY */
            if (outcome == 2u) {
                fake_set_sop_control(0x0090u); /* PD3 Not_Supported */
            } else {
                fake_set_block(0x30u, response, sizeof(response));
            }
            ctx.alert_pending = true;
            fake_set16(0x10u, 0x04u);
            tcpm_state_step(&ctx);
            tcpm_state_step(&ctx);
        } else {
            ctx.now_ms = ctx.partner_discovery_deadline_ms;
            tcpm_state_step(&ctx);
        }
        assert(ctx.partner_discovery_state == (outcome == 0u ?
            C_TCPM_PARTNER_DISCOVERY_RETRY : C_TCPM_PARTNER_DISCOVERY_DONE));
        tcpm_state_step(&ctx);
        assert(!ctx.partner_ams_rp_ng && g_fake_regs[0x1Au][0] == 0x2Du);
        assert(ctx.pd_message_id == 1u);
        assert(ctx.usb_data_path_enabled);
        assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    }
}

static void test_partner_identity_sink_checks_only_locked_cc(void)
{
    tcpm_context_t ctx;
    prepare_partner_exchange(&ctx, true, true, true);
    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    tcpm_state_step(&ctx);
    ctx.now_ms = ctx.partner_discovery_deadline_ms;
    g_fake_transaction_count = 0u;
    fake_set8(0x1Du, 0x1Bu); /* CC1=3A，但锁定CC2仅1.5A。 */
    tcpm_state_step(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(g_fake_transaction_count == 1u);
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 1u); /* NG时不满速轮询。 */
    ctx.now_ms = ctx.partner_discovery_deadline_ms;
    fake_set8(0x1Du, 0x1Cu);
    tcpm_state_step(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_PARTNER_IDENTITY);
    assert(ctx.cc_orientation_cc2 && ctx.sink_path_enabled);
}

static void test_partner_identity_request_preempts_arbitration(void)
{
    tcpm_context_t ctx;
    const uint8_t request[] = {7u, 0u, 0x82u, 0x10u, 0xC8u, 0x20u, 3u, 0x10u};
    prepare_partner_ready(&ctx, false, true, false);
    tcpm_state_step(&ctx);
    assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    ctx.advertised_pdo_count = 1u;
    ctx.advertised_pdo[0] = 200u;
    g_fake_transaction_count = 0u;
    ctx.alert_pending = true;
    fake_set16(0x10u, 0x04u);
    fake_set_block(0x30u, request, sizeof(request));
    tcpm_state_step(&ctx);
    tcpm_state_step(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_ACCEPT);
    assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_DONE);
    /* 后继供电AMS尚未结束，不能因为身份查询取消就释放NG。 */
    assert(ctx.partner_ams_rp_ng && g_fake_regs[0x1Au][0] == 0x1Du);
    assert(ctx.source_contract_pending);
}

static void test_partner_ams_restore_guards_and_hard_reset(void)
{
    unsigned int mode;
    for (mode = 0u; mode < 5u; ++mode) {
        tcpm_context_t ctx = {0};
        fake_reset();
        ctx.attached = mode != 0u;
        ctx.partner_ams_rp_ng = true;
        fake_set8(0x1Au, mode == 1u ? 0x02u : 0x1Du);
        if (mode == 2u) { g_fake_read_status[0x1Au] = TCPM_ERR_NACK; }
        if (mode == 3u) { g_fake_write_status[0x1Au] = TCPM_ERR_NACK; }
        assert(tcpm_pd_finish_partner_ams(&ctx) == (mode < 2u || mode == 4u));
        assert(ctx.partner_ams_rp_ng == (mode == 2u || mode == 3u));
        if (mode == 0u) { assert(g_fake_transaction_count == 0u); }
        if (mode == 1u) { assert(g_fake_regs[0x1Au][0] == 0x02u); }
        if (mode == 4u) { assert(g_fake_regs[0x1Au][0] == 0x2Du); }
    }
    {
        tcpm_context_t ctx;
        prepare_partner_exchange(&ctx, false, true, false);
        tcpm_pd_reset_protocol(&ctx);
        assert(ctx.partner_ams_rp_ng); /* 协议清零不能抹掉硬件恢复责任。 */
        ctx.state = C_TCPM_STATE_HARD_RESET_RECOVERY;
        ctx.hard_reset_recovery_deadline_ms = 1000u;
        /* 本测试仅隔离验证已完成电源恢复后的Rp/能力重建。 */
        ctx.hard_reset_phase = C_TCPM_HR_WAIT_5V;
        ctx.hard_reset_phase_deadline_ms = 1000u;
        fake_set8(0x1Eu, 0x1Cu);
        tcpm_state_step(&ctx);
        assert(!ctx.partner_ams_rp_ng && g_fake_regs[0x1Au][0] == 0x2Du);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOURCE_CAP);
    }
}

static void test_partner_identity_rejects_unmatched_ack_and_failed_w1c(void)
{
    unsigned int invalid;
    for (invalid = 0u; invalid < 6u; ++invalid) {
        tcpm_context_t ctx;
        uint8_t ack[] = {19u, 0u, 0x8Fu, 0x46u, 0x41u, 0xA0u, 0u, 0xFFu,
            0x34u, 0x12u, 0u, 0x2Cu, 0u, 0u, 0u, 0u, 1u, 0u, 2u, 0u};
        prepare_partner_exchange(&ctx, false, true, false);
        if (invalid == 0u) { ack[6] = 1u; } /* SVID错误 */
        if (invalid == 1u) { ack[4] = 0x42u; } /* 命令错误 */
        if (invalid == 2u) { ack[5] = 0xA1u; } /* ObjectPosition非0 */
        if (invalid == 3u) { ack[3] = 0x56u; } /* NDO与真实长度矛盾 */
        ctx.alert_pending = true;
        fake_set16(0x10u, invalid == 4u ? 0x14u : 0x44u);
        fake_set_block(0x30u, ack, sizeof(ack));
        tcpm_state_step(&ctx);
        if (invalid == 5u) { g_fake_write_status[0x10u] = TCPM_ERR_NACK; }
        tcpm_state_step(&ctx);
        assert(ctx.partner_discovery_state != C_TCPM_PARTNER_DISCOVERY_VALID);
        assert(ctx.partner_identity_header[0] == 0u);
        if (invalid == 5u) {
            assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
            assert(ctx.pd_message_id == 0u && ctx.tx_result_pending);
        }
    }
}

static void test_partner_identity_tx_timeout_keeps_power_for_soft_reset(void)
{
    tcpm_context_t ctx;
    prepare_partner_exchange(&ctx, false, true, false);
    ctx.now_ms = ctx.pd_tx_deadline_ms;
    g_fake_transaction_count = 0u;
    tcpm_state_step(&ctx);
    assert_transaction(0u, FAKE_TX_WRITE, 0x23u, 1u, 0xDDu, 0u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_TX);
    assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_DONE);
    assert(ctx.partner_ams_rp_ng); /* 继任SoftReset AMS仍需要NG。 */
    assert(ctx.usb_data_path_enabled && ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
}

static void test_partner_identity_wait_response_preemption_keeps_rp_owner(void)
{
    unsigned int soft_reset;
    for (soft_reset = 0u; soft_reset < 2u; ++soft_reset) {
        tcpm_context_t ctx;
        const uint8_t request[] = {7u, 0u, 0x82u, 0x10u, 0xC8u, 0x20u, 3u, 0x10u};
        prepare_partner_exchange(&ctx, false, true, false);
        ctx.tx_result_pending = true;
        ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
        tcpm_state_step(&ctx);
        assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_RESPONSE);
        ctx.advertised_pdo_count = 1u;
        ctx.advertised_pdo[0] = 200u;
        ctx.alert_pending = true;
        fake_set16(0x10u, 0x04u);
        if (soft_reset) { fake_set_sop_control(0x008Du); }
        else { fake_set_block(0x30u, request, sizeof(request)); }
        tcpm_state_step(&ctx);
        tcpm_state_step(&ctx);
        assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_DONE);
        assert(ctx.partner_ams_rp_ng);
        assert(ctx.pd_tx_kind == (soft_reset ? C_TCPM_PD_TX_SOFT_RESET_ACCEPT :
                                               C_TCPM_PD_TX_ACCEPT));
        ctx.tx_result_pending = true;
        ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
        tcpm_state_step(&ctx);
        if (soft_reset) {
            assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOURCE_CAP);
            assert(ctx.partner_ams_rp_ng); /* 新能力AMS仍未结束。 */
        } else {
            fake_set8(0x1Eu, 0x1Cu);
            tcpm_state_step(&ctx);
            assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOURCE_PS_RDY);
            ctx.tx_result_pending = true;
            ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
            tcpm_state_step(&ctx);
            tcpm_state_step(&ctx);
            assert(!ctx.partner_ams_rp_ng && g_fake_regs[0x1Au][0] == 0x2Du);
        }
    }
}

static void test_partner_identity_rp_failure_enters_backoff(void)
{
    unsigned int write_failure;
    for (write_failure = 0u; write_failure < 2u; ++write_failure) {
        tcpm_context_t ctx;
        prepare_partner_ready(&ctx, false, true, true);
        if (write_failure) { g_fake_write_status[0x1Au] = TCPM_ERR_NACK; }
        else { g_fake_read_status[0x1Au] = TCPM_ERR_NACK; }
        tcpm_state_step(&ctx);
        assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
        assert(ctx.deadline_ms == 10u);
        assert(g_fake_write_attempts[0x51u] == 0u);
        assert(ctx.partner_ams_rp_ng == (write_failure != 0u));
    }
}

static void test_partner_identity_stale_response_does_not_finish_query(void)
{
    unsigned int stage;
    for (stage = 0u; stage < 3u; ++stage) {
        tcpm_context_t ctx;
        uint8_t ack[] = {19u, 0u, 0x8Fu, 0x46u, 0x41u, 0xA0u, 0u, 0xFFu,
            0x34u, 0x12u, 0u, 0x2Cu, 0u, 0u, 0u, 0u, 1u, 0u, 2u, 0u};
        prepare_partner_exchange(&ctx, false, true, false);
        ctx.tx_result_pending = true;
        ctx.tx_status = stage == 0u ? C_TCPCI_ALERT_TX_SUCCESS : C_TCPCI_ALERT_TX_FAILED;
        tcpm_state_step(&ctx);
        if (stage == 2u) {
            tcpm_state_step(&ctx); /* 恢复Rp，然后开始下一轮18ms仲裁。 */
            ctx.now_ms = ctx.partner_discovery_deadline_ms;
            tcpm_state_step(&ctx);
            assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX);
        }
        ctx.alert_pending = true;
        fake_set16(0x10u, 0x04u);
        fake_set_block(0x30u, ack, sizeof(ack));
        tcpm_state_step(&ctx);
        tcpm_state_step(&ctx);
        if (stage == 0u) {
            assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_VALID);
            ack[8] = 0xAAu; /* 相同Header/ID的重复包不得覆盖已交付身份。 */
            ctx.alert_pending = true;
            fake_set16(0x10u, 0x04u);
            fake_set_block(0x30u, ack, sizeof(ack));
            tcpm_state_step(&ctx);
            tcpm_state_step(&ctx);
            assert(ctx.partner_identity_header[0] == 0x34u);
        } else {
            assert(ctx.partner_discovery_state != C_TCPM_PARTNER_DISCOVERY_VALID);
            assert(ctx.partner_identity_header[0] == 0u);
        }
    }
}

static void test_svdm_unknown_request_uses_nak_and_preserves_contract(void)
{
    /* 手工给出PD与VDM报头：覆盖两种电源角色、PD2/PD3和SVDM版本回退。
       0x1234是本机未实现的SVID；Command=Enter Mode、ObjectPosition=3。
       NAK应只有一个VDM Header，不能发送普通Not_Supported或回传额外VDO。 */
    static const uint8_t cases[][6] = {
        /* RX PD_L/H, RX VDM_H, TX PD_L/H (ID=5), TX VDM_H */
        {0xAFu, 0x11u, 0xA3u, 0x8Fu, 0x1Au, 0xA3u},
        {0x8Fu, 0x10u, 0xA0u, 0xAFu, 0x1Bu, 0xA0u},
        {0x6Fu, 0x11u, 0x83u, 0x4Fu, 0x1Au, 0x83u},
        {0xAFu, 0x11u, 0x83u, 0x8Fu, 0x1Au, 0x83u},
        {0xAFu, 0x11u, 0xE3u, 0x8Fu, 0x1Au, 0xA3u}
    };
    unsigned i, result;
    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        for (result = 0x10u; result <= 0x40u; result <<= 1u) {
            tcpm_context_t ctx;
            uint8_t rx[] = {7u, 0u, cases[i][0], cases[i][1],
                            i == 1u ? 3u : 4u, cases[i][2], 0x34u, 0x12u};
            uint8_t tx[] = {6u, cases[i][3], cases[i][4],
                            i == 1u ? 0x83u : 0x84u, cases[i][5], 0x34u, 0x12u};
            fake_reset();
            if (i == 1u) { prepare_pd3_source_ready(&ctx); }
            else { prepare_pd3_sink_ready(&ctx); }
            if (i == 2u) { ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV20; }
            ctx.pd_message_id = 5u;
            ctx.vconn_source = true;
            ctx.usb_data_path_enabled = ctx.pd_data_role_dfp;
            ctx.active_voltage_50mv = 100u;
            ctx.active_current_10ma = 200u;
            fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, rx, sizeof(rx));
            tcpm_pd_handle_rx(&ctx);
            assert(g_fake_transaction_count == 4u);
            assert_transaction(0u, FAKE_TX_READ, 0x30u, sizeof(rx), 0u, 0u);
            assert_transaction(1u, FAKE_TX_WRITE, 0x10u, 2u, 4u, 0u);
            assert_transaction_data(2u, FAKE_TX_WRITE, 0x51u, tx, sizeof(tx));
            assert_transaction(3u, FAKE_TX_WRITE, 0x50u, 1u,
                               i == 2u ? 0x30u : 0x20u, 0u);
            assert(ctx.pd_message_id == 5u);
            ctx.tx_status = (uint8_t)result;
            ctx.tx_result_pending = true;
            tcpm_pd_handle_tx_result(&ctx);
            assert(ctx.pd_message_id == (result == 0x40u ? 6u : 5u));
            assert(ctx.state == C_TCPM_STATE_READY);
            assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
            assert(ctx.active_voltage_50mv == 100u && ctx.active_current_10ma == 200u);
            assert(ctx.vconn_source);
            assert(ctx.sink_path_enabled == ctx.cc_result_sink);
            assert(ctx.usb_data_path_enabled == ctx.pd_data_role_dfp);
            assert(g_fake_transaction_count == 4u);
            assert(g_tcpm_host_usb_path_disable_count == 0u);
            /* 相同接收MessageID的重传只消费，不再次回复。 */
            ctx.rx_pending = true;
            ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
            tcpm_pd_handle_rx(&ctx);
            assert(g_fake_transaction_count == 6u);
        }
    }
}

static void test_svdm_attention_and_unsolicited_responses_have_no_reply(void)
{
    /* Attention没有应答；0x41复现实测的孤立Discover Identity ACK，
       其余三项覆盖ACK/NAK/BUSY响应。Enter/Exit请求改由独立NAK测试覆盖。 */
    static const uint8_t commands[] = {
        0x06u, 0x41u, 0x43u, 0x83u, 0xC3u
    };
    unsigned i;
    for (i = 0u; i < sizeof(commands); ++i) {
        tcpm_context_t ctx;
        uint8_t rx[] = {7u, 0u, 0x8Fu, 0x10u, commands[i], 0xA1u, 1u, 0xFFu};
        fake_reset();
        prepare_pd3_source_ready(&ctx);
        ctx.usb_data_path_enabled = true;
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, rx, sizeof(rx));
        tcpm_pd_handle_rx(&ctx);
        assert(g_fake_transaction_count == 2u); /* 30h完整读完，然后W1C。 */
        assert(ctx.state == C_TCPM_STATE_READY);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
        assert(ctx.usb_data_path_enabled);
    }
}

static void test_svdm_discover_identity_request_uses_minimal_ack(void)
{
    /* 本端作为身份响应者只接受格式完整的USB-IF Discover Identity请求。
       ACK共4个VDO：VDM Header、ID Header、Cert Stat、Product；身份字段
       从统一配置宏展开，发送成功只递增普通SOP MessageID并保持供电合同。 */
    static const uint8_t versions[][4] = {
        /* RX PD_L, RX VDM_H, TX PD_L, TX VDM_H */
        {0x8Fu, 0xA0u, 0xAFu, 0xA0u}, /* PD3.0 / SVDM2.0 */
        {0x8Fu, 0xA8u, 0xAFu, 0xA0u}, /* 接收SVDM2.1，按本端2.0回复 */
        {0x4Fu, 0x80u, 0x6Fu, 0x80u}  /* PD2.0 / SVDM1.0 */
    };
    unsigned i;

    for (i = 0u; i < sizeof(versions) / sizeof(versions[0]); ++i) {
        tcpm_context_t ctx;
        uint8_t request[] = {
            7u, 0u, versions[i][0], 0x16u,
            0x01u, versions[i][1], 0x00u, 0xFFu
        };
        uint8_t expected[] = {
            18u, versions[i][2], 0x41u,
            0x41u, versions[i][3], 0x00u, 0xFFu,
            (uint8_t)C_TCPM_IDENTITY_ID_HEADER_VDO,
            (uint8_t)(C_TCPM_IDENTITY_ID_HEADER_VDO >> 8u),
            (uint8_t)(C_TCPM_IDENTITY_ID_HEADER_VDO >> 16u),
            (uint8_t)(C_TCPM_IDENTITY_ID_HEADER_VDO >> 24u),
            (uint8_t)C_TCPM_IDENTITY_XID,
            (uint8_t)(C_TCPM_IDENTITY_XID >> 8u),
            (uint8_t)(C_TCPM_IDENTITY_XID >> 16u),
            (uint8_t)(C_TCPM_IDENTITY_XID >> 24u),
            /* Product VDO=60210100h，小端线上字节必须为00 01 21 60。
               使用固定期望值，避免字段宏再次写反时测试仍跟着错误宏通过。 */
            0x00u, 0x01u, 0x21u, 0x60u
        };

        fake_reset();
        prepare_pd3_source_ready(&ctx);
        if (i == 2u) { ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV20; }
        ctx.active_voltage_50mv = 100u;
        ctx.active_current_10ma = 300u;
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, request, sizeof(request));
        tcpm_pd_handle_rx(&ctx);
        assert(g_fake_transaction_count == 4u);
        assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                                expected, sizeof(expected));
        assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                           i == 2u ? C_TCPCI_TRANSMIT_SOP_RETRY3
                                   : C_TCPCI_TRANSMIT_SOP_RETRY2,
                           0u);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SVDM_ACK);
        assert(ctx.pd_message_id == 0u);
        ctx.tx_result_pending = true;
        ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
        tcpm_pd_handle_tx_result(&ctx);
        assert(ctx.pd_message_id == 1u);
        assert(ctx.state == C_TCPM_STATE_READY);
        assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
        assert(ctx.active_voltage_50mv == 100u);
        assert(ctx.active_current_10ma == 300u);
    }
}

static void test_svdm_discover_svids_and_modes_use_ack(void)
{
    /* 被动发现只公开能力：SVIDs返回DP SVID和终止符，Modes返回本板DFP_D
       C/D/E能力。收到SVDM2.1查询仍按本端实现的SVDM2.0回复。 */
    static const uint8_t request[][8] = {
        {7u, 0u, 0x8Fu, 0x16u, 0x02u, 0xA8u, 0x00u, 0xFFu},
        {7u, 0u, 0x8Fu, 0x18u, 0x03u, 0xA0u, 0x01u, 0xFFu}
    };
    static const uint8_t expected[][11] = {
        {10u, 0xAFu, 0x21u, 0x42u, 0xA0u, 0x00u, 0xFFu,
         0x00u, 0x00u, 0x01u, 0xFFu},
        {10u, 0xAFu, 0x21u, 0x43u, 0xA0u, 0x01u, 0xFFu,
         (uint8_t)TCPM_DP_LOCAL_MODE_VDO,
         (uint8_t)(TCPM_DP_LOCAL_MODE_VDO >> 8u),
         (uint8_t)(TCPM_DP_LOCAL_MODE_VDO >> 16u),
         (uint8_t)(TCPM_DP_LOCAL_MODE_VDO >> 24u)}
    };
    unsigned i;

    for (i = 0u; i < 2u; ++i) {
        tcpm_context_t ctx;
        fake_reset();
        prepare_pd3_source_ready(&ctx);
        ctx.usb_data_path_enabled = true;
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, request[i], sizeof(request[i]));
        tcpm_pd_handle_rx(&ctx);
        assert(g_fake_transaction_count == 4u);
        assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                                expected[i], sizeof(expected[i]));
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SVDM_ACK);
        assert(ctx.pd_message_id == 0u);
        assert(ctx.state == C_TCPM_STATE_READY);
        assert(ctx.usb_data_path_enabled);
        assert(!ctx.altmode.entered);
        ctx.tx_result_pending = true;
        ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
        tcpm_pd_handle_tx_result(&ctx);
        assert(ctx.pd_message_id == 1u);
        assert(ctx.state == C_TCPM_STATE_READY);
        assert(ctx.usb_data_path_enabled);
        assert(!ctx.altmode.entered);
    }
}

static void test_svdm_partner_enter_mode_is_nak(void)
{
    /* 本端只允许自己的DFP策略进入DP模式。对端主动Enter Mode得到Structured
       VDM NAK，但不能改变MUX、HPD、供电合同或altmode.entered。 */
    const uint8_t request[] = {
        7u, 0u, 0x8Fu, 0x16u, 0x04u, 0xA1u, 0x01u, 0xFFu
    };
    const uint8_t expected[] = {
        6u, 0xAFu, 0x11u, 0x84u, 0xA1u, 0x01u, 0xFFu
    };
    tcpm_context_t ctx;

    fake_reset();
    prepare_pd3_source_ready(&ctx);
    ctx.usb_data_path_enabled = true;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, request, sizeof(request));
    tcpm_pd_handle_rx(&ctx);
    assert(g_fake_transaction_count == 4u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            expected, sizeof(expected));
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SVDM_NAK);
    assert(ctx.usb_data_path_enabled);
    assert(!ctx.altmode.entered);
}

static void test_svdm_request_during_source_arbitration_resumes_discovery(void)
{
    /* Source刚把Rp切到SinkTxNG、尚未发送本端Identity时，对端先发来一条
       Discover Identity请求。本端先ACK，但不能永久取消自己的主动发现。 */
    const uint8_t request[] = {
        7u, 0u, 0x8Fu, 0x16u, 0x01u, 0xA0u, 0x00u, 0xFFu
    };
    tcpm_context_t ctx;

    prepare_partner_ready(&ctx, false, true, false);
    tcpm_state_step(&ctx);
    assert(ctx.partner_discovery_state ==
           C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX);

    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, request, sizeof(request));
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SVDM_ACK);
    assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_RETRY);

    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);

    ctx.now_ms = ctx.partner_discovery_deadline_ms;
    tcpm_state_step(&ctx);
    assert(ctx.partner_discovery_state ==
           C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX);
    ctx.now_ms = ctx.partner_discovery_deadline_ms;
    tcpm_state_step(&ctx);
    assert(ctx.partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_TX);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_PARTNER_IDENTITY);
}

static void prepare_unknown_svdm_rx(tcpm_context_t *ctx)
{
    const uint8_t rx[] = {7u, 0u, 0x8Fu, 0x10u, 3u, 0xA0u, 0x34u, 0x12u};
    fake_reset();
    prepare_pd3_source_ready(ctx);
    ctx->pd_message_id = 5u;
    ctx->usb_data_path_enabled = true;
    ctx->vconn_source = true;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, rx, sizeof(rx));
}

static void test_svdm_rx_with_previous_tx_result_uses_new_message_id(void)
{
    tcpm_context_t ctx;
    const uint8_t expected[] = {6u, 0xAFu, 0x1Du, 0x83u, 0xA0u, 0x34u, 0x12u};
    prepare_unknown_svdm_rx(&ctx);
    ctx.pd_tx_kind = C_TCPM_PD_TX_SVDM_NAK;
    ctx.tx_result_pending = true;
    ctx.tx_status = 0x40u;
    ctx.alert = 0x44u;
    tcpm_pd_handle_rx(&ctx);
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, 0x30u, 8u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, 0x10u, 2u, 0x44u, 0u);
    assert_transaction_data(2u, FAKE_TX_WRITE, 0x51u, expected, sizeof(expected));
    assert(ctx.pd_message_id == 6u);
    assert(!ctx.tx_result_pending);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SVDM_NAK);
}

static void test_svdm_nak_tx_timeout_resynchronizes_without_dropping_power(void)
{
    tcpm_context_t ctx;
    prepare_unknown_svdm_rx(&ctx);
    tcpm_pd_handle_rx(&ctx);
    assert(g_fake_transaction_count == 4u);
    ctx.now_ms = ctx.pd_tx_deadline_ms;
    tcpm_pd_state_step(&ctx);
    /* 没有TX结果就无法确定编号是否被对端确认。不能盲目重发NAK或回INIT，
       先DD丢弃旧缓冲，再发送Soft_Reset重新同步；此时保留供电/USB/VCONN。 */
    assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_TX);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.usb_data_path_enabled && ctx.vconn_source);
    assert(count_command_writes(C_TCPCI_CMD_RESET_TRANSMIT_BUFFER) == 1u);
    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0u);
    assert(g_tcpm_host_usb_path_disable_count == 0u);
}

static void test_svdm_busy_or_failed_receive_never_overwrites_tx(void)
{
    tcpm_context_t ctx;
    unsigned condition;
    for (condition = 0u; condition < 7u; ++condition) {
        prepare_unknown_svdm_rx(&ctx);
        switch (condition) {
        case 0u: ctx.state = C_TCPM_STATE_WAIT_PS_RDY; break;
        case 1u: ctx.dr_swap_request_sent = true; break;
        case 2u: ctx.source_contract_pending = true; break;
        case 3u: ctx.pd_tx_kind = C_TCPM_PD_TX_SINK_CAP; break;
        case 4u: ctx.pd_contract_state = C_TCPM_PD_CONTRACT_NONE; break;
        case 5u: g_fake_read_status[0x30u] = TCPM_ERR_NACK; break;
        case 6u: g_fake_write_status[0x10u] = TCPM_ERR_NACK; break;
        }
        tcpm_pd_handle_rx(&ctx);
        assert(g_fake_write_attempts[0x51u] == 0u);
        assert(g_fake_write_attempts[0x50u] == 0u);
        if (condition == 0u) { assert(ctx.state == C_TCPM_STATE_WAIT_PS_RDY); }
        if (condition == 3u) { assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SINK_CAP); }
        if (condition >= 5u) { assert(ctx.state == C_TCPM_STATE_I2C_ERROR); }
        assert(ctx.usb_data_path_enabled && ctx.vconn_source);
    }
}

static void test_svdm_tx_result_does_not_cancel_new_source_caps_request(void)
{
    const uint8_t vdm[] = {7u, 0u, 0xAFu, 0x11u, 3u, 0xA0u, 0x34u, 0x12u};
    const uint8_t caps[] = {7u, 0u, 0xA1u, 0x13u, 0xC8u, 0x90u, 1u, 0u};
    unsigned result;
    for (result = 0x10u; result <= 0x40u; result <<= 1u) {
        tcpm_context_t ctx;
        fake_reset();
        prepare_pd3_sink_ready(&ctx);
        ctx.pd_message_id = 5u;
        ctx.active_voltage_50mv = 400u;
        ctx.active_current_10ma = 200u;
        ctx.selected_pdo = 5u;
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, vdm, sizeof(vdm));
        tcpm_pd_handle_rx(&ctx);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SVDM_NAK);
        /* 新能力仅剩5V，必须启动新Request；VDM旧TX不能覆盖这个决定。 */
        ctx.rx_pending = true;
        ctx.tx_result_pending = true;
        ctx.tx_status = (uint8_t)result;
        ctx.alert = (uint16_t)(4u | result);
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, caps, sizeof(caps));
        tcpm_pd_handle_rx(&ctx);
        assert(ctx.state == C_TCPM_STATE_SEND_REQUEST);
        tcpm_pd_state_step(&ctx); /* 先结束旧NAK的TX结果。 */
        assert(ctx.state == C_TCPM_STATE_SEND_REQUEST);
        assert(ctx.pd_message_id == (result == 0x40u ? 6u : 5u));
        tcpm_pd_state_step(&ctx);
        assert(ctx.state == C_TCPM_STATE_WAIT_REQUEST_TX);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_REQUEST);
        assert(ctx.sink_path_enabled);
    }
}

static void test_svdm_nak_extra_vdo_and_staging_failures(void)
{
    const uint8_t rx[] = {11u, 0u, 0x8Fu, 0x20u, 0x10u, 0xA1u, 1u, 0xFFu,
                          0xA5u, 0x5Au, 0x12u, 0x34u};
    const uint8_t tx[] = {6u, 0xAFu, 0x1Bu, 0x90u, 0xA1u, 1u, 0xFFu};
    unsigned failure;
    for (failure = 0u; failure <= 2u; ++failure) {
        tcpm_context_t ctx;
        prepare_unknown_svdm_rx(&ctx);
        /* DP Status/Configure请求仍只返回NAK Header，不附带请求VDO，
           更不能把它错误当作允许开启DP的证明。 */
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, rx, sizeof(rx));
        if (failure != 0u) {
            g_fake_write_status[failure == 1u ? 0x51u : 0x50u] = TCPM_ERR_NACK;
        }
        tcpm_pd_handle_rx(&ctx);
        assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
        assert(ctx.vconn_source && ctx.usb_data_path_enabled);
        assert(ctx.pd_message_id == 5u);
        if (failure == 0u) {
            assert(g_fake_transaction_count == 4u);
            assert_transaction(0u, FAKE_TX_READ, 0x30u, sizeof(rx), 0u, 0u);
            assert_transaction_data(2u, FAKE_TX_WRITE, 0x51u, tx, sizeof(tx));
        } else {
            assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
            assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
            assert(g_fake_write_attempts[0x50u] == (failure == 1u ? 0u : 1u));
            assert(count_command_writes(C_TCPCI_CMD_RESET_TRANSMIT_BUFFER) == 1u);
        }
    }
}

static void test_pd3_ping_is_goodcrc_only_and_has_no_policy_reply(void)
{
    tcpm_context_t ctx;

    fake_reset();
    prepare_pd3_sink_ready(&ctx);
    fake_set_sop_control(0x01A5u);
    tcpm_pd_handle_rx(&ctx);

    /* TCPC已经自动发送GoodCRC；TCPM只完整读取并W1C，不写51h/50h。 */
    assert(g_fake_transaction_count == 2u);
    assert(ctx.state == C_TCPM_STATE_READY);
}

static void test_pd3_unexpected_ready_control_starts_soft_reset(void)
{
    static const uint8_t unexpected_types[] = {
        0x03u, /* Accept */
        0x04u, /* Reject */
        0x06u, /* PS_RDY */
        0x0Cu, /* Wait */
        0x0Fu, /* Data_Reset_Complete */
        0x10u  /* Not_Supported */
    };
    tcpm_context_t ctx;
    size_t index;

    for (index = 0u; index < sizeof(unexpected_types); ++index) {
        fake_reset();
        prepare_pd3_sink_ready(&ctx);
        fake_set_sop_control((uint16_t)(0x01A0u | unexpected_types[index]));
        tcpm_pd_handle_rx(&ctx);
        /* Soft_Reset Type13，使用当前Sink/UFP/PD3身份；发送后等待其Tx结果。 */
        assert_last_control_reply(0x8Du, 0x00u);
    }
}

/* 必须从主分发入口走完流程；直接调用 PD 子入口抓不到漏转发的缺陷。 */
static void prepare_initiated_soft_reset(tcpm_context_t *ctx, bool source)
{
    fake_reset();
    if (source) {
        prepare_pd3_source_ready(ctx);
    } else {
        prepare_pd3_sink_ready(ctx);
    }
    ctx->now_ms = 100u;
    /* 原会话最后一包和复位后的 Accept 都使用 ID=0，覆盖旧去重记录冲突。 */
    fake_set_sop_control(source ? 0x008Cu : 0x01ACu);
    tcpm_state_step(ctx);
    assert(ctx->state == C_TCPM_STATE_WAIT_SOFT_RESET_TX);
    assert(ctx->pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET);
    g_fake_transaction_count = 0u;
}

static void test_main_dispatch_soft_reset_success(void)
{
    unsigned int source, combined;
    for (source = 0u; source < 2u; ++source) {
        for (combined = 0u; combined < 2u; ++combined) {
            tcpm_context_t ctx;
            prepare_initiated_soft_reset(&ctx, source != 0u);
            ctx.alert_pending = true;
            fake_set16(C_TCPCI_REG_ALERT, combined ? 0x0044u : 0x0040u);
            fake_set_sop_control(source ? 0x0083u : 0x01A3u);
            tcpm_state_step(&ctx); /* 读 ALERT；联合事件不能提前清 RX。 */
            assert(ctx.tx_result_pending);
            assert(g_fake_transaction_count == (combined ? 1u : 2u));
            tcpm_state_step(&ctx);
            if (!combined) {
                assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT);
                assert(ctx.pd_message_id == 0u);
                assert(ctx.pd_wait_deadline_ms ==
                       100u + C_TCPM_SENDER_RESPONSE_TIMEOUT_MS);
                ctx.alert_pending = true;
                fake_set16(C_TCPCI_REG_ALERT, 0x0004u);
                tcpm_state_step(&ctx);
                assert(ctx.rx_pending);
                tcpm_state_step(&ctx);
            } else {
                assert_transaction(1u, FAKE_TX_READ, 0x30u, 4u, 0u, 0u);
                assert_transaction(2u, FAKE_TX_WRITE, 0x10u, 2u, 0x44u, 0u);
            }
            assert(ctx.state == C_TCPM_STATE_READY);
            assert(!ctx.rx_pending && !ctx.tx_result_pending);
            assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
            assert(ctx.sink_path_enabled == (source == 0u));
            assert(ctx.power_available);
            assert(ctx.pd_message_id == 0u);
            assert(ctx.pd_tx_kind == (source ? C_TCPM_PD_TX_SOURCE_CAP :
                                              C_TCPM_PD_TX_NONE));
            assert(count_command_writes(C_TCPCI_CMD_DISABLE_SINK_VBUS) == 0u);
            assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0u);
        }
    }
}

static void test_soft_reset_old_id_bypass_requires_success(void)
{
    static const uint16_t alerts[] = {0x04u, 0x14u, 0x24u, 0x54u, 0x64u};
    unsigned int source, i;
    for (source = 0u; source < 2u; ++source) {
        for (i = 0u; i < sizeof(alerts) / sizeof(alerts[0]); ++i) {
            tcpm_context_t ctx;
            prepare_initiated_soft_reset(&ctx, source != 0u);
            ctx.alert_pending = true;
            fake_set16(C_TCPCI_REG_ALERT, alerts[i]);
            fake_set_sop_control(source ? 0x0083u : 0x01A3u);
            tcpm_state_step(&ctx);
            tcpm_state_step(&ctx);
            /* 无成功，或成功位混有 Failed/Discarded，均不能完成复位。 */
            assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_TX);
            assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET);
            assert(ctx.rx_last_message_id_valid);
            assert(ctx.rx_last_message_id == 0u);
            assert(g_fake_transaction_count == 3u);
            assert_transaction(2u, FAKE_TX_WRITE, 0x10u, 2u,
                               (uint8_t)alerts[i], 0u);
        }
    }
}

static void test_soft_reset_old_id_bypass_keeps_header_and_cable_guards(void)
{
    static const uint8_t packets[][4] = {
        {3u, 0u, 0x83u, 0x00u}, /* 错误电源/数据角色 */
        {3u, 0u, 0xA3u, 0x81u}, /* Extended，非普通控制消息 */
        {3u, 0u, 0xA3u, 0x11u}, /* NDO=1，但没有对象载荷 */
        {3u, 1u, 0xA3u, 0x01u}  /* SOP' 同 ID，不属于普通 SOP 复位 */
    };
    unsigned int i;
    for (i = 0u; i < sizeof(packets) / sizeof(packets[0]); ++i) {
        tcpm_context_t ctx;
        prepare_initiated_soft_reset(&ctx, false);
        ctx.cable_rx_last_message_id_valid = true;
        ctx.cable_rx_last_message_id = 0u;
        ctx.alert_pending = true;
        fake_set16(C_TCPCI_REG_ALERT, 0x44u);
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, packets[i], 4u);
        tcpm_state_step(&ctx);
        tcpm_state_step(&ctx);
        assert(ctx.state != C_TCPM_STATE_READY);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET);
        assert(ctx.cable_rx_last_message_id_valid);
        assert(ctx.cable_rx_last_message_id == 0u);
        assert(g_fake_transaction_count == 3u);
        assert_transaction(2u, FAKE_TX_WRITE, 0x10u, 2u, 0x44u, 0u);
    }
}

static void test_soft_reset_wait_accept_keeps_new_session_dedup(void)
{
    tcpm_context_t ctx;
    prepare_initiated_soft_reset(&ctx, false);
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, 0x40u);
    tcpm_state_step(&ctx);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT);
    /* 新会话先收到并消费 Ping0；后来的同 ID 包不得再次交付策略层。 */
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, 0x04u);
    fake_set_sop_control(0x01A5u);
    tcpm_state_step(&ctx);
    tcpm_state_step(&ctx);
    assert(ctx.rx_last_message_id_valid && ctx.rx_last_message_id == 0u);
    g_fake_transaction_count = 0u;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, 0x04u);
    fake_set_sop_control(0x01A3u);
    tcpm_state_step(&ctx);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(g_fake_transaction_count == 3u);
}

static void test_soft_reset_combined_rx_failure_keeps_uncommitted_state(void)
{
    unsigned int source, fail_read;
    for (source = 0u; source < 2u; ++source) {
        for (fail_read = 0u; fail_read < 2u; ++fail_read) {
            tcpm_context_t ctx;
            prepare_initiated_soft_reset(&ctx, source != 0u);
            ctx.pd_message_id = 5u;
            ctx.alert_pending = true;
            fake_set16(C_TCPCI_REG_ALERT, 0x44u);
            fake_set_sop_control(source ? 0x0083u : 0x01A3u);
            tcpm_state_step(&ctx);
            if (fail_read) {
                g_fake_read_status[C_TCPCI_REG_RECEIVE_BUFFER] = TCPM_ERR_NACK;
            } else {
                g_fake_write_status[C_TCPCI_REG_ALERT] = TCPM_ERR_NACK;
            }
            tcpm_state_step(&ctx);
            assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
            assert(ctx.pd_message_id == 5u);
            assert(ctx.rx_last_message_id_valid);
            assert(ctx.rx_last_message_id == 0u);
            assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET);
            assert(ctx.tx_result_pending);
            assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
            assert(ctx.sink_path_enabled == (source == 0u));
            assert(ctx.power_available);
        }
    }
}

static void test_main_dispatch_soft_reset_tx_failure(void)
{
    unsigned int discarded;
    for (discarded = 0u; discarded < 2u; ++discarded) {
        tcpm_context_t ctx;
        prepare_initiated_soft_reset(&ctx, false);
        ctx.alert_pending = true;
        fake_set16(C_TCPCI_REG_ALERT, discarded ? 0x0020u : 0x0010u);
        tcpm_state_step(&ctx);
        assert(ctx.tx_result_pending);
        tcpm_state_step(&ctx);
        assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
        assert(!ctx.tx_result_pending);
        tcpm_state_step(&ctx);
        assert(ctx.pd_tx_kind == C_TCPM_PD_TX_HARD_RESET);
    }
}

static void test_main_dispatch_soft_reset_deadlines(void)
{
    tcpm_context_t ctx;
    prepare_initiated_soft_reset(&ctx, false);
    ctx.now_ms = ctx.pd_tx_deadline_ms - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_TX);
    assert(g_fake_transaction_count == 0u);
    ++ctx.now_ms;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms == ctx.now_ms + C_TCPM_I2C_RECOVERY_RETRY_MS);
    assert(count_command_writes(C_TCPCI_CMD_RESET_TRANSMIT_BUFFER) == 1u);

    prepare_initiated_soft_reset(&ctx, false);
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, 0x0040u);
    tcpm_state_step(&ctx);
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT);
    ctx.now_ms = ctx.pd_wait_deadline_ms - 1u;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT);
    ++ctx.now_ms;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
    tcpm_state_step(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_HARD_RESET);
}

static void test_pd3_power_transition_unexpected_message_requests_hard_reset(void)
{
    tcpm_context_t ctx;

    fake_reset();
    prepare_pd3_sink_ready(&ctx);
    ctx.state = C_TCPM_STATE_WAIT_PS_RDY;
    /* Data_Reset_Complete在此不可中断的电压转换阶段不是合法响应。 */
    fake_set_sop_control(0x01AFu);
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
    assert(g_fake_transaction_count == 2u);

    tcpm_pd_state_step(&ctx);
    assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_HARD_RESET, 0u);
}

static void test_pd3_sink_get_source_cap_returns_local_source_capabilities(void)
{
    static const uint8_t expected_source_caps[] = {
        0x06u, 0x81u, 0x10u, 0x2Cu, 0x91u, 0x01u, 0x26u
    };
    tcpm_context_t ctx;

    fake_reset();
    prepare_pd3_sink_ready(&ctx);
    fake_set_sop_control(0x01A7u);
    tcpm_pd_handle_rx(&ctx);

    /* DRP即使当前为Sink，也应报告其Source能力；这不会切换Power Role。 */
    assert(g_fake_transaction_count == 4u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            expected_source_caps,
                            (uint8_t)sizeof(expected_source_caps));
    assert(ctx.cc_result_sink);
    assert(ctx.state == C_TCPM_STATE_READY);
}

static void test_pd3_unsolicited_sink_capabilities_starts_soft_reset(void)
{
    tcpm_context_t ctx;

    fake_reset();
    prepare_pd3_source_ready(&ctx);
    fake_set_sop_data1(0x1084u);
    tcpm_pd_handle_rx(&ctx);
    assert_last_control_reply(0xADu, 0x01u); /* Source/DFP Soft_Reset */
}

static void test_sink_capabilities_advertise_five_3a_fixed_pdos(void)
{
    static const uint8_t get_sink_cap_from_sink[] = {
        0x03u, 0x00u, 0x88u, 0x00u
    };
    static const uint8_t expected_sink_caps[] = {
        /* ByteCount=22，Header=NDO5、Source+DFP+PD3、MessageID=0。 */
        0x16u, 0xA4u, 0x51u,
        0x2Cu, 0x91u, 0x01u, 0x26u, /* 5V/3A */
        0x2Cu, 0xD1u, 0x02u, 0x26u, /* 9V/3A */
        0x2Cu, 0xC1u, 0x03u, 0x26u, /* 12V/3A */
        0x2Cu, 0xB1u, 0x04u, 0x26u, /* 15V/3A */
        0x2Cu, 0x41u, 0x06u, 0x26u  /* 20V/3A */
    };
    tcpm_context_t ctx = {0};

    /* 若数组仍缺12V/20V、NDO仍为3或任一档仍声明旧电流，本测试会失败。 */
    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, get_sink_cap_from_sink,
                   (uint8_t)sizeof(get_sink_cap_from_sink));

    tcpm_pd_handle_rx(&ctx);

    assert(g_fake_transaction_count == 4u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            expected_sink_caps,
                            (uint8_t)sizeof(expected_sink_caps));
}

static void test_initial_request_uses_5v_even_when_20v_is_available(void)
{
    static const uint8_t expected_request[] = {
        /* 初始合同必须选择PDO1的5V/2A，RDO=100320C8h。PDO2即使提供
           20V/3.25A，也只能留给初始5V稳定5秒后的第二次Request。 */
        0x06u, 0x82u, 0x10u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.cc_result_sink = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.source_pdo_count = 2u;
    memcpy(ctx.source_pdos[0],
           (const uint8_t[]){0xC8u, 0x90u, 0x01u, 0x00u}, 4u); /* 5V/2A */
    memcpy(ctx.source_pdos[1],
           (const uint8_t[]){0x45u, 0x41u, 0x06u, 0x00u}, 4u); /* 20V/3.25A */

    assert(tcpm_pd_send_initial_target_request(&ctx) == TCPM_OK);
    assert_transaction_data(0u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            expected_request,
                            (uint8_t)sizeof(expected_request));
    assert(ctx.pending_voltage_50mv == C_TCPM_PD_FIXED_5V_50MV);
}

static void test_initial_request_rejects_source_caps_without_5v(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.cc_result_sink = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.source_pdo_count = 3u;
    memcpy(ctx.source_pdos[0],
           (const uint8_t[]){0x2Cu, 0xD1u, 0x02u, 0x00u}, 4u); /* 9V/3A */
    memcpy(ctx.source_pdos[1],
           (const uint8_t[]){0x2Cu, 0xC1u, 0x03u, 0x00u}, 4u); /* 12V/3A */
    memcpy(ctx.source_pdos[2],
           (const uint8_t[]){0x2Cu, 0xB1u, 0x04u, 0x00u}, 4u); /* 15V/3A */

    /* 首次合同没有5V PDO属于无效Source能力，不能跳过5V直接请求高压。 */
    assert(tcpm_pd_send_initial_target_request(&ctx) == TCPM_ERR_PARAM);
    assert(g_fake_transaction_count == 0u);
}

static void test_five_second_upgrade_requests_20v_with_3a_cable_limit(void)
{
    static const uint8_t expected_request[] = {
        /* 已确认5V合同安静保持5秒后，第二次Request选择PDO2的20V。
           Source允许3.25A，但无电子标记线缆使RDO限制为3A。 */
        0x06u, 0x82u, 0x10u, 0x2Cu, 0xB1u, 0x04u, 0x20u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.now_ms = 5000u;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.sink_path_enabled = true;
    ctx.power_available = true;
    ctx.power_capability_valid = true;
    ctx.active_voltage_50mv = C_TCPM_PD_FIXED_5V_50MV;
    ctx.sink_9v_upgrade_timer_active = true;
    ctx.sink_9v_upgrade_deadline_ms = 5000u;
    ctx.source_pdo_count = 2u;
    memcpy(ctx.source_pdos[0],
           (const uint8_t[]){0xC8u, 0x90u, 0x01u, 0x00u}, 4u); /* 5V/2A */
    memcpy(ctx.source_pdos[1],
           (const uint8_t[]){0x45u, 0x41u, 0x06u, 0x00u}, 4u); /* 20V/3.25A */
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0Du);

    assert(tcpm_pd_state_step(&ctx));
    assert(ctx.state == C_TCPM_STATE_WAIT_9V_REQUEST_TX);
    assert(ctx.pending_voltage_50mv == C_TCPM_PD_FIXED_20V_50MV);
    assert_transaction_data(1u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            expected_request,
                            (uint8_t)sizeof(expected_request));
}

static void test_source_caps_cannot_interrupt_wait_for_high_voltage_ps_rdy(void)
{
    static const uint8_t source_caps[] = {
        /* Source/DFP/PD3、NDO=2：5V/2A与20V/3A。 */
        0x0Bu, 0x00u, 0xA1u, 0x21u,
        0xC8u, 0x90u, 0x01u, 0x26u,
        0x2Cu, 0x41u, 0x06u, 0x26u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_PS_RDY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_ACCEPT_RECEIVED;
    ctx.sink_9v_request_in_progress = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, source_caps,
                   (uint8_t)sizeof(source_caps));

    tcpm_pd_handle_rx(&ctx);

    /* Accept到PS_RDY属于不可中断电源转换。能力包不能把状态改成SEND_REQUEST
       并重新申请5V；完整读取和W1C后应进入统一协议恢复。 */
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(source_caps), 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);
}

static void test_source_caps_after_high_voltage_ps_rdy_are_deferred_until_adc(void)
{
    static const uint8_t source_caps[] = {
        /* 新快照仍在PDO2提供20V/3A，因此ADC确认完成后应直接保持20V Ready。 */
        0x0Bu, 0x00u, 0xA1u, 0x21u,
        0xC8u, 0x90u, 0x01u, 0x26u,
        0x2Cu, 0x41u, 0x06u, 0x26u
    };
    static const uint8_t pending_20v_pdo[] = {
        0x2Cu, 0x41u, 0x06u, 0x26u
    };
    static const uint8_t pending_20v_rdo[] = {
        0x2Cu, 0xB1u, 0x04u, 0x20u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_POWER_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.device_cap1 = C_TCPCI_DEVICE_CAP1_VBUS_MEASUREMENT_ALARM_MASK;
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = false;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = false;
    ctx.sink_path_enabled = true;
    ctx.sink_9v_request_in_progress = true;
    ctx.sink_vbus_adc_confirm_pending = true;
    ctx.sink_vbus_adc_next_sample_ms = 0u;
    ctx.sink_vbus_deadline_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS;
    ctx.active_voltage_50mv = C_TCPM_PD_FIXED_5V_50MV;
    ctx.active_current_10ma = 200u;
    ctx.selected_pdo = 1u;
    ctx.pending_voltage_50mv = C_TCPM_PD_FIXED_20V_50MV;
    memcpy(ctx.pending_pdo, pending_20v_pdo, sizeof(ctx.pending_pdo));
    memcpy(ctx.pending_rdo, pending_20v_rdo, sizeof(ctx.pending_rdo));
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, source_caps,
                   (uint8_t)sizeof(source_caps));

    tcpm_pd_handle_rx(&ctx);

    /* PS_RDY已经到达，PD AMS结束，但本地仍在确认物理20V。新能力只能缓存，
       不能覆盖pending_20v，也不能立即返回SEND_REQUEST重新申请5V。 */
    assert(ctx.state == C_TCPM_STATE_WAIT_POWER_READY);
    assert(ctx.pending_voltage_50mv == C_TCPM_PD_FIXED_20V_50MV);
    assert(memcmp(ctx.pending_pdo, pending_20v_pdo,
                  sizeof(ctx.pending_pdo)) == 0);

    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0Du);
    /* 直接使用扩大后的上边界验证包含关系：22.00V / 25mV =
       880 = 0370h，量程码为00b。连续两笔22.00V都必须合格，
       并在第二笔后提交20V合同。 */
    g_fake_regs[C_TCPCI_REG_VBUS_VOLTAGE][0] = 0x70u;
    g_fake_regs[C_TCPCI_REG_VBUS_VOLTAGE][1] = 0x03u;
    tcpm_pd_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_POWER_READY);
    ctx.now_ms = C_TCPM_SINK_VBUS_ADC_SAMPLE_INTERVAL_MS;
    tcpm_pd_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.power_available);
    assert(ctx.active_voltage_50mv == C_TCPM_PD_FIXED_20V_50MV);
    assert(ctx.active_current_10ma == C_TCPM_PD_CURRENT_3A);
    assert(ctx.selected_pdo == 2u);
    assert(ctx.sink_auto_target_completed);
    assert(!ctx.sink_9v_upgrade_timer_active);
    /* RX/ADC后允许配置硬件门限，但绝不能发送新的51h/50h Request。 */
    assert(g_fake_write_attempts[C_TCPCI_REG_TX_BYTE_CNT] == 0u);
    assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(3u, FAKE_TX_READ, C_TCPCI_REG_VBUS_VOLTAGE, 2u, 0u,
                       0u);
    assert_transaction(4u, FAKE_TX_READ, C_TCPCI_REG_VBUS_VOLTAGE, 2u, 0u,
                       0u);
}

static void test_confirmed_20v_contract_programs_tcpc_vbus_protection(void)
{
    static const uint8_t pending_20v_pdo[] = {
        0x2Cu, 0x41u, 0x06u, 0x26u
    };
    static const uint8_t pending_20v_rdo[] = {
        0x2Cu, 0xB1u, 0x04u, 0x20u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_POWER_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    /* DEVICE_CAPABILITIES_2.B7=1：TCPC实现可编程Sink断开门限。 */
    ctx.device_cap2 = 0x0080u;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.sink_path_enabled = true;
    ctx.sink_9v_request_in_progress = true;
    ctx.sink_vbus_adc_confirm_pending = true;
    ctx.sink_vbus_deadline_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS;
    ctx.pending_voltage_50mv = C_TCPM_PD_FIXED_20V_50MV;
    memcpy(ctx.pending_pdo, pending_20v_pdo, sizeof(ctx.pending_pdo));
    memcpy(ctx.pending_rdo, pending_20v_rdo, sizeof(ctx.pending_rdo));
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0Du);
    /* 20.00V / 25mV = 800 = 0320h。 */
    fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 0x0320u);
    /* 复位默认B5/B6均为1；配置合同门限时应保留B4并最终清B5/B6。 */
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x70u);

    tcpm_pd_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_POWER_READY);
    ctx.now_ms = C_TCPM_SINK_VBUS_ADC_SAMPLE_INTERVAL_MS;
    tcpm_pd_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.power_available);
    /* 20V合同：断开16V=0280h、低报警19V=02F8h、高报警22V=0370h。 */
    assert(g_fake_regs[0x72u][0] == 0x80u);
    assert(g_fake_regs[0x72u][1] == 0x02u);
    assert(g_fake_regs[0x78u][0] == 0xF8u);
    assert(g_fake_regs[0x78u][1] == 0x02u);
    assert(g_fake_regs[0x76u][0] == 0x70u);
    assert(g_fake_regs[0x76u][1] == 0x03u);
    assert((g_fake_regs[C_TCPCI_REG_ALERT_MASK][0] & 0x80u) != 0u);
    assert((g_fake_regs[C_TCPCI_REG_ALERT_MASK][1] & 0x01u) != 0u);
    assert((g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] & 0x20u) == 0u);
}

static void test_vbus_thresholds_follow_voltage_and_capabilities(void)
{
    /* 五档的25mV编码：目标、断开、低报警、高报警。 */
    static const uint16_t expected[][4] = {
        {100u, 160u, 160u, 240u}, {180u, 288u, 320u, 400u},
        {240u, 384u, 440u, 520u}, {300u, 480u, 560u, 640u},
        {400u, 640u, 760u, 880u}
    };
    const uint8_t regs[] = {0x72u, 0x78u, 0x76u};
    unsigned int i, j, precision;
    tcpm_context_t ctx;
    assert(C_TCPCI_ALERT_VBUS_VOLTAGE_ALARM_HI == 0x0080u);
    assert(C_TCPCI_ALERT_VBUS_VOLTAGE_ALARM_LO == 0x0100u);
    for (precision = 0u; precision < 3u; ++precision) {
        for (i = 0u; i < 5u; ++i) {
            fake_reset();
            memset(&ctx, 0, sizeof(ctx));
            ctx.device_cap1_decoded.encoding_valid = true;
            ctx.device_cap1_decoded.vbus_measurement_alarm = true;
            ctx.device_cap2 = (uint16_t)(0x80u | (precision << 4));
            fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x71u);
            assert(tcpm_vbus_protection_activate(&ctx, expected[i][0]));
            for (j = 0u; j < 3u; ++j) {
                assert(g_fake_regs[regs[j]][0] == (uint8_t)expected[i][j + 1u]);
                assert(g_fake_regs[regs[j]][1] == (uint8_t)(expected[i][j + 1u] >> 8));
            }
            assert(g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] == 0x11u);
            assert(ctx.vbus_voltage_alarms_enabled);
        }
    }
    /* 无测量能力：只配置声明过的断开门限，不访问报警寄存器。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.device_cap2 = 0x80u;
    assert(tcpm_vbus_protection_activate(&ctx, 400u));
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_WRITE, 0x72u, 2u, 0x80u, 0x02u);
    ctx.device_cap2 = 0u;
    assert(tcpm_vbus_protection_activate(&ctx, 100u));
    assert(g_fake_transaction_count == 1u);
    /* 有测量但无可编程断开能力：仍可配报警，不能访问72h。 */
    fake_reset();
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    assert(tcpm_vbus_protection_activate(&ctx, 180u));
    assert(g_fake_write_attempts[0x72u] == 0u);
}

static void test_voltage_accept_disables_old_alarms_after_rx_w1c(void)
{
    tcpm_context_t ctx = {0};
    fake_reset();
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    ctx.device_cap2 = 0x80u;
    assert(tcpm_vbus_protection_activate(&ctx, 100u));
    g_fake_transaction_count = 0u;
    ctx.state = C_TCPM_STATE_WAIT_SOURCE_RESPONSE;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.sink_path_enabled = true;
    ctx.sink_9v_request_in_progress = true;
    ctx.active_voltage_50mv = 100u;
    ctx.pending_voltage_50mv = 400u;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER,
                   (const uint8_t[]){3u, 0u, 0xA3u, 1u}, 4u);
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_WAIT_PS_RDY);
    assert(ctx.sink_path_enabled);
    assert(ctx.active_voltage_50mv == 100u);
    assert(!ctx.vbus_voltage_alarms_enabled);
    assert(g_fake_regs[0x72u][0] == 0x8Cu);
    assert(g_fake_regs[0x72u][1] == 0u);
    assert((g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] & 0x20u) != 0u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 4u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u, 4u, 0u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_POWER_CONTROL, 1u, 0u, 0u);
    assert(g_fake_write_attempts[C_TCPCI_REG_COMMAND] == 0u);
}

static void test_voltage_alarm_closes_sink_even_if_measurement_fails(void)
{
    unsigned int kind;
    for (kind = 0u; kind < 3u; ++kind) {
        tcpm_context_t ctx = {0};
        fake_reset();
        ctx.device_cap1_decoded.encoding_valid = true;
        ctx.device_cap1_decoded.vbus_measurement_alarm = true;
        ctx.device_cap2 = 0x80u;
        assert(tcpm_vbus_protection_activate(&ctx, 400u));
        g_fake_transaction_count = 0u;
        ctx.state = C_TCPM_STATE_READY;
        ctx.attached = true;
        ctx.cc_connected = true;
        ctx.cc_result_sink = true;
        ctx.sink_path_enabled = true;
        ctx.power_available = true;
        ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
        ctx.alert_pending = true;
        /* 分别模拟真实B7高报警、B8低报警、高报警且测量I2C失败。 */
        fake_set16(C_TCPCI_REG_ALERT, (kind == 1u) ? 0x100u : 0x80u);
        if (kind == 2u) {
            g_fake_read_status[C_TCPCI_REG_VBUS_VOLTAGE] = TCPM_ERR_NACK;
        }
        tcpm_handle_alert(&ctx);
        assert(!ctx.sink_path_enabled);
        assert(!ctx.power_available);
        assert(!ctx.attached);
        assert(!ctx.vbus_voltage_alarms_enabled);
        assert(ctx.state == ((kind == 2u) ? C_TCPM_STATE_I2C_ERROR :
                            C_TCPM_STATE_TYPEC_ERROR_RECOVERY));
        assert(g_fake_regs[0x72u][0] == 0x8Cu);
        assert(g_fake_regs[0x72u][1] == 0u);
        assert(g_fake_regs[C_TCPCI_REG_ROLE_CONTROL][0] == C_TCPCI_ROLE_CC_OPEN);
        assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0u);
    }
}

static void test_config_threshold_failure_enters_backoff(void)
{
    tcpm_context_t ctx = {0};
    fake_reset();
    fake_prepare_valid_config();
    fake_set16(C_TCPCI_REG_DEVICE_CAP2, 0x80u);
    g_fake_write_status[0x72u] = TCPM_ERR_NACK;
    ctx.state = C_TCPM_STATE_CONFIG;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms == C_TCPM_I2C_RECOVERY_RETRY_MS);
    assert(g_fake_write_attempts[C_TCPCI_REG_ROLE_CONTROL] == 0u);
}

static void fake_prepare_protected_sink(tcpm_context_t *ctx)
{
    memset(ctx, 0, sizeof(*ctx));
    fake_reset();
    ctx->device_cap1_decoded.encoding_valid = true;
    ctx->device_cap1_decoded.vbus_measurement_alarm = true;
    ctx->device_cap2 = 0x80u;
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x10u);
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT, C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);
    assert(tcpm_vbus_protection_activate(ctx, 400u));
    ctx->state = C_TCPM_STATE_READY;
    ctx->attached = true;
    ctx->cc_connected = true;
    ctx->cc_result_sink = true;
    ctx->sink_path_enabled = true;
    ctx->power_available = true;
    ctx->pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx->pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx->active_voltage_50mv = 400u;
    g_fake_transaction_count = 0u;
}

static void test_reset_swap_detach_restore_default_voltage_thresholds(void)
{
    tcpm_context_t ctx;
    unsigned int scenario;
    for (scenario = 0u; scenario < 4u; ++scenario) {
        fake_prepare_protected_sink(&ctx);
        if (scenario == 0u) {
            /* 主动Hard Reset：在50h=05h之前停报警/撤销16V断开门限。 */
            ctx.state = C_TCPM_STATE_PROTOCOL_ERROR;
            tcpm_pd_state_step(&ctx);
            assert(ctx.pd_tx_kind == C_TCPM_PD_TX_HARD_RESET);
            assert_transaction(g_fake_transaction_count - 1u, FAKE_TX_WRITE,
                               C_TCPCI_REG_TRANSMIT, 1u, 5u, 0u);
        } else if (scenario == 1u) {
            /* 收到Hard Reset：保留CC附着，恢复电源前撤销旧门限。 */
            ctx.alert = C_TCPCI_ALERT_RECEIVED_HARD_RESET;
            tcpm_begin_hard_reset_recovery(&ctx, true);
            assert(ctx.state == C_TCPM_STATE_HARD_RESET_RECOVERY);
            assert(ctx.attached);
        } else if (scenario == 2u) {
            /* Sink->Source的Accept获GoodCRC后，旧门限不得跟随角色交换。 */
            ctx.state = C_TCPM_STATE_WAIT_PR_SWAP_RESPONSE_TX;
            ctx.pr_swap_direction = C_TCPM_PR_SWAP_SINK_TO_SOURCE;
            ctx.pd_tx_kind = C_TCPM_PD_TX_PR_SWAP_ACCEPT;
            ctx.tx_result_pending = true;
            ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
            tcpm_pd_handle_tx_result(&ctx);
            assert(ctx.state == C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF);
            assert(!ctx.sink_path_enabled);
        } else {
            /* 物理断开伴随低报警：普通detach优先，清理后不会因旧报警再复位。 */
            ctx.alert_pending = true;
            fake_set16(C_TCPCI_REG_ALERT, 0x0903u);
            fake_set8(C_TCPCI_REG_CC_STATUS, 0x10u);
            fake_set8(C_TCPCI_REG_POWER_STATUS, 0x09u);
            tcpm_handle_alert(&ctx);
            assert(ctx.state == C_TCPM_STATE_SINK_DETACH_DISCHARGE);
            assert(!ctx.attached);
            assert(!ctx.sink_path_enabled);
        }
        assert(!ctx.vbus_voltage_alarms_enabled);
        assert((g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] & 0x20u) != 0u);
        assert(g_fake_regs[0x72u][0] == 0x8Cu);
        assert(g_fake_regs[0x72u][1] == 0u);
    }
}

static void test_soft_reset_preserves_contract_voltage_protection(void)
{
    tcpm_context_t ctx;
    fake_prepare_protected_sink(&ctx);
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER,
                   (const uint8_t[]){3u, 0u, 0xADu, 1u}, 4u);
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET_ACCEPT);
    assert(ctx.vbus_voltage_alarms_enabled);
    assert(ctx.sink_path_enabled);
    assert(ctx.active_voltage_50mv == 400u);
    assert(g_fake_regs[0x72u][0] == 0x80u);
    assert(g_fake_regs[0x72u][1] == 2u);
}

static void test_voltage_alarm_shutdown_failure_retains_sink_for_i2c_recovery(void)
{
    tcpm_context_t ctx;
    fake_prepare_protected_sink(&ctx);
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT, 0x80u);
    g_fake_write_status[C_TCPCI_REG_COMMAND] = TCPM_ERR_NACK;
    tcpm_handle_alert(&ctx);
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms == C_TCPM_I2C_RECOVERY_RETRY_MS);
    assert(ctx.sink_path_enabled); /* 44h未成功，必须保留“可能仍开着”供恢复重试。 */
    assert(!ctx.power_available);
}

static void test_threshold_write_failure_never_commits_new_contract(void)
{
    const uint8_t failed_regs[] = {0x72u, 0x76u, 0x78u, 0x12u, 0x1Cu};
    unsigned int i;
    for (i = 0u; i < sizeof(failed_regs); ++i) {
        tcpm_context_t ctx;
        fake_prepare_protected_sink(&ctx);
        assert(tcpm_vbus_protection_reset(&ctx));
        ctx.state = C_TCPM_STATE_WAIT_POWER_READY;
        ctx.active_voltage_50mv = 100u;
        ctx.pending_voltage_50mv = 400u;
        ctx.power_available = false;
        ctx.power_capability_valid = true;
        ctx.sink_vbus_adc_confirm_pending = true;
        ctx.sink_vbus_adc_valid_samples = 1u;
        ctx.sink_vbus_power_status_confirmed = true;
        ctx.power_status = 0x0Du;
        ctx.sink_vbus_deadline_ms = 100u;
        fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 800u);
        g_fake_write_status[failed_regs[i]] = TCPM_ERR_NACK;
        tcpm_pd_state_step(&ctx);
        assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
        assert(!ctx.power_available);
        assert(ctx.active_voltage_50mv == 100u);
    }
}

static void test_capability_reserved_alarm_precision_is_rejected(void)
{
    tcpm_context_t ctx = {0};
    fake_reset();
    fake_prepare_valid_config();
    fake_set16(C_TCPCI_REG_DEVICE_CAP2, 0xB0u);
    ctx.state = C_TCPM_STATE_CONFIG;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_CAP_UNSUPPORTED);
    assert(g_fake_write_attempts[C_TCPCI_REG_COMMAND] == 0u);
}

static void test_protected_ready_is_idle_and_reject_keeps_old_window(void)
{
    tcpm_context_t ctx;
    fake_prepare_protected_sink(&ctx);
    /* 应用层闲置时保持事件驱动，不增加定期70h/1Eh轮询。 */
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.vconn_swap_retry_blocked = true;
    tcpm_state_step(&ctx);
    assert(g_fake_transaction_count == 0u);
    /* 模拟本端提出下一次Request被Reject；未收到Accept，不应停用旧报警。 */
    ctx.state = C_TCPM_STATE_WAIT_SOURCE_RESPONSE;
    ctx.sink_9v_request_in_progress = true;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER,
                   (const uint8_t[]){3u, 0u, 0x84u, 1u}, 4u); /* Source/UFP */
    tcpm_pd_handle_rx(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(ctx.sink_path_enabled);
    assert(ctx.vbus_voltage_alarms_enabled);
    assert(g_fake_regs[0x72u][0] == 0x80u);
    assert(g_fake_regs[0x72u][1] == 2u);
}

static void test_power_status_read_failure_after_ps_rdy_enters_i2c_backoff(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_POWER_READY;
    ctx.now_ms = 25u;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.power_capability_valid = true;
    ctx.sink_vbus_adc_confirm_pending = true;
    ctx.sink_vbus_deadline_ms = 125u;
    ctx.pending_voltage_50mv = C_TCPM_PD_FIXED_20V_50MV;
    g_fake_read_status[C_TCPCI_REG_POWER_STATUS] = TCPM_ERR_NACK;

    tcpm_pd_state_step(&ctx);

    /* 第一次失败立即转统一I2C_ERROR并安排10ms退避，不能在原状态满速读1Eh。 */
    assert(ctx.state == C_TCPM_STATE_I2C_ERROR);
    assert(ctx.deadline_ms ==
           (25u + C_TCPM_I2C_RECOVERY_RETRY_MS));
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
}

static void test_wait_power_ready_does_not_poll_power_status_at_main_loop_speed(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_POWER_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.device_cap1 = C_TCPCI_DEVICE_CAP1_VBUS_MEASUREMENT_ALARM_MASK;
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.power_capability_valid = true;
    ctx.sink_vbus_adc_confirm_pending = true;
    ctx.sink_vbus_deadline_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS;
    ctx.pending_voltage_50mv = C_TCPM_PD_FIXED_20V_50MV;
    fake_set8(C_TCPCI_REG_POWER_STATUS, 0x0Du);
    /* 先模拟仍为5V：PS_RDY后允许等待电压上升，但不能在5ms内满速读1Eh。 */
    g_fake_regs[C_TCPCI_REG_VBUS_VOLTAGE][0] = 0xC8u;
    g_fake_regs[C_TCPCI_REG_VBUS_VOLTAGE][1] = 0x00u;

    tcpm_pd_state_step(&ctx);
    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_VBUS_VOLTAGE, 2u, 0u, 0u);

    /* 时间尚未到下一ADC采样点：既不读ADC，也不再次读POWER_STATUS。 */
    ctx.now_ms = 1u;
    tcpm_pd_state_step(&ctx);
    assert(g_fake_transaction_count == 2u);

    /* 5ms到期只读取下一笔连续ADC，不再产生A0 1E A1 0D。 */
    ctx.now_ms = C_TCPM_SINK_VBUS_ADC_SAMPLE_INTERVAL_MS;
    tcpm_pd_state_step(&ctx);
    assert(g_fake_transaction_count == 3u);
    assert_transaction(2u, FAKE_TX_READ, C_TCPCI_REG_VBUS_VOLTAGE, 2u, 0u, 0u);
}

static void test_high_voltage_adc_timeout_blocks_retry_until_locked_cc_opens(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_WAIT_POWER_READY;
    ctx.now_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.device_cap1 = C_TCPCI_DEVICE_CAP1_VBUS_MEASUREMENT_ALARM_MASK;
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.power_capability_valid = true;
    ctx.power_status = 0x0Du;
    ctx.sink_path_enabled = true;
    ctx.sink_9v_request_in_progress = true;
    ctx.sink_vbus_adc_confirm_pending = true;
    ctx.sink_vbus_power_status_confirmed = true;
    ctx.sink_vbus_deadline_ms = C_TCPM_SINK_VBUS_TIMEOUT_MS;
    ctx.pending_voltage_50mv = C_TCPM_SINK_AUTO_TARGET_VOLTAGE_50MV;

    /* 自动20V的100ms确认窗口结束：只在这个时刻锁定本物理连接。 */
    tcpm_pd_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_PROTOCOL_ERROR);
    assert(ctx.sink_auto_target_voltage_fault_latched);

    /* Hard Reset使用的PD协议复位不能解除锁定。 */
    tcpm_pd_reset_protocol(&ctx);
    assert(ctx.sink_auto_target_voltage_fault_latched);

    /* 模拟恢复5V后旧定时标志意外存在。READY不得产生1Eh/51h/50h，
       并应主动停止该定时器。 */
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    ctx.sink_path_enabled = true;
    ctx.active_voltage_50mv = C_TCPM_PD_FIXED_5V_50MV;
    ctx.sink_9v_upgrade_timer_active = true;
    ctx.sink_9v_upgrade_deadline_ms = ctx.now_ms;
    tcpm_pd_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_READY);
    assert(!ctx.sink_9v_upgrade_timer_active);
    assert(g_fake_transaction_count == 0u);

    /* 只有已锁定的有效CC实际Open才解除；这模拟真实拔线，而不是通用协议复位。 */
    ctx.cc_orientation_cc2 = false;
    ctx.cc_status = 0u;
    tcpm_cc_handle_report(&ctx);
    assert(!ctx.sink_auto_target_voltage_fault_latched);

    /* 还要覆盖真实硬件常见的分阶段顺序：POWER_STATUS先使attached清零，
       CC_STATUS稍后才单独报告Open。即使已经不是attached，后到的CC Open
       仍必须解除锁定，保证下一次插入可重新启动5秒20V策略。 */
    ctx.attached = false;
    ctx.cc_connected = false;
    ctx.sink_auto_target_voltage_fault_latched = true;
    ctx.cc_status = 0x10u;
    tcpm_cc_handle_report(&ctx);
    assert(!ctx.sink_auto_target_voltage_fault_latched);
}

static void test_combined_sink_disconnect_clears_high_voltage_fault_latch(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_POLL;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.sink_path_enabled = true;
    ctx.sink_auto_target_voltage_fault_latched = true;
    ctx.alert_pending = true;
    fake_set16(C_TCPCI_REG_ALERT,
               (uint16_t)(C_TCPCI_ALERT_VBUS_SINK_DISCONNECT |
                          C_TCPCI_ALERT_POWER_STATUS |
                          C_TCPCI_ALERT_CC_STATUS));
    fake_set8(C_TCPCI_REG_POWER_STATUS,
              (uint8_t)(1u <<
                        C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT));
    fake_set8(C_TCPCI_REG_CC_STATUS, TCPM_CC_STATUS_OPEN);
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT,
              C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x10u);

    /* 组合断开快照会在普通CC处理前先进入Sink断开流程。即使attached随后
       被清除，本快照里明确读到CC1/CC2均Open，也必须立即解除20V故障锁定。 */
    tcpm_state_step(&ctx);
    assert(!ctx.attached);
    assert(!ctx.sink_auto_target_voltage_fault_latched);
}

static void test_initial_5v_fallback_never_exceeds_source_2a(void)
{
    static const uint8_t expected_request[] = {
        /* 只有5V/2A时必须按Source PDO限制生成2A RDO=100320C8h。 */
        0x06u, 0x82u, 0x10u, 0xC8u, 0x20u, 0x03u, 0x10u
    };
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.cc_result_sink = true;
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.source_pdo_count = 1u;
    memcpy(ctx.source_pdos[0],
           (const uint8_t[]){0xC8u, 0x90u, 0x01u, 0x00u}, 4u);

    assert(tcpm_pd_send_initial_target_request(&ctx) == TCPM_OK);
    assert_transaction_data(0u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            expected_request,
                            (uint8_t)sizeof(expected_request));
}

static void test_standard_vbus_voltage_capability_and_scale_decode(void)
{
    tcpm_context_t ctx = {0};
    uint16_t vbus_mv = 0u;

    fake_reset();

    /* 能力位为0时，70h~71h可能根本没有实现。函数必须在
       产生I2C事务之前返回false，不能用NACK来探测能力。 */
    assert(!tcpm_board_read_vbus_mv(&ctx, &vbus_mv));
    assert(g_fake_transaction_count == 0u);

    ctx.device_cap1 = C_TCPCI_DEVICE_CAP1_VBUS_MEASUREMENT_ALARM_MASK;
    ctx.device_cap1_decoded.vbus_measurement_alarm = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    /* B11:B10=01b表示量程因子为2；B9:B0=200。因此实际
       VBUS=200×25mV×2=10000mV。低、高字节必须保持一笔连续读。 */
    fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 0x04C8u);
    assert(tcpm_board_read_vbus_mv(&ctx, &vbus_mv));
    assert(vbus_mv == 10000u);
    assert(g_fake_transaction_count == 1u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_VBUS_VOLTAGE, 2u,
                       0u, 0u);

    /* B11:B10=11b是TCPCI保留量程，即使I2C读取成功也不能
       把这个值作为真实VBUS交给协议状态机。 */
    fake_set16(C_TCPCI_REG_VBUS_VOLTAGE, 0x0CC8u);
    assert(!tcpm_board_read_vbus_mv(&ctx, &vbus_mv));
    assert(g_fake_transaction_count == 2u);
}

static void test_device_capabilities_1_all_fields_are_decoded(void)
{
    tcpm_context_t ctx = {0};
    const tcpm_device_capabilities_1_t *cap;

    fake_reset();
    fake_prepare_valid_config();
    /* FEDFh使所有单bit能力为1，B9:B8=10b(Rp 3A)，
       B7:B5=110b(Source+Sink+DRP)。两个多bit字段故意不填11/111，
       因为那是规范保留编码。 */
    fake_set16(C_TCPCI_REG_DEVICE_CAP1, 0xFEDFu);
    /* VCONN过流能力不在CAP1；本用例单独声明CAP2.B0，才应得到BFh掩码。 */
    fake_set16(C_TCPCI_REG_DEVICE_CAP2, 0x0001u);
    ctx.state = C_TCPM_STATE_CONFIG;

    tcpm_state_step(&ctx);

    assert(ctx.state == C_TCPM_STATE_POLL);
    cap = &ctx.device_cap1_decoded;
    assert(cap->vbus_nondefault_target);
    assert(cap->vbus_ocp_reporting);
    assert(cap->vbus_ovp_reporting);
    assert(cap->bleed_discharge);
    assert(cap->force_discharge);
    assert(cap->vbus_measurement_alarm);
    assert(cap->source_resistor_supported == C_TCPM_SOURCE_RESISTOR_RP_3A);
    assert(cap->power_roles_supported == C_TCPM_POWER_ROLE_SRC_SNK_DRP);
    assert(cap->sop_debug_support);
    assert(cap->source_vconn);
    assert(cap->sink_vbus);
    assert(cap->source_nondefault_vbus);
    assert(cap->source_vbus);
    assert(cap->encoding_valid);
    /* CAP1.B14/B13/B11及CAP2.B0宣告后，对应VBUS OCP/OVP、ForceDischargeFailed
       和VCONN OCP都必须加入基础A1h故障掩码，结果为BFh。 */
    assert(g_fake_regs[C_TCPCI_REG_FAULT_STATUS_MASK][0] == 0xBFu);
}

static void test_vconn_ocp_mask_uses_detection_capability(void)
{
    unsigned int source, detection;
    for (source = 0u; source < 2u; ++source) {
        for (detection = 0u; detection < 2u; ++detection) {
            tcpm_context_t ctx = {0};
            fake_reset();
            fake_prepare_valid_config();
            /* SourceVconn与VCONN过流检测独立：四种组合只按CAP2.B0决定掩码。 */
            fake_set16(C_TCPCI_REG_DEVICE_CAP1,
                       (uint16_t)(0x06C5u | (source << 3)));
            fake_set16(C_TCPCI_REG_DEVICE_CAP2, (uint16_t)detection);
            ctx.state = C_TCPM_STATE_CONFIG;
            tcpm_state_step(&ctx);
            assert(ctx.state == C_TCPM_STATE_POLL);
            assert((g_fake_regs[C_TCPCI_REG_FAULT_STATUS_MASK][0] & 0x02u) ==
                   (detection ? 0x02u : 0u));
        }
    }
}

static void test_unsupported_vconn_fault_does_not_abort_contract_or_swap(void)
{
    unsigned int swapping;
    for (swapping = 0u; swapping < 2u; ++swapping) {
        tcpm_context_t ctx = {0};
        fake_reset();
        ctx.state = swapping ? C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF :
                               C_TCPM_STATE_READY;
        ctx.attached = true;
        ctx.cc_connected = true;
        ctx.vconn_source = true;
        ctx.device_cap1_decoded.source_vconn = true;
        ctx.device_cap1_decoded.encoding_valid = true;
        ctx.device_cap2 = 0u; /* 输出VCONN，但没有过流检测能力。 */
        ctx.pr_swap_in_progress = swapping != 0u;
        ctx.pr_swap_direction = swapping ? C_TCPM_PR_SWAP_SOURCE_TO_SINK :
                                          C_TCPM_PR_SWAP_NONE;
        ctx.power_available = true;
        ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
        ctx.sink_9v_upgrade_timer_active = true;
        ctx.alert_pending = true;
        fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_FAULT);
        fake_set8(C_TCPCI_REG_FAULT_STATUS, 0x02u);
        fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);
        tcpm_handle_alert(&ctx);
        assert(ctx.state == (swapping ? C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF :
                                        C_TCPM_STATE_READY));
        assert(ctx.attached && ctx.vconn_source && ctx.power_available);
        assert(ctx.sink_9v_upgrade_timer_active);
        assert(g_fake_transaction_count == 4u);
        assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
        assert_transaction(1u, FAKE_TX_READ, C_TCPCI_REG_FAULT_STATUS, 1u, 0u, 0u);
        assert_transaction(2u, FAKE_TX_WRITE, C_TCPCI_REG_FAULT_STATUS, 1u, 2u, 0u);
        assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u, 0u, 2u);
    }
}

static void test_reported_vconn_ocp_fault_enters_safe_recovery(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_mos_allowed = true;
    ctx.alert_pending = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.source_vconn = true;
    ctx.device_cap2 = 0x0001u; /* 显式支持VCONN过流检测。 */
    ctx.vconn_source = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_FAULT);
    fake_set8(C_TCPCI_REG_FAULT_STATUS,
              (uint8_t)(1u << C_TCPM_FAULT_VCONN_OVERCURRENT_BIT));
    fake_set8(C_TCPCI_REG_POWER_CONTROL, 0x11u);

    tcpm_state_step(&ctx);

    /* VCONN过流后不能只W1C并继续当前PD连接。受控恢复必须关闭PD接收、
       Source VBUS和VCONN，并将CC置Open。 */
    assert(ctx.state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY);
    assert(!ctx.attached);
    assert(!ctx.cc_connected);
    assert(g_fake_regs[C_TCPCI_REG_POWER_CONTROL][0] == 0x10u);
    assert(g_fake_regs[C_TCPCI_REG_RECEIVE_DETECT][0] == 0x00u);
    assert(g_fake_regs[C_TCPCI_REG_ROLE_CONTROL][0] == C_TCPCI_ROLE_CC_OPEN);
}

static void test_device_capabilities_1_rejects_invalid_or_missing_drp_fields(void)
{
    tcpm_context_t ctx = {0};

    /* B9:B8=11b是保留SourceResistor编码。 */
    fake_reset();
    fake_prepare_valid_config();
    fake_set16(C_TCPCI_REG_DEVICE_CAP1, 0x07C5u);
    ctx.state = C_TCPM_STATE_CONFIG;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_CAP_UNSUPPORTED);
    assert(!ctx.device_cap1_decoded.encoding_valid);

    /* B7:B5=111b是保留PowerRoles编码。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    fake_prepare_valid_config();
    fake_set16(C_TCPCI_REG_DEVICE_CAP1, 0x06E5u);
    ctx.state = C_TCPM_STATE_CONFIG;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_CAP_UNSUPPORTED);
    assert(!ctx.device_cap1_decoded.encoding_valid);

    /* B1=SourceNondefaultVbus时，TCPCI强制要求B10测量能力也为1。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    fake_prepare_valid_config();
    fake_set16(C_TCPCI_REG_DEVICE_CAP1, 0x02C7u);
    ctx.state = C_TCPM_STATE_CONFIG;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_CAP_UNSUPPORTED);
    assert(!ctx.device_cap1_decoded.encoding_valid);

    /* 06C0h的编码本身合法，但B0/B2都为0，表示TCPC声明
       无法控制Source和Sink VBUS通路。本项目不能在该声明下
       仍然写77h/55h，因此也转CAP_UNSUPPORTED。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    fake_prepare_valid_config();
    fake_set16(C_TCPCI_REG_DEVICE_CAP1, 0x06C0u);
    ctx.state = C_TCPM_STATE_CONFIG;
    tcpm_state_step(&ctx);
    assert(ctx.state == C_TCPM_STATE_CAP_UNSUPPORTED);
    assert(ctx.device_cap1_decoded.encoding_valid);
    assert(!ctx.device_cap1_decoded.source_vbus);
    assert(!ctx.device_cap1_decoded.sink_vbus);
}

static void test_reported_vbus_ocp_fault_enters_safe_recovery(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.cc_mos_allowed = true;
    ctx.alert_pending = true;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.vbus_ocp_reporting = true;
    fake_set16(C_TCPCI_REG_ALERT, C_TCPCI_ALERT_FAULT);
    fake_set8(C_TCPCI_REG_FAULT_STATUS,
              (uint8_t)(1u << C_TCPM_FAULT_VBUS_OCP_BIT));

    tcpm_state_step(&ctx);

    /* OCP不能只W1C后继续Source合同：统一恢复会关闭PD接收、
       关闭两个VBUS方向并将CC设为Open。 */
    assert(ctx.state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY);
    assert(!ctx.attached);
    assert(!ctx.cc_connected);
    assert(!ctx.cc_mos_allowed);
    assert(g_fake_regs[C_TCPCI_REG_RECEIVE_DETECT][0] == 0x00u);
    assert(g_fake_regs[C_TCPCI_REG_ROLE_CONTROL][0] == C_TCPCI_ROLE_CC_OPEN);
}

static void test_sop_prime_cable_discovery_starts_only_after_vconn_ready(void)
{
    tcpm_context_t ctx = {0};
    const uint8_t expected_discover_identity[] = {
        0x06u,             /* TX_BYTE_CNT：2字节PD Header + 1个VDM Header。 */
        0x8Fu, 0x10u,      /* SOP'、PD3.0、MessageID=0、NDO=1、VDM。 */
        0x01u, 0xA0u, 0x00u, 0xFFu /* USB-IF Discover Identity Initiator。 */
    };

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    /* 真实Source合同使用1Eh供电快照，不伪造Sink受电许可。 */
    ctx.power_available = false;
    ctx.vconn_source = true;
    ctx.power_status = 0x1Eu;
    ctx.now_ms = C_TCPM_VCONN_STABLE_MS - 1u;
    ctx.vconn_stable_deadline_ms = C_TCPM_VCONN_STABLE_MS;
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT,
              C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);

    /* VCONNPresent表示电源已经出现，但电子标记仍允许使用完整的
       tVCONNStable启动时间。截止点前一毫秒不得发送SOP'。 */
    assert(tcpm_pd_state_step(&ctx));
    assert(g_fake_transaction_count == 0u);

    ctx.now_ms = C_TCPM_VCONN_STABLE_MS;
    assert(tcpm_pd_state_step(&ctx));

    /* SOP'只能在已确认VCONN后启动；先以读改写加入B1，再完整写入51h和50h。 */
    assert(g_fake_transaction_count == 4u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_DETECT, 1u, 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_RECEIVE_DETECT, 1u,
                       C_TCPCI_RECEIVE_DETECT_SOP_PRIME_HARD_RESET, 0u);
    assert_transaction_data(2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            expected_discover_identity,
                            (uint16_t)sizeof(expected_discover_identity));
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_PRIME_RETRY2, 0u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_WAIT_TX);
    assert(ctx.cable_discovery_attempt_count == 1u);
    assert(ctx.cable_tx_message_id == 0u);
    assert(ctx.pd_message_id == 0u);

    /* Source上的SOP'发送失败后保留原编号，25ms内不重发；即使到期，
       VBUS未就绪也必须等电源快照恢复。这里不应依赖Sink的power_available。 */
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    ctx.tx_result_pending = true;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_WAIT_RETRY);
    ctx.now_ms = ctx.cable_discovery_deadline_ms - 1u;
    assert(tcpm_pd_state_step(&ctx));
    assert(g_fake_transaction_count == 4u);
    ++ctx.now_ms;
    ctx.power_status = 0x1Au; /* VCONN仍在，但VBUSPresent已消失。 */
    assert(tcpm_pd_state_step(&ctx));
    assert(g_fake_transaction_count == 4u);
    ctx.power_status = 0x1Eu;
    assert(tcpm_pd_state_step(&ctx));
    assert(g_fake_transaction_count == 7u); /* 2Fh已为23h，不再重复写它。 */
    assert_transaction_data(5u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
                            expected_discover_identity,
                            (uint16_t)sizeof(expected_discover_identity));
    assert(ctx.cable_discovery_attempt_count == 2u);
    assert(ctx.cable_tx_message_id == 0u);
    assert(!ctx.power_available);

    /* 未确认VCONNPresent时不能仅凭vconn_source软件标志向SOP'发送。 */
    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = false;
    ctx.power_status = 0x1Cu;
    ctx.vconn_source = true;
    assert(tcpm_pd_state_step(&ctx));
    assert(g_fake_transaction_count == 0u);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_IDLE);
}

static void test_source_startup_cable_identity_precedes_first_source_cap(void)
{
    tcpm_context_t ctx = {0};
    uint8_t identity_ack[24] = {
        0x17u, C_TCPCI_RX_FRAME_TYPE_SOP_PRIME,
        0x8Fu, 0x51u,      /* 线缆插头、PD3、ID=0、NDO=5。 */
        0x41u, 0xA0u, 0x00u, 0xFFu, /* Discover Identity ACK。 */
        0x00u, 0x00u, 0x00u, 0x18u, /* 被动线缆ID Header。 */
        0x00u, 0x00u, 0x00u, 0x00u,
        0x00u, 0x00u, 0x00u, 0x00u,
        0x20u, 0x00u, 0x00u, 0x00u  /* Cable VDO：3A编码。 */
    };

    fake_reset();
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.vconn_source = true;
    ctx.power_status = 0x1Eu;
    ctx.device_cap1_decoded.encoding_valid = true;
    ctx.device_cap1_decoded.source_vconn = true;
    ctx.vconn_stable_deadline_ms = C_TCPM_VCONN_STABLE_MS;
    ctx.now_ms = C_TCPM_VCONN_STABLE_MS - 1u;
    fake_set8(C_TCPCI_REG_RECEIVE_DETECT,
              C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET);

    assert(tcpm_pd_begin_source_startup_cable_discovery(&ctx));
    assert(ctx.state == C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY);
    assert(tcpm_pd_state_step(&ctx));
    assert(g_fake_transaction_count == 0u); /* 50ms前绝不发SOP'或SourceCap。 */

    ctx.now_ms = C_TCPM_VCONN_STABLE_MS;
    assert(tcpm_pd_state_step(&ctx));
    assert(g_fake_transaction_count == 4u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_PRIME_RETRY2, 0u);

    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
    ctx.tx_result_pending = true;
    assert(tcpm_pd_state_step(&ctx));
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE);
    assert(ctx.cable_tx_message_id == 1u);

    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, identity_ack,
                   (uint16_t)sizeof(identity_ack));
    assert(tcpm_pd_state_step(&ctx));
    assert(ctx.cable_identity_valid);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    assert(g_fake_transaction_count == 6u);

    /* 完整保存并W1C Identity ACK之后，下一轮才写首次5V/3A SourceCap。 */
    assert(tcpm_pd_state_step(&ctx));
    assert(ctx.state == C_TCPM_STATE_READY);
    assert_transaction_data(
        6u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
        (const uint8_t[]){0x06u, 0xA1u, 0x11u,
                          0x2Cu, 0x91u, 0x01u, 0x26u},
        7u);
    assert_transaction(7u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
}

static void test_sop_prime_tx_success_uses_independent_message_id(void)
{
    tcpm_context_t ctx = {0};

    ctx.state = C_TCPM_STATE_READY;
    ctx.now_ms = 100u;
    ctx.pd_message_id = 6u;
    ctx.cable_tx_message_id = 2u;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_TX;
    ctx.pd_tx_kind = C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY;
    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;

    tcpm_pd_handle_tx_result(&ctx);

    /* 只有SOP'编号递增；普通SOP编号和既有供电合同不能被线缆发现污染。 */
    assert(ctx.cable_tx_message_id == 3u);
    assert(ctx.pd_message_id == 6u);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE);
    assert(ctx.cable_discovery_deadline_ms ==
           100u + C_TCPM_CABLE_RESPONSE_TIMEOUT_MS);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
}

static void test_sop_prime_discover_identity_ack_is_saved_before_w1c(void)
{
    tcpm_context_t ctx = {0};
    uint8_t rx[24] = {
        0x17u,             /* Frame + Header + 5个Data Object，共23字节。 */
        C_TCPCI_RX_FRAME_TYPE_SOP_PRIME,
        0x4Fu, 0x57u,      /* SOP'线缆PD2回复、MessageID=3、NDO=5。 */
        0x41u, 0xA0u, 0x00u, 0xFFu, /* Discover Identity ACK。 */
        0x00u, 0x00u, 0x00u, 0x18u, /* ID Header：SOP'产品类型=被动线缆。 */
        0x00u, 0x00u, 0x00u, 0x00u, /* Cert Stat VDO。 */
        0x00u, 0x00u, 0x00u, 0x00u, /* Product VDO。 */
        0x22u, 0x11u, 0x44u, 0x33u  /* Cable VDO：保留原始值供后续解析。 */
    };

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = true;
    /* 普通SOP已用过相同ID，不能因此把首次SOP'响应误判为重传。 */
    ctx.rx_last_message_id = 3u;
    ctx.rx_last_message_id_valid = true;
    /* 普通SOP伙伴仍按PD3.0通信。线缆SOP'回复即使使用PD2.0，也属于独立
       协议域，不能把本端MESSAGE_HEADER_INFO和普通SOP版本一起降级。 */
    ctx.pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx.vconn_source = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, rx, (uint16_t)sizeof(rx));

    tcpm_pd_handle_rx(&ctx);

    assert(g_fake_transaction_count == 2u);
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER,
                       (uint16_t)sizeof(rx), 0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       C_TCPCI_ALERT_RECEIVE_SOP, 0u);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    assert(ctx.cable_identity_valid);
    assert(memcmp(ctx.cable_identity_vdo, &rx[20], 4u) == 0);
    assert(ctx.cable_product_type == C_TCPM_CABLE_PRODUCT_PASSIVE);
    assert(ctx.cable_current_capability == 1u); /* Cable VDO.B6:B5=3A。 */
    assert(ctx.cable_usb_speed == 2u);
    assert(ctx.cable_vconn_required);
    assert(ctx.cable_vbus_through);
    assert(!ctx.cable_sop_double_prime_present);
    assert(ctx.cable_rx_last_message_id_valid);
    assert(ctx.cable_rx_last_message_id == 3u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_available);
    assert(ctx.pd_spec_revision == C_TCPM_PD_SPEC_REV30);

    /* 同一SOP' ID再次到达时仅W1C，不重新解析VDO；换成新ID后才允许提交。
       故意改变载荷，可捕捉误删去重判断或混用SOP/SOP'历史ID的问题。 */
    rx[20] = 0x99u;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, rx, (uint16_t)sizeof(rx));
    tcpm_pd_handle_rx(&ctx);
    assert(g_fake_transaction_count == 4u);
    assert(ctx.cable_identity_vdo[0] == 0x22u);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE);

    rx[3] = 0x59u; /* NDO=5、ID=4，Cable Plug仍为1。 */
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, rx, (uint16_t)sizeof(rx));
    tcpm_pd_handle_rx(&ctx);
    assert(g_fake_transaction_count == 6u);
    assert(ctx.cable_identity_vdo[0] == 0x99u);
    assert(ctx.cable_rx_last_message_id == 4u);
    assert(ctx.rx_last_message_id == 3u);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
}

static void test_sop_prime_discovery_timeout_is_finite_and_keeps_contract(void)
{
    tcpm_context_t ctx = {0};

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_capability_valid = true;
    ctx.power_available = false;
    ctx.vconn_source = true;
    ctx.power_status = 0x1Eu;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE;
    ctx.cable_discovery_attempt_count = C_TCPM_CABLE_DISCOVERY_MAX_ATTEMPTS;
    ctx.cable_discovery_deadline_ms = 10u;
    ctx.now_ms = 10u;

    assert(tcpm_pd_state_step(&ctx));

    /* 最后一次无响应只结束线缆发现；不得Hard Reset、断VBUS或破坏合同。 */
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    assert(!ctx.cable_identity_valid);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(!ctx.power_available);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
    assert(g_fake_transaction_count == 0u);
}

static void test_sop_prime_nak_and_busy_end_or_delay_without_power_reset(void)
{
    tcpm_context_t ctx = {0};
    uint8_t nak_rx[] = {
        0x07u, C_TCPCI_RX_FRAME_TYPE_SOP_PRIME,
        0x8Fu, 0x13u,      /* SOP'、MessageID=1、NDO=1。 */
        0x81u, 0xA0u, 0x00u, 0xFFu /* Discover Identity NAK。 */
    };
    uint8_t busy_rx[] = {
        0x07u, C_TCPCI_RX_FRAME_TYPE_SOP_PRIME,
        0x8Fu, 0x15u,      /* SOP'、MessageID=2、NDO=1。 */
        0xC1u, 0xA0u, 0x00u, 0xFFu /* Discover Identity BUSY。 */
    };

    fake_reset();
    ctx.state = C_TCPM_STATE_READY;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_available = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, nak_rx,
                   (uint16_t)sizeof(nak_rx));

    tcpm_pd_handle_rx(&ctx);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    assert(!ctx.cable_identity_valid);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_available);
    assert(count_command_writes(C_TCPCI_CMD_DISABLE_SRC_VBUS) == 0u);

    fake_reset();
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = C_TCPM_STATE_READY;
    ctx.now_ms = 50u;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = false;
    ctx.pd_data_role_initialized = true;
    ctx.pd_data_role_dfp = true;
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_available = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE;
    ctx.cable_discovery_attempt_count = 1u;
    ctx.rx_pending = true;
    ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
    fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, busy_rx,
                   (uint16_t)sizeof(busy_rx));

    tcpm_pd_handle_rx(&ctx);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_WAIT_RETRY);
    assert(ctx.cable_discovery_deadline_ms ==
           50u + C_TCPM_VDM_BUSY_RETRY_MS);
    assert(ctx.cable_busy_count == 1u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_available);
}

static void test_hard_reset_protocol_reset_clears_sop_prime_session(void)
{
    tcpm_context_t ctx = {0};

    ctx.now_ms = 500u;
    ctx.cable_tx_message_id = 7u;
    ctx.cable_rx_last_message_id = 6u;
    ctx.cable_rx_last_message_id_valid = true;
    ctx.cable_identity_valid = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_COMPLETE;
    ctx.cable_discovery_attempt_count = 3u;
    ctx.cable_busy_count = 2u;
    ctx.cable_product_type = C_TCPM_CABLE_PRODUCT_ACTIVE;
    ctx.cable_current_capability = 2u;
    ctx.cable_usb_speed = 3u;
    ctx.cable_vconn_required = true;
    ctx.cable_vbus_through = true;
    ctx.cable_sop_double_prime_present = true;
    memset(ctx.cable_identity_vdo, 0xA5, sizeof(ctx.cable_identity_vdo));

    tcpm_pd_reset_protocol(&ctx);

    assert(ctx.cable_tx_message_id == 0u);
    assert(ctx.cable_rx_last_message_id == 0u);
    assert(!ctx.cable_rx_last_message_id_valid);
    assert(!ctx.cable_identity_valid);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_IDLE);
    assert(ctx.cable_discovery_attempt_count == 0u);
    assert(ctx.cable_busy_count == 0u);
    assert(ctx.cable_product_type == C_TCPM_CABLE_PRODUCT_UNDEFINED);
    assert(ctx.cable_current_capability == 0u);
    assert(ctx.cable_usb_speed == 0u);
    assert(!ctx.cable_vconn_required);
    assert(!ctx.cable_vbus_through);
    assert(!ctx.cable_sop_double_prime_present);
    assert(ctx.cable_discovery_deadline_ms == 500u);
    assert(ctx.cable_identity_vdo[0] == 0u);
}

static void test_protocol_reset_preserves_typec_and_board_policy(void)
{
    tcpm_context_t ctx = {0};

    /* 协议复位只结束PD会话，不等同于物理拔线。连续区域清零实现必须保留
       Type-C方向、板级PR_Swap条件、Hard Reset来源及本连接高压故障锁存。 */
    ctx.now_ms = 700u;
    ctx.attached = true;
    ctx.cc_connected = true;
    ctx.cc_result_sink = true;
    ctx.cc_orientation_cc2 = true;
    ctx.power_swap_can_source = true;
    ctx.power_swap_can_sink = true;
    ctx.power_swap_busy = true;
    ctx.hard_reset_received = true;
    ctx.sink_auto_target_voltage_fault_latched = true;

    /* 相邻的会话字段全部置成非零，确认复位后没有因分组边界而漏清。 */
    ctx.sink_cap_discard_retry_used = true;
    ctx.sink_9v_upgrade_cancelled = true;
    ctx.dr_swap_request_sent = true;
    ctx.pr_swap_in_progress = true;
    ctx.pd_message_id = 7u;
    ctx.source_request_current_10ma = 300u;
    memset(ctx.rx_packet, 0xA5, sizeof(ctx.rx_packet));

    tcpm_pd_reset_protocol(&ctx);

    assert(ctx.attached && ctx.cc_connected && ctx.cc_result_sink);
    assert(ctx.cc_orientation_cc2);
    assert(ctx.power_swap_can_source && ctx.power_swap_can_sink);
    assert(ctx.power_swap_busy);
    assert(ctx.hard_reset_received);
    assert(ctx.sink_auto_target_voltage_fault_latched);
    assert(!ctx.sink_cap_discard_retry_used);
    assert(!ctx.sink_9v_upgrade_cancelled);
    assert(!ctx.dr_swap_request_sent);
    assert(!ctx.pr_swap_in_progress);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.source_request_current_10ma == 0u);
    assert(ctx.rx_packet[0] == 0u);
    assert(ctx.sink_vbus_adc_next_sample_ms == 700u);
}

static void test_sop_prime_txfailed_uses_discover_timer_and_limit(void)
{
    tcpm_context_t ctx = {0};

    ctx.state = C_TCPM_STATE_READY;
    ctx.now_ms = 200u;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_TX;
    ctx.cable_discovery_attempt_count = 1u;
    ctx.cable_tx_message_id = 4u;
    ctx.pd_tx_kind = C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY;
    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;

    tcpm_pd_handle_tx_result(&ctx);

    /* 没有GoodCRC时保持SOP' MessageID=4，并等待25 ms后重写完整消息。 */
    assert(ctx.cable_tx_message_id == 4u);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_WAIT_RETRY);
    assert(ctx.cable_discovery_deadline_ms ==
           200u + C_TCPM_CABLE_DISCOVER_INTERVAL_MS);

    /* 第20次仍没有GoodCRC时，本连接禁止继续发送SOP'/SOP''；普通SOP合同
       状态由该失败路径原样保留。 */
    ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx.power_available = true;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_TX;
    ctx.cable_discovery_attempt_count = C_TCPM_CABLE_DISCOVERY_MAX_ATTEMPTS;
    ctx.pd_tx_kind = C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY;
    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_FAILED;
    tcpm_pd_handle_tx_result(&ctx);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_available);
}

static void test_sop_message_preempts_discarded_cable_transmit(void)
{
    tcpm_context_t ctx;

    fake_reset();
    prepare_pd3_source_ready(&ctx);
    ctx.pd_message_id = 5u;
    ctx.cable_tx_message_id = 2u;
    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_TX;
    ctx.cable_discovery_attempt_count = 1u;
    ctx.pd_tx_kind = C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY;
    ctx.tx_result_pending = true;
    ctx.tx_status = C_TCPCI_ALERT_TX_DISCARDED;
    ctx.alert = (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                           C_TCPCI_ALERT_TX_DISCARDED);
    fake_set_sop_control(0x008Du); /* 对端以SOP发送Soft_Reset。 */

    tcpm_pd_handle_rx(&ctx);

    /* RX必须先完整读取并W1C；随后释放被丢弃的SOP'发送，再以复位后的普通
       SOP MessageID=0回复Accept。线缆AMS结束，但显式供电合同不变。 */
    assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 4u,
                       0u, 0u);
    assert_transaction(1u, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2u,
                       (uint8_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                                 C_TCPCI_ALERT_TX_DISCARDED), 0u);
    assert(g_fake_transaction_count == 4u);
    assert_transaction_data(
        2u, FAKE_TX_WRITE, C_TCPCI_REG_TX_BYTE_CNT,
        (const uint8_t[]){0x02u, 0xA3u, 0x01u}, 3u);
    assert_transaction(3u, FAKE_TX_WRITE, C_TCPCI_REG_TRANSMIT, 1u,
                       C_TCPCI_TRANSMIT_SOP_RETRY2, 0u);
    assert(ctx.pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET_ACCEPT);
    assert(ctx.cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE);
    assert(ctx.cable_tx_message_id == 2u);
    assert(ctx.pd_message_id == 0u);
    assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
    assert(ctx.power_available);
}

#ifndef TCPM_PD_UNSUPPORTED_TEST_ONLY
static void test_common_dr_swap_gate_keeps_role_and_contract_boundaries(void)
{
    /* 顺序为Source/UFP、Sink/UFP、Source/DFP、Sink/DFP。
       表内是正常Ready和USB通路已开启两种场景的独立预期。 */
    static const uint8_t normal_tx[] = {
        C_TCPM_PD_TX_NONE, C_TCPM_PD_TX_DR_SWAP_ACCEPT,
        C_TCPM_PD_TX_DR_SWAP_REJECT, C_TCPM_PD_TX_DR_SWAP_REJECT
    };
    static const uint8_t usb_open_tx[] = {
        C_TCPM_PD_TX_NONE, C_TCPM_PD_TX_NONE,
        C_TCPM_PD_TX_DR_SWAP_REJECT, C_TCPM_PD_TX_DR_SWAP_REJECT
    };
    unsigned int role, scenario;

    for (role = 0u; role < 4u; ++role)
    for (scenario = 0u; scenario < 7u; ++scenario) {
        tcpm_context_t ctx;
        uint8_t expected_tx = C_TCPM_PD_TX_NONE;
        uint8_t contract;
        uint16_t header;
        fake_reset();
        prepare_pd3_sink_ready(&ctx);
        ctx.cc_result_sink = (role & 1u) != 0u;
        ctx.sink_path_enabled = ctx.cc_result_sink;
        ctx.pd_data_role_dfp = (role & 2u) != 0u;
        ctx.vconn_source = true;
        header = (uint16_t)(0x0089u |
                 (ctx.cc_result_sink ? 0x0100u : 0u) |
                 (ctx.pd_data_role_dfp ? 0u : 0x0020u));
        switch (scenario) {
        case 0u: expected_tx = normal_tx[role]; break;
        case 1u:
            ctx.usb_data_path_enabled = true;
            expected_tx = usb_open_tx[role];
            break;
        case 2u: ctx.pd_contract_state = C_TCPM_PD_CONTRACT_NONE; break;
        case 3u: ctx.pd_data_role_initialized = false; break;
        case 4u:
            ctx.pd_tx_kind = C_TCPM_PD_TX_REQUEST;
            expected_tx = C_TCPM_PD_TX_REQUEST;
            break;
        case 5u: ctx.attached = false; break;
        case 6u: ctx.cc_connected = false; break;
        default: break;
        }
        contract = ctx.pd_contract_state;
        fake_set_sop_control(header);
        tcpm_pd_handle_rx(&ctx);

        assert(ctx.pd_tx_kind == expected_tx);
        assert(ctx.pd_data_role_dfp == ((role & 2u) != 0u));
        assert(ctx.cc_result_sink == ((role & 1u) != 0u));
        assert(ctx.sink_path_enabled == ((role & 1u) != 0u));
        assert(ctx.pd_contract_state == contract);
        assert(ctx.vconn_source);
        assert(ctx.usb_data_path_enabled == (scenario == 1u));
        assert(g_fake_write_attempts[C_TCPCI_REG_POWER_CONTROL] == 0u);
        assert(g_fake_write_attempts[C_TCPCI_REG_MESSAGE_HEADER_INFO] == 0u);
        assert(g_fake_write_attempts[C_TCPCI_REG_COMMAND] == 0u);
        if ((expected_tx == C_TCPM_PD_TX_DR_SWAP_ACCEPT) ||
            (expected_tx == C_TCPM_PD_TX_DR_SWAP_REJECT)) {
            assert(g_fake_transaction_count == 4u);
            assert_transaction(1u, FAKE_TX_WRITE, 0x10u, 2u, 0x04u, 0u);
        } else {
            assert(g_fake_transaction_count == 2u);
            assert(g_fake_write_attempts[C_TCPCI_REG_TX_BYTE_CNT] == 0u);
        }
    }
}

static uint32_t rx_matrix_hash(uint32_t hash, const void *data, size_t size)
{
    const unsigned char *bytes = (const unsigned char *)data;
    size_t i;
    for (i = 0u; i < size; ++i) {
        hash = (hash ^ bytes[i]) * 16777619u;
    }
    return hash;
}

static void print_rx_equivalence_matrix(void)
{
    static const tcpm_state_t states[] = {
        C_TCPM_STATE_READY, C_TCPM_STATE_WAIT_SOURCE_RESPONSE,
        C_TCPM_STATE_WAIT_PS_RDY, C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE
    };
    unsigned int role, rev, state, variant, type;

    /* --rx-matrix用于同一编译器下比较精简前后行为，不链接到MCU固件。
       9216组输入覆盖四种本端角色、PD2/3、32种Type、四个策略阶段，
       以及正常/数据/扩展/截短/长度不符/SOP'/错误角色等边界。
       输出每组完整上下文与实际I2C事务的摘要，不能只比较最终state。
       整体零初始化使结构体填充字节也确定；摘要对比是补充证据，
       不能取代下方具有明确期望值的功能测试和上板验证。 */
    for (role = 0u; role < 4u; ++role)
    for (rev = 1u; rev <= 2u; ++rev)
    for (state = 0u; state < 4u; ++state)
    for (variant = 0u; variant < 9u; ++variant)
    for (type = 0u; type < 32u; ++type) {
        tcpm_context_t ctx;
        uint8_t packet[8] = {3u, 0u, 0u, 0u, 0xC8u, 0x90u, 0x01u, 0x26u};
        uint16_t header;
        uint32_t hash = 2166136261u;
        fake_reset();
        memset(&ctx, 0, sizeof(ctx));
        ctx.state = states[state];
        ctx.now_ms = 100u;
        ctx.attached = true;
        ctx.cc_connected = true;
        ctx.cc_result_sink = (role & 1u) != 0u;
        ctx.pd_data_role_initialized = true;
        ctx.pd_data_role_dfp = (role & 2u) != 0u;
        ctx.pd_spec_revision = 2u;
        ctx.pd_message_id = 3u;
        ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
        ctx.power_capability_valid = true;
        ctx.power_available = true;
        ctx.sink_path_enabled = ctx.cc_result_sink;
        ctx.power_status = ctx.cc_result_sink ? 0x0Du : 0x1Cu;
        ctx.rx_pending = true;
        ctx.alert = C_TCPCI_ALERT_RECEIVE_SOP;
        header = (uint16_t)(type | (rev << 6u) |
                 (ctx.cc_result_sink ? 0x0100u : 0u) |
                 (ctx.pd_data_role_dfp ? 0u : 0x0020u));
        switch (variant) {
        case 1u: header |= 0x1000u; packet[0] = 7u; break;
        case 2u: header |= 0x8000u; break;
        case 3u: packet[0] = 4u; break;
        case 4u: packet[0] = 2u; break;
        case 5u: packet[1] = 1u; break;
        case 6u: header ^= 0x0100u; break;
        case 7u: header ^= 0x0020u; break;
        case 8u: header |= 0x7000u; break;
        default: break;
        }
        packet[2] = (uint8_t)header;
        packet[3] = (uint8_t)(header >> 8u);
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, packet, sizeof(packet));
        tcpm_pd_handle_rx(&ctx);
        hash = rx_matrix_hash(hash, &ctx, sizeof(ctx));
        hash = rx_matrix_hash(hash, g_fake_transactions,
                              g_fake_transaction_count * sizeof(g_fake_transactions[0]));
        printf("%08lx\n", (unsigned long)hash);
    }
}

/* 初始Source/DFP不会经历DR_Swap，必须在显式合同后的Ready开放USB。
 * 门控缺失、反插方向错误或每轮重新配置MUX，都会被本测试捕获。 */
static void test_ready_dfp_opens_usb_once_after_contract(void)
{
    unsigned blocked;
    for (blocked = 0u; blocked <= 14u; ++blocked) {
        tcpm_context_t ctx = {0};
        fake_reset();
        ctx.state = C_TCPM_STATE_READY;
        ctx.attached = true;
        ctx.cc_connected = true;
        ctx.cc_orientation_cc2 = true;
        ctx.pd_data_role_initialized = true;
        ctx.pd_data_role_dfp = true;
        ctx.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
        ctx.power_capability_valid = true;
        /* Source合同提交只设置power_capability_valid，不设置Sink受电许可。
           不得伪造power_available=true，否则会掩盖Source永远不开USB的错误。 */
        ctx.power_available = false;
        ctx.power_status = 0x1Cu;
        ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_COMPLETE;
        switch (blocked) {
        case 1u: ctx.attached = false; break;
        case 2u: ctx.cc_connected = false; break;
        case 3u: ctx.pd_data_role_initialized = false; break;
        case 4u: ctx.pd_data_role_dfp = false; break;
        case 5u: ctx.pd_contract_state = 0u; break;
        case 6u: ctx.cc_result_sink = true; break;
        case 7u: ctx.power_capability_valid = false; break;
        case 8u: ctx.fault_status = 1u; break;
        case 9u: ctx.pr_swap_in_progress = true; break;
        case 10u:
            ctx.pd_tx_kind = C_TCPM_PD_TX_SOURCE_CAP;
            ctx.pd_tx_deadline_ms = 100u;
            break;
        case 11u: ctx.power_status = 0x18u; break;
        case 12u: ctx.power_status = 0x0Cu; break;
        case 13u:
            ctx.cc_result_sink = true;
            ctx.power_available = true;
            ctx.power_status = 0x0Du;
            break;
        case 14u:
            ctx.source_contract_pending = true;
            ctx.source_accept_sent = true;
            break;
        default: break;
        }
        assert(tcpm_pd_state_step(&ctx));
        assert(g_tcpm_host_usb_path_enable_count ==
               ((blocked == 0u || blocked == 13u) ? 1u : 0u));
        if (blocked == 0u || blocked == 13u) {
            assert(ctx.usb_data_path_enabled);
            assert(g_tcpm_host_usb_path_orientation_cc2);
            /* USB仍只开一次；新增身份发现先核对ROLE/CC仲裁，不直接发VDM。 */
            assert(g_fake_transaction_count == 1u);
            assert_transaction(0u, FAKE_TX_READ,
                               blocked == 0u ? 0x1Au : 0x1Du, 1u, 0u, 0u);
            assert(tcpm_pd_state_step(&ctx));
            assert(g_tcpm_host_usb_path_enable_count == 1u);
            tcpm_pd_reset_protocol(&ctx);
            assert(!ctx.usb_data_path_enabled);
            assert(g_tcpm_host_usb_path_disable_count == 1u);
        }
    }
}

/* 防止公共入口合并后，一轮连续消费Alert和此前残留的RX/TX。 */
static void test_pr_swap_shared_event_entry_keeps_one_event_budget(void)
{
    unsigned int state;
    for (state = C_TCPM_STATE_WAIT_PR_SWAP_RESPONSE_TX;
         state <= C_TCPM_STATE_PR_SWAP_SNK_WAIT_SOURCE_CAP; ++state) {
        tcpm_context_t ctx = {0};
        fake_reset();
        ctx.state = (tcpm_state_t)state;
        ctx.alert_pending = true;
        ctx.rx_pending = true;
        ctx.tx_result_pending = true;
        ctx.pr_swap_deadline_ms = 0u;
        tcpm_state_step(&ctx);
        assert(g_fake_transaction_count == 1u);
        assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_ALERT, 2u, 0u, 0u);
        assert(ctx.rx_pending && ctx.tx_result_pending);
        assert(ctx.state == (state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY ?
                             C_TCPM_STATE_I2C_ERROR : (tcpm_state_t)state));

        /* 仅RX失败必须走接收错误路径，不能因共享门控而跳过。
           ErrorRecovery例外，残留RX不属于它应继续执行的旧会话。 */
        fake_reset();
        memset(&ctx, 0, sizeof(ctx));
        ctx.state = (tcpm_state_t)state;
        ctx.rx_pending = true;
        ctx.pr_swap_deadline_ms = 300u;
        g_fake_read_status[C_TCPCI_REG_RECEIVE_BUFFER] = TCPM_ERR_NACK;
        tcpm_state_step(&ctx);
        assert(ctx.state == (state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY ?
                             (tcpm_state_t)state : C_TCPM_STATE_I2C_ERROR));
        assert(g_fake_transaction_count ==
               (state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY ? 0u : 1u));

        /* 仅TX成功必须结算SOP编号；恢复态不得消费旧TX。 */
        fake_reset();
        memset(&ctx, 0, sizeof(ctx));
        ctx.state = (tcpm_state_t)state;
        ctx.tx_result_pending = true;
        ctx.tx_status = C_TCPCI_ALERT_TX_SUCCESS;
        ctx.pd_tx_kind = C_TCPM_PD_TX_SVDM_NAK;
        ctx.pd_message_id = 7u;
        ctx.pr_swap_deadline_ms = 300u;
        tcpm_state_step(&ctx);
        assert(ctx.tx_result_pending ==
               (state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY));
        assert(ctx.pd_message_id ==
               (state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY ? 7u : 0u));
        assert(ctx.state == (tcpm_state_t)state);
        assert(g_fake_transaction_count == 0u);
    }
}

/* 三阶段不同的POWER_STATUS条件不可混用，B1/B7等附加位不能误报故障。 */
static void test_pr_swap_power_wait_mask_and_deadline_matrix(void)
{
    static const tcpm_state_t states[3] = {
        C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF,
        C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON,
        C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_ON
    };
    static const struct {
        uint8_t power;
        bool ready[3]; /* 旧Source关断、外部Source建立、本端默认Source建立 */
    } cases[] = {
        {0x00u, {false, false, false}}, {0x08u, {true, false, false}},
        {0x09u, {false, false, false}}, {0x0Au, {true, false, false}},
        {0x0Cu, {false, true, false}},  {0x0Du, {false, false, false}},
        {0x0Eu, {false, true, false}},  {0x18u, {false, false, false}},
        {0x1Cu, {false, false, true}},  {0x1Du, {false, false, true}},
        {0x1Eu, {false, false, true}},  {0x28u, {true, false, false}},
        {0x2Cu, {false, true, false}},  {0x3Cu, {false, false, false}},
        {0x88u, {true, false, false}},  {0x8Cu, {false, true, false}},
        {0xDCu, {false, false, true}}
    };
    unsigned int phase, sample, expired;
    for (phase = 0u; phase < 3u; ++phase) {
        for (sample = 0u; sample < sizeof(cases) / sizeof(cases[0]); ++sample) {
            for (expired = 0u; expired < 2u; ++expired) {
                tcpm_context_t ctx = {0};
                bool read_power = false;
                size_t i;
                fake_reset();
                ctx.state = states[phase];
                ctx.attached = ctx.cc_connected = true;
                ctx.pr_swap_in_progress = true;
                ctx.cc_result_sink = phase == 1u;
                ctx.power_status = cases[sample].power;
                ctx.pd_contract_state = C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED;
                ctx.pr_swap_deadline_ms = 300u;
                ctx.pr_swap_poll_deadline_ms = 1000u;
                ctx.now_ms = expired ? 300u : 299u;
                /* 不合格缓存到期才补读；读取失败不得继续角色/电源切换。 */
                g_fake_read_status[C_TCPCI_REG_POWER_STATUS] = TCPM_ERR_NACK;
                tcpm_state_step(&ctx);
                for (i = 0u; i < g_fake_transaction_count; ++i) {
                    if (g_fake_transactions[i].kind == FAKE_TX_READ &&
                        g_fake_transactions[i].reg == C_TCPCI_REG_POWER_STATUS) {
                        read_power = true;
                    }
                }
                assert(read_power == (!cases[sample].ready[phase] && expired));
                if (!cases[sample].ready[phase]) {
                    assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0u);
                    assert(ctx.state == (expired ? C_TCPM_STATE_TYPEC_ERROR_RECOVERY :
                                                  states[phase]));
                }
            }
        }
    }
}

/* 截止补读成功时必须使用新值，不能仍用旧缓存宣布成功或失败。 */
static void test_pr_swap_final_power_read_refreshes_decision(void)
{
    static const tcpm_state_t states[] = {
        C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF,
        C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON,
        C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_ON
    };
    static const uint8_t ready_power[] = {0x08u, 0x0Cu, 0x1Cu};
    unsigned int phase, ready;
    for (phase = 0u; phase < 3u; ++phase) {
        for (ready = 0u; ready < 2u; ++ready) {
            tcpm_context_t ctx = {0};
            fake_reset();
            ctx.state = states[phase];
            ctx.attached = ctx.cc_connected = ctx.pr_swap_in_progress = true;
            ctx.cc_result_sink = phase == 1u;
            ctx.pd_contract_state = C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED;
            ctx.pr_swap_deadline_ms = ctx.now_ms = 300u;
            ctx.pr_swap_poll_deadline_ms = 1000u;
            fake_set8(C_TCPCI_REG_POWER_STATUS, ready ? ready_power[phase] : 0u);
            tcpm_state_step(&ctx);
            assert_transaction(0u, FAKE_TX_READ, C_TCPCI_REG_POWER_STATUS, 1u, 0u, 0u);
            if (!ready) {
                assert(ctx.state == C_TCPM_STATE_TYPEC_ERROR_RECOVERY);
                assert(g_fake_write_attempts[C_TCPCI_REG_TRANSMIT] == 0u);
            } else {
                assert(ctx.power_status == ready_power[phase]);
                assert(ctx.state == (phase == 2u ?
                    C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_PS_RDY_TX : states[phase]));
                assert(ctx.sink_path_enabled == (phase == 1u));
            }
        }
    }
}

/* 关闭Alt Mode后，各电源角色/方向均不得主动查询、改Rp或取得VCONN；
   普通USB仍可在Ready开放，已建立的合同及VCONN角色保持。 */
static void test_alt_mode_disabled_keeps_ready_quiet(void)
{
    unsigned int sink, cc2, scenario, poll;
    assert(C_TCPM_ALT_MODE_ENABLE == 0u);
    for (sink = 0u; sink < 2u; ++sink) {
        for (cc2 = 0u; cc2 < 2u; ++cc2) {
            for (scenario = 0u; scenario < 3u; ++scenario) {
                tcpm_context_t ctx = {0};
                prepare_partner_ready(&ctx, sink != 0u, true, cc2 != 0u);
                ctx.device_cap1_decoded.encoding_valid = true;
                ctx.device_cap1_decoded.source_vconn = true;
                ctx.usb_data_path_enabled = false;
                ctx.vconn_source = scenario == 1u;
                if (ctx.vconn_source) { ctx.power_status |= 2u; }
                if (scenario != 2u) {
                    ctx.cable_discovery_state = C_TCPM_CABLE_DISCOVERY_IDLE;
                }
                for (poll = 0u; poll < 10u; ++poll) {
                    ctx.now_ms = 1000u + poll * 1000u;
                    tcpm_state_step(&ctx);
                }
                assert(ctx.state == C_TCPM_STATE_READY);
                assert(ctx.pd_tx_kind == C_TCPM_PD_TX_NONE);
                assert(ctx.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
                assert(ctx.sink_path_enabled == (sink != 0u));
                assert(ctx.vconn_source == (scenario == 1u));
                assert(!ctx.partner_ams_rp_ng);
                assert(ctx.usb_data_path_enabled);
                assert(g_tcpm_host_usb_path_enable_count == 1u);
                assert(g_fake_transaction_count == 0u);
            }
        }
    }
}

#include "tcpm_recovery_regression.inc"
#include "tcpm_source_startup_regression.inc"

static void test_temporary_vconn_swap_reject_preserves_roles(void)
{
    unsigned role, vconn, rev, result;
    static const uint16_t results[] = {C_TCPCI_ALERT_TX_SUCCESS,
        C_TCPCI_ALERT_TX_FAILED, C_TCPCI_ALERT_TX_DISCARDED};
    tcpm_context_t c;
    if (C_TCPM_VCONN_SWAP_FORCE_REJECT == 0u) return;
    for (role = 0; role < 2; ++role)
    for (vconn = 0; vconn < 2; ++vconn)
    for (rev = 1; rev <= 2; ++rev)
    for (result = 0; result < 3; ++result) {
        uint16_t header = (uint16_t)(11u | (rev << 6) | (role ? 0x120u : 0u));
        uint8_t rx[] = {3, 0, (uint8_t)header, (uint8_t)(header >> 8)};
        fake_reset(); memset(&c, 0, sizeof(c));
        c.state = C_TCPM_STATE_READY; c.attached = true; c.cc_connected = true;
        c.cc_result_sink = role != 0; c.vconn_source = vconn != 0;
        c.pd_data_role_initialized = true; c.pd_data_role_dfp = role == 0;
        c.pd_spec_revision = (uint8_t)rev;
        c.pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
        c.power_available = true; c.device_cap1_decoded.encoding_valid = true;
        c.device_cap1_decoded.source_vconn = true;
        c.rx_pending = true; c.alert = C_TCPCI_ALERT_RECEIVE_SOP;
        fake_set8(C_TCPCI_REG_POWER_CONTROL, (uint8_t)(0x70u | vconn));
        fake_set_block(C_TCPCI_REG_RECEIVE_BUFFER, rx, sizeof(rx));
        tcpm_pd_handle_rx(&c);
        assert(c.pd_tx_kind == C_TCPM_PD_TX_VCONN_SWAP_REJECT);
        assert(c.state == C_TCPM_STATE_WAIT_VCONN_SWAP_REJECT_TX);
        assert_transaction(0, FAKE_TX_READ, C_TCPCI_REG_RECEIVE_BUFFER, 4, 0, 0);
        assert_transaction(1, FAKE_TX_WRITE, C_TCPCI_REG_ALERT, 2, 4, 0);
        assert((g_fake_regs[C_TCPCI_REG_TX_BYTE_CNT][1] & 31u) == C_TCPM_PD_MSG_REJECT);
        assert(((g_fake_regs[C_TCPCI_REG_TX_BYTE_CNT][1] >> 6) & 3u) == rev);
        c.tx_status = results[result]; c.tx_result_pending = true;
        tcpm_pd_handle_tx_result(&c);
        assert(c.state == C_TCPM_STATE_READY);
        assert(c.pd_message_id == (result == 0 ? 1u : 0u));
        assert(c.vconn_source == (vconn != 0));
        assert(c.cc_result_sink == (role != 0));
        assert(c.pd_data_role_dfp == (role == 0));
        assert(c.pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT);
        assert(c.power_available);
        assert(g_fake_write_attempts[C_TCPCI_REG_POWER_CONTROL] == 0);
        assert(g_fake_write_attempts[C_TCPCI_REG_ROLE_CONTROL] == 0);
        assert(g_fake_write_attempts[C_TCPCI_REG_TCPC_CONTROL] == 0);
        assert(g_fake_write_attempts[C_TCPCI_REG_COMMAND] == 0);
    }
}

#include "tcpm_altmode_regression.inc"

int main(int argc, char **argv)
{
    test_recovery_regressions();
    test_source_startup_regressions();
    test_temporary_vconn_swap_reject_preserves_roles();
    if ((argc == 2) && (strcmp(argv[1], "--alt-disabled") == 0)) {
        test_alt_mode_disabled_keeps_ready_quiet();
        test_initial_request_uses_5v_even_when_20v_is_available();
        test_five_second_upgrade_requests_20v_with_3a_cable_limit();
        test_pd_pr_swap_source_to_sink_complete_sequence();
        test_pd_pr_swap_sink_to_source_complete_sequence();
        if (C_TCPM_VCONN_SWAP_FORCE_REJECT == 0u)
            test_pd_passive_vconn_swap_changes_only_vconn_role();
        test_pd_active_dr_swap_accept_updates_only_data_role();
        test_source_attach_without_ra_keeps_vconn_disabled();
        test_reported_vconn_ocp_fault_enters_safe_recovery();
        test_protocol_error_requests_tcpc_hard_reset();
        puts("TCPM Alt Mode disabled regression: PASS");
        return 0;
    }
    if ((argc == 2) && (strcmp(argv[1], "--rx-matrix") == 0)) {
        print_rx_equivalence_matrix();
        return 0;
    }
    test_pr_swap_shared_event_entry_keeps_one_event_budget();
    test_pr_swap_power_wait_mask_and_deadline_matrix();
    test_pr_swap_final_power_read_refreshes_decision();
    test_main_dispatch_soft_reset_success();
    test_partner_identity_pd3_source_waits_for_sink_tx_timer();
    test_altmode_discovery_and_selection();
    test_altmode_svid_pages_and_guards();
    test_altmode_full_link_and_exit();
    test_altmode_failure_and_reset();
    test_altmode_pd_interactions();
    test_altmode_vconn_cable_resynchronization();
    test_altmode_deferred_restart_and_hpd_irq_queue();
    test_partner_identity_ack_matrix();
    test_partner_identity_failure_retry_is_bounded();
    test_partner_identity_busy_nak_not_supported_and_timeout();
    test_partner_identity_sink_checks_only_locked_cc();
    test_partner_identity_request_preempts_arbitration();
    test_partner_ams_restore_guards_and_hard_reset();
    test_partner_identity_rejects_unmatched_ack_and_failed_w1c();
    test_partner_identity_tx_timeout_keeps_power_for_soft_reset();
    test_partner_identity_wait_response_preemption_keeps_rp_owner();
    test_partner_identity_rp_failure_enters_backoff();
    test_partner_identity_stale_response_does_not_finish_query();
    test_soft_reset_old_id_bypass_requires_success();
    test_soft_reset_old_id_bypass_keeps_header_and_cable_guards();
    test_soft_reset_wait_accept_keeps_new_session_dedup();
    test_soft_reset_combined_rx_failure_keeps_uncommitted_state();
    test_main_dispatch_soft_reset_tx_failure();
    test_main_dispatch_soft_reset_deadlines();
    test_ready_dfp_opens_usb_once_after_contract();
    test_svdm_unknown_request_uses_nak_and_preserves_contract();
    test_svdm_attention_and_unsolicited_responses_have_no_reply();
    test_svdm_discover_identity_request_uses_minimal_ack();
    test_svdm_discover_svids_and_modes_use_ack();
    test_svdm_partner_enter_mode_is_nak();
    test_svdm_request_during_source_arbitration_resumes_discovery();
    test_svdm_rx_with_previous_tx_result_uses_new_message_id();
    test_svdm_nak_tx_timeout_resynchronizes_without_dropping_power();
    test_svdm_busy_or_failed_receive_never_overwrites_tx();
    test_svdm_tx_result_does_not_cancel_new_source_caps_request();
    test_svdm_nak_extra_vdo_and_staging_failures();
    test_common_dr_swap_gate_keeps_role_and_contract_boundaries();
    test_existing_definitions_and_tcpc_helpers();
    test_alert_line_level_low_starts_alert_processing_without_exti();
    test_one_millisecond_timebase_and_initial_transition();
    test_cc_detection_and_confirmation_deadline();
    test_tcpm_init_prepares_global_context();
    test_probe_waits_one_millisecond_and_clears_reset_fault();
    test_wait_tcpc_init_fault_failures_enter_i2c_backoff();
    test_config_rejects_unsupported_capability_before_writes();
    test_config_preserves_register_transaction_order();
    test_identity_read_failure_stops_before_next_register();
    test_config_enters_poll_only_after_all_writes_succeed();
    test_power_control_fault_classification_and_error_latching();
    test_all_register_reset_fault_restarts_tcpc_initialization();
    test_protocol_error_requests_tcpc_hard_reset();
    test_hard_reset_tx_result_timeout_restarts_tcpc();
    test_i2c_error_state_reinitializes_controller_after_delay();
    test_tcpc_init_timeout_and_alert_low_zero_enter_backoff();
    test_i2c_recovery_closes_residual_source_before_probe();
    test_stable_attach_is_alert_driven_without_periodic_i2c();
    test_source_cc_debounce_and_vbus_attach_order();
    test_source_attach_without_ra_keeps_vconn_disabled();
    test_cc_debounce_does_not_block_hard_reset_or_fault();
    test_level_low_alert_allows_receive_buffer_to_be_consumed();
    test_sink_cc_vbus_and_path_attach_order();
    test_fault_and_tx_alerts_are_consumed_before_w1c();
    test_receive_sop_is_not_cleared_before_task6_consumes_buffer();
    test_sink_hard_reset_w1c_precedes_vbus_recovery();
    test_alert_line_is_serviced_during_hard_reset_recovery();
    test_source_detach_disables_path_before_restart();
    test_sink_disconnect_ignores_vconn_and_debug_accessory_bits();
    test_cc2_role_detection_and_confirmation_stability();
    test_false_cc_confirmation_restarts_drp_in_order();
    test_source_vbus_wait_is_alert_driven_with_safety_timeout();
    test_cc_candidate_change_restarts_full_debounce_window();
    test_source_vbus_wait_cc_open_starts_safe_source_shutdown();
    test_cc_confirmation_i2c_failure_enters_backoff();
    test_disable_vconn_commit_boundaries();
    test_discharge_status_read_boundaries();
    test_source_shutdown_timeout_never_restarts_drp();
    test_power_status_mask_enters_sink_detach_with_extra_bits();
    test_sink_power_09_starts_disconnect_before_b0_clears();
    test_sink_power_09_is_not_detach_during_hard_reset_recovery();
    test_sink_detach_mask_still_requires_b0_and_b2_clear();
    test_auto_discharge_fault_latches_detach_error();
    test_zero_fault_snapshot_is_still_consumed_before_alert();
    test_source_timeout_does_not_restart_if_disable_fails();
    test_sink_detach_discards_rx_with_combined_w1c_mask();
    test_alert_arriving_during_snapshot_read_is_not_lost();
    test_sink_vbus_command_nack_enters_i2c_backoff();
    test_source_detach_discards_same_snapshot_receive_sop();
    test_pd_header_pdo_and_sink_contract_path();
    test_pd_active_dr_swap_send_precheck_and_header();
    test_dr_swap_connection_guards_match_all_three_entries();
    test_shared_i2c_recovery_keeps_original_context_side_effects();
    test_pd_active_dr_swap_first_tx_alerts();
    test_pd_active_dr_swap_accept_is_saved_before_w1c();
    test_pd_active_dr_swap_accept_updates_only_data_role();
    test_pd_active_dr_swap_txsuccess_accept_combined_alert();
    test_pd_active_dr_swap_wait_timeout_and_three_attempt_limit();
    test_pd_active_dr_swap_reject_and_not_supported_stop_connection();
    test_pd_passive_dr_swap_sink_ufp_accept_waits_for_goodcrc();
    test_pd_passive_vconn_swap_changes_only_vconn_role();
    test_vconn_ps_rdy_header_guards_preserve_roles();
    test_pd_active_vconn_swap_reject_stops_this_connection();
    test_pd_active_vconn_swap_precedes_cable_discovery();
    test_vconn_discovery_uses_role_specific_power_ready();
    test_pd_active_vconn_swap_txfailed_has_finite_retries(false);
    test_pd_active_vconn_swap_txfailed_has_finite_retries(true);
    test_source_vconn_retry_stops_when_vbus_is_lost();
    test_pd_drp_dfp_rejects_dr_swap_without_role_changes();
    test_pd_sink_request_message_id_advances_only_after_goodcrc();
    test_pd_receive_failure_and_oversize_do_not_w1c_unread_data();
    test_pd_sink_reject_finishes_request_ams();
    test_pd_request_tx_failure_enters_exact_error_state();
    test_pd_transmit_write_failure_resets_staged_buffer();
    test_sop_staging_failure_keeps_message_id_and_tx_deadline();
    test_tx_success_requires_success_without_failure_bits();
    test_pd_source_accept_ps_rdy_and_reject_paths();
    test_pd_source_ps_rdy_failure_keeps_pending_contract();
    test_pd_source_retries_reject_staging_and_rejects_short_request();
    test_pd_source_classifies_control_messages_and_handles_soft_reset();
    test_pd_source_hard_reset_caps_failure_enters_i2c_backoff();
    test_pd_tx_w1c_must_finish_before_contract_transition();
    test_pd_source_tx_result_classes_keep_message_id_rules();
    test_common_sop_tx_commit_only_on_unambiguous_success();
    test_short_receive_after_long_receive_has_no_stale_payload();
    test_source_caps_success_starts_request_wait_timer();
    test_initial_source_caps_tx_failed_is_cleared_without_hard_reset();
    test_source_caps_retry_checks_cc_and_vbus_before_resending();
    test_source_caps_retry_stops_at_ncaps_count_without_power_action();
    test_pd_sink_wait_response_retries_with_next_message_id();
    test_repeated_source_capabilities_starts_a_new_request();
    test_pd_sink_wait_state_deadlines_leave_every_wait();
    test_sink_wait_vbus_timeout_and_power_recovery();
    test_pd_get_sink_cap_and_pr_swap_response_policy();
    test_extended_status_alert_is_read_before_w1c_and_reused();
    test_pd_pr_swap_source_to_sink_complete_sequence();
    test_pd_pr_swap_sink_to_source_complete_sequence();
    test_pd3_unsupported_messages_reply_not_supported();
    test_pd3_ping_is_goodcrc_only_and_has_no_policy_reply();
    test_pd3_unexpected_ready_control_starts_soft_reset();
    test_pd3_power_transition_unexpected_message_requests_hard_reset();
    test_pd3_sink_get_source_cap_returns_local_source_capabilities();
    test_pd3_unsolicited_sink_capabilities_starts_soft_reset();
    test_sink_capabilities_advertise_five_3a_fixed_pdos();
    test_initial_request_uses_5v_even_when_20v_is_available();
    test_initial_request_rejects_source_caps_without_5v();
    test_five_second_upgrade_requests_20v_with_3a_cable_limit();
    test_source_caps_cannot_interrupt_wait_for_high_voltage_ps_rdy();
    test_source_caps_after_high_voltage_ps_rdy_are_deferred_until_adc();
    test_confirmed_20v_contract_programs_tcpc_vbus_protection();
    test_vbus_thresholds_follow_voltage_and_capabilities();
    test_voltage_accept_disables_old_alarms_after_rx_w1c();
    test_voltage_alarm_closes_sink_even_if_measurement_fails();
    test_config_threshold_failure_enters_backoff();
    test_reset_swap_detach_restore_default_voltage_thresholds();
    test_soft_reset_preserves_contract_voltage_protection();
    test_voltage_alarm_shutdown_failure_retains_sink_for_i2c_recovery();
    test_threshold_write_failure_never_commits_new_contract();
    test_capability_reserved_alarm_precision_is_rejected();
    test_protected_ready_is_idle_and_reject_keeps_old_window();
    test_power_status_read_failure_after_ps_rdy_enters_i2c_backoff();
    test_wait_power_ready_does_not_poll_power_status_at_main_loop_speed();
    test_high_voltage_adc_timeout_blocks_retry_until_locked_cc_opens();
    test_combined_sink_disconnect_clears_high_voltage_fault_latch();
    test_initial_5v_fallback_never_exceeds_source_2a();
    test_standard_vbus_voltage_capability_and_scale_decode();
    test_device_capabilities_1_all_fields_are_decoded();
    test_device_capabilities_1_rejects_invalid_or_missing_drp_fields();
    test_reported_vbus_ocp_fault_enters_safe_recovery();
    test_reported_vconn_ocp_fault_enters_safe_recovery();
    test_vconn_ocp_mask_uses_detection_capability();
    test_unsupported_vconn_fault_does_not_abort_contract_or_swap();
    test_sop_prime_cable_discovery_starts_only_after_vconn_ready();
    test_source_startup_cable_identity_precedes_first_source_cap();
    test_sop_prime_tx_success_uses_independent_message_id();
    test_sop_prime_discover_identity_ack_is_saved_before_w1c();
    test_sop_prime_discovery_timeout_is_finite_and_keeps_contract();
    test_sop_prime_nak_and_busy_end_or_delay_without_power_reset();
    test_hard_reset_protocol_reset_clears_sop_prime_session();
    test_protocol_reset_preserves_typec_and_board_policy();
    test_sop_prime_txfailed_uses_discover_timer_and_limit();
    test_sop_message_preempts_discarded_cable_transmit();

    puts("TCPM logic tests: PASS");
    return 0;
}
#else
int main(void)
{
    test_pd3_unsupported_messages_reply_not_supported();
    test_pd3_ping_is_goodcrc_only_and_has_no_policy_reply();
    test_pd3_unexpected_ready_control_starts_soft_reset();
    test_pd3_power_transition_unexpected_message_requests_hard_reset();
    test_pd3_sink_get_source_cap_returns_local_source_capabilities();
    test_pd3_unsolicited_sink_capabilities_starts_soft_reset();
    test_sink_capabilities_advertise_five_3a_fixed_pdos();
    test_initial_request_uses_5v_even_when_20v_is_available();
    test_initial_request_rejects_source_caps_without_5v();
    test_five_second_upgrade_requests_20v_with_3a_cable_limit();
    test_source_caps_cannot_interrupt_wait_for_high_voltage_ps_rdy();
    test_source_caps_after_high_voltage_ps_rdy_are_deferred_until_adc();
    test_power_status_read_failure_after_ps_rdy_enters_i2c_backoff();
    test_wait_power_ready_does_not_poll_power_status_at_main_loop_speed();
    test_high_voltage_adc_timeout_blocks_retry_until_locked_cc_opens();
    test_combined_sink_disconnect_clears_high_voltage_fault_latch();
    test_initial_5v_fallback_never_exceeds_source_2a();
    puts("TCPM PD3 unsupported/unexpected message tests: PASS");
    return 0;
}
#endif
