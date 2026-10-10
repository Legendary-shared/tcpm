#include "tcpm.h"

/* 固定PDO策略：Sink先5V，安静5秒后按能力申请20V；Source提供5V/3A。
   TCPC负责CC收发，TCPM通过TCPCI寄存器和ALERT推进策略；暂不支持扩展消息。 */

#include <string.h>
#include <stddef.h>

/* 本文件所有static辅助函数都只由已校验的TCPM公开入口或状态机调用，因此
   ctx及内部数据指针必须有效；参数防御集中保留在公开接口和I2C边界。 */

static const uint8_t g_tcpm_pd_source_pdo_5v_3a[4] = {
    /* Fixed Supply PDO按小端顺序保存：完整32位数值为2601912Ch。
       电压字段=100个50mV，即5V；最大电流字段=300个10mA，即3A；
       B29/B26/B25=1，分别声明可PR_Swap、具备USB通信和可DR_Swap。 */
    C_TCPM_PD_FIXED_5V_3A_B0,
    C_TCPM_PD_FIXED_5V_3A_B1,
    C_TCPM_PD_FIXED_5V_3A_B2,
    C_TCPM_PD_FIXED_5V_3A_B3
};

/* Sink能力依次为5/9/12/15/20V、各3A；板级65W，当前合同上限仍为3A/60W。
   PDO声明DRP、USB通信及DRD能力；不表示主动发起PR_Swap。 */
static const uint8_t g_tcpm_pd_sink_pdos[20] = {
    /*
     * 新增一个 Fixed Sink PDO 时，必须连续增加下面四个小端字节：
     *
     *   Byte0 = 最大工作电流的 bit[7:0]，单位 10mA；
     *   Byte1 = 最大工作电流的 bit[9:8]（bit1..0） |
     *           电压字段的 bit[5:0] 左移 2 位；
     *   Byte2 = 电压字段的 bit[9:6]（bit3..0）；
     *           电压单位为 50mV，例如 9V / 50mV = 180 = 0x0B4；
     *   Byte3 = C_TCPM_PD_FIXED_PDO_DRP_USB_DRD_B3。
     *
     * Byte3 不得写回 20h：20h只有Dual-Role Power，未声明USB通信和
     * Dual-Role Data。必须使用统一宏26h，表示 B29/B26/B25 均为1，
     * 使新增PDO与本机“合同后可DR_Swap至DFP”的产品策略一致。
     * 修改数组后还必须同步：数组长度、Get_Sink_Cap的NDO/ByteCount，
     * 以及本机DC/DC、MOS、TVS和负载所允许的真实电压、电流上限。
     */
    /* 五档均声明3A：300×10mA=012Ch。RDO仍会取Source PDO、3A线缆边界
       与65W板级功率上限的最小值，不会因为SinkCap声明3A而强求对端供3A。 */
    0x2Cu, 0x91u, 0x01u, C_TCPM_PD_FIXED_PDO_DRP_USB_DRD_B3, /* 5V */
    0x2Cu, 0xD1u, 0x02u, C_TCPM_PD_FIXED_PDO_DRP_USB_DRD_B3, /* 9V */
    0x2Cu, 0xC1u, 0x03u, C_TCPM_PD_FIXED_PDO_DRP_USB_DRD_B3, /* 12V */
    0x2Cu, 0xB1u, 0x04u, C_TCPM_PD_FIXED_PDO_DRP_USB_DRD_B3, /* 15V */
    0x2Cu, 0x41u, 0x06u, C_TCPM_PD_FIXED_PDO_DRP_USB_DRD_B3  /* 20V */
};

/* Discover Identity ACK在VDM Header后固定携带三个身份VDO：ID Header、
   Cert Stat和Product。数组按PD线上规定的小端顺序保存，实际VID/PID/XID
   统一在tcpm_defs.h配置，状态机中不散落产品身份常量。 */
static const uint8_t g_tcpm_pd_identity_vdos[12] = {
    (uint8_t)C_TCPM_IDENTITY_ID_HEADER_VDO,
    (uint8_t)(C_TCPM_IDENTITY_ID_HEADER_VDO >> 8u),
    (uint8_t)(C_TCPM_IDENTITY_ID_HEADER_VDO >> 16u),
    (uint8_t)(C_TCPM_IDENTITY_ID_HEADER_VDO >> 24u),
    (uint8_t)C_TCPM_IDENTITY_XID,
    (uint8_t)(C_TCPM_IDENTITY_XID >> 8u),
    (uint8_t)(C_TCPM_IDENTITY_XID >> 16u),
    (uint8_t)(C_TCPM_IDENTITY_XID >> 24u),
    (uint8_t)C_TCPM_IDENTITY_PRODUCT_VDO,
    (uint8_t)(C_TCPM_IDENTITY_PRODUCT_VDO >> 8u),
    (uint8_t)(C_TCPM_IDENTITY_PRODUCT_VDO >> 16u),
    (uint8_t)(C_TCPM_IDENTITY_PRODUCT_VDO >> 24u)
};

/* 当前策略只解析Readable Byte Count小于32的普通短包，因此只需要保存：
   1字节Count + 最多32字节消息前缀。底层即使看到更长的TCPCI/Extended消息，
   仍会在同一笔I2C事务中把其余字节完整读走，只是不再浪费223字节RAM保存
   后续不会解析的数据。 */
static uint8_t
    g_tcpm_pd_receive_buffer[C_TCPM_RECEIVE_BUFFER_READ_BYTES + 1u];

static uint8_t tcpm_pd_header_message_type(uint16_t header)
{
    return (uint8_t)(header & 0x001Fu);
}

static uint8_t tcpm_pd_header_num_data_objects(uint16_t header)
{
    return (uint8_t)((header >> 12u) & 0x07u);
}

static uint8_t tcpm_pd_header_message_id(uint16_t header)
{
    return (uint8_t)((header >> 9u) & 0x07u);
}

static uint8_t tcpm_pd_header_spec_revision(uint16_t header)
{
    return (uint8_t)((header >> 6u) & C_TCPM_PD_SPEC_REV_MASK);
}

static bool tcpm_pd_header_is_extended(uint16_t header)
{
    return (header & 0x8000u) != 0u;
}

static bool tcpm_pd_header_power_role_source(uint16_t header)
{
    return (header & 0x0100u) != 0u;
}

static bool tcpm_pd_header_data_role_dfp(uint16_t header)
{
    return (header & 0x0020u) != 0u;
}

static bool tcpm_pd_local_data_role_dfp(const tcpm_context_t *ctx)
{
    return ctx->pd_data_role_initialized ? ctx->pd_data_role_dfp
                                         : !ctx->cc_result_sink;
}

static uint8_t tcpm_pd_current_spec_revision(const tcpm_context_t *ctx)
{
    /* memset清零的主机测试上下文以及尚未运行INIT的启动上下文都按本端最高
       能力PD3.0处理。只有明确记录为01b时才表示本连接已经降级到PD2.0。 */
    return (ctx->pd_spec_revision == C_TCPM_PD_SPEC_REV20)
               ? C_TCPM_PD_SPEC_REV20
               : C_TCPM_PD_SPEC_REV30;
}

static uint8_t tcpm_pd_sop_transmit_value(const tcpm_context_t *ctx)
{
    /* USB PD 2.0允许三次协议层重试，PD 3.0为两次。TRANSMIT.B5..4必须
       跟随本连接已经协商的版本，不能降级Header后仍固定写20h。 */
    return (tcpm_pd_current_spec_revision(ctx) == C_TCPM_PD_SPEC_REV20)
               ? C_TCPCI_TRANSMIT_SOP_RETRY3
               : C_TCPCI_TRANSMIT_SOP_RETRY2;
}

static uint8_t tcpm_pd_sop_prime_transmit_value(const tcpm_context_t *ctx)
{
    /* TRANSMIT的低3位选择报文对象：000b=SOP，001b=SOP'。高半字节仍按
       当前PD版本选择硬件重试次数，因此PD3.x常见21h、PD2.0常见31h。 */
    return (tcpm_pd_current_spec_revision(ctx) == C_TCPM_PD_SPEC_REV20)
               ? C_TCPCI_TRANSMIT_SOP_PRIME_RETRY3
               : C_TCPCI_TRANSMIT_SOP_PRIME_RETRY2;
}

__attribute__((noinline))
static void tcpm_pd_commit_sop_message_id(tcpm_context_t *ctx)
{
    /* 所有普通SOP发送只有在TxSuccessful后才提交MessageID。集中这一条
       取模递增规则，既避免各发送结果分支复制相同机器码，也防止以后某一分支
       忘记执行0~7回绕。Hard Reset和TxFailed/TxDiscarded不得调用本函数。 */
    ++ctx->pd_message_id;
    ctx->pd_message_id &= 0x07u;
}

static uint16_t tcpm_pd_make_header(const tcpm_context_t *ctx,
                                    uint8_t message_type,
                                    uint8_t num_data_objects)
{
    uint16_t header;
    bool data_role_dfp;

    /* Header 位布局不随电源角色改变：B15=Extended、B14..12=NDO、
       B11..9=MessageID、B8=PowerRole、B7..6=协商后的PD版本、B5=DataRole、
       B4..0=MessageType。首次附着使用 Source/DFP 或 Sink/UFP；PR_Swap 后
       PowerRole 改变而 DataRole 保持，所以可能出现 Sink/DFP、Source/UFP。 */
    header = (uint16_t)(message_type & 0x1Fu);
    header |= (uint16_t)tcpm_pd_current_spec_revision(ctx) << 6u;
    /* 本地pd_message_id是普通SOP发送编号的权威值；只有匹配的
       TxSuccessful到达后才递增。 */
    header |= (uint16_t)(ctx->pd_message_id & 0x07u)
              << C_TCPM_PD_HEADER_MESSAGE_ID_SHIFT;
    header |= (uint16_t)(num_data_objects & 0x07u) << 12u;
    if (!ctx->cc_result_sink) {
        header |= 0x0100u;
    }
    data_role_dfp = tcpm_pd_local_data_role_dfp(ctx);
    if (data_role_dfp) {
        header |= 0x0020u;
    }
    return header;
}

static uint16_t tcpm_pd_make_cable_header(const tcpm_context_t *ctx,
                                           uint8_t message_type,
                                           uint8_t num_data_objects)
{
    uint16_t header;

    /* SOP'报头中的B8是Cable Plug字段，B5为保留位，不是普通SOP的
       PowerRole/DataRole。报文由端口发往线缆插头时B8=0、B5=0；收到的线缆
       回复则应由线缆把B8置1。SOP'还拥有自己的MessageID序列。 */
    header = (uint16_t)(message_type & 0x1Fu);
    header |= (uint16_t)tcpm_pd_current_spec_revision(ctx) << 6u;
    header |= (uint16_t)(ctx->cable_tx_message_id & 0x07u)
              << C_TCPM_PD_HEADER_MESSAGE_ID_SHIFT;
    header |= (uint16_t)(num_data_objects & 0x07u) << 12u;
    return header;
}

uint8_t tcpm_pd_message_header_info(const tcpm_context_t *ctx)
{
    uint8_t message_header_info;
    bool data_role_dfp;

    if (ctx == NULL) {
        return C_TCPCI_MSG_HDR_SRC_DFP;
    }

    /* MESSAGE_HEADER_INFO不仅决定TCPC自动GoodCRC使用的Power/Data Role，也
       决定其SpecRevision。用位字段动态构造，PD2.0降级后不能继续写PD3.0
       固定常量0Dh/04h/0Ch/05h。 */
    message_header_info =
        (uint8_t)(tcpm_pd_current_spec_revision(ctx) << 1u);
    data_role_dfp = tcpm_pd_local_data_role_dfp(ctx);
    if (!ctx->cc_result_sink) {
        message_header_info |= C_TCPCI_MSG_HDR_POWER_SOURCE;
    }
    if (data_role_dfp) {
        message_header_info |= C_TCPCI_MSG_HDR_DATA_DFP;
    }
    return message_header_info;
}

static tcpm_status_t tcpm_pd_stage_and_transmit(uint8_t *packet,
                                                 uint8_t packet_len,
                                                 uint8_t transmit);

bool tcpm_pd_finish_partner_ams(tcpm_context_t *ctx)
{
    uint8_t role;
    if (ctx == NULL) { return false; }
    if (!ctx->partner_ams_rp_ng) { return true; }
    /* 已拔线或已变成Sink时不恢复旧Rp；后续CC流程拥有ROLE_CONTROL。 */
    if (ctx->attached && !ctx->cc_result_sink) {
        if (tcpc_read8(C_TCPCI_REG_ROLE_CONTROL, &role) != TCPM_OK) {
            return false;
        }
        /* 只恢复仍锁定为Rp的活动CC，绝不能把新的Rd/Open/DRP改回Source。 */
        if (((role & 0x40u) == 0u) &&
            (((role >> (ctx->cc_orientation_cc2 ? 2u : 0u)) & 3u) == 1u) &&
            ((role & 0x30u) == 0x10u) &&
            (tcpc_write8(C_TCPCI_REG_ROLE_CONTROL,
                         (uint8_t)((role & 0xCFu) | 0x20u)) != TCPM_OK)) {
            return false;
        }
    }
    ctx->partner_ams_rp_ng = false;
    return true;
}

static void tcpm_pd_abort_partner_discovery(tcpm_context_t *ctx)
{
    /* 可中断VDM被其它AMS抢占后不再盲目续发；不撤销已缓存的有效身份。
       尚未开始的查询也不取消，初始Request/PS_RDY之后仍应有机会启动。 */
    if ((ctx->partner_discovery_state > C_TCPM_PARTNER_DISCOVERY_IDLE) &&
        (ctx->partner_discovery_state < C_TCPM_PARTNER_DISCOVERY_DONE)) {
        ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_DONE;
    }
}

static bool tcpm_pd_partner_discovery_can_restart(const tcpm_context_t *ctx)
{
    /* Enter ACK以前尚未改变对端模式；被其它AMS或Soft Reset终止后，可以从
       当前发现命令重新开始。Enter成功后的Status/Configure不能盲目重放，
       仍由现有Safe/Exit恢复路径处理。 */
    return !ctx->altmode.entered &&
           ((ctx->altmode.stage == TCPM_ALT_IDENTITY) ||
            (ctx->altmode.stage == TCPM_ALT_SVIDS) ||
            (ctx->altmode.stage == TCPM_ALT_MODES) ||
            (ctx->altmode.stage == TCPM_ALT_CAPS_READY) ||
            (ctx->altmode.stage == TCPM_ALT_ENTER));
}

static void tcpm_pd_defer_partner_discovery(tcpm_context_t *ctx)
{
    if (tcpm_pd_partner_discovery_can_restart(ctx)) {
        ctx->partner_discovery_restart_pending = true;
    }
    tcpm_pd_abort_partner_discovery(ctx);
}

static void tcpm_pd_restart_deferred_partner_discovery(tcpm_context_t *ctx)
{
    if (!ctx->partner_discovery_restart_pending ||
        (ctx->state != C_TCPM_STATE_READY) ||
        (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) || ctx->tx_result_pending ||
        ctx->pr_swap_in_progress || ctx->dr_swap_request_sent ||
        ctx->dr_swap_accept_received || ctx->source_contract_pending) {
        return;
    }

    /* 旧VDM已经终止，绝不续等旧ACK；从当前安全阶段用新的MessageID重新
       执行SinkTx仲裁。新的提交次数和BUSY退避也从这里重新计算。 */
    ctx->partner_discovery_restart_pending = false;
    ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_IDLE;
    ctx->partner_discovery_attempt_count = 0u;
    ctx->partner_discovery_deadline_ms = ctx->now_ms;
}

static tcpm_status_t tcpm_pd_send_sop(tcpm_context_t *ctx,
                                      uint8_t message_type,
                                      const uint8_t *objects,
                                      uint8_t objects_size,
                                      uint8_t tx_kind)
{
    /* 普通SOP共用组帧及TX登记，按实际载荷长度发送；缓冲容量不能当发送长度。
       SOP'使用独立报头和MessageID，不走此入口。 */
    uint8_t packet[3u + sizeof(g_tcpm_pd_sink_pdos)];
    uint16_t header;
    tcpm_status_t status;

    header = tcpm_pd_make_header(ctx, message_type, objects_size / 4u);
    packet[0] = (uint8_t)(2u + objects_size);
    packet[1] = (uint8_t)header;
    packet[2] = (uint8_t)(header >> 8u);
    if (objects_size != 0u) {
        memcpy(&packet[3], objects, objects_size);
    }
    status = tcpm_pd_stage_and_transmit(
        packet, (uint8_t)(3u + objects_size), tcpm_pd_sop_transmit_value(ctx));
    if (status == TCPM_OK) {
        /* 51h及50h都成功才登记待发送结果；此处不能递增MessageID，
           仍须等待ALERT.TxSuccess确认匹配GoodCRC。 */
        if (tx_kind != C_TCPM_PD_TX_PARTNER_IDENTITY) {
            tcpm_pd_abort_partner_discovery(ctx);
        }
        ctx->pd_tx_kind = tx_kind;
        ctx->pd_tx_deadline_ms =
            ctx->now_ms + C_TCPM_PD_TX_RESULT_TIMEOUT_MS;
    }
    return status;
}

static bool tcpm_pd_decode_fixed_pdo(const uint8_t pdo[4],
                                     uint16_t *voltage_50mv,
                                     uint16_t *current_10ma)
{
    if ((pdo[3] & C_TCPM_PD_PDO_SUPPLY_TYPE_MASK) != 0u) {
        return false;
    }

    /* Fixed PDO的电压字段是B19..10，跨越小端字节B1的B7..2和B2的B3..0；
       电流字段是B9..0，跨越B0和B1的B1..0。显式拆位可避免把总线小端序
       误作MCU本地32位字节序。 */
    *voltage_50mv = (uint16_t)(pdo[1] >> 2u) |
                    ((uint16_t)(pdo[2] & 0x0Fu) << 6u);
    *current_10ma = (uint16_t)pdo[0] |
                    ((uint16_t)(pdo[1] & C_TCPM_PD_CURRENT_HIGH_MASK) << 8u);
    return *current_10ma != 0u;
}

static void tcpm_pd_store_rdo(uint8_t rdo[4], uint8_t object_position,
                              uint16_t current_10ma)
{
    uint32_t rdo_value;

    /* Fixed PDO的RDO同时给出Operating Current(B19..10)和Maximum Operating
       Current(B9..0)。本策略不请求超过Source PDO、未标记线缆3A或板级65W
       限制的电流，所以两个字段相同，CapabilityMismatch=0。例如20V位于
       PDO2且安全申请3A时，RDO为2004B12Ch。 */
    rdo_value = (uint32_t)(object_position & 0x0Fu) << 28u;
    rdo_value |= (uint32_t)current_10ma << 10u;
    rdo_value |= current_10ma;
    rdo[0] = (uint8_t)rdo_value;
    rdo[1] = (uint8_t)(rdo_value >> 8u);
    rdo[2] = (uint8_t)(rdo_value >> 16u);
    rdo[3] = (uint8_t)(rdo_value >> 24u);
}

static tcpm_status_t tcpm_pd_send_sink_request(tcpm_context_t *ctx,
                                                const uint8_t pdo[4],
                                                const uint8_t rdo[4],
                                                bool is_9v_upgrade)
{
    /* Request传入恰好4字节RDO，由公共入口生成7字节TCPCI写入事务；
       不允许把公共数组容量当成本次发送长度。 */
    uint16_t voltage_50mv;
    uint16_t source_current_10ma;
    tcpm_status_t status;

    if (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) {
        return TCPM_ERR_PARAM;
    }

    /* Request只能选择Fixed PDO。保存候选电压而非立即更新active电压：只有
       对端Accept并完成PS_RDY后，该PDO才成为实际生效的供电合同。 */
    if (!tcpm_pd_decode_fixed_pdo(pdo, &voltage_50mv,
                                  &source_current_10ma)) {
        return TCPM_ERR_PARAM;
    }

    /* Request的PDO/RDO候选必须在写51h前一起保存。对端Accept/PS_RDY会覆盖RX
       缓冲，此后提交显式合同只能依赖这份本地副本。 */
    memcpy(ctx->pending_pdo, pdo, sizeof(ctx->pending_pdo));
    memcpy(ctx->pending_rdo, rdo, sizeof(ctx->pending_rdo));
    ctx->pending_voltage_50mv = voltage_50mv;
    status = tcpm_pd_send_sop(ctx, C_TCPM_PD_MSG_REQUEST, rdo,
                              sizeof(ctx->pending_rdo), C_TCPM_PD_TX_REQUEST);
    if (status == TCPM_OK) {
        ctx->request_sent = true;
        ctx->sink_9v_request_in_progress = is_9v_upgrade;
    }
    return status;
}

static tcpm_status_t tcpm_pd_stage_and_transmit(uint8_t *packet,
                                                 uint8_t packet_len,
                                                 uint8_t transmit)
{
    tcpm_status_t status;

    /* 先写51h消息，再写50h发送；任一步失败均尝试DDh清除残留发送数据。
       DDh失败仍返回原始错误，由上层恢复。 */
    status = tcpm_i2c_write(C_TCPCI_REG_TX_BYTE_CNT, packet, packet_len);
    if (status == TCPM_OK) {
        status = tcpc_write8(C_TCPCI_REG_TRANSMIT, transmit);
    }
    if (status != TCPM_OK) {
        /* 两步写入共用一次失败清理；51h失败时绝不继续写50h。 */
        (void)tcpc_write8(C_TCPCI_REG_COMMAND,
                          C_TCPCI_CMD_RESET_TRANSMIT_BUFFER);
    }
    return status;
}

static bool tcpm_pd_source_vbus_is_still_ready(uint8_t power_status)
{
    const uint8_t ready_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT));

    /* 典型正常值1Ch同时包含B4=SourcingVbus、B3=检测已开启和B2=VbusPresent。
       三位必须全部为1，残余外部VBUS不能冒充本端供电正常；VCONN等其它位
       允许独立变化，所以不能使用power_status == 0x1C这样的整字节比较。 */
    return (power_status & ready_mask) == ready_mask;
}

static bool tcpm_pd_role_power_is_ready(const tcpm_context_t *ctx)
{
    /* 合同参数必须有效；Sink检查power_available，Source检查缓存VBUS状态。
       仅读RAM，不发I²C，不能把Sink专用许可用于Source。 */
    return ctx->power_capability_valid &&
           (ctx->cc_result_sink ? ctx->power_available :
            tcpm_pd_source_vbus_is_still_ready(ctx->power_status));
}

__attribute__((noinline))
static bool tcpm_pd_dfp_connection_ready(const tcpm_context_t *ctx)
{
    /* USB开通、VCONN请求/重试和线缆查询共用的最小前提：已连接、DFP、
       显式合同且当前电源角色对应的供电确认有效。这里不包含各业务特有的
       VCONN、故障、在途消息和截止时间条件，它们仍由原调用点逐项检查。 */
    return ctx->attached && ctx->cc_connected &&
           ctx->pd_data_role_initialized && ctx->pd_data_role_dfp &&
           (ctx->pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT) &&
           tcpm_pd_role_power_is_ready(ctx);
}

static void tcpm_pd_retry_partner_discovery(tcpm_context_t *ctx)
{
    /* 总提交上限包含首次发送；失败/BUSY均退避50ms，绝不满速重发。 */
    ctx->partner_discovery_state =
        ctx->partner_discovery_attempt_count < C_TCPM_PARTNER_DISCOVERY_MAX_ATTEMPTS
        ? C_TCPM_PARTNER_DISCOVERY_RETRY : C_TCPM_PARTNER_DISCOVERY_DONE;
    ctx->partner_discovery_deadline_ms = ctx->now_ms + C_TCPM_VDM_BUSY_RETRY_MS;
    if (ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_DONE) {
        tcpm_altmode_failed(ctx);
    }
}

/* 只读门控，不消费告警；调用方仍负责各自的角色、合同与仲裁条件。 */
static __attribute__((noinline)) bool tcpm_pd_tx_idle(const tcpm_context_t *ctx)
{
    return (ctx->pd_tx_kind == C_TCPM_PD_TX_NONE) &&
           !ctx->alert_pending && !ctx->rx_pending &&
           !ctx->tx_result_pending && !tcpm_alert_line_is_asserted();
}

static bool tcpm_pd_session_is_pd3(const tcpm_context_t *ctx);

static bool tcpm_pd_partner_discovery_step(tcpm_context_t *ctx)
{
#if C_TCPM_ALT_MODE_ENABLE
    uint8_t vdm[8] = {1u, 0x80u, 0u, 0xFFu};
    uint8_t cc_or_role, vdm_size;

    if (tcpm_altmode_begin_discovery(ctx)) return true;
    if (ctx->altmode.mux_owned &&
        (ctx->altmode.stage == TCPM_ALT_CONFIGURE ||
         ctx->altmode.stage == TCPM_ALT_CONFIGURE_USB ||
         ctx->altmode.stage == TCPM_ALT_EXIT) &&
        !tcpm_deadline_expired(ctx->now_ms, ctx->altmode.safe_deadline_ms)) return true;
    if (ctx->partner_discovery_state >= C_TCPM_PARTNER_DISCOVERY_DONE) {
        return false;
    }
    if (ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_RESPONSE) {
        if (tcpm_deadline_expired(ctx->now_ms, ctx->partner_discovery_deadline_ms)) {
            /* 发现失败保留USB；Enter/Configure结果不确定时必须先安全退出。 */
            tcpm_altmode_failed(ctx);
        }
        return true;
    }
    if ((ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_TX) ||
        ((ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_RETRY) &&
         !tcpm_deadline_expired(ctx->now_ms, ctx->partner_discovery_deadline_ms))) {
        return true;
    }
    /* 最低优先级AMS：先完成线缆查询，再确认当前普通SOP合同、DFP和电源。
       VCONN取得失败仍可查询普通SOP伙伴，不能把VCONN强加为SOP必要条件。
       先查缓存条件，再读取ROLE/锁定CC完成仲裁；Alert#低时不覆盖已有消息。 */
    if (!tcpm_pd_dfp_connection_ready(ctx) ||
        (!ctx->usb_data_path_enabled && !ctx->altmode.mux_owned) ||
        (ctx->fault_status != 0u) || ctx->pr_swap_in_progress ||
        ctx->dr_swap_request_sent || ctx->dr_swap_accept_received ||
        ctx->source_contract_pending ||
        (ctx->cable_discovery_state != C_TCPM_CABLE_DISCOVERY_COMPLETE) ||
        !tcpm_pd_tx_idle(ctx)) {
        tcpm_pd_abort_partner_discovery(ctx);
        return false;
    }
    /* PD3：Source先置SinkTxNG并非阻塞等待18ms；Sink每次发送前确认
       锁定CC仍为SinkTxOK(3A)。PD2不使用这一Rp仲裁机制。 */
    if (tcpm_pd_session_is_pd3(ctx)) {
        if (ctx->cc_result_sink) {
            if (tcpc_read8(C_TCPCI_REG_CC_STATUS, &cc_or_role) != TCPM_OK) {
                tcpm_enter_i2c_error(ctx);
                return true;
            }
            if (((cc_or_role & 0x30u) != 0x10u) ||
                (((cc_or_role >> (ctx->cc_orientation_cc2 ? 2u : 0u)) & 3u) != 3u)) {
                /* 不满速轮询CC；100ms后再检查，CC/Fault等告警始终优先。 */
                ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_RETRY;
                ctx->partner_discovery_deadline_ms = ctx->now_ms + 100u;
                return true;
            }
        } else if (!ctx->partner_ams_rp_ng) {
            if (tcpc_read8(C_TCPCI_REG_ROLE_CONTROL, &cc_or_role) != TCPM_OK) {
                tcpm_enter_i2c_error(ctx);
                return true;
            }
            if (((cc_or_role & 0x40u) != 0u) ||
                (((cc_or_role >> (ctx->cc_orientation_cc2 ? 2u : 0u)) & 3u) != 1u)) {
                tcpm_pd_abort_partner_discovery(ctx);
                ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_DONE;
                return true;
            }
            /* 写超时可能已生效，先保留恢复责任，不假定TCPC没有收到。 */
            ctx->partner_ams_rp_ng = true;
            if (tcpc_write8(C_TCPCI_REG_ROLE_CONTROL,
                            (uint8_t)((cc_or_role & 0xCFu) | 0x10u)) != TCPM_OK) {
                tcpm_enter_i2c_error(ctx);
                return true;
            }
            ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX;
            ctx->partner_discovery_deadline_ms = ctx->now_ms + C_TCPM_PARTNER_SINK_TX_MS;
            return true;
        } else if (!tcpm_deadline_expired(ctx->now_ms,
                                          ctx->partner_discovery_deadline_ms)) {
            return true;
        }
        /* CC/ROLE事务期间若出现新告警，先服务它，不能直接覆盖TX缓冲。 */
        if (tcpm_alert_line_is_asserted()) { ctx->alert_pending = true; return true; }
    }
    /* 初始Identity用FF00/OPOS0，后续命令由Alt模块填入对应SVID/Mode序号。
       外层Header始终由统一SOP发送器填入真实角色、PD版本和MessageID。 */
    if (tcpm_pd_session_is_pd3(ctx)) { vdm[1] = 0xA0u; }
    vdm_size = tcpm_altmode_discovery_header(ctx, vdm);
    if (tcpm_pd_send_sop(ctx, C_TCPM_PD_MSG_VENDOR_DEFINED, vdm, vdm_size,
                         C_TCPM_PD_TX_PARTNER_IDENTITY) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
    } else {
        ++ctx->partner_discovery_attempt_count;
        ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_WAIT_TX;
    }
    return true;
#else
    /* 不改Rp、不发送VDM；恢复总开关即可重新编译原发现流程。 */
    (void)ctx;
    return false;
#endif
}

static bool tcpm_pd_cable_discovery_conditions_valid(
    const tcpm_context_t *ctx)
{
    bool source_startup;
    const uint8_t vconn_present =
        (uint8_t)(1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT);

    source_startup =
        ctx->state == C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY;

    /* Discover Identity只能作为Ready中的一条可中断AMS启动。VCONN的软件角色
       和TCPC的VCONNPresent硬件快照必须同时成立；仅设置EnableVCONN但电压
       尚未真正建立时，绝不能让TCPC在无供电的线缆插头上发送SOP'。
       初次Source启动是唯一允许在显式合同前查询SOP'的路径；它只访问线缆，
       不提前运行对端Identity/SVID/DP等普通SOP Alt Mode流程。 */
    return (source_startup || (C_TCPM_ALT_MODE_ENABLE != 0u)) &&
           ((source_startup && ctx->attached && ctx->cc_connected &&
             !ctx->cc_result_sink && ctx->pd_data_role_initialized &&
             ctx->pd_data_role_dfp) ||
            (!source_startup && (ctx->state == C_TCPM_STATE_READY) &&
             tcpm_pd_dfp_connection_ready(ctx))) &&
           ctx->vconn_source &&
           ((ctx->power_status & vconn_present) != 0u) &&
           tcpm_deadline_expired(ctx->now_ms,
                                 ctx->vconn_stable_deadline_ms) &&
           !ctx->pr_swap_in_progress && !ctx->dr_swap_request_sent &&
           !ctx->dr_swap_accept_received &&
           tcpm_pd_tx_idle(ctx);
}

static void tcpm_pd_finish_cable_discovery(tcpm_context_t *ctx,
                                            bool identity_valid)
{
    ctx->cable_discovery_state = C_TCPM_CABLE_DISCOVERY_COMPLETE;
    ctx->cable_identity_valid = identity_valid;
    ctx->cable_discovery_deadline_ms = ctx->now_ms;
    if (!identity_valid) {
        /* NAK或完全无响应表示本连接不能依赖电子标记能力。所有身份摘要一起
           清零，后续电源策略继续执行既有3A边界，不关闭VBUS、不发送Hard Reset。 */
        memset(ctx->cable_identity_vdo, 0, sizeof(ctx->cable_identity_vdo));
        ctx->cable_product_type = C_TCPM_CABLE_PRODUCT_UNDEFINED;
        ctx->cable_current_capability = 0u;
        ctx->cable_usb_speed = 0u;
        ctx->cable_vconn_required = false;
        ctx->cable_vbus_through = false;
        ctx->cable_sop_double_prime_present = false;
    }
}

static void tcpm_pd_schedule_cable_discovery_retry(tcpm_context_t *ctx,
                                                    uint16_t delay_ms)
{
    uint8_t max_attempts;

    /* 首包Source_Capabilities不能被20次策略重试阻塞。启动期只提交一次策略
       请求（TCPC内部仍按PD版本自动重试）；合同后的普通发现保留原上限。 */
    max_attempts =
        (ctx->state == C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY)
            ? 1u
            : (ctx->altmode.cable_reset_required
                   ? 3u
                   : C_TCPM_CABLE_DISCOVERY_MAX_ATTEMPTS);
    if (ctx->cable_discovery_attempt_count >= max_attempts) {
        tcpm_pd_finish_cable_discovery(ctx, false);
        return;
    }

    /* 不在TX/RX处理函数中立即重写51h/50h。回到前台等待调用者指定的规范
       间隔，期间Alert、角色交换、故障和断开仍由原状态机优先处理。 */
    ctx->cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_RETRY;
    ctx->cable_discovery_deadline_ms =
        ctx->now_ms + (uint32_t)delay_ms;
}

static tcpm_status_t tcpm_pd_send_cable_discover_identity(
    tcpm_context_t *ctx)
{
    uint8_t receive_detect;
    uint8_t new_receive_detect;
    uint8_t packet[7];
    uint8_t packet_size = sizeof(packet);
    uint16_t header;
    tcpm_status_t status;

    if (!tcpm_pd_cable_discovery_conditions_valid(ctx)) {
        return TCPM_ERR_BUSY;
    }

    /* RECEIVE_DETECT是独立8位寄存器，必须先读后改：保留TCPC支持的其它SOP*
       接收位，同时强制保持普通SOP、SOP'和Hard Reset，且清除普通运行期不应
       留下的MessageDisableDisconnect。若23h已经生效则省略重复写。 */
    status = tcpc_read8(C_TCPCI_REG_RECEIVE_DETECT, &receive_detect);
    if (status != TCPM_OK) {
        return status;
    }
    new_receive_detect =
        (uint8_t)((receive_detect |
                   C_TCPCI_RECEIVE_DETECT_SOP_PRIME_HARD_RESET) &
                  (uint8_t)~(1u <<
                      C_TCPCI_RECEIVE_DETECT_MESSAGE_DISABLE_DISCONNECT_BIT));
    if (new_receive_detect != receive_detect) {
        status = tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT,
                             new_receive_detect);
        if (status != TCPM_OK) {
            return status;
        }
    }

    /* Discover Identity使用USB-IF SVID FF00h和Structured VDM 2.0：
       32位VDM Header=FF00A001h，小端字节为01 A0 00 FF。
       TX_BYTE_CNT=06h表示其后正好是2字节PD Header和1个Data Object。 */
    header = tcpm_pd_make_cable_header(
        ctx, C_TCPM_PD_MSG_VENDOR_DEFINED, 1u);
    packet[0] = 6u;
    packet[1] = (uint8_t)header;
    packet[2] = (uint8_t)(header >> 8u);
    packet[3] = 0x01u;
    packet[4] = 0xA0u;
    packet[5] = 0x00u;
    packet[6] = 0xFFu;

    if (ctx->altmode.cable_reset_required) {
        /* VCONN_Swap完成后先向SOP'发Soft_Reset，而非直接假设线缆编号为0。
           与普通SOP Soft Reset完全独立，不撤销供电合同、DP模式或SOP编号。 */
        header = tcpm_pd_make_cable_header(ctx, C_TCPM_PD_MSG_SOFT_RESET, 0u);
        packet[0] = 2u; packet[1] = (uint8_t)header; packet[2] = (uint8_t)(header >> 8u);
        packet_size = 3u;
    }

    status = tcpm_pd_stage_and_transmit(
        packet, packet_size,
        tcpm_pd_sop_prime_transmit_value(ctx));
    if (status == TCPM_OK) {
        if (ctx->cable_discovery_attempt_count < 0xFFu) {
            ++ctx->cable_discovery_attempt_count;
        }
        ctx->cable_discovery_state = C_TCPM_CABLE_DISCOVERY_WAIT_TX;
        ctx->pd_tx_kind = C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY;
        ctx->pd_tx_deadline_ms =
            ctx->now_ms + C_TCPM_PD_TX_RESULT_TIMEOUT_MS;
    }
    return status;
}

static bool tcpm_pd_cable_discovery_step(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    if (ctx->cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE) {
        return false;
    }
    if ((ctx->cable_discovery_state == C_TCPM_CABLE_DISCOVERY_WAIT_TX) ||
        (ctx->cable_discovery_state ==
         C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE)) {
        if ((ctx->cable_discovery_state ==
             C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE) &&
            tcpm_deadline_expired(ctx->now_ms,
                                  ctx->cable_discovery_deadline_ms)) {
            /* 已获得GoodCRC却在VDMResponseTimer内没有ACK/NAK/BUSY时，本次
               DPM查询结束为“无有效身份”。这不同于无GoodCRC，不套用20次
               DiscoverIdentityTimer重发，也不触发普通SOP Soft/Hard Reset。 */
            tcpm_pd_finish_cable_discovery(ctx, false);
            return true;
        }
        return false;
    }
    if ((ctx->cable_discovery_state == C_TCPM_CABLE_DISCOVERY_WAIT_RETRY) &&
        !tcpm_deadline_expired(ctx->now_ms,
                               ctx->cable_discovery_deadline_ms)) {
        return false;
    }
    if (!tcpm_pd_cable_discovery_conditions_valid(ctx)) {
        return false;
    }

    status = tcpm_pd_send_cable_discover_identity(ctx);
    if ((status != TCPM_OK) && (status != TCPM_ERR_BUSY)) {
        /* I2C故障仍交由既有10ms恢复机制；不能把它误判成线缆NAK。 */
        tcpm_enter_i2c_error(ctx);
        return true;
    }
    return status == TCPM_OK;
}

bool tcpm_pd_begin_source_startup_cable_discovery(tcpm_context_t *ctx)
{
    const uint8_t vconn_present =
        (uint8_t)(1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT);

    if ((ctx == NULL) || !ctx->attached || !ctx->cc_connected ||
        ctx->cc_result_sink || !ctx->vconn_source ||
        ((ctx->power_status & vconn_present) == 0u) ||
        !ctx->device_cap1_decoded.encoding_valid ||
        !ctx->device_cap1_decoded.source_vconn) {
        return false;
    }

    /* Type-C层已根据Ra开启了非活动CC对应的MT9700；这里只初始化SOP'协议
       子状态。实际发送仍由前台等待vconn_stable_deadline_ms到期后执行。 */
    ctx->cable_tx_message_id = 0u;
    ctx->cable_rx_last_message_id = 0u;
    ctx->cable_rx_last_message_id_valid = false;
    ctx->cable_discovery_attempt_count = 0u;
    ctx->cable_busy_count = 0u;
    ctx->cable_identity_valid = false;
    ctx->altmode.cable_reset_required = false;
    ctx->cable_discovery_state = C_TCPM_CABLE_DISCOVERY_IDLE;
    ctx->cable_discovery_deadline_ms = ctx->now_ms;
    ctx->state = C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY;
    return true;
}

static tcpm_status_t tcpm_pd_send_hard_reset(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    /* 对端收到Hard Reset就可能降压，必须在发送前撤销旧合同的报警窗口。
       只停报警并恢复断开门限，不关闭VCONN，也不代替既有电源恢复时序。 */
    if (!tcpm_vbus_protection_reset(ctx)) {
        return TCPM_ERR_BUS;
    }

    /* Hard Reset 不使用 TX_BYTE_CNT 发送缓冲区；向 TRANSMIT 写 SOPType=101b 即可。
       仍记录专用 tx_kind，随后由 TxSuccess/TxFailed 告警统一转入恢复流程，不能
       把 Hard Reset 当成普通 SOP 数据消息递增 MessageID。 */
    status = tcpc_write8(C_TCPCI_REG_TRANSMIT, C_TCPCI_TRANSMIT_HARD_RESET);
    if (status == TCPM_OK) {
        ctx->pd_tx_kind = C_TCPM_PD_TX_HARD_RESET;
        /* 写入 TRANSMIT 成功只表示 TCPC 接受了请求；必须等 ALERT.TxSuccess 或
           ALERT.TxFailed 确认物理发送结果。若 TCPC 固件异常而永不回报，截止时间
           会在 PROTOCOL_ERROR 状态中触发完整重新初始化，避免永久卡住。 */
        ctx->hard_reset_tx_deadline_ms =
            ctx->now_ms + C_TCPM_HARD_RESET_TX_TIMEOUT_MS;
    }
    return status;
}

static tcpm_status_t tcpm_pd_send_source_caps_5v_as(
    tcpm_context_t *ctx, uint8_t tx_kind)
{
    /* Source 分支公布固定5 V/3 A能力。初次附着时Header=11A1h、
       MessageID=0；Soft Reset 或 Get_Source_Cap 后使用当前动态 MessageID。
       PDO=2601912Ch 与Type-C端口的Rp 3A声明一致；对端仍可请求较小电流，
       但Request中的工作/最大电流不得超过本PDO公布的3A上限。 */
    /* 前一个I2C写事务把ByteCount、PD Header和4字节PDO连续写入51h。
       默认PD3.0随后写TRANSMIT=20h；若本连接已降级为PD2.0则写30h。
       两种值的B2..0都为000b，均表示普通SOP。 */
    return tcpm_pd_send_sop(ctx, C_TCPM_PD_MSG_SOURCE_CAP,
                            g_tcpm_pd_source_pdo_5v_3a,
                            sizeof(g_tcpm_pd_source_pdo_5v_3a), tx_kind);
}

tcpm_status_t tcpm_pd_send_source_caps_5v(tcpm_context_t *ctx)
{
    /* 正常 Source 建链仍使用原发送种类，发送成功后进入等待 Request。 */
    return tcpm_pd_send_source_caps_5v_as(ctx, C_TCPM_PD_TX_SOURCE_CAP);
}

static tcpm_status_t tcpm_pd_reply_source_capabilities_as_sink(
    tcpm_context_t *ctx)
{
    /* Get_Source_Cap 询问的是本端“若成为 Source 时能提供什么”，不会改变
       当前 Power Role。当前为 Sink 时仍可回复本机的固定 5V/3A Source PDO；
       独立 TX 种类保证 TxSuccess 后回到 PE_SNK_Ready，不进入等待 Request。 */
    return tcpm_pd_send_source_caps_5v_as(
        ctx, C_TCPM_PD_TX_SOURCE_CAP_RESPONSE);
}

static tcpm_status_t tcpm_pd_send_control(tcpm_context_t *ctx,
                                          uint8_t message_type,
                                          uint8_t tx_kind)
{
    /* Accept、Reject、PS_RDY和Soft_Reset Accept都是普通SOP消息；重试次数
       必须跟随当前协商版本，不能在降级到PD2.0后仍固定写20h。 */
    return tcpm_pd_send_sop(ctx, message_type, NULL, 0u, tx_kind);
}

static bool tcpm_pd_active_vconn_swap_conditions_valid(
    const tcpm_context_t *ctx)
{
    /* 主动取得VCONN只为后续SOP'线缆发现服务。它允许从首次READY或独立的
       重试等待状态提交，但必须始终保持：本端已经是DFP、普通SOP显式合同
       有效、TCPC能够提供VCONN，且当前没有任何待处理事件或其它AMS。 */
    /* Alt Mode关闭或临时强制拒绝交换时，均不主动请求VCONN。 */
    return (C_TCPM_ALT_MODE_ENABLE != 0u) &&
           (C_TCPM_VCONN_SWAP_FORCE_REJECT == 0u) &&
           ((ctx->state == C_TCPM_STATE_READY) ||
            (ctx->state == C_TCPM_STATE_WAIT_VCONN_SWAP_RETRY)) &&
           tcpm_pd_dfp_connection_ready(ctx) &&
           !ctx->vconn_source &&
           ctx->device_cap1_decoded.encoding_valid &&
           ctx->device_cap1_decoded.source_vconn &&
           (ctx->fault_status == 0u) && !ctx->pr_swap_in_progress &&
           !ctx->dr_swap_request_sent && !ctx->vconn_swap_retry_blocked &&
           (ctx->vconn_swap_attempt_count <
            C_TCPM_VCONN_SWAP_MAX_ATTEMPTS) &&
           (ctx->cable_discovery_state !=
            C_TCPM_CABLE_DISCOVERY_COMPLETE) &&
           tcpm_pd_tx_idle(ctx);
}

static tcpm_status_t tcpm_pd_send_active_vconn_swap(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    if (!tcpm_pd_active_vconn_swap_conditions_valid(ctx)) {
        return TCPM_ERR_BUSY;
    }

    /* VCONN_Swap是没有Data Object的普通SOP控制消息。Header必须继续使用
       当前真实Power/Data Role、协商后的PD版本和普通SOP MessageID；发送
       Request本身绝不能提前改变POWER_CONTROL或vconn_source。 */
    status = tcpm_pd_send_control(ctx, C_TCPM_PD_MSG_VCONN_SWAP,
                                  C_TCPM_PD_TX_VCONN_SWAP_REQUEST);
    if (status == TCPM_OK) {
        ++ctx->vconn_swap_attempt_count;
        ctx->vconn_swap_request_sent = true;
        ctx->state = C_TCPM_STATE_WAIT_VCONN_SWAP_REQUEST_TX;
    }
    return status;
}

static void tcpm_pd_stop_active_vconn_swap_for_connection(
    tcpm_context_t *ctx)
{
    /* Reject、Not_Supported或次数用尽只表示本连接无法取得VCONN。
       保留既有Power/Data Role、显式合同和VBUS路径；把线缆发现结束为无效，
       防止READY每轮重新触发VCONN_Swap。物理Detach/协议复位会清除这些字段。 */
    ctx->vconn_swap_request_sent = false;
    ctx->vconn_swap_retry_blocked = true;
    ctx->vconn_swap_deadline_ms = ctx->now_ms;
    tcpm_pd_finish_cable_discovery(ctx, false);
    ctx->state = C_TCPM_STATE_READY;
}

static void tcpm_pd_schedule_active_vconn_swap_retry(tcpm_context_t *ctx)
{
    ctx->vconn_swap_request_sent = false;
    if (ctx->vconn_swap_attempt_count >=
        C_TCPM_VCONN_SWAP_MAX_ATTEMPTS) {
        tcpm_pd_stop_active_vconn_swap_for_connection(ctx);
        return;
    }

    /* 所有可重试结果统一等待100ms。这样TxFailed、TxDiscarded、Wait或响应
       超时都不会在当前RX/TX回调中立即重写51h/50h，主循环仍可优先处理
       Alert#、CC断开、Fault、Hard Reset及其它高优先级协议事件。 */
    ctx->vconn_swap_deadline_ms =
        ctx->now_ms + C_TCPM_VCONN_SWAP_RETRY_MS;
    ctx->state = C_TCPM_STATE_WAIT_VCONN_SWAP_RETRY;
}

__attribute__((noinline))
static bool tcpm_pd_dr_swap_connection_valid(const tcpm_context_t *ctx)
{
    /* 首次发起、重试、公开发送入口共用完全相同的连接前提。
       这里只读上下文，不读I2C、不改变状态；次数、截止点和在途事件仍各自检查。
       特别保留UFP且USB未开放、对端USB/DRD及Sink电源许可，不能为省空间删减。 */
    return ctx->attached && ctx->cc_connected && ctx->cc_result_sink &&
           ctx->pd_data_role_initialized && !ctx->pd_data_role_dfp &&
           (ctx->pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT) &&
           ctx->power_capability_valid && ctx->power_available &&
           ctx->partner_usb_comm && ctx->partner_drd &&
           !ctx->usb_data_path_enabled && !ctx->pr_swap_in_progress;
}

tcpm_status_t tcpm_pd_send_dr_swap(tcpm_context_t *ctx)
{
    uint16_t pending_alert;
    tcpm_status_t status;

    if (ctx == NULL) {
        return TCPM_ERR_PARAM;
    }

    /* 仅允许稳定Sink/UFP在显式合同及供电确认后主动请求DR_Swap。
       未处理告警、在途TX和其它AMS优先；UFP期间数据通路保持关闭。 */
    if (((ctx->state != C_TCPM_STATE_READY) &&
         (ctx->state != C_TCPM_STATE_WAIT_DR_SWAP_RETRY)) ||
        !tcpm_pd_dr_swap_connection_valid(ctx) || ctx->dr_swap_retry_blocked ||
        (ctx->dr_swap_attempt_count >= C_TCPM_DR_SWAP_MAX_ATTEMPTS)) {
        return TCPM_ERR_BUSY;
    }

    /* 本地已经锁存的 ALERT/RX/TX 任务或尚未获得最终结果的发送必须先处理，
       不允许用新的 DR_Swap 覆盖 TCPC 发送缓冲区。 */
    if (ctx->alert_pending || ctx->rx_pending || ctx->tx_result_pending ||
        (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE)) {
        return TCPM_ERR_BUSY;
    }

    /* 即使 PB2 当前为高，也按项目要求在 TRANSMIT 前主动读取一次 ALERT(10h)。
       只要快照非零，就重新锁存前台告警任务并退出；下一轮必须先读取 30h、
       清 ReceiveSOP，或消费并清除上一条消息的 TX 结果。这里不直接 W1C，
       因为每一位都必须由原有告警分发流程先读取对应详细寄存器。 */
    status = tcpc_read16(C_TCPCI_REG_ALERT, &pending_alert);
    if (status != TCPM_OK) {
        return status;
    }
    if ((pending_alert != 0u) || tcpm_alert_line_is_asserted()) {
        ctx->alert_pending = true;
        return TCPM_ERR_BUSY;
    }

    /* 按当前角色、会话版本及MessageID生成DR_Swap；PD3.0、ID=0的头为0089h。
       成功写51h/50h后登记请求，但必须等TxSuccess才递增ID。 */
    status = tcpm_pd_send_control(ctx, C_TCPM_PD_MSG_DR_SWAP,
                                  C_TCPM_PD_TX_DR_SWAP);
    if (status == TCPM_OK) {
        /* 一次“主动请求”以51h和50h均被TCPC接受为计数点。TCPC内部的初发和
           两次RetryCounter硬件重试仍属于同一次策略尝试，不能重复计数。 */
        ++ctx->dr_swap_attempt_count;
        ctx->dr_swap_request_sent = true;
        ctx->dr_swap_response_received = false;
        ctx->dr_swap_accept_received = false;
        /* 在最终TxSuccessful和合法Accept完成之前，数据角色和
           MESSAGE_HEADER_INFO均保持Sink/UFP=04h，USB数据通路继续关闭。 */
        ctx->usb_data_path_enabled = false;
        /* 重试状态提交成功后回到READY等待TX告警；pd_tx_kind非NONE会阻止
           任何新消息覆盖当前发送，快速0044h响应仍可沿用既有识别条件。 */
        ctx->state = C_TCPM_STATE_READY;
    }
    return status;
}

static tcpm_status_t tcpm_pd_send_sink_capabilities(tcpm_context_t *ctx,
                                                     bool is_discard_retry)
{
    if (!is_discard_retry) {
        /* 新的 Get_Sink_Cap 是新的策略请求，可以再次拥有一次TxDiscarded重发
           机会；不能沿用上一条回复已经用尽的次数。 */
        ctx->sink_cap_discard_retry_used = false;
        ctx->sink_cap_reply_invalidated = false;
    }
    /* Get_Sink_Cap的回复是带5个Sink PDO的普通数据消息。Header中的PowerRole/
       DataRole必须反映发送瞬间的真实角色，因此不能硬编码为Source。Byte Count
       不含自身：2字节Header+20字节PDO=22，即总线写51h的数据为16h开始。 */
    return tcpm_pd_send_sop(ctx, C_TCPM_PD_MSG_SINK_CAP,
                            g_tcpm_pd_sink_pdos, sizeof(g_tcpm_pd_sink_pdos),
                            C_TCPM_PD_TX_SINK_CAP);
}

tcpm_status_t tcpm_pd_send_source_ps_rdy(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    if (ctx == NULL) {
        return TCPM_ERR_PARAM;
    }
    /* PS_RDY 使用当前 Source SOP 发送 MessageID。正常首次协商时该值为 2，
       Soft Reset 后可能是其他值，因此不能再硬编码检查“必须等于 2”。
       TRANSMIT 成功仅表示消息交给 TCPC，合同仍须等待 TxSuccess。 */
    status = tcpm_pd_send_control(ctx, C_TCPM_PD_MSG_PS_RDY,
                                  C_TCPM_PD_TX_SOURCE_PS_RDY);
    if (status == TCPM_OK) {
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_SOURCE_PS_RDY_SENT;
        ctx->state = C_TCPM_STATE_WAIT_SOURCE_PS_RDY_TX;
    }
    return status;
}

static void tcpm_pd_clear_source_request(tcpm_context_t *ctx)
{
    ctx->source_contract_pending = false;
    ctx->source_accept_sent = false;
    ctx->source_accept_confirmed = false;
    ctx->selected_pdo = 0u;
    ctx->source_request_current_10ma = 0u;
    ctx->source_request_max_current_10ma = 0u;
    memset(ctx->pending_rdo, 0, sizeof(ctx->pending_rdo));
}

static bool tcpm_pd_source_rdo_is_valid(const tcpm_context_t *ctx)
{
    uint16_t advertised_current_10ma;
    uint8_t supply_type;

    if (!ctx->source_contract_pending ||
        (ctx->advertised_pdo_count == 0u) ||
        (ctx->selected_pdo == 0u) ||
        (ctx->selected_pdo > ctx->advertised_pdo_count) ||
        (ctx->selected_pdo != 1u)) {
        return false;
    }

    /* 仅接受已公布5V/3A的PDO1；检查RDO对象位置、电流、GiveBack及保留位。
       非法RDO走Reject，不提交供电合同。 */
    supply_type = (uint8_t)(ctx->advertised_pdo[3] &
                            C_TCPM_PD_PDO_SUPPLY_TYPE_MASK);
    if ((supply_type != 0u) &&
        (supply_type != C_TCPM_PD_PDO_SUPPLY_TYPE_VARIABLE)) {
        return false;
    }
    if (((ctx->pending_rdo[3] & 0x08u) != 0u) ||
        ((ctx->pending_rdo[2] & 0x30u) != 0u) ||
        (ctx->source_request_current_10ma == 0u)) {
        return false;
    }

    advertised_current_10ma =
        (uint16_t)ctx->advertised_pdo[0] |
        ((uint16_t)(ctx->advertised_pdo[1] &
                    C_TCPM_PD_CURRENT_HIGH_MASK) << 8u);
    if ((ctx->source_request_current_10ma > advertised_current_10ma) ||
        (ctx->source_request_max_current_10ma <
         ctx->source_request_current_10ma)) {
        return false;
    }
    if (((ctx->pending_rdo[3] & 0x04u) == 0u) &&
        (ctx->source_request_max_current_10ma > advertised_current_10ma)) {
        return false;
    }
    return true;
}

static void tcpm_pd_answer_source_request(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    if (tcpm_pd_source_rdo_is_valid(ctx)) {
        status = tcpm_pd_send_control(ctx, C_TCPM_PD_MSG_ACCEPT,
                                      C_TCPM_PD_TX_ACCEPT);
        if (status == TCPM_OK) {
            ctx->source_accept_sent = true;
        } else {
            /* 候选Request保留给安全恢复，禁止READY每轮立即重发Accept。 */
            tcpm_enter_i2c_error(ctx);
        }
        return;
    }

    /* 非法RDO回复Reject；I2C失败由统一10ms退避恢复，不能原地重发。 */
    ctx->source_accept_sent = false;
    ctx->source_accept_confirmed = false;
    status = tcpm_pd_send_control(ctx, C_TCPM_PD_MSG_REJECT,
                                  C_TCPM_PD_TX_REJECT);
    if (status == TCPM_OK) {
        ctx->source_contract_pending = false;
    } else {
        tcpm_enter_i2c_error(ctx);
    }
}

static bool tcpm_pd_consume_receive_alert(tcpm_context_t *ctx)
{
    const uint16_t receive_mask =
        (uint16_t)(C_TCPCI_ALERT_RECEIVE_SOP |
                   C_TCPCI_ALERT_RX_BUFFER_OVERFLOW);
    uint16_t clear_mask;
    uint16_t deferred_tx_mask;

    /* 完整保存RX后才W1C本快照接收/溢出位；同时存在TX结果时合并清除。
       W1C失败不得重复推进策略，也不能丢失待处理事件。 */
    clear_mask = ctx->alert & receive_mask;
    if (clear_mask == 0u) {
        /* rx_pending 只能由 ReceiveSOP 产生；该兜底用于主机测试或异常快照，
           仍只确认 B2，不凭空清除 B10。 */
        clear_mask = C_TCPCI_ALERT_RECEIVE_SOP;
    }

    /* 任意“ReceiveSOP+TX结果”组合告警都必须在完整读取 RECEIVE_BUFFER 后
       一次性 W1C。Task 5 已把实际 TX 位保存到 tx_status，但故意没有提前
       清除。只有 ctx->alert 仍证明这些位属于同一 ALERT 快照时才合入
       clear_mask，不能凭软件旧标志清后来产生的新告警。 */
    deferred_tx_mask = 0u;
    if (ctx->tx_result_pending) {
        deferred_tx_mask =
            ctx->alert & (uint16_t)ctx->tx_status & C_TCPCI_ALERT_TX_EVENTS;
        clear_mask |= deferred_tx_mask;
    }
    if (tcpc_alert_w1c(clear_mask) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return false;
    }
    ctx->alert &= (uint16_t)~clear_mask;
    ctx->rx_pending = false;
    return true;
}

static void tcpm_pd_apply_pending_sink_contract(tcpm_context_t *ctx)
{
    uint16_t voltage_50mv;
    uint16_t current_10ma;
    uint16_t requested_current_10ma;

    /* 初始5V合同和延迟20V合同共用本提交点。必须从pending_pdo解码实际电压，
       不能固定写成5V或20V，否则READY可能误判目标并重复申请。 */
    if (tcpm_pd_decode_fixed_pdo(ctx->pending_pdo, &voltage_50mv,
                                 &current_10ma)) {
        /* PDO给出的只是Source允许的最大电流；实际合同电流必须记录本端RDO
           Operating Current(B19..10)。例如Source 9V/3A而本端按2A上限请求时，
           active_current 必须是2A而不是错误记录成3A。 */
        requested_current_10ma =
            (uint16_t)(ctx->pending_rdo[1] >> 2u) |
            ((uint16_t)(ctx->pending_rdo[2] & 0x0Fu) << 6u);
        ctx->active_voltage_50mv = voltage_50mv;
        ctx->active_current_10ma = (requested_current_10ma != 0u)
                                     ? requested_current_10ma
                                     : current_10ma;
        /* 此处位于收到PS_RDY之后、两笔VBUS ADC均合格的唯一合同提交点。
           因此只有本次候选PDO的电压正好等于产品自动目标（当前20V）时，才
           记录为“目标已完成”；收到Accept或仅发送Request都不能提前置位。 */
        ctx->sink_auto_target_completed =
            (voltage_50mv == C_TCPM_SINK_AUTO_TARGET_VOLTAGE_50MV);
    } else {
        /* 本工程只允许请求Fixed PDO；收到与本地候选不一致的合同不能继续被
           当作有效供电使用。后续WAIT_POWER_READY会保留失败路径而不启动定时器。 */
        ctx->active_voltage_50mv = 0u;
        ctx->active_current_10ma = 0u;
        ctx->sink_auto_target_completed = false;
    }
    ctx->selected_pdo = (uint8_t)(ctx->pending_rdo[3] >> 4u);
}

/* Source重新发布能力不等于当前显式合同立即失效。仅当仍处于正常Sink Ready、
   新能力表中“当前已选Object Position”的Fixed PDO仍具有相同电压且允许至少
   当前合同电流时，才允许保持原合同而不再次发送Request。若PDO位置、电压或
   电流能力已经改变，则返回false，由调用方走完整的重新协商路径。 */
static bool tcpm_pd_sink_active_contract_still_advertised(
    const tcpm_context_t *ctx)
{
    uint8_t object_position;
    uint16_t voltage_50mv;
    uint16_t source_current_10ma;

    if (!ctx->attached || !ctx->cc_connected ||
        !ctx->cc_result_sink ||
        (ctx->state != C_TCPM_STATE_READY) ||
        (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) ||
        (ctx->pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT) ||
        (ctx->active_voltage_50mv == 0u) ||
        (ctx->active_current_10ma == 0u)) {
        return false;
    }

    object_position = ctx->selected_pdo;
    if ((object_position == 0u) ||
        (object_position > ctx->source_pdo_count) ||
        !tcpm_pd_decode_fixed_pdo(ctx->source_pdos[object_position - 1u],
                                  &voltage_50mv,
                                  &source_current_10ma)) {
        return false;
    }

    return (voltage_50mv == ctx->active_voltage_50mv) &&
           (source_current_10ma >= ctx->active_current_10ma);
}

static void tcpm_pd_commit_sink_contract(tcpm_context_t *ctx)
{
    /* 适配器PS_RDY仅是协议层完成信号。无论初始请求5V、或后续请求20V，
       都先保留旧合同（初始建链时旧合同为空），再按pending Fixed PDO的目标
       电压做ADC确认；确认前不能提前覆盖negotiated PDO/RDO或开放后级负载。 */
    ctx->pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx->power_capability_valid = true;
    ctx->power_available = false;
    ctx->sink_vbus_adc_confirm_pending = true;
    ctx->sink_vbus_power_status_confirmed = false;
    ctx->sink_vbus_adc_valid_samples = 0u;
    ctx->sink_vbus_adc_next_sample_ms = ctx->now_ms;
    ctx->state = C_TCPM_STATE_WAIT_POWER_READY;
    /* 收到 PS_RDY 后再以 TCPCI POWER_STATUS 确认 Sink 通路，防止只凭协议包
       就向系统公布电源可用。该硬件确认也必须有独立的 100 ms 上限。 */
    ctx->sink_vbus_deadline_ms =
        ctx->now_ms + C_TCPM_SINK_VBUS_TIMEOUT_MS;
}

void tcpm_pd_cancel_9v_upgrade(tcpm_context_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    /* 取消只影响“初始5V合同建立后，5秒再尝试20V”的一次性产品策略；绝不
       向TCPC写关电命令、绝不清当前显式合同。字段名中的9v来自旧版本，当前
       不代表目标为9V。Fault、Soft Reset等高优先级处理可安全调用本函数，
       已确认的供电仍由各自状态机决定是否保持。 */
    ctx->sink_9v_upgrade_timer_active = false;
    ctx->sink_9v_upgrade_cancelled = true;
    ctx->sink_9v_request_in_progress = false;
    /* 延迟能力快照只服务于当前PS_RDY后的物理确认；任何取消/Reset/Swap都
       终止该确认，必须同时丢弃延迟标志，禁止以后误用旧Source能力。 */
    ctx->sink_source_caps_deferred = false;
    ctx->sink_vbus_adc_confirm_pending = false;
    ctx->sink_vbus_power_status_confirmed = false;
    ctx->sink_vbus_adc_valid_samples = 0u;
    ctx->sink_vbus_adc_next_sample_ms = ctx->now_ms;
    ctx->sink_9v_upgrade_deadline_ms = ctx->now_ms;
}

static void tcpm_pd_arm_9v_upgrade_timer(tcpm_context_t *ctx)
{
    /* 成功确认目标合同后，这一连接内的自动升压任务已经完成。直接停止定时器，
       不再等待另一个5秒窗口；这也是PR_Swap完成后新Sink会话与旧Source合同
       状态完全隔离的第二道保护。 */
    if (ctx->sink_auto_target_completed ||
        (ctx->active_voltage_50mv ==
         C_TCPM_SINK_AUTO_TARGET_VOLTAGE_50MV)) {
        ctx->sink_9v_upgrade_timer_active = false;
        return;
    }

    if (ctx->sink_auto_target_voltage_fault_latched) {
        /* 上一轮自动目标已经收到PS_RDY却未通过物理电压确认。同一CC连接只
           维持重新建立的安全5V合同，不再装载新的5秒升压截止点。 */
        ctx->sink_9v_upgrade_timer_active = false;
        return;
    }
    if (ctx->sink_9v_upgrade_cancelled ||
        ctx->sink_9v_adapter_unsupported ||
        (C_TCPM_SINK_AUTO_TARGET_BOARD_ALLOWED == 0u) ||
        (ctx->active_voltage_50mv == 0u)) {
        return;
    }

    /* 该计时器只在前台推进，不阻塞Alert#、PD消息或Swap。已是目标电压时
       已由上方提前停止；只有仍需升级时才记录5秒截止点。到期步骤还会再
       核对当前合同，避免等待期间合同变化后重复写51h/50h。 */
    ctx->sink_9v_upgrade_timer_active = true;
    ctx->sink_9v_upgrade_deadline_ms =
        ctx->now_ms + C_TCPM_SINK_9V_REQUEST_DELAY_MS;
}

static void tcpm_pd_finish_9v_request_keep_5v(tcpm_context_t *ctx)
{
    /* 延迟自动目标Request未获对端确认时，negotiated_*仍保存最后已经确认的
       初始5V合同。这不是初始建链失败，不能清power_available、不能关闭Sink
       MOS、更不能发Hard Reset；只结束本次可选20V升级AMS并保持PE_SNK_Ready。 */
    tcpm_pd_cancel_9v_upgrade(ctx);
    ctx->request_sent = false;
    ctx->pd_retry_count = 0u;
    ctx->pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx->state = C_TCPM_STATE_READY;
}

/* 在最近缓存的Source_Capabilities中查找指定电压的Fixed PDO。该函数既用于
   初始优先/回退合同，也用于5秒后的20V合同；不能假定任何电压位于固定PDO。 */
static bool tcpm_pd_find_fixed_source_pdo(const tcpm_context_t *ctx,
                                          uint16_t target_voltage_50mv,
                                          uint8_t *object_position,
                                          uint16_t *request_current_10ma)
{
    uint8_t index;

    for (index = 0u; index < ctx->source_pdo_count; ++index) {
        uint16_t voltage_50mv;
        uint16_t source_current_10ma;
        uint16_t allowed_current_10ma;
        uint16_t power_limited_current_10ma;
        uint32_t requested_power_mw;

        if (!tcpm_pd_decode_fixed_pdo(ctx->source_pdos[index],
                                      &voltage_50mv,
                                      &source_current_10ma) ||
            (voltage_50mv != target_voltage_50mv)) {
            continue;
        }

        /* 请求电流同时受Source PDO、本机电源路径额定电流、未标记线缆3A
           边界及65W板级功率上限约束。
           mW = (50mV单位 * 10mA单位) / 2，例如180*200/2=18000mW。 */
        allowed_current_10ma = source_current_10ma;
        if (allowed_current_10ma > C_TCPM_SINK_MAX_CURRENT_10MA) {
            allowed_current_10ma = C_TCPM_SINK_MAX_CURRENT_10MA;
        }
        power_limited_current_10ma =
            (uint16_t)(((uint32_t)C_TCPM_SINK_MAX_POWER_MW * 2u) /
                       voltage_50mv);
        if (allowed_current_10ma > power_limited_current_10ma) {
            allowed_current_10ma = power_limited_current_10ma;
        }
        requested_power_mw =
            ((uint32_t)voltage_50mv * allowed_current_10ma) / 2u;
        if ((allowed_current_10ma == 0u) ||
            (requested_power_mw > C_TCPM_SINK_MAX_POWER_MW)) {
            continue;
        }
        *object_position = (uint8_t)(index + 1u);
        *request_current_10ma = allowed_current_10ma;
        return true;
    }
    return false;
}

static bool tcpm_pd_find_initial_source_pdo(
    const tcpm_context_t *ctx, uint8_t *object_position,
    uint16_t *request_current_10ma)
{
    /* 首次合同必须从vSafe5V建立。即使同一份Source_Capabilities已经包含
       9V/12V/15V/20V，也不能在第一次Request中直接选择高压；20V只由
       初始5V合同完成并安静保持5秒后的自动目标流程选择。这里仍遍历完整
       PDO列表，因此5V不必由代码硬编码为PDO1，但绝不会回退到高压PDO。 */
    return tcpm_pd_find_fixed_source_pdo(
        ctx, C_TCPM_SINK_INITIAL_TARGET_VOLTAGE_50MV, object_position,
        request_current_10ma);
}

static bool tcpm_pd_initial_target_available(const tcpm_context_t *ctx)
{
    uint8_t object_position;
    uint16_t request_current_10ma;

    return tcpm_pd_find_initial_source_pdo(
        ctx, &object_position, &request_current_10ma);
}

tcpm_status_t tcpm_pd_send_initial_target_request(tcpm_context_t *ctx)
{
    uint8_t object_position;
    uint16_t request_current_10ma;
    uint8_t rdo[4];

    if (ctx == NULL) {
        return TCPM_ERR_PARAM;
    }

    /* 初始Request不固定PDO位置，但只查找5V Fixed PDO。RDO电流统一取
       Source PDO、3A线缆边界和65W板级限制的最小值，例如对端5V能力
       只有2A时绝不会请求3A。20V留给初始合同稳定5秒后的第二次Request。 */
    if (!tcpm_pd_find_initial_source_pdo(
            ctx, &object_position, &request_current_10ma)) {
        return TCPM_ERR_PARAM;
    }

    tcpm_pd_store_rdo(rdo, object_position, request_current_10ma);
    /* false表示这是第一次显式合同。若它失败，不能套用“保留旧合同”的可选
       20V升级失败处理，因为此时尚不存在已经确认的PD供电合同。 */
    return tcpm_pd_send_sink_request(ctx,
                                     ctx->source_pdos[object_position - 1u],
                                     rdo, false);
}

static bool tcpm_pd_sink_9v_upgrade_timer_step(tcpm_context_t *ctx)
{
    uint8_t object_position;
    uint8_t required_power;
    uint16_t request_current_10ma;
    uint8_t rdo[4];
    tcpm_status_t status;

    if (!ctx->sink_9v_upgrade_timer_active) {
        return false;
    }
    if (ctx->sink_auto_target_voltage_fault_latched) {
        /* 防御旧定时标志或恢复竞态：即使timer_active意外残留，也只停止定时，
           绝不读取POWER_STATUS或重写51h/50h。 */
        ctx->sink_9v_upgrade_timer_active = false;
        return false;
    }
    if (ctx->sink_9v_upgrade_cancelled) {
        return false;
    }

    /* 即使5秒尚未到期，也持续核对本地状态。正常Alert/RX/TX在READY入口更早
       被处理；这里仅用于防御其他模块已经更新状态却尚未显式取消的边界。 */
    if (!ctx->attached || !ctx->cc_connected || !ctx->cc_result_sink ||
        (ctx->pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT) ||
        !ctx->power_capability_valid ||
        !ctx->power_available || !ctx->sink_path_enabled ||
        tcpm_pd_power_role_swap_active(ctx)) {
        tcpm_pd_cancel_9v_upgrade(ctx);
        return false;
    }
    if (C_TCPM_SINK_AUTO_TARGET_BOARD_ALLOWED == 0u) {
        /* 自动目标电压路径未得到板级许可时，保持当前合同且本连接不再尝试。 */
        tcpm_pd_cancel_9v_upgrade(ctx);
        return false;
    }
    if (!tcpm_deadline_expired(ctx->now_ms, ctx->sink_9v_upgrade_deadline_ms)) {
        return false;
    }

    /* 5秒到期的第一项策略判断：活动合同的记录电压已经等于期望目标时，说明
       初始请求或先前协商已经成功，不应再写一条相同Request。只停止本次定时，
       不改变当前合同、Sink MOS、MessageID或power_available。 */
    if (ctx->sink_auto_target_completed ||
        (ctx->active_voltage_50mv ==
         C_TCPM_SINK_AUTO_TARGET_VOLTAGE_50MV)) {
        ctx->sink_9v_upgrade_timer_active = false;
        return false;
    }

    /* 到期后仍须满足PE_SNK_Ready：不允许存在未完成TX、DR_Swap或新到达的
       Alert#。普通SOP Alt Mode VDM尚未启动；SOP'线缆发现若正在使用发送
       缓冲区，pd_tx_kind也会阻止本次Request覆盖51h/50h。 */
    if ((ctx->state != C_TCPM_STATE_READY) ||
        (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) ||
        ctx->dr_swap_request_sent || ctx->dr_swap_accept_received ||
        ctx->alert_pending || ctx->rx_pending || ctx->tx_result_pending ||
        tcpm_alert_line_is_asserted()) {
        return false;
    }
    /* 到期时重新读取1Eh，确认Sink路径和VBUS检测状态仍有效。 */
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK) {
        tcpm_pd_cancel_9v_upgrade(ctx);
        tcpm_enter_i2c_error(ctx);
        return true;
    }
    required_power =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                  (1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT));
    if ((ctx->power_status & required_power) != required_power) {
        tcpm_pd_cancel_9v_upgrade(ctx);
        return false;
    }
    if (!tcpm_pd_find_fixed_source_pdo(
            ctx, C_TCPM_SINK_AUTO_TARGET_VOLTAGE_50MV, &object_position,
            &request_current_10ma)) {
        /* 最新缓存中不存在可安全使用的目标PDO时，当前合同继续有效，但本连接
           不再反复轮询或请求。若对端以后重新发布Source_Capabilities，
           接收路径会清除此记录并依据新PDO列表重新评估。 */
        ctx->sink_9v_adapter_unsupported = true;
        tcpm_pd_cancel_9v_upgrade(ctx);
        return false;
    }

    tcpm_pd_store_rdo(rdo, object_position, request_current_10ma);
    status = tcpm_pd_send_sink_request(ctx,
                                       ctx->source_pdos[object_position - 1u],
                                       rdo, true);
    if (status == TCPM_OK) {
        /* 成功提交51h/50h后停止定时器；后续只由既有Request的Tx/Accept/PS_RDY
           路径推进。若TxFailed/Reject/Wait/超时，会保留原已确认合同。 */
        ctx->sink_9v_upgrade_timer_active = false;
        ctx->state = C_TCPM_STATE_WAIT_9V_REQUEST_TX;
        return true;
    }
    if (status != TCPM_ERR_BUSY) {
        /* I2C事务失败不是“20V不可用”，交给既有总线恢复；同时禁止恢复后盲目
           再次提交，避免对同一合同无休止升压。 */
        tcpm_pd_cancel_9v_upgrade(ctx);
        tcpm_enter_i2c_error(ctx);
        return true;
    }
    return false;
}

typedef enum {
    C_TCPM_PD_RX_IGNORE = 0u,
    C_TCPM_PD_RX_REQUEST,
    C_TCPM_PD_RX_SOFT_RESET,
    C_TCPM_PD_RX_GET_SOURCE_CAP,
    C_TCPM_PD_RX_GET_SINK_CAP,
    /* 对端请求交换VCONN Source；只有完整收包并W1C后才允许发送回复。 */
    C_TCPM_PD_RX_VCONN_SWAP_REQUEST,
    /* 当前为原VCONN Source时，等待新的VCONN Source发来的唯一一条PS_RDY。 */
    C_TCPM_PD_RX_VCONN_SWAP_PS_RDY,
    /* 本端主动发送VCONN_Swap后的四种合法控制响应。它们只在请求已经获得
       GoodCRC，或同一ALERT快照同时含ReceiveSOP+TxSuccess时才会被识别。 */
    C_TCPM_PD_RX_VCONN_SWAP_ACCEPT_RESPONSE,
    C_TCPM_PD_RX_VCONN_SWAP_WAIT_RESPONSE,
    C_TCPM_PD_RX_VCONN_SWAP_REJECT_RESPONSE,
    C_TCPM_PD_RX_VCONN_SWAP_NOT_SUPPORTED_RESPONSE,
    C_TCPM_PD_RX_PR_SWAP,
    /* 本机为 Sink/UFP、显式合同已建立时收到的对端主动 DR_Swap。 */
    C_TCPM_PD_RX_DR_SWAP_REQUEST,
    /* 本机已经是DFP；对端DR_Swap会要求本机退回UFP，必须明确回复Reject。 */
    C_TCPM_PD_RX_DR_SWAP_REJECT,
    C_TCPM_PD_RX_DR_SWAP_ACCEPT,
    C_TCPM_PD_RX_DR_SWAP_WAIT,
    C_TCPM_PD_RX_DR_SWAP_REJECT_RESPONSE,
    C_TCPM_PD_RX_DR_SWAP_NOT_SUPPORTED,
    /* PD3.x 已定义但本项目不实现的功能，完整收包并 W1C 后回复
       Not_Supported；Ping 不使用此动作，仍只由 TCPC 自动 GoodCRC。 */
    C_TCPM_PD_RX_SEND_NOT_SUPPORTED,
    C_TCPM_PD_RX_SEND_SVDM_NAK,
    /* 合法的USB-IF Discover Identity Initiator请求，回复最小4-VDO ACK。 */
    C_TCPM_PD_RX_SEND_IDENTITY_ACK,
    /* 被动发现只公开本端能力，不允许对端借此直接切换MUX或进入DP模式。 */
    C_TCPM_PD_RX_SEND_SVIDS_ACK,
    C_TCPM_PD_RX_SEND_MODES_ACK,
    C_TCPM_PD_RX_PARTNER_IDENTITY,
    C_TCPM_PD_RX_DP_ATTENTION,
    /* Ready 中收到不属于当前 AMS 的响应，按协议发起 Soft Reset。 */
    C_TCPM_PD_RX_SEND_SOFT_RESET,
    /* 本端发起 Soft Reset 后收到对端 Accept，结束该复位 AMS。 */
    C_TCPM_PD_RX_SOFT_RESET_ACCEPT,
    /* 当前为 Sink 时收到 Get_Source_Cap，回复本端 Source 能力但不换角色。 */
    C_TCPM_PD_RX_GET_SOURCE_CAP_AS_SINK,
    /* 不可中断的电源转换阶段出现非预期消息，完整 W1C 后进入 Hard Reset。 */
    C_TCPM_PD_RX_PROTOCOL_ERROR,
    /* Accept已经提交或交换正在执行时收到非本阶段期望消息。此动作必须等
       ReceiveSOP完成W1C后再进入ErrorRecovery，避免留下持续Alert#。 */
    C_TCPM_PD_RX_PR_SWAP_PROTOCOL_ERROR,
    /* 公共分类器没有匹配：继续由Source/Sink专用分支处理，不等于丢弃消息。 */
    C_TCPM_PD_RX_NOT_COMMON
} tcpm_pd_rx_action_t;

static bool tcpm_pd_session_is_pd3(const tcpm_context_t *ctx)
{
    return tcpm_pd_current_spec_revision(ctx) == C_TCPM_PD_SPEC_REV30;
}

static bool tcpm_pd_state_is_noninterruptible_power_transition(
    const tcpm_context_t *ctx)
{
    switch (ctx->state) {
    case C_TCPM_STATE_WAIT_PS_RDY:
    case C_TCPM_STATE_SOURCE_PREPARE_POWER:
    case C_TCPM_STATE_WAIT_SOURCE_PS_RDY_TX:
    case C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF:
    case C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_PS_RDY_TX:
    case C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON:
    case C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF:
    case C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_ON:
    case C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_PS_RDY_TX:
        return true;
    default:
        return false;
    }
}

static bool tcpm_pd_vconn_swap_active(const tcpm_context_t *ctx)
{
    switch (ctx->state) {
    case C_TCPM_STATE_WAIT_VCONN_SWAP_ACCEPT_TX:
    case C_TCPM_STATE_VCONN_SWAP_WAIT_VCONN_ON:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_PS_RDY_TX:
    case C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_REQUEST_TX:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_RESPONSE:
        return true;
    default:
        return false;
    }
}

static bool tcpm_pd_tx_succeeded(uint8_t tx_status)
{
    /* 三个TX结果位一次掩码比较：只允许Success=1且Failed/Discarded=0。
       比分开检查失败位和成功位更短，且保持“失败优先”的原有规则；
       普通SOP及SOP'都适用，但编号仍由各自发送完成分支分别维护。 */
    return (tx_status & C_TCPCI_ALERT_TX_EVENTS) == C_TCPCI_ALERT_TX_SUCCESS;
}

static bool tcpm_pd_active_vconn_swap_response_expected(
    const tcpm_context_t *ctx)
{
    /* 正常顺序是Request TxSuccess后进入WAIT_RESPONSE。对端可能很快回复，
       使ALERT第一次快照就是ReceiveSOP+TxSuccess；RX先处理时状态仍是
       WAIT_REQUEST_TX，因此也必须认可“当前TX种类+待处理成功位”组合。 */
    return ctx->vconn_swap_request_sent &&
           ((ctx->state == C_TCPM_STATE_WAIT_VCONN_SWAP_RESPONSE) ||
            ((ctx->state == C_TCPM_STATE_WAIT_VCONN_SWAP_REQUEST_TX) &&
             (ctx->pd_tx_kind == C_TCPM_PD_TX_VCONN_SWAP_REQUEST) &&
             ctx->tx_result_pending &&
             tcpm_pd_tx_succeeded(ctx->tx_status)));
}

static bool tcpm_pd_control_is_unexpected_response(uint8_t message_type)
{
    return (message_type == C_TCPM_PD_MSG_ACCEPT) ||
           (message_type == C_TCPM_PD_MSG_REJECT) ||
           (message_type == C_TCPM_PD_MSG_PS_RDY) ||
           (message_type == C_TCPM_PD_MSG_WAIT) ||
           (message_type == C_TCPM_PD_MSG_DATA_RESET_COMPLETE) ||
           (message_type == C_TCPM_PD_MSG_NOT_SUPPORTED);
}

static bool tcpm_pd_data_is_unsupported(uint8_t message_type)
{
    return (message_type == C_TCPM_PD_MSG_BIST) ||
           (message_type == C_TCPM_PD_MSG_BATTERY_STATUS) ||
           (message_type == C_TCPM_PD_MSG_ALERT) ||
           (message_type == C_TCPM_PD_MSG_GET_COUNTRY_INFO) ||
           (message_type == C_TCPM_PD_MSG_ENTER_USB) ||
           (message_type == C_TCPM_PD_MSG_VENDOR_DEFINED);
}

/* Source和Sink对未匹配控制响应使用同一收尾规则。调用者必须先完成当前
   AMS的合法响应匹配，再调用这里，不能把正常Accept/PS_RDY误作异常。 */
__attribute__((noinline))
static tcpm_pd_rx_action_t tcpm_pd_classify_unexpected_response(
    const tcpm_context_t *ctx, uint8_t message_type)
{
    if (tcpm_pd_control_is_unexpected_response(message_type)) {
        if (tcpm_pd_state_is_noninterruptible_power_transition(ctx)) {
            return C_TCPM_PD_RX_PROTOCOL_ERROR;
        }
        if (ctx->state == C_TCPM_STATE_READY) {
            return C_TCPM_PD_RX_SEND_SOFT_RESET;
        }
    }
    return C_TCPM_PD_RX_IGNORE;
}

static bool tcpm_pd_dr_swap_response_expected(const tcpm_context_t *ctx)
{
    if (!ctx->dr_swap_request_sent) {
        return false;
    }

    /* DR响应须属于本次请求：通常在等待响应态；快速路径允许Ready中RX与
       对应DR_Swap的TxSuccess同时到达，但Failed/Discarded不能冒充成功。 */
    return (((ctx->state == C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE) &&
             (ctx->pd_tx_kind == C_TCPM_PD_TX_NONE)) ||
            ((ctx->state == C_TCPM_STATE_READY) &&
             (ctx->pd_tx_kind == C_TCPM_PD_TX_DR_SWAP) &&
             ctx->tx_result_pending &&
             tcpm_pd_tx_succeeded(ctx->tx_status)));
}

static bool tcpm_pd_soft_reset_response_expected(const tcpm_context_t *ctx)
{
    return ((ctx->state == C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT) &&
            (ctx->pd_tx_kind == C_TCPM_PD_TX_NONE)) ||
           ((ctx->state == C_TCPM_STATE_WAIT_SOFT_RESET_TX) &&
            (ctx->pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET) &&
            ctx->tx_result_pending &&
            tcpm_pd_tx_succeeded(ctx->tx_status));
}

static bool tcpm_pd_sop_header_matches_role(const tcpm_context_t *ctx,
                                            uint16_t header)
{
    /* 普通SOP须为相反Power/Data Role、匹配版本且非Extended。
       VCONN复用此检查；PR_Swap和SOP'保留各自不同的角色语义。 */
    return (ctx->rx_frame_type == C_TCPCI_RX_FRAME_TYPE_SOP) &&
           !tcpm_pd_header_is_extended(header) &&
           (tcpm_pd_header_power_role_source(header) == ctx->cc_result_sink) &&
           (tcpm_pd_header_data_role_dfp(header) !=
            tcpm_pd_local_data_role_dfp(ctx)) &&
           (tcpm_pd_header_spec_revision(header) ==
            tcpm_pd_current_spec_revision(ctx));
}

static bool tcpm_pd_partner_response_expected(const tcpm_context_t *ctx)
{
    /* 对端回复可能与本次查询的TxSuccess合并上报；失败位存在时不算成功。 */
    return (ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_RESPONSE) ||
           ((ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_TX) &&
            (ctx->pd_tx_kind == C_TCPM_PD_TX_PARTNER_IDENTITY) &&
            ctx->tx_result_pending && tcpm_pd_tx_succeeded(ctx->tx_status));
}

static tcpm_pd_rx_action_t tcpm_pd_classify_vdm(const tcpm_context_t *ctx)
{
    uint8_t command = ctx->rx_packet[2] & 0x1Fu;
    uint8_t response = ctx->rx_packet[2] & 0xC0u;
    uint8_t objects = (ctx->rx_packet[1] >> 4u) & 7u;
    uint16_t svid;
    bool discovery_request;
    /* 调用者已验证普通SOP、当前角色/版本、NDO>=1及完整字节数。
       rx_packet[0..1]是PD Header，[2..5]才是第一个Data Object。
       该对象B15=1表示Structured，B7:6区分请求00和ACK/NAK/BUSY响应。 */
    if ((ctx->rx_packet[3] & 0x80u) == 0u) {
        /* UVDM仍按旧策略：PD3回复Not_Supported，PD2忽略。 */
        return tcpm_pd_session_is_pd3(ctx) ? C_TCPM_PD_RX_SEND_NOT_SUPPORTED
                                         : C_TCPM_PD_RX_IGNORE;
    }
    if (tcpm_altmode_attention_matches(ctx)) return C_TCPM_PD_RX_DP_ATTENTION;
    if (tcpm_pd_partner_response_expected(ctx) &&
        tcpm_altmode_discovery_matches(ctx)) return C_TCPM_PD_RX_PARTNER_IDENTITY;
    if ((ctx->altmode.stage == TCPM_ALT_IDENTITY) &&
        tcpm_pd_partner_response_expected(ctx) &&
        (command == 1u) && ((ctx->rx_packet[2] & 0x20u) == 0u) &&
        ((ctx->rx_packet[3] & TCPM_SVDM_OPOS_MASK) == 0u) &&
        tcpm_altmode_svdm_version_supported(ctx->pd_spec_revision,
                                            ctx->rx_packet[3]) &&
        (ctx->rx_packet[4] == 0u) && (ctx->rx_packet[5] == 0xFFu) &&
        (((response == 0x40u) && (objects >= 4u)) ||
         (((response == 0x80u) || (response == 0xC0u)) && (objects == 1u)))) {
        /* 调用者已经校验SOP、角色、NDO和真实字节数；这里再匹配本次命令。
           ACK至少包含VDM/ID Header/Cert/Product，错误SVID或孤立ACK不能入库。 */
        return C_TCPM_PD_RX_PARTNER_IDENTITY;
    }
    if ((response != 0u) || (command == 6u)) {
        /* Attention及无匹配事务的ACK/NAK/BUSY不回复。仅上方匹配的响应入库；
           后续DP仍须匹配本端主动发起的事务才能更新MUX或HPD。 */
        return C_TCPM_PD_RX_IGNORE;
    }
    /* 发现命令只能带一个VDM Header，Command保留位和OPOS必须为0。PD3接收
       SVDM2.0/2.1，但回复仍使用本端已实现的2.0；PD2只接受SVDM1.0。 */
    discovery_request =
        (objects == 1u) && ((ctx->rx_packet[2] & 0x20u) == 0u) &&
        ((ctx->rx_packet[3] & TCPM_SVDM_OPOS_MASK) == 0u) &&
        tcpm_altmode_svdm_version_supported(ctx->pd_spec_revision,
                                            ctx->rx_packet[3]);
    svid = (uint16_t)ctx->rx_packet[4] |
           ((uint16_t)ctx->rx_packet[5] << 8u);
    /* 不在Request、DR/VCONN/PR交换等等待期插入回复。被动ACK只公开能力，
       不改变主动DP发现阶段，也不打开PS8802/MUX/HPD。 */
    if ((ctx->state != C_TCPM_STATE_READY) || !ctx->cc_connected ||
        (ctx->pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT) ||
        ctx->dr_swap_request_sent || ctx->source_contract_pending) {
        return C_TCPM_PD_RX_IGNORE;
    }
    if (discovery_request && (svid == 0xFF00u)) {
        if ((command == 1u) && (C_TCPM_IDENTITY_RESPONDER_ENABLE != 0u))
            return C_TCPM_PD_RX_SEND_IDENTITY_ACK;
        if ((command == 2u) && (C_TCPM_ALT_MODE_ENABLE != 0u))
            return C_TCPM_PD_RX_SEND_SVIDS_ACK;
    }
    if (discovery_request && (svid == TCPM_DP_SVID) &&
        (command == 3u) && (C_TCPM_ALT_MODE_ENABLE != 0u))
        return C_TCPM_PD_RX_SEND_MODES_ACK;
    /* Enter/Exit/Status/Configure仍由本端主动策略掌控；对端主动请求统一NAK，
       不再静默丢弃，也绝不因被动请求而改变MUX、HPD或altmode.entered。 */
    return C_TCPM_PD_RX_SEND_SVDM_NAK;
}

static tcpm_pd_rx_action_t tcpm_pd_classify_common_control(
    const tcpm_context_t *ctx, uint8_t message_type)
{
    /* 调用者已经验证普通SOP报头、NDO=0、ReadableByteCount=3。
       本函数只选择原有策略动作，不读写TCPC、不修改状态：统一RX入口仍须
       先完整保存消息、W1C成功后，才能执行返回的回复/复位/交换动作。 */
    switch (message_type) {
    case C_TCPM_PD_MSG_NOT_SUPPORTED:
        /* 不支持身份查询是正常的AMS结束，不应复位仍有效的供电合同。 */
        if (tcpm_pd_session_is_pd3(ctx) && tcpm_pd_partner_response_expected(ctx)) {
            return C_TCPM_PD_RX_PARTNER_IDENTITY;
        }
        break;
    case C_TCPM_PD_MSG_SOFT_RESET:
        return C_TCPM_PD_RX_SOFT_RESET;
    case C_TCPM_PD_MSG_ACCEPT:
        if (tcpm_pd_soft_reset_response_expected(ctx)) {
            return C_TCPM_PD_RX_SOFT_RESET_ACCEPT;
        }
        break;
    case C_TCPM_PD_MSG_GET_SOURCE_CAP:
        /* Sink回复本机的Source能力，但不能因此切换Power Role。 */
        return ctx->cc_result_sink ? C_TCPM_PD_RX_GET_SOURCE_CAP_AS_SINK
                                   : C_TCPM_PD_RX_GET_SOURCE_CAP;
    case C_TCPM_PD_MSG_GET_SINK_CAP:
        return C_TCPM_PD_RX_GET_SINK_CAP;
    case C_TCPM_PD_MSG_VCONN_SWAP:
        return C_TCPM_PD_RX_VCONN_SWAP_REQUEST;
    case C_TCPM_PD_MSG_PR_SWAP:
        return C_TCPM_PD_RX_PR_SWAP;
    case C_TCPM_PD_MSG_DR_SWAP:
        /* PD3.0 6.3.9/6.6.10.3：已处于Modal Operation时不得进行DR_Swap；
           收到这种违规请求须Hard Reset，不能套用普通DFP的Reject分支。 */
        if (C_TCPM_ALT_MODE_ENABLE && ctx->altmode.entered)
            return C_TCPM_PD_RX_PROTOCOL_ERROR;
        /* 三条原分支共用前置条件，但决策仍由实际Data/Power Role决定。
           无显式合同、未完成角色初始化或已有TX时，留给原后续分支，
           不能覆盖发送缓冲区或擅自改变供电/数据路径。 */
        if ((ctx->state == C_TCPM_STATE_READY) && ctx->attached &&
            ctx->cc_connected && ctx->pd_data_role_initialized &&
            (ctx->pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT) &&
            (ctx->pd_tx_kind == C_TCPM_PD_TX_NONE)) {
            if (ctx->pd_data_role_dfp) {
                /* Source/DFP和Sink/DFP都拒绝变回UFP；USB硬件是否已经
                   接通不影响协议角色，均回复Reject并保持当前合同。 */
                return C_TCPM_PD_RX_DR_SWAP_REJECT;
            }
            if (ctx->cc_result_sink && !ctx->usb_data_path_enabled) {
                /* 只有Sink/UFP且USB数据仍断开时才允许接受。调用者完成
                   RX W1C后使用旧身份发送Accept，等TxSuccess才切换DFP。 */
                return C_TCPM_PD_RX_DR_SWAP_REQUEST;
            }
        }
        break;
    case C_TCPM_PD_MSG_PING:
        /* TCPC已经自动GoodCRC；Ping只消费接收事件，不另发策略回复。 */
        return C_TCPM_PD_RX_IGNORE;
    default:
        /* 保留原有PD3.x未实现功能回复；PD2.0不发送Not_Supported。 */
        if (tcpm_pd_session_is_pd3(ctx) &&
            ((message_type == C_TCPM_PD_MSG_GOTO_MIN) ||
             (message_type == C_TCPM_PD_MSG_DATA_RESET) ||
             ((message_type >= 17u) && (message_type <= 24u)))) {
            return C_TCPM_PD_RX_SEND_NOT_SUPPORTED;
        }
        break;
    }
    /* Accept可能属于Request或DR_Swap，其它未匹配消息也必须继续交给
       原专用分支，不能在公共入口直接IGNORE。 */
    return C_TCPM_PD_RX_NOT_COMMON;
}

static bool tcpm_pd_rx_is_goodcrc(uint16_t header, uint8_t readable_count)
{
    return (readable_count == 3u) &&
           (tcpm_pd_header_num_data_objects(header) == 0u) &&
           (tcpm_pd_header_message_type(header) == C_TCPM_PD_MSG_GOODCRC);
}

static bool tcpm_pd_rx_is_soft_reset(uint16_t header, uint8_t readable_count)
{
    return (readable_count == 3u) &&
           (tcpm_pd_header_num_data_objects(header) == 0u) &&
           (tcpm_pd_header_message_type(header) == C_TCPM_PD_MSG_SOFT_RESET);
}

static bool tcpm_pd_update_partner_revision(tcpm_context_t *ctx,
                                             uint16_t header,
                                             uint8_t readable_count)
{
    uint8_t received_revision;
    uint8_t current_revision;

    if ((ctx->rx_frame_type != 0u) ||
        (readable_count < 3u) ||
        tcpm_pd_rx_is_goodcrc(header, readable_count)) {
        return false;
    }

    received_revision = tcpm_pd_header_spec_revision(header);
    if ((received_revision != C_TCPM_PD_SPEC_REV20) &&
        (received_revision != C_TCPM_PD_SPEC_REV30)) {
        /* 00b是已经淘汰的PD1.0编码，11b为保留值；两者都不能改变本地
           MESSAGE_HEADER_INFO，也不能被当作一次有效版本协商。 */
        return false;
    }

    current_revision = tcpm_pd_current_spec_revision(ctx);
    if (received_revision >= current_revision) {
        /* 同一物理连接中只允许保持或向下兼容，不能被后来的高版本Header
           从PD2.0重新抬升到PD3.0。Hard Reset/Detach会恢复本端最高版本。 */
        return false;
    }
    ctx->pd_spec_revision = received_revision;
    return true;
}


static bool tcpm_pd_pr_swap_expected_ps_rdy(const tcpm_context_t *ctx,
                                             uint16_t header,
                                             uint8_t readable_count)
{
    bool waiting_for_ps_rdy;

    waiting_for_ps_rdy =
        (ctx->state == C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON) ||
        (ctx->state == C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF);
    return waiting_for_ps_rdy && (ctx->rx_frame_type == 0u) &&
           (readable_count == 3u) && !tcpm_pd_header_is_extended(header) &&
           (tcpm_pd_header_num_data_objects(header) == 0u) &&
           (tcpm_pd_header_message_type(header) == C_TCPM_PD_MSG_PS_RDY) &&
           tcpm_pd_header_power_role_source(header) &&
           (tcpm_pd_header_data_role_dfp(header) !=
            tcpm_pd_local_data_role_dfp(ctx)) &&
           (tcpm_pd_header_spec_revision(header) ==
            tcpm_pd_current_spec_revision(ctx));
}

static tcpm_pd_rx_action_t
tcpm_pd_classify_vconn_swap_packet(const tcpm_context_t *ctx,
                                   uint16_t header,
                                   uint8_t readable_count)
{
    uint8_t message_type;

    if (tcpm_pd_rx_is_goodcrc(header, readable_count)) {
        /* 匹配GoodCRC通常由TCPC内部消费；若被上报，仅清接收告警，不把它
           当成对端已经接管VCONN的PS_RDY。 */
        return C_TCPM_PD_RX_IGNORE;
    }
    if (((ctx->state == C_TCPM_STATE_WAIT_VCONN_SWAP_REQUEST_TX) ||
         (ctx->state == C_TCPM_STATE_WAIT_VCONN_SWAP_RESPONSE)) &&
        tcpm_pd_rx_is_soft_reset(header, readable_count)) {
        /* Accept尚未收到时VCONN角色并未改变，Soft Reset可以正常终止当前
           请求AMS并复位MessageID；已经Accept后的实际交接阶段仍走下方
           PROTOCOL_ERROR，不能静默回到角色不确定的Ready。 */
        return C_TCPM_PD_RX_SOFT_RESET;
    }
    /* VCONN交接不改变Power/Data Role，两条响应路径共用普通SOP身份检查。
       GoodCRC及请求阶段的Soft Reset仍在上方按原规则优先处理，不能移到这里。
       长度和NDO另外校验，防止数据消息冒充控制消息。 */
    if ((readable_count != 3u) ||
        (tcpm_pd_header_num_data_objects(header) != 0u) ||
        !tcpm_pd_sop_header_matches_role(ctx, header)) {
        return C_TCPM_PD_RX_PROTOCOL_ERROR;
    }
    message_type = tcpm_pd_header_message_type(header);
    if ((ctx->state == C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY) &&
        (message_type == C_TCPM_PD_MSG_PS_RDY)) {
        return C_TCPM_PD_RX_VCONN_SWAP_PS_RDY;
    }
    if (tcpm_pd_active_vconn_swap_response_expected(ctx)) {
        switch (message_type) {
        case C_TCPM_PD_MSG_ACCEPT:
            return C_TCPM_PD_RX_VCONN_SWAP_ACCEPT_RESPONSE;
        case C_TCPM_PD_MSG_WAIT:
            return C_TCPM_PD_RX_VCONN_SWAP_WAIT_RESPONSE;
        case C_TCPM_PD_MSG_REJECT:
            return C_TCPM_PD_RX_VCONN_SWAP_REJECT_RESPONSE;
        case C_TCPM_PD_MSG_NOT_SUPPORTED:
            return C_TCPM_PD_RX_VCONN_SWAP_NOT_SUPPORTED_RESPONSE;
        default:
            break;
        }
    }

    /* 已主动发送请求或VCONN交接已经由双方Accept确认后，不允许非预期消息
       改写状态。完整读取并W1C当前帧后进入统一协议恢复，避免一端仍供VCONN、
       另一端已经放弃交换。Hard Reset仍由ALERT专用入口优先处理。 */
    return C_TCPM_PD_RX_PROTOCOL_ERROR;
}

static tcpm_pd_rx_action_t
tcpm_pd_classify_pr_swap_packet(tcpm_context_t *ctx, uint16_t header,
                                uint8_t readable_count)
{
    if (tcpm_pd_rx_is_goodcrc(header, readable_count)) {
        /* TCPC通常自行消费匹配GoodCRC；偶发上报的非预期GoodCRC没有策略
           含义，按普通规则清ReceiveSOP后丢弃，不中断电源交接。 */
        return C_TCPM_PD_RX_IGNORE;
    }
    if (tcpm_pd_pr_swap_expected_ps_rdy(ctx, header, readable_count)) {
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED;
        return C_TCPM_PD_RX_IGNORE;
    }

    /* PR_Swap在Accept之后是不可被普通消息插入的电源转换序列。此处统一拦截
       Source_Capabilities、Request、Get_*、第二个PR_Swap、Soft_Reset以及
       结构损坏帧，禁止它们把state改写成READY/SEND_REQUEST。Hard Reset由
       ALERT.B3更高优先级路径处理，不经过RECEIVE_BUFFER。 */
    return C_TCPM_PD_RX_PR_SWAP_PROTOCOL_ERROR;
}

static tcpm_pd_rx_action_t
tcpm_pd_handle_sink_packet(tcpm_context_t *ctx, uint16_t header,
                           uint8_t readable_count)
{
    uint8_t message_type;
    uint8_t num_data_objects;
    uint8_t source_auto_target_position;
    uint16_t source_auto_target_current_10ma;
    bool keep_active_sink_contract;
    bool defer_source_caps;
    tcpm_pd_rx_action_t common_action;

    message_type = tcpm_pd_header_message_type(header);
    num_data_objects = tcpm_pd_header_num_data_objects(header);
    if (!tcpm_pd_sop_header_matches_role(ctx, header)) {
        return C_TCPM_PD_RX_IGNORE;
    }

    if (num_data_objects != 0u) {
        if ((message_type == C_TCPM_PD_MSG_VENDOR_DEFINED) &&
            (readable_count == (uint8_t)(3u + 4u * num_data_objects))) {
            return tcpm_pd_classify_vdm(ctx);
        }
        if ((message_type == C_TCPM_PD_MSG_SOURCE_CAP) &&
            (ctx->state == C_TCPM_STATE_WAIT_PS_RDY)) {
            /* Request已获Accept后，到Source发送PS_RDY前属于不可中断的电源转换。
               这一阶段插入Source_Capabilities会破坏当前AMS；不能缓存能力后把
               状态改成SEND_REQUEST，否则本端会在20V转换中途重新请求5V。
               RX仍由调用者完整读取并W1C，随后统一进入Hard Reset恢复。 */
            return C_TCPM_PD_RX_PROTOCOL_ERROR;
        }
        if ((message_type != C_TCPM_PD_MSG_SOURCE_CAP) ||
            (readable_count < 7u) ||
            (num_data_objects > C_TCPM_PD_MAX_SOURCE_PDOS) ||
            (readable_count != (uint8_t)(3u + 4u * num_data_objects))) {
            /* BIST、Battery_Status、PD Alert、Get_Country_Info、Enter_USB
               仍属于未实现的数据消息，PD3回复Not_Supported，PD2保持兼容。
               长度合法的VDM已在上方单独区分SVDM/UVDM，不再统称为未实现。 */
            if (tcpm_pd_session_is_pd3(ctx) &&
                tcpm_pd_data_is_unsupported(message_type) &&
                (readable_count ==
                 (uint8_t)(3u + 4u * num_data_objects))) {
                return C_TCPM_PD_RX_SEND_NOT_SUPPORTED;
            }
            return C_TCPM_PD_RX_IGNORE;
        }

        /* Source_Capabilities是一次完整能力快照。它可能出现在首次建链，也
           可能只是新Source在已有显式合同期间重新公告能力。后者不能无条件
           回到SEND_REQUEST：若当前已选PDO的位置、电压和合同电流仍受新快照
           支持，现有合同继续有效，TCPM只能更新缓存，不能无故重新协商。 */
        /* PS_RDY已经结束PD层AMS，但本地还可能停在WAIT_POWER_READY确认ADC。
           此时Source可以发布新的能力；TCPM必须缓存快照，却不能覆盖刚由PS_RDY
           确认的pending PDO/RDO，更不能提前发送另一条Request。 */
        defer_source_caps =
            (ctx->state == C_TCPM_STATE_WAIT_POWER_READY) &&
            ctx->sink_vbus_adc_confirm_pending;
        memset(ctx->source_pdos, 0, sizeof(ctx->source_pdos));
        memcpy(ctx->source_pdos, &ctx->rx_packet[2],
               (size_t)num_data_objects * sizeof(ctx->source_pdos[0]));
        ctx->source_pdo_count = num_data_objects;
        keep_active_sink_contract =
            !defer_source_caps &&
            tcpm_pd_sink_active_contract_still_advertised(ctx);
        /* 新能力包到达后重新检查“5秒后自动请求”的目标PDO。变量名中的9v是
           旧版本遗留字段名，当前实际目标由宏指定为20V。 */
        ctx->sink_9v_adapter_unsupported =
            !tcpm_pd_find_fixed_source_pdo(
                ctx, C_TCPM_SINK_AUTO_TARGET_VOLTAGE_50MV,
                &source_auto_target_position,
                &source_auto_target_current_10ma);
        if (!keep_active_sink_contract && !defer_source_caps) {
            /* 仅在需要开始一轮新Request AMS时，才让PDO1成为临时缓存。保留
               已确认合同的路径绝不覆盖pending/negotiated记录，避免后续
               把新的PDO1错误当成当前合同。 */
            memcpy(ctx->pending_pdo, &ctx->rx_packet[2],
                   sizeof(ctx->pending_pdo));
        }
        /* TCPCI 只交付原始 PD 消息，不提供“对端是否支持 DR_Swap”的独立
           寄存器。只有 PDO1 是 Fixed Supply 时，才从第4个小端字节保存
           B26 USB Communications Capable 与 B25 Dual-Role Data；收到新的
           Source_Capabilities 必须覆盖旧值，不能沿用上一连接的能力。 */
        if ((ctx->source_pdos[0][3] & C_TCPM_PD_PDO_SUPPLY_TYPE_MASK) == 0u) {
            ctx->partner_usb_comm =
                (ctx->source_pdos[0][3] &
                  C_TCPM_PD_FIXED_PDO_USB_COMM_MASK) != 0u;
            ctx->partner_drd =
                (ctx->source_pdos[0][3] & C_TCPM_PD_FIXED_PDO_DRD_MASK) != 0u;
        } else {
            ctx->partner_usb_comm = false;
            ctx->partner_drd = false;
        }
        ctx->got_source_cap = true;
        /* 新Source已经在tTypeCSinkWaitCap内发布能力，停止PR_Swap后的等待
           定时器。 */
        ctx->pr_swap_sink_wait_cap_active = false;

        if (defer_source_caps) {
            /* 最新能力已经保存在source_pdos[]，但当前20V候选仍由pending_pdo/
               pending_rdo保存。先完成POWER_STATUS和两笔ADC确认；确认成功后
               再判断最新快照是否仍覆盖该20V合同，期间不产生51h/50h事务。 */
            ctx->sink_source_caps_deferred = true;
            return C_TCPM_PD_RX_IGNORE;
        }
        ctx->sink_source_caps_deferred = false;

        if (keep_active_sink_contract) {
            /* 当前合同仍由新能力表覆盖：保持PE_SNK_Ready、Sink MOS和已协商
               PDO/RDO，不产生新的Request。当前已是20V时停止定时器；当前为
               回退电压且新快照出现20V时，才开始新的5秒安静窗口。 */
            ctx->sink_9v_request_in_progress = false;
            ctx->pd_retry_count = 0u;
            if (ctx->sink_auto_target_completed ||
                (ctx->active_voltage_50mv ==
                 C_TCPM_SINK_AUTO_TARGET_VOLTAGE_50MV)) {
                ctx->sink_9v_upgrade_timer_active = false;
            } else {
                ctx->sink_9v_upgrade_cancelled = false;
                tcpm_pd_arm_9v_upgrade_timer(ctx);
            }
            return C_TCPM_PD_RX_IGNORE;
        }

        /* 首次建链、PR_Swap刚成为Sink，或新快照已经不再支持当前合同：旧合同
           不能继续信任。此时才取消旧的一次性升压状态，并由SEND_REQUEST从
           初始5V策略重新协商。 */
        tcpm_pd_cancel_9v_upgrade(ctx);
        ctx->sink_auto_target_completed = false;
        ctx->sink_9v_upgrade_cancelled = false;
        /* 取消函数已清除请求中/ADC确认标志及样本数；这里只刷新后续采样时刻。 */
        ctx->sink_vbus_adc_next_sample_ms = ctx->now_ms;
        /* 每一条新的 Source_Capabilities 都开启一次新的 Request AMS。旧合同中
           request_sent 仍可能为 true；若不清除，SEND_REQUEST 会误判“已经发过”
           而直接回 WAIT_REQUEST_TX，第二次协商将没有任何实际发送。 */
        ctx->request_sent = false;
        ctx->pd_retry_count = 0u;
        ctx->state = C_TCPM_STATE_SEND_REQUEST;
        return C_TCPM_PD_RX_IGNORE;
    }

    if (readable_count != 3u) {
        return C_TCPM_PD_RX_IGNORE;
    }
    common_action = tcpm_pd_classify_common_control(ctx, message_type);
    if (common_action != C_TCPM_PD_RX_NOT_COMMON) {
        return common_action;
    }
    /* 四种DR_Swap响应共用同一AMS门控。先确认确实在等待本次响应，
       再按消息类型分发，避免逐个分支重复检查状态、TX种类及TxSuccess。
       这里只选择接收动作；W1C、MessageID提交与角色切换仍由原入口完成。 */
    if (tcpm_pd_dr_swap_response_expected(ctx)) {
        switch (message_type) {
        case C_TCPM_PD_MSG_ACCEPT:
            return C_TCPM_PD_RX_DR_SWAP_ACCEPT;
        case C_TCPM_PD_MSG_WAIT:
            /* Wait保留供电，收到并清除后由原策略至少等待100ms再有限重试。 */
            return C_TCPM_PD_RX_DR_SWAP_WAIT;
        case C_TCPM_PD_MSG_REJECT:
            return C_TCPM_PD_RX_DR_SWAP_REJECT_RESPONSE;
        case C_TCPM_PD_MSG_NOT_SUPPORTED:
            /* 与Reject一样结束主动尝试，仍保留独立动作供诊断使用。 */
            return C_TCPM_PD_RX_DR_SWAP_NOT_SUPPORTED;
        default:
            /* 不属于上述响应时继续原有Request/PS_RDY/异常消息判断。 */
            break;
        }
    }
    /* Request的Accept/Reject/Wait共用等待条件。WAIT_REQUEST_TX下必须已有
       匹配的TxSuccess，才能接受同一ALERT快照里的响应；不能仅凭收到控制消息
       就认为Request送达。其余类型继续交给下方PS_RDY及异常处理。 */
    if ((ctx->state == C_TCPM_STATE_WAIT_SOURCE_RESPONSE) ||
        ((ctx->state == C_TCPM_STATE_WAIT_REQUEST_TX) &&
         ctx->tx_result_pending && tcpm_pd_tx_succeeded(ctx->tx_status))) {
        switch (message_type) {
        case C_TCPM_PD_MSG_REJECT:
        case C_TCPM_PD_MSG_WAIT:
            if (ctx->sink_9v_request_in_progress) {
                /* 可选高压升级被拒绝或要求等待时，都保留已确认合同和Sink MOS，
                   结束本次升级，不把它当作初次建链失败。 */
                tcpm_pd_finish_9v_request_keep_5v(ctx);
                return C_TCPM_PD_RX_IGNORE;
            }
            /* 初始Request没有得到Accept：撤销候选合同及尚未建立的用电许可。
               Reject停止本轮协商；Wait保留有限重试计数并启动原来的退避。 */
            ctx->request_sent = false;
            ctx->pd_contract_state = C_TCPM_PD_CONTRACT_NONE;
            ctx->power_capability_valid = false;
            ctx->power_available = false;
            if (message_type == C_TCPM_PD_MSG_REJECT) {
                ctx->pd_retry_count = 0u;
                ctx->state = C_TCPM_STATE_SOURCE_CAP_UNSUPPORTED;
            } else if (ctx->pd_retry_count < C_TCPM_SINK_WAIT_RETRY_LIMIT) {
                ++ctx->pd_retry_count;
                ctx->pd_wait_deadline_ms =
                    ctx->now_ms + C_TCPM_SINK_REQUEST_RETRY_MS;
                ctx->state = C_TCPM_STATE_WAIT_SINK_REQUEST_RETRY;
            } else {
                ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
            }
            return C_TCPM_PD_RX_IGNORE;

        case C_TCPM_PD_MSG_ACCEPT:
            ctx->pd_retry_count = 0u;
            ctx->pd_contract_state = C_TCPM_PD_CONTRACT_ACCEPT_RECEIVED;
            /* Accept仅表示同意切换，仍须等待PS_RDY和物理电压确认。
               保留原550ms电源转换截止时间，不提前修改合同或关闭Sink MOS。 */
            ctx->pd_wait_deadline_ms =
                ctx->now_ms + C_TCPM_PS_TRANSITION_TIMEOUT_MS;
            if (ctx->sink_9v_request_in_progress) {
                ctx->state = C_TCPM_STATE_WAIT_9V_PS_RDY;
            }
            return C_TCPM_PD_RX_IGNORE;

        default:
            break;
        }
    }
    if ((message_type == C_TCPM_PD_MSG_PS_RDY) &&
        ((ctx->state == C_TCPM_STATE_WAIT_PS_RDY) ||
         (ctx->state ==
          C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON) ||
         (ctx->state ==
          C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF))) {
        /* 普通 Sink 协商与 PR_Swap 都需要消费 Source 的 PS_RDY。交换状态
           不在这里直接切电源，先让调用者完成 ReceiveSOP W1C，再由状态机
           执行 CC/电源路径切换。 */
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED;
        return C_TCPM_PD_RX_IGNORE;
    }
    return tcpm_pd_classify_unexpected_response(ctx, message_type);
}

static void tcpm_pd_abort_dr_swap_ams_for_soft_reset(tcpm_context_t *ctx)
{
    /* Soft Reset终止当前DR_Swap AMS：清请求、响应及重试记录，允许后续重新调度。
       不在这里改变数据角色或破坏已确认供电。 */
    ctx->dr_swap_request_sent = false;
    ctx->dr_swap_response_received = false;
    ctx->dr_swap_accept_received = false;
    ctx->dr_swap_retry_blocked = false;
    ctx->dr_swap_attempt_count = 0u;
    ctx->dr_swap_retry_deadline_ms = ctx->now_ms;
}

static void tcpm_pd_abort_cable_discovery_for_sop_reset(tcpm_context_t *ctx)
{
    if ((ctx->cable_discovery_state == C_TCPM_CABLE_DISCOVERY_IDLE) ||
        (ctx->cable_discovery_state == C_TCPM_CABLE_DISCOVERY_COMPLETE)) {
        return;
    }

    /* 普通SOP Soft Reset会终止当前可中断AMS，但只复位SOP编号。若它恰好
       打断SOP' Discover Identity，本连接按“未发现电子标记”结束本轮线缆
       查询；保留cable_tx_message_id，不能错误套用SOP的编号清零语义。 */
    tcpm_pd_finish_cable_discovery(ctx, false);
}

static void tcpm_pd_reset_soft_reset_session(tcpm_context_t *ctx)
{
    /* Soft Reset接收方准备Accept、发起方收到Accept时共用相同的软件清理。
       只清普通SOP编号、旧Request及回复重试资格；绝不清SOP'线缆编号、
       已成立的供电合同、实际角色、VBUS门限或电源通路。
       TX结果清理和是否重发Source能力仍由各自调用者按原流程执行。 */
    ctx->pd_message_id = 0u;
    ctx->rx_message_id = 0u;
    ctx->rx_last_message_id = 0u;
    ctx->rx_last_message_id_valid = false;
    ctx->pd_retry_count = 0u;
    ctx->pd_wait_deadline_ms = ctx->now_ms;
    ctx->sink_cap_discard_retry_used = false;
    ctx->sink_cap_reply_invalidated = false;
    /* Soft Reset终止当前发现AMS，但在Enter ACK以前不应永久取消本连接的
       Alt Mode目标；Accept完成并回到Ready后从当前安全阶段重新查询。 */
    tcpm_pd_defer_partner_discovery(ctx);
    tcpm_pd_clear_source_request(ctx);
}

static void tcpm_pd_handle_source_soft_reset(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    /* Soft Reset 只复位 SOP 协议层和当前 AMS，不撤销已经建立的供电合同。
       若上一条普通消息仍等待 TX 结果，先丢弃 TCPC 发送缓冲区，防止旧结果
       在 Soft Reset 的 Accept 之后到达并污染新的 MessageID 序列。 */
    if ((ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) &&
        (tcpc_write8(C_TCPCI_REG_COMMAND,
                     C_TCPCI_CMD_RESET_TRANSMIT_BUFFER) != TCPM_OK)) {
        tcpm_enter_i2c_error(ctx);
        return;
    }

    /* Soft Reset终止当前AMS并重置MessageID。无论最后确认的是5V还是20V合同，
       原来的5秒计时基准都不再可用，本连接不再自动发起20V升级。 */
    tcpm_pd_cancel_9v_upgrade(ctx);
    tcpm_pd_abort_dr_swap_ams_for_soft_reset(ctx);
    tcpm_pd_abort_cable_discovery_for_sop_reset(ctx);

    /* Soft Reset重新开始SOP协议层编号；此前保存的接收MessageID不再参与
       重复包判断，否则对端复位后合法使用ID=0会被错误丢弃。规范版本不复位。 */
    /* SenderResponse/DR_Swap Wait等旧策略计时同属已终止AMS。Soft Reset
       Accept发送完成后由其后的新协议流程重新装载需要的deadline。 */
    tcpm_pd_reset_soft_reset_session(ctx);
    ctx->pd_tx_kind = C_TCPM_PD_TX_NONE;
    ctx->tx_status = 0u;
    ctx->tx_result_pending = false;
    if (ctx->pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT) {
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_NONE;
    }

    /* PD Soft Reset 的接收方必须用复位后的 MessageID=0 回复 Accept；静默丢弃
       会令对端等待 SenderResponseTimer 超时。Accept 收到 GoodCRC 后再重新
       发布 Source_Capabilities，开始新的协议序列。 */
    status = tcpm_pd_send_control(
        ctx, C_TCPM_PD_MSG_ACCEPT, C_TCPM_PD_TX_SOFT_RESET_ACCEPT);
    if (status == TCPM_OK) {
        ctx->state = C_TCPM_STATE_READY;
    } else {
        tcpm_enter_i2c_error(ctx);
    }
}

static void tcpm_pd_start_soft_reset(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    if (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) {
        ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        return;
    }

    /* 非预期消息已完整保存并清除 ReceiveSOP 后才调用本函数。Soft Reset
       终止当前可中断 AMS，但不关闭 Sink/Source MOS，也不撤销已建立合同。 */
    tcpm_pd_cancel_9v_upgrade(ctx);
    tcpm_pd_abort_dr_swap_ams_for_soft_reset(ctx);
    tcpm_pd_abort_cable_discovery_for_sop_reset(ctx);
    status = tcpm_pd_send_control(
        ctx, C_TCPM_PD_MSG_SOFT_RESET, C_TCPM_PD_TX_SOFT_RESET);
    if (status == TCPM_OK) {
        ctx->state = C_TCPM_STATE_WAIT_SOFT_RESET_TX;
    } else {
        tcpm_enter_i2c_error(ctx);
    }
}

static void tcpm_pd_finish_initiated_soft_reset(tcpm_context_t *ctx)
{
    /* 对端 Accept 已完整读取并 W1C。双方 SOP MessageID 从0重新同步；
       Soft Reset不改变电源角色、数据角色、VCONN角色或显式供电合同。 */
    tcpm_pd_reset_soft_reset_session(ctx);

    if (!ctx->cc_result_sink) {
        /* 本端为Source时重新发布能力，重新建立协议层状态；供电MOS保持不变。 */
        if (tcpm_pd_send_source_caps_5v(ctx) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
        } else {
            ctx->state = C_TCPM_STATE_READY;
        }
    } else {
        ctx->state = C_TCPM_STATE_READY;
    }
}

static tcpm_pd_rx_action_t
tcpm_pd_classify_source_packet(tcpm_context_t *ctx, uint16_t header,
                               uint8_t readable_count)
{
    uint32_t operating_current;
    uint8_t message_type;
    uint8_t num_data_objects;
    uint8_t expected_count;
    tcpm_pd_rx_action_t common_action;

    /* count=0..2的截短帧只消费，不改RDO/合同或Hard Reset。
       有完整Header但对象数与长度矛盾的帧仍按协议错误处理。 */
    if (readable_count < 3u) {
        return C_TCPM_PD_RX_IGNORE;
    }

    /* 本Source分类器只处理普通SOP；SOP'已在公共接收入口提前交给独立线缆
       分类器。SOP''、扩展消息、角色字段不匹配或其他规范版本仍属于当前
       未处理范围，消费RX告警后忽略，不能因此Hard Reset。 */
    if (!tcpm_pd_sop_header_matches_role(ctx, header)) {
        return C_TCPM_PD_RX_IGNORE;
    }

    message_type = tcpm_pd_header_message_type(header);
    num_data_objects = tcpm_pd_header_num_data_objects(header);
    expected_count = (uint8_t)(3u + 4u * num_data_objects);
    if (readable_count != expected_count) {
        /* 标准非扩展 Header 声明的对象数与 TCPCI 实际字节数矛盾，才属于
           结构损坏；不能把长度正确的 GoodCRC/Get_Source_Cap 等控制消息
           与这种损坏帧混为一类。 */
        tcpm_pd_clear_source_request(ctx);
        ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        return C_TCPM_PD_RX_IGNORE;
    }

    if (num_data_objects == 0u) {
        common_action = tcpm_pd_classify_common_control(ctx, message_type);
        if (common_action != C_TCPM_PD_RX_NOT_COMMON) {
            return common_action;
        }
        /* GoodCRC及其它无兼容回复的消息仍由公共收尾返回IGNORE。 */
        return tcpm_pd_classify_unexpected_response(ctx, message_type);
    }

    if (message_type != C_TCPM_PD_MSG_REQUEST) {
        if (message_type == C_TCPM_PD_MSG_VENDOR_DEFINED) {
            return tcpm_pd_classify_vdm(ctx);
        }
        if ((message_type == C_TCPM_PD_MSG_SINK_CAP) &&
            (ctx->state == C_TCPM_STATE_READY)) {
            /* 当前实现从未发送 Get_Sink_Cap，因此 Ready 中收到 Sink_Capabilities
               不可能属于本端 AMS；用 Soft Reset 重新同步协议层。 */
            return C_TCPM_PD_RX_SEND_SOFT_RESET;
        }
        if (tcpm_pd_session_is_pd3(ctx) &&
            tcpm_pd_data_is_unsupported(message_type)) {
            return C_TCPM_PD_RX_SEND_NOT_SUPPORTED;
        }
        /* 长度正确、PD2.0兼容策略未定义的其他数据消息保持忽略。 */
        return C_TCPM_PD_RX_IGNORE;
    }
    if ((num_data_objects != 1u) || (readable_count != 7u)) {
        /* Header 明确声明为 Request，但 Request 必须且只能携带一个 RDO。 */
        tcpm_pd_clear_source_request(ctx);
        ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        return C_TCPM_PD_RX_IGNORE;
    }

    /* 到这里已经确认是结构完整的 7 字节 Request。先缓存 RDO；电流、对象位置、
       GiveBack/保留位等语义由 tcpm_pd_source_rdo_is_valid() 检查，非法时回 Reject。 */
    tcpm_pd_clear_source_request(ctx);
    memcpy(ctx->pending_rdo, &ctx->rx_packet[2], sizeof(ctx->pending_rdo));
    ctx->selected_pdo = (uint8_t)(ctx->pending_rdo[3] >> 4u);
    ctx->source_request_max_current_10ma =
        (uint16_t)ctx->pending_rdo[0] |
        ((uint16_t)(ctx->pending_rdo[1] & 0x03u) << 8u);
    operating_current =
        ((uint32_t)ctx->pending_rdo[1] >> 2u) |
        ((uint32_t)(ctx->pending_rdo[2] & 0x0Fu) << 6u);
    ctx->source_request_current_10ma = (uint16_t)operating_current;
    ctx->rx_message_id = tcpm_pd_header_message_id(header);
    ctx->source_contract_pending = true;
    ctx->state = C_TCPM_STATE_READY;
    return C_TCPM_PD_RX_REQUEST;
}

bool tcpm_pd_power_role_swap_active(const tcpm_context_t *ctx)
{
    /* PR_Swap仅在Accept获TxSuccess后正式开始；准备回复时记录方向不代表
       电源角色已改变。等待回复发送期间仍须保留专用消息处理。 */
    return (ctx != NULL) &&
           (ctx->pr_swap_in_progress ||
            ((ctx->pr_swap_direction != C_TCPM_PR_SWAP_NONE) &&
             (ctx->pd_tx_kind == C_TCPM_PD_TX_PR_SWAP_ACCEPT)));
}

static bool tcpm_pd_set_auto_discharge(tcpm_context_t *ctx, bool enable)
{
    uint8_t power_control;
    uint8_t auto_discharge_mask;
    uint8_t vconn_mask;

    auto_discharge_mask =
        (uint8_t)(1u << C_TCPCI_POWER_CONTROL_AUTO_DISCHARGE_BIT);
    vconn_mask =
        (uint8_t)(1u << C_TCPCI_POWER_CONTROL_ENABLE_VCONN_BIT);
    /* PR_Swap关闭自动断开前先停旧合同报警。重新启用B4时也先恢复3.5V
       门限，避免旧20V门限把新Sink的默认5V误判为掉电。 */
    if (!tcpm_vbus_protection_reset(ctx)) {
        return false;
    }

    /* PR_Swap只交换Power Role，不交换VCONN Source角色。切换自动断开放电
       B4时必须读改写并保留B0以及B1~B3、B5~B7；初始Source若正在向Ra
       线缆供VCONN，Source->Sink之后仍须保持，直到断开或独立VCONN_Swap。 */
    if (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &power_control) != TCPM_OK) {
        return false;
    }
    /* B0不能仅凭寄存器残留值决定。只有本次连接由TCPM确认开启过VCONN，
       PR_Swap才保留；初始Sink或恢复后的异常B0必须在电源交换前清掉。 */
    if (ctx->vconn_source) {
        power_control |= vconn_mask;
    } else {
        power_control &= (uint8_t)~vconn_mask;
    }
    if (enable) {
        power_control |= auto_discharge_mask;
    } else {
        power_control &= (uint8_t)~auto_discharge_mask;
    }
    if (tcpc_write8(C_TCPCI_REG_POWER_CONTROL, power_control) != TCPM_OK) {
        return false;
    }

    /* 写寄存器ACK只能说明I2C传输完成，不能证明LDR6021真正接受。立即
       回读确认B4达到目标值；B0原值必须保持，VCONN物理状态由
       POWER_STATUS.B1和Fault监测，不在这里随PR_Swap改变。 */
    if (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &power_control) != TCPM_OK) {
        return false;
    }
    return enable ? ((power_control & auto_discharge_mask) != 0u)
                  : ((power_control & auto_discharge_mask) == 0u);
}

static bool tcpm_pd_clear_message_disable_disconnect(void)
{
    uint8_t receive_detect;
    uint8_t message_disable_disconnect_mask;

    message_disable_disconnect_mask =
        (uint8_t)(1u <<
                  C_TCPCI_RECEIVE_DETECT_MESSAGE_DISABLE_DISCONNECT_BIT);

    /* MessageDisableDisconnect 是 RECEIVE_DETECT.B7，不是“把 RECEIVE_DETECT
       全部清零”。例如当前值 A1h 应改成 21h：只清 B7，继续
       保留 B0(SOP) 和 B5(Hard Reset)。如果误写 00h，TCPC 会停止
       SOP 接收和自动 GoodCRC，本端就无法收到旧 Source 的 PS_RDY。 */
    if (tcpc_read8(C_TCPCI_REG_RECEIVE_DETECT, &receive_detect) != TCPM_OK) {
        return false;
    }
    receive_detect &= (uint8_t)~message_disable_disconnect_mask;
    if (tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT, receive_detect) != TCPM_OK) {
        return false;
    }

    /* 回读确认 B7 已清，同时确认 SOP 仍开启。PR_Swap 中必须能
       继续接收普通 SOP 消息，所以 B0 丢失也视为配置失败。 */
    if (tcpc_read8(C_TCPCI_REG_RECEIVE_DETECT, &receive_detect) != TCPM_OK) {
        return false;
    }
    return ((receive_detect & message_disable_disconnect_mask) == 0u) &&
           ((receive_detect & 0x01u) != 0u);
}

static bool tcpm_pd_rewrite_unchanged_plug_orientation(
    const tcpm_context_t *ctx)
{
    uint8_t tcpc_control;
    uint8_t orientation_mask;
    bool hardware_orientation_cc2;

    orientation_mask =
        (uint8_t)(1u << C_TCPCI_TCPC_CONTROL_PLUG_ORIENTATION_BIT);

    /* PR_Swap 只交换 Power Role，物理插头和有效 CC 线没有变。因此先读
       TCPC_CONTROL 的实际 PlugOrientation，必须与 tCCDebounce 时锁存的
       cc_orientation_cc2 一致。若不一致，不可在交换中强行翻转方向，
       而应当把它视为硬件状态不可信并进入 ErrorRecovery。 */
    if (tcpc_read8(C_TCPCI_REG_TCPC_CONTROL, &tcpc_control) != TCPM_OK) {
        return false;
    }
    hardware_orientation_cc2 = (tcpc_control & orientation_mask) != 0u;
    if (hardware_orientation_cc2 != ctx->cc_orientation_cc2) {
        return false;
    }

    /* 按前面已确认的原值写回，使得逻辑分析仪仍能看到用户要求的
       19h=00h/01h 事务；同时保留 TCPC_CONTROL 中除 B0 外的所有位，
       不会因为简单写常量而破坏其他 TCPC 工作模式。 */
    return tcpc_write8(C_TCPCI_REG_TCPC_CONTROL, tcpc_control) == TCPM_OK;
}

static void tcpm_pd_begin_typec_error_recovery(tcpm_context_t *ctx)
{
    bool protection_reset_ok;
    /* 清连接缓存前记住待验证的路径。66h成功仅代表命令被接收，不代表已放完电。
       PR_Swap交接中软件角色可能已改变，旧Source供电事实也必须保留。 */
    ctx->i2c_recovery_source_cleanup |= ctx->cc_mos_allowed ||
        (!ctx->cc_result_sink && (ctx->attached || ctx->cc_connected)) ||
        ((ctx->power_status & (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT)) != 0u);
    ctx->i2c_recovery_sink_cleanup |= ctx->sink_path_enabled;
    /* PR_Swap 在 Accept 后发生超时或发送失败时，两个端口可能对“谁应供电”
       已有不同认识。此时不能继续原合同，也不能发送 Hard Reset；必须关闭
       本端所有可能开启的电源路径、停止 PD 接收并把两根 CC 置 Open。 */
    /* 逐项尝试关断。某笔失败仍尝试其它独立的关断动作，最后统一退避；
       不能丢弃失败返回值后清掉全部上下文并宣称已经安全关闭。 */
    protection_reset_ok = tcpc_write8(C_TCPCI_REG_RECEIVE_DETECT, 0u) == TCPM_OK;
    /* Error Recovery 已放弃当前物理连接，VCONN 不应继续留在未使用 CC。
       该函数只清 POWER_CONTROL.B0，保留 B4 放电保护；普通 Hard Reset
       恢复路径不调用本函数，因此不会因 Hard Reset 无条件关闭 VCONN。 */
    if (!tcpm_disable_vconn_keep_auto_discharge(ctx)) {
        protection_reset_ok = false;
    }
    if (ctx->sink_path_enabled) {
        if (tcpc_write8(C_TCPCI_REG_COMMAND,
                        C_TCPCI_CMD_DISABLE_SINK_VBUS) == TCPM_OK) {
            ctx->sink_path_enabled = false;
        } else {
            protection_reset_ok = false;
        }
    }
    if (tcpc_write8(C_TCPCI_REG_COMMAND, C_TCPCI_CMD_DISABLE_SRC_VBUS) != TCPM_OK) {
        protection_reset_ok = false;
    }
    if (tcpc_write8(C_TCPCI_REG_ROLE_CONTROL, C_TCPCI_ROLE_CC_OPEN) != TCPM_OK) {
        protection_reset_ok = false;
    }
    if (!tcpm_vbus_protection_reset(ctx)) {
        protection_reset_ok = false;
    }

    tcpm_cc_clear_connection(ctx);
    ctx->pr_swap_direction = C_TCPM_PR_SWAP_NONE;
    ctx->pr_swap_in_progress = false;
    ctx->pr_swap_cc_switched = false;
    ctx->pr_swap_cc_invalid = false;
    ctx->pr_swap_sink_wait_cap_active = false;
    ctx->pr_swap_deadline_ms =
        ctx->now_ms + C_TCPM_TYPEC_ERROR_RECOVERY_MS;
    ctx->state = C_TCPM_STATE_TYPEC_ERROR_RECOVERY;
    if (!protection_reset_ok) {
        tcpm_schedule_i2c_recovery(ctx);
    }
}

void tcpm_pd_abort_power_role_swap(tcpm_context_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    tcpm_pd_begin_typec_error_recovery(ctx);
}

static bool tcpm_pd_pr_swap_active_cc_is_valid(const tcpm_context_t *ctx,
                                                uint8_t cc_status)
{
    bool reported_sink_role;
    bool active_line_valid;
    if ((cc_status &
         (uint8_t)(1u << C_TCPCI_CC_STATUS_LOOKING4CONNECTION_BIT)) != 0u) {
        return false;
    }

    reported_sink_role =
        (cc_status &
         (uint8_t)(1u << C_TCPCI_CC_STATUS_CONNECT_RESULT_BIT)) != 0u;
    if (reported_sink_role != ctx->cc_result_sink) {
        return false;
    }

    if (ctx->cc_result_sink) {
        /* 本端是Sink时，活动CC的两位只要非SNK.Open(00b)就表示仍看到Rp。 */
        active_line_valid = ctx->cc_orientation_cc2
                                ? ((cc_status & C_TCPM_CC2_STATE_MASK) != 0u)
                                : ((cc_status & C_TCPM_CC1_STATE_MASK) != 0u);
    } else {
        /* 本端是Source时，活动CC必须精确报告SRC.Rd(10b)。 */
        active_line_valid =
            ctx->cc_orientation_cc2
                ? ((cc_status & C_TCPM_CC2_STATE_MASK) == C_TCPM_CC2_SRC_RD)
                : ((cc_status & C_TCPM_CC1_STATE_MASK) == C_TCPM_CC1_SRC_RD);
    }
    return active_line_valid;
}

void tcpm_pd_note_pr_swap_cc_status(tcpm_context_t *ctx)
{
    if ((ctx == NULL) || !tcpm_pd_power_role_swap_active(ctx)) {
        return;
    }
    if (tcpm_pd_pr_swap_active_cc_is_valid(ctx, ctx->cc_status)) {
        /* 10 ms窗口内恢复为当前角色的有效终端，说明只是Rp/Rd切换瞬态。 */
        ctx->pr_swap_cc_invalid = false;
        ctx->pr_swap_cc_invalid_deadline_ms = ctx->now_ms;
        return;
    }
    if (!ctx->pr_swap_cc_invalid) {
        /* 第一次Open/角色不符只启动tPDDebounce，不立即按普通detach处理。 */
        ctx->pr_swap_cc_invalid = true;
        ctx->pr_swap_cc_invalid_deadline_ms =
            ctx->now_ms + C_TCPM_PR_SWAP_CC_OPEN_DEBOUNCE_MS;
    }
}

static bool tcpm_pd_pr_swap_cc_guard_step(tcpm_context_t *ctx)
{
    if (!ctx->pr_swap_cc_invalid ||
        !tcpm_deadline_expired(ctx->now_ms,
                               ctx->pr_swap_cc_invalid_deadline_ms)) {
        return false;
    }

    /* 无效CC持续到去抖截止点后补读一次1Dh。若活动线已经恢复便继续交换；
       若仍Open/角色错误，则它不再是允许忽略的瞬态，必须安全终止交换。 */
    if ((tcpc_read8(C_TCPCI_REG_CC_STATUS, &ctx->cc_status) == TCPM_OK) &&
        tcpm_pd_pr_swap_active_cc_is_valid(ctx, ctx->cc_status)) {
        ctx->pr_swap_cc_invalid = false;
        ctx->pr_swap_cc_invalid_deadline_ms = ctx->now_ms;
        return false;
    }
    tcpm_pd_begin_typec_error_recovery(ctx);
    return true;
}

static bool tcpm_pd_set_vconn(tcpm_context_t *ctx, bool enable)
{
    uint8_t power_control;
    uint8_t target_power_control;
    const uint8_t vconn_mask =
        (uint8_t)(1u << C_TCPCI_POWER_CONTROL_ENABLE_VCONN_BIT);

    /* VCONN_Swap只允许改变POWER_CONTROL.B0。采用读改写保留B1~B7，尤其
       不能破坏B4 AutoDischargeDisconnect或B6 VBUS监测设置。 */
    if (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &power_control) != TCPM_OK) {
        return false;
    }
    target_power_control = enable
                               ? (uint8_t)(power_control | vconn_mask)
                               : (uint8_t)(power_control &
                                           (uint8_t)~vconn_mask);
    if ((target_power_control != power_control) &&
        (tcpc_write8(C_TCPCI_REG_POWER_CONTROL,
                     target_power_control) != TCPM_OK)) {
        return false;
    }
    if (tcpc_read8(C_TCPCI_REG_POWER_CONTROL, &power_control) != TCPM_OK) {
        return false;
    }
    if (((power_control & vconn_mask) != 0u) != enable) {
        return false;
    }

    ctx->vconn_source = enable;
    ctx->vconn_stable_deadline_ms =
        enable ? (ctx->now_ms + C_TCPM_VCONN_STABLE_MS) : ctx->now_ms;
    return true;
}

static void tcpm_pd_handle_vconn_swap_request(tcpm_context_t *ctx)
{
    uint8_t response;
    uint8_t tx_kind;

    /* TCPC已经使用当前MESSAGE_HEADER_INFO自动回复GoodCRC；调用本函数前，
       RECEIVE_BUFFER也已完整保存并W1C ReceiveSOP。VCONN_Swap只能从稳定
       Ready/显式合同开始，且不得覆盖正在发送的普通SOP消息。 */
    if ((ctx->state != C_TCPM_STATE_READY) ||
        (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) || !ctx->attached ||
        !ctx->cc_connected ||
        (ctx->pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT)) {
        /* 其它AMS中的碰撞不能用新回复覆盖51h/50h。接收帧已经安全消费，
           原AMS继续由其自己的TxDiscarded/超时分支处理。 */
        return;
    }

    /* VCONN_Swap优先级高于可放弃的SOP' Discover Identity。若线缆发现正在
       等响应，先结束该低优先级AMS；交换完成并成为新VCONN Source后会重新
       从IDLE启动线缆发现。 */
    if (ctx->cable_discovery_state != C_TCPM_CABLE_DISCOVERY_COMPLETE) {
        tcpm_pd_finish_cable_discovery(ctx, false);
    }

    if ((C_TCPM_VCONN_SWAP_FORCE_REJECT == 0u) &&
        (ctx->vconn_source ||
        (ctx->device_cap1_decoded.encoding_valid &&
         ctx->device_cap1_decoded.source_vconn &&
         (ctx->fault_status == 0u)))) {
        /* USB PD明确禁止当前VCONN Source用Reject或Wait拒绝VCONN_Swap。
           因此只要已经处于稳定Ready，就必须Accept并等待新Source的PS_RDY。
           本端当前不是VCONN Source，只有TCPC明确声明SourceVconn且无故障时
           才承诺接管；Accept得到GoodCRC后才实际置POWER_CONTROL.B0。 */
        response = C_TCPM_PD_MSG_ACCEPT;
        tx_kind = C_TCPM_PD_TX_VCONN_SWAP_ACCEPT;
    } else {
        /* 临时开关置1时统一Reject；关闭开关后，只有当前非VCONN Source
           才会因能力不足进入此分支。强制拒绝的协议限制见开关定义。
           Reject不改变VCONN、Power Role、Data Role、VBUS或CC方向。 */
        response = C_TCPM_PD_MSG_REJECT;
        tx_kind = C_TCPM_PD_TX_VCONN_SWAP_REJECT;
    }

    if (tcpm_pd_send_control(ctx, response, tx_kind) != TCPM_OK) {
        tcpm_enter_i2c_error(ctx);
        return;
    }
    ctx->state = (tx_kind == C_TCPM_PD_TX_VCONN_SWAP_ACCEPT)
                     ? C_TCPM_STATE_WAIT_VCONN_SWAP_ACCEPT_TX
                     : C_TCPM_STATE_WAIT_VCONN_SWAP_REJECT_TX;
}

static void tcpm_pd_handle_pr_swap_request(tcpm_context_t *ctx)
{
    uint8_t response;
    uint8_t tx_kind;
    bool target_available;
    bool current_power_stable;
    const uint8_t source_ready_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                  (1u << C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT));
    const uint8_t sink_ready_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                  (1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT));

    if ((ctx->state != C_TCPM_STATE_READY) ||
        ctx->dr_swap_request_sent ||
        (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE)) {
        /* 仅在Ready且无进行中的DR_Swap AMS时接受PR_Swap策略判断。
           TX空闲不等于AMS结束，不能覆盖正在等待的DR响应。 */
        return;
    }

    /* 收到PR_Swap即使最终回复Wait/Reject，也意味着对端正在改变或评估当前
       电源角色。原5V的稳定计时不再成立，本连接停止自动请求20V。 */
    tcpm_pd_cancel_9v_upgrade(ctx);

    ctx->pr_swap_return_state = ctx->state;
    if (!ctx->pd_data_role_initialized) {
        /* 尚未显式记录时只能是首次默认配对；在改变 Power Role 前先锁存
           当前 Data Role，之后整个 PR_Swap 都保持它不变。 */
        ctx->pd_data_role_dfp = !ctx->cc_result_sink;
        ctx->pd_data_role_initialized = true;
    }
    target_available = ctx->cc_result_sink ? ctx->power_swap_can_source
                                            : ctx->power_swap_can_sink;
    current_power_stable = ctx->cc_result_sink
                               ? (ctx->sink_path_enabled &&
                                  ctx->power_available &&
                                  ((ctx->power_status & sink_ready_mask) ==
                                   sink_ready_mask))
                               : (ctx->cc_mos_allowed &&
                                  ((ctx->power_status & source_ready_mask) ==
                                   source_ready_mask));
    if (!ctx->attached || !ctx->cc_connected ||
        (ctx->pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT)) {
        /* PR_Swap 只能从稳定的 PE_SRC_Ready/PE_SNK_Ready 和显式合同开始。
           未签约或已掉线时不能 Accept。 */
        response = C_TCPM_PD_MSG_REJECT;
        tx_kind = C_TCPM_PD_TX_PR_SWAP_REJECT;
    } else if (ctx->power_swap_busy) {
        /* 电源转换器正在启动、关闭或应用层暂时无法作决定时回复 Wait；
           Wait 不改变当前电源角色，对端可以在稍后重新请求。 */
        response = C_TCPM_PD_MSG_WAIT;
        tx_kind = C_TCPM_PD_TX_PR_SWAP_WAIT;
    } else if (!target_available || (ctx->fault_status != 0u)) {
        /* 目标电源方向确定不可用，或已有未恢复硬件故障时明确 Reject。 */
        response = C_TCPM_PD_MSG_REJECT;
        tx_kind = C_TCPM_PD_TX_PR_SWAP_REJECT;
    } else if (!current_power_stable) {
        /* 显式合同仍存在但 TCPCI 快照尚未证明当前供电路径稳定时，不能开始
           关断动作；把它视为临时条件并回复 Wait。 */
        response = C_TCPM_PD_MSG_WAIT;
        tx_kind = C_TCPM_PD_TX_PR_SWAP_WAIT;
    } else {
        response = C_TCPM_PD_MSG_ACCEPT;
        tx_kind = C_TCPM_PD_TX_PR_SWAP_ACCEPT;
        ctx->pr_swap_direction = ctx->cc_result_sink
                                     ? C_TCPM_PR_SWAP_SINK_TO_SOURCE
                                     : C_TCPM_PR_SWAP_SOURCE_TO_SINK;
    }

    if ((tx_kind == C_TCPM_PD_TX_PR_SWAP_ACCEPT) &&
        (ctx->pr_swap_direction == C_TCPM_PR_SWAP_SINK_TO_SOURCE)) {
        /* 当前为 Sink 时，旧 Source 在 PR_Swap 中会主动把 VBUS 拉低。
           必须在把 Accept 交给 TCPC 之前关闭普通 Sink 断开自动处理，
           否则 VBUSPresent 的 1->0 可能使 TCPC 停止 PD 消息交付，
           导致本端永远收不到第一个 PS_RDY。 */
        if (!tcpm_pd_set_auto_discharge(ctx, false) ||
            !tcpm_pd_clear_message_disable_disconnect()) {
            ctx->pr_swap_direction = C_TCPM_PR_SWAP_NONE;
            tcpm_pd_begin_typec_error_recovery(ctx);
            return;
        }
    }

    if (tcpm_pd_send_control(ctx, response, tx_kind) != TCPM_OK) {
        ctx->pr_swap_direction = C_TCPM_PR_SWAP_NONE;
        /* Sink->Source 在写 Accept 前已禁用自动断开。若此时
           TX 缓冲区写入失败，不能带着不完整的保护配置继续旧合同。 */
        if (tx_kind == C_TCPM_PD_TX_PR_SWAP_ACCEPT) {
            tcpm_pd_begin_typec_error_recovery(ctx);
        } else {
            tcpm_enter_i2c_error(ctx);
        }
        return;
    }
    ctx->state = C_TCPM_STATE_WAIT_PR_SWAP_RESPONSE_TX;
}

static void tcpm_pd_handle_dr_swap_request(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    if (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) {
        return;
    }

    /* 完整读RX并W1C后，用旧角色发送DR_Swap Accept；只有TxSuccess后
       才更新数据角色并尝试开放Host通路。 */
    status = tcpm_pd_send_control(ctx, C_TCPM_PD_MSG_ACCEPT,
                                  C_TCPM_PD_TX_DR_SWAP_ACCEPT);
    if (status != TCPM_OK) {
        /* 51h或50h的I2C写入失败时，Accept并未可靠提交给TCPC。保持旧
           Sink/UFP身份和关闭的数据通路，交给I2C恢复流程处理。 */
        ctx->dr_swap_accept_received = false;
        tcpm_enter_i2c_error(ctx);
        return;
    }

    /* 写TRANSMIT成功只表示TCPC开始发送，不能说明对端已经收到Accept。
       必须继续保持2Eh=04h，等ALERT.TxSuccessful证明匹配GoodCRC已返回。 */
    ctx->dr_swap_accept_received = false;
    ctx->state = C_TCPM_STATE_WAIT_DR_SWAP_ACCEPT_TX;
}

static void tcpm_pd_handle_dr_swap_reject(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    if (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) {
        return;
    }

    /* 用当前角色、版本及MessageID回复Reject；不改角色、合同或USB通路。
       PD3.0、ID=0时，Sink/DFP头00A4h，Source/DFP头01A4h。 */
    status = tcpm_pd_send_control(ctx, C_TCPM_PD_MSG_REJECT,
                                  C_TCPM_PD_TX_DR_SWAP_REJECT);
    if (status != TCPM_OK) {
        /* I2C提交失败不代表角色交换成立。不得修改2Eh、USB数据通路或供电
           合同；进入既有I2C恢复流程前仍保留当前DFP身份。 */
        tcpm_enter_i2c_error(ctx);
        return;
    }

    /* Reject写入TCPC后只等待最终TX结果。无论成功还是失败，本端都保持DFP；
       只有TxSuccessful才说明Reject获得GoodCRC，并允许递增本端MessageID。 */
    ctx->state = C_TCPM_STATE_WAIT_DR_SWAP_REJECT_TX;
}

static void tcpm_pd_schedule_active_dr_swap_retry(tcpm_context_t *ctx,
                                                   uint32_t delay_ms)
{
    ctx->dr_swap_request_sent = false;
    ctx->dr_swap_accept_received = false;
    if (ctx->dr_swap_attempt_count >= C_TCPM_DR_SWAP_MAX_ATTEMPTS) {
        /* 三次策略请求已经全部使用。失败不等价于供电合同失效：保留
           Sink MOS、MESSAGE_HEADER_INFO=04h和现有显式合同，只锁定数据角色
           交换，直到协议复位/新连接重新开始。 */
        ctx->dr_swap_retry_blocked = true;
        ctx->dr_swap_retry_deadline_ms = ctx->now_ms;
        ctx->state = C_TCPM_STATE_READY;
        return;
    }

    /* Wait使用100 ms；TxFailed、TxDiscarded和响应超时传入0，只表示允许
       下一次前台状态步骤重试，绝不在当前RX/TX处理函数中连续写51h/50h。 */
    ctx->dr_swap_retry_deadline_ms = ctx->now_ms + delay_ms;
    ctx->state = C_TCPM_STATE_WAIT_DR_SWAP_RETRY;
}

static void tcpm_pd_stop_active_dr_swap_for_connection(tcpm_context_t *ctx)
{
    /* Reject或Not_Supported表示对端本连接不接受数据角色交换。不得继续请求，
       也不得用Hard Reset、电源关断等方式强制改变结果。 */
    ctx->dr_swap_request_sent = false;
    ctx->dr_swap_accept_received = false;
    ctx->dr_swap_retry_blocked = true;
    ctx->dr_swap_retry_deadline_ms = ctx->now_ms;
    ctx->state = C_TCPM_STATE_READY;
}

typedef enum {
    C_TCPM_CABLE_RESPONSE_NONE = 0u,
    C_TCPM_CABLE_RESPONSE_ACK,
    C_TCPM_CABLE_RESPONSE_RESET_ACCEPT,
    C_TCPM_CABLE_RESPONSE_NAK,
    C_TCPM_CABLE_RESPONSE_BUSY
} tcpm_cable_response_t;

static bool tcpm_pd_cable_response_is_expected(const tcpm_context_t *ctx)
{
    /* 普通顺序下，Discover Identity的TxSuccess已先被处理，状态为
       WAIT_RESPONSE。若线缆响应很快，ReceiveSOP与TxSuccess可能形成同一
       ALERT快照；RX先处理时仍处于WAIT_TX，因此要显式认可这个组合。 */
    return (ctx->cable_discovery_state ==
            C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE) ||
           ((ctx->cable_discovery_state ==
             C_TCPM_CABLE_DISCOVERY_WAIT_TX) &&
            (ctx->pd_tx_kind == C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY) &&
            ctx->tx_result_pending &&
            tcpm_pd_tx_succeeded(ctx->tx_status));
}

static tcpm_cable_response_t tcpm_pd_classify_cable_response(
    const tcpm_context_t *ctx, uint16_t header, uint8_t readable_count)
{
    uint8_t num_data_objects;
    uint8_t command_type;
    uint32_t vdm_header;

    if (ctx->altmode.cable_reset_required) {
        /* 只接受当前SOP' Soft_Reset的Accept，不能把VDM ACK当作同步完成。 */
        return tcpm_pd_cable_response_is_expected(ctx) &&
            ctx->rx_frame_type == C_TCPCI_RX_FRAME_TYPE_SOP_PRIME &&
            readable_count == 3u && !tcpm_pd_header_is_extended(header) &&
            tcpm_pd_header_num_data_objects(header) == 0u &&
            tcpm_pd_header_message_type(header) == C_TCPM_PD_MSG_ACCEPT &&
            (header & 0x0120u) == 0x0100u &&
            tcpm_pd_header_message_id(header) == 0u &&
            (tcpm_pd_header_spec_revision(header) == C_TCPM_PD_SPEC_REV20 ||
             tcpm_pd_header_spec_revision(header) == C_TCPM_PD_SPEC_REV30)
            ? C_TCPM_CABLE_RESPONSE_RESET_ACCEPT : C_TCPM_CABLE_RESPONSE_NONE;
    }
    if (!tcpm_pd_cable_response_is_expected(ctx) ||
        (ctx->rx_frame_type != C_TCPCI_RX_FRAME_TYPE_SOP_PRIME) ||
        (readable_count < 7u) || tcpm_pd_header_is_extended(header) ||
        (tcpm_pd_header_message_type(header) !=
         C_TCPM_PD_MSG_VENDOR_DEFINED) ||
        /* SOP'由线缆插头发回端口时，PD Header.B8 Cable Plug必须为1；
           B5在SOP'中是保留位，必须为0。 */
        ((header & 0x0100u) == 0u) || ((header & 0x0020u) != 0u)) {
        return C_TCPM_CABLE_RESPONSE_NONE;
    }

    num_data_objects = tcpm_pd_header_num_data_objects(header);
    if ((num_data_objects == 0u) ||
        (readable_count != (uint8_t)(3u + 4u * num_data_objects))) {
        return C_TCPM_CABLE_RESPONSE_NONE;
    }

    /* 第一个Data Object是Structured VDM Header。按小端组合后检查：
       SVID=FF00h、VDMType=1、Command=Discover Identity(1)。Command Type
       位于B7:B6：00=Initiator、01=ACK、10=NAK、11=BUSY。 */
    vdm_header = (uint32_t)ctx->rx_packet[2] |
                 ((uint32_t)ctx->rx_packet[3] << 8u) |
                 ((uint32_t)ctx->rx_packet[4] << 16u) |
                 ((uint32_t)ctx->rx_packet[5] << 24u);
    if (((vdm_header >> 16u) != 0xFF00u) ||
        ((vdm_header & 0x00008000u) == 0u) ||
        ((vdm_header & 0x1Fu) != 0x01u)) {
        return C_TCPM_CABLE_RESPONSE_NONE;
    }

    command_type = (uint8_t)((vdm_header >> 6u) & 0x03u);
    if (command_type == 1u) {
        uint8_t product_type;

        /* ID Header VDO位于rx_packet[6..9]，Cable Plug/VPD Product Type是
           B29:B27，即最高字节的bit5:3。被动线缆需要1个产品VDO，主动线缆
           按PD3.1必须同时带Active Cable VDO1和VDO2。截短ACK不能标记有效。 */
        if (num_data_objects < 4u) {
            return C_TCPM_CABLE_RESPONSE_NONE;
        }
        product_type = (uint8_t)((ctx->rx_packet[9] >> 3u) & 0x07u);
        if ((product_type == C_TCPM_CABLE_PRODUCT_ACTIVE) &&
            (num_data_objects < 6u)) {
            return C_TCPM_CABLE_RESPONSE_NONE;
        }
        if (((product_type == C_TCPM_CABLE_PRODUCT_PASSIVE) ||
             (product_type == C_TCPM_CABLE_PRODUCT_VPD)) &&
            (num_data_objects < 5u)) {
            return C_TCPM_CABLE_RESPONSE_NONE;
        }
        return C_TCPM_CABLE_RESPONSE_ACK;
    }
    if (command_type == 2u) {
        return C_TCPM_CABLE_RESPONSE_NAK;
    }
    if (command_type == 3u) {
        return C_TCPM_CABLE_RESPONSE_BUSY;
    }
    return C_TCPM_CABLE_RESPONSE_NONE;
}

static void tcpm_pd_save_cable_identity(tcpm_context_t *ctx)
{
    uint32_t cable_vdo;
    uint8_t termination;

    ctx->cable_product_type =
        (uint8_t)((ctx->rx_packet[9] >> 3u) & 0x07u);
    memset(ctx->cable_identity_vdo, 0, sizeof(ctx->cable_identity_vdo));
    ctx->cable_current_capability = 0u;
    ctx->cable_usb_speed = 0u;
    ctx->cable_vconn_required = false;
    ctx->cable_vbus_through = false;
    ctx->cable_sop_double_prime_present = false;

    if ((ctx->cable_product_type != C_TCPM_CABLE_PRODUCT_PASSIVE) &&
        (ctx->cable_product_type != C_TCPM_CABLE_PRODUCT_ACTIVE)) {
        /* Product Type=Undefined时合法ACK只有前4个对象，并没有可读取的
           Product Type VDO；VPD的VDO布局也不等同于Cable VDO。两者只记录
           身份类型，线缆电流/速率等能力保持未知。 */
        return;
    }

    /* 调用者已确认被动/主动Cable ACK的NDO与Product Type长度匹配，所以
       第一个Cable VDO一定从rx_packet[18]开始。保留总线原始小端字节，便于
       后续DP/USB4策略继续解析版本、延时与最高VBUS等字段。 */
    memcpy(ctx->cable_identity_vdo, &ctx->rx_packet[18],
           sizeof(ctx->cable_identity_vdo));
    cable_vdo = (uint32_t)ctx->cable_identity_vdo[0] |
                ((uint32_t)ctx->cable_identity_vdo[1] << 8u) |
                ((uint32_t)ctx->cable_identity_vdo[2] << 16u) |
                ((uint32_t)ctx->cable_identity_vdo[3] << 24u);
    ctx->cable_current_capability = (uint8_t)((cable_vdo >> 5u) & 0x03u);
    ctx->cable_usb_speed = (uint8_t)(cable_vdo & 0x07u);
    termination = (uint8_t)((cable_vdo >> 11u) & 0x03u);
    ctx->cable_vconn_required = termination != 0u;

    if (ctx->cable_product_type == C_TCPM_CABLE_PRODUCT_PASSIVE) {
        /* 被动Type-C线缆按定义包含端到端VBUS，且只支持SOP'，因此这两项
           不取不存在的B4/B3字段。无电子标记线缆不会走到本函数。 */
        ctx->cable_vbus_through = true;
        ctx->cable_sop_double_prime_present = false;
    } else if (ctx->cable_product_type == C_TCPM_CABLE_PRODUCT_ACTIVE) {
        ctx->cable_vbus_through = (cable_vdo & 0x10u) != 0u;
        ctx->cable_sop_double_prime_present = (cable_vdo & 0x08u) != 0u;
        if (!ctx->cable_vbus_through) {
            /* 主动线缆没有端到端VBUS时，B6:B5按规范无效；清零防止后续
               电源策略误把保留编码当成3A/5A承载能力。 */
            ctx->cable_current_capability = 0u;
        }
    }
}

void tcpm_pd_handle_rx(tcpm_context_t *ctx)
{
    /* 接收顺序很重要：先完整读取并复制 RECEIVE_BUFFER，随后解析本地副本，最后
       才 W1C 清 ReceiveSOP。若提前清除，TCPC 可能覆盖尚未消费的数据。 */
    uint8_t readable_count;
    uint16_t receive_length;
    uint8_t packet_len;
    uint16_t header;
    tcpm_status_t read_status;
    tcpm_pd_rx_action_t rx_action;
    bool duplicate_message;
    bool remember_message_id;
    bool revision_changed;
    bool cable_message;
    tcpm_cable_response_t cable_response;

    if ((ctx == NULL) || !ctx->rx_pending) {
        return;
    }

    /* 30h在同一I²C事务中读取Count和完整消息；最后一字节才NACK/STOP。
       底层负责容量限制及超长包排空，不拆成预读Count再重读。 */
    /* 成功读取后仅使用本次Count覆盖的有效前缀；失败路径不解析缓冲。
       无需预清整个暂存区，下面仍会清rx_packet未使用的尾部。 */
    receive_length = 0u;
    read_status = tcpm_i2c_read_receive_buffer(
        g_tcpm_pd_receive_buffer,
        (uint16_t)sizeof(g_tcpm_pd_receive_buffer),
        &receive_length);
    if (read_status != TCPM_OK) {
        /* I²C失败且已读到部分Header/RDO（receive_length>=3）时，尝试EEh复位指针。
           仅读Count/Frame或地址失败不发EEh；随后均进入I²C退避恢复。 */
        if ((receive_length >= 3u) &&
            ((read_status == TCPM_ERR_NACK) ||
             (read_status == TCPM_ERR_TIMEOUT) ||
             (read_status == TCPM_ERR_BUS) ||
             (read_status == TCPM_ERR_ARB))) {
            (void)tcpc_write8(C_TCPCI_REG_COMMAND,
                              C_TCPCI_CMD_RESET_RECEIVE_BUFFER);
        }
        tcpm_enter_i2c_error(ctx);
        return;
    }
    readable_count = g_tcpm_pd_receive_buffer[0];
    if (receive_length != ((uint16_t)readable_count + 1u)) {
        /* 这是底层长度契约的防御性检查。此处 read_status 已经是 TCPM_OK，不能
           证明发生了 I2C 中途失败，因此即使长度异常也不发送 EEh。数据仍然不得
           解析、不得清 ReceiveSOP、不得根据不可信 RDO 回复 Accept/Reject。 */
        tcpm_enter_i2c_error(ctx);
        return;
    }

    if (readable_count >= C_TCPM_RECEIVE_BUFFER_READ_BYTES) {
        /* 普通短包最多Header+7个对象；超长包排空后W1C，不参与普通供电策略。
           以后支持LongMessage/Extended时须另加完整解析及能力检查。 */
        ctx->rx_frame_type = 0u;
        memset(ctx->rx_packet, 0, sizeof(ctx->rx_packet));
        if (tcpm_pd_consume_receive_alert(ctx) &&
            tcpm_pd_power_role_swap_active(ctx)) {
            /* 交换过程中无法解析的Long/Extended消息不能被普通忽略路径带过；
               数据已经完整排空并W1C后，终止不再可信的电源交接。 */
            tcpm_pd_abort_power_role_swap(ctx);
        }
        return;
    }

    ctx->rx_frame_type =
        (readable_count != 0u) ? g_tcpm_pd_receive_buffer[1] : 0u;
    packet_len = (readable_count > 0u) ? (uint8_t)(readable_count - 1u) : 0u;
    memset(ctx->rx_packet, 0, sizeof(ctx->rx_packet));
    if (packet_len != 0u) {
        memcpy(ctx->rx_packet, &g_tcpm_pd_receive_buffer[2], packet_len);
    }

    rx_action = C_TCPM_PD_RX_IGNORE;
    header = 0u;
    duplicate_message = false;
    remember_message_id = false;
    revision_changed = false;
    cable_message = false;
    cable_response = C_TCPM_CABLE_RESPONSE_NONE;
    if (ctx->attached) {
        if (readable_count >= 3u) {
            header = (uint16_t)ctx->rx_packet[0] |
                     ((uint16_t)ctx->rx_packet[1] << 8u);
            ctx->rx_message_id = tcpm_pd_header_message_id(header);
            revision_changed =
                tcpm_pd_update_partner_revision(ctx, header, readable_count);
            cable_message =
                ctx->rx_frame_type == C_TCPCI_RX_FRAME_TYPE_SOP_PRIME;
            /* 两个协议域共用“是否需要去重”的规则，但各自保存接收ID。
               GoodCRC和Soft Reset不参与普通消息去重；其它帧类型不记入任一
               SOP序列。调用点已保证Header完整，不能把这段移到长度检查前。 */
            remember_message_id =
                (cable_message ||
                 (ctx->rx_frame_type == C_TCPCI_RX_FRAME_TYPE_SOP)) &&
                !tcpm_pd_rx_is_goodcrc(header, readable_count) &&
                !tcpm_pd_rx_is_soft_reset(header, readable_count);
            if (remember_message_id) {
                duplicate_message = cable_message
                    ? (ctx->cable_rx_last_message_id_valid &&
                       (ctx->rx_message_id == ctx->cable_rx_last_message_id))
                    : (ctx->rx_last_message_id_valid &&
                       (ctx->rx_message_id == ctx->rx_last_message_id) &&
                       !((ctx->pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET) &&
                         tcpm_pd_soft_reset_response_expected(ctx)));
                /* Soft_Reset 的 TxSuccess 与新 SOP 同时上报时，旧接收 ID 已
                   跨过复位边界，不能据它丢弃 Accept0。这里只跳过去重比较，
                   不提前提交 TX/复位状态；仍经正常报头检查和成功 W1C 后推进。
                   Failed/Discarded 不满足该边界，SOP' 仍使用独立去重记录。 */
            }
            if (cable_message && !duplicate_message) {
                cable_response = tcpm_pd_classify_cable_response(
                    ctx, header, readable_count);
            }
        }
        if (duplicate_message) {
            /* 重传包仍要走下方ReceiveSOP W1C，但不得再次进入策略分类器。 */
            rx_action = C_TCPM_PD_RX_IGNORE;
        } else if (cable_message) {
            /* SOP'由上面的独立线缆分类器处理。这里不能落入普通Source/Sink
               分类器，否则SOP'的Cable Plug位会被误作Power Role并触发恢复。 */
            rx_action = C_TCPM_PD_RX_IGNORE;
        } else if (tcpm_pd_power_role_swap_active(ctx)) {
            rx_action =
                tcpm_pd_classify_pr_swap_packet(ctx, header, readable_count);
        } else if (tcpm_pd_vconn_swap_active(ctx)) {
            /* Accept确认后的VCONN交接是一条独立AMS。旧VCONN Source只接受
               对端PS_RDY；其它普通SOP帧不能落入Source/Sink分类器并覆盖状态。 */
            rx_action = tcpm_pd_classify_vconn_swap_packet(
                ctx, header, readable_count);
        } else if (ctx->cc_result_sink) {
            if (readable_count >= 3u) {
                rx_action =
                    tcpm_pd_handle_sink_packet(ctx, header, readable_count);
            }
        } else {
            /* Source 分支与Sink一致，由分类函数统一处理：count=0..2 的截短帧
               静默消费；只有Header完整后NDO与实际字节数矛盾，才进入
               PROTOCOL_ERROR。 */
            rx_action =
                tcpm_pd_classify_source_packet(ctx, header, readable_count);
        }
    }

    if (!tcpm_pd_consume_receive_alert(ctx)) {
        return;
    }
    if (remember_message_id && !duplicate_message && cable_message) {
        /* 与普通SOP相同，只有RX数据已保存且ReceiveSOP W1C成功后，才提交
           SOP'上一条接收MessageID。 */
        ctx->cable_rx_last_message_id = tcpm_pd_header_message_id(header);
        ctx->cable_rx_last_message_id_valid = true;
    } else if (remember_message_id && !duplicate_message) {
        /* 只有完整消费并成功W1C后才提交“上一条已交付MessageID”。若W1C失败，
           同一缓冲下一轮仍需重读，不能提前把它误判为已经处理的重复包。 */
        ctx->rx_last_message_id = tcpm_pd_header_message_id(header);
        ctx->rx_last_message_id_valid = true;
    }
    if (rx_action == C_TCPM_PD_RX_PR_SWAP_PROTOCOL_ERROR) {
        /* Soft_Reset也会在交换门控中来到这里：Accept一旦已提交，不能清编号后
           回READY继续半途的电源动作，只能完成Type-C ErrorRecovery。 */
        tcpm_pd_abort_power_role_swap(ctx);
        return;
    }
    if (rx_action == C_TCPM_PD_RX_PROTOCOL_ERROR) {
        if (ctx->altmode.mux_owned) tcpm_board_disable_usb_data_path();
        /* 不可中断电源转换中的非预期消息已经完成RX读取和W1C；下一轮由
           PROTOCOL_ERROR状态只发送一次Hard Reset，不能在此轮连续操作。 */
        ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        return;
    }
    if (revision_changed &&
        (tcpc_write8(C_TCPCI_REG_MESSAGE_HEADER_INFO,
                     tcpm_pd_message_header_info(ctx)) != TCPM_OK)) {
        /* TCPC自动GoodCRC身份若未同步到新版本，后续任何回复都可能无效。
           普通协商转I2C恢复；交换期则必须先关闭电源路径。 */
        if (tcpm_pd_power_role_swap_active(ctx)) {
            tcpm_pd_abort_power_role_swap(ctx);
        } else {
            tcpm_enter_i2c_error(ctx);
        }
        return;
    }
    if (((rx_action == C_TCPM_PD_RX_VCONN_SWAP_ACCEPT_RESPONSE) ||
         (rx_action == C_TCPM_PD_RX_VCONN_SWAP_WAIT_RESPONSE) ||
         (rx_action == C_TCPM_PD_RX_VCONN_SWAP_REJECT_RESPONSE) ||
         (rx_action == C_TCPM_PD_RX_VCONN_SWAP_NOT_SUPPORTED_RESPONSE)) &&
        (ctx->pd_tx_kind == C_TCPM_PD_TX_VCONN_SWAP_REQUEST) &&
        ctx->tx_result_pending) {
        /* 快速响应可与请求的TxSuccess形成同一ALERT快照。ReceiveSOP已经完整
           读取并W1C，现在先提交TxSuccess对应的本端MessageID并进入响应等待，
           再执行下面Accept/Wait/Reject策略；绝不能让旧TX结果留到下一条
           PS_RDY后被错误匹配。分类器只会在TX快照确为成功时进入这里。 */
        tcpm_pd_handle_tx_result(ctx);
    }
    if (((ctx->pd_tx_kind == C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY) ||
         (ctx->pd_tx_kind == C_TCPM_PD_TX_PARTNER_IDENTITY)) &&
        ctx->tx_result_pending) {
        /* SOP'发送过程中到达任何接收消息时，ALERT可能同时含有TX结果。
           ReceiveSOP已经在上面完整读取并最后W1C，现在可以先消费线缆TX结果、
           释放发送种类。这样高优先级的普通SOP PR_Swap/Soft_Reset等处理分支
           能够立即使用TX缓冲区，而不会因为旧cable tx_kind仍非NONE而漏回复。 */
        tcpm_pd_handle_tx_result(ctx);
    }
    if (duplicate_message) {
        return;
    }
    if (rx_action == C_TCPM_PD_RX_PARTNER_IDENTITY) {
        /* RX已完整保存并联合W1C，同快照TX成功也已结算，再按当前VDM命令推进。
           Identity只保存身份；DP Configure ACK才允许模块打开DP/HPD。 */
        if ((ctx->rx_packet[0] & 0x1Fu) == C_TCPM_PD_MSG_NOT_SUPPORTED) {
            /* 控制消息无Data Object，不能读取上条VDM残留的rx_packet[2]。 */
            tcpm_altmode_failed(ctx);
        } else if ((ctx->rx_packet[2] & 0xC0u) == 0x40u) {
            if (ctx->altmode.stage != TCPM_ALT_IDENTITY) {
                tcpm_altmode_discovery_ack(ctx);
            } else {
                memcpy(ctx->partner_identity_header, &ctx->rx_packet[6], 4u);
                ctx->altmode.svdm_version = ctx->rx_packet[3] & 0x60u;
                ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_VALID;
            }
        } else if ((ctx->rx_packet[2] & 0xC0u) == 0xC0u) {
            /* Enter/Exit不允许BUSY：按失败结束；普通发现/Status可有限退避。 */
            if (ctx->altmode.stage == TCPM_ALT_ENTER || ctx->altmode.stage == TCPM_ALT_EXIT)
                tcpm_altmode_failed(ctx);
            else tcpm_pd_retry_partner_discovery(ctx);
        } else {
            tcpm_altmode_failed(ctx);
        }
        return;
    }
    if (rx_action == C_TCPM_PD_RX_DP_ATTENTION) {
        /* Attention无响应；已保存RX并W1C，只更新本模式状态，不抢占在途TX。 */
        tcpm_altmode_attention(ctx);
        return;
    }
    if ((rx_action != C_TCPM_PD_RX_IGNORE) &&
        !(((rx_action == C_TCPM_PD_RX_SEND_SVDM_NAK) ||
           (rx_action == C_TCPM_PD_RX_SEND_IDENTITY_ACK) ||
           (rx_action == C_TCPM_PD_RX_SEND_SVIDS_ACK) ||
           (rx_action == C_TCPM_PD_RX_SEND_MODES_ACK)) &&
          ((ctx->partner_discovery_state ==
                C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX) ||
           (ctx->partner_discovery_state ==
                C_TCPM_PARTNER_DISCOVERY_RETRY)))) {
        /* 已经发送出去或正在等待响应的发现AMS被其它策略消息抢占后必须终止。
           WAIT_SINK_TX/RETRY尚未发出本端VDM，合法的VCONN/PR/DR等对端AMS
           只应让路；Soft Reset还能终止已经发出的查询。两者都记录为待重启，
           等高优先级AMS完整结束后从安全阶段重新仲裁，而不是续等旧ACK。 */
        if ((((ctx->partner_discovery_state ==
                  C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX) ||
              (ctx->partner_discovery_state ==
                  C_TCPM_PARTNER_DISCOVERY_RETRY)) ||
             (rx_action == C_TCPM_PD_RX_SOFT_RESET) ||
             (rx_action == C_TCPM_PD_RX_SEND_SOFT_RESET)) &&
            tcpm_pd_partner_discovery_can_restart(ctx)) {
            ctx->partner_discovery_restart_pending = true;
        }
        tcpm_pd_abort_partner_discovery(ctx);
    }
    if (cable_message) {
        if (cable_response == C_TCPM_CABLE_RESPONSE_RESET_ACCEPT) {
            /* TX成功和RX/W1C均已完成；Accept0计入线缆接收去重，
               下一条Discover Identity使用线缆发送ID0，普通SOP序号不动。 */
            ctx->altmode.cable_reset_required = false;
            ctx->cable_tx_message_id = 0u;
            ctx->cable_rx_last_message_id = 0u;
            ctx->cable_rx_last_message_id_valid = true;
            ctx->cable_discovery_attempt_count = 0u;
            ctx->cable_discovery_state = C_TCPM_CABLE_DISCOVERY_IDLE;
            ctx->cable_discovery_deadline_ms = ctx->now_ms;
        } else if (cable_response == C_TCPM_CABLE_RESPONSE_ACK) {
            /* 保存完整Cable Identity与后续Alt Mode会使用的紧凑能力摘要；
               当前RDO仍受既有3A板级上限约束，不因读到5A线缆自动提流。 */
            tcpm_pd_save_cable_identity(ctx);
            tcpm_pd_finish_cable_discovery(ctx, true);
        } else if (cable_response == C_TCPM_CABLE_RESPONSE_NAK) {
            tcpm_pd_finish_cable_discovery(ctx, false);
        } else if (cable_response == C_TCPM_CABLE_RESPONSE_BUSY) {
            if (ctx->state ==
                C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY) {
                /* 首次Source能力不能因线缆BUSY等待多轮50ms。先按3A安全能力
                   建立合同；合同后仍可由正常Ready流程重新查询线缆。 */
                tcpm_pd_finish_cable_discovery(ctx, false);
            } else if (ctx->cable_busy_count <
                       C_TCPM_VDM_BUSY_MAX_COUNT) {
                ++ctx->cable_busy_count;
                tcpm_pd_schedule_cable_discovery_retry(
                    ctx, C_TCPM_VDM_BUSY_RETRY_MS);
            } else {
                tcpm_pd_finish_cable_discovery(ctx, false);
            }
        }
        /* 未识别的SOP'消息也已经安全读完并W1C，但不改变普通SOP合同。 */
        return;
    }
    if ((ctx->pd_tx_kind == C_TCPM_PD_TX_SINK_CAP) &&
        ((rx_action == C_TCPM_PD_RX_SOFT_RESET) ||
         (rx_action == C_TCPM_PD_RX_PR_SWAP) ||
         (rx_action == C_TCPM_PD_RX_DR_SWAP_REQUEST) ||
         (rx_action == C_TCPM_PD_RX_DR_SWAP_REJECT) ||
         (rx_action == C_TCPM_PD_RX_DR_SWAP_ACCEPT) ||
         (rx_action == C_TCPM_PD_RX_DR_SWAP_WAIT) ||
         (rx_action == C_TCPM_PD_RX_DR_SWAP_REJECT_RESPONSE) ||
         (rx_action == C_TCPM_PD_RX_DR_SWAP_NOT_SUPPORTED) ||
         (rx_action == C_TCPM_PD_RX_SEND_SOFT_RESET) ||
         (rx_action == C_TCPM_PD_RX_PR_SWAP_PROTOCOL_ERROR))) {
        /* 新RX若改变当前AMS，就取消旧Sink_Capabilities回复重试；不能用旧响应
           覆盖Soft Reset、PR/DR交换等新策略。 */
        ctx->sink_cap_reply_invalidated = true;
        if (ctx->tx_result_pending) {
            /* 旧SinkCap若已TxSuccess仍须提交ID；失败不递增。消费旧TX记录，
               避免随后覆盖新AMS的发送种类与结果。 */
            if (((ctx->tx_status & C_TCPCI_ALERT_TX_FAILED_OR_DISCARDED) ==
                 0u) &&
                ((ctx->tx_status & C_TCPCI_ALERT_TX_SUCCESS) != 0u)) {
                tcpm_pd_commit_sop_message_id(ctx);
            }
            ctx->tx_status = 0u;
            ctx->tx_result_pending = false;
            ctx->pd_tx_kind = C_TCPM_PD_TX_NONE;
        }
    }
    /* RX分类已经确定唯一动作；switch避免逐项重复比较。
       每个case独立结束；完整RX、联合W1C及旧TX结算仍在此前执行。 */
    switch (rx_action) {
    case C_TCPM_PD_RX_SOFT_RESET: {
        tcpm_pd_handle_source_soft_reset(ctx);
        break;
    }
    case C_TCPM_PD_RX_SOFT_RESET_ACCEPT: {
        /* Accept可能与Soft_Reset的TxSuccess形成同一ALERT快照。RX必须先读，
           此处再一次性消费已经W1C的TX结果，防止下一轮旧结果把状态重新
           覆盖成WAIT_SOFT_RESET_ACCEPT。失败位存在时分类器不会进入这里。 */
        if ((ctx->pd_tx_kind == C_TCPM_PD_TX_SOFT_RESET) &&
            ctx->tx_result_pending) {
            ctx->tx_status = 0u;
            ctx->tx_result_pending = false;
            ctx->pd_tx_kind = C_TCPM_PD_TX_NONE;
        }
        tcpm_pd_finish_initiated_soft_reset(ctx);
        break;
    }
    case C_TCPM_PD_RX_SEND_SOFT_RESET: {
        tcpm_pd_start_soft_reset(ctx);
        break;
    }
    case C_TCPM_PD_RX_SEND_IDENTITY_ACK:
    case C_TCPM_PD_RX_SEND_SVIDS_ACK:
    case C_TCPM_PD_RX_SEND_MODES_ACK:
    case C_TCPM_PD_RX_SEND_SVDM_NAK: {
        uint8_t vdm_reply[16];
        uint8_t reply_size;
        uint8_t tx_kind;
        bool ack;
        bool resume_partner_discovery;

        /* 只有 CommandType=Initiator(00b) 的 Structured VDM 请求才能收到
           SVDM ACK/NAK。ACK/NAK/BUSY 都是“响应”，响应后绝不能再回复另一条
           响应，否则两端可能形成 ACK->NAK 或 NAK->NAK 的错误往返。
           分类入口已有同样判断；这里在真正写 51h/50h 前再次校验，防止
           异常接收快照或后续代码改动把响应误送入本分支。 */
        if (((ctx->rx_packet[3] & 0x80u) == 0u) ||
            ((ctx->rx_packet[2] & 0xC0u) != 0u)) {
            return;
        }

        ack = rx_action != C_TCPM_PD_RX_SEND_SVDM_NAK;

        /* Source为普通SOP主动发现准备SinkTxNG的18ms窗口时，对端可能先发来
           一条需要回复的VDM请求。回复该请求只是在本端真正发送Identity之前
           暂时让路，不能把尚未开始的主动发现永久标记为DONE。NAK获得最终
           TX结果后再恢复Rp并重新仲裁，之后仍发送本端的Discover Identity。 */
        resume_partner_discovery =
            (ctx->partner_discovery_state ==
                 C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX) ||
            (ctx->partner_discovery_state ==
                 C_TCPM_PARTNER_DISCOVERY_RETRY);

        /* 上一笔回复的TxSuccess可能和新VDM同为0044h：RX已经保存并联合
           W1C，现在先结束旧TX、提交其MessageID，再组装本次NAK。
           若旧TX结果使状态离开Ready（例如转入等待Request或错误恢复），
           当前消息不能再抢占它；尚无最终TX结果时同样不覆盖发送缓冲。 */
        if (ctx->tx_result_pending && (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE)) {
            tcpm_pd_handle_tx_result(ctx);
        }
        if ((ctx->state != C_TCPM_STATE_READY) ||
            (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) || ctx->tx_result_pending) {
            return;
        }
        /* NAK只返回一个VDM Header并保留请求的SVID/OPOS。三种发现ACK均用
           OPOS=0；收到2.1请求时返回本端实际支持的2.0，不能虚报2.1能力。 */
        vdm_reply[0] = (uint8_t)((ctx->rx_packet[2] & 0x1Fu) |
                                 (ack ? 0x40u : 0x80u));
        vdm_reply[1] = (uint8_t)(0x80u |
                                 tcpm_altmode_svdm_reply_version(
                                     ctx->pd_spec_revision,
                                     ctx->rx_packet[3]) |
                                 (ack ? 0u : (ctx->rx_packet[3] &
                                              TCPM_SVDM_OPOS_MASK)));
        vdm_reply[2] = ctx->rx_packet[4];
        vdm_reply[3] = ctx->rx_packet[5];
        reply_size = 4u;
        tx_kind = C_TCPM_PD_TX_SVDM_NAK;
        if (rx_action == C_TCPM_PD_RX_SEND_IDENTITY_ACK) {
            memcpy(&vdm_reply[4], g_tcpm_pd_identity_vdos,
                   sizeof(g_tcpm_pd_identity_vdos));
            reply_size = sizeof(vdm_reply);
            tx_kind = C_TCPM_PD_TX_SVDM_ACK;
        } else if (rx_action == C_TCPM_PD_RX_SEND_SVIDS_ACK) {
            /* 一个SVID VDO先放高16位FF01h，再以低16位0000h结束列表。 */
            vdm_reply[4] = 0u; vdm_reply[5] = 0u;
            vdm_reply[6] = (uint8_t)TCPM_DP_SVID;
            vdm_reply[7] = (uint8_t)(TCPM_DP_SVID >> 8u);
            reply_size = 8u;
            tx_kind = C_TCPM_PD_TX_SVDM_ACK;
        } else if (rx_action == C_TCPM_PD_RX_SEND_MODES_ACK) {
            /* 只公开一个DP模式：本端DFP_D母座、原生DP、USB及C/D/E。 */
            vdm_reply[4] = (uint8_t)TCPM_DP_LOCAL_MODE_VDO;
            vdm_reply[5] = (uint8_t)(TCPM_DP_LOCAL_MODE_VDO >> 8u);
            vdm_reply[6] = (uint8_t)(TCPM_DP_LOCAL_MODE_VDO >> 16u);
            vdm_reply[7] = (uint8_t)(TCPM_DP_LOCAL_MODE_VDO >> 24u);
            reply_size = 8u;
            tx_kind = C_TCPM_PD_TX_SVDM_ACK;
        }
        if (tcpm_pd_send_sop(ctx, C_TCPM_PD_MSG_VENDOR_DEFINED, vdm_reply,
                             reply_size, tx_kind) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
        } else if (resume_partner_discovery) {
            /* 先给本次VDM回复留下完整TX结果窗口。若30ms内没有最终告警，既有
               TX超时路径会执行Soft Reset；正常完成后则重新开始主动发现。 */
            ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_RETRY;
            ctx->partner_discovery_deadline_ms =
                ctx->now_ms + C_TCPM_PD_TX_RESULT_TIMEOUT_MS;
        }
        break;
    }
    case C_TCPM_PD_RX_SEND_NOT_SUPPORTED: {
        /* 仅由PD3.x分类器产生。先完整读取并W1C，再用当前角色和本地SOP
           MessageID发送Not_Supported；失败不改变合同或任何角色。 */
        if ((ctx->pd_tx_kind == C_TCPM_PD_TX_NONE) &&
            (tcpm_pd_send_control(ctx, C_TCPM_PD_MSG_NOT_SUPPORTED,
                                  C_TCPM_PD_TX_NOT_SUPPORTED) != TCPM_OK)) {
            tcpm_enter_i2c_error(ctx);
        }
        break;
    }
    case C_TCPM_PD_RX_GET_SOURCE_CAP_AS_SINK: {
        if ((ctx->pd_tx_kind == C_TCPM_PD_TX_NONE) &&
            (tcpm_pd_reply_source_capabilities_as_sink(ctx) != TCPM_OK)) {
            tcpm_enter_i2c_error(ctx);
        }
        break;
    }
    case C_TCPM_PD_RX_GET_SINK_CAP: {
        if ((ctx->pd_tx_kind == C_TCPM_PD_TX_NONE) &&
            (tcpm_pd_send_sink_capabilities(ctx, false) != TCPM_OK)) {
            tcpm_enter_i2c_error(ctx);
        }
        break;
    }
    case C_TCPM_PD_RX_VCONN_SWAP_REQUEST: {
        /* 必须在 30h 完整读取且 ReceiveSOP 已 W1C 后才发回复；这样不会因
           先清告警而丢失VCONN_Swap帧，也不会重复处理同一接收缓冲区。 */
        tcpm_pd_handle_vconn_swap_request(ctx);
        break;
    }
    case C_TCPM_PD_RX_VCONN_SWAP_PS_RDY: {
        /* 本端是原VCONN Source。新的VCONN Source发出PS_RDY即表示它已经
           建立供电；本端必须在tVCONNSourceOff内关闭B0，不再发送第二条
           PS_RDY。Power/Data Role、VBUS合同和CC方向全部保持原值。 */
        if (!tcpm_pd_set_vconn(ctx, false)) {
            tcpm_enter_i2c_error(ctx);
        } else {
            ctx->vconn_swap_deadline_ms = ctx->now_ms;
            tcpm_pd_finish_cable_discovery(ctx, false);
            ctx->state = C_TCPM_STATE_READY;
        }
        break;
    }
    case C_TCPM_PD_RX_VCONN_SWAP_ACCEPT_RESPONSE: {
        /* 本端主动请求取得VCONN，Accept已完整保存并W1C；从此才允许置B0。
           开关命令回读成功只证明寄存器配置生效，仍须等POWER_STATUS.B1确认
           实际供电后，才能发送本次交换唯一的PS_RDY。 */
        ctx->vconn_swap_request_sent = false;
        ctx->pd_wait_deadline_ms = ctx->now_ms;
        ctx->vconn_swap_deadline_ms =
            ctx->now_ms + C_TCPM_VCONN_SOURCE_ON_TIMEOUT_MS;
        if (!tcpm_pd_set_vconn(ctx, true)) {
            tcpm_enter_i2c_error(ctx);
        } else {
            ctx->state = C_TCPM_STATE_VCONN_SWAP_WAIT_VCONN_ON;
        }
        break;
    }
    case C_TCPM_PD_RX_VCONN_SWAP_WAIT_RESPONSE: {
        /* Wait表示对端暂时不能交出VCONN；保持现有合同和VCONN角色，经过
           100ms后使用已经因Request TxSuccess递增的新MessageID有限重试。 */
        tcpm_pd_schedule_active_vconn_swap_retry(ctx);
        break;
    }
    case C_TCPM_PD_RX_VCONN_SWAP_REJECT_RESPONSE:
    case C_TCPM_PD_RX_VCONN_SWAP_NOT_SUPPORTED_RESPONSE: {
        /* 对端明确拒绝或不支持交换。本连接不再请求，也不以Hard Reset强迫
           对端；只放弃依赖SOP'身份信息的后续线缆发现。 */
        tcpm_pd_stop_active_vconn_swap_for_connection(ctx);
        break;
    }
    case C_TCPM_PD_RX_PR_SWAP: {
        /* PR_Swap 的响应必须等 RECEIVE_BUFFER 已完整复制且 ReceiveSOP 已 W1C
           后发送，避免清告警失败时对同一请求重复回复。具体实时条件与电源
           时序由下方 tcpm_pd_handle_pr_swap_request() 处理。 */
        tcpm_pd_handle_pr_swap_request(ctx);
        break;
    }
    case C_TCPM_PD_RX_DR_SWAP_REQUEST: {
        /* 被动DR_Swap与主动请求的顺序不同：对端请求已由TCPC用旧的
           Sink/UFP身份自动回复GoodCRC；本端必须先保存消息并清ReceiveSOP，
           然后才可发送Accept，绝不能在Accept得到GoodCRC前写2Eh=0Ch。 */
        tcpm_pd_handle_dr_swap_request(ctx);
        break;
    }
    case C_TCPM_PD_RX_DR_SWAP_REJECT: {
        /* 本端已经是DFP。接收消息已安全保存并清除ReceiveSOP后，再用当前
           Sink/Source Power Role发送Reject；本路径绝不触碰数据或供电角色。 */
        tcpm_pd_handle_dr_swap_reject(ctx);
        break;
    }
    case C_TCPM_PD_RX_DR_SWAP_ACCEPT: {
        /* Accept已完整保存且W1C成功；先记录结果，由数据角色更新状态执行2Eh写入。
           若同快照还有TxSuccess，后续只结算发送结果，不覆盖Accept状态。 */
        ctx->dr_swap_request_sent = false;
        ctx->dr_swap_response_received = true;
        ctx->dr_swap_accept_received = true;
        ctx->pd_wait_deadline_ms = ctx->now_ms;
        ctx->state = C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED;
        break;
    }
    case C_TCPM_PD_RX_DR_SWAP_WAIT: {
        /* TCPC已经用旧Sink/UFP身份自动回复GoodCRC，完整Wait也已保存并W1C。
           当前AMS结束；若仍有次数，至少100 ms后重新完整写51h和50h。 */
        ctx->dr_swap_response_received = true;
        tcpm_pd_schedule_active_dr_swap_retry(
            ctx, C_TCPM_DR_SWAP_WAIT_RETRY_MS);
        break;
    }
    case C_TCPM_PD_RX_DR_SWAP_REJECT_RESPONSE:
    case C_TCPM_PD_RX_DR_SWAP_NOT_SUPPORTED: {
        /* 两种确定性否定响应都结束本连接的主动DR_Swap；TxSuccess若与响应
           同快照到达，下一轮仍会只补做MessageID递增，不覆盖该终止状态。 */
        ctx->dr_swap_response_received = true;
        tcpm_pd_stop_active_dr_swap_for_connection(ctx);

        break;
    }
    default:
        /* 保持原有优先级：先推进Sink合同，再判断Source侧的能力/Request回复。 */
        if (ctx->cc_result_sink &&
            !tcpm_pd_power_role_swap_active(ctx)) {
            if (ctx->pd_contract_state == C_TCPM_PD_CONTRACT_ACCEPT_RECEIVED) {
                /* RX已完整保存并W1C，Accept意味着Source即将改变VBUS。暂停旧
                   合同报警，并把断开门限降回3.5V，兼容升压和以后可能的降压。
                   Sink MOS继续开启；新的目标门限只能在PS_RDY与物理确认后写入。 */
                if (!tcpm_vbus_protection_reset(ctx)) {
                    tcpm_schedule_i2c_recovery(ctx);
                    return;
                }
                ctx->state = C_TCPM_STATE_WAIT_PS_RDY;
            } else if (ctx->pd_contract_state ==
                       C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED) {
                tcpm_pd_commit_sink_contract(ctx);
            }
        } else if (rx_action == C_TCPM_PD_RX_GET_SOURCE_CAP) {
            /* 必须在当前 ReceiveSOP 已 W1C 后再使用 TX 缓冲区。若已有消息仍在
               等待最终 TX 告警，不覆盖缓冲区；对端可在之后再次请求能力。 */
            if ((ctx->pd_tx_kind == C_TCPM_PD_TX_NONE) &&
                (tcpm_pd_send_source_caps_5v(ctx) != TCPM_OK)) {
                tcpm_enter_i2c_error(ctx);
            }
        } else if ((rx_action == C_TCPM_PD_RX_REQUEST) &&
                   (ctx->pd_tx_kind == C_TCPM_PD_TX_NONE) &&
                   (ctx->advertised_pdo_count != 0u)) {
            /* Source 发送计数在 Soft Reset 后不一定停在 1；只要收到完整 Request，
               且最新 Source_Capabilities 已成功收到 GoodCRC，就应使用当前
               MessageID 回复 Accept 或 Reject。 */
            tcpm_pd_answer_source_request(ctx);
        }
        break;
    }
}

static void tcpm_pd_commit_source_contract(tcpm_context_t *ctx)
{
    ctx->source_contract_pending = false;
    ctx->active_voltage_50mv = 100u;
    ctx->active_current_10ma = ctx->source_request_current_10ma;
    ctx->selected_pdo = 1u;
    ctx->power_capability_valid = true;
    ctx->pd_contract_state = C_TCPM_PD_CONTRACT_EXPLICIT;
    ctx->state = C_TCPM_STATE_PE_SRC_READY;
}

static bool tcpm_pd_source_active_cc_has_rd(const tcpm_context_t *ctx,
                                             uint8_t cc_status)
{
    /* Source Capability 重发前不能只相信旧的 attached 标志，必须重新读取 1Dh。
       tcpm_cc_is_source_attached() 先排除 Looking4Connection 和 Sink 角色；随后
       再按初次 attach 锁定的方向检查有效 CC，避免 CC1 已 Open 却因为 CC2 上
       出现其他电平而误判仍连接。常见有效值为 CC1=02h、CC2=08h。 */
    if (!tcpm_cc_is_source_attached(cc_status)) {
        return false;
    }
    if (ctx->cc_orientation_cc2) {
        return (cc_status & C_TCPM_CC2_STATE_MASK) == C_TCPM_CC2_SRC_RD;
    }
    return (cc_status & C_TCPM_CC1_STATE_MASK) == C_TCPM_CC1_SRC_RD;
}

void tcpm_pd_handle_tx_result(tcpm_context_t *ctx)
{
    /* 发送成功不等于写 TRANSMIT 成功。只有 TCPC 通过 ALERT 回报成功后，PD 消息
       编号和供电协商状态才允许前进。 */
    uint8_t tx_status;
    uint8_t tx_kind;
    bool discarded;
    bool succeeded;

    if ((ctx == NULL) || !ctx->tx_result_pending) {
        return;
    }

    /* Task 5 已把 TCPC 的最终 TX 结果快照按实际置位位精确 W1C；这里保持
       汇编的 Failed/Discarded 优先级，再按发送种类推进 MessageID 与策略状态。
       TCPC 内部 RetryCounter 的中间尝试不会进入本函数，多 bit 异常也不能被
       TxSuccess 掩盖。 */
    tx_status = ctx->tx_status;
    tx_kind = ctx->pd_tx_kind;
    discarded = (tx_status & C_TCPCI_ALERT_TX_DISCARDED) != 0u;
    succeeded = tcpm_pd_tx_succeeded(tx_status);

    ctx->tx_status = 0u;
    ctx->tx_result_pending = false;
    ctx->pd_tx_kind = C_TCPM_PD_TX_NONE;

    /* 普通SOP成功统一提交ID；失败、未知TX种类及独立SOP'序列不递增。
       Soft Reset使用专门复位规则；PR_Swap Accept保留原硬件准备后的提交点。 */
    if (succeeded) {
        switch (tx_kind) {
        case C_TCPM_PD_TX_REQUEST:
        case C_TCPM_PD_TX_SOURCE_CAP:
        case C_TCPM_PD_TX_SVDM_NAK:
        case C_TCPM_PD_TX_SVDM_ACK:
        case C_TCPM_PD_TX_VCONN_SWAP_REJECT:
        case C_TCPM_PD_TX_ACCEPT:
        case C_TCPM_PD_TX_REJECT:
        case C_TCPM_PD_TX_SINK_CAP:
        case C_TCPM_PD_TX_DR_SWAP:
        case C_TCPM_PD_TX_DR_SWAP_ACCEPT:
        case C_TCPM_PD_TX_VCONN_SWAP_REQUEST:
        case C_TCPM_PD_TX_VCONN_SWAP_ACCEPT:
        case C_TCPM_PD_TX_VCONN_SWAP_PS_RDY:
        case C_TCPM_PD_TX_PR_SWAP_REJECT:
        case C_TCPM_PD_TX_PR_SWAP_SRC_TO_SNK_PS_RDY:
        case C_TCPM_PD_TX_PR_SWAP_SNK_TO_SRC_PS_RDY:
        case C_TCPM_PD_TX_SOURCE_PS_RDY:
        case C_TCPM_PD_TX_SOURCE_CAP_RESPONSE:
        case C_TCPM_PD_TX_NOT_SUPPORTED:
        case C_TCPM_PD_TX_DR_SWAP_REJECT:
        case C_TCPM_PD_TX_PR_SWAP_WAIT:
            tcpm_pd_commit_sop_message_id(ctx);
            break;
        default:
            break;
        }
    }

    switch (tx_kind) {
    case C_TCPM_PD_TX_REQUEST:
        if (!succeeded) {
            if (ctx->sink_9v_request_in_progress) {
                /* TxFailed/TxDiscarded表示本次20V Request没有获得匹配GoodCRC。
                   当前回退合同在本次发送之前已经成立，不能套用首次协商失败的
                   REQUEST_TX_ERROR->Hard Reset路径。 */
                tcpm_pd_finish_9v_request_keep_5v(ctx);
                break;
            }
            ctx->request_sent = false;
            ctx->pd_contract_state = C_TCPM_PD_CONTRACT_NONE;
            ctx->state = C_TCPM_STATE_REQUEST_TX_ERROR;
        } else {
            /* Request成功的ID已在入口提交；即使RX先处理了Accept，也必须且只能递增一次。 */
            if ((ctx->pd_contract_state !=
                 C_TCPM_PD_CONTRACT_ACCEPT_RECEIVED) &&
                (ctx->state == C_TCPM_STATE_WAIT_REQUEST_TX)) {
                /* 从 GoodCRC 对应的 TxSuccess 时刻启动 SenderResponseTimer。
                   若 RX 已先处理 Accept/Reject/Wait，状态已离开 WAIT_REQUEST_TX，
                   ID已在入口提交，绝不能覆盖已经识别出的响应结果。 */
                ctx->pd_wait_deadline_ms =
                    ctx->now_ms + C_TCPM_SENDER_RESPONSE_TIMEOUT_MS;
                ctx->pd_contract_state = C_TCPM_PD_CONTRACT_REQUEST_DELIVERED;
                /* TxSuccess只证明Request获得匹配GoodCRC，尚不代表20V合同已
                   生效。20V升级必须继续保留原合同和Sink MOS，等待适配器的
                   Accept、Reject或Wait；状态别名复用同一套协议超时逻辑。 */
                ctx->state = ctx->sink_9v_request_in_progress
                                 ? C_TCPM_STATE_WAIT_9V_ACCEPT
                                 : C_TCPM_STATE_WAIT_SOURCE_RESPONSE;
            }
        }
        break;

    case C_TCPM_PD_TX_SOURCE_CAP:
        if (!succeeded) {
            /* SourceCap最终失败只计数并按100ms退避有限重发，保留Type-C 5V及接收。
               不提交PDO，不发送PS_RDY/Hard Reset；达到上限停止自动广播。 */
            if (ctx->source_caps_counter < 0xFFu) {
                ++ctx->source_caps_counter;
            }
            if (ctx->source_caps_counter >= C_TCPM_SOURCE_CAP_RETRY_LIMIT) {
                /* 达到 nCapsCount 后停止自动广播，但仍保持普通 Type-C Source。
                   这里不发送 PS_RDY（尚无合同）、不发 Hard Reset，也不关闭 5 V；
                   对端可能只是没有启用 PD 接收。Detach/Hard Reset/重新初始化会
                   清零计数并在新的连接/协议会话中重新开始发现过程。 */
                ctx->state = C_TCPM_STATE_READY;
            } else {
                ctx->source_cap_retry_deadline_ms =
                    ctx->now_ms + C_TCPM_SOURCE_CAP_RETRY_MS;
                ctx->state = C_TCPM_STATE_WAIT_SOURCE_CAP_RETRY;
            }
        } else {
            /* SourceCap成功后停止重发，登记已公布PDO并启动Request响应截止时间。
               若Request已先到达，立即处理缓存请求，不用等待态覆盖它。 */
            ctx->source_caps_counter = 0u;
            ctx->source_cap_retry_deadline_ms = ctx->now_ms;
            ctx->advertised_pdo_count = 1u;
            memcpy(ctx->advertised_pdo, g_tcpm_pd_source_pdo_5v_3a,
                   sizeof(ctx->advertised_pdo));
            ctx->source_request_deadline_ms =
                ctx->now_ms + C_TCPM_SOURCE_SENDER_RESPONSE_TIMEOUT_MS;
            if (ctx->source_contract_pending) {
                tcpm_pd_answer_source_request(ctx);
            } else {
                ctx->state = C_TCPM_STATE_WAIT_SOURCE_REQUEST;
            }
        }
        break;

    case C_TCPM_PD_TX_PARTNER_IDENTITY:
        if (succeeded) { tcpm_pd_commit_sop_message_id(ctx); }
        if (ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_TX) {
            if (succeeded) {
                ctx->partner_discovery_state = C_TCPM_PARTNER_DISCOVERY_WAIT_RESPONSE;
                /* Enter/Exit使用独立的40~50ms窗口，不套用普通VDM的24~30ms。 */
                ctx->partner_discovery_deadline_ms = ctx->now_ms +
                    ((ctx->altmode.stage == TCPM_ALT_ENTER ||
                      ctx->altmode.stage == TCPM_ALT_EXIT) ? 45u :
                     C_TCPM_CABLE_RESPONSE_TIMEOUT_MS);
            } else {
                tcpm_pd_retry_partner_discovery(ctx);
            }
        }
        break;

    case C_TCPM_PD_TX_SVDM_ACK:
    case C_TCPM_PD_TX_SVDM_NAK:
        /* VDM可被供电消息抢占。RX若先收到新Source_Capabilities并选定
           SEND_REQUEST，旧VDM回复的TX结果只能结算编号，不能再写回READY。
           普通情况下发送ACK/NAK时本来就在Ready，不需要重复设置状态。 */
        break;

    case C_TCPM_PD_TX_SOURCE_CAP_RESPONSE:
        /* 当前Power Role仍为Sink；这只是对Get_Source_Cap返回本机可提供的
           Source PDO。成功才提交MessageID，失败不重发、不改变现有合同。 */
    case C_TCPM_PD_TX_NOT_SUPPORTED:
        /* Not_Supported结束这一条不支持消息的AMS，不改变电源/数据/VCONN
           角色和显式合同。未获GoodCRC时保留MessageID并返回Ready。 */
    case C_TCPM_PD_TX_DR_SWAP_REJECT:
    case C_TCPM_PD_TX_VCONN_SWAP_REJECT:
        /* 这些回复共用相同收尾：仅成功才递增SOP MessageID；成功或失败
           都返回Ready，不改任何角色、供电合同、VCONN或USB数据通路。 */
        ctx->state = C_TCPM_STATE_READY;
        break;

    case C_TCPM_PD_TX_SOFT_RESET:
        if (!succeeded) {
            /* 对端没有确认Soft Reset，协议层无法重新同步；交由统一Hard Reset
               恢复，而不是继续沿用已经被判定异常的消息序列。 */
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
            break;
        }
        /* Soft_Reset获得GoodCRC后，SOP发送/接收MessageID重新从0开始，并从
           此刻运行SenderResponseTimer等待对端Accept。 */
        ctx->pd_message_id = 0u;
        ctx->rx_message_id = 0u;
        ctx->rx_last_message_id = 0u;
        ctx->rx_last_message_id_valid = false;
        ctx->pd_wait_deadline_ms =
            ctx->now_ms + C_TCPM_SENDER_RESPONSE_TIMEOUT_MS;
        ctx->state = C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT;
        break;

    case C_TCPM_PD_TX_ACCEPT:
        ctx->source_accept_sent = false;
        if (!succeeded) {
            ctx->source_accept_confirmed = false;
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
            break;
        }
        ctx->source_accept_confirmed = true;
        ctx->source_contract_pending = true;
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_SOURCE_ACCEPT_SENT;
        ctx->source_transition_deadline_ms =
            ctx->now_ms + C_TCPM_SOURCE_TRANSITION_TIMEOUT_MS;
        ctx->source_discharge_poll_deadline_ms = ctx->now_ms;
        ctx->state = C_TCPM_STATE_SOURCE_PREPARE_POWER;
        break;

    case C_TCPM_PD_TX_REJECT:
        if (!succeeded) {
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
            break;
        }
        break;

    case C_TCPM_PD_TX_SINK_CAP:
        /* 仅TxDiscarded允许在合同/连接仍有效时重发一次；成功或TxFailed均不重发。
           MessageID已在入口按最终TX结果结算，本分支不改变合同和Sink MOS。 */
        if (!succeeded && discarded && !ctx->sink_cap_discard_retry_used &&
                   !ctx->sink_cap_reply_invalidated &&
                   ctx->attached && ctx->cc_connected && ctx->cc_result_sink &&
                   ctx->sink_path_enabled &&
                   (ctx->pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT) &&
                   !tcpm_pd_power_role_swap_active(ctx) &&
                   (ctx->state == C_TCPM_STATE_READY)) {
            /* TxDiscarded 常见于发送时收到新帧。tcpm_handle_pending_event() 保证
               本函数前已优先完整读取并处理 RECEIVE_BUFFER；只有新帧没有使
               当前策略失效，且这是本次 Get_Sink_Cap 的第一次丢弃，才用完全
               相同的 MessageID 重写 51h/50h 再发一次。 */
            ctx->sink_cap_discard_retry_used = true;
            if (tcpm_pd_send_sink_capabilities(ctx, true) != TCPM_OK) {
                tcpm_enter_i2c_error(ctx);
            }
        }
        /* 已重发或不满足安全条件时均自然回到原 Ready 策略；不改变合同、PDO/RDO
           或 Sink MOS。新 Get_Sink_Cap 到来时会重新给予一次受控重发机会。 */
        ctx->sink_cap_reply_invalidated = false;
        break;

    case C_TCPM_PD_TX_DR_SWAP:
        if (succeeded) {
            /* DR_Swap成功的ID已提交；未收到响应则启动响应定时器。
               同快照已保存Accept/Wait/Reject时，保留RX决定的后续状态。 */
            if (ctx->dr_swap_response_received) {
                /* 0044h快速路径已经先保存Accept/Wait/Reject/Not_Supported并
                   合并W1C；ID已在入口提交，这里只结束响应等待计时。 */
                ctx->pd_wait_deadline_ms = ctx->now_ms;
            } else {
                ctx->pd_wait_deadline_ms =
                    ctx->now_ms + C_TCPM_SENDER_RESPONSE_TIMEOUT_MS;
                ctx->state = C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE;
            }
        } else {
            /* DR_Swap失败/丢弃不递增ID；RX已优先处理，再按连接及次数决定退避。
               不在本分支盲目立即重发。 */
            ctx->dr_swap_request_sent = false;
            ctx->dr_swap_response_received = false;
            ctx->dr_swap_accept_received = false;
            if ((ctx->state == C_TCPM_STATE_READY) && ctx->attached &&
                ctx->cc_connected && ctx->cc_result_sink &&
                ctx->pd_data_role_initialized && !ctx->pd_data_role_dfp &&
                (ctx->pd_contract_state == C_TCPM_PD_CONTRACT_EXPLICIT)) {
                /* TxFailed和TxDiscarded都不增加MessageID。delay=0仍会经过独立
                   WAIT_DR_SWAP_RETRY状态，保证不会在本函数里立刻重写51h/50h。 */
                tcpm_pd_schedule_active_dr_swap_retry(ctx, 0u);
            } else if (ctx->dr_swap_attempt_count >=
                       C_TCPM_DR_SWAP_MAX_ATTEMPTS) {
                ctx->dr_swap_retry_blocked = true;
            }
        }
        break;

    case C_TCPM_PD_TX_DR_SWAP_ACCEPT:
        if (!succeeded) {
            /* TxFailed/TxDiscarded表示Accept没有获得匹配GoodCRC。对端未确认
               角色交换，因此本端必须继续保持Sink/UFP、旧显式供电合同和关闭的
               USB数据通路；尤其禁止写MESSAGE_HEADER_INFO或开启Host PHY。 */
            ctx->dr_swap_accept_received = false;
            ctx->state = C_TCPM_STATE_READY;
            break;
        }

        /* TxSuccessful是允许改变数据角色的唯一提交点。普通SOP消息只有在
           收到匹配GoodCRC后才递增本端MessageID；下一轮状态机再单独写2Eh，
           使告警W1C、协议提交和板级硬件动作保持清晰的先后顺序。 */
        ctx->dr_swap_accept_received = true;
        ctx->state = C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED;
        break;

    case C_TCPM_PD_TX_VCONN_SWAP_REQUEST:
        if (!succeeded) {
            /* TxFailed/TxDiscarded说明请求没有获得匹配GoodCRC。普通SOP
               MessageID保持不变，但51h/50h已经完成一次策略提交，所以消耗
               一次有限尝试；统一等待100ms后才可完整重写。 */
            tcpm_pd_schedule_active_vconn_swap_retry(ctx);
            break;
        }

        /* 请求得到GoodCRC后才提交MessageID并启动SenderResponseTimer。
           这仍不表示对端同意交换，POWER_CONTROL和vconn_source必须保持。 */
        ctx->pd_wait_deadline_ms =
            ctx->now_ms + C_TCPM_SENDER_RESPONSE_TIMEOUT_MS;
        ctx->state = C_TCPM_STATE_WAIT_VCONN_SWAP_RESPONSE;
        break;

    case C_TCPM_PD_TX_VCONN_SWAP_ACCEPT:
        if (!succeeded) {
            /* Accept可能已经到达对端而最终告警却为失败/丢弃，本端不能猜测
               双方VCONN责任。保持MessageID不变并进入协议恢复，禁止直接回
               Ready后继续SOP'通信。 */
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
            break;
        }
        ctx->vconn_swap_deadline_ms =
            ctx->now_ms + C_TCPM_VCONN_SOURCE_ON_TIMEOUT_MS;
        if (ctx->vconn_source) {
            /* 本端是原VCONN Source：继续保持B0，等待新的Source在100ms内
               建立VCONN并发送唯一一条PS_RDY。收到前绝不能提前断电。 */
            ctx->state = C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY;
        } else if (!tcpm_pd_set_vconn(ctx, true)) {
            /* 双方已确认Accept后却无法可靠打开本端VCONN，普通I2C重试不能
               继续半完成交接；I2C恢复入口会关闭不可信的供电路径。 */
            tcpm_enter_i2c_error(ctx);
        } else {
            ctx->state = C_TCPM_STATE_VCONN_SWAP_WAIT_VCONN_ON;
        }
        break;

    case C_TCPM_PD_TX_VCONN_SWAP_PS_RDY:
        if (!succeeded) {
            /* 本端已经实际成为VCONN Source，但对端未确认PS_RDY。继续使用
               当前合同会形成双源或角色分歧，转协议恢复而不是盲目重发。 */
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
            break;
        }
        ctx->vconn_swap_deadline_ms = ctx->now_ms;
        /* 新VCONN Source完成交接后重新开始SOP'线缆协议层发现；50ms
           tVCONNStable仍由vconn_stable_deadline_ms限制，不能立即发SOP'。 */
        ctx->cable_tx_message_id = 0u;
        ctx->altmode.cable_reset_required = true;
        ctx->cable_rx_last_message_id = 0u;
        ctx->cable_rx_last_message_id_valid = false;
        ctx->cable_discovery_attempt_count = 0u;
        ctx->cable_busy_count = 0u;
        ctx->cable_discovery_state = C_TCPM_CABLE_DISCOVERY_IDLE;
        ctx->state = C_TCPM_STATE_READY;
        break;

    case C_TCPM_PD_TX_PR_SWAP_WAIT:
    case C_TCPM_PD_TX_PR_SWAP_REJECT:
        if (!succeeded) {
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
            break;
        }
        /* Wait/Reject 结束本次 AMS，不改变角色和显式合同。 */
        ctx->pr_swap_direction = C_TCPM_PR_SWAP_NONE;
        ctx->pr_swap_in_progress = false;
        ctx->pr_swap_cc_switched = false;
        ctx->state = ctx->pr_swap_return_state;
        break;

    case C_TCPM_PD_TX_PR_SWAP_ACCEPT:
        if (!succeeded) {
            /* Accept 未获得 GoodCRC 时，对端是否已经开始交换无法确定，使用
               Type-C ErrorRecovery 消除两端角色认识不一致的风险。 */
            tcpm_pd_begin_typec_error_recovery(ctx);
            break;
        }
        /* Accept提交前已经关闭Sink断开自动检测；确认TxSuccess后、关闭旧
           Sink MOS前再次保持相同保护。若这里失败，不能继续切换电源角色。 */
        if ((ctx->pr_swap_direction == C_TCPM_PR_SWAP_SINK_TO_SOURCE) &&
            (!tcpm_pd_set_auto_discharge(ctx, false) ||
             !tcpm_pd_clear_message_disable_disconnect())) {
            tcpm_pd_begin_typec_error_recovery(ctx);
            break;
        }
        tcpm_pd_commit_sop_message_id(ctx);
        /* TxSuccess 表示 Accept 已获得对端 GoodCRC。从这一刻起旧显式
           合同作废，后续任何失败都必须进入 Type-C ErrorRecovery，
           不得回到旧 Source/Sink Ready 状态继续使用原合同。 */
        ctx->pr_swap_in_progress = true;
        ctx->pr_swap_cc_switched = false;
        /* Accept成功前读取到的EXTENDED_STATUS属于旧电源稳定阶段，不能拿它
           判断随后DisableSourceVbus产生的vSafe0V。清除软件有效标志后，只
           接受66h之后的新B13快照，或者由1ms限速主动读取20h。 */
        ctx->extended_status_from_alert = false;
        /* Accept已由对端GoodCRC确认，旧电源角色的显式合同从这一刻起失效。
           特别是Source->Sink时，active_voltage此前可能还记录着本端旧5V Source
           合同；必须在等待新Source能力之前清除，不能让旧记录参与新Sink的
           5秒自动20V策略，更不能造成无新Source_Capabilities时的重复Request。 */
        tcpm_pd_cancel_9v_upgrade(ctx);
        ctx->sink_auto_target_completed = false;
        ctx->active_voltage_50mv = 0u;
        ctx->active_current_10ma = 0u;
        ctx->pending_voltage_50mv = 0u;
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_NONE;
        ctx->power_capability_valid = false;
        ctx->power_available = false;
        if (ctx->pr_swap_direction == C_TCPM_PR_SWAP_SOURCE_TO_SINK) {
            /* 旧 Source 关闭 5 V 前先禁用 AutoDischargeDisconnect。交换期间由
               TCPM 按协议时序手动决定何时关 Source MOS、何时开 Sink MOS，
               防止 TCPC 把预期中的 VBUS 变化当成普通拔线而自动动作。 */
            if (!tcpm_pd_set_auto_discharge(ctx, false) ||
                (tcpc_write8(C_TCPCI_REG_COMMAND,
                             C_TCPCI_CMD_DISABLE_SRC_VBUS) != TCPM_OK)) {
                tcpm_pd_begin_typec_error_recovery(ctx);
                break;
            }
            ctx->pr_swap_poll_deadline_ms = ctx->now_ms;
            ctx->pr_swap_deadline_ms =
                ctx->now_ms + C_TCPM_PR_SWAP_SOURCE_OFF_TIMEOUT_MS;
            ctx->state =
                C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF;
        } else if (ctx->pr_swap_direction ==
                   C_TCPM_PR_SWAP_SINK_TO_SOURCE) {
            /* 旧 Sink 在 Accept 成功后先断开自己的 Sink 通路，再等待旧 Source
               用 PS_RDY 声明其电源已经关闭。 */
            if (ctx->sink_path_enabled &&
                (tcpc_write8(C_TCPCI_REG_COMMAND,
                             C_TCPCI_CMD_DISABLE_SINK_VBUS) != TCPM_OK)) {
                tcpm_pd_begin_typec_error_recovery(ctx);
                break;
            }
            ctx->sink_path_enabled = false;
            ctx->pr_swap_poll_deadline_ms = ctx->now_ms;
            ctx->pr_swap_deadline_ms =
                ctx->now_ms + C_TCPM_PR_SWAP_SOURCE_OFF_TIMEOUT_MS;
            ctx->state =
                C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF;
        } else {
            tcpm_pd_begin_typec_error_recovery(ctx);
        }
        break;

    case C_TCPM_PD_TX_PR_SWAP_SRC_TO_SNK_PS_RDY:
        if (!succeeded) {
            tcpm_pd_begin_typec_error_recovery(ctx);
            break;
        }
        /* 本端第一个PS_RDY获TxSuccess后才写33h开启VBUS检测，
           再等待新Source供电及第二个PS_RDY。 */
        if (tcpc_write8(C_TCPCI_REG_COMMAND,
                        C_TCPCI_CMD_ENABLE_VBUS_DET) != TCPM_OK) {
            tcpm_pd_begin_typec_error_recovery(ctx);
            break;
        }
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_NONE;
        ctx->pr_swap_deadline_ms =
            ctx->now_ms + C_TCPM_PR_SWAP_SOURCE_ON_TIMEOUT_MS;
        ctx->state = C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON;
        break;

    case C_TCPM_PD_TX_PR_SWAP_SNK_TO_SRC_PS_RDY:
        if (!succeeded) {
            tcpm_pd_begin_typec_error_recovery(ctx);
            break;
        }
        /* 第二个 PS_RDY 已获得 GoodCRC，说明对端已确认本端成为
           新 Source。此时恢复普通运行期的 AutoDischargeDisconnect，
           然后清除交换进行标志。若 POWER_CONTROL 回读不一致，不能
           宣布交换完成。 */
        if (!tcpm_pd_set_auto_discharge(ctx, true)) {
            tcpm_pd_begin_typec_error_recovery(ctx);
            break;
        }
        ctx->pr_swap_in_progress = false;

        /* 新 Source 不能紧跟 PS_RDY 立即发能力；至少等待 20 ms，让新 Sink
           在 tSwapSinkReady 内准备好接收 Source_Capabilities。 */
        ctx->pr_swap_deadline_ms =
            ctx->now_ms + C_TCPM_PR_SWAP_SOURCE_START_MS;
        ctx->state = C_TCPM_STATE_PR_SWAP_WAIT_SOURCE_CAP_START;
        break;

    case C_TCPM_PD_TX_SOURCE_PS_RDY:
        if (succeeded) {
            tcpm_pd_commit_source_contract(ctx);
        } else {
            /* PS_RDY Failed/Discarded 时保留发送前的当前 MessageID（首次协商
               通常为 2）、pending RDO 与 SOURCE_PS_RDY_SENT，禁止建立
               Explicit Contract，等待 Hard Reset 或后续合法 Request 恢复。 */
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        }
        break;

    case C_TCPM_PD_TX_SOFT_RESET_ACCEPT:
        if (!succeeded) {
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
            break;
        }
        /* Soft Reset 后的 Accept 使用 MessageID=0；收到 GoodCRC 后计数变为 1。
           Source 随即重新发布能力；Sink 则保留接收并等待对端能力。 */
        ctx->pd_message_id = 1u;
        if (!ctx->cc_result_sink &&
            (tcpm_pd_send_source_caps_5v(ctx) != TCPM_OK)) {
            tcpm_enter_i2c_error(ctx);
        } else if (ctx->cc_result_sink &&
                   ctx->pr_swap_sink_wait_cap_active) {
            /* 新Sink等待能力期间收到Soft Reset时，Accept只复位协议编号，
               不取消tTypeCSinkWaitCap；继续回专用等待态，避免永久READY。 */
            ctx->state = C_TCPM_STATE_PR_SWAP_SNK_WAIT_SOURCE_CAP;
        } else {
            ctx->state = C_TCPM_STATE_READY;
        }
        break;

    case C_TCPM_PD_TX_HARD_RESET:
        /* Hard Reset 的 TxSuccess/TxFailed 都不能继续当前会话：前者说明复位符号
           已发出，后者说明总线状态同样不可恢复。两种结果统一等待 vSafe5V，随后
           重建掩码、GoodCRC 与角色侧的初始 PD 状态。 */
        tcpm_begin_hard_reset_recovery(ctx, false);
        break;

    case C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY:
        if (succeeded) {
            /* TxSuccess只提交SOP'编号。若ACK/NAK/BUSY与TxSuccess同快照到达，
               RX已先选定COMPLETE或WAIT_RETRY；这里只补做编号递增，不能覆盖
               RX结果。普通顺序下则从此刻启动线缆VDM响应计时。 */
            if (ctx->altmode.cable_reset_required) {
                ctx->cable_tx_message_id = 0u;
                ctx->cable_rx_last_message_id_valid = false;
            } else {
                ++ctx->cable_tx_message_id;
                ctx->cable_tx_message_id &= 0x07u;
            }
            /* DiscoverIdentityCounter只限制“连续没有GoodCRC”的发送；当前
               TxSuccess已经证明本帧获得匹配GoodCRC，因此从零开始下一段。 */
            ctx->cable_discovery_attempt_count = 0u;
            if (ctx->cable_discovery_state ==
                C_TCPM_CABLE_DISCOVERY_WAIT_TX) {
                ctx->cable_discovery_state =
                    C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE;
                ctx->cable_discovery_deadline_ms =
                    ctx->now_ms + C_TCPM_CABLE_RESPONSE_TIMEOUT_MS;
            }
        } else if (ctx->cable_discovery_state !=
                   C_TCPM_CABLE_DISCOVERY_COMPLETE) {
            /* TxFailed/TxDiscarded没有匹配GoodCRC，SOP'编号保持不变。经过有限
               25ms DiscoverIdentityTimer后用同一编号重写完整消息，不影响普通
               SOP合同；连续20次均无GoodCRC后本连接不再发送SOP'/SOP''。 */
            tcpm_pd_schedule_cable_discovery_retry(
                ctx, C_TCPM_CABLE_DISCOVER_INTERVAL_MS);
        }
        break;

    default:
        break;
    }
}

static bool tcpm_pd_service_wait_events(tcpm_context_t *ctx,
                                        const uint32_t *deadline_ms)
{
    tcpm_state_t waiting_state = ctx->state;
    uint8_t old_contract = ctx->pd_contract_state;
    uint8_t old_tx = ctx->pd_tx_kind;

    /* 先处理一个事件。新派生RX/TX仍留给下一轮；失败未消费的Alert在到期时
       转总线恢复，成功的无关事件则不能推迟超时。使用事件处理后的截止值。 */
    if (!tcpm_handle_pending_event(ctx)) {
        return false;
    }
    if ((ctx->state == waiting_state) &&
        tcpm_deadline_expired(ctx->now_ms, *deadline_ms) &&
        (ctx->pd_contract_state == old_contract) && (ctx->pd_tx_kind == old_tx)) {
        if (ctx->alert_pending) {
            tcpm_enter_i2c_error(ctx);
        } else if (!ctx->rx_pending && !ctx->tx_result_pending) {
            /* 无关事件已消费但目标事件仍未到：让调用方执行原超时策略。 */
            return false;
        }
    }
    return true;
}

static bool tcpm_pd_tx_result_timeout_step(tcpm_context_t *ctx)
{
    tcpm_status_t status;

    if ((ctx->pd_tx_kind == C_TCPM_PD_TX_NONE) ||
        (ctx->pd_tx_kind == C_TCPM_PD_TX_HARD_RESET) ||
        !tcpm_deadline_expired(ctx->now_ms, ctx->pd_tx_deadline_ms)) {
        return false;
    }

    /* 普通消息已经写入 TRANSMIT，但 TCPC 在 30 ms 内没有给出任何最终 TX 告警。
       此时不能猜测对端是否收到消息，也不能复用原发送缓冲区。先请求丢弃缓冲区，
       再经安全关断重建TCPCI配置；复位命令失败同样交给I2C退避状态。 */
    status = tcpc_write8(C_TCPCI_REG_COMMAND,
                         C_TCPCI_CMD_RESET_TRANSMIT_BUFFER);
    if ((ctx->pd_tx_kind == C_TCPM_PD_TX_SVDM_NAK) ||
        (ctx->pd_tx_kind == C_TCPM_PD_TX_SVDM_ACK) ||
        (ctx->pd_tx_kind == C_TCPM_PD_TX_PARTNER_IDENTITY)) {
        /* VDM回复30ms仍无最终TX结果，不能猜测对端是否已确认MessageID。
           DD成功后用Soft_Reset同步普通SOP编号，先保留电源/USB/VCONN；
           同步也失败时才沿用原协议恢复保护。DD失败是总线故障，交I2C退避。
           不盲目重复NAK，不凭超时假造TxSuccess，也不直接丢弃有效合同。 */
        ctx->pd_tx_kind = C_TCPM_PD_TX_NONE;
        if (status == TCPM_OK) {
            tcpm_pd_start_soft_reset(ctx);
        } else {
            tcpm_enter_i2c_error(ctx);
        }
        return true;
    }
    if (ctx->pd_tx_kind == C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY) {
        /* 线缆发现缺少最终TX告警不能摧毁已建立的普通SOP供电合同。确认丢弃
           TCPC发送缓冲区后，只结束本次发送并按有限策略重试；若DDh本身失败，
           才进入I2C_ERROR处理真实总线故障。 */
        ctx->pd_tx_kind = C_TCPM_PD_TX_NONE;
        if (status == TCPM_OK) {
            tcpm_pd_schedule_cable_discovery_retry(
                ctx, C_TCPM_CABLE_DISCOVER_INTERVAL_MS);
        } else {
            tcpm_schedule_i2c_recovery(ctx);
        }
        return true;
    }
    if (tcpm_pd_power_role_swap_active(ctx) ||
        tcpm_pd_vconn_swap_active(ctx) ||
        (ctx->pd_tx_kind == C_TCPM_PD_TX_PR_SWAP_ACCEPT)) {
        /* 角色交换消息缺少最终TX结果时，不能回INIT后立即继续旧角色：
           PR_Swap可能已经开始交接VBUS，VCONN_Swap则可能已让对端准备切换
           VCONN。统一进入带CC Open保持时间的Type-C ErrorRecovery。 */
        tcpm_pd_begin_typec_error_recovery(ctx);
        return true;
    }
    /* 发送结果未知时保留电源上下文，由恢复入口先关断再清会话。 */
    tcpm_enter_i2c_error(ctx);
    return true;
}

static bool tcpm_pd_pr_swap_sink_is_on(uint8_t power_status)
{
    const uint8_t ready_mask =
        (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                  (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                  (1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT));

    return (power_status & ready_mask) == ready_mask;
}

static bool tcpm_pd_pr_swap_read_power_at_deadline(tcpm_context_t *ctx)
{
    if (!tcpm_deadline_expired(ctx->now_ms, ctx->pr_swap_deadline_ms)) {
        return true;
    }
    if (tcpc_read8(C_TCPCI_REG_POWER_STATUS, &ctx->power_status) != TCPM_OK) {
        tcpm_pd_begin_typec_error_recovery(ctx);
        return false;
    }
    return true;
}

/* PR_Swap电源等待共用“缓存优先、截止点补读、仍不符则恢复”的流程。
   mask/value由各阶段传入，不能用同一个精确字节覆盖不同阶段的有效位。 */
static __attribute__((noinline)) bool tcpm_pd_pr_swap_power_ready(
    tcpm_context_t *ctx, uint8_t mask, uint8_t value)
{
    if ((ctx->power_status & mask) == value) {
        return true;
    }
    if (!tcpm_pd_pr_swap_read_power_at_deadline(ctx)) {
        return false;
    }
    if ((ctx->power_status & mask) == value) {
        return true;
    }
    if (tcpm_deadline_expired(ctx->now_ms, ctx->pr_swap_deadline_ms)) {
        tcpm_pd_begin_typec_error_recovery(ctx);
    }
    return false;
}

static bool tcpm_pd_pr_swap_complete_as_sink(tcpm_context_t *ctx)
{
    /* POWER_STATUS=0Dh 表示 SinkVbus(55h) 已经真正建立输入通路。
       此时才恢复普通运行期的自动断开放电保护。 */
    if (!tcpm_pd_set_auto_discharge(ctx, true)) {
        tcpm_pd_begin_typec_error_recovery(ctx);
        return false;
    }

    ctx->pr_swap_direction = C_TCPM_PR_SWAP_NONE;
    ctx->pr_swap_in_progress = false;
    ctx->pr_swap_cc_switched = false;
    ctx->pd_contract_state = C_TCPM_PD_CONTRACT_NONE;
    ctx->got_source_cap = false;
    ctx->request_sent = false;
    ctx->power_capability_valid = false;
    ctx->power_available = true;
    /* PR_Swap完成后并没有新的PD合同。保持RECEIVE_DETECT.SOP并启动
       tTypeCSinkWaitCap；新Source若在620 ms上限内仍不发布能力，不能在READY
       永久等待，而要按Sink启动策略发起Hard Reset重新同步。 */
    ctx->pr_swap_sink_wait_cap_active = true;
    ctx->pr_swap_sink_wait_cap_deadline_ms =
        ctx->now_ms + C_TCPM_PR_SWAP_SINK_WAIT_CAP_MS;
    ctx->state = C_TCPM_STATE_PR_SWAP_SNK_WAIT_SOURCE_CAP;
    return true;
}

/* 两个PR_Swap方向共用角色提交顺序：先写CC并核对方向，才更新软件角色和MHI。
   任一步失败返回原调用方的Type-C恢复；不在这里开关任何VBUS路径。 */
static __attribute__((noinline)) bool tcpm_pd_pr_swap_set_role(
    tcpm_context_t *ctx, uint8_t role_control, bool sink)
{
    if ((tcpc_write8(C_TCPCI_REG_ROLE_CONTROL, role_control) != TCPM_OK) ||
        !tcpm_pd_rewrite_unchanged_plug_orientation(ctx)) {
        return false;
    }
    ctx->cc_result_sink = sink;
    ctx->cc_mos_allowed = !sink;
    ctx->pr_swap_cc_invalid = false;
    ctx->pr_swap_cc_invalid_deadline_ms = ctx->now_ms;
    return tcpc_write8(C_TCPCI_REG_MESSAGE_HEADER_INFO,
                       tcpm_pd_message_header_info(ctx)) == TCPM_OK;
}

static bool tcpm_pd_pr_swap_state_step(tcpm_context_t *ctx)
{
    uint8_t role_control;

    /* CC告警已经由tcpm_state.c读出并启动10 ms去抖；这里在处理任何新的
       PS_RDY或电源动作前先完成截止检查，持续Open时立即安全退出交换。 */
    if (!ctx->alert_pending && !ctx->rx_pending &&
        !ctx->tx_result_pending &&
        tcpm_pd_power_role_swap_active(ctx) &&
        tcpm_pd_pr_swap_cc_guard_step(ctx)) {
        return true;
    }

    /* 这些连续状态原本都以同一事件入口开头；只收敛重复调用。
       ErrorRecovery例外：它只消费Alert，不推进残留RX/TX。 */
    if ((ctx->state >= C_TCPM_STATE_WAIT_PR_SWAP_RESPONSE_TX) &&
        (ctx->state <= C_TCPM_STATE_PR_SWAP_SNK_WAIT_SOURCE_CAP) &&
        (ctx->state != C_TCPM_STATE_TYPEC_ERROR_RECOVERY) &&
        tcpm_pd_service_wait_events(ctx,
            ctx->state == C_TCPM_STATE_PR_SWAP_SNK_WAIT_SOURCE_CAP ?
            &ctx->pr_swap_sink_wait_cap_deadline_ms : &ctx->pr_swap_deadline_ms)) {
        return true;
    }

    switch (ctx->state) {
    case C_TCPM_STATE_WAIT_PR_SWAP_RESPONSE_TX:
    case C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_PS_RDY_TX:
    case C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_PS_RDY_TX:
        return true;

    case C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF:
        /* B4/B3/B2/B0：Source和Sink均关闭、VBUS不在、检测仍开启。 */
        if (!tcpm_pd_pr_swap_power_ready(ctx, 0x1Du, 0x08u)) {
            return true;
        }

        /* POWER_STATUS=08h 仅表示电源状态位已撤销，还必须读 20h 确认
           vSafe0V=1。用 1 ms 短周期限速，避免主循环在一毫秒内反复读寄存器。 */
        if (!ctx->pr_swap_cc_switched) {
            if (!tcpm_deadline_expired(ctx->now_ms,
                                       ctx->pr_swap_poll_deadline_ms)) {
                return true;
            }
            ctx->pr_swap_poll_deadline_ms = ctx->now_ms + 1u;
            if (ctx->extended_status_from_alert) {
                /* tcpm_handle_alert()已经严格按“读20h→清B13”保存了同一
                   vSafe0V变化，本状态直接消费，禁止再产生一笔重复20h读取。 */
                ctx->extended_status_from_alert = false;
            } else if (tcpc_read8(C_TCPCI_REG_EXTENDED_STATUS,
                                  &ctx->extended_status) != TCPM_OK) {
                tcpm_pd_begin_typec_error_recovery(ctx);
                return true;
            }
            if ((ctx->extended_status &
                 (uint8_t)(1u << C_TCPCI_EXTENDED_STATUS_VSAFE0V_BIT)) == 0u) {
                if (tcpm_deadline_expired(ctx->now_ms,
                                          ctx->pr_swap_deadline_ms)) {
                    tcpm_pd_begin_typec_error_recovery(ctx);
                }
                return true;
            }

            /* vSafe0V后复查CC_STATUS；30h表示角色状态错误，禁止继续发送PS_RDY。
               按原方向切到新Sink，保留未使用CC的既定配置。 */
            if (tcpc_read8(C_TCPCI_REG_CC_STATUS, &ctx->cc_status) !=
                TCPM_OK) {
                tcpm_pd_begin_typec_error_recovery(ctx);
                return true;
            }
            if (ctx->cc_status == C_TCPCI_CC_STATUS_PR_SWAP_ROLE_ERROR) {
                tcpm_pd_begin_typec_error_recovery(ctx);
                return true;
            }
            role_control = ctx->cc_orientation_cc2
                               ? C_TCPCI_ROLE_PR_SWAP_SNK_CC1_RA_CC2_RD
                               : C_TCPCI_ROLE_PR_SWAP_SNK_CC1_RD_CC2_RA;
            if (!tcpm_pd_pr_swap_set_role(ctx, role_control, true)) {
                tcpm_pd_begin_typec_error_recovery(ctx);
                return true;
            }
            ctx->pr_swap_cc_switched = true;
            /* Data Role 仍为 DFP，仅 Power Role 由 Source 改为 Sink，所以
               MESSAGE_HEADER_INFO 现在为 0Ch。等待 1 ms 让 Rd 稳定后再
               用 Sink+DFP 的 PD Header 发送第一个 PS_RDY。 */
            ctx->pr_swap_poll_deadline_ms = ctx->now_ms + 1u;
            return true;
        }
        if (!tcpm_deadline_expired(ctx->now_ms,
                                   ctx->pr_swap_poll_deadline_ms)) {
            return true;
        }
        if (tcpm_pd_send_control(
                ctx, C_TCPM_PD_MSG_PS_RDY,
                C_TCPM_PD_TX_PR_SWAP_SRC_TO_SNK_PS_RDY) != TCPM_OK) {
            tcpm_pd_begin_typec_error_recovery(ctx);
        } else {
            ctx->state = C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_PS_RDY_TX;
        }
        return true;

    case C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON:
        if (ctx->pd_contract_state == C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED) {
            if (!ctx->sink_path_enabled) {
                /* 对端 PS_RDY 是协议声明，不能代替本地 VBUS 检测。先等
                   POWER_STATUS 关键位变为 0Ch（VBUSPresent=1、本端尚未
                   SinkingVbus），才可以写 55h 接通 Sink 输入路径。 */
                /* 同一掩码，但要求外部VBUS已经存在，本端Sink尚未打开。 */
                if (!tcpm_pd_pr_swap_power_ready(ctx, 0x1Du, 0x0Cu)) {
                    return true;
                }
                if (tcpc_write8(C_TCPCI_REG_COMMAND,
                                C_TCPCI_CMD_SINK_VBUS) != TCPM_OK) {
                    tcpm_pd_begin_typec_error_recovery(ctx);
                    return true;
                }
                ctx->sink_path_enabled = true;
                ctx->pr_swap_deadline_ms =
                    ctx->now_ms + C_TCPM_SINK_VBUS_TIMEOUT_MS;
            }
            if (tcpm_pd_pr_swap_sink_is_on(ctx->power_status)) {
                (void)tcpm_pd_pr_swap_complete_as_sink(ctx);
                return true;
            }
        }
        if (!tcpm_pd_pr_swap_read_power_at_deadline(ctx)) {
            return true;
        }
        if (ctx->sink_path_enabled &&
            tcpm_pd_pr_swap_sink_is_on(ctx->power_status)) {
            (void)tcpm_pd_pr_swap_complete_as_sink(ctx);
        } else if (tcpm_deadline_expired(ctx->now_ms,
                                         ctx->pr_swap_deadline_ms)) {
            tcpm_pd_begin_typec_error_recovery(ctx);
        }
        return true;

    case C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF:
        if (ctx->pd_contract_state != C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED) {
            if (tcpm_deadline_expired(ctx->now_ms,
                                      ctx->pr_swap_deadline_ms)) {
                tcpm_pd_begin_typec_error_recovery(ctx);
            }
            return true;
        }

        /* 第一个 PS_RDY 只证明旧 Source 宣布关电，本端还必须确认
           44h 已经使自己的 Sink 输入路径退出。若软件标志仍为 1，
           禁止下发 77h；否则本端电源路径状态已不可信。 */
        if (ctx->sink_path_enabled) {
            tcpm_pd_begin_typec_error_recovery(ctx);
            return true;
        }

        /* 旧 Source 的 PS_RDY 已完整接收并 W1C。将 Rd 改为 Rp、更新 GoodCRC
           身份，然后打开默认 5 V；在这之前绝不能提前对 VBUS 供电。 */
        role_control = ctx->cc_orientation_cc2 ? C_TCPCI_ROLE_SRC_CC2_RP_3A
                                               : C_TCPCI_ROLE_SRC_CC1_RP_3A;
        if (!tcpm_pd_pr_swap_set_role(ctx, role_control, false) ||
            (tcpc_write8(C_TCPCI_REG_COMMAND,
                         C_TCPCI_CMD_SRC_VBUS_DEFAULT) != TCPM_OK)) {
            tcpm_pd_begin_typec_error_recovery(ctx);
            return true;
        }
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_NONE;
        ctx->pr_swap_deadline_ms =
            ctx->now_ms + C_TCPM_PR_SWAP_SOURCE_ON_TIMEOUT_MS;
        ctx->state = C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_ON;
        return true;

    case C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_ON:
        /* B5/B4/B3/B2：默认Source已建立；B0仍按原规则不参与比较。 */
        if (!tcpm_pd_pr_swap_power_ready(ctx, 0x3Cu, 0x1Cu)) {
            return true;
        }
        if (tcpm_pd_send_control(
                ctx, C_TCPM_PD_MSG_PS_RDY,
                C_TCPM_PD_TX_PR_SWAP_SNK_TO_SRC_PS_RDY) != TCPM_OK) {
            tcpm_pd_begin_typec_error_recovery(ctx);
        } else {
            ctx->state = C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_PS_RDY_TX;
        }
        return true;

    case C_TCPM_STATE_PR_SWAP_WAIT_SOURCE_CAP_START:
        if (!tcpm_deadline_expired(ctx->now_ms, ctx->pr_swap_deadline_ms)) {
            return true;
        }
        ctx->pr_swap_direction = C_TCPM_PR_SWAP_NONE;
        ctx->pr_swap_in_progress = false;
        ctx->pr_swap_cc_switched = false;
        ctx->pd_contract_state = C_TCPM_PD_CONTRACT_NONE;
        ctx->advertised_pdo_count = 0u;
        ctx->source_contract_pending = false;
        if (tcpm_pd_send_source_caps_5v(ctx) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
        } else {
            ctx->state = C_TCPM_STATE_READY;
        }
        return true;

    case C_TCPM_STATE_PR_SWAP_SNK_WAIT_SOURCE_CAP:
        /* 事件已由公共入口优先处理；这里只推进等待能力的超时。 */
        if (ctx->pr_swap_sink_wait_cap_active &&
            tcpm_deadline_expired(ctx->now_ms,
                                   ctx->pr_swap_sink_wait_cap_deadline_ms)) {
            /* tTypeCSinkWaitCap到期仍没有Source_Capabilities，按Sink启动策略
               进入统一协议恢复。下一轮只发送一次Hard Reset，不在本轮连发。 */
            ctx->pr_swap_sink_wait_cap_active = false;
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        }
        return true;

    case C_TCPM_STATE_TYPEC_ERROR_RECOVERY:
        if (ctx->alert_pending) {
            tcpm_handle_alert(ctx);
            if (ctx->state != C_TCPM_STATE_TYPEC_ERROR_RECOVERY) {
                return true;
            }
        }
        if (tcpm_deadline_expired(ctx->now_ms, ctx->pr_swap_deadline_ms)) {
            /* CC Open保持完成仍须核对MOS关断/vSafe0V，不能直接INIT后99h。 */
            tcpm_enter_i2c_error(ctx);
        }
        return true;

    default:
        return false;
    }
}


/* 电压确认失败共用收尾；只有自动目标的确认超时才锁定本次连接。
   入口前后两次截止检查都保留：I2C读数期间SysTick仍可推进now_ms。 */
static __attribute__((noinline)) void tcpm_pd_sink_voltage_error(
    tcpm_context_t *ctx, bool timed_out)
{
    if (timed_out && ctx->sink_9v_request_in_progress &&
        (ctx->pending_voltage_50mv == C_TCPM_SINK_AUTO_TARGET_VOLTAGE_50MV)) {
        ctx->sink_auto_target_voltage_fault_latched = true;
    }
    tcpm_pd_cancel_9v_upgrade(ctx);
    ctx->power_available = false;
    ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
}

bool tcpm_pd_state_step(tcpm_context_t *ctx)
{
    /* PD 策略步骤由主状态机在合适的附着状态调用。返回 true 表示本轮已处理 PD
       事件，调用者应当先回到主循环，而不是在一轮内连续发送多条消息。 */
    uint8_t required_power;
    uint16_t vbus_mv;
    uint16_t min_vbus_mv;
    uint16_t max_vbus_mv;
    bool sink_vbus_physical_check;
    bool sink_vbus_measurement_supported;
    bool alert_was_pending;
    bool rx_was_pending;
    bool tx_was_pending;
    tcpm_status_t status;

    if (ctx == NULL) {
        return false;
    }

    /* 延迟20V请求只允许在PE_SNK_Ready的安静窗口中发起。若正在处理另一条PD
       消息、TX结果、Hard/Soft Reset、PR_Swap或DR_Swap，状态机会离开READY；
       此处在每轮前台推进时延后截止点，故回到READY后仍会重新稳定等待完整5秒。
       该动作只更新时间戳，不访问TCPC，不会妨碍原有事件处理。 */
    if (ctx->sink_9v_upgrade_timer_active &&
        (ctx->state != C_TCPM_STATE_READY)) {
        tcpm_pd_arm_9v_upgrade_timer(ctx);
    }

    /* RX/TX/Alert 事件优先于同一毫秒到期的定时器；只有没有已锁存事件时，
       才把“缺少最终发送结果”判为超时。 */
    if ((ctx->state != C_TCPM_STATE_TYPEC_ERROR_RECOVERY) &&
        (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) &&
        (ctx->pd_tx_kind != C_TCPM_PD_TX_HARD_RESET) &&
        tcpm_deadline_expired(ctx->now_ms, ctx->pd_tx_deadline_ms)) {
        /* 截止点先消费一次真实事件。若只收到无关告警，仍检查TX超时；
           若派生出RX/TX任务则留到下一轮，不能把快速响应误当发送失败。 */
        tcpm_state_t previous_state = ctx->state;
        bool handled = tcpm_handle_pending_event(ctx);
        if (ctx->state != previous_state) {
            return true;
        }
        if (!ctx->alert_pending && !ctx->rx_pending &&
            !ctx->tx_result_pending && tcpm_pd_tx_result_timeout_step(ctx)) {
            return true;
        }
        if (handled) {
            return true;
        }
    }

    if (tcpm_pd_pr_swap_state_step(ctx)) {
        return true;
    }

    switch (ctx->state) {
    case C_TCPM_STATE_SEND_REQUEST:
        if (tcpm_handle_pending_event(ctx)) {
            return true;
        }
        if (ctx->pd_tx_kind != C_TCPM_PD_TX_NONE) {
            /* 新 Source_Capabilities 可能先于上一条 Request 的 TX 告警进入前台。
               旧发送结果未确认前禁止覆盖 TCPC 发送缓冲区；通用 TX deadline
               会在告警永久缺失时复位缓冲区并回 INIT。 */
            return true;
        }
        if (ctx->request_sent) {
            ctx->state = C_TCPM_STATE_WAIT_REQUEST_TX;
        } else if (!ctx->got_source_cap ||
                   !tcpm_pd_initial_target_available(ctx)) {
            ctx->state = C_TCPM_STATE_SOURCE_CAP_UNSUPPORTED;
        } else {
            status = tcpm_pd_send_initial_target_request(ctx);
            if (status == TCPM_OK) {
                ctx->state = C_TCPM_STATE_WAIT_REQUEST_TX;
            } else if (status != TCPM_ERR_BUSY) {
                /* 51h/50h失败不再形成“Request -> DD -> Request”紧重试。 */
                tcpm_enter_i2c_error(ctx);
            }
        }
        return true;

    case C_TCPM_STATE_WAIT_REQUEST_TX:
        if (ctx->pd_contract_state == C_TCPM_PD_CONTRACT_ACCEPT_RECEIVED) {
            ctx->state = C_TCPM_STATE_WAIT_PS_RDY;
        } else if (ctx->pd_contract_state ==
                   C_TCPM_PD_CONTRACT_REQUEST_DELIVERED) {
            ctx->state = C_TCPM_STATE_WAIT_SOURCE_RESPONSE;
        } else {
            (void)tcpm_pd_service_wait_events(ctx, &ctx->pd_tx_deadline_ms);
        }
        return true;

    case C_TCPM_STATE_WAIT_SOURCE_RESPONSE:
        if (ctx->pd_contract_state == C_TCPM_PD_CONTRACT_ACCEPT_RECEIVED) {
            ctx->state = C_TCPM_STATE_WAIT_PS_RDY;
        } else if (tcpm_pd_service_wait_events(ctx, &ctx->pd_wait_deadline_ms)) {
            return true;
        } else if (tcpm_deadline_expired(ctx->now_ms,
                                         ctx->pd_wait_deadline_ms)) {
            if (ctx->sink_9v_request_in_progress) {
                /* 15V Request的GoodCRC已收到但对端未在SenderResponseTimer内回复
                   Accept/Reject/Wait。保留最后已确认的回退合同，并在本连接内
                   停止再次升级，不能因此打断正常供电。 */
                tcpm_pd_finish_9v_request_keep_5v(ctx);
                return true;
            }
            /* SenderResponseTimer 到期仍没有 Accept/Reject/Wait，当前 AMS 已失败。
               转入统一协议错误路径，由下一轮只发送一次 Hard Reset。 */
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        }
        return true;

    case C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE:
case C_TCPM_STATE_WAIT_VCONN_SWAP_RESPONSE:
        /* TxSuccessful已证明DR_Swap获得匹配GoodCRC，MessageID也已经递增。
           先处理截止点同时到达的响应；只有确实没有Accept/Wait/Reject/
           Not_Supported时，SenderResponseTimer到期才算一次响应超时。 */
        if (tcpm_pd_service_wait_events(ctx, &ctx->pd_wait_deadline_ms)) {
            return true;
        }
        if (tcpm_deadline_expired(ctx->now_ms, ctx->pd_wait_deadline_ms)) {
            /* 响应超时时发送MessageID已经因TxSuccess加1。若仍有次数，下一次
               使用新ID重新写完整51h/50h；次数用尽后保持原Sink合同，不发
               Hard Reset，也不关闭Sink MOS。 */
            /* 上面的service_events返回false，表示没有调用任何事件处理器，
               因而状态仍是进入本case时的DR/VCONN等待态，不必再重复核对。
               共享等待代码，但各自的重试间隔、次数及终止策略保持独立。 */
            if (ctx->state == C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE) {
                tcpm_pd_schedule_active_dr_swap_retry(ctx, 0u);
            } else {
                tcpm_pd_schedule_active_vconn_swap_retry(ctx);
            }
        }
        return true;

case C_TCPM_STATE_WAIT_DR_SWAP_RETRY:
        /* 重试等待期间仍优先处理Alert#/RX/TX。尤其TxDiscarded同时带有
           ReceiveSOP时，必须先完整读取并W1C接收事件，再到这里决定是否重试。 */
        if (tcpm_pd_service_wait_events(ctx, &ctx->dr_swap_retry_deadline_ms)) {
            return true;
        }
        if ((ctx->state != C_TCPM_STATE_WAIT_DR_SWAP_RETRY) ||
            !tcpm_deadline_expired(ctx->now_ms,
                                   ctx->dr_swap_retry_deadline_ms)) {
            return true;
        }
        if (ctx->dr_swap_retry_blocked ||
            (ctx->dr_swap_attempt_count >= C_TCPM_DR_SWAP_MAX_ATTEMPTS)) {
            /* 防御异常状态恢复：即使外部测试或I2C恢复把状态留在重试态，
               三次上限仍是硬边界，绝不能继续写第四次51h/50h。 */
            ctx->dr_swap_retry_blocked = true;
            ctx->state = C_TCPM_STATE_READY;
            return true;
        }
        if (!tcpm_pd_dr_swap_connection_valid(ctx)) {
            /* 重试条件已经失效时不能为了数据角色交换破坏供电或另一条AMS。
               停止本连接主动尝试；现有连接状态本身仍由相应CC/PD状态机处理。 */
            ctx->dr_swap_retry_blocked = true;
            ctx->dr_swap_request_sent = false;
            ctx->state = C_TCPM_STATE_READY;
            return true;
        }

        status = tcpm_pd_send_dr_swap(ctx);
        if ((status != TCPM_OK) && (status != TCPM_ERR_BUSY)) {
            /* 51h/50h I2C失败交给总线恢复；不得因此关闭Sink路径或Hard Reset。 */
            tcpm_enter_i2c_error(ctx);
        }
        return true;

case C_TCPM_STATE_WAIT_VCONN_SWAP_RETRY:
        /* 100ms退避不屏蔽正常告警。物理断开、Fault、Hard/Soft Reset或其它
           高优先级事件会先改变状态；只有连接和合同仍完整才重新写51h/50h。 */
        if (tcpm_pd_service_wait_events(ctx, &ctx->vconn_swap_deadline_ms)) {
            return true;
        }
        if ((ctx->state != C_TCPM_STATE_WAIT_VCONN_SWAP_RETRY) ||
            !tcpm_deadline_expired(ctx->now_ms,
                                   ctx->vconn_swap_deadline_ms)) {
            return true;
        }
        if (!tcpm_pd_dfp_connection_ready(ctx)) {
            /* 会话条件已经消失，不能把它算作线缆不支持，也不能继续占用TX。
               当前角色/断开恢复由原状态机处理；这里只结束旧请求调度。 */
            ctx->vconn_swap_request_sent = false;
            ctx->state = C_TCPM_STATE_READY;
            return true;
        }
        if (!ctx->device_cap1_decoded.encoding_valid ||
            !ctx->device_cap1_decoded.source_vconn ||
            (ctx->fault_status != 0u)) {
            tcpm_pd_stop_active_vconn_swap_for_connection(ctx);
            return true;
        }
        status = tcpm_pd_send_active_vconn_swap(ctx);
        if ((status != TCPM_OK) && (status != TCPM_ERR_BUSY)) {
            tcpm_enter_i2c_error(ctx);
        }
        return true;

case C_TCPM_STATE_VCONN_SWAP_WAIT_VCONN_ON:
        /* 新VCONN Source等待期间仍优先处理PowerStatus、Fault、Hard Reset和
           CC断开。正常路径不轮询1Eh，只消费VCONNPresent变化产生的告警。 */
        if (tcpm_pd_service_wait_events(ctx, &ctx->vconn_swap_deadline_ms)) {
            return true;
        }
        if ((ctx->power_status &
             (uint8_t)(1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT)) == 0u) {
            if (!tcpm_deadline_expired(ctx->now_ms,
                                       ctx->vconn_swap_deadline_ms)) {
                return true;
            }
            /* 100ms到期后仅补读一次1Eh，覆盖PowerStatus告警丢失；仍无
               VCONNPresent则不能发送虚假的PS_RDY。 */
            if (tcpc_read8(C_TCPCI_REG_POWER_STATUS,
                           &ctx->power_status) != TCPM_OK) {
                tcpm_schedule_i2c_recovery(ctx);
                return true;
            }
            if ((ctx->power_status &
                 (uint8_t)(1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT)) ==
                0u) {
                ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
                return true;
            }
        }
        /* 新Source确认VCONN已经存在后，发送本次交换唯一一条PS_RDY。
           Header仍使用交换前相同的Power/Data Role和当前PD版本。 */
        status = tcpm_pd_send_control(ctx, C_TCPM_PD_MSG_PS_RDY,
                                      C_TCPM_PD_TX_VCONN_SWAP_PS_RDY);
        if (status == TCPM_OK) {
            ctx->state = C_TCPM_STATE_WAIT_VCONN_SWAP_PS_RDY_TX;
        } else {
            tcpm_enter_i2c_error(ctx);
        }
        return true;

case C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY:
        /* 原VCONN Source在对端PS_RDY到达前必须保持B0=1。接收处理器会先
           完整读取30h并W1C，再立即清B0；这里只负责100ms超时保护。 */
        if (tcpm_pd_service_wait_events(ctx, &ctx->vconn_swap_deadline_ms)) {
            return true;
        }
        if (tcpm_deadline_expired(ctx->now_ms,
                                  ctx->vconn_swap_deadline_ms)) {
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        }
        return true;

    case C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED:
        /* Accept 已经保存在本地且 ReceiveSOP 已确认清除。新的硬件告警仍比
           主动角色更新优先，防止恰好到达的 Hard Reset/Detach 被 2Eh 写操作越过。 */
        if (tcpm_handle_pending_event(ctx)) {
            return true;
        }
        if (!ctx->dr_swap_accept_received || !ctx->attached ||
            !ctx->cc_connected || !ctx->cc_result_sink ||
            (ctx->pd_contract_state != C_TCPM_PD_CONTRACT_EXPLICIT)) {
            /* Accept 与当前连接/显式合同不再匹配时不能开放 Host 数据通路。 */
            ctx->dr_swap_accept_received = false;
            ctx->usb_data_path_enabled = false;
            ctx->state = C_TCPM_STATE_READY;
            return true;
        }

        /* 双方已确认DR_Swap后更新MESSAGE_HEADER_INFO；仅改变Data Role。
           Power Role、VCONN、MessageID及VBUS路径均保持不变。 */
        ctx->pd_data_role_initialized = true;
        ctx->pd_data_role_dfp = true;
        if (tcpc_write8(C_TCPCI_REG_MESSAGE_HEADER_INFO,
                        tcpm_pd_message_header_info(ctx)) != TCPM_OK) {
            /* 2Eh 未确认写入时，TCPC 自动 GoodCRC 身份与本地角色可能不一致。
               回退本地 DFP 标志并进入 I2C 恢复，绝不能继续打开 USB 数据。 */
            ctx->pd_data_role_dfp = false;
            ctx->usb_data_path_enabled = false;
            tcpm_enter_i2c_error(ctx);
            return true;
        }

        /* 按锁定方向配置PS8802 Host路径，返回值只表示USB3通路开放，非枚举完成。
           USB2直连不受此接口控制。 */
        ctx->usb_data_path_enabled =
            tcpm_board_enable_usb_host_path(ctx->cc_orientation_cc2);

        /* 撤销本次DR请求/响应/Accept标志并回Ready；DFP保持拒绝降为UFP。
           电源合同及MessageID不复位。 */
        ctx->dr_swap_request_sent = false;
        ctx->dr_swap_response_received = false;
        ctx->dr_swap_accept_received = false;
        ctx->dr_swap_retry_blocked = true;
        ctx->dr_swap_retry_deadline_ms = ctx->now_ms;
        ctx->state = C_TCPM_STATE_READY;
        return true;

    case C_TCPM_STATE_WAIT_PS_RDY:
        if ((ctx->pd_contract_state ==
             C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED) &&
            !ctx->alert_pending) {
            tcpm_pd_commit_sink_contract(ctx);
        } else if (tcpm_pd_service_wait_events(ctx, &ctx->pd_wait_deadline_ms)) {
            return true;
        } else if (tcpm_deadline_expired(ctx->now_ms,
                                         ctx->pd_wait_deadline_ms)) {
            /* Accept 后超过 tPSTransition 上限仍未收到 PS_RDY，合同不能成立。 */
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        }
        return true;

    case C_TCPM_STATE_WAIT_POWER_READY:
        if (tcpm_pd_service_wait_events(ctx, &ctx->sink_vbus_deadline_ms)) {
            return true;
        }
        /* 候选Fixed PDO在物理确认完成前不能覆盖negotiated_*中的已确认合同。
           第一笔电压读取之前先读一次POWER_STATUS；若TCPC宣告支持
           VBUS测量，之后两笔标准70h~71h样本之间只要没有新Alert#，
           就沿用该快照，保证不会满速重复读取1Eh。 */
        sink_vbus_physical_check = ctx->sink_vbus_adc_confirm_pending;
        sink_vbus_measurement_supported =
            ctx->device_cap1_decoded.encoding_valid &&
            ctx->device_cap1_decoded.vbus_measurement_alarm;
        if (!sink_vbus_physical_check ||
            !ctx->sink_vbus_power_status_confirmed) {
            if (tcpc_read8(C_TCPCI_REG_POWER_STATUS,
                           &ctx->power_status) != TCPM_OK) {
                /* 1Eh读取失败是I2C访问异常，不是“VBUS尚未到达目标电压”。
                   第一次失败立即进入现有I2C_ERROR并退避10ms，禁止在
                   WAIT_POWER_READY中以主循环速度反复访问同一寄存器。 */
                tcpm_schedule_i2c_recovery(ctx);
                return true;
            }
            /* 0Dh 等正常快照读取成功后即锁存本阶段的硬件确认。ADC第一次仍为
               旧电压时只清连续合格样本数，不清本标志；否则在5ms采样间隔内
               主循环会满速重复产生 A0 1E A1 0D。PowerStatus若变化，会先通过
               Alert路径刷新 ctx->power_status，本状态随后直接检查最新缓存。 */
            ctx->sink_vbus_power_status_confirmed = true;
        }
        required_power =
            (uint8_t)((1u << C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT) |
                      (1u << C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT) |
                      (1u << C_TCPM_POWER_STATUS_SINKING_VBUS_BIT));
        if (ctx->power_capability_valid &&
            ((ctx->power_status & required_power) == required_power)) {
            if (sink_vbus_physical_check &&
                sink_vbus_measurement_supported) {
                /* 目标电压来自本次Request保存的Fixed PDO字段（单位50mV），
                   而不是写死某一档。项目指定5V、9V、12V、15V使用固定±1V窗口；
                   20V使用板级单独规定的19.00~22.00V窗口。 */
                if (!tcpm_vbus_voltage_window(ctx->pending_voltage_50mv,
                                              &min_vbus_mv, &max_vbus_mv)) {
                    /* Request发送函数只接受Fixed PDO。若这里目标值仍为0，说明
                       上下文已损坏或调用顺序错误，不能把未知VBUS宣布为可用。 */
                    tcpm_pd_sink_voltage_error(ctx, false);
                    return true;
                }
                /* 与72h/76h/78h配置共用窗口，避免手动更改电压范围时两处不一致。 */
                /* PS_RDY以后适配器可能仍在电压边界附近。等待两次间隔5ms的
                   独立锁存ADC样本均处于本档位规定窗口，才允许把候选PDO/RDO
                   变成当前合同并向应用层公布该电压可用。 */
                if (tcpm_deadline_expired(ctx->now_ms,
                                          ctx->sink_vbus_deadline_ms)) {
                    /* 仅自动目标Request的物理确认失败才锁定本连接；初始5V
                       建链失败仍走普通恢复，不会误伤以后正常的20V申请。 */
                    tcpm_pd_sink_voltage_error(ctx, true);
                    return true;
                }
                if (!tcpm_deadline_expired(
                        ctx->now_ms, ctx->sink_vbus_adc_next_sample_ms)) {
                    return true;
                }
                if (!tcpm_board_read_vbus_mv(ctx, &vbus_mv)) {
                    /* 标准70h~71h读取本身失败属于I2C/TCPC访问异常，
                       而不是“电压仍在上升”。
                       交给现有I2C_ERROR退避恢复，不能把一次总线故障伪装成PD
                       协议错误并发送Hard Reset。 */
                    tcpm_schedule_i2c_recovery(ctx);
                    return true;
                }
                if ((vbus_mv < min_vbus_mv) || (vbus_mv > max_vbus_mv)) {
                    /* 首次ADC越界不立即复位；在既有100ms总窗口内每5ms重采样。
                       越界清连续计数，须连续两笔合格才提交合同。 */
                    ctx->sink_vbus_adc_valid_samples = 0u;
                    if (tcpm_deadline_expired(ctx->now_ms,
                                              ctx->sink_vbus_deadline_ms)) {
                        /* 等待到既有100ms上限仍未达到目标PDO电压，才可确认Source
                           的PS_RDY与实际VBUS不一致，进入原有协议错误恢复。 */
                        tcpm_pd_sink_voltage_error(ctx, true);
                    } else {
                        ctx->sink_vbus_adc_next_sample_ms =
                            ctx->now_ms +
                            C_TCPM_SINK_VBUS_ADC_SAMPLE_INTERVAL_MS;
                    }
                    return true;
                }
                ++ctx->sink_vbus_adc_valid_samples;
                if (ctx->sink_vbus_adc_valid_samples <
                    C_TCPM_SINK_VBUS_ADC_VALID_SAMPLES) {
                    ctx->sink_vbus_adc_next_sample_ms =
                        ctx->now_ms + C_TCPM_SINK_VBUS_ADC_SAMPLE_INTERVAL_MS;
                    return true;
                }

                /* 两笔ADC均合格才会走到下面的公共合同提交段。
                   未到采样时间、只合格一笔、越界或I2C失败均已提前返回。 */
            }
            if (sink_vbus_physical_check) {
                /* 支持测量时须通过ADC；未宣告测量能力时完全不访问70h/71h，
                   沿用POWER_STATUS降级确认。提交前配置保护，失败不开放用电许可。 */
                if (!tcpm_vbus_protection_activate(ctx, ctx->pending_voltage_50mv)) {
                    tcpm_schedule_i2c_recovery(ctx);
                    return true;
                }
                tcpm_pd_apply_pending_sink_contract(ctx);
                ctx->sink_9v_request_in_progress = false;
                ctx->sink_vbus_adc_confirm_pending = false;
                ctx->sink_vbus_power_status_confirmed = false;
                ctx->power_available = true;
                ctx->state = C_TCPM_STATE_READY;
                if (ctx->sink_source_caps_deferred) {
                    /* 确认期间收到的最新能力现在才参与策略：若原位置仍提供
                       足够电流的当前电压，保持合同；否则重新协商初始5V。 */
                    ctx->sink_source_caps_deferred = false;
                    if (!tcpm_pd_sink_active_contract_still_advertised(ctx)) {
                        tcpm_pd_cancel_9v_upgrade(ctx);
                        ctx->sink_auto_target_completed = false;
                        ctx->sink_9v_upgrade_cancelled = false;
                        ctx->request_sent = false;
                        ctx->pd_retry_count = 0u;
                        ctx->state = C_TCPM_STATE_SEND_REQUEST;
                        return true;
                    }
                }
                tcpm_pd_arm_9v_upgrade_timer(ctx);
                return true;
            }
            ctx->power_available = true;
            /* 初始Request的PS_RDY已经到达，且TCPCI再次确认了
               VBUSPresent+SinkingVbus。只有这两个条件均成立，5秒后检查20V的
               计时才有意义；不能从刚写Request、仅收到Accept或未开Sink MOS
               时提前开始计时。20V合同完成后，定时器会直接保持关闭，不重复申请。 */
            tcpm_pd_arm_9v_upgrade_timer(ctx);
            ctx->state = C_TCPM_STATE_READY;
        } else if (tcpm_deadline_expired(ctx->now_ms,
                                         ctx->sink_vbus_deadline_ms)) {
            /* PS_RDY 已收到但 TCPCI 仍未确认 VBUSPresent+SinkingVbus，不能向系统
               公布电源可用；按协议错误进入主动 Hard Reset 恢复。 */
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        }
        return true;

    case C_TCPM_STATE_WAIT_SINK_REQUEST_RETRY:
        if (tcpm_pd_service_wait_events(ctx, &ctx->pd_wait_deadline_ms)) {
            return true;
        }
        if (tcpm_deadline_expired(ctx->now_ms,
                                  ctx->pd_wait_deadline_ms)) {
            if (!ctx->attached || !ctx->cc_connected ||
                !ctx->cc_result_sink || !ctx->got_source_cap ||
                !tcpm_pd_initial_target_available(ctx)) {
                ctx->state = C_TCPM_STATE_INIT;
            } else {
                /* Wait 延迟期结束后这是一条“新的”Request，send 函数会使用
                   上一次 GoodCRC 后已递增的 Sink MessageID。 */
                ctx->request_sent = false;
                ctx->state = C_TCPM_STATE_SEND_REQUEST;
            }
        }
        return true;

case C_TCPM_STATE_WAIT_SOURCE_CAP_RETRY:
        /* SourceCapabilityTimer 等待期间仍优先处理 Alert#、接收消息和其他 TX 结果。
           这保证 CC Open、PowerStatus 变化或 Fault 不会被 100 ms 定时器挡住。 */
        if (tcpm_pd_service_wait_events(ctx, &ctx->source_cap_retry_deadline_ms)) {
            return true;
        }
        if (!tcpm_deadline_expired(ctx->now_ms,
                                   ctx->source_cap_retry_deadline_ms)) {
            return true;
        }

        /* 定时器到期后重新读取真实硬件状态，不能只检查 100 ms 前缓存的 attached。
           顺序按板级调试要求固定为 CC_STATUS(1Dh) -> POWER_STATUS(1Eh)。 */
        if (tcpc_read8(C_TCPCI_REG_CC_STATUS, &ctx->cc_status) != TCPM_OK) {
            tcpm_schedule_i2c_recovery(ctx);
            return true;
        }
        if (!ctx->attached || !ctx->cc_connected || ctx->cc_result_sink ||
            !tcpm_pd_source_active_cc_has_rd(ctx, ctx->cc_status)) {
            /* 有效 CC 已经不是 SRC.Rd（典型读回 00h）就是物理断开。进入现有
               Source detach 关电流程，绝不能继续写 TX 缓冲区。 */
            tcpm_cc_begin_source_detach(ctx);
            return true;
        }
        if (tcpc_read8(C_TCPCI_REG_POWER_STATUS,
                       &ctx->power_status) != TCPM_OK) {
            tcpm_schedule_i2c_recovery(ctx);
            return true;
        }

        /* Alert# 可能恰好在读取 1Dh/1Eh 期间拉低。此时先回主循环读取 ALERT，
           避免 Fault/CC/Power 新事件与本轮能力重发发生竞态。 */
        if (tcpm_alert_line_is_asserted()) {
            ctx->alert_pending = true;
            return true;
        }
        if ((ctx->fault_status != 0u) ||
            !tcpm_pd_source_vbus_is_still_ready(ctx->power_status)) {
            /* CC 仍在但 1Eh 不是典型正常的 1Ch，或已有未恢复 Fault：关闭 Source
               path 并进入电源错误恢复，而不是在异常 VBUS 上继续广播。 */
            tcpm_source_vbus_enable_failed(ctx);
            return true;
        }

        /* 所有条件均满足后才开始一次新的策略层发送。MessageID 在失败时没有
           递增，因此重发仍使用原 ID；TCPC 内部再次执行初发+两次硬件重试。 */
        if (tcpm_pd_send_source_caps_5v(ctx) != TCPM_OK) {
            tcpm_schedule_i2c_recovery(ctx);
        } else {
            ctx->state = C_TCPM_STATE_READY;
        }
        return true;

    case C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY:
        /* Alert/RX/TX始终优先于定时器。SOP' TxSuccess、Identity响应及失败
           都沿用现有统一处理入口；本状态只负责等待结果并衔接首包SourceCap。 */
        if (tcpm_handle_pending_event(ctx)) {
            return true;
        }
        if (ctx->state != C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY) {
            return true;
        }
        if (!ctx->attached || !ctx->cc_connected || ctx->cc_result_sink) {
            tcpm_cc_begin_source_detach(ctx);
            return true;
        }
        if (!ctx->vconn_source ||
            ((ctx->power_status &
              (uint8_t)(1u << C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT)) == 0u) ||
            (ctx->fault_status != 0u)) {
            /* Ra连接却无法维持VCONN时不能把SOP'失败伪装成普通无标记线缆。
               关闭Source路径并走现有安全恢复，避免在异常供电上继续协商。 */
            tcpm_source_vbus_enable_failed(ctx);
            return true;
        }
        if (ctx->cable_discovery_state ==
            C_TCPM_CABLE_DISCOVERY_COMPLETE) {
            bool retry_after_contract = !ctx->cable_identity_valid;

            /* ACK或安全回退均不能卡住首次供电协商。失败时把子状态恢复IDLE，
               使显式合同建立后原Ready流程仍可再次查询；成功则保留身份缓存。 */
            if (retry_after_contract) {
                ctx->cable_discovery_state = C_TCPM_CABLE_DISCOVERY_IDLE;
                ctx->cable_discovery_attempt_count = 0u;
                ctx->cable_busy_count = 0u;
                ctx->cable_discovery_deadline_ms = ctx->now_ms;
            }
            if (tcpm_pd_send_source_caps_5v(ctx) != TCPM_OK) {
                tcpm_schedule_i2c_recovery(ctx);
            } else {
                /* READY在这里仍只是首次SourceCap的TX等待入口，显式合同尚未
                   建立；发送结果由通用30ms保护和TX告警继续推进。 */
                ctx->state = C_TCPM_STATE_READY;
            }
            return true;
        }
        (void)tcpm_pd_cable_discovery_step(ctx);
        return true;

    case C_TCPM_STATE_WAIT_SOURCE_REQUEST:
        /* Source_Capabilities 已经收到 GoodCRC，因此对端不是普通的非 PD 负载。
           等待期间必须先处理 Alert/RX/TX，不能因为定时器而漏掉恰好在截止点到达
           的 Request。完整 Request 会在 RX 解析中缓存 RDO、把状态转回 READY，
           随后发送 Accept 或 Reject。 */
        alert_was_pending = ctx->alert_pending;
        rx_was_pending = ctx->rx_pending;
        tx_was_pending = ctx->tx_result_pending;
        if (tcpm_handle_pending_event(ctx)) {
            if ((ctx->state == C_TCPM_STATE_WAIT_SOURCE_REQUEST) &&
                tcpm_deadline_expired(ctx->now_ms,
                                      ctx->source_request_deadline_ms) &&
                ((alert_was_pending && ctx->alert_pending) ||
                 (rx_was_pending && ctx->rx_pending) ||
                 (tx_was_pending && ctx->tx_result_pending))) {
                /* 只有“本轮开始前就存在的同一个任务”在处理后仍然挂起，才说明
                   I2C 读取/W1C 失败。若处理 ALERT 后新产生 rx_pending，则那是
                   正常的两阶段接收流程，必须留给下一轮读取完整 Request。 */
                tcpm_schedule_i2c_recovery(ctx);
            }
            if ((ctx->state != C_TCPM_STATE_WAIT_SOURCE_REQUEST) ||
                ctx->alert_pending || ctx->rx_pending || ctx->tx_result_pending) {
                return true;
            }
        }
        if (tcpm_deadline_expired(ctx->now_ms,
                                  ctx->source_request_deadline_ms)) {
            /* GoodCRC 已证明 Sink 具备 PD 接收能力，却未在 tSenderResponse 内发送
               Request，当前能力协商不能继续。转入统一协议恢复；Hard Reset 由
               下一轮 PROTOCOL_ERROR 状态发送，避免同一次 tcpm_poll() 连续操作。 */
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        }
        return true;

    case C_TCPM_STATE_READY:
        /* Ready且合同/供电稳定后才首次主动DR_Swap；Sink/UFP的数据通路保持关闭，
           失败则有限重试，不为取得DFP而破坏供电。 */
        /* 5秒窗口不是“忽略协议”的延时。只要已有Alert#、接收帧或上一笔TX
           结果尚待处理，先把截止点重新放到当前时刻+5秒，再交给原有事件
           状态机。这样事件持续期间会持续重置；最后一个事件被处理完成后，
           才真正开始一段完整、安静的5秒等待。 */
        if (ctx->sink_9v_upgrade_timer_active &&
            (ctx->alert_pending || ctx->rx_pending || ctx->tx_result_pending ||
             tcpm_alert_line_is_asserted())) {
            tcpm_pd_arm_9v_upgrade_timer(ctx);
        }
        if (tcpm_handle_pending_event(ctx)) {
            return true;
        }
        /* 只有READY、没有待处理Alert/RX/TX/Swap且5秒确实到期时，函数才会
           检查缓存的Source_Capabilities、3A线缆边界、65W板级限制及POWER_STATUS，
           然后用当前会话角色、PD版本与下一个MessageID生成新Request。 */
        /* 对端身份响应等待也是AMS；先处理上面的事件，再判断30ms截止点，
           此期间不插入5秒升压、VCONN或DR_Swap。接收抢占会先取消此子状态。 */
        /* 后继供电/交换AMS完成后才释放Rp；仅查询DONE而TX仍在途时不能释放。 */
        if (ctx->partner_ams_rp_ng &&
            ((ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_IDLE) ||
             (ctx->partner_discovery_state >= C_TCPM_PARTNER_DISCOVERY_RETRY)) &&
            (ctx->pd_tx_kind == C_TCPM_PD_TX_NONE) && !ctx->source_contract_pending &&
            !ctx->pr_swap_in_progress) {
            if (!tcpm_pd_finish_partner_ams(ctx)) {
                tcpm_enter_i2c_error(ctx);
                return true;
            }
        }
        /* 先恢复Source的SinkTxOK，再重新开始曾被合法高优先级AMS/Soft Reset
           推迟的普通SOP发现。该函数只改软件子状态，本轮不会连续发送VDM。 */
        tcpm_pd_restart_deferred_partner_discovery(ctx);
        if (((ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_RESPONSE) ||
             (ctx->partner_discovery_state == C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX)) &&
            tcpm_pd_partner_discovery_step(ctx)) {
            if (ctx->sink_9v_upgrade_timer_active) { tcpm_pd_arm_9v_upgrade_timer(ctx); }
            return true;
        }
        tcpm_altmode_ready(ctx);
        if (ctx->state != C_TCPM_STATE_READY) return true;
        if (tcpm_pd_sink_9v_upgrade_timer_step(ctx)) {
            return true;
        }
        /* 稳定DFP在合同和电源有效后开放USB3，包括初始Source及恢复后的Sink。
           已开放不重复切Safe；保留Fault、PR_Swap、在途TX检查。 */
        if (!ctx->usb_data_path_enabled && !ctx->altmode.mux_owned &&
            tcpm_pd_dfp_connection_ready(ctx) &&
            !ctx->pr_swap_in_progress && !ctx->source_contract_pending &&
            (ctx->fault_status == 0u) &&
            (ctx->pd_tx_kind == C_TCPM_PD_TX_NONE)) {
            ctx->usb_data_path_enabled =
                tcpm_board_enable_usb_host_path(ctx->cc_orientation_cc2);
        }
        if (!ctx->cc_result_sink && ctx->source_contract_pending &&
            !ctx->source_accept_sent &&
            (ctx->pd_tx_kind == C_TCPM_PD_TX_NONE)) {
            tcpm_pd_answer_source_request(ctx);
        } else if (tcpm_pd_dr_swap_connection_valid(ctx) &&
                   !ctx->dr_swap_request_sent && !ctx->dr_swap_retry_blocked &&
                   (ctx->dr_swap_attempt_count == 0u)) {
            /* 首次提交成功后会置 dr_swap_request_sent，后续 TxFailed、Wait 或
               响应超时均只由既有 WAIT_DR_SWAP_RETRY 状态执行有限重试，不能
               在 READY 中再次把尝试次数清零或无限重发。 */
            status = tcpm_pd_send_dr_swap(ctx);
            if ((status != TCPM_OK) && (status != TCPM_ERR_BUSY)) {
                /* 参数以外的失败只可能来自51h/50h I2C事务；交给既有总线恢复，
                   不改变当前Sink合同或关闭Sink MOS。 */
                tcpm_enter_i2c_error(ctx);
            }
        } else if (tcpm_pd_active_vconn_swap_conditions_valid(ctx)) {
            /* 线缆发现条件除VCONN外已经满足时，先用普通SOP取得VCONN角色。
               本轮只提交VCONN_Swap，Accept前绝不打开B0，也不会继续向SOP'
               写Discover Identity。 */
            status = tcpm_pd_send_active_vconn_swap(ctx);
            if ((status != TCPM_OK) && (status != TCPM_ERR_BUSY)) {
                tcpm_enter_i2c_error(ctx);
            }
        } else if ((C_TCPM_ALT_MODE_ENABLE != 0u) && !ctx->vconn_source &&
                   (ctx->cable_discovery_state !=
                    C_TCPM_CABLE_DISCOVERY_COMPLETE) &&
                   tcpm_pd_dfp_connection_ready(ctx) &&
                   (!ctx->device_cap1_decoded.encoding_valid ||
                    !ctx->device_cap1_decoded.source_vconn)) {
            /* TCPC本身不能提供VCONN时，主动交换即使获得Accept也无法履约。
               本连接直接结束线缆发现，保持普通SOP合同和DFP功能，不发送一条
               注定无法完成的VCONN_Swap。 */
            tcpm_pd_stop_active_vconn_swap_for_connection(ctx);
        } else if (tcpm_pd_cable_discovery_step(ctx)) {
            /* SOP'优先于普通SOP身份查询；供电/角色策略又优先于SOP'。
               开始或推进一步后返回主循环，不连续提交其它PD发送。 */
        } else {
            (void)tcpm_pd_partner_discovery_step(ctx);
        }
        return true;

    case C_TCPM_STATE_REQUEST_TX_ERROR:
        /* TCPC 已明确报告 Request Failed/Discarded。本次 AMS 无法继续，下一轮
           进入统一 PROTOCOL_ERROR 路径并只发送一次 Hard Reset。 */
        ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        return true;

    case C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT:
        if (tcpm_pd_service_wait_events(ctx, &ctx->pd_wait_deadline_ms)) {
            return true;
        }
        if (tcpm_deadline_expired(ctx->now_ms,
                                  ctx->pd_wait_deadline_ms)) {
            /* Soft Reset已获GoodCRC但对端未在SenderResponseTimer内Accept，
               协议层仍未同步，升级为统一Hard Reset恢复。 */
            ctx->state = C_TCPM_STATE_PROTOCOL_ERROR;
        }
        return true;

    case C_TCPM_STATE_PROTOCOL_ERROR:
        /* 已进入协议错误就不再继续原合同的 Request/Accept/PS_RDY。先让更高优先级
           的 Alert、RX、TX 结果得到处理；若链路仍附着，则仅发一次 Hard Reset。
           发送后 pd_tx_kind 保持 HARD_RESET，必须等待 TCPC 的 TX 结果，禁止轮询
           主循环时重复写 TRANSMIT。 */
        if (ctx->pd_tx_kind == C_TCPM_PD_TX_HARD_RESET ?
            tcpm_pd_service_wait_events(ctx, &ctx->hard_reset_tx_deadline_ms) :
            tcpm_handle_pending_event(ctx)) {
            return true;
        }
        if (!ctx->attached || !ctx->cc_connected ||
            (ctx->pd_tx_kind == C_TCPM_PD_TX_HARD_RESET)) {
            if ((ctx->pd_tx_kind == C_TCPM_PD_TX_HARD_RESET) &&
                tcpm_deadline_expired(ctx->now_ms,
                                      ctx->hard_reset_tx_deadline_ms)) {
                /* 发送结果未知，先安全关断旧路径再重探测，不能直接INIT。
                   不在这里重复写TRANSMIT=05h，也不凭空完成MessageID。 */
                ctx->pd_tx_kind = C_TCPM_PD_TX_NONE;
                tcpm_enter_i2c_error(ctx);
            }
            return true;
        }
        if (tcpm_pd_send_hard_reset(ctx) != TCPM_OK) {
            tcpm_enter_i2c_error(ctx);
        }
        return true;

    case C_TCPM_STATE_WAIT_DR_SWAP_ACCEPT_TX:
    case C_TCPM_STATE_WAIT_DR_SWAP_REJECT_TX:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_ACCEPT_TX:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_PS_RDY_TX:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_REJECT_TX:
    case C_TCPM_STATE_WAIT_VCONN_SWAP_REQUEST_TX:
    case C_TCPM_STATE_SOURCE_CAP_UNSUPPORTED:
    case C_TCPM_STATE_WAIT_SOURCE_PS_RDY_TX:
    case C_TCPM_STATE_WAIT_SOFT_RESET_TX:
        /* 等待类状态共用事件服务；发送结果和超时仍由原TX入口处理。 */
        (void)tcpm_handle_pending_event(ctx);
        return true;

    default:
        return false;
    }
}

void tcpm_pd_reset_protocol(tcpm_context_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    /* 汇编 tcpm_reset_pd_protocol_state/tcpm_clear_pd_contract_cache 在
       Hard Reset、物理 detach 与 INIT 时清空同一组协议会话数据；Type-C attach、
       最终角色与方向由调用者决定是否保留。候选、已公布和已协商 PDO/RDO 以及
       系统用电许可必须同步撤销，防止下一连接沿用旧合同。 */
    /* 下列三段memset只覆盖“协议会话字段”，不覆盖Type-C附着/方向，也不
       覆盖板级PR_Swap实时条件。用offsetof计算成员边界，即使编译器在成员间
       插入对齐填充也不会写到相邻的保留字段。 */
    memset(&ctx->sink_cap_discard_retry_used, 0,
           offsetof(tcpm_context_t,
                    sink_auto_target_voltage_fault_latched) -
               offsetof(tcpm_context_t, sink_cap_discard_retry_used));

    /* 协议复位、Hard Reset、Detach 和重新初始化均撤销 USB 数据许可。
       必须在清软件标志前关闭实际MUX/PHY，避免清零后遗漏硬件关断。 */
    if (ctx->usb_data_path_enabled || ctx->altmode.mux_owned) {
        tcpm_board_disable_usb_data_path();
    }
    memset(&ctx->sink_9v_upgrade_cancelled, 0,
           offsetof(tcpm_context_t, hard_reset_received) -
               offsetof(tcpm_context_t, sink_9v_upgrade_cancelled));
    /* hard_reset_received由恢复流程单独保存，不能随普通协议字段一起清除。 */
    ctx->sink_rearm_sent = false;

    memset(&ctx->pr_swap_in_progress, 0,
           offsetof(tcpm_context_t, alert) -
               offsetof(tcpm_context_t, pr_swap_in_progress));

    /* 从MessageID到selected_pdo均是数字型PD会话数据；TCPC标准输入/输出
       能力紧随其后，Hard Reset时仍需保留，所以清零在它们之前停止。 */
    memset(&ctx->pd_message_id, 0,
           offsetof(tcpm_context_t, standard_input_cap) -
               offsetof(tcpm_context_t, pd_message_id));
    /* 新协议会话从本机最高版本PD3.0开始；收到PD2.0报文后再向下降级。 */
    ctx->pd_spec_revision = C_TCPM_PD_SPEC_REV30;
    ctx->pr_swap_return_state = C_TCPM_STATE_READY;

    memset(&ctx->source_request_current_10ma, 0,
           offsetof(tcpm_context_t, source_transition_deadline_ms) -
               offsetof(tcpm_context_t, source_request_current_10ma));

    /* RX/TX待处理标志位于物理连接字段与协议缓存的分界处，不适合并入上面的
       连续区间，因而在这里明确清除。 */
    ctx->rx_pending = false;
    ctx->tx_result_pending = false;
    ctx->tx_status = 0u;
    /* sink_auto_target_voltage_fault_latched故意不在协议复位中清除。Hard
       Reset只重新同步PD会话，不能让同一物理连接再次进入“20V异常→复位”
       循环；真正CC Open由tcpm_cc.c的物理断开入口解除。 */
    ctx->sink_vbus_adc_next_sample_ms = ctx->now_ms;
    ctx->cable_discovery_deadline_ms = ctx->now_ms;
    ctx->partner_discovery_deadline_ms = ctx->now_ms;
    ctx->source_transition_deadline_ms = ctx->now_ms;
    ctx->sink_9v_upgrade_deadline_ms = ctx->now_ms;
    ctx->pr_swap_sink_wait_cap_deadline_ms = ctx->now_ms;
    ctx->pr_swap_cc_invalid_deadline_ms = ctx->now_ms;
    ctx->vconn_swap_deadline_ms = ctx->now_ms;
    ctx->pd_tx_deadline_ms = ctx->now_ms;
    ctx->pd_wait_deadline_ms = ctx->now_ms;
    ctx->dr_swap_retry_deadline_ms = ctx->now_ms;
    ctx->source_cap_retry_deadline_ms = ctx->now_ms;
    ctx->source_request_deadline_ms = ctx->now_ms;
    ctx->hard_reset_tx_deadline_ms = ctx->now_ms;
    ctx->hard_reset_recovery_deadline_ms = ctx->now_ms;
    ctx->pr_swap_deadline_ms = ctx->now_ms;
    ctx->pr_swap_poll_deadline_ms = ctx->now_ms;
    ctx->extended_status = 0u;
    ctx->extended_status_from_alert = false;
    /* pending_pdo之后直到结构体末尾全部是PD数据数组和RX长度，可一次性清除
       候选PDO/RDO、Source能力、合同、线缆VDO与接收缓存。 */
    memset(&ctx->pending_pdo, 0,
           sizeof(*ctx) - offsetof(tcpm_context_t, pending_pdo));
}
