#ifndef TCPM_H
#define TCPM_H

#include <stddef.h>

#include "tcpm_defs.h"
#include "tcpm_altmode.h"

/* 每笔读写I2C事务均只提交一次。超时、ARLO、BERR或NACK立即交回前台状态机，
   由I2C_ERROR的10ms非阻塞退避统一恢复，禁止在底层连续阻塞重试。 */
#define TCPM_I2C_TIMEOUT_MS 25u

#define TCPM_CC_STATUS_OPEN 0x00u
#define TCPM_CC_STATUS_CC1_RD C_TCPM_CC1_SRC_RD
#define TCPM_CC_STATUS_CC2_RD C_TCPM_CC2_SRC_RD

typedef enum {
    TCPM_OK = 0,
    TCPM_ERR_PARAM,
    TCPM_ERR_TIMEOUT,
    TCPM_ERR_NACK,
    TCPM_ERR_BUS,
    TCPM_ERR_ARB,
    /* 当前协议状态不允许开始新的 AMS，例如仍有 ALERT/RX/TX 未处理。
       它不是 I2C 物理总线错误，调用者应先让前台状态机消费旧事件。 */
    TCPM_ERR_BUSY
} tcpm_status_t;

/* DEVICE_CAPABILITIES_1(24h~25h)的RAM解码结果。保留原始16位快照
   是为了抓包诊断，这个结构则让运行代码不必在各处重复写位运算。
   单bit能力使用bool；Source Resistor和Power Roles是多bit字段，
   必须保留完整编码，不能把其中每一bit当成独立功能。 */
typedef struct {
    bool vbus_nondefault_target;
    bool vbus_ocp_reporting;
    bool vbus_ovp_reporting;
    bool bleed_discharge;
    bool force_discharge;
    bool vbus_measurement_alarm;
    uint8_t source_resistor_supported;
    uint8_t power_roles_supported;
    bool sop_debug_support;
    bool source_vconn;
    bool sink_vbus;
    bool source_nondefault_vbus;
    bool source_vbus;
    /* false表示出现保留字段，或SourceNondefaultVbus=1但B10=0
       这类违反TCPCI位间依赖的矛盾声明。 */
    bool encoding_valid;
} tcpm_device_capabilities_1_t;

typedef struct {
    /* -------- 状态机和时间 --------
       volatile 表示该字段可能在中断中改变，编译器每次使用时必须重新读取。 */
    tcpm_state_t state;
    volatile bool alert_pending;
    /* 连续读取 ALERT(10h) 失败计数。只有本次10h读取成功才清零；避免低电平
       Alert# + I2C异常使每一轮状态机都只重试同一笔读事务。 */
    uint8_t alert_i2c_failure_count;
    /* PB5仍为低、但ALERT连续返回0000h的矛盾快照计数。 */
    uint8_t alert_zero_while_low_count;
    /* Rp恢复责任不属于可清零的PD会话区；Hard Reset后仍需恢复SinkTxOK。
       INIT会完整重配CC；其它路径由仲裁结束函数读改写清除此标志。 */
    bool partner_ams_rp_ng;
    volatile uint32_t now_ms;
    uint32_t deadline_ms;
    /* WAIT_TCPC_INIT除1ms轮询时刻外还需要独立总截止时间，避免B6永久为1时
       主状态机永远无法进入CONFIG和Look4Connection。 */
    uint32_t tcpc_init_timeout_deadline_ms;
    uint32_t cc_confirm_deadline_ms;
    /* SourceVbusDefaultVoltage 发出后等待 POWER_STATUS 告警的安全截止时间。 */
    uint32_t source_vbus_deadline_ms;
    /* 放电安全截止时间：Source建立失败并发出66h、正常Source detach，及正常
       Sink detach均复用此绝对时间。到期仍未撤销VBUS时进入电源控制错误态，
       不允许继续轮询或带电重启DRP。 */
    uint32_t source_discharge_deadline_ms;
    /* 普通 Source 拔线或 Source 建立失败关断时，20h.vSafe0V 的下一次允许
       读取时刻。它只限制读取频率，不替代上面的 1 s 安全总超时。 */
    uint32_t source_discharge_poll_deadline_ms;
    /* Sink 初次 WAIT_SINK_VBUS 使用 275 ms；发出 SinkVbus 后以及签约后的
       电源确认改用 100 ms。各阶段进入时都会重新装载这个绝对截止时间。 */
    uint32_t sink_vbus_deadline_ms;
    /* -------- Type-C 连接状态 -------- */
    bool attached;
    bool cc_connected;
    bool cc_result_sink;
    /* USB PD 的 Data Role 与 Power Role 是两个独立字段。首次附着沿用
       Source=DFP、Sink=UFP；PR_Swap 期间只改变 cc_result_sink，绝不能
       同时翻转本字段。主动 DR_Swap 收到并保存 Accept 后才把 Sink/UFP
       改为 Sink/DFP。 */
    bool pd_data_role_dfp;
    /* false 只存在于刚清零、尚未完成首次附着的上下文；此时消息构造辅助函数
       为兼容初始化阶段按 Source=DFP/Sink=UFP 推导。首次附着或 PR_Swap
       评估后置 true，交换完成后便始终使用上面的独立数据角色。 */
    bool pd_data_role_initialized;
    bool cc_orientation_cc2;
    /* true表示本次物理连接中，TCPM已经依据Source侧非活动CC=Ra成功置位
       POWER_CONTROL.EnableVCONN。它是VCONN Source角色的权威软件记录：
       PR_Swap/DR_Swap保留，物理断开和Error Recovery关闭后清零。 */
    bool vconn_source;
    bool cc_debounce_active;
    bool cc_confirm_due;
    bool cc_mos_allowed;
    bool source_vbus_wait;
    /* Source开电前等待vSafe0V；开电后仅欠压时开启5ms补测。 */
    bool source_safe0v_wait;
    bool source_vbus_adc_wait;
    bool sink_vbus_wait;
    bool sink_path_wait;
    bool sink_path_alert_only;
    /* 只有 SinkVbus(55h) 已经被 TCPC 成功接受后才为 true；仅在该标志为 true
       时允许发送 DisableSinkVbus(44h)，避免关闭一个从未打开的 Sink 通路。 */
    bool sink_path_enabled;
    /* TCPC硬件报警的状态记录，不随普通PD协议缓存清零。只有B5置1并完成
       报警W1C才清此标志，防止Soft Reset或部分I2C失败遗忘仍启用的报警。 */
    bool vbus_voltage_alarms_enabled;
    /* 最近一次运行期电压报警的测量值，仅作诊断；测量失败记0并安全关断。 */
    uint16_t vbus_last_alarm_mv;
    /* I2C恢复后从POWER_STATUS读到的残留电源方向。恢复放电状态使用这两个
       标志决定Source需要vSafe0V，而Sink只需确认输入MOS已经关闭。 */
    bool i2c_recovery_source_cleanup;
    bool i2c_recovery_sink_cleanup;
    /* Hard Reset电源恢复子阶段；不与PD消息缓存的memset区域重叠。 */
    uint8_t hard_reset_phase;
    uint32_t hard_reset_phase_deadline_ms;
    uint32_t hard_reset_poll_deadline_ms;
    bool power_status_from_alert;
    /* true表示本轮ALERT.B13已经按“先读20h、后W1C”的顺序保存了
       EXTENDED_STATUS。PR_Swap关断状态可直接消费该快照，避免清告警后
       紧接着重复读取20h；消费后必须清零，后续仍等待新告警或限速轮询。 */
    bool extended_status_from_alert;
    bool rx_pending;
    bool tx_result_pending;
    /* Get_Sink_Cap 的一次回复若被 TCPC 标记为 TxDiscarded，且期间没有收到会
       改变策略的消息，允许用同一 MessageID 最多重新提交一次。该标志防止
       TxDiscarded -> 重发形成无休止循环；下一次新的 Get_Sink_Cap 才会清零。 */
    bool sink_cap_discard_retry_used;
    /* Sink_Capabilities 等待发送结果期间收到 Soft_Reset、PR_Swap 或 DR_Swap
       时置位。这些消息会改变当前AMS或角色策略，因此即使随后出现TxDiscarded，
       也必须取消旧回复，而不能覆盖TCPC发送缓冲区重发。 */
    bool sink_cap_reply_invalidated;
    /* 初始5V显式合同与TCPCI电源状态确认完成后，自动20V策略使用此非阻塞
       定时器。字段名中的9v为旧工程兼容名；它只记录绝对到期时刻，不会阻塞
       主循环中的Alert#、PD或CC处理。 */
    bool sink_9v_upgrade_timer_active;
    /* 自动目标电压（当前为20V）已经完成 Request、Accept、PS_RDY 与两笔ADC
       实测确认后置位。本标志属于本次 Sink 供电会话，而不是简单的“已经发过
       Request”：只有它为 true，才表示当前合同已经真实切到目标电压。这样即使
       PR_Swap 前本端曾是5V Source，或后续收到重复的状态告警，也不会把旧的
       active_voltage 误当成新的 Sink 合同并再次启动5秒升级策略。 */
    bool sink_auto_target_completed;
    /* 自动目标电压已经收到PS_RDY、但在100ms物理确认窗口内始终未通过VBUS
       ADC时置位。该标志属于当前物理CC连接：Hard/Soft Reset与普通PD协议
       复位均保留，避免恢复5V后每5秒重复申请同一异常高压；仅锁定CC实际
       Open（或Source侧锁定Rd消失）时清除。 */
    bool sink_auto_target_voltage_fault_latched;
    /* CC断开、VBUS/Fault、Hard或Soft Reset、PR_Swap、合同失效等会话边界均
       置位；同一套Source_Capabilities下不再重新启动5秒后的20V请求。对端重新
       发布一套Source_Capabilities时会重新评估并清除该锁定。 */
    bool sink_9v_upgrade_cancelled;
    /* 最近缓存的Source_Capabilities中不存在可在本机3A/65W板级限制内使用的
       自动目标Fixed PDO（当前20V）时置位。字段名中的9v为旧工程兼容名；它
       仅记录适配器能力，不影响当前5V合同或Sink MOS；收到新能力包后必须
       重新计算，不能跨能力快照沿用。 */
    bool sink_9v_adapter_unsupported;
    /* 20V Request已经提交但尚未得到最终协议结论。它用于保证TxFailed、Wait、
       Reject或SenderResponse超时后保留原5V显式合同，而非套用首次5V协商的
       Hard Reset/重新协商路径。 */
    bool sink_9v_request_in_progress;
    /* 高压PS_RDY已收到、但标准70h~71h尚未完成物理电压确认时，如果Source又
       发布Source_Capabilities，只能保存最新能力快照，不能覆盖pending 20V
       PDO/RDO或立即回发5V Request。电压确认完成后再按这份快照核对20V合同。 */
    bool sink_source_caps_deferred;
    /* 任意Fixed PDO的PS_RDY后的物理确认。目标电压由pending PDO解析，只有
       连续两笔70h~71h测量均在该档位规定窗口内，才提交pending
       PDO/RDO并置power_available。next_sample为两笔采样间隔，避免同一
       TCPC电压转换结果被重复计数。若TCPC没有宣告测量能力则走POWER_STATUS降级路径。 */
    bool sink_vbus_adc_confirm_pending;
    /* 进入 WAIT_POWER_READY 后，POWER_STATUS 只需先确认一次。后续若 ADC 尚未
       达到目标电压，按采样间隔继续读70h~71h，不能因为合格样本数仍为0就在
       每次主循环重复读 1Eh。新的 PowerStatus Alert 会由告警处理器刷新缓存。 */
    bool sink_vbus_power_status_confirmed;
    uint8_t sink_vbus_adc_valid_samples;
    uint32_t sink_vbus_adc_next_sample_ms;
    /* -------- USB PD 协议及供电协商状态 -------- */
    bool got_source_cap;
    bool request_sent;
    bool source_contract_pending;
    bool source_accept_sent;
    bool source_accept_confirmed;
    bool power_capability_valid;
    bool power_available;
    /* 第一组 Fixed Source PDO 的能力位：B26=USB Communications Capable，
       B25=Dual-Role Data。TCPCI 没有独立寄存器可查询这两个对端能力，必须
       在完整读取 Source_Capabilities 后由 TCPM 从 PDO 小端字节中保存。 */
    bool partner_usb_comm;
    bool partner_drd;
    /* 软件记录的PS8802 USB3通路状态。初始Sink/UFP、DR_Swap未完成或协议
       会话被清理时为false；DFP调用板级接口后置true。不是USB枚举结果，
       也不表示原理图中直连的USB2 D+/D-已被物理隔离。 */
    bool usb_data_path_enabled;
    /* DR_Swap 控制消息已成功写入 TCPC 发送缓冲区并提交 TRANSMIT 后置 true。
       TxFailed/TxDiscarded 后清零；TxSuccessful 后在等待 Accept/Reject/Wait 期间
       保持为 true。首次请求由READY在显式合同、VBUS和对端DRD能力均确认后
       自动发起；2Eh成功更新为DFP后也会清零，表示本次交换已完整结束。 */
    bool dr_swap_request_sent;
    /* 主动DR_Swap的Accept/Wait/Reject/Not_Supported已完整保存并W1C后置true。
       用于处理“TxSuccess和响应同时到达”：Tx结果仍递增MessageID，但不得再
       覆盖响应已经选定的角色更新、延时重试或本连接终止状态。 */
    bool dr_swap_response_received;
    /* Reject、Not_Supported或三次尝试全部用尽后置true。本连接保持原Sink
       供电合同并停止主动DR_Swap；协议复位/新连接时清零。 */
    bool dr_swap_retry_blocked;
    /* true 表示本次 DR_Swap 已经满足“可以改变 Data Role”的条件：
       - 本机主动请求时，已完整保存对端 Accept 并成功 W1C ReceiveSOP；
       - 本机回复 Accept 时，TCPC 已上报 TxSuccessful，证明对端已回 GoodCRC。
       置位之前必须保持 Sink/UFP 和 USB 数据关闭；角色切换由后续独立状态执行。 */
    bool dr_swap_accept_received;
    /* 主动VCONN_Swap只服务于后续SOP'线缆发现。request_sent覆盖请求已提交、
       等待GoodCRC或等待响应阶段；Reject/Not_Supported或三次尝试用尽后，
       retry_blocked在本次物理连接内保持，防止Ready每轮重新发起。Detach、
       Hard/Soft Reset的协议清理会重新清零。 */
    bool vconn_swap_request_sent;
    bool vconn_swap_retry_blocked;
    /* true 表示当前 Hard Reset 由对端发起，恢复 vSafe5V 后需要 W1C ALERT.B3。 */
    bool hard_reset_received;
    /* true 表示 Sink 在 Hard Reset 恢复中已补发过一次 SinkVbus(0x55)，正在等待
       POWER_STATUS.SinkingVbus 置位；防止 1 ms 轮询每轮重复下发建路命令。 */
    bool sink_rearm_sent;
    /* TCPM手动处理对端PR_Swap时使用的实时条件：busy回复Wait，目标方向
       不可用回复Reject，条件稳定可用才回复Accept并进入电源切换时序。 */
    bool power_swap_can_source;
    bool power_swap_can_sink;
    bool power_swap_busy;
    /* 对端 PR_Swap 获得 Accept 之前只是在回复阶段；只有 Accept 的
       ALERT.TxSuccess 证明 GoodCRC 已收到后才置 true，并从此撤销旧显式合同、
       操作电源路径。完成交换或进入 ErrorRecovery 时清零。 */
    bool pr_swap_in_progress;
    /* Source->Sink 已写完 Rd、PlugOrientation 和新的消息头后置 true；下一毫秒
       才发送第一个 PS_RDY，给 TCPC 的 CC 终端切换留出稳定时间。 */
    bool pr_swap_cc_switched;
    /* 交换过程中看到一次无效/Opened CC 时先启动10 ms去抖；期间恢复有效便清零，
       到期仍无效才进入ErrorRecovery，避免把正常Rp/Rd交接瞬态误判为拔线。 */
    bool pr_swap_cc_invalid;
    /* Source->Sink交换已完成但新Source_Capabilities尚未到达时为true；
       即使中间处理Soft Reset，也要继续执行tTypeCSinkWaitCap而不能回READY永等。 */
    bool pr_swap_sink_wait_cap_active;
    /* SOP接收MessageID去重标志。TCPCI会把对端重传包继续交给TCPM，因此必须由
       TCPM记住上一条非GoodCRC、非SoftReset消息，避免重复执行同一策略动作。 */
    bool rx_last_message_id_valid;
    /* SOP'拥有与普通SOP完全独立的发送、接收MessageID。线缆插头重发同一
       MessageID时仍由TCPM去重，但绝不能修改普通SOP的rx_last_message_id。 */
    bool cable_rx_last_message_id_valid;
    /* Discover Identity得到结构正确的ACK后置true；NAK、无响应或重试耗尽
       保持false，但都只结束线缆发现，不撤销已经建立的供电合同。 */
    bool cable_identity_valid;
    /* 以下三个布尔量是对Cable VDO的板级可用摘要：是否需要VCONN、是否允许
       VBUS穿过线缆，以及主动线缆内是否存在SOP''控制器。它们只在完整、合法的
       Discover Identity ACK保存后更新；线缆发现失败或连接复位时全部清零。 */
    bool cable_vconn_required;
    bool cable_vbus_through;
    bool cable_sop_double_prime_present;
    /* -------- 最近一次从 TCPC 读取到的寄存器快照 --------
       “快照”是读取时刻的副本；处理后仍须通过 W1C 写回 TCPC 才算确认。 */
    uint16_t alert;
    uint16_t vendor_id;
    uint16_t product_id;
    uint16_t device_id;
    uint16_t usb_typec_revision;
    uint16_t usb_pd_revision;
    uint16_t pd_interface_revision;
    uint16_t device_cap1;
    uint16_t device_cap2;
    /* device_cap1的逐位/逐字段解码结果；CONFIG读完24h~25h后
       立即更新，其它状态只使用这份已校验RAM快照。 */
    tcpm_device_capabilities_1_t device_cap1_decoded;
    uint8_t cc_status;
    uint8_t power_status;
    uint8_t extended_status;
    uint8_t fault_status;
    uint8_t tx_status;
    /* -------- PD 消息编号、缓存和计算结果 -------- */
    /* TCPM维护的本地SOP MessageID。构造所有普通SOP报头时直接写入B11:B9；
       仅TxSuccessful后按0~7递增，发送失败/丢弃不递增，协议复位时归零。 */
    uint8_t pd_message_id;
    /* 当前SOP链路采用的USB PD规范版本：01b=PD2.0、10b=PD3.0。
       新连接从PD3.0开始，收到合法PD2.0消息后只降级，不在同一连接中重新升级。 */
    uint8_t pd_spec_revision;
    uint8_t pd_retry_count;
    /* Source Discovery 的 CapsCounter：每次 Source_Capabilities 最终 TxFailed/
       TxDiscarded 后加 1；成功收到 GoodCRC、Detach 或协议复位后清零。 */
    uint8_t source_caps_counter;
    /* 当前协议会话已经提交给TCPC的主动DR_Swap次数，包含首次发送。
       51h/50h写入成功才加1；最多为C_TCPM_DR_SWAP_MAX_ATTEMPTS。 */
    uint8_t dr_swap_attempt_count;
    /* 主动VCONN_Swap成功写完51h/50h才增加；TxFailed不增加MessageID，但仍
       消耗一次策略尝试。最大值由C_TCPM_VCONN_SWAP_MAX_ATTEMPTS限制。 */
    uint8_t vconn_swap_attempt_count;
    /* 最近一帧合法Source_Capabilities的完整PDO列表。旧工程只保存PDO1，
       不能判断后续是否存在9 V PDO；现保存最多7个标准PDO供二次Request选择。 */
    uint8_t source_pdo_count;
    uint8_t pd_contract_state;
    uint8_t pd_tx_kind;
    /* 当前正在执行的交换方向；NONE 表示没有 Power Role Swap。 */
    uint8_t pr_swap_direction;
    /* 回复 Wait/Reject 后返回收到 PR_Swap 前的状态；Accept 后不再使用。 */
    tcpm_state_t pr_swap_return_state;
    uint8_t rx_frame_type;
    uint8_t rx_message_id;
    uint8_t rx_last_message_id;
    uint8_t cable_tx_message_id;
    uint8_t cable_rx_last_message_id;
    uint8_t cable_discovery_state;
    /* 普通SOP对端身份查询独立于线缆SOP'。VALID只表示ID Header已取得，
       不代表已经发现DP SVID、进入Mode或获准开放HPD。 */
    uint8_t partner_discovery_state;
    uint8_t partner_discovery_attempt_count;
    /* 高优先级AMS可在本端真正发出VDM前抢占发现；此时不能把本次连接永久
       标成DONE。待交换/复位完成并重新回到Ready后，从当前安全阶段重新仲裁。 */
    bool partner_discovery_restart_pending;
    /* 连续没有GoodCRC的Discover Identity发送次数，以及收到BUSY的次数。
       两者采用不同规范上限，不能共用一个计数器：GoodCRC成功会清前者，
       BUSY则只增加后者并等待tVDMBusy。 */
    uint8_t cable_discovery_attempt_count;
    uint8_t cable_busy_count;
    /* ID Header与Cable VDO解析后的紧凑字段。电流编码B6:B5中01=3A、10=5A；
       USB速率保存Cable VDO.B2:B0原始编码，供后续DP Alt Mode策略判断。 */
    uint8_t cable_product_type;
    uint8_t cable_current_capability;
    uint8_t cable_usb_speed;
    uint8_t advertised_pdo_count;
    uint8_t selected_pdo;
    uint8_t standard_input_cap;
    uint8_t standard_output_cap;
    uint16_t source_request_current_10ma;
    uint16_t source_request_max_current_10ma;
    uint16_t active_voltage_50mv;
    uint16_t active_current_10ma;
    /* 向TCPC写入51h之前从候选Fixed PDO解析出的目标电压。初始5V和后续15V
       Request均保存此值；5V候选为100、15V候选为300（单位均为50mV）。收到
       PS_RDY并通过ADC确认后才更新active_voltage_50mv，不能提前把候选电压
       当作已经生效的合同。 */
    uint16_t pending_voltage_50mv;
    uint32_t source_transition_deadline_ms;
    /* 初始5V合同确认后，自动20V策略装载为now+5000 ms。字段名中的9v为旧
       工程兼容名；到期与否始终在前台状态机中判断，不使用阻塞式等待。 */
    uint32_t sink_9v_upgrade_deadline_ms;
    /* 普通 PD 消息写入 TRANSMIT 后等待最终 TX 告警的截止时间。RX 响应可能
       先于 TX 告警被处理，因此该时间不能与下方的策略等待时间共用。 */
    uint32_t pd_tx_deadline_ms;
    /* SenderResponse、PS_RDY 或 Wait 重试共用的策略阶段截止时间。 */
    uint32_t pd_wait_deadline_ms;
    /* 主动DR_Swap策略层重试截止时间。Wait固定至少100 ms；TxFailed、
       TxDiscarded和响应超时在下一次前台状态步骤重试，不在原处理函数内连写。 */
    uint32_t dr_swap_retry_deadline_ms;
    /* SourceCapabilityTimer 的绝对截止时刻；当前固定使用 100 ms。 */
    uint32_t source_cap_retry_deadline_ms;
    /* Source_Capabilities 的 GoodCRC 完成后，等待 Sink Request 的绝对截止时刻。
       与 SourceCapabilityTimer 分开保存，避免一次成功发送仍被旧重发定时器影响。 */
    uint32_t source_request_deadline_ms;
    /* 主动 Hard Reset 已提交给 TCPC 后，等待 TxSuccess/TxFailed 的绝对截止时刻。 */
    uint32_t hard_reset_tx_deadline_ms;
    /* Hard Reset 已进入电源恢复阶段后的 1 s 总截止时间。 */
    uint32_t hard_reset_recovery_deadline_ms;
    /* PR_Swap 的关旧 Source、开新 Source、tSwapSourceStart 或
       Type-C ErrorRecovery 共用绝对截止时间；同一时刻只会处于其中一态。 */
    uint32_t pr_swap_deadline_ms;
    /* 读取 vSafe0V 或等待 CC 稳定使用的短周期截止时间；与 920/480 ms
       总保护截止时间分开，避免一次 1 ms 节流覆盖整个交换上限。 */
    uint32_t pr_swap_poll_deadline_ms;
    /* Source->Sink完成后等待Source_Capabilities，以及CC Open去抖各自使用
       独立截止时间，不能复用920/480 ms电源转换总时限。 */
    uint32_t pr_swap_sink_wait_cap_deadline_ms;
    uint32_t pr_swap_cc_invalid_deadline_ms;
    /* 从TCPM成功请求开启VCONN的时刻起计算50 ms。POWER_STATUS.B1只能证明
       VCONN已经存在，不能替代电子标记内部启动所需的tVCONNStable。 */
    uint32_t vconn_stable_deadline_ms;
    /* VCONN_Swap使用的100ms绝对截止点：新Source等待VCONNPresent，旧Source
       等待对端PS_RDY。它与线缆启动所需的50ms稳定时间不能混用。 */
    uint32_t vconn_swap_deadline_ms;
    /* SOP'发送成功后的响应截止时间，以及BUSY/失败后的下一次允许重试时刻。
       所有等待都由主循环比较绝对时间，不使用阻塞延时。 */
    uint32_t cable_discovery_deadline_ms;
    uint32_t partner_discovery_deadline_ms;
    /* PD 的 PDO/RDO 在总线上均为 4 字节，小端字节序保存。 */
    uint8_t pending_pdo[4];
    uint8_t source_pdos[C_TCPM_PD_MAX_SOURCE_PDOS][4];
    uint8_t pending_rdo[4];
    uint8_t advertised_pdo[4];
    /* Discover Identity ACK中的第5个Data Object（Cable VDO）按总线小端原样
       保存。后续Alt Mode步骤再据此解析主动/被动、3A/5A和USB速率；当前
       板级电流上限仍固定3A，不因该缓存自动提高RDO。 */
    uint8_t cable_identity_vdo[4];
    /* 对端Discover Identity ACK中的ID Header VDO，按小端保存。 */
    uint8_t partner_identity_header[4];
    uint8_t rx_packet[C_TCPM_RX_PACKET_MAX_BYTES];
    /* 放在协议清零尾区；Detach/Hard Reset不得继承旧Mode。 */
    tcpm_altmode_t altmode;
} tcpm_context_t;

bool tcpm_altmode_begin_discovery(tcpm_context_t *ctx);
uint8_t tcpm_altmode_discovery_header(const tcpm_context_t *ctx, uint8_t *vdm);
bool tcpm_altmode_discovery_matches(const tcpm_context_t *ctx);
void tcpm_altmode_discovery_ack(tcpm_context_t *ctx);
bool tcpm_altmode_attention_matches(const tcpm_context_t *ctx);
void tcpm_altmode_attention(tcpm_context_t *ctx);
void tcpm_altmode_ready(tcpm_context_t *ctx);
void tcpm_altmode_failed(tcpm_context_t *ctx);
bool tcpm_board_enable_dp_path(bool orientation_cc2, uint8_t pin);
void tcpm_board_set_dp_hpd(bool high, bool irq);

tcpm_status_t tcpm_i2c_init(void);
tcpm_status_t tcpm_i2c_read(uint8_t reg, uint8_t *data, uint8_t len);
/* 专用于TCPCI RECEIVE_BUFFER(30h)的动态长度读取：同一笔I2C事务先读取
   READABLE_BYTE_COUNT，再继续排空该字节声明的全部Frame/Header/Data Object。
   capacity只限制保存到data的消息前缀，不限制总线上继续读取；received_len
   始终返回实际取走的总字节数，供上层判断完整长度和失败位置。 */
tcpm_status_t tcpm_i2c_read_receive_buffer(uint8_t *data,
                                           uint16_t capacity,
                                           uint16_t *received_len);
tcpm_status_t tcpm_i2c_write(uint8_t reg, const uint8_t *data, uint8_t len);

tcpm_status_t tcpc_read8(uint8_t reg, uint8_t *value);
tcpm_status_t tcpc_read16(uint8_t reg, uint16_t *value);
tcpm_status_t tcpc_write8(uint8_t reg, uint8_t value);
tcpm_status_t tcpc_write16(uint8_t reg, uint16_t value);
tcpm_status_t tcpc_alert_w1c(uint16_t clear_mask);
tcpm_status_t tcpc_fault_status_w1c(uint8_t clear_mask);

extern tcpm_context_t g_tcpm;

/* 返回 true 表示 TCPC 正在把 Alert#（PB5）拉低。该引脚由TCPC经电平转换及外部上拉连接，
   TCPM 只读取电平，绝不在此接口中配置 GPIO 或清除 TCPCI 告警。 */
bool tcpm_alert_line_is_asserted(void);

/* DFP身份有效后调用的板级USB3通路接口（初始Source或DR_Swap完成后）。
   orientation_cc2=false表示CC1方向，true表示CC2方向。V1.4硬件通过GPIO
   控制PS8802，返回true只表示已执行USB3通路配置，不代表外部Host枚举完成。
   原理图中USB2 D+/D-直连，不受此接口控制；也不由TCPM启动外部Host PHY。
   GPIO在tcpm_init()中初始化；调用者负责先验证连接、角色和协议条件。 */
bool tcpm_board_enable_usb_host_path(bool orientation_cc2);
/* Detach、Hard Reset 或协议重新初始化时关闭已经开启的外部 USB 数据通路。 */
void tcpm_board_disable_usb_data_path(void);
/* 仅当DEVICE_CAPABILITIES_1.B10宣告支持时，连续读取标准
   VBUS_VOLTAGE(70h~71h)并换算为毫伏。能力不支持、I2C失败或
   寄存器编码非法时返回false。 */
bool tcpm_board_read_vbus_mv(const tcpm_context_t *ctx, uint16_t *vbus_mv);
/* 软件ADC确认和硬件报警共用同一电压窗口；输入单位为Fixed PDO的50mV。 */
bool tcpm_vbus_voltage_window(uint16_t voltage_50mv,
                              uint16_t *min_mv, uint16_t *max_mv);
/* 暂停旧合同报警并恢复3.5V断开门限，供Accept后转换、Reset、Swap和断开使用。
   任一步失败返回false；调用者必须进入已有I2C退避，不能继续切换电源。 */
bool tcpm_vbus_protection_reset(tcpm_context_t *ctx);
/* PS_RDY及物理电压确认后配置当前Sink合同的断开/报警门限，再开启报警。 */
bool tcpm_vbus_protection_activate(tcpm_context_t *ctx, uint16_t voltage_50mv);

#ifdef TCPM_HOST_TEST
/* 仅用于主机回归测试，模拟 TCPC 对 Alert# 的低电平开漏驱动。 */
extern bool g_tcpm_host_alert_line_low;
/* 仅用于验证板级接口调用方向、成功条件和复位关闭动作。 */
extern bool g_tcpm_host_usb_path_enable_result;
extern bool g_tcpm_host_usb_path_orientation_cc2;
extern unsigned int g_tcpm_host_usb_path_enable_count;
extern unsigned int g_tcpm_host_usb_path_disable_count;
#endif

void tcpm_time_tick_isr(void);
bool tcpm_cc_is_source_attached(uint8_t cc_status);
bool tcpm_cc_confirmation_due(const tcpm_context_t *ctx);
void tcpm_cc_step(tcpm_context_t *ctx);
void tcpm_cc_handle_report(tcpm_context_t *ctx);
void tcpm_cc_confirm_report(tcpm_context_t *ctx);
void tcpm_cc_clear_connection(tcpm_context_t *ctx);
void tcpm_cc_begin_source_detach(tcpm_context_t *ctx);
void tcpm_pd_handle_rx(tcpm_context_t *ctx);
void tcpm_pd_handle_tx_result(tcpm_context_t *ctx);
bool tcpm_pd_state_step(tcpm_context_t *ctx);
void tcpm_pd_reset_protocol(tcpm_context_t *ctx);
bool tcpm_pd_finish_partner_ams(tcpm_context_t *ctx);
/* 取消同一连接内“初始5V合同后5秒请求20V”的一次性策略。该函数不操作TCPC电源路径，
   也不撤销已存在的显式合同，可由Fault/Hard Reset等跨模块事件安全调用。字段名中的
   9v为兼容旧工程而保留，不代表当前自动目标电压。 */
void tcpm_pd_cancel_9v_upgrade(tcpm_context_t *ctx);
tcpm_status_t tcpm_pd_send_initial_target_request(tcpm_context_t *ctx);
tcpm_status_t tcpm_pd_send_source_caps_5v(tcpm_context_t *ctx);
tcpm_status_t tcpm_pd_send_source_ps_rdy(tcpm_context_t *ctx);
/* 初次Source附着时，如果Ra、VCONN供电和实际VCONNPresent均成立，则进入
   启动期SOP' Discover Identity；返回false表示应直接发送安全的5V/3A能力。 */
bool tcpm_pd_begin_source_startup_cable_discovery(tcpm_context_t *ctx);
/* 从 PE_SNK_Ready 准备并提交主动 DR_Swap。函数会主动读取 ALERT(10h)，
   只有没有旧 RX/TX/HardReset 等事件时才写 51h 和 50h。READY策略会在本机
   仍为Sink/UFP、显式合同和VBUS路径均确认、对端声明USB通信与DRD能力时自动
   调用一次；后续有限重试仍由独立状态机执行。 */
tcpm_status_t tcpm_pd_send_dr_swap(tcpm_context_t *ctx);
void tcpm_handle_alert(tcpm_context_t *ctx);
/* 每轮只服务一个事件，统一保持 ALERT、RX、TX 的原有优先级。 */
bool tcpm_handle_pending_event(tcpm_context_t *ctx);
/* 关闭Source与PD接收，成功后等待放电；任一事务失败则进入I2C恢复。 */
void tcpm_source_vbus_enable_failed(tcpm_context_t *ctx);
/* 前台内部共用：只装载10ms退避并切换I2C_ERROR，不清告警、不操作MOS。
   调用点必须传入有效ctx；是否撤销alert_pending仍由各自原流程决定。 */
void tcpm_schedule_i2c_recovery(tcpm_context_t *ctx);
/* 已确认事务失败的入口：额外清除alert_pending，再执行相同10ms退避。
   PD与Type-C原来的同名/同义静态函数现在共用一份实现，不能与上面入口混用。 */
void tcpm_enter_i2c_error(tcpm_context_t *ctx);
void tcpm_begin_hard_reset_recovery(tcpm_context_t *ctx, bool received_alert);
/* 手动PR_Swap策略使用。三个参数分别表示能否成为Source、能否成为Sink、
   当前是否繁忙而应回复Wait。 */
void tcpm_set_power_swap_conditions(bool can_source, bool can_sink, bool busy);
/* 状态/告警模块用它识别“预期的 VBUS/CC 变化”，避免把 PR_Swap 中主动关断
   旧电源路径误判成物理拔线。 */
bool tcpm_pd_power_role_swap_active(const tcpm_context_t *ctx);
/* 断开、Error Recovery和重新Look4Connection前使用此读改写辅助函数
   只清EnableVCONN(B0)，保留AutoDischargeDisconnect(B4)等其余控制位。
   初始Source若在非活动CC检测到Ra，将由连接建立流程单独置位B0。 */
bool tcpm_disable_vconn_keep_auto_discharge(tcpm_context_t *ctx);
/* 告警模块在PR_Swap期间读到CC_STATUS后调用：只记录并去抖，不走普通detach。 */
void tcpm_pd_note_pr_swap_cc_status(tcpm_context_t *ctx);
/* Fault等跨模块异常使用统一入口终止交换，关闭两条本地电源路径并进入ErrorRecovery。 */
void tcpm_pd_abort_power_role_swap(tcpm_context_t *ctx);
/* 按当前协商的PD版本、Power Role和Data Role生成MESSAGE_HEADER_INFO。 */
uint8_t tcpm_pd_message_header_info(const tcpm_context_t *ctx);
void tcpm_poll(void);
void tcpm_state_step(tcpm_context_t *ctx);
void tcpm_init(void);

static inline bool tcpm_deadline_expired(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static inline tcpm_status_t tcpm_i2c_validate(uint8_t address, uint8_t reg,
                                               const uint8_t *data, uint8_t len)
{
    (void)reg;

    if ((address > 0x7Fu) || (data == NULL) || (len == 0u)) {
        return TCPM_ERR_PARAM;
    }

    return TCPM_OK;
}

static inline tcpm_status_t tcpm_i2c_status_from_bus_flags(bool arbitration_lost,
                                                            bool bus_error)
{
    if (arbitration_lost) {
        return TCPM_ERR_ARB;
    }

    return bus_error ? TCPM_ERR_BUS : TCPM_OK;
}

#endif /* TCPM_H */
