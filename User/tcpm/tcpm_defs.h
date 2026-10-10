#ifndef TCPM_DEFS_H
#define TCPM_DEFS_H

/*
 * 本文件只放“不会在运行中改变的数字定义”。
 *
 * 初学者可把 #define 理解为编译前的文字替换。例如：
 * C_TCPCI_REG_ALERT 代表 TCPCI 的 ALERT 寄存器地址 0x10，代码中使用名称
 * 比直接写 0x10 更容易检查含义，也可避免不同模块写出不一致的数字。
 */

#include <stdbool.h>
#include <stdint.h>

/* Alt Mode主动发现总开关：PY32F003版本开启Identity/SVID/Mode与DP配置链。
   关闭普通SOP身份查询、SOP'线缆查询及为查询主动取得VCONN的请求；
   不关闭普通USB、PD供电、PR/DR_Swap或基础/被动VCONN管理。
   保留可由编译选项覆盖的形式，便于同时回归关闭和启用两种配置。 */
#ifndef C_TCPM_ALT_MODE_ENABLE
#define C_TCPM_ALT_MODE_ENABLE 1u
#endif

/* 普通SOP Discover Identity响应者。当前产品需要同时作为DP Alt Mode主动
   发起方和身份响应者，因此默认开启；关闭后，身份请求仍按未支持SVDM回复NAK。

   VID/PID使用当前产品分配值；XID仍为开发占位值0，取得正式XID后应替换。
   设备版本当前为1.00，产品硬件版本定义变化时应同步更新。
   ID Header声明：本机具备USB Host能力、支持Modal Operation、DFP产品类型
   为PDUSB Host，Type-C连接器为Receptacle；本机不声明USB Device能力。 */
#define C_TCPM_IDENTITY_RESPONDER_ENABLE 1u
#define C_TCPM_IDENTITY_USB_VID 0x2D79u
#define C_TCPM_IDENTITY_PRODUCT_ID 0x6021u
#define C_TCPM_IDENTITY_XID 0x00000000UL
#define C_TCPM_IDENTITY_BCD_DEVICE 0x0100u
#define C_TCPM_IDENTITY_ID_HEADER_VDO \
    (0x85200000UL | (uint32_t)C_TCPM_IDENTITY_USB_VID)
/* Product VDO 的 bit31:16 是 USB Product ID，bit15:0 是 bcdDevice。
   TCPCI 的 TX Buffer 按 32 位 VDO 小端发送，因此 0x60210100 在线上依次为
   00 01 21 60，即 PID=6021h、设备版本=1.00。这里不能把两个 16 位字段互换。 */
#define C_TCPM_IDENTITY_PRODUCT_VDO \
    (((uint32_t)C_TCPM_IDENTITY_PRODUCT_ID << 16u) | \
     (uint32_t)C_TCPM_IDENTITY_BCD_DEVICE)

/* 已恢复原VCONN_Swap策略：0=按角色、能力及状态决定是否接管/移交VCONN。
   主动取得VCONN还需Alt Mode开关开启、当前为DFP等条件，不会因本项恢复
   就在UFP下主动发现线缆。1仅保留作临时联调：强制Reject不改变已有供电，
   但当前VCONN Source不得一律Reject，故不作为正式运行策略。 */
#ifndef C_TCPM_VCONN_SWAP_FORCE_REJECT
#define C_TCPM_VCONN_SWAP_FORCE_REJECT 0u
#endif

#define C_TCPM_TCPC_I2C_ADDR_7BIT 0x50u
#define C_TCPM_TCPC_I2C_ADDR_W 0xA0u
#define C_TCPM_TCPC_I2C_ADDR_R 0xA1u

/* TCPCI 寄存器地址。8 位寄存器读写 1 字节；16 位寄存器按低字节在前的顺序读写。 */
#define C_TCPCI_REG_VENDOR_ID 0x00u
#define C_TCPCI_REG_PRODUCT_ID 0x02u
#define C_TCPCI_REG_DEVICE_ID 0x04u
#define C_TCPCI_REG_USBTYPEC_REV 0x06u
#define C_TCPCI_REG_USBPD_REV 0x08u
#define C_TCPCI_REG_PD_IF_REV 0x0Au
#define C_TCPCI_REG_ALERT 0x10u
#define C_TCPCI_REG_ALERT_MASK 0x12u
#define C_TCPCI_REG_POWER_STATUS_MASK 0x14u
#define C_TCPCI_REG_FAULT_STATUS_MASK 0x15u
#define C_TCPCI_REG_TCPC_CONTROL 0x19u
#define C_TCPCI_REG_ROLE_CONTROL 0x1Au
#define C_TCPCI_REG_POWER_CONTROL 0x1Cu
#define C_TCPCI_REG_CC_STATUS 0x1Du
#define C_TCPCI_REG_POWER_STATUS 0x1Eu
#define C_TCPCI_REG_FAULT_STATUS 0x1Fu
#define C_TCPCI_REG_EXTENDED_STATUS 0x20u
#define C_TCPCI_REG_COMMAND 0x23u
#define C_TCPCI_REG_DEVICE_CAP1 0x24u
#define C_TCPCI_REG_DEVICE_CAP2 0x26u
#define C_TCPCI_REG_STD_IN_CAP 0x28u
#define C_TCPCI_REG_STD_OUT_CAP 0x29u
#define C_TCPCI_REG_MESSAGE_HEADER_INFO 0x2Eu
#define C_TCPCI_REG_RECEIVE_DETECT 0x2Fu
#define C_TCPCI_REG_RECEIVE_BUFFER 0x30u
#define C_TCPCI_REG_TRANSMIT 0x50u
#define C_TCPCI_REG_TX_BYTE_CNT 0x51u
#define C_TCPCI_REG_VBUS_VOLTAGE 0x70u
/* 标准16位门限寄存器，均连续写入低、高两个字节，单位固定为25mV。
   74h保持TCPC默认0.8V；当前不启用ForceDischarge，不另外调整停止放电值。 */
#define C_TCPCI_REG_VBUS_SINK_DISCONNECT_THRESHOLD 0x72u
#define C_TCPCI_REG_VBUS_VOLTAGE_ALARM_HI_CFG 0x76u
#define C_TCPCI_REG_VBUS_VOLTAGE_ALARM_LO_CFG 0x78u
#define C_TCPCI_SINK_DISCONNECT_DEFAULT 0x008Cu /* 3.5V / 25mV */
#define C_TCPCI_DEVICE_CAP2_SINK_DISCONNECT_MASK 0x0080u
/* CAP2.B0表示VCONN过流检测能力；与CAP1.B3输出VCONN能力互相独立。
   本位为0时不启用FAULT_STATUS_MASK.B1，也不把状态B1解释为有效过流。 */
#define C_TCPCI_DEVICE_CAP2_VCONN_OVERCURRENT_MASK 0x0001u
#define C_TCPCI_DEVICE_CAP2_VOLTAGE_ALARM_LSB_MASK 0x0030u
#define C_TCPCI_DEVICE_CAP2_VOLTAGE_ALARM_LSB_SHIFT 4u
/* TCPCI VBUS_VOLTAGE(70h~71h)是一个16位小端只读寄存器。
   B9:B0是测量码，每个LSB代表25mV；B11:B10是量程缩放码，00/01/10
   分别表示实际VBUS为测量值的1/2/4倍。11是保留编码，不能作为
   有效电压使用。 */
#define C_TCPCI_VBUS_VOLTAGE_MEASUREMENT_MASK 0x03FFu
#define C_TCPCI_VBUS_VOLTAGE_SCALE_MASK 0x0C00u
#define C_TCPCI_VBUS_VOLTAGE_SCALE_SHIFT 10u
#define C_TCPCI_VBUS_VOLTAGE_RESERVED_MASK 0xF000u
#define C_TCPCI_VBUS_VOLTAGE_MV_PER_LSB 25u

/* PD Header 的 B11:B9 为普通SOP MessageID。当前编号由TCPM独立维护：
   TxSuccessful后递增，TxFailed/TxDiscarded时保持，协议复位时归零。 */
#define C_TCPM_PD_HEADER_MESSAGE_ID_SHIFT 9u
#define C_TCPM_PD_HEADER_MESSAGE_ID_MASK 0x0E00u

/* ALERT(0x10) 的位定义。某位为 1 表示 TCPC 有对应事件等待 TCPM 处理。
   ALERT 是 W1C 寄存器：向某位写 1 才会清除该位，写 0 不改变该位。 */
#define C_TCPCI_ALERT_CC_STATUS 0x0001u
#define C_TCPCI_ALERT_POWER_STATUS 0x0002u
#define C_TCPCI_ALERT_RECEIVE_SOP 0x0004u
#define C_TCPCI_ALERT_RECEIVED_HARD_RESET 0x0008u
#define C_TCPCI_ALERT_TX_FAILED 0x0010u
#define C_TCPCI_ALERT_TX_DISCARDED 0x0020u
#define C_TCPCI_ALERT_TX_SUCCESS 0x0040u
/* TCPCI Table 4-6：B7=高压、B8=低压。Sink合同物理确认后才启用。 */
#define C_TCPCI_ALERT_VBUS_VOLTAGE_ALARM_HI 0x0080u
#define C_TCPCI_ALERT_VBUS_VOLTAGE_ALARM_LO 0x0100u
#define C_TCPCI_ALERT_FAULT 0x0200u
#define C_TCPCI_ALERT_RX_BUFFER_OVERFLOW 0x0400u
#define C_TCPCI_ALERT_VBUS_SINK_DISCONNECT 0x0800u
/* B13=ExtendedStatus：置位时必须先读取20h保存详细状态，再按W1C清除。
   不能继续把它当作“未知高位”直接清除，否则会在vSafe0V变化时留下竞态。 */
#define C_TCPCI_ALERT_EXTENDED_STATUS 0x2000u
#define C_TCPCI_ALERT_RX_BUFFER_OVERFLOW_H 0x04u
#define C_TCPCI_ALERT_VBUS_SINK_DISCONNECT_H 0x08u
#define C_TCPCI_ALERT_TX_EVENTS 0x70u
#define C_TCPCI_ALERT_TX_FAILED_OR_DISCARDED 0x30u
#define C_TCPCI_ALERT_PD_MODEM_EVENTS 0x7Cu
#define C_TCPCI_ALERT_PD_MODEM_EVENTS_H 0x14u

#define C_TCPCI_TCPC_CONTROL_PLUG_ORIENTATION_BIT 0u
#define C_TCPCI_POWER_CONTROL_ENABLE_VCONN_BIT 0u
#define C_TCPCI_POWER_CONTROL_AUTO_DISCHARGE_BIT 4u
#define C_TCPCI_POWER_CONTROL_VOLTAGE_ALARMS_DISABLE_BIT 5u
#define C_TCPCI_POWER_CONTROL_VBUS_MONITOR_DISABLE_BIT 6u
#define C_TCPCI_EXTENDED_STATUS_VSAFE0V_BIT 0u
#define C_TCPCI_CC_STATUS_CONNECT_RESULT_BIT 4u
#define C_TCPCI_CC_STATUS_LOOKING4CONNECTION_BIT 5u
/* PR_Swap 的 Source->Sink 交接中，1Dh=30h 表示 TCPC 一面报告
   ConnectResult=Sink、一面又报告 Looking4Connection=1。该组合不是稳定的
   已连接Sink状态，不能继续发送本端第一个PS_RDY。 */
#define C_TCPCI_CC_STATUS_PR_SWAP_ROLE_ERROR 0x30u
#define C_TCPM_CC1_STATE_MASK 0x03u
#define C_TCPM_CC2_STATE_MASK 0x0Cu
/* 本端作为 Source 读取 CC_STATUS 时，每根 CC 的两位结果编码为：
   01b=Ra、10b=Rd、11b=保留。CC2 位于 B3:B2，所以同一个 Ra 编码左移
   两位后为04h。Ra表示未作为通信线的CC上连接了需要VCONN的线缆插头；
   当TCPC同时声明SourceVconn能力时，TCPM才会向该非活动CC开启VCONN。 */
#define C_TCPM_CC1_SRC_RA 0x01u
#define C_TCPM_CC2_SRC_RA 0x04u
#define C_TCPM_CC1_SRC_RD 0x02u
#define C_TCPM_CC2_SRC_RD 0x08u
#define C_TCPM_POWER_STATUS_SINKING_VBUS_BIT 0u
#define C_TCPM_POWER_STATUS_VCONN_PRESENT_BIT 1u
#define C_TCPM_POWER_STATUS_VBUS_PRESENT_BIT 2u
#define C_TCPM_POWER_STATUS_VBUS_DETECTION_ENABLED_BIT 3u
#define C_TCPM_POWER_STATUS_SOURCING_VBUS_BIT 4u
#define C_TCPM_POWER_STATUS_SOURCING_NONDEFAULT_VOLTAGE_BIT 5u
#define C_TCPM_POWER_STATUS_TCPC_INIT_BIT 6u
#define C_TCPM_POWER_STATUS_DEBUG_ACCESSORY_CONNECTED_BIT 7u
/* Sink detach 只关心 B0(SinkingVbus)、B2(VBUSPresent)、B3(检测使能)。
   B1 VconnPresent 与 B7 DebugAccessoryConnected 都是合法附加状态，必须忽略。
   注意这里是 0Dh，不是 0Fh；0Fh 会错误地把 B1 也纳入比较。 */
#define C_TCPM_POWER_STATUS_SINK_DETACH_MASK 0x0Du
#define C_TCPM_POWER_STATUS_SINK_DETACH_READY 0x08u
#define C_TCPM_FAULT_I2C_INTERFACE_ERROR_BIT 0u
#define C_TCPM_FAULT_VCONN_OVERCURRENT_BIT 1u
#define C_TCPM_FAULT_VBUS_OVP_BIT 2u
#define C_TCPM_FAULT_VBUS_OCP_BIT 3u
#define C_TCPM_FAULT_FORCE_DISCHARGE_FAILED_BIT 4u
#define C_TCPM_FAULT_AUTO_DISCHARGE_FAILED_BIT 5u
#define C_TCPM_FAULT_FORCE_OFF_VBUS_BIT 6u
#define C_TCPM_FAULT_ALL_REGS_RESET_BIT 7u

/* COMMAND(0x23) 的命令值。命令是一次性动作，不是可长期保存的配置。 */
#define C_TCPCI_CMD_RESET_RECEIVE_BUFFER 0xEEu
#define C_TCPCI_CMD_RESET_TRANSMIT_BUFFER 0xDDu
#define C_TCPCI_CMD_DISABLE_VBUS_DET 0x22u
#define C_TCPCI_CMD_ENABLE_VBUS_DET 0x33u
#define C_TCPCI_CMD_DISABLE_SINK_VBUS 0x44u
#define C_TCPCI_CMD_SINK_VBUS 0x55u
#define C_TCPCI_CMD_DISABLE_SRC_VBUS 0x66u
#define C_TCPCI_CMD_SRC_VBUS_DEFAULT 0x77u
#define C_TCPCI_CMD_LOOK4CONNECTION 0x99u
#define C_TCPCI_RECEIVE_DETECT_SOP_HARD_RESET 0x21u
/* RECEIVE_DETECT.B1允许TCPC接收SOP'线缆插头报文。只有已经确认本端正在
   提供VCONN、且准备执行线缆发现时才加入该位；普通SOP与Hard Reset仍保持
   开启，所以最终值为01h|02h|20h=23h。 */
#define C_TCPCI_RECEIVE_DETECT_SOP_PRIME_BIT 1u
#define C_TCPCI_RECEIVE_DETECT_SOP_PRIME_HARD_RESET 0x23u
/* RECEIVE_DETECT.B7 只选择 Sink TCPC 使用哪个条件停止 PD 消息交付：
   0=使用 VBUS Sink Disconnect，1=使用持续 SNK.Open。PR_Swap 期间按
   TCPCI 要求清为 0，但必须保留 B0(SOP) 和 B5(Hard Reset)。 */
#define C_TCPCI_RECEIVE_DETECT_MESSAGE_DISABLE_DISCONNECT_BIT 7u

#define C_TCPCI_ROLE_SRC_RP_DEF 0x05u
#define C_TCPCI_ROLE_SRC_RP_3A 0x25u
#define C_TCPCI_ROLE_SNK_RD 0x0Au
#define C_TCPCI_ROLE_DRP_TRY_SNK 0x4Au
#define C_TCPCI_ROLE_DRP_RP_3A 0x65u
/*
 * 未连接端口的临时工作模式选择。
 *
 * 当前已经恢复原工程的DRP：ROLE_CONTROL=65h，TCPC可在Source和Sink之间
 * 轮换；COMMAND.Look4Connection(99h)继续用于启动连接搜索。
 *
 * 先前用于板级测试的SNK-only配置0Ah仍保留在#else分支。以后若需要再次
 * 临时切换为SNK-only，只需把下面#if 1改成#if 0；不要同时手工修改状态机
 * 中多个写寄存器位置，避免初始化和断开恢复使用不同模式。
 */
#if 1
#define C_TCPM_UNATTACHED_ROLE_CONTROL C_TCPCI_ROLE_DRP_RP_3A
#else
#define C_TCPM_UNATTACHED_ROLE_CONTROL C_TCPCI_ROLE_SNK_RD
#endif
/* ROLE_CONTROL.B6=DRP；只有未连接的 Look4Connection 搜索阶段才允许置 1。
   一旦完成 attach，包括 PR_Swap 切换 Rp/Rd 时，该位必须保持 0。 */
#define C_TCPCI_ROLE_CONTROL_DRP_BIT 6u
/* TCPCI ROLE_CONTROL.B3..0：00b=Ra、01b=Rp、10b=Rd、11b=Open。
   已连接后只允许在实际连接的 CC 上保留 Rp/Rd；另一根 CC 必须为 Open，
   不能误写为 Ra。RpValue=3.0 A 时 B5..4=10b，因此四种定向配置如下。 */
#define C_TCPCI_ROLE_SRC_CC1_RP_3A 0x2Du
#define C_TCPCI_ROLE_SRC_CC2_RP_3A 0x27u
#define C_TCPCI_ROLE_SNK_CC1_RD 0x0Eu
#define C_TCPCI_ROLE_SNK_CC2_RD 0x0Bu
/* PR_Swap 的 Source->Sink 阶段使用与普通初始 Sink attach 不同的终端方式。
   已连接的那一根 CC 维持 Rd，未连接的另一根 CC 改为 Ra：
   - CC1 为有效连接：CC1=Rd(10b)、CC2=Ra(00b)，即 02h；
   - CC2 为有效连接：CC1=Ra(00b)、CC2=Rd(10b)，即 08h。
   这些宏仅供 PR_Swap 使用，不能替代普通 Sink attach 的“另一根CC=Open”配置。 */
#define C_TCPCI_ROLE_PR_SWAP_SNK_CC1_RD_CC2_RA 0x02u
#define C_TCPCI_ROLE_PR_SWAP_SNK_CC1_RA_CC2_RD 0x08u
/* Type-C ErrorRecovery 期间两根 CC 都必须呈现 Open；DRP 位也保持为 0。 */
#define C_TCPCI_ROLE_CC_OPEN 0x0Fu
/* TCPCI TRANSMIT(50h)：B2..0=000b 选择 SOP。PD 3.0 使用 RetryCounter=2
   （20h）；若对端只支持 PD 2.0，协议降级后使用 RetryCounter=3（30h）。 */
#define C_TCPCI_TRANSMIT_SOP_RETRY2 0x20u
#define C_TCPCI_TRANSMIT_SOP_RETRY3 0x30u
/* TRANSMIT.B2..0=001b选择SOP'。重试字段与普通SOP相同：PD3.x用2次，
   PD2.0用3次。当前线缆Discover Identity从PD3.0开始，因此抓包常见21h。 */
#define C_TCPCI_TRANSMIT_SOP_PRIME_RETRY2 0x21u
#define C_TCPCI_TRANSMIT_SOP_PRIME_RETRY3 0x31u
/* RECEIVE_BUFFER中的Frame Type由TCPC给出，00h为普通SOP，01h为SOP'。 */
#define C_TCPCI_RX_FRAME_TYPE_SOP 0x00u
#define C_TCPCI_RX_FRAME_TYPE_SOP_PRIME 0x01u
/* TRANSMIT 的 SOPType=101b：不带数据包，直接在线路上发送 PD Hard Reset。 */
#define C_TCPCI_TRANSMIT_HARD_RESET 0x05u

#define C_TCPCI_MSG_HDR_PD_REV30 0x04u
#define C_TCPCI_MSG_HDR_POWER_SOURCE 0x01u
#define C_TCPCI_MSG_HDR_POWER_SINK 0x00u
#define C_TCPCI_MSG_HDR_DATA_DFP 0x08u
#define C_TCPCI_MSG_HDR_DATA_UFP 0x00u
#define C_TCPCI_MSG_HDR_SRC_DFP 0x0Du
#define C_TCPCI_MSG_HDR_SNK_UFP 0x04u
/* MESSAGE_HEADER_INFO：B3=DataRole、B2..1=PD Revision、B0=PowerRole。
   PR_Swap 只改变 Power Role，不改变 Data Role，因此还必须支持交叉组合：
   Sink+DFP=1100b(0Ch)，Source+UFP=0101b(05h)。 */
#define C_TCPCI_MSG_HDR_SNK_DFP 0x0Cu
#define C_TCPCI_MSG_HDR_SRC_UFP 0x05u

/* Message Type 数值会按“控制/数据消息”复用：NDO=0 时 01h 是 GoodCRC，
   NDO>0 时 01h 才是 Source_Capabilities。解析时必须先看 NDO。 */
#define C_TCPM_PD_MSG_GOODCRC 0x01u
#define C_TCPM_PD_MSG_SOURCE_CAP 0x01u
#define C_TCPM_PD_MSG_REQUEST 0x02u
/* PD Header 的 MessageType 字段会按 NDO=0/非0复用编号，因此控制消息与
   数据消息分别保留有含义的名字，禁止只看 Type 数字而忽略 NDO。 */
#define C_TCPM_PD_MSG_GOTO_MIN 0x02u
#define C_TCPM_PD_MSG_ACCEPT 0x03u
#define C_TCPM_PD_MSG_BIST 0x03u
#define C_TCPM_PD_MSG_REJECT 0x04u
#define C_TCPM_PD_MSG_SINK_CAP 0x04u
#define C_TCPM_PD_MSG_PING 0x05u
#define C_TCPM_PD_MSG_BATTERY_STATUS 0x05u
#define C_TCPM_PD_MSG_PS_RDY 0x06u
#define C_TCPM_PD_MSG_ALERT 0x06u
#define C_TCPM_PD_MSG_GET_SOURCE_CAP 0x07u
#define C_TCPM_PD_MSG_GET_COUNTRY_INFO 0x07u
#define C_TCPM_PD_MSG_GET_SINK_CAP 0x08u
#define C_TCPM_PD_MSG_ENTER_USB 0x08u
/* USB PD 控制消息编号：09h=DR_Swap，0Ah=PR_Swap，0Bh=VCONN_Swap。 */
#define C_TCPM_PD_MSG_DR_SWAP 0x09u
#define C_TCPM_PD_MSG_PR_SWAP 0x0Au
#define C_TCPM_PD_MSG_VCONN_SWAP 0x0Bu
/* Control Message Type=0Ch。Source 暂时不能满足 Request 时可返回 Wait。 */
#define C_TCPM_PD_MSG_WAIT 0x0Cu
#define C_TCPM_PD_MSG_SOFT_RESET 0x0Du
#define C_TCPM_PD_MSG_DATA_RESET 0x0Eu
#define C_TCPM_PD_MSG_DATA_RESET_COMPLETE 0x0Fu
#define C_TCPM_PD_MSG_VENDOR_DEFINED 0x0Fu
/* PD3.0控制消息：接收方理解当前协议但不支持所请求的操作。 */
#define C_TCPM_PD_MSG_NOT_SUPPORTED 0x10u
/* PD3.x后续控制消息类型。即使TCPM尚未实现相应扩展功能，也必须先正确
   识别消息类型，再按照当前手动策略回复或进入协议恢复流程。 */
#define C_TCPM_PD_MSG_GET_SOURCE_CAP_EXTENDED 0x11u
#define C_TCPM_PD_MSG_GET_STATUS 0x12u
#define C_TCPM_PD_MSG_FR_SWAP 0x13u
#define C_TCPM_PD_MSG_GET_PPS_STATUS 0x14u
#define C_TCPM_PD_MSG_GET_COUNTRY_CODES 0x15u
#define C_TCPM_PD_MSG_GET_SINK_CAP_EXTENDED 0x16u
#define C_TCPM_PD_MSG_GET_SOURCE_INFO 0x17u
#define C_TCPM_PD_MSG_GET_REVISION 0x18u
/* 以下固定5V/2A PDO/RDO不参与当前通用动态协商路径，但保留给板级调试或以后
   手动切换固定5V策略时直接复用。它们仅描述数据对象，不包含固定的
   PD Header 或 MessageID；实际发送仍必须调用动态报文头生成函数。 */
#define C_TCPM_PD_FIXED_5V_2A_B0 0xC8u
#define C_TCPM_PD_FIXED_5V_2A_B1 0x90u
#define C_TCPM_PD_FIXED_5V_2A_B2 0x01u
/* Fixed PDO 的第4个小端字节同时承载角色和USB通信能力：
   - B5 对应 PDO.B29：Dual-Role Power，本端能够接受 PR_Swap；
   - B2 对应 PDO.B26：USB Communications Capable，本端具备 USB 数据通信；
   - B1 对应 PDO.B25：Dual-Role Data，本端能够参加 DR_Swap。
   因此 26h = B5 | B2 | B1。项目会在初始 Sink/UFP 合同稳定后主动请求
   DR_Swap 成为 DFP，若对端从 Sink_Capabilities 看到 B25=0，可能按能力
   声明拒绝该请求。Source_Capabilities 也复用本定义，保证角色交换后两种
   电源角色向对端给出的能力声明一致。 */
#define C_TCPM_PD_FIXED_PDO_DRP_USB_DRD_B3 0x26u
/* 5V/2A PDO沿用通用能力字节。保留此别名，避免旧的5V PDO代码失去含义。 */
#define C_TCPM_PD_FIXED_5V_2A_B3 C_TCPM_PD_FIXED_PDO_DRP_USB_DRD_B3
/* 固定5V/2A Request的RDO（Object Position=1）。保留作手动测试参考；
   当前正常路径按对端PDO位置和实时电流限制动态生成RDO，不能直接假设PDO1。 */
#define C_TCPM_PD_RDO_5V_2A_B0 0xC8u
#define C_TCPM_PD_RDO_5V_2A_B1 0x20u
#define C_TCPM_PD_RDO_5V_2A_B2 0x03u
#define C_TCPM_PD_RDO_5V_2A_B3 0x10u
/* 当前Source实际公布5V/3A。300个10mA编码为012Ch，因此PDO为
   2601912Ch；这些宏与上面的旧5V/2A调试值并存，便于以后手动降额。 */
#define C_TCPM_PD_FIXED_5V_3A_B0 0x2Cu
#define C_TCPM_PD_FIXED_5V_3A_B1 0x91u
#define C_TCPM_PD_FIXED_5V_3A_B2 0x01u
#define C_TCPM_PD_FIXED_5V_3A_B3 C_TCPM_PD_FIXED_PDO_DRP_USB_DRD_B3
/* 对PDO1申请完整5V/3A时，RDO=1004B12Ch。正常接收路径仍从对端RDO
   动态解析电流，以下常量只供板级调试和波形核对。 */
#define C_TCPM_PD_RDO_5V_3A_B0 0x2Cu
#define C_TCPM_PD_RDO_5V_3A_B1 0xB1u
#define C_TCPM_PD_RDO_5V_3A_B2 0x04u
#define C_TCPM_PD_RDO_5V_3A_B3 0x10u
#define C_TCPM_PD_SPEC_REV_MASK 0x03u
#define C_TCPM_PD_SPEC_REV20 0x01u
#define C_TCPM_PD_SPEC_REV30 0x02u
#define C_TCPM_PD_PDO_SUPPLY_TYPE_MASK 0xC0u
#define C_TCPM_PD_PDO_SUPPLY_TYPE_VARIABLE 0x80u
#define C_TCPM_PD_FIXED_5V_BYTE1_MASK 0xFCu
#define C_TCPM_PD_FIXED_5V_BYTE1 0x90u
#define C_TCPM_PD_FIXED_5V_BYTE2_MASK 0x0Fu
#define C_TCPM_PD_FIXED_5V_BYTE2 0x01u
#define C_TCPM_PD_CURRENT_HIGH_MASK 0x03u
#define C_TCPM_PD_CURRENT_2A 0xC8u
#define C_TCPM_PD_CURRENT_3A 0x012Cu
/* Fixed PDO的电压字段单位为50mV。两个目标必须严格分开：首次显式合同只
   请求5V；初始5V经PS_RDY、POWER_STATUS和ADC确认并稳定5秒后，才允许
   发起第二次Request请求20V。不能把自动升压目标误用于首次Request。 */
#define C_TCPM_PD_FIXED_5V_50MV  0x0064u
#define C_TCPM_PD_FIXED_9V_50MV  0x00B4u
#define C_TCPM_PD_FIXED_12V_50MV 0x00F0u
#define C_TCPM_PD_FIXED_15V_50MV 0x012Cu
#define C_TCPM_PD_FIXED_20V_50MV 0x0190u
#define C_TCPM_SINK_INITIAL_TARGET_VOLTAGE_50MV C_TCPM_PD_FIXED_5V_50MV
#define C_TCPM_SINK_AUTO_TARGET_VOLTAGE_50MV C_TCPM_PD_FIXED_20V_50MV
/* 板级电源路径可承受65W；当前虽已能用SOP'/Discover Identity识别线缆，
   但产品电流策略仍固定限制为3A。即使Cable VDO声明5A，也不能在没有完成
   整板连接器、保护器件与走线认证前自动提流，因此最高合同仍为20V/3A=60W。 */
#define C_TCPM_SINK_MAX_CURRENT_10MA C_TCPM_PD_CURRENT_3A
#define C_TCPM_SINK_MAX_POWER_MW 65000u
/* 这是板级设计对自动目标电压路径的显式许可：1表示Sink DC/DC、MOS、TVS、
   连接器与后级负载已按20V和65W板级上限确认。由于未识别线缆仍限3A，软件
   实际不会超过60W。若硬件版本不支持20V，必须改为0，TCPM将保持已有合同。 */
#define C_TCPM_SINK_AUTO_TARGET_BOARD_ALLOWED 1u
/* 默认5V的合格窗口按当前板级要求放宽为额定值±1V，用于本机Source开启
   默认VBUS后的实测确认。因此只要实际值位于4.00~6.00V，即可继续发布
   Source_Capabilities。20V档位使用下方单独定义的非对称范围。 */
#define C_TCPM_SOURCE_DEFAULT_5V_MIN_MV 4000u
#define C_TCPM_SOURCE_DEFAULT_5V_MAX_MV 6000u
/* Sink收到任意Fixed PDO的PS_RDY后，都以候选PDO电压为基准做ADC确认。
   当前项目的5V、9V、12V、15V档位统一使用目标值±1V；20V因板级ADC
   与电源上偏差要求采用单独的19.00~22.00V范围。上下限都包含在合格区间内。
   连续两笔锁存样本合格后，才向应用层公布power_available。 */
#define C_TCPM_SINK_VBUS_ADC_FIXED_TOLERANCE_MV 1000u
#define C_TCPM_SINK_VBUS_ADC_20V_MIN_MV 19000u
#define C_TCPM_SINK_VBUS_ADC_20V_MAX_MV 22000u
#define C_TCPM_SINK_VBUS_ADC_VALID_SAMPLES 2u
#define C_TCPM_SINK_VBUS_ADC_SAMPLE_INTERVAL_MS 5u
#define C_TCPM_SINK_9V_REQUEST_DELAY_MS 5000u
#define C_TCPM_PD_MAX_SOURCE_PDOS 7u
#define C_TCPM_RX_PACKET_MAX_BYTES 0x1Eu
#define C_TCPM_RECEIVE_BUFFER_READ_BYTES 0x20u

#define C_TCPM_PD_TX_NONE 0x00u
#define C_TCPM_PD_TX_REQUEST 0x01u
#define C_TCPM_PD_TX_SOURCE_CAP 0x02u
#define C_TCPM_PD_TX_ACCEPT 0x03u
#define C_TCPM_PD_TX_REJECT 0x04u
#define C_TCPM_PD_TX_SOURCE_PS_RDY 0x05u
#define C_TCPM_PD_TX_HARD_RESET 0x06u
#define C_TCPM_PD_TX_SOFT_RESET_ACCEPT 0x07u
#define C_TCPM_PD_TX_SINK_CAP 0x08u
#define C_TCPM_PD_TX_PR_SWAP_ACCEPT 0x09u
#define C_TCPM_PD_TX_PR_SWAP_WAIT 0x0Au
#define C_TCPM_PD_TX_PR_SWAP_REJECT 0x0Bu
#define C_TCPM_PD_TX_PR_SWAP_SRC_TO_SNK_PS_RDY 0x0Cu
#define C_TCPM_PD_TX_PR_SWAP_SNK_TO_SRC_PS_RDY 0x0Du
/* 本机作为 Sink/UFP 主动请求切换为 DFP 的控制消息。 */
#define C_TCPM_PD_TX_DR_SWAP 0x0Eu
/* 本机作为 Sink/UFP 收到对端 DR_Swap 后发送的 Accept。
   单独定义发送种类，避免复用普通 Source Request 的 ACCEPT 状态，错误地
   启动 Source 电源转换或改变供电合同。 */
#define C_TCPM_PD_TX_DR_SWAP_ACCEPT 0x0Fu
/* 本机已经是DFP时，对端DR_Swap要求本机退回UFP；按产品策略回复Reject。
   独立发送种类用于保证Tx结果只结束本次DR_Swap AMS，不污染普通Request状态。 */
#define C_TCPM_PD_TX_DR_SWAP_REJECT 0x10u
/* 被动VCONN_Swap的Accept与新VCONN Source发送的PS_RDY使用独立发送种类。
   只有Accept获得GoodCRC后才允许改变POWER_CONTROL.EnableVCONN；只有新的
   VCONN Source物理供电建立后才发送PS_RDY。 */
#define C_TCPM_PD_TX_VCONN_SWAP_ACCEPT 0x11u
/* 通用“不支持”回复、由本端发起的 Soft Reset，以及本端当前为 Sink 时
   对 Get_Source_Cap 返回能力，必须使用独立 TX 种类；这样 TxSuccessful
   只推进各自 AMS，不会误进入普通供电协商状态。 */
#define C_TCPM_PD_TX_NOT_SUPPORTED 0x12u
#define C_TCPM_PD_TX_SOFT_RESET 0x13u
#define C_TCPM_PD_TX_SOURCE_CAP_RESPONSE 0x14u
/* 通过SOP'发送USB-IF Structured VDM Discover Identity。它使用独立的
   cable_tx_message_id，不能调用普通SOP的MessageID提交函数。 */
#define C_TCPM_PD_TX_CABLE_DISCOVER_IDENTITY 0x15u
#define C_TCPM_PD_TX_VCONN_SWAP_PS_RDY 0x16u
/* 当前不是VCONN Source且TCPC没有SourceVconn能力或存在故障时，可以按规范
   拒绝交换；当前VCONN Source不得使用Reject或Wait。 */
#define C_TCPM_PD_TX_VCONN_SWAP_REJECT 0x17u
/* 本端准备取得VCONN并主动发送的VCONN_Swap请求。请求得到GoodCRC后只启动
   SenderResponseTimer；收到Accept前不得置POWER_CONTROL.EnableVCONN。 */
#define C_TCPM_PD_TX_VCONN_SWAP_REQUEST 0x18u
/* 普通SOP的Structured VDM NAK。它不是PD控制消息Not_Supported；
   独立发送种类保证结果只结束VDM回复，不误推进供电或角色交换。 */
#define C_TCPM_PD_TX_SVDM_NAK 0x19u
/* 历史名称保留：现在覆盖普通SOP Identity/SVID/Mode/Enter/Status/Configure/Exit。
   当前命令由altmode.stage区分，不能与SOP'线缆查询混用编号/响应。 */
#define C_TCPM_PD_TX_PARTNER_IDENTITY 0x1Au
/* 本端作为普通SOP响应者返回Identity/SVIDs/Modes ACK。三者共享相同的
   TxSuccess收尾：只提交SOP MessageID，不改变供电、角色、MUX或Alt Mode状态。 */
#define C_TCPM_PD_TX_SVDM_ACK 0x1Bu
#define C_TCPM_PARTNER_DISCOVERY_IDLE 0u
#define C_TCPM_PARTNER_DISCOVERY_WAIT_SINK_TX 1u
#define C_TCPM_PARTNER_DISCOVERY_WAIT_TX 2u
#define C_TCPM_PARTNER_DISCOVERY_WAIT_RESPONSE 3u
#define C_TCPM_PARTNER_DISCOVERY_RETRY 4u
#define C_TCPM_PARTNER_DISCOVERY_DONE 5u
#define C_TCPM_PARTNER_DISCOVERY_VALID 6u
#define C_TCPM_PARTNER_SINK_TX_MS 18u
#define C_TCPM_PARTNER_DISCOVERY_MAX_ATTEMPTS 3u
/* Fixed PDO 的第4个小端字节分别承载 PDO.B26 和 PDO.B25。 */
#define C_TCPM_PD_FIXED_PDO_USB_COMM_MASK 0x04u
#define C_TCPM_PD_FIXED_PDO_DRD_MASK 0x02u

#define C_TCPM_CC_DEBOUNCE_MS 0x64u
/* SourceVbusDefaultVoltage 后不再用 5 ms 主动轮询判断失败。
   正常建立完全由 POWER_STATUS 告警驱动；275 ms 只是告警丢失或
   TCPC 异常时的最终保护上限，避免永久停在 Source VBUS 等待。 */
#define C_TCPM_SOURCE_VBUS_WAIT_TIMEOUT_MS 0x0113u
/* 初次Source附着前的残压等待，与77h之后的275ms建压计时互相独立。 */
#define C_TCPM_SOURCE_ATTACH_SAFE0V_TIMEOUT_MS 650u
/* 发出 DisableSourceVbus(66h) 后，给 TCPC 关闭 Source 开关、TCPC 自动
   放电以及本板新增放电通路把 VBUS 拉至 vSafe0V 留出的最终保护时间。超时后
   必须锁定在电源控制错误态，绝不能带着残余 VBUS 重新宣告 Rp。 */
#define C_TCPM_SOURCE_DISCHARGE_TIMEOUT_MS 0x03E8u
/* POWER_STATUS 已表明 Source MOS 关闭且 VBUS 不再 Present 后，VBUS 仍可能
   正在从 Present 阈值继续下降到 vSafe0V。20h 没有独立 Alert，因此以 5 ms
   为间隔主动读取；既避免主循环把 I2C 打满，也能及时确认新增放电通路完成。 */
#define C_TCPM_SOURCE_DISCHARGE_VSAFE0V_POLL_MS 0x0005u
#define C_TCPM_SOURCE_TRANSITION_TIMEOUT_MS 0xFAu
#define C_TCPM_INIT_POLL_MS 0x01u
/* TCPCInitializationStatus.B6若一直为1，不能永久每1ms读取1Eh。给TCPC最多
   1秒完成内部初始化；到期后进入I2C/TCPC重新探测流程。 */
#define C_TCPM_TCPC_INIT_TIMEOUT_MS 0x03E8u
/* TCPC 接受 Hard Reset 发送请求后，应在此时间内以 ALERT.Tx* 回报结果。 */
#define C_TCPM_HARD_RESET_TX_TIMEOUT_MS 0x1Eu
/* 普通 PD 消息交给 TCPC 后，等待最终 TxSuccess/TxFailed 的软件保护上限。 */
#define C_TCPM_PD_TX_RESULT_TIMEOUT_MS 0x1Eu
/* Sink 发出 Request 后等待 Source 响应的 SenderResponseTimer 上限。 */
#define C_TCPM_SENDER_RESPONSE_TIMEOUT_MS 0x1Eu
/* 主动DR_Swap最多提交三次。Wait要求至少等待100 ms；其他可重试结果也
   通过独立状态回到前台，禁止在同一次状态处理内连续覆盖51h/50h。 */
#define C_TCPM_DR_SWAP_MAX_ATTEMPTS 0x03u
#define C_TCPM_DR_SWAP_WAIT_RETRY_MS 0x64u
/* SOP' Discover Identity是独立、可放弃的线缆发现AMS。每次写TRANSMIT后仍由
   通用30ms TX结果保护；收到TxSuccess后再等待最多30ms响应。不同失败原因
   按下面各自的规范计时/次数处理，任何结果都不得破坏普通SOP供电合同。 */
/* USB Type-C规定：VCONN加到线缆后，电子标记最迟可用50 ms完成启动。
   因此即使POWER_STATUS已经看到VCONNPresent，也必须等满该窗口才发送SOP'。 */
#define C_TCPM_VCONN_STABLE_MS 0x32u
/* 新VCONN Source必须在收到Accept后的tVCONNSourceOn内建立VCONN并发送
   PS_RDY；原VCONN Source也只在此窗口内等待对端PS_RDY。工程采用100ms上限。 */
#define C_TCPM_VCONN_SOURCE_ON_TIMEOUT_MS 0x64u
/* 主动VCONN_Swap属于普通SOP AMS：最多提交三次。Wait、TxFailed、
   TxDiscarded或响应超时后至少退避100ms，禁止在Ready中无限紧重发。 */
#define C_TCPM_VCONN_SWAP_MAX_ATTEMPTS 0x03u
#define C_TCPM_VCONN_SWAP_RETRY_MS 0x64u
/* 显式合同期间连续未获得GoodCRC时，Discover Identity按25 ms周期重新尝试，
   最多发送nDiscoverIdentityCount=20次；一旦获得GoodCRC便结束此计数语义。 */
#define C_TCPM_CABLE_DISCOVER_INTERVAL_MS 0x19u
#define C_TCPM_CABLE_DISCOVERY_MAX_ATTEMPTS 0x14u
/* VDMResponseTimer选用允许范围上限30 ms，给主循环Alert/I2C处理留出余量。 */
#define C_TCPM_CABLE_RESPONSE_TIMEOUT_MS 0x1Eu
/* 对端回复BUSY后至少等待tVDMBusy=50 ms；nBusyCount限制为5次，防止
   一条始终BUSY的线缆消息永久占用SOP'发现流程。 */
#define C_TCPM_VDM_BUSY_RETRY_MS 0x32u
#define C_TCPM_VDM_BUSY_MAX_COUNT 0x05u

/* Discover Identity的ID Header VDO中，SOP' Product Type位于B29:B27。
   当前阶段缓存常见被动/主动线缆类型；0表示尚未取得有效身份。 */
#define C_TCPM_CABLE_PRODUCT_UNDEFINED 0x00u
#define C_TCPM_CABLE_PRODUCT_PASSIVE 0x03u
#define C_TCPM_CABLE_PRODUCT_ACTIVE 0x04u
#define C_TCPM_CABLE_PRODUCT_VPD 0x06u

/* cable_discovery_state只描述SOP'线缆发现，不占用主PD状态枚举。这样普通
   Source/Sink显式合同始终保持READY，线缆无响应也不会误入Hard Reset。 */
#define C_TCPM_CABLE_DISCOVERY_IDLE 0x00u
#define C_TCPM_CABLE_DISCOVERY_WAIT_TX 0x01u
#define C_TCPM_CABLE_DISCOVERY_WAIT_RESPONSE 0x02u
#define C_TCPM_CABLE_DISCOVERY_WAIT_RETRY 0x03u
#define C_TCPM_CABLE_DISCOVERY_COMPLETE 0x04u
/* Source_Capabilities 已收到 GoodCRC 后，Source 必须等待 Sink 的 Request。
   PD 3.0 的 tSenderResponse 为 24～30 ms；TCPCI 只能通过 TxSuccess 告警通知
   GoodCRC 已经完成，软件看到告警时可能已经晚于 GoodCRC 的 EOP。因此这里取
   25 ms，而不是把 30 ms 全部用完，给 Alert# 响应和 I2C 读取保留约 5 ms 余量。 */
#define C_TCPM_SOURCE_SENDER_RESPONSE_TIMEOUT_MS 0x19u
/* PD 电源转换的允许上限约为 550 ms；不能只取 500 ms 而误判边界对端。 */
#define C_TCPM_PS_TRANSITION_TIMEOUT_MS 0x0226u
/* Source 返回 Wait 后，Sink 至少等待该时间再发一条新的 Request。 */
#define C_TCPM_SINK_REQUEST_RETRY_MS 0x64u
/* 最多接受三次连续 Wait；再收到 Wait 时转入 Hard Reset，避免无限协商。 */
#define C_TCPM_SINK_WAIT_RETRY_LIMIT 0x03u
/* Source_Capabilities 最终 TxFailed 后，策略层不能立即在主循环中连续重发。
   协议允许 100～200 ms 的 SourceCapabilityTimer，本工程按当前需求取下限 100 ms。 */
#define C_TCPM_SOURCE_CAP_RETRY_MS 0x64u
/* CapsCounter 达到 nCapsCount 后停止自动广播，继续保持普通 Type-C Source；
   Detach 或协议复位会把计数清零。 */
#define C_TCPM_SOURCE_CAP_RETRY_LIMIT 0x32u
/* Sink 完成 tCCDebounce 并锁定方向/角色后，Source 最多有 275 ms 建立默认 VBUS。
   这段 WAIT_SINK_VBUS 只等待 POWER_STATUS 告警；到期时仅补读一次 POWER_STATUS，
   CC 连接状态由等待期间的告警维护。这样既能覆盖 PowerStatus 告警丢失，也禁止
   主循环持续轮询 1Dh/1Eh。 */
#define C_TCPM_SINK_WAIT_VBUS_TIMEOUT_MS 0x0113u
/* SinkVbus(55h) 后的 MOS 建路，以及签约后的电源确认使用 100 ms 工程保护时间。
   该常量不再用于最初等待外部 Source 提供 VBUS。 */
#define C_TCPM_SINK_VBUS_TIMEOUT_MS 0x64u
/* Hard Reset 电源恢复的总保护时间；超过 1 s 后安全关闭通路并重新初始化。 */
/* 总看门狗覆盖降压、Source恢复保持和重新升压；各阶段另有限时。 */
#define C_TCPM_HARD_RESET_RECOVERY_TIMEOUT_MS 2500u
#define C_TCPM_HR_SOURCE_OFF_DELAY_MS 30u
#define C_TCPM_HR_SAFE0V_TIMEOUT_MS 650u
#define C_TCPM_HR_SOURCE_RECOVER_MS 760u
#define C_TCPM_HR_SINK_WAIT_ON_MS 1500u
#define C_TCPM_HR_WAIT_OFF_DELAY 0u
#define C_TCPM_HR_WAIT_SAFE0V 1u
#define C_TCPM_HR_SOURCE_HOLD 2u
#define C_TCPM_HR_WAIT_5V 3u
/* SPR Power Role Swap 使用规范表中的最坏情况上限：旧 Source 最迟 920 ms
   关闭电源，新 Source 最迟 480 ms 建立电源；新 Source 的 PS_RDY 获得
   GoodCRC 后还要等待至少 20 ms 才能发送 Source_Capabilities。 */
#define C_TCPM_PR_SWAP_SOURCE_OFF_TIMEOUT_MS 0x0398u
#define C_TCPM_PR_SWAP_SOURCE_ON_TIMEOUT_MS 0x01E0u
#define C_TCPM_PR_SWAP_SOURCE_START_MS 0x14u
/* Source->Sink PR_Swap 完成后，新 Sink 必须等待新 Source 重新发布能力。
   tTypeCSinkWaitCap 的规范范围为 310~620 ms；采用上限避免把合法慢端误判超时。 */
#define C_TCPM_PR_SWAP_SINK_WAIT_CAP_MS 0x026Cu
/* PR_Swap 中 CC 可能因 Rp/Rd 交接短暂变化；持续 Open 达到 tPDDebounce
   最小值 10 ms 后才判定真实断线并进入 Type-C ErrorRecovery。 */
#define C_TCPM_PR_SWAP_CC_OPEN_DEBOUNCE_MS 0x0Au
/* 交换中途失败必须进入 Type-C ErrorRecovery：CC 同时 Open 至少 25 ms。
   工程取 30 ms，给 1 ms 软件时基和 I2C 处理留出余量。 */
#define C_TCPM_TYPEC_ERROR_RECOVERY_MS 0x1Eu

#define C_TCPM_PR_SWAP_NONE 0x00u
#define C_TCPM_PR_SWAP_SOURCE_TO_SINK 0x01u
#define C_TCPM_PR_SWAP_SINK_TO_SOURCE 0x02u
/* I2C 外设/总线恢复失败后的非阻塞退避，避免主循环持续冲击故障总线。 */
#define C_TCPM_I2C_RECOVERY_RETRY_MS 0x0Au
/* Alert# 已拉低而连续读取 ALERT(10h) 失败时，最多立即重试三次。达到上限
   后转入 I2C_ERROR，使用上面的 10 ms 退避恢复，避免 alert_pending 永久抢占
   协议状态机和各种安全截止时间。 */
#define C_TCPM_ALERT_I2C_FAILURE_LIMIT 0x03u
/* Alert#持续为低但连续读到ALERT=0000h，说明GPIO电平与TCPC锁存状态矛盾。
   连续三次后重新初始化，避免主循环永久只读10h。 */
#define C_TCPM_ALERT_ZERO_WHILE_LOW_LIMIT 0x03u
/* TCPC能力不满足本工程要求时不应永久锁死。每1秒重新探测一次，既允许
 * TCPC复位/固件更新后自行恢复，也不会用连续I2C访问占满总线。 */
#define C_TCPM_CAPABILITY_RETRY_MS 0x03E8u

/* 初始化只打开基础告警。B7/B8在Sink合同确认、门限配置后动态开启。
   B13有独立EXTENDED_STATUS处理，不属于这里的初始必需掩码。 */
#define C_TCPM_INIT_ALERT_MASK 0x0E7Fu
/* 初始化/Hard Reset恢复时关闭的电压报警位；合同建立后再放通。 */
#define C_TCPM_ALERT_MASK_DISABLED_VBUS_ALARMS \
    (C_TCPCI_ALERT_VBUS_VOLTAGE_ALARM_LO | C_TCPCI_ALERT_VBUS_VOLTAGE_ALARM_HI)
/* POWER_STATUS_MASK使能B0~B4：SinkingVbus、VCONNPresent、VBUSPresent、
   VBUSDetectionEnabled和SourcingVbus，即1Fh。VCONNPresent改变后由同一个
   ALERT.PowerStatus入口读取1Eh；当前已实现初始Source对Ra线缆供电及稳定后
   的SOP' Discover Identity以及被动VCONN_Swap交接。 */
#define C_TCPM_INIT_POWER_STATUS_MASK 0x1Fu
/* 不依赖可选DEVICE_CAPABILITIES_1位也必须处理的基础Fault：
   B7=全寄存器复位，B5=自动放电失败，B0=I2C接口错误。
   OCP/OVP/强制放电位由DEVICE_CAPABILITIES_1的实际声明动态加入。 */
#define C_TCPM_BASE_FAULT_STATUS_MASK 0xA1u
#define C_TCPM_INIT_FAULT_STATUS_MASK C_TCPM_BASE_FAULT_STATUS_MASK
/* DEVICE_CAPABILITIES_1(24h~25h)的完整位定义。这是16位小端
   寄存器，不能只解析低字节或只查B10。单bit能力使用独立掩码；
   B9:B8和B7:B5是整个字段，必须移位后按完整编码判断。 */
#define C_TCPCI_DEVICE_CAP1_VBUS_NONDEFAULT_TARGET_MASK 0x8000u
#define C_TCPCI_DEVICE_CAP1_VBUS_OCP_REPORTING_MASK 0x4000u
#define C_TCPCI_DEVICE_CAP1_VBUS_OVP_REPORTING_MASK 0x2000u
#define C_TCPCI_DEVICE_CAP1_BLEED_DISCHARGE_MASK 0x1000u
#define C_TCPCI_DEVICE_CAP1_FORCE_DISCHARGE_MASK 0x0800u
#define C_TCPCI_DEVICE_CAP1_VBUS_MEASUREMENT_ALARM_MASK 0x0400u
#define C_TCPCI_DEVICE_CAP1_SOURCE_RESISTOR_MASK 0x0300u
#define C_TCPCI_DEVICE_CAP1_SOURCE_RESISTOR_SHIFT 8u
#define C_TCPCI_DEVICE_CAP1_POWER_ROLES_MASK 0x00E0u
#define C_TCPCI_DEVICE_CAP1_POWER_ROLES_SHIFT 5u
#define C_TCPCI_DEVICE_CAP1_SOP_DEBUG_SUPPORT_MASK 0x0010u
#define C_TCPCI_DEVICE_CAP1_SOURCE_VCONN_MASK 0x0008u
#define C_TCPCI_DEVICE_CAP1_SINK_VBUS_MASK 0x0004u
#define C_TCPCI_DEVICE_CAP1_SOURCE_NONDEFAULT_VBUS_MASK 0x0002u
#define C_TCPCI_DEVICE_CAP1_SOURCE_VBUS_MASK 0x0001u

/* B9:B8 SourceResistorSupported的字段值。当前产品固定宣告Rp 3A，
   因此要求值为10b；11b是规范保留编码。 */
#define C_TCPM_SOURCE_RESISTOR_RP_DEFAULT 0x00u
#define C_TCPM_SOURCE_RESISTOR_RP_1A5 0x01u
#define C_TCPM_SOURCE_RESISTOR_RP_3A 0x02u
#define C_TCPM_SOURCE_RESISTOR_RESERVED 0x03u

/* B7:B5 PowerRolesSupported移位后的字段值。 */
#define C_TCPM_POWER_ROLE_SRC_OR_SNK 0x00u
#define C_TCPM_POWER_ROLE_SRC_ONLY 0x01u
#define C_TCPM_POWER_ROLE_SNK_ONLY 0x02u
#define C_TCPM_POWER_ROLE_SNK_ACCESSORY 0x03u
#define C_TCPM_POWER_ROLE_DRP_ONLY 0x04u
#define C_TCPM_POWER_ROLE_SRC_SNK_DRP_ADAPTER 0x05u
#define C_TCPM_POWER_ROLE_SRC_SNK_DRP 0x06u
#define C_TCPM_POWER_ROLE_RESERVED 0x07u

/* TCPM 主状态。状态机每次 tcpm_poll() 只运行当前状态的一小步，不能在这里
   增加阻塞式延时，否则会错过 Alert# 和协议时间要求。 */
typedef enum {
    C_TCPM_STATE_INIT = 0x00u,
    C_TCPM_STATE_PROBE_TCPC = 0x01u,
    C_TCPM_STATE_CONFIG = 0x02u,
    C_TCPM_STATE_POLL = 0x03u,
    C_TCPM_STATE_SEND_REQUEST = 0x04u,
    C_TCPM_STATE_READY = 0x05u,
    C_TCPM_STATE_WAIT_TCPC_INIT = 0x06u,
    C_TCPM_STATE_CAP_UNSUPPORTED = 0x07u,
    C_TCPM_STATE_POWER_CTRL_ERROR = 0x08u,
    C_TCPM_STATE_I2C_ERROR = 0x09u,
    C_TCPM_STATE_TCPC_RESET_ERROR = 0x0Au,
    C_TCPM_STATE_HARD_RESET_RECOVERY = 0x0Bu,
    C_TCPM_STATE_WAIT_REQUEST_TX = 0x0Cu,
    C_TCPM_STATE_SOURCE_CAP_UNSUPPORTED = 0x0Du,
    C_TCPM_STATE_REQUEST_TX_ERROR = 0x0Eu,
    C_TCPM_STATE_WAIT_SOURCE_RESPONSE = 0x0Fu,
    C_TCPM_STATE_WAIT_PS_RDY = 0x10u,
    C_TCPM_STATE_WAIT_POWER_READY = 0x11u,
    C_TCPM_STATE_PROTOCOL_ERROR = 0x12u,
    C_TCPM_STATE_SOURCE_PREPARE_POWER = 0x13u,
    C_TCPM_STATE_WAIT_SOURCE_PS_RDY_TX = 0x14u,
    C_TCPM_STATE_SOURCE_DETACH_BEGIN = 0x15u,
    C_TCPM_STATE_SOURCE_DETACH_DISCHARGE = 0x16u,
    C_TCPM_STATE_SINK_DETACH_DISCHARGE = 0x17u,
    /* Source 返回 Wait 后的非阻塞 tSinkRequest 等待状态。 */
    C_TCPM_STATE_WAIT_SINK_REQUEST_RETRY = 0x18u,
    /* Source VBUS 建立失败后已经发出 66h，等待 Source path 与 VBUS 状态撤销。
       该状态与正常detach分开，便于禁止过早执行当前未连接角色/99h。 */
    C_TCPM_STATE_SOURCE_STARTUP_DISCHARGE = 0x19u,
    /* Source_Capabilities 最终 TxFailed 后等待 100 ms，再检查 CC/VBUS 后重发。 */
    C_TCPM_STATE_WAIT_SOURCE_CAP_RETRY = 0x1Au,
    /* Source_Capabilities 已获 GoodCRC，等待 Sink 在 tSenderResponse 内发 Request。 */
    C_TCPM_STATE_WAIT_SOURCE_REQUEST = 0x1Bu,
    /* 本端为 Sink：CC 已去抖并锁定，等待外部 Source 的 VBUS/PowerStatus。 */
    C_TCPM_STATE_WAIT_SINK_VBUS = 0x1Cu,
    /* 以下状态只用于对端主动发起的 Power Role Swap。本端策略不会主动发送
       PR_Swap；状态名按“当前角色 -> 目标角色”标明交换方向。 */
    C_TCPM_STATE_WAIT_PR_SWAP_RESPONSE_TX = 0x1Du,
    C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_OFF = 0x1Eu,
    C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_PS_RDY_TX = 0x1Fu,
    C_TCPM_STATE_PR_SWAP_SRC_TO_SNK_WAIT_SOURCE_ON = 0x20u,
    C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_OFF = 0x21u,
    C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_SOURCE_ON = 0x22u,
    C_TCPM_STATE_PR_SWAP_SNK_TO_SRC_WAIT_PS_RDY_TX = 0x23u,
    C_TCPM_STATE_PR_SWAP_WAIT_SOURCE_CAP_START = 0x24u,
    C_TCPM_STATE_TYPEC_ERROR_RECOVERY = 0x25u,
    /* Source->Sink 已完成电源交接，但尚未收到新 Source_Capabilities。 */
    C_TCPM_STATE_PR_SWAP_SNK_WAIT_SOURCE_CAP = 0x26u,
    /* 本机主动发送 DR_Swap 已收到匹配 GoodCRC，正在运行 SenderResponseTimer，
       等待对端回复 Accept、Reject、Wait 或 Not_Supported。 */
    C_TCPM_STATE_WAIT_DR_SWAP_RESPONSE = 0x27u,
    /* 已完整保存当前 DR_Swap AMS 的 Accept 并清除 ReceiveSOP；尚未改变
       MESSAGE_HEADER_INFO、Data Role 或外部 USB 数据通路。 */
    C_TCPM_STATE_DR_SWAP_ACCEPT_RECEIVED = 0x28u,
    /* 本机作为 Sink/UFP 已把 Accept 提交给 TCPC，但尚未收到最终 TX 告警。
       此状态下仍保持 MESSAGE_HEADER_INFO=04h，且 USB 数据通路继续关闭。 */
    C_TCPM_STATE_WAIT_DR_SWAP_ACCEPT_TX = 0x29u,
    /* 本机已经是DFP并把Reject提交给TCPC；等待最终TX告警期间，Power Role、
       Data Role、MESSAGE_HEADER_INFO、USB通路和显式供电合同全部保持不变。 */
    C_TCPM_STATE_WAIT_DR_SWAP_REJECT_TX = 0x2Au,
    /* 主动DR_Swap仍有剩余次数，等待策略层截止时间后重新完整写51h和50h。 */
    C_TCPM_STATE_WAIT_DR_SWAP_RETRY = 0x2Bu,
    /* Ready 中收到“已定义但不应在此出现”的响应时，由本端发起 Soft Reset。
       第一状态等待 Soft_Reset 获得 GoodCRC，第二状态等待对端 Accept。 */
    C_TCPM_STATE_WAIT_SOFT_RESET_TX = 0x2Cu,
    C_TCPM_STATE_WAIT_SOFT_RESET_ACCEPT = 0x2Du,
    /* I2C恢复后若发现TCPC仍在Source/Sink供电，先关闭残留路径并确认安全，
       再清会话和重新配置，禁止直接写65h/99h。 */
    C_TCPM_STATE_I2C_RECOVERY_DISCHARGE = 0x2Eu,
    /* 收到VCONN_Swap后的被动交接状态。Accept获得GoodCRC前不改变VCONN；
       新Source等待VCONNPresent后发唯一一条PS_RDY，旧Source等待该PS_RDY后
       关闭自身VCONN。Power Role、Data Role、VBUS合同和CC方向始终不变。 */
    C_TCPM_STATE_WAIT_VCONN_SWAP_ACCEPT_TX = 0x2Fu,
    C_TCPM_STATE_VCONN_SWAP_WAIT_VCONN_ON = 0x30u,
    C_TCPM_STATE_WAIT_VCONN_SWAP_PS_RDY_TX = 0x31u,
    C_TCPM_STATE_VCONN_SWAP_WAIT_PARTNER_PS_RDY = 0x32u,
    C_TCPM_STATE_WAIT_VCONN_SWAP_REJECT_TX = 0x33u,
    /* 本端为DFP且准备访问电子标记线缆，但当前不是VCONN Source时，先通过
       普通SOP主动请求VCONN_Swap。请求GoodCRC和对端响应分别使用独立状态；
       失败重试也单独计时，不能直接落回Ready后重新触发。 */
    C_TCPM_STATE_WAIT_VCONN_SWAP_REQUEST_TX = 0x34u,
    C_TCPM_STATE_WAIT_VCONN_SWAP_RESPONSE = 0x35u,
    C_TCPM_STATE_WAIT_VCONN_SWAP_RETRY = 0x36u,
    /* 初次作为Source附着且检测到Ra时，先等待VCONN稳定并查询SOP'线缆身份，
       完成或失败回退后才发送首包Source_Capabilities。 */
    C_TCPM_STATE_SOURCE_STARTUP_CABLE_DISCOVERY = 0x37u,
    C_TCPM_STATE_COUNT = 0x38u,
    C_TCPM_STATE_PE_SRC_READY = C_TCPM_STATE_READY
} tcpm_state_t;

/* 延迟自动目标Request（当前为20V）与初始5V Request共用同一套
   TCPC发送结果、GoodCRC和SenderResponseTimer处理。宏名中的9V保留为旧工程
   兼容名；实际状态值保持不变，避免复制一套容易分叉的PD发送状态机。 */
#define C_TCPM_STATE_WAIT_9V_REQUEST_TX C_TCPM_STATE_WAIT_REQUEST_TX
/* 延迟20V Request获得GoodCRC后，原显式合同仍然有效；此时只等待适配器
   的Accept/Reject/Wait，复用普通Sink Request的SenderResponse状态。 */
#define C_TCPM_STATE_WAIT_9V_ACCEPT C_TCPM_STATE_WAIT_SOURCE_RESPONSE
/* 已收到适配器Accept后，只等待适配器完成原电压到20V切换并发送PS_RDY。本端是
   Sink，绝不发送PS_RDY，也不操作任何Source VBUS命令。 */
#define C_TCPM_STATE_WAIT_9V_PS_RDY C_TCPM_STATE_WAIT_PS_RDY

#define C_TCPM_PD_CONTRACT_NONE 0x00u
#define C_TCPM_PD_CONTRACT_REQUEST_DELIVERED 0x01u
#define C_TCPM_PD_CONTRACT_ACCEPT_RECEIVED 0x02u
#define C_TCPM_PD_CONTRACT_PS_RDY_RECEIVED 0x03u
#define C_TCPM_PD_CONTRACT_EXPLICIT 0x04u
#define C_TCPM_PD_CONTRACT_SOURCE_ACCEPT_SENT 0x01u
#define C_TCPM_PD_CONTRACT_SOURCE_POWER_READY 0x05u
#define C_TCPM_PD_CONTRACT_SOURCE_PS_RDY_SENT 0x06u

#endif /* TCPM_DEFS_H */
