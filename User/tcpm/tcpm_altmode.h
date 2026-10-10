#ifndef TCPM_ALTMODE_H
#define TCPM_ALTMODE_H
#include <stdint.h>
#include <stdbool.h>

/* 本板PS8802只按原生DP支持C/D/E，不把A/B或旧F宣告为可选。 */
#define TCPM_DP_PIN_C 0x04u
#define TCPM_DP_PIN_D 0x08u
#define TCPM_DP_PIN_E 0x10u
#define TCPM_DP_BOARD_PINS 0x1Cu
/* DisplayPort标准SVID。Discover SVIDs ACK把它放在SVID VDO的高16位，
   低16位写0表示列表到此结束。 */
#define TCPM_DP_SVID 0xFF01u
/* 本端是Type-C母座上的DFP_D（DP Source），支持原生DP以及C/D/E三种
   Pin Assignment。DFP_D母座的Pin字段位于Mode VDO.B15:B8：0x02=DFP_D、
   B2=原生DP、B6=Receptacle。B7不是“支持USB”，而是“USB2信号不使用”；
   本板USB2 D+/D-直接连接且可能继续使用，因此B7保持0。Pin D本身才表示
   两路DP与SuperSpeed USB共存。 */
#define TCPM_DP_LOCAL_MODE_VDO \
    ((((uint32_t)TCPM_DP_BOARD_PINS) << 8u) | 0x00000046UL)

/* Structured VDM Header第二个小端字节中的版本及Object Position字段。
   主版本01b表示SVDM 2.x；PD3.1增加的次版本01b对应SVDM 2.1。 */
#define TCPM_SVDM_MAJOR_MASK 0x60u
#define TCPM_SVDM_MINOR_MASK 0x18u
#define TCPM_SVDM_OPOS_MASK 0x07u
#define TCPM_SVDM_VERSION_1_0 0x00u
#define TCPM_SVDM_VERSION_2_0 0x20u
#define TCPM_SVDM_VERSION_2_1_MINOR 0x08u
#ifndef C_TCPM_DP_2LANE_ALLOWED
/* 用户已确认外部DP Source支持两路训练：开放D(2-lane DP+USB3)。
   仍按双方共同能力和对端多功能偏好选择，不强制D；C/E四路回退保留。 */
#define C_TCPM_DP_2LANE_ALLOWED 1u
#endif
#define TCPM_ALT_IDENTITY 0u
#define TCPM_ALT_SVIDS 1u
#define TCPM_ALT_MODES 2u
#define TCPM_ALT_CAPS_READY 3u
#define TCPM_ALT_UNSUPPORTED 4u
#define TCPM_ALT_ENTER 5u
#define TCPM_ALT_STATUS 6u
#define TCPM_ALT_CONFIGURE 7u
#define TCPM_ALT_ACTIVE 8u
#define TCPM_ALT_CONFIGURE_USB 9u
#define TCPM_ALT_EXIT 10u
#define TCPM_ALT_WAIT_STATUS 11u

typedef struct {
    uint32_t safe_deadline_ms; /* MUX/SBU安全隔离至少5ms后才发Configure。 */
    uint32_t partner_status;
    uint8_t selected_pin;
    bool entered;
    bool mux_owned;          /* Safe/DP阶段由Alt Mode独占MUX，Ready不得擅自重新打开USB。 */
    bool status_dirty;       /* Attention可与TX交错，先保存，待当前事务结束后再推进。 */
    uint8_t hpd_irq_pending_count; /* 阻塞期间累计IRQ；HPD Low会取消尚未输出的IRQ。 */
    bool exit_requested;
    bool cable_reset_required; /* 接管VCONN后，首次SOP'查询先完成线缆Soft Reset。 */
    uint32_t mode_vdo;       /* 所选Mode的原始能力，不是Configure VDO。 */
    uint8_t stage;
    uint8_t svid_pages;      /* 每次连接最多4页，避免重复满页让主循环一直查询。 */
    uint8_t mode_position;   /* Discover Modes列表中真实的1-based序号。 */
    uint8_t common_pins;     /* 共同支持集合；发送Configure时必须只选一位。 */
    uint8_t svdm_version;    /* SVDM Header版本编码，与PD Header版本分开。 */
} tcpm_altmode_t;

/* 纯解析函数：不读写GPIO/TCPC，便于穷举能力组合。 */
uint8_t tcpm_altmode_common_pins(uint32_t mode, uint8_t board_pins);
uint8_t tcpm_altmode_choose_pin(uint8_t common, bool allow_two_lane,
                              bool prefer_usb);
/* 判断收到的SVDM版本字段是否属于本项目能够兼容解析的版本。接收2.1只表示
   能识别其公共发现命令；本端发送时仍使用已实现的SVDM 2.0格式。 */
bool tcpm_altmode_svdm_version_supported(uint8_t pd_revision,
                                         uint8_t vdm_header_high);
/* 生成回复使用的版本字段：PD2固定1.0；PD3对2.x请求回复本端支持的2.0。 */
uint8_t tcpm_altmode_svdm_reply_version(uint8_t pd_revision,
                                        uint8_t request_header_high);
#endif
