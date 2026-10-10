# PY32F003 TCPM：DP Alt Mode当前实现

更新日期：2026-09-10。本文件说明当前源码的执行结果；旧策略文档中的002B引脚、关闭开关和未实现描述仅为历史记录。

## 当前启用范围

Alt Mode总开关已开启。仅本端为DFP、已连接、显式合同和当前电源确认有效时，才主动启动发现。初始Sink/UFP仍先按原策略完成供电和有限DR_Swap；未成为DFP时不主动进入DP，也不为发现主动请求VCONN。

现有DRP、初始5V受电、静默窗口后20V申请、Source 5V/2A、VBUS标准寄存器检测、PR_Swap和I²C恢复流程保留。不新增TCPC私有寄存器，不修改LDR6021固件。

## 从连接到显示的流程

| 阶段 | TCPM执行 | 成功条件 / 失败处理 |
|---|---|---|
| CC和PD建链 | 按原流程去抖、确认VBUS、协商合同和数据角色 | 尚为UFP时不主动发现DP |
| VCONN / 线缆 | 必要时按原策略取得VCONN；交接后先向SOP′发送Soft Reset，再Discover Identity | 等VCONN稳定；Soft Reset失败最多三次，普通SOP合同不受影响 |
| 对端身份 | 普通SOP Discover Identity | 必须有Modal Operation能力 |
| SVID发现 | Discover SVIDs；处理高16位、低16位及多页列表 | 查找FF01；最多四页，防止重复满页一直查询 |
| Mode发现 | Discover Modes；解析接收DP能力、原生DP信号和插头/母座对应字段 | 保存实际Mode序号，与本板C/D/E取交集 |
| Enter Mode | 使用实际Mode序号发送Enter Mode | TxSuccess不等于Enter成功，必须再收到VDM ACK；超时不进入，保持USB |
| DP Status | 发送本机DFP_D连接状态，接收对端Status | 对端接收端尚未连接时等待Attention，不忙轮询 |
| DP Configure | 选择单一pin；先HPD低、CE全低，安全隔离至少5ms，再发送Configure | Configure ACK之前不开放DP；失败先安全退出 |
| 显示工作 | 按锁定CC方向控制FLIP，按pin控制CE；传递HPD高低和IRQ | 只有已确认配置才允许HPD高 |
| 切回USB / 退出 | 按对端Status请求先Configure USB，必要时Exit Mode | 不因正常退出关闭VBUS；退出失败转既有协议恢复 |

普通VDM响应窗口30ms；Enter/Exit独立窗口45ms；可重试VDM最多提交三次，BUSY退避50ms。Enter/Exit不接受BUSY作为正常可重试回复。每笔发送仍使用原来的ALERT/W1C、TCPCI发送缓冲及MessageID规则。

## Lane选择与实际GPIO

| 分配 | DP lanes | USB3 | 当前选择规则 | CE_DP | CE_USB |
|---|---:|---|---|---:|---:|
| C | 4 | 关闭 | 默认优先的4-lane分配 | 1 | 0 |
| D | 2 | 保留 | 已开放；共同支持且对端偏好多功能时优先选择 | 1 | 1 |
| E | 4 | 关闭 | 无C而有E时选择 | 1 | 0 |
| Safe | 无 | 关闭 | 上电、配置切换及错误关断 | 0 | 0 |

用户已确认外部DP Source支持两路训练，tcpm_altmode.h中的C_TCPM_DP_2LANE_ALLOWED现为1。共同支持D且对端偏好多功能时优先D；否则优先C、其次E，仅剩D可用时也可选D。不强制两路，不根据分辨率猜测lane数量。没有可用分配则不进入DP，保留供电和原USB通路。A/B/F不选择。

PY32F003引脚：PA3=CE_USB、PA4=CE_DP、PA5=FLIP、PA6=HPD；PB6/PB7为100kHz I²C，PB5为Alert#。CC1对应FLIP=0，CC2对应FLIP=1，方向不由C/D/E决定。PS8802仅用GPIO控制，无I²C模式或软件RESET引脚。

USB2 D+/D−在当前原理图中直接连通，因此软件关闭CE只能隔离USB3，不能保证临时UFP期间USB2也物理断开。HPD必须由TCPM单独驱动，其他相连芯片不得并联推挽驱动。

## HPD、告警及异常处理

- Status/Attention必须匹配SOP、DP SVID、已进入的Mode序号及完整报文；Attention只消费，不额外回复。
- RX完整保存且W1C成功后才应用结果；TxSuccess与RX同一快照时，不提前清接收缓冲。
- Attention与在途VDM交错时先缓存；HPD低立即传递，高/IRQ等配置确认和当前事务处理后再执行。
- TIM14专用于HPD IRQ：750μs低脉冲，脉冲之间至少2ms高电平。取消HPD同时停定时器并清挂起中断，旧IRQ不能在断开后重新拉高HPD。
- 4-lane和Safe期间Alt Mode持有MUX控制权，Ready循环不能因为USB3未启用而擅自切回USB。
- CC断开、Hard Reset和重新初始化清除模式并关闭DP/HPD。
- 已生效的DP模式不因Soft Reset自动清除；PR_Swap开始时也保留模式和通路。被抢占且未完成的配置不会当作成功，返回Ready后走安全收尾。
- 未进入模式的DFP仍按原策略Reject DR_Swap；已经进入模式后收到违规DR_Swap则按PD规范进入Hard Reset，不能仍按普通Reject处理。

## 源码入口

- User/tcpm/tcpm_altmode.c、tcpm_altmode.h：SVID/Mode解析、C/D/E选择、进入/配置/退出和HPD策略。
- User/tcpm/tcpm_pd.c：复用原SOP/线缆收发、PD3仲裁、MessageID、ALERT和AMS调度。
- User/tcpm/tcpm_app.c：PS8802 GPIO控制。
- MDK-Project/Platform/PY32F003/Src/tcpm_hpd.c：TIM14 HPD脉冲及取消处理。
- User/tcpm/tcpm_defs.h：Alt Mode总开关当前为1，VCONN强制Reject开关为0。

## 已验证与剩余事项

已通过七组测试执行：默认允许D的完整逻辑、显式关闭Alt Mode、SysTick、实际PS8802 GPIO函数、实际I²C函数、禁止D的独立完整逻辑、实际HPD定时器函数。覆盖Source/Sink、PD2/PD3、正反插、组合告警、Mode序号、多页SVID、超时退出、Soft Reset/PR_Swap交互、线缆编号隔离和有限失败。

Keil完整Rebuild：0错误、0警告。
Flash装载区27732/65536字节，剩余37804字节；RAM静态分配1720/8192字节，剩余6472字节。相比本轮前24324字节增加3408字节。RAM数值来自链接图，不是运行时栈峰值测量。

未完成 / 不作支持承诺：

1. 尚无实板：VCONN电气交接、HPD实际脉宽与电平、PS8802映射、AUX训练、真实显示/USB3互操作均待验证。
2. D已开放，外部DP Source支持两路训练由用户确认；真实两路显示与USB3同时工作的板级互操作仍待验证。
3. 已识别的有源/VPD线缆，以及明确USB2-only的线缆，不直接进入DP。有源线缆独立的SOP′/SOP″模式发现、进入/配置还未实现；SOP′身份查询不能等同于有源线缆DP支持。
4. 未得到电子标记身份不等于线缆已证明支持DP；仍保留原3A上限，可尝试普通SOP伙伴的DP发现，实际显示依赖线缆物理能力。
5. 不支持USB4、UHBR、GEN2_BR、MST拓扑管理或自动依据带宽在2/4-lane之间切换；本固件也不产生DP视频数据。
6. 上电复位期间GPIO尚未接管时的HPD/CE安全电平、USB2隔离属于板级待验证项，不能由这些软件测试保证。

## 核对依据

PD的模式定时、Soft Reset及模式内DR_Swap限制参照[USB PD 3.0规范](https://e2e.ti.com/cfs-file/__key/communityserver-discussions-components-files/138/USB_5F00_PD_5F00_R3_5F00_0-V2.0-20190829-_2B00_-ECNs-2020_2D00_02_2D00_07.pdf)及V1.1文本。
DP位定义和当前Configure的B15:8单一pin编码核对[Linux公开DP定义](https://raw.githubusercontent.com/torvalds/linux/master/include/linux/usb/typec_dp.h)；Safe/Configure/HPD顺序亦核对[Linux DP状态机](https://raw.githubusercontent.com/torvalds/linux/master/drivers/usb/typec/altmodes/displayport.c)。
硬件采用本地PS8802数据手册V0.9和20260909原理图；本地2014 DP草案用于理解历史，不作为当前位定义的唯一依据。以上实现尚未经过USB-IF/VESA一致性认证。
