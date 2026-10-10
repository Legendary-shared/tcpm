# TCPM Sink VBUS门限与报警策略

更新日期：2026-09-09。本说明对应当前TCPM代码，使用TCPCI标准寄存器；当前初始请求5V，稳定5秒后仍按既有策略尝试20V。

## 能力与寄存器

| 项目 | 当前处理 |
| --- | --- |
| DEVICE_CAPABILITIES_1.B10 | 为1且能力编码有效：使用70h测量、76h/78h报警门限；为0时不访问这些可选寄存器 |
| DEVICE_CAPABILITIES_2.B7 | 为1：配置72h可编程Sink断开门限；为0：保留原VBUSPresent断开机制 |
| DEVICE_CAPABILITIES_2.B5:B4 | 00/01/10表示25/50/100mV有效步长；寄存器编码单位始终为25mV。B10有效时11为保留编码，禁止进入正常配置 |
| 70h～71h | 连续读取VBUS测量值，按测量码和量程因子换算 |
| 72h～73h | 连续写入Sink断开门限；已确认合同采用名义电压的80% |
| 76h～77h | 连续写入高压报警门限 |
| 78h～79h | 连续写入低压报警门限 |
| POWER_CONTROL.B5 | 1暂停电压报警；0启用。所有修改均为读改写，保留VCONN和自动放电等控制位 |
| POWER_CONTROL.B6 | 支持测量时保持0，使PS_RDY后的软件电压确认继续工作 |
| ALERT / ALERT_MASK.B7 | 高压报警，掩码值0080h |
| ALERT / ALERT_MASK.B8 | 低压报警，掩码值0100h |
| ALERT.B11 | Sink断开，继续使用既有关Sink MOS、等待电源状态撤销、恢复DRP流程 |

旧代码曾把B7/B8的高低压名称写反，本次已按TCPCI更正。以下合格窗口是沿用用户指定的工程范围，不是USB PD规定的固定PDO输出精度表。硬件报警具有精度误差，不能替代电源芯片和MOS路径的硬件过压保护。

## 当前五档门限

每个门限均为16位小端格式，数值除以25mV后写入寄存器；高四位保留为0。下表的十六进制数是16位寄存器值，实际总线低字节先发。

| 合同 | 软件确认窗口／硬件低高报警门限 | 72h断开门限 | 72h值 | 78h低报警值 | 76h高报警值 |
| --- | --- | --- | --- | --- | --- |
| 5V | 4.00～6.00V | 4.00V | 00A0h | 00A0h | 00F0h |
| 9V | 8.00～10.00V | 7.20V | 0120h | 0140h | 0190h |
| 12V | 11.00～13.00V | 9.60V | 0180h | 01B8h | 0208h |
| 15V | 14.00～16.00V | 12.00V | 01E0h | 0230h | 0280h |
| 20V | 19.00～22.00V | 16.00V | 0280h | 02F8h | 0370h |

软件比较包含上下边界。五档门限均能用100mV步长准确表示，因此TCPC三种允许的门限精度下写入值相同。将来若选择非整档电压，高报警向下、低报警向上对齐，避免硬件窗口宽于软件窗口。

## 执行顺序

1. 初始化先解析能力，屏蔽ALERT_MASK.B7/B8。支持测量时置POWER_CONTROL.B5=1、清B6；支持可编程断开时将72h恢复为默认3.5V（008Ch），再进行角色配置和Look4Connection。
2. 初始连接仍执行既有CC去抖、VBUS检测和Sink MOS建立。此时电压报警保持暂停。
3. 发送新的Request、等待GoodCRC和响应期间保留当前合同的保护。TxFailed、TxDiscarded、Reject或Wait不会仅因为请求失败而关闭现有报警。
4. 收到合法Accept，完整读取RX Buffer并W1C后，暂停旧合同报警，清旧报警锁存；72h恢复3.5V，兼容升压及降压。此步骤保持Sink MOS。
5. 收到PS_RDY后，仍先确认POWER_STATUS，再按目标PDO电压做原有两次测量确认：间隔5ms，总期限100ms。
6. 物理确认通过后，先确认报警暂停，再写当前合同的72h、76h、78h，放通ALERT_MASK.B7/B8，最后清POWER_CONTROL.B5/B6。全部成功才提交候选PDO/RDO、进入Ready并置电源可用。
7. Ready没有事件时不新增周期性I²C查询；运行期越界由TCPC报警驱动。

任一新增配置读写失败进入现有I2C_ERROR及10ms退避。门限配置失败不能提交新合同。若TCPC未声明某项可选能力，只访问已声明的寄存器；没有测量能力时沿用已有PS_RDY与POWER_STATUS确认路径。这种降级路径不具备本节的完整高压监测能力，支持非默认电压的TCPC应按规范实现相应能力。

## 20V确认后的I²C示例

假定TCPC同时支持测量和可编程断开，当前POWER_CONTROL=30h，ALERT_MASK=0E7Fh：

```text
先完成PS_RDY接收、RX W1C、POWER_STATUS确认及两笔20V测量
A0 1C A1 30         读取POWER_CONTROL
A0 1C 30            保持B5=1暂停报警
A0 10 80 01         清除旧的高低压报警锁存
A0 72 80 02         断开门限16V
A0 76 70 03         高压报警22V
A0 78 F8 02         低压报警19V
A0 12 A1 7F 0E      读取原ALERT_MASK
A0 12 FF 0F         放通B7/B8，保留其他掩码位
A0 1C A1 30         读取当前POWER_CONTROL
A0 1C 10            清B5/B6，保留B4自动断开放电
随后提交20V合同并进入Ready
```

原POWER_CONTROL或ALERT_MASK存在其他合法置位时，实际写值会保留那些位。例如VCONN已开启时最后一笔可能是11h。没有B7断开能力时省略72h；没有B10测量能力时不执行76h/78h及报警启用操作。

## 报警、复位与断开

- 高／低报警：读取70h保存诊断电压，撤销电源可用许可，执行既有Type-C Error Recovery关断接收、Sink/Source和VCONN并将CC置Open；暂停报警、清报警锁存、恢复默认断开门限。同快照失效的RX/TX事件不会推进原合同。
- 测量读取失败：仍尝试安全关断，随后进入I²C恢复。任一关断写失败保留必要的软件路径标志并进入10ms退避。
- 主动Hard Reset：发送50h=05h之前先暂停旧报警和恢复默认断开门限。收到Hard Reset时，在电源恢复前完成同样清理。
- PR_Swap：进入交换电源控制时暂停旧报警；新Sink恢复默认5V时使用默认断开门限，之后等新合同确认再配置高压门限。VCONN角色继续由原交换流程管理。
- Soft Reset：不直接改变VBUS，保留当前合同保护；后续新Request获得Accept时再暂停。
- CC断开或VBUS Sink Disconnect：继续原断开处理，关Sink路径后清理门限；只有电源状态满足既有恢复条件后才重新寻找连接。
- 74h停止强制放电门限没有新增写入。本次不启用ForceDischarge，原自动放电及Source放电后vSafe0V确认继续工作。

## 验证与待办

已完成主机逻辑和SysTick回归测试，覆盖五档门限、三种精度、可选能力缺失、Accept暂停、Reject保留、主动／被动Hard Reset、PR_Swap、物理断开、Soft Reset保留、报警测量／关断／门限写失败及稳定Ready不新增轮询。

Keil编译：0 Error、0 Warning；Code=23480、RO-data=280、RW-data=16、ZI-data=1448。Flash加载区23776字节，24KiB容量剩余800字节。

尚需板级验证：实际TCPC能力位及门限寄存器读写、连续高／低压报警、5V到20V及回落、Hard Reset和PR_Swap、热插拔与I²C故障恢复。主机测试不代表这些硬件项目已经完成。

规范依据：[USB-IF TCPCI R2 v1.3，4.4.2、4.4.9.2、4.4.18](https://www.usb.org/sites/default/files/USB_TCPCI_R2_V1p3_30122_CLEAN.pdf)。

