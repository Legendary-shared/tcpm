本工程是运行于 PY32F003F18P6-E 的 Type-C Port Manager（TCPM）固件，配合 LDR6021Q Type-C Port Controller（TCPC），管理支持 DRP 双电源角色和 DisplayPort Alt Mode 的 USB-C 接口。
TCPM 与 TCPC 之间的寄存器、命令及告警交互参考 TCPCI Rev 2.0 v1.2。本工程通过 I²C 按 TCPCI 接口访问 LDR6021Q：读取连接状态与告警、配置端口角色，并收发 USB PD 消息。PY32F003 上的 TCPM 负责连接和协议策略；LDR6021Q 提供对应的端口控制硬件功能。仓库重点展示 TCPM 代码及其与 TCPC 的协作方式。
