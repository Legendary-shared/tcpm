#include "tcpm.h"

/* TCPCI 多字节寄存器在 I2C 总线上采用小端顺序：寄存器 N 保存位 [7:0]，
   寄存器 N+1 保存位 [15:8]。这与原 TCPM 汇编中先处理低字节、再处理高字节
   的寄存器访问语义一致。本文件的所有 TCPCI 读写仅能由前台状态机通过 Task 2
   I2C 传输层调用，Alert# 中断服务程序绝不能调用这些函数。 */
tcpm_status_t tcpc_read8(uint8_t reg, uint8_t *value)
{
    /* 参数合法性只在I2C底层统一检查，避免每层封装重复生成相同判断。 */
    return tcpm_i2c_read(reg, value, 1u);
}

tcpm_status_t tcpc_read16(uint8_t reg, uint16_t *value)
{
    uint8_t data[2];
    tcpm_status_t status;

    if (value == NULL) {
        return TCPM_ERR_PARAM;
    }

    /* TCPCI 16 位读取先收到低字节、后收到高字节；随后按该顺序组合为 MCU 的
       uint16_t 值，避免把 Vendor ID、Product ID 等寄存器解释为错误字节序。 */
    status = tcpm_i2c_read(reg, data, (uint8_t)sizeof(data));
    if (status == TCPM_OK) {
        /* 该组合只在这里使用，直接完成可避免维护一个无其他调用者的公开函数。 */
        *value = (uint16_t)((uint16_t)data[0] |
                            ((uint16_t)data[1] << 8u));
    }

    return status;
}

tcpm_status_t tcpc_write8(uint8_t reg, uint8_t value)
{
    return tcpm_i2c_write(reg, &value, 1u);
}

tcpm_status_t tcpc_write16(uint8_t reg, uint16_t value)
{
    uint8_t data[2];

    /* TCPCI 16 位写入与读取相同，必须先发送低字节、再发送高字节；该次序也
       保持与原汇编寄存器写入序列一致。 */
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8u);
    return tcpm_i2c_write(reg, data, (uint8_t)sizeof(data));
}

tcpm_status_t tcpc_alert_w1c(uint16_t clear_mask)
{
    /* ALERT（0x10）是写 1 清除（W1C）寄存器：clear_mask 中写 1 的已置位告警
       才会被确认并清除；写 0 不影响其他告警位。前台必须先读取并处理对应事件，
       再调用本函数，保持原汇编的“处理后清中断”语义。 */
    return tcpc_write16(C_TCPCI_REG_ALERT, clear_mask);
}

tcpm_status_t tcpc_fault_status_w1c(uint8_t clear_mask)
{
    /* FAULT_STATUS（0x1F）同样是 W1C 寄存器。调用者仅写入已经记录和处理的
       故障位，不能通过写 0 或在 Alert# ISR 中清除故障状态。 */
    return tcpc_write8(C_TCPCI_REG_FAULT_STATUS, clear_mask);
}
