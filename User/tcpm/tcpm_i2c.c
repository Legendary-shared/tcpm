#include "tcpm.h"
#include "main.h"
#include "tcpm_board_pins.h"

/* HAL 的 I2C 句柄：它保存 I2C 外设地址、速率以及本次传输的运行状态。
   本工程只有 TCPM 使用 I2C1，因此使用一个文件内私有的静态变量即可。 */
static I2C_HandleTypeDef g_tcpm_i2c;

/* 普通寄存器读取和30h动态读取都在错误时调用同一收尾入口；前置声明允许
   共用的起始事务函数放在具体实现之前，同时保持该入口仅在本文件可见。 */
static tcpm_status_t tcpm_i2c_finish_receive_buffer_error(
    tcpm_status_t status);

static void tcpm_i2c_bus_release_delay(void)
{
    volatile uint32_t cycles;

    /* GPIO 恢复脉冲不要求精确计时，只需保证 SCL/SDA 电平切换不会被编译器合并。
       该短循环约提供数微秒稳定时间；它只在 I2C 出错后的恢复路径执行，不影响正常
       的非阻塞 TCPM 调度。 */
    for (cycles = 0u; cycles < 100u; ++cycles) {
        __NOP();
    }
}

/* GPIO恢复独享最多5ms的拉伸等待预算（项目策略，并非I2C标准超时）。
   整轮共用一个起点，不是每个脉冲等待5ms；中断保持开启，SysTick继续运行。 */
static bool tcpm_i2c_wait_scl_released(uint32_t started)
{
    while (HAL_GPIO_ReadPin(TCPM_I2C_GPIO, TCPM_I2C_SCL_PIN) == GPIO_PIN_RESET) {
        if ((uint32_t)(HAL_GetTick() - started) >= 5u) {
            return false;
        }
    }
    return true;
}

static void tcpm_i2c_release_stuck_bus_lines(void)
{
    GPIO_InitTypeDef gpio_init = {0};
    uint8_t pulse;
    uint32_t started = HAL_GetTick();

    /* 此处仅在传输失败、HAL停用I2C后执行；不是正常软件I2C。
       预装ODR高电平再切开漏输出，防止旧锁存值使两线意外拉低。 */
    TCPM_I2C_CLOCK_ENABLE();
    HAL_GPIO_WritePin(TCPM_I2C_GPIO, TCPM_I2C_PINS, GPIO_PIN_SET);
    gpio_init.Pin = TCPM_I2C_PINS;
    gpio_init.Mode = GPIO_MODE_OUTPUT_OD;
    gpio_init.Pull = GPIO_NOPULL; /* 新板R16/R17提供外部上拉。 */
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(TCPM_I2C_GPIO, &gpio_init);
    tcpm_i2c_bus_release_delay();

    for (pulse = 0u; pulse < 9u; ++pulse) {
        /* 开漏写1只是释放引脚，并不保证SCL真的为高。
           每一拍都检查从机拉伸；SDA已释放时不继续发送多余时钟。 */
        if (!tcpm_i2c_wait_scl_released(started)) goto release_lines;
        if (HAL_GPIO_ReadPin(TCPM_I2C_GPIO, TCPM_I2C_SDA_PIN) == GPIO_PIN_SET) break;
        HAL_GPIO_WritePin(TCPM_I2C_GPIO, TCPM_I2C_SCL_PIN, GPIO_PIN_RESET);
        tcpm_i2c_bus_release_delay();
        HAL_GPIO_WritePin(TCPM_I2C_GPIO, TCPM_I2C_SCL_PIN, GPIO_PIN_SET);
        if (!tcpm_i2c_wait_scl_released(started)) goto release_lines;
        tcpm_i2c_bus_release_delay();
    }

    /* 先拉低SCL再拉低SDA，避免恢复收尾被解释为START。
       只有实际SCL已高，才释放SDA形成STOP；SCL卡低时放弃本轮。 */
    HAL_GPIO_WritePin(TCPM_I2C_GPIO, TCPM_I2C_SCL_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TCPM_I2C_GPIO, TCPM_I2C_SDA_PIN, GPIO_PIN_RESET);
    tcpm_i2c_bus_release_delay();
    HAL_GPIO_WritePin(TCPM_I2C_GPIO, TCPM_I2C_SCL_PIN, GPIO_PIN_SET);
    if (!tcpm_i2c_wait_scl_released(started)) goto release_lines;
    tcpm_i2c_bus_release_delay();
release_lines:
    HAL_GPIO_WritePin(TCPM_I2C_GPIO, TCPM_I2C_PINS, GPIO_PIN_SET);
    tcpm_i2c_bus_release_delay();
    /* 即使SDA仍被外部拉低，调用者也只返回原错误，不报告恢复成功。
       随后恢复AF6，由上层既有I2C_ERROR退避后再尝试通信。 */
}

static void tcpm_i2c_recover_after_bus_fault(void)
{
    /* BERR/ARLO、超时或 BUSY 表示物理传输已经异常。先请求外设 STOP 并停用 I2C，
       再通过 GPIO 尝试释放被从机卡住的总线，最后重新初始化外设；这里绝不把错误
       解释为“消息已成功发送”，调用者仍会得到原始错误码。 */
    SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
    (void)HAL_I2C_DeInit(&g_tcpm_i2c);
    tcpm_i2c_release_stuck_bus_lines();
    (void)HAL_I2C_Init(&g_tcpm_i2c);
}

static tcpm_status_t tcpm_i2c_status_from_hal(HAL_StatusTypeDef hal_status)
{
    uint32_t error;
    bool arbitration_lost;
    bool bus_error;
    tcpm_status_t status;

    /* HAL_OK 已经表示本次 START、地址、数据、ACK 与 STOP 均由硬件完成。必须在
       任何错误标志分类之前直接返回成功；否则普通成功写会落入函数末尾的默认
       TCPM_ERR_BUS，使 TCPM 把已写入的 TCPCI 配置误判为失败并反复初始化。 */
    if (hal_status == HAL_OK) {
        return TCPM_OK;
    }

    /* HAL_StatusTypeDef 过于笼统；进一步读取硬件标志，把错误转换成 TCPM 可用于
       决策的错误码，例如 NACK、超时、仲裁丢失或总线错误。 */
    arbitration_lost = (__HAL_I2C_GET_FLAG(&g_tcpm_i2c, I2C_FLAG_ARLO) == SET);
    bus_error = (__HAL_I2C_GET_FLAG(&g_tcpm_i2c, I2C_FLAG_BERR) == SET);
    status = tcpm_i2c_status_from_bus_flags(arbitration_lost, bus_error);
    if (status != TCPM_OK) {
        __HAL_I2C_CLEAR_FLAG(&g_tcpm_i2c, I2C_FLAG_ARLO | I2C_FLAG_BERR);
        tcpm_i2c_recover_after_bus_fault();
        return status;
    }

    if (hal_status == HAL_TIMEOUT) {
        tcpm_i2c_recover_after_bus_fault();
        return TCPM_ERR_TIMEOUT;
    }

    if (hal_status == HAL_BUSY) {
        tcpm_i2c_recover_after_bus_fault();
        return TCPM_ERR_BUS;
    }

    error = HAL_I2C_GetError(&g_tcpm_i2c);
    if ((error & HAL_I2C_ERROR_TIMEOUT) != 0u) {
        tcpm_i2c_recover_after_bus_fault();
        return TCPM_ERR_TIMEOUT;
    }
    if ((error & HAL_I2C_ERROR_AF) != 0u) {
        return TCPM_ERR_NACK;
    }
    if ((error & HAL_I2C_ERROR_ARLO) != 0u) {
        tcpm_i2c_recover_after_bus_fault();
        return TCPM_ERR_ARB;
    }

    return TCPM_ERR_BUS;
}

static tcpm_status_t tcpm_i2c_wait_for_flag(uint32_t flag,
                                            FlagStatus wanted_state,
                                            uint32_t tick_start)
{
    /* 这里不能调用 HAL 驱动文件内部的静态等待函数，所以按相同原则在本文件
       实现一个很小的轮询等待器。等待任何事件时都同时检查 NACK、仲裁丢失和
       总线错误；这样不会一直等到 25 ms 超时后才发现从机已经拒绝地址。 */
    while (__HAL_I2C_GET_FLAG(&g_tcpm_i2c, flag) != wanted_state) {
        if (__HAL_I2C_GET_FLAG(&g_tcpm_i2c, I2C_FLAG_AF) == SET) {
            return TCPM_ERR_NACK;
        }
        if (__HAL_I2C_GET_FLAG(&g_tcpm_i2c, I2C_FLAG_ARLO) == SET) {
            return TCPM_ERR_ARB;
        }
        if (__HAL_I2C_GET_FLAG(&g_tcpm_i2c, I2C_FLAG_BERR) == SET) {
            return TCPM_ERR_BUS;
        }
        if ((HAL_GetTick() - tick_start) > TCPM_I2C_TIMEOUT_MS) {
            return TCPM_ERR_TIMEOUT;
        }
    }

    return TCPM_OK;
}

static tcpm_status_t tcpm_i2c_begin_register_read(uint8_t reg,
                                                  uint16_t fixed_length,
                                                  uint32_t *tick_start)
{
    tcpm_status_t status;
    uint16_t device_address;

    if ((tick_start == NULL) ||
        (g_tcpm_i2c.State != HAL_I2C_STATE_READY) ||
        (g_tcpm_i2c.Lock == HAL_LOCKED)) {
        return TCPM_ERR_BUS;
    }

    *tick_start = HAL_GetTick();
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_BUSY, RESET, *tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }

    g_tcpm_i2c.Lock = HAL_LOCKED;
    g_tcpm_i2c.State = HAL_I2C_STATE_BUSY_RX;
    g_tcpm_i2c.Mode = HAL_I2C_MODE_MEM;
    g_tcpm_i2c.ErrorCode = HAL_I2C_ERROR_NONE;
    SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK | I2C_CR1_PE);
    CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_POS);
    __HAL_I2C_CLEAR_FLAG(&g_tcpm_i2c,
                         I2C_FLAG_AF | I2C_FLAG_ARLO | I2C_FLAG_BERR);
    device_address = (uint16_t)(C_TCPM_TCPC_I2C_ADDR_7BIT << 1u);

    /* 所有TCPCI读取都具有相同的前半段：先以写方向送出8位寄存器地址，
       再用Repeated START切换到读方向。把这段集中在一个入口，可让普通
       1/2/多字节寄存器读取与30h动态缓冲读取共用同一份机器码。 */
    SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_START);
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_SB, SET, *tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    g_tcpm_i2c.Instance->DR = I2C_7BIT_ADD_WRITE(device_address);
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_ADDR, SET, *tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    __HAL_I2C_CLEAR_ADDRFLAG(&g_tcpm_i2c);
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_TXE, SET, *tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    g_tcpm_i2c.Instance->DR = reg;
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_TXE, SET, *tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }

    SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_START);
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_SB, SET, *tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    /* STM32/PY32这一代I2C外设在接收两个固定字节时要求POS在发送读地址
       之前置位，使NACK作用于第二个字节。动态30h读取在收到Count前并不知道
       长度，传入0并沿用普通ACK方式，后面再按剩余字节数收尾。 */
    if (fixed_length == 2u) {
        SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_POS);
    }
    g_tcpm_i2c.Instance->DR = I2C_7BIT_ADD_READ(device_address);
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_ADDR, SET, *tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    return TCPM_OK;
}

static void tcpm_i2c_finish_register_read(void)
{
    SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK);
    CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_POS);
    g_tcpm_i2c.State = HAL_I2C_STATE_READY;
    g_tcpm_i2c.Mode = HAL_I2C_MODE_NONE;
    g_tcpm_i2c.Lock = HAL_UNLOCKED;
}

static void tcpm_i2c_store_receive_byte(uint8_t *data, uint16_t capacity,
                                        uint16_t *received_len,
                                        uint8_t value)
{
    /* received_len记录总线上已经取走的真实字节数；缓冲区满后仍继续时钟和ACK，
       但不再写RAM。这样异常长包可被完整排空，协议层仍能用真实长度判断消息
       无法解析并安全W1C，而不会越过调用者提供的短包缓冲区。 */
    if (*received_len < capacity) {
        data[*received_len] = value;
    }
    ++(*received_len);
}

static tcpm_status_t tcpm_i2c_finish_receive_buffer_error(
    tcpm_status_t status)
{
    /* 无论错误出现在哪一个字节，先结束当前硬件事务并恢复 HAL 句柄，保证后续
       COMMAND.ResetReceiveBuffer 或普通寄存器读写不会看到 BUSY_RX 假状态。 */
    CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK | I2C_CR1_POS);
    SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
    if (__HAL_I2C_GET_FLAG(&g_tcpm_i2c, I2C_FLAG_AF) == SET) {
        __HAL_I2C_CLEAR_FLAG(&g_tcpm_i2c, I2C_FLAG_AF);
    }
    g_tcpm_i2c.State = HAL_I2C_STATE_READY;
    g_tcpm_i2c.Mode = HAL_I2C_MODE_NONE;
    g_tcpm_i2c.Lock = HAL_UNLOCKED;

    /* 超时、仲裁丢失和总线错误可能使 SCL/SDA 或外设 BUSY 位卡住，沿用工程已有
       的 9 脉冲恢复。单纯地址/数据 NACK 不破坏总线，不做额外复位。 */
    if ((status == TCPM_ERR_TIMEOUT) || (status == TCPM_ERR_ARB) ||
        (status == TCPM_ERR_BUS)) {
        if ((status == TCPM_ERR_ARB) || (status == TCPM_ERR_BUS)) {
            __HAL_I2C_CLEAR_FLAG(&g_tcpm_i2c,
                                 I2C_FLAG_ARLO | I2C_FLAG_BERR);
        }
        tcpm_i2c_recover_after_bus_fault();
    }

    return status;
}

tcpm_status_t tcpm_i2c_init(void)
{
    HAL_StatusTypeDef hal_status;

    /* I2C1 的 PB6/PB7 引脚复用配置在 py32f003_hal_msp.c 的 HAL_I2C_MspInit()
       中完成；本函数只填写通信参数并让 HAL 启动外设。 */
    g_tcpm_i2c.Instance = I2C;
    g_tcpm_i2c.Mode = HAL_I2C_MODE_MASTER;
    /* LDR6021 的 TCPCI 总线采用 I2C 标准模式，通信速率为 100 kHz。 */
    g_tcpm_i2c.Init.ClockSpeed = 100000u;
    g_tcpm_i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
    g_tcpm_i2c.Init.OwnAddress1 = 0u;
    g_tcpm_i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    g_tcpm_i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    hal_status = HAL_I2C_Init(&g_tcpm_i2c);
    return (hal_status == HAL_OK) ? TCPM_OK : tcpm_i2c_status_from_hal(hal_status);
}

tcpm_status_t tcpm_i2c_read(uint8_t reg, uint8_t *data, uint8_t len)
{
    tcpm_status_t status;
    uint32_t tick_start;
    uint16_t remaining;

    if ((data == NULL) || (len == 0u)) {
        return TCPM_ERR_PARAM;
    }

    status = tcpm_i2c_begin_register_read(reg, len, &tick_start);
    if (status != TCPM_OK) {
        return status;
    }

    /* 1字节、2字节和3字节以上的NACK/STOP顺序不同。这里沿用芯片HAL所使用的
       EV6_1/EV6_3/EV7_2顺序，但不再链接整套HAL Mem_Read及其多个私有等待器。
       总线上的A0、寄存器、Repeated START、A1和最终NACK波形保持不变。 */
    remaining = len;
    if (remaining == 1u) {
        __disable_irq();
        CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK);
        __HAL_I2C_CLEAR_ADDRFLAG(&g_tcpm_i2c);
        SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
        __enable_irq();
        status = tcpm_i2c_wait_for_flag(I2C_FLAG_RXNE, SET, tick_start);
        if (status != TCPM_OK) {
            return tcpm_i2c_finish_receive_buffer_error(status);
        }
        data[0] = (uint8_t)g_tcpm_i2c.Instance->DR;
    } else if (remaining == 2u) {
        /* 003参考手册V1.5 §24.3.5.5、§24.5.1：POS已置位时，
           必须先清ADDR、再清ACK，使第1字节ACK、第2字节NACK。
           两步放在同一极短临界区；后面的BTF等待不得关闭中断。 */
        __disable_irq();
        __HAL_I2C_CLEAR_ADDRFLAG(&g_tcpm_i2c);
        CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK);
        __enable_irq();
        status = tcpm_i2c_wait_for_flag(I2C_FLAG_BTF, SET, tick_start);
        if (status != TCPM_OK) {
            return tcpm_i2c_finish_receive_buffer_error(status);
        }
        __disable_irq();
        SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
        data[0] = (uint8_t)g_tcpm_i2c.Instance->DR;
        data[1] = (uint8_t)g_tcpm_i2c.Instance->DR;
        __enable_irq();
    } else {
        __HAL_I2C_CLEAR_ADDRFLAG(&g_tcpm_i2c);
        while (remaining > 0u) {
            if (remaining == 3u) {
                status = tcpm_i2c_wait_for_flag(I2C_FLAG_BTF, SET, tick_start);
                if (status != TCPM_OK) {
                    return tcpm_i2c_finish_receive_buffer_error(status);
                }
                CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK);
                __disable_irq();
                data[len - 3u] = (uint8_t)g_tcpm_i2c.Instance->DR;
                --remaining;
                /* 取走倒数第三字节后，恢复中断再等末两字节进入硬件。
                   从机可能拉长SCL低电平；若这里一直关中断，HAL_GetTick所依赖
                   的SysTick也会停止，25ms超时永远不到，未来HPD定时ISR也无法
                   执行。中断不访问本I2C外设；ACK已清，末字节仍由硬件NACK，
                   BTF时硬件暂停时钟，允许前台随后进入极短的STOP/取数临界区。 */
                __enable_irq();
                status = tcpm_i2c_wait_for_flag(I2C_FLAG_BTF, SET, tick_start);
                if (status != TCPM_OK) {
                    return tcpm_i2c_finish_receive_buffer_error(status);
                }
                __disable_irq();
                SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
                data[len - 2u] = (uint8_t)g_tcpm_i2c.Instance->DR;
                data[len - 1u] = (uint8_t)g_tcpm_i2c.Instance->DR;
                remaining = 0u;
                __enable_irq();
            } else {
                status = tcpm_i2c_wait_for_flag(I2C_FLAG_RXNE, SET, tick_start);
                if (status != TCPM_OK) {
                    return tcpm_i2c_finish_receive_buffer_error(status);
                }
                data[len - remaining] = (uint8_t)g_tcpm_i2c.Instance->DR;
                --remaining;
            }
        }
    }

    tcpm_i2c_finish_register_read();
    return TCPM_OK;
}

tcpm_status_t tcpm_i2c_read_receive_buffer(uint8_t *data,
                                           uint16_t capacity,
                                           uint16_t *received_len)
{
    tcpm_status_t status;
    uint32_t tick_start;
    uint16_t remaining;
    uint8_t readable_count;

    /* RECEIVE_BUFFER的count最大为255，但调用者只需为自己实际解析的消息前缀
       提供空间；超过capacity的后续字节仍会被总线完整排空而不写入RAM。
       received_len记录实际读走的总字节数：0=尚未读取，1=只读到Count，
       2=读到Frame Type，3及以上才表示已经进入Header/RDO。 */
    if ((data == NULL) || (received_len == NULL) || (capacity == 0u) ||
        (capacity > 256u)) {
        return TCPM_ERR_PARAM;
    }
    *received_len = 0u;

    if ((g_tcpm_i2c.State != HAL_I2C_STATE_READY) ||
        (g_tcpm_i2c.Lock == HAL_LOCKED)) {
        return TCPM_ERR_BUS;
    }

    status = tcpm_i2c_begin_register_read(C_TCPCI_REG_RECEIVE_BUFFER, 0u,
                                          &tick_start);
    if (status != TCPM_OK) {
        return status;
    }

    /* 此时还不知道总长度，所以先使能 ACK 并开始接收。读取 Count 后不发送 STOP、
       不重新寻址 30h，也不执行 0xEE，而是继续从同一个内部读指针取后续字节。 */
    SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK);
    CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_POS);
    __HAL_I2C_CLEAR_ADDRFLAG(&g_tcpm_i2c);
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_RXNE, SET, tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    readable_count = (uint8_t)g_tcpm_i2c.Instance->DR;
    data[0] = readable_count;
    *received_len = 1u;

    remaining = readable_count;
    if (remaining == 0u) {
        /* 合法 PD 帧不会出现 count=0。仍然立即 NACK/STOP 结束这笔事务，避免为了
           凑固定长度越界读取；协议层将该空帧作为损坏数据处理。 */
        CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK);
        SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
    } else if (remaining == 1u) {
        /* Count 已经被 ACK，剩余 1 字节时立即关闭 ACK，使该字节成为最后一个
           字节；此处不可插入其他操作，以保证接收事务正确收尾。 */
        CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK);
        status = tcpm_i2c_wait_for_flag(I2C_FLAG_RXNE, SET, tick_start);
        if (status != TCPM_OK) {
            return tcpm_i2c_finish_receive_buffer_error(status);
        }
        SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
        tcpm_i2c_store_receive_byte(data, capacity, received_len,
                                    (uint8_t)g_tcpm_i2c.Instance->DR);
        remaining = 0u;
    } else if (remaining == 2u) {
        /* 剩余两个字节已经属于进行中的接收，不能套用“地址阶段预置 POS”的
           两字节启动流程。等待 BTF 让两个字节均进入硬件后，关闭 ACK、产生
           STOP，再连续取出两字节，最后一个字节由主机 NACK。 */
        status = tcpm_i2c_wait_for_flag(I2C_FLAG_BTF, SET, tick_start);
        if (status != TCPM_OK) {
            return tcpm_i2c_finish_receive_buffer_error(status);
        }
        __disable_irq();
        CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK);
        SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
        tcpm_i2c_store_receive_byte(data, capacity, received_len,
                                    (uint8_t)g_tcpm_i2c.Instance->DR);
        tcpm_i2c_store_receive_byte(data, capacity, received_len,
                                    (uint8_t)g_tcpm_i2c.Instance->DR);
        __enable_irq();
        remaining = 0u;
    }

    /* 正常 TCPCI 帧 count>=3。前面的普通字节保持 ACK；只剩最后 3 字节时，
       完全采用芯片 HAL 的 EV7_2 收尾顺序：BTF -> 清 ACK -> 读倒数第3字节 ->
       BTF -> STOP -> 读最后2字节。这样逻辑分析仪上只有最终字节是 NACK。 */
    while (remaining > 0u) {
        if (remaining == 3u) {
            status = tcpm_i2c_wait_for_flag(I2C_FLAG_BTF, SET, tick_start);
            if (status != TCPM_OK) {
                return tcpm_i2c_finish_receive_buffer_error(status);
            }
            CLEAR_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_ACK);
            __disable_irq();
            tcpm_i2c_store_receive_byte(data, capacity, received_len,
                                        (uint8_t)g_tcpm_i2c.Instance->DR);
            --remaining;
            /* 动态30h接收与普通多字节读取使用相同原则：只在必要的寄存器
               操作间短暂关中断，绝不把可能等待从机的BTF轮询包在临界区内。
               恢复中断不重读Count、不复位RX指针，也不会提前产生STOP。 */
            __enable_irq();
            status = tcpm_i2c_wait_for_flag(I2C_FLAG_BTF, SET, tick_start);
            if (status != TCPM_OK) {
                return tcpm_i2c_finish_receive_buffer_error(status);
            }
            __disable_irq();
            SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
            tcpm_i2c_store_receive_byte(data, capacity, received_len,
                                        (uint8_t)g_tcpm_i2c.Instance->DR);
            --remaining;
            __enable_irq();
            tcpm_i2c_store_receive_byte(data, capacity, received_len,
                                        (uint8_t)g_tcpm_i2c.Instance->DR);
            --remaining;
        } else {
            status = tcpm_i2c_wait_for_flag(I2C_FLAG_RXNE, SET, tick_start);
            if (status != TCPM_OK) {
                return tcpm_i2c_finish_receive_buffer_error(status);
            }
            tcpm_i2c_store_receive_byte(data, capacity, received_len,
                                        (uint8_t)g_tcpm_i2c.Instance->DR);
            --remaining;
        }
    }

    tcpm_i2c_finish_register_read();
    return TCPM_OK;
}

tcpm_status_t tcpm_i2c_write(uint8_t reg, const uint8_t *data, uint8_t len)
{
    tcpm_status_t status;
    uint32_t tick_start;
    uint8_t index;
    uint16_t device_address;

    status = tcpm_i2c_validate(C_TCPM_TCPC_I2C_ADDR_7BIT, reg, data, len);
    if (status != TCPM_OK) {
        return status;
    }

    if ((g_tcpm_i2c.State != HAL_I2C_STATE_READY) ||
        (g_tcpm_i2c.Lock == HAL_LOCKED)) {
        return TCPM_ERR_BUS;
    }
    tick_start = HAL_GetTick();
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_BUSY, RESET, tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }

    g_tcpm_i2c.Lock = HAL_LOCKED;
    g_tcpm_i2c.State = HAL_I2C_STATE_BUSY_TX;
    g_tcpm_i2c.Mode = HAL_I2C_MODE_MEM;
    g_tcpm_i2c.ErrorCode = HAL_I2C_ERROR_NONE;
    __HAL_I2C_CLEAR_FLAG(&g_tcpm_i2c,
                         I2C_FLAG_AF | I2C_FLAG_ARLO | I2C_FLAG_BERR);
    device_address = (uint16_t)(C_TCPM_TCPC_I2C_ADDR_7BIT << 1u);

    /* TCPCI写事务只提交一次：START -> A0 -> Register -> Data... -> STOP。
       不在底层重试COMMAND、TRANSMIT或W1C寄存器，避免同一副作用执行两次。 */
    SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_START);
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_SB, SET, tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    g_tcpm_i2c.Instance->DR = I2C_7BIT_ADD_WRITE(device_address);
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_ADDR, SET, tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    __HAL_I2C_CLEAR_ADDRFLAG(&g_tcpm_i2c);
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_TXE, SET, tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    g_tcpm_i2c.Instance->DR = reg;
    for (index = 0u; index < len; ++index) {
        status = tcpm_i2c_wait_for_flag(I2C_FLAG_TXE, SET, tick_start);
        if (status != TCPM_OK) {
            return tcpm_i2c_finish_receive_buffer_error(status);
        }
        g_tcpm_i2c.Instance->DR = data[index];
    }
    status = tcpm_i2c_wait_for_flag(I2C_FLAG_BTF, SET, tick_start);
    if (status != TCPM_OK) {
        return tcpm_i2c_finish_receive_buffer_error(status);
    }
    SET_BIT(g_tcpm_i2c.Instance->CR1, I2C_CR1_STOP);
    g_tcpm_i2c.State = HAL_I2C_STATE_READY;
    g_tcpm_i2c.Mode = HAL_I2C_MODE_NONE;
    g_tcpm_i2c.Lock = HAL_UNLOCKED;
    return TCPM_OK;
}
