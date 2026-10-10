#include "tcpm.h"

/* SysTick 中断上下文只能执行极短的代码。本函数仅累加毫秒计数，不能读取 TCPC、
   不能调用 I2C，也不能执行延时；这些较慢的工作均由主循环完成。 */
void tcpm_time_tick_isr(void)
{
    /* 原 tcpm_time_deal.asm 以三条 THALT 延时字组成统一的 1 ms 时间基，并在该节拍中
       推进各软件计时器。C 端把同一意图收敛为 32 位单调毫秒计数：SysTick ISR 只做一次
       自增，不访问 TCPCI、不执行 I2C，也不直接改变策略状态。计数自然回绕时，前台统一用
       tcpm_deadline_expired() 的有符号差值判断，因而跨 0xFFFFFFFF 边界仍保持原 1 ms 语义。 */
    ++g_tcpm.now_ms;
}
