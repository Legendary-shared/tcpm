#ifndef TCPM_HPD_H
#define TCPM_HPD_H
#include <stdbool.h>
/* 仅输出GPIO/定时，不访问TCPC；low会取消所有尚未完成的IRQ。 */
void tcpm_hpd_output(bool high, bool irq);
void TIM14_IRQHandler(void);
#endif
