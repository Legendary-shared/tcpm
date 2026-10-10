#include <stdint.h>
#include <stdio.h>

#define __MAIN_H
#define __PY32F003_IT_H
#define __BSP_USART_DEBUG_H
#define GPIO_PIN_2 ((uint16_t)0x0004u)

enum {
    EVENT_HAL_TICK = 1,
    EVENT_TCPM_TICK = 2
};

static uint8_t tick_events[3];
static uint8_t tick_event_count;

void HAL_IncTick(void)
{
    tick_events[tick_event_count++] = EVENT_HAL_TICK;
}

void HAL_GPIO_EXTI_IRQHandler(uint16_t gpio_pin)
{
    (void)gpio_pin;
}

void tcpm_alert_exti_isr(void)
{
}

void tcpm_time_tick_isr(void)
{
    tick_events[tick_event_count++] = EVENT_TCPM_TICK;
}

#include "../../User/py32f003_it.c"

static int require_true(int condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        return 0;
    }

    return 1;
}

int main(void)
{
    SysTick_Handler();

    if (!require_true(tick_event_count == 2u,
                      "SysTick must advance exactly the HAL and TCPM ticks")) {
        return 1;
    }
    if (!require_true(tick_events[0] == EVENT_HAL_TICK,
                      "HAL tick must advance first")) {
        return 1;
    }
    if (!require_true(tick_events[1] == EVENT_TCPM_TICK,
                      "TCPM tick must advance immediately after the HAL tick")) {
        return 1;
    }

    puts("TCPM SysTick integration test: PASS");
    return 0;
}
