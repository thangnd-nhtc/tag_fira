#include "timer_millis.h"
#include "FreeRTOS.h"
#include "timers.h"

volatile uint8_t timer_send_tag = 1;
static TimerHandle_t s_vota_wakeup_timer = NULL;

static void vota_wakeup_timer_cb(TimerHandle_t xTimer)
{
    (void)xTimer;
    handle_State_Timer();
}

void wakeup_timer_init(void)
{
    if (s_vota_wakeup_timer == NULL)
    {
        uint32_t period_ms = (TIMER_INT.DEFAULT > 0) ? TIMER_INT.DEFAULT : 100;
        s_vota_wakeup_timer = xTimerCreate("vota_tmr", pdMS_TO_TICKS(period_ms), pdTRUE, NULL, vota_wakeup_timer_cb);
    }
    if (s_vota_wakeup_timer != NULL)
    {
        xTimerStart(s_vota_wakeup_timer, 0);
    }
    TIMER_INT.REF = TIMER_INT.DEFAULT;
}

void wakeup_timer_stop(void)
{
    if (s_vota_wakeup_timer != NULL)
    {
        xTimerStop(s_vota_wakeup_timer, 0);
    }
}

void wakeup_timer_set(uint16_t TIMER_SET)
{
    if (s_vota_wakeup_timer != NULL)
    {
        uint32_t period_ms = (TIMER_SET > 0) ? TIMER_SET : 1;
        xTimerChangePeriod(s_vota_wakeup_timer, pdMS_TO_TICKS(period_ms), 0);
    }
    printf_TRILE(">>> [TIMER_SYTEM]: VALUE_SETTING: %d\n", TIMER_SET);
    TIMER_INT.REF = TIMER_SET;
}

void wakeup_timeout_handler(void *p_context)
{
    (void)p_context;
    handle_State_Timer();
}