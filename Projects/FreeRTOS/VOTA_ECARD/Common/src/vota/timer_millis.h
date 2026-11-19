#ifndef TIMER_MILLIS_H__
#define TIMER_MILLIS_H__

#include <port.h>
#include <stdbool.h>
#include <stdint.h>
#include <deca_device_api.h>

#include "app_timer.h"
#include "app_error.h"

#include "sys_debug.h"
#include "state_machine.h"

#define TIMER_SEND_TAG(state) \
    ((state) == 0 ? TIMER_T.SEND_TAG.STAND :  \
    ((state) == 1 ? TIMER_T.SEND_TAG.MOTION : \
    ((state) == 2 ? TIMER_T.SEND_TAG.SLEEP_MODE_1 : \
    ((state) == 3 ? TIMER_T.SEND_TAG.SLEEP_MODE_2 : \
    ((state) == 4 ? TIMER_T.SEND_TAG.SLEEP_MODE_3 : TIMER_T.SEND_TAG.MOTION)))))

#define TIMER_MINUTE_CHECK      1  // Check interval (minute)

#define SET_WAKEUP_PIN_HIGH nrf_gpio_pin_set(WAKEUP_PIN)
#define SET_WAKEUP_PIN_LOW  nrf_gpio_pin_clear(WAKEUP_PIN)

APP_TIMER_DEF(m_wakeup_timer_id);

extern volatile uint8_t  timer_send_tag;

void wakeup_timer_stop(void);
void wakeup_timer_init(void);

void wakeup_timer_set(uint16_t TIMER_SET);

void wakeup_timeout_handler(void *p_context);
void vota_main_task_wake(void);

#endif // TIMER_MILLIS_H__
