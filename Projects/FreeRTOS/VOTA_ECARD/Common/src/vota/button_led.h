#ifndef BUTTON_LED_H__
#define BUTTON_LED_H__

#include <stdbool.h>
#include <stdint.h>

#include "app_error.h"
#include "nrf_drv_gpiote.h"

#include "sys_flags.h"     // Used flag
#include "sys_debug.h"     // Used TRILE_CHECK_ERROR
#include "timer_millis.h"  // Used wakeup_timer_set(TIMER_SET); wakeup_timer_set(TIMER_INT_POWER_SAVE);
#include "state_machine.h" // Handle SOS_STATE, AIRPLAN_STATE


/*
======================================================
======================= LED ==========================
======================================================
*/

#define LED_01_PIN NRF_GPIO_PIN_MAP(1, 9)
#define LED_02_PIN NRF_GPIO_PIN_MAP(0, 7)

#define LED1_ON()     nrf_gpio_pin_set(LED_01_PIN);
#define LED1_OFF()    nrf_gpio_pin_clear(LED_01_PIN);
#define LED1_TOGGLE() nrf_gpio_pin_toggle(LED_01_PIN);

#define LED2_ON()     nrf_gpio_pin_set(LED_02_PIN);
#define LED2_OFF()    nrf_gpio_pin_clear(LED_02_PIN);
#define LED2_TOGGLE() nrf_gpio_pin_toggle(LED_02_PIN);

#define WAKEUP_PIN 29 // nRF P0.29 is connected to the WAKEUP pin of the DW3000 

/*
======================================================
======================= BUTTON =======================
======================================================
*/

#define BUTTON_PIN NRF_GPIO_PIN_MAP(0, 11)
#define BUTTON_STATE() (nrf_gpio_pin_read(BUTTON_PIN) == 0)

typedef struct 
{

    struct 
    {
        uint32_t active_tick;   /* Timestamp for total SOS duration tracking (10s) */
        uint32_t interval_tick; /* Timestamp for LED blink interval timing (100ms) */

    } sos;

    struct 
    {
        uint16_t cnt_enter; /* Counter for entering Airplane Mode (Long press duration) */
        uint16_t cnt_exit;  /* Counter for exiting Airplane Mode (Long press duration) */

    } airplan;

    bool press;

} button_t; 

extern button_t m_btn;

//***********************************

void led_init(void);
void button_init(void);

//***********************************

#endif // BUTTON_LED_H__