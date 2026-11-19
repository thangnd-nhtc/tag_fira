#ifndef CHARGE_STATE_H__
#define CHARGE_STATE_H__

#include "define_TRILE.h"

#if (DEVICE == VOTA_ECARD)

#include "nrf_drv_gpiote.h"

#include "sys_RTT.h"
#include "battery.h"       // Used BATT_FULL
#include "sys_flags.h"     // Used Flag
#include "sys_debug.h"     // Used TRILE_CHECK_ERROR
#include "ble_stack.h"     // Used ble_scan_control(1);
#include "button_led.h"    // Used LED1, LED2
#include "timer_millis.h"  // Used Wake_up_timer 

//***********************************

#define DEFINE_CHARGE_PIN_5V   1
//#define DEFINE_CHARGE_PIN_STAT 1
//#define DEFINE_CHARGE_PIN_BUZZER 1   

#if defined(DEFINE_CHARGE_PIN_STAT)
  #define DETECT_CHARGER_PIN NRF_GPIO_PIN_MAP(0, 3)   // Dung chân STAT
#elif defined(DEFINE_CHARGE_PIN_BUZZER)
  #define DETECT_CHARGER_PIN NRF_GPIO_PIN_MAP(0, 12)  // Dung chân BUZZER
#elif defined(DEFINE_CHARGE_PIN_5V) 
  #define DETECT_CHARGER_PIN NRF_GPIO_PIN_MAP(0, 22)  // Dung chân 5V
#endif

#if defined(DEFINE_CHARGE_PIN_5V)
  #define IS_CHARGER_DETECTED() (nrf_gpio_pin_read(DETECT_CHARGER_PIN) == 1)
#else
  #define IS_CHARGER_DETECTED() (nrf_gpio_pin_read(DETECT_CHARGER_PIN) == 0)
#endif

//***********************************

void charger_pin_init(void);
void charge_timer_task(void);

//***********************************

#endif // (DEVICE == VOTA_ECARD)

#endif // CHARGE_STATE_H__
