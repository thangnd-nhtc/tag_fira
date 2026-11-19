#ifndef BATTERY_H__
#define BATTERY_H__

#include "define_TRILE.h"

#if (DEVICE == VOTA_ECARD)

#include <stdint.h>
#include <stdbool.h>
#include <nrfx_saadc.h>

#include "sys_debug.h"
#include "sys_flags.h"         // Used flag.mode.power_save, flag.mode.power_save.cofig, flag.charge
#include "uwb_frame.h"         // Used tx_tag.Data.TAG.Battery
#include "button_led.h"        // Used LED
#include "timer_millis.h"      // Used TIMER_T.BATT.UPDATE_IDLE, TIMER_T.BATT.UPDATE_ALERT

#include "battery_algorithm.h"

/* 
======================================================
===================== ADC CONFIG  ====================
======================================================
*/

#define ADC_SAMPLES    5    // Number of samples for ADC averaging
#define ADC_RESOLUTION 4095 // ADC resolution (e.g., 4095.0f for 12-bit)

/* 
======================================================
============== BATTERY VOLTAGE DIVIDER  ==============
======================================================
*/

#define BATT_R_TOP    4.3f  //MOhm
#define BATT_R_BOTTOM 10.0f //MOhm

/* Divider Ratio: (R_top + R_bottom) / R_bottom */
#define BATT_DIVIDER_RATIO  ((BATT_R_TOP + BATT_R_BOTTOM) / BATT_R_BOTTOM)

#define BATT_V_REF    2.84f // Reference voltage (V) - Adjusted for system hardware
#define BAT_V_OFFSET  0.72f // Calibration offset for idle state compensation

/* ADC Voltage Conversion Factor: V_ref / Resolution = 2.84f / 4095.0f (for 12-bit ADC) */
#define BATT_ADC_LSB_VOLTAGE (BATT_V_REF / ADC_RESOLUTION)

/* 
======================================================
============= BATTERY MANAGEMENT SYSTEM  =============
======================================================
*/

#define BATT_FULL 100 

#define BATT_VOLTAGE_MIN 3.4f // Minimum operating voltage     (V)
#define BATT_VOLTAGE_MAX 4.0f // Maximum fully charged voltage (V)

#define BATT_LOW_WARNING_THRESHOLD  3  // Consecutive low battery detections before warning
#define BATT_LOW_SHUTDOWN_THRESHOLD 11 // Max low battery counts before shutdown

/* 
======================================================
================= BATTERY STRUCTURE  =================
======================================================
*/

typedef struct 
{
    float v_batt;             // Calculated actual battery voltage

    int16_t  adc_raw;         // Raw ADC value from peripheral
    uint16_t update_interval; // Scheduled interval for battery measurement (in ticks)

    uint8_t percent;          // Battery capacity in percent (0-100%)
    uint8_t percent_ref;      // Battery capacity in percent reference (0-100%)

    struct 
    {
        uint8_t  alert;       // Counter for BATTERY LOW detection (shutdown logic)
        uint16_t task_update; // Countdown timer for the next battery read 

    } cnt;
    

} battery_t; 

extern volatile battery_t m_batt;

//***********************************

void batt_saadc_init();
void batt_timer_task(uint16_t timer_int_ms);

//***********************************

#endif // (DEVICE == VOTA_ECARD)

#endif // BATTERY_H__