#ifndef BATTERY_ALGORITHM_H__
#define BATTERY_ALGORITHM_H__

#include "define_TRILE.h"

#if (DEVICE == VOTA_ECARD)

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

#include "timer_millis.h" // Used TIMER_T.BATT.DECREASE, TIMER_T.BATT.INCREASE

#define TIME_OUT_HEALTH_FACTOR 5

//***********************************

typedef struct 
{

    uint32_t accumulator_inc; 
    uint32_t accumulator_dec;
    uint32_t accumulator_health_factor; 

} hysteresis_t;

extern hysteresis_t hys;

//***********************************

int16_t median_filter(int16_t buffer[], uint8_t size);
bool hysteresis_filter(uint8_t *value_cur, uint8_t *value_ref, uint8_t is_charge, uint16_t timer_period_ms);

//***********************************

#endif // (DEVICE == VOTA_ECARD)

#endif // BATTERY_ALGORITHM_H__