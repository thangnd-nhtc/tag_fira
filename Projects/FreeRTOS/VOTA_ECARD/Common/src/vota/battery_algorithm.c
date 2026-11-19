#include "define_TRILE.h"

#if (DEVICE == VOTA_ECARD)

#include "battery_algorithm.h"

/*****************************************************

==================== MEDIAN FILTER ===================

*****************************************************/

/** OK
 * @brief Median filter for remove noise and outliers.
**/
int16_t median_filter(int16_t buffer[], uint8_t size) 
{
    if (size == 0) { return 0; }
    if (size == 1) { return buffer[0]; }

    /* Insertion Sort: Efficient for small arrays (O(n^2) but low overhead) */
    for (uint8_t i = 1; i < size; i++) 
    {
        int16_t key = buffer[i];
        int8_t j = (int8_t)i - 1;

        /* Move elements that are greater than key to one position ahead */
        while ((j >= 0) && (buffer[j] > key)) 
        {
            buffer[j + 1] = buffer[j];
            j--;
        }
        buffer[j + 1] = key;
    }

    /* Calculate Median: Average of middle two if even, single middle if odd */
    if ((size & 0x01) == 0) 
    {
        /* Even: (Middle1 + Middle2) / 2 using bitwise shift for speed */
        return (buffer[(size >> 1) - 1] + buffer[size >> 1]) >> 1;
    }
    else 
    {
        /* Odd: Return the exact middle element */
        return buffer[size >> 1];
    }
}


/*****************************************************

================ HYSTERESIS FILTER ===================

*****************************************************/

hysteresis_t hys = 
{
    .accumulator_inc           = 0,
    .accumulator_dec           = 0,
    .accumulator_health_factor = 0,
};


/** OK
 * @brief Time-based charging and hysteresis discharging for smooth percentage display.
 * @return true if value_ref was updated, false otherwise.
**/
bool hysteresis_filter(uint8_t *value_cur, uint8_t *value_ref, uint8_t is_charge, uint16_t timer_period_ms)
{
    if((*value_ref) == 0 && (*value_cur) != 0)
    {
        (*value_ref) = (*value_cur);
        return true;
    }

    // CHARGING MODE (Charger connected)
    if (is_charge != 0) 
    {
        // Reset discharging accumulator when switching to charge mode
        hys.accumulator_dec = 0;

        if (*value_ref < *value_cur)
        {
            hys.accumulator_health_factor = 0;

            hys.accumulator_inc += (uint32_t)timer_period_ms;

            uint32_t ms_per_1_percent = (uint32_t)FLASH_T.TIMER.BATT.INCREASE * 60 * 1000;

            if (hys.accumulator_inc >= ms_per_1_percent)
            {
                hys.accumulator_inc = 0; 

                if (*value_ref < 100) 
                {
                    (*value_ref)++; 
                    return true;
                }
            }
        }

        else if (*value_ref > 85)
        {
            hys.accumulator_health_factor += (uint32_t)timer_period_ms;

            uint32_t ms_per_1_percent = TIME_OUT_HEALTH_FACTOR * 60 * 1000;

            if (hys.accumulator_health_factor >= ms_per_1_percent)
            {
                hys.accumulator_health_factor = 0; 

                if (*value_ref < 100) 
                {
                    (*value_ref)++; 
                    return true;
                }
            }
        }
    }

    // DISCHARGING MODE (Charger disconnected)
    else 
    {
        // Reset charging accumulator when switching to discharge mode
        hys.accumulator_inc           = 0; 
        hys.accumulator_health_factor = 0;
        
        // Only trigger decrement logic if the displayed value (ref) is higher than the actual ADC value (cur)
        if (*value_ref > *value_cur)
        {
            // Accumulate elapsed time since the drop in voltage was detected
            hys.accumulator_dec += (uint32_t)timer_period_ms;

            // Calculate threshold for 1% decrease (Spec-based time interval)
            uint32_t ms_per_1_percent = (uint32_t)FLASH_T.TIMER.BATT.DECREASE * 60 * 1000;

            // Check if the voltage drop has persisted long enough to update the UI
            if (hys.accumulator_dec >= ms_per_1_percent)
            {
                hys.accumulator_dec = 0; // Reset accumulator after updating the value

                // Decrement displayed percentage if it is above 0%
                if (*value_ref > 0) 
                {
                    (*value_ref)--;
                    return true; // Notify UI that the battery level has changed
                }
            }
        }
        else
        {
            hys.accumulator_dec = 0;
        }
    }

    return false;
}

#endif // (DEVICE == VOTA_ECARD)



