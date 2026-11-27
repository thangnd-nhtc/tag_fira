#include "tag_config.h"

#if (DEVICE == VOTA_ECARD)

#include "battery.h"

volatile battery_t m_batt = 
{
    .v_batt          = 0, // Calculated actual battery voltage
    .adc_raw         = 0, // Raw ADC value
    .update_interval = 0, // Scheduled interval for battery measurement (in ticks)
    .percent         = 0, // Battery capacity in percent (0-100%)
    .percent_ref     = 0, // Battery capacity in percent reference (0-100%)
    .cnt =
    {
        .alert       = 0, // Counter for BATTERY LOW detection (shutdown logic)
        .task_update = 0, // Countdown timer for the next battery read 
    }
};

/*
======================================================

============== ADC PROCESSING FUNCTIONS ==============

======================================================
*/

void saadc_callback(nrfx_saadc_evt_t const * p_event)
{
    // Handle SAADC events if necessary
}

/** OK
 * @brief Initialize SAADC for battery monitoring.
**/
void batt_saadc_init(void)
{
    // Initialize SAADC configuration with default values from sdk_config.h
    nrfx_saadc_config_t saadc_config = NRFX_SAADC_DEFAULT_CONFIG;

    // Set ADC resolution to 12-bit (Value range: 0 - 4095)
    saadc_config.resolution = NRF_SAADC_RESOLUTION_12BIT; 

    // Initialize the SAADC driver: Configuration struct, Callback function name
    VOTA_CHECK_ERROR(nrfx_saadc_init(&saadc_config, saadc_callback), "[BATT]: SAADC_DRIVER_INIT", 1, 1);

    // Configure a single-ended channel
    // By default, this uses Internal Reference (0.6V) and 1/6 Gain
    // Input range = (0.6V / (1/6)) = 3.6V -> Digital value = (Vin/3.6) x 4095
    nrf_saadc_channel_config_t channel_config = NRFX_SAADC_DEFAULT_CHANNEL_CONFIG_SE(NRF_SAADC_INPUT_AIN0);

    // Initialize SAADC channel 0 with the defined configuration
    VOTA_CHECK_ERROR(nrfx_saadc_channel_init(0, &channel_config), "[BATT]: SAADC_CHANEL_INIT", 1, 0);
}


/** OK
 * @brief Read and filter battery ADC samples.
**/
static bool batt_read_adc(void)
{
    uint8_t adc_sample = 0;
    int16_t adc_buff[ADC_SAMPLES];

    // Reset global raw value before new measurement
    m_batt.adc_raw  = 0;

    // Collect samples and store them sequentially if successful
    for(uint8_t i = 0; i < ADC_SAMPLES; i++)
    {
        int16_t adc_val = 0;

        if (nrfx_saadc_sample_convert(0, &adc_val) == NRF_SUCCESS)
        {      
            adc_buff[adc_sample] = adc_val;
            adc_sample++;
        }
    }

    // Return false if no samples were captured
    if (adc_sample == 0) { return false; }

    m_batt.adc_raw = median_filter(adc_buff, adc_sample);

    return true; 
}


/** OK
 * @brief Convert ADC raw value to actual battery voltage.
**/
static bool batt_read_voltage(void)
{
    if(!batt_read_adc()) { return false; }

    // Calculate voltage at the divider output (V_div = (ADC / Res) * V_ref)
    float v_div  = (float)m_batt.adc_raw * BATT_ADC_LSB_VOLTAGE;

    // Calculate actual battery voltage using resistor divider ratio 
    m_batt.v_batt = (v_div * BATT_DIVIDER_RATIO) + BAT_V_OFFSET;

    return true;
}


/*
======================================================

========= BATTERY ALERT & MONITORING LOGIC ===========

======================================================
*/

/** OK
 * @brief Monitor battery status and handle low power states.
 * @return false if system should enter power saving or shutdown, true otherwise.
**/
static bool batt_alert_monitor(void)
{
    // Reset logic if battery is healthy or device is charging.
    if ((flag.charge != 0) || m_batt.percent != 0 || flag.state.sos) 
    {
        m_batt.cnt.alert = 0;        // Reset the debounce counter
        return true;                 // System is healthy, continue execution
    }

    // Increment debounce counter for low voltage detection
    m_batt.cnt.alert++;

    // Stage 2: Critical Low Battery (Shutdown)
    if (m_batt.cnt.alert >= BATT_LOW_SHUTDOWN_THRESHOLD)
    {
        m_batt.cnt.alert = 0;                // Reset counter (optional, depending on logic)

        STATE = STATE_ECO;

        // Turn off LED to save power
        LED1_OFF();
        LED2_OFF();

        vota_printf("\n\n>>> [BATT]   : CRITICAL: ENTERING SHUTDOWN MODE"); 
        return false; 
    }

    // Stage 1: Low Battery Warning (Blink LED)
    else if (m_batt.cnt.alert >= BATT_LOW_WARNING_THRESHOLD)
    {
        if(m_batt.cnt.alert < (BATT_LOW_SHUTDOWN_THRESHOLD - 1))
        {
            // Toggle LED using the counter as a simple clock
            LED1_TOGGLE();
        }
        else
        {
            LED1_OFF();
            LED2_ON();
        }

        vota_printf("\n\n>>> [BATT]   : WARNING BATTERY LOW %d", m_batt.cnt.alert);

        if(m_batt.percent_ref != 0)
        {
            m_batt.percent_ref = 0;
            tx_tag.Data.TAG.Battery = m_batt.percent_ref;

            flag.flash.update = true;
        }

        return false;
    }

    // 5. Keep system running
    return true;
}

/** * @brief  Battery management task. Coordinates measurement, alerts, and filtering.
 * @param  timer_int_ms: The base interval this task is called (e.g., 10ms or 100ms).
 */
void batt_timer_task(uint16_t timer_int_ms)
{
    // Increment tick counter 
    m_batt.cnt.task_update += timer_int_ms;

    // Safety check: Initialize interval if reset or invalid 
    if(m_batt.update_interval == 0) 
    {
        m_batt.update_interval = TIMER_T.BATT.UPDATE_DEFAULT;
    }

    // Execute logic when interval matches
    if (m_batt.cnt.task_update >= m_batt.update_interval)
    {
        m_batt.cnt.task_update = 0;
 
        // Exit if ADC battery reading fails
        if(!batt_read_voltage()){ return; }

        #if (DEVICE == ONTRAK_SIGNAL_RX)

          bool batt_warning = true;

        #elif (DEVICE == VOTA_ECARD)

          bool batt_warning = false;

          if(!flag.state.airplan)
          {
              batt_warning = batt_alert_monitor();
          }

        #endif

        if(!flag.state.airplan)
        {
            // Update monitoring frequency based on battery health
            if(!batt_warning && m_batt.update_interval !=  TIMER_T.BATT.UPDATE_HIGH)
            { 
                // Battery low: increase check frequency
                m_batt.update_interval = TIMER_T.BATT.UPDATE_HIGH;
            }
            else if(batt_warning && m_batt.update_interval != TIMER_T.BATT.UPDATE_DEFAULT)
            {
                // Battery healthy: slow down to save power
                m_batt.update_interval = TIMER_T.BATT.UPDATE_DEFAULT;
            }
        }

        else if(m_batt.update_interval != timer_int_ms)
        {
            m_batt.update_interval = timer_int_ms;
        }

        // Calculate percentage (0-100%)
        m_batt.percent = (float)((m_batt.v_batt - BATT_VOLTAGE_MIN) / (BATT_VOLTAGE_MAX - BATT_VOLTAGE_MIN)) * 100;
        
        if(m_batt.percent > 100)
        {
            m_batt.percent = 100;
        }

        uint8_t batt_pct = m_batt.percent;
        uint8_t batt_ref = m_batt.percent_ref;
        bool batt_changed = hysteresis_filter(&batt_pct, &batt_ref, flag.charge, m_batt.update_interval);
        m_batt.percent = batt_pct;
        m_batt.percent_ref = batt_ref;

        if(batt_changed)
        {
            tx_tag.Data.TAG.Battery = m_batt.percent_ref;
             
            if(m_batt.percent_ref % 5 == 0)
            {
                flag.flash.update = true;
            }
        }

        if(m_batt.percent_ref > 100)
        {
            m_batt.percent_ref = 100;
        }

        if(flag.state.airplan)
        {
               vota_printf("\n>>> [SYSTEM]: BATT: %-3d | BATT_REAL: %-3d | V_PIN: %.3f\n", 
               tx_tag.Data.TAG.Battery, 
               m_batt.percent, 
               m_batt.v_batt);

               vota_printf(">>> [SYSTEM]: HYS_INC: %lu | HYS_DEC: %lu | HYS_HEALTH: %lu\n",
               hys.accumulator_inc, 
               hys.accumulator_dec, 
               hys.accumulator_health_factor);
        }
    }
}

#endif // (DEVICE == VOTA_ECARD)