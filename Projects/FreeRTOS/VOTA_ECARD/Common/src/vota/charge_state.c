#include "define_TRILE.h" 

#if (DEVICE == VOTA_ECARD)

#include "charge_state.h"

/*
======================================================

============= TIMER & STATE MANAGEMENT ===============

======================================================
*/

/** OK
 * @brief Task handler for battery charging status and LED indicators.
 * @details Monitors charging hardware and battery level to manage charge flags 
 */
void charge_timer_task(void)
{
    bool is_plugged = IS_CHARGER_DETECTED();

    if(flag.uart.led)
    {
        return;
    }

    /* --- CASE 1: CHARGER DISCONNECTED --- */
    if (!is_plugged)
    {
        flag.charge = 0;

        if (!flag_rtt.led && !flag.state.identify && !flag.state.fira) 
        { 
            LED2_OFF();
        }

        // Turn off LED1 only if no other high-priority tasks (SOS/Identify/TX/FiRa) are using it
        if (!flag_rtt.led && !flag.state.sos && !flag.state.tx && !flag.state.fira) 
        { 
            LED1_OFF();
        }
    }
    /* --- CASE 2: CHARGER CONNECTED --- */
    else 
    {
        // Sub-case: Battery still charging
        if (m_batt.percent_ref < BATT_FULL) 
        {
            flag.charge = 1;

            if(!flag.state.airplan && !flag.state.sos && !flag.state.tx && !flag.state.fira)
            {
                LED1_ON();  // Charging: RED (Typically LED1)
            }

            if (!flag.state.identify && !flag.state.fira) 
            { 
                LED2_OFF();
            }
        }

        // Sub-case: Battery fully charged
        else 
        {
            flag.charge = 2;  

            if(!flag.state.airplan && !flag.state.identify && !flag.state.fira)
            {
                LED2_ON();  // Full: GREEN (Typically LED2)
            }

            if (!flag.state.sos && !flag.state.identify && !flag.state.tx && !flag.state.fira) 
            { 
                LED1_OFF();
            }
        }
    }
}

/*
======================================================

=================== EVENT HANDLERS ===================

======================================================
*/

/** OK
 * @brief Interrupt handler for charger pin transitions.
 * @details Triggered on charging status changes (plugged/unplugged). 
 * Updates system flags and wakes the device from power-saving mode if necessary.
 */
void charger_pin_interrupt_handler(nrf_drv_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{
    // Refresh charging flags and LED status instantly on transition
    charge_timer_task();

    // If the device is in power-saving mode and a charger is detected, 
    // restore full operational capacity.
    if(flag.mode.eco && IS_CHARGER_DETECTED())
    {
        printf_TRILE("\n\n========== OUT POWER_SAVE_MODE ==========\n\n");

        wakeup_timer_stop();
        wakeup_timer_set(TIMER_INT.DEFAULT);

        STATE = STATE_DEFAULT;
        flag.mode.eco = false;

        m_batt.percent_ref = 1;
        tx_tag.Data.TAG.Battery = m_batt.percent_ref;
        vota_main_task_wake();
    } 
}

/*
======================================================
============== INITIALIZATION FUNCTIONS ==============
======================================================
*/

/** OK
 * @brief Initializes the GPIO hardware interrupt for charger detection.
 * @details Configures the charge pin based on hardware definitions (STAT, 5V, or Buzzer)
 * to monitor charging status transitions in real-time.
 */
void charger_pin_init(void)
{
    // Initialize the GPIOTE driver
    // Ensure the driver is initialized once before configuration
    while(!nrf_drv_gpiote_is_init())
    {
        nrf_drv_gpiote_init();     
    }

    /* Hardware-Specific Pin Configuration */
    #if defined(DEFINE_CHARGE_PIN_STAT)
        // IC Charge STAT Pin: High-to-Low transition indicates charging active
        nrf_drv_gpiote_in_config_t charger_config = GPIOTE_CONFIG_IN_SENSE_HITOLO(true);
        charger_config.pull = NRF_GPIO_PIN_PULLUP;
    #elif defined(DEFINE_CHARGE_PIN_5V)
        // Direct 5V Detection: Monitor both insertion and removal (Any change)
        nrf_drv_gpiote_in_config_t charger_config = GPIOTE_CONFIG_IN_SENSE_TOGGLE(true);
    #elif defined(DEFINE_CHARGE_PIN_BUZZER)
        // Specialized Buzzer logic: Detects charging via a shared/related signal
        nrf_drv_gpiote_in_config_t charger_config = GPIOTE_CONFIG_IN_SENSE_HITOLO(true);
        charger_config.pull = NRF_GPIO_PIN_PULLUP;
    #endif

    // Attempt to register the handler; retry and log error on failure
    while(nrf_drv_gpiote_in_init(DETECT_CHARGER_PIN, &charger_config, charger_pin_interrupt_handler) != NRF_SUCCESS)
    {
      printf_TRILE(">>> [CHARGE]: INTERRUPT CONFIG ERROR <<<\n");
      nrf_delay_ms(1000);
    }

    // Activate the interrupt event to start listening for hardware transitions
    nrf_drv_gpiote_in_event_enable(DETECT_CHARGER_PIN, true);

    printf_TRILE(">>> [CHARGE]: INTERRUPT INIT SUCCESSFULL <<<\n");
}

#endif // (DEVICE == VOTA_ECARD)