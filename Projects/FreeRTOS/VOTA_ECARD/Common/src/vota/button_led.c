#include "button_led.h"

button_t m_btn = 
{
    .sos = 
    {
        .active_tick   = 0, /* Timestamp for total SOS duration tracking (10s) */
        .interval_tick = 0, /* Timestamp for LED blink interval timing (100ms) */
    },

    .airplan = 
    {
        .cnt_enter     = 0, /* Counter for entering Airplane Mode (Long press duration) */
        .cnt_exit      = 0, /* Counter for exiting Airplane Mode (Long press duration) */
    },

    .press             = false,
};

/*
======================================================

=================== EVENT HANDLERS ===================

======================================================
*/

/** OK
 * @brief Main button event dispatcher.
 * @details Handles system state transitions based on button interaction. 
 */
void button_event_handler(nrf_drv_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{
    // Skip processing if the device is in power-saving mode
    if(flag.mode.eco)                { return; }

    /* --- BUTTON PRESSED EVENT --- */
    if(BUTTON_STATE())
    {  
        m_btn.press = true;

        if(flag.ble.request.cmd != 0xFF) 
        {
            // Stop send request
            beacon_request_time_out = 0; 
            flag.ble.request.cmd    = 0xFF;
        }

        if(flag.ble.ack)
        {
            // Stop send request
            packet_ble_ack = 2000; 
        }
     
        #if (DEVICE == VOTA_ECARD) 
            // Wake up system timer for faster response during Airplane Mode
            if(flag.state.airplan)
            {
                printf_TRILE("\n");
                wakeup_timer_set(TIMER_INT.DEFAULT);
                return;
            }

            // If system is busy (TX/TWR/Identify): Reset special tasks to default state 
            if(flag.state.identify || flag.state.tx || flag.state.off_uwb)
            {
                STATE = STATE_DEFAULT;
                m_btn.press = false; 
            }
            else if(!flag.state.sos)
            {
                /* Trigger SOS if system is on SOS-ready */
                if(!IS_CHARGER_DETECTED()) 
                { 
                    STATE = STATE_SOS;
                }
            }

        #elif (DEVICE == ONTRAK_SIGNAL_RX)

          if(STATE == STATE_TX)
          {
              STATE = STATE_RX;
          }

          else
          {
              STATE = STATE_TX;
          }


        #endif
    }

    /* --- BUTTON RELEASED EVENT --- */
    else 
    {
        #if (DEVICE == VOTA_ECARD) 
            m_btn.airplan.cnt_enter = 0;
            m_btn.airplan.cnt_exit  = 0;

            /* Power Saving: Switch back to long interval when not interacting */
            if(flag.state.airplan && TIMER_INT.REF != TIMER_INT.POWER_SAVE)
            {
                printf_TRILE("\n");
                wakeup_timer_set(TIMER_INT.POWER_SAVE);
            }

            /* Fallback SOS trigger on release (Safe-guard for quick clicks) */
            else if(!flag.state.airplan && IS_CHARGER_DETECTED() && STATE != STATE_SOS && m_btn.press)
            {
                STATE = STATE_SOS;
            }
        #endif

        m_btn.press = false;
    }

    vota_main_task_wake();
}

/*
======================================================

============== INITIALIZATION FUNCTIONS ==============

======================================================
*/

/** OK
 * @brief Initialize GPIO pins for LED signals and DW3000 control.
 * Sets LED pins as outputs and ensures DW3000 starts in a controlled state.
 **/
void led_init(void)
{
    // Configure LED pins as output
    nrf_gpio_cfg_output(LED_01_PIN);
    nrf_gpio_cfg_output(LED_02_PIN);

    // Turn both LEDs off at startup
    LED1_OFF();
    LED2_OFF();

    // Set P0.29 as output and hold LOW to allow DW3000 to enter sleep later
    nrf_gpio_cfg_output(WAKEUP_PIN);
    nrf_gpio_pin_clear(WAKEUP_PIN); 
}

/** OK
 * @brief Initialize Button GPIO with Interrupt (GPIOTE).
 * Configures the button pin with an internal pull-up and enables event-driven interrupts.
 **/
void button_init(void)
{
    // Initialize the GPIOTE driver
    // Ensure the driver is initialized once before configuration
    while(!nrf_drv_gpiote_is_init())
    {
        nrf_drv_gpiote_init();
    }

    // Use PULLUP to avoid floating signals and TOGGLE to detect both press and release
    nrf_drv_gpiote_in_config_t button_config = GPIOTE_CONFIG_IN_SENSE_TOGGLE(true);
    button_config.pull = NRF_GPIO_PIN_PULLUP; 

    // Initialize the input event for the button pin
    TRILE_CHECK_ERROR(nrf_drv_gpiote_in_init(BUTTON_PIN, &button_config, button_event_handler), "[BUTTON]: INTERRUPT CONFIG", 1, 1);

    // Enable the interrupt event for the button pin
    nrf_drv_gpiote_in_event_enable(BUTTON_PIN, true);
}