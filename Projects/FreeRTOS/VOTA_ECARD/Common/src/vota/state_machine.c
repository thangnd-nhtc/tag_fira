#include "state_machine.h"

bool is_delaying_stop      = false;
uint16_t time_out_stop_uwb = 0;

/*************************************************

============ SEND ACK WHEN RECEIVE BLE ===========

*************************************************/

/** OK
 * @brief Manages the BLE Acknowledgment (ACK) state timing and transitions.
 * * This function handles the start and end of the ACK sending phase. 
 * It disables scanning during transmission and uses a counter based on 
 * a timer interval to determine when to return to the IDLE state.
 */
static void handle_ack_loop() 
{
    // Case 0: Initial entry into the ACK state
    if(packet_ble_ack == 0)
    {
        #ifdef DEBUG_BLE_SEND
            vota_printf("\n\n=================== START SEND ACK_BLE ===================\n");
        #endif

        // Disable BLE scanning to prioritize ACK transmission
        ble_scan_control(0);

        // Set the wakeup timer to the specific ACK interval
        wakeup_timer_set(TIMER_INT.ACK_BLE);
        vota_printf("\n");

        // Increment counter to signify the process has started
        packet_ble_ack += TIMER_INT.REF;
    }

    else if(TIMER_INT.REF != TIMER_INT.ACK_BLE)
    {
        wakeup_timer_set(TIMER_INT.ACK_BLE);
    }

    // Case 1: Check if the total ACK duration has elapsed (150ms = 15x 3-ch bursts for fast FiRa DHCP!)
    uint16_t ack_target_ms = beacon_rx_is_waiting_fira_offer() ? 150U : 1000U;
    if(packet_ble_ack >= ack_target_ms)
    {
        // Reset the ACK packet counter for the next session
        packet_ble_ack = 0;

        if(flag.base_satelite) { flag.base_satelite = false; }

        // Open high-duty-cycle scan (80%) immediately if waiting for FiRa DHCP Offer, else restore scan
        if (beacon_rx_is_waiting_fira_offer())
        {
            scan_ble_request_init();
        }
        else
        {
            ble_scan_control(1);
        }

        // Revert the wakeup timer to the standard IDLE interval
        wakeup_timer_set(TIMER_INT.DEFAULT);

        #ifdef DEBUG_BLE_SEND
            vota_printf("===================== STOP SEND ACK_BLE ====================\n");
        #endif

        // Update system flags to exit ACK state and trigger a timer update
        flag.ble.ack = false;

        if(flag.ble.ota)
        {
            #ifdef DEBUG_BLE_REV
                vota_printf("\n\n>>> [BEACON_OTA]: PREPARING TO ENTER BOOTLOADER (DFU)...\n");
            #endif

            // 1. Terminate ongoing BLE activities to prevent radio conflicts during reset
            ble_ready_for_ota();

            // 2. Set the DFU magic flag in the General Purpose Retention Register (GPREGRET).
            // The Bootloader will check this value upon reboot to decide whether to stay in DFU mode.
            VOTA_CHECK_ERROR(sd_power_gpregret_set(0, GPREGRET_DFU_MAGIC), "[BEACON_OTA]: SD_POWER_GPREGRET_SET", 1, 1);

            #ifdef DEBUG_BLE_REV
                vota_printf("\n>>> [BEACON_OTA]: SYSTEM_RESET_NOW!");
                nrf_delay_ms(100); // Small delay to allow log flushing before reset
            #endif

            // 3. Perform a software system reset via the SoftDevice API
            sd_nvic_SystemReset();
        }

        // Reset emergency
        if(STATE == STATE_RESET)
        {
            sd_nvic_SystemReset();
        }
    }
}

/** OK
 * @brief Timer interrupt handler for managing BLE Acknowledgment (ACK) transmissions.
 * * This function is triggered by the wakeup timer during an ACK sequence. 
 * It increments the packet counter, logs debug information if enabled, 
 * and triggers the physical transmission of the ACK frame.
 */
static void handle_ack_timer() 
{
    // Increment the sequence counter for the current ACK session
    packet_ble_ack += TIMER_INT.REF;

    // Execute the function to construct and transmit the BLE ACK frame
    beacon_tx_frame_ack();

    //#if DEBUG_BLE_SEND
        vota_printf(">>> [TIMER] INTERRUPT: BLE ACK %d\n", packet_ble_ack); 
    //#endif
}

/*************************************************

============== UPDATE STATE MACHINE ==============

*************************************************/

/** 
 * @brief Handles state transition logic for the main system loop.
 * * This function monitors changes in the global system state. When a state change 
 * is detected (STATE != REF_STATE), it executes one-time initialization tasks 
 * specific to the new state, updates the reference state, and synchronizes 
 * system flags.
 */
static void update_State_Loop()
{
    // Check if a state transition has been requested
    if(REF_STATE != STATE)
    {
        // Clear all state flags before transition
        time_out_stop_uwb = 0;

        flag.state.tx       = false;
        flag.state.twr      = false;
        flag.state.fira     = false;
        flag.state.sos      = false;
        flag.state.off_uwb  = false; 
        flag.state.identify = false;

        // Handle transition from Airplane State to another state (Exit sequence)
        if(STATE != STATE_AIRPLAN && REF_STATE == STATE_AIRPLAN) 
        {
            LED1_ON();LED2_ON(); nrf_delay_ms(2000); LED1_OFF(); LED2_OFF();

            vota_printf("\n\n========== OUT AIRPLAN MODE ==========\n");

            flag.charge = 0;
            flag.state.airplan  = false;

            vota_printf(   "==================================\n");
        }

        // Exit sequence for SOS: Reset button status and turn off LED
        else if(STATE != STATE_SOS && REF_STATE == STATE_SOS) 
        {
            tx_tag.Data.TAG.Button = 0; 
            LED1_OFF();
        }

        // Exit sequence for legacy TWR: Stop RX and put DW IC back to sleep
        else if(STATE != STATE_TWR && REF_STATE == STATE_TWR)
        {
            dwt_forcetrxoff();
            dwt_entersleep(DWT_DW_IDLE);
        }

        // Exit sequence for FiRa 2.0 3D AoA: Stop FiRa session and restore raw UL-TDoA mode
        else if(STATE != STATE_FIRA && REF_STATE == STATE_FIRA)
        {
            extern void vota_fira_twr_exit(void);
            vota_fira_twr_exit();
        }

        switch (STATE) 
        {
            case STATE_TX:       
            { 
                flag.state.tx  = true;
                timer_send_tag = 1;

                #if (DEVICE == ONTRAK_SIGNAL_RX)

                  vota_printf("\n\n========== ENTER TX MODE ==========\n\n");
                  LED2_OFF();
                  ble_scan_control(1);

                #elif (DEVICE == VOTA_ECARD)

                  // HELLO

                #endif
             
                break; 
            }

            case STATE_OFF_UWB:  
            { 
                timer_send_tag = 1;
                time_out_stop_uwb = 0;
                
                flag.state.off_uwb = true; 
                break; 
            }

            case STATE_SOS:      
            { 
                flag.state.sos = true; 

                timer_send_tag         = 1; // Force immediate data transmission (Minimize latency)
                tx_tag.Data.TAG.Button = 1; // Mark the SOS button bit in the TX payload

                /* Setting these to 0 forces the handle_sos() function to re-initialize 
                   them with current timestamps on the next loop iteration. */
                m_btn.sos.active_tick   = 0;
                m_btn.sos.interval_tick = 0;

                // Turn on LED immediately for user reassurance;
                LED1_ON(); 

                break; 
            }

            case STATE_IDENTIFY: 
            { 
                flag.state.identify = true; 
                timer_send_tag = 1;

                break; 
            }

            case STATE_RESET:      
            { 
                sd_nvic_SystemReset();
                break; 
            }

            case STATE_AIRPLAN:    
            {   
                time_out_stop_uwb = 0;
                timer_send_tag = 1;

                flag.state.airplan  = true;

                LED1_ON();LED2_ON();
                nrf_delay_ms(2000);

                LED1_OFF();
                LED2_OFF();

                break; 
            }

            case STATE_ECO:    
            {   
                time_out_stop_uwb = 0;
                timer_send_tag = 1;

                flag.mode.eco = true; // Enable eco mode

                LED1_OFF();
                LED2_OFF();

                break; 
            }

            #if (DEVICE == ONTRAK_SIGNAL_RX)

                case STATE_RX:    
                {  
                    vota_printf("\n\n========== ENTER RX MODE ==========\n\n");
                    LED1_OFF();
                    LED2_ON();

                    memset(id_tag_os, 0, sizeof(id_tag_os));

                    // Revert to the standard Idle wakeup interval
                    if(TIMER_INT.REF != TIMER_INT.DEFAULT)
                    {
                        wakeup_timer_set(TIMER_INT.DEFAULT);
                    }

                    break; 
                }

                case STATE_TWR_INI:    
                {
                    vota_printf("\n\n========== ENTER TWR_INI MODE ==========\n\n");
                    LED1_ON();
                    LED2_ON();

                    flag.twr_ini = false;

                    if(TIMER_INT.REF != TIMER_INT.REQUEST)
                    {
                        wakeup_timer_set(TIMER_INT.REQUEST);
                    }

                    break; 
                }

                case STATE_TWR:      
                { 
                    flag.state.twr = true;
                    time_out_twr = 0;

                    LED1_ON();
                    LED2_ON();

                    break; 
                }

            #elif (DEVICE == VOTA_ECARD)

                case STATE_TWR:      
                { 
                    default_state_clear_pending_tx();
                    flag.state.twr = true;
                    time_out_twr = 0;

                    break; 
                }

                case STATE_FIRA:
                {
                    default_state_clear_pending_tx();
                    fira_state_reset_retries();
                    flag.state.fira = true;
                    time_out_fira = 0;

                    break;
                }

            #endif

            default: { break; }  
        }

        REF_STATE = STATE;
    }
}


/***********************************************

============== STATE MACHINE LOOP ==============

************************************************/

/** 
 * @brief Main execution loop for the system state machine.
 * * This function orchestrates the application's behavior by feeding the watchdog,
 * checking for state transitions, and prioritizing BLE ACK/Request operations
 * over standard UWB tasks.
 */
void handle_State_Loop()
{
    // Reset the Watchdog Timer to prevent system reboot
    wdt_loop_feed();

    /* --- PRIORITY 1: BLE ACKNOWLEDGMENT --- */
    // If the system is in ACK mode, prioritize this over all other logic
    if(flag.ble.ack)
    {
       handle_ack_loop();
    }

    /* --- PRIORITY 2: BLE COMMAND REQUEST --- */
    // Handle specific requests from BLE if the command is valid (not 0xFF)
    else if(flag.ble.request.cmd != 0xFF)
    {
        // Re-initialize BLE scanning to Request parameters if not already set
        // Adjust the system heartbeat/wakeup timer for Request mode
        if(flag.ble.scan.state != SCAN_REQUEST || TIMER_INT.REF != TIMER_INT.REQUEST)
        {
            scan_ble_request_init();
            wakeup_timer_set(TIMER_INT.REQUEST);
        }
    }

    /* --- PRIORITY 3: DEFAULT OPERATION --- */
    // Return to default behavior when no active BLE requests are pending
    else
    {
        // Check if the global state (STATE) has changed and perform one-time setups
        update_State_Loop();

        if(((REF_STATE == STATE_AIRPLAN || REF_STATE == STATE_ECO) && time_out_stop_uwb >= DELAY_STOP_UWB_MS))
        {
            // Revert to the standard Idle wakeup interval
            if(TIMER_INT.REF != TIMER_INT.POWER_SAVE && !m_btn.press)
            {
                if(REF_STATE == STATE_ECO)
                {
                    vota_printf("\n\n====================================\n");
                    vota_printf(  "\n========== ENTER ECO MODE ==========");
                    vota_printf("\n\n====================================\n");                  
                }
                else
                {
                    vota_printf("\n\n========================================\n");
                    vota_printf(  "\n========== ENTER AIRPLAN MODE ==========");
                    vota_printf("\n\n========================================\n");
                }

                wakeup_timer_set(TIMER_INT.POWER_SAVE);
            }
        }

        else 
        {
            // Keep high-duty-cycle BLE scan (400ms/500ms = 80%) while waiting for FiRa DHCP Offer,
            // then automatically restore low-power default scan (100ms/500ms = 20%)!
            if (beacon_rx_is_waiting_fira_offer())
            {
                if (flag.ble.scan.state != SCAN_REQUEST)
                {
                    scan_ble_request_init();
                }
            }
            else if (REF_STATE == STATE_FIRA)
            {
                if (flag.ble.scan.state != SCAN_FIRA)
                {
                    scan_ble_fira_init();
                }
            }
            else if (flag.ble.scan.state != SCAN_DEFAULT)
            {
                scan_ble_default_init();
            }

            // Revert to the standard Idle wakeup interval
            if(TIMER_INT.REF != TIMER_INT.DEFAULT)
            {
                wakeup_timer_set(TIMER_INT.DEFAULT);
            }
        }

        if(REF_STATE == STATE_TWR)
        {
            handle_TwrState();
        }

        #if (DEVICE == ONTRAK_SIGNAL_RX)

            else if(REF_STATE == STATE_TWR_INI)
            {    
                handle_TwrState_Ini();
            }

            else if(REF_STATE == STATE_RX)
            {
                os_rx_handle();
            }

        #elif (DEVICE == VOTA_ECARD)

            else if(REF_STATE == STATE_FIRA)
            {
                handle_FiraState();
            }

        #endif


        else 
        {
            handle_DefaultState_Loop();
        }
    }
}


/************************************************

============== STATE MACHINE TIMER ==============

************************************************/

/** 
 * @brief System timer interrupt handler for periodic task execution.
 * * This function manages time-critical operations including watchdog feeding,
 * BLE ACK pulse generation, BLE request timeouts/retransmissions, and 
 * state-specific timer logic (TWR or Default).
 */
void handle_State_Timer()
{
    // Feed the hardware watchdog timer within the interrupt context
    wdt_timer_feed();

    /* --- PRIORITY 1: ACTIVE BLE ACKNOWLEDGMENT --- */
    if(flag.ble.ack)
    {
        // Process scheduled ACK packet transmissions
        handle_ack_timer();
    }

    /* --- PRIORITY 2: PENDING BLE COMMAND REQUEST --- */
    // Execute if a command is pending and the timer interval is synchronized
    else if(flag.ble.request.cmd != 0xFF)
    {
        // Increment the timeout counter
        beacon_request_time_out++;

        // Check if the request has timed out (Threshold: 30,000ms / Interval)
        if(beacon_request_time_out >= 15000/TIMER_INT.REF) 
        { 
            vota_printf("\n\n===================== [BEACON_REQUEST]: TIME_OUT_WAIT_ACK =====================");

            // Reset counter and clear the pending command to return to IDLE
            beacon_request_time_out = 0; 
            flag.ble.request.cmd    = 0xFF; 
        }

        // Retransmit the specific BLE request frame
        beacon_tx_request(flag.ble.request.cmd);
    }

    /* --- PRIORITY 3: NORMAL OPERATION (DEFAULT/TWR) --- */
    else
    {
        if(REF_STATE == STATE_TWR)
        {
            handle_TwrState_Timer();
        }

        #if (DEVICE == ONTRAK_SIGNAL_RX)

            else if(REF_STATE == STATE_RX)
            {
                if(cnt_blink_rx >= 3000)
                {
                    LED2_ON();
                }
                else 
                {
                    cnt_blink_rx += TIMER_INT.REF;
                    LED2_TOGGLE();
                    LED1_OFF();
                }
            }

            else if(REF_STATE == STATE_TWR_INI)
            {
                if(!flag.twr_ini) {beacon_tx_frame_twr();}
            }

            else if(REF_STATE == STATE_TX)
            {                
                handle_DefaultState_Timer();
            }

        #elif (DEVICE == VOTA_ECARD)
            else if(REF_STATE == STATE_FIRA)
            {
                handle_FiraState_Timer();
            }
            else 
            {
                handle_DefaultState_Timer();
            }
        #endif
    }
}
