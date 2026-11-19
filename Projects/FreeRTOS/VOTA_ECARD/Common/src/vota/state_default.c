#include "state_machine.h"

static uint16_t interval_send_tag = 0; 

static uint16_t cnt_minute     = 0;
static uint32_t cnt_sleep_mode = 0;

static uint32_t last_tick    = 0;
static uint32_t current_tick = 0;
static bool s_sleep_logged   = false;
static volatile bool s_default_uwb_tx_due = false;

void default_state_clear_pending_tx(void)
{
    s_default_uwb_tx_due = false;
}

static void sys_transmit_terminal_alert()
{
    is_delaying_stop = ((flag.state.airplan || flag.state.off_uwb || flag.mode.eco || (!FLASH_T.SETTING.CHARGE_TX && flag.charge != 0)) && (time_out_stop_uwb < DELAY_STOP_UWB_MS));

    if(flag.state.airplan || flag.state.off_uwb || flag.mode.eco || (!FLASH_T.SETTING.CHARGE_TX && flag.charge != 0))
    {
        if(time_out_stop_uwb < DELAY_STOP_UWB_MS) { time_out_stop_uwb += TIMER_INT.REF; }
    }
    else 
    {
      time_out_stop_uwb = 0;
    }
}

/** OK
 * @brief  Core execution loop for the Default system state.
 * @details Manages UART/Flash tasks, updates UWB configurations, 
 * handles high-priority SOS/Power-save events, and enters 
 * Low Power mode (WFI) when idle.
 */
void handle_DefaultState_Loop()
{
    // --- Phase 1: Background System Tasks ---
    flash_loop_task();   // Handle pending Flash write/read operations
    uwb_config_update(); // Synchronize UWB hardware with current software settings

    #if (DEVICE == VOTA_ECARD)
    /* Execute scheduled UL-TDoA TX from vota_main_task (single owner of UWB SPI bus). */
    if (s_default_uwb_tx_due)
    {
        s_default_uwb_tx_due = false;

        if (vota_uwb_ensure_awake())
        {
            dwt_restoreconfig(1);
            dwt_configuretxrf((UWB_CONFIG_T.chan == 5) ? &txconfig_options : &txconfig_options_ch9);

            current_tick = app_timer_cnt_get();
            uint32_t time_ms = 0;

            if (last_tick != 0)
            {
                time_ms = (uint32_t)(((current_tick - last_tick) * 1000.0f) / 32768.0f);
            }

            last_tick = current_tick;

            send_tx_tag_msg(time_ms);

            if (flag.state.tx)
            {
                LED1_TOGGLE();
            }

            dwt_entersleep(DWT_DW_IDLE);
            printf_TRILE("==> [DW_IC]: ENTER SLEEP MODE\n");
        }
        else
        {
            printf_TRILE(">>> [DW_IC]: WAKE_UP FAIL\n");
            interval_send_tag = TIMER_SEND_TAG(timer_send_tag);
        }
    }
    #endif

    // --- Phase 2: High-Priority Event Handling ---
    // Process Emergency SOS signaling if active
    if(flag.state.sos)
    {
        #if (DEVICE == VOTA_ECARD)

            handle_sos();

        #endif
    }

    // --- Phase 3: Power Management ---
    // Final check: If no tasks are pending (including SOS), enter sleep mode.

    #if (DEVICE == ONTRAK_SIGNAL_RX)

      //HELLO

    #elif (DEVICE == VOTA_ECARD)

        bool is_sleep_allowed = (!flag.state.sos &&                        // No emergency SOS active
                                (flag.charge == 0 || flag.state.airplan)); // Only sleep if not charging OR in Airplane mode

        if(is_sleep_allowed)
        {
            if(!flag.ble.scan.evt && !s_sleep_logged)
            {
                printf_TRILE("==> [nRF52]: ENTER SLEEP MODE\n");
                s_sleep_logged = true;
            }
        }
        else
        {
            s_sleep_logged = false;
        }

    #endif
}

void handle_DefaultState_Timer()
{
    s_sleep_logged = false;
    if(flag.ble.scan.evt) { flag.ble.scan.evt = false;}

    sys_transmit_terminal_alert();

    // Early exit: Skip periodic timer tasks to conserve energy in Power Save mode/Airplan Mode
    if((flag.state.airplan || flag.mode.eco) && !is_delaying_stop)
    {
        if(flag.mode.eco) { printf_TRILE("\n\n------ SYSTEM PARAMETER_ECO_MODE ------"); } 
        else              { printf_TRILE("\n\n------ SYSTEM_PARAMETER_AIRPLAN_MODE ------"); }

        LED1_OFF();
        LED2_OFF();

        #if (DEVICE == ONTRAK_SIGNAL_RX)

            // HELLO

        #elif (DEVICE == VOTA_ECARD)

            if(flag.state.airplan)
            {
                batt_timer_task(TIMER_INT.REF);
                handle_button_airplan(TIMER_INT.REF);
            }

        #endif

        #if (DEVICE == ONTRAK_SIGNAL_RX)
            // Return to sleep DW3000
            dwt_entersleep(DWT_DW_IDLE);
            printf_TRILE("\n==> [DW_IC]: ENTER_SLEEP_MODE\n");
        #endif

        printf_TRILE("----------------------------------------------\n");

        return;
    }

    #if (DEVICE == ONTRAK_SIGNAL_RX)

        // Preserve the receiver's existing periodic wake behavior.
        if (vota_uwb_ensure_awake())
        {
            dwt_restoreconfig(1);
        }
        else
        {
            printf_TRILE(">>> [DW_IC]: WAKE_UP FAIL\n");
            return;
        }

    #endif

    printf_TRILE("\n\n------ SYSTEM PARAMETER STATE: %s ------\n", state_beacon_name[STATE]);

    if(!flag.state.airplan || is_delaying_stop)
    { 
        printf_TRILE("\n>>> [SYSTEM]: ID_TAG: %-10lu | ID_MAC: ", tx_tag.Src);
        for (int i = 0; i < 5; i++) 
        {
            printf_TRILE("%02X", ID_MAC_FRAME[i]);
        }
        printf_TRILE(" | FIRMWARE_VERSION: %d", FIRMWARE_VERSION);

        printf_TRILE("\n>>> [SYSTEM]: SLEEP_SET: %-7s | CHARGE_TX: %-3s     | CHARGE: %s", 
                     FLASH_T.SETTING.SLEEP ? "ENABLE" : "DISABLE",
                     FLASH_T.SETTING.CHARGE_TX ? "ON" : "OFF",
                     (flag.charge != 0) ? "ON" : "OFF");

       #if (DEVICE == VOTA_ECARD)

           printf_TRILE("\n>>> [SYSTEM]: BATT: %-3d          | BATT_REAL: %-3d     | V_PIN: %.3f | HYS_INC: %lu | HYS_DEC: %lu | HYS_HEALTH: %lu\n", 
           tx_tag.Data.TAG.Battery, 
           m_batt.percent, 
           m_batt.v_batt, 
           hys.accumulator_inc, 
           hys.accumulator_dec, 
           hys.accumulator_health_factor);

       #endif

        if(DBG.CONFIG_UWB)
        {
            debug_print_config_timer(&UWB_CONFIG_T);
        }

        if(DBG.CONFIG_TIMER)
        {
            printf_TRILE("\n\n>>> [TIMER] : .SEND_TAG.MOTION: %d  | .STAND:  %d     | .SL_M1:   %d | .SL_M2: %d | .SL_M3: %d", TIMER_T.SEND_TAG.MOTION , TIMER_T.SEND_TAG.STAND, TIMER_T.SEND_TAG.SLEEP_MODE_1, TIMER_T.SEND_TAG.SLEEP_MODE_2, TIMER_T.SEND_TAG.SLEEP_MODE_3);
            printf_TRILE(  "\n>>> [TIMER] : .SLEEP.MODE_1:    %d    | .MODE_2: %d       | .MODE_3:  %d", TIMER_T.SLEEP.MODE_1, TIMER_T.SLEEP.MODE_2, TIMER_T.SLEEP.MODE_3);
            printf_TRILE(  "\n>>> [TIMER] : .BATT.UP_DEF:     %d | .BATT.UP_HI: %d | .BATT.IN: %d    | .BATT.DE: %d", TIMER_T.BATT.UPDATE_DEFAULT, TIMER_T.BATT.UPDATE_HIGH, TIMER_T.BATT.INCREASE, TIMER_T.BATT.DECREASE);
            printf_TRILE("\n\n>>> [TIMER] : .SLEEP_MODE:      %d    | .CNT_SLEEP: %d  | .TIMER_SEND_TAG: %d", cnt_sleep_mode, cnt_minute, timer_send_tag);
        }
    }

    #if (DEVICE == VOTA_ECARD)

        handle_button_airplan(TIMER_INT.REF);

        if(!flag.state.airplan)
        { 
            charge_timer_task();
            lis2_timer_task(TIMER_INT.REF); 
            batt_timer_task(TIMER_INT.REF);
        }

    #endif

   
    bool is_not_blocked  = (!flag.state.airplan || is_delaying_stop);
    bool is_can_transmit = ((!flag.state.off_uwb && (FLASH_T.SETTING.CHARGE_TX || flag.charge == 0)) || 
                            flag.state.sos || flag.state.tx || is_delaying_stop);

    if(is_not_blocked)
    {  
        interval_send_tag += TIMER_INT.REF;

        if(interval_send_tag >= (TIMER_SEND_TAG(timer_send_tag)))
        {
            interval_send_tag = 0;            

            if(is_can_transmit) 
            {
                #if (DEVICE == VOTA_ECARD)

                    /* Defer UWB wake + TX + sleep to vota_main_task to prevent SPI races with Tmr Svc. */
                    s_default_uwb_tx_due = true;

                #else

                    current_tick = app_timer_cnt_get();
                    uint32_t time_ms = 0;

                    if(last_tick != 0) 
                    {
                        time_ms = (uint32_t)((current_tick - last_tick) * 1000.0f) / 32768.0f;
                    }

                    last_tick = current_tick;

                    send_tx_tag_msg(time_ms); // Send the data packet

                    if(flag.state.tx)
                    {
                        LED1_TOGGLE();
                        LED2_OFF();
                    }

                #endif
            }

            else
            {
                printf_TRILE("\n"); 
            }

            if(flag.state.identify)
            {
                LED2_TOGGLE();
            }
        }
        else
        {
            printf_TRILE("\n"); 
        }
    } 

    printf_TRILE("\n----------------------------------------------\n");

    if(!flag.motion && !flag.state.sos && !flag.state.tx && !flag.state.airplan && !flag.state.identify && timer_send_tag != 1 && FLASH_T.SETTING.SLEEP)
    {
        if(timer_send_tag != 4)
        {
            cnt_minute += TIMER_INT.REF;
        }

        if(cnt_minute >= (TIMER_MINUTE_CHECK * 60000))
        {
            cnt_minute = 0;
            cnt_sleep_mode++;

            if(cnt_sleep_mode >= TIMER_T.SLEEP.MODE_1 && cnt_sleep_mode < TIMER_T.SLEEP.MODE_2)
            {
                timer_send_tag  = 2;         
            }
            else if(cnt_sleep_mode >= TIMER_T.SLEEP.MODE_2 && cnt_sleep_mode < TIMER_T.SLEEP.MODE_3)
            {
                timer_send_tag  = 3; 
            }
            else if(cnt_sleep_mode >= TIMER_T.SLEEP.MODE_3)
            {
                timer_send_tag  = 4; 
            }
        }
    }
    else
    {
        cnt_minute      = 0;
        cnt_sleep_mode  = 0;
    }

    #if (DEVICE == ONTRAK_SIGNAL_RX)
        // Return to sleep DW3000
        dwt_entersleep(DWT_DW_IDLE);
        printf_TRILE("==> [DW_IC]: ENTER SLEEP MODE\n");
    #endif
}