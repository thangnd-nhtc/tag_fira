#include "uwb_config.h"

static void uwb_config_init_internal(bool enter_sleep)
{
    /* Configure SPI rate, DW3000 supports up to 38 MHz */
    port_set_dw_ic_spi_fastrate();

    /* Reset and initialize DW chip. */
    reset_DWIC(); 

    nrf_delay_ms(2); // Time needed for DW3000 to start up (transition from INIT_RC to IDLE_RC, or could wait for SPIRDY event)

    /* Probe for the correct device driver via qplatform. */
    extern void vota_uwb_raw_init(void);
    vota_uwb_raw_init();

    /* Need to make sure DW IC is in IDLE_RC before proceeding (bounded to prevent WDT hang). */
    bool dw_ready = false;
    for (int retry = 0; retry < 6; retry++)
    {
        if (dwt_checkidlerc() || vota_uwb_ensure_awake())
        {
            dw_ready = true;
            break;
        }
        printf_TRILE(">>> [DW_IC] WAKEUP ERROR (%d) <<<\n", retry + 1);
        if (retry == 2)
        {
            reset_DWIC();
        }
        else
        {
            extern void vota_uwb_wakeup_pin(void);
            vota_uwb_wakeup_pin();
        }
        nrf_delay_ms(5);
    }
    if (!dw_ready)
    {
        printf_TRILE(">>> [DW_IC] WAKEUP ABORT <<<\n");
        return;
    }

    printf_TRILE(">>> [DW_IC] WAKEUP SUCCESSFUL <<<\n");

    dwt_map_config(&UWB_CONFIG_T, &UWB_CONFIG_HEX_T, HEX_TO_CONFIG);
    //debug_print_config(&UWB_CONFIG_T);

    /* Init DW IC */
    TRILE_CHECK_ERROR(dwt_initialise(DWT_DW_INIT), "[DW_IC] INIT", DEBUG_ON, NEWLINE);

    /* Configure DW IC. See NOTE 10 below. */
    /* if the dwt_configure returns DWT_ERROR either the PLL or RX calibration has failed the host should reset the device */
    TRILE_CHECK_ERROR(dwt_configure(&UWB_CONFIG_T), "[DW_IC] CONFIG", 1, 0);

    #if (DEVICE == ONTRAK_SIGNAL_RX)
        dwt_configureframefilter(DWT_FF_DISABLE, DWT_FF_DISABLE);
        dwt_configciadiag(1);
    #endif

    /* Configure the TX spectrum parameters (power, PG delay and PG count) */
    dwt_configuretxrf((UWB_CONFIG_T.chan == 5) ? &txconfig_options : &txconfig_options_ch9);

    // Make sure saveconfig is called (it is implicitly invoked in dwt_configure)

    /* Apply default antenna delay value. See NOTE 2 below. */
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);

    /* Set expected response's delay and timeout. See NOTE 1 and 5 below.
     * As this example only handles one incoming frame with always the same delay and timeout, those values can be set here once for all. */
    dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
    dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);

    /* Next can enable TX/RX states output on GPIOs 5 and 6 to help debug, and also TX/RX LEDs
     * Note, in real low power applications the LEDs should not be used. */
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    // dwt_configuresleep(DWT_CONFIG | DWT_PGFCAL, DWT_PRES_SLEEP | DWT_WAKE_CSN | DWT_SLP_EN); // Set the sleep configuration DW3000
    dwt_configuresleep(DWT_CONFIG | DWT_PGFCAL, // Save important configuration
                       DWT_PRES_SLEEP | DWT_WAKE_WUP | DWT_WAKE_CSN | DWT_SLP_EN);
    // DWT_WAKE_WUP: Enable wake-up via WAKEUP pin
    // DWT_SLP_EN:   Enable immediate sleep 

    dwt_setinterrupt(DWT_INT_SPIRDY_BIT_MASK, 0, DWT_DISABLE_INT);

#if (DEVICE == VOTA_ECARD)
    if (enter_sleep)
    {
        /* Enter DEEPSLEEP immediately so the first timer tick wakes cleanly from AON. */
        dwt_entersleep(DWT_DW_IDLE);
    }
#else
    (void)enter_sleep;
#endif
}

void uwb_config_init(void)
{
    uwb_config_init_internal(true);
}

void uwb_config_init_no_sleep(void)
{
    uwb_config_init_internal(false);
}

/** OK
 * @brief Updates the UWB Integrated Circuit (IC) configuration settings.
 * * This function checks for a configuration update flag and ensures the IC is 
 * in IDLE mode before applying new parameters. If the update fails, it 
 * triggers a system reset and reverts to default initialization.
 */
void uwb_config_update()
{
    // Check if a configuration update has been requested
    if(flag.uwb.config_update)
    {
        // Prepare IC for configuration: Ensure it is awake and responsive
        if (vota_uwb_ensure_awake())
        {
            // Map the human-readable config to the IC's register hex values
            dwt_map_config(&UWB_CONFIG_T, &UWB_CONFIG_HEX_T, HEX_TO_CONFIG);
            debug_print_config(&UWB_CONFIG_T);

            // Apply the main UWB configuration (Channel, PRF, Preamble, etc.)
            if (dwt_configure(&UWB_CONFIG_T) != DWT_SUCCESS)
            {
                printf_TRILE(">>> [DW_IC]: RE-CONFIG FAILED! CONFIG DEFAULT RESET...\n");

                // Recovery mechanism: Reset hardware and re-initialize with defaults
                reset_DWIC();
                uwb_config_init(); 
                return;
            }

            // Apply RF transmission options 
            if(UWB_CONFIG_T.chan == 5)
            {
                dwt_configuretxrf(&txconfig_options);
            }
            else 
            {
                dwt_configuretxrf(&txconfig_options_ch9);
            }

            // Calibrate antenna delays for precise time-of-flight measurements
            dwt_setrxantennadelay(RX_ANT_DLY);
            dwt_settxantennadelay(TX_ANT_DLY);

            // Successfully updated; clear the flag to prevent redundant updates
            flag.uwb.config_update = false;

            #if (DEVICE == VOTA_ECARD)
                dwt_entersleep(DWT_DW_IDLE);
            #endif

            printf_TRILE(">>> [DW_IC]: CONFIG UPDATED SUCCESSFULLY <<<\n");
        }
    }
}

