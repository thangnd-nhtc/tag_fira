#include "ble_stack.h"

NRF_BLE_SCAN_DEF(m_scan); /**< Scan module instance */

/*
======================================================
====== BLE ADVERTISING DATA & CONFIGURATION ==========
======================================================
*/

static ble_gap_adv_params_t m_adv_params;                                     /**< Parameters to be passed to the stack when starting advertising. */
static uint8_t              m_adv_handle = BLE_GAP_ADV_SET_HANDLE_NOT_SET;    /**< Advertising handle used to identify an advertising set. */
static uint8_t              m_enc_advdata[2][BLE_GAP_ADV_SET_DATA_SIZE_MAX];  /**< Double buffer required by S140 sd_ble_gap_adv_set_configure(). */
static uint8_t              m_adv_buf_idx = 0;

/** @brief Structure holding the pointers to the encoded advertising data and scan response data.
 * This is passed to the BLE stack to update what the device broadcasts. */
static ble_gap_adv_data_t m_adv_data =
{
    .adv_data =
    {
        .p_data = m_enc_advdata[0],             /**< Pointer to the buffer where advertising data is stored. */
        .len    = BLE_GAP_ADV_SET_DATA_SIZE_MAX /**< Maximum length of the advertising data. */
    },
    .scan_rsp_data =
    {
        .p_data = NULL, /**< Pointer to scan response data (set to NULL if not used). */
        .len    = 0     /**< Length of scan response data. */
    }
};


/*
======================================================
================ BLE SOFTDEVICE INIT =================
======================================================
*/

/** OK
 * @brief  Initializes the BLE stack and the SoftDevice handler.
 * @details This function requests the SoftDevice to enable, configures the 
 * BLE stack with default settings (including RAM start address), and 
 */
void ble_stack_init(void)
{
    // Request to enable the SoftDevice handler.
    // This starts the internal 32kHz clock and prepares the SoC for BLE operations.
    VOTA_CHECK_ERROR(nrf_sdh_enable_request(), "[BLE] SOFTDEVICE_ENABLE", 1, 1);

    // Variable to hold the start address of the application RAM.
    // The SoftDevice needs a portion of RAM; this variable will be updated
    // by the stack to tell the linker where the application RAM should start.
    uint32_t ram_start = 0;

    // Configure the BLE stack with default settings defined by APP_BLE_CONN_CFG_TAG.
    // This includes settings like the number of connections, GATT table size, etc.
    VOTA_CHECK_ERROR(nrf_sdh_ble_default_cfg_set(APP_BLE_CONN_CFG_TAG, &ram_start), "[BLE] SOFTDEVICE_CONFIG", 1, 0);

    // Enable the BLE stack.
    // After this call, the SoftDevice is ready to handle GAP and GATT operations.
    VOTA_CHECK_ERROR(nrf_sdh_ble_enable(&ram_start), "[BLE] SOFTDEVICE_ENABLE", 1, 0);

    // Enable the internal DC/DC buck converter (ISP3080 includes internal DC/DC inductors)
    // to reduce CPU and BLE Radio current consumption by ~25-30%.
    VOTA_CHECK_ERROR(sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE), "[BLE] DCDC_ENABLE", 1, 0);
}


/*
======================================================
================ BLE ADVERTISING HANDLE ==============
======================================================
*/

/** OK
 * @brief Initializes the BLE advertising functionality.
 * @details This function defines the advertising payload (Manufacturer Specific Data),
 * sets the transmission intervals, and configures the advertising set as 
 * Non-Connectable and Non-Scannable to optimize for beacon-like behavior.
 */
void advertising_init(void)
{
    uint32_t      err_code;
    ble_advdata_t advdata;
    uint8_t       flags = BLE_GAP_ADV_FLAG_BR_EDR_NOT_SUPPORTED;

    ble_advdata_manuf_data_t manuf_specific_data;

    /* Define Manufacturer Specific Data */
    // Using a custom frame (beacon_frame_send) to broadcast sensor/ID data.
    // The '+ 2' offset and '- 2' size typically skip the header/length bytes.
    manuf_specific_data.company_identifier = APP_COMPANY_IDENTIFIER;
    manuf_specific_data.data.p_data        = ((uint8_t *)&beacon_frame_send) + 2;
    manuf_specific_data.data.size          = sizeof(beacon_frame_t) - 2;

    /* Setup Advertising Data Structure */
    memset(&advdata, 0, sizeof(advdata));
    advdata.name_type             = BLE_ADVDATA_NO_NAME;
    advdata.flags                 = flags;
    advdata.p_manuf_specific_data = &manuf_specific_data;

    /* Configure Advertising Parameters */
    memset(&m_adv_params, 0, sizeof(m_adv_params));

    m_adv_params.properties.type = BLE_GAP_ADV_TYPE_NONCONNECTABLE_NONSCANNABLE_UNDIRECTED; // Set to Non-Connectable: The Tag just broadcasts and doesn't accept connections.
    m_adv_params.p_peer_addr     = NULL;                                                    // Undirected advertisement.
    m_adv_params.filter_policy   = BLE_GAP_ADV_FP_ANY;
    m_adv_params.interval        = NON_CONNECTABLE_ADV_INTERVAL;                            // Transmission frequency
    m_adv_params.duration        = 0;                                                       // Continuous advertising
    m_adv_params.max_adv_evts    = 1;                                                       // Process one event at a time

    /* Encode and Register the Advertising Set */
    // Pack the 'advdata' structure into the raw byte array (m_enc_advdata)
    VOTA_CHECK_ERROR(ble_advdata_encode(&advdata, m_adv_data.adv_data.p_data, &m_adv_data.adv_data.len), "[BLE] ADVDATA_ENCODE", DEBUG, NEWLINE);

    // Apply the configuration to the SoftDevice. Reset on failure to ensure system recovery.
    while(sd_ble_gap_adv_set_configure(&m_adv_handle, &m_adv_data, &m_adv_params) != NRF_SUCCESS)
    {
        vota_printf(">>> [BLE_ADV]: GAP_ADV_SET_CONFIG ERROR <<<\n");
        nrf_delay_ms(1000);
        sd_nvic_SystemReset();
    }
    vota_printf(">>> [BLE_ADV]: GAP_ADV_SET_CONFIG SUCCESSFULL <<<\n");

    err_code = sd_ble_gap_tx_power_set(BLE_GAP_TX_POWER_ROLE_ADV, m_adv_handle, BLE_ADV_TX_POWER_DBM);
    if (err_code == NRF_SUCCESS)
    {
        vota_printf(">>> [BLE_ADV]: TX_POWER = +%d dBm <<<\n", (int)BLE_ADV_TX_POWER_DBM);
    }
    else
    {
        vota_printf(">>> [BLE_ADV]: TX_POWER SET FAIL (0x%X) <<<\n", (unsigned int)err_code);
    }
}


/** OK
 * @brief  Updates and triggers a one-shot BLE advertisement transmission.
 * @details This function stops any ongoing advertising, encodes a new payload 
 * based on the provided beacon frame, reconfigures the advertising set, 
 * and starts the transmission.
 * @param[in] m_beacon_packet  Pointer to the frame data structure to be broadcasted.
 */
void advertising_send(beacon_frame_t * m_beacon_packet)
{
    uint32_t err_code;
    ble_advdata_t advdata;
    ble_advdata_manuf_data_t manuf_specific_data;
    uint8_t flags = BLE_GAP_ADV_FLAG_BR_EDR_NOT_SUPPORTED;

    memset(&advdata, 0, sizeof(advdata));

    // Force stop the current advertising set to allow reconfiguration.
    sd_ble_gap_adv_stop(m_adv_handle);

    // Map the new beacon packet into Manufacturer Specific Data.
    // Offset by 2 bytes (skipping header/length) and adjust size accordingly.
    manuf_specific_data.company_identifier = APP_COMPANY_IDENTIFIER;
    manuf_specific_data.data.p_data        = ((uint8_t *)m_beacon_packet) + 2;
    manuf_specific_data.data.size          = sizeof(beacon_frame_t) - 2;

    advdata.name_type              = BLE_ADVDATA_NO_NAME;
    advdata.flags                  = flags;
    advdata.p_manuf_specific_data  = &manuf_specific_data;

    // Re-encode the advertisement payload and apply the configuration to the stack.
    ble_advdata_encode(&advdata, m_adv_data.adv_data.p_data, &m_adv_data.adv_data.len);  
    sd_ble_gap_adv_set_configure(&m_adv_handle, &m_adv_data, &m_adv_params); 

    // Start the transmission. 
    // Depending on m_adv_params.max_adv_evts, this may be a single-shot or continuous.
    err_code = sd_ble_gap_adv_start(m_adv_handle, APP_BLE_CONN_CFG_TAG);

    if (err_code == NRF_SUCCESS && DEBUG_BLE_SEND)
    {
        debug_beacon_send();
        vota_printf(">>> [BLE_ADV]: SUCCESSFUL!\n\n");
    }
    else if (err_code == NRF_ERROR_INVALID_STATE && DEBUG_BLE_SEND)
    {
        vota_printf(">>> [BLE_ADV]: WARNING - RADIO BUSY.\n\n");
    }
    else if(DEBUG_BLE_SEND)
    {
        vota_printf(">>> [BLE_ADV]: ERROR - SEND FAIL (0x%X)\n", (unsigned int)err_code);
    }
}

void advertising_send_burst(beacon_frame_t * m_beacon_packet, uint8_t max_evts, uint16_t interval_ms)
{
    ble_advdata_t advdata;
    ble_advdata_manuf_data_t manuf_specific_data;
    ble_gap_adv_params_t burst_params;
    uint8_t flags = BLE_GAP_ADV_FLAG_BR_EDR_NOT_SUPPORTED;

    if (interval_ms < 20U) interval_ms = 20U;
    if (max_evts == 0U)    max_evts = 1U;

    memset(&advdata, 0, sizeof(advdata));
    (void)sd_ble_gap_adv_stop(m_adv_handle);

    manuf_specific_data.company_identifier = APP_COMPANY_IDENTIFIER;
    manuf_specific_data.data.p_data        = ((uint8_t *)m_beacon_packet) + 2;
    manuf_specific_data.data.size          = sizeof(beacon_frame_t) - 2;

    advdata.name_type             = BLE_ADVDATA_NO_NAME;
    advdata.flags                 = flags;
    advdata.p_manuf_specific_data = &manuf_specific_data;

    /* Alternate S140 adv buffer pointer so SoftDevice never rejects in-place buffer reuse */
    m_adv_buf_idx ^= 1U;
    m_adv_data.adv_data.p_data = m_enc_advdata[m_adv_buf_idx];
    m_adv_data.adv_data.len    = BLE_GAP_ADV_SET_DATA_SIZE_MAX;
    if (ble_advdata_encode(&advdata, m_adv_data.adv_data.p_data, &m_adv_data.adv_data.len) != NRF_SUCCESS)
    {
        return;
    }

    burst_params              = m_adv_params;
    burst_params.interval     = MSEC_TO_UNITS(interval_ms, UNIT_0_625_MS);
    burst_params.duration     = 0;
    burst_params.max_adv_evts = max_evts;

    ret_code_t err = sd_ble_gap_adv_set_configure(&m_adv_handle, &m_adv_data, &burst_params);
    if (err != NRF_SUCCESS)
    {
        /* Retry once after explicit stop if previous burst event was still in flight */
        (void)sd_ble_gap_adv_stop(m_adv_handle);
        err = sd_ble_gap_adv_set_configure(&m_adv_handle, &m_adv_data, &burst_params);
    }
    if (err == NRF_SUCCESS)
    {
        (void)sd_ble_gap_tx_power_set(BLE_GAP_TX_POWER_ROLE_ADV, m_adv_handle, BLE_ADV_TX_POWER_DBM);
        ret_code_t start_err = sd_ble_gap_adv_start(m_adv_handle, APP_BLE_CONN_CFG_TAG);
        if (start_err != NRF_SUCCESS && start_err != NRF_ERROR_INVALID_STATE)
        {
            vota_printf("[BLE_BURST] adv_start err=0x%X\n", (unsigned int)start_err);
        }
    }
    else
    {
        vota_printf("[BLE_BURST] adv_cfg err=0x%X\n", (unsigned int)err);
    }
}

/*
======================================================
================== BLE SCAN HANDLE ===================
======================================================
*/

/** OK
 * @brief  Toggles the BLE scanning state.
 * @details This function starts or stops the scanning process based on the 'enable' parameter.
 * It uses the 'is_scanning' flag to prevent redundant operations or errors from 
 * calling start/stop on an already active/inactive module.
 * @param[in] enable  Set to true to start scanning, false to stop.
 */
void ble_scan_control(bool enable)
{
    // Start scanning if enabled and not already active
    if (enable && !flag.ble.scan.ctr)
    {
        // nrf_ble_scan_start handles the lower-level SoftDevice scan request
        VOTA_CHECK_ERROR(nrf_ble_scan_start(&m_scan), "[BLE_SCAN]: SCAN_START", 1, 0);
        flag.ble.scan.ctr = true;
    }
    // Stop scanning if disabled and currently active
    else if (!enable && flag.ble.scan.ctr)
    {
        // Note: nrf_ble_scan_stop() does not require the m_scan pointer in some SDK versions
        nrf_ble_scan_stop();

        #ifdef DEBUG_BLE_REV
            vota_printf(">>> [BLE_SCAN]: STOP SUCCESFFULY\n");
        #endif

        flag.ble.scan.ctr = false;
    }
}

/** OK
 * @brief  Handling errors and data from the BLE scanner module.
 * @details This callback is executed by the nrf_ble_scan module. Since no hardware 
 */
void scan_evt_handler(scan_evt_t const * p_scan_evt)
{
    switch(p_scan_evt->scan_evt_id)
    {
        case NRF_BLE_SCAN_EVT_NOT_FOUND:
        {
            flag.ble.scan.evt = true;

            // Parse all received advertising packets (no name filter used)
            beacon_data_parse(p_scan_evt->params.p_not_found);
            if (STATE != REF_STATE || flag.ble.ack || flag.ble.request.cmd != 0xFF ||
                flag.flash.update || flag.uwb.config_update)
            {
                vota_main_task_wake();
            }
            break;
        }
        case NRF_BLE_SCAN_EVT_SCAN_TIMEOUT:
        {
            #ifdef DEBUG_BLE_REV
                vota_printf(">>> [BLE_SCAN]: TIMEOUT. RESTART SCAN...\r\n");
            #endif

            (void) nrf_ble_scan_start(&m_scan);
            break;
        }
        default:
        {
            break;
        }
    }
}

/** OK
 * @brief  Initializes the BLE scanning module with power-optimized parameters.
 * @details Sets up passive scanning with a low duty cycle to minimize power 
 * consumption while maintaining the ability to detect nearby beacons.
 */
void scan_ble_default_init(void)
{
    ble_scan_control(0);

    nrf_ble_scan_init_t init_scan;
    memset(&init_scan, 0, sizeof(init_scan));

    // Configure scan parameters for fast wake discovery WITH original 20% low idle power (~0.94 mA):
    // Duty Cycle = (Window / Interval) * 100% = (40ms / 200ms) = 20% (full 3-ch sweep in 0.60s vs 1.50s!).
    static ble_gap_scan_params_t m_scan_param = 
    {
        .active        = 0,                                   // Passive scanning (listen only, no scan requests) to reduce power consumption
        .interval      = MSEC_TO_UNITS(200, UNIT_0_625_MS), // Scan interval: 200ms (rotates 37/38/39 in 0.60s)
        .window        = MSEC_TO_UNITS(40, UNIT_0_625_MS),  // RX window: 40ms (20% duty cycle — zero extra battery drain!)
        .filter_policy = BLE_GAP_SCAN_FP_ACCEPT_ALL,          // Accept all advertising packets
        .timeout       = 0,                                   // Continuous scanning (manually controlled by timer)
    };

    init_scan.connect_if_match = false;         // Beacon does not allow connection
    init_scan.p_scan_param     = &m_scan_param; // Assign power-saving parameters here
    init_scan.conn_cfg_tag     = APP_BLE_CONN_CFG_TAG;

    VOTA_CHECK_ERROR(nrf_ble_scan_init(&m_scan, &init_scan, scan_evt_handler), "[BLE_SCAN]: DEFAULT_INIT", 1, 0);

    flag.ble.scan.state = SCAN_DEFAULT;
    ble_scan_control(1);
}

/** OK
 * @brief  Initializes the BLE scanning module in request / DHCP Offer wait state.
 * @details Uses near-continuous passive RX (150ms window / 160ms interval = 94% duty cycle)
 * so DHCP Offers from Windows BLE Advertiser are captured within ~50-200ms.
 */
void scan_ble_request_init(void)
{
    ble_scan_control(0);

    nrf_ble_scan_init_t init_scan;
    memset(&init_scan, 0, sizeof(init_scan));

    // Near-continuous RX during short DHCP Offer / command request window
    static ble_gap_scan_params_t m_scan_param = 
    {
        .active        = 0,                                  // Passive scanning
        .interval      = MSEC_TO_UNITS(160, UNIT_0_625_MS),  // Rotate BLE ch 37/38/39 every 160ms
        .window        = MSEC_TO_UNITS(150, UNIT_0_625_MS),  // Open RX window 150ms (94% duty cycle)
        .filter_policy = BLE_GAP_SCAN_FP_ACCEPT_ALL,         // Accept all advertising packets
        .timeout       = 0,                                  // Continuous scanning (manually controlled by timer)
    };

    init_scan.connect_if_match = false;                // Beacon does not allow connection
    init_scan.p_scan_param     = &m_scan_param;        // Assign power-saving parameters here
    init_scan.conn_cfg_tag     = APP_BLE_CONN_CFG_TAG;

    VOTA_CHECK_ERROR(nrf_ble_scan_init(&m_scan, &init_scan, scan_evt_handler), "[BLE_SCAN]: REQUEST_INIT", 1, 0);

    flag.ble.scan.state = SCAN_REQUEST;
    ble_scan_control(1);
}

/**
 * @brief  Initializes low-duty-cycle BLE scanning during STATE_FIRA (25ms / 1000ms = 2.5%).
 */
void scan_ble_fira_init(void)
{
    ble_scan_control(0);

    nrf_ble_scan_init_t init_scan;
    memset(&init_scan, 0, sizeof(init_scan));

    static ble_gap_scan_params_t m_scan_param =
    {
        .active        = 0,
        .interval      = MSEC_TO_UNITS(1250, UNIT_0_625_MS),
        .window        = MSEC_TO_UNITS(15, UNIT_0_625_MS),
        .filter_policy = BLE_GAP_SCAN_FP_ACCEPT_ALL,
        .timeout       = 0,
    };

    init_scan.connect_if_match = false;
    init_scan.p_scan_param     = &m_scan_param;
    init_scan.conn_cfg_tag     = APP_BLE_CONN_CFG_TAG;

    VOTA_CHECK_ERROR(nrf_ble_scan_init(&m_scan, &init_scan, scan_evt_handler), "[BLE_SCAN]: FIRA_INIT", 1, 0);

    flag.ble.scan.state = SCAN_FIRA;
    ble_scan_control(1);
}

void ble_ready_for_ota()
{
    ble_scan_control(0);
    sd_ble_gap_adv_stop(m_adv_handle);
}