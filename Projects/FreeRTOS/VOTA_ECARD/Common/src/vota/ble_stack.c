#include "ble_stack.h"

uint8_t        BEACON_KEY[6]   = {0x14, 0x05, 0x02, 0x20, 0x08, 0x03};
uint8_t        ID_MAC_FRAME[5] = {0};
beacon_frame_t beacon_frame_send;

static ble_gap_adv_params_t m_adv_params;
static uint8_t              m_adv_handle = BLE_GAP_ADV_SET_HANDLE_NOT_SET;
static uint8_t              m_enc_advdata[2][BLE_GAP_ADV_SET_DATA_SIZE_MAX];
static uint8_t              m_adv_buf_idx = 0;

static ble_gap_adv_data_t m_adv_data =
{
    .adv_data =
    {
        .p_data = m_enc_advdata[0],
        .len    = BLE_GAP_ADV_SET_DATA_SIZE_MAX
    },
    .scan_rsp_data =
    {
        .p_data = NULL,
        .len    = 0
    }
};

void ble_stack_init(void)
{
    VOTA_CHECK_ERROR(nrf_sdh_enable_request(), "[BLE] SOFTDEVICE_ENABLE", 1, 1);

    uint32_t ram_start = 0;
    VOTA_CHECK_ERROR(nrf_sdh_ble_default_cfg_set(APP_BLE_CONN_CFG_TAG, &ram_start), "[BLE] SOFTDEVICE_CONFIG", 1, 0);
    VOTA_CHECK_ERROR(nrf_sdh_ble_enable(&ram_start), "[BLE] SOFTDEVICE_ENABLE", 1, 0);

    /* Enable internal DC/DC buck converter on ISP3080 (~25-30% lower CPU/BLE current) */
    VOTA_CHECK_ERROR(sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE), "[BLE] DCDC_ENABLE", 1, 0);
}

void advertising_init(void)
{
    uint32_t                 err_code;
    ble_advdata_t            advdata;
    ble_advdata_manuf_data_t manuf_specific_data;
    uint8_t                  flags = BLE_GAP_ADV_FLAG_BR_EDR_NOT_SUPPORTED;

    manuf_specific_data.company_identifier = APP_COMPANY_IDENTIFIER;
    manuf_specific_data.data.p_data        = ((uint8_t *)&beacon_frame_send) + 2;
    manuf_specific_data.data.size          = sizeof(beacon_frame_t) - 2;

    memset(&advdata, 0, sizeof(advdata));
    advdata.name_type             = BLE_ADVDATA_NO_NAME;
    advdata.flags                 = flags;
    advdata.p_manuf_specific_data = &manuf_specific_data;

    memset(&m_adv_params, 0, sizeof(m_adv_params));
    m_adv_params.properties.type = BLE_GAP_ADV_TYPE_NONCONNECTABLE_NONSCANNABLE_UNDIRECTED;
    m_adv_params.p_peer_addr     = NULL;
    m_adv_params.filter_policy   = BLE_GAP_ADV_FP_ANY;
    m_adv_params.interval        = NON_CONNECTABLE_ADV_INTERVAL;
    m_adv_params.duration        = 0;
    m_adv_params.max_adv_evts    = 1;

    VOTA_CHECK_ERROR(ble_advdata_encode(&advdata, m_adv_data.adv_data.p_data, &m_adv_data.adv_data.len),
                     "[BLE] ADVDATA_ENCODE", DEBUG_ON, NEWLINE);

    while (sd_ble_gap_adv_set_configure(&m_adv_handle, &m_adv_data, &m_adv_params) != NRF_SUCCESS)
    {
        vota_printf(">>> [BLE_ADV]: GAP_ADV_SET_CONFIG ERROR <<<\n");
        nrf_delay_ms(1000);
        sd_nvic_SystemReset();
    }
    vota_printf(">>> [BLE_ADV]: GAP_ADV_SET_CONFIG SUCCESSFUL <<<\n");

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

static void advertising_send_manuf_raw(const uint8_t *manuf_payload,
                                       uint16_t       manuf_len,
                                       uint8_t        max_evts,
                                       uint16_t       interval_ms)
{
    ble_advdata_t            advdata;
    ble_advdata_manuf_data_t manuf_specific_data;
    ble_gap_adv_params_t     burst_params;
    uint8_t                  flags = BLE_GAP_ADV_FLAG_BR_EDR_NOT_SUPPORTED;

    if (manuf_payload == NULL || manuf_len == 0U) return;
    if (interval_ms < 20U) interval_ms = 20U;
    if (max_evts == 0U)    max_evts = 1U;

    memset(&advdata, 0, sizeof(advdata));
    if (m_adv_handle != BLE_GAP_ADV_SET_HANDLE_NOT_SET)
    {
        (void)sd_ble_gap_adv_stop(m_adv_handle);
    }

    manuf_specific_data.company_identifier = APP_COMPANY_IDENTIFIER;
    manuf_specific_data.data.p_data        = (uint8_t *)(uintptr_t)manuf_payload;
    manuf_specific_data.data.size          = manuf_len;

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

void advertising_stop(void)
{
    if (m_adv_handle != BLE_GAP_ADV_SET_HANDLE_NOT_SET)
    {
        (void)sd_ble_gap_adv_stop(m_adv_handle);
    }
}

void ble_get_hw_mac_msb(uint8_t out_mac[6])
{
    if (out_mac == NULL) return;

    ble_gap_addr_t gap_addr;
    memset(&gap_addr, 0, sizeof(gap_addr));
    if (sd_ble_gap_addr_get(&gap_addr) != NRF_SUCCESS)
    {
        uint32_t d0 = NRF_FICR->DEVICEADDR[0];
        uint32_t d1 = NRF_FICR->DEVICEADDR[1];
        gap_addr.addr[0] = (uint8_t)(d0 & 0xFFU);
        gap_addr.addr[1] = (uint8_t)((d0 >> 8) & 0xFFU);
        gap_addr.addr[2] = (uint8_t)((d0 >> 16) & 0xFFU);
        gap_addr.addr[3] = (uint8_t)((d0 >> 24) & 0xFFU);
        gap_addr.addr[4] = (uint8_t)(d1 & 0xFFU);
        gap_addr.addr[5] = (uint8_t)(((d1 >> 8) & 0xFFU) | 0xC0U);
    }

    /* Standard BLE human-readable MSB-first order: AA:BB:CC:DD:EE:FF */
    out_mac[0] = gap_addr.addr[5];
    out_mac[1] = gap_addr.addr[4];
    out_mac[2] = gap_addr.addr[3];
    out_mac[3] = gap_addr.addr[2];
    out_mac[4] = gap_addr.addr[1];
    out_mac[5] = gap_addr.addr[0];
}

void advertising_send_burst(beacon_frame_t *m_beacon_packet, uint8_t max_evts, uint16_t interval_ms)
{
    if (m_beacon_packet == NULL) return;
    advertising_send_manuf_raw(((const uint8_t *)m_beacon_packet) + 2U,
                               (uint16_t)(sizeof(beacon_frame_t) - 2U),
                               max_evts,
                               interval_ms);
}

void advertising_send_d3_burst(const tag_ble_d3_frame_t *pkt, uint8_t max_evts, uint16_t interval_ms)
{
    _Static_assert(sizeof(tag_ble_d3_frame_t) == 25U,
                   "tag_ble_d3_frame_t must be 25 bytes (2B company ID + 23B payload)");
    if (pkt == NULL) return;
    advertising_send_manuf_raw(((const uint8_t *)pkt) + 2U,
                               (uint16_t)(sizeof(tag_ble_d3_frame_t) - 2U),
                               max_evts,
                               interval_ms);
}