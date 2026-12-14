#ifndef BLE_STACK_H
#define BLE_STACK_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <port.h>
#include <deca_spi.h>
#include <shared_defines.h>
#include <config_options.h>
#include <deca_device_api.h>

#include "ble.h"
#include "nrf_sdh.h"
#include "nrf_sdh_ble.h"
#include "nrf_ble_scan.h"

#include "sys_flags.h"    // Used flag.ble.scan_ctr, flag.ble.scan_evt
#include "sys_debug.h"    // Used VOTA_CHECK_ERROR
#include "beacon_rx.h"    // Used beacon_data_parse
#include "beacon_frame.h" // Used beacon_frame_send

// BLE configuration
#define APP_BLE_CONN_CFG_TAG    1
#define APP_BLE_OBSERVER_PRIO   3

#define NON_CONNECTABLE_ADV_INTERVAL    MSEC_TO_UNITS(100, UNIT_0_625_MS)  /**< The advertising interval for non-connectable advertisement (100 ms). This value can vary between 100ms to 10.24s). */
#define APP_COMPANY_IDENTIFIER          0x0059                             /**< Company identifier for Nordic Semiconductor ASA. as per www.bluetooth.org. */
#define BLE_ADV_TX_POWER_DBM            8                                  /**< Max BLE TX power on nRF52833 / ISP3080 (+8 dBm). */

//***********************************

typedef enum {

    SCAN_DEFAULT = 0,
    SCAN_REQUEST,
    SCAN_FIRA,

} scan_state_t;

//***********************************

void ble_stack_init(void);

//***********************************

void scan_ble_default_init(void);
void scan_ble_request_init(void);
void scan_ble_fira_init(void);

void ble_scan_control(bool enable);

//***********************************

void advertising_init(void);
void advertising_send(beacon_frame_t * m_beacon_packet);
void advertising_send_burst(beacon_frame_t * m_beacon_packet, uint8_t max_evts, uint16_t interval_ms);

//***********************************

void ble_ready_for_ota();

#endif // BLE_STACK_H