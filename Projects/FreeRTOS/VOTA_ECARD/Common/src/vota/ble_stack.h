#ifndef BLE_STACK_H
#define BLE_STACK_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "ble.h"
#include "ble_advdata.h"
#include "nrf_sdh.h"
#include "nrf_sdh_ble.h"
#include "sys_debug.h"

#define APP_BLE_CONN_CFG_TAG            1
#define NON_CONNECTABLE_ADV_INTERVAL    MSEC_TO_UNITS(100, UNIT_0_625_MS)
#define APP_COMPANY_IDENTIFIER          0x0059
#define BLE_ADV_TX_POWER_DBM            4 /* +4 dBm: >25m indoor range with ~40% lower peak current than +8 dBm */

typedef struct __attribute__((packed))
{
    uint16_t company_identifier;  /* 0x0059 */
    uint8_t  device_type;         /* 0x02 */
    uint8_t  adv_data_length;     /* 0x15 */
    uint8_t  beacon_key[6];       /* 0x14, 0x05, 0x02, 0x20, 0x08, 0x03 */
    uint8_t  id_src[5];           /* Tag 5-byte FICR MAC ID */
    uint8_t  id_des[5];           /* Solved (X,Y,seq) or Anchor (X,Y,Z) payload */
    struct {
        uint8_t cmd_id;
        uint8_t cmd_pos;
    } major;
    struct {
        uint8_t high_byte;
        uint8_t low_byte;
    } minor;
    int8_t   measured_rssi;
} beacon_frame_t;

extern uint8_t        BEACON_KEY[6];
extern uint8_t        ID_MAC_FRAME[5];
extern beacon_frame_t beacon_frame_send;

void ble_stack_init(void);
void advertising_init(void);
void advertising_send_burst(beacon_frame_t *m_beacon_packet, uint8_t max_evts, uint16_t interval_ms);

#endif /* BLE_STACK_H */