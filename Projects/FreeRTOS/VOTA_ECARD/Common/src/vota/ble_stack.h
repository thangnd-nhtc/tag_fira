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

#define TAG_BLE_FRAME_V3                0xD3U

/* 1-Frame BLE Tag Telemetry Packet (2B Company ID 0x0059 + 23B payload = 30/31 ADV bytes):
 * Carries 10-digit Tag ID (5B Packed BCD), true 6B Tag BLE MAC (readable on iOS & Android),
 * solved (X, Y, Z), 16-bit pack_id (0..65535 -> 0), SOS flag, Battery %, Charge state, FW ver,
 * anchor count, and RMS residual in a single standard non-connectable BLE 4.x advertisement. */
typedef struct __attribute__((packed))
{
    uint16_t company_identifier;  /* 0x0059 (Nordic Semiconductor) */
    uint8_t  frame_type;          /* [0]     0xD3 */
    uint8_t  tag_id_bcd[5];       /* [1..5]  10-digit Tag ID in Big-Endian Packed BCD */
    uint8_t  tag_mac[6];          /* [6..11] 6-byte HW BLE MAC in MSB..LSB display order */
    int16_t  x_cm;                /* [12..13] Solved X in cm (int16 LE) */
    int16_t  y_cm;                /* [14..15] Solved Y in cm (int16 LE) */
    uint16_t pack_id;             /* [16..17] Sequence pack_id (+1 per broadcast, wraps 65535->0) */
    uint8_t  sos_batt;            /* [18] bit7 = SOS (1=emergency), bit6..0 = battery % (0..100) */
    uint8_t  fw_ver;              /* [19] Firmware version (FIRMWARE_VERSION) */
    uint8_t  status_anc;          /* [20] bit7..6=charge(0/1/2), bit5=has_fix, bit4=stat, bit3..0=anc */
    uint8_t  rms_dm;              /* [21] Solver RMS residual in 0.1 m units */
    int8_t   z_dm;                /* [22] Z height in 0.1 m units (signed int8) */
} tag_ble_d3_frame_t;

extern uint8_t        BEACON_KEY[6];
extern uint8_t        ID_MAC_FRAME[5];
extern beacon_frame_t beacon_frame_send;

void ble_stack_init(void);
void advertising_init(void);
void advertising_stop(void);
void ble_get_hw_mac_msb(uint8_t out_mac[6]);
void advertising_send_burst(beacon_frame_t *m_beacon_packet, uint8_t max_evts, uint16_t interval_ms);
void advertising_send_d3_burst(const tag_ble_d3_frame_t *pkt, uint8_t max_evts, uint16_t interval_ms);

#endif /* BLE_STACK_H */