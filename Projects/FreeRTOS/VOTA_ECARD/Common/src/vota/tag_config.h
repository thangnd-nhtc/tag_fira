#ifndef TAG_CONFIG_H__
#define TAG_CONFIG_H__

/*
======================================================
==================== CHOOSE DEVICE ===================
======================================================
*/

#define VOTA_ECARD 1
#define ONTRAK_SIGNAL_RX 2

#define DEVICE VOTA_ECARD

/*
======================================================
================ DEVICE INFORMATION ==================
======================================================
*/

#if (DEVICE == ONTRAK_SIGNAL_RX)

    #define DATA_TYPE         0
    #define SERIAL_ID_TAG     1226140503
    #define FIRMWARE_VERSION  1

    #define CFG_BEACON_KEY { 0x12, 0x26, 0x14, 0x05, 0x03}

#elif (DEVICE == VOTA_ECARD)

    #define DATA_TYPE        0
    #define SERIAL_ID_TAG    1405020000
    #define FIRMWARE_VERSION 3

#endif

/* Test mode: 1 = always stay in STATE_FIRA (FiRa 2.0 RESPF) for 3D AoA testing; 0 = normal UL-TDoA + BLE mode */
#define VOTA_TEST_ALWAYS_FIRA    0

/* Interleave UL-TDoA TX while running FiRa 2.0 RESPF in STATE_FIRA (1 = enable, 0 = FiRa only) */
#define FIRA_UL_TDOA_ENABLE      0
#define FIRA_UL_TDOA_INTERVAL_MS 15000
#define FIRA_TIMEOUT_MS          25000

/* Standalone FiRa 2.0 DL-TDoA Passive RX Listener (piggyback on 4x QM35 Bases):
 *   1 = boot directly into DL-TDoA RX Phase 1 + Phase 2 mode
 *   0 = 100% original VOTA_ECARD firmware behavior */
#define VOTA_DLTDOA_RX_TEST      1
#define DLTDOA_BLOCK_SKIP        0U  /* 0 = 4 Hz (250ms), 1 = 2 Hz (500ms), 3 = 1 Hz (1s) */
#define DLTDOA_SLEEP_ENABLE      1   /* 1 = DW3000 deep sleep + FreeRTOS sleep between blocks */
#define DLTDOA_BLE_TX_ENABLE     1   /* 1 = broadcast solved (x,y) via non-connectable BLE adv */

#endif // TAG_CONFIG_H__