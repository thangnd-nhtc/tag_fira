#ifndef DEFINE_TRILE_H__
#define DEFINE_TRILE_H__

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
#define FIRA_UL_TDOA_ENABLE      1
#define FIRA_UL_TDOA_INTERVAL_MS 2000
#define FIRA_TIMEOUT_MS          15000

#endif // DEFINE_TRILE_H__