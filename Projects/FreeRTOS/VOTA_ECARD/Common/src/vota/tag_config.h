#ifndef TAG_CONFIG_H__
#define TAG_CONFIG_H__

/* =========================================================================
 * Pure FiRa 2.0 DL-TDoA Passive RX Tag (ISP3080 / QM33110 + nRF52833)
 * ========================================================================= */

#define FIRMWARE_VERSION        3U

/* 0 = 4 Hz (250 ms), 1 = 2 Hz (500 ms), 3 = 1 Hz (1000 ms) */
#define DLTDOA_BLOCK_SKIP       0U

/* 1 = DW3000 deep sleep + FreeRTOS sleep between blocks */
#define DLTDOA_SLEEP_ENABLE     1

/* 1 = broadcast solved (x,y) & anchor list via non-connectable BLE adv */
#define DLTDOA_BLE_TX_ENABLE    1

#endif /* TAG_CONFIG_H__ */