#ifndef TAG_CONFIG_H__
#define TAG_CONFIG_H__

/* =========================================================================
 * Pure FiRa 2.0 DL-TDoA Passive RX Tag (ISP3080 / QM33110 + nRF52833)
 * ========================================================================= */

#define FIRMWARE_VERSION            3U

/* Adaptive Motion-Driven Duty Cycle (block = 250 ms):
 *  - MOVING      : skip = 1 -> 2.0 Hz (500 ms)   [~18-22 mW]
 *  - IDLE (>4s)  : skip = 7 -> 0.5 Hz (2000 ms)  [~5-6 mW]
 *  - DEEP (>20s) : skip = 15-> 0.25 Hz (4000 ms) [~2.5-3.5 mW]
 *  IMU (LIS2DE12) wakes immediately on motion (< 200 ms latency). */
#define DLTDOA_BLOCK_SKIP           1U
#define DLTDOA_SKIP_MOVING          1U
#define DLTDOA_SKIP_IDLE            7U
#define DLTDOA_SKIP_DEEP_IDLE       15U
#define DLTDOA_IDLE_ENTER_MS        4000U
#define DLTDOA_DEEP_IDLE_ENTER_MS   20000U

/* ACQUIRE mode sleep between 65 ms listen slices (prevents 100% RX battery drain) */
#define DLTDOA_ACQ_SLEEP_MOVE_MS    435U   /* ~13% RX duty while moving without anchor */
#define DLTDOA_ACQ_SLEEP_IDLE_MS    1935U  /* ~3%  RX duty while stationary without anchor */

/* 1 = DW3000 deep sleep + FreeRTOS sleep between blocks */
#define DLTDOA_SLEEP_ENABLE         1

/* 1 = broadcast solved (x,y) & anchor list via non-connectable BLE adv */
#define DLTDOA_BLE_TX_ENABLE        1

/* 0 = keep LED1 & LED2 completely OFF (0 uA LED draw) */
#define DLTDOA_LED_ENABLE           0

#endif /* TAG_CONFIG_H__ */