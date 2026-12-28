#ifndef TAG_CONFIG_H__
#define TAG_CONFIG_H__

/* =========================================================================
 * Pure FiRa 2.0 DL-TDoA Passive RX Tag (ISP3080 / QM33110 + nRF52833)
 * ========================================================================= */

#define FIRMWARE_VERSION            4U

/* Precision Scheduled Round Wake-Up Duty Cycle (block = 250 ms):
 *  - MOVING      : skip = 3  -> 1.00 Hz (1000 ms, ~18 ms single-round RX) [~6.0 mW -> >6.4 days 24/7 continuous walk]
 *  - IDLE (>3s)  : skip = 19 -> 0.20 Hz (5000 ms, ~18 ms single-round RX) [~1.0 mW -> ~38 days]
 *  - DEEP (>15s) : skip = 59 -> 0.067 Hz (15000 ms heartbeat)             [~0.45 mW -> 80+ days]
 *  Hardware LIS2DE12 INT1 (P0.24) wakes instantly (< 1 ms -> next 250 ms block) on motion!
 *  Typical mixed shift (8h moving + 16h stationary): ~2.3 mW (~16+ days on 300 mAh). */
#define DLTDOA_BLOCK_SKIP           3U
#define DLTDOA_SKIP_MOVING          3U
#define DLTDOA_SKIP_IDLE            19U
#define DLTDOA_SKIP_DEEP_IDLE       59U
#define DLTDOA_IDLE_ENTER_MS        3000U
#define DLTDOA_DEEP_IDLE_ENTER_MS   15000U

/* ACQUIRE mode progressive sleep backoff (chosen so slice(65ms)+wake(5ms)+sleep shifts +56ms mod 250ms,
 * sweeping 100% of the 250 ms block in <=5 slices with zero modulo-250 blind spots!) */
#define DLTDOA_ACQ_SLEEP_FAST_MS    236U   /* First 8 slices (~2.4s) on boot for <1s fast lock */
#define DLTDOA_ACQ_SLEEP_MOVE_MS    2236U  /* Moving out of coverage (~2.8% duty, +56ms phase shift) */
#define DLTDOA_ACQ_SLEEP_IDLE_MS    9736U  /* Stationary without anchors (~0.65% duty, <2.2 mW) */

/* 1 = QM33110 true DEEPSLEEP (0.2 uA) + RTC1 tickless scheduled wake between rounds */
#define DLTDOA_SLEEP_ENABLE         1

/* 1 = broadcast solved (x,y) & anchor list via 2-event non-connectable BLE burst */
#define DLTDOA_BLE_TX_ENABLE        1

/* 0 = keep LED1 & LED2 completely OFF (0 uA LED draw) */
#define DLTDOA_LED_ENABLE           0

#endif /* TAG_CONFIG_H__ */