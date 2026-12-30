#ifndef TAG_CONFIG_H__
#define TAG_CONFIG_H__

/* =========================================================================
 * Pure FiRa 2.0 DL-TDoA Passive RX Tag (ISP3080 / QM33110 + nRF52833)
 * ========================================================================= */

#define FIRMWARE_VERSION            8U

/* Ultra-Low-Power 4.0 Hz FiRa 2.0 DL-TDoA Tag Architecture (ISP3080 / QM33110 + LIS2DE12):
 *  - MOVING         : skip = 0 -> 4.00 Hz (250 ms) Full 3-Round FUSE + Slot-by-Slot Delayed RX
 *                     (~10 ms RX instead of 53 ms -> ~3.5-4.0 mA @ 4 Hz!) + HW FPU float solver (<2 ms!)
 *  - STATIONARY >4s : Settle-Before-Sleep (3 clean fixes median), then UWB OFF (0.2 uA DEEPSLEEP),
 *                     BLE keeps broadcasting settled (x,y) every 2.5 s (~0.000-0.001 A -> 100+ days!).
 *  - MOTION WAKE    : Hardware LIS2DE12 INT1 (P0.24) wakes in <1 ms -> instant <0.25 s first fix! */
#define DLTDOA_BLOCK_SKIP           0U
#define DLTDOA_SKIP_MOVING          0U
#define DLTDOA_SKIP_IDLE            19U
#define DLTDOA_SKIP_DEEP_IDLE       59U
#define DLTDOA_IDLE_ENTER_MS        4000U  /* Min stationary duration before UWB OFF */
#define DLTDOA_IDLE_FORCE_MS        8000U  /* Safety cap: force UWB OFF after 8 s even in noisy corner */
#define DLTDOA_STAT_SETTLE_MIN      4U     /* Require 4 consecutive converged fixes (<=32cm RMS, raw-filt <=25cm) before UWB OFF */
#define DLTDOA_DEEP_IDLE_ENTER_MS   15000U
#define DLTDOA_STAT_BLE_HB_MS       2500U  /* Re-broadcast settled (x,y) over BLE every 2.5 s while still */
#define DLTDOA_STAT_UWB_CHECK_MS    30000U /* Periodic UWB sanity re-settle every 30 s while still */

/* QM33110 Continuous Open RX during active rounds (0 = continuous ~52 ms for 3 rounds, then immediate 0.2 uA DEEPSLEEP):
 * Guarantees 100% R0+R1+R2 multi-zone capture (anc=6..8 like iPhone) with zero slot-switching Poll drops! */
#define DLTDOA_SLOT_DELAYED_RX      0

/* QM33110 Hardware SNIFF Mode: disabled (FiRa BPRF PLEN_64 = 65.1 us is too short for SNIFF). */
#define DLTDOA_SNIFF_ENABLE         0
#define DLTDOA_SNIFF_ON_PAC         1U
#define DLTDOA_SNIFF_OFF_US         24U

/* ACQUIRE mode progressive sleep backoff (chosen so slice(65ms)+wake(8ms)+sleep shifts +56ms mod 250ms,
 * sweeping 100% of the 250 ms block in <=5 slices with zero modulo-250 blind spots!) */
#define DLTDOA_ACQ_SLEEP_FAST_MS    236U   /* First 8 slices (~2.4s) on boot for <1s fast lock */
#define DLTDOA_ACQ_SLEEP_MOVE_MS    2236U  /* Moving out of coverage (~2.8% duty, +56ms phase shift) */
#define DLTDOA_ACQ_SLEEP_IDLE_MS    9736U  /* Stationary without anchors (~0.65% duty, <2.2 mW) */

/* 1 = QM33110 true DEEPSLEEP (0.2 uA) + RTC1 tickless scheduled wake between rounds */
#define DLTDOA_SLEEP_ENABLE         1

/* 1 = broadcast solved (x,y) & anchor list via non-connectable BLE burst */
#define DLTDOA_BLE_TX_ENABLE        1

/* 0 = keep LED1 & LED2 completely OFF (0 uA LED draw) */
#define DLTDOA_LED_ENABLE           0

#endif /* TAG_CONFIG_H__ */