#ifndef DLTDOA_RX_H__
#define DLTDOA_RX_H__

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * FiRa 2.0 DL-TDoA Passive RX Listener (DT-Tag Piggyback) for QM33 / DW3000
 * Matches 4x QM35 Base configuration (Ch9, BPRF, SP1, Static STS, 250 ms)
 * ========================================================================= */

/* Default session parameters (must match QM35_DLTDoA_Anchor settings) */
#ifndef DLTDOA_SESSION_ID
#define DLTDOA_SESSION_ID          0x2A2A2A2AUL /* 707406378 */
#endif

#ifndef DLTDOA_CHANNEL
#define DLTDOA_CHANNEL             9U
#endif

#ifndef DLTDOA_PREAMBLE_CODE
#define DLTDOA_PREAMBLE_CODE       10U
#endif

#ifndef DLTDOA_SFD_ID
#define DLTDOA_SFD_ID              2U           /* IEEE 802.15.4z 8-symbol */
#endif

#ifndef DLTDOA_SLOT_DURATION_US
#define DLTDOA_SLOT_DURATION_US    2000U        /* 2400 RSTU = 2000 us */
#endif

#ifndef DLTDOA_BLOCK_DURATION_MS
#define DLTDOA_BLOCK_DURATION_MS   250U         /* 4 Hz block rate */
#endif

#ifndef DLTDOA_SLOTS_PER_RR
#define DLTDOA_SLOTS_PER_RR        10U
#endif

/* Phase 2 power & telemetry knobs (can be overridden in tag_config.h) */
#ifndef DLTDOA_BLOCK_SKIP
#define DLTDOA_BLOCK_SKIP          0U           /* 0=4Hz, 1=2Hz, 3=1Hz */
#endif

#ifndef DLTDOA_SLEEP_ENABLE
#define DLTDOA_SLEEP_ENABLE        1            /* 1=DW3000 deep sleep between blocks */
#endif

#ifndef DLTDOA_BLE_TX_ENABLE
#define DLTDOA_BLE_TX_ENABLE       1            /* 1=broadcast solved (x,y) over BLE */
#endif

#ifndef DLTDOA_BLE_TX_INTERVAL_MS
#define DLTDOA_BLE_TX_INTERVAL_MS  100U
#endif

#ifndef DLTDOA_VERBOSE_DUMP
#define DLTDOA_VERBOSE_DUMP        0            /* 0 = disable boot hex dump RTT stall */
#endif

#define DLTDOA_MAX_ANCHORS         10U          /* 1 Poll + up to 8 Responders per Round */
#define DLTDOA_BLE_CMD_ID_POS      0xD1U        /* Custom cmd_id: Tag 2D position fix */
#define DLTDOA_BLE_CMD_ID_ANCHOR   0xD2U        /* Custom cmd_id: Live FiRa anchor coords */

/* DTM message types */
typedef enum
{
    DLTDOA_MSG_UNKNOWN = 0,
    DLTDOA_MSG_POLL    = 1,
    DLTDOA_MSG_RESP    = 2,
    DLTDOA_MSG_FINAL   = 3,
} dltdoa_msg_type_e;

/* Parsed single DTM measurement */
typedef struct
{
    uint16_t          src_mac;
    uint16_t          block_idx;
    uint8_t           round_idx;
    uint8_t           slot_hint;
    dltdoa_msg_type_e msg_type;
    bool              common_time_base;
    uint8_t           tx_ts_bytes;    /* 5 (40-bit) or 8 (64-bit) */
    uint64_t          tx_ts_ticks;    /* Anchor TX timestamp in DWT ticks (15.65 ps) */
    uint64_t          rx_ts_ticks;    /* Local QM33 RX timestamp (40-bit DWT ticks) */
    uint32_t          session_id;
    uint32_t          phy_sts_index;
    bool              has_location;
    int32_t           x_mm;
    int32_t           y_mm;
    int32_t           z_mm;
    uint32_t          reply_time_ticks;
    double            rssi_dbm;
    double            fp_dbm;
} dltdoa_dtm_t;

/* Solved 2D position result */
typedef struct
{
    bool     valid;
    double   x_m;
    double   y_m;
    double   rms_m;
    double   cfo_ppm;
    uint8_t  anchor_count;
    uint16_t block_idx;
    uint8_t  round_idx;
} dltdoa_fix_t;

/* Per-round measurement slot */
typedef struct
{
    bool     valid;
    uint16_t mac;
    uint64_t tx_ticks;
    uint64_t rx_ticks;
    double   x_m;
    double   y_m;
    double   z_m;
    double   eff_rssi_dbm;
    bool     has_coord;
} dltdoa_meas_t;

/* Firmware entry points (used when VOTA_DLTDOA_RX_TEST == 1) */
void dltdoa_rx_init(void);
void dltdoa_rx_step(void);
bool dltdoa_rx_get_last_fix(dltdoa_fix_t *out_fix);

/* =========================================================================
 * Pure-C Crypto, Parser & Solver APIs (exposed for host unit verification)
 * ========================================================================= */
void dltdoa_aes128_ecb(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);
void dltdoa_aes128_cmac(const uint8_t key[16], const uint8_t *msg, size_t len, uint8_t out[16]);
void dltdoa_fira_kdf(const uint8_t key[16], const uint8_t label8[8],
                     const uint8_t ctx16[16], uint8_t out[16]);
void dltdoa_fira_build_config_digest(uint32_t session_id, uint8_t channel,
                                     uint16_t slot_us, uint8_t preamble_code,
                                     uint8_t sfd_id, uint8_t out_digest[16]);
bool dltdoa_aes128_ccm_star_decrypt(const uint8_t key[16], const uint8_t nonce[13],
                                    const uint8_t *aad, size_t aad_len,
                                    const uint8_t *ct_mic, size_t ct_mic_len,
                                    uint8_t *pt_out);
bool dltdoa_aes128_ccm_star_encrypt(const uint8_t key[16], const uint8_t nonce[13],
                                    const uint8_t *aad, size_t aad_len,
                                    const uint8_t *pt, size_t pt_len,
                                    uint8_t *ct_mic_out);
void dltdoa_decode_relative_loc10(const uint8_t loc[10],
                                  int32_t *x_mm, int32_t *y_mm, int32_t *z_mm);
void dltdoa_crypto_init(uint32_t session_id);
bool dltdoa_parse_and_decrypt_psdu(const uint8_t *psdu, size_t psdu_len,
                                   uint64_t rx_ts_ticks, dltdoa_dtm_t *out_dtm);
bool dltdoa_solve_tdoa_2d(const dltdoa_meas_t *meas, uint8_t count,
                          double cfo_scale, double tag_z_m,
                          double init_x, double init_y,
                          double *out_x, double *out_y, double *out_rms);

#ifdef __cplusplus
}
#endif

#endif /* DLTDOA_RX_H__ */
