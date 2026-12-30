/**
 * @file dltdoa_rx.c
 * @brief Standalone FiRa 2.0 DL-TDoA Passive RX Listener (DT-Tag Piggyback)
 *        for QM33110 / DW3000 (VOTA_ECARD / ISP3080).
 *
 * Phase 1:
 *  - Direct dwt_uwb_driver Ch9 BPRF SP1 RX (Preamble 64, Code 10, SFD 2, 6.81M)
 *  - Self-contained AES-128-ECB, RFC 4493 CMAC, FiRa 2.0 Static STS KDF,
 *    and RFC 3610 / IEEE 802.15.4 AES-128-CCM* (ENC-MIC-64) decryption
 *  - IEEE 802.15.4-2020 MHR + HIE + PIE + FiRa DL-TDoA DTM parser
 *  - Poll/Final DS-TWR CFO compensation + 2D Levenberg-Marquardt TDoA solver
 *  - Detailed SEGGER RTT diagnostic logging
 *
 * Phase 2:
 *  - 250 ms block-synchronized burst listening (ACQUIRE -> TRACK state machine)
 *  - DW3000 deep sleep + FreeRTOS sleep between blocks (configurable BLOCK_SKIP)
 *  - Non-connectable BLE position broadcast via advertising_send()
 */

#ifndef DLTDOA_HOST_TEST
#include "tag_config.h"
#endif
#include "dltdoa_rx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef DLTDOA_HOST_TEST
#include "uwb_config.h"
#include "ble_stack.h"
#include "wdt_timer.h"
#include "button_led.h"
#include "lis2de12_lib.h"
#include "tag_hw_ui.h"
#include "nrfx_gpiote.h"
#include "qplatform.h"
#include "SEGGER_RTT.h"
#include "FreeRTOS.h"
#include "task.h"
#include <deca_device_api.h>

extern bool vota_uwb_ensure_awake(void);
extern void reset_DWIC(void);
extern void vota_main_task_wake(void);

#define DLTDOA_LOG(...)  SEGGER_RTT_printf(0, __VA_ARGS__)
#else
#include <stdio.h>
#define DLTDOA_LOG(...)  ((void)0)
#endif

/* =========================================================================
 * Constants & Physical Units
 * ========================================================================= */

/* DWT time unit: 1 / (499.2e6 * 128) seconds = 15.650040064102564 ps */
#define DLTDOA_DWT_TICK_S       (1.0 / (499.2e6 * 128.0))
#define DLTDOA_SPEED_OF_LIGHT   299792458.0
#define DLTDOA_METERS_PER_TICK  (DLTDOA_SPEED_OF_LIGHT * DLTDOA_DWT_TICK_S)
#define DLTDOA_TS40_MASK        0x000000FFFFFFFFFFULL
#define DLTDOA_TS40_MOD         0x0000010000000000ULL

/* Phase 2 scheduled wake-up windows (ms) — Adaptive Multi-Round R0..R11 (60..236 ms) */
#ifndef DLTDOA_NUM_ROUNDS
#define DLTDOA_NUM_ROUNDS            12U
#endif
#define DLTDOA_MIN_ACTIVE_ROUNDS     3U    /* Minimum 3 Rounds (60 ms) even in small offices */
#define DLTDOA_MAX_ACTIVE_WINDOW_MS  236U  /* Covers up to 12 Rounds x 20 ms (R0..R11 within 250 ms block) */
#define DLTDOA_DISCOVERY_PERIOD_BLKS 40U   /* Full discovery scan every 40 blocks (10.0 s @ 4 Hz) without block overrun */
#define DLTDOA_SINGLE_ROUND_RX_MS    19U   /* Covers 1 Round: Poll(0) + Resp(2..16) + Final(<=18ms) + margin */
#define DLTDOA_SINGLE_ROUND_TAIL_MS  18U   /* Early-close RX 18 ms after Poll in single-round mode */
#define DLTDOA_WAKE_HW_MS            8U    /* QM33110 wake (~3.6ms XTAL + slow-SPI restore + PLL lock + margin) */
#define DLTDOA_PRE_POLL_SHORT_MS     9U    /* Pre-Poll RX guard after <= 1 s sleep (100% Poll catch!) */
#define DLTDOA_PRE_POLL_LONG_MS      14U   /* Pre-Poll RX guard after multi-second sleep */
#define DLTDOA_ACQUIRE_SLICE_MS      65U   /* Polling slice while unsynced (+56 ms sliding phase mod 250 ms) */
#define DLTDOA_MISS_RESYNC_MAX       4U    /* Consecutive missed blocks before ACQUIRE */

#ifndef DLTDOA_HOST_TEST
/* Exact nRF52833 FreeRTOS RTC1 tick conversion:
 * configTICK_RATE_HZ=1000 uses PRESCALER=32 -> 32768/33 = 992.9697 Hz (1 tick = 1.00708 ms).
 * Plain pdMS_TO_TICKS(5000) sleeps 5035.4 ms (+35.4 ms late -> SYNC LOST!).
 * 32768/33000 = 4096/4125 -> < 0.5 ms error even across 15,000 ms deep sleep! */
static inline TickType_t dltdoa_ms_to_rtc_ticks(uint32_t ms)
{
    return (TickType_t)(((uint64_t)ms * 4096ULL + 2062ULL) / 4125ULL);
}

static inline uint32_t dltdoa_rtc_ticks_to_ms(TickType_t ticks)
{
    return (uint32_t)(((uint64_t)ticks * 4125ULL + 2048ULL) / 4096ULL);
}
#endif

/* Fallback soft bounds (meters) used only before dynamic anchor bounds populate */
#define DLTDOA_ROOM_MIN_X       (-2.00)
#define DLTDOA_ROOM_MAX_X       (25.00)
#define DLTDOA_ROOM_MIN_Y       (-2.00)
#define DLTDOA_ROOM_MAX_Y       (25.00)

/* Dynamic local map bounds derived from known anchor coordinates (+/- 2.0 m margin) */
static double s_dyn_min_x = DLTDOA_ROOM_MIN_X;
static double s_dyn_max_x = DLTDOA_ROOM_MAX_X;
static double s_dyn_min_y = DLTDOA_ROOM_MIN_Y;
static double s_dyn_max_y = DLTDOA_ROOM_MAX_Y;
static bool   s_has_dyn_bounds = false;

#define DLTDOA_RX_BUF_SIZE      144U
#define DLTDOA_TAG_Z_M          1.10

/* =========================================================================
 * Self-Contained FIPS-197 AES-128 (Encryption Only — Used by CMAC & CCM*)
 * ========================================================================= */

static const uint8_t s_aes_sbox[256] = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

static const uint8_t s_aes_rcon[10] = {
    0x01,0x02,0x04,0x08,0x10,0x20,0x40,0x80,0x1b,0x36
};

static inline uint8_t aes_xtime(uint8_t x)
{
    return (uint8_t)((x << 1) ^ ((x & 0x80U) ? 0x1BU : 0x00U));
}

static uint32_t s_aes_te0[256];
static bool     s_aes_te0_ready = false;

static inline uint32_t aes_ror32(uint32_t v, unsigned n)
{
    return (v >> n) | (v << (32U - n));
}

static void aes_init_te0(void)
{
    if (s_aes_te0_ready)
    {
        return;
    }
    for (uint32_t i = 0; i < 256U; i++)
    {
        uint32_t s  = s_aes_sbox[i];
        uint32_t s2 = aes_xtime((uint8_t)s);
        s_aes_te0[i] = (s2 << 24) | (s << 16) | (s << 8) | (s2 ^ s);
    }
    s_aes_te0_ready = true;
}

static void aes_key_expand(const uint8_t key[16], uint32_t rkw[44])
{
    aes_init_te0();
    uint8_t rk[176];
    memcpy(rk, key, 16);
    for (uint8_t r = 0; r < 10U; r++)
    {
        uint8_t *prev = &rk[r * 16U];
        uint8_t *curr = &rk[(r + 1U) * 16U];
        curr[0] = prev[0] ^ s_aes_sbox[prev[13]] ^ s_aes_rcon[r];
        curr[1] = prev[1] ^ s_aes_sbox[prev[14]];
        curr[2] = prev[2] ^ s_aes_sbox[prev[15]];
        curr[3] = prev[3] ^ s_aes_sbox[prev[12]];
        for (uint8_t i = 4U; i < 16U; i++)
        {
            curr[i] = prev[i] ^ curr[i - 4U];
        }
    }
    for (uint32_t i = 0; i < 44U; i++)
    {
        const uint8_t *p = &rk[i * 4U];
        rkw[i] = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                 ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
    }
}

#if defined(__GNUC__)
__attribute__((optimize("O3")))
#endif
static void aes128_ecb_rk(const uint32_t rkw[44], const uint8_t in[16], uint8_t out[16])
{
    uint32_t s0 = (((uint32_t)in[0]  << 24) | ((uint32_t)in[1]  << 16) | ((uint32_t)in[2]  << 8) | in[3])  ^ rkw[0];
    uint32_t s1 = (((uint32_t)in[4]  << 24) | ((uint32_t)in[5]  << 16) | ((uint32_t)in[6]  << 8) | in[7])  ^ rkw[1];
    uint32_t s2 = (((uint32_t)in[8]  << 24) | ((uint32_t)in[9]  << 16) | ((uint32_t)in[10] << 8) | in[11]) ^ rkw[2];
    uint32_t s3 = (((uint32_t)in[12] << 24) | ((uint32_t)in[13] << 16) | ((uint32_t)in[14] << 8) | in[15]) ^ rkw[3];

    const uint32_t *te = s_aes_te0;
    const uint32_t *rk = &rkw[4];
    for (uint32_t r = 1U; r < 10U; r++, rk += 4)
    {
        uint32_t t0 = te[s0 >> 24] ^ aes_ror32(te[(s1 >> 16) & 0xFFU], 8) ^ aes_ror32(te[(s2 >> 8) & 0xFFU], 16) ^ aes_ror32(te[s3 & 0xFFU], 24) ^ rk[0];
        uint32_t t1 = te[s1 >> 24] ^ aes_ror32(te[(s2 >> 16) & 0xFFU], 8) ^ aes_ror32(te[(s3 >> 8) & 0xFFU], 16) ^ aes_ror32(te[s0 & 0xFFU], 24) ^ rk[1];
        uint32_t t2 = te[s2 >> 24] ^ aes_ror32(te[(s3 >> 16) & 0xFFU], 8) ^ aes_ror32(te[(s0 >> 8) & 0xFFU], 16) ^ aes_ror32(te[s1 & 0xFFU], 24) ^ rk[2];
        uint32_t t3 = te[s3 >> 24] ^ aes_ror32(te[(s0 >> 16) & 0xFFU], 8) ^ aes_ror32(te[(s1 >> 8) & 0xFFU], 16) ^ aes_ror32(te[s2 & 0xFFU], 24) ^ rk[3];
        s0 = t0; s1 = t1; s2 = t2; s3 = t3;
    }

    uint32_t o0 = (((uint32_t)s_aes_sbox[s0 >> 24] << 24) | ((uint32_t)s_aes_sbox[(s1 >> 16) & 0xFFU] << 16) |
                   ((uint32_t)s_aes_sbox[(s2 >> 8) & 0xFFU] << 8) | (uint32_t)s_aes_sbox[s3 & 0xFFU]) ^ rk[0];
    uint32_t o1 = (((uint32_t)s_aes_sbox[s1 >> 24] << 24) | ((uint32_t)s_aes_sbox[(s2 >> 16) & 0xFFU] << 16) |
                   ((uint32_t)s_aes_sbox[(s3 >> 8) & 0xFFU] << 8) | (uint32_t)s_aes_sbox[s0 & 0xFFU]) ^ rk[1];
    uint32_t o2 = (((uint32_t)s_aes_sbox[s2 >> 24] << 24) | ((uint32_t)s_aes_sbox[(s3 >> 16) & 0xFFU] << 16) |
                   ((uint32_t)s_aes_sbox[(s0 >> 8) & 0xFFU] << 8) | (uint32_t)s_aes_sbox[s1 & 0xFFU]) ^ rk[2];
    uint32_t o3 = (((uint32_t)s_aes_sbox[s3 >> 24] << 24) | ((uint32_t)s_aes_sbox[(s0 >> 16) & 0xFFU] << 16) |
                   ((uint32_t)s_aes_sbox[(s1 >> 8) & 0xFFU] << 8) | (uint32_t)s_aes_sbox[s2 & 0xFFU]) ^ rk[3];

    out[0]  = (uint8_t)(o0 >> 24); out[1]  = (uint8_t)(o0 >> 16); out[2]  = (uint8_t)(o0 >> 8); out[3]  = (uint8_t)o0;
    out[4]  = (uint8_t)(o1 >> 24); out[5]  = (uint8_t)(o1 >> 16); out[6]  = (uint8_t)(o1 >> 8); out[7]  = (uint8_t)o1;
    out[8]  = (uint8_t)(o2 >> 24); out[9]  = (uint8_t)(o2 >> 16); out[10] = (uint8_t)(o2 >> 8); out[11] = (uint8_t)o2;
    out[12] = (uint8_t)(o3 >> 24); out[13] = (uint8_t)(o3 >> 16); out[14] = (uint8_t)(o3 >> 8); out[15] = (uint8_t)o3;
}

void dltdoa_aes128_ecb(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    uint32_t rk[44];
    aes_key_expand(key, rk);
    aes128_ecb_rk(rk, in, out);
}

/* =========================================================================
 * RFC 4493 AES-128-CMAC & FiRa 2.0 Static STS KDF
 * ========================================================================= */

static void cmac_left_shift_rb(const uint8_t in[16], uint8_t out[16])
{
    uint8_t carry = (in[0] & 0x80U) ? 0x87U : 0x00U;
    for (int i = 0; i < 15; i++)
    {
        out[i] = (uint8_t)((in[i] << 1) | (in[i + 1] >> 7));
    }
    out[15] = (uint8_t)((in[15] << 1) ^ carry);
}

void dltdoa_aes128_cmac(const uint8_t key[16], const uint8_t *msg, size_t len, uint8_t out[16])
{
    uint8_t zero[16] = {0};
    uint8_t L[16], K1[16], K2[16];
    dltdoa_aes128_ecb(key, zero, L);
    cmac_left_shift_rb(L, K1);
    cmac_left_shift_rb(K1, K2);

    size_t n = (len + 15U) / 16U;
    bool complete = (len > 0U) && ((len % 16U) == 0U);
    if (n == 0U)
    {
        n = 1U;
        complete = false;
    }

    uint8_t x[16] = {0};
    uint8_t y[16];

    for (size_t blk = 0; blk < n - 1U; blk++)
    {
        for (size_t i = 0; i < 16U; i++)
        {
            y[i] = x[i] ^ msg[blk * 16U + i];
        }
        dltdoa_aes128_ecb(key, y, x);
    }

    uint8_t last[16] = {0};
    size_t rem = len - (n - 1U) * 16U;
    if (rem > 0U)
    {
        memcpy(last, &msg[(n - 1U) * 16U], rem);
    }
    if (complete)
    {
        for (size_t i = 0; i < 16U; i++)
        {
            last[i] ^= K1[i];
        }
    }
    else
    {
        last[rem] = 0x80U;
        for (size_t i = 0; i < 16U; i++)
        {
            last[i] ^= K2[i];
        }
    }

    for (size_t i = 0; i < 16U; i++)
    {
        y[i] = x[i] ^ last[i];
    }
    dltdoa_aes128_ecb(key, y, out);
}

void dltdoa_fira_kdf(const uint8_t key[16], const uint8_t label8[8],
                     const uint8_t ctx16[16], uint8_t out[16])
{
    /* FiRa KDF input (32 bytes): Counter(4B BE=1) || Label(8B) || Context(16B) || OutBits(4B BE=128) */
    uint8_t buf[32];
    buf[0] = 0x00; buf[1] = 0x00; buf[2] = 0x00; buf[3] = 0x01;
    memcpy(&buf[4], label8, 8);
    memcpy(&buf[12], ctx16, 16);
    buf[28] = 0x00; buf[29] = 0x00; buf[30] = 0x00; buf[31] = 0x80;
    dltdoa_aes128_cmac(key, buf, sizeof(buf), out);
}

void dltdoa_fira_build_config_digest(uint32_t session_id, uint8_t channel,
                                     uint16_t slot_us, uint8_t preamble_code,
                                     uint8_t sfd_id, uint8_t out_digest[16])
{
    /* FiRa 2.0 17-byte configDigest input vector (all multi-byte fields BE):
     * [0] RANGING_ROUND_USAGE = 0x05 (DL-TDoA)
     * [1] STS_CONFIG          = 0x00 (Static STS)
     * [2] MULTI_NODE_MODE     = 0x01 (One-to-Many)
     * [3] CHANNEL_NUMBER      = channel (9)
     * [4..5] SLOT_DURATION    = slot_us (2000 = 0x07D0)
     * [6] MAC_FCS_TYPE        = 0x00 (CRC-16)
     * [7] RFRAME_CONFIG       = 0x01 (SP1)
     * [8] PREAMBLE_CODE_INDEX = preamble_code (10)
     * [9] SFD_ID              = sfd_id (2)
     * [10] PSDU_DATA_RATE     = 0x00 (6.81 Mbps)
     * [11] PREAMBLE_DURATION  = 0x01 (64 symbols)
     * [12] CONSTANT           = 0x03
     * [13..16] SESSION_ID     = session_id (BE) */
    uint8_t vec[17];
    uint8_t zero_key[16] = {0};

    vec[0]  = 0x05U;
    vec[1]  = 0x00U;
    vec[2]  = 0x01U;
    vec[3]  = channel;
    vec[4]  = (uint8_t)((slot_us >> 8) & 0xFFU);
    vec[5]  = (uint8_t)(slot_us & 0xFFU);
    vec[6]  = 0x00U;
    vec[7]  = 0x01U;
    vec[8]  = preamble_code;
    vec[9]  = sfd_id;
    vec[10] = 0x00U;
    vec[11] = 0x01U;
    vec[12] = 0x03U;
    vec[13] = (uint8_t)((session_id >> 24) & 0xFFU);
    vec[14] = (uint8_t)((session_id >> 16) & 0xFFU);
    vec[15] = (uint8_t)((session_id >> 8) & 0xFFU);
    vec[16] = (uint8_t)(session_id & 0xFFU);

    dltdoa_aes128_cmac(zero_key, vec, sizeof(vec), out_digest);
}

/* =========================================================================
 * RFC 3610 / IEEE 802.15.4 AES-128-CCM* (M = 8 bytes MIC, L = 2, Nonce = 13B)
 * ========================================================================= */

static void ccm_cbc_mac_rk(const uint32_t rk[44], const uint8_t nonce[13],
                           const uint8_t *aad, size_t aad_len,
                           const uint8_t *pt, size_t pt_len,
                           uint8_t tag8[8])
{
    uint8_t b[16];
    uint8_t x[16] = {0};

    /* B_0: Flags || Nonce(13) || l(m)(2B BE) */
    b[0] = (uint8_t)((aad_len > 0U ? 0x40U : 0x00U) | (((8U - 2U) / 2U) << 3) | (2U - 1U));
    memcpy(&b[1], nonce, 13);
    b[14] = (uint8_t)((pt_len >> 8) & 0xFFU);
    b[15] = (uint8_t)(pt_len & 0xFFU);
    aes128_ecb_rk(rk, b, x);

    /* AAD blocks (2-byte BE length prefix for aad_len < 0xFF00) */
    if (aad_len > 0U)
    {
        uint8_t blk[16];
        size_t pos = 0;
        memset(blk, 0, sizeof(blk));
        blk[0] = (uint8_t)((aad_len >> 8) & 0xFFU);
        blk[1] = (uint8_t)(aad_len & 0xFFU);
        size_t first_copy = (aad_len < 14U) ? aad_len : 14U;
        memcpy(&blk[2], aad, first_copy);
        pos = first_copy;

        for (size_t i = 0; i < 16U; i++) blk[i] ^= x[i];
        aes128_ecb_rk(rk, blk, x);

        while (pos < aad_len)
        {
            memset(blk, 0, sizeof(blk));
            size_t chunk = ((aad_len - pos) < 16U) ? (aad_len - pos) : 16U;
            memcpy(blk, &aad[pos], chunk);
            pos += chunk;
            for (size_t i = 0; i < 16U; i++) blk[i] ^= x[i];
            aes128_ecb_rk(rk, blk, x);
        }
    }

    /* Plaintext blocks */
    size_t pos = 0;
    while (pos < pt_len)
    {
        uint8_t blk[16] = {0};
        size_t chunk = ((pt_len - pos) < 16U) ? (pt_len - pos) : 16U;
        memcpy(blk, &pt[pos], chunk);
        pos += chunk;
        for (size_t i = 0; i < 16U; i++) blk[i] ^= x[i];
        aes128_ecb_rk(rk, blk, x);
    }

    memcpy(tag8, x, 8);
}

static void ccm_ctr_crypt_rk(const uint32_t rk[44], const uint8_t nonce[13],
                             const uint8_t *in, uint8_t *out, size_t len,
                             uint8_t s0_out[16])
{
    uint8_t a[16];
    a[0] = 0x01U; /* L - 1 = 2 - 1 */
    memcpy(&a[1], nonce, 13);
    a[14] = 0x00U;
    a[15] = 0x00U;
    aes128_ecb_rk(rk, a, s0_out);

    uint16_t ctr = 1U;
    size_t pos = 0;
    while (pos < len)
    {
        uint8_t s[16];
        a[14] = (uint8_t)((ctr >> 8) & 0xFFU);
        a[15] = (uint8_t)(ctr & 0xFFU);
        aes128_ecb_rk(rk, a, s);
        size_t chunk = ((len - pos) < 16U) ? (len - pos) : 16U;
        for (size_t i = 0; i < chunk; i++)
        {
            out[pos + i] = in[pos + i] ^ s[i];
        }
        pos += chunk;
        ctr++;
    }
}

static bool ccm_star_decrypt_rk(const uint32_t rk[44], const uint8_t nonce[13],
                                const uint8_t *aad, size_t aad_len,
                                const uint8_t *ct_mic, size_t ct_mic_len,
                                uint8_t *pt_out)
{
    if (ct_mic_len < 8U || aad_len >= 0xFF00U)
    {
        return false;
    }
    size_t pt_len = ct_mic_len - 8U;
    uint8_t s0[16], tag_calc[8];
    ccm_ctr_crypt_rk(rk, nonce, ct_mic, pt_out, pt_len, s0);
    ccm_cbc_mac_rk(rk, nonce, aad, aad_len, pt_out, pt_len, tag_calc);

    uint8_t diff = 0;
    for (size_t i = 0; i < 8U; i++)
    {
        diff |= (uint8_t)((tag_calc[i] ^ s0[i]) ^ ct_mic[pt_len + i]);
    }
    return (diff == 0U);
}

bool dltdoa_aes128_ccm_star_encrypt(const uint8_t key[16], const uint8_t nonce[13],
                                    const uint8_t *aad, size_t aad_len,
                                    const uint8_t *pt, size_t pt_len,
                                    uint8_t *ct_mic_out)
{
    if (aad_len >= 0xFF00U || pt_len >= 0xFFFFU)
    {
        return false;
    }
    uint32_t rk[44];
    uint8_t tag[8], s0[16];
    aes_key_expand(key, rk);
    ccm_cbc_mac_rk(rk, nonce, aad, aad_len, pt, pt_len, tag);
    ccm_ctr_crypt_rk(rk, nonce, pt, ct_mic_out, pt_len, s0);
    for (size_t i = 0; i < 8U; i++)
    {
        ct_mic_out[pt_len + i] = tag[i] ^ s0[i];
    }
    return true;
}

bool dltdoa_aes128_ccm_star_decrypt(const uint8_t key[16], const uint8_t nonce[13],
                                    const uint8_t *aad, size_t aad_len,
                                    const uint8_t *ct_mic, size_t ct_mic_len,
                                    uint8_t *pt_out)
{
    uint32_t rk[44];
    aes_key_expand(key, rk);
    return ccm_star_decrypt_rk(rk, nonce, aad, aad_len, ct_mic, ct_mic_len, pt_out);
}

/* =========================================================================
 * Crypto Session State & Auto-Locking Probe
 * ========================================================================= */

typedef struct
{
    bool     initialized;
    uint32_t session_id;
    uint8_t  config_digest[16];
    uint8_t  data_prt_key[16];
    uint8_t  payload_key[2][16];  /* [0]: digest[4..15]||0 (96 LSB), [1]: digest[0..11]||0 */
    uint32_t payload_rk[2][44];   /* Pre-expanded 32-bit T-table AES-128 round keys */
    uint8_t  auth_key[16];
    uint32_t phy_sts_index_init;

    /* Auto-locked wire conventions verified via 64-bit MIC */
    bool     locked;
    uint8_t  lock_key_idx;       /* 0 or 1 */
    uint8_t  lock_addr_le;       /* 0=BE (00..hi lo), 1=LE (00..lo hi) */
    uint8_t  lock_idx_le;        /* 0=BE, 1=LE */
    uint8_t  lock_aad_extra;     /* 0=after HT1, 2=after PIE hdr */
    uint8_t  last_slot_hint;     /* Last matched slot index for O(1) sequential decrypt */
} dltdoa_crypto_ctx_t;

static dltdoa_crypto_ctx_t s_crypto;
static uint8_t s_pt_buf[DLTDOA_RX_BUF_SIZE];
static uint32_t s_dump_count = 0;

void dltdoa_crypto_init(uint32_t session_id)
{
    static const uint8_t k_static_sts_key[16] = "StaticTSStaticTS";
    static const uint8_t k_lbl_datapr[8]      = "DataPrtK";
    static const uint8_t k_lbl_derpay[8]      = "DerPaylK";
    static const uint8_t k_lbl_dataau[8]      = "DataAuth"; /* fallback check below */
    static const uint8_t k_lbl_stsind[8]      = "StsIndIn";
    uint8_t lbl_auth[8] = {'D','a','t','a','A','u','t','h'};
    (void)k_lbl_dataau;

    memset(&s_crypto, 0, sizeof(s_crypto));
    s_crypto.session_id = session_id;

    dltdoa_fira_build_config_digest(session_id,
                                    (uint8_t)DLTDOA_CHANNEL,
                                    (uint16_t)DLTDOA_SLOT_DURATION_US,
                                    (uint8_t)DLTDOA_PREAMBLE_CODE,
                                    (uint8_t)DLTDOA_SFD_ID,
                                    s_crypto.config_digest);

    dltdoa_fira_kdf(k_static_sts_key, k_lbl_datapr, s_crypto.config_digest, s_crypto.data_prt_key);

    /* Primary: configDigest[0:95] (96 LSB = bytes 4..15 BE) || cryptoStsIndex(0) */
    uint8_t ctx0[16] = {0};
    memcpy(&ctx0[0], &s_crypto.config_digest[4], 12);
    dltdoa_fira_kdf(s_crypto.data_prt_key, k_lbl_derpay, ctx0, s_crypto.payload_key[0]);

    /* Fallback: configDigest bytes 0..11 || cryptoStsIndex(0) */
    uint8_t ctx1[16] = {0};
    memcpy(&ctx1[0], &s_crypto.config_digest[0], 12);
    dltdoa_fira_kdf(s_crypto.data_prt_key, k_lbl_derpay, ctx1, s_crypto.payload_key[1]);

    aes_key_expand(s_crypto.payload_key[0], s_crypto.payload_rk[0]);
    aes_key_expand(s_crypto.payload_key[1], s_crypto.payload_rk[1]);
    s_crypto.last_slot_hint = 0xFFU;

    /* Authentication key ("DataAuthK" -> 8-byte FiRa label is "DataAutK" or "DataAuth") */
    lbl_auth[7] = 'K'; /* "DataAutK" per FiRa Fig 5.4 / "DataAuthK" truncated? FiRa uses 8B "DataAuth" or "DerAuthI" */
    dltdoa_fira_kdf(k_static_sts_key, lbl_auth, s_crypto.config_digest, s_crypto.auth_key);

    uint8_t sts_init_buf[16];
    dltdoa_fira_kdf(s_crypto.data_prt_key, k_lbl_stsind, s_crypto.config_digest, sts_init_buf);
    s_crypto.phy_sts_index_init =
        (((uint32_t)sts_init_buf[12] << 24) |
         ((uint32_t)sts_init_buf[13] << 16) |
         ((uint32_t)sts_init_buf[14] << 8)  |
         ((uint32_t)sts_init_buf[15])) & 0x7FFFFFFFUL;

    s_crypto.initialized = true;
}

/* =========================================================================
 * Helper Read / Decode Primitives
 * ========================================================================= */

static inline uint16_t rd_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t rd_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0])       |
           ((uint32_t)p[1] << 8)  |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline uint64_t rd_u40_le(const uint8_t *p)
{
    return ((uint64_t)p[0])       |
           ((uint64_t)p[1] << 8)  |
           ((uint64_t)p[2] << 16) |
           ((uint64_t)p[3] << 24) |
           ((uint64_t)p[4] << 32);
}

static inline uint64_t rd_u64_le(const uint8_t *p)
{
    return (uint64_t)rd_u32_le(p) | ((uint64_t)rd_u32_le(p + 4) << 32);
}

static inline bool is_fira_oui(const uint8_t *p)
{
    /* FiRa OUI 0x5A18FF: LSB-first on air = FF 18 5A; also accept BE 5A 18 FF */
    return (p[0] == 0xFFU && p[1] == 0x18U && p[2] == 0x5AU) ||
           (p[0] == 0x5AU && p[1] == 0x18U && p[2] == 0xFFU);
}

void dltdoa_decode_relative_loc10(const uint8_t loc[10],
                                  int32_t *x_mm, int32_t *y_mm, int32_t *z_mm)
{
    /* Matches Qorvo/FiRa 2.0 80-bit relative coordinate packing (28b X, 28b Y, 24b Z in mm):
     * X: loc[0..2] = x[23:0] LE, upper nibble of loc[3] = x[27:24]
     * Y: nibble-shifted across loc[3..6]
     * Z: loc[7..9] = z[23:0] LE */
    uint32_t ux = ((uint32_t)loc[0]) |
                  ((uint32_t)loc[1] << 8) |
                  ((uint32_t)loc[2] << 16) |
                  ((uint32_t)((loc[3] >> 4) & 0x0FU) << 24);
    if (ux & 0x08000000UL) ux |= 0xF0000000UL;

    uint8_t yb0 = (uint8_t)(((loc[3] & 0x0FU) << 4) | ((loc[4] >> 4) & 0x0FU));
    uint8_t yb1 = (uint8_t)(((loc[4] & 0x0FU) << 4) | ((loc[5] >> 4) & 0x0FU));
    uint8_t yb2 = (uint8_t)(((loc[5] & 0x0FU) << 4) | ((loc[6] >> 4) & 0x0FU));
    uint8_t yn3 = (uint8_t)(loc[6] & 0x0FU);
    uint32_t uy = ((uint32_t)yb0) |
                  ((uint32_t)yb1 << 8) |
                  ((uint32_t)yb2 << 16) |
                  ((uint32_t)yn3 << 24);
    if (uy & 0x08000000UL) uy |= 0xF0000000UL;

    uint32_t uz = ((uint32_t)loc[7]) |
                  ((uint32_t)loc[8] << 8) |
                  ((uint32_t)loc[9] << 16);
    if (uz & 0x00800000UL) uz |= 0xFF000000UL;

    *x_mm = (int32_t)ux;
    *y_mm = (int32_t)uy;
    *z_mm = (int32_t)uz;
}

static void build_ccm_nonce(uint16_t src_mac, uint32_t crypto_idx, uint8_t sec_level,
                            uint8_t addr_le, uint8_t idx_le, uint8_t nonce[13])
{
    memset(nonce, 0, 13);
    if (addr_le)
    {
        nonce[6] = (uint8_t)(src_mac & 0xFFU);
        nonce[7] = (uint8_t)((src_mac >> 8) & 0xFFU);
    }
    else
    {
        nonce[6] = (uint8_t)((src_mac >> 8) & 0xFFU);
        nonce[7] = (uint8_t)(src_mac & 0xFFU);
    }

    if (idx_le)
    {
        nonce[8]  = (uint8_t)(crypto_idx & 0xFFU);
        nonce[9]  = (uint8_t)((crypto_idx >> 8) & 0xFFU);
        nonce[10] = (uint8_t)((crypto_idx >> 16) & 0xFFU);
        nonce[11] = (uint8_t)((crypto_idx >> 24) & 0xFFU);
    }
    else
    {
        nonce[8]  = (uint8_t)((crypto_idx >> 24) & 0xFFU);
        nonce[9]  = (uint8_t)((crypto_idx >> 16) & 0xFFU);
        nonce[10] = (uint8_t)((crypto_idx >> 8) & 0xFFU);
        nonce[11] = (uint8_t)(crypto_idx & 0xFFU);
    }
    nonce[12] = sec_level;
}

static bool try_decrypt_with_params(const uint8_t *psdu, size_t psdu_len,
                                    size_t ht1_end, uint16_t src_mac,
                                    uint8_t sec_level, uint32_t phy_sts_idx,
                                    uint8_t key_idx, uint8_t addr_le,
                                    uint8_t idx_le, uint8_t aad_extra,
                                    uint8_t *pt_out, size_t *pt_len_out,
                                    uint8_t *slot_out)
{
    size_t aad_len = ht1_end + aad_extra;
    if (aad_len + 8U > psdu_len)
    {
        return false;
    }
    size_t ct_mic_len = psdu_len - aad_len;
    if (ct_mic_len > DLTDOA_RX_BUF_SIZE)
    {
        return false;
    }

    /* FiRa 2.0/3.0 Static STS (`sts_config = 0`):
     * In Universal Anchor FW (`dltdoa_anchor.c`), `cryptoStsIndex` in CCM* nonce is ALWAYS the
     * intra-round slot index `0..9` (0=Poll, 1..8=Responders, n_resp+1=Final up to slot 9),
     * across ALL 12 Rounds R0..R11! Also keep legacy 10..24 & phyStsIndex at the tail. */
    uint16_t dst_mac = (psdu_len >= 4U && psdu[0] == 0xADU && psdu[1] == 0x86U) ? rd_u16_le(&psdu[2]) : 0U;
    uint32_t cands[28];
    uint8_t  n_cands = 0U;

    /* Broadcast dst_mac == 0xFFFF is ALWAYS Poll (slot 0) or Final (slot n_resp+1) -> check slot 0 FIRST! */
    if (dst_mac == 0xFFFFU)
    {
        cands[n_cands++] = 0U;
    }

    if (s_crypto.locked && s_crypto.last_slot_hint != 0xFFU)
    {
        uint8_t h = (uint8_t)(s_crypto.last_slot_hint % DLTDOA_SLOTS_PER_RR);
        uint8_t s1 = (uint8_t)((h + 1U) % DLTDOA_SLOTS_PER_RR);
        uint8_t s2 = (uint8_t)((h + 2U) % DLTDOA_SLOTS_PER_RR);
        if (s1 != 0U || dst_mac != 0xFFFFU) cands[n_cands++] = s1;
        if (s2 != 0U || dst_mac != 0xFFFFU) cands[n_cands++] = s2;
    }

    for (uint8_t s = 0U; s < DLTDOA_SLOTS_PER_RR; s++)
    {
        bool dup = false;
        for (uint8_t j = 0U; j < n_cands; j++)
        {
            if (cands[j] == s) { dup = true; break; }
        }
        if (!dup) cands[n_cands++] = s;
    }
    static const uint8_t k_legacy_multi_slots[10] = { 10U, 11U, 12U, 13U, 14U, 20U, 21U, 22U, 23U, 24U };
    for (uint8_t i = 0U; i < 10U; i++)
    {
        cands[n_cands++] = k_legacy_multi_slots[i];
    }
    cands[n_cands++] = phy_sts_idx;
    if ((phy_sts_idx & 0x7FFFFFFFUL) != phy_sts_idx)
    {
        cands[n_cands++] = phy_sts_idx & 0x7FFFFFFFUL;
    }

    uint8_t nonce[13];
    const uint32_t *rk = s_crypto.payload_rk[key_idx];
    for (uint8_t c = 0; c < n_cands; c++)
    {
        build_ccm_nonce(src_mac, cands[c], sec_level, addr_le, idx_le, nonce);
        if (ccm_star_decrypt_rk(rk, nonce, psdu, aad_len,
                                &psdu[aad_len], ct_mic_len,
                                pt_out))
        {
            *pt_len_out = ct_mic_len - 8U;
            *slot_out = (cands[c] <= 24U) ? (uint8_t)cands[c] : 0xFFU;
            s_crypto.last_slot_hint = *slot_out;
            return true;
        }
    }
    return false;
}

static void dump_hex_rtt(const char *tag, const uint8_t *buf, size_t len)
{
#if DLTDOA_VERBOSE_DUMP && !defined(DLTDOA_HOST_TEST)
    DLTDOA_LOG("[DLTDOA] %s (%uB):", tag, (unsigned)len);
    size_t max_b = (len > 64U) ? 64U : len;
    for (size_t i = 0; i < max_b; i++)
    {
        DLTDOA_LOG(" %02X", buf[i]);
    }
    if (len > max_b) DLTDOA_LOG(" ...");
    DLTDOA_LOG("\r\n");
#else
    (void)tag; (void)buf; (void)len;
#endif
}

/* =========================================================================
 * IEEE 802.15.4-2020 + FiRa 2.0 DL-TDoA PSDU Parser
 * ========================================================================= */

static bool parse_fira_dtm_payload(const uint8_t *pie, size_t pie_len,
                                   uint8_t aad_extra, dltdoa_dtm_t *out)
{
    size_t pos = 0;

    /* If outer PIE header was NOT absorbed into AAD, unwrap PIE header(s) */
    if (aad_extra == 0U)
    {
        while (pos + 2U <= pie_len)
        {
            uint16_t hdr = rd_u16_le(&pie[pos]);
            uint16_t len = hdr & 0x07FFU;
            uint8_t  gid = (uint8_t)((hdr >> 11) & 0x0FU);
            uint8_t  typ = (uint8_t)((hdr >> 15) & 0x01U);
            pos += 2U;

            if (typ != 1U)
            {
                return false;
            }
            if (gid == 0x0FU) /* Payload Termination IE */
            {
                return false;
            }
            if (pos + len > pie_len)
            {
                return false;
            }

            if (gid == 0x02U) /* Vendor Specific Payload IE */
            {
                pie = &pie[pos];
                pie_len = len;
                pos = 0;
                break;
            }
            if (gid == 0x01U) /* MLME IE containing Nested IEs */
            {
                size_t npos = 0;
                const uint8_t *mlme = &pie[pos];
                while (npos + 2U <= len)
                {
                    uint16_t nh = rd_u16_le(&mlme[npos]);
                    uint8_t  ntyp = (uint8_t)((nh >> 15) & 0x01U);
                    uint16_t nlen = ntyp ? (nh & 0x07FFU) : (nh & 0x00FFU);
                    uint8_t  nid  = ntyp ? (uint8_t)((nh >> 11) & 0x0FU) : (uint8_t)((nh >> 8) & 0x7FU);
                    npos += 2U;
                    if (npos + nlen > len) break;
                    if ((ntyp == 1U && nid == 0x08U) || (ntyp == 0U && nlen >= 6U && is_fira_oui(&mlme[npos])))
                    {
                        pie = &mlme[npos];
                        pie_len = nlen;
                        pos = 0;
                        goto found_vendor_pie;
                    }
                    npos += nlen;
                }
            }
            pos += len;
        }
    }

found_vendor_pie:
    /* Locate FiRa OUI (3 bytes: FF 18 5A) at start of Vendor PIE */
    if (pie_len < 12U || !is_fira_oui(pie))
    {
        return false;
    }

    const uint8_t *msg = &pie[3];
    size_t msg_len = pie_len - 3U;
    size_t off = 0;

    /* FiRa Message Header (Byte 0 after OUI FF 18 5A):
     * - Live FiRa 2.0 MAC OWR format (verified on QM35):
     *     low nibble = 0x7 (OWR Message), high nibble = OWR Message Type:
     *       0x27 = Poll DTM, 0x37 = Response DTM, 0x47 = Final DTM
     * - Also accept legacy direct IDs (0x0B/0x0C/0x0D) or 2-byte (0x07 + owr_type). */
    uint8_t msg_hdr = msg[off++];
    uint8_t id_low  = msg_hdr & 0x0FU;
    uint8_t id_high = (uint8_t)((msg_hdr >> 4) & 0x0FU);
    bool qm35_mac_format = false;

    if (id_low == 0x07U && id_high >= 0x02U && id_high <= 0x04U)
    {
        /* Exact QM35 / FiRa 2.0 MAC OWR DTM format (0x27 Poll, 0x37 Resp, 0x47 Final) */
        qm35_mac_format = true;
        if (id_high == 0x02U)      out->msg_type = DLTDOA_MSG_POLL;
        else if (id_high == 0x03U) out->msg_type = DLTDOA_MSG_RESP;
        else                       out->msg_type = DLTDOA_MSG_FINAL;
    }
    else if (id_low == 0x07U && id_high == 0x00U)
    {
        if (off >= msg_len) return false;
        uint8_t owr_type = msg[off++];
        if (owr_type == 0x01U || owr_type == 0x00U)      out->msg_type = DLTDOA_MSG_POLL;
        else if (owr_type == 0x02U)                      out->msg_type = DLTDOA_MSG_RESP;
        else if (owr_type == 0x03U)                      out->msg_type = DLTDOA_MSG_FINAL;
        else                                             return false;
    }
    else if (msg_hdr == 0x0BU) out->msg_type = DLTDOA_MSG_POLL;
    else if (msg_hdr == 0x0CU) out->msg_type = DLTDOA_MSG_RESP;
    else if (msg_hdr == 0x0DU) out->msg_type = DLTDOA_MSG_FINAL;
    else return false;

    if (qm35_mac_format)
    {
        /* Verified live QM35 FiRa 2.0 DL-TDoA DTM layout (after 1B msg_hdr):
         *   [0..1] msg_ctrl (2B LE):
         *          - Poll:  b0 = n_responders (low 4b), b1 = flags (bit2=common_tb, bit3=64b_tx)
         *          - Resp:  b0 = 0, b1 = flags (bit2=common_tb, bit3=64b_tx, bit6=cfo_present)
         *          - Final: b0 = n_resp<<6, b1 = flags (bit2=common_tb, bit3=64b_tx)
         *   [2..3] dt_ctrl (2B LE): b2 bits[1:0] = loc_present (2=Relative 1+10B), b3 = round_idx
         *   [4..5] block_idx (2B LE)
         *   [6..]  tx_timestamp (8B if 64-bit, 5B if 40-bit)
         *   Followed by:
         *     Poll:  n_resp * 2B short MACs, then optional [0x01 + 10B Relative 3D Loc]
         *     Resp:  4B reply_time + (2B cfo if bit6), then optional [0x01 + 10B Relative 3D Loc]
         *     Final: n_resp * (2B MAC + 4B reply_time) */
        if (off + 6U > msg_len) return false;
        uint8_t mc0 = msg[off++];
        uint8_t mc1 = msg[off++];
        uint8_t dc0 = msg[off++];
        uint8_t dc1 = msg[off++];

        out->common_time_base = (mc1 & 0x04U) != 0U;
        out->tx_ts_bytes      = (mc1 & 0x08U) ? 8U : 5U;
        out->round_idx        = dc1;
        out->block_idx        = rd_u16_le(&msg[off]);
        off += 2U;

        if (off + out->tx_ts_bytes > msg_len) return false;
        out->tx_ts_ticks = (out->tx_ts_bytes == 8U) ? rd_u64_le(&msg[off]) : rd_u40_le(&msg[off]);
        off += out->tx_ts_bytes;

        out->has_location = false;
        uint8_t loc_flag = dc0 & 0x03U;

        if (out->msg_type == DLTDOA_MSG_POLL)
        {
            uint8_t n_resp = mc0 & 0x0FU;
            off += (size_t)n_resp * 2U;
        }
        else if (out->msg_type == DLTDOA_MSG_RESP)
        {
            if (off + 4U <= msg_len)
            {
                out->reply_time_ticks = rd_u32_le(&msg[off]);
                off += 4U;
            }
            if ((mc1 & 0x40U) && (off + 2U <= msg_len))
            {
                off += 2U; /* 2-byte CFO field */
            }
        }

        if (loc_flag == 2U && (off + 11U <= msg_len) && msg[off] == 0x01U)
        {
            dltdoa_decode_relative_loc10(&msg[off + 1U], &out->x_mm, &out->y_mm, &out->z_mm);
            out->has_location = true;
        }
        else if (loc_flag == 2U && (off + 10U <= msg_len))
        {
            dltdoa_decode_relative_loc10(&msg[off], &out->x_mm, &out->y_mm, &out->z_mm);
            out->has_location = true;
        }
        return true;
    }

    /* Fallback generic layout: Message Control (2B LE) + Block Index (2B LE) + Round Index (1B) */
    if (off + 5U > msg_len)
    {
        return false;
    }
    uint16_t msg_ctrl = rd_u16_le(&msg[off]);
    off += 2U;

    out->common_time_base = (msg_ctrl & 0x0001U) != 0U;
    uint8_t ts_len_bits = (uint8_t)((msg_ctrl >> 1) & 0x03U);
    out->tx_ts_bytes = (ts_len_bits == 1U) ? 8U : 5U;
    uint8_t loc_type = (uint8_t)((msg_ctrl >> 3) & 0x03U);

    out->block_idx = rd_u16_le(&msg[off]);
    off += 2U;
    out->round_idx = msg[off++];

    /* TX Timestamp (5B = 40-bit or 8B = 64-bit) */
    if (off + out->tx_ts_bytes > msg_len)
    {
        return false;
    }
    if (out->tx_ts_bytes == 8U)
    {
        out->tx_ts_ticks = rd_u64_le(&msg[off]);
    }
    else
    {
        out->tx_ts_ticks = rd_u40_le(&msg[off]);
    }
    off += out->tx_ts_bytes;

    /* Optional DT-Anchor Location: 1=WGS-84 (12B), 2=Relative (10B) */
    out->has_location = false;
    if (loc_type == 2U && (off + 10U <= msg_len))
    {
        dltdoa_decode_relative_loc10(&msg[off], &out->x_mm, &out->y_mm, &out->z_mm);
        out->has_location = true;
        off += 10U;
    }
    else if (loc_type == 1U && (off + 12U <= msg_len))
    {
        off += 12U;
    }

    /* Optional Response DTM Reply Time (4B LE) */
    if (out->msg_type == DLTDOA_MSG_RESP && (off + 4U <= msg_len))
    {
        out->reply_time_ticks = rd_u32_le(&msg[off]);
    }

    return true;
}

bool dltdoa_parse_and_decrypt_psdu(const uint8_t *psdu, size_t psdu_len,
                                   uint64_t rx_ts_ticks, dltdoa_dtm_t *out_dtm)
{
    if (!s_crypto.initialized || psdu == NULL || out_dtm == NULL || psdu_len < 16U)
    {
        return false;
    }

    memset(out_dtm, 0, sizeof(*out_dtm));
    out_dtm->rx_ts_ticks = rx_ts_ticks;

    /* --- 1. Parse IEEE 802.15.4-2020 MHR (Multipurpose type=5 OR Data type=1) --- */
    size_t pos = 0;
    uint16_t fcf = rd_u16_le(&psdu[pos]);
    uint8_t frame_type = (uint8_t)(fcf & 0x07U);

    bool sec_en       = false;
    bool seq_suppress = false;
    bool ie_present   = false;
    bool has_dst_pan  = false;
    bool has_src_pan  = false;
    uint8_t dst_mode  = 0;
    uint8_t src_mode  = 0;

    if (frame_type == 5U)
    {
        /* IEEE 802.15.4-2020 Multipurpose Frame (used by FiRa 2.0 / QM35, e.g. FCF=0x86AD) */
        bool long_fcf = (fcf & (1U << 3)) != 0U;
        pos += long_fcf ? 2U : 1U;
        dst_mode = (uint8_t)((fcf >> 4) & 0x03U);
        src_mode = (uint8_t)((fcf >> 6) & 0x03U);
        if (long_fcf)
        {
            has_dst_pan  = (fcf & (1U << 8))  != 0U;
            sec_en       = (fcf & (1U << 9))  != 0U;
            seq_suppress = (fcf & (1U << 10)) != 0U;
            ie_present   = (fcf & (1U << 15)) != 0U;
        }
    }
    else
    {
        /* Standard IEEE 802.15.4-2020 Data Frame */
        pos += 2U;
        sec_en        = (fcf & (1U << 3)) != 0U;
        bool pan_comp = (fcf & (1U << 6)) != 0U;
        seq_suppress  = (fcf & (1U << 8)) != 0U;
        ie_present    = (fcf & (1U << 9)) != 0U;
        dst_mode      = (uint8_t)((fcf >> 10) & 0x03U);
        src_mode      = (uint8_t)((fcf >> 14) & 0x03U);

        if (dst_mode == 0U && src_mode == 0U)      has_dst_pan = pan_comp;
        else if (dst_mode != 0U && src_mode == 0U) has_dst_pan = !pan_comp;
        else if (dst_mode == 0U && src_mode != 0U) has_src_pan = !pan_comp;
        else if (dst_mode == 3U && src_mode == 3U) has_dst_pan = !pan_comp;
        else { has_dst_pan = true; has_src_pan = !pan_comp; }
    }

    if (!ie_present)
    {
        return false;
    }
    if (!seq_suppress)
    {
        if (pos + 1U > psdu_len) return false;
        pos += 1U;
    }

    if (has_dst_pan) pos += 2U;
    if (dst_mode == 2U) pos += 2U;
    else if (dst_mode == 3U) pos += 8U;

    if (has_src_pan) pos += 2U;
    if (src_mode == 2U)
    {
        if (pos + 2U > psdu_len) return false;
        out_dtm->src_mac = rd_u16_le(&psdu[pos]);
        pos += 2U;
    }
    else if (src_mode == 3U)
    {
        if (pos + 8U > psdu_len) return false;
        out_dtm->src_mac = rd_u16_le(&psdu[pos]);
        pos += 8U;
    }
    else
    {
        return false;
    }

    /* --- 2. Parse Auxiliary Security Header --- */
    uint8_t sec_level = 0x06U;
    if (sec_en)
    {
        if (pos + 1U > psdu_len) return false;
        uint8_t sc = psdu[pos++];
        sec_level = sc & 0x07U;
        uint8_t key_id_mode = (sc >> 3) & 0x03U;
        bool fc_suppress = (sc & (1U << 5)) != 0U;

        if (!fc_suppress) pos += 4U;
        if (key_id_mode == 1U) pos += 1U;
        else if (key_id_mode == 2U) pos += 5U;
        else if (key_id_mode == 3U) pos += 9U;
        if (pos > psdu_len) return false;
    }

    /* --- 3. Parse Plaintext Header IEs (HIEs) until HT1 (0x7E) --- */
    bool found_fira_hie = false;
    bool found_ht1 = false;
    while (pos + 2U <= psdu_len)
    {
        uint16_t h = rd_u16_le(&psdu[pos]);
        uint8_t  hlen = (uint8_t)(h & 0x7FU);
        uint8_t  hid  = (uint8_t)((h >> 7) & 0xFFU);
        uint8_t  htyp = (uint8_t)((h >> 15) & 0x01U);
        pos += 2U;

        if (htyp != 0U)
        {
            /* Reached PIE directly without HT1 */
            pos -= 2U;
            break;
        }
        if (pos + hlen > psdu_len) return false;

        if (hid == 0x7EU) /* HT1: PIE follows */
        {
            pos += hlen;
            found_ht1 = true;
            break;
        }
        if (hid == 0x7FU) /* HT2: MAC Payload follows */
        {
            pos += hlen;
            break;
        }
        if (hid == 0x00U && hlen >= 11U && is_fira_oui(&psdu[pos]))
        {
            /* FiRa Vendor Specific HIE: OUI(3) + SessionID(4 LE) + phyStsIndex(4 LE) */
            out_dtm->session_id    = rd_u32_le(&psdu[pos + 3U]);
            out_dtm->phy_sts_index = rd_u32_le(&psdu[pos + 7U]);
            found_fira_hie = true;
        }
        pos += hlen;
    }

    if (found_fira_hie && out_dtm->session_id != s_crypto.session_id)
    {
        return false; /* Belongs to another FiRa session */
    }

    size_t ht1_end = pos;
#if DLTDOA_VERBOSE_DUMP
    if (s_dump_count < 8U)
    {
        DLTDOA_LOG("[DLTDOA] RX MAC=0x%04X len=%u sec=%u sid=0x%08lX sts=%lu ht1=%u\r\n",
                   out_dtm->src_mac, (unsigned)psdu_len, (unsigned)sec_en,
                   (unsigned long)out_dtm->session_id,
                   (unsigned long)out_dtm->phy_sts_index, (unsigned)found_ht1);
        dump_hex_rtt("RAW_PSDU", psdu, psdu_len);
    }
#else
    (void)found_ht1;
    (void)dump_hex_rtt;
#endif

    /* --- 4. Decrypt PIE via AES-128-CCM* (ENC-MIC-64) --- */
    const uint8_t *pie_pt = NULL;
    size_t pie_pt_len = 0;
    uint8_t used_aad_extra = 0;
    uint8_t matched_slot = 0xFFU;

    if (!sec_en)
    {
        pie_pt = &psdu[ht1_end];
        pie_pt_len = psdu_len - ht1_end;
    }
    else
    {
        bool ok = false;
        if (s_crypto.locked)
        {
            ok = try_decrypt_with_params(psdu, psdu_len, ht1_end, out_dtm->src_mac,
                                         sec_level, out_dtm->phy_sts_index,
                                         s_crypto.lock_key_idx, s_crypto.lock_addr_le,
                                         s_crypto.lock_idx_le, s_crypto.lock_aad_extra,
                                         s_pt_buf, &pie_pt_len, &matched_slot);
            if (ok)
            {
                used_aad_extra = s_crypto.lock_aad_extra;
            }
        }
        else
        {
            for (uint8_t k = 0; k < 2U && !ok; k++)
            {
                for (uint8_t ae = 0; ae <= 2U && !ok; ae += 2U)
                {
                    for (uint8_t al = 0; al < 2U && !ok; al++)
                    {
                        for (uint8_t il = 0; il < 2U && !ok; il++)
                        {
                            if (try_decrypt_with_params(psdu, psdu_len, ht1_end, out_dtm->src_mac,
                                                        sec_level, out_dtm->phy_sts_index,
                                                        k, al, il, ae,
                                                        s_pt_buf, &pie_pt_len, &matched_slot))
                            {
                                ok = true;
                                used_aad_extra = ae;
                                s_crypto.locked         = true;
                                s_crypto.lock_key_idx   = k;
                                s_crypto.lock_addr_le   = al;
                                s_crypto.lock_idx_le    = il;
                                s_crypto.lock_aad_extra = ae;
                                DLTDOA_LOG("[DLTDOA] CRYPTO LOCKED! key=%u addr_le=%u idx_le=%u aad_extra=%u slot=%u\r\n",
                                           k, al, il, ae, matched_slot);
                            }
                        }
                    }
                }
            }
        }

        if (!ok)
        {
#if DLTDOA_VERBOSE_DUMP
            if (s_dump_count < 8U)
            {
                DLTDOA_LOG("[DLTDOA] CCM* MIC fail (MAC=0x%04X)\r\n", out_dtm->src_mac);
                s_dump_count++;
            }
#endif
            return false;
        }
        pie_pt = s_pt_buf;
    }

    out_dtm->slot_hint = matched_slot;

#if DLTDOA_VERBOSE_DUMP
    if (s_dump_count < 8U)
    {
        dump_hex_rtt("DEC_PIE", pie_pt, pie_pt_len);
        s_dump_count++;
    }
#endif

    /* --- 5. Parse FiRa DL-TDoA DTM --- */
    return parse_fira_dtm_payload(pie_pt, pie_pt_len, used_aad_extra, out_dtm);
}

/* =========================================================================
 * 2D Levenberg-Marquardt TDoA Solver (with 3D anchor height & CFO scaling)
 * ========================================================================= */

static inline int64_t diff_ts40(uint64_t a, uint64_t b)
{
    uint64_t d = (a - b) & DLTDOA_TS40_MASK;
    if (d & (DLTDOA_TS40_MOD >> 1))
    {
        return (int64_t)d - (int64_t)DLTDOA_TS40_MOD;
    }
    return (int64_t)d;
}

static inline double clamp_d(double v, double lo, double hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline float clamp_f(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline double meas_eff_rssi(const dltdoa_meas_t *m, double fallback_dbm)
{
    if (m != NULL && isfinite(m->eff_rssi_dbm) && m->eff_rssi_dbm < 0.0 && m->eff_rssi_dbm > -125.0)
    {
        return m->eff_rssi_dbm;
    }
    return fallback_dbm;
}

static void compute_wls_weights(const dltdoa_meas_t *ref,
                                const dltdoa_meas_t *meas,
                                const uint8_t *idx_map,
                                uint8_t n_eq,
                                double *out_w)
{
    if (n_eq == 0U) return;
    double ref_rssi = meas_eff_rssi(ref, -82.0);
    double sum_w = 0.0;
    for (uint8_t e = 0; e < n_eq; e++)
    {
        double obs_rssi = meas_eff_rssi(&meas[idx_map[e]], -85.0);
        double eff = (obs_rssi < ref_rssi) ? obs_rssi : ref_rssi;
        double t = clamp_d((eff + 103.0) / 16.0, 0.0, 1.0);
        double rw = 0.22 + 0.78 * t * t;
        out_w[e] = rw;
        sum_w += rw;
    }
    if (sum_w <= 1e-6)
    {
        for (uint8_t e = 0; e < n_eq; e++) out_w[e] = 1.0;
        return;
    }
    double scale = (double)n_eq / sum_w;
    for (uint8_t e = 0; e < n_eq; e++) out_w[e] *= scale;
}

static void compute_geom_cov_2d(double h00, double h01, double h11, double sigma_fit,
                                double *out_xx, double *out_xy, double *out_yy)
{
    double reg00 = h00 + 0.04;
    double reg11 = h11 + 0.04;
    double det   = reg00 * reg11 - h01 * h01;
    if (det < 1e-6) det = 1e-6;
    double s2    = sigma_fit * sigma_fit;
    double cxx   = clamp_d(s2 * (reg11 / det), 1e-4, 4.0);
    double cyy   = clamp_d(s2 * (reg00 / det), 1e-4, 4.0);
    double max_o = 0.92 * sqrt(cxx * cyy);
    double cxy   = clamp_d(s2 * (-h01 / det), -max_o, max_o);
    if (out_xx != NULL) *out_xx = cxx;
    if (out_xy != NULL) *out_xy = cxy;
    if (out_yy != NULL) *out_yy = cyy;
}

static bool office_wall_map_applicable(double min_x, double max_x, double min_y, double max_y);
static uint8_t office_wall_count_crossings(float px, float py, float ax, float ay);

static bool solve_tdoa_2d_subset(const dltdoa_meas_t *ref,
                                 const dltdoa_meas_t *meas,
                                 const uint8_t *idx_map,
                                 const double *dd,
                                 uint8_t n_eq,
                                 double tag_z_m,
                                 double b_min_x, double b_max_x,
                                 double b_min_y, double b_max_y,
                                 double prior_x, double prior_y,
                                 double prior_w,
                                 double rssi_seed_x, double rssi_seed_y,
                                 double guess_seed_x, double guess_seed_y,
                                 double *out_x, double *out_y,
                                 double *out_tdoa_rms, double *out_obj_rms,
                                 double *out_h00, double *out_h01, double *out_h11)
{
    double cx = ref->x_m, cy = ref->y_m;
    double amin_x = ref->x_m, amax_x = ref->x_m, amin_y = ref->y_m, amax_y = ref->y_m;
    for (uint8_t e = 0; e < n_eq; e++)
    {
        double ax = meas[idx_map[e]].x_m;
        double ay = meas[idx_map[e]].y_m;
        cx += ax;
        cy += ay;
        if (ax < amin_x) amin_x = ax;
        if (ax > amax_x) amax_x = ax;
        if (ay < amin_y) amin_y = ay;
        if (ay > amax_y) amax_y = ay;
    }
    cx /= (double)(n_eq + 1U);
    cy /= (double)(n_eq + 1U);

    double weights[DLTDOA_MAX_ANCHORS];
    compute_wls_weights(ref, meas, idx_map, n_eq, weights);

    /* 4 distinct seeds matching iOS & Android: Kalman guess, RSSI prior, centroid, and Initiator pos */
    double starts[4][2] = {
        { guess_seed_x, guess_seed_y },
        { rssi_seed_x, rssi_seed_y },
        { cx, cy },
        { ref->x_m, ref->y_m }
    };
    /* Hardware 32-bit FPU float inner LM loop (~50-100x faster than software double on Cortex-M4F!) */
    float f_ref_x = (float)ref->x_m, f_ref_y = (float)ref->y_m, f_dz0 = (float)(tag_z_m - ref->z_m);
    float f_bmin_x = (float)b_min_x, f_bmax_x = (float)b_max_x;
    float f_bmin_y = (float)b_min_y, f_bmax_y = (float)b_max_y;
    float f_px = (float)prior_x, f_py = (float)prior_y, f_w2 = (float)(prior_w * prior_w);
    float f_ax[DLTDOA_MAX_ANCHORS], f_ay[DLTDOA_MAX_ANCHORS], f_adz[DLTDOA_MAX_ANCHORS];
    float f_dd[DLTDOA_MAX_ANCHORS], f_wt[DLTDOA_MAX_ANCHORS];
    float f_cneg2[DLTDOA_MAX_ANCHORS], f_cpos2[DLTDOA_MAX_ANCHORS];
    double ref_r = meas_eff_rssi(ref, -82.0);
    for (uint8_t e = 0; e < n_eq; e++)
    {
        const dltdoa_meas_t *a = &meas[idx_map[e]];
        double obs_r = meas_eff_rssi(a, -85.0);
        float c_neg  = (obs_r <= ref_r - 5.0) ? 0.22f : 0.32f;
        float c_pos  = (ref_r <= obs_r - 5.0) ? 0.22f : 0.32f;
        f_ax[e]    = (float)a->x_m;
        f_ay[e]    = (float)a->y_m;
        f_adz[e]   = (float)(tag_z_m - a->z_m);
        f_dd[e]    = (float)dd[e];
        f_wt[e]    = (float)weights[e];
        f_cneg2[e] = c_neg * c_neg;
        f_cpos2[e] = c_pos * c_pos;
    }

    const bool  allow_cauchy = (n_eq >= 3U); /* >=4 anchors -> redundant equations allow Cauchy NLOS rejection */
    const float f_huber_d    = 0.45f;
    const bool  use_wall_map = office_wall_map_applicable(
        s_has_dyn_bounds ? (s_dyn_min_x + 2.0) : amin_x,
        s_has_dyn_bounds ? (s_dyn_max_x - 2.0) : amax_x,
        s_has_dyn_bounds ? (s_dyn_min_y + 2.0) : amin_y,
        s_has_dyn_bounds ? (s_dyn_max_y - 2.0) : amax_y);

    bool  have_best = false;
    float best_x = (float)cx, best_y = (float)cy, best_tdoa_rms = 1e30f, best_obj_rms = 1e30f, best_rank = 1e30f;
    float best_h00 = 0.0f, best_h01 = 0.0f, best_h11 = 0.0f;

    for (int s = 0; s < 4; s++)
    {
        float x = clamp_f((float)starts[s][0], f_bmin_x, f_bmax_x);
        float y = clamp_f((float)starts[s][1], f_bmin_y, f_bmax_y);
        float lambda = 1e-2f;

        for (int iter = 0; iter < 18; iter++)
        {
            bool use_cauchy = allow_cauchy && (iter >= 5);
            float dx0 = x - f_ref_x;
            float dy0 = y - f_ref_y;
            float r0  = sqrtf(dx0 * dx0 + dy0 * dy0 + f_dz0 * f_dz0);
            if (r0 < 1e-4f) r0 = 1e-4f;
            float inv_r0 = 1.0f / r0;

            float h00 = f_w2, h01 = 0.0f, h11 = f_w2;
            float g0 = -f_w2 * (x - f_px);
            float g1 = -f_w2 * (y - f_py);
            float sum_sq = f_w2 * ((x - f_px) * (x - f_px) + (y - f_py) * (y - f_py));

            for (uint8_t e = 0; e < n_eq; e++)
            {
                float dxi = x - f_ax[e];
                float dyi = y - f_ay[e];
                float dzi = f_adz[e];
                float ri  = sqrtf(dxi * dxi + dyi * dyi + dzi * dzi);
                if (ri < 1e-4f) ri = 1e-4f;
                float inv_ri = 1.0f / ri;

                float we   = f_wt[e];
                float res  = f_dd[e] - (ri - r0);
                float ares = fabsf(res);
                if (use_cauchy)
                {
                    float c2 = (res > 0.0f) ? f_cneg2[e] : f_cpos2[e];
                    float ratio2 = (res * res) / c2;
                    sum_sq += we * c2 * logf(1.0f + ratio2);
                    we /= (1.0f + ratio2);
                }
                else if (allow_cauchy && ares > f_huber_d)
                {
                    sum_sq += we * (2.0f * f_huber_d * ares - f_huber_d * f_huber_d);
                    we *= (f_huber_d / ares);
                }
                else
                {
                    sum_sq += we * res * res;
                }

                float jx = (dxi * inv_ri) - (dx0 * inv_r0);
                float jy = (dyi * inv_ri) - (dy0 * inv_r0);

                h00 += we * jx * jx;
                h01 += we * jx * jy;
                h11 += we * jy * jy;
                g0  += we * jx * res;
                g1  += we * jy * res;
            }

            float a00 = h00 + lambda;
            float a11 = h11 + lambda;
            float det = a00 * a11 - h01 * h01;
            if (fabsf(det) < 1e-10f)
            {
                lambda *= 10.0f;
                continue;
            }

            float inv_det = 1.0f / det;
            float step_x  = ( a11 * g0 - h01 * g1) * inv_det;
            float step_y  = (-h01 * g0 + a00 * g1) * inv_det;

            float step_sq = step_x * step_x + step_y * step_y;
            if (step_sq > 1.0f)
            {
                float sc = 1.0f / sqrtf(step_sq);
                step_x *= sc;
                step_y *= sc;
            }

            float nx = clamp_f(x + step_x, f_bmin_x, f_bmax_x);
            float ny = clamp_f(y + step_y, f_bmin_y, f_bmax_y);

            float ndx0 = nx - f_ref_x, ndy0 = ny - f_ref_y;
            float nr0  = sqrtf(ndx0 * ndx0 + ndy0 * ndy0 + f_dz0 * f_dz0);
            if (nr0 < 1e-4f) nr0 = 1e-4f;
            float new_sq = f_w2 * ((nx - f_px) * (nx - f_px) + (ny - f_py) * (ny - f_py));
            for (uint8_t e = 0; e < n_eq; e++)
            {
                float ndxi = nx - f_ax[e], ndyi = ny - f_ay[e], ndzi = f_adz[e];
                float nri  = sqrtf(ndxi * ndxi + ndyi * ndyi + ndzi * ndzi);
                if (nri < 1e-4f) nri = 1e-4f;
                float r  = f_dd[e] - (nri - nr0);
                float ar = fabsf(r);
                if (use_cauchy)
                {
                    float c2 = (r > 0.0f) ? f_cneg2[e] : f_cpos2[e];
                    new_sq += f_wt[e] * c2 * logf(1.0f + (r * r) / c2);
                }
                else if (allow_cauchy && ar > f_huber_d)
                {
                    new_sq += f_wt[e] * (2.0f * f_huber_d * ar - f_huber_d * f_huber_d);
                }
                else
                {
                    new_sq += f_wt[e] * r * r;
                }
            }

            if (new_sq <= sum_sq)
            {
                x = nx;
                y = ny;
                lambda *= 0.5f;
                if (lambda < 1e-4f) lambda = 1e-4f;
                if ((!allow_cauchy || use_cauchy) && step_sq < 2.5e-5f) break; /* < 5 mm convergence */
            }
            else
            {
                lambda *= 3.0f;
                if (lambda > 1e3f) break;
            }
        }

        /* Evaluate Cauchy/RSSI-weighted TDoA RMS, objective cost, wall-crossing disambiguation, and Fisher matrix */
        float fdx0 = x - f_ref_x, fdy0 = y - f_ref_y;
        float fr0  = sqrtf(fdx0 * fdx0 + fdy0 * fdy0 + f_dz0 * f_dz0);
        if (fr0 < 1e-4f) fr0 = 1e-4f;
        float inv_fr0 = 1.0f / fr0;
        float tdoa_sq = 0.0f, w_sum_eval = 0.0f, rob_obj = f_w2 * ((x - f_px) * (x - f_px) + (y - f_py) * (y - f_py));
        float fh00 = 0.0f, fh01 = 0.0f, fh11 = 0.0f;
        for (uint8_t e = 0; e < n_eq; e++)
        {
            float fdxi = x - f_ax[e], fdyi = y - f_ay[e], fdzi = f_adz[e];
            float fri  = sqrtf(fdxi * fdxi + fdyi * fdyi + fdzi * fdzi);
            if (fri < 1e-4f) fri = 1e-4f;
            float inv_fri = 1.0f / fri;
            float r  = f_dd[e] - (fri - fr0);
            float we = f_wt[e];
            if (allow_cauchy)
            {
                float c2 = (r > 0.0f) ? f_cneg2[e] : f_cpos2[e];
                float ratio2 = (r * r) / c2;
                rob_obj += we * c2 * logf(1.0f + ratio2);
                we /= (1.0f + ratio2);
            }
            else
            {
                rob_obj += we * r * r;
            }
            tdoa_sq    += we * r * r;
            w_sum_eval += we;
            float jx = (fdxi * inv_fri) - (fdx0 * inv_fr0);
            float jy = (fdyi * inv_fri) - (fdy0 * inv_fr0);
            fh00 += we * jx * jx;
            fh01 += we * jx * jy;
            fh11 += we * jy * jy;
        }
        float tdoa_rms = (w_sum_eval > 1e-6f) ? sqrtf(tdoa_sq / w_sum_eval) : 99.0f;
        float obj_rms  = sqrtf(rob_obj / (float)n_eq);
        float wall_pen = 0.0f;
        if (use_wall_map)
        {
            uint8_t ref_cr = office_wall_count_crossings(x, y, f_ref_x, f_ref_y);
            uint16_t tot_cr = ref_cr;
            for (uint8_t e = 0; e < n_eq; e++)
            {
                tot_cr += office_wall_count_crossings(x, y, f_ax[e], f_ay[e]);
            }
            wall_pen = 0.06f * (float)tot_cr;
        }
        float rank_cost = obj_rms + wall_pen;

        if (isfinite(x) && isfinite(y) && isfinite(tdoa_rms) && (!have_best || rank_cost < best_rank))
        {
            have_best     = true;
            best_x        = x;
            best_y        = y;
            best_tdoa_rms = tdoa_rms;
            best_obj_rms  = obj_rms;
            best_rank     = rank_cost;
            best_h00      = fh00;
            best_h01      = fh01;
            best_h11      = fh11;
        }
    }

    if (!have_best)
    {
        return false;
    }
    *out_x        = (double)best_x;
    *out_y        = (double)best_y;
    *out_tdoa_rms = (double)best_tdoa_rms;
    *out_obj_rms  = (double)best_obj_rms;
    if (out_h00 != NULL) *out_h00 = (double)best_h00;
    if (out_h01 != NULL) *out_h01 = (double)best_h01;
    if (out_h11 != NULL) *out_h11 = (double)best_h11;
    return true;
}

static double anc_outside_box(const dltdoa_meas_t *meas, uint8_t count, double px, double py)
{
    double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
    bool any = false;
    for (uint8_t i = 0; i < count && i < DLTDOA_MAX_ANCHORS; i++)
    {
        if (!meas[i].valid || !meas[i].has_coord) continue;
        if (meas[i].x_m < min_x) min_x = meas[i].x_m;
        if (meas[i].x_m > max_x) max_x = meas[i].x_m;
        if (meas[i].y_m < min_y) min_y = meas[i].y_m;
        if (meas[i].y_m > max_y) max_y = meas[i].y_m;
        any = true;
    }
    if (!any) return 0.0;
    double ox = 0.0, oy = 0.0;
    if (px < (min_x - 1.0)) ox += (min_x - 1.0) - px;
    if (px > (max_x + 1.0)) ox += px - (max_x + 1.0);
    if (py < (min_y - 1.0)) oy += (min_y - 1.0) - py;
    if (py > (max_y + 1.0)) oy += py - (max_y + 1.0);
    return hypot(ox, oy);
}

static bool anc_is_wall_clamped_bounds(double px, double py,
                                       double b_min_x, double b_max_x,
                                       double b_min_y, double b_max_y)
{
    return (px <= b_min_x + 0.05) || (px >= b_max_x - 0.05) ||
           (py <= b_min_y + 0.05) || (py >= b_max_y - 0.05);
}

static bool anc_is_wall_clamped(double px, double py)
{
    return anc_is_wall_clamped_bounds(px, py, s_dyn_min_x, s_dyn_max_x, s_dyn_min_y, s_dyn_max_y);
}

/* Stateful per-pair 3-sample median + EMA TDoA range-difference pre-filter */
typedef double (*dltdoa_pair_filter_fn_t)(uint16_t ref_mac, uint16_t obs_mac,
                                          double raw_dd_m, double baseline_m);

static bool solve_tdoa_2d_ex(const dltdoa_meas_t *meas, uint8_t count,
                             double cfo_scale, double tag_z_m,
                             double rssi_prior_x, double rssi_prior_y, bool has_rssi_prior,
                             double guess_x, double guess_y, bool has_tracked_prior,
                             dltdoa_pair_filter_fn_t pair_filter_fn,
                             double *out_x, double *out_y, double *out_rms,
                             uint8_t *out_used_anchors,
                             double *out_cov_xx, double *out_cov_xy, double *out_cov_yy)
{
    if (meas == NULL || count < 3U)
    {
        return false;
    }

    const dltdoa_meas_t *ref = &meas[0];
    if (!ref->valid || !ref->has_coord)
    {
        return false;
    }

    double b_min_x = s_has_dyn_bounds ? s_dyn_min_x : DLTDOA_ROOM_MIN_X;
    double b_max_x = s_has_dyn_bounds ? s_dyn_max_x : DLTDOA_ROOM_MAX_X;
    double b_min_y = s_has_dyn_bounds ? s_dyn_min_y : DLTDOA_ROOM_MIN_Y;
    double b_max_y = s_has_dyn_bounds ? s_dyn_max_y : DLTDOA_ROOM_MAX_Y;
    if (!s_has_dyn_bounds)
    {
        double amin_x = ref->x_m, amax_x = ref->x_m;
        double amin_y = ref->y_m, amax_y = ref->y_m;
        for (uint8_t i = 1U; i < count && i < DLTDOA_MAX_ANCHORS; i++)
        {
            if (!meas[i].valid || !meas[i].has_coord) continue;
            if (meas[i].x_m < amin_x) amin_x = meas[i].x_m;
            if (meas[i].x_m > amax_x) amax_x = meas[i].x_m;
            if (meas[i].y_m < amin_y) amin_y = meas[i].y_m;
            if (meas[i].y_m > amax_y) amax_y = meas[i].y_m;
        }
        b_min_x = amin_x - 2.0; b_max_x = amax_x + 2.0;
        b_min_y = amin_y - 2.0; b_max_y = amax_y + 2.0;
    }

    double raw_dds[DLTDOA_MAX_ANCHORS];
    double baselines[DLTDOA_MAX_ANCHORS];
    uint8_t cand_idx[DLTDOA_MAX_ANCHORS];
    uint8_t n_cand = 0;

    for (uint8_t i = 1U; i < count && i < DLTDOA_MAX_ANCHORS; i++)
    {
        if (!meas[i].valid || !meas[i].has_coord)
        {
            continue;
        }
        double bx = meas[i].x_m - ref->x_m;
        double by = meas[i].y_m - ref->y_m;
        double bz = meas[i].z_m - ref->z_m;
        double baseline = sqrt(bx * bx + by * by + bz * bz);

        int64_t d_rx = diff_ts40(meas[i].rx_ticks, ref->rx_ticks);
        int64_t d_tx = (int64_t)(meas[i].tx_ticks - ref->tx_ticks);
        double tdoa_ticks = ((double)d_rx * cfo_scale) - (double)d_tx;
        double raw_dd = tdoa_ticks * DLTDOA_METERS_PER_TICK;

        raw_dds[n_cand]   = raw_dd;
        baselines[n_cand] = baseline;
        cand_idx[n_cand]  = i;
        n_cand++;
    }

    if (n_cand < 2U)
    {
        return false;
    }

    /* Pre-drop severe triangle-inequality NLOS violators on 4+ anchor rounds BEFORE clamping */
    bool dropped[DLTDOA_MAX_ANCHORS] = {false};
    uint8_t rem_cand = n_cand;
    while (rem_cand > 2U)
    {
        int worst_k = -1;
        double worst_ex = 0.0;
        for (uint8_t k = 0; k < n_cand; k++)
        {
            if (dropped[k]) continue;
            double ex = fabs(raw_dds[k]) - (baselines[k] * 1.04 + 0.45);
            if (ex > worst_ex)
            {
                worst_ex = ex;
                worst_k  = (int)k;
            }
        }
        if (worst_k >= 0)
        {
            dropped[worst_k] = true;
            rem_cand--;
        }
        else
        {
            break;
        }
    }

    double dd[DLTDOA_MAX_ANCHORS];
    uint8_t idx_map[DLTDOA_MAX_ANCHORS];
    uint8_t n_eq = 0;
    for (uint8_t k = 0; k < n_cand; k++)
    {
        if (dropped[k]) continue;
        double filtered = raw_dds[k];
        if (pair_filter_fn != NULL)
        {
            filtered = pair_filter_fn(ref->mac, meas[cand_idx[k]].mac, raw_dds[k], baselines[k]);
        }
        else
        {
            double limit = baselines[k] * 0.99;
            if (limit < 0.2) limit = 0.2;
            if (filtered > limit)       filtered = limit;
            else if (filtered < -limit) filtered = -limit;
        }
        dd[n_eq]      = filtered;
        idx_map[n_eq] = cand_idx[k];
        n_eq++;
    }

    if (n_eq < 2U)
    {
        return false;
    }

    double cx_all = ref->x_m, cy_all = ref->y_m;
    for (uint8_t e = 0; e < n_eq; e++)
    {
        cx_all += meas[idx_map[e]].x_m;
        cy_all += meas[idx_map[e]].y_m;
    }
    cx_all /= (double)(n_eq + 1U);
    cy_all /= (double)(n_eq + 1U);

    double r_seed_x = has_rssi_prior ? rssi_prior_x : cx_all;
    double r_seed_y = has_rssi_prior ? rssi_prior_y : cy_all;
    double g_seed_x = has_tracked_prior ? guess_x : r_seed_x;
    double g_seed_y = has_tracked_prior ? guess_y : r_seed_y;

    double prior_x = cx_all, prior_y = cy_all;
    double p_w = 0.0;
    double p_w_sub = 0.06;
    if (has_tracked_prior && has_rssi_prior)
    {
        double drift = hypot(guess_x - rssi_prior_x, guess_y - rssi_prior_y);
        if (drift > 2.0)
        {
            prior_x = 0.30 * guess_x + 0.70 * rssi_prior_x;
            prior_y = 0.30 * guess_y + 0.70 * rssi_prior_y;
            p_w     = (n_eq <= 2U) ? 0.06 : 0.015;
            p_w_sub = 0.06;
        }
        else
        {
            prior_x = guess_x;
            prior_y = guess_y;
            p_w     = (n_eq <= 2U) ? 0.08 : 0.02;
            p_w_sub = 0.08;
        }
    }
    else if (has_tracked_prior)
    {
        prior_x = guess_x;
        prior_y = guess_y;
        p_w     = (n_eq <= 2U) ? 0.08 : 0.02;
        p_w_sub = 0.08;
    }
    else if (has_rssi_prior)
    {
        prior_x = rssi_prior_x;
        prior_y = rssi_prior_y;
        p_w     = (n_eq <= 2U) ? 0.14 : 0.05;
        p_w_sub = 0.14;
    }

    double best_x = 0.0, best_y = 0.0, best_rms = 1e30, best_obj = 1e30;
    double best_h00 = 0.0, best_h01 = 0.0, best_h11 = 0.0;
    bool ok = solve_tdoa_2d_subset(ref, meas, idx_map, dd, n_eq, tag_z_m,
                                   b_min_x, b_max_x, b_min_y, b_max_y,
                                   prior_x, prior_y, p_w,
                                   r_seed_x, r_seed_y, g_seed_x, g_seed_y,
                                   &best_x, &best_y, &best_rms, &best_obj,
                                   &best_h00, &best_h01, &best_h11);
    uint8_t used = (uint8_t)(n_eq + 1U);

    /* Leave-one-out NLOS/sync outlier rejection on 4+ anchor rounds: only drop to 3 anchors on genuine severe outlier (>0.80 m) */
    double best_out_dist = ok ? anc_outside_box(meas, count, best_x, best_y) : 99.0;
    bool   best_wall_ext = ok && anc_is_wall_clamped_bounds(best_x, best_y, b_min_x, b_max_x, b_min_y, b_max_y) && (best_out_dist > 4.0);
    if (n_eq >= 3U && (!ok || best_rms > 0.80 || best_wall_ext))
    {
        bool   have_sub = false;
        double sub_bx = 0.0, sub_by = 0.0, sub_brms = 1e30, sub_brank = 1e30;
        double sub_bh00 = 0.0, sub_bh01 = 0.0, sub_bh11 = 0.0;
        for (uint8_t drop = 0; drop < n_eq; drop++)
        {
            uint8_t sub_idx[DLTDOA_MAX_ANCHORS];
            double  sub_dd[DLTDOA_MAX_ANCHORS];
            uint8_t sn = 0;
            for (uint8_t e = 0; e < n_eq; e++)
            {
                if (e == drop) continue;
                sub_idx[sn] = idx_map[e];
                sub_dd[sn]  = dd[e];
                sn++;
            }
            double sx = 0.0, sy = 0.0, srms = 1e30, sobj = 1e30;
            double sh00 = 0.0, sh01 = 0.0, sh11 = 0.0;
            if (solve_tdoa_2d_subset(ref, meas, sub_idx, sub_dd, sn, tag_z_m,
                                     b_min_x, b_max_x, b_min_y, b_max_y,
                                     prior_x, prior_y, p_w_sub,
                                     r_seed_x, r_seed_y, g_seed_x, g_seed_y,
                                     &sx, &sy, &srms, &sobj, &sh00, &sh01, &sh11))
            {
                double c_out  = anc_outside_box(meas, count, sx, sy);
                double c_wpen = (anc_is_wall_clamped_bounds(sx, sy, b_min_x, b_max_x, b_min_y, b_max_y) && c_out > 3.5) ? 2.5 : 0.0;
                double j_dist = has_tracked_prior ? hypot(sx - guess_x, sy - guess_y) : 0.0;
                double j_pen  = (j_dist > 1.4) ? (0.28 * (j_dist - 1.4)) : 0.0;
                double rank   = sobj + 0.15 * c_out + c_wpen + j_pen;
                if (!have_sub || rank < sub_brank)
                {
                    have_sub  = true;
                    sub_bx    = sx;
                    sub_by    = sy;
                    sub_brms  = srms;
                    sub_brank = rank;
                    sub_bh00  = sh00;
                    sub_bh01  = sh01;
                    sub_bh11  = sh11;
                }
            }
        }
        if (have_sub && sub_brms < 0.30)
        {
            double sub_out = anc_outside_box(meas, count, sub_bx, sub_by);
            bool rescued_wall = best_wall_ext && ((sub_out + 2.0) < best_out_dist);
            bool rescued_rms  = !ok || best_rms > 1.8 || ((best_rms - sub_brms) >= 0.55);
            if (rescued_wall || rescued_rms)
            {
                best_x   = sub_bx;
                best_y   = sub_by;
                best_rms = sub_brms;
                best_h00 = sub_bh00;
                best_h01 = sub_bh01;
                best_h11 = sub_bh11;
                used     = n_eq;
                ok       = true;
            }
        }
    }

    if (!ok || !isfinite(best_rms) || best_rms > 2.2)
    {
        return false;
    }

    if (has_tracked_prior &&
        anc_is_wall_clamped_bounds(best_x, best_y, b_min_x, b_max_x, b_min_y, b_max_y) &&
        anc_outside_box(meas, count, best_x, best_y) > 5.0 &&
        hypot(best_x - guess_x, best_y - guess_y) > 3.5)
    {
        return false;
    }

    double base_sig  = (used >= 4U) ? 0.32 : 0.58;
    double excess    = (best_rms > 0.15) ? (best_rms - 0.15) : 0.0;
    double sigma_fit = clamp_d(base_sig + 0.70 * excess, base_sig, 1.35);
    compute_geom_cov_2d(best_h00, best_h01, best_h11, sigma_fit, out_cov_xx, out_cov_xy, out_cov_yy);

    *out_x   = best_x;
    *out_y   = best_y;
    *out_rms = best_rms;
    if (out_used_anchors != NULL) *out_used_anchors = used;
    return true;
}

typedef struct
{
    double   ref_x, ref_y, ref_z;
    double   obs_x, obs_y, obs_z;
    double   dd_m;
    double   eff_rssi_dbm;
    double   poll_rssi_dbm;
    double   obs_rssi_dbm;
    uint16_t ref_mac;
    uint16_t obs_mac;
    uint8_t  round_idx;
} dltdoa_pair_eq_t;

#define DLTDOA_MAX_BLK_PAIRS   48U
#define DLTDOA_TOP_LOCAL_PAIRS 14U

/* Interior partition wall geometry for the 9.75 m x 13.75 m Office + WC floorplan (1:1 Android/iOS).
 * Automatically activates ONLY when deployed anchor coordinates fit this floorplan. */
typedef struct
{
    float x1, y1, x2, y2;
} dltdoa_wall_seg_t;

#define DLTDOA_WALL_MX(rx) ((float)((((double)(rx) - 48.5) / 445.0) * 9.75))
#define DLTDOA_WALL_MY(ry) ((float)((1.0 - (((double)(ry) - 33.5) / 635.5)) * 13.75))

static const dltdoa_wall_seg_t s_office_walls[12] = {
    /* Top-left inner room partition & doorway */
    { DLTDOA_WALL_MX(297.0), DLTDOA_WALL_MY(33.5),  DLTDOA_WALL_MX(297.0), DLTDOA_WALL_MY(130.0) },
    { DLTDOA_WALL_MX(272.0), DLTDOA_WALL_MY(130.0), DLTDOA_WALL_MX(297.0), DLTDOA_WALL_MY(130.0) },
    { DLTDOA_WALL_MX(272.0), DLTDOA_WALL_MY(170.0), DLTDOA_WALL_MX(272.0), DLTDOA_WALL_MY(220.5) },
    { DLTDOA_WALL_MX(48.5),  DLTDOA_WALL_MY(220.5), DLTDOA_WALL_MX(272.0), DLTDOA_WALL_MY(220.5) },
    /* Middle-left WC / utility room brick walls */
    { DLTDOA_WALL_MX(48.5),  DLTDOA_WALL_MY(294.5), DLTDOA_WALL_MX(257.5), DLTDOA_WALL_MY(294.5) },
    { DLTDOA_WALL_MX(257.5), DLTDOA_WALL_MY(294.5), DLTDOA_WALL_MX(257.5), DLTDOA_WALL_MY(457.5) },
    { DLTDOA_WALL_MX(207.2), DLTDOA_WALL_MY(457.5), DLTDOA_WALL_MX(257.5), DLTDOA_WALL_MY(457.5) },
    { DLTDOA_WALL_MX(207.2), DLTDOA_WALL_MY(426.0), DLTDOA_WALL_MX(207.2), DLTDOA_WALL_MY(457.5) },
    { DLTDOA_WALL_MX(48.5),  DLTDOA_WALL_MY(426.0), DLTDOA_WALL_MX(207.2), DLTDOA_WALL_MY(426.0) },
    /* Bottom-right quiet room partitions */
    { DLTDOA_WALL_MX(346.8), DLTDOA_WALL_MY(500.8), DLTDOA_WALL_MX(346.8), DLTDOA_WALL_MY(669.0) },
    { DLTDOA_WALL_MX(346.8), DLTDOA_WALL_MY(500.8), DLTDOA_WALL_MX(493.5), DLTDOA_WALL_MY(500.8) },
    { DLTDOA_WALL_MX(346.8), DLTDOA_WALL_MY(589.0), DLTDOA_WALL_MX(493.5), DLTDOA_WALL_MY(589.0) },
};

static bool office_wall_map_applicable(double min_x, double max_x, double min_y, double max_y)
{
    return (min_x >= -0.35 && max_x <= 10.15 && min_y >= -0.35 && max_y <= 14.15);
}

static uint8_t office_wall_count_crossings(float px, float py, float ax, float ay)
{
    float rdx = ax - px;
    float rdy = ay - py;
    if ((rdx * rdx + rdy * rdy) < 0.09f) return 0U;
    uint8_t hits = 0U;
    for (uint8_t i = 0U; i < 12U; i++)
    {
        float sdx   = s_office_walls[i].x2 - s_office_walls[i].x1;
        float sdy   = s_office_walls[i].y2 - s_office_walls[i].y1;
        float denom = rdx * sdy - rdy * sdx;
        if (fabsf(denom) <= 1e-7f) continue;
        float qpx   = s_office_walls[i].x1 - px;
        float qpy   = s_office_walls[i].y1 - py;
        float t_ray = (qpx * sdy - qpy * sdx) / denom;
        float u_wal = (qpx * rdy - qpy * rdx) / denom;
        if (t_ray >= 0.06f && t_ray <= 0.94f && u_wal >= 0.0f && u_wal <= 1.0f)
        {
            hits++;
        }
    }
    return hits;
}

/* Always-On N-Zone Joint Asymmetric Cauchy-IRLS 2.5D solver + Intra-Block Motion Deskew +
 * Soft-Prior 2.5D Adaptive Z-Height MAP polish + Stage-2 Wall NLOS Down-Weighting + 2x2 GDOP Covariance. */
static bool solve_tdoa_multi_round_2d(const dltdoa_pair_eq_t *all_pairs, uint8_t n_all,
                                      double tag_z_m,
                                      double rssi_prior_x, double rssi_prior_y, bool has_rssi_pr,
                                      double guess_x, double guess_y, bool has_guess,
                                      double vel_x, double vel_y, bool has_vel,
                                      double *out_x, double *out_y, double *out_rms,
                                      double *out_cov_xx, double *out_cov_xy, double *out_cov_yy,
                                      uint8_t *out_rounds, uint8_t *out_anchors,
                                      uint8_t *out_inliers, uint8_t *out_used_pairs,
                                      double *out_mean_rssi, uint8_t *out_dom_rr)
{
    if (all_pairs == NULL || n_all < 3U)
    {
        return false;
    }

    /* Find strongest pair (peak hardware-FP-aware effective RSSI & its Round index) */
    uint8_t best_idx = 0U;
    double  max_rssi = all_pairs[0].eff_rssi_dbm;
    for (uint8_t i = 1U; i < n_all; i++)
    {
        if (all_pairs[i].eff_rssi_dbm > max_rssi)
        {
            max_rssi = all_pairs[i].eff_rssi_dbm;
            best_idx = i;
        }
    }
    uint8_t best_rr = all_pairs[best_idx].round_idx;

    /* Select O(1) local Top-14 pairs within +/-5 rounds (+/-100 ms, pass 0) or full 12-round block (pass 1 fallback) */
    uint8_t sel_idx[DLTDOA_TOP_LOCAL_PAIRS];
    uint8_t n_sel = 0U;
    uint8_t n_rounds = 0U;
    uint8_t n_anchors = 0U;

    for (uint8_t pass = 0U; pass < 2U; pass++)
    {
        double win_db    = (pass == 0U) ? 14.0 : 20.0;
        double flr_dbm   = (pass == 0U) ? -100.0 : -104.0;
        int    max_rdiff = (pass == 0U) ? 5 : 11;
        double cutoff    = ((max_rssi - win_db) > flr_dbm) ? (max_rssi - win_db) : flr_dbm;

        uint8_t cand[DLTDOA_MAX_BLK_PAIRS];
        uint8_t n_cand = 0U;
        for (uint8_t i = 0U; i < n_all && n_cand < DLTDOA_MAX_BLK_PAIRS; i++)
        {
            int rr_diff = (int)all_pairs[i].round_idx - (int)best_rr;
            if (rr_diff < 0) rr_diff = -rr_diff;
            if (rr_diff > max_rdiff) continue;
            if (all_pairs[i].eff_rssi_dbm >= cutoff)
            {
                cand[n_cand++] = i;
            }
        }
        /* Insertion sort candidates by descending eff_rssi_dbm */
        for (uint8_t i = 1U; i < n_cand; i++)
        {
            uint8_t key = cand[i];
            int j = (int)i - 1;
            while (j >= 0 && all_pairs[cand[j]].eff_rssi_dbm < all_pairs[key].eff_rssi_dbm)
            {
                cand[j + 1] = cand[j];
                j--;
            }
            cand[j + 1] = key;
        }

        n_sel = (n_cand > DLTDOA_TOP_LOCAL_PAIRS) ? DLTDOA_TOP_LOCAL_PAIRS : n_cand;
        uint32_t rkeys[DLTDOA_TOP_LOCAL_PAIRS];
        uint16_t amacs[24];
        n_rounds  = 0U;
        n_anchors = 0U;
        for (uint8_t k = 0U; k < n_sel; k++)
        {
            sel_idx[k] = cand[k];
            const dltdoa_pair_eq_t *eq = &all_pairs[cand[k]];
            uint32_t rk = (((uint32_t)eq->round_idx) << 16) | (uint32_t)eq->ref_mac;
            bool r_seen = false;
            for (uint8_t r = 0U; r < n_rounds; r++)
            {
                if (rkeys[r] == rk) { r_seen = true; break; }
            }
            if (!r_seen && n_rounds < DLTDOA_TOP_LOCAL_PAIRS) rkeys[n_rounds++] = rk;

            uint16_t pair_m[2] = { eq->ref_mac, eq->obs_mac };
            for (uint8_t m = 0U; m < 2U; m++)
            {
                bool a_seen = false;
                for (uint8_t a = 0U; a < n_anchors; a++)
                {
                    if (amacs[a] == pair_m[m]) { a_seen = true; break; }
                }
                if (!a_seen && n_anchors < 24U) amacs[n_anchors++] = pair_m[m];
            }
        }
        if (n_rounds >= 2U && n_sel >= 3U && n_anchors >= 4U)
        {
            break;
        }
    }

    if (n_rounds < 2U || n_sel < 3U || n_anchors < 4U)
    {
        return false;
    }

    /* Continuous soft exponential RSSI weights & dynamic bounds */
    double raw_w[DLTDOA_TOP_LOCAL_PAIRS];
    double norm_w[DLTDOA_TOP_LOCAL_PAIRS];
    double sum_w = 0.0;
    double amin_x = 1e9, amax_x = -1e9, amin_y = 1e9, amax_y = -1e9, amin_z = 1e9;
    double lw_sum = 0.0, lx_sum = 0.0, ly_sum = 0.0;
    double sum_rssi = 0.0;
    for (uint8_t k = 0U; k < n_sel; k++)
    {
        const dltdoa_pair_eq_t *eq = &all_pairs[sel_idx[k]];
        double w = clamp_d(exp((eq->eff_rssi_dbm - max_rssi) / 5.0), 0.12, 1.0);
        raw_w[k] = w;
        sum_w   += w;
        lw_sum  += w;
        lx_sum  += w * 0.5 * (eq->ref_x + eq->obs_x);
        ly_sum  += w * 0.5 * (eq->ref_y + eq->obs_y);
        sum_rssi += eq->eff_rssi_dbm;

        if (eq->ref_x < amin_x) amin_x = eq->ref_x;
        if (eq->ref_x > amax_x) amax_x = eq->ref_x;
        if (eq->obs_x < amin_x) amin_x = eq->obs_x;
        if (eq->obs_x > amax_x) amax_x = eq->obs_x;
        if (eq->ref_y < amin_y) amin_y = eq->ref_y;
        if (eq->ref_y > amax_y) amax_y = eq->ref_y;
        if (eq->obs_y < amin_y) amin_y = eq->obs_y;
        if (eq->obs_y > amax_y) amax_y = eq->obs_y;
        if (eq->ref_z < amin_z) amin_z = eq->ref_z;
        if (eq->obs_z < amin_z) amin_z = eq->obs_z;
    }
    if (sum_w <= 1e-6) return false;
    double nscale = (double)n_sel / sum_w;
    for (uint8_t k = 0U; k < n_sel; k++) norm_w[k] = raw_w[k] * nscale;

    double b_min_x = s_has_dyn_bounds ? s_dyn_min_x : (amin_x - 2.0);
    double b_max_x = s_has_dyn_bounds ? s_dyn_max_x : (amax_x + 2.0);
    double b_min_y = s_has_dyn_bounds ? s_dyn_min_y : (amin_y - 2.0);
    double b_max_y = s_has_dyn_bounds ? s_dyn_max_y : (amax_y + 2.0);

    double local_cx = (lw_sum > 1e-6) ? (lx_sum / lw_sum) : (0.5 * (amin_x + amax_x));
    double local_cy = (lw_sum > 1e-6) ? (ly_sum / lw_sum) : (0.5 * (amin_y + amax_y));
    double prior_x, prior_y, prior_w;
    if (has_guess && isfinite(guess_x) && isfinite(guess_y))
    {
        bool rssi_disagree = has_rssi_pr && (hypot(guess_x - rssi_prior_x, guess_y - rssi_prior_y) > 2.5);
        prior_x = guess_x;
        prior_y = guess_y;
        prior_w = rssi_disagree ? 0.03 : 0.06;
    }
    else
    {
        prior_x = has_rssi_pr ? rssi_prior_x : local_cx;
        prior_y = has_rssi_pr ? rssi_prior_y : local_cy;
        prior_w = 0.02;
    }

    /* Hardware 32-bit FPU float Joint Multi-Round Asymmetric Cauchy-IRLS + 2.5D Adaptive Z + Motion Deskew */
    const float f_w2      = (float)(prior_w * prior_w);
    const float f_huber_d = 0.45f;
    const float f_bmin_x  = (float)b_min_x, f_bmax_x = (float)b_max_x;
    const float f_bmin_y  = (float)b_min_y, f_bmax_y = (float)b_max_y;
    const float f_px      = (float)prior_x, f_py     = (float)prior_y;
    const float f_tag_z   = (float)tag_z_m;
    const float f_amin_z  = (float)amin_z;

    float f_dvx = 0.0f, f_dvy = 0.0f;
    if (has_vel && isfinite(vel_x) && isfinite(vel_y))
    {
        double spd = hypot(vel_x, vel_y);
        if (spd > 2.2)
        {
            double sc = 2.2 / spd;
            f_dvx = (float)(vel_x * sc);
            f_dvy = (float)(vel_y * sc);
        }
        else
        {
            f_dvx = (float)vel_x;
            f_dvy = (float)vel_y;
        }
    }

    float p_rx0[24], p_ry0[24], p_rz0[24], p_rxi[24], p_ryi[24], p_rzi[24], p_dd[24], p_nw[24];
    float p_dt[24], p_cneg2[24], p_cpos2[24];
    for (uint8_t k = 0U; k < n_sel; k++)
    {
        const dltdoa_pair_eq_t *eq = &all_pairs[sel_idx[k]];
        p_rx0[k] = (float)eq->ref_x;
        p_ry0[k] = (float)eq->ref_y;
        p_rz0[k] = (float)eq->ref_z;
        p_rxi[k] = (float)eq->obs_x;
        p_ryi[k] = (float)eq->obs_y;
        p_rzi[k] = (float)eq->obs_z;
        p_dd[k]  = (float)eq->dd_m;
        p_nw[k]  = (float)norm_w[k];
        float dt_k = (float)((int)eq->round_idx - (int)best_rr) * 0.020f;
        p_dt[k]    = clamp_f(dt_k, -0.220f, 0.220f);

        /* Asymmetric NLOS Cauchy scales (with res = p_dd - (ri - r0)):
         * - Obs NLOS excess path => p_dd too large => res > 0 => apply c_neg (0.22 m)
         * - Poll NLOS excess path => p_dd too small => res < 0 => apply c_pos (0.22 m) */
        float base_c = (eq->eff_rssi_dbm <= max_rssi - 7.0) ? 0.28f : 0.35f;
        float c_neg  = (eq->obs_rssi_dbm <= eq->poll_rssi_dbm - 5.0) ? 0.22f : base_c;
        float c_pos  = (eq->poll_rssi_dbm <= eq->obs_rssi_dbm - 5.0) ? 0.22f : base_c;
        p_cneg2[k]   = c_neg * c_neg;
        p_cpos2[k]   = c_pos * c_pos;
    }

    /* Full multi-start seeds (matches Android/iOS 1:1 — NEVER early-exit on seed 0 local minimum!) */
    float seeds[7][2];
    uint8_t n_seeds = 0U;
    seeds[n_seeds][0] = (float)local_cx; seeds[n_seeds][1] = (float)local_cy; n_seeds++;
    if (has_guess)   { seeds[n_seeds][0] = (float)guess_x;      seeds[n_seeds][1] = (float)guess_y;      n_seeds++; }
    if (has_rssi_pr) { seeds[n_seeds][0] = (float)rssi_prior_x; seeds[n_seeds][1] = (float)rssi_prior_y; n_seeds++; }
    for (uint8_t k = 0U; k < n_sel && n_seeds < 7U; k++)
    {
        seeds[n_seeds][0] = 0.5f * (p_rx0[k] + p_rxi[k]);
        seeds[n_seeds][1] = 0.5f * (p_ry0[k] + p_ryi[k]);
        n_seeds++;
    }

    bool    have_best    = false;
    float   best_x       = (float)local_cx, best_y = (float)local_cy, best_z = f_tag_z;
    float   best_rms     = 1e30f, best_obj = 1e30f;
    float   best_h00     = 0.0f, best_h01 = 0.0f, best_h11 = 0.0f;
    uint8_t best_inliers = 0U;

    /* Stage 0 = multi-start global search; Stage 1 = optional Stage-2 OfficeWallMap NLOS polish */
    for (uint8_t stage = 0U; stage < 2U; stage++)
    {
        uint8_t seed_count = n_seeds;
        uint8_t max_iters  = 18U;
        uint8_t cauchy_at  = 5U;

        if (stage == 1U)
        {
            if (!have_best || n_sel < 4U || !office_wall_map_applicable(amin_x, amax_x, amin_y, amax_y))
            {
                break;
            }
            uint8_t crossings[DLTDOA_TOP_LOCAL_PAIRS];
            uint8_t los_cnt = 0U;
            bool    has_wc  = false;
            for (uint8_t k = 0U; k < n_sel; k++)
            {
                uint8_t cr = office_wall_count_crossings(best_x, best_y, p_rx0[k], p_ry0[k]) +
                             office_wall_count_crossings(best_x, best_y, p_rxi[k], p_ryi[k]);
                if (cr > 3U) cr = 3U;
                crossings[k] = cr;
                if (cr == 0U) los_cnt++;
                else          has_wc = true;
            }
            if (los_cnt < 3U || !has_wc)
            {
                break;
            }
            double adj_sum = 0.0;
            double adj_w[DLTDOA_TOP_LOCAL_PAIRS];
            for (uint8_t k = 0U; k < n_sel; k++)
            {
                double w = raw_w[k];
                for (uint8_t c = 0U; c < crossings[k]; c++) w *= 0.38;
                adj_w[k] = w;
                adj_sum += w;
            }
            if (adj_sum <= 1e-6) break;
            double ascale = (double)n_sel / adj_sum;
            for (uint8_t k = 0U; k < n_sel; k++) p_nw[k] = (float)(adj_w[k] * ascale);

            seeds[0][0] = best_x;
            seeds[0][1] = best_y;
            seed_count  = 1U;
            max_iters   = 14U;
            cauchy_at   = 0U;
        }

        for (uint8_t s = 0U; s < seed_count; s++)
        {
            float x = clamp_f(seeds[s][0], f_bmin_x, f_bmax_x);
            float y = clamp_f(seeds[s][1], f_bmin_y, f_bmax_y);
            float z = (stage == 1U) ? best_z : f_tag_z;
            float lambda = 1e-2f;

            for (uint8_t iter = 0U; iter < max_iters; iter++)
            {
                bool use_cauchy = (iter >= cauchy_at);
                float cur_obj = f_w2 * ((x - f_px) * (x - f_px) + (y - f_py) * (y - f_py));
                float h00 = f_w2, h01 = 0.0f, h11 = f_w2;
                float g0  = -f_w2 * (x - f_px);
                float g1  = -f_w2 * (y - f_py);

                for (uint8_t k = 0U; k < n_sel; k++)
                {
                    float xk  = x + f_dvx * p_dt[k];
                    float yk  = y + f_dvy * p_dt[k];
                    float dx0 = xk - p_rx0[k], dy0 = yk - p_ry0[k], dz0 = z - p_rz0[k];
                    float dxi = xk - p_rxi[k], dyi = yk - p_ryi[k], dzi = z - p_rzi[k];
                    float r0  = sqrtf(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                    float ri  = sqrtf(dxi * dxi + dyi * dyi + dzi * dzi);
                    if (r0 < 1e-4f) r0 = 1e-4f;
                    if (ri < 1e-4f) ri = 1e-4f;

                    float res  = p_dd[k] - (ri - r0);
                    float ares = fabsf(res);
                    float w    = p_nw[k];
                    if (use_cauchy)
                    {
                        float c2     = (res > 0.0f) ? p_cneg2[k] : p_cpos2[k];
                        float ratio2 = (res * res) / c2;
                        cur_obj += w * c2 * logf(1.0f + ratio2);
                        w /= (1.0f + ratio2);
                    }
                    else if (ares > f_huber_d)
                    {
                        cur_obj += w * (2.0f * f_huber_d * ares - f_huber_d * f_huber_d);
                        w *= (f_huber_d / ares);
                    }
                    else
                    {
                        cur_obj += w * res * res;
                    }

                    float jx = (dxi / ri) - (dx0 / r0);
                    float jy = (dyi / ri) - (dy0 / r0);
                    h00 += w * jx * jx;
                    h01 += w * jx * jy;
                    h11 += w * jy * jy;
                    g0  += w * jx * res;
                    g1  += w * jy * res;
                }

                float a00 = h00 + lambda, a11 = h11 + lambda;
                float det = a00 * a11 - h01 * h01;
                if (fabsf(det) < 1e-10f)
                {
                    lambda *= 5.0f;
                    continue;
                }

                float inv_det = 1.0f / det;
                float step_x  = ( a11 * g0 - h01 * g1) * inv_det;
                float step_y  = (-h01 * g0 + a00 * g1) * inv_det;
                float snorm_sq = step_x * step_x + step_y * step_y;
                if (snorm_sq > 1.44f)
                {
                    float sc = 1.2f / sqrtf(snorm_sq);
                    step_x *= sc;
                    step_y *= sc;
                }

                float nx = clamp_f(x + step_x, f_bmin_x, f_bmax_x);
                float ny = clamp_f(y + step_y, f_bmin_y, f_bmax_y);
                float new_obj = f_w2 * ((nx - f_px) * (nx - f_px) + (ny - f_py) * (ny - f_py));
                for (uint8_t k = 0U; k < n_sel; k++)
                {
                    float xk  = nx + f_dvx * p_dt[k];
                    float yk  = ny + f_dvy * p_dt[k];
                    float dx0 = xk - p_rx0[k], dy0 = yk - p_ry0[k], dz0 = z - p_rz0[k];
                    float dxi = xk - p_rxi[k], dyi = yk - p_ryi[k], dzi = z - p_rzi[k];
                    float r0  = sqrtf(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                    float ri  = sqrtf(dxi * dxi + dyi * dyi + dzi * dzi);
                    if (r0 < 1e-4f) r0 = 1e-4f;
                    if (ri < 1e-4f) ri = 1e-4f;
                    float res  = p_dd[k] - (ri - r0);
                    float ares = fabsf(res);
                    if (use_cauchy)
                    {
                        float c2 = (res > 0.0f) ? p_cneg2[k] : p_cpos2[k];
                        new_obj += p_nw[k] * c2 * logf(1.0f + (res * res) / c2);
                    }
                    else if (ares > f_huber_d)
                    {
                        new_obj += p_nw[k] * (2.0f * f_huber_d * ares - f_huber_d * f_huber_d);
                    }
                    else
                    {
                        new_obj += p_nw[k] * res * res;
                    }
                }

                if (new_obj <= cur_obj)
                {
                    x = nx;
                    y = ny;
                    lambda *= 0.5f;
                    if (lambda < 1e-4f) lambda = 1e-4f;
                    if (use_cauchy && snorm_sq < 2.5e-5f) break; /* < 5 mm convergence */
                }
                else
                {
                    lambda *= 3.0f;
                    if (lambda > 1e3f) break;
                }
            }

            /* Soft-Prior 2.5D Adaptive Z-Height MAP polish (1:1 Android/iOS):
             * absorbs near-overhead slant-range error without 3D Z-flip */
            if (n_anchors >= 5U && n_sel >= 4U && isfinite(f_amin_z))
            {
                float z_lo = f_tag_z - 0.35f;
                if (z_lo < 0.45f) z_lo = 0.45f;
                float z_cap = f_amin_z - 0.35f;
                if (z_cap < z_lo) z_cap = z_lo;
                float z_hi = f_tag_z + 0.35f;
                if (z_hi > z_cap) z_hi = z_cap;
                if (z_hi > z_lo + 0.05f)
                {
                    const float w_zprior2 = 1.0f / (0.26f * 0.26f); /* sigma_Z = 0.26 m */
                    for (uint8_t zi = 0U; zi < 3U; zi++)
                    {
                        float hz = w_zprior2;
                        float gz = -w_zprior2 * (z - f_tag_z);
                        for (uint8_t k = 0U; k < n_sel; k++)
                        {
                            float xk  = x + f_dvx * p_dt[k];
                            float yk  = y + f_dvy * p_dt[k];
                            float dx0 = xk - p_rx0[k], dy0 = yk - p_ry0[k], dz0 = z - p_rz0[k];
                            float dxi = xk - p_rxi[k], dyi = yk - p_ryi[k], dzi = z - p_rzi[k];
                            float r0  = sqrtf(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                            float ri  = sqrtf(dxi * dxi + dyi * dyi + dzi * dzi);
                            if (r0 < 1e-4f) r0 = 1e-4f;
                            if (ri < 1e-4f) ri = 1e-4f;
                            float res = p_dd[k] - (ri - r0);
                            float c2  = (res > 0.0f) ? p_cneg2[k] : p_cpos2[k];
                            float w   = p_nw[k] / (1.0f + (res * res) / c2);
                            float jz  = (dzi / ri) - (dz0 / r0);
                            hz += w * jz * jz;
                            gz += w * jz * res;
                        }
                        if (hz > 1e-6f)
                        {
                            z = clamp_f(z + clamp_f(gz / hz, -0.18f, 0.18f), z_lo, z_hi);
                        }
                        /* Coupled 2D (x, y) Newton polish at updated z */
                        float h00 = f_w2, h01 = 0.0f, h11 = f_w2;
                        float g0  = -f_w2 * (x - f_px);
                        float g1  = -f_w2 * (y - f_py);
                        for (uint8_t k = 0U; k < n_sel; k++)
                        {
                            float xk  = x + f_dvx * p_dt[k];
                            float yk  = y + f_dvy * p_dt[k];
                            float dx0 = xk - p_rx0[k], dy0 = yk - p_ry0[k], dz0 = z - p_rz0[k];
                            float dxi = xk - p_rxi[k], dyi = yk - p_ryi[k], dzi = z - p_rzi[k];
                            float r0  = sqrtf(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                            float ri  = sqrtf(dxi * dxi + dyi * dyi + dzi * dzi);
                            if (r0 < 1e-4f) r0 = 1e-4f;
                            if (ri < 1e-4f) ri = 1e-4f;
                            float res = p_dd[k] - (ri - r0);
                            float c2  = (res > 0.0f) ? p_cneg2[k] : p_cpos2[k];
                            float w   = p_nw[k] / (1.0f + (res * res) / c2);
                            float jx  = (dxi / ri) - (dx0 / r0);
                            float jy  = (dyi / ri) - (dy0 / r0);
                            h00 += w * jx * jx;
                            h01 += w * jx * jy;
                            h11 += w * jy * jy;
                            g0  += w * jx * res;
                            g1  += w * jy * res;
                        }
                        float det = (h00 + 1e-3f) * (h11 + 1e-3f) - h01 * h01;
                        if (fabsf(det) > 1e-9f)
                        {
                            float dx = ((h11 + 1e-3f) * g0 - h01 * g1) / det;
                            float dy = (-h01 * g0 + (h00 + 1e-3f) * g1) / det;
                            x = clamp_f(x + clamp_f(dx, -0.35f, 0.35f), f_bmin_x, f_bmax_x);
                            y = clamp_f(y + clamp_f(dy, -0.35f, 0.35f), f_bmin_y, f_bmax_y);
                        }
                    }
                }
            }

            float wsq = 0.0f, wsum = 0.0f;
            float obj = f_w2 * ((x - f_px) * (x - f_px) + (y - f_py) * (y - f_py));
            float fh00 = 0.0f, fh01 = 0.0f, fh11 = 0.0f;
            uint8_t inliers = 0U;
            for (uint8_t k = 0U; k < n_sel; k++)
            {
                float xk  = x + f_dvx * p_dt[k];
                float yk  = y + f_dvy * p_dt[k];
                float dx0 = xk - p_rx0[k], dy0 = yk - p_ry0[k], dz0 = z - p_rz0[k];
                float dxi = xk - p_rxi[k], dyi = yk - p_ryi[k], dzi = z - p_rzi[k];
                float r0  = sqrtf(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                float ri  = sqrtf(dxi * dxi + dyi * dyi + dzi * dzi);
                if (r0 < 1e-4f) r0 = 1e-4f;
                if (ri < 1e-4f) ri = 1e-4f;
                float res = p_dd[k] - (ri - r0);
                if (fabsf(res) <= 0.75f) inliers++;
                float c2     = (res > 0.0f) ? p_cneg2[k] : p_cpos2[k];
                float ratio2 = (res * res) / c2;
                obj += p_nw[k] * c2 * logf(1.0f + ratio2);
                float cw = p_nw[k] / (1.0f + ratio2);
                wsq  += cw * res * res;
                wsum += cw;
                float jx = (dxi / ri) - (dx0 / r0);
                float jy = (dyi / ri) - (dy0 / r0);
                fh00 += cw * jx * jx;
                fh01 += cw * jx * jy;
                fh11 += cw * jy * jy;
            }
            float crms = (wsum > 1e-6f) ? sqrtf(wsq / wsum) : 99.0f;
            if (stage == 0U)
            {
                if (isfinite(x) && isfinite(y) && isfinite(crms) && (!have_best || obj < best_obj))
                {
                    have_best    = true;
                    best_x       = x;
                    best_y       = y;
                    best_z       = z;
                    best_rms     = crms;
                    best_obj     = obj;
                    best_h00     = fh00;
                    best_h01     = fh01;
                    best_h11     = fh11;
                    best_inliers = inliers;
                }
            }
            else if (isfinite(x) && isfinite(y) && isfinite(crms) && inliers >= 3U)
            {
                best_x       = x;
                best_y       = y;
                best_z       = z;
                best_rms     = crms;
                best_obj     = obj;
                best_h00     = fh00;
                best_h01     = fh01;
                best_h11     = fh11;
                best_inliers = inliers;
            }
        }
    }

    if (!have_best || best_inliers < 3U || best_rms > 0.85f)
    {
        return false;
    }

    double excess    = ((double)best_rms > 0.15) ? ((double)best_rms - 0.15) : 0.0;
    double sigma_fit = clamp_d(0.28 + 0.70 * excess, 0.28, 1.25);
    compute_geom_cov_2d((double)best_h00, (double)best_h01, (double)best_h11, sigma_fit,
                        out_cov_xx, out_cov_xy, out_cov_yy);

    *out_x   = (double)best_x;
    *out_y   = (double)best_y;
    *out_rms = (double)best_rms;
    if (out_rounds != NULL)     *out_rounds     = n_rounds;
    if (out_anchors != NULL)    *out_anchors    = n_anchors;
    if (out_inliers != NULL)    *out_inliers    = best_inliers;
    if (out_used_pairs != NULL) *out_used_pairs = n_sel;
    if (out_mean_rssi != NULL)  *out_mean_rssi  = sum_rssi / (double)n_sel;
    if (out_dom_rr != NULL)     *out_dom_rr     = best_rr;
    return true;
}

bool dltdoa_solve_tdoa_2d(const dltdoa_meas_t *meas, uint8_t count,
                          double cfo_scale, double tag_z_m,
                          double init_x, double init_y,
                          double *out_x, double *out_y, double *out_rms)
{
    return solve_tdoa_2d_ex(meas, count, cfo_scale, tag_z_m,
                            init_x, init_y, false,
                            init_x, init_y, false,
                            NULL,
                            out_x, out_y, out_rms, NULL,
                            NULL, NULL, NULL);
}

/* =========================================================================
 * Lightweight Coupled 2D Constant-Velocity EKF [x, y, vx, vy] + 2x2 GDOP R_geom
 * Ported 1:1 from iPhone DLTDOASolver.swift & Android DltdoaSolver.kt:
 * - Instant response on walking/fast walking (zero 3-frame holdoff, zero harsh ZUPT x125 lock).
 * - Anisotropic 2x2 R_geom damps weak cross-aisle GDOP yanks while leaving walking axis unthrottled.
 * ========================================================================= */

typedef struct
{
    double  st_x;
    double  st_y;
    double  st_vx;
    double  st_vy;
    double  p[16];
    bool    initialized;
    double  raw_hist_x[3];
    double  raw_hist_y[3];
    uint8_t raw_hist_cnt;
    uint8_t walk_hold;
} dltdoa_kalman_2d_t;

static void kalman_2d_reset(dltdoa_kalman_2d_t *kf)
{
    memset(kf, 0, sizeof(*kf));
}

static void kalman_2d_init(dltdoa_kalman_2d_t *kf, double x, double y)
{
    memset(kf, 0, sizeof(*kf));
    kf->st_x  = x;
    kf->st_y  = y;
    kf->p[0]  = 0.20;
    kf->p[5]  = 0.20;
    kf->p[10] = 0.35;
    kf->p[15] = 0.35;
    kf->initialized   = true;
    kf->raw_hist_x[0] = x;
    kf->raw_hist_y[0] = y;
    kf->raw_hist_cnt  = 1U;
}

static void kalman_2d_predict_pos(const dltdoa_kalman_2d_t *kf, double dt_s, double *px, double *py)
{
    if (!kf->initialized)
    {
        *px = 0.0;
        *py = 0.0;
        return;
    }
    double dt = clamp_d(dt_s, 0.0, 1.5);
    *px = kf->st_x + kf->st_vx * dt * 0.70;
    *py = kf->st_y + kf->st_vy * dt * 0.70;
}

static void kalman_2d_predict(dltdoa_kalman_2d_t *kf, double dt,
                              double sigma_accel, double sigma_pos,
                              double vel_damping, double min_p00, double min_pv)
{
    kf->st_x  += kf->st_vx * dt;
    kf->st_y  += kf->st_vy * dt;
    kf->st_vx *= vel_damping;
    kf->st_vy *= vel_damping;

    double d = vel_damping;
    double fp[16], next[16];
    for (int c = 0; c < 4; c++)
    {
        fp[0 * 4 + c] = kf->p[0 * 4 + c] + dt * kf->p[2 * 4 + c];
        fp[1 * 4 + c] = kf->p[1 * 4 + c] + dt * kf->p[3 * 4 + c];
        fp[2 * 4 + c] = d * kf->p[2 * 4 + c];
        fp[3 * 4 + c] = d * kf->p[3 * 4 + c];
    }
    for (int r = 0; r < 4; r++)
    {
        next[r * 4 + 0] = fp[r * 4 + 0] + dt * fp[r * 4 + 2];
        next[r * 4 + 1] = fp[r * 4 + 1] + dt * fp[r * 4 + 3];
        next[r * 4 + 2] = d * fp[r * 4 + 2];
        next[r * 4 + 3] = d * fp[r * 4 + 3];
    }

    double dt2  = dt * dt;
    double dt3  = dt2 * dt;
    double dt4  = dt2 * dt2;
    double q    = sigma_accel * sigma_accel;
    double q_pp = q * (dt4 * 0.25) + (sigma_pos * sigma_pos) * dt;
    double q_pv = q * (dt3 * 0.5);
    double q_vv = q * dt2;

    next[0] += q_pp; next[2] += q_pv; next[8]  += q_pv; next[10] += q_vv;
    next[5] += q_pp; next[7] += q_pv; next[13] += q_pv; next[15] += q_vv;

    for (int r = 0; r < 4; r++)
    {
        for (int c = r; c < 4; c++)
        {
            double sym = 0.5 * (next[r * 4 + c] + next[c * 4 + r]);
            kf->p[r * 4 + c] = sym;
            kf->p[c * 4 + r] = sym;
        }
    }
    if (kf->p[0]  < min_p00) kf->p[0]  = min_p00;
    if (kf->p[5]  < min_p00) kf->p[5]  = min_p00;
    if (kf->p[10] < min_pv)  kf->p[10] = min_pv;
    if (kf->p[15] < min_pv)  kf->p[15] = min_pv;
}

static void kalman_2d_update(dltdoa_kalman_2d_t *kf,
                             double meas_x, double meas_y,
                             double rms_m, uint8_t anchor_count,
                             uint8_t round_count,
                             double cov_xx, double cov_xy, double cov_yy, bool has_cov,
                             double dt_s, bool is_stationary,
                             double *out_x, double *out_y)
{
    /* NEVER wipe EKF state when waking from 60 s stationary check (dt_s = 60.2..62.5 s > 60.0)!
     * Only hard-reinit on cold boot or after >15 s of active moving UWB outage. */
    if (!kf->initialized || (!is_stationary && dt_s > 15.0))
    {
        kalman_2d_init(kf, meas_x, meas_y);
        *out_x = meas_x;
        *out_y = meas_y;
        return;
    }

    if (dt_s > 1.5)
    {
        kf->st_vx = 0.0;
        kf->st_vy = 0.0;
        if (!is_stationary)
        {
            if (kf->p[0] < 0.12) kf->p[0] = 0.12;
            if (kf->p[5] < 0.12) kf->p[5] = 0.12;
        }
    }
    double dt = is_stationary ? clamp_d(dt_s, 0.05, 0.25) : clamp_d(dt_s, 0.05, 1.0);

    if (kf->raw_hist_cnt < 3U)
    {
        kf->raw_hist_x[kf->raw_hist_cnt] = meas_x;
        kf->raw_hist_y[kf->raw_hist_cnt] = meas_y;
        kf->raw_hist_cnt++;
    }
    else
    {
        kf->raw_hist_x[0] = kf->raw_hist_x[1];
        kf->raw_hist_y[0] = kf->raw_hist_y[1];
        kf->raw_hist_x[1] = kf->raw_hist_x[2];
        kf->raw_hist_y[1] = kf->raw_hist_y[2];
        kf->raw_hist_x[2] = meas_x;
        kf->raw_hist_y[2] = meas_y;
    }

    /* Fast 2-sample coherent motion safety release (matched 1:1 with iOS & Android) */
    double prev_x = kf->st_x;
    double prev_y = kf->st_y;
    bool is_multi_zone = (round_count >= 2U) || (anchor_count >= 5U);
    bool detected_walk = false;
    if (kf->raw_hist_cnt >= 2U)
    {
        uint8_t i_prev = (uint8_t)(kf->raw_hist_cnt - 2U);
        uint8_t i_curr = (uint8_t)(kf->raw_hist_cnt - 1U);
        double px0 = kf->raw_hist_x[i_prev], py0 = kf->raw_hist_y[i_prev];
        double px1 = kf->raw_hist_x[i_curr], py1 = kf->raw_hist_y[i_curr];
        double step  = hypot(px1 - px0, py1 - py0);
        double dprev = hypot(px0 - prev_x, py0 - prev_y);
        double dcurr = hypot(px1 - prev_x, py1 - prev_y);
        double dot   = (px0 - prev_x) * (px1 - prev_x) + (py0 - prev_y) * (py1 - prev_y);
        /* Exact iOS safety release (DLTDOASolver.swift:L519): breaks out immediately even if Tag is sitting still
         * after a noisy boot fix (step ~0) or moving smoothly below IMU threshold — zero motion deadlock! */
        if (step <= 1.60 && dprev >= 0.28 && dcurr >= 0.38 && dot > 0.0)
        {
            detected_walk = true;
        }
    }
    if (detected_walk)
    {
        kf->walk_hold = 2U;
    }
    else if (kf->walk_hold > 0U)
    {
        kf->walk_hold--;
    }
    bool is_coherent_walk  = (kf->walk_hold > 0U);
    bool eff_stat          = is_stationary && !is_coherent_walk;
    bool rescued_from_zupt = is_stationary && is_coherent_walk;

    /* Natural, unlocked FilterStrength.SMOOTH ("Mượt") 2D CV-EKF profile (1:1 iPhone DLTDOASolver.swift):
     * Zero position deadbands, zero motion locks, smooth walking + calm convergence at rest */
    double sigma_a     = eff_stat ? 0.035 : (is_multi_zone ? 0.72  : 0.55);
    double sigma_pos   = eff_stat ? 0.020 : (is_multi_zone ? 0.13  : 0.10);
    double min_p00     = eff_stat ? 0.016 : (is_multi_zone ? 0.016 : 0.012);
    double min_pv      = eff_stat ? 0.04  : (is_multi_zone ? 0.09  : 0.07);
    double vel_damping = eff_stat ? 0.15  : 0.72;
    double max_speed   = eff_stat ? 0.55  : 2.20;
    double max_slew    = eff_stat ? 1.30  : 1.90;

    kalman_2d_predict(kf, dt, sigma_a, sigma_pos, vel_damping, min_p00, min_pv);

    if (rescued_from_zupt)
    {
        if (kf->p[0] < 0.065) kf->p[0] = 0.065;
        if (kf->p[5] < 0.065) kf->p[5] = 0.065;
        if (max_slew < 2.20)  max_slew = 2.20;
    }

    double floor_sig  = is_multi_zone ? 0.34 : ((anchor_count >= 4U) ? 0.42 : 0.58);
    double excess_rms = (anchor_count >= 4U)
                            ? ((rms_m > 0.22) ? (rms_m - 0.22) : 0.0)
                            : ((rms_m > 0.08) ? (rms_m - 0.08) : 0.0);
    double extra_sig  = clamp_d(floor_sig + 0.70 * excess_rms, floor_sig, 1.50);
    double floor_var  = extra_sig * extra_sig;
    double stat_mult  = eff_stat ? 3.8 : 1.0;

    double r_xx, r_xy, r_yy;
    if (has_cov && isfinite(cov_xx) && isfinite(cov_xy) && isfinite(cov_yy) && cov_xx > 0.0 && cov_yy > 0.0)
    {
        r_xx = ((cov_xx + floor_var < 4.0) ? (cov_xx + floor_var) : 4.0) * stat_mult;
        r_yy = ((cov_yy + floor_var < 4.0) ? (cov_yy + floor_var) : 4.0) * stat_mult;
        double max_o = 0.92 * sqrt(r_xx * r_yy);
        r_xy = clamp_d(cov_xy * stat_mult, -max_o, max_o);
    }
    else
    {
        r_xx = floor_var * stat_mult;
        r_xy = 0.0;
        r_yy = floor_var * stat_mult;
    }

    double yx = meas_x - kf->st_x;
    double yy = meas_y - kf->st_y;

    double s00b = kf->p[0] + r_xx;
    double s01b = kf->p[1] + r_xy;
    double s11b = kf->p[5] + r_yy;
    double detb = s00b * s11b - s01b * s01b;
    if (detb < 1e-9) detb = 1e-9;
    double nis_2d = (s11b * yx * yx - 2.0 * s01b * yx * yy + s00b * yy * yy) / detb;

    /* Continuous Soft-Huber Mahalanobis gate (SMOOTH = 3.5) + iPhone 1-zone stationary spike guard */
    double jump_d = hypot(yx, yy);
    const double nis_gate = 3.5;
    double r_scale = 1.0;
    if (eff_stat && !is_multi_zone && jump_d > 0.85)
    {
        r_scale = 6.0;
    }
    else if (!rescued_from_zupt && nis_2d > nis_gate)
    {
        r_scale = (nis_2d / nis_gate) * 2.0;
        if (r_scale > 16.0) r_scale = 16.0;
    }
    r_xx *= r_scale;
    r_xy *= r_scale;
    r_yy *= r_scale;

    double s00 = kf->p[0] + r_xx;
    double s01 = kf->p[1] + r_xy;
    double s11 = kf->p[5] + r_yy;
    double det = s00 * s11 - s01 * s01;
    if (det > 1e-9)
    {
        double inv00 =  s11 / det;
        double inv01 = -s01 / det;
        double inv11 =  s00 / det;

        double k[8];
        k[0] = kf->p[0]  * inv00 + kf->p[1]  * inv01; k[1] = kf->p[0]  * inv01 + kf->p[1]  * inv11;
        k[2] = kf->p[4]  * inv00 + kf->p[5]  * inv01; k[3] = kf->p[4]  * inv01 + kf->p[5]  * inv11;
        k[4] = kf->p[8]  * inv00 + kf->p[9]  * inv01; k[5] = kf->p[8]  * inv01 + kf->p[9]  * inv11;
        k[6] = kf->p[12] * inv00 + kf->p[13] * inv01; k[7] = kf->p[12] * inv01 + kf->p[13] * inv11;

        kf->st_x  += k[0] * yx + k[1] * yy;
        kf->st_y  += k[2] * yx + k[3] * yy;
        kf->st_vx += k[4] * yx + k[5] * yy;
        kf->st_vy += k[6] * yx + k[7] * yy;

        double spd = hypot(kf->st_vx, kf->st_vy);
        if (spd > max_speed && spd > 1e-6)
        {
            double sc = max_speed / spd;
            kf->st_vx *= sc;
            kf->st_vy *= sc;
        }

        double p_old[16];
        memcpy(p_old, kf->p, sizeof(p_old));
        for (int r = 0; r < 4; r++)
        {
            double kr0 = k[r * 2 + 0];
            double kr1 = k[r * 2 + 1];
            for (int c = 0; c < 4; c++)
            {
                kf->p[r * 4 + c] = p_old[r * 4 + c] - kr0 * p_old[0 * 4 + c] - kr1 * p_old[1 * 4 + c];
            }
        }
        for (int r = 0; r < 4; r++)
        {
            for (int c = r; c < 4; c++)
            {
                double sym = 0.5 * (kf->p[r * 4 + c] + kf->p[c * 4 + r]);
                kf->p[r * 4 + c] = sym;
                kf->p[c * 4 + r] = sym;
            }
        }
        if (kf->p[0]  < 1e-5) kf->p[0]  = 1e-5;
        if (kf->p[5]  < 1e-5) kf->p[5]  = 1e-5;
        if (kf->p[10] < 1e-5) kf->p[10] = 1e-5;
        if (kf->p[15] < 1e-5) kf->p[15] = 1e-5;
    }

    double step_x    = kf->st_x - prev_x;
    double step_y    = kf->st_y - prev_y;
    double step_dist = hypot(step_x, step_y);
    double max_step  = max_slew * dt;
    if (step_dist > max_step && step_dist > 1e-6)
    {
        double sc = max_step / step_dist;
        kf->st_x  = prev_x + step_x * sc;
        kf->st_y  = prev_y + step_y * sc;
        kf->st_vx = (step_x * sc) / dt;
        kf->st_vy = (step_y * sc) / dt;
    }

    *out_x = kf->st_x;
    *out_y = kf->st_y;
}

/* =========================================================================
 * Firmware Runtime (QM33 / DW3000 RX, Phase 2 Scheduler & BLE Broadcast)
 * ========================================================================= */
#ifndef DLTDOA_HOST_TEST

typedef enum
{
    DLTDOA_STATE_ACQUIRE = 0,
    DLTDOA_STATE_TRACK   = 1,
} dltdoa_sched_state_e;

typedef struct
{
    bool     known;
    uint16_t mac;
    double   x_m;
    double   y_m;
    double   z_m;
} dltdoa_anchor_cache_t;

typedef struct
{
    bool          active;
    uint16_t      block_idx;
    uint8_t       round_idx;
    bool          has_poll;
    bool          has_final;
    uint64_t      poll_tx_ticks;
    uint64_t      poll_rx_ticks;
    uint64_t      final_tx_ticks;
    uint64_t      final_rx_ticks;
    uint8_t       count;
    dltdoa_meas_t meas[DLTDOA_MAX_ANCHORS];
} dltdoa_round_buf_t;

#define DLTDOA_MAX_KNOWN_ANCHORS  64U

static dltdoa_anchor_cache_t s_anchor_cache[DLTDOA_MAX_KNOWN_ANCHORS];
static dltdoa_round_buf_t    s_round;
static dltdoa_fix_t          s_last_fix;
static dltdoa_sched_state_e  s_sched_state = DLTDOA_STATE_ACQUIRE;

static double                s_cfo_scale = 1.0;
static bool                  s_has_cfo = false;
static dltdoa_kalman_2d_t    s_kalman;
static TickType_t            s_last_fix_tick = 0;

/* LIS2DE12 50 Hz 8-bit LP HPF IMU ZUPT state (72 mg 3D threshold rejects +/-2..3 LSB stationary quantization noise
 * while P0.24 hardware INT1 wakes MCU in 40 ms on pickup/walk; 800 ms holdoff bridges footsteps smoothly) */
#define DLTDOA_IMU_MOVE_THS_MG   72
#define DLTDOA_IMU_ZUPT_HOLD_MS  800U
static bool                  s_imu_available = false;
static TickType_t            s_last_motion_tick = 0;
static int16_t               s_last_acc_mg = 0;
static bool                  s_fast_acquire_once = false;
static bool                  s_force_ble_next_fix = false;

/* Settle-Before-Sleep: require 3 consecutive clean stationary fixes (rms <= 30 cm, anc >= 4,
 * jump <= 50 cm) and lock their median before turning UWB OFF, so a noisy/blocked last fix
 * when setting the Tag down can never freeze a wrong position! */
static double                s_stat_xs[DLTDOA_STAT_SETTLE_MIN];
static double                s_stat_ys[DLTDOA_STAT_SETTLE_MIN];
static uint8_t               s_stat_settle_cnt = 0U;
static uint8_t               s_stat_wake_blks  = 0U;
static bool                  s_stat_best_valid = false;
static double                s_stat_best_x = 0.0;
static double                s_stat_best_y = 0.0;
static double                s_stat_best_rms = 99.0;

static void dltdoa_stat_settle_reset(void)
{
    s_stat_settle_cnt = 0U;
    s_stat_wake_blks  = 0U;
    s_stat_best_valid = false;
    s_stat_best_rms   = 99.0;
}

static double median3_d(double a, double b, double c)
{
    if (a > b) { double t = a; a = b; b = t; }
    if (b > c) { double t = b; b = c; c = t; }
    if (a > b) { double t = a; a = b; b = t; }
    return b;
}

static double median4_d(double a, double b, double c, double d)
{
    if (a > b) { double t = a; a = b; b = t; }
    if (c > d) { double t = c; c = d; d = t; }
    if (a > c) { double t = a; a = c; c = t; }
    if (b > d) { double t = b; b = d; d = t; }
    return 0.5 * (b + c);
}

/* Stateful per-(ref,obs) Median-3 + 0.50 EMA TDoA pre-filter strictly for single-round fallback
 * (1:1 port of iOS TDOARangeDiffFilter in DLTDOAManager.swift:L755 & L1720; multi-round stays raw zero-lag) */
#define DLTDOA_SR_PAIR_FILTER_SLOTS 32U
typedef struct
{
    bool       used;
    uint16_t   ref_mac;
    uint16_t   obs_mac;
    uint8_t    cnt;
    double     win[3];
    bool       has_ema;
    double     ema;
    TickType_t last_tick;
} dltdoa_sr_pair_filt_t;

static dltdoa_sr_pair_filt_t s_sr_pair_filt[DLTDOA_SR_PAIR_FILTER_SLOTS];

static double sr_pair_dd_filter(uint16_t ref_mac, uint16_t obs_mac, double raw_dd_m, double baseline_m)
{
    TickType_t now = xTaskGetTickCount();
    double max_phys = (baseline_m > 0.25) ? baseline_m : 0.25;
    double limit    = max_phys * 0.98;
    if (limit < 0.20) limit = 0.20;
    double clamped  = clamp_d(raw_dd_m, -limit, limit);

    int slot = -1;
    int oldest = 0;
    uint32_t oldest_age = 0U;
    for (uint8_t i = 0U; i < DLTDOA_SR_PAIR_FILTER_SLOTS; i++)
    {
        if (s_sr_pair_filt[i].used && s_sr_pair_filt[i].ref_mac == ref_mac && s_sr_pair_filt[i].obs_mac == obs_mac)
        {
            slot = (int)i;
            break;
        }
        if (!s_sr_pair_filt[i].used)
        {
            if (slot < 0) slot = (int)i;
        }
        else
        {
            uint32_t age = (uint32_t)(now - s_sr_pair_filt[i].last_tick);
            if (age >= oldest_age)
            {
                oldest_age = age;
                oldest     = (int)i;
            }
        }
    }
    if (slot < 0) slot = oldest;

    dltdoa_sr_pair_filt_t *e = &s_sr_pair_filt[slot];
    if (!e->used || e->ref_mac != ref_mac || e->obs_mac != obs_mac ||
        (now - e->last_tick) > pdMS_TO_TICKS(2500U))
    {
        e->used    = true;
        e->ref_mac = ref_mac;
        e->obs_mac = obs_mac;
        e->cnt     = 0U;
        e->has_ema = false;
        e->ema     = 0.0;
    }

    if (fabs(raw_dd_m) > (max_phys * 1.03 + 0.35))
    {
        return e->has_ema ? (0.80 * e->ema + 0.20 * clamped) : clamped;
    }

    e->last_tick = now;
    if (e->cnt < 3U)
    {
        e->win[e->cnt++] = clamped;
    }
    else
    {
        e->win[0] = e->win[1];
        e->win[1] = e->win[2];
        e->win[2] = clamped;
    }

    double med = (e->cnt == 1U) ? e->win[0]
               : ((e->cnt == 2U) ? (0.5 * (e->win[0] + e->win[1]))
                                 : median3_d(e->win[0], e->win[1], e->win[2]));
    e->ema     = e->has_ema ? (e->ema + 0.50 * (med - e->ema)) : med;
    e->has_ema = true;
    return e->ema;
}

static TickType_t            s_last_poll_tick = 0;
static TickType_t            s_last_ble_tx_tick = 0;
static uint8_t               s_miss_count = 0;
static uint16_t              s_ble_pack_id = 0U;
static bool                  s_ble_pack_id_inited = false;
static uint32_t              s_ble_tx_cnt = 0U;
static uint8_t               s_ble_anchor_rr = 0;
static uint32_t              s_rx_good_total = 0;
static uint32_t              s_rx_err_total = 0;
static uint32_t              s_fix_total = 0;
static uint32_t              s_track_cycle_cnt = 0;
static bool                  s_dw_sleeping = false;
static bool                  s_dw_irq_armed = false;
static TickType_t            s_led_last_hb_tick = 0;
static uint32_t              s_led_pending_pulse_ms = 0;

/* QM33 / DW3000 Ch9 BPRF SP1 configuration matching QM35 DL-TDoA anchors */
static dwt_config_t s_dltdoa_uwb_cfg = {
    .chan           = DLTDOA_CHANNEL,
    .txPreambLength = DWT_PLEN_64,
    .rxPAC          = DWT_PAC8,
    .txCode         = DLTDOA_PREAMBLE_CODE,
    .rxCode         = DLTDOA_PREAMBLE_CODE,
    .sfdType        = DWT_SFD_IEEE_4Z,
    .dataRate       = DWT_BR_6M8,
    .phrMode        = DWT_PHRMODE_STD,
    .phrRate        = DWT_PHRRATE_STD,
    .sfdTO          = (64 + 1 + 8 - 8),
    .stsMode        = DWT_STS_MODE_1,
    .stsLength      = DWT_STS_LEN_64,
    .pdoaMode       = DWT_PDOA_M0,
};

static bool dltdoa_imu_poll_stationary(void)
{
    if (!s_imu_available)
    {
        return false;
    }

    TickType_t now = xTaskGetTickCount();
    bool hold_expired = ((now - s_last_motion_tick) >= pdMS_TO_TICKS(DLTDOA_IMU_ZUPT_HOLD_MS));

    /* Zero-I2C fast path (0 uA, 15 ns): while already stationary, if hardware latched INT1 pin (P0.24)
     * is still LOW, zero >=48 mg motion occurred — skip powering up TWI1 completely! */
    if (hold_expired && !lis2_has_motion_irq_pin())
    {
        s_last_acc_mg = 0;
        return true;
    }

    int16_t acc_mg = 0;
    bool latched = false;
    if (lis2_poll_motion_mg(&acc_mg, &latched))
    {
        s_last_acc_mg = acc_mg;
        if (latched || acc_mg >= DLTDOA_IMU_MOVE_THS_MG)
        {
            s_last_motion_tick = now;
            return false;
        }
    }

    return ((now - s_last_motion_tick) >= pdMS_TO_TICKS(DLTDOA_IMU_ZUPT_HOLD_MS));
}

static uint32_t dltdoa_get_active_block_skip(void)
{
    /* High-Priority SOS forces continuous 4.0 Hz active UWB tracking (zero stationary sleep) */
    if (tag_hw_is_sos_active() || !s_imu_available)
    {
        return DLTDOA_SKIP_MOVING;
    }
    uint32_t still_ms = (uint32_t)((xTaskGetTickCount() - s_last_motion_tick) * portTICK_PERIOD_MS);
    if (still_ms >= DLTDOA_DEEP_IDLE_ENTER_MS)
    {
        return DLTDOA_SKIP_DEEP_IDLE;
    }
    if (still_ms >= DLTDOA_IDLE_ENTER_MS)
    {
        return DLTDOA_SKIP_IDLE;
    }
    return DLTDOA_SKIP_MOVING;
}

static void anchor_cache_recompute_bounds(void)
{
    double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
    uint8_t cnt = 0U;
    for (uint8_t i = 0; i < DLTDOA_MAX_KNOWN_ANCHORS; i++)
    {
        if (!s_anchor_cache[i].known) continue;
        if (s_anchor_cache[i].x_m < min_x) min_x = s_anchor_cache[i].x_m;
        if (s_anchor_cache[i].x_m > max_x) max_x = s_anchor_cache[i].x_m;
        if (s_anchor_cache[i].y_m < min_y) min_y = s_anchor_cache[i].y_m;
        if (s_anchor_cache[i].y_m > max_y) max_y = s_anchor_cache[i].y_m;
        cnt++;
    }
    if (cnt >= 2U)
    {
        s_dyn_min_x      = min_x - 2.0;
        s_dyn_max_x      = max_x + 2.0;
        s_dyn_min_y      = min_y - 2.0;
        s_dyn_max_y      = max_y + 2.0;
        s_has_dyn_bounds = true;
    }
}

static void anchor_cache_update(uint16_t mac, int32_t x_mm, int32_t y_mm, int32_t z_mm)
{
    int free_idx = -1;
    for (uint8_t i = 0; i < DLTDOA_MAX_KNOWN_ANCHORS; i++)
    {
        if (s_anchor_cache[i].known && s_anchor_cache[i].mac == mac)
        {
            s_anchor_cache[i].x_m = (double)x_mm * 0.001;
            s_anchor_cache[i].y_m = (double)y_mm * 0.001;
            s_anchor_cache[i].z_m = (double)z_mm * 0.001;
            anchor_cache_recompute_bounds();
            return;
        }
        if (!s_anchor_cache[i].known && free_idx < 0)
        {
            free_idx = (int)i;
        }
    }
    if (free_idx >= 0)
    {
        s_anchor_cache[free_idx].known = true;
        s_anchor_cache[free_idx].mac   = mac;
        s_anchor_cache[free_idx].x_m   = (double)x_mm * 0.001;
        s_anchor_cache[free_idx].y_m   = (double)y_mm * 0.001;
        s_anchor_cache[free_idx].z_m   = (double)z_mm * 0.001;
        anchor_cache_recompute_bounds();
        DLTDOA_LOG("[DLTDOA] ANCHOR 0x%04X loc=(%ld,%ld,%ld)mm\r\n",
                   mac, (long)x_mm, (long)y_mm, (long)z_mm);
    }
}

static bool anchor_cache_lookup(uint16_t mac, double *x_m, double *y_m, double *z_m)
{
    for (uint8_t i = 0; i < DLTDOA_MAX_KNOWN_ANCHORS; i++)
    {
        if (s_anchor_cache[i].known && s_anchor_cache[i].mac == mac)
        {
            *x_m = s_anchor_cache[i].x_m;
            *y_m = s_anchor_cache[i].y_m;
            *z_m = s_anchor_cache[i].z_m;
            return true;
        }
    }
    return false;
}

static void dltdoa_radio_apply_cfg(void)
{
    dwt_forcetrxoff();
    (void)dwt_configure(&s_dltdoa_uwb_cfg);
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE);
    dwt_configureframefilter(DWT_FF_DISABLE, 0);
    dwt_setpreambledetecttimeout(0);
    dwt_setrxtimeout(0);
#if DLTDOA_SNIFF_ENABLE
    dwt_setsniffmode(1, DLTDOA_SNIFF_ON_PAC, DLTDOA_SNIFF_OFF_US);
#else
    dwt_setsniffmode(0, 0, 0);
#endif

    /* Ensure IRQ line is 0V low (SPIRDY disabled & cleared) and save full FiRa RX config to AON */
    dwt_setinterrupt(0xFFFFFFFFUL, 0xFFFFFFFFUL, DWT_DISABLE_INT);
    dwt_writesysstatuslo(0xFFFFFFFFUL);
    dwt_writesysstatushi(0xFFFFFFFFUL);
    dwt_configuresleep(DWT_CONFIG | DWT_LOADDGC | DWT_PGFCAL,
                       DWT_PRES_SLEEP | DWT_WAKE_WUP | DWT_SLP_EN);
}

/**
 * Guarantee DW3000/QM33110 is awake and responsive; if wakeup pin fails after deep sleep
 * or SPI reads 0xFFFFFFFF, perform a hard DWIC reset and re-initialize radio + sleep config.
 */
static bool dltdoa_uwb_recover(const char *reason)
{
    if (s_dw_sleeping)
    {
        qplatform_uwb_spi_set_fast_rate_freq();
        s_dw_sleeping = false;
    }
    if (vota_uwb_ensure_awake())
    {
        dltdoa_radio_apply_cfg();
        return true;
    }
    DLTDOA_LOG("[DLTDOA] UWB_RECOVER (%s): hard reset_DWIC()...\r\n", reason);
    reset_DWIC();
    qplatform_uwb_spi_set_fast_rate_freq();
    (void)dwt_initialise(DWT_DW_INIT);
    if (vota_uwb_ensure_awake())
    {
        dltdoa_radio_apply_cfg();
        DLTDOA_LOG("[DLTDOA] UWB_RECOVER OK\r\n");
        return true;
    }
    DLTDOA_LOG("[DLTDOA] UWB_RECOVER FAILED\r\n");
    return false;
}

static void round_reset(void)
{
    memset(&s_round, 0, sizeof(s_round));
}

static void round_add_dtm(const dltdoa_dtm_t *dtm)
{
    if (dtm->has_location)
    {
        anchor_cache_update(dtm->src_mac, dtm->x_mm, dtm->y_mm, dtm->z_mm);
    }

    if (!s_round.active || s_round.block_idx != dtm->block_idx || s_round.round_idx != dtm->round_idx)
    {
        round_reset();
        s_round.active    = true;
        s_round.block_idx = dtm->block_idx;
        s_round.round_idx = dtm->round_idx;
    }

    if (dtm->msg_type == DLTDOA_MSG_FINAL)
    {
        s_round.has_final      = true;
        s_round.final_tx_ticks = dtm->tx_ts_ticks;
        s_round.final_rx_ticks = dtm->rx_ts_ticks;
        return;
    }

    /* Update existing anchor entry or append new one; keep Poll at index 0 */
    int slot = -1;
    if (dtm->msg_type == DLTDOA_MSG_POLL)
    {
        s_round.has_poll      = true;
        s_round.poll_tx_ticks = dtm->tx_ts_ticks;
        s_round.poll_rx_ticks = dtm->rx_ts_ticks;
        slot = 0;
        if (s_round.count == 0U) s_round.count = 1U;
    }
    else
    {
        for (uint8_t i = 1U; i < s_round.count; i++)
        {
            if (s_round.meas[i].mac == dtm->src_mac)
            {
                slot = (int)i;
                break;
            }
        }
        if (slot < 0)
        {
            if (s_round.count == 0U) s_round.count = 1U; /* Reserve slot 0 for Poll */
            if (s_round.count < DLTDOA_MAX_ANCHORS)
            {
                slot = (int)s_round.count++;
            }
        }
    }

    if (slot < 0)
    {
        return;
    }

    dltdoa_meas_t *m = &s_round.meas[slot];
    m->valid    = true;
    m->mac      = dtm->src_mac;
    m->tx_ticks = dtm->tx_ts_ticks;
    m->rx_ticks = dtm->rx_ts_ticks;

    /* First-path aware effective RSSI (dBm):
     * Pure LOS has (RSSI - FP_Power) <= 6 dB; body-shadowed / wall-reflected NLOS during walking
     * attenuates the direct path so (RSSI - FP_Power) rises to 8..18 dB -> penalize effective RSSI! */
    double rssi_dbm = (isfinite(dtm->rssi_dbm) && dtm->rssi_dbm < -10.0 && dtm->rssi_dbm > -125.0)
                          ? dtm->rssi_dbm : -85.0;
    double fp_dbm   = (isfinite(dtm->fp_dbm) && dtm->fp_dbm < -10.0 && dtm->fp_dbm > -130.0)
                          ? dtm->fp_dbm : rssi_dbm;
    double nlos_gap = (rssi_dbm - fp_dbm) - 6.0;
    if (nlos_gap < 0.0)  nlos_gap = 0.0;
    if (nlos_gap > 10.0) nlos_gap = 10.0;
    m->eff_rssi_dbm = rssi_dbm - 0.50 * nlos_gap;

    if (dtm->has_location)
    {
        m->x_m = (double)dtm->x_mm * 0.001;
        m->y_m = (double)dtm->y_mm * 0.001;
        m->z_m = (double)dtm->z_mm * 0.001;
        m->has_coord = true;
    }
    else
    {
        m->has_coord = anchor_cache_lookup(dtm->src_mac, &m->x_m, &m->y_m, &m->z_m);
    }
}

static void ble_broadcast_anchor_next(void)
{
    uint8_t n_known = 0;
    uint8_t idxs[DLTDOA_MAX_KNOWN_ANCHORS];
    for (uint8_t i = 0; i < DLTDOA_MAX_KNOWN_ANCHORS; i++)
    {
        if (s_anchor_cache[i].known)
        {
            idxs[n_known++] = i;
        }
    }
    if (n_known == 0U)
    {
        return;
    }

    uint8_t slot = idxs[s_ble_anchor_rr % n_known];
    s_ble_anchor_rr++;
    const dltdoa_anchor_cache_t *a = &s_anchor_cache[slot];

    int32_t x_cm = (int32_t)lround(a->x_m * 100.0);
    int32_t y_cm = (int32_t)lround(a->y_m * 100.0);
    int32_t z_dm = (int32_t)lround(a->z_m * 10.0);
    if (x_cm > 32767) x_cm = 32767;
    if (x_cm < -32768) x_cm = -32768;
    if (y_cm > 32767) y_cm = 32767;
    if (y_cm < -32768) y_cm = -32768;
    if (z_dm > 127) z_dm = 127;
    if (z_dm < -128) z_dm = -128;

    beacon_frame_send.company_identifier = 0x0059U;
    beacon_frame_send.device_type        = 0x02U;
    beacon_frame_send.adv_data_length    = 0x15U;
    memcpy(beacon_frame_send.beacon_key, BEACON_KEY, sizeof(beacon_frame_send.beacon_key));
    memcpy(beacon_frame_send.id_src, ID_MAC_FRAME, sizeof(beacon_frame_send.id_src));

    int16_t sx = (int16_t)x_cm;
    int16_t sy = (int16_t)y_cm;
    beacon_frame_send.id_des[0] = (uint8_t)(sx & 0xFF);
    beacon_frame_send.id_des[1] = (uint8_t)((sx >> 8) & 0xFF);
    beacon_frame_send.id_des[2] = (uint8_t)(sy & 0xFF);
    beacon_frame_send.id_des[3] = (uint8_t)((sy >> 8) & 0xFF);
    beacon_frame_send.id_des[4] = (uint8_t)((int8_t)z_dm);

    beacon_frame_send.major.cmd_id    = DLTDOA_BLE_CMD_ID_ANCHOR;
    beacon_frame_send.major.cmd_pos   = slot;
    beacon_frame_send.minor.high_byte = (uint8_t)((a->mac >> 8) & 0xFFU);
    beacon_frame_send.minor.low_byte  = (uint8_t)(a->mac & 0xFFU);
    beacon_frame_send.measured_rssi   = -60;

    /* 3-event burst @ 30ms (~0.02 mAs total) guarantees Android scanner catch across Wi-Fi coexistence */
    advertising_send_burst(&beacon_frame_send, 3U, 30U);
}

static void ble_broadcast_d3_telemetry(const dltdoa_fix_t *fix,
                                       bool                advance_packid,
                                       bool                force_immediate)
{
#if DLTDOA_BLE_TX_ENABLE
    TickType_t now = xTaskGetTickCount();
    if (!force_immediate && ((now - s_last_ble_tx_tick) < pdMS_TO_TICKS(DLTDOA_BLE_TX_INTERVAL_MS)))
    {
        return;
    }
    s_last_ble_tx_tick = now;

    bool sos_now = tag_hw_is_sos_active();
    bool is_stationary_mode = (!sos_now) && (dltdoa_get_active_block_skip() > DLTDOA_SKIP_MOVING);
    (void)ble_broadcast_anchor_next;
    (void)s_ble_tx_cnt;

    /* Advance 16-bit pack_id (+1 per position emission or SOS transition, wraps 65535 -> 0) */
    if (!s_ble_pack_id_inited)
    {
        s_ble_pack_id        = 0U;
        s_ble_pack_id_inited = true;
    }
    else if (advance_packid)
    {
        s_ble_pack_id++; /* uint16_t automatic overflow wrap: 65535 + 1 -> 0 */
    }

    bool has_fix = (fix != NULL) && fix->valid;
    int32_t x_cm = has_fix ? (int32_t)lround(fix->x_m * 100.0) : 0;
    int32_t y_cm = has_fix ? (int32_t)lround(fix->y_m * 100.0) : 0;
    if (x_cm > 32767)  x_cm = 32767;
    if (x_cm < -32768) x_cm = -32768;
    if (y_cm > 32767)  y_cm = 32767;
    if (y_cm < -32768) y_cm = -32768;

    uint32_t rms_dm = has_fix ? (uint32_t)lround(fix->rms_m * 10.0) : 0U;
    if (rms_dm > 255U) rms_dm = 255U;
    uint8_t anc_cnt = has_fix ? (uint8_t)(fix->anchor_count & 0x0FU) : 0U;

    uint8_t batt_pct = tag_hw_get_battery_percent();
    if (batt_pct > 100U) batt_pct = 100U;
    uint8_t chg_st = (uint8_t)(tag_hw_get_charge_state() & 0x03U);

    tag_ble_d3_frame_t d3;
    memset(&d3, 0, sizeof(d3));
    d3.company_identifier = APP_COMPANY_IDENTIFIER; /* 0x0059 */
    d3.frame_type         = TAG_BLE_FRAME_V3;       /* 0xD3 */
    tag_hw_get_serial10_bcd(d3.tag_id_bcd);
    tag_hw_get_ble_mac_msb(d3.tag_mac);
    d3.x_cm       = (int16_t)x_cm;
    d3.y_cm       = (int16_t)y_cm;
    d3.pack_id    = s_ble_pack_id;
    d3.sos_batt   = (uint8_t)((sos_now ? 0x80U : 0x00U) | (batt_pct & 0x7FU));
    d3.fw_ver     = (uint8_t)FIRMWARE_VERSION;
    d3.status_anc = (uint8_t)((chg_st << 6) |
                              (has_fix ? 0x20U : 0x00U) |
                              (is_stationary_mode ? 0x10U : 0x00U) |
                              anc_cnt);
    d3.rms_dm     = (uint8_t)rms_dm;
    d3.z_dm       = has_fix ? (int8_t)lround(DLTDOA_TAG_Z_M * 10.0) : 0;

    /* Emit dense 6-event burst @ 20 ms while moving or SOS (zero phone scan misses in Wi-Fi offices!),
     * and 5 events @ 25 ms when stationary (~25 uA avg). */
    uint8_t  n_evts = is_stationary_mode ? 5U : 6U;
    uint16_t iv_ms  = is_stationary_mode ? 25U : 20U;
    advertising_send_d3_burst(&d3, n_evts, iv_ms);
#else
    (void)fix;
    (void)advance_packid;
    (void)force_immediate;
#endif
}

static void ble_broadcast_fix(const dltdoa_fix_t *fix)
{
    ble_broadcast_d3_telemetry(fix, true, false);
}

typedef struct
{
    bool     valid;
    double   x_m;
    double   y_m;
    double   rms_m;
    double   cov_xx;
    double   cov_xy;
    double   cov_yy;
    bool     has_cov;
    double   mean_rssi_dbm;
    double   outside_dist_m;
    bool     wall_clamped;
    bool     is_multi_zone;
    uint8_t  round_count;
    uint8_t  inlier_count;
    uint8_t  pair_count;
    uint8_t  anchor_count;
    uint16_t block_idx;
    uint8_t  round_idx;
    bool     has_final;
} dltdoa_cand_fix_t;

#define DLTDOA_MAX_ZONE_SLOTS  12U

/* Per-Initiator Active-PLL CFO Cache (1:1 port of iOS PerInitiatorClockTracker & Android PerInitiatorCfoTracker):
 * Each REF/BRIDGE runs Local Monotonic CTB on its own 38.4 MHz crystal (+/-1..5 ppm apart).
 * Strictly updated from intra-round Active-PLL Poll->Final (NEVER across 250 ms DEEPSLEEP!). */
typedef struct
{
    bool       has_cfo;
    uint16_t   init_mac;
    double     cfo_scale;
    double     win[5];
    uint8_t    win_cnt;
    uint8_t    win_idx;
    uint8_t    rej_cnt;
    TickType_t last_upd_tick;
} dltdoa_rr_cfo_t;

static dltdoa_cand_fix_t         s_block_best;
static dltdoa_cand_fix_t         s_blk_cands[DLTDOA_MAX_ZONE_SLOTS];
static dltdoa_rr_cfo_t           s_rr_cfo[DLTDOA_MAX_ZONE_SLOTS];
static uint8_t                   s_locked_zone_rr   = 0xFFU;
static TickType_t                s_locked_zone_tick = 0U;
static uint8_t                   s_zone_chal_rr     = 0xFFU;
static uint8_t                   s_zone_chal_streak = 0U;
static dltdoa_pair_eq_t          s_blk_pairs[DLTDOA_MAX_BLK_PAIRS];
static uint8_t                   s_blk_pair_cnt     = 0U;
static uint16_t                  s_blk_round_mask   = 0U;
#define DLTDOA_BLK_MAX_UNIQ_ANC  32U
static uint16_t                  s_blk_uniq_macs[DLTDOA_BLK_MAX_UNIQ_ANC];
static double                    s_blk_uniq_x[DLTDOA_BLK_MAX_UNIQ_ANC];
static double                    s_blk_uniq_y[DLTDOA_BLK_MAX_UNIQ_ANC];
static double                    s_blk_uniq_rssi[DLTDOA_BLK_MAX_UNIQ_ANC];
static uint8_t                   s_blk_uniq_cnt     = 0U;
static uint16_t                  s_blk_last_idx     = 0U;
static uint8_t                   s_blk_dom_rr       = 0U;
static bool                      s_blk_any_final    = false;
static double                    s_blk_rssi_prior_x = 0.0;
static double                    s_blk_rssi_prior_y = 0.0;
static bool                      s_blk_has_rssi_pr  = false;
static uint8_t                   s_max_seen_rr       = 2U; /* Highest round_idx heard recently (min R2 -> 3 rounds) */
static uint8_t                   s_recent_max_rr     = 0U;
static uint8_t                   s_max_rr_stale_blks = 0U;

static double rr_cfo_window_median(const dltdoa_rr_cfo_t *rc)
{
    double tmp[5];
    uint8_t n = rc->win_cnt;
    for (uint8_t i = 0; i < n; i++) tmp[i] = rc->win[i];
    for (uint8_t i = 1U; i < n; i++)
    {
        double key = tmp[i];
        int j = (int)i - 1;
        while (j >= 0 && tmp[j] > key)
        {
            tmp[j + 1] = tmp[j];
            j--;
        }
        tmp[j + 1] = key;
    }
    return tmp[n / 2U];
}

static void blk_add_uniq_anchor(uint16_t mac, double x_m, double y_m, double eff_rssi_dbm)
{
    for (uint8_t i = 0; i < s_blk_uniq_cnt; i++)
    {
        if (s_blk_uniq_macs[i] == mac)
        {
            if (eff_rssi_dbm > s_blk_uniq_rssi[i])
            {
                s_blk_uniq_rssi[i] = eff_rssi_dbm;
                s_blk_uniq_x[i]    = x_m;
                s_blk_uniq_y[i]    = y_m;
            }
            return;
        }
    }
    if (s_blk_uniq_cnt < DLTDOA_BLK_MAX_UNIQ_ANC)
    {
        s_blk_uniq_macs[s_blk_uniq_cnt] = mac;
        s_blk_uniq_x[s_blk_uniq_cnt]    = x_m;
        s_blk_uniq_y[s_blk_uniq_cnt]    = y_m;
        s_blk_uniq_rssi[s_blk_uniq_cnt] = eff_rssi_dbm;
        s_blk_uniq_cnt++;
    }
}

static void block_best_reset(void)
{
    memset(&s_block_best, 0, sizeof(s_block_best));
    memset(s_blk_cands, 0, sizeof(s_blk_cands));
    s_blk_pair_cnt     = 0U;
    s_blk_round_mask   = 0U;
    s_blk_uniq_cnt     = 0U;
    s_blk_any_final    = false;
    s_blk_rssi_prior_x = 0.0;
    s_blk_rssi_prior_y = 0.0;
    s_blk_has_rssi_pr  = false;
}

/* Unified dB-scale LOS Zone Quality Score (matched 1:1 with iOS DLTDOAManager.swift & Android) */
static double zone_cand_score_db(const dltdoa_cand_fix_t *c)
{
    bool   is_four      = (c->anchor_count >= 4U);
    double anchor_bonus = (is_four && c->outside_dist_m < 2.5) ? 5.5 : (is_four ? 1.5 : 0.0);
    double rms_pen      = is_four
                              ? ((c->rms_m > 0.35) ? (5.0 * (c->rms_m - 0.35)) : 0.0)
                              : ((c->rms_m > 0.15) ? (12.0 * (c->rms_m - 0.15)) : 0.0);
    double outside_pen  = 3.0 * c->outside_dist_m +
                          ((c->wall_clamped && c->outside_dist_m > 2.0) ? 8.0 : 0.0);
    double lock_bonus   = (c->round_idx == s_locked_zone_rr) ? 4.0 : 0.0;
    return c->mean_rssi_dbm - rms_pen - outside_pen + anchor_bonus + lock_bonus;
}

static double round_compute_mean_rssi_dbm(void)
{
    double top[3] = { -130.0, -130.0, -130.0 };
    uint8_t n_valid = 0U;
    for (uint8_t i = 0; i < s_round.count && i < DLTDOA_MAX_ANCHORS; i++)
    {
        if (!s_round.meas[i].valid) continue;
        double r = meas_eff_rssi(&s_round.meas[i], -88.0);
        n_valid++;
        if (r > top[0])      { top[2] = top[1]; top[1] = top[0]; top[0] = r; }
        else if (r > top[1]) { top[2] = top[1]; top[1] = r; }
        else if (r > top[2]) { top[2] = r; }
    }
    if (n_valid == 0U) return -90.0;
    uint8_t k = (n_valid < 3U) ? n_valid : 3U;
    double sum = 0.0;
    for (uint8_t i = 0; i < k; i++) sum += top[i];
    double top3_mean = sum / (double)k;
    if (s_round.meas[0].valid)
    {
        double poll_r = meas_eff_rssi(&s_round.meas[0], top3_mean);
        return 0.65 * top3_mean + 0.35 * poll_r;
    }
    return top3_mean;
}

static void round_evaluate_candidate(void)
{
    if (!s_round.active || !s_round.has_poll)
    {
        return;
    }

    TickType_t now_cfo_tick = xTaskGetTickCount();
    uint16_t   init_mac     = s_round.meas[0].valid ? s_round.meas[0].mac : 0U;

    /* Look up or allocate cache slot strictly by Initiator MAC (matches Android/iOS PerInitiatorCfoTracker) */
    dltdoa_rr_cfo_t *rc = NULL;
    if (init_mac != 0U)
    {
        for (uint8_t k = 0U; k < DLTDOA_MAX_ZONE_SLOTS; k++)
        {
            if (s_rr_cfo[k].init_mac == init_mac)
            {
                rc = &s_rr_cfo[k];
                break;
            }
        }
        if (rc == NULL)
        {
            uint8_t free_idx = (s_round.round_idx < DLTDOA_MAX_ZONE_SLOTS)
                                   ? s_round.round_idx : (DLTDOA_MAX_ZONE_SLOTS - 1U);
            for (uint8_t k = 0U; k < DLTDOA_MAX_ZONE_SLOTS; k++)
            {
                if (s_rr_cfo[k].init_mac == 0U)
                {
                    free_idx = k;
                    break;
                }
            }
            rc = &s_rr_cfo[free_idx];
            memset(rc, 0, sizeof(*rc));
            rc->init_mac  = init_mac;
            rc->cfo_scale = 1.0;
        }
    }

    /* Strictly intra-round Active-PLL Poll -> Final CFO (NEVER across 250 ms DEEPSLEEP where SYS_TIME stops!) */
    if (rc != NULL && s_round.has_final)
    {
        int64_t d_rx = diff_ts40(s_round.final_rx_ticks, s_round.poll_rx_ticks);
        int64_t d_tx = (int64_t)(s_round.final_tx_ticks - s_round.poll_tx_ticks);
        if (d_rx > 100000LL && d_tx > 100000LL)
        {
            double ratio = (double)d_tx / (double)d_rx;
            if (fabs(ratio - 1.0) < 150e-6)
            {
                /* Preserve warm calibrated crystal CFO across stationary sleep (38.4 MHz XTAL drifts <0.1 ppm/min);
                 * only clear the 5-sample median ring buffer after >30 s while keeping rc->cfo_scale locked! */
                if (rc->has_cfo && dltdoa_rtc_ticks_to_ms(now_cfo_tick - rc->last_upd_tick) > 30000U)
                {
                    rc->win_cnt = 0U;
                    rc->win_idx = 0U;
                    rc->rej_cnt = 0U;
                }
                rc->last_upd_tick    = now_cfo_tick;
                rc->win[rc->win_idx] = ratio;
                rc->win_idx          = (uint8_t)((rc->win_idx + 1U) % 5U);
                if (rc->win_cnt < 5U) rc->win_cnt++;
                double med = rr_cfo_window_median(rc);

                if (!rc->has_cfo)
                {
                    rc->cfo_scale = med;
                    rc->has_cfo   = true;
                    rc->rej_cnt   = 0U;
                }
                else if (fabs(med - rc->cfo_scale) <= 2.5e-6)
                {
                    rc->cfo_scale = 0.85 * rc->cfo_scale + 0.15 * med;
                    rc->rej_cnt   = 0U;
                }
                else
                {
                    /* Auto-recover after 3 consistent medians if crystal drifted > 2.5 ppm */
                    rc->rej_cnt++;
                    if (rc->rej_cnt >= 3U)
                    {
                        rc->cfo_scale = med;
                        rc->rej_cnt   = 0U;
                    }
                }
                s_cfo_scale = rc->cfo_scale;
                s_has_cfo   = true;
            }
        }
    }

    /* Strictly use THIS Initiator's own crystal CFO (NEVER borrow another Initiator's crystal under
     * Local Monotonic CTB, where 0xA003/0xA005/0xA00A differ by +/-3..5 ppm = 1.5..2.4 m fake TDoA error!).
     * Retain own warm crystal lock across stationary sleep up to 180 s if Final was missed on 1 round. */
    bool   rr_has_cfo   = false;
    double rr_cfo_scale = 1.0;
    if (rc != NULL && rc->has_cfo &&
        dltdoa_rtc_ticks_to_ms(now_cfo_tick - rc->last_upd_tick) <= 180000U)
    {
        rr_has_cfo   = true;
        rr_cfo_scale = rc->cfo_scale;
    }

    /* Collect within-round (poll_r, resp_i) pairs using THIS Initiator's exact cached Active-PLL CFO! */
    if (rr_has_cfo && s_round.count >= 2U && s_round.meas[0].valid && s_round.meas[0].has_coord)
    {
        const dltdoa_meas_t *ref = &s_round.meas[0];
        s_blk_last_idx = s_round.block_idx;
        if (s_round.has_final) s_blk_any_final = true;
        uint8_t added_in_rr = 0U;
        for (uint8_t i = 1U; i < s_round.count && i < DLTDOA_MAX_ANCHORS; i++)
        {
            if (!s_round.meas[i].valid || !s_round.meas[i].has_coord) continue;
            if (s_blk_pair_cnt >= DLTDOA_MAX_BLK_PAIRS) break;

            double bx = s_round.meas[i].x_m - ref->x_m;
            double by = s_round.meas[i].y_m - ref->y_m;
            double bz = s_round.meas[i].z_m - ref->z_m;
            double base = sqrt(bx * bx + by * by + bz * bz);
            if (base < 0.20) continue;

            int64_t drx = diff_ts40(s_round.meas[i].rx_ticks, ref->rx_ticks);
            int64_t dtx = (int64_t)(s_round.meas[i].tx_ticks - ref->tx_ticks);
            double raw_dd = (((double)drx * rr_cfo_scale) - (double)dtx) * DLTDOA_METERS_PER_TICK;
            if (fabs(raw_dd) > (base * 1.04 + 0.45)) continue;

            double lim = base * 0.99;
            if (lim < 0.20) lim = 0.20;
            if (raw_dd > lim)       raw_dd = lim;
            else if (raw_dd < -lim) raw_dd = -lim;

            double ref_r = meas_eff_rssi(ref, -85.0);
            double obs_r = meas_eff_rssi(&s_round.meas[i], -86.0);
            double eff_r = (obs_r < ref_r) ? obs_r : ref_r;
            /* True PRF64 QM33110 dBm floor (-104 dBm) keeps all 6..9 LOS/edge anchors in multi-round FUSE */
            if (eff_r < -104.0) continue;

            dltdoa_pair_eq_t *eq = &s_blk_pairs[s_blk_pair_cnt++];
            eq->ref_x         = ref->x_m;
            eq->ref_y         = ref->y_m;
            eq->ref_z         = ref->z_m;
            eq->obs_x         = s_round.meas[i].x_m;
            eq->obs_y         = s_round.meas[i].y_m;
            eq->obs_z         = s_round.meas[i].z_m;
            eq->dd_m          = raw_dd;
            eq->eff_rssi_dbm  = eff_r;
            eq->poll_rssi_dbm = ref_r;
            eq->obs_rssi_dbm  = obs_r;
            eq->ref_mac       = ref->mac;
            eq->obs_mac       = s_round.meas[i].mac;
            eq->round_idx     = s_round.round_idx;

            blk_add_uniq_anchor(ref->mac, ref->x_m, ref->y_m, ref_r);
            blk_add_uniq_anchor(s_round.meas[i].mac, s_round.meas[i].x_m, s_round.meas[i].y_m, obs_r);
            added_in_rr++;
        }
        if (added_in_rr > 0U && s_round.round_idx < DLTDOA_MAX_ZONE_SLOTS)
        {
            s_blk_round_mask |= (uint16_t)(1U << s_round.round_idx);
            s_blk_dom_rr = s_round.round_idx;
        }
    }

    /* Need >= 3 anchors and this Round's CFO calibrated for a standalone single-round solve */
    if (s_round.count < 3U || !rr_has_cfo)
    {
        return;
    }

    if (s_fix_total < 5U)
    {
        int64_t f_drx = s_round.has_final ? diff_ts40(s_round.final_rx_ticks, s_round.poll_rx_ticks) : 0;
        int64_t f_dtx = s_round.has_final ? (int64_t)(s_round.final_tx_ticks - s_round.poll_tx_ticks) : 0;
        DLTDOA_LOG("[DLTDOA] DBG rr=%u fin=%u f_dtx=%ld f_drx=%ld",
                   (unsigned)s_round.round_idx, (unsigned)s_round.has_final, (long)f_dtx, (long)f_drx);
        for (uint8_t i = 0; i < s_round.count; i++)
        {
            int32_t dd_cm = 0;
            if (i > 0U && s_round.meas[i].valid)
            {
                int64_t drx = diff_ts40(s_round.meas[i].rx_ticks, s_round.meas[0].rx_ticks);
                int64_t dtx = (int64_t)(s_round.meas[i].tx_ticks - s_round.meas[0].tx_ticks);
                dd_cm = (int32_t)lround((((double)drx * rr_cfo_scale) - (double)dtx) * DLTDOA_METERS_PER_TICK * 100.0);
            }
            DLTDOA_LOG(" | %04X(%ld,%ld)dd=%ldcm",
                       s_round.meas[i].mac,
                       (long)lround(s_round.meas[i].x_m * 100.0),
                       (long)lround(s_round.meas[i].y_m * 100.0),
                       (long)dd_cm);
        }
        DLTDOA_LOG("\r\n");
    }

    /* Velocity-projected warm start from coupled 2D EKF (zero stale velocity projection if dt > 1.5 s) */
    double guess_x = 0.0, guess_y = 0.0;
    if (s_kalman.initialized)
    {
        double dt_pred = (double)(xTaskGetTickCount() - s_last_fix_tick) * (double)portTICK_PERIOD_MS * 0.001;
        kalman_2d_predict_pos(&s_kalman, (dt_pred <= 1.5) ? dt_pred : 0.0, &guess_x, &guess_y);
    }

    double x_m = 0.0, y_m = 0.0, rms_m = 0.0;
    double cxx = 0.0, cxy = 0.0, cyy = 0.0;
    uint8_t used_anc = s_round.count;
    if (solve_tdoa_2d_ex(s_round.meas, s_round.count, rr_cfo_scale, DLTDOA_TAG_Z_M,
                         s_blk_rssi_prior_x, s_blk_rssi_prior_y, s_blk_has_rssi_pr,
                         guess_x, guess_y, s_kalman.initialized,
                         sr_pair_dd_filter, /* Single-round Median-3 + 0.50 EMA matching iOS DLTDOAManager.swift:L1720 */
                         &x_m, &y_m, &rms_m, &used_anc, &cxx, &cxy, &cyy))
    {
        double mean_rssi = round_compute_mean_rssi_dbm();
        double out_d     = anc_outside_box(s_round.meas, s_round.count, x_m, y_m);
        bool   w_clamp   = anc_is_wall_clamped(x_m, y_m);

        uint8_t slot = (s_round.round_idx < DLTDOA_MAX_ZONE_SLOTS) ? s_round.round_idx : (DLTDOA_MAX_ZONE_SLOTS - 1U);
        dltdoa_cand_fix_t *dst = &s_blk_cands[slot];
        dst->valid          = true;
        dst->x_m            = x_m;
        dst->y_m            = y_m;
        dst->rms_m          = rms_m;
        dst->cov_xx         = cxx;
        dst->cov_xy         = cxy;
        dst->cov_yy         = cyy;
        dst->has_cov        = true;
        dst->mean_rssi_dbm  = mean_rssi;
        dst->outside_dist_m = out_d;
        dst->wall_clamped   = w_clamp;
        dst->is_multi_zone  = false;
        dst->round_count    = 1U;
        dst->inlier_count   = (used_anc > 0U) ? (uint8_t)(used_anc - 1U) : 0U;
        dst->pair_count     = (s_round.count > 0U) ? (uint8_t)(s_round.count - 1U) : 0U;
        dst->anchor_count   = used_anc;
        dst->block_idx      = s_round.block_idx;
        dst->round_idx      = s_round.round_idx;
        dst->has_final      = s_round.has_final;
        s_block_best.valid  = true;
    }
}

static void round_finish_and_solve(void)
{
    round_evaluate_candidate();

    TickType_t now_tick = xTaskGetTickCount();
    double dt_s = s_kalman.initialized
                      ? ((double)(now_tick - s_last_fix_tick) * (double)portTICK_PERIOD_MS * 0.001)
                      : 0.25;

    double pred_x = 0.0, pred_y = 0.0;
    if (s_kalman.initialized)
    {
        kalman_2d_predict_pos(&s_kalman, (dt_s <= 1.5) ? dt_s : 0.0, &pred_x, &pred_y);
    }

    /* PRIMARY PATH: Always-On N-Zone Joint Cauchy-IRLS Fusion (zero pre-filter lag, zero zone-lock hysteresis) */
    bool multi_zone_ok = false;
    uint8_t n_rounds_mask = 0U;
    for (uint8_t b = 0U; b < DLTDOA_MAX_ZONE_SLOTS; b++)
    {
        if (s_blk_round_mask & (uint16_t)(1U << b)) n_rounds_mask++;
    }
    if (n_rounds_mask >= 2U && s_blk_pair_cnt >= 3U && s_blk_uniq_cnt >= 4U)
    {
        double jx = 0.0, jy = 0.0, jrms = 0.0;
        double jcxx = 0.0, jcxy = 0.0, jcyy = 0.0, jrssi = -85.0;
        uint8_t jr_cnt = 0U, ja_cnt = 0U, jinl = 0U, jpairs = 0U, jdom_rr = s_blk_dom_rr;
        bool has_vel_guess = s_kalman.initialized && (dt_s <= 1.2);
        if (solve_tdoa_multi_round_2d(s_blk_pairs, s_blk_pair_cnt, DLTDOA_TAG_Z_M,
                                      s_blk_rssi_prior_x, s_blk_rssi_prior_y, s_blk_has_rssi_pr,
                                      pred_x, pred_y, s_kalman.initialized,
                                      s_kalman.st_vx, s_kalman.st_vy, has_vel_guess,
                                      &jx, &jy, &jrms, &jcxx, &jcxy, &jcyy,
                                      &jr_cnt, &ja_cnt, &jinl, &jpairs, &jrssi, &jdom_rr))
        {
            s_block_best.valid          = true;
            s_block_best.x_m            = jx;
            s_block_best.y_m            = jy;
            s_block_best.rms_m          = jrms;
            s_block_best.cov_xx         = jcxx;
            s_block_best.cov_xy         = jcxy;
            s_block_best.cov_yy         = jcyy;
            s_block_best.has_cov        = true;
            s_block_best.mean_rssi_dbm  = jrssi;
            s_block_best.outside_dist_m = 0.0;
            s_block_best.wall_clamped   = anc_is_wall_clamped(jx, jy);
            s_block_best.is_multi_zone  = true;
            s_block_best.round_count    = jr_cnt;
            s_block_best.inlier_count   = jinl;
            s_block_best.pair_count     = jpairs;
            s_block_best.anchor_count   = ja_cnt;
            s_block_best.block_idx      = s_blk_last_idx;
            s_block_best.round_idx      = jdom_rr;
            s_block_best.has_final      = s_blk_any_final;
            s_locked_zone_rr            = jdom_rr;
            s_locked_zone_tick          = now_tick;
            s_zone_chal_rr              = 0xFFU;
            s_zone_chal_streak          = 0U;
            multi_zone_ok               = true;
        }
    }

    /* FALLBACK PATH: Single-Zone a0ee919 solver strictly when <2 rounds contribute */
    if (!multi_zone_ok)
    {
        int top_slot = -1;
        double top_score = -1e9;
        for (uint8_t r = 0U; r < DLTDOA_MAX_ZONE_SLOTS; r++)
        {
            if (!s_blk_cands[r].valid) continue;
            double sc = zone_cand_score_db(&s_blk_cands[r]);
            if (top_slot < 0 || sc > top_score)
            {
                top_slot  = (int)r;
                top_score = sc;
            }
        }

        if (top_slot >= 0)
        {
            const dltdoa_cand_fix_t *top = &s_blk_cands[top_slot];
            const dltdoa_cand_fix_t *chosen = top;
            bool has_locked_cand = (s_locked_zone_rr < DLTDOA_MAX_ZONE_SLOTS) && s_blk_cands[s_locked_zone_rr].valid;
            if (has_locked_cand)
            {
                s_locked_zone_tick = now_tick;
            }

            if (has_locked_cand && top->round_idx != s_locked_zone_rr)
            {
                const dltdoa_cand_fix_t *locked_c = &s_blk_cands[s_locked_zone_rr];
                double lead = top_score - zone_cand_score_db(locked_c);
                if (s_zone_chal_rr == top->round_idx)
                {
                    s_zone_chal_streak++;
                }
                else
                {
                    s_zone_chal_rr     = top->round_idx;
                    s_zone_chal_streak = 1U;
                }
                if (lead >= 5.0 || s_zone_chal_streak >= 2U)
                {
                    chosen             = top;
                    s_locked_zone_rr   = top->round_idx;
                    s_locked_zone_tick = now_tick;
                    s_zone_chal_rr     = 0xFFU;
                    s_zone_chal_streak = 0U;
                }
                else
                {
                    chosen = locked_c;
                }
            }
            else if (s_locked_zone_rr < DLTDOA_MAX_ZONE_SLOTS && !has_locked_cand &&
                     (now_tick - s_locked_zone_tick) <= pdMS_TO_TICKS(1800U))
            {
                /* Locked zone missed 1-2 blocks: hold off weak 3-anchor far-zone yanks unless challenger persists >= 3 blocks */
                double jump_d = s_kalman.initialized ? hypot(top->x_m - s_kalman.st_x, top->y_m - s_kalman.st_y) : 0.0;
                if (s_zone_chal_rr == top->round_idx)
                {
                    s_zone_chal_streak++;
                }
                else
                {
                    s_zone_chal_rr     = top->round_idx;
                    s_zone_chal_streak = 1U;
                }
                if (top->anchor_count <= 3U && top->mean_rssi_dbm < -97.0 && jump_d > 2.0 && s_zone_chal_streak < 3U)
                {
                    s_block_best.valid = false;
                    return;
                }
                s_locked_zone_rr   = top->round_idx;
                s_locked_zone_tick = now_tick;
                s_zone_chal_rr     = 0xFFU;
                s_zone_chal_streak = 0U;
            }
            else
            {
                s_locked_zone_rr   = top->round_idx;
                s_locked_zone_tick = now_tick;
                s_zone_chal_rr     = 0xFFU;
                s_zone_chal_streak = 0U;
            }

            if (chosen->rms_m <= 0.65)
            {
                s_block_best = *chosen;
            }
            else
            {
                s_block_best.valid = false;
            }
        }
        else
        {
            s_block_best.valid = false;
        }
    }

    if (!s_block_best.valid)
    {
        return;
    }

    s_last_fix_tick = now_tick;

    bool is_stationary = dltdoa_imu_poll_stationary();
    double filt_x = s_block_best.x_m;
    double filt_y = s_block_best.y_m;
    kalman_2d_update(&s_kalman, s_block_best.x_m, s_block_best.y_m,
                     s_block_best.rms_m, s_block_best.anchor_count,
                     s_block_best.round_count,
                     s_block_best.cov_xx, s_block_best.cov_xy, s_block_best.cov_yy, s_block_best.has_cov,
                     dt_s, is_stationary, &filt_x, &filt_y);

    s_last_fix.valid        = true;
    s_last_fix.x_m          = filt_x;
    s_last_fix.y_m          = filt_y;
    s_last_fix.rms_m        = s_block_best.rms_m;
    s_last_fix.cfo_ppm      = (s_cfo_scale - 1.0) * 1e6;
    s_last_fix.anchor_count = s_block_best.anchor_count;
    s_last_fix.block_idx    = s_block_best.block_idx;
    s_last_fix.round_idx    = s_block_best.round_idx;
    s_fix_total++;

    double raw_filt_err = hypot(s_block_best.x_m - filt_x, s_block_best.y_m - filt_y);

    if (!is_stationary)
    {
        dltdoa_stat_settle_reset();
    }
    else
    {
        if (s_stat_wake_blks < 250U) s_stat_wake_blks++;
        s_stat_best_valid = true;
        s_stat_best_x     = filt_x;
        s_stat_best_y     = filt_y;
        s_stat_best_rms   = s_block_best.rms_m;

        /* Only count a settled block when raw solver and SMOOTH EKF have truly converged (<=25 cm),
         * multi-zone is present (unless single-round cluster), and consecutive EKF spread is <=18 cm! */
        bool zone_clean = s_block_best.is_multi_zone || (s_max_seen_rr == 0U && s_block_best.anchor_count >= 4U);
        if (s_block_best.rms_m <= 0.32 && zone_clean && raw_filt_err <= 0.25)
        {
            if (s_stat_settle_cnt > 0U)
            {
                double px = s_stat_xs[s_stat_settle_cnt - 1U];
                double py = s_stat_ys[s_stat_settle_cnt - 1U];
                if (hypot(filt_x - px, filt_y - py) > 0.18)
                {
                    s_stat_settle_cnt = 0U;
                }
            }
            if (s_stat_settle_cnt < DLTDOA_STAT_SETTLE_MIN)
            {
                s_stat_xs[s_stat_settle_cnt] = filt_x;
                s_stat_ys[s_stat_settle_cnt] = filt_y;
                s_stat_settle_cnt++;
            }
            else
            {
                for (uint8_t k = 0U; k + 1U < DLTDOA_STAT_SETTLE_MIN; k++)
                {
                    s_stat_xs[k] = s_stat_xs[k + 1U];
                    s_stat_ys[k] = s_stat_ys[k + 1U];
                }
                s_stat_xs[DLTDOA_STAT_SETTLE_MIN - 1U] = filt_x;
                s_stat_ys[DLTDOA_STAT_SETTLE_MIN - 1U] = filt_y;
            }
        }
    }

    int32_t x_cm    = (int32_t)lround(filt_x * 100.0);
    int32_t y_cm    = (int32_t)lround(filt_y * 100.0);
    int32_t rx_cm   = (int32_t)lround(s_block_best.x_m * 100.0);
    int32_t ry_cm   = (int32_t)lround(s_block_best.y_m * 100.0);
    int32_t rms_cm  = (int32_t)lround(s_block_best.rms_m * 100.0);
    int32_t rssi_i  = (int32_t)lround(s_block_best.mean_rssi_dbm);
    int32_t cfo_x10 = (int32_t)lround(s_last_fix.cfo_ppm * 10.0);
    const char *imu_str = !s_imu_available ? "OFF" : (is_stationary ? "ZUPT" : "MOVE");

    if (s_block_best.is_multi_zone)
    {
        DLTDOA_LOG("[DLTDOA] FIX #%lu blk=%u FUSE(%uz,%ub,in=%u/%u) raw=(%ld,%ld) XY=(%ld,%ld)cm rms=%ldcm rssi=%lddBm cfo=%ld.%ldppm imu=%s(%dmg)\r\n",
                   (unsigned long)s_fix_total, s_block_best.block_idx,
                   (unsigned)s_block_best.round_count, (unsigned)s_block_best.anchor_count,
                   (unsigned)s_block_best.inlier_count, (unsigned)s_block_best.pair_count,
                   (long)rx_cm, (long)ry_cm, (long)x_cm, (long)y_cm, (long)rms_cm, (long)rssi_i,
                   (long)(cfo_x10 / 10), (long)(labs(cfo_x10) % 10),
                   imu_str, (int)s_last_acc_mg);
    }
    else
    {
        DLTDOA_LOG("[DLTDOA] FIX #%lu blk=%u Z%u anc=%u fin=%u XY=(%ld,%ld)cm rms=%ldcm rssi=%lddBm cfo=%ld.%ldppm imu=%s(%dmg)\r\n",
                   (unsigned long)s_fix_total, s_block_best.block_idx,
                   (unsigned)(s_block_best.round_idx + 1U), s_block_best.anchor_count,
                   (unsigned)s_block_best.has_final,
                   (long)x_cm, (long)y_cm, (long)rms_cm, (long)rssi_i,
                   (long)(cfo_x10 / 10), (long)(labs(cfo_x10) % 10),
                   imu_str, (int)s_last_acc_mg);
    }

    if (s_force_ble_next_fix)
    {
        s_force_ble_next_fix = false;
        ble_broadcast_d3_telemetry(&s_last_fix, true, true);
    }
    else
    {
        ble_broadcast_fix(&s_last_fix);
    }
#if DLTDOA_LED_ENABLE
    uint32_t led_hb_ms = (dltdoa_get_active_block_skip() > DLTDOA_SKIP_MOVING) ? 4000U : 2000U;
    if ((now_tick - s_led_last_hb_tick) >= pdMS_TO_TICKS(led_hb_ms))
    {
        s_led_last_hb_tick     = now_tick;
        s_led_pending_pulse_ms = 12U;
    }
#endif
    block_best_reset();
}

/* Exclude both DWT_INT_CPERR_BIT_MASK and DWT_INT_CIAERR_BIT_MASK on passive STS_MODE_1 Tag:
 * Without per-slot STS IV loaded, STS leading-edge asserts CPERR + CIAERR even when RXFCG and
 * Ipatov CIR (IP_TOA) are 100% valid (dw3720_device.c:L5295)! Ipatov CIR is verified via cir_diag below. */
#define DLTDOA_RX_FATAL_ERR_MASK \
    ((uint32_t)DWT_INT_RXPHE_BIT_MASK | (uint32_t)DWT_INT_RXFCE_BIT_MASK | \
     (uint32_t)DWT_INT_RXFSL_BIT_MASK | (uint32_t)DWT_INT_RXSTO_BIT_MASK | \
     (uint32_t)DWT_INT_ARFE_BIT_MASK  | (uint32_t)DWT_INT_RXFTO_BIT_MASK | \
     (uint32_t)DWT_INT_RXPTO_BIT_MASK)

static inline void dltdoa_feed_all_wdt(void)
{
    wdt_loop_feed();
    wdt_timer_feed();
}

/* Capture-then-decrypt raw RX buffer: keeps DW3000 re-arm < 150 us across 2 ms slots
 * across up to 12 Rounds (R0..R11) without dropping packets.
 * Place psdu[144] first so every entry is 8-byte aligned for nRF52833 SPIM3 EasyDMA. */
#define DLTDOA_CAP_MAX_FRAMES  72U

typedef struct
{
    uint8_t    psdu[DLTDOA_RX_BUF_SIZE];
    uint64_t   rx_ts;
    TickType_t rx_tick;
    uint16_t   len;
    int16_t    rssi_q8;
    int16_t    fp_q8;
    uint16_t   pad;
} dltdoa_raw_frame_t;

static dltdoa_raw_frame_t s_cap_frames[DLTDOA_CAP_MAX_FRAMES];
static uint8_t            s_cap_count = 0;
static bool               s_got_block_poll = false;

#define DLTDOA_DW_IRQ_PIN   NRF_GPIO_PIN_MAP(1, 1)  /* P1.01 QM33110 IRQ */
#define DLTDOA_DW_CSN_PIN   NRF_GPIO_PIN_MAP(0, 20) /* P0.20 QM33110 SPICSN */
#define DLTDOA_DW_SCK_PIN   NRF_GPIO_PIN_MAP(0, 19) /* P0.19 QM33110 SPICLK */
#define DLTDOA_DW_MOSI_PIN  NRF_GPIO_PIN_MAP(0, 16) /* P0.16 QM33110 SPIMOSI */
#define DLTDOA_DW_MISO_PIN  NRF_GPIO_PIN_MAP(0, 13) /* P0.13 QM33110 SPIMISO */
#define DLTDOA_DW_RSTN_PIN  NRF_GPIO_PIN_MAP(0, 23) /* P0.23 QM33110 RSTn */

static void dltdoa_dw_gpiote_handler(nrfx_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{
    (void)pin;
    (void)action;
    vota_main_task_wake();
}

static void dltdoa_dw_irq_arm(void)
{
    if (s_dw_irq_armed)
    {
        return;
    }
    if (!nrfx_gpiote_is_init())
    {
        (void)nrfx_gpiote_init();
    }
    /* Dedicated GPIOTE IN edge channel during active RX only (uninit before sleep -> 0 uA in sleep!),
     * completely independent of shared PORT event used by LIS2_INT1 (P0.24). */
    nrfx_gpiote_in_config_t cfg = NRFX_GPIOTE_CONFIG_IN_SENSE_LOTOHI(true);
    cfg.pull = NRF_GPIO_PIN_PULLDOWN;
    if (nrfx_gpiote_in_init(DLTDOA_DW_IRQ_PIN, &cfg, dltdoa_dw_gpiote_handler) == NRFX_SUCCESS)
    {
        nrfx_gpiote_in_event_enable(DLTDOA_DW_IRQ_PIN, true);
        s_dw_irq_armed = true;
    }
}

static void dltdoa_dw_irq_disarm(void)
{
    if (s_dw_irq_armed)
    {
        nrfx_gpiote_in_event_disable(DLTDOA_DW_IRQ_PIN);
        nrfx_gpiote_in_uninit(DLTDOA_DW_IRQ_PIN);
        s_dw_irq_armed = false;
    }
    nrf_gpio_cfg_default(DLTDOA_DW_IRQ_PIN);
}

static void dltdoa_dw_enter_deepsleep(void)
{
    if (s_dw_sleeping)
    {
        return;
    }

    dltdoa_dw_irq_disarm();

    /* 1. Stop radio & guarantee QM33 IRQ line is 0V LOW (SPIRDY/pending IRQ blocks sleep entry!) */
    dwt_forcetrxoff();
    dwt_setinterrupt(0xFFFFFFFFUL, 0xFFFFFFFFUL, DWT_DISABLE_INT);
    dwt_writesysstatuslo(0xFFFFFFFFUL);
    dwt_writesysstatushi(0xFFFFFFFFUL);

    /* 2. Hold WAKEUP (P0.29) LOW and enter true DEEPSLEEP (~0.2 uA, wake ONLY via WAKEUP pin) */
    nrf_gpio_pin_clear(WAKEUP_PIN);
    nrf_gpio_cfg_output(WAKEUP_PIN);
    dwt_configuresleep(DWT_CONFIG | DWT_LOADDGC | DWT_PGFCAL,
                       DWT_PRES_SLEEP | DWT_WAKE_WUP | DWT_SLP_EN);
    dwt_entersleep(DWT_DW_IDLE_RC);

    /* 3. Allow 60 us for QM33 internal HIF->AON copy & VDDDIG power-down before parking SPI pins */
    nrf_delay_us(60);

    /* 4. Shut down NRF_SPIM3 & apply nRF52833 Errata 195 strobe (eliminates ~1.5-2 mA DMA clock) */
    NRF_SPIM3->ENABLE = 0;
    *(volatile uint32_t *)0x4002F004UL = 1UL;

    /* 5. Park all QM33 pins in zero-leakage DEEPSLEEP state:
     *    Overrides qplatform H0H1 3.3V drive on SCK/MOSI (which leaked into QM33 sleep pull-downs)
     *    and disconnects MISO/IRQ/RSTN input buffers & pulls! */
    nrf_gpio_pin_set(DLTDOA_DW_CSN_PIN);
    nrf_gpio_cfg_output(DLTDOA_DW_CSN_PIN);
    nrf_gpio_pin_clear(DLTDOA_DW_SCK_PIN);
    nrf_gpio_cfg_output(DLTDOA_DW_SCK_PIN);
    nrf_gpio_pin_clear(DLTDOA_DW_MOSI_PIN);
    nrf_gpio_cfg_output(DLTDOA_DW_MOSI_PIN);
    nrf_gpio_cfg_default(DLTDOA_DW_MISO_PIN);
    nrf_gpio_cfg_default(DLTDOA_DW_IRQ_PIN);
    nrf_gpio_cfg_default(DLTDOA_DW_RSTN_PIN);

    s_dw_sleeping = true;
}

static bool dltdoa_dw_wakeup(void)
{
    if (!s_dw_sleeping)
    {
        return true;
    }

    /* 1. Pulse WAKEUP (P0.29) HIGH for 550 us to wake QM33110 from DEEPSLEEP */
    nrf_gpio_cfg_output(WAKEUP_PIN);
    nrf_gpio_pin_set(WAKEUP_PIN);
    nrf_delay_us(550);
    nrf_gpio_pin_clear(WAKEUP_PIN);

    /* 2. Sleep CPU via FreeRTOS tickless RTC1 (0 mA CPU!) for 4 ticks (~3.5 ms, >= QM33 3.4 ms wakeup latency) */
    vTaskDelay(pdMS_TO_TICKS(4));

    /* 3. CRITICAL QM33110 RULE: Keep SPI at SLOW rate (<= 7 MHz) while chip is in INIT_RC / IDLE_RC!
     *    Using 32 MHz before IDLE_PLL locks corrupts dwt_checkidlerc() and silently stalls wakeup +12 ms! */
    qplatform_uwb_spi_set_slow_rate_freq();
    s_dw_sleeping = false;

    /* 4. Wait for IDLE_RC (fine 250 us checks, max 2.5 ms) */
    bool ready = false;
    for (int i = 0; i < 10; i++)
    {
        if (dwt_checkidlerc())
        {
            ready = true;
            break;
        }
        nrf_delay_us(250);
    }
    if (!ready)
    {
        return dltdoa_uwb_recover("wake_rc");
    }

    /* 5. Restore OTP IPS & lock system PLL (IDLE_RC -> IDLE_PLL) at safe <=7 MHz SPI, THEN switch to 32 MHz! */
    dwt_restore_common();
    if (dwt_restore_txrx((uint8_t)DWT_RESTORE_RX_ONLY_MODE) != DWT_SUCCESS)
    {
        qplatform_uwb_spi_set_fast_rate_freq();
        dltdoa_radio_apply_cfg();
        return true;
    }
    qplatform_uwb_spi_set_fast_rate_freq();

    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_configureframefilter(DWT_FF_DISABLE, 0);
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);
    dwt_setlnapamode(DWT_LNA_ENABLE);
#if DLTDOA_SNIFF_ENABLE
    dwt_setsniffmode(1, DLTDOA_SNIFF_ON_PAC, DLTDOA_SNIFF_OFF_US);
#endif
    dwt_setinterrupt(0xFFFFFFFFUL, 0xFFFFFFFFUL, DWT_DISABLE_INT);
    dwt_writesysstatuslo(0xFFFFFFFFUL);
    dwt_writesysstatushi(0xFFFFFFFFUL);
    return true;
}

static bool poll_rx_window_ms(uint32_t window_ms, bool is_acquire, bool single_round_mode, uint8_t target_rounds)
{
    if (!dltdoa_dw_wakeup())
    {
        return false;
    }

    if (target_rounds < 1U) target_rounds = 1U;
    if (target_rounds > DLTDOA_MAX_ZONE_SLOTS) target_rounds = DLTDOA_MAX_ZONE_SLOTS;

    TickType_t deadline         = xTaskGetTickCount() + pdMS_TO_TICKS(window_ms);
    uint8_t    max_frames       = single_round_mode ? 10U : (DLTDOA_CAP_MAX_FRAMES - 1U);
    TickType_t first_rx_tick  = 0;
    uint64_t   round_poll_ts  = 0ULL;
    uint64_t   orphan_resp_ts = 0ULL;
    uint16_t   round_init_mac = 0U;
    uint16_t   orphan_init_mac = 0U;
    bool       round_has_poll = false;
    uint8_t    rounds_done    = 0U;
#if DLTDOA_SLOT_DELAYED_RX
    /* QM33110 upper-32-bit delayed-TRX time units (1 LSB = 256 / 63.8976 GHz = 4.00641 ns):
     *  - 2.000 ms (1 FiRa slot)  = 499,200 ticks
     *  - 20.000 ms (1 FiRa round) = 4,992,000 ticks
     *  - Slot lead (350 us before RMARKER) = 87,360 ticks, timeout = 820 us (covers 85B 8-resp Final)
     *  - Poll lead (500 us before next-Round RMARKER) = 124,800 ticks, timeout = 1100 us */
    const uint32_t k_slot_ticks  = 499200UL;
    const uint32_t k_round_ticks = 4992000UL;
    const uint32_t k_slot_lead   = 112320UL; /* 450 us lead before Responder/Final RMARKER */
    const uint32_t k_poll_lead   = 299520UL; /* 1200 us lead before next-Round Bridge Poll */
    const uint32_t k_slot_to_us  = 980U;     /* 980 us frame wait timeout (covers 85B Final + turnaround jitter) */
    const uint32_t k_poll_to_us  = 2600U;    /* 2600 us timeout -> never miss multi-hop Bridge Poll */
    bool           slot_active      = false;
    bool           slot_expect_poll = false;
    uint32_t       slot_base_hi     = 0U;
    uint8_t        next_slot_idx    = 0U;
#endif
    s_cap_count      = 0;
    s_got_block_poll = false;

    (void)ulTaskNotifyTake(pdTRUE, 0);
    dwt_setrxtimeout(0U);
    dwt_writesysstatuslo(0xFFFFFFFFUL);
    dwt_writesysstatushi(0xFFFFFFFFUL);
    dwt_setinterrupt(DWT_INT_RXFCG_BIT_MASK | DWT_INT_RXFTO_BIT_MASK | DLTDOA_RX_FATAL_ERR_MASK,
                     0U, DWT_ENABLE_INT_ONLY);
    dltdoa_dw_irq_arm();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);

    while ((int32_t)(deadline - xTaskGetTickCount()) > 0)
    {
        /* Sleep CPU in sd_app_evt_wait() until DW_IRQ (P1.01) fires or safety tick. */
        if (nrf_gpio_pin_read(DLTDOA_DW_IRQ_PIN) == 0UL)
        {
            int32_t rem_ticks = (int32_t)(deadline - xTaskGetTickCount());
            if (rem_ticks <= 0)
            {
                break;
            }
            TickType_t wait_t = (rem_ticks > (int32_t)pdMS_TO_TICKS(2U))
                                    ? pdMS_TO_TICKS(2U) : (TickType_t)rem_ticks;
            (void)ulTaskNotifyTake(pdTRUE, wait_t);
            if (nrf_gpio_pin_read(DLTDOA_DW_IRQ_PIN) == 0UL &&
                (int32_t)(deadline - xTaskGetTickCount()) <= 0)
            {
                break;
            }
        }

        uint32_t status = dwt_readsysstatuslo();
        if (status == 0xFFFFFFFFU)
        {
            /* SPI floating -> recover radio */
            dltdoa_dw_irq_disarm();
            dltdoa_uwb_recover("spi_ff");
            break;
        }
        if (status & DWT_INT_RXFCG_BIT_MASK)
        {
            /* Wait up to 60 us for QM33110 CIA engine to finish writing IP_TOA_LO/HI (sets CIADONE or CIAERR on STS_MODE_1) */
            for (uint8_t cia_try = 0U;
                 cia_try < 12U && (status & (DWT_INT_CIADONE_BIT_MASK | DWT_INT_CIAERR_BIT_MASK)) == 0U;
                 cia_try++)
            {
                nrf_delay_us(5);
                status = dwt_readsysstatuslo();
            }

            dwt_cirdiags_t cir_diag;
            memset(&cir_diag, 0, sizeof(cir_diag));
            bool has_ip_diag = (dwt_readdiagnostics_acc(&cir_diag, DWT_ACC_IDX_IP_M) == DWT_SUCCESS);
            if ((status & (DWT_INT_CIADONE_BIT_MASK | DWT_INT_CIAERR_BIT_MASK)) == 0U ||
                (has_ip_diag && (cir_diag.accumCount == 0U || cir_diag.peakAmp == 0U)))
            {
                s_rx_err_total++;
                dwt_writesysstatuslo(status | SYS_STATUS_ALL_RX_GOOD | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
#if DLTDOA_SLOT_DELAYED_RX
                if (slot_active && !slot_expect_poll && (next_slot_idx + 1U) <= 9U)
                {
                    next_slot_idx++;
                    uint32_t dly = slot_base_hi + (uint32_t)next_slot_idx * k_slot_ticks - k_slot_lead;
                    dwt_setrxtimeout(k_slot_to_us);
                    dwt_setdelayedtrxtime(dly);
                    if (dwt_rxenable(DWT_START_RX_DELAYED) == DWT_SUCCESS)
                    {
                        continue;
                    }
                }
                slot_active = false;
                dwt_setrxtimeout(0U);
#endif
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                continue;
            }

            TickType_t rx_tick = xTaskGetTickCount();
            uint8_t rng_bit = 0;
            uint16_t flen = dwt_getframelength(&rng_bit);
            uint8_t ts_raw[5] = {0};
            dwt_readrxtimestamp_ipatov(ts_raw);
            uint64_t rx_ts = rd_u40_le(ts_raw);
#if DLTDOA_SLOT_DELAYED_RX
            uint32_t rx_ts_hi = (uint32_t)(rx_ts >> 8);
#endif
            bool is_round_poll  = false;
            bool is_round_final = false;

            uint16_t payload_len = (flen > 2U) ? (uint16_t)(flen - 2U) : 0U;
            if (payload_len > 0U && payload_len <= DLTDOA_RX_BUF_SIZE &&
                s_cap_count < DLTDOA_CAP_MAX_FRAMES)
            {
                dltdoa_raw_frame_t *f = &s_cap_frames[s_cap_count];
                dwt_readrxdata(f->psdu, payload_len, 0);
                f->rx_ts   = rx_ts;
                f->rx_tick = rx_tick;
                f->len     = payload_len;

                if (has_ip_diag)
                {
                    if (dwt_calculate_rssi(&cir_diag, DWT_ACC_IDX_IP_M, &f->rssi_q8) != DWT_SUCCESS)
                    {
                        f->rssi_q8 = (int16_t)(-85 * 256);
                    }
                    if (dwt_calculate_first_path_power(&cir_diag, DWT_ACC_IDX_IP_M, &f->fp_q8) != DWT_SUCCESS)
                    {
                        f->fp_q8 = f->rssi_q8;
                    }
                }
                else
                {
                    f->rssi_q8 = (int16_t)(-85 * 256);
                    f->fp_q8   = (int16_t)(-85 * 256);
                }

                s_cap_count++;
                s_rx_good_total++;

                if (s_cap_count == 1U)
                {
                    first_rx_tick = rx_tick;
                    if (is_acquire)
                    {
                        /* Full 254 ms tail on fast ACQUIRE guarantees >=2 complete Rounds (Poll..Final)
                         * on one side of the 250 ms block boundary without clipping R0 Final! */
                        uint32_t acq_tail_ms = (window_ms >= DLTDOA_BLOCK_DURATION_MS)
                                                   ? (DLTDOA_BLOCK_DURATION_MS + 4U)
                                                   : ((uint32_t)target_rounds * 20U);
                        if (window_ms < DLTDOA_BLOCK_DURATION_MS && acq_tail_ms > DLTDOA_MAX_ACTIVE_WINDOW_MS)
                        {
                            acq_tail_ms = DLTDOA_MAX_ACTIVE_WINDOW_MS;
                        }
                        deadline = rx_tick + dltdoa_ms_to_rtc_ticks(acq_tail_ms);
                    }
                    else
                    {
                        uint32_t tail_ms = single_round_mode ? DLTDOA_SINGLE_ROUND_TAIL_MS
                                                             : ((uint32_t)target_rounds * 20U);
                        if (!single_round_mode && tail_ms > DLTDOA_MAX_ACTIVE_WINDOW_MS)
                        {
                            tail_ms = DLTDOA_MAX_ACTIVE_WINDOW_MS;
                        }
                        TickType_t fast_end = rx_tick + dltdoa_ms_to_rtc_ticks(tail_ms);
                        /* Anchor RX deadline to actual first packet arrival (extend up to +15 ms if woke early) */
                        int32_t d_end = (int32_t)(fast_end - deadline);
                        if (d_end < 0 || (!single_round_mode && d_end <= (int32_t)dltdoa_ms_to_rtc_ticks(15U)))
                        {
                            deadline = fast_end;
                        }
                    }
                }

                /* Unencrypted FiRa 2.0 header 0xAD 0x86 with dst=0xFFFF identifies Poll (even 48..64B) & Final (odd 37..85B)! */
                if (!single_round_mode && payload_len >= 6U &&
                    f->psdu[0] == 0xADU && f->psdu[1] == 0x86U)
                {
                    uint16_t dst_mac = rd_u16_le(&f->psdu[2]);
                    uint16_t src_mac = rd_u16_le(&f->psdu[4]);
                    if (dst_mac == 0xFFFFU)
                    {
                        /* 1.8 ms = 115,015,680 ticks; 18.0 ms = 1,150,156,800 ticks; 19.5 ms = 1,246,003,200 ticks */
                        int64_t since_poll_dt = round_has_poll ? diff_ts40(rx_ts, round_poll_ts) : -1LL;
                        bool is_final_len     = (payload_len >= 37U) && ((payload_len & 1U) == 1U);
                        bool is_orphan_final  = (!round_has_poll && orphan_init_mac != 0U &&
                                                 src_mac == orphan_init_mac &&
                                                 diff_ts40(rx_ts, orphan_resp_ts) > 0LL &&
                                                 diff_ts40(rx_ts, orphan_resp_ts) <= 1150156800LL);
                        if (is_final_len ||
                            (round_has_poll && src_mac == round_init_mac &&
                             since_poll_dt >= 115015680LL && since_poll_dt <= 1246003200LL) ||
                            is_orphan_final)
                        {
                            is_round_final  = true;
                            rounds_done++;
                            round_has_poll  = false;
                            orphan_init_mac = 0U;
                        }
                        else
                        {
                            is_round_poll   = true;
                            round_poll_ts   = rx_ts;
                            round_init_mac  = src_mac;
                            round_has_poll  = true;
                            orphan_init_mac = 0U;
                        }
                    }
                    else if (!round_has_poll)
                    {
                        orphan_init_mac = dst_mac;
                        orphan_resp_ts  = rx_ts;
                    }
                }
            }
#if !DLTDOA_SLOT_DELAYED_RX
            (void)is_round_poll;
#endif

            dwt_writesysstatuslo(status | SYS_STATUS_ALL_RX_GOOD | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
            if (s_cap_count >= max_frames)
            {
                break;
            }

            if (is_round_final)
            {
                uint32_t block_elapsed_ms = dltdoa_rtc_ticks_to_ms(rx_tick - first_rx_tick);
                uint32_t min_done_ms = (target_rounds > 1U)
                                           ? ((uint32_t)(target_rounds - 1U) * 20U + 4U)
                                           : 4U;
                if (!is_acquire && (rounds_done >= target_rounds || block_elapsed_ms >= min_done_ms))
                {
                    break; /* All target Rounds captured -> straight to 0.2 uA DEEPSLEEP! */
                }
            }

#if DLTDOA_SLOT_DELAYED_RX
            if (!is_acquire && !single_round_mode)
            {
                if (is_round_poll)
                {
                    /* Lock hardware delayed-RX grid to this Round's exact Poll RMARKER */
                    slot_active      = true;
                    slot_expect_poll = false;
                    slot_base_hi     = rx_ts_hi;
                    next_slot_idx    = 1U;
                    uint32_t dly     = slot_base_hi + k_slot_ticks - k_slot_lead;
                    dwt_setrxtimeout(k_slot_to_us);
                    dwt_setdelayedtrxtime(dly);
                    if (dwt_rxenable(DWT_START_RX_DELAYED) != DWT_SUCCESS)
                    {
                        slot_active = false;
                        dwt_setrxtimeout(0U);
                        dwt_rxenable(DWT_START_RX_IMMEDIATE);
                    }
                    continue;
                }
                else if (is_round_final && slot_active)
                {
                    /* Round 0 or 1 done -> jump straight to Next Round's Poll (+20.000 ms)! */
                    slot_base_hi    += k_round_ticks;
                    next_slot_idx    = 0U;
                    slot_expect_poll = true;
                    uint32_t dly     = slot_base_hi - k_poll_lead;
                    dwt_setrxtimeout(k_poll_to_us);
                    dwt_setdelayedtrxtime(dly);
                    if (dwt_rxenable(DWT_START_RX_DELAYED) != DWT_SUCCESS)
                    {
                        slot_active = false;
                        dwt_setrxtimeout(0U);
                        dwt_rxenable(DWT_START_RX_IMMEDIATE);
                    }
                    continue;
                }
                else if (slot_active)
                {
                    /* Responder slot received -> advance to next 2.000 ms slot via HW Delayed RX */
                    int32_t dt_hi = (int32_t)(rx_ts_hi - slot_base_hi);
                    uint32_t cur_slot = (dt_hi > 0) ? (((uint32_t)dt_hi + (k_slot_ticks / 2UL)) / k_slot_ticks) : 0UL;
                    next_slot_idx     = (uint8_t)(cur_slot + 1U);
                    slot_expect_poll  = false;
                    if (dt_hi > 0 && next_slot_idx <= 9U)
                    {
                        uint32_t dly = slot_base_hi + (uint32_t)next_slot_idx * k_slot_ticks - k_slot_lead;
                        dwt_setrxtimeout(k_slot_to_us);
                        dwt_setdelayedtrxtime(dly);
                        if (dwt_rxenable(DWT_START_RX_DELAYED) != DWT_SUCCESS)
                        {
                            slot_active = false;
                            dwt_setrxtimeout(0U);
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        }
                        continue;
                    }
                    slot_active = false;
                    dwt_setrxtimeout(0U);
                }
            }
#endif
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
        }
        else if (status & DWT_INT_RXFTO_BIT_MASK)
        {
            dwt_writesysstatuslo(status | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
#if DLTDOA_SLOT_DELAYED_RX
            if (slot_active)
            {
                if (slot_expect_poll)
                {
                    /* Missed next Round's Poll -> immediately fall back to open RX for this Round */
                    slot_active      = false;
                    slot_expect_poll = false;
                    dwt_setrxtimeout(0U);
                    dwt_rxenable(DWT_START_RX_IMMEDIATE);
                }
                else
                {
                    /* Empty Responder slot timed out -> step to next 2.000 ms slot */
                    next_slot_idx++;
                    if (next_slot_idx <= 9U)
                    {
                        uint32_t dly = slot_base_hi + (uint32_t)next_slot_idx * k_slot_ticks - k_slot_lead;
                        dwt_setrxtimeout(k_slot_to_us);
                        dwt_setdelayedtrxtime(dly);
                        if (dwt_rxenable(DWT_START_RX_DELAYED) != DWT_SUCCESS)
                        {
                            slot_active = false;
                            dwt_setrxtimeout(0U);
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        }
                    }
                    else
                    {
                        slot_active = false;
                        dwt_setrxtimeout(0U);
                        dwt_rxenable(DWT_START_RX_IMMEDIATE);
                    }
                }
                continue;
            }
#endif
            dwt_setrxtimeout(0U);
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
        }
        else if (status & DLTDOA_RX_FATAL_ERR_MASK)
        {
            s_rx_err_total++;
            dwt_writesysstatuslo(status | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
#if DLTDOA_SLOT_DELAYED_RX
            if (slot_active && !slot_expect_poll && (next_slot_idx + 1U) <= 9U)
            {
                next_slot_idx++;
                uint32_t dly = slot_base_hi + (uint32_t)next_slot_idx * k_slot_ticks - k_slot_lead;
                dwt_setrxtimeout(k_slot_to_us);
                dwt_setdelayedtrxtime(dly);
                if (dwt_rxenable(DWT_START_RX_DELAYED) == DWT_SUCCESS)
                {
                    continue;
                }
            }
            slot_active = false;
            dwt_setrxtimeout(0U);
#endif
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
        }
        else if (status != 0U)
        {
            dwt_writesysstatuslo(status);
        }
        else if (!s_dw_irq_armed)
        {
            dltdoa_feed_all_wdt();
            vTaskDelay(1);
        }
    }

    dwt_forcetrxoff();
    dwt_setrxtimeout(0U);
    dltdoa_dw_irq_disarm();

#if DLTDOA_SLEEP_ENABLE
    /* Put QM33110 into 0.2 uA DEEPSLEEP IMMEDIATELY before offline AES decrypt & TDoA solver! */
    dltdoa_dw_enter_deepsleep();
#endif

    /* Offline fast AES-CCM* decrypt, block-wide RSSI prior, & per-Round TDoA candidate evaluation */
    bool       got_any_dtm        = false;
    bool       got_poll_tick      = false;
    uint8_t    dec_cnt            = 0;
    TickType_t fallback_poll_tick = 0;

    static dltdoa_dtm_t dec_dtms[DLTDOA_CAP_MAX_FRAMES];
    static TickType_t   dec_ticks[DLTDOA_CAP_MAX_FRAMES];

    /* Pass 1: Decrypt all captured frames, refresh anchor coordinate cache & latest R0 schedule phase,
     * and isolate the best single block_idx so ACQUIRE windows spanning Block K -> Block K+1 NEVER mix! */
    static uint16_t pr_macs[DLTDOA_BLK_MAX_UNIQ_ANC];
    static double   pr_x[DLTDOA_BLK_MAX_UNIQ_ANC], pr_y[DLTDOA_BLK_MAX_UNIQ_ANC], pr_rssi[DLTDOA_BLK_MAX_UNIQ_ANC];
    uint8_t  pr_cnt = 0U;
    uint8_t  blk_max_rr = 0U;

    uint16_t b_ids[4]     = {0};
    uint16_t b_pmask[4]   = {0};
    uint8_t  b_frames[4]  = {0};
    uint8_t  n_blks_found = 0U;

    for (uint8_t i = 0; i < s_cap_count; i++)
    {
        const dltdoa_raw_frame_t *f = &s_cap_frames[i];
        dltdoa_dtm_t dtm;
        if (dltdoa_parse_and_decrypt_psdu(f->psdu, f->len, f->rx_ts, &dtm))
        {
            dtm.rssi_dbm = (double)f->rssi_q8 * (1.0 / 256.0);
            dtm.fp_dbm   = (double)f->fp_q8 * (1.0 / 256.0);
            if (dtm.has_location)
            {
                anchor_cache_update(dtm.src_mac, dtm.x_mm, dtm.y_mm, dtm.z_mm);
            }
            if (dtm.round_idx < DLTDOA_MAX_ZONE_SLOTS && dtm.round_idx > blk_max_rr)
            {
                blk_max_rr = dtm.round_idx;
            }
            if (dtm.msg_type == DLTDOA_MSG_POLL)
            {
                uint32_t rr_off_ms = (uint32_t)dtm.round_idx * 20U;
                s_last_poll_tick = f->rx_tick - dltdoa_ms_to_rtc_ticks(rr_off_ms);
                got_poll_tick    = true;
                s_got_block_poll = true;
            }
            else if (!got_poll_tick && fallback_poll_tick == 0U)
            {
                uint32_t slot_in_rr = (dtm.slot_hint != 0xFFU)
                                          ? (uint32_t)(dtm.slot_hint % 10U)
                                          : ((dtm.msg_type == DLTDOA_MSG_FINAL) ? 7U : 2U);
                uint32_t off_ms = (uint32_t)dtm.round_idx * 20U + slot_in_rr * 2U;
                fallback_poll_tick = f->rx_tick - dltdoa_ms_to_rtc_ticks(off_ms);
            }

            uint8_t b_slot = 0xFFU;
            for (uint8_t b = 0U; b < n_blks_found; b++)
            {
                if (b_ids[b] == dtm.block_idx) { b_slot = b; break; }
            }
            if (b_slot == 0xFFU && n_blks_found < 4U)
            {
                b_slot = n_blks_found++;
                b_ids[b_slot] = dtm.block_idx;
            }
            if (b_slot < 4U)
            {
                b_frames[b_slot]++;
                if (dtm.msg_type == DLTDOA_MSG_POLL && dtm.round_idx < DLTDOA_MAX_ZONE_SLOTS)
                {
                    b_pmask[b_slot] |= (uint16_t)(1U << dtm.round_idx);
                }
            }

            dec_dtms[dec_cnt]  = dtm;
            dec_ticks[dec_cnt] = f->rx_tick;
            dec_cnt++;
            got_any_dtm = true;
        }
        dltdoa_feed_all_wdt();
    }

    (void)dec_ticks;
    uint16_t solve_blk_idx = (dec_cnt > 0U) ? dec_dtms[dec_cnt - 1U].block_idx : 0U;
    uint16_t best_blk_score = 0U;
    for (uint8_t b = 0U; b < n_blks_found; b++)
    {
        uint8_t p_rounds = 0U;
        for (uint8_t r = 0U; r < DLTDOA_MAX_ZONE_SLOTS; r++)
        {
            if (b_pmask[b] & (uint16_t)(1U << r)) p_rounds++;
        }
        uint16_t sc = (uint16_t)p_rounds * 32U + (uint16_t)b_frames[b];
        if (sc >= best_blk_score)
        {
            best_blk_score = sc;
            solve_blk_idx  = b_ids[b];
        }
    }

    /* Pre-pass: harvest intra-round Poll->Final CFO from any secondary block_idx before solving solve_blk_idx */
    if (n_blks_found > 1U)
    {
        round_reset();
        block_best_reset();
        for (uint8_t i = 0; i < dec_cnt; i++)
        {
            const dltdoa_dtm_t *dtm = &dec_dtms[i];
            if (dtm->block_idx == solve_blk_idx) continue;
            if (s_round.active && s_round.has_poll &&
                (s_round.block_idx != dtm->block_idx || s_round.round_idx != dtm->round_idx))
            {
                round_evaluate_candidate();
            }
            round_add_dtm(dtm);
            if (dtm->msg_type == DLTDOA_MSG_FINAL)
            {
                round_evaluate_candidate();
                round_reset();
            }
        }
        round_evaluate_candidate();
        round_reset();
        block_best_reset();
    }

    /* Compute block-wide RSSI-weighted anchor centroid strictly for solve_blk_idx */
    for (uint8_t i = 0; i < dec_cnt; i++)
    {
        const dltdoa_dtm_t *dtm = &dec_dtms[i];
        if (dtm->block_idx != solve_blk_idx) continue;

        double ax = 0.0, ay = 0.0, az = 0.0;
        bool has_xy = false;
        if (dtm->has_location)
        {
            ax = (double)dtm->x_mm * 0.001;
            ay = (double)dtm->y_mm * 0.001;
            has_xy = true;
        }
        else if (anchor_cache_lookup(dtm->src_mac, &ax, &ay, &az))
        {
            has_xy = true;
        }

        if (has_xy && isfinite(dtm->rssi_dbm) && dtm->rssi_dbm < -10.0 && dtm->rssi_dbm > -125.0)
        {
            double fp = (isfinite(dtm->fp_dbm) && dtm->fp_dbm < -10.0 && dtm->fp_dbm > -130.0)
                            ? dtm->fp_dbm : dtm->rssi_dbm;
            double gap = clamp_d((dtm->rssi_dbm - fp) - 6.0, 0.0, 10.0);
            double eff_r = dtm->rssi_dbm - 0.50 * gap;

            bool found = false;
            for (uint8_t k = 0; k < pr_cnt; k++)
            {
                if (pr_macs[k] == dtm->src_mac)
                {
                    if (eff_r > pr_rssi[k]) { pr_rssi[k] = eff_r; pr_x[k] = ax; pr_y[k] = ay; }
                    found = true;
                    break;
                }
            }
            if (!found && pr_cnt < DLTDOA_BLK_MAX_UNIQ_ANC)
            {
                pr_macs[pr_cnt] = dtm->src_mac;
                pr_x[pr_cnt]    = ax;
                pr_y[pr_cnt]    = ay;
                pr_rssi[pr_cnt] = eff_r;
                pr_cnt++;
            }
        }
    }

    if (pr_cnt > 0U)
    {
        double w_sum = 0.0, wx = 0.0, wy = 0.0;
        for (uint8_t k = 0; k < pr_cnt; k++)
        {
            double w = pow(10.0, (pr_rssi[k] + 103.0) * 0.1);
            w_sum += w;
            wx    += w * pr_x[k];
            wy    += w * pr_y[k];
        }
        if (w_sum > 1e-12)
        {
            s_blk_rssi_prior_x = wx / w_sum;
            s_blk_rssi_prior_y = wy / w_sum;
            s_blk_has_rssi_pr  = true;
        }
    }

    /* Pass 2: Feed strictly single-block (solve_blk_idx) DTMs into Round accumulator & evaluate candidates */
    for (uint8_t i = 0; i < dec_cnt; i++)
    {
        const dltdoa_dtm_t *dtm = &dec_dtms[i];
        if (dtm->block_idx != solve_blk_idx) continue;

        if (s_round.active && s_round.has_poll &&
            (s_round.block_idx != dtm->block_idx || s_round.round_idx != dtm->round_idx))
        {
            round_evaluate_candidate();
        }
        round_add_dtm(dtm);
        if (dtm->msg_type == DLTDOA_MSG_FINAL)
        {
            round_evaluate_candidate();
            round_reset();
        }
    }

    if (got_any_dtm)
    {
        if (blk_max_rr > s_max_seen_rr)
        {
            s_max_seen_rr       = blk_max_rr;
            s_recent_max_rr     = blk_max_rr;
            s_max_rr_stale_blks = 0U;
            DLTDOA_LOG("[DLTDOA] Active rounds expanded -> R0..R%u (%ums)\r\n",
                       (unsigned)s_max_seen_rr,
                       (unsigned)((s_max_seen_rr + 1U) * 20U));
        }
        else if (blk_max_rr == s_max_seen_rr)
        {
            s_max_rr_stale_blks = 0U;
            s_recent_max_rr     = blk_max_rr;
        }
        else
        {
            if (blk_max_rr > s_recent_max_rr) s_recent_max_rr = blk_max_rr;
            s_max_rr_stale_blks++;
            if (s_max_rr_stale_blks >= 120U)
            {
                uint8_t min_rr = (DLTDOA_MIN_ACTIVE_ROUNDS > 0U) ? (uint8_t)(DLTDOA_MIN_ACTIVE_ROUNDS - 1U) : 0U;
                s_max_seen_rr       = (s_recent_max_rr > min_rr) ? s_recent_max_rr : min_rr;
                s_recent_max_rr     = 0U;
                s_max_rr_stale_blks = 0U;
            }
        }
    }

    if (got_any_dtm && !got_poll_tick)
    {
        s_last_poll_tick = fallback_poll_tick;
    }

    if (s_cap_count > 0U && !s_block_best.valid && !s_round.has_poll)
    {
        static TickType_t s_diag_tick = 0;
        TickType_t now = xTaskGetTickCount();
        if ((now - s_diag_tick) >= pdMS_TO_TICKS(1500U))
        {
            s_diag_tick = now;
            DLTDOA_LOG("[DLTDOA] DIAG cap=%u dec=%u poll=%u cfo=%u best=%u\r\n",
                       (unsigned)s_cap_count, (unsigned)dec_cnt, (unsigned)s_got_block_poll,
                       (unsigned)s_has_cfo, (unsigned)s_block_best.valid);
        }
    }

    return got_any_dtm;
}

static bool sleep_ticks_with_wdt(TickType_t sleep_ticks, bool wake_on_motion)
{
    if (sleep_ticks == 0U)
    {
        return false;
    }

    TickType_t end_tick = xTaskGetTickCount() + sleep_ticks;
    bool woke_early = false;

#if DLTDOA_LED_ENABLE
    if (s_led_pending_pulse_ms > 0U && sleep_ticks >= 10U)
    {
        TickType_t pulse = (sleep_ticks > s_led_pending_pulse_ms) ? s_led_pending_pulse_ms : sleep_ticks;
        s_led_pending_pulse_ms = 0U;
        LED1_OFF();
        LED2_ON();
        vTaskDelay(pulse);
        LED2_OFF();
        dltdoa_feed_all_wdt();
    }
#endif

    /* Immediate exit if SOS button, Airplane 3s hold, or Charger plug/unplug fired */
    if (tag_hw_has_urgent_event())
    {
        return true;
    }

    /* Clear stale notifications; if LIS2 INT1 (P0.24) already latched HIGH, wake immediately */
    (void)ulTaskNotifyTake(pdTRUE, 0);
    if (tag_hw_has_urgent_event())
    {
        return true;
    }
    if (wake_on_motion && s_imu_available && lis2_has_motion_irq_pin())
    {
        int16_t acc_mg = 0;
        bool latched = false;
        if (lis2_poll_motion_mg(&acc_mg, &latched) && (latched || acc_mg >= DLTDOA_IMU_MOVE_THS_MG))
        {
            s_last_acc_mg      = acc_mg;
            s_last_motion_tick = xTaskGetTickCount();
            return true;
        }
    }

    /* Uninterrupted single-shot RTC1 tickless sleep up to 10 s per chunk (30 s WDT -> 3x margin).
     * Zero 250 ms timer slicing, zero 500 ms I2C polling — wakes in <1 ms on P0.24/P0.11/P0.22 PORT IRQ! */
    for (;;)
    {
        if (tag_hw_has_urgent_event())
        {
            woke_early = true;
            break;
        }

        int32_t rem_ticks = (int32_t)(end_tick - xTaskGetTickCount());
        if (rem_ticks <= 0)
        {
            break;
        }

        TickType_t max_wdt_ticks = pdMS_TO_TICKS(10000U);
        TickType_t wait_ticks    = ((TickType_t)rem_ticks > max_wdt_ticks)
                                       ? max_wdt_ticks : (TickType_t)rem_ticks;

        uint32_t notified = ulTaskNotifyTake(pdTRUE, wait_ticks);
        dltdoa_feed_all_wdt();

        if (tag_hw_has_urgent_event())
        {
            woke_early = true;
            break;
        }

        if (wake_on_motion && s_imu_available && (notified > 0U || lis2_has_motion_irq_pin()))
        {
            int16_t acc_mg = 0;
            bool latched = false;
            if (lis2_poll_motion_mg(&acc_mg, &latched))
            {
                s_last_acc_mg = acc_mg;
                if (latched || acc_mg >= DLTDOA_IMU_MOVE_THS_MG)
                {
                    s_last_motion_tick = xTaskGetTickCount();
                    woke_early = true;
                    break;
                }
            }
        }
    }

    return woke_early;
}

static void dltdoa_glow_airplane_leds_2s(void)
{
    tag_hw_set_led_glow_busy(true);
    LED1_ON();
    LED2_ON();
    for (uint8_t i = 0; i < 4U; i++)
    {
        vTaskDelay(pdMS_TO_TICKS(TAG_AIRPLANE_LED_GLOW_MS / 4U));
        dltdoa_feed_all_wdt();
    }
    LED1_OFF();
    LED2_OFF();
    tag_hw_set_led_glow_busy(false);
}

static void dltdoa_service_hw_power_and_sos(void)
{
    /* 1. Check for Airplane Mode 3.0s hold transition (while on 5V charger) */
    if (tag_hw_consume_airplane_toggle_req())
    {
        bool entering = !tag_hw_is_airplane_mode();
        if (entering)
        {
            DLTDOA_LOG("[DLTDOA] === ENTERING AIRPLANE DEEP SLEEP (<2.5 uA) ===\r\n");
            tag_hw_set_airplane_mode(true);
            advertising_stop();
            dltdoa_dw_enter_deepsleep();
            lis2_enter_deepsleep();
            s_imu_available = false;
            dltdoa_glow_airplane_leds_2s();
            tag_hw_refresh_leds();
        }
        else
        {
            tag_hw_set_airplane_mode(false);
            dltdoa_glow_airplane_leds_2s();
            DLTDOA_LOG("[DLTDOA] === EXITING AIRPLANE DEEP SLEEP -> ACTIVE ===\r\n");
            s_imu_available     = lis2_init_dltdoa();
            s_last_motion_tick  = xTaskGetTickCount();
            s_sched_state       = DLTDOA_STATE_ACQUIRE;
            s_fast_acquire_once = true;
            s_miss_count        = 0U;
            dltdoa_stat_settle_reset();
            tag_hw_poll();
            tag_hw_refresh_leds();
        }
    }

    /* 2. Block in True Deep Sleep while in Airplane Mode or Critical Low-Battery ECO Mode */
    if (tag_hw_is_airplane_mode() || tag_hw_is_eco_shutdown())
    {
        advertising_stop();
        dltdoa_dw_enter_deepsleep();
        if (s_imu_available)
        {
            lis2_enter_deepsleep();
            s_imu_available = false;
        }
        LED1_OFF();
        LED2_OFF();

        while (tag_hw_is_airplane_mode() || tag_hw_is_eco_shutdown())
        {
            dltdoa_feed_all_wdt();
            if (tag_hw_consume_airplane_toggle_req())
            {
                if (tag_hw_is_airplane_mode())
                {
                    tag_hw_set_airplane_mode(false);
                    dltdoa_glow_airplane_leds_2s();
                    DLTDOA_LOG("[DLTDOA] === EXITING AIRPLANE DEEP SLEEP -> ACTIVE ===\r\n");
                    break;
                }
            }
            if (!tag_hw_is_airplane_mode() && !tag_hw_is_eco_shutdown())
            {
                break;
            }
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10000U));
        }

        /* Restore IMU, battery state, and fast UWB acquire upon waking from Deep Sleep */
        s_imu_available     = lis2_init_dltdoa();
        s_last_motion_tick  = xTaskGetTickCount();
        s_sched_state       = DLTDOA_STATE_ACQUIRE;
        s_fast_acquire_once = true;
        s_miss_count        = 0U;
        dltdoa_stat_settle_reset();
        tag_hw_poll();
        tag_hw_refresh_leds();
        return;
    }

    /* 3. Periodic on-demand battery SAADC check & 5V charger LED refresh */
    tag_hw_poll();

    /* 4. Immediate High-Priority SOS start/end BLE 0xD3 burst (<2 ms response, advances pack_id!) */
    bool sos_edge_state = false;
    if (tag_hw_consume_sos_edge(&sos_edge_state))
    {
        DLTDOA_LOG("[DLTDOA] >>> SOS %s (packid=%u batt=%u%%) <<<\r\n",
                   sos_edge_state ? "TRIGGERED (HIGH PRIORITY)" : "CLEARED",
                   (unsigned)(s_ble_pack_id_inited ? (uint16_t)(s_ble_pack_id + 1U) : 0U),
                   (unsigned)tag_hw_get_battery_percent());
        ble_broadcast_d3_telemetry(&s_last_fix, true, true);
    }
}

void dltdoa_rx_init(void)
{
    memset(s_anchor_cache, 0, sizeof(s_anchor_cache));
    memset(&s_last_fix, 0, sizeof(s_last_fix));
    round_reset();
    block_best_reset();

    s_sched_state         = DLTDOA_STATE_ACQUIRE;
    s_fast_acquire_once   = true; /* Immediate 265 ms full-block lock on boot (<0.25 s first fix!) */
    s_force_ble_next_fix  = true;
    s_cfo_scale           = 1.0;
    s_has_cfo             = false;
    memset(s_rr_cfo, 0, sizeof(s_rr_cfo));
    s_locked_zone_rr    = 0xFFU;
    s_zone_chal_rr      = 0xFFU;
    s_zone_chal_streak  = 0U;
    s_max_seen_rr       = 2U;
    s_recent_max_rr     = 0U;
    s_max_rr_stale_blks = 0U;
    s_has_dyn_bounds   = false;
    s_dyn_min_x        = DLTDOA_ROOM_MIN_X;
    s_dyn_max_x        = DLTDOA_ROOM_MAX_X;
    s_dyn_min_y        = DLTDOA_ROOM_MIN_Y;
    s_dyn_max_y        = DLTDOA_ROOM_MAX_Y;
    kalman_2d_reset(&s_kalman);
    s_last_fix_tick        = 0;
    s_miss_count           = 0;
    s_dump_count           = 0;
    s_rx_good_total        = 0;
    s_rx_err_total         = 0;
    s_fix_total            = 0;
    s_track_cycle_cnt      = 0;
    s_dw_sleeping          = false;
    s_dw_irq_armed         = false;
    s_led_last_hb_tick     = xTaskGetTickCount();
    s_led_pending_pulse_ms = 0U;
    LED1_OFF();
    LED2_OFF();
    tag_hw_refresh_leds();

    /* Initialize 4 uA LIS2DE12 HPF accelerometer + P0.24 hardware wake-on-motion */
    s_imu_available    = lis2_init_dltdoa();
    s_last_motion_tick = xTaskGetTickCount();
    s_last_acc_mg      = 0;
    dltdoa_stat_settle_reset();

    dltdoa_crypto_init(DLTDOA_SESSION_ID);

    if (!vota_uwb_ensure_awake())
    {
        DLTDOA_LOG("[DLTDOA] ERROR: QM33/DW3000 wakeup failed!\r\n");
        return;
    }

    dltdoa_radio_apply_cfg();

    DLTDOA_LOG("[DLTDOA] INIT OK (v%u): Ch%u Code=%u SFD=%u SP1 SID=0x%08lX SchedSkip=%u/%u/%u Sleep=%u BLE=%u(+%ddBm) IMU=%s\r\n",
               (unsigned)FIRMWARE_VERSION,
               (unsigned)DLTDOA_CHANNEL, (unsigned)DLTDOA_PREAMBLE_CODE, (unsigned)DLTDOA_SFD_ID,
               (unsigned long)DLTDOA_SESSION_ID,
               (unsigned)DLTDOA_SKIP_MOVING, (unsigned)DLTDOA_SKIP_IDLE, (unsigned)DLTDOA_SKIP_DEEP_IDLE,
               (unsigned)DLTDOA_SLEEP_ENABLE, (unsigned)DLTDOA_BLE_TX_ENABLE,
               (int)BLE_ADV_TX_POWER_DBM, s_imu_available ? "LIS2DE12+IRQ" : "NONE");
}

void dltdoa_rx_step(void)
{
    dltdoa_feed_all_wdt();
    dltdoa_service_hw_power_and_sos();
    if (tag_hw_is_airplane_mode() || tag_hw_is_eco_shutdown())
    {
        return;
    }
    (void)dltdoa_imu_poll_stationary();

    if (s_sched_state == DLTDOA_STATE_ACQUIRE)
    {
        static uint8_t s_acq_empty = 0;
        uint32_t acq_win_ms = s_fast_acquire_once ? 275U : DLTDOA_ACQUIRE_SLICE_MS;
        s_fast_acquire_once = false;
        if (poll_rx_window_ms(acq_win_ms, true, false, DLTDOA_MAX_ZONE_SLOTS))
        {
            s_acq_empty = 0;
            if (s_block_best.valid || s_round.has_poll || s_got_block_poll)
            {
                round_evaluate_candidate();
                round_reset();
                uint8_t acq_rounds = 0U;
                for (uint8_t b = 0U; b < DLTDOA_MAX_ZONE_SLOTS; b++)
                {
                    if (s_blk_round_mask & (uint16_t)(1U << b)) acq_rounds++;
                }
                /* If we already have a valid position in a multi-round cluster, skip solving a clipped
                 * 1-round ACQUIRE slice and enter aligned TRACK immediately to solve full R0..R2! */
                if (!s_last_fix.valid || s_max_seen_rr == 0U || acq_rounds >= 2U)
                {
                    round_finish_and_solve();
                }
                round_reset();
                block_best_reset();
                s_miss_count      = 0;
                s_track_cycle_cnt = 0;
                s_sched_state     = DLTDOA_STATE_TRACK;
                DLTDOA_LOG("[DLTDOA] SYNC LOCKED -> Scheduled TRACK (skip=%u zone=%u)\r\n",
                           (unsigned)dltdoa_get_active_block_skip(),
                           (unsigned)s_locked_zone_rr);
            }
            else
            {
                /* Heard mid-Round Responder/Final (s_last_poll_tick already estimated from slot_hint!):
                 * Jump straight to 12 ms before the VERY NEXT 250 ms block's Round 0 Poll! */
                round_reset();
                block_best_reset();
                TickType_t next_wake = s_last_poll_tick + dltdoa_ms_to_rtc_ticks(DLTDOA_BLOCK_DURATION_MS)
                                       - dltdoa_ms_to_rtc_ticks(DLTDOA_WAKE_HW_MS + 7U);
                int32_t wait_t = (int32_t)(next_wake - xTaskGetTickCount());
                if (wait_t > 2 && wait_t <= (int32_t)dltdoa_ms_to_rtc_ticks(DLTDOA_BLOCK_DURATION_MS))
                {
                    (void)sleep_ticks_with_wdt((TickType_t)wait_t, false);
                }
            }
        }
        else
        {
            if (s_acq_empty < 250U)
            {
                s_acq_empty++;
            }
            static TickType_t s_hb_tick = 0;
            TickType_t now = xTaskGetTickCount();
            if ((now - s_hb_tick) >= pdMS_TO_TICKS(10000U))
            {
                s_hb_tick = now;
                DLTDOA_LOG("[DLTDOA] ACQUIRE (sleep backoff #%u)... rx_ok=%lu rx_err=%lu\r\n",
                           (unsigned)s_acq_empty,
                           (unsigned long)s_rx_good_total, (unsigned long)s_rx_err_total);
            }

            /* During High-Priority SOS in a zero-UWB dead zone, re-emit BLE SOS every ~236 ms
             * and NEVER enter 2.2s/9.7s sleep backoff so nearby phones catch SOS immediately! */
            uint32_t acq_sleep_ms;
            if (tag_hw_is_sos_active())
            {
                ble_broadcast_d3_telemetry(&s_last_fix, false, true);
                acq_sleep_ms = DLTDOA_ACQ_SLEEP_FAST_MS;
            }
            else
            {
                /* Progressive sliding-phase ACQUIRE sleep backoff (+56 ms mod 250 ms step -> 0 blind spots):
                 *  - First 8 slices (~2.4s): 236 ms for <1s boot sync
                 *  - Stationary (>3s still) or >=12 empty slices: 9736 ms (<2.2 mW with anchors OFF!)
                 *  - Moving out of range: 2236 ms */
                bool is_idle = (dltdoa_get_active_block_skip() > DLTDOA_SKIP_MOVING);
                if (s_acq_empty <= 8U)
                {
                    acq_sleep_ms = DLTDOA_ACQ_SLEEP_FAST_MS;
                }
                else if (is_idle || s_acq_empty >= 12U)
                {
                    acq_sleep_ms = DLTDOA_ACQ_SLEEP_IDLE_MS;
                }
                else
                {
                    acq_sleep_ms = DLTDOA_ACQ_SLEEP_MOVE_MS;
                }
            }

#if DLTDOA_SLEEP_ENABLE
            dltdoa_dw_enter_deepsleep();
#endif
            if (sleep_ticks_with_wdt(dltdoa_ms_to_rtc_ticks(acq_sleep_ms), true))
            {
                /* Motion or urgent SOS/Charger wake -> fast sliding slices */
                s_acq_empty = 5U;
            }
        }
        return;
    }

    /* --- Phase 2: Settle-Before-Sleep Zero-UWB BLE Keep-Alive + 4.0 Hz Full Multi-Round FUSE --- */
    uint32_t active_skip = dltdoa_get_active_block_skip();
    uint32_t still_ms    = s_imu_available ? dltdoa_rtc_ticks_to_ms(xTaskGetTickCount() - s_last_motion_tick) : 0U;
    bool     settle_ok   = (s_stat_settle_cnt >= DLTDOA_STAT_SETTLE_MIN);

    /* STATIONARY > 4 s AND truly converged (4 consecutive multi-zone fixes <=32cm RMS, raw-filt <=25cm,
     * spread <=18cm, after >=6 blocks in this wake session — NEVER freeze an unconverged FALLBACK(best)!):
     * lock 4-sample median, shut down QM33110 to 0.2 uA! */
    if ((active_skip > DLTDOA_SKIP_MOVING) && s_last_fix.valid && settle_ok && (s_stat_wake_blks >= 6U))
    {
        double lock_x = median4_d(s_stat_xs[0], s_stat_xs[1], s_stat_xs[2], s_stat_xs[3]);
        double lock_y = median4_d(s_stat_ys[0], s_stat_ys[1], s_stat_ys[2], s_stat_ys[3]);
        s_last_fix.x_m = lock_x;
        s_last_fix.y_m = lock_y;
        s_kalman.st_x  = lock_x;
        s_kalman.st_y  = lock_y;
        s_kalman.st_vx = 0.0;
        s_kalman.st_vy = 0.0;
        ble_broadcast_fix(&s_last_fix);

#if DLTDOA_SLEEP_ENABLE
        dltdoa_dw_enter_deepsleep();
#endif
        TickType_t stat_start = xTaskGetTickCount();
        DLTDOA_LOG("[DLTDOA] STATIONARY SETTLED(4) XY=(%ld,%ld)cm -> UWB OFF (0.2uA), BLE every %ums\r\n",
                   (long)lround(s_last_fix.x_m * 100.0),
                   (long)lround(s_last_fix.y_m * 100.0),
                   (unsigned)DLTDOA_STAT_BLE_HB_MS);

        bool woke_by_motion = false;
        while (dltdoa_get_active_block_skip() > DLTDOA_SKIP_MOVING)
        {
            if (sleep_ticks_with_wdt(dltdoa_ms_to_rtc_ticks(DLTDOA_STAT_BLE_HB_MS), true))
            {
                if (tag_hw_has_urgent_event())
                {
                    /* Charger plug/unplug while stationary: refresh LED & battery without waking UWB!
                     * SOS or Airplane toggle: return immediately so top of loop services in <1 ms! */
                    if (tag_hw_is_sos_active() || tag_hw_is_airplane_mode() || tag_hw_is_eco_shutdown())
                    {
                        break;
                    }
                    dltdoa_service_hw_power_and_sos();
                    if (tag_hw_is_sos_active() || tag_hw_is_airplane_mode() || tag_hw_is_eco_shutdown())
                    {
                        break;
                    }
                    ble_broadcast_fix(&s_last_fix);
                    continue;
                }
                woke_by_motion = true;
                break;
            }
            /* Re-broadcast settled position over BLE (App stays online smoothly, 0 UWB wake!) */
            tag_hw_poll();
            ble_broadcast_fix(&s_last_fix);

            /* Periodic 30 s UWB sanity re-settle in case Tag was moved ultra-slowly below IMU threshold */
            if (dltdoa_rtc_ticks_to_ms(xTaskGetTickCount() - stat_start) >= DLTDOA_STAT_UWB_CHECK_MS)
            {
                break;
            }
        }

        if (tag_hw_has_urgent_event() || tag_hw_is_airplane_mode() || tag_hw_is_eco_shutdown())
        {
            dltdoa_stat_settle_reset();
            return;
        }

        uint32_t slept_ms = dltdoa_rtc_ticks_to_ms(xTaskGetTickCount() - stat_start);
        /* Refresh s_last_fix_tick on wake so waking from >15 s stationary sleep NEVER triggers
         * the >15 s moving-outage EKF hard-reset (which teleported to 1 raw wake fix)! */
        s_last_fix_tick = xTaskGetTickCount();
        dltdoa_stat_settle_reset();
        if (woke_by_motion)
        {
            DLTDOA_LOG("[DLTDOA] MOTION WAKE after %lums -> Instant Lock + 4Hz SMOOTH\r\n", (unsigned long)slept_ms);
            if (s_kalman.initialized)
            {
                /* Gentle SMOOTH variance release so Tag starts gliding without a harsh jump */
                if (s_kalman.p[0]  < 0.065) s_kalman.p[0]  = 0.065;
                if (s_kalman.p[5]  < 0.065) s_kalman.p[5]  = 0.065;
                if (s_kalman.p[10] < 0.12)  s_kalman.p[10] = 0.12;
                if (s_kalman.p[15] < 0.12)  s_kalman.p[15] = 0.12;
            }
        }

        /* Open full-block UWB RX IMMEDIATELY on wake after >=1 s sleep for guaranteed multi-round sync */
        if (slept_ms >= 1000U)
        {
            s_sched_state        = DLTDOA_STATE_ACQUIRE;
            s_fast_acquire_once  = true;
            s_force_ble_next_fix = woke_by_motion;
            s_miss_count         = 0;
            return;
        }

        /* Sub-second wake: snap to the very next 250 ms block's Round 0 Poll */
        uint32_t wake_lead_ms = DLTDOA_WAKE_HW_MS + DLTDOA_PRE_POLL_SHORT_MS;
        uint32_t elapsed_ms   = dltdoa_rtc_ticks_to_ms(xTaskGetTickCount() - s_last_poll_tick);
        uint32_t next_blk_idx = (elapsed_ms / DLTDOA_BLOCK_DURATION_MS) + 1U;
        uint32_t target_ms    = next_blk_idx * DLTDOA_BLOCK_DURATION_MS;
        if (target_ms <= (elapsed_ms + wake_lead_ms + 2U))
        {
            next_blk_idx++;
            target_ms = next_blk_idx * DLTDOA_BLOCK_DURATION_MS;
        }
        uint32_t rem_align = target_ms - elapsed_ms - wake_lead_ms;
        if (rem_align > 1U && rem_align <= DLTDOA_BLOCK_DURATION_MS)
        {
            (void)sleep_ticks_with_wdt(dltdoa_ms_to_rtc_ticks(rem_align), false);
        }

        round_reset();
        block_best_reset();
        s_force_ble_next_fix = woke_by_motion;
        uint8_t wake_rr = (uint8_t)(s_max_seen_rr + 1U);
        if (wake_rr < DLTDOA_MIN_ACTIVE_ROUNDS) wake_rr = DLTDOA_MIN_ACTIVE_ROUNDS;
        if (wake_rr > DLTDOA_MAX_ZONE_SLOTS) wake_rr = DLTDOA_MAX_ZONE_SLOTS;
        uint32_t wake_win_ms = (uint32_t)wake_rr * 20U;
        if (wake_win_ms > DLTDOA_MAX_ACTIVE_WINDOW_MS) wake_win_ms = DLTDOA_MAX_ACTIVE_WINDOW_MS;
        bool got_w = poll_rx_window_ms(DLTDOA_PRE_POLL_SHORT_MS + wake_win_ms, false, false, wake_rr);
        if (got_w && (s_block_best.valid || s_round.has_poll || s_got_block_poll))
        {
            s_miss_count = 0;
            round_finish_and_solve();
        }
        else
        {
            s_sched_state       = DLTDOA_STATE_ACQUIRE;
            s_fast_acquire_once = true;
            s_miss_count        = 0;
        }
        round_reset();
        block_best_reset();
        return;
    }

    /* MOVING (4.0 Hz = 250 ms) or UNSETTLED STATIONARY >8 s (1.0 Hz = 1000 ms low-duty tracking until converged):
     * Adaptive Multi-Round FUSE (R0..R11) + periodic full 12-Round discovery scan every 8 cycles! */
    uint32_t period_ms = ((active_skip > DLTDOA_SKIP_MOVING) && (still_ms >= DLTDOA_IDLE_FORCE_MS) && !settle_ok)
                             ? (4U * DLTDOA_BLOCK_DURATION_MS)
                             : ((1U + DLTDOA_SKIP_MOVING) * DLTDOA_BLOCK_DURATION_MS);
    uint32_t pre_poll_ms  = (s_miss_count > 0U) ? (DLTDOA_PRE_POLL_SHORT_MS + 8U) : DLTDOA_PRE_POLL_SHORT_MS;
    uint32_t wake_lead_ms = DLTDOA_WAKE_HW_MS + pre_poll_ms;
    s_track_cycle_cnt++;

    bool    is_disc_blk = ((s_track_cycle_cnt % DLTDOA_DISCOVERY_PERIOD_BLKS) == 0U);
    uint8_t target_rr   = is_disc_blk ? DLTDOA_MAX_ZONE_SLOTS : (uint8_t)(s_max_seen_rr + 1U);
    if (target_rr < DLTDOA_MIN_ACTIVE_ROUNDS) target_rr = DLTDOA_MIN_ACTIVE_ROUNDS;
    if (target_rr > DLTDOA_MAX_ZONE_SLOTS) target_rr = DLTDOA_MAX_ZONE_SLOTS;
    uint32_t active_win_ms = (uint32_t)target_rr * 20U;
    /* Keep continuous 4 Hz RX window <= 210 ms unless R11 is actually active so offline solve + 17 ms wake lead never misses next R0 Poll */
    uint32_t win_cap_ms = (is_disc_blk && s_max_seen_rr < 10U) ? 210U : DLTDOA_MAX_ACTIVE_WINDOW_MS;
    if (active_win_ms > win_cap_ms) active_win_ms = win_cap_ms;

    TickType_t target_block0 = s_last_poll_tick + dltdoa_ms_to_rtc_ticks(period_ms);
    TickType_t target_wake   = target_block0 - dltdoa_ms_to_rtc_ticks(wake_lead_ms);
    TickType_t now           = xTaskGetTickCount();

    /* If a full 12-Round discovery scan + offline solve ran past next block's wake time,
     * cleanly advance to the following block's R0 Poll instead of waking up mid-Round! */
    int32_t wait_ticks = (int32_t)(target_wake - now);
    if (wait_ticks <= 2)
    {
        target_block0 += dltdoa_ms_to_rtc_ticks(DLTDOA_BLOCK_DURATION_MS);
        target_wake    = target_block0 - dltdoa_ms_to_rtc_ticks(wake_lead_ms);
        wait_ticks     = (int32_t)(target_wake - now);
    }

#if DLTDOA_SLEEP_ENABLE
    dltdoa_dw_enter_deepsleep();
#endif

    if (wait_ticks > 2)
    {
        TickType_t sleep_ticks = (TickType_t)wait_ticks;
        TickType_t max_ticks   = dltdoa_ms_to_rtc_ticks(period_ms + DLTDOA_BLOCK_DURATION_MS);
        if (sleep_ticks > max_ticks)
        {
            sleep_ticks = (period_ms > wake_lead_ms) ? dltdoa_ms_to_rtc_ticks(period_ms - wake_lead_ms) : 0U;
        }
        (void)sleep_ticks_with_wdt(sleep_ticks, false);
    }

    round_reset();
    block_best_reset();
    bool got = poll_rx_window_ms(pre_poll_ms + active_win_ms, false, false, target_rr);

    if (got && (s_block_best.valid || s_round.has_poll || s_got_block_poll))
    {
        s_miss_count = 0;
        round_finish_and_solve();
    }
    else if (got)
    {
        /* CRITICAL FIX: Decoded Responder/Final WITHOUT catching any Poll (`poll=0` trap)!
         * Previously `s_miss_count = 1U` (assignment instead of ++!) trapped the Tag forever
         * waking 2..6 ms AFTER Poll! Increment `s_miss_count++` so:
         *  - Block +1 widens pre-Poll guard by +8 ms to catch Poll immediately;
         *  - If Poll is still missed twice in a row, force instant 265 ms full-block re-sync! */
        s_miss_count++;
        if (s_miss_count >= 2U)
        {
            DLTDOA_LOG("[DLTDOA] POLL PHASE SLIP (%u no-poll blks) -> FAST RE-SYNC\r\n",
                       (unsigned)s_miss_count);
            s_sched_state       = DLTDOA_STATE_ACQUIRE;
            s_fast_acquire_once = true;
            s_miss_count        = 0;
        }
    }
    else
    {
        s_miss_count++;
        s_last_poll_tick = target_block0;
        if (s_miss_count >= DLTDOA_MISS_RESYNC_MAX)
        {
            DLTDOA_LOG("[DLTDOA] SYNC LOST (%u misses) -> ACQUIRE\r\n", s_miss_count);
            s_sched_state       = DLTDOA_STATE_ACQUIRE;
            s_fast_acquire_once = true;
            s_miss_count        = 0;
        }
    }
    round_reset();
    block_best_reset();
}

bool dltdoa_rx_get_last_fix(dltdoa_fix_t *out_fix)
{
    if (out_fix == NULL || !s_last_fix.valid)
    {
        return false;
    }
    *out_fix = s_last_fix;
    return true;
}

#endif /* !DLTDOA_HOST_TEST */
