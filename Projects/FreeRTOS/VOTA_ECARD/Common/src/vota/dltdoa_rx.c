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

#include "dltdoa_rx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef DLTDOA_HOST_TEST
#include "tag_config.h"
#include "uwb_config.h"
#include "ble_stack.h"
#include "beacon_frame.h"
#include "uwb_frame.h"
#include "wdt_timer.h"
#include "button_led.h"
#include "lis2de12_lib.h"
#include "SEGGER_RTT.h"
#include "FreeRTOS.h"
#include "task.h"
#include <deca_device_api.h>

extern bool vota_uwb_ensure_awake(void);
extern void reset_DWIC(void);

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

/* Phase 2 timing windows (ms) — supports 1-Zone (R0) and 3-Zone (R0/R1/R2 @ 0..60ms) */
#ifndef DLTDOA_NUM_ROUNDS
#define DLTDOA_NUM_ROUNDS       3U
#endif
#define DLTDOA_ACTIVE_WINDOW_MS 58U   /* Covers 3 Rounds x 20 ms (0..50 ms) + 8 ms margin */
#define DLTDOA_WAKE_MARGIN_MS   18U   /* Covers QM33110 ~5 ms wake + ~5 ms cfg + 8 ms pre-Poll margin */
#define DLTDOA_ACQUIRE_SLICE_MS 65U   /* Polling slice while unsynced */
#define DLTDOA_ROUND_TAIL_MS    16U   /* Keep RX open >= 16 ms after Poll to guarantee Resp + Final */
#define DLTDOA_MISS_RESYNC_MAX  4U    /* Consecutive missed blocks before ACQUIRE */

/* Soft room bounds (meters) matching 9.75 x 13.75 m office floorplan */
#define DLTDOA_ROOM_MIN_X       (-0.30)
#define DLTDOA_ROOM_MAX_X       (10.05)
#define DLTDOA_ROOM_MIN_Y       (-0.30)
#define DLTDOA_ROOM_MAX_Y       (14.05)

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

static void aes_key_expand(const uint8_t key[16], uint8_t rk[176])
{
    memcpy(rk, key, 16);
    for (uint8_t r = 0; r < 10; r++)
    {
        uint8_t *prev = &rk[r * 16];
        uint8_t *curr = &rk[(r + 1) * 16];
        uint8_t t0 = s_aes_sbox[prev[13]] ^ s_aes_rcon[r];
        uint8_t t1 = s_aes_sbox[prev[14]];
        uint8_t t2 = s_aes_sbox[prev[15]];
        uint8_t t3 = s_aes_sbox[prev[12]];

        curr[0] = prev[0] ^ t0;
        curr[1] = prev[1] ^ t1;
        curr[2] = prev[2] ^ t2;
        curr[3] = prev[3] ^ t3;
        for (uint8_t i = 4; i < 16; i++)
        {
            curr[i] = prev[i] ^ curr[i - 4];
        }
    }
}

static void aes128_ecb_rk(const uint8_t rk[176], const uint8_t in[16], uint8_t out[16])
{
    uint8_t s[16];

    for (uint8_t i = 0; i < 16; i++)
    {
        s[i] = in[i] ^ rk[i];
    }

    for (uint8_t r = 1; r <= 10; r++)
    {
        /* SubBytes */
        for (uint8_t i = 0; i < 16; i++)
        {
            s[i] = s_aes_sbox[s[i]];
        }

        /* ShiftRows (column-major state) */
        uint8_t tmp;
        tmp = s[1];  s[1]  = s[5];  s[5]  = s[9];  s[9]  = s[13]; s[13] = tmp;
        tmp = s[2];  s[2]  = s[10]; s[10] = tmp;
        tmp = s[6];  s[6]  = s[14]; s[14] = tmp;
        tmp = s[15]; s[15] = s[11]; s[11] = s[7];  s[7]  = s[3];  s[3]  = tmp;

        /* MixColumns (rounds 1..9) */
        if (r < 10)
        {
            for (uint8_t c = 0; c < 16; c += 4)
            {
                uint8_t a0 = s[c], a1 = s[c + 1], a2 = s[c + 2], a3 = s[c + 3];
                uint8_t t = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);
                s[c]     ^= (uint8_t)(t ^ aes_xtime((uint8_t)(a0 ^ a1)));
                s[c + 1] ^= (uint8_t)(t ^ aes_xtime((uint8_t)(a1 ^ a2)));
                s[c + 2] ^= (uint8_t)(t ^ aes_xtime((uint8_t)(a2 ^ a3)));
                s[c + 3] ^= (uint8_t)(t ^ aes_xtime((uint8_t)(a3 ^ a0)));
            }
        }

        /* AddRoundKey */
        const uint8_t *k = &rk[r * 16];
        for (uint8_t i = 0; i < 16; i++)
        {
            s[i] ^= k[i];
        }
    }

    memcpy(out, s, 16);
}

void dltdoa_aes128_ecb(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    uint8_t rk[176];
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

static void ccm_cbc_mac_rk(const uint8_t rk[176], const uint8_t nonce[13],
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

static void ccm_ctr_crypt_rk(const uint8_t rk[176], const uint8_t nonce[13],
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

static bool ccm_star_decrypt_rk(const uint8_t rk[176], const uint8_t nonce[13],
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
    uint8_t rk[176], tag[8], s0[16];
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
    uint8_t rk[176];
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
    uint8_t  payload_key[2][16]; /* [0]: digest[4..15]||0 (96 LSB), [1]: digest[0..11]||0 */
    uint8_t  payload_rk[2][176]; /* Pre-expanded AES-128 round keys (avoids per-block key expansion) */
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

    /* Candidate cryptoStsIndex values prioritized for O(1) sequential hits across 3 Zones:
     * 1) Next predicted slot (last_slot+1, last_slot+2, round Poll boundaries 0/10/20)
     * 2) Active 3-Zone slots: R0(0..4), R1(10..14), R2(20..24)
     * 3) Unused R0 slots (5..9) + phyStsIndex fallback */
    uint32_t cands[DLTDOA_SLOTS_PER_RR + 16U];
    uint8_t n_cands = 0;

    static const uint8_t k_active_slots[15] = {
        0U, 1U, 2U, 3U, 4U,
        10U, 11U, 12U, 13U, 14U,
        20U, 21U, 22U, 23U, 24U
    };

    if (s_crypto.locked && s_crypto.last_slot_hint != 0xFFU)
    {
        uint8_t h = s_crypto.last_slot_hint;
        uint8_t next_s = ((h % 10U) < 4U) ? (uint8_t)(h + 1U)
                                          : (uint8_t)(((h / 10U + 1U) % DLTDOA_NUM_ROUNDS) * 10U);
        cands[n_cands++] = next_s;
        if ((h % 10U) < 3U)
        {
            cands[n_cands++] = (uint8_t)(h + 2U); /* If 1 responder slot missed */
        }
        cands[n_cands++] = h;
    }

    for (uint8_t i = 0; i < 15U; i++)
    {
        uint32_t v = k_active_slots[i];
        bool dup = false;
        for (uint8_t j = 0; j < n_cands; j++)
        {
            if (cands[j] == v) { dup = true; break; }
        }
        if (!dup) cands[n_cands++] = v;
    }
    for (uint8_t s = 5U; s < DLTDOA_SLOTS_PER_RR; s++)
    {
        cands[n_cands++] = s;
    }
    cands[n_cands++] = phy_sts_idx;
    if ((phy_sts_idx & 0x7FFFFFFFUL) != phy_sts_idx)
    {
        cands[n_cands++] = phy_sts_idx & 0x7FFFFFFFUL;
    }

    uint8_t nonce[13];
    const uint8_t *rk = s_crypto.payload_rk[key_idx];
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
    if (s_dump_count < 8U)
    {
        DLTDOA_LOG("[DLTDOA] RX MAC=0x%04X len=%u sec=%u sid=0x%08lX sts=%lu ht1=%u\r\n",
                   out_dtm->src_mac, (unsigned)psdu_len, (unsigned)sec_en,
                   (unsigned long)out_dtm->session_id,
                   (unsigned long)out_dtm->phy_sts_index, (unsigned)found_ht1);
        dump_hex_rtt("RAW_PSDU", psdu, psdu_len);
    }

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

        if (!ok)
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
            if (s_dump_count < 8U)
            {
                DLTDOA_LOG("[DLTDOA] CCM* MIC fail (MAC=0x%04X)\r\n", out_dtm->src_mac);
                s_dump_count++;
            }
            return false;
        }
        pie_pt = s_pt_buf;
    }

    out_dtm->slot_hint = matched_slot;

    if (s_dump_count < 8U)
    {
        dump_hex_rtt("DEC_PIE", pie_pt, pie_pt_len);
        s_dump_count++;
    }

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
        double t = clamp_d((eff + 95.0) / 14.0, 0.0, 1.0);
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

static bool solve_tdoa_2d_subset(const dltdoa_meas_t *ref,
                                 const dltdoa_meas_t *meas,
                                 const uint8_t *idx_map,
                                 const double *dd,
                                 uint8_t n_eq,
                                 double tag_z_m,
                                 double prior_x, double prior_y,
                                 double prior_w,
                                 double rssi_seed_x, double rssi_seed_y,
                                 double guess_seed_x, double guess_seed_y,
                                 double *out_x, double *out_y,
                                 double *out_tdoa_rms, double *out_obj_rms)
{
    double cx = ref->x_m, cy = ref->y_m;
    for (uint8_t e = 0; e < n_eq; e++)
    {
        cx += meas[idx_map[e]].x_m;
        cy += meas[idx_map[e]].y_m;
    }
    cx /= (double)(n_eq + 1U);
    cy /= (double)(n_eq + 1U);

    double weights[DLTDOA_MAX_ANCHORS];
    compute_wls_weights(ref, meas, idx_map, n_eq, weights);

    /* 4 distinct seeds matching iOS & Android: centroid, RSSI prior, Kalman guess, and Initiator pos */
    double starts[4][2] = {
        { cx, cy },
        { rssi_seed_x, rssi_seed_y },
        { guess_seed_x, guess_seed_y },
        { ref->x_m, ref->y_m }
    };
    double w2 = prior_w * prior_w;
    bool have_best = false;
    double best_x = cx, best_y = cy, best_tdoa_rms = 1e30, best_obj_rms = 1e30;

    for (int s = 0; s < 4; s++)
    {
        double x = clamp_d(starts[s][0], DLTDOA_ROOM_MIN_X, DLTDOA_ROOM_MAX_X);
        double y = clamp_d(starts[s][1], DLTDOA_ROOM_MIN_Y, DLTDOA_ROOM_MAX_Y);
        double lambda = 1e-2;
        double dz0 = tag_z_m - ref->z_m;

        for (int iter = 0; iter < 25; iter++)
        {
            double dx0 = x - ref->x_m;
            double dy0 = y - ref->y_m;
            double r0 = sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
            if (r0 < 1e-4) r0 = 1e-4;

            double h00 = w2, h01 = 0.0, h11 = w2;
            double g0 = -w2 * (x - prior_x);
            double g1 = -w2 * (y - prior_y);
            double sum_sq = w2 * ((x - prior_x) * (x - prior_x) + (y - prior_y) * (y - prior_y));

            for (uint8_t e = 0; e < n_eq; e++)
            {
                const dltdoa_meas_t *a = &meas[idx_map[e]];
                double dxi = x - a->x_m;
                double dyi = y - a->y_m;
                double dzi = tag_z_m - a->z_m;
                double ri = sqrt(dxi * dxi + dyi * dyi + dzi * dzi);
                if (ri < 1e-4) ri = 1e-4;

                double we   = weights[e];
                double pred = ri - r0;
                double res  = dd[e] - pred;
                sum_sq += we * res * res;

                double jx = (dxi / ri) - (dx0 / r0);
                double jy = (dyi / ri) - (dy0 / r0);

                h00 += we * jx * jx;
                h01 += we * jx * jy;
                h11 += we * jy * jy;
                g0  += we * jx * res;
                g1  += we * jy * res;
            }

            double a00 = h00 + lambda;
            double a11 = h11 + lambda;
            double det = a00 * a11 - h01 * h01;
            if (fabs(det) < 1e-12)
            {
                lambda *= 10.0;
                continue;
            }

            double step_x = ( a11 * g0 - h01 * g1) / det;
            double step_y = (-h01 * g0 + a00 * g1) / det;

            double step_norm = sqrt(step_x * step_x + step_y * step_y);
            if (step_norm > 1.0)
            {
                double sc = 1.0 / step_norm;
                step_x *= sc;
                step_y *= sc;
            }

            double nx = clamp_d(x + step_x, DLTDOA_ROOM_MIN_X, DLTDOA_ROOM_MAX_X);
            double ny = clamp_d(y + step_y, DLTDOA_ROOM_MIN_Y, DLTDOA_ROOM_MAX_Y);

            double ndx0 = nx - ref->x_m, ndy0 = ny - ref->y_m;
            double nr0 = sqrt(ndx0 * ndx0 + ndy0 * ndy0 + dz0 * dz0);
            if (nr0 < 1e-4) nr0 = 1e-4;
            double new_sq = w2 * ((nx - prior_x) * (nx - prior_x) + (ny - prior_y) * (ny - prior_y));
            for (uint8_t e = 0; e < n_eq; e++)
            {
                const dltdoa_meas_t *a = &meas[idx_map[e]];
                double ndxi = nx - a->x_m, ndyi = ny - a->y_m, ndzi = tag_z_m - a->z_m;
                double nri = sqrt(ndxi * ndxi + ndyi * ndyi + ndzi * ndzi);
                if (nri < 1e-4) nri = 1e-4;
                double r = dd[e] - (nri - nr0);
                new_sq += weights[e] * r * r;
            }

            if (new_sq <= sum_sq)
            {
                x = nx;
                y = ny;
                lambda *= 0.5;
                if (lambda < 1e-4) lambda = 1e-4;
                if ((step_x * step_x + step_y * step_y) < 1e-8) break;
            }
            else
            {
                lambda *= 3.0;
                if (lambda > 1e3) break;
            }
        }

        /* Evaluate RSSI-weighted TDoA RMS and regularized objective RMS at converged point */
        double fdx0 = x - ref->x_m, fdy0 = y - ref->y_m;
        double fr0 = sqrt(fdx0 * fdx0 + fdy0 * fdy0 + dz0 * dz0);
        if (fr0 < 1e-4) fr0 = 1e-4;
        double tdoa_sq = 0.0;
        for (uint8_t e = 0; e < n_eq; e++)
        {
            const dltdoa_meas_t *a = &meas[idx_map[e]];
            double fdxi = x - a->x_m, fdyi = y - a->y_m, fdzi = tag_z_m - a->z_m;
            double fri = sqrt(fdxi * fdxi + fdyi * fdyi + fdzi * fdzi);
            if (fri < 1e-4) fri = 1e-4;
            double r = dd[e] - (fri - fr0);
            tdoa_sq += weights[e] * r * r;
        }
        double tdoa_rms = sqrt(tdoa_sq / (double)n_eq);
        double obj_sq   = tdoa_sq + w2 * ((x - prior_x) * (x - prior_x) + (y - prior_y) * (y - prior_y));
        double obj_rms  = sqrt(obj_sq / (double)n_eq);

        if (isfinite(x) && isfinite(y) && isfinite(tdoa_rms) && (!have_best || obj_rms < best_obj_rms))
        {
            have_best     = true;
            best_x        = x;
            best_y        = y;
            best_tdoa_rms = tdoa_rms;
            best_obj_rms  = obj_rms;
        }
    }

    if (!have_best)
    {
        return false;
    }
    *out_x        = best_x;
    *out_y        = best_y;
    *out_tdoa_rms = best_tdoa_rms;
    *out_obj_rms  = best_obj_rms;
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

static bool anc_is_wall_clamped(double px, double py)
{
    return (px <= DLTDOA_ROOM_MIN_X + 0.05) || (px >= DLTDOA_ROOM_MAX_X - 0.05) ||
           (py <= DLTDOA_ROOM_MIN_Y + 0.05) || (py >= DLTDOA_ROOM_MAX_Y - 0.05);
}

/* Stateful per-pair 3-sample median + EMA TDoA range-difference pre-filter (matched 1:1 with iOS) */
typedef double (*dltdoa_pair_filter_fn_t)(uint16_t ref_mac, uint16_t obs_mac,
                                          double raw_dd_m, double baseline_m);

static bool solve_tdoa_2d_ex(const dltdoa_meas_t *meas, uint8_t count,
                             double cfo_scale, double tag_z_m,
                             double rssi_prior_x, double rssi_prior_y, bool has_rssi_prior,
                             double guess_x, double guess_y, bool has_tracked_prior,
                             dltdoa_pair_filter_fn_t pair_filter_fn,
                             double *out_x, double *out_y, double *out_rms,
                             uint8_t *out_used_anchors)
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
            double limit = baselines[k] * 0.98;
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

    /* Distance-adaptive continuity prior (matched 1:1 with iOS DLTDOASolver.swift):
     * When RSSI centroid shifts > 2.0 m from old Kalman state during walking, blend prior 70%
     * toward rssi_prior with lighter weight so 3-anchor solves NEVER pull backward! */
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
    bool ok = solve_tdoa_2d_subset(ref, meas, idx_map, dd, n_eq, tag_z_m,
                                   prior_x, prior_y, p_w,
                                   r_seed_x, r_seed_y, g_seed_x, g_seed_y,
                                   &best_x, &best_y, &best_rms, &best_obj);
    uint8_t used = (uint8_t)(n_eq + 1U);

    /* Leave-one-out NLOS/sync outlier rejection on 4+ anchor rounds:
     * Trigger on high RMS (> 0.45 m) OR when a wall-shadowed 4th anchor slams the fix onto
     * the far room wall (> 4.0 m outside this Zone's own anchor polygon). */
    double best_out_dist    = ok ? anc_outside_box(meas, count, best_x, best_y) : 99.0;
    bool   best_wall_ext    = ok && anc_is_wall_clamped(best_x, best_y) && (best_out_dist > 4.0);
    if (n_eq >= 3U && (!ok || best_rms > 0.45 || best_wall_ext))
    {
        bool   have_sub = false;
        double sub_bx = 0.0, sub_by = 0.0, sub_brms = 1e30, sub_brank = 1e30;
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
            if (solve_tdoa_2d_subset(ref, meas, sub_idx, sub_dd, sn, tag_z_m,
                                     prior_x, prior_y, p_w_sub,
                                     r_seed_x, r_seed_y, g_seed_x, g_seed_y,
                                     &sx, &sy, &srms, &sobj))
            {
                double c_out  = anc_outside_box(meas, count, sx, sy);
                double c_wpen = (anc_is_wall_clamped(sx, sy) && c_out > 3.5) ? 2.5 : 0.0;
                double rank   = sobj + 0.15 * c_out + c_wpen;
                if (!have_sub || rank < sub_brank)
                {
                    have_sub  = true;
                    sub_bx    = sx;
                    sub_by    = sy;
                    sub_brms  = srms;
                    sub_brank = rank;
                }
            }
        }
        if (have_sub && sub_brms < 0.30)
        {
            double sub_out = anc_outside_box(meas, count, sub_bx, sub_by);
            bool rescued_wall = best_wall_ext && ((sub_out + 2.0) < best_out_dist);
            bool rescued_rms  = !ok || best_rms > 1.8 || ((best_rms - sub_brms) >= 0.30);
            if (rescued_wall || rescued_rms)
            {
                best_x   = sub_bx;
                best_y   = sub_by;
                best_rms = sub_brms;
                used     = n_eq; /* dropped 1 responder */
                ok       = true;
            }
        }
    }

    if (!ok || !isfinite(best_rms) || best_rms > 2.2)
    {
        return false;
    }

    /* Reject severe wall-slammed exterior ghost fixes (> 5.0 m outside this Zone's own anchors)
     * when we already have an established tracked position > 3.5 m away. */
    if (has_tracked_prior &&
        anc_is_wall_clamped(best_x, best_y) &&
        anc_outside_box(meas, count, best_x, best_y) > 5.0 &&
        hypot(best_x - guess_x, best_y - guess_y) > 3.5)
    {
        return false;
    }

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
    uint16_t ref_mac;
    uint16_t obs_mac;
    uint8_t  round_idx;
} dltdoa_pair_eq_t;

#define DLTDOA_MAX_BLK_PAIRS  16U

/* Joint Multi-Round Within-Round Huber-LM 2D solver:
 * Fuses within-round (poll_r, resp_i) TDoA equations across Rounds 0/1/2 of the same 250ms block
 * (including 2-anchor partial Rounds) with zero inter-round clock sensitivity! */
static bool solve_tdoa_multi_round_2d(const dltdoa_pair_eq_t *pairs, uint8_t n_pairs,
                                      double tag_z_m, double cx, double cy,
                                      double prior_x, double prior_y,
                                      double *out_x, double *out_y, double *out_rms)
{
    if (pairs == NULL || n_pairs < 3U)
    {
        return false;
    }

    const double w2 = 0.02 * 0.02;
    const double huber_d = 0.45;
    double seeds[5][2] = {
        { cx, cy },
        { prior_x, prior_y },
        { 0.5 * (cx + pairs[0].ref_x), 0.5 * (cy + pairs[0].ref_y) },
        { 0.5 * (cx + pairs[n_pairs - 1U].ref_x), 0.5 * (cy + pairs[n_pairs - 1U].ref_y) },
        { 0.5 * (cx + pairs[n_pairs / 2U].obs_x), 0.5 * (cy + pairs[n_pairs / 2U].obs_y) }
    };

    bool   have_best = false;
    double best_x = cx, best_y = cy, best_rms = 1e30, best_obj = 1e30;

    for (uint8_t s = 0; s < 5U; s++)
    {
        double x = clamp_d(seeds[s][0], DLTDOA_ROOM_MIN_X, DLTDOA_ROOM_MAX_X);
        double y = clamp_d(seeds[s][1], DLTDOA_ROOM_MIN_Y, DLTDOA_ROOM_MAX_Y);
        double lambda = 1e-2;

        for (uint8_t iter = 0; iter < 28U; iter++)
        {
            bool use_huber = (iter >= 6U);
            double cur_obj = w2 * ((x - prior_x) * (x - prior_x) + (y - prior_y) * (y - prior_y));
            double h00 = w2, h01 = 0.0, h11 = w2;
            double g0  = -w2 * (x - prior_x);
            double g1  = -w2 * (y - prior_y);

            for (uint8_t e = 0; e < n_pairs; e++)
            {
                const dltdoa_pair_eq_t *eq = &pairs[e];
                double dx0 = x - eq->ref_x, dy0 = y - eq->ref_y, dz0 = tag_z_m - eq->ref_z;
                double dxi = x - eq->obs_x, dyi = y - eq->obs_y, dzi = tag_z_m - eq->obs_z;
                double r0  = sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                double ri  = sqrt(dxi * dxi + dyi * dyi + dzi * dzi);
                if (r0 < 1e-4) r0 = 1e-4;
                if (ri < 1e-4) ri = 1e-4;

                double res = eq->dd_m - (ri - r0);
                double ares = fabs(res);
                double w = 1.0;
                if (use_huber && ares > huber_d)
                {
                    cur_obj += 2.0 * huber_d * ares - huber_d * huber_d;
                    w = huber_d / ares;
                }
                else
                {
                    cur_obj += res * res;
                }

                double jx = (dxi / ri) - (dx0 / r0);
                double jy = (dyi / ri) - (dy0 / r0);
                h00 += w * jx * jx;
                h01 += w * jx * jy;
                h11 += w * jy * jy;
                g0  += w * jx * res;
                g1  += w * jy * res;
            }

            double a00 = h00 + lambda, a11 = h11 + lambda;
            double det = a00 * a11 - h01 * h01;
            if (fabs(det) < 1e-12)
            {
                lambda *= 5.0;
                continue;
            }

            double step_x = ( a11 * g0 - h01 * g1) / det;
            double step_y = (-h01 * g0 + a00 * g1) / det;
            double snorm  = hypot(step_x, step_y);
            if (snorm > 1.3)
            {
                step_x = step_x / snorm * 1.3;
                step_y = step_y / snorm * 1.3;
            }

            double nx = clamp_d(x + step_x, DLTDOA_ROOM_MIN_X, DLTDOA_ROOM_MAX_X);
            double ny = clamp_d(y + step_y, DLTDOA_ROOM_MIN_Y, DLTDOA_ROOM_MAX_Y);
            double new_obj = w2 * ((nx - prior_x) * (nx - prior_x) + (ny - prior_y) * (ny - prior_y));
            for (uint8_t e = 0; e < n_pairs; e++)
            {
                const dltdoa_pair_eq_t *eq = &pairs[e];
                double dx0 = nx - eq->ref_x, dy0 = ny - eq->ref_y, dz0 = tag_z_m - eq->ref_z;
                double dxi = nx - eq->obs_x, dyi = ny - eq->obs_y, dzi = tag_z_m - eq->obs_z;
                double r0  = sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                double ri  = sqrt(dxi * dxi + dyi * dyi + dzi * dzi);
                if (r0 < 1e-4) r0 = 1e-4;
                if (ri < 1e-4) ri = 1e-4;
                double res = eq->dd_m - (ri - r0);
                double ares = fabs(res);
                if (use_huber && ares > huber_d)
                {
                    new_obj += 2.0 * huber_d * ares - huber_d * huber_d;
                }
                else
                {
                    new_obj += res * res;
                }
            }

            if (new_obj <= cur_obj)
            {
                x = nx;
                y = ny;
                lambda *= 0.5;
                if (lambda < 1e-5) lambda = 1e-5;
                if (snorm < 1e-4) break;
            }
            else
            {
                lambda *= 3.0;
                if (lambda > 1e4) break;
            }
        }

        double sq = 0.0;
        for (uint8_t e = 0; e < n_pairs; e++)
        {
            const dltdoa_pair_eq_t *eq = &pairs[e];
            double dx0 = x - eq->ref_x, dy0 = y - eq->ref_y, dz0 = tag_z_m - eq->ref_z;
            double dxi = x - eq->obs_x, dyi = y - eq->obs_y, dzi = tag_z_m - eq->obs_z;
            double r0  = sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
            double ri  = sqrt(dxi * dxi + dyi * dyi + dzi * dzi);
            if (r0 < 1e-4) r0 = 1e-4;
            if (ri < 1e-4) ri = 1e-4;
            double res = eq->dd_m - (ri - r0);
            sq += res * res;
        }
        double rms = sqrt(sq / (double)n_pairs);
        double obj = sqrt((sq + w2 * ((x - prior_x) * (x - prior_x) + (y - prior_y) * (y - prior_y))) / (double)n_pairs);
        if (isfinite(x) && isfinite(y) && isfinite(rms) && (!have_best || obj < best_obj))
        {
            have_best = true;
            best_x    = x;
            best_y    = y;
            best_rms  = rms;
            best_obj  = obj;
        }
    }

    if (!have_best || best_rms > 0.75)
    {
        return false;
    }
    *out_x   = best_x;
    *out_y   = best_y;
    *out_rms = best_rms;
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
                            out_x, out_y, out_rms, NULL);
}

/* =========================================================================
 * IMU-Assisted Adaptive 2D Constant-Velocity Kalman Filter (ZUPT + RMS R)
 * Ported 1:1 from iPhone DLTDOASolver.swift AdaptiveKalmanPositionFilter
 * ========================================================================= */

typedef struct
{
    double pos;
    double vel;
    double p00;
    double p01;
    double p11;
} dltdoa_kalman_axis_t;

typedef struct
{
    dltdoa_kalman_axis_t ax;
    dltdoa_kalman_axis_t ay;
    bool                 initialized;
    double               raw_hist_x[3];
    double               raw_hist_y[3];
    uint8_t              raw_hist_cnt;
    uint8_t              walk_hold;
} dltdoa_kalman_2d_t;

static void kalman_axis_init(dltdoa_kalman_axis_t *a, double pos)
{
    a->pos = pos;
    a->vel = 0.0;
    a->p00 = 0.25;
    a->p01 = 0.0;
    a->p11 = 0.25;
}

static void kalman_axis_predict(dltdoa_kalman_axis_t *a, double dt,
                                double sigma_accel, double sigma_pos,
                                double vel_damping, double min_p00)
{
    a->pos += a->vel * dt;
    a->vel *= vel_damping;

    double dt2   = dt * dt;
    double dt3   = dt2 * dt;
    double dt4   = dt2 * dt2;
    double q     = sigma_accel * sigma_accel;
    double q_pos = (sigma_pos * sigma_pos) * dt;

    double n00 = a->p00 + 2.0 * dt * a->p01 + dt2 * a->p11 + q * (dt4 * 0.25) + q_pos;
    double n01 = vel_damping * (a->p01 + dt * a->p11) + q * (dt3 * 0.5);
    double n11 = (vel_damping * vel_damping) * a->p11 + q * dt2;

    a->p00 = (n00 > min_p00) ? n00 : min_p00;
    a->p01 = n01;
    a->p11 = (n11 > 1e-5) ? n11 : 1e-5;
}

static void kalman_axis_update(dltdoa_kalman_axis_t *a, double z, double r_var, double max_speed)
{
    double s = a->p00 + r_var;
    if (s < 1e-6)
    {
        s = 1e-6;
    }
    double k0    = a->p00 / s;
    double k1    = a->p01 / s;
    double innov = z - a->pos;

    a->pos += k0 * innov;
    double v = a->vel + k1 * innov;
    if (v > max_speed)
    {
        v = max_speed;
    }
    else if (v < -max_speed)
    {
        v = -max_speed;
    }
    a->vel = v;

    double one_minus_k0 = 1.0 - k0;
    if (one_minus_k0 < 1e-6)
    {
        one_minus_k0 = 1e-6;
    }
    double new_p00 = one_minus_k0 * a->p00;
    double new_p01 = one_minus_k0 * a->p01;
    double new_p11 = a->p11 - k1 * a->p01;

    a->p00 = new_p00;
    a->p01 = new_p01;
    a->p11 = (new_p11 > 1e-6) ? new_p11 : 1e-6;
}

static void kalman_2d_reset(dltdoa_kalman_2d_t *kf)
{
    memset(kf, 0, sizeof(*kf));
}

static void kalman_2d_update(dltdoa_kalman_2d_t *kf,
                             double meas_x, double meas_y,
                             double rms_m, uint8_t anchor_count,
                             double dt_s, bool is_stationary,
                             double *out_x, double *out_y)
{
    if (!kf->initialized || dt_s > 2.5)
    {
        kalman_axis_init(&kf->ax, meas_x);
        kalman_axis_init(&kf->ay, meas_y);
        kf->initialized   = true;
        kf->raw_hist_x[0] = meas_x;
        kf->raw_hist_y[0] = meas_y;
        kf->raw_hist_cnt  = 1U;
        kf->walk_hold     = 0U;
        *out_x = meas_x;
        *out_y = meas_y;
        return;
    }

    double dt = dt_s;
    if (dt < 0.05)
    {
        dt = 0.05;
    }
    else if (dt > 1.0)
    {
        dt = 1.0;
    }

    /* Push raw point into 3-sample trajectory ring buffer */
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

    /* Trajectory-coherent walking detector (matched 1:1 with iOS & Android):
     * Distinguishes real forward walking or settled relocation from erratic multipath bounces. */
    double prev_x = kf->ax.pos;
    double prev_y = kf->ay.pos;
    if (kf->raw_hist_cnt == 3U)
    {
        double step01   = hypot(kf->raw_hist_x[1] - kf->raw_hist_x[0], kf->raw_hist_y[1] - kf->raw_hist_y[0]);
        double step12   = hypot(kf->raw_hist_x[2] - kf->raw_hist_x[1], kf->raw_hist_y[2] - kf->raw_hist_y[1]);
        double net_span = hypot(kf->raw_hist_x[2] - kf->raw_hist_x[0], kf->raw_hist_y[2] - kf->raw_hist_y[0]);
        double d1       = hypot(kf->raw_hist_x[1] - prev_x, kf->raw_hist_y[1] - prev_y);
        double d2       = hypot(kf->raw_hist_x[2] - prev_x, kf->raw_hist_y[2] - prev_y);
        bool prog_walk  = (step01 <= 1.55) && (step12 <= 1.55) &&
                          (net_span >= 0.52) && (net_span >= 0.65 * (step01 + step12)) && (d2 >= 0.45);
        bool settled    = (step01 <= 0.90) && (step12 <= 0.90) && (d1 >= 0.85) && (d2 >= 0.85);
        if (prog_walk || settled)
        {
            kf->walk_hold = 3U;
        }
        else if (kf->walk_hold > 0U)
        {
            kf->walk_hold--;
        }
    }
    bool is_coherent_walk = (kf->walk_hold > 0U);
    bool eff_stat         = is_stationary && !is_coherent_walk;

    /* 1. Calm, jitter-free process noise Q; opens smoothly only on coherent walking */
    double sigma_a     = eff_stat ? 0.008 : 0.38;
    double sigma_pos   = eff_stat ? 0.01  : 0.16;
    double min_p00     = eff_stat ? 0.012 : 0.025;
    double vel_damping = eff_stat ? 0.08  : 0.55;
    double max_speed   = eff_stat ? 0.20  : 1.50;
    double max_slew    = eff_stat ? 0.35  : 1.65;

    kalman_axis_predict(&kf->ax, dt, sigma_a, sigma_pos, vel_damping, min_p00);
    kalman_axis_predict(&kf->ay, dt, sigma_a, sigma_pos, vel_damping, min_p00);

    if (is_coherent_walk)
    {
        if (kf->ax.p00 < 0.16) kf->ax.p00 = 0.16;
        if (kf->ay.p00 < 0.16) kf->ay.p00 = 0.16;
        max_slew = 2.45;
    }

    /* 2. Strong jitter & spike suppression on 1-2 frame jumps; unpenalized catch-up on coherent walk */
    double sigma_base = (anchor_count >= 4U) ? 0.38 : 0.68;
    double excess_rms = (anchor_count >= 4U)
                            ? ((rms_m > 0.25) ? (rms_m - 0.25) : 0.0)
                            : ((rms_m > 0.08) ? (rms_m - 0.08) : 0.0);
    double sigma_meas = sigma_base + 0.85 * excess_rms;
    if (sigma_meas < sigma_base)
    {
        sigma_meas = sigma_base;
    }
    else if (sigma_meas > 1.8)
    {
        sigma_meas = 1.8;
    }
    double r_base = sigma_meas * sigma_meas * (eff_stat ? 5.0 : 1.0);

    double dx        = meas_x - kf->ax.pos;
    double dy        = meas_y - kf->ay.pos;
    double jump_dist = hypot(dx, dy);
    double sx        = kf->ax.p00 + r_base;
    double sy        = kf->ay.p00 + r_base;
    double nis_2d    = (dx * dx) / ((sx > 1e-6) ? sx : 1e-6)
                     + (dy * dy) / ((sy > 1e-6) ? sy : 1e-6);

    double r_eff;
    if (is_coherent_walk)
    {
        r_eff = r_base;
    }
    else if (eff_stat && jump_dist > 0.95)
    {
        r_eff = r_base * 25.0;
    }
    else if (nis_2d > 9.0)
    {
        r_eff = r_base * 8.5;
    }
    else
    {
        r_eff = r_base;
    }

    kalman_axis_update(&kf->ax, meas_x, r_eff, max_speed);
    kalman_axis_update(&kf->ay, meas_y, r_eff, max_speed);

    /* Slew-rate limit + stationary deadband */
    double step_x    = kf->ax.pos - prev_x;
    double step_y    = kf->ay.pos - prev_y;
    double step_dist = hypot(step_x, step_y);
    double max_step  = max_slew * dt;
    if (eff_stat && step_dist < 0.04)
    {
        kf->ax.pos = prev_x;
        kf->ay.pos = prev_y;
        kf->ax.vel = 0.0;
        kf->ay.vel = 0.0;
    }
    else if (step_dist > max_step && step_dist > 1e-6)
    {
        double sc  = max_step / step_dist;
        kf->ax.pos = prev_x + step_x * sc;
        kf->ay.pos = prev_y + step_y * sc;
        kf->ax.vel = (step_x * sc) / dt;
        kf->ay.vel = (step_y * sc) / dt;
    }

    *out_x = kf->ax.pos;
    *out_y = kf->ay.pos;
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

static dltdoa_anchor_cache_t s_anchor_cache[DLTDOA_MAX_ANCHORS];
static dltdoa_round_buf_t    s_round;
static dltdoa_fix_t          s_last_fix;
static dltdoa_sched_state_e  s_sched_state = DLTDOA_STATE_ACQUIRE;

static double                s_cfo_scale = 1.0;
static bool                  s_has_cfo = false;
static dltdoa_kalman_2d_t    s_kalman;
static TickType_t            s_last_fix_tick = 0;

/* LIS2DE12 HPF IMU ZUPT state (20 mg catches 2-axis 22 mg & 3-axis 27 mg smooth handheld walk,
 * while 0..16 mg stationary noise stays ZUPT; 900 ms holdoff bridges smooth footsteps) */
#define DLTDOA_IMU_MOVE_THS_MG   20
#define DLTDOA_IMU_ZUPT_HOLD_MS  900U
static bool                  s_imu_available = false;
static TickType_t            s_last_motion_tick = 0;
static int16_t               s_last_acc_mg = 0;

static TickType_t            s_last_poll_tick = 0;
static TickType_t            s_last_ble_tx_tick = 0;
static uint8_t               s_miss_count = 0;
static uint8_t               s_ble_seq = 0;
static uint8_t               s_ble_tx_cnt = 0;
static uint8_t               s_ble_anchor_rr = 0;
static uint32_t              s_rx_good_total = 0;
static uint32_t              s_rx_err_total = 0;
static uint32_t              s_fix_total = 0;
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
    int16_t acc_mg = 0;
    bool latched = false;
    if (lis2_poll_motion_mg(&acc_mg, &latched))
    {
        s_last_acc_mg = acc_mg;
        if (latched || acc_mg >= DLTDOA_IMU_MOVE_THS_MG)
        {
            s_last_motion_tick = now;
        }
    }

    return ((now - s_last_motion_tick) >= pdMS_TO_TICKS(DLTDOA_IMU_ZUPT_HOLD_MS));
}

static void anchor_cache_update(uint16_t mac, int32_t x_mm, int32_t y_mm, int32_t z_mm)
{
    int free_idx = -1;
    for (uint8_t i = 0; i < DLTDOA_MAX_ANCHORS; i++)
    {
        if (s_anchor_cache[i].known && s_anchor_cache[i].mac == mac)
        {
            s_anchor_cache[i].x_m = (double)x_mm * 0.001;
            s_anchor_cache[i].y_m = (double)y_mm * 0.001;
            s_anchor_cache[i].z_m = (double)z_mm * 0.001;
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
        DLTDOA_LOG("[DLTDOA] ANCHOR 0x%04X loc=(%ld,%ld,%ld)mm\r\n",
                   mac, (long)x_mm, (long)y_mm, (long)z_mm);
    }
}

static bool anchor_cache_lookup(uint16_t mac, double *x_m, double *y_m, double *z_m)
{
    for (uint8_t i = 0; i < DLTDOA_MAX_ANCHORS; i++)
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
    dwt_configure(&s_dltdoa_uwb_cfg);
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);
    dwt_configureframefilter(DWT_FF_DISABLE, 0);
    dwt_setpreambledetecttimeout(0);
    dwt_setrxtimeout(0);
    dwt_writesysstatuslo(SYS_STATUS_ALL_RX_GOOD | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
}

/**
 * Guarantee DW3000/QM33110 is awake and responsive; if wakeup pin fails after deep sleep
 * or SPI reads 0xFFFFFFFF, perform a hard DWIC reset and re-initialize radio + sleep config.
 */
static bool dltdoa_uwb_recover(const char *reason)
{
    if (vota_uwb_ensure_awake())
    {
        dltdoa_radio_apply_cfg();
        return true;
    }
    DLTDOA_LOG("[DLTDOA] UWB_RECOVER (%s): hard reset_DWIC()...\r\n", reason);
    reset_DWIC();
    (void)dwt_initialise(DWT_DW_INIT);
    if (vota_uwb_ensure_awake())
    {
        dwt_configuresleep(DWT_CONFIG, DWT_PRES_SLEEP | DWT_WAKE_WUP | DWT_WAKE_CSN | DWT_SLP_EN);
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
    if (nlos_gap > 12.0) nlos_gap = 12.0;
    m->eff_rssi_dbm = rssi_dbm - 0.85 * nlos_gap;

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
    uint8_t idxs[DLTDOA_MAX_ANCHORS];
    for (uint8_t i = 0; i < DLTDOA_MAX_ANCHORS; i++)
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

    /* 5-event burst @ 22ms (~110ms total) finishes well before DW3000 wakes for next 250ms block */
    advertising_send_burst(&beacon_frame_send, 5U, 22U);
}

static void ble_broadcast_fix(const dltdoa_fix_t *fix)
{
#if DLTDOA_BLE_TX_ENABLE
    TickType_t now = xTaskGetTickCount();
    if ((now - s_last_ble_tx_tick) < pdMS_TO_TICKS(DLTDOA_BLE_TX_INTERVAL_MS))
    {
        return;
    }
    s_last_ble_tx_tick = now;

    /* Prioritize 4 Hz position stream: send anchor coord only once every 32 fixes (~8s) after initial 8 fixes */
    s_ble_tx_cnt++;
    if (s_ble_tx_cnt > 8U && (s_ble_tx_cnt % 32U) == 0U)
    {
        ble_broadcast_anchor_next();
        return;
    }

    int32_t x_cm = (int32_t)lround(fix->x_m * 100.0);
    int32_t y_cm = (int32_t)lround(fix->y_m * 100.0);
    if (x_cm > 32767) x_cm = 32767;
    if (x_cm < -32768) x_cm = -32768;
    if (y_cm > 32767) y_cm = 32767;
    if (y_cm < -32768) y_cm = -32768;

    uint32_t rms_dm = (uint32_t)lround(fix->rms_m * 10.0);
    if (rms_dm > 15U) rms_dm = 15U;

    beacon_frame_send.company_identifier = 0x0059U;
    beacon_frame_send.device_type        = 0x02U;
    beacon_frame_send.adv_data_length    = 0x15U;
    memcpy(beacon_frame_send.beacon_key, BEACON_KEY, sizeof(beacon_frame_send.beacon_key));
    memcpy(beacon_frame_send.id_src, ID_MAC_FRAME, sizeof(beacon_frame_send.id_src));

    /* Pack (x_cm LE, y_cm LE, seq) into id_des[5] */
    int16_t sx = (int16_t)x_cm;
    int16_t sy = (int16_t)y_cm;
    beacon_frame_send.id_des[0] = (uint8_t)(sx & 0xFF);
    beacon_frame_send.id_des[1] = (uint8_t)((sx >> 8) & 0xFF);
    beacon_frame_send.id_des[2] = (uint8_t)(sy & 0xFF);
    beacon_frame_send.id_des[3] = (uint8_t)((sy >> 8) & 0xFF);
    beacon_frame_send.id_des[4] = s_ble_seq++;

    beacon_frame_send.major.cmd_id   = DLTDOA_BLE_CMD_ID_POS;
    beacon_frame_send.major.cmd_pos  = (uint8_t)(((fix->anchor_count & 0x0FU) << 4) | (rms_dm & 0x0FU));
    beacon_frame_send.minor.high_byte = (uint8_t)((fix->block_idx >> 8) & 0xFFU);
    beacon_frame_send.minor.low_byte  = (uint8_t)(fix->block_idx & 0xFFU);
    beacon_frame_send.measured_rssi  = -60;

    /* 5-event burst @ 22ms (~110ms total) finishes well inside sleep window before DW3000 wake */
    advertising_send_burst(&beacon_frame_send, 5U, 22U);
#else
    (void)fix;
#endif
}

typedef struct
{
    bool     valid;
    double   x_m;
    double   y_m;
    double   rms_m;
    double   mean_rssi_dbm;
    double   outside_dist_m;
    bool     wall_clamped;
    uint8_t  anchor_count;
    uint16_t block_idx;
    uint8_t  round_idx;
    bool     has_final;
} dltdoa_cand_fix_t;

#define DLTDOA_MAX_ZONE_SLOTS  4U
#define DLTDOA_MAX_PAIR_FILTS  24U

typedef struct
{
    bool       used;
    uint16_t   ref_mac;
    uint16_t   obs_mac;
    double     win[3];
    uint8_t    win_cnt;
    double     ema;
    bool       has_ema;
    TickType_t last_tick;
} dltdoa_pair_filt_entry_t;

static dltdoa_cand_fix_t         s_block_best;
static dltdoa_cand_fix_t         s_blk_cands[DLTDOA_MAX_ZONE_SLOTS];
static uint8_t                   s_locked_zone_rr   = 0xFFU;
static uint8_t                   s_zone_chal_rr     = 0xFFU;
static uint8_t                   s_zone_chal_streak = 0U;
static uint8_t                   s_cfo_rej_cnt      = 0U;
static double                    s_cfo_win[5];
static uint8_t                   s_cfo_win_cnt      = 0U;
static uint8_t                   s_cfo_win_idx      = 0U;
static dltdoa_pair_filt_entry_t  s_pair_filts[DLTDOA_MAX_PAIR_FILTS];
static dltdoa_pair_eq_t          s_blk_pairs[DLTDOA_MAX_BLK_PAIRS];
static uint8_t                   s_blk_pair_cnt     = 0U;
static uint8_t                   s_blk_round_mask   = 0U;
static uint16_t                  s_blk_uniq_macs[12];
static double                    s_blk_uniq_x[12];
static double                    s_blk_uniq_y[12];
static double                    s_blk_uniq_rssi[12];
static uint8_t                   s_blk_uniq_cnt     = 0U;
static uint16_t                  s_blk_last_idx     = 0U;
static uint8_t                   s_blk_dom_rr       = 0U;
static bool                      s_blk_any_final    = false;
static double                    s_blk_rssi_prior_x = 0.0;
static double                    s_blk_rssi_prior_y = 0.0;
static bool                      s_blk_has_rssi_pr  = false;

static void tdoa_pair_filter_reset(void)
{
    memset(s_pair_filts, 0, sizeof(s_pair_filts));
}

static double tdoa_pair_filter_apply(uint16_t ref_mac, uint16_t obs_mac,
                                     double raw_dd_m, double baseline_m)
{
    double max_phys = (baseline_m > 0.25) ? baseline_m : 0.25;
    double limit    = (max_phys * 0.98 > 0.20) ? (max_phys * 0.98) : 0.20;
    double clamped  = clamp_d(raw_dd_m, -limit, limit);

    TickType_t now = xTaskGetTickCount();
    int slot = -1;
    int oldest_slot = 0;
    TickType_t oldest_age = 0;

    for (uint8_t i = 0; i < DLTDOA_MAX_PAIR_FILTS; i++)
    {
        if (s_pair_filts[i].used &&
            s_pair_filts[i].ref_mac == ref_mac &&
            s_pair_filts[i].obs_mac == obs_mac)
        {
            slot = (int)i;
            break;
        }
        if (!s_pair_filts[i].used)
        {
            if (slot < 0) slot = -(int)i - 1;
        }
        else
        {
            TickType_t age = now - s_pair_filts[i].last_tick;
            if (age >= oldest_age)
            {
                oldest_age  = age;
                oldest_slot = (int)i;
            }
        }
    }

    dltdoa_pair_filt_entry_t *e;
    if (slot >= 0)
    {
        e = &s_pair_filts[slot];
        if ((now - e->last_tick) > pdMS_TO_TICKS(2000U))
        {
            e->win_cnt = 0U;
            e->has_ema = false;
        }
    }
    else
    {
        int alloc = (slot < 0) ? (-slot - 1) : oldest_slot;
        e = &s_pair_filts[alloc];
        memset(e, 0, sizeof(*e));
        e->used    = true;
        e->ref_mac = ref_mac;
        e->obs_mac = obs_mac;
    }

    /* Do not let severe physical triangle-inequality spikes enter the 3-sample median window */
    if (fabs(raw_dd_m) > (max_phys * 1.03 + 0.35))
    {
        return e->has_ema ? (0.80 * e->ema + 0.20 * clamped) : clamped;
    }

    e->last_tick = now;
    if (e->win_cnt < 3U)
    {
        e->win[e->win_cnt++] = clamped;
    }
    else
    {
        e->win[0] = e->win[1];
        e->win[1] = e->win[2];
        e->win[2] = clamped;
    }

    double med = e->win[0];
    if (e->win_cnt == 2U)
    {
        med = 0.5 * (e->win[0] + e->win[1]);
    }
    else if (e->win_cnt == 3U)
    {
        double a = e->win[0], b = e->win[1], c = e->win[2];
        if (a > b) { double t = a; a = b; b = t; }
        if (b > c) { double t = b; b = c; c = t; }
        if (a > b) { double t = a; a = b; b = t; }
        med = b;
    }

    if (e->has_ema)
    {
        e->ema = e->ema + 0.50 * (med - e->ema);
    }
    else
    {
        e->ema     = med;
        e->has_ema = true;
    }
    return e->ema;
}

static double cfo_window_median(void)
{
    double tmp[5];
    uint8_t n = s_cfo_win_cnt;
    for (uint8_t i = 0; i < n; i++) tmp[i] = s_cfo_win[i];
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
    if (s_blk_uniq_cnt < 12U)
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

    /* Update active-PLL CFO scale from Poll + Final DS-TWR pair via 5-sample median + +/-2.5 ppm gate */
    if (s_round.has_final)
    {
        int64_t d_rx = diff_ts40(s_round.final_rx_ticks, s_round.poll_rx_ticks);
        int64_t d_tx = (int64_t)(s_round.final_tx_ticks - s_round.poll_tx_ticks);
        if (d_rx > 100000LL && d_tx > 100000LL)
        {
            double ratio = (double)d_tx / (double)d_rx;
            if (fabs(ratio - 1.0) < 150e-6)
            {
                s_cfo_win[s_cfo_win_idx] = ratio;
                s_cfo_win_idx = (uint8_t)((s_cfo_win_idx + 1U) % 5U);
                if (s_cfo_win_cnt < 5U) s_cfo_win_cnt++;
                double med = cfo_window_median();

                if (!s_has_cfo)
                {
                    s_cfo_scale   = med;
                    s_has_cfo     = true;
                    s_cfo_rej_cnt = 0U;
                }
                else if (fabs(med - s_cfo_scale) < 2.5e-6 || s_cfo_rej_cnt >= 6U)
                {
                    s_cfo_scale   = 0.90 * s_cfo_scale + 0.10 * med;
                    s_cfo_rej_cnt = 0U;
                }
                else
                {
                    s_cfo_rej_cnt++;
                }
            }
        }
    }

    /* Collect within-round (poll_r, resp_i) pairs (even for 2-anchor partial Rounds!)
     * so Multi-Round Block Fusion can combine Rounds 0/1/2 across the building */
    if (s_has_cfo && s_round.count >= 2U && s_round.meas[0].valid && s_round.meas[0].has_coord)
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
            double raw_dd = (((double)drx * s_cfo_scale) - (double)dtx) * DLTDOA_METERS_PER_TICK;
            if (fabs(raw_dd) > (base * 1.04 + 0.45)) continue;

            double lim = base * 0.98;
            if (lim < 0.20) lim = 0.20;
            if (raw_dd > lim)       raw_dd = lim;
            else if (raw_dd < -lim) raw_dd = -lim;

            dltdoa_pair_eq_t *eq = &s_blk_pairs[s_blk_pair_cnt++];
            eq->ref_x     = ref->x_m;
            eq->ref_y     = ref->y_m;
            eq->ref_z     = ref->z_m;
            eq->obs_x     = s_round.meas[i].x_m;
            eq->obs_y     = s_round.meas[i].y_m;
            eq->obs_z     = s_round.meas[i].z_m;
            eq->dd_m      = raw_dd;
            eq->ref_mac   = ref->mac;
            eq->obs_mac   = s_round.meas[i].mac;
            eq->round_idx = s_round.round_idx;

            blk_add_uniq_anchor(ref->mac, ref->x_m, ref->y_m, meas_eff_rssi(ref, -85.0));
            blk_add_uniq_anchor(s_round.meas[i].mac, s_round.meas[i].x_m, s_round.meas[i].y_m,
                                meas_eff_rssi(&s_round.meas[i], -85.0));
            added_in_rr++;
        }
        if (added_in_rr > 0U && s_round.round_idx < 8U)
        {
            s_blk_round_mask |= (uint8_t)(1U << s_round.round_idx);
            s_blk_dom_rr = s_round.round_idx;
        }
    }

    /* Need >= 3 anchors and CFO calibrated for a standalone single-round solve */
    if (s_round.count < 3U || !s_has_cfo)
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
                dd_cm = (int32_t)lround((((double)drx * s_cfo_scale) - (double)dtx) * DLTDOA_METERS_PER_TICK * 100.0);
            }
            DLTDOA_LOG(" | %04X(%ld,%ld)dd=%ldcm",
                       s_round.meas[i].mac,
                       (long)lround(s_round.meas[i].x_m * 100.0),
                       (long)lround(s_round.meas[i].y_m * 100.0),
                       (long)dd_cm);
        }
        DLTDOA_LOG("\r\n");
    }

    /* Use block-wide RSSI-weighted anchor centroid + Kalman state (matched 1:1 with iOS/Android) */
    double guess_x = s_kalman.initialized ? s_kalman.ax.pos : 0.0;
    double guess_y = s_kalman.initialized ? s_kalman.ay.pos : 0.0;

    double x_m = 0.0, y_m = 0.0, rms_m = 0.0;
    uint8_t used_anc = s_round.count;
    if (solve_tdoa_2d_ex(s_round.meas, s_round.count, s_cfo_scale, DLTDOA_TAG_Z_M,
                         s_blk_rssi_prior_x, s_blk_rssi_prior_y, s_blk_has_rssi_pr,
                         guess_x, guess_y, s_kalman.initialized,
                         tdoa_pair_filter_apply,
                         &x_m, &y_m, &rms_m, &used_anc))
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
        dst->mean_rssi_dbm  = mean_rssi;
        dst->outside_dist_m = out_d;
        dst->wall_clamped   = w_clamp;
        dst->anchor_count   = used_anc;
        dst->block_idx      = s_round.block_idx;
        dst->round_idx      = s_round.round_idx;
        dst->has_final      = s_round.has_final;
        s_block_best.valid  = true; /* Signals at least 1 single-Zone candidate exists */
    }
}

static void round_finish_and_solve(void)
{
    round_evaluate_candidate();

    /* Select winning single-Zone candidate via dB quality score + Zone handoff hysteresis
     * (matched 1:1 with iOS DLTDOAManager.swift flushPendingBlock & Android) */
    int top_slot = -1;
    double top_score = -1e9;
    for (uint8_t r = 0; r < DLTDOA_MAX_ZONE_SLOTS; r++)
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

        if (s_locked_zone_rr < DLTDOA_MAX_ZONE_SLOTS &&
            top->round_idx != s_locked_zone_rr &&
            s_blk_cands[s_locked_zone_rr].valid)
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
            uint8_t req_streak = (lead >= 4.5) ? 2U : 3U;
            if (lead >= 9.0 || s_zone_chal_streak >= req_streak)
            {
                chosen             = top;
                s_locked_zone_rr   = top->round_idx;
                s_zone_chal_rr     = 0xFFU;
                s_zone_chal_streak = 0U;
            }
            else
            {
                chosen = locked_c;
            }
        }
        else
        {
            s_locked_zone_rr   = top->round_idx;
            s_zone_chal_rr     = 0xFFU;
            s_zone_chal_streak = 0U;
        }

        s_block_best = *chosen;
    }
    else
    {
        s_block_best.valid = false;
    }

    /* Use Multi-Round Block Fusion strictly as fallback when NO single Zone solved >= 3 anchors
     * so anchor subsets never ping-pong between single-Zone and multi-Round fixes! */
    uint8_t n_rounds_mask = 0U;
    for (uint8_t b = 0; b < 8U; b++)
    {
        if (s_blk_round_mask & (1U << b)) n_rounds_mask++;
    }
    if (!s_block_best.valid && n_rounds_mask >= 2U && s_blk_pair_cnt >= 3U && s_blk_uniq_cnt >= 4U)
    {
        double ucx = 0.0, ucy = 0.0;
        for (uint8_t i = 0; i < s_blk_uniq_cnt; i++)
        {
            ucx += s_blk_uniq_x[i];
            ucy += s_blk_uniq_y[i];
        }
        ucx /= (double)s_blk_uniq_cnt;
        ucy /= (double)s_blk_uniq_cnt;

        double ref_x = s_blk_has_rssi_pr ? s_blk_rssi_prior_x : ucx;
        double ref_y = s_blk_has_rssi_pr ? s_blk_rssi_prior_y : ucy;
        double pr_x  = s_kalman.initialized ? (0.35 * s_kalman.ax.pos + 0.65 * ref_x) : ref_x;
        double pr_y  = s_kalman.initialized ? (0.35 * s_kalman.ay.pos + 0.65 * ref_y) : ref_y;
        double jx = 0.0, jy = 0.0, jrms = 0.0;
        if (solve_tdoa_multi_round_2d(s_blk_pairs, s_blk_pair_cnt, DLTDOA_TAG_Z_M,
                                      ref_x, ref_y, pr_x, pr_y, &jx, &jy, &jrms))
        {
            s_block_best.valid          = true;
            s_block_best.x_m            = jx;
            s_block_best.y_m            = jy;
            s_block_best.rms_m          = jrms;
            s_block_best.mean_rssi_dbm  = -85.0;
            s_block_best.outside_dist_m = 0.0;
            s_block_best.wall_clamped   = anc_is_wall_clamped(jx, jy);
            s_block_best.anchor_count   = s_blk_uniq_cnt;
            s_block_best.block_idx      = s_blk_last_idx;
            s_block_best.round_idx      = s_blk_dom_rr;
            s_block_best.has_final      = s_blk_any_final;
        }
    }

    if (!s_block_best.valid)
    {
        return;
    }

    TickType_t now_tick = xTaskGetTickCount();
    double dt_s = s_kalman.initialized
                      ? ((double)(now_tick - s_last_fix_tick) * (double)portTICK_PERIOD_MS * 0.001)
                      : 0.25;
    s_last_fix_tick = now_tick;

    bool is_stationary = dltdoa_imu_poll_stationary();
    double filt_x = s_block_best.x_m;
    double filt_y = s_block_best.y_m;
    kalman_2d_update(&s_kalman, s_block_best.x_m, s_block_best.y_m,
                     s_block_best.rms_m, s_block_best.anchor_count,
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

    int32_t x_cm    = (int32_t)lround(filt_x * 100.0);
    int32_t y_cm    = (int32_t)lround(filt_y * 100.0);
    int32_t rms_cm  = (int32_t)lround(s_block_best.rms_m * 100.0);
    int32_t rssi_i  = (int32_t)lround(s_block_best.mean_rssi_dbm);
    int32_t cfo_x10 = (int32_t)lround(s_last_fix.cfo_ppm * 10.0);
    const char *imu_str = !s_imu_available ? "OFF" : (is_stationary ? "ZUPT" : "MOVE");

    DLTDOA_LOG("[DLTDOA] FIX #%lu blk=%u Z%u anc=%u fin=%u XY=(%ld,%ld)cm rms=%ldcm rssi=%lddBm cfo=%ld.%ldppm imu=%s(%dmg)\r\n",
               (unsigned long)s_fix_total, s_block_best.block_idx,
               (unsigned)(s_block_best.round_idx + 1U), s_block_best.anchor_count,
               (unsigned)s_block_best.has_final,
               (long)x_cm, (long)y_cm, (long)rms_cm, (long)rssi_i,
               (long)(cfo_x10 / 10), (long)(labs(cfo_x10) % 10),
               imu_str, (int)s_last_acc_mg);

    ble_broadcast_fix(&s_last_fix);
    if ((now_tick - s_led_last_hb_tick) >= pdMS_TO_TICKS(1000U))
    {
        s_led_last_hb_tick     = now_tick;
        s_led_pending_pulse_ms = 40U;
    }
    block_best_reset();
}

/* Exclude DWT_INT_CPERR_BIT_MASK so unsynced SP1 STS does NOT abort PSDU reception */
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
 * so Round 0 (0..10ms), Round 1 (20..30ms), and Round 2 (40..50ms) NEVER drop packets.
 * Place psdu[144] first so every entry is 8-byte aligned for nRF52833 SPIM3 EasyDMA. */
#define DLTDOA_CAP_MAX_FRAMES  16U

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

static bool poll_rx_window_ms(uint32_t window_ms, bool is_acquire)
{
    TickType_t deadline      = xTaskGetTickCount() + pdMS_TO_TICKS(window_ms);
    TickType_t first_rx_tick = 0;
    s_cap_count      = 0;
    s_got_block_poll = false;

    dwt_writesysstatuslo(SYS_STATUS_ALL_RX_GOOD | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
    dwt_rxenable(DWT_START_RX_IMMEDIATE);

    while ((int32_t)(deadline - xTaskGetTickCount()) > 0)
    {
        uint32_t status = dwt_readsysstatuslo();
        if (status == 0xFFFFFFFFU)
        {
            /* SPI floating (DW3000 still asleep or brownout) -> break immediately for recovery */
            dltdoa_uwb_recover("spi_ff");
            break;
        }
        if (status & DWT_INT_RXFCG_BIT_MASK)
        {
            TickType_t rx_tick = xTaskGetTickCount();
            uint8_t rng_bit = 0;
            uint16_t flen = dwt_getframelength(&rng_bit);
            uint8_t ts_raw[5] = {0};
            dwt_readrxtimestamp_ipatov(ts_raw);
            uint64_t rx_ts = rd_u40_le(ts_raw);

            uint16_t payload_len = (flen > 2U) ? (uint16_t)(flen - 2U) : 0U;
            if (payload_len > 0U && payload_len <= DLTDOA_RX_BUF_SIZE &&
                s_cap_count < DLTDOA_CAP_MAX_FRAMES)
            {
                dltdoa_raw_frame_t *f = &s_cap_frames[s_cap_count];
                dwt_readrxdata(f->psdu, payload_len, 0);
                f->rx_ts   = rx_ts;
                f->rx_tick = rx_tick;
                f->len     = payload_len;

                dwt_cirdiags_t cir_diag;
                if (dwt_readdiagnostics_acc(&cir_diag, DWT_ACC_IDX_IP_M) == DWT_SUCCESS)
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
                        /* Ensure ACQUIRE slice stays open long enough to hear all 3 Rounds (0..50 ms) */
                        TickType_t block_end = rx_tick + pdMS_TO_TICKS(56U);
                        if ((int32_t)(block_end - deadline) > 0)
                        {
                            deadline = block_end;
                        }
                    }
                    else
                    {
                        /* In TRACK mode, cap RX end at first_rx + 56 ms (all 3 Rounds 0..48 ms done)
                         * so we immediately decrypt + broadcast BLE instead of idling +25 ms */
                        TickType_t fast_end = rx_tick + pdMS_TO_TICKS(56U);
                        if ((int32_t)(deadline - fast_end) > 0)
                        {
                            deadline = fast_end;
                        }
                    }
                }
            }
            (void)first_rx_tick;

            /* Immediately re-arm RX (< 150 us turnaround) for next 2 ms slot — zero AES in RX loop */
            dwt_writesysstatuslo(SYS_STATUS_ALL_RX_GOOD | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
            dwt_rxenable(DWT_START_RX_IMMEDIATE);

            if (s_cap_count >= 15U)
            {
                /* Captured full 3 Rounds x 5 frames (Poll + 3 Resp + Final) */
                break;
            }
        }
        else if (status & DLTDOA_RX_FATAL_ERR_MASK)
        {
            s_rx_err_total++;
            dwt_writesysstatuslo(SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
        }
        else
        {
            dltdoa_feed_all_wdt();
            taskYIELD();
        }
    }

    dwt_forcetrxoff();

    /* Offline fast AES-CCM* decrypt, block-wide RSSI prior, & per-Round TDoA candidate evaluation */
    bool       got_any_dtm        = false;
    bool       got_poll_tick      = false;
    uint8_t    dec_cnt            = 0;
    TickType_t fallback_poll_tick = 0;

    static dltdoa_dtm_t dec_dtms[DLTDOA_CAP_MAX_FRAMES];
    static TickType_t   dec_ticks[DLTDOA_CAP_MAX_FRAMES];

    /* Pass 1: Decrypt all captured frames and compute block-wide RSSI-weighted anchor centroid
     * BEFORE solving Round 0/1/2 (exact match with iOS DLTDOAManager.swift rssiPrior2D!) */
    static uint16_t pr_macs[12];
    static double   pr_x[12], pr_y[12], pr_rssi[12];
    uint8_t  pr_cnt = 0U;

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

            double ax = 0.0, ay = 0.0, az = 0.0;
            bool has_xy = false;
            if (dtm.has_location)
            {
                ax = (double)dtm.x_mm * 0.001;
                ay = (double)dtm.y_mm * 0.001;
                has_xy = true;
            }
            else if (anchor_cache_lookup(dtm.src_mac, &ax, &ay, &az))
            {
                has_xy = true;
            }

            if (has_xy && isfinite(dtm.rssi_dbm) && dtm.rssi_dbm < -10.0 && dtm.rssi_dbm > -125.0)
            {
                double fp = (isfinite(dtm.fp_dbm) && dtm.fp_dbm < -10.0 && dtm.fp_dbm > -130.0)
                                ? dtm.fp_dbm : dtm.rssi_dbm;
                double gap = clamp_d((dtm.rssi_dbm - fp) - 6.0, 0.0, 12.0);
                double eff_r = dtm.rssi_dbm - 0.85 * gap;

                bool found = false;
                for (uint8_t k = 0; k < pr_cnt; k++)
                {
                    if (pr_macs[k] == dtm.src_mac)
                    {
                        if (eff_r > pr_rssi[k]) { pr_rssi[k] = eff_r; pr_x[k] = ax; pr_y[k] = ay; }
                        found = true;
                        break;
                    }
                }
                if (!found && pr_cnt < 12U)
                {
                    pr_macs[pr_cnt] = dtm.src_mac;
                    pr_x[pr_cnt]    = ax;
                    pr_y[pr_cnt]    = ay;
                    pr_rssi[pr_cnt] = eff_r;
                    pr_cnt++;
                }
            }

            dec_dtms[dec_cnt]  = dtm;
            dec_ticks[dec_cnt] = f->rx_tick;
            dec_cnt++;
            got_any_dtm = true;
        }
        dltdoa_feed_all_wdt();
    }

    if (pr_cnt > 0U)
    {
        double w_sum = 0.0, wx = 0.0, wy = 0.0;
        for (uint8_t k = 0; k < pr_cnt; k++)
        {
            double w = pow(10.0, (pr_rssi[k] + 95.0) * 0.1);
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

    /* Pass 2: Feed decrypted DTMs into Round accumulator & evaluate each Zone candidate */
    for (uint8_t i = 0; i < dec_cnt; i++)
    {
        const dltdoa_dtm_t *dtm = &dec_dtms[i];
        TickType_t rx_tick      = dec_ticks[i];

        if (s_round.active && s_round.has_poll &&
            (s_round.block_idx != dtm->block_idx || s_round.round_idx != dtm->round_idx))
        {
            round_evaluate_candidate();
        }
        if (dtm->msg_type == DLTDOA_MSG_POLL)
        {
            uint32_t rr_off_ms = (uint32_t)dtm->round_idx * 20U;
            s_last_poll_tick = rx_tick - pdMS_TO_TICKS(rr_off_ms);
            got_poll_tick    = true;
            s_got_block_poll = true;
        }
        else if (!got_poll_tick)
        {
            uint32_t slot_in_rr = (dtm->slot_hint != 0xFFU) ? (uint32_t)(dtm->slot_hint % 10U) : 2U;
            uint32_t off_ms = (uint32_t)dtm->round_idx * 20U + slot_in_rr * 2U;
            fallback_poll_tick = rx_tick - pdMS_TO_TICKS(off_ms);
        }
        round_add_dtm(dtm);
        if (dtm->msg_type == DLTDOA_MSG_FINAL)
        {
            round_evaluate_candidate();
            round_reset();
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

static void sleep_with_wdt(uint32_t sleep_ms)
{
    uint32_t rem = sleep_ms;
    if (s_led_pending_pulse_ms > 0U && rem >= 10U)
    {
        uint32_t pulse = (rem > s_led_pending_pulse_ms) ? s_led_pending_pulse_ms : rem;
        s_led_pending_pulse_ms = 0U;
        LED1_OFF();
        LED2_ON();
        vTaskDelay(pdMS_TO_TICKS(pulse));
        LED2_OFF();
        dltdoa_feed_all_wdt();
        rem -= pulse;
    }
    while (rem > 0U)
    {
        uint32_t chunk = (rem > 200U) ? 200U : rem;
        vTaskDelay(pdMS_TO_TICKS(chunk));
        dltdoa_feed_all_wdt();
        rem -= chunk;
    }
}

void dltdoa_rx_init(void)
{
    memset(s_anchor_cache, 0, sizeof(s_anchor_cache));
    memset(&s_last_fix, 0, sizeof(s_last_fix));
    round_reset();
    block_best_reset();

    s_sched_state      = DLTDOA_STATE_ACQUIRE;
    s_cfo_scale        = 1.0;
    s_has_cfo          = false;
    s_cfo_rej_cnt      = 0U;
    s_cfo_win_cnt      = 0U;
    s_cfo_win_idx      = 0U;
    s_locked_zone_rr   = 0xFFU;
    s_zone_chal_rr     = 0xFFU;
    s_zone_chal_streak = 0U;
    tdoa_pair_filter_reset();
    kalman_2d_reset(&s_kalman);
    s_last_fix_tick    = 0;
    s_miss_count       = 0;
    s_dump_count       = 0;
    s_rx_good_total        = 0;
    s_rx_err_total         = 0;
    s_fix_total            = 0;
    s_led_last_hb_tick     = xTaskGetTickCount();
    s_led_pending_pulse_ms = 40U;
    LED1_OFF();
    LED2_OFF();

    /* Initialize LIS2DE12 HPF accelerometer for Kalman ZUPT (safe non-blocking fallback) */
    s_imu_available    = lis2_init_dltdoa();
    s_last_motion_tick = xTaskGetTickCount();
    s_last_acc_mg      = 0;

    /* Stop passive BLE scan so SoftDevice radio won't preempt 2 ms UWB slots */
    ble_scan_control(false);

    dltdoa_crypto_init(DLTDOA_SESSION_ID);

    if (!vota_uwb_ensure_awake())
    {
        DLTDOA_LOG("[DLTDOA] ERROR: QM33/DW3000 wakeup failed!\r\n");
        return;
    }

    dwt_configuresleep(DWT_CONFIG, DWT_PRES_SLEEP | DWT_WAKE_WUP | DWT_WAKE_CSN | DWT_SLP_EN);
    dltdoa_radio_apply_cfg();

    DLTDOA_LOG("[DLTDOA] INIT OK: Ch%u Code=%u SFD=%u SP1 SID=0x%08lX Skip=%u Sleep=%u BLE=%u IMU=%s Filter=Kalman2D+ZUPT\r\n",
               (unsigned)DLTDOA_CHANNEL, (unsigned)DLTDOA_PREAMBLE_CODE, (unsigned)DLTDOA_SFD_ID,
               (unsigned long)DLTDOA_SESSION_ID, (unsigned)DLTDOA_BLOCK_SKIP,
               (unsigned)DLTDOA_SLEEP_ENABLE, (unsigned)DLTDOA_BLE_TX_ENABLE,
               s_imu_available ? "LIS2DE12" : "NONE");
}

void dltdoa_rx_step(void)
{
    dltdoa_feed_all_wdt();
    (void)dltdoa_imu_poll_stationary();

    if (s_sched_state == DLTDOA_STATE_ACQUIRE)
    {
        static uint8_t s_acq_empty = 0;
        if (poll_rx_window_ms(DLTDOA_ACQUIRE_SLICE_MS, true))
        {
            s_acq_empty = 0;
            if (s_block_best.valid || s_round.has_poll || s_got_block_poll)
            {
                round_finish_and_solve();
                round_reset();
                block_best_reset();
                s_miss_count  = 0;
                s_sched_state = DLTDOA_STATE_TRACK;
                DLTDOA_LOG("[DLTDOA] SYNC LOCKED -> TRACK mode (period=%ums)\r\n",
                           (unsigned)((1U + DLTDOA_BLOCK_SKIP) * DLTDOA_BLOCK_DURATION_MS));
            }
        }
        else
        {
            s_acq_empty++;
            if (s_acq_empty >= 15U)
            {
                s_acq_empty = 0;
                dltdoa_uwb_recover("acquire_idle");
            }
            static TickType_t s_hb_tick = 0;
            TickType_t now = xTaskGetTickCount();
            if ((now - s_hb_tick) >= pdMS_TO_TICKS(2000U))
            {
                s_hb_tick = now;
                DLTDOA_LOG("[DLTDOA] ACQUIRE... rx_ok=%lu rx_err=%lu\r\n",
                           (unsigned long)s_rx_good_total, (unsigned long)s_rx_err_total);
                LED1_OFF();
                LED2_ON();
                vTaskDelay(pdMS_TO_TICKS(35U));
                LED2_OFF();
                dltdoa_feed_all_wdt();
            }
        }
        return;
    }

    /* --- Phase 2: Synchronized 250 ms Block TRACK Mode --- */
    uint32_t period_ms = (1U + DLTDOA_BLOCK_SKIP) * DLTDOA_BLOCK_DURATION_MS;
    TickType_t target_wake = s_last_poll_tick + pdMS_TO_TICKS(period_ms - DLTDOA_WAKE_MARGIN_MS);
    TickType_t now = xTaskGetTickCount();

    if ((int32_t)(target_wake - now) > (int32_t)pdMS_TO_TICKS(8U))
    {
        uint32_t sleep_ms = (uint32_t)((target_wake - now) * portTICK_PERIOD_MS);
        if (sleep_ms > period_ms)
        {
            sleep_ms = period_ms - DLTDOA_WAKE_MARGIN_MS;
        }
#if DLTDOA_SLEEP_ENABLE
        dwt_entersleep(DWT_DW_IDLE);
        sleep_with_wdt(sleep_ms);
        dltdoa_uwb_recover("post_sleep");
#else
        sleep_with_wdt(sleep_ms);
#endif
    }

    round_reset();
    block_best_reset();
    bool got = poll_rx_window_ms(DLTDOA_ACTIVE_WINDOW_MS + DLTDOA_WAKE_MARGIN_MS, false);

    if (got && (s_block_best.valid || s_round.has_poll || s_got_block_poll))
    {
        s_miss_count = 0;
        round_finish_and_solve();
    }
    else
    {
        s_miss_count++;
        /* Advance synthetic poll tick so next wake stays phase-aligned */
        s_last_poll_tick += pdMS_TO_TICKS(period_ms);
        TickType_t miss_now = xTaskGetTickCount();
        if ((miss_now - s_led_last_hb_tick) >= pdMS_TO_TICKS(2000U))
        {
            s_led_last_hb_tick     = miss_now;
            s_led_pending_pulse_ms = 35U;
        }
        if (s_miss_count >= DLTDOA_MISS_RESYNC_MAX)
        {
            DLTDOA_LOG("[DLTDOA] SYNC LOST (%u misses) -> ACQUIRE\r\n", s_miss_count);
            s_sched_state = DLTDOA_STATE_ACQUIRE;
            s_miss_count  = 0;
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
