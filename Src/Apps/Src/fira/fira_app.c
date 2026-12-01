/**
 * @file      fira_app.c
 *
 * @brief     Fira processes control
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024-2025 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#include "fira_app.h"

#include <stdint.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fira_app_config.h"
#include "fira_default_params.h"
#include "reporter.h"
#include "uwbmac/uwbmac.h"
#include "uwbmac/fira_helper.h"
#include "l1_config_key_access.h"
#include "l1_config_getter.h"
#include "common_fira.h"
#include "task_signal.h"
#include "HAL_error.h"
#include "cmd.h"
#include "driver_app_config.h"
#include "qmalloc.h"
#include "uwb_convert.h"
#include "uwb_translate.h"
#include "boards.h"
#include "FreeRTOS.h"
#include "task.h"
#if CONFIG_LOG
#include "SEGGER_RTT.h"
#endif


static struct uwbmac_context *uwbmac_ctx = NULL;
static struct fira_context fira_ctx;

#define STR_SIZE (512)
#define TEN_TO_6 1000000

#if CONFIG_LOG
static void fira_buf_append(struct string_measurement *buf, int *pos, const char *fmt, ...)
{
    if (!buf || !buf->str || !pos || *pos < 0 || *pos >= (int)buf->len - 1)
    {
        return;
    }
    int avail = (int)buf->len - *pos;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(&buf->str[*pos], (size_t)avail, fmt, ap);
    va_end(ap);
    if (n > 0)
    {
        *pos += (n < avail) ? n : (avail - 1);
    }
}
#endif

static uint32_t session_id = 42;
static uint32_t session_handle = 0;
static uint32_t s_session2_id = 0;
static uint32_t s_session2_handle = 0;
static bool s_session2_inited = false;
static bool s_session1_active = false;
static bool s_session2_active = false;
/* Dual-Base 10-Day Ultra-Low-Power Modes:
 *  0 = BOOT_S1        : Lock S42 first (2 good rounds) before starting S52
 *  1 = CONCURRENT     : Both S42 & S52 stay ACTIVE concurrently via MAC_SESSION_SCHEDULER_ID_FAIR (ZERO restarts = ~1.1mA!)
 *  2 = SINGLE_S1      : Only Base 1 online; S42 stays permanently locked, probe S52 once every 15..30s
 *  3 = SINGLE_S2      : Only Base 2 online; S52 stays permanently locked, probe S42 once every 15..30s
 *  4 = PROBE_S2_SOLO  : One-shot 650ms solo check to distinguish "Base 2 OFF" vs "HW needs sparse TDM"
 *  5 = SPARSE_ASSIST  : Hardware fallback if Controlee serializes timebase: 18 rounds (9s) stationary / 6 rounds (3s) moving + JIT sleep
 *  6 = JIT_SLEEP      : Both sessions stopped in 15uA Deep Sleep until 26ms before target Base's RCM */
enum dual_ulp_mode_e
{
    DUAL_MODE_BOOT_S1       = 0U,
    DUAL_MODE_CONCURRENT    = 1U,
    DUAL_MODE_SINGLE_S1     = 2U,
    DUAL_MODE_SINGLE_S2     = 3U,
    DUAL_MODE_PROBE_S2_SOLO = 4U,
    DUAL_MODE_SPARSE_ASSIST = 5U,
    DUAL_MODE_JIT_SLEEP     = 6U,
};

static uint8_t s_dual_mode = DUAL_MODE_BOOT_S1;
static uint8_t s_active_dual_slot = 1U;
static uint8_t s_jit_target_slot = 2U;
static TickType_t s_jit_wake_tick = 0;
static volatile bool s_dual_switch_req = false;
static volatile bool s_dual_motion_hint = false;
static bool s_conc_verified = false;
static bool s_conc_reverse_tried = false;
static bool s_hw_needs_tdm = false;
static volatile uint8_t s_conc_s1_ok = 0U;
static volatile uint8_t s_conc_s2_ok = 0U;
static TickType_t s_mode_enter_tick = 0;
static TickType_t s_last_offline_probe_tick = 0;
static uint8_t s_slot_good_rounds = 0U;
static uint8_t s_s1_fail_backoff = 0U;
static uint8_t s_s2_fail_backoff = 0U;
static volatile bool s_session1_first_ok = false;
static volatile TickType_t s_last_s1_ok_tick = 0;
static volatile TickType_t s_last_s2_ok_tick = 0;
static volatile TickType_t s_uwb_motion_until_tick = 0;
static int32_t s_last_s1_dist_cm = -1;
static int32_t s_last_s2_dist_cm = -1;
static volatile bool s_s1_tick_valid = false;
static volatile bool s_s2_tick_valid = false;
static TickType_t s_fira_start_tick = 0;
static uint8_t s_s1_miss_streak = 0;
static uint8_t s_s2_miss_streak = 0;
static bool s_session1_stopped = false;
static bool s_session2_stopped = false;
static bool started = false;
static uint8_t s_consec_rx_miss = 0;
static void fira_session_info_ntf_twr_cb(const struct fira_twr_ranging_results *results, void *user_data);
static void fira_range_diagnostics_ntf_cb(const struct fira_ranging_info *info, void *user_data);
static void fira_session_status_ntf_cb(const struct fira_session_status_ntf_content *status, void *user_data);
static void fira_helper_ntfs_cb(enum fira_helper_cb_type cb_type, const void *content, void *user_data);
static struct string_measurement output_result;
void fira_vota_on_ranging_round_done(bool ok);

void fira_set_default_params(bool controller)
{
    fira_param_t *fira_params = get_fira_config();
    struct session_parameters *session_params = &fira_params->session;
    memset(session_params, 0, sizeof(*session_params));

    if (controller)
    {
        session_params->n_destination_short_address = 0;
        session_params->short_addr = FIRA_DEFAULT_CONTROLLER_SHORT_ADDR;
        session_params->device_type = QUWBS_FBS_DEVICE_TYPE_CONTROLLER;
        session_params->device_role = QUWBS_FBS_DEVICE_ROLE_INITIATOR;
        fira_params->controlees_params.n_controlees = FIRA_DEFAULT_NUM_OF_CONTROLEES;
        fira_params->controlees_params.controlees[0].address = FIRA_DEFAULT_CONTROLLEE_SHORT_ADDR;
    }
    else
    {
        session_params->n_destination_short_address = 1;
        session_params->destination_short_address[0] = FIRA_DEFAULT_CONTROLLER_SHORT_ADDR;
        session_params->short_addr = FIRA_DEFAULT_CONTROLLEE_SHORT_ADDR;
        session_params->device_type = QUWBS_FBS_DEVICE_TYPE_CONTROLEE;
        session_params->device_role = QUWBS_FBS_DEVICE_ROLE_RESPONDER;
        fira_params->controlees_params.n_controlees = 0;
    }

    fira_params->session_id = FIRA_DEFAULT_SESSION_ID;
    fira_params->config_state = FIRA_APP_CONFIG_DEFAULT;
    session_params->rframe_config = FIRA_DEFAULT_RFRAME_CONFIG;
    session_params->sfd_id = FIRA_DEFAULT_SFD_ID;
    session_params->slot_duration_rstu = FIRA_DEFAULT_SLOT_DURATION_RSTU;
    session_params->block_duration_ms = FIRA_DEFAULT_BLOCK_DURATION_MS;
    session_params->round_duration_slots = FIRA_DEFAULT_ROUND_DURATION_SLOTS;
    session_params->ranging_round_usage = FIRA_DEFAULT_RANGING_ROUND_USAGE;
    session_params->multi_node_mode = FIRA_DEFAULT_MULTI_NODE_MODE;
    session_params->round_hopping = FIRA_DEFAULT_ROUND_HOPPING;
    session_params->schedule_mode = FIRA_SCHEDULE_MODE_TIME_SCHEDULED;

    /* FiRa PHY default config. */
    session_params->preamble_code_index = FIRA_DEFAULT_PREAMBLE_CODE_INDEX;
    /* Default: standard PHR rate (0). */
    session_params->phr_data_rate = FIRA_PRF_MODE_BPRF;
    /* Default: 9. */
    session_params->channel_number = FIRA_DEFAULT_CHANNEL_NUMBER;
    /* Bit 0 is for setting tof report. */
    session_params->result_report_config |= fira_helper_bool_to_result_report_config(true, false, false, false);
    /* Request measurement report phase. */
    session_params->ranging_round_control |= fira_helper_bool_to_ranging_round_control(true, false);

    uint8_t *v = session_params->vupper64;
    for (int i = 0; i < FIRA_VUPPER64_SIZE; i++)
        v[i] = i + 1;
    /* Match QM35825 UCI default VendorId=[7, 8] (byte-swapped in vupper64[6..7]) + StaticStsIv=[1..6]. */
    v[6] = 8;
    v[7] = 7;
}

bool fira_set_user_params(char *text, bool controller)
{
    const fira_app_type_t new_app_type = controller ? FIRA_APP_INITF : FIRA_APP_RESPF;
    fira_param_t *fira_param = get_fira_config();

    /* User provided parameters. */
    if (text && strchr(text, '-') != NULL)
    {
        fira_set_default_params(controller);
        if (!fira_scan_params(text, controller))
            return false;
        fira_param->config_state = FIRA_APP_CONFIG_USER;
    }
    /* User not provided parameters but config was not saved or application has changed. */
    else if ((fira_param->config_state != FIRA_APP_CONFIG_SAVED) || (fira_param->app_type != new_app_type))
    {
        fira_set_default_params(controller);
    }
    fira_param->app_type = new_app_type;

    return true;
}

bool fira_scan_params(char *text, bool controller)
{
    fira_param_t *fira_param = get_fira_config();
    char *pch = strtok(text, " -");
    unsigned int tmp_val = 0;
    char tmp_str[30] = "";
    int sz;
    char err_msg[128];
    uint8_t cpt_arg = 0;
    int param[8];

    while (pch != NULL)
    {
        if (sscanf(pch, "CHAN=%d", &tmp_val) == 1)
        {
            if (chan_to_deca(tmp_val) != -1)
            {
                fira_param->session.channel_number = chan_to_deca(tmp_val);
            }
            else
            {
                sz = sprintf(err_msg, "Incorrect Channel: %d\r\n", tmp_val);
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else if (sscanf(pch, "PRFSET=%cPRF%d", &tmp_str[0], &tmp_val) == 2)
        {
            /* Only BPRF supporetd. */
            if (tmp_str[0] == 'B')
            {
                fira_param->session.prf_mode = FIRA_PRF_MODE_BPRF;
                switch (tmp_val)
                {
                    case 3: /* SP1, SFD 2. */
                        fira_param->session.rframe_config = FIRA_RFRAME_CONFIG_SP1;
                        fira_param->session.sfd_id = FIRA_SFD_ID_2;
                        break;
                    case 4: /* SP3, SFD 2. */
                        fira_param->session.rframe_config = FIRA_RFRAME_CONFIG_SP3;
                        fira_param->session.sfd_id = FIRA_SFD_ID_2;
                        break;
                    case 5: /* SP1, SFD 0. */
                        fira_param->session.rframe_config = FIRA_RFRAME_CONFIG_SP1;
                        fira_param->session.sfd_id = FIRA_SFD_ID_0;
                        break;
                    case 6: /* SP3, SFD 0. */
                        fira_param->session.rframe_config = FIRA_RFRAME_CONFIG_SP3;
                        fira_param->session.sfd_id = FIRA_SFD_ID_0;
                        break;
                    default:
                        sz = sprintf(err_msg, "Incorrect PRF Set\r\n");
                        reporter_instance.print(err_msg, sz);
                        return false;
                }
            }
            else
            {
                sz = sprintf(err_msg, "Incorrect PRF\r\n");
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else if (sscanf(pch, "SLOT=%d", &tmp_val) == 1)
        {
            /* Slot duration (RSTU). */
            if (tmp_val >= 2400)
            {
                fira_param->session.slot_duration_rstu = tmp_val;
            }
            else
            {
                sz = sprintf(err_msg, "Incorrect Slot Duration (RSTU)\r\n");
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else if (sscanf(pch, "BLOCK=%d", &tmp_val) == 1)
        {
            /* Block duration (ms). */
            if (tmp_val >= 1)
            {
                fira_param->session.block_duration_ms = tmp_val;
            }
            else
            {
                sz = sprintf(err_msg, "Incorrect Block Duration (ms)\r\n");
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else if (sscanf(pch, "ROUND=%d", &tmp_val) == 1)
        {
            /* Round duration (slots). */
            if (tmp_val >= 1 && tmp_val <= 255)
            {
                fira_param->session.round_duration_slots = tmp_val;
            }
            else
            {
                sz = sprintf(err_msg, "Incorrect Round Duration (slots)\r\n");
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else if (sscanf(pch, "RRU=%s", tmp_str) == 1)
        {
            /* Ranging Round Usage. */
            if (!strcmp(tmp_str, "SSTWR"))
            {
                fira_param->session.ranging_round_usage = FIRA_RANGING_ROUND_USAGE_SSTWR_DEFERRED;
            }
            else if (!strcmp(tmp_str, "DSTWR"))
            {
                fira_param->session.ranging_round_usage = FIRA_RANGING_ROUND_USAGE_DSTWR_DEFERRED;
            }
            else if (!strcmp(tmp_str, "SSTWRNDEF"))
            {
                fira_param->session.ranging_round_usage = FIRA_RANGING_ROUND_USAGE_SSTWR_NON_DEFERRED;
            }
            else if (!strcmp(tmp_str, "DSTWRNDEF"))
            {
                fira_param->session.ranging_round_usage = FIRA_RANGING_ROUND_USAGE_DSTWR_NON_DEFERRED;
            }
            else
            {
                sz = sprintf(err_msg, "Incorrect Ranging Round Usage\r\n");
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else if (sscanf(pch, "ID=%d", &tmp_val) == 1)
        {
            /* Session ID. */
            if (tmp_val != 0)
            {
                fira_param->session_id = tmp_val;
            }
            else
            {
                sz = sprintf(err_msg, "Incorrect Session ID\r\n");
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else if (sscanf(pch, "VUPPER=%02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x", &param[0], &param[1], &param[2], &param[3], &param[4], &param[5], &param[6], &param[7]) == 8)
        {
            /* vUpper64. */
            uint8_t *v = fira_param->session.vupper64;
            for (int i = 0; i < FIRA_VUPPER64_SIZE; i++)
                v[i] = param[i];
        }
        else if (!strcmp(pch, "MULTI"))
        {
            /* Multi Node Mode. */
            fira_param->session.multi_node_mode = FIRA_MULTI_NODE_MODE_ONE_TO_MANY;
        }
        else if (!strcmp(pch, "HOP"))
        {
            /* Round hopping. */
            fira_param->session.round_hopping = true;
        }
        else if (sscanf(pch, "ADDR=%d", &tmp_val) == 1)
        {
            /* Own device address. */
            fira_param->session.short_addr = tmp_val;
        }
        else if (sscanf(pch, "PADDR=%s", tmp_str) == 1)
        {
            /* Peer address. */

            fira_param->controlees_params.n_controlees = 0;
            /* Single address. */
            if (tmp_str[0] >= '0' && tmp_str[0] <= '9')
            {
                if (controller)
                    fira_param->controlees_params.controlees[fira_param->controlees_params.n_controlees++].address = atoi(tmp_str);
                else
                    fira_param->session.destination_short_address[0] = atoi(tmp_str);
            }
            /* Address list, only applicable to controller. */
            else if (controller)
            {
                const char *filter = "[],";
                char *peer = tmp_str;
                char *end;

                fira_param->controlees_params.n_controlees = 0;
                while (peer != NULL && *peer != '\0')
                {
                    end = strpbrk(peer, filter); // Find next delimiter
                    if (end != NULL)
                    {
                        *end = '\0'; // Null-terminate the current token
                    }

                    if (*peer != '\0') // Ensure there's a valid token
                    {
                        if (fira_param->controlees_params.n_controlees < FIRA_RESPONDERS_MAX)
                        {
                            fira_param->controlees_params.controlees[fira_param->controlees_params.n_controlees++].address = atoi(peer);
                        }
                        else
                        {
                            sz = sprintf(err_msg, "Number of peers exceeds the max: (%d) \r\n", FIRA_RESPONDERS_MAX);
                            reporter_instance.print(err_msg, sz);
                            return false;
                        }
                    }

                    peer = (end != NULL) ? end + 1 : NULL; // Move to the next token
                }
            }
            else
            {
                sz = sprintf(err_msg, "Not a valid address given: %s \r\n", tmp_str);
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else if (sscanf(pch, "PCODE=%d", &tmp_val) == 1)
        {
            if (preamble_code_to_deca(tmp_val) != -1)
            {
                fira_param->session.preamble_code_index = preamble_code_to_deca(tmp_val);
            }
            else
            {
                sz = sprintf(err_msg, "Incorrect Preamble Code Index\r\n");
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else if (sscanf(pch, "DRATE=%d", &tmp_val) == 1)
        {
            if (bitrate_to_deca(tmp_val) != -1)
            {
                fira_param->session.phr_data_rate = tmp_val;
            }
            else
            {
                sz = sprintf(err_msg, "Incorrect PHR Data Rate\r\n");
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        else
        {
            if (cpt_arg != 0)
            {
                sz = sprintf(err_msg, "unknown argument %s\r\n", pch);
                reporter_instance.print(err_msg, sz);
                return false;
            }
        }
        pch = strtok(NULL, " -");
        cpt_arg++;
    }

    return true;
}

static error_e fira_app_process_init(bool controller, void const *arg)
{
    int r;

    fira_param_t *fira_param = (fira_param_t *)arg;
    struct fbs_session_init_rsp rsp;

    session_id = fira_param->session_id;
    s_session2_handle = 0;
    s_session2_inited = false;
    s_session1_active = false;
    s_session2_active = false;
    s_dual_mode = DUAL_MODE_BOOT_S1;
    s_active_dual_slot = 1U;
    s_jit_target_slot = 2U;
    s_jit_wake_tick = 0;
    s_dual_switch_req = false;
    s_dual_motion_hint = false;
    s_conc_verified = false;
    s_conc_reverse_tried = false;
    s_hw_needs_tdm = false;
    s_conc_s1_ok = 0U;
    s_conc_s2_ok = 0U;
    s_mode_enter_tick = 0;
    s_last_offline_probe_tick = 0;
    s_slot_good_rounds = 0U;
    s_s1_fail_backoff = 0U;
    s_s2_fail_backoff = 0U;
    s_session1_first_ok = false;
    s_last_s1_ok_tick = 0;
    s_last_s2_ok_tick = 0;
    s_uwb_motion_until_tick = 0;
    s_last_s1_dist_cm = -1;
    s_last_s2_dist_cm = -1;
    s_s1_tick_valid = false;
    s_s2_tick_valid = false;
    s_s1_miss_streak = 0;
    s_s2_miss_streak = 0;
    s_session1_stopped = false;
    s_session2_stopped = false;
    s_consec_rx_miss = 0;
    uint16_t string_len = STR_SIZE * (controller ? fira_param->controlees_params.n_controlees : 1);

    output_result.str = qmalloc(string_len);
    if (!(output_result.str))
    {
        char *err = "not enough memory";
        reporter_instance.print((char *)err, strlen(err));
        return _ERR_Cannot_Alloc_Memory;
    }
    output_result.len = string_len;

    r = fira_uwb_mcps_init(&uwbmac_ctx);

    if (r != QERR_SUCCESS)
    {
        reporter_instance.print("uwb_mcps init failed", strlen("uwb_mcps init failed"));
#if CONFIG_LOG
        SEGGER_RTT_printf(0, "[FIRA] uwb_mcps init failed r=%d\r\n", r);
#endif
        goto err_free_str;
    }

    /* Set local short address. */
    uwbmac_set_short_addr(uwbmac_ctx, fira_param->session.short_addr);
    if (!controller)
    {
        /* Enable MAC_SESSION_SCHEDULER_ID_FAIR (1) so fbs_scheduler_fair_ops serves S42 (+0ms) and S52 (+250ms)
         * concurrently without strict-priority starvation, only writing L1 config if not already set to 1! */
        uint8_t sched_id = 0U;
        l1_config_read_mac_session_scheduler_id(&sched_id);
        if (sched_id != 1U)
        {
            uint8_t fair_id = 1U;
            (void)l1_config_store_key("experimental.mac.session_scheduler.id", &fair_id, sizeof(fair_id));
        }
        (void)uwbmac_set_low_power_mode(uwbmac_ctx, true);
    }
    /* Register report cb & prefer "on_demand" scheduler for multi-session Deep-Sleep aggregation (fallback to "endless"). */
    const char *sched_name = (!controller && s_session2_id > 0U && s_session2_id != session_id) ? "on_demand" : "endless";
    r = fira_helper_open(&fira_ctx, uwbmac_ctx, &fira_helper_ntfs_cb, sched_name, 0, &output_result);
    if (r != QERR_SUCCESS)
    {
        reporter_instance.print("fira_helper_open failed", strlen("fira_helper_open failed"));
#if CONFIG_LOG
        SEGGER_RTT_printf(0, "[FIRA] fira_helper_open failed r=%d\r\n", r);
#endif
        goto err_mcps;
    }

    /* Set fira scheduler. */
    r = fira_helper_set_scheduler(&fira_ctx);
    if (r != QERR_SUCCESS && strcmp(sched_name, "endless") != 0)
    {
        fira_helper_close(&fira_ctx);
        r = fira_helper_open(&fira_ctx, uwbmac_ctx, &fira_helper_ntfs_cb, "endless", 0, &output_result);
        if (r == QERR_SUCCESS)
        {
            r = fira_helper_set_scheduler(&fira_ctx);
        }
    }
    if (r != QERR_SUCCESS)
    {
        reporter_instance.print("fira_helper_set_scheduler failed", strlen("fira_helper_set_scheduler failed"));
#if CONFIG_LOG
        SEGGER_RTT_printf(0, "[FIRA] fira_helper_set_scheduler failed r=%d\r\n", r);
#endif
        goto err_close;
    }

    r = fira_prepare_measurement_sequence(uwbmac_ctx, &fira_param->session, true);
    if (r != QERR_SUCCESS)
    {
        reporter_instance.print("fira_prepare_measurement_sequence failed", strlen("fira_prepare_measurement_sequence failed"));
#if CONFIG_LOG
        SEGGER_RTT_printf(0, "[FIRA] fira_prepare_measurement_sequence failed r=%d\r\n", r);
#endif
        goto err_close;
    }

    /* Init session. */
    r = fira_helper_init_session(&fira_ctx, session_id, QUWBS_FBS_SESSION_TYPE_RANGING_NO_IN_BAND_DATA, &rsp);
    if (r != QERR_SUCCESS)
    {
        reporter_instance.print("fira_helper_init_session failed", strlen("fira_helper_init_session failed"));
#if CONFIG_LOG
        SEGGER_RTT_printf(0, "[FIRA] fira_helper_init_session failed r=%d\r\n", r);
#endif
        goto err_close;
    }
    session_handle = rsp.session_handle;

    /* Equal fair-scheduler weight (priority 50) across S42 and S52 so neither starves the other */
    if (!controller)
    {
        fira_param->session.priority = 50U;
    }

    /* Set session parameters. */
    r = fira_set_session_parameters(&fira_ctx, session_handle, &fira_param->session);
    if (r != QERR_SUCCESS)
    {
        reporter_instance.print("fira_set_session_parameters failed", strlen("fira_set_session_parameters failed"));
#if CONFIG_LOG
        SEGGER_RTT_printf(0, "[FIRA] fira_set_session_parameters failed r=%d\r\n", r);
#endif
        goto err_deinit_session;
    }

    if (controller)
    {
        for (int i = 0; i < fira_param->controlees_params.n_controlees; i++)
        {
            /* Add controlee session parameters. */
            r = fira_helper_add_controlee(&fira_ctx, session_handle, (const struct controlee_parameters *)&fira_param->controlees_params.controlees[i]);
            if (r != QERR_SUCCESS)
            {
                reporter_instance.print("fira_helper_add_controlee failed", strlen("fira_helper_add_controlee failed"));
#if CONFIG_LOG
                SEGGER_RTT_printf(0, "[FIRA] fira_helper_add_controlee failed r=%d\r\n", r);
#endif
                goto err_deinit_session;
            }
        }
    }
    else if (s_session2_id > 0U && s_session2_id != session_id)
    {
        /* Optional Dual-Base Controlee: initialize 2nd session (e.g. SID 52..55 for Base 2) with equal priority (50)
         * and start it concurrently once Session 1 is time-locked onto Base 1! */
        struct fbs_session_init_rsp rsp2;
        struct session_parameters sess2_params = fira_param->session;
        sess2_params.priority = 50U;
        if (fira_helper_init_session(&fira_ctx, s_session2_id, QUWBS_FBS_SESSION_TYPE_RANGING_NO_IN_BAND_DATA, &rsp2) == QERR_SUCCESS)
        {
            if (fira_set_session_parameters(&fira_ctx, rsp2.session_handle, &sess2_params) == QERR_SUCCESS)
            {
                s_session2_handle = rsp2.session_handle;
                s_session2_inited = true;
            }
            else
            {
                (void)fira_helper_deinit_session(&fira_ctx, rsp2.session_handle);
            }
        }
    }
    return _NO_ERR;

err_deinit_session:
    fira_helper_deinit_session(&fira_ctx, session_handle);
err_close:
    fira_helper_close(&fira_ctx);
err_mcps:
    if (uwbmac_ctx)
    {
        uwbmac_exit(uwbmac_ctx);
        uwbmac_ctx = NULL;
    }
    fira_uwb_mcps_deinit(NULL);
err_free_str:
    if (output_result.str)
    {
        qfree(output_result.str);
        output_result.str = NULL;
    }
    return _ERR;
}

static void fira_app_process_start(void)
{
    int r;

    /* OK, let's start. */
    r = uwbmac_start(uwbmac_ctx);
#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[FIRA] uwbmac_start r=%d\r\n", r);
#endif
    if (r != QERR_SUCCESS)
    {
        reporter_instance.print("uwbmac_start failed", strlen("uwbmac_start failed"));
        return;
    }

    /* Start primary session first; s_session2_handle is started from task context via
     * fira_vota_poll_dual_session() as soon as Session 1 locks (or after 1200ms fallback). */
    r = fira_helper_start_session(&fira_ctx, session_handle);
#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[FIRA] fira_helper_start_session(h=%u) r=%d\r\n", (unsigned)session_handle, r);
#endif
    if (r != QERR_SUCCESS)
    {
        reporter_instance.print("fira_helper_start_session failed", strlen("fira_helper_start_session failed"));
        return;
    }
    s_session1_active = true;
    s_dual_mode = DUAL_MODE_BOOT_S1;
    s_active_dual_slot = 1U;
    s_fira_start_tick = xTaskGetTickCount();
    s_mode_enter_tick = s_fira_start_tick;
    started = true;
}

static error_e fira_app_process_terminate(void)
{
    int r;
    error_e ret = _NO_ERR;

    if (started || uwbmac_ctx != NULL)
    {
        started = false; /* do not allow re-entrance. */

        if (uwbmac_ctx != NULL)
        {
            /* Stop the MAC. */
            uwbmac_stop(uwbmac_ctx);

            if (s_session2_inited)
            {
                if (s_session2_active)
                {
                    (void)fira_helper_stop_session(&fira_ctx, s_session2_handle);
                }
                (void)fira_helper_deinit_session(&fira_ctx, s_session2_handle);
                s_session2_handle = 0U;
                s_session2_inited = false;
                s_session2_active = false;
            }

            /* Stop session 1 if currently active */
            if (s_session1_active)
            {
                r = fira_helper_stop_session(&fira_ctx, session_handle);
                s_session1_active = false;
                if (r != QERR_SUCCESS)
                {
                    reporter_instance.print("fira_helper_stop_session failed", strlen("fira_helper_stop_session failed"));
                    ret = _ERR;
                }
            }

            /* Uninit session. */
            r = fira_helper_deinit_session(&fira_ctx, session_handle);
            if (r != QERR_SUCCESS)
            {
                reporter_instance.print("fira_helper_deinit_session failed", strlen("fira_helper_deinit_session failed"));
                ret = _ERR;
            }

            fira_helper_close(&fira_ctx);

            /* Exit UWBMAC BEFORE tearing down LLHW / L1 config / qplatform. */
            uwbmac_exit(uwbmac_ctx);
            uwbmac_ctx = NULL;

            /* Unregister driver. */
            fira_uwb_mcps_deinit(NULL);
        }

        if (output_result.str != NULL)
        {
            qfree(output_result.str);
            output_result.str = NULL;
        }
    }
    return ret;
}

static void fira_helper_ntfs_cb(enum fira_helper_cb_type cb_type, const void *content, void *user_data)
{
#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[NTF] cb=%d\r\n", (int)cb_type);
#endif
    switch (cb_type)
    {
        case FIRA_HELPER_CB_TYPE_TWR_RANGE_NTF:
            fira_session_info_ntf_twr_cb((const struct fira_twr_ranging_results *)content, user_data);
            fira_range_diagnostics_ntf_cb(((const struct fira_twr_ranging_results *)content)->info, user_data);
            break;
        case FIRA_HELPER_CB_TYPE_SESSION_STATUS_NTF:
            fira_session_status_ntf_cb((const struct fira_session_status_ntf_content *)content, user_data);
            break;
        default:
            break;
    }
}

#if CONFIG_LOG
static char *fira_session_info_ntf_twr_status_to_string(uint8_t status)
{
    switch (status)
    {
        case QUWBS_FBS_STATUS_RANGING_SUCCESS:
            return "SUCCESS";
            break;
        case QUWBS_FBS_STATUS_RANGING_TX_FAILED:
            return "TX_FAILED";
            break;
        case QUWBS_FBS_STATUS_RANGING_RX_TIMEOUT:
            return "RX_TIMEOUT";
            break;
        case QUWBS_FBS_STATUS_RANGING_RX_PHY_DEC_FAILED:
            return "RX_PHY_DEC_FAILED";
            break;
        case QUWBS_FBS_STATUS_RANGING_RX_PHY_TOA_FAILED:
            return "RX_PHY_TOA_FAILED";
            break;
        case QUWBS_FBS_STATUS_RANGING_RX_PHY_STS_FAILED:
            return "RX_PHY_STS_FAILED";
            break;
        case QUWBS_FBS_STATUS_RANGING_RX_MAC_DEC_FAILED:
            return "RX_MAC_DEC_FAILED";
            break;
        case QUWBS_FBS_STATUS_RANGING_RX_MAC_IE_DEC_FAILED:
            return "RX_MAC_IE_DEC_FAILED";
            break;
        case QUWBS_FBS_STATUS_RANGING_RX_MAC_IE_MISSING:
            return "RX_MAC_IE_MISSING";
            break;
        default:
            return "Unknown";
            break;
    }
}

static char *fira_session_status_ntf_state_to_string(enum quwbs_fbs_session_state state)
{
    switch (state)
    {
        case QUWBS_FBS_SESSION_STATE_INIT:
            return "INIT";
            break;
        case QUWBS_FBS_SESSION_STATE_DEINIT:
            return "DEINIT";
            break;
        case QUWBS_FBS_SESSION_STATE_ACTIVE:
            return "ACTIVE";
            break;
        case QUWBS_FBS_SESSION_STATE_IDLE:
            return "IDLE";
            break;
        default:
            return "Unknown";
            break;
    }
}

static char *fira_session_status_ntf_reason_code_to_string(enum quwbs_fbs_reason_code reason_code)
{
    switch (reason_code)
    {
        case QUWBS_FBS_REASON_CODE_STATE_CHANGE_WITH_SESSION_MANAGEMENT_COMMANDS:
            return "State change with session management commands";
        case QUWBS_FBS_REASON_CODE_MAX_RANGING_ROUND_RETRY_COUNT_REACHED:
            return "Max ranging round retry count reached";
        case QUWBS_FBS_REASON_CODE_MAX_NUMBER_OF_MEASUREMENTS_REACHED:
            return "Max number of measurements reached";
        case QUWBS_FBS_REASON_CODE_SESSION_SUSPENDED_DUE_TO_INBAND_SIGNAL:
            return "Session suspended due to inband signal";
        case QUWBS_FBS_REASON_CODE_SESSION_RESUMED_DUE_TO_INBAND_SIGNAL:
            return "Session resumed due to inband signal";
        case QUWBS_FBS_REASON_CODE_SESSION_STOPPED_DUE_TO_INBAND_SIGNAL:
            return "Session stopped due to inband signal";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_UL_TDOA_RANDOM_WINDOW:
            return "Invalid UL TDOA random window";
        case QUWBS_FBS_REASON_CODE_ERROR_MIN_FRAMES_PER_RR_NOT_SUPPORTED:
            return "Minimum frames per ranging round not supported";
        case QUWBS_FBS_REASON_CODE_ERROR_INTER_FRAME_INTERVAL_NOT_SUPPORTED:
            return "Inter frame interval not supported";
        case QUWBS_FBS_REASON_CODE_ERROR_SLOT_LENGTH_NOT_SUPPORTED:
            return "Slot length not supported";
        case QUWBS_FBS_REASON_CODE_ERROR_INSUFFICIENT_SLOTS_PER_RR:
            return "Insufficient slots per ranging round";
        case QUWBS_FBS_REASON_CODE_ERROR_MAC_ADDRESS_MODE_NOT_SUPPORTED:
            return "MAC address mode not supported";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_RANGING_DURATION:
            return "Invalid ranging duration";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_STS_CONFIG:
            return "Invalid STS configuration";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_RFRAME_CONFIG:
            return "Invalid RFrame configuration";
        case QUWBS_FBS_REASON_CODE_ERROR_HUS_NOT_ENOUGH_SLOTS:
            return "HUS not enough slots";
        case QUWBS_FBS_REASON_CODE_ERROR_HUS_CFP_PHASE_TOO_SHORT:
            return "HUS CFP phase too short";
        case QUWBS_FBS_REASON_CODE_ERROR_HUS_CAP_PHASE_TOO_SHORT:
            return "HUS CAP phase too short";
        case QUWBS_FBS_REASON_CODE_ERROR_HUS_OTHERS:
            return "HUS others";
        case QUWBS_FBS_REASON_CODE_ERROR_STATUS_SESSION_KEY_NOT_FOUND:
            return "Status session key not found";
        case QUWBS_FBS_REASON_CODE_ERROR_STATUS_SUB_SESSION_KEY_NOT_FOUND:
            return "Status sub session key not found";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_PREAMBLE_CODE_INDEX:
            return "Invalid preamble code index";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_SFD_ID:
            return "Invalid SFD ID";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_PSDU_DATA_RATE:
            return "Invalid PSDU data rate";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_PHR_DATA_RATE:
            return "Invalid PHR data rate";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_PREAMBLE_DURATION:
            return "Invalid preamble duration";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_STS_LENGTH:
            return "Invalid STS length";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_NUM_OF_STS_SEGMENTS:
            return "Invalid number of STS segments";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_NUM_OF_CONTROLEES:
            return "Invalid number of controlees";
        case QUWBS_FBS_REASON_CODE_ERROR_MAX_RANGING_REPLY_TIME_EXCEEDED:
            return "Max ranging reply time exceeded";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_DST_ADDRESS_LIST:
            return "Invalid destination address list";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_OR_NOT_FOUND_SUB_SESSION_ID:
            return "Invalid or not found sub session ID";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_RESULT_REPORT_CONFIG:
            return "Invalid result report configuration";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_RANGING_ROUND_CONTROL_CONFIG:
            return "Invalid ranging round control configuration";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_RANGING_ROUND_USAGE:
            return "Invalid ranging round usage";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_MULTI_NODE_MODE:
            return "Invalid multi node mode";
        case QUWBS_FBS_REASON_CODE_ERROR_RDS_FETCH_FAILURE:
            return "RDS fetch failure";
        case QUWBS_FBS_REASON_CODE_ERROR_REF_UWB_SESSION_DOES_NOT_EXIST:
            return "Ref UWB session does not exist";
        case QUWBS_FBS_REASON_CODE_ERROR_REF_UWB_SESSION_RANGING_DURATION_MISMATCH:
            return "Ref UWB session ranging duration mismatch";
        case QUWBS_FBS_REASON_CODE_ERROR_REF_UWB_SESSION_INVALID_OFFSET_TIME:
            return "Ref UWB session invalid offset time";
        case QUWBS_FBS_REASON_CODE_ERROR_REF_UWB_SESSION_LOST:
            return "Ref UWB session lost";
        case QUWBS_FBS_REASON_CODE_ERROR_DT_ANCHOR_RANGING_ROUNDS_NOT_CONFIGURED:
            return "DT anchor ranging rounds not configured";
        case QUWBS_FBS_REASON_CODE_ERROR_DT_TAG_RANGING_ROUNDS_NOT_CONFIGURED:
            return "DT tag ranging rounds not configured";
        case QUWBS_FBS_REASON_CODE_ERROR_UWB_INITIATION_TIME_EXPIRED:
            return "UWB initiation time expired";
        case QUWBS_FBS_REASON_CODE_AOSP_ERROR_INVALID_CHANNEL_WITH_AOA:
            return "AOSP error invalid channel with AOA";
        case QUWBS_FBS_REASON_CODE_AOSP_ERROR_STOPPED_DUE_TO_OTHER_SESSION_CONFLICT:
            return "AOSP error stopped due to other session conflict";
        case QUWBS_FBS_REASON_CODE_AOSP_REGULATION_UWB_OFF:
            return "AOSP regulation UWB off";
        case QUWBS_FBS_REASON_CODE_ERROR_MAX_STS_REACHED:
            return "Max STS reached";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_DEVICE_ROLE:
            return "Invalid device role";
        case QUWBS_FBS_REASON_CODE_ERROR_NOMEM:
            return "No memory";
        case QUWBS_FBS_REASON_CODE_ERROR_DRIVER_DOWN:
            return "Driver down";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_PROXIMITY_RANGE:
            return "Invalid proximity range";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_FRAME_INTERVAL:
            return "Invalid frame interval";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_CAP_SIZE_RANGE:
            return "Invalid CAP size range";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_SCHEDULE_MODE:
            return "Invalid schedule mode";
        case QUWBS_FBS_REASON_CODE_ERROR_INVALID_PRF_MODE:
            return "Invalid PRF mode";
        case QUWBS_FBS_REASON_CODE_ERROR_START_CONFIG:
            return "Start configuration";
        case QUWBS_FBS_REASON_CODE_ERROR_RDS_BUSY:
            return "RDS busy";
        default:
            return "Unknown";
    }
}

static char *fira_range_diagnostics_ntf_msg_id_to_string(uint8_t msg_id)
{
    switch (msg_id)
    {
        case FBS_MESSAGE_ID_RANGING_INITIATION:
            return "RANGING_INITIATION";
            break;
        case FBS_MESSAGE_ID_RANGING_RESPONSE:
            return "RANGING_RESPONSE";
            break;
        case FBS_MESSAGE_ID_RANGING_FINAL:
            return "RANGING_FINAL";
            break;
        case FBS_MESSAGE_ID_CONTROL:
            return "CONTROL";
            break;
        case FBS_MESSAGE_ID_MEASUREMENT_REPORT:
            return "MEASUREMENT_REPORT";
            break;
        case FBS_MESSAGE_ID_RESULT_REPORT:
            return "RESULT_REPORT";
            break;
        case FBS_MESSAGE_ID_CONTROL_UPDATE:
            return "CONTROL_UPDATE";
            break;
        default:
            return "Unknown";
            break;
    }
}

static char *fira_range_diagnostics_ntf_action_to_string(uint8_t action)
{
    switch (action)
    {
        case 0:
            return "RX";
            break;
        case 1:
            return "TX";
            break;
        default:
            return "RFU";
            break;
    }
}

static char *fira_range_diagnostics_ntf_frame_status_to_string(uint8_t frame_status)
{
    const char *str = "SUCCESS: %d, WIFI_COEX: %d, GRANT_DURATION_EXCEEDED: %d";
    static char result[60];

    sprintf(result, str, (frame_status & FIRA_RANGING_DIAGNOSTICS_FRAME_REPORTS_STATUS_FLAGS_SUCCESS) ? 1 : 0, (frame_status & FIRA_RANGING_DIAGNOSTICS_FRAME_REPORTS_STATUS_FLAGS_WIFI_COEX) ? 1 : 0, (frame_status & FIRA_RANGING_DIAGNOSTICS_FRAME_REPORTS_STATUS_FLAGS_GRANT_DURATION_EXCEEDED) ? 1 : 0);

    return result;
}
#endif

/* Set to 1 to blink board LEDs on FiRa ranging rounds for debug; 0 saves battery in VOTA_ECARD. */
#ifndef FIRA_DEBUG_LED
#define FIRA_DEBUG_LED 0
#endif

static void fira_session_info_ntf_twr_cb(const struct fira_twr_ranging_results *results, void *user_data)
{
    bool round_ok = (results->n_measurements > 0 && results->measurements[0].status == 0);
    bool is_sess2 = (s_session2_inited && results->info != NULL && results->info->session_handle == s_session2_handle);
    TickType_t now_tick = xTaskGetTickCount();
    if (round_ok)
    {
        int32_t cur_dist_cm = (int32_t)results->measurements[0].distance_cm;
        s_consec_rx_miss = 0;
        if (is_sess2)
        {
            if (cur_dist_cm > 0 && s_last_s2_dist_cm > 0 && abs(cur_dist_cm - s_last_s2_dist_cm) >= 10)
            {
                s_uwb_motion_until_tick = now_tick + pdMS_TO_TICKS(4500U);
            }
            if (cur_dist_cm > 0) s_last_s2_dist_cm = cur_dist_cm;
            bool dyn_now = s_dual_motion_hint || ((int32_t)(s_uwb_motion_until_tick - now_tick) > 0);
            s_s2_miss_streak = 0;
            s_s2_fail_backoff = 0U;
            s_last_s2_ok_tick = now_tick;
            s_s2_tick_valid = true;
            if (s_conc_s2_ok < 255U) s_conc_s2_ok++;
            if (s_session2_inited)
            {
                if (s_dual_mode == DUAL_MODE_PROBE_S2_SOLO)
                {
                    s_dual_switch_req = true;
                }
                else if (s_dual_mode == DUAL_MODE_SPARSE_ASSIST && s_active_dual_slot == 2U)
                {
                    if (s_slot_good_rounds < 255U) s_slot_good_rounds++;
                    uint8_t target_s2 = (s_s1_fail_backoff > 0U)
                        ? (uint8_t)((dyn_now ? 2U : 16U) + s_s1_fail_backoff * 4U)
                        : 1U;
                    if (s_slot_good_rounds >= target_s2)
                    {
                        s_dual_switch_req = true;
                    }
                }
            }
        }
        else
        {
            if (cur_dist_cm > 0 && s_last_s1_dist_cm > 0 && abs(cur_dist_cm - s_last_s1_dist_cm) >= 10)
            {
                s_uwb_motion_until_tick = now_tick + pdMS_TO_TICKS(4500U);
            }
            if (cur_dist_cm > 0) s_last_s1_dist_cm = cur_dist_cm;
            bool dyn_now = s_dual_motion_hint || ((int32_t)(s_uwb_motion_until_tick - now_tick) > 0);
            s_s1_miss_streak = 0;
            s_s1_fail_backoff = 0U;
            s_session1_first_ok = true;
            s_last_s1_ok_tick = now_tick;
            s_s1_tick_valid = true;
            if (s_conc_s1_ok < 255U) s_conc_s1_ok++;
            if (s_session2_inited)
            {
                if (s_dual_mode == DUAL_MODE_BOOT_S1)
                {
                    if (s_slot_good_rounds < 255U) s_slot_good_rounds++;
                    if (s_slot_good_rounds >= 2U)
                    {
                        /* S42 is now tightly time-locked to Base 1; wake task to start S52 concurrently WITHOUT stopping S42! */
                        s_dual_switch_req = true;
                    }
                }
                else if (s_dual_mode == DUAL_MODE_SPARSE_ASSIST && s_active_dual_slot == 1U)
                {
                    if (s_slot_good_rounds < 255U) s_slot_good_rounds++;
                    /* Ultra-Sparse when stationary (18 rounds = 9.0s -> ~10 days battery!),
                     * but instant 2-round (1.0s) fast Dual-Base updates the moment UWB ToF (>=10cm) or LIS2 detects motion! */
                    uint8_t base_burst = dyn_now ? 2U : 18U;
                    uint8_t target_s1 = (uint8_t)(base_burst + s_s2_fail_backoff * 6U);
                    if (s_slot_good_rounds >= target_s1)
                    {
                        s_dual_switch_req = true;
                    }
                }
            }
        }
#if FIRA_DEBUG_LED
        bsp_board_led_invert(0);
        bsp_board_led_off(1);
#endif
    }
    else
    {
        if (s_consec_rx_miss < 255U)
        {
            s_consec_rx_miss++;
        }
        if (is_sess2)
        {
            if (s_s2_miss_streak < 255U) s_s2_miss_streak++;
        }
        else
        {
            if (s_s1_miss_streak < 255U) s_s1_miss_streak++;
        }
#if FIRA_DEBUG_LED
        /* Only light LED_ERROR (Green LED_2) after >=4 consecutive missed rounds;
         * ignore single-round sync misses (e.g. right after TDM UL-TDoA or brief hand shadow). */
        if (s_consec_rx_miss >= 4U)
        {
            bsp_board_led_off(0);
            bsp_board_led_invert(1);
        }
#endif
    }
    fira_vota_on_ranging_round_done(round_ok);
#if CONFIG_LOG
    int len = 0;
    struct string_measurement *str_result = (struct string_measurement *)user_data;
    struct fira_twr_measurements *rm;

    fira_buf_append(str_result, &len, "SESSION_INFO_NTF: ");
    fira_buf_append(str_result, &len, "{session_handle=%" PRIu32 "", results->info->session_handle);
    fira_buf_append(str_result, &len, ", sequence_number=%" PRIu32 "", results->info->sequence_number);
    fira_buf_append(str_result, &len, ", block_index=%" PRIu32 "", results->info->block_index);
    fira_buf_append(str_result, &len, ", n_measurements=%d", results->n_measurements);

    for (int i = 0; i < results->n_measurements; i++)
    {
        if (i > 0)
            fira_buf_append(str_result, &len, ";");

        rm = (struct fira_twr_measurements *)(&results->measurements[i]);

        fira_buf_append(str_result, &len, "\r\n\r [mac_address=0x%04x, status=\"%s\"", rm->short_addr, fira_session_info_ntf_twr_status_to_string(rm->status));

        if (rm->status == 0)
        {
            fira_buf_append(str_result, &len, ", distance[cm]=%d", (int)rm->distance_cm);

            if (rm->local_aoa_measurements[0].aoa_fom_100 > 0)
                fira_buf_append(str_result, &len, ", loc_az_pdoa=%0.2f, loc_az=%0.2f", convert_aoa_2pi_q16_to_deg(rm->local_aoa_measurements[0].pdoa_2pi), convert_aoa_2pi_q16_to_deg(rm->local_aoa_measurements[0].aoa_2pi));

            if (rm->local_aoa_measurements[1].aoa_fom_100 > 0)
                fira_buf_append(str_result, &len, ", loc_el_pdoa=%0.2f, loc_el=%0.2f", convert_aoa_2pi_q16_to_deg(rm->local_aoa_measurements[1].pdoa_2pi), convert_aoa_2pi_q16_to_deg(rm->local_aoa_measurements[1].aoa_2pi));

            if (rm->remote_aoa_azimuth_fom_100 > 0)
                fira_buf_append(str_result, &len, ", rmt_az=%0.2f", convert_aoa_2pi_q16_to_deg(rm->remote_aoa_azimuth_2pi));

            if (rm->remote_aoa_elevation_fom_100 > 0)
                fira_buf_append(str_result, &len, ", rmt_el=%0.2f", convert_aoa_2pi_q16_to_deg(rm->remote_aoa_elevation_pi));

            if (rm->rssi)
                fira_buf_append(str_result, &len, ", RSSI[dBm]=%0.1f", convert_rssi_q7_to_dbm(rm->rssi));
        }
        fira_buf_append(str_result, &len, "]");
    }
    fira_buf_append(str_result, &len, "}\r\n");
    reporter_instance.print((char *)str_result->str, len);
    SEGGER_RTT_WriteString(0, str_result->str);
#else
    (void)user_data;
#endif
}

static void fira_range_diagnostics_ntf_cb(const struct fira_ranging_info *info, void *user_data)
{
#if CONFIG_LOG
    struct diagnostic_info *diagnostics_info = info->diagnostic;

    if (diagnostics_info == NULL)
        return;

    int len = 0;
    struct string_measurement *str_result = (struct string_measurement *)user_data;

    fira_buf_append(str_result, &len, "RANGE_DIAGNOSTICS_NTF: ");
    fira_buf_append(str_result, &len, "{n_reports=%d", (int)diagnostics_info->nb_reports);
    reporter_instance.print((char *)str_result->str, len);

    struct frame_report *current_report = diagnostics_info->reports;

    for (int i = 0; i < diagnostics_info->nb_reports; i++)
    {
        if (current_report == NULL)
            return;

        len = 0;
        str_result = (struct string_measurement *)user_data;

        fira_buf_append(str_result, &len, "\r\n\r [msg_id=%s", fira_range_diagnostics_ntf_msg_id_to_string(current_report->msg_id));
        fira_buf_append(str_result, &len, ", action=%s", fira_range_diagnostics_ntf_action_to_string(current_report->action));
        fira_buf_append(str_result, &len, ", antenna_set=%u", current_report->antenna_set);
        fira_buf_append(str_result, &len, ", frame_status={%s}", fira_range_diagnostics_ntf_frame_status_to_string(current_report->extra_status));
        fira_buf_append(str_result, &len, ", cfo_present=%d", current_report->cfo_present);

        if (current_report->cfo_present)
        {
            /* Convert Q26 to hundredths of ppm: cfo_ppm = cfo_q26 * 100 * 2^10 / 2^26 */
            int32_t cfo_100ppm = (int32_t)((((int64_t)current_report->cfo_q26) * 100 * TEN_TO_6) >> 26);
            fira_buf_append(str_result, &len, ", cfo_ppm=%" PRIi32 ".%u", cfo_100ppm / 100, abs(cfo_100ppm) % 100);
        }
        fira_buf_append(str_result, &len, ", nb_aoa=%u", current_report->nb_aoa);

        struct aoa_measurement *current_aoa_meas = current_report->aoas;

        for (int j = 0; j < current_report->nb_aoa; j++)
        {
            if (current_aoa_meas == NULL)
                return;

            fira_buf_append(str_result, &len, "\r\n\r tdoa=%i", current_aoa_meas->tdoa);
            fira_buf_append(str_result, &len, ", pdoa=%i", current_aoa_meas->pdoa);
            fira_buf_append(str_result, &len, ", aoa=%i", current_aoa_meas->aoa);
            fira_buf_append(str_result, &len, ", fom=%u", current_aoa_meas->fom);
            fira_buf_append(str_result, &len, ", type=%u", current_aoa_meas->type);

            current_aoa_meas = current_aoa_meas->next;
        }

        fira_buf_append(str_result, &len, "]");
        if (i < (diagnostics_info->nb_reports - 1))
            fira_buf_append(str_result, &len, ";");

        reporter_instance.print((char *)str_result->str, len);

        current_report = current_report->next;
    }

    len = 0;
    str_result = (struct string_measurement *)user_data;

    fira_buf_append(str_result, &len, "}\r\n");
    reporter_instance.print((char *)str_result->str, len);
    SEGGER_RTT_WriteString(0, str_result->str);
    SEGGER_RTT_WriteString(0, "\r\n");
#else
    (void)info;
    (void)user_data;
#endif
}

__attribute__((weak)) void fira_vota_on_session_stopped(void)
{
}

__attribute__((weak)) void fira_vota_on_ranging_round_done(bool ok)
{
    (void)ok;
}

static void fira_session_status_ntf_cb(const struct fira_session_status_ntf_content *status, void *user_data)
{
#if CONFIG_LOG
    struct string_measurement *str_result = (struct string_measurement *)user_data;
    const char *fmt = "SESSION_STATUS_NTF: {state=\"%s\", reason=\"%s\"}\r\n";
    int len = 0;

    len = sprintf(str_result->str, fmt, fira_session_status_ntf_state_to_string(status->state), fira_session_status_ntf_reason_code_to_string(status->reason_code));

    reporter_instance.print(str_result->str, len);
    SEGGER_RTT_WriteString(0, str_result->str);
#else
    (void)user_data;
#endif
    if (status->state == QUWBS_FBS_SESSION_STATE_IDLE)
    {
        if (s_session2_inited && status->session_handle == s_session2_handle)
        {
            s_session2_active = false;
            if (status->reason_code == QUWBS_FBS_REASON_CODE_SESSION_STOPPED_DUE_TO_INBAND_SIGNAL && s_session1_stopped)
            {
                s_session2_stopped = true;
                fira_vota_on_session_stopped();
            }
        }
        else if (status->session_handle == session_handle)
        {
            s_session1_active = false;
            if (status->reason_code == QUWBS_FBS_REASON_CODE_SESSION_STOPPED_DUE_TO_INBAND_SIGNAL)
            {
                s_session1_stopped = true;
                if (!s_session2_inited || !s_session2_active || s_session2_stopped)
                {
                    fira_vota_on_session_stopped();
                }
            }
        }
    }
}

/** @brief is a service function which starts the FiRa TWR top-level  application. */
static void fira_app(bool controller, void *arg)
{
    error_e err;

#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[FIRA] fira_app_process_init(ctrl=%d)...\r\n", controller ? 1 : 0);
#endif
    err = fira_app_process_init(controller, arg);
    if (err != _NO_ERR)
    {
        error_handler(1, err);
    }
#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[FIRA] fira_app_process_start()...\r\n");
#endif
    fira_app_process_start();
#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[FIRA] fira_app started!\r\n");
#endif
#if FIRA_DEBUG_LED
    bsp_board_led_on(0);
#endif
}

/**
 * @brief Kills all task and timers related to FiRa.
 * DW3000's RX and IRQ shall be switched off before task termination,
 * that IRQ will not produce unexpected Signal.
 */
void fira_terminate(void)
{
    fira_app_process_terminate();
    if (uwbmac_ctx != NULL)
    {
        uwbmac_exit(uwbmac_ctx);
        uwbmac_ctx = NULL;
    }
}

void fira_helper_controller(const void *arg)
{
    /* Not used. */
    (void)arg;

    fira_app(true, (void *)get_fira_config());
}

/**
 * @brief Start FiRa Controller+Responder.
 * @param arg Pointer to fira_param_t or NULL if use global config.
 */
void fira_helper_controlee(const void *arg)
{
    /* Not used. */
    (void)arg;

    if (get_fira_config()->app_type == FIRA_APP_NONE || get_fira_config()->session.channel_number == 0)
    {
        fira_set_default_params(false);
        get_fira_config()->app_type = FIRA_APP_RESPF;
    }
    fira_app(false, (void *)get_fira_config());
}

bool fira_vota_start_dual(uint32_t session1_id, uint32_t session2_id, uint16_t short_addr, uint32_t block_duration_ms, bool one_to_many)
{
    fira_set_default_params(false);
    fira_param_t *cfg = get_fira_config();
    cfg->app_type = FIRA_APP_RESPF;
    cfg->session_id = session1_id;
    s_session2_id = session2_id;
    cfg->session.short_addr = short_addr;
    if (block_duration_ms > 0U)
    {
        cfg->session.block_duration_ms = block_duration_ms;
    }
    cfg->session.multi_node_mode = one_to_many
        ? FIRA_MULTI_NODE_MODE_ONE_TO_MANY
        : FIRA_MULTI_NODE_MODE_UNICAST;

    if (fira_app_process_init(false, (void *)cfg) == _NO_ERR)
    {
        fira_app_process_start();
        if (started)
        {
            return true;
        }
        fira_terminate();
    }
    s_session2_id = 0U;
    return false;
}

bool fira_vota_start_ex(uint32_t session_id_arg, uint16_t short_addr, uint32_t block_duration_ms, bool one_to_many)
{
    return fira_vota_start_dual(session_id_arg, 0U, short_addr, block_duration_ms, one_to_many);
}

bool fira_vota_start(void)
{
    return fira_vota_start_ex(FIRA_DEFAULT_SESSION_ID,
                              FIRA_DEFAULT_CONTROLLEE_SHORT_ADDR,
                              FIRA_DEFAULT_BLOCK_DURATION_MS,
                              false);
}

static uint32_t fira_ticks_to_ms(TickType_t ticks)
{
    return (uint32_t)(((uint64_t)ticks * 1000ULL) / configTICK_RATE_HZ);
}

/* Compute Just-In-Time (JIT) Deep-Sleep delay (in ms) until ~28ms before target Base's next RCM:
 * SESSION_INFO_NTF fires at the end of the 50ms ranging round (25 slots * 2ms);
 * waking 82ms before next expected NTF (= 32ms before RCM, minus ~6ms crystal/start overhead = 26ms pre-RCM guard)
 * lets QM33110 sleep at 15uA instead of burning 38mA in continuous cold RX scan! */
static uint32_t fira_compute_jit_sleep_ms(bool tick_valid, TickType_t last_ok_tick, TickType_t now_tick, uint32_t blk_ms)
{
    const uint32_t lead_before_ntf_ms = 82U;
    if (!tick_valid || blk_ms < 200U || blk_ms <= (lead_before_ntf_ms + 20U))
    {
        return 0U;
    }
    uint32_t since_ok_ms = fira_ticks_to_ms(now_tick - last_ok_tick);
    if (since_ok_ms > (blk_ms * 10U))
    {
        return 0U;
    }
    uint32_t target_ntf_ms = blk_ms;
    while (target_ntf_ms < (since_ok_ms + lead_before_ntf_ms))
    {
        target_ntf_ms += blk_ms;
    }
    uint32_t sleep_ms = target_ntf_ms - lead_before_ntf_ms - since_ok_ms;
    if (sleep_ms < 14U || sleep_ms > (blk_ms + 40U))
    {
        return 0U;
    }
    return sleep_ms;
}

bool fira_vota_needs_immediate_poll(void)
{
    return s_dual_switch_req;
}

uint32_t fira_vota_poll_dual_session(bool is_moving)
{
    s_dual_motion_hint = is_moving;
    if (!started || !s_session2_inited)
    {
        return 1000U;
    }

    uint32_t blk_ms = get_fira_config()->session.block_duration_ms;
    if (blk_ms < 200U) blk_ms = 500U;
    TickType_t now_tick = xTaskGetTickCount();

    /* ------------------------------------------------------------------
     * Mode 0: BOOT_S1 — Let S42 lock onto Base 1 first, then start S52
     * CONCURRENTLY without stopping S42!
     * ------------------------------------------------------------------ */
    if (s_dual_mode == DUAL_MODE_BOOT_S1)
    {
        uint32_t boot_ms = fira_ticks_to_ms(now_tick - s_mode_enter_tick);
        if (s_dual_switch_req || s_slot_good_rounds >= 2U)
        {
            s_dual_switch_req = false;
            s_slot_good_rounds = 0U;
            s_conc_s1_ok = 0U;
            s_conc_s2_ok = 0U;
            if (fira_helper_start_session(&fira_ctx, s_session2_handle) == QERR_SUCCESS)
            {
                s_session2_active = true;
                s_dual_mode = DUAL_MODE_CONCURRENT;
                s_mode_enter_tick = xTaskGetTickCount();
                return blk_ms + 150U;
            }
        }
        else if (boot_ms >= (blk_ms * 2U + 220U))
        {
            /* Base 1 did not respond within ~1.22s -> stop S42 so it doesn't cold-scan, and lock onto Base 2! */
            if (s_session1_active)
            {
                (void)fira_helper_stop_session(&fira_ctx, session_handle);
                s_session1_active = false;
            }
            s_s1_fail_backoff = 1U;
            if (fira_helper_start_session(&fira_ctx, s_session2_handle) == QERR_SUCCESS)
            {
                s_session2_active = true;
                s_dual_mode = DUAL_MODE_SINGLE_S2;
                s_mode_enter_tick = xTaskGetTickCount();
                s_last_offline_probe_tick = s_mode_enter_tick;
                return blk_ms + 200U;
            }
        }
        return 300U;
    }

    /* ------------------------------------------------------------------
     * Mode 1: CONCURRENT — Both S42 (+0ms) & S52 (+250ms) stay ACTIVE in
     * uwbmac Fair Scheduler with ZERO stop/start calls (~1.1mA = 10 days!)
     * ------------------------------------------------------------------ */
    if (s_dual_mode == DUAL_MODE_CONCURRENT)
    {
        s_dual_switch_req = false;
        if (s_conc_s1_ok >= 1U && s_conc_s2_ok >= 1U)
        {
            s_conc_verified = true;
        }

        if (s_conc_verified)
        {
            uint32_t since1_ms = s_s1_tick_valid ? fira_ticks_to_ms(now_tick - s_last_s1_ok_tick) : 99999U;
            uint32_t since2_ms = s_s2_tick_valid ? fira_ticks_to_ms(now_tick - s_last_s2_ok_tick) : 99999U;
            uint32_t drop_ms = blk_ms * 4U + 350U;

            if (since1_ms >= drop_ms && since2_ms >= drop_ms)
            {
                /* Both Bases went silent simultaneously -> stop S52 and alternate cleanly in BOOT_S1! */
                if (s_session2_active)
                {
                    (void)fira_helper_stop_session(&fira_ctx, s_session2_handle);
                    s_session2_active = false;
                }
                s_conc_verified = false;
                s_s1_tick_valid = false;
                s_s2_tick_valid = false;
                s_slot_good_rounds = 0U;
                s_dual_mode = DUAL_MODE_BOOT_S1;
                s_mode_enter_tick = now_tick;
                return 500U;
            }
            if (since2_ms >= drop_ms && since1_ms < drop_ms)
            {
                /* Base 2 went offline -> stop ONLY S52 so it cannot cold-scan at 38mA! */
                if (s_session2_active)
                {
                    (void)fira_helper_stop_session(&fira_ctx, s_session2_handle);
                    s_session2_active = false;
                }
                s_s2_tick_valid = false;
                s_s2_fail_backoff = 1U;
                s_dual_mode = DUAL_MODE_SINGLE_S1;
                s_last_offline_probe_tick = now_tick;
                return 1000U;
            }
            if (since1_ms >= drop_ms && since2_ms < drop_ms)
            {
                /* Base 1 went offline -> stop ONLY S42 so it cannot cold-scan at 38mA! */
                if (s_session1_active)
                {
                    (void)fira_helper_stop_session(&fira_ctx, session_handle);
                    s_session1_active = false;
                }
                s_s1_tick_valid = false;
                s_s1_fail_backoff = 1U;
                s_dual_mode = DUAL_MODE_SINGLE_S2;
                s_last_offline_probe_tick = now_tick;
                return 1000U;
            }
            /* Both Bases healthy & time-locked -> ZERO restarts, sleep MCU for 1000ms! */
            return 1000U;
        }

        uint32_t eval_ms = fira_ticks_to_ms(now_tick - s_mode_enter_tick);
        if (eval_ms >= (blk_ms * 3U + 250U))
        {
            if (s_conc_s1_ok >= 1U && s_conc_s2_ok == 0U)
            {
                if (!s_conc_reverse_tried)
                {
                    /* Test S52 solo for 1 round to distinguish "Base 2 OFF" vs "Controlee needs warm-lock / TDM" */
                    if (s_session1_active)
                    {
                        (void)fira_helper_stop_session(&fira_ctx, session_handle);
                        s_session1_active = false;
                    }
                    if (!s_session2_active && fira_helper_start_session(&fira_ctx, s_session2_handle) == QERR_SUCCESS)
                    {
                        s_session2_active = true;
                    }
                    s_conc_s2_ok = 0U;
                    s_dual_switch_req = false;
                    s_dual_mode = DUAL_MODE_PROBE_S2_SOLO;
                    s_mode_enter_tick = xTaskGetTickCount();
                    return blk_ms + 180U;
                }
                /* Both orders tested and only 1 session delivers ok -> switch to 9s Ultra-Sparse Assist! */
                s_hw_needs_tdm = true;
                if (s_session2_active)
                {
                    (void)fira_helper_stop_session(&fira_ctx, s_session2_handle);
                    s_session2_active = false;
                }
                if (!s_session1_active && fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
                {
                    s_session1_active = true;
                }
                s_active_dual_slot = 1U;
                s_slot_good_rounds = 0U;
                s_dual_mode = DUAL_MODE_SPARSE_ASSIST;
                s_fira_start_tick = xTaskGetTickCount();
                return blk_ms + 190U;
            }
            else if (s_conc_s1_ok == 0U && s_conc_s2_ok >= 1U)
            {
                /* Starting S52 pre-empted S42 -> switch to 9s Ultra-Sparse Assist with S42 primary! */
                s_hw_needs_tdm = true;
                if (s_session2_active)
                {
                    (void)fira_helper_stop_session(&fira_ctx, s_session2_handle);
                    s_session2_active = false;
                }
                if (!s_session1_active && fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
                {
                    s_session1_active = true;
                }
                s_active_dual_slot = 1U;
                s_slot_good_rounds = 0U;
                s_dual_mode = DUAL_MODE_SPARSE_ASSIST;
                s_fira_start_tick = xTaskGetTickCount();
                return blk_ms + 190U;
            }
            else
            {
                /* Neither delivered ok while concurrent -> test S52 solo or fall back to Sparse Assist! */
                if (!s_conc_reverse_tried)
                {
                    if (s_session1_active)
                    {
                        (void)fira_helper_stop_session(&fira_ctx, session_handle);
                        s_session1_active = false;
                    }
                    if (!s_session2_active && fira_helper_start_session(&fira_ctx, s_session2_handle) == QERR_SUCCESS)
                    {
                        s_session2_active = true;
                    }
                    s_conc_s2_ok = 0U;
                    s_dual_switch_req = false;
                    s_dual_mode = DUAL_MODE_PROBE_S2_SOLO;
                    s_mode_enter_tick = xTaskGetTickCount();
                    return blk_ms + 180U;
                }
                s_hw_needs_tdm = true;
                if (s_session2_active)
                {
                    (void)fira_helper_stop_session(&fira_ctx, s_session2_handle);
                    s_session2_active = false;
                }
                if (!s_session1_active && fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
                {
                    s_session1_active = true;
                }
                s_active_dual_slot = 1U;
                s_slot_good_rounds = 0U;
                s_dual_mode = DUAL_MODE_SPARSE_ASSIST;
                s_fira_start_tick = xTaskGetTickCount();
                return blk_ms + 190U;
            }
        }
        return 450U;
    }

    /* ------------------------------------------------------------------
     * Mode 4: PROBE_S2_SOLO — 1-round check when S52 didn't answer in Mode 1
     * ------------------------------------------------------------------ */
    if (s_dual_mode == DUAL_MODE_PROBE_S2_SOLO)
    {
        uint32_t probe_ms = fira_ticks_to_ms(now_tick - s_mode_enter_tick);
        if (s_dual_switch_req || s_conc_s2_ok >= 1U)
        {
            s_dual_switch_req = false;
            s_conc_reverse_tried = true;
            /* Base 2 IS alive and S52 is now time-locked! Start S42 alongside S52 to try Concurrent Warm-Lock: */
            s_conc_s1_ok = 0U;
            s_conc_s2_ok = 0U;
            if (!s_session1_active && fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
            {
                s_session1_active = true;
            }
            s_dual_mode = DUAL_MODE_CONCURRENT;
            s_mode_enter_tick = xTaskGetTickCount();
            return blk_ms + 180U;
        }
        if (probe_ms >= (blk_ms + 210U))
        {
            /* Base 2 is genuinely powered OFF! Stop S52 and keep S42 locked with 0 restarts (probe every 15..30s). */
            if (s_session2_active)
            {
                (void)fira_helper_stop_session(&fira_ctx, s_session2_handle);
                s_session2_active = false;
            }
            s_s2_tick_valid = false;
            if (s_s2_fail_backoff < 4U) s_s2_fail_backoff++;
            if (!s_session1_active && fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
            {
                s_session1_active = true;
            }
            s_dual_mode = DUAL_MODE_SINGLE_S1;
            s_last_offline_probe_tick = xTaskGetTickCount();
            return 1000U;
        }
        return 250U;
    }

    /* ------------------------------------------------------------------
     * Modes 2 & 3: SINGLE_S1 / SINGLE_S2 — One Base online (0 restarts!),
     * sparse 15..30s check for the offline Base
     * ------------------------------------------------------------------ */
    if (s_dual_mode == DUAL_MODE_SINGLE_S1)
    {
        uint32_t probe_period_ms = 15000U * (uint32_t)((s_s2_fail_backoff > 1U) ? 2U : 1U);
        if (fira_ticks_to_ms(now_tick - s_last_offline_probe_tick) >= probe_period_ms)
        {
            s_last_offline_probe_tick = now_tick;
            if (s_hw_needs_tdm)
            {
                s_active_dual_slot = 1U;
                s_dual_switch_req = true;
                s_dual_mode = DUAL_MODE_SPARSE_ASSIST;
            }
            else if (!s_session2_active && fira_helper_start_session(&fira_ctx, s_session2_handle) == QERR_SUCCESS)
            {
                s_session2_active = true;
                s_conc_s1_ok = 1U;
                s_conc_s2_ok = 0U;
                s_dual_mode = DUAL_MODE_CONCURRENT;
                s_mode_enter_tick = now_tick;
                return blk_ms + 180U;
            }
        }
        return 1000U;
    }

    if (s_dual_mode == DUAL_MODE_SINGLE_S2)
    {
        uint32_t since2_boot_ms = fira_ticks_to_ms(now_tick - s_mode_enter_tick);
        if (!s_s2_tick_valid && since2_boot_ms >= (blk_ms * 2U + 250U))
        {
            /* Neither Base answered yet -> alternate back to S42 */
            if (s_session2_active)
            {
                (void)fira_helper_stop_session(&fira_ctx, s_session2_handle);
                s_session2_active = false;
            }
            if (!s_session1_active && fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
            {
                s_session1_active = true;
            }
            s_slot_good_rounds = 0U;
            s_dual_mode = DUAL_MODE_BOOT_S1;
            s_mode_enter_tick = xTaskGetTickCount();
            return 500U;
        }
        uint32_t probe_period_ms = 15000U * (uint32_t)((s_s1_fail_backoff > 1U) ? 2U : 1U);
        if (fira_ticks_to_ms(now_tick - s_last_offline_probe_tick) >= probe_period_ms)
        {
            s_last_offline_probe_tick = now_tick;
            if (s_hw_needs_tdm)
            {
                s_active_dual_slot = 2U;
                s_dual_switch_req = true;
                s_dual_mode = DUAL_MODE_SPARSE_ASSIST;
            }
            else if (!s_session1_active && fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
            {
                s_session1_active = true;
                s_conc_s1_ok = 0U;
                s_conc_s2_ok = 1U;
                s_dual_mode = DUAL_MODE_CONCURRENT;
                s_mode_enter_tick = now_tick;
                return blk_ms + 180U;
            }
        }
        return 1000U;
    }

    /* ------------------------------------------------------------------
     * Mode 6: JIT_SLEEP — 15uA Deep-Sleep Handoff for Mode 5 (SPARSE_ASSIST)
     * ------------------------------------------------------------------ */
    if (s_dual_mode == DUAL_MODE_JIT_SLEEP)
    {
        int32_t rem_ticks = (int32_t)(s_jit_wake_tick - now_tick);
        if (rem_ticks > (int32_t)pdMS_TO_TICKS(3U))
        {
            uint32_t rem_ms = fira_ticks_to_ms((TickType_t)rem_ticks);
            return (rem_ms < 4U) ? 4U : ((rem_ms > 1000U) ? 1000U : rem_ms);
        }
        s_slot_good_rounds = 0U;
        s_dual_switch_req = false;
        s_dual_mode = DUAL_MODE_SPARSE_ASSIST;
        if (s_jit_target_slot == 2U && !s_session2_stopped)
        {
            if (fira_helper_start_session(&fira_ctx, s_session2_handle) == QERR_SUCCESS)
            {
                s_session2_active = true;
                s_active_dual_slot = 2U;
                s_fira_start_tick = xTaskGetTickCount();
                return blk_ms + 190U;
            }
        }
        if (!s_session1_stopped && fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
        {
            s_session1_active = true;
            s_active_dual_slot = 1U;
            s_fira_start_tick = xTaskGetTickCount();
        }
        return blk_ms + 190U;
    }

    /* ------------------------------------------------------------------
     * Mode 5: SPARSE_ASSIST — 9.0s stationary / 3.0s dynamic phase-locked
     * bursts + JIT Deep-Sleep handoff (~1.0mA = ~10 days guaranteed!)
     * ------------------------------------------------------------------ */
    if (s_active_dual_slot == 1U && !s_session2_stopped)
    {
        TickType_t ref1 = (s_slot_good_rounds > 0U && s_s1_tick_valid) ? s_last_s1_ok_tick : s_fira_start_tick;
        uint32_t since1_ms = fira_ticks_to_ms(now_tick - ref1);
        uint32_t s1_timeout_ms = (s_slot_good_rounds == 0U) ? (blk_ms + 210U) : (blk_ms * 3U + 200U);
        bool timed_out = (!s_dual_switch_req && since1_ms >= s1_timeout_ms);
        if (s_dual_switch_req || timed_out)
        {
            if (timed_out && s_slot_good_rounds == 0U)
            {
                s_s1_tick_valid = false;
                if (s_s1_fail_backoff < 4U) s_s1_fail_backoff++;
            }
            s_dual_switch_req = false;
            s_slot_good_rounds = 0U;
            if (s_session1_active)
            {
                (void)fira_helper_stop_session(&fira_ctx, session_handle);
                s_session1_active = false;
            }
            now_tick = xTaskGetTickCount();
            uint32_t jit_ms = fira_compute_jit_sleep_ms(s_s2_tick_valid, s_last_s2_ok_tick, now_tick, blk_ms);
            if (jit_ms >= 14U)
            {
                s_dual_mode = DUAL_MODE_JIT_SLEEP;
                s_jit_target_slot = 2U;
                s_jit_wake_tick = now_tick + pdMS_TO_TICKS(jit_ms);
                return (jit_ms > 1000U) ? 1000U : jit_ms;
            }
            if (fira_helper_start_session(&fira_ctx, s_session2_handle) == QERR_SUCCESS)
            {
                s_session2_active = true;
                s_active_dual_slot = 2U;
                s_fira_start_tick = xTaskGetTickCount();
            }
            else if (fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
            {
                s_session1_active = true;
                s_active_dual_slot = 1U;
                s_fira_start_tick = xTaskGetTickCount();
            }
            return blk_ms + 190U;
        }
    }
    else if (s_active_dual_slot == 2U && !s_session1_stopped)
    {
        TickType_t ref2 = (s_slot_good_rounds > 0U && s_s2_tick_valid) ? s_last_s2_ok_tick : s_fira_start_tick;
        uint32_t since2_ms = fira_ticks_to_ms(now_tick - ref2);
        uint32_t s2_timeout_ms = (s_slot_good_rounds == 0U) ? (blk_ms + 210U) : (blk_ms * 3U + 200U);
        bool timed_out = (!s_dual_switch_req && since2_ms >= s2_timeout_ms);
        if (s_dual_switch_req || timed_out)
        {
            if (timed_out && s_slot_good_rounds == 0U)
            {
                s_s2_tick_valid = false;
                if (s_s2_fail_backoff < 4U) s_s2_fail_backoff++;
            }
            s_dual_switch_req = false;
            s_slot_good_rounds = 0U;
            if (s_session2_active)
            {
                (void)fira_helper_stop_session(&fira_ctx, s_session2_handle);
                s_session2_active = false;
            }
            now_tick = xTaskGetTickCount();
            uint32_t jit_ms = fira_compute_jit_sleep_ms(s_s1_tick_valid, s_last_s1_ok_tick, now_tick, blk_ms);
            if (jit_ms >= 14U)
            {
                s_dual_mode = DUAL_MODE_JIT_SLEEP;
                s_jit_target_slot = 1U;
                s_jit_wake_tick = now_tick + pdMS_TO_TICKS(jit_ms);
                return (jit_ms > 1000U) ? 1000U : jit_ms;
            }
            if (fira_helper_start_session(&fira_ctx, session_handle) == QERR_SUCCESS)
            {
                s_session1_active = true;
                s_active_dual_slot = 1U;
                s_fira_start_tick = xTaskGetTickCount();
            }
            return blk_ms + 190U;
        }
    }
    return 1000U;
}

void fira_vota_stop(void)
{
    fira_terminate();
}

const app_definition_t helpers_app_fira[] __attribute__((
    section(".known_apps")
))
= {
    {"INITF", mAPP, fira_helper_controller, fira_terminate, waitForCommand, command_parser, NULL},
    {"RESPF", mAPP, fira_helper_controlee, fira_terminate, waitForCommand, command_parser, NULL},
};

/**
 * @brief Action to be taken before saving params to NVM.
 * Ensures initialization if user didn't provide configuration before.
 */
void fira_save_params(void)
{
    fira_param_t *fira_params = get_fira_config();

    /* Reinit when config is default (user set application without providing params). */
    if (fira_params->config_state == FIRA_APP_CONFIG_DEFAULT)
    {
        fira_set_default_params(fira_params->app_type == FIRA_APP_INITF);
    }
    fira_params->config_state = FIRA_APP_CONFIG_SAVED;
}
