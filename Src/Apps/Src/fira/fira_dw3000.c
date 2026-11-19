/**
 * @file      fira_dw3000.c
 *
 * @brief     FiRa for DW3000
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024-2025 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#include <stdio.h>

#include "common_fira.h"
#include "llhw.h"
#include "qplatform.h"
#if CONFIG_LOG
#include "SEGGER_RTT.h"
#endif

extern struct l1_config_platform_ops l1_config_platform_ops;

enum qerr fira_uwb_mcps_init(struct uwbmac_context **uwbmac_ctx)
{
    enum qerr r;

    r = qplatform_init();
#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[MCPS] qplatform_init r=%d\r\n", r);
#endif
    if (r != QERR_SUCCESS)
        return r;

    r = l1_config_init(&l1_config_platform_ops);
#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[MCPS] l1_config_init r=%d\r\n", r);
    if (r == QERR_SUCCESS) {
        extern int l1_config_read_key(const char *key, void *value, size_t length);
        extern enum qerr qotp_read(uint32_t address, uint32_t *data, size_t length);
        uint8_t xt = 0xFF;
        uint32_t otp_xt = 0, otp_rev = 0;
        int rx = l1_config_read_key("xtal_trim", &xt, sizeof(xt));
        qotp_read(0x1E, &otp_xt, 1);
        qotp_read(0x1F, &otp_rev, 1);
        SEGGER_RTT_printf(0, "[L1] xtal_trim=%u (r=%d) otp_xt=0x%08X otp_rev=0x%08X\r\n",
                          (unsigned)xt, rx, (unsigned)otp_xt, (unsigned)otp_rev);
    }
#endif
    if (r != QERR_SUCCESS)
        goto deinit_qplatform;

    r = llhw_init();
#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[MCPS] llhw_init r=%d\r\n", r);
#endif
    if (r != QERR_SUCCESS)
        goto deinit_l1_config;

    r = uwbmac_init(uwbmac_ctx);
#if CONFIG_LOG
    SEGGER_RTT_printf(0, "[MCPS] uwbmac_init r=%d\r\n", r);
#endif

    if (r == QERR_SUCCESS)
        goto exit;

    llhw_deinit();
deinit_l1_config:
    l1_config_deinit();
deinit_qplatform:
    qplatform_deinit();
exit:
    return r;
}

void fira_uwb_mcps_deinit(struct uwbmac_context *uwbmac_ctx)
{
    llhw_deinit();
    l1_config_deinit();
    qplatform_deinit();
}
