/**
 * @file      main.c
 *
 * @brief     FreeRTOS main
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024-2025 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#include "qos.h"
#include "thisBoard.h"
#include "EventManager.h"
#include "controlTask.h"
#include "HAL_error.h"
#include "flushTask.h"
#include "defaultTask.h"
#include <stddef.h>
#if CONFIG_LOG
#include <log_processing.h>
#include "SEGGER_RTT.h"
#include "nrf.h"
#endif

int main(void)
{
    BoardInit();
#if CONFIG_LOG
    SEGGER_RTT_Init();
    SEGGER_RTT_printf(0, "\r\n=== VOTA ISP3080 BOOT (RESETREAS=0x%08X) ===\r\n", (unsigned)NRF_POWER->RESETREAS);
    NRF_POWER->RESETREAS = 0xFFFFFFFF;
    /* Start Log processing task, right after configuring clock sources. */
    create_log_processing_task();
#endif
    AppConfigInit();
    EventManagerInit();
    board_interface_init();

    DefaultTaskInit();
    FlushTaskInit();
    ControlTaskInit();
    /* Start scheduler. */
    qos_start();

    /* We should never get here as control is now taken by the scheduler. */
    while (1)
    {
    }

    return 0;
}
