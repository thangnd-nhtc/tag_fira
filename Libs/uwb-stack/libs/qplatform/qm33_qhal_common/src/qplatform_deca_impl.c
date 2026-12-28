/*
 * SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *
 * SPDX-License-Identifier: LicenseRef-Qorvo-2
 */

#include "deca_device_api.h"
#include "qplatform.h"
#include "qplatform_internal.h"
#include "qtime.h"

/* Declare platform specific functions to be used by decadriver. Declared in deca_device_api.h */

void deca_sleep(unsigned int time_ms)
{
	qtime_msleep(time_ms);
}

void deca_usleep(unsigned long time_us)
{
	qtime_usleep(time_us);
}

decaIrqStatus_t decamutexon(void)
{
	/* Single-task DWT access in tag_fira (dwt_isr is unused).
	 * Must NOT call qplatform_uwb_interrupt_disable/enable here, otherwise
	 * any DWT read while DW_IRQ (P1.01) is HIGH unregisters tag_fira's low-power
	 * PORT wake handler and installs high-power dwt_isr()! */
	return 0;
}

void decamutexoff(decaIrqStatus_t s)
{
	(void)s;
}
