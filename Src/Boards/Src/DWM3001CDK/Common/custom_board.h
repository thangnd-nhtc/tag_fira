/**
 * @file      custom_board.h
 *
 * @brief     Pin mapping description for DWM3001CDK
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "nrf_gpio.h"
#include "nrf_spim.h"

/* LEDs definitions for PCA10056. */
#define LEDS_NUMBER 2

/* If AOA chip is populated on the PCB without second antenna, this shall be set to (1). */
#define AOA_CHIP_ON_NON_AOA_PCB (0)

#define LED_1                   NRF_GPIO_PIN_MAP(1, 9)  /* VOTA_ECARD LED1 */
#define LED_2                   NRF_GPIO_PIN_MAP(0, 7)  /* VOTA_ECARD LED2 */
#define LED_START               LED_1
#define LED_STOP                LED_2

#define LEDS_ACTIVE_STATE       1

#define LEDS_LIST                  \
    {                              \
        LED_1, LED_2               \
    }

#define LEDS_INV_MASK        0

#define BSP_LED_0            41
#define BSP_LED_1            7

#define BUTTONS_NUMBER       0
#define BUTTONS_ACTIVE_STATE 0
#define BUTTONS_LIST         {}

#define RX_PIN_NUMBER  0xFFFFFFFF
#define TX_PIN_NUMBER  0xFFFFFFFF
#define CTS_PIN_NUMBER (-1)
#define RTS_PIN_NUMBER (-1)
#define HWFC           false


#define LED_ERROR      BSP_LED_1
/* UART symbolic constants. */
#define UART_0_TX_PIN TX_PIN_NUMBER
#define UART_0_RX_PIN RX_PIN_NUMBER

#ifdef __cplusplus
}
#endif
