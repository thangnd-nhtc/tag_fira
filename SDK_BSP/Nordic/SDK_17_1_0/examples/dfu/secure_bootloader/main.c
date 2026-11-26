/**
 * Copyright (c) 2016 - 2021, Nordic Semiconductor ASA
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form, except as embedded into a Nordic
 *    Semiconductor ASA integrated circuit in a product or a software update for
 *    such product, must reproduce the above copyright notice, this list of
 *    conditions and the following disclaimer in the documentation and/or other
 *    materials provided with the distribution.
 *
 * 3. Neither the name of Nordic Semiconductor ASA nor the names of its
 *    contributors may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * 4. This software, with or without modification, must only be used with a
 *    Nordic Semiconductor ASA integrated circuit.
 *
 * 5. Any software provided in binary form under this license must not be reverse
 *    engineered, decompiled, modified and/or disassembled.
 *
 * THIS SOFTWARE IS PROVIDED BY NORDIC SEMICONDUCTOR ASA "AS IS" AND ANY EXPRESS
 * OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL NORDIC SEMICONDUCTOR ASA OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
 * GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
 * OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */
/** @file
 *
 * @defgroup bootloader_secure_ble main.c
 * @{
 * @ingroup dfu_bootloader_api
 * @brief Bootloader project main file for secure DFU.
 *
 */

//#include <stdint.h>
//#include "boards.h"
//#include "nrf_mbr.h"
//#include "nrf_bootloader.h"
//#include "nrf_bootloader_app_start.h"
//#include "nrf_bootloader_dfu_timers.h"
//#include "nrf_dfu.h"
//#include "nrf_log.h"
//#include "nrf_log_ctrl.h"
//#include "nrf_log_default_backends.h"
//#include "app_error.h"
//#include "app_error_weak.h"
//#include "nrf_bootloader_info.h"
//#include "nrf_delay.h"

//static void on_error(void)
//{
//    NRF_LOG_FINAL_FLUSH();

//#if NRF_MODULE_ENABLED(NRF_LOG_BACKEND_RTT)
//    // To allow the buffer to be flushed by the host.
//    nrf_delay_ms(100);
//#endif
//#ifdef NRF_DFU_DEBUG_VERSION
//    NRF_BREAKPOINT_COND;
//#endif
//    NVIC_SystemReset();
//}


//void app_error_handler(uint32_t error_code, uint32_t line_num, const uint8_t * p_file_name)
//{
//    NRF_LOG_ERROR("%s:%d", p_file_name, line_num);
//    on_error();
//}


//void app_error_fault_handler(uint32_t id, uint32_t pc, uint32_t info)
//{
//    NRF_LOG_ERROR("Received a fault! id: 0x%08x, pc: 0x%08x, info: 0x%08x", id, pc, info);
//    on_error();
//}


//void app_error_handler_bare(uint32_t error_code)
//{
//    NRF_LOG_ERROR("Received an error: 0x%08x!", error_code);
//    on_error();
//}

///**
// * @brief Function notifies certain events in DFU process.
// */
//static void dfu_observer(nrf_dfu_evt_type_t evt_type)
//{
//    switch (evt_type)
//    {
//        case NRF_DFU_EVT_DFU_FAILED:
//        case NRF_DFU_EVT_DFU_ABORTED:
//        case NRF_DFU_EVT_DFU_INITIALIZED:
//            bsp_board_init(BSP_INIT_LEDS);
//            bsp_board_led_on(BSP_BOARD_LED_0);
//            bsp_board_led_on(BSP_BOARD_LED_1);
//            bsp_board_led_off(BSP_BOARD_LED_2);
//            break;
//        case NRF_DFU_EVT_TRANSPORT_ACTIVATED:
//            bsp_board_led_off(BSP_BOARD_LED_1);
//            bsp_board_led_on(BSP_BOARD_LED_2);
//            break;
//        case NRF_DFU_EVT_DFU_STARTED:
//            break;
//        default:
//            break;
//    }
//}


///**@brief Function for application main entry. */
//int main(void)
//{
//    uint32_t ret_val;

//    // Must happen before flash protection is applied, since it edits a protected page.
//    nrf_bootloader_mbr_addrs_populate();

//    // Protect MBR and bootloader code from being overwritten.
//    ret_val = nrf_bootloader_flash_protect(0, MBR_SIZE);
//    APP_ERROR_CHECK(ret_val);
//    ret_val = nrf_bootloader_flash_protect(BOOTLOADER_START_ADDR, BOOTLOADER_SIZE);
//    APP_ERROR_CHECK(ret_val);

//    (void) NRF_LOG_INIT(nrf_bootloader_dfu_timer_counter_get);
//    NRF_LOG_DEFAULT_BACKENDS_INIT();

//    NRF_LOG_INFO("Inside main");

//    ret_val = nrf_bootloader_init(dfu_observer);
//    APP_ERROR_CHECK(ret_val);

//    NRF_LOG_FLUSH();

//    NRF_LOG_ERROR("After main, should never be reached.");
//    NRF_LOG_FLUSH();

//    APP_ERROR_CHECK_BOOL(false);
//}

///**
// * @}
// */

#include <stdint.h>
#include "boards.h"
#include "nrf_mbr.h"
#include "nrf_bootloader.h"
#include "nrf_bootloader_app_start.h"
#include "nrf_bootloader_dfu_timers.h"
#include "nrf_dfu.h"
#include "nrf_log.h"
#include "nrf_log_ctrl.h"
#include "nrf_log_default_backends.h"
#include "app_error.h"
#include "app_error_weak.h"
#include "nrf_bootloader_info.h"
#include "nrf_delay.h"

#define LED_01_PIN NRF_GPIO_PIN_MAP(1, 9)
#define LED_02_PIN NRF_GPIO_PIN_MAP(0, 7)

#define LED1_ON()     nrf_gpio_pin_set(LED_01_PIN);
#define LED1_OFF()    nrf_gpio_pin_clear(LED_01_PIN);
#define LED1_TOGGLE() nrf_gpio_pin_toggle(LED_01_PIN);

#define LED2_ON()     nrf_gpio_pin_set(LED_02_PIN);
#define LED2_OFF()    nrf_gpio_pin_clear(LED_02_PIN);
#define LED2_TOGGLE() nrf_gpio_pin_toggle(LED_02_PIN);

/**
 * @brief Global error handler for unrecoverable faults.
 *
 * @details This function is called when an APP_ERROR_CHECK or a system fault occurs.
 * It ensures all debug information is transmitted before performing a 
 * system reset to recover the device.
 */
static void on_error(void)
{
    // 1. Force all pending logs to be flushed to the terminal (UART/RTT).
    // This ensures the final error message is visible before the chip resets.
    NRF_LOG_FINAL_FLUSH();

#if NRF_MODULE_ENABLED(NRF_LOG_BACKEND_RTT)
    // 2. Small delay to allow the Segger RTT buffer to be fully read by the host.
    // Without this, the reset might happen before the PC can fetch the last log lines.
    nrf_delay_ms(100);
#endif

#ifdef NRF_DFU_DEBUG_VERSION
    // 3. Trigger a software breakpoint if in Debug mode.
    // This allows developers to inspect the CPU state/stack trace using a debugger (J-Link).
    NRF_BREAKPOINT_COND;
#endif

    // 4. Perform a software-initiated system reset.
    // This brings the MCU back to a known clean state to attempt recovery.
    NVIC_SystemReset();
}


void app_error_handler(uint32_t error_code, uint32_t line_num, const uint8_t * p_file_name)
{
    NRF_LOG_ERROR("%s:%d", p_file_name, line_num);
    on_error();
}


void app_error_fault_handler(uint32_t id, uint32_t pc, uint32_t info)
{
    NRF_LOG_ERROR("Received a fault! id: 0x%08x, pc: 0x%08x, info: 0x%08x", id, pc, info);
    on_error();
}


void app_error_handler_bare(uint32_t error_code)
{
    NRF_LOG_ERROR("Received an error: 0x%08x!", error_code);
    on_error();
}

/**
 * @brief DFU event observer handler.
 *
 * @details This function is a callback that monitors various stages of the 
 * Device Firmware Update (DFU) process. It provides visual feedback via 
 * onboard LEDs to indicate the current status of the update.
 *
 * @param[in] evt_type The type of DFU event received from the library.
 */
static void dfu_observer(nrf_dfu_evt_type_t evt_type)
{
    switch (evt_type)
    {
        case NRF_DFU_EVT_DFU_FAILED:
        case NRF_DFU_EVT_DFU_ABORTED:
        case NRF_DFU_EVT_DFU_INITIALIZED:
        {
            LED1_ON();
            LED2_OFF();
            break;
        }

        case NRF_DFU_EVT_TRANSPORT_ACTIVATED:
        {
            LED1_OFF();
            LED2_ON();
            break;
        }
        
        case NRF_DFU_EVT_TRANSPORT_DEACTIVATED:
        {
            LED1_ON();
            LED2_OFF();
            break;
        }

        case NRF_DFU_EVT_DFU_STARTED:
        {
            break;
        }

        case NRF_DFU_EVT_OBJECT_RECEIVED:
        {
            LED1_TOGGLE();
            LED2_TOGGLE();
            break;
        }

        case NRF_DFU_EVT_DFU_COMPLETED:
        {
            LED1_ON();
            LED2_ON();
            break;
        }


        default:
            break;
    }
}


/**@brief Function for application main entry. */
int main(void)
{
    uint32_t ret_val;

    // Must happen before flash protection is applied, since it edits a protected page.
    nrf_bootloader_mbr_addrs_populate();

    // Protect MBR and bootloader code from being overwritten.
    ret_val = nrf_bootloader_flash_protect(0, MBR_SIZE);
    APP_ERROR_CHECK(ret_val);
    ret_val = nrf_bootloader_flash_protect(BOOTLOADER_START_ADDR, BOOTLOADER_SIZE);
    APP_ERROR_CHECK(ret_val);

    (void) NRF_LOG_INIT(nrf_bootloader_dfu_timer_counter_get);
    NRF_LOG_DEFAULT_BACKENDS_INIT();

    NRF_LOG_INFO("Inside main");

    // 1. Initialize LED pins as outputs
    nrf_gpio_cfg_output(LED_01_PIN);
    nrf_gpio_cfg_output(LED_02_PIN);

    ret_val = nrf_bootloader_init(dfu_observer);
    APP_ERROR_CHECK(ret_val);

    NRF_LOG_FLUSH();

    NRF_LOG_ERROR("After main, should never be reached.");
    NRF_LOG_FLUSH();

    APP_ERROR_CHECK_BOOL(false);
}

/**
 * @}
 */


