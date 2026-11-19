#ifndef SYS_DEBUG_H__
#define SYS_DEBUG_H__

#include "nrf.h"
#include "nrf_delay.h"
#include "SEGGER_RTT.h"

#include <stdio.h>
#include <stdarg.h>

#include "uwb_types.h"
#include "define_TRILE.h"
#include "beacon_frame.h"

#define PRINTF_BUFFER_SIZE_TRILE 128

#define DEBUG_ON  1
#define DEBUG_OFF 0

#define NEWLINE      1
#define NEWLINE_NONE 0

#define DEBUG_TRILE_LOG   1 // 0: Disable | 1: Enable
#define DEBUG_BLE_REV     0 // 0: Disable | 1: Enable

#if (DEVICE == VOTA_ECARD)

    #define DEBUG_BLE_SEND    0 // 0: Disable | 1: Enable

#elif (DEVICE == ONTRAK_SIGNAL_RX)

    #define DEBUG_BLE_SEND    0 // 0: Disable | 1: Enable
    #define DEBUG_TWR_INI     0 // 0: Disable | 1: Enable

#endif

#if (DEBUG_TRILE_LOG)
    #define MODULE_LOG(flag, ...) do { if (flag) printf_TRILE(__VA_ARGS__); } while (0)
#else
    #define MODULE_LOG(flag, ...) do { (void)(flag); } while (0)
#endif

#define TRILE_CHECK_ERROR(func_call, action_name, debug_flag, add_newline) \
    do { \
        ret_code_t _err; \
        /* Execute the function and check error code directly in the loop condition */ \
        while ((_err = (func_call)) != NRF_SUCCESS) \
        { \
            /* Handle critical state requiring a reset */ \
            if (_err == NRF_ERROR_INVALID_STATE) \
            { \
                SEGGER_RTT_printf(0, "[TRILE_ERR] %s INVALID_STATE -> RESET\r\n", action_name); \
                MODULE_LOG(debug_flag, "%s>>> %s INVALID STATE -> RESETTING SYSTEM <<<\n", (add_newline) ? "\n" : "", action_name); \
                sd_nvic_SystemReset(); \
            } \
            \
            /* Handle recoverable errors: Log and delay before retrying */ \
            MODULE_LOG(debug_flag, "%s>>> %s FAILED (0x%x) - RETRYING... <<<\n", (add_newline) ? "\n" : "", action_name, _err); \
            nrf_delay_ms(1000); \
        } \
        \
        /* Log success message if the flag is enabled */ \
        MODULE_LOG(debug_flag, "%s>>> %s SUCCESSFUL <<<\n", (add_newline) ? "\n" : "" , action_name); \
    } while(0)



typedef struct
{
    bool SYSTEM;

    #if (DEVICE == ONTRAK_SIGNAL_RX)

        bool OS;

    #elif (DEVICE == VOTA_ECARD)

        // HELLO

    #endif

    bool CONFIG_UWB;
    bool CONFIG_TIMER;

} system_debug_t;

extern system_debug_t DBG;

#if (DEBUG_TRILE_LOG)
int printf_TRILE(const char *fmt,...);
#else
#define printf_TRILE(...) ((int)0)
#endif

void debug_RTT_RX();

bool debug_print_config(dwt_config_t *cfg);
bool debug_print_config_timer(dwt_config_t *cfg);

void debug_beacon_send();
void debug_beacon_rev(ble_gap_evt_adv_report_t const * p_adv_report);

#endif // SYS_DEBUG_H__