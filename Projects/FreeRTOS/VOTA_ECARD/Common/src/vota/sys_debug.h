#ifndef SYS_DEBUG_H__
#define SYS_DEBUG_H__

#include <stdio.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>

#include "nrf.h"
#include "nrf_delay.h"
#include "nrf_nvic.h"
#include "sdk_errors.h"
#include "SEGGER_RTT.h"

#define VOTA_PRINTF_BUFFER_SIZE 128

#define DEBUG_ON      1
#define DEBUG_OFF     0
#define NEWLINE       1
#define NEWLINE_NONE  0

#define VOTA_DEBUG_LOG 1

#if (VOTA_DEBUG_LOG)
int vota_printf(const char *fmt, ...);
#define MODULE_LOG(flag, ...) do { if (flag) vota_printf(__VA_ARGS__); } while (0)
#else
#define vota_printf(...) ((int)0)
#define MODULE_LOG(flag, ...) do { (void)(flag); } while (0)
#endif

#define VOTA_CHECK_ERROR(func_call, action_name, debug_flag, add_newline)                      \
    do {                                                                                       \
        ret_code_t _err;                                                                       \
        while ((_err = (func_call)) != NRF_SUCCESS)                                            \
        {                                                                                      \
            if (_err == NRF_ERROR_INVALID_STATE)                                               \
            {                                                                                  \
                SEGGER_RTT_printf(0, "[TAG_ERR] %s INVALID_STATE -> RESET\r\n",                \
                                  action_name);                                                \
                sd_nvic_SystemReset();                                                         \
            }                                                                                  \
            MODULE_LOG(debug_flag, "%s>>> %s FAILED (0x%x) - RETRYING... <<<\n",               \
                       (add_newline) ? "\n" : "", action_name, (unsigned)_err);                \
            nrf_delay_ms(1000);                                                                \
        }                                                                                      \
        MODULE_LOG(debug_flag, "%s>>> %s SUCCESSFUL <<<\n",                                    \
                   (add_newline) ? "\n" : "", action_name);                                    \
    } while (0)

#endif /* SYS_DEBUG_H__ */