#ifndef UWB_CONFIG_H__
#define UWB_CONFIG_H__

#include <stdbool.h>
#include <stdint.h>

#include <port.h>
#include <deca_device_api.h>
#include "sys_debug.h"

#define TX_ANT_DLY 16385U
#define RX_ANT_DLY 16385U

extern dwt_txconfig_t txconfig_options_ch9;
extern dwt_txconfig_t txconfig_options;

void uwb_config_init_no_sleep(void);

#endif /* UWB_CONFIG_H__ */