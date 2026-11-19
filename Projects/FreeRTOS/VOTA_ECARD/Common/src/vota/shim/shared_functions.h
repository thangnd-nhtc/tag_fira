#ifndef VOTA_SHIM_SHARED_FUNCTIONS_H__
#define VOTA_SHIM_SHARED_FUNCTIONS_H__

#include <stdint.h>
#include "deca_device_api.h"

void waitforsysstatus(uint32_t *lo_result, uint32_t *hi_result, uint32_t lo_mask, uint32_t hi_mask);
uint64_t get_rx_timestamp_u64(void);
void resp_msg_set_ts(uint8_t *ts_field, const uint64_t ts);

#endif
