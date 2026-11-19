#ifndef VOTA_SHIM_SHARED_FUNCTIONS_H__
#define VOTA_SHIM_SHARED_FUNCTIONS_H__

#include <stdint.h>
#include "deca_device_api.h"

void waitforsysstatus(uint32_t *lo_result, uint32_t *hi_result, uint32_t lo_mask, uint32_t hi_mask);

#endif
