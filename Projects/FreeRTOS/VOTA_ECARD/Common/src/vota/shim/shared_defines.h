#ifndef VOTA_SHIM_SHARED_DEFINES_H__
#define VOTA_SHIM_SHARED_DEFINES_H__

#include "deca_device_api.h"

#ifndef FCS_LEN
#define FCS_LEN 2
#endif

#ifndef UUS_TO_DWT_TIME
#define UUS_TO_DWT_TIME 63898
#endif

#ifndef DWT_TIME_UNITS
#define DWT_TIME_UNITS (1.0 / 499.2e6 / 128.0)
#endif

#ifndef SYS_STATUS_ALL_RX_ERR
#define SYS_STATUS_ALL_RX_ERR (DWT_INT_RXPHE_BIT_MASK | DWT_INT_RXFCE_BIT_MASK | DWT_INT_RXFSL_BIT_MASK | \
                               DWT_INT_RXSTO_BIT_MASK | DWT_INT_ARFE_BIT_MASK | DWT_INT_CIAERR_BIT_MASK)
#endif

#endif
