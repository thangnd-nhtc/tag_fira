#ifndef VOTA_SHIM_PORT_H__
#define VOTA_SHIM_PORT_H__

#include <stdint.h>
#include "deca_device_api.h"

void Sleep(uint32_t ms);
void reset_DWIC(void);
void port_set_dw_ic_spi_fastrate(void);
void port_set_dw_ic_spi_slowrate(void);
void dwt_wakeup_ic(void);

#endif
