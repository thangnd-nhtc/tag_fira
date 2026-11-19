#ifndef FLASH_STORAGE_H__
#define FLASH_STORAGE_H__

#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "nrf.h"
#include "nrf_fstorage.h"
#include "nrf_fstorage_sd.h"

#include "sys_flags.h"    // Used flag.flash.update
#include "uwb_types.h"    // Used struct dwt_config_hex_t
#include "uwb_frame.h"    // Used tx_tag.Src, tx_tag.Data.TAG.Battery
#include "flash_types.h"

#if (DEVICE == ONTRAK_SIGNAL_RX)

  #include "sys_debug.h"

#elif (DEVICE == VOTA_ECARD)

  //HELLO

#endif

//***********************************

#define FLASH_CFG_PAGES (2u)

//***********************************

bool flash_init();
void flash_loop_task();

#endif // FLASH_STORAGE_H__