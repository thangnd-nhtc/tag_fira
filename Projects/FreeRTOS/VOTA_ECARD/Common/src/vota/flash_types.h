#ifndef FLASH_TYPES_H__
#define FLASH_TYPES_H__

#include "uwb_types.h"    // Used struct dwt_config_hex_t
#include "timer_types.h"  // Used struct TIMER 
#include "define_TRILE.h" // Used SERIAL_ID_TAG

//***********************************

extern uint8_t ID_TAG_FRAME[5];
extern uint8_t ID_MAC_FRAME[5];
extern uint8_t ID_BROADCAST[5];

typedef struct __attribute__((packed, aligned(4)))
{
    uint32_t ID_TAG;    // Unique identifier for the Tag
    uint32_t CFG_MAGIC; // Magic Number to verify if Flash has been initialized
    uint8_t  BATT;      // Current battery percentage level

    timer_t TIMER;                   // Nested structure containing system timing parameters
    dwt_config_hex_t UWB_CONFIG_HEX; // Tag config

    struct 
    {

        bool CHARGE_TX;
        bool SLEEP;

    } SETTING;

    uint16_t CRC;

} flash_t;

extern flash_t FLASH_T;
extern flash_t FLASH_DEFAULT;

//***********************************

void convert_uint32_to_hex_array(uint32_t target_id, uint8_t * id_array);

#endif // FLASH_TYPES_H__