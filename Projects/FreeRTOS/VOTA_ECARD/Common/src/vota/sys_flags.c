#include "sys_flags.h"

#if (DEVICE == ONTRAK_SIGNAL_RX)

    volatile State STATE = STATE_TX;

#elif (DEVICE == VOTA_ECARD)

    volatile State STATE = STATE_DEFAULT;

#endif

volatile uint8_t REF_STATE = NONE; 

volatile flag_t flag = 
{
    .motion = false, // Motion status flag (True if motion)

    .charge  = 0,    // Flag charging status (0: Not charge   1: Charging   2: Full)

    .base_satelite = false,

    #if (DEVICE == ONTRAK_SIGNAL_RX)

        .twr_ini = false,

    #endif

    .uart = 
    {
        .start  = false,

        .init   = false,
        .sos    = false, 
        .led    = false,
        .motion = false,
        .charge = false,
        .id     = false,
        .mac    = false,
        .v_bat  = false,    
    },

    .mode = 
    {
        .eco        = false,  // Flag for eco state (True if v_bat < V_PIN_LOW)
    },

    .state = 
    {
        .sos      = false,
        .off_uwb  = false,
        .identify = false,
        .tx       = false,
        .twr      = false,
        .airplan  = false,
    },

    .ble = 
    {
        .ack                = false,
        .ota                = false,
        .sys_config_default = false,

        .scan =
        {
            .evt   = false,  
            .ctr   = false,
            .state = 0
        },

        .request =
        {
            .cmd          = 0xFF,  // Flag request status  (0x00: REQUEST_TIMER   0x01: REQUEST_CONFIG   0x02: REQUEST_STATE   0xEE: REQUEST_ID)
            .config_frame = false,
        }
    },

    .flash = 
    {
        .update  = false,
    },

    .uwb = 
    {
        .config_update  = false,
    },
};