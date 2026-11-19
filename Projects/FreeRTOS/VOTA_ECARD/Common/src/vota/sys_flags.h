#ifndef SYS_FLAGS_H__
#define SYS_FLAGS_H__

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

#include "sys_RTT.h"
#include "charge_state.h"

typedef enum {

    STATE_DEFAULT = 0,
    STATE_TX,
    STATE_OFF_UWB,
    STATE_SOS,
    STATE_IDENTIFY,
    STATE_TWR,
    STATE_RESET,
    STATE_AIRPLAN,
    STATE_ECO,
    STATE_FIRA,

    #if (DEVICE == ONTRAK_SIGNAL_RX)

        STATE_RX,
        STATE_TWR_INI,

    #elif (DEVICE == VOTA_ECARD)

      //HELLO

    #endif

    NONE,

} State;

extern volatile State STATE; 
extern volatile uint8_t REF_STATE; 

typedef struct
{
    bool motion;  
    uint8_t charge;
    bool base_satelite;

    #if (DEVICE == ONTRAK_SIGNAL_RX)

        bool twr_ini;

    #endif

    struct 
    {
        bool start;

        bool init;
        bool sos;
        bool led;
        bool motion;
        bool charge;
        bool id;
        bool mac;
        bool v_bat;

    } uart;

    struct 
    {
        bool eco;

    } mode;

    struct 
    {

        bool sos;
        bool off_uwb;
        bool identify;
        bool tx;
        bool twr;
        bool fira;
        bool airplan;

    } state;

    struct 
    {
        bool ack;
        bool ota;
        bool sys_config_default;

        struct 
        {
            bool evt;
            bool ctr;
            uint8_t state;

        } scan;

        struct 
        {
            uint8_t cmd;
            bool config_frame;

        } request;

    } ble;

    struct 
    {
        bool update;

    } flash;

    struct 
    {
        bool config_update;

    } uwb;
  
} flag_t;

extern volatile flag_t flag;

#endif // SYS_FLAGS_H__
