#include "beacon_frame.h"

uint8_t  BEACON_KEY[6] = {0x14, 0x05, 0x02, 0x20, 0x08, 0x03};

int8_t rssi_beacon_rev = 0;

beacon_frame_t beacon_frame_test = {

    .company_identifier = 0x0059,  
    .device_type        = 0x02,         
    .adv_data_length    = 0x15,    
    
    .beacon_key = {0x14, 0x05, 0x02, 0x20, 0x08, 0x03},
    
    .id_src = {0x10, 0x26, 0x25, 0x21, 0x03},          
    .id_des = {0x10, 0x25, 0x00, 0x00, 0x00},          
    
    .major = 
    {
        .cmd_id  = 0xFF,       
        .cmd_pos = 0xFF,    
    },

    .minor = 
    { 
        .high_byte = 0x02,   
        .low_byte  = 0x03,      
    },
    
    .measured_rssi = 0x3C
};

volatile uint16_t packet_ble_ack = 0;

beacon_frame_t beacon_frame_recv;
beacon_frame_t beacon_frame_send;


/**************************************

============== TIMER CMD ==============

***************************************/

/** @brief String representation of main timer groups */
const char *timer_beacon_name[BCN_TMR_COUNT] = 
{
    [BCN_TMR_SEND_TAG] = "SEND_TAG",
    [BCN_TMR_SLEEP]    = "SLEEP",
    [BCN_TMR_BATT]     = "BATT",
};

/** @brief String representation of sub-timer types */
const char *sub_timer_beacon_name[BCN_TMR_COUNT][BCN_TMR_SUB_COUNT] = 
{
    [BCN_TMR_SEND_TAG] = 
    {
        [BCN_TMR_ST_MOTION]  = "MOTION", 
        [BCN_TMR_ST_STAND]   = "STAND", 
        [BCN_TMR_ST_SLEEP_1] = "SLEEP_MODE_1", 
        [BCN_TMR_ST_SLEEP_2] = "SLEEP_MODE_2", 
        [BCN_TMR_ST_SLEEP_3] = "SLEEP_MODE_3"
    },

    [BCN_TMR_SLEEP] = 
    {
        [BCN_TMR_SLP_MODE_1] = "MODE_1", 
        [BCN_TMR_SLP_MODE_2] = "MODE_2", 
        [BCN_TMR_SLP_MODE_3] = "MODE_3"
    },

    [BCN_TMR_BATT] = 
    {
        [BCN_TMR_BAT_DEFAULT]  = "UPDATE_DEFAULT", 
        [BCN_TMR_BAT_HIGH]     = "UPDATE_HIGH", 
        [BCN_TMR_BAT_INCREASE] = "INCREASE", 
        [BCN_TMR_BAT_DECREASE] = "DECREASE"
    }
};


/***************************************

============== CONFIG CMD ==============

****************************************/

uint8_t  config_beacon_buffer[CONFIG_BEACON_PACKET_COUNT]; 
uint16_t config_beacon_received_mask = 0;

const char *config_beacon_name[CONFIG_BEACON_PACKET_COUNT] = 
{
    "chan", 
    "txPreambLength", 
    "rxPAC ", 
    "txCode", 
    "rxCode", 
    "sfdType", 
    "dataRate", 
    "phrMode", 
    "phrRate", 
    "sfdTO", 
    "stsMode", 
    "stsLength", 
    "pdoaMode"
};


/**************************************

============== STATE CMD ==============

***************************************/

const char * state_beacon_name[BCN_STATE_COUNT] = 
{
    [BCN_STATE_DEFAULT]  = "STATE_DEFAULT",
    [BCN_STATE_TX]       = "STATE_TX",
    [BCN_STATE_OFF_UWB]  = "STATE_OFF_UWB",
    [BCN_STATE_SOS]      = "STATE_SOS",
    [BCN_STATE_IDENTIFY] = "STATE_IDENTIFY",
    [BCN_STATE_TWR]      = "STATE_TWR",
    [BCN_STATE_RESET]    = "STATE_RESET",
    [BCN_STATE_AIRPLAN]  = "STATE_AIRPLAN",
    [BCN_STATE_ECO]      = "STATE_ECO",
    [BCN_STATE_FIRA]     = "STATE_FIRA",
};


/**************************************

=============== ID CMD ================

***************************************/

uint8_t id_beacon_buffer[ID_BEACON_PACKET_COUNT]; 
uint8_t id_beacon_received_mask = 0; 