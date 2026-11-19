#ifndef BEACON_FRAME_H__
#define BEACON_FRAME_H__

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>

#include "ble.h"
#include "sys_debug.h"
#include "ble_advdata.h"
#include "flash_types.h"

#define BEACON_COMPANY_ID  0x0059
#define BEACON_COMPANY_ID2 0x004C

#define BEACON_DEVICE_TYPE 0x02
#define BEACON_LEN         0x15

extern uint8_t  BEACON_KEY[6];
extern int8_t rssi_beacon_rev;

typedef struct __attribute__((packed))
{
    uint16_t company_identifier;  // 0x0059
    uint8_t  device_type;         // 0x02
    uint8_t  adv_data_length;     // 0x15
    
    uint8_t  beacon_key[6];       // 0x14, 0x05, 0x02, 0x20, 0x08, 0x03
    
    uint8_t  id_src[5];          // ID SOURCE
    uint8_t  id_des[5];          // ID DESTINATION
    
    // Major for identify
    struct {
        uint8_t cmd_id;        // IDENTIFY STRUCT (0x01)
        uint8_t cmd_pos;       // IDENTIFY POSITION OF STRUCT (0x02)
    } major;

    // Minor for update value
    struct { 
        uint8_t high_byte;  // UPDATE VALUE (0x0304)
        uint8_t low_byte;      
    } minor;
    
    int8_t   measured_rssi; // APP_MEASURED_RSSI (0xC3)

} beacon_frame_t;

extern volatile uint16_t packet_ble_ack;

extern beacon_frame_t beacon_frame_recv;
extern beacon_frame_t beacon_frame_send;

extern beacon_frame_t beacon_frame_test;


/**************************************

============== TIMER CMD ==============

***************************************/

#define BEACON_CMD_TIMER BCN_TMR_BATT  // ID for Timer group 

typedef enum 
{
    BCN_TMR_SEND_TAG = 0,
    BCN_TMR_SLEEP,
    BCN_TMR_BATT,
    BCN_TMR_COUNT
} bcn_timer_type_t;

typedef enum {
    BCN_TMR_ST_MOTION = 0,      
    BCN_TMR_ST_STAND,           
    BCN_TMR_ST_SLEEP_1,        
    BCN_TMR_ST_SLEEP_2,        
    BCN_TMR_ST_SLEEP_3,         
    BCN_TMR_ST_COUNT           
} bcn_tmr_send_tag_t;

typedef enum {
    BCN_TMR_SLP_MODE_1 = 0,  
    BCN_TMR_SLP_MODE_2,         
    BCN_TMR_SLP_MODE_3,         
    BCN_TMR_SLP_COUNT          
} bcn_tmr_sleep_t;

typedef enum {
    BCN_TMR_BAT_DEFAULT = 0,  
    BCN_TMR_BAT_HIGH,          
    BCN_TMR_BAT_INCREASE,      
    BCN_TMR_BAT_DECREASE,      
    BCN_TMR_BAT_COUNT         
} bcn_tmr_batt_t;

#define MAX_2(a, b)          (((int)(a)) > ((int)(b)) ? (int)(a) : (int)(b))
#define MAX_3(a, b, c)       MAX_2(MAX_2(a, b), c) 

#define BCN_TMR_SUB_COUNT MAX_3(BCN_TMR_ST_COUNT, BCN_TMR_SLP_COUNT, BCN_TMR_BAT_COUNT)

extern const char *timer_beacon_name[BCN_TMR_COUNT];
extern const char *sub_timer_beacon_name[BCN_TMR_COUNT][BCN_TMR_SUB_COUNT];


/***************************************

============== CONFIG CMD ==============

****************************************/

#define BEACON_CMD_CONFIG   0x10 

#define CONFIG_BEACON_PACKET_COUNT 13 
#define UWB_CONFIG_MASK_FULL       0x1FFF

extern uint8_t  config_beacon_buffer[CONFIG_BEACON_PACKET_COUNT]; 
extern uint16_t config_beacon_received_mask;

extern const char *config_beacon_name[CONFIG_BEACON_PACKET_COUNT];


/**************************************

============== STATE CMD ==============

***************************************/

#define BEACON_CMD_STATE 0x20  

typedef enum 
{
    BCN_STATE_DEFAULT = 0,      
    BCN_STATE_TX,             
    BCN_STATE_OFF_UWB,         
    BCN_STATE_SOS,           
    BCN_STATE_IDENTIFY,        
    BCN_STATE_TWR,          
    BCN_STATE_RESET,           
    BCN_STATE_AIRPLAN,
    BCN_STATE_ECO,
    BCN_STATE_FIRA,
           
    BCN_STATE_COUNT           
} bcn_state_t;

extern const char * state_beacon_name[BCN_STATE_COUNT];


/**************************************

=============== ID CMD ================

***************************************/

#define BEACON_CMD_ID          0xEE 
#define ID_BEACON_PACKET_COUNT 5 
#define ID_MASK_FULL           0x1F

extern uint8_t id_beacon_buffer[ID_BEACON_PACKET_COUNT]; 
extern uint8_t id_beacon_received_mask;  


/******************************************

=============== REQUEST CMD ===============

*******************************************/ 
#define BEACON_CMD_REQUEST 0x30 
  

/******************************************

=============== SETTING CMD ===============

*******************************************/ 
#define BEACON_CMD_SETTING 0x40 

#define GPREGRET_DFU_MAGIC 0xB1  

typedef enum 
{

    BCN_SETTING_CHARGE = 0,  
    BCN_SETTING_OTA,
    BCN_SETTING_SYS_DEFAULT_CONFIG,
    BCN_SETTING_SLEEP,
    BCN_SETTING_COUNT
               
} bcn_setting_t; 

#endif // BEACON_FRAME_H__ 
