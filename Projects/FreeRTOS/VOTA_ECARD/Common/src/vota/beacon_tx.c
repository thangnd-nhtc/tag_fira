#include "beacon_tx.h"

uint8_t beacon_tx_index        = 0;
bool beacon_tx_send_fragment_b = false; 

typedef struct 
{
    uint8_t  high_byte;
    uint8_t  low_byte;
    uint16_t *p_data; 
} cmd_map_timer_t;

typedef struct 
{
    uint8_t  high_byte;
    uint8_t  low_byte;
    uint8_t *p_data; 
} cmd_map_config_t;

typedef struct 
{
    uint8_t  high_byte;
    uint8_t  low_byte;
    uint8_t  p_data; 
} cmd_map_state_t;

typedef struct 
{
    uint8_t  high_byte;
    uint8_t  low_byte;
    uint8_t  p_data;
} cmd_map_id_t;


/*************************************************

================= BEACON SEND ACK ================

*************************************************/

/** OK
 * @brief  Constructs and sends an ACK frame back to the requester.
 * @details Reverses Destination and Source IDs from the received packet 
 * to ensure the acknowledgement reaches the correct device.
 */
void beacon_tx_frame_ack()
{
    // Copy the ENTIRE struct from the received frame to our global sending struct
    // This ensures all fields (UUID, company ID, Major, Minor, RSSI) are identical
    memcpy(&beacon_frame_send, &beacon_frame_recv, sizeof(beacon_frame_t));

    // SWAP only the ID arrays
    // Use the received frame's data to overwrite our global struct's fields in reverse order
    memcpy(beacon_frame_send.id_des, beacon_frame_recv.id_src, 5);

    if(flag.base_satelite)
    {
        memcpy(beacon_frame_send.id_src, ID_MAC_FRAME, 5);
    }

    else
    {
        memcpy(beacon_frame_send.id_src, beacon_frame_recv.id_des, 5);
    }

    advertising_send(&beacon_frame_send);
}


/*************************************************

======== BEACON SEND REQUEST TIMER FRAME =========

*************************************************/

static cmd_map_timer_t REQ_TIMER_TABLE[12] = 
{
    {BCN_TMR_SEND_TAG, BCN_TMR_ST_MOTION , &TIMER_T.SEND_TAG.MOTION},       // Index 0
    {BCN_TMR_SEND_TAG, BCN_TMR_ST_STAND  , &TIMER_T.SEND_TAG.STAND},        // Index 1
    {BCN_TMR_SEND_TAG, BCN_TMR_ST_SLEEP_1, &TIMER_T.SEND_TAG.SLEEP_MODE_1}, // Index 2
    {BCN_TMR_SEND_TAG, BCN_TMR_ST_SLEEP_2, &TIMER_T.SEND_TAG.SLEEP_MODE_2}, // Index 3
    {BCN_TMR_SEND_TAG, BCN_TMR_ST_SLEEP_3, &TIMER_T.SEND_TAG.SLEEP_MODE_3}, // Index 4

    {BCN_TMR_SLEEP, BCN_TMR_SLP_MODE_1, &TIMER_T.SLEEP.MODE_1},             // Index 5
    {BCN_TMR_SLEEP, BCN_TMR_SLP_MODE_2, &TIMER_T.SLEEP.MODE_2},             // Index 6
    {BCN_TMR_SLEEP, BCN_TMR_SLP_MODE_3, &TIMER_T.SLEEP.MODE_3},             // Index 7

    {BCN_TMR_BATT, BCN_TMR_BAT_DEFAULT , &TIMER_T.BATT.UPDATE_DEFAULT},     // Index 8
    {BCN_TMR_BATT, BCN_TMR_BAT_HIGH    , &TIMER_T.BATT.UPDATE_HIGH},        // Index 9
    {BCN_TMR_BATT, BCN_TMR_BAT_INCREASE, &TIMER_T.BATT.INCREASE},           // Index 10
    {BCN_TMR_BATT, BCN_TMR_BAT_DECREASE, &TIMER_T.BATT.DECREASE}            // Index 11
};

/** 
 * @brief  Transmits a single timer configuration frame via BLE Advertising.
 * @details This function iterates through the REQ_TIMER_TABLE, fetches the 
 * current 16-bit timer value from memory, scales it to 8-bit based on the 
 * index-specific rules, and broadcasts it.
 *
 * @note   Scaling Rules:
 * - Index 0-1, 8-9: Value / 100  (Units of 100ms)
 * - Index 2-4:      Value / 1000 (Units of 1000ms/1s)
 * - Others:         Raw Value    (Units of 1ms or 1s)
 */
static void beacon_tx_frame_timer(uint8_t index)
{
    if (index >= 12) 
    {
        beacon_request_time_out = 0;
        flag.ble.request.cmd    = 0xFF;

        #ifdef DEBUG_BLE_SEND
            printf_TRILE("\n===== [BEACON_TX] COMPLETE_FRAME_TIMER =====\n");
        #endif
        return;
    }
    else if(index == 0)
    {
        #ifdef DEBUG_BLE_SEND
            printf_TRILE("\n===== [BEACON_TX] START_FRAME_TIMER =====\n");
        #endif
    }

    const cmd_map_timer_t *cmd = &REQ_TIMER_TABLE[index];
    uint16_t raw_value    = *(cmd->p_data); 
    uint8_t tx_value      = 0;             

    if (index <= 1) // SEND_TAG: MOTION, STAND
    {
        tx_value = (uint8_t)(raw_value / 100);
    }
    else if (index >= 2 && index <= 4) // SEND_TAG: SLEEP_MODE_1,2,3
    {
        tx_value = (uint8_t)(raw_value / 1000);
    }
    else if (index >= 5 && index <= 7) // SLEEP: MODE_1,2,3
    {
        tx_value = (uint8_t)raw_value;
    }
    else if (index >= 8 && index <= 9) // BATT: UPDATE_DEFAULT, UPDATE_HIGH
    {
        tx_value = (uint8_t)(raw_value / 100);
    }
    else // BATT: INCREASE, DECREASE (Index 10, 11)
    {
        tx_value = (uint8_t)raw_value;
    }

    beacon_frame_send.major.cmd_id  = cmd->high_byte;
    beacon_frame_send.major.cmd_pos = cmd->low_byte;

    beacon_frame_send.minor.low_byte  = tx_value;
    beacon_frame_send.minor.high_byte = calculate_crc8(tx_value);

    #ifdef DEBUG_BLE_SEND
        printf_TRILE(">>> [BEACON_TX]: SENDING INDEX %d | CMD: 0x%02X 0x%02X | VAL: 0x%02X\n", 
                index, cmd->high_byte, cmd->low_byte, tx_value);
    #endif

    advertising_send(&beacon_frame_send);
}


/**************************************************

======== BEACON SEND REQUEST CONFIG FRAME =========

**************************************************/

static cmd_map_config_t REQ_CONFIG_TABLE[12] = 
{
    {BEACON_CMD_CONFIG, 0x00, &UWB_CONFIG_HEX_T.chan},           // Index 0
    {BEACON_CMD_CONFIG, 0x01, &UWB_CONFIG_HEX_T.txPreambLength}, // Index 1
    {BEACON_CMD_CONFIG, 0x02, &UWB_CONFIG_HEX_T.rxPAC },         // Index 2
    {BEACON_CMD_CONFIG, 0x03, &UWB_CONFIG_HEX_T.txCode},         // Index 3
    {BEACON_CMD_CONFIG, 0x04, &UWB_CONFIG_HEX_T.rxCode},         // Index 4
    {BEACON_CMD_CONFIG, 0x05, &UWB_CONFIG_HEX_T.sfdType},        // Index 5
    {BEACON_CMD_CONFIG, 0x06, &UWB_CONFIG_HEX_T.dataRate},       // Index 6
    {BEACON_CMD_CONFIG, 0x07, &UWB_CONFIG_HEX_T.phrMode},        // Index 7
    {BEACON_CMD_CONFIG, 0x08, &UWB_CONFIG_HEX_T.phrRate},        // Index 8
    //{BEACON_CMD_CONFIG, 0x09, &UWB_CONFIG_HEX_T.sfdTO},        // Index 9
    {BEACON_CMD_CONFIG, 0x0A, &UWB_CONFIG_HEX_T.stsMode},        // Index 10
    {BEACON_CMD_CONFIG, 0x0B, &UWB_CONFIG_HEX_T.stsLength},      // Index 11
    {BEACON_CMD_CONFIG, 0x0C, &UWB_CONFIG_HEX_T.pdoaMode}        // Index 12
};

/** 
 * @brief Transmits UWB configuration frames, including fragmented 14-bit SFD Timeout.
 * @param index The configuration parameter index to transmit.
 */
static void beacon_tx_frame_config(uint8_t index)
{
    uint8_t config_value;

    /* End of transmission sequence: Reset request flags */
    if (index >= 12) 
    {
        beacon_request_time_out = 0;
        flag.ble.request.cmd    = 0xFF;

        #ifdef DEBUG_BLE_SEND
            printf_TRILE("===== [BEACON_TX]: COMPLETE_FRAME_CONFIG ===== \n");
        #endif

        return;
    }
    else if(index == 0)
    {
        #ifdef DEBUG_BLE_SEND
            printf_TRILE("\n===== [BEACON_TX]: START_FRAME_CONFIG =====\n");
        #endif
    }

    /* SPECIAL HANDLING FOR sfdTO (Index 9): Split 14-bit into 2x 7-bit fragments */
    if(index == 9)
    {   
        // Static toggle to alternate between Fragment A and Fragment B across calls
        uint16_t sfd_val = UWB_CONFIG_HEX_T.sfdTO; // Actual 14-bit value from system
        
        if (!beacon_tx_send_fragment_b)
        {
            /* FRAGMENT A: Bit 7 = 0 | Data = High 7 bits (bits 13-7) */
            config_value = (uint8_t)((sfd_val >> 7) & 0x7F); 
        }
        else
        {
            /* FRAGMENT B: Bit 7 = 1 | Data = Low 7 bits (bits 6-0) */
            config_value = (uint8_t)(sfd_val & 0x7F) | 0x80;
        }

        beacon_frame_send.major.cmd_id  = BEACON_CMD_CONFIG;
        beacon_frame_send.major.cmd_pos = 9;
    }
    else 
    {
        /* STANDARD HANDLING: Direct 8-bit value mapping from lookup table */
        const cmd_map_config_t *cmd     = &REQ_CONFIG_TABLE[index];
        config_value                   = *(cmd->p_data);
        beacon_frame_send.major.cmd_id  = cmd->high_byte;
        beacon_frame_send.major.cmd_pos = cmd->low_byte;
    }

    beacon_frame_send.minor.low_byte  = config_value;
    beacon_frame_send.minor.high_byte = calculate_crc8(config_value);

    #ifdef DEBUG_BLE_SEND
        printf_TRILE(">>> [BEACON_TX]: SENDING INDEX %d | CMD: 0x%02X 0x%02X | VAL: 0x%02X\n", 
                index, beacon_frame_send.major.cmd_id, beacon_frame_send.major.cmd_pos, config_value);
    #endif

    advertising_send(&beacon_frame_send);
}


/**************************************************

======== BEACON SEND REQUEST STATE FRAME =========

**************************************************/

static cmd_map_state_t REQ_STATE_TABLE[BCN_STATE_COUNT] = 
{
    {BEACON_CMD_STATE, BCN_STATE_DEFAULT , 0xFF},   
    {BEACON_CMD_STATE, BCN_STATE_TX      , 0xFF},
    {BEACON_CMD_STATE, BCN_STATE_OFF_UWB , 0xFF},        
    {BEACON_CMD_STATE, BCN_STATE_SOS     , 0xFF},        
    {BEACON_CMD_STATE, BCN_STATE_IDENTIFY, 0xFF},        
    {BEACON_CMD_STATE, BCN_STATE_TWR     , 0xFF},       
    {BEACON_CMD_STATE, BCN_STATE_RESET   , 0xFF},       
    {BEACON_CMD_STATE, BCN_STATE_AIRPLAN , 0xFF}, 
    {BEACON_CMD_STATE, BCN_STATE_ECO     , 0xFF}, 
    {BEACON_CMD_STATE, BCN_STATE_FIRA    , 0xFF}, 
};

/** 
 * @brief  Transmits the current device state frame via BLE Advertising.
 * @details Fetches state mapping from REQ_STATE_TABLE and broadcasts a 
 * confirmation packet (0xFF) to the requester.
 * * @param  index The sequence index for state transmission (Current limit: 1 frame).
 */
static void beacon_tx_frame_state(uint8_t index)
{
    if (index >= 1) 
    {
        beacon_request_time_out = 0;
        flag.ble.request.cmd    = 0xFF;

        #ifdef DEBUG_BLE_SEND
            printf_TRILE("===== [BEACON_TX] COMPLETE_FRAME_STATE ===== \n");
        #endif
        return;
    }
    else if(index == 0)
    {
        #ifdef DEBUG_BLE_SEND
            printf_TRILE("\n===== [BEACON_TX]: START_FRAME_STATE ===== \n");
        #endif
    }

    if (STATE >= BCN_STATE_COUNT) return;
    const cmd_map_state_t *cmd = &REQ_STATE_TABLE[STATE];

    beacon_frame_send.major.cmd_id  = cmd->high_byte;
    beacon_frame_send.major.cmd_pos = cmd->low_byte;

    beacon_frame_send.minor.low_byte  = 0xFF;
    beacon_frame_send.minor.high_byte = calculate_crc8(0xFF);

    #ifdef DEBUG_BLE_SEND
        printf_TRILE(">>> [BEACON_TX]: SENDING INDEX %d | CMD: 0x%02X 0x%02X | VAL: 0x%02X\n", 
                index, cmd->high_byte, cmd->low_byte, 0xFF);
    #endif

    advertising_send(&beacon_frame_send);
}


/**************************************************

======== BEACON SEND REQUEST ID FRAME =========

**************************************************/

#define REQ_ID_PACKET 5

static cmd_map_id_t REQ_ID_TABLE[REQ_ID_PACKET] = 
{
    {BEACON_CMD_ID, 0x01, 0},   
    {BEACON_CMD_ID, 0x02, 0}, 
    {BEACON_CMD_ID, 0x03, 0},         
    {BEACON_CMD_ID, 0x04, 0},         
    {BEACON_CMD_ID, 0x05, 0},  
};

static void beacon_tx_frame_id(uint8_t index)
{
    if (index >= REQ_ID_PACKET) 
    {
        beacon_request_time_out = 0;
        flag.ble.request.cmd    = 0xFF;

        #ifdef DEBUG_BLE_SEND
            printf_TRILE("===== [BEACON_TX]: COMPLETE_FRAME_ID ===== \n");
        #endif
        return;
    }
    else if(index == 0)
    {
        #ifdef DEBUG_BLE_SEND
            printf_TRILE("\n===== [BEACON_TX]: START_FRAME_ID =====\n");
        #endif
    }

    const cmd_map_id_t *cmd = &REQ_ID_TABLE[index];
    uint8_t id_value;

    id_value = ID_TAG_FRAME[index];

    beacon_frame_send.major.cmd_id  = cmd->high_byte;
    beacon_frame_send.major.cmd_pos = cmd->low_byte;

    beacon_frame_send.minor.low_byte  = id_value;
    beacon_frame_send.minor.high_byte = calculate_crc8(id_value);

    #ifdef DEBUG_BLE_SEND
        printf_TRILE(">>> [BEACON_TX]: SENDING INDEX %d | CMD: 0x%02X 0x%02X | VAL: 0x%02X\n", 
                index, cmd->high_byte, cmd->low_byte, id_value);
    #endif

    advertising_send(&beacon_frame_send);
}


/**************************************************

=========== BEACON HANDLE REQUEST FRAME ===========

**************************************************/

void beacon_tx_request(uint8_t request_cmd)
{
    if(flag.ble.request.config_frame)
    {
        memcpy(&beacon_frame_send, &beacon_frame_recv, sizeof(beacon_frame_t));

        memcpy(beacon_frame_send.id_des, beacon_frame_recv.id_src, 5);
        memcpy(beacon_frame_send.id_src, beacon_frame_recv.id_des, 5);

        beacon_tx_index = 0;
        flag.ble.request.config_frame = false;
    }

    if(request_cmd <= BEACON_CMD_TIMER)
    {
        beacon_tx_frame_timer(beacon_tx_index);
    }
    else if(request_cmd == BEACON_CMD_CONFIG)
    {
        beacon_tx_frame_config(beacon_tx_index);
    }
    else if(request_cmd == BEACON_CMD_STATE)
    {
        beacon_tx_frame_state(beacon_tx_index);
    }
    else if(request_cmd == BEACON_CMD_ID)
    {
        beacon_tx_frame_id(beacon_tx_index);
    }

    // beacon_tx_index++; // TEST
}

#if (DEVICE == ONTRAK_SIGNAL_RX)

/**
 * @brief Constructs and transmits a dedicated TWR synchronization frame via BLE Advertising.
 * @details Populates the system payload identification blocks, maps the 32-bit target OS ID 
 * to the destination array layout, and broadcasts the frame.
 */
void beacon_tx_frame_twr(void)
{
    memcpy(&beacon_frame_send, &beacon_frame_test, sizeof(beacon_frame_t));

    // 2. Map Source Hardware Address: Copy from the global device ID frame structure
    memcpy(beacon_frame_send.id_src, ID_TAG_FRAME, 5);

    uint32_t temp_id = id_tag_os[0];

    for (int i = 4; i >= 0; i--) 
    {
        uint8_t pair = temp_id % 100; 
        beacon_frame_send.id_des[i] = ((pair / 10) << 4) | (pair % 10); 
        temp_id /= 100;              
    }

    // 4. Populate Major Protocol Markers: Define this packet explicitly as a TWR State update command
    beacon_frame_send.major.cmd_id  = BEACON_CMD_STATE; // Mapped state command header
    beacon_frame_send.major.cmd_pos = BCN_STATE_TWR;    // Active target state sub-index
    
    // Populate Minor Value Parameters with dynamic checking metadata status
    beacon_frame_send.minor.low_byte  = 0xFF; 
    beacon_frame_send.minor.high_byte = calculate_crc8(0xFF);

    debug_beacon_send();

    // 5. Execute low-level BLE driver hardware register transmission stream
    advertising_send(&beacon_frame_send);
}

#elif (DEVICE == VOTA_ECARD)

  //HELLO

#endif