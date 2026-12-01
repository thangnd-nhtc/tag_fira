#include "beacon_rx.h"
#include "FreeRTOS.h"
#include "task.h"

static bool beacon_rx_ack  = false;
static uint8_t beacon_rx_type = 0; // 0: Mismatch | 1: Specific Match (Target/MAC) | 2: Broadcast Match.

#define FIRA_DHCP_OFFER_WAIT_MS       1500U
#define BCN_FIRA_VAL_MULTI_OFFER      0xFEU
#define BCN_FIRA_VAL_MULTI_OFFER_DUAL 0xFDU
static TickType_t s_fira_dhcp_ack_tick = 0;
static bool       s_fira_dhcp_ack_sent = false;

bool beacon_rx_is_waiting_fira_offer(void)
{
    if (!s_fira_dhcp_ack_sent)
    {
        return false;
    }
    if ((xTaskGetTickCount() - s_fira_dhcp_ack_tick) >= pdMS_TO_TICKS(10000U))
    {
        s_fira_dhcp_ack_sent = false;
        return false;
    }
    return (REF_STATE == STATE_DEFAULT && STATE == STATE_DEFAULT);
}

static bool is_valid_fira_dhcp_value(uint8_t value)
{
    uint8_t sess_idx = (uint8_t)((value >> 4) & 0x0FU);
    uint8_t slot     = (uint8_t)(value & 0x0FU);
    return (sess_idx < VOTA_FIRA_MAX_SESSIONS_PROTO) &&
           (slot >= 1U) && (slot <= VOTA_FIRA_MAX_SLOTS_PER_SESS);
}

static bool decode_fira_multi_offer_byte(uint8_t packed, uint32_t *out_sid, uint16_t *out_addr, uint32_t *out_blk_ms)
{
    static const uint16_t s_blk_presets_ms[4] = {250U, 500U, 1000U, 200U};
    uint8_t slot = (uint8_t)(packed & 0x0FU);
    if (slot < 1U || slot > VOTA_FIRA_MAX_SLOTS_PER_SESS)
    {
        return false;
    }
    uint8_t sess_idx = (uint8_t)((packed >> 4) & 0x03U);
    uint8_t preset   = (uint8_t)((packed >> 6) & 0x03U);
    *out_sid    = VOTA_FIRA_BASE_SESSION_ID + (uint32_t)sess_idx;
    *out_addr   = (uint16_t)slot;
    *out_blk_ms = (uint32_t)s_blk_presets_ms[preset];
    return true;
}

uint32_t beacon_request_time_out = 0;


/***********************************************

======== VALIDATE RECEIVED BEACON DATA =========

***********************************************/

/** OK
 * @brief  Calculates the CRC-8 checksum for a single byte of data.
 * @details Uses the polynomial 0x07 (CRC-8-CCITT variant) to generate a 
 * 1-byte error detection code through bitwise shifts and XOR operations.
 */
uint8_t calculate_crc8(uint8_t data) 
{
    uint8_t crc = 0x00; 
    crc ^= data; 

    for (uint8_t j = 0; j < 8; j++) 
    {
        if (crc & 0x80) 
        {
            crc = (crc << 1) ^ 0x07; 
        } else {
            crc <<= 1;
        }
    }
    return crc;
}

/** OK
 * @brief Validates if the Manufacturer Company ID matches the system's target.
 * @return true if the ID matches BEACON_COMPANY_ID, false otherwise.
 */
static bool is_valid_beacon_company_id(uint16_t id)
{
  return (id == BEACON_COMPANY_ID || id == BEACON_COMPANY_ID2);
}

/** OK
 * @brief Validates the device type and the total payload length of the beacon.
 * @return true if both type and length match defined system constants.
 */
static bool is_valid_beacon_type(uint8_t type, uint8_t len)
{
  return (type == BEACON_DEVICE_TYPE && len == BEACON_LEN);
}

/** OK
 * @brief  Verifies the received security key against the local master key.
 * @param  p_key Pointer to the 6-byte key extracted from the frame.
 * @return true: Keys are identical | false: Key mismatch (Unauthorized).
 */
static bool is_valid_beacon_key(const uint8_t * p_key)
{
  return (memcmp(p_key, BEACON_KEY, 6) == 0);
}

/** OK
 * @brief  Validates and classifies the received beacon's destination ID.
 * @param  p_recv_id   Received 5-byte ID from the frame.
 * @param  p_target_id Local assigned ID for comparison.
 * @return 0: Mismatch | 1: Specific Match (Target/MAC) | 2: Broadcast Match.
 */
static uint8_t is_valid_beacon_id_tag(const uint8_t * p_recv_id, const uint8_t * p_target_id)
{
    beacon_rx_type = 0;

    #if (DEVICE == VOTA_ECARD)

        // Check for Broadcast ID (Packet meant for all devices)
        if (memcmp(p_recv_id, ID_BROADCAST, 5) == 0)
        {
            beacon_rx_type = 2;
        }

    #endif

    // Check for MAC-based ID (Hardware specific)
    if (memcmp(p_recv_id, ID_MAC_FRAME, 5) == 0)
    {
        beacon_rx_type = 1;
    }

    // Check for specific assigned Target ID
    if(memcmp(p_recv_id, p_target_id, 5) == 0)
    {
        beacon_rx_type = 1;
    }

    return beacon_rx_type;
}

/** OK
 * @brief  Verifies the data integrity by comparing received CRC with computed CRC.
 * @details This function calculates the CRC-8 of the provided data byte and checks it 
 * against the CRC value extracted from the incoming beacon frame.
 */
static bool is_valid_beacon_crc(uint8_t received_crc, uint8_t data_byte) {
    uint8_t computed_crc = calculate_crc8(data_byte);

    if (computed_crc == received_crc) 
    {
        return true;  
    } 
    else 
    {
        #ifdef DEBUG_BLE_REV
            vota_printf("\n>>> [BEACON_FRAME] CRC_MISMATCH: EXPECTED: 0x%02X, RECEIVED: 0x%02X !!!\n", computed_crc, received_crc);
        #endif

        return false; 
    }
}


/***********************************************

============== TIMER CMD PROCESSS ==============

***********************************************/

/** OK
 * @brief  Validates timer group and sub-timer indices.
 * @param  timer_idx     Main timer group (e.g., SEND_TAG, SLEEP, BATT).
 * @param  sub_timer_idx Sub-timer index within the group.
 * @return true: Both indices are valid | false: Out of range or invalid group.
 */
static bool is_timer_beacon_pos_valid(uint8_t timer_idx ,uint8_t sub_timer_idx) 
{
    bool is_valid = true;

    switch (timer_idx) 
    {
        case BCN_TMR_SEND_TAG:
        {
            if (sub_timer_idx >= BCN_TMR_ST_COUNT) { is_valid = false; }
            break;
        }

        case BCN_TMR_SLEEP:
        {
            if (sub_timer_idx >= BCN_TMR_SLP_COUNT) { is_valid = false; }
            break;
        }

        case BCN_TMR_BATT:
        {
            if (sub_timer_idx >= BCN_TMR_BAT_COUNT) { is_valid = false; }
            break;
        }

        default:
        {
            is_valid = false;
            break;
        }
    }

    if(!is_valid) 
    {
        #ifdef DEBUG_BLE_REV
            vota_printf(">>> [BEACON_TIMER] ERROR_POS: INVALID SUB_TIMER_INDEX (0x%02X), %s\n", sub_timer_idx, timer_beacon_name[timer_idx]);
        #endif
    }

    return is_valid;
}

/** OK
 * @brief  Validates, scales, and checks consistency of timer values.
 * @param  timer_idx     Main group index.
 * @param  sub_timer_idx Sub-timer index.
 * @param  value         Raw 8-bit value from BLE.
 * @param  new_value     Pointer to store the scaled 16-bit result.
 * @return 0: Invalid | 1: Valid (Update needed) | 2: Valid (No change).
 */
static uint8_t is_timer_beacon_val_valid(uint8_t timer_idx, uint8_t sub_timer_idx, uint8_t value, uint16_t *new_value)  
{ 
    if(value == 0) 
    {
        #ifdef DEBUG_BLE_REV
            vota_printf(">>> [BEACON_TIMER] ERROR_VAL: VALUE_TIMER CAN'T BE = %d\n", value); 
        #endif

        return 0;
    }

    switch (timer_idx) 
    {
        case BCN_TMR_SEND_TAG: // SEND_TAG 
        {
            if(sub_timer_idx >= BCN_TMR_ST_MOTION && sub_timer_idx <= BCN_TMR_ST_STAND) 
            {
                *new_value = (uint16_t)value * 100;
            }
            else if(value < 66) { *new_value = (uint16_t)value * 1000; }
            else 
            { 
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_TIMER] ERROR_VAL: INVALID_VALUE = %d AT TIMER.%s.%s\n", value, timer_beacon_name[timer_idx], sub_timer_beacon_name[timer_idx][sub_timer_idx]);
                #endif
                return 0; 
            }

            if (sub_timer_idx == BCN_TMR_ST_MOTION && *new_value > 1000) 
            { 
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_TIMER] ERROR_VAL: VALUE AT TIMER.%s.%s CAN'T BE = %d (MUST BE <= 1000)\n", timer_beacon_name[timer_idx], sub_timer_beacon_name[timer_idx][sub_timer_idx],  *new_value);
                #endif
                return 0; 
            }

            uint16_t temp_send_tag[] = 
            {
                TIMER_T.SEND_TAG.MOTION,
                TIMER_T.SEND_TAG.STAND,
                TIMER_T.SEND_TAG.SLEEP_MODE_1,
                TIMER_T.SEND_TAG.SLEEP_MODE_2,
                TIMER_T.SEND_TAG.SLEEP_MODE_3
            };

            if (temp_send_tag[sub_timer_idx] == *new_value) 
            {
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_TIMER] VALUE_UNCHANGE: %d AT TIMER.%s.%s -> SKIP UPDATE\n", *new_value, timer_beacon_name[timer_idx], sub_timer_beacon_name[timer_idx][sub_timer_idx]);
                #endif
                return 2;
            }

            break;
        }
           
        case BCN_TMR_SLEEP:  
        {
            *new_value = (uint16_t)value;

            uint16_t temp_sleep[] = 
            {
                TIMER_T.SLEEP.MODE_1,
                TIMER_T.SLEEP.MODE_2,
                TIMER_T.SLEEP.MODE_3
            };

            if (temp_sleep[sub_timer_idx] == *new_value) 
            {
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_TIMER] VALUE_UNCHANGE: %d AT TIMER.%s.%s -> SKIP UPDATE\n", *new_value, timer_beacon_name[timer_idx], sub_timer_beacon_name[timer_idx][sub_timer_idx]);
                #endif
                return 2;
            }

            temp_sleep[sub_timer_idx] = *new_value;

            //for (int i = 0; i < 2; i++) 
            //{
            //    if (temp_sleep[i] > temp_sleep[i + 1]) 
            //    {
            //        #ifdef DEBUG_BLE_REV
            //            vota_printf(">>> [BEACON_TIMER] ERROR_VAL: INVALID VALUE %d AT TIMER.%s.%s\n", *new_value, timer_beacon_name[timer_idx], sub_timer_beacon_name[timer_idx][sub_timer_idx]);
            //        #endif
            //        return 0; 
            //    }
            //}
            break;
        }

        case BCN_TMR_BATT: 
        {
            if(sub_timer_idx >= BCN_TMR_BAT_DEFAULT && sub_timer_idx <= BCN_TMR_BAT_HIGH) 
            {
                *new_value = (uint16_t)value * 100;
            }
            else { *new_value = (uint16_t)value; }

            uint16_t temp_batt[] = 
            {
                TIMER_T.BATT.UPDATE_DEFAULT,
                TIMER_T.BATT.UPDATE_HIGH,

                TIMER_T.BATT.INCREASE,
                TIMER_T.BATT.DECREASE,
            };

            if (temp_batt[sub_timer_idx] == *new_value) 
            {
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_TIMER] VALUE_UNCHANGE: %d AT TIMER.%s.%s -> SKIP UPDATE\n", *new_value, timer_beacon_name[timer_idx], sub_timer_beacon_name[timer_idx][sub_timer_idx]);
                #endif
                return 2;
            }
            break; 
        }
    }
    return 1;
}

/** OK
 * @brief  Updates the in-memory Flash structure with the new timer value.
 * @details This function is called ONLY after validation. It maps the validated 
 * new_val to the correct field in FLASH_T and triggers a system-wide flash update flag.
 */
void update_timer_beacon_flash(uint8_t timer_idx, uint8_t sub_timer_idx, uint16_t new_val)
{
    switch (timer_idx)
    {
        case BCN_TMR_SEND_TAG:
        {
            if      (sub_timer_idx == BCN_TMR_ST_MOTION)  { TIMER_T.SEND_TAG.MOTION       = new_val; TIMER_INT.DEFAULT = new_val;}
            else if (sub_timer_idx == BCN_TMR_ST_STAND)   { TIMER_T.SEND_TAG.STAND        = new_val; }
            else if (sub_timer_idx == BCN_TMR_ST_SLEEP_1) { TIMER_T.SEND_TAG.SLEEP_MODE_1 = new_val; }
            else if (sub_timer_idx == BCN_TMR_ST_SLEEP_2) { TIMER_T.SEND_TAG.SLEEP_MODE_2 = new_val; }
            else if (sub_timer_idx == BCN_TMR_ST_SLEEP_3) { TIMER_T.SEND_TAG.SLEEP_MODE_3 = new_val; }
            break;
        }

        case BCN_TMR_SLEEP: 
        {
            if      (sub_timer_idx == BCN_TMR_SLP_MODE_1) { TIMER_T.SLEEP.MODE_1 = new_val; }
            else if (sub_timer_idx == BCN_TMR_SLP_MODE_2) { TIMER_T.SLEEP.MODE_2 = new_val; }
            else if (sub_timer_idx == BCN_TMR_SLP_MODE_3) { TIMER_T.SLEEP.MODE_3 = new_val; }
            break;
        }

        case BCN_TMR_BATT:
        {
            if      (sub_timer_idx == BCN_TMR_BAT_DEFAULT)  { TIMER_T.BATT.UPDATE_DEFAULT = new_val; }
            else if (sub_timer_idx == BCN_TMR_BAT_HIGH)     { TIMER_T.BATT.UPDATE_HIGH    = new_val; }
            else if (sub_timer_idx == BCN_TMR_BAT_INCREASE) { TIMER_T.BATT.INCREASE       = new_val; }
            else if (sub_timer_idx == BCN_TMR_BAT_DECREASE) { TIMER_T.BATT.DECREASE       = new_val; }
            break;
        }

        default:
            return;
    }

    #ifdef DEBUG_BLE_REV
        vota_printf(">>> [BEACON_TIMER] UPDATE_FLASH: TIMER.%s.%s = %d\n", 
                timer_beacon_name[timer_idx], sub_timer_beacon_name[timer_idx][sub_timer_idx], new_val);
    #endif
    
    flag.flash.update = true;
}

/** OK
 * @brief  Orchestrates timer configuration updates from received commands.
 * @param  timer_idx     Main group index.
 * @param  sub_timer_idx Sub-timer index.
 * @param  value         Raw 8-bit value from command payload.
 * @return true: Successfully processed or skipped (no change) | false: Validation error.
 */
static bool process_timer_cmd(uint8_t timer_idx, uint8_t sub_timer_idx, uint8_t value) 
{
    if(is_timer_beacon_pos_valid(timer_idx, sub_timer_idx)) 
    {
        uint16_t new_value;

        uint8_t err_code = is_timer_beacon_val_valid(timer_idx, sub_timer_idx, value, &new_value);

        if(err_code == 1) 
        {
           update_timer_beacon_flash(timer_idx, sub_timer_idx, new_value); 
           return true;
        }
        else if(err_code == 2) {  return true; }
        else { return false; }
    }
    else { return false; }
}


/************************************************

============== CONFIG CMD PROCESSS ==============

*************************************************/

/** OK
 * @brief  Synchronizes validated buffer data to the UWB configuration structure.
 * @param  dest     Pointer to the destination UWB config structure (RAM).
 * @param  src      Pointer to the 8-bit raw data buffer.
 * @param  sfd_val  Reconstructed 16-bit SFD Timeout value.
 */
void sync_config_to_struct(dwt_config_hex_t *dest, uint8_t *src, uint16_t sfd_val) 
{
    dest->chan           = src[0];
    dest->txPreambLength = src[1];
    dest->rxPAC          = src[2];
    dest->txCode         = src[3];
    dest->rxCode         = src[4];
    dest->sfdType        = src[5];
    dest->dataRate       = src[6];
    dest->phrMode        = src[7];
    dest->phrRate        = src[8];
    
    // SFDTO is 16-bit, handled separately from your previous merged logic
    dest->sfdTO          = sfd_val; 
    
    dest->stsMode        = src[10];
    dest->stsLength      = src[11];
    dest->pdoaMode       = src[12];
}

/** OK
 * @brief  Validates UWB configuration parameter values against defined limits.
 * @param  cmd_pos Parameter index (Command Position).
 * @param  value   Input value to validate from BLE frame.
 * @return true: Within valid range | false: Exceeds limit or invalid position.
 */
static bool is_config_beacon_val_valid(uint8_t cmd_pos, uint8_t value)
{
    /* Array of maximum allowed values for each configuration index */
    static const uint8_t max_limits[] = 
    {
        [0x00] = 0x01, [0x01] = 0x09, [0x02] = 0x03, 
        [0x05] = 0x03, [0x06] = 0x02, [0x07] = 0x01, 
        [0x08] = 0x01, [0x0A] = 0x05, [0x0B] = 0x07, [0x0C] = 0x03
    };

    /* Mandatory check: Parameter 0x05 (Channel/PRF) cannot be zero */
    if (cmd_pos == 0x05 && value == 0) 
    { 
        return false; 
    }

    /* Compare input against predefined upper limit */
    uint8_t limit = max_limits[cmd_pos];
    if (limit != 0 && value > limit) 
    { 
        return false; 
    }

    return true;
}

/** OK
 * @brief  Handles UWB configuration commands and reassembles fragmented SFDTO.
 * @param  cmd_pos Parameter index (Index 9 for SFD fragments).
 * @param  value   Raw 8-bit value or 7-bit fragment (Bit 7 is flag).
 * @return true: Success/Partial fragment | false: Validation or index error.
 */
static bool process_config_cmd(uint8_t cmd_pos, uint8_t value) 
{ 
    // Static variables to hold sfdTO fragments across multiple BLE packets
    static uint16_t full_sfdTO   = 0; 
    static uint8_t sfd_high_bits = 0; 
     
    // Boundary check for configuration index
    if (cmd_pos >= CONFIG_BEACON_PACKET_COUNT) 
    {
        vota_printf(">>> [BEACON_CONFIG] ERROR_POS: INVALID POS 0x%02X\n", cmd_pos);
        return false;
    }

    /* * SPECIAL HANDLING FOR sfdTO (Index 9)
     * sfdTO is sent in two 7-bit fragments:
     * Fragment A: 0xxxxxxx (Bit 7 = 0) -> High 7 bits
     * Fragment B: 1xxxxxxx (Bit 7 = 1) -> Low 7 bits
     */
    if (cmd_pos == 9) // Assuming index 9 corresponds to "sfdTO"
    {
        if ((value & 0x80) == 0) // Bit 7 is 0 (Fragment A)
        {
            sfd_high_bits = (value & 0x7F);
            vota_printf(">>> [BEACON_CONFIG] SFDTO FRAGMENT A RECEIVED: 0x%02X\n", sfd_high_bits);
            return true; // Exit early, wait for Fragment B to update mask
        }
        else // Bit 7 is 1 (Fragment B)
        {
            uint8_t sfd_low_bits = (value & 0x7F);

            // Reconstruct 14-bit value: (High << 7) OR Low
            full_sfdTO = (uint16_t)(sfd_high_bits << 7) | sfd_low_bits;
                      
            vota_printf(">>> [BEACON_CONFIG] SFDTO RECONSTRUCTED: 0x%04X\n", full_sfdTO);
        }
    }
    else 
    {
        if(!is_config_beacon_val_valid(cmd_pos, value))
        {
            #ifdef DEBUG_BLE_REV
                vota_printf(">>> [BEACON_CONFIG] ERROR: %s INVALID VALUE = %d\n", config_beacon_name[cmd_pos], value); 
            #endif
            return false;
        }
        config_beacon_buffer[cmd_pos] = value;
    }

    // UPDATE STATUS MASK AND SYNC TO UWB_CONFIG_HEX_T
    if(cmd_pos == 0)
    { 
        config_beacon_received_mask = 0; 
    }

    config_beacon_received_mask |= (1 << cmd_pos);

    // Check if all configuration fragments have been received
    if (config_beacon_received_mask == UWB_CONFIG_MASK_FULL)
    {
        config_beacon_received_mask = 0; // Reset mask for next session

        // Sync to RAM structure / Sync to UWB_CONFIG_HEX_T structure
        sync_config_to_struct(&UWB_CONFIG_HEX_T , config_beacon_buffer, full_sfdTO);

        flag.uwb.config_update = true;
        flag.flash.update      = true;
        
        #ifdef DEBUG_BLE_REV
            vota_printf(">>> [BEACON_CONFIG] ALL PACKETS RECEIVED. UWB & FLASH UPDATE TRIGGERED.\n");
        #endif
    }

    if (cmd_pos != 9)
    {
        #ifdef DEBUG_BLE_REV
          vota_printf(">>> [BEACON_CONFIG] SUCCESS: %s = 0x%02X\n", config_beacon_name[cmd_pos], value);
        #endif
    }

    return true;
}


/***********************************************

============== STATE CMD PROCESSS ==============

***********************************************/

/** OK
 * @brief  Handles device state transitions via BLE commands.
 * @param  cmd_pos Requested state index (from bcn_state_t).
 * @param  value   Security/Validation byte (must be 0xFF).
 * @return true: State updated successfully | false: Invalid index or validation byte.
 */
static bool process_state_cmd(uint8_t cmd_pos, uint8_t value) 
{
    bool is_fira_dhcp_val    = (cmd_pos == BCN_STATE_FIRA) && is_valid_fira_dhcp_value(value);
    bool is_fira_multi_offer = (cmd_pos == BCN_STATE_FIRA) && (value == BCN_FIRA_VAL_MULTI_OFFER);

    if (cmd_pos < BCN_STATE_COUNT && (value == 0xFF || is_fira_dhcp_val || is_fira_multi_offer)) 
    {
        if(flag.state.sos || STATE == STATE_SOS)
        {
            if(cmd_pos == BCN_STATE_RESET)
            {
                STATE = STATE_RESET;  
            }
            else
            {
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_STATE] UNSUCCESSFULL: SOS STATE PROCESSING\n\n");
                #endif
                return false;
            }
        }

        else if(flag.state.airplan)
        {
            if(cmd_pos == BCN_STATE_DEFAULT)
            {
                STATE = STATE_DEFAULT;  
            }
            else if(cmd_pos == BCN_STATE_RESET)
            {
                STATE = STATE_RESET;
            }
            else
            {
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_STATE] UNSUCCESSFULL: AIRPLAN STATE PROCESSING\n\n");
                #endif
                return false;
            }
        }

        else
        {
            if(!flag.mode.eco)
            {
                switch (cmd_pos)
                {
                        #if (DEVICE == VOTA_ECARD)

                            case BCN_STATE_DEFAULT:
                            {
                                STATE = STATE_DEFAULT;
                                if (REF_STATE == STATE_FIRA || STATE == STATE_FIRA)
                                {
                                    /* Skip 1s BLE ACK stall when exiting FiRa so UL-TDoA resumes immediately. */
                                    beacon_rx_type = 0;
                                }
                                break;
                            }
                            case BCN_STATE_OFF_UWB:  { if(REF_STATE == STATE_DEFAULT) {STATE = STATE_OFF_UWB;}  break; }
                            case BCN_STATE_SOS:      { STATE = STATE_SOS;}      break; 
                            case BCN_STATE_IDENTIFY: { if(REF_STATE == STATE_DEFAULT) {STATE = STATE_IDENTIFY;} break; }
                            case BCN_STATE_AIRPLAN:  { if(REF_STATE == STATE_DEFAULT) {STATE = STATE_AIRPLAN;}  break; }

                        #endif

                        case BCN_STATE_TX: { if(REF_STATE == STATE_DEFAULT) {STATE = STATE_TX;} break; }

                        case BCN_STATE_TWR:  
                        {
                            #if (DEVICE == ONTRAK_SIGNAL_RX)

                                if(beacon_frame_recv.measured_rssi <= 65  && STATE == STATE_TX)
                                { 
                                    STATE = STATE_TWR; beacon_rx_type = 1; break; 
                                }
                                else if(beacon_rx_type == 1)
                                {
                                    STATE = STATE_TWR; break;
                                }

                            #elif (DEVICE == VOTA_ECARD)

                                if(abs(rssi_beacon_rev) < 68 && REF_STATE == STATE_DEFAULT && beacon_rx_type == 2)
                                { 
                                    STATE = STATE_TWR; beacon_rx_type = 1; flag.base_satelite = true; break; 
                                }

                                else if(beacon_rx_type == 1  && REF_STATE == STATE_DEFAULT)
                                {
                                    STATE = STATE_TWR; break;
                                }

                                else 
                                {
                                    beacon_rx_type = 0;
                                }

                            #endif

                            break; 
                        }

                        case BCN_STATE_FIRA:
                        {
                            #if (DEVICE == VOTA_ECARD)

                                /* 0) Simultaneous Dual-Tag Broadcast Offer + Discover + Keepalive (id_des = FF..FF, value = 0xFE or 0xFD Dual-Base):
                                 *    - Slot A: id_src[0..1] = Tag_A_MAC[3..4], id_src[2] = dhcp_val_A
                                 *    - Slot B: id_src[3..4] = Tag_B_MAC[3..4], (uint8_t)measured_rssi = dhcp_val_B */
                                if (beacon_rx_type == 2 && (value == BCN_FIRA_VAL_MULTI_OFFER || value == BCN_FIRA_VAL_MULTI_OFFER_DUAL))
                                {
                                    uint32_t sid       = 0U;
                                    uint16_t addr      = 0U;
                                    uint32_t blk_ms    = VOTA_FIRA_BLOCK_DURATION_MS;
                                    bool     dual_base = (value == BCN_FIRA_VAL_MULTI_OFFER_DUAL);
                                    bool     matched   = false;
                                    uint8_t  val_a     = beacon_frame_recv.id_src[2];
                                    uint8_t  val_b     = (uint8_t)beacon_frame_recv.measured_rssi;

                                    if (beacon_frame_recv.id_src[0] == ID_MAC_FRAME[3] &&
                                        beacon_frame_recv.id_src[1] == ID_MAC_FRAME[4] &&
                                        decode_fira_multi_offer_byte(val_a, &sid, &addr, &blk_ms))
                                    {
                                        matched = true;
                                    }
                                    else if (beacon_frame_recv.id_src[3] == ID_MAC_FRAME[3] &&
                                             beacon_frame_recv.id_src[4] == ID_MAC_FRAME[4] &&
                                             decode_fira_multi_offer_byte(val_b, &sid, &addr, &blk_ms))
                                    {
                                        matched = true;
                                    }

                                    if (matched)
                                    {
                                        s_fira_dhcp_ack_sent = false;
                                        beacon_rx_type = 0;

                                        if (REF_STATE == STATE_DEFAULT)
                                        {
                                            vota_fira_set_assigned_slot_dual(sid, addr, blk_ms, dual_base);
                                            STATE = STATE_FIRA;
                                            time_out_fira = 0;
                                        }
                                        else if (REF_STATE == STATE_FIRA || STATE == STATE_FIRA)
                                        {
                                            time_out_fira = 0;
                                            vota_fira_set_assigned_slot_dual(sid, addr, blk_ms, dual_base);
                                        }
                                    }
                                    else if ((REF_STATE == STATE_FIRA || STATE == STATE_FIRA) && abs(rssi_beacon_rev) < 92)
                                    {
                                        /* Active IN_ZONE Tag not in Offer pair: refresh BLE lease silently! */
                                        time_out_fira = 0;
                                        beacon_rx_type = 0;
                                    }
                                    else if (abs(rssi_beacon_rev) < 76 && REF_STATE == STATE_DEFAULT && STATE == STATE_DEFAULT)
                                    {
                                        /* 3rd/new Tag entering zone while Multi-Offer is on air: emit clean 0xFF Discover ACK! */
                                        TickType_t now = xTaskGetTickCount();
                                        if (!s_fira_dhcp_ack_sent ||
                                            (now - s_fira_dhcp_ack_tick) >= pdMS_TO_TICKS(FIRA_DHCP_OFFER_WAIT_MS))
                                        {
                                            static const uint8_t s_default_base_id[5] = {0x00, 0x00, 0x00, 0x00, 0x01};
                                            memcpy(beacon_frame_recv.id_src, s_default_base_id, 5);
                                            beacon_frame_recv.minor.low_byte  = 0xFFU;
                                            beacon_frame_recv.minor.high_byte = calculate_crc8(0xFFU);
                                            beacon_frame_recv.measured_rssi   = -61;

                                            s_fira_dhcp_ack_tick = now;
                                            s_fira_dhcp_ack_sent = true;
                                            beacon_rx_type = 1;
                                            flag.base_satelite = true;
                                        }
                                        else
                                        {
                                            beacon_rx_type = 0;
                                        }
                                    }
                                    else
                                    {
                                        beacon_rx_type = 0;
                                    }
                                }
                                /* 1) Broadcast Discover / Lease Refresh (id_des = FF..FF, value = 0xFF) */
                                else if (beacon_rx_type == 2 && value == 0xFF)
                                {
                                    if (abs(rssi_beacon_rev) < 76 && REF_STATE == STATE_DEFAULT && STATE == STATE_DEFAULT)
                                    {
                                        TickType_t now = xTaskGetTickCount();
                                        if (!s_fira_dhcp_ack_sent ||
                                            (now - s_fira_dhcp_ack_tick) >= pdMS_TO_TICKS(FIRA_DHCP_OFFER_WAIT_MS))
                                        {
                                            /* BLE DHCP Discover: stay in STATE_DEFAULT and emit 1s BLE ACK carrying ID_MAC_FRAME[5].
                                             * Cooldown keeps BLE scan active afterward to receive Base's unicast Offer. */
                                            s_fira_dhcp_ack_tick = now;
                                            s_fira_dhcp_ack_sent = true;
                                            beacon_rx_type = 1;
                                            flag.base_satelite = true;
                                        }
                                        else
                                        {
                                            beacon_rx_type = 0;
                                        }
                                    }
                                    else if ((REF_STATE == STATE_FIRA || STATE == STATE_FIRA) && abs(rssi_beacon_rev) < 92)
                                    {
                                        /* Already in FiRa: refresh lease silently even with hand/body BLE attenuation (-92 dBm). */
                                        time_out_fira = 0;
                                        beacon_rx_type = 0;
                                    }
                                    else
                                    {
                                        beacon_rx_type = 0;
                                    }
                                }
                                /* 2) Unicast BLE DHCP Offer (id_des = ID_MAC_FRAME/ID_TAG_FRAME, value = [sess_idx<<4 | slot 1..8]) */
                                else if (beacon_rx_type == 1 && is_fira_dhcp_val)
                                {
                                    uint32_t sid       = VOTA_FIRA_BASE_SESSION_ID + (uint32_t)((value >> 4) & 0x0FU);
                                    uint16_t addr      = (uint16_t)(value & 0x0FU);
                                    uint8_t  blk_code  = (uint8_t)beacon_frame_recv.measured_rssi;
                                    bool     dual_base = false;
                                    uint32_t blk_ms    = VOTA_FIRA_BLOCK_DURATION_MS;
                                    if (blk_code >= 68U && blk_code <= 126U)
                                    {
                                        dual_base = true;
                                        blk_ms    = (uint32_t)(blk_code - 64U) * 25U;
                                    }
                                    else if (blk_code >= 4U && blk_code <= 62U)
                                    {
                                        blk_ms = (uint32_t)blk_code * 25U;
                                    }

                                    s_fira_dhcp_ack_sent = false;
                                    /* Jump into STATE_FIRA immediately without 1s Offer ACK stall;
                                     * DK-05 confirms Tag presence directly via UWB PROBING -> IN_ZONE. */
                                    beacon_rx_type = 0;

                                    if (REF_STATE == STATE_DEFAULT)
                                    {
                                        vota_fira_set_assigned_slot_dual(sid, addr, blk_ms, dual_base);
                                        STATE = STATE_FIRA;
                                        time_out_fira = 0;
                                    }
                                    else if (REF_STATE == STATE_FIRA || STATE == STATE_FIRA)
                                    {
                                        time_out_fira = 0;
                                        vota_fira_set_assigned_slot_dual(sid, addr, blk_ms, dual_base);
                                    }
                                }
                                /* 3) Unicast legacy direct start (value = 0xFF -> Session 42, slot 1) */
                                else if (beacon_rx_type == 1 && value == 0xFF)
                                {
                                    s_fira_dhcp_ack_sent = false;
                                    beacon_rx_type = 0;

                                    if (REF_STATE == STATE_DEFAULT)
                                    {
                                        vota_fira_set_assigned_slot(VOTA_FIRA_BASE_SESSION_ID, 0x0001U);
                                        STATE = STATE_FIRA;
                                        time_out_fira = 0;
                                    }
                                    else if (REF_STATE == STATE_FIRA || STATE == STATE_FIRA)
                                    {
                                        time_out_fira = 0;
                                    }
                                }
                                else
                                {
                                    beacon_rx_type = 0;
                                }

                            #endif

                            break;
                        }

                        case BCN_STATE_RESET:    { STATE = STATE_RESET;    break; }
            
                        default: { return false; }
                }
            }
            else
            {
                switch (cmd_pos)
                {
                    case BCN_STATE_DEFAULT:  { break; }
                    case BCN_STATE_TX:       { break; }
                    case BCN_STATE_OFF_UWB:  { break; }
                    case BCN_STATE_SOS:      { break; }
                    case BCN_STATE_IDENTIFY: { break; }
                    case BCN_STATE_TWR:  
                    {
                        break; 
                    }
                    case BCN_STATE_FIRA:     { break; }
                    case BCN_STATE_AIRPLAN:  { break; }
            
                    case BCN_STATE_RESET:    { STATE = STATE_RESET;    break; }
                    default: 
                    {    
                        return false; 
                    }
                }
            }
        }

        #ifdef DEBUG_BLE_REV
            vota_printf(">>> [BEACON_STATE] SUCCESSFULL: %s (POS: 0x%02X), Value: %u\n\n", 
                    state_beacon_name[cmd_pos], cmd_pos, value);
        #endif

        return true;
    }
    else 
    {
        #ifdef DEBUG_BLE_REV
            vota_printf(">>> [BEACON_STATE] ERROR_POS: INVALID POS %d\n", cmd_pos);
        #endif
        return false;
    }
}


/************************************************

================ ID CMD PROCESSS ================

************************************************/

#define BCD2DEC(bcd) ((((bcd) >> 4) * 10) + ((bcd) & 0x0F))

/** OK
 * @brief  Reassembles a 10-digit ID from 5 BCD-encoded BLE fragments.
 * @param  cmd_pos  Fragment index (1 to 5).
 * @param  value    BCD byte representing 2 digits (e.g., 0x25 -> 25).
 * @return true: Success/Partial | false: Invalid position index.
 */
static bool process_id_cmd(uint8_t cmd_pos, uint8_t value) 
{
    if (cmd_pos < 0x01 || cmd_pos > 0x05) 
    { 
        #ifdef DEBUG_BLE_REV
            vota_printf(">>> [BEACON_ID] ERROR_POS: INVALID POS %d\n", cmd_pos);
        #endif
        return false; 
    }

    #ifdef DEBUG_BLE_REV
        vota_printf(">>> [BEACON_ID] SUCCESSFULL: POS: 0x%02X, Value: %u\n\n", cmd_pos, value);
    #endif

    id_beacon_buffer[cmd_pos - 1] = value;

    // Mark the current packet as received in the bitmask
    if(cmd_pos == 0x01) 
    {
        id_beacon_received_mask = 0;
    }

    id_beacon_received_mask |= (1 << (cmd_pos - 1));

    if (id_beacon_received_mask == ID_MASK_FULL) 
    {
        uint32_t temp_id = 0;

        temp_id  = (uint32_t)BCD2DEC(id_beacon_buffer[0]) * 100000000;
        temp_id += (uint32_t)BCD2DEC(id_beacon_buffer[1]) * 1000000;
        temp_id += (uint32_t)BCD2DEC(id_beacon_buffer[2]) * 10000;
        temp_id += (uint32_t)BCD2DEC(id_beacon_buffer[3]) * 100;
        temp_id += (uint32_t)BCD2DEC(id_beacon_buffer[4]);

        id_beacon_received_mask  = 0;
        tx_tag.Src               = temp_id;

        flag.flash.update = true;
    }

    return true;
}


/*************************************************

============== REQUEST CMD PROCESSS ==============

**************************************************/

/** OK
 * @brief  Handles incoming system info requests (Group: BCN_CMD_GRP_REQUEST).
 * @param  cmd_pos Requested data type (CONFIG, STATE, or ID).
 * @param  value   Validation byte (must be 0xFF).
 * @return true: Request accepted and flags set | false: Invalid type or value.
 */
static bool process_request_cmd(uint8_t cmd_pos, uint8_t value) 
{
    // Check if the value is valid (Must be 0xFF as per your protocol)
    if(value != 0xFF) 
    { 
        #ifdef DEBUG_BLE_REV
            vota_printf(">>> [BEACON_REQUEST]: ERROR_VAL: INVALID_VALUE = 0x%02X (EXPECTED 0xFF)\n", value);
        #endif
        return false; 
    }

    //if(flag.ble.request.cmd != 0xFF) { return false; }

    // Validate cmd_pos and assign to flag.request.cmd
    switch (cmd_pos) 
    {
        case 0x00:
        case BEACON_CMD_CONFIG:
        case BEACON_CMD_STATE:
        case BEACON_CMD_ID:

            flag.ble.request.cmd = cmd_pos;
            break;

        default:
        {
            #ifdef DEBUG_BLE_REV
                vota_printf(">>> [BEACON_REQUEST]: ERROR: INVALID POSITION 0x%02X\n", cmd_pos);
            #endif
            return false;
        }
    }

    flag.ble.request.config_frame = true;

    #ifdef DEBUG_BLE_REV
        vota_printf(">>> [BEACON_REQUEST]: SUCCESSFULL: 0x%02X\n\n", cmd_pos);
    #endif
    return true;
}


/*************************************************

============== SETTING CMD PROCESSS ==============

**************************************************/

static bool process_setting_cmd(uint8_t cmd_pos, uint8_t value) 
{
    switch (cmd_pos) 
    {
        case BCN_SETTING_CHARGE:
        {
            if(value == 0xFF)
            {
                if(!FLASH_T.SETTING.CHARGE_TX)
                {
                    FLASH_T.SETTING.CHARGE_TX = true;
                    flag.flash.update = true;
                }
                vota_printf(">>> [BEACON_SETTING]: SUCCESSFULL: ENABLE TX WHEN CHARGE\n\n");
                return true;
            }
            else if(value == 0x00)
            {
                if(FLASH_T.SETTING.CHARGE_TX)
                {
                    FLASH_T.SETTING.CHARGE_TX = false;
                    flag.flash.update = true;
                }
                vota_printf(">>> [BEACON_SETTING]: SUCCESSFULL: DISABLE TX WHEN CHARGE\n\n");
                return true;
            }
            else 
            {
                vota_printf(">>> [BEACON_SETTING]: ERROR_VAL: INVALID_VALUE = 0x%02X (EXPECTED 0xFF OR 0x00)\n", value);
                return false;
            }
            break;
        }

        case BCN_SETTING_OTA: 
        {
            if(value == 0xFF && !flag.state.airplan)
            {
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_SETTING]: SUCCESSFULL: ENTERING OTA MODE...\n");
                #endif

                flag.ble.ota = true;
                beacon_rx_type = 1;
                return true;
            }
            else
            {
                #ifdef DEBUG_BLE_REV
                    if(flag.state.airplan)
                    {
                        vota_printf(">>> [BEACON_SETTING]: AIRPLAN_MODE: CANT'T_OTA\n");
                    }
                    else
                    {
                        vota_printf(">>> [BEACON_SETTING]: ERROR_VAL: INVALID_OTA_KEY 0x%02X\n", value);
                    }
                #endif

                return false;
            }
            break;
        }

        case BCN_SETTING_SYS_DEFAULT_CONFIG:
        {
            if(value == 0xFF)
            {
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_SETTING]: SUCCESSFULL: RETURN TO SYSTEM_DEFAULT_CONFIG...\n");
                #endif

                flag.ble.sys_config_default = true;
                flag.flash.update           = true;
                return true;
            }
            else
            {
                #ifdef DEBUG_BLE_REV
                    vota_printf(">>> [BEACON_SETTING]: ERROR_VAL: INVALID_SYSTEM_DEFAULT_CONFIG_KEY 0x%02X\n", value);
                #endif

                return false;
            }
            break;
        }

        case BCN_SETTING_SLEEP:
        {
            if(value == 0xFF)
            {
                if(!FLASH_T.SETTING.SLEEP)
                {
                    FLASH_T.SETTING.SLEEP = true;
                    flag.flash.update     = true;
                }
                vota_printf(">>> [BEACON_SETTING]: SUCCESSFULL: ENABLE_SLEEP_MODE\n\n");
                return true;
            }
            else if(value == 0x00)
            {
                if(FLASH_T.SETTING.SLEEP)
                {
                    FLASH_T.SETTING.SLEEP = false;
                    flag.flash.update     = true;
                }
                vota_printf(">>> [BEACON_SETTING]: SUCCESSFULL: DISABLE_SLEEP_MODE\n\n");
                return true;
            }
            else 
            {
                vota_printf(">>> [BEACON_SETTING]: ERROR_VAL: INVALID_VALUE = 0x%02X (EXPECTED 0xFF OR 0x00)\n", value);
                return false;
            }
            break;
        }

        default:
        {
            #ifdef DEBUG_BLE_REV
                vota_printf(">>> [BEACON_SETTING]: ERROR: INVALID POSITION 0x%02X\n", cmd_pos);
            #endif

            return false;
        }
    }
}


/******************************************************

=== BEACON DATA PARSING AND CLASSIFICATION FUNCTION ===

*******************************************************/

/** OK
 * @brief  Main Dispatcher for routing BLE packets to specific sub-handlers.
 * @param  cmd_id  Command Group ID (Timer, Config, State, etc.).
 * @param  cmd_pos Parameter index within the group.
 * @param  value   Data payload or validation byte.
 * @return true: Routed and processed successfully | false: Unknown ID or handler error.
 */
static bool handle_beacon_frame(uint8_t cmd_id, uint8_t cmd_pos, uint8_t value)
{
    bool is_sos = (flag.state.sos || STATE == STATE_SOS);

    if (cmd_id <= BEACON_CMD_TIMER && !is_sos && !flag.mode.eco) 
    {
        return process_timer_cmd(cmd_id, cmd_pos, value);
    }

    else if (cmd_id == BEACON_CMD_CONFIG && !is_sos && !flag.mode.eco) 
    {
        return process_config_cmd(cmd_pos, value);
    }

    else if (cmd_id == BEACON_CMD_STATE) 
    {
        return process_state_cmd(cmd_pos, value);
    }

    else if (cmd_id == BEACON_CMD_ID && !is_sos && !flag.mode.eco) 
    {
        return process_id_cmd(cmd_pos, value);
    }

    else if (cmd_id == BEACON_CMD_REQUEST && !is_sos && !flag.mode.eco) 
    {
        return process_request_cmd(cmd_pos, value);
    }

    else if (cmd_id == BEACON_CMD_SETTING && !is_sos && !flag.mode.eco) 
    {
        return process_setting_cmd(cmd_pos, value);
    }

    else
    {
        if(is_sos)
        {
            #ifdef DEBUG_BLE_REV
                vota_printf(">>> [BEACON_FRAME] UNSUCCESSFULL: SOS_STATE_PROCESSING\n\n");
            #endif    
        }
        else if(flag.mode.eco)
        {
            #ifdef DEBUG_BLE_REV
                vota_printf(">>> [BEACON_FRAME] UNSUCCESSFULL: SYSTEM_IN_ECO_MODE\n\n");
            #endif    
        }
        else
        {
            #ifdef DEBUG_BLE_REV
                vota_printf(">>> [BEACON_FRAME] UNKNOWN ID 0x%02X IGNORED.\n", cmd_id);
            #endif
        }

        return false;
    }
}

/** OK
 * @brief  Parses BLE reports to extract and validate custom beacon frames.
 * @details Iterates through AD structures to find Manufacturer Specific Data. 
 * Performs multi-layer validation (ID, Type, Key, CRC) before syncing data 
 * and handling ACK or Command responses.
 *
 * @param[in] p_adv_report Pointer to the received BLE advertising report.
 */
void beacon_data_parse(ble_gap_evt_adv_report_t const * p_adv_report)
{
    uint32_t index = 0;
    uint8_t * p_data = (uint8_t *)p_adv_report->data.p_data;
    uint16_t  data_len = p_adv_report->data.len;

    while (index < data_len)
    {
        uint8_t field_len = p_data[index];
        if (field_len == 0 || (index + 1U + field_len) > data_len)
        {
            break;
        }
        uint8_t field_type = p_data[index + 1];

        if (field_type == BLE_GAP_AD_TYPE_MANUFACTURER_SPECIFIC_DATA &&
            field_len >= (1U + sizeof(beacon_frame_t)))
        {
            beacon_frame_t * p_temp = (beacon_frame_t *)&p_data[index + 2];

            // Perform individual checks using separate functions
            #if (DEVICE == ONTRAK_SIGNAL_RX)

                if (is_valid_beacon_company_id(p_temp->company_identifier) &&
                    is_valid_beacon_type(p_temp->device_type, p_temp->adv_data_length) &&
                    is_valid_beacon_key(p_temp->beacon_key) &&
                    is_valid_beacon_id_tag(p_temp->id_des, ID_TAG_FRAME) != 0 &&
                    is_valid_beacon_crc(p_temp->minor.high_byte, p_temp->minor.low_byte) && STATE != STATE_TWR_INI)

            #elif (DEVICE == VOTA_ECARD)

                bool hdr_ok = is_valid_beacon_company_id(p_temp->company_identifier) &&
                              is_valid_beacon_type(p_temp->device_type, p_temp->adv_data_length) &&
                              is_valid_beacon_key(p_temp->beacon_key) &&
                              is_valid_beacon_crc(p_temp->minor.high_byte, p_temp->minor.low_byte);
                uint8_t id_match = hdr_ok ? is_valid_beacon_id_tag(p_temp->id_des, ID_TAG_FRAME) : 0U;

                /* Multi-Tag BLE Keepalive: if already in STATE_FIRA and we hear the Base sending
                 * a valid BCN_STATE_FIRA DHCP Offer (value = [sess<<4|slot]) to a sibling Tag at
                 * good RSSI, refresh our own BLE lease timer passively so Unicast Offers to other
                 * Tags never starve us into BLE TIMEOUT! */
                if (hdr_ok &&
                    id_match == 0U &&
                    (REF_STATE == STATE_FIRA || STATE == STATE_FIRA) &&
                    p_temp->major.cmd_id == BEACON_CMD_STATE &&
                    p_temp->major.cmd_pos == BCN_STATE_FIRA &&
                    is_valid_fira_dhcp_value(p_temp->minor.low_byte) &&
                    abs(p_adv_report->rssi) < 92)
                {
                    time_out_fira = 0;
                }

                if (id_match != 0U)

            #endif
            {
                // Synchronize data to global struct
                memcpy(&beacon_frame_recv, p_temp, sizeof(beacon_frame_t));

                debug_beacon_rev(p_adv_report);

                rssi_beacon_rev =  p_adv_report->rssi;

                if (flag.ble.request.cmd != 0xFF)
                {
                    memcpy(beacon_frame_recv.id_des, beacon_frame_send.id_des, 5);
                    memcpy(beacon_frame_recv.id_src, beacon_frame_send.id_src, 5);

                    // Compare sent frame with received frame to verify successful transmission
                    if (memcmp(&beacon_frame_send, &beacon_frame_recv, sizeof(beacon_frame_t)) == 0) 
                    { 
                        // SUCCESS: Frame confirmed by receiver
                        if(beacon_tx_index == 9)
                        {
                            if(!beacon_tx_send_fragment_b)
                            {
                                beacon_tx_send_fragment_b = true;

                                #ifdef DEBUG_BLE_SEND
                                    vota_printf(">>> [BEACON_TX]: CONFIRMED: FRAME MATCHED. INCREMENTING INDEX TO %dB\n\n", beacon_tx_index);
                                #endif
                            }
                            else 
                            {
                                beacon_tx_index++; 
                                beacon_rx_ack = true;
                                beacon_tx_send_fragment_b = false;
                            }
                        }
                        else 
                        {
                            beacon_tx_index++; 
                            beacon_rx_ack = true;
                            beacon_request_time_out = 0;
                            
                            #ifdef DEBUG_BLE_SEND
                                vota_printf(">>> [BEACON_TX]: CONFIRMED: FRAME MATCHED. INCREMENTING INDEX TO %d\n\n", beacon_tx_index);
                            #endif
                        }
                    }
                    else 
                    {
                        // FAILURE: Frames do not match (Potential data corruption or wrong response)
                        beacon_rx_ack = false;

                        #ifdef DEBUG_BLE_SEND
                            vota_printf(">>> [BEACON_TX]: WARNING: FRAME MISMATCH. RETRYING OR WAITING FOR SYNC...\n\n");
                        #endif
                    }
                }
                else
                {
                    beacon_rx_ack = false;
                }

                if(flag.ble.request.cmd == 0xFF && handle_beacon_frame(beacon_frame_recv.major.cmd_id, beacon_frame_recv.major.cmd_pos, beacon_frame_recv.minor.low_byte) && !beacon_rx_ack)
                {
                    if(beacon_rx_type == 1)
                    {
                        flag.ble.ack = true;
                    }
                } 
            }
        }

        index += field_len + 1;
    }
}