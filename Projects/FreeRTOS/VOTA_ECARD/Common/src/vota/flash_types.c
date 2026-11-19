#include "flash_types.h"

uint8_t ID_TAG_FRAME[5];
uint8_t ID_MAC_FRAME[5];
uint8_t ID_BROADCAST[5] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

flash_t FLASH_T;

/*
======================================================
=============== DEFAULT CONFIGURATION ================
======================================================
*/

flash_t FLASH_DEFAULT = 
{
    .ID_TAG    = SERIAL_ID_TAG,
    .BATT      = 0,
    .CFG_MAGIC = 0x14052002u, 
    .CRC       = 0,

    .SETTING = 
    {
        .CHARGE_TX = true,
        .SLEEP     = false,
    },

    .TIMER = 
    {
        .SEND_TAG = 
        {
            #if (DEVICE == ONTRAK_SIGNAL_RX)

                .MOTION       = 500, // Interval between packet transmissions when NO movement is detected (ms).
                .STAND        = 500, // Interval between packet transmissions when movement IS detected (ms).

                .SLEEP_MODE_1 = 500, // Transmission interval in Sleep Mode 1 (ms).
                .SLEEP_MODE_2 = 500, // Transmission interval in Sleep Mode 2 (ms).
                .SLEEP_MODE_3 = 500, // Transmission interval in Sleep Mode 3 (ms).

            #elif (DEVICE == VOTA_ECARD)

                .MOTION       = 500,   // Interval between packet transmissions when NO movement is detected (ms).
                .STAND        = 1000,  // Interval between packet transmissions when movement IS detected (ms).

                .SLEEP_MODE_1 = 5000,  // Transmission interval in Sleep Mode 1 (ms).
                .SLEEP_MODE_2 = 10000, // Transmission interval in Sleep Mode 2 (ms).
                .SLEEP_MODE_3 = 60000, // Transmission interval in Sleep Mode 3 (ms).

            #endif
        },

        .SLEEP = 
        {
            // If flag_motion == 0 for this duration (minutes), switch to respective Sleep Mode.
            .MODE_1       = 5,  
            .MODE_2       = 10, 
            .MODE_3       = 60, 
        },

        .MOTION = 
        {
            .OFF          = 3000,  // Duration to confirm No movement (ms). flag_motion = 0.
        },

        .BATT = 
        {
            .UPDATE_DEFAULT = 3000, // Idle battery percentage update interval (ms).
            .UPDATE_HIGH    = 1000, // Fast update interval when battery is low (ms).

            .INCREASE       = 1,    // Threshold to consider battery increase (minute).
            .DECREASE       = 1,    // Threshold to consider battery decrease (minute).
        },

        .UART = 
        {
            .LED          = 5000,  // UART LED timeout or interval.
        },

        .LED1 = 
        {
            .BLINK        = 10000, // Duration for red LED blinking and SOS status transmission (ms).
            .BLINK_MS     = 100,   // Red LED blink duration (ms).
        }, 
    
        .AIRPLAN = 
        {
            .MODE         = 3000,  // Airplane mode timeout/duration.
        },
    },
};

/*
======================================================
================== HELPER FUNCTIONS ==================
======================================================
*/

/** OK
 * @brief Converts a uint32_t ID into a 5-byte Packed BCD (Hex) array.
 * @details Each byte in the output array stores two decimal digits. 
 * For example, if target_id is 123456, the array will store [0x00, 0x00, 0x12, 0x34, 0x56].
 */
void convert_uint32_to_hex_array(uint32_t target_id, uint8_t * id_array)
{
    uint32_t temp = target_id;

    // Iterate backwards to fill the array from the least significant digits (right to left)
    for (int i = 4; i >= 0; i--)
    {
        // Extract the last two decimal digits (e.g., 123456 % 100 = 56)
        uint8_t pair = (uint8_t)(temp % 100); 
       
        // Encode the two digits into a single byte (Packed BCD)
        // (pair / 10) puts the tens digit in the upper nibble
        // (pair % 10) puts the ones digit in the lower nibble
        id_array[i] = ((pair / 10) << 4) | (pair % 10);

        // Shift the number right by two decimal places for the next iteration
        temp /= 100; 
    }
}