#include "uwb_frame.h"
#include "sys_flags.h"
#include "flash_types.h"
#include "sys_debug.h"

volatile tag_frame_t tx_tag = {
    .Des       = 0, // Destination address, can be 0 for broadcast
    .Src       = 0, // Source address (device ID)
    .Packet_Id = 0, // Increment every time a packet is sent

    .Data.TAG  = 
    {
        .Type    = DATA_TYPE, // Normal data
        .Battery = 0,         // Battery percentage
        .Motion  = 0,         // Motion detected flag
        .Button  = 0,         // Button not pressed
 
        .Custom.U32_Init = {0, 0, 0}, // No extended/custom data
    },

    .Cmd = 7,     // Command code that the server can interpret
    .TypeDev = 1, // Device type, e.g. normal TAG = 1
    .DCRC = 0     // CRC, ignored if not used
};

void send_tx_tag_msg(uint32_t time_ms)
{
    // Update Packet ID on each transmission
    tx_tag.Packet_Id++;

    tx_tag.Data.TAG.Custom.ETAG.Temp = (tx_tag.Data.TAG.Custom.ETAG.Temp & 0x00FF) | ((uint16_t)STATE << 8);

    uint8_t setting = 0;

    if (flag.charge != 0)          setting |= (1 << 0);
    if (FLASH_T.SETTING.CHARGE_TX) setting |= (1 << 1); 
    if (FLASH_T.SETTING.SLEEP)     setting |= (1 << 2); 

    tx_tag.Data.TAG.Custom.ETAG.Version = (tx_tag.Data.TAG.Custom.ETAG.Version & 0x00FF) | ((uint16_t)setting << 8);

    // Print log before transmission

    printf_TRILE("\n\n>>> [UWB_TX][%d]: Packet #%lu | ID=%lu | Button=%d | Motion=%d | Batt=%d | State=0x%02X\n",

           time_ms,
           tx_tag.Packet_Id,
           tx_tag.Src,
           tx_tag.Data.TAG.Button,
           tx_tag.Data.TAG.Motion,
           tx_tag.Data.TAG.Battery,
           (uint8_t)(tx_tag.Data.TAG.Custom.ETAG.Temp >> 8));

    // Clear TX flag
    dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);

    // Write data to TX buffer
    dwt_writetxdata(sizeof(tag_frame_t), (uint8_t *)&tx_tag, 0);

    // Configure frame control (length + FCS)
    dwt_writetxfctrl(sizeof(tag_frame_t) + FCS_LEN, 0, 0);

    // Start transmission
    int tx_ret = dwt_starttx(DWT_START_TX_IMMEDIATE);

    // Wait for transmission to complete 
    uint32_t tx_lo = 0;
    waitforsysstatus(&tx_lo, NULL, DWT_INT_TXFRS_BIT_MASK, 0);
    SEGGER_RTT_printf(0, "[UWB_TX_STAT] ret=%d lo=0x%08X\r\n", tx_ret, (unsigned)tx_lo);

    // Clear TX flag after transmission
    dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
}