#include "sys_debug.h"

system_debug_t DBG = 
{
    .SYSTEM = true,

    #if (DEVICE == ONTRAK_SIGNAL_RX)

        .OS = false,

    #elif (DEVICE == VOTA_ECARD)

        // HELLO

    #endif

    .CONFIG_UWB   = true,
    .CONFIG_TIMER = false,
};

#if (DEBUG_TRILE_LOG)
/** OK
 * @brief Custom printf function for TRILE projects (VOTA/ECARD).
 * Optimized for low power consumption by checking debugger status.
 * * @param fmt Format string (standard printf style).
 * @return int Number of characters printed, or 0 if logging is disabled/inactive.
 */
int printf_TRILE(const char *fmt, ...) 
{
    if(DBG.SYSTEM)
    {
        int      n;
        char     aBuffer[PRINTF_BUFFER_SIZE_TRILE];
        va_list  args;

        va_start(args, fmt);
    
        // Format string into local buffer
        n = vsnprintf(aBuffer, sizeof(aBuffer), fmt, args);
    
        if (n > 0) 
        {
            // Limit write size to buffer capacity
            unsigned int num_to_write = (n >= (int)sizeof(aBuffer)) ? (int)sizeof(aBuffer) : n;
        
            // Write to SEGGER RTT Terminal
            SEGGER_RTT_Write(0, aBuffer, num_to_write);
        }
    
        va_end(args);
        return n;
    }
    else
    {
        // RELEASE MODE: Function does nothing and returns 0.
        // This allows the compiler to optimize out the calls.
        (void)fmt; // Avoid unused parameter warning
        return 0;
    }
}
#endif


void debug_beacon_rev(ble_gap_evt_adv_report_t const * p_adv_report)
{
    #if (DEBUG_BLE_REV)
        printf_TRILE("\r\n--- [BEACON DETECTED] ---\r\n");

        uint16_t major  = (beacon_frame_recv.major.cmd_id << 8)    | beacon_frame_recv.major.cmd_pos;
        uint16_t minor  = (beacon_frame_recv.minor.high_byte << 8) | beacon_frame_recv.minor.low_byte;
        int8_t tx_power =  beacon_frame_recv.measured_rssi;

        // 3 Print UUID (16 bytes, from index 4 to 19)
        printf_TRILE("UUID  : ");

        // 3.1 In Encryption Key (4 bytes)
        for (int i = 0; i < 6; i++) {printf_TRILE("%02X", beacon_frame_recv.beacon_key[i]);}

        // 3.2 In ID Base (10 bytes)
        for (int i = 0; i < 10; i++) {printf_TRILE("%02X", beacon_frame_recv.id_src[i]);}

        // 4. Print debug information
        printf_TRILE("\r\nMajor : %u (0x%04X)", major, major);
        printf_TRILE("\r\nMinor : %u (0x%04X)", minor, minor);
        printf_TRILE("\r\nRSSI  : %d dBm", p_adv_report->rssi);
        printf_TRILE("\r\nTX Pwr: %d dBm (at 1m)", tx_power);
        printf_TRILE("\r\n-----------------------\r\n");
     #endif
}

void debug_beacon_send(void)
{
    #if (DEBUG_BLE_SEND)
        printf_TRILE("\r\n--- BEACON SEND ---\r\n");

        uint16_t major  = (beacon_frame_send.major.cmd_id << 8) | beacon_frame_send.major.cmd_pos;
        uint16_t minor  = (beacon_frame_send.minor.high_byte << 8) | beacon_frame_send.minor.low_byte;
        int8_t tx_power = beacon_frame_send.measured_rssi;

        // Print UUID (16 bytes total: 6 bytes Key + 5 bytes Src + 5 bytes Des)
        printf_TRILE("UUID   : ");

        // 1. In Encryption Key (6 bytes)
        for (int i = 0; i < 6; i++) {
            printf_TRILE("%02X", beacon_frame_send.beacon_key[i]);
        }

        // 2. In ID Source (5 bytes)
        for (int i = 0; i < 5; i++) {
            printf_TRILE("%02X", beacon_frame_send.id_src[i]);
        }

        // 3. In ID Destination (5 bytes)
        for (int i = 0; i < 5; i++) {
            printf_TRILE("%02X", beacon_frame_send.id_des[i]);
        }

        // Print debug information
        printf_TRILE("\r\nMajor  : %u (0x%04X)", major, major);
        printf_TRILE("\r\nMinor  : %u (0x%04X)", minor, minor);
        printf_TRILE("\r\nTX Pwr : %d dBm (at 1m)", tx_power);
        printf_TRILE("\r\n-----------------------\r\n");
   #endif
}

bool debug_print_config(dwt_config_t *cfg) {
  printf_TRILE("\n----- [UWB CONFIG DEBUG] -----\n");

  // 1. Channel
  printf_TRILE("1.  Channel:         ");
  switch(cfg->chan) {
      case 5:   printf_TRILE("Channel 5\n"); break;
      case 9:   printf_TRILE("Channel 9\n"); break;
      default:  printf_TRILE("ERROR: Channel\n"); break;
  }
    
  // 2. txPreambLength
  printf_TRILE("2.  TX Preamble Len: ");
  switch(cfg->txPreambLength) {
      case DWT_PLEN_4096: printf_TRILE("DWT_PLEN_4096\n"); break;
      case DWT_PLEN_2048: printf_TRILE("DWT_PLEN_2048\n"); break;
      case DWT_PLEN_1536: printf_TRILE("DWT_PLEN_1536\n"); break;
      case DWT_PLEN_1024: printf_TRILE("DWT_PLEN_1024\n"); break;
      case DWT_PLEN_512:  printf_TRILE("DWT_PLEN_512\n"); break;
      case DWT_PLEN_256:  printf_TRILE("DWT_PLEN_256\n"); break;
      case DWT_PLEN_128:  printf_TRILE("DWT_PLEN_128\n"); break;
      case DWT_PLEN_72:   printf_TRILE("DWT_PLEN_72\n"); break;
      case DWT_PLEN_64:   printf_TRILE("DWT_PLEN_64\n"); break;
      case DWT_PLEN_32:   printf_TRILE("DWT_PLEN_32\n"); break;
      default:            printf_TRILE("ERROR: RX PAC TX Preamble Len\n"); break;
  }

  // 3. rxPAC
  printf_TRILE("3.  RX PAC Size:     ");
  switch(cfg->rxPAC) {
      case DWT_PAC8:  printf_TRILE("DWT_PAC8\n"); break;
      case DWT_PAC16: printf_TRILE("DWT_PAC16\n"); break;
      case DWT_PAC32: printf_TRILE("DWT_PAC32\n"); break;
      case DWT_PAC64: printf_TRILE("DWT_PAC64\n"); break;
      default:        printf_TRILE("ERROR: RX PAC\n"); break;
  }

  // 4. PRF Codes
  printf_TRILE("4.  PRF Codes:       TX Code: %u, RX Code: %u\n", cfg->txCode, cfg->rxCode);

  // 5. sfdType
  printf_TRILE("5.  SFD Type:        ");
  switch(cfg->sfdType) {
      case 1:  printf_TRILE("DW 8-bit\n"); break;
      case 2:  printf_TRILE("DW 16-bit\n"); break;
      case 3:  printf_TRILE("4z BPRF\n"); break;
      default: printf_TRILE("ERROR: SFD Type\n"); break;
  }

  // 6. dataRate
  printf_TRILE("6.  Data Rate:       ");
  switch(cfg->dataRate) {
      case DWT_BR_850K:   printf_TRILE("DWT_BR_850K\n"); break;
      case DWT_BR_6M8:    printf_TRILE("DWT_BR_6M8\n"); break;
      case DWT_BR_NODATA: printf_TRILE("DWT_BR_NODATA\n"); break;
      default:            printf_TRILE("ERROR: Data Rate\n"); break;
  }

  // 7. phrMode
  printf_TRILE("7.  PHR Mode:        ");
  switch(cfg->phrMode) {
      case DWT_PHRMODE_STD: printf_TRILE("DWT_PHRMODE_STD\n"); break;
      case DWT_PHRMODE_EXT: printf_TRILE("DWT_PHRMODE_EXT\n"); break;
      default:              printf_TRILE("ERROR: PHR Mode\n"); break;
  }

  // 8. phrRate
  printf_TRILE("8.  PHR Rate:        ");
  switch(cfg->phrRate) {
      case DWT_PHRRATE_STD: printf_TRILE("DWT_PHRRATE_STD\n"); break;
      case DWT_PHRRATE_DTA: printf_TRILE("DWT_PHRRATE_DTA\n"); break;
      default:              printf_TRILE("ERROR: PHR Rate\n"); break;
  }

  // 9. SFD Timeout
  printf_TRILE("9.  SFD Timeout:     %u\n", cfg->sfdTO);
  
  // 10. stsMode
  printf_TRILE("10. STS Mode:        ");
  switch(cfg->stsMode) {
      case DWT_STS_MODE_OFF:    printf_TRILE("DWT_STS_MODE_OFF\n"); break;
      case DWT_STS_MODE_1:      printf_TRILE("DWT_STS_MODE_1\n"); break;
      case DWT_STS_MODE_2:      printf_TRILE("DWT_STS_MODE_2\n"); break;
      case DWT_STS_MODE_ND:     printf_TRILE("DWT_STS_MODE_ND\n"); break;
      case DWT_STS_MODE_SDC:    printf_TRILE("DWT_STS_MODE_SDC\n"); break;
      case DWT_STS_CONFIG_MASK: printf_TRILE("DWT_STS_CONFIG_MASK\n"); break;
      default:                  printf_TRILE("ERROR: STS Mode\n"); break;
  }
  
  // 11. stsLength
  printf_TRILE("11. STS Length:      ");
  switch(cfg->stsLength) {
      case DWT_STS_LEN_32:   printf_TRILE("DWT_STS_LEN_32\n"); break;
      case DWT_STS_LEN_64:   printf_TRILE("DWT_STS_LEN_64\n"); break;
      case DWT_STS_LEN_128:  printf_TRILE("DWT_STS_LEN_128\n"); break;
      case DWT_STS_LEN_256:  printf_TRILE("DWT_STS_LEN_256\n"); break;
      case DWT_STS_LEN_512:  printf_TRILE("DWT_STS_LEN_512\n"); break;
      case DWT_STS_LEN_1024: printf_TRILE("DWT_STS_LEN_1024\n"); break;
      case DWT_STS_LEN_2048: printf_TRILE("DWT_STS_LEN_2048\n"); break;
      default:               printf_TRILE("ERROR: STS Length\n"); break;
  }

  // 12. pdoaMode
  printf_TRILE("12. PDOA Mode:       ");
  switch(cfg->pdoaMode) {
      case DWT_PDOA_M0: printf_TRILE("DWT_PDOA_M0\n"); break;
      case DWT_PDOA_M1: printf_TRILE("DWT_PDOA_M1\n"); break;
      case DWT_PDOA_M3: printf_TRILE("DWT_PDOA_M3\n"); break;
      default:          printf_TRILE("ERROR: PDOA Mode\n"); break;
  }
  printf_TRILE("--------------------------\n");
}

bool debug_print_config_timer(dwt_config_t *cfg) 
{
    printf_TRILE("\n>>> [CONFIG]: ");

    // 1. Channel
    printf_TRILE(".chan: ");
    switch(cfg->chan) 
    {
        case 5:   printf_TRILE("Channel 5          "); break;
        case 9:   printf_TRILE("Channel 9          "); break;
        default:  printf_TRILE("ERROR: Channel     "); break;
    }
    
    // 2. txPreambLength
    printf_TRILE(" | .txPreambLength: ");
    switch(cfg->txPreambLength) 
    {
        case DWT_PLEN_4096: printf_TRILE("DWT_PLEN_4096"); break;
        case DWT_PLEN_2048: printf_TRILE("DWT_PLEN_2048"); break;
        case DWT_PLEN_1536: printf_TRILE("DWT_PLEN_1536"); break;
        case DWT_PLEN_1024: printf_TRILE("DWT_PLEN_1024"); break;
        case DWT_PLEN_512:  printf_TRILE("DWT_PLEN_512"); break;
        case DWT_PLEN_256:  printf_TRILE("DWT_PLEN_256"); break;
        case DWT_PLEN_128:  printf_TRILE("DWT_PLEN_128"); break;
        case DWT_PLEN_72:   printf_TRILE("DWT_PLEN_72"); break;
        case DWT_PLEN_64:   printf_TRILE("DWT_PLEN_64"); break;
        case DWT_PLEN_32:   printf_TRILE("DWT_PLEN_32"); break;
        default:            printf_TRILE("ERROR: RX PAC TX Preamble Len"); break;
    }

    // 3. rxPAC
    printf_TRILE(" | .rxPAC : ");
    switch(cfg->rxPAC) 
    {
        case DWT_PAC8:  printf_TRILE("DWT_PAC8"); break;
        case DWT_PAC16: printf_TRILE("DWT_PAC16"); break;
        case DWT_PAC32: printf_TRILE("DWT_PAC32"); break;
        case DWT_PAC64: printf_TRILE("DWT_PAC64"); break;
        default:        printf_TRILE("ERROR: RX PAC"); break;
    }

    // 4. PRF Codes
    printf_TRILE("\n>>> [CONFIG]: .txCode: %u  | .rxCode: %u  ", cfg->txCode, cfg->rxCode);

    // 5. sfdType
    printf_TRILE(" | .sfdType: ");
    switch(cfg->sfdType) 
    {
        case 1:  printf_TRILE("DW 8-bit            "); break;
        case 2:  printf_TRILE("DW 16-bit           "); break;
        case 3:  printf_TRILE("4z BPRF             "); break;
        default: printf_TRILE("ERROR: SFD Type     "); break;
    }

    // 6. dataRate
    printf_TRILE(" | .dataRate: ");
    switch(cfg->dataRate) 
    {
        case DWT_BR_850K:   printf_TRILE("DWT_BR_850K     "); break;
        case DWT_BR_6M8:    printf_TRILE("DWT_BR_6M8      "); break;
        case DWT_BR_NODATA: printf_TRILE("DWT_BR_NODATA   "); break;
        default:            printf_TRILE("ERROR: Data Rate"); break;
    }

    // 7. phrMode
    printf_TRILE("\n>>> [CONFIG]: .phrMode: ");
    switch(cfg->phrMode) 
    {
        case DWT_PHRMODE_STD: printf_TRILE("DWT_PHRMODE_STD "); break;
        case DWT_PHRMODE_EXT: printf_TRILE("DWT_PHRMODE_EXT "); break;
        default:              printf_TRILE("ERROR: PHR Mode "); break;
    }

    // 8. phrRate
    printf_TRILE(" | .phrRate: ");
    switch(cfg->phrRate) 
    {
        case DWT_PHRRATE_STD: printf_TRILE("DWT_PHRRATE_STD     "); break;
        case DWT_PHRRATE_DTA: printf_TRILE("DWT_PHRRATE_DTA     "); break;
        default:              printf_TRILE("ERROR: PHR Rate     "); break;
    }

    // 9. SFD Timeout
    printf_TRILE(" | .sfdTO: %u ", cfg->sfdTO);
  
    // 10. stsMode
    printf_TRILE("\n>>> [CONFIG]: .stsMode: ");
    switch(cfg->stsMode) 
    {
        case DWT_STS_MODE_OFF:    printf_TRILE("DWT_STS_MODE_OFF"); break;
        case DWT_STS_MODE_1:      printf_TRILE("DWT_STS_MODE_1  "); break;
        case DWT_STS_MODE_2:      printf_TRILE("DWT_STS_MODE_2  "); break;
        case DWT_STS_MODE_ND:     printf_TRILE("DWT_STS_MODE_ND "); break;
        case DWT_STS_MODE_SDC:    printf_TRILE("DWT_STS_MODE_SDC"); break;
        case DWT_STS_CONFIG_MASK: printf_TRILE("DWT_STS_CONFIG_MASK"); break;
        default:                  printf_TRILE("ERROR: STS Mode"); break;
    }
  
    // 11. stsLength
    printf_TRILE(" | .stsLength: ");
    switch(cfg->stsLength) 
    {
        case DWT_STS_LEN_32:   printf_TRILE("DWT_STS_LEN_32    "); break;
        case DWT_STS_LEN_64:   printf_TRILE("DWT_STS_LEN_64    "); break;
        case DWT_STS_LEN_128:  printf_TRILE("DWT_STS_LEN_128   "); break;
        case DWT_STS_LEN_256:  printf_TRILE("DWT_STS_LEN_256   "); break;
        case DWT_STS_LEN_512:  printf_TRILE("DWT_STS_LEN_512   "); break;
        case DWT_STS_LEN_1024: printf_TRILE("DWT_STS_LEN_1024  "); break;
        case DWT_STS_LEN_2048: printf_TRILE("DWT_STS_LEN_2048  "); break;
        default:               printf_TRILE("ERROR: STS Length "); break;
    }

    // 12. pdoaMode
    printf_TRILE(" | .pdoaMode: ");
    switch(cfg->pdoaMode) 
    {
        case DWT_PDOA_M0: printf_TRILE("DWT_PDOA_M0"); break;
        case DWT_PDOA_M1: printf_TRILE("DWT_PDOA_M1"); break;
        case DWT_PDOA_M3: printf_TRILE("DWT_PDOA_M3"); break;
        default:          printf_TRILE("ERROR: PDOA Mode"); break;
    }
}