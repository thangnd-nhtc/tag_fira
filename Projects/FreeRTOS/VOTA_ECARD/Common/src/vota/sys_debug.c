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

#if (VOTA_DEBUG_LOG)
/** OK
 * @brief Custom printf function for VOTA/ECARD projects.
 * Optimized for low power consumption by checking debugger status.
 * * @param fmt Format string (standard printf style).
 * @return int Number of characters printed, or 0 if logging is disabled/inactive.
 */
int vota_printf(const char *fmt, ...) 
{
    if(DBG.SYSTEM)
    {
        int      n;
        char     aBuffer[VOTA_PRINTF_BUFFER_SIZE];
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
        vota_printf("\r\n--- [BEACON DETECTED] ---\r\n");

        uint16_t major  = (beacon_frame_recv.major.cmd_id << 8)    | beacon_frame_recv.major.cmd_pos;
        uint16_t minor  = (beacon_frame_recv.minor.high_byte << 8) | beacon_frame_recv.minor.low_byte;
        int8_t tx_power =  beacon_frame_recv.measured_rssi;

        // 3 Print UUID (16 bytes, from index 4 to 19)
        vota_printf("UUID  : ");

        // 3.1 In Encryption Key (4 bytes)
        for (int i = 0; i < 6; i++) {vota_printf("%02X", beacon_frame_recv.beacon_key[i]);}

        // 3.2 In ID Base (10 bytes)
        for (int i = 0; i < 10; i++) {vota_printf("%02X", beacon_frame_recv.id_src[i]);}

        // 4. Print debug information
        vota_printf("\r\nMajor : %u (0x%04X)", major, major);
        vota_printf("\r\nMinor : %u (0x%04X)", minor, minor);
        vota_printf("\r\nRSSI  : %d dBm", p_adv_report->rssi);
        vota_printf("\r\nTX Pwr: %d dBm (at 1m)", tx_power);
        vota_printf("\r\n-----------------------\r\n");
     #endif
}

void debug_beacon_send(void)
{
    #if (DEBUG_BLE_SEND)
        vota_printf("\r\n--- BEACON SEND ---\r\n");

        uint16_t major  = (beacon_frame_send.major.cmd_id << 8) | beacon_frame_send.major.cmd_pos;
        uint16_t minor  = (beacon_frame_send.minor.high_byte << 8) | beacon_frame_send.minor.low_byte;
        int8_t tx_power = beacon_frame_send.measured_rssi;

        // Print UUID (16 bytes total: 6 bytes Key + 5 bytes Src + 5 bytes Des)
        vota_printf("UUID   : ");

        // 1. In Encryption Key (6 bytes)
        for (int i = 0; i < 6; i++) {
            vota_printf("%02X", beacon_frame_send.beacon_key[i]);
        }

        // 2. In ID Source (5 bytes)
        for (int i = 0; i < 5; i++) {
            vota_printf("%02X", beacon_frame_send.id_src[i]);
        }

        // 3. In ID Destination (5 bytes)
        for (int i = 0; i < 5; i++) {
            vota_printf("%02X", beacon_frame_send.id_des[i]);
        }

        // Print debug information
        vota_printf("\r\nMajor  : %u (0x%04X)", major, major);
        vota_printf("\r\nMinor  : %u (0x%04X)", minor, minor);
        vota_printf("\r\nTX Pwr : %d dBm (at 1m)", tx_power);
        vota_printf("\r\n-----------------------\r\n");
   #endif
}

bool debug_print_config(dwt_config_t *cfg) {
  vota_printf("\n----- [UWB CONFIG DEBUG] -----\n");

  // 1. Channel
  vota_printf("1.  Channel:         ");
  switch(cfg->chan) {
      case 5:   vota_printf("Channel 5\n"); break;
      case 9:   vota_printf("Channel 9\n"); break;
      default:  vota_printf("ERROR: Channel\n"); break;
  }
    
  // 2. txPreambLength
  vota_printf("2.  TX Preamble Len: ");
  switch(cfg->txPreambLength) {
      case DWT_PLEN_4096: vota_printf("DWT_PLEN_4096\n"); break;
      case DWT_PLEN_2048: vota_printf("DWT_PLEN_2048\n"); break;
      case DWT_PLEN_1536: vota_printf("DWT_PLEN_1536\n"); break;
      case DWT_PLEN_1024: vota_printf("DWT_PLEN_1024\n"); break;
      case DWT_PLEN_512:  vota_printf("DWT_PLEN_512\n"); break;
      case DWT_PLEN_256:  vota_printf("DWT_PLEN_256\n"); break;
      case DWT_PLEN_128:  vota_printf("DWT_PLEN_128\n"); break;
      case DWT_PLEN_72:   vota_printf("DWT_PLEN_72\n"); break;
      case DWT_PLEN_64:   vota_printf("DWT_PLEN_64\n"); break;
      case DWT_PLEN_32:   vota_printf("DWT_PLEN_32\n"); break;
      default:            vota_printf("ERROR: RX PAC TX Preamble Len\n"); break;
  }

  // 3. rxPAC
  vota_printf("3.  RX PAC Size:     ");
  switch(cfg->rxPAC) {
      case DWT_PAC8:  vota_printf("DWT_PAC8\n"); break;
      case DWT_PAC16: vota_printf("DWT_PAC16\n"); break;
      case DWT_PAC32: vota_printf("DWT_PAC32\n"); break;
      case DWT_PAC64: vota_printf("DWT_PAC64\n"); break;
      default:        vota_printf("ERROR: RX PAC\n"); break;
  }

  // 4. PRF Codes
  vota_printf("4.  PRF Codes:       TX Code: %u, RX Code: %u\n", cfg->txCode, cfg->rxCode);

  // 5. sfdType
  vota_printf("5.  SFD Type:        ");
  switch(cfg->sfdType) {
      case 1:  vota_printf("DW 8-bit\n"); break;
      case 2:  vota_printf("DW 16-bit\n"); break;
      case 3:  vota_printf("4z BPRF\n"); break;
      default: vota_printf("ERROR: SFD Type\n"); break;
  }

  // 6. dataRate
  vota_printf("6.  Data Rate:       ");
  switch(cfg->dataRate) {
      case DWT_BR_850K:   vota_printf("DWT_BR_850K\n"); break;
      case DWT_BR_6M8:    vota_printf("DWT_BR_6M8\n"); break;
      case DWT_BR_NODATA: vota_printf("DWT_BR_NODATA\n"); break;
      default:            vota_printf("ERROR: Data Rate\n"); break;
  }

  // 7. phrMode
  vota_printf("7.  PHR Mode:        ");
  switch(cfg->phrMode) {
      case DWT_PHRMODE_STD: vota_printf("DWT_PHRMODE_STD\n"); break;
      case DWT_PHRMODE_EXT: vota_printf("DWT_PHRMODE_EXT\n"); break;
      default:              vota_printf("ERROR: PHR Mode\n"); break;
  }

  // 8. phrRate
  vota_printf("8.  PHR Rate:        ");
  switch(cfg->phrRate) {
      case DWT_PHRRATE_STD: vota_printf("DWT_PHRRATE_STD\n"); break;
      case DWT_PHRRATE_DTA: vota_printf("DWT_PHRRATE_DTA\n"); break;
      default:              vota_printf("ERROR: PHR Rate\n"); break;
  }

  // 9. SFD Timeout
  vota_printf("9.  SFD Timeout:     %u\n", cfg->sfdTO);
  
  // 10. stsMode
  vota_printf("10. STS Mode:        ");
  switch(cfg->stsMode) {
      case DWT_STS_MODE_OFF:    vota_printf("DWT_STS_MODE_OFF\n"); break;
      case DWT_STS_MODE_1:      vota_printf("DWT_STS_MODE_1\n"); break;
      case DWT_STS_MODE_2:      vota_printf("DWT_STS_MODE_2\n"); break;
      case DWT_STS_MODE_ND:     vota_printf("DWT_STS_MODE_ND\n"); break;
      case DWT_STS_MODE_SDC:    vota_printf("DWT_STS_MODE_SDC\n"); break;
      case DWT_STS_CONFIG_MASK: vota_printf("DWT_STS_CONFIG_MASK\n"); break;
      default:                  vota_printf("ERROR: STS Mode\n"); break;
  }
  
  // 11. stsLength
  vota_printf("11. STS Length:      ");
  switch(cfg->stsLength) {
      case DWT_STS_LEN_32:   vota_printf("DWT_STS_LEN_32\n"); break;
      case DWT_STS_LEN_64:   vota_printf("DWT_STS_LEN_64\n"); break;
      case DWT_STS_LEN_128:  vota_printf("DWT_STS_LEN_128\n"); break;
      case DWT_STS_LEN_256:  vota_printf("DWT_STS_LEN_256\n"); break;
      case DWT_STS_LEN_512:  vota_printf("DWT_STS_LEN_512\n"); break;
      case DWT_STS_LEN_1024: vota_printf("DWT_STS_LEN_1024\n"); break;
      case DWT_STS_LEN_2048: vota_printf("DWT_STS_LEN_2048\n"); break;
      default:               vota_printf("ERROR: STS Length\n"); break;
  }

  // 12. pdoaMode
  vota_printf("12. PDOA Mode:       ");
  switch(cfg->pdoaMode) {
      case DWT_PDOA_M0: vota_printf("DWT_PDOA_M0\n"); break;
      case DWT_PDOA_M1: vota_printf("DWT_PDOA_M1\n"); break;
      case DWT_PDOA_M3: vota_printf("DWT_PDOA_M3\n"); break;
      default:          vota_printf("ERROR: PDOA Mode\n"); break;
  }
  vota_printf("--------------------------\n");
}

bool debug_print_config_timer(dwt_config_t *cfg) 
{
    vota_printf("\n>>> [CONFIG]: ");

    // 1. Channel
    vota_printf(".chan: ");
    switch(cfg->chan) 
    {
        case 5:   vota_printf("Channel 5          "); break;
        case 9:   vota_printf("Channel 9          "); break;
        default:  vota_printf("ERROR: Channel     "); break;
    }
    
    // 2. txPreambLength
    vota_printf(" | .txPreambLength: ");
    switch(cfg->txPreambLength) 
    {
        case DWT_PLEN_4096: vota_printf("DWT_PLEN_4096"); break;
        case DWT_PLEN_2048: vota_printf("DWT_PLEN_2048"); break;
        case DWT_PLEN_1536: vota_printf("DWT_PLEN_1536"); break;
        case DWT_PLEN_1024: vota_printf("DWT_PLEN_1024"); break;
        case DWT_PLEN_512:  vota_printf("DWT_PLEN_512"); break;
        case DWT_PLEN_256:  vota_printf("DWT_PLEN_256"); break;
        case DWT_PLEN_128:  vota_printf("DWT_PLEN_128"); break;
        case DWT_PLEN_72:   vota_printf("DWT_PLEN_72"); break;
        case DWT_PLEN_64:   vota_printf("DWT_PLEN_64"); break;
        case DWT_PLEN_32:   vota_printf("DWT_PLEN_32"); break;
        default:            vota_printf("ERROR: RX PAC TX Preamble Len"); break;
    }

    // 3. rxPAC
    vota_printf(" | .rxPAC : ");
    switch(cfg->rxPAC) 
    {
        case DWT_PAC8:  vota_printf("DWT_PAC8"); break;
        case DWT_PAC16: vota_printf("DWT_PAC16"); break;
        case DWT_PAC32: vota_printf("DWT_PAC32"); break;
        case DWT_PAC64: vota_printf("DWT_PAC64"); break;
        default:        vota_printf("ERROR: RX PAC"); break;
    }

    // 4. PRF Codes
    vota_printf("\n>>> [CONFIG]: .txCode: %u  | .rxCode: %u  ", cfg->txCode, cfg->rxCode);

    // 5. sfdType
    vota_printf(" | .sfdType: ");
    switch(cfg->sfdType) 
    {
        case 1:  vota_printf("DW 8-bit            "); break;
        case 2:  vota_printf("DW 16-bit           "); break;
        case 3:  vota_printf("4z BPRF             "); break;
        default: vota_printf("ERROR: SFD Type     "); break;
    }

    // 6. dataRate
    vota_printf(" | .dataRate: ");
    switch(cfg->dataRate) 
    {
        case DWT_BR_850K:   vota_printf("DWT_BR_850K     "); break;
        case DWT_BR_6M8:    vota_printf("DWT_BR_6M8      "); break;
        case DWT_BR_NODATA: vota_printf("DWT_BR_NODATA   "); break;
        default:            vota_printf("ERROR: Data Rate"); break;
    }

    // 7. phrMode
    vota_printf("\n>>> [CONFIG]: .phrMode: ");
    switch(cfg->phrMode) 
    {
        case DWT_PHRMODE_STD: vota_printf("DWT_PHRMODE_STD "); break;
        case DWT_PHRMODE_EXT: vota_printf("DWT_PHRMODE_EXT "); break;
        default:              vota_printf("ERROR: PHR Mode "); break;
    }

    // 8. phrRate
    vota_printf(" | .phrRate: ");
    switch(cfg->phrRate) 
    {
        case DWT_PHRRATE_STD: vota_printf("DWT_PHRRATE_STD     "); break;
        case DWT_PHRRATE_DTA: vota_printf("DWT_PHRRATE_DTA     "); break;
        default:              vota_printf("ERROR: PHR Rate     "); break;
    }

    // 9. SFD Timeout
    vota_printf(" | .sfdTO: %u ", cfg->sfdTO);
  
    // 10. stsMode
    vota_printf("\n>>> [CONFIG]: .stsMode: ");
    switch(cfg->stsMode) 
    {
        case DWT_STS_MODE_OFF:    vota_printf("DWT_STS_MODE_OFF"); break;
        case DWT_STS_MODE_1:      vota_printf("DWT_STS_MODE_1  "); break;
        case DWT_STS_MODE_2:      vota_printf("DWT_STS_MODE_2  "); break;
        case DWT_STS_MODE_ND:     vota_printf("DWT_STS_MODE_ND "); break;
        case DWT_STS_MODE_SDC:    vota_printf("DWT_STS_MODE_SDC"); break;
        case DWT_STS_CONFIG_MASK: vota_printf("DWT_STS_CONFIG_MASK"); break;
        default:                  vota_printf("ERROR: STS Mode"); break;
    }
  
    // 11. stsLength
    vota_printf(" | .stsLength: ");
    switch(cfg->stsLength) 
    {
        case DWT_STS_LEN_32:   vota_printf("DWT_STS_LEN_32    "); break;
        case DWT_STS_LEN_64:   vota_printf("DWT_STS_LEN_64    "); break;
        case DWT_STS_LEN_128:  vota_printf("DWT_STS_LEN_128   "); break;
        case DWT_STS_LEN_256:  vota_printf("DWT_STS_LEN_256   "); break;
        case DWT_STS_LEN_512:  vota_printf("DWT_STS_LEN_512   "); break;
        case DWT_STS_LEN_1024: vota_printf("DWT_STS_LEN_1024  "); break;
        case DWT_STS_LEN_2048: vota_printf("DWT_STS_LEN_2048  "); break;
        default:               vota_printf("ERROR: STS Length "); break;
    }

    // 12. pdoaMode
    vota_printf(" | .pdoaMode: ");
    switch(cfg->pdoaMode) 
    {
        case DWT_PDOA_M0: vota_printf("DWT_PDOA_M0"); break;
        case DWT_PDOA_M1: vota_printf("DWT_PDOA_M1"); break;
        case DWT_PDOA_M3: vota_printf("DWT_PDOA_M3"); break;
        default:          vota_printf("ERROR: PDOA Mode"); break;
    }
}