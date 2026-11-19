#include "uwb_types.h"

// STANDARD TEST 28/10/2025 - TCE UPDATE ------------------------------ (MAIN)
dwt_config_t UWB_CONFIG_DEFAULT= 
{
    .chan            = 9, 
    .txPreambLength  = DWT_PLEN_2048,
    .rxPAC           = DWT_PAC16, 
    .txCode          = 9, .rxCode = 9,
    .sfdType         = 3, 
    .dataRate        = DWT_BR_850K,
    .phrMode         = DWT_PHRMODE_STD,
    .phrRate         = DWT_PHRRATE_STD,
    .sfdTO           = (2048 + 1 - 16 + 8), 
    .stsMode         = DWT_STS_MODE_OFF,
    .stsLength       = DWT_STS_LEN_256,
    .pdoaMode        = DWT_PDOA_M0
};

dwt_config_t     UWB_CONFIG_T;
dwt_config_hex_t UWB_CONFIG_HEX_T;

void dwt_map_config(void *config_struct, void *hex_struct, dw_map_dir_t dir) 
{
  dwt_config_t *cfg     = (dwt_config_t *)config_struct;
  dwt_config_hex_t *hex = (dwt_config_hex_t *)hex_struct;

  if (dir == CONFIG_TO_HEX) {
    // --- CONFIG TO HEX ---

    // 1. Channel
    switch(cfg->chan) 
    {
      case 5:   hex->chan = 0x00; break; 
      case 9:   hex->chan = 0x01; break;
      default:  
        hex->chan = 0x01; break; // Default to Channel 9
    }
      
    // 2. txPreambLength
    switch(cfg->txPreambLength) 
    {
      case DWT_PLEN_4096: hex->txPreambLength = 0x00; break;
      case DWT_PLEN_2048: hex->txPreambLength = 0x01; break;
      case DWT_PLEN_1536: hex->txPreambLength = 0x02; break;
      case DWT_PLEN_1024: hex->txPreambLength = 0x03; break;
      case DWT_PLEN_512:  hex->txPreambLength = 0x04; break;
      case DWT_PLEN_256:  hex->txPreambLength = 0x05; break;
      case DWT_PLEN_128:  hex->txPreambLength = 0x06; break;
      case DWT_PLEN_72:   hex->txPreambLength = 0x07; break;
      case DWT_PLEN_64:   hex->txPreambLength = 0x08; break;
      case DWT_PLEN_32:   hex->txPreambLength = 0x09; break;
      default:            
        hex->txPreambLength = 0x01; break; // Default PLEN_2048
    }

    // 3. rxPAC
    switch(cfg->rxPAC) 
    {
        case DWT_PAC8:  hex->rxPAC = 0x00; break;
        case DWT_PAC16: hex->rxPAC = 0x01; break;
        case DWT_PAC32: hex->rxPAC = 0x02; break;
        case DWT_PAC64: hex->rxPAC = 0x03; break;
        default:        
          hex->rxPAC = 0x01; break; // Default PAC16
    }

    // 4. PRF Codes
    hex->txCode = (uint8_t)cfg->txCode;
    hex->rxCode = (uint8_t)cfg->rxCode;

    // 5. sfdType
    switch(cfg->sfdType) 
    {
        case 1:  hex->sfdType = 0x01; break; // DW 8-bit
        case 2:  hex->sfdType = 0x02; break; // DW 16-bit
        case 3:  hex->sfdType = 0x03; break; // 4z BPRF
        default: 
          hex->sfdType = 0x03; break; // Default 4z BPRF
    }

    // 6. dataRate
    switch(cfg->dataRate) 
    {
        case DWT_BR_850K:   hex->dataRate = 0x00; break;
        case DWT_BR_6M8:    hex->dataRate = 0x01; break;
        case DWT_BR_NODATA: hex->dataRate = 0x02; break;
        default:            
          hex->dataRate = 0x00; break; // Default 850K
    }

    // 7. phrMode
    switch(cfg->phrMode) 
    {
        case DWT_PHRMODE_STD: hex->phrMode = 0x00; break;
        case DWT_PHRMODE_EXT: hex->phrMode = 0x01; break;
        default:              
          hex->phrMode = 0x00; break; // Default STD
    }

    // 8. phrRate
    switch(cfg->phrRate) 
    {
        case DWT_PHRRATE_STD: hex->phrRate = 0x00; break;
        case DWT_PHRRATE_DTA: hex->phrRate = 0x01; break;
        default:              
          hex->phrRate = 0x00; break; // Default STD
    }

    // 9. SFD Timeout
    hex->sfdTO = (uint16_t)cfg->sfdTO;
    
    // 10. stsMode
    switch(cfg->stsMode) 
    {
        case DWT_STS_MODE_OFF:             hex->stsMode = 0x00; break;
        case DWT_STS_MODE_1:               hex->stsMode = 0x01; break;
        case DWT_STS_MODE_2:               hex->stsMode = 0x02; break;
        case DWT_STS_MODE_ND:              hex->stsMode = 0x03; break;
        case DWT_STS_MODE_SDC:             hex->stsMode = 0x04; break;
        case DWT_STS_CONFIG_MASK:          hex->stsMode = 0x05; break;
        default:                           
          hex->stsMode = 0x04; break; // Default DWT_STS_MODE_SDC
    }
    
    // 11. stsLength
    switch(cfg->stsLength) 
    {
        case DWT_STS_LEN_32:   hex->stsLength = 0x00; break;
        case DWT_STS_LEN_64:   hex->stsLength = 0x01; break;
        case DWT_STS_LEN_128:  hex->stsLength = 0x02; break;
        case DWT_STS_LEN_256:  hex->stsLength = 0x03; break;
        case DWT_STS_LEN_512:  hex->stsLength = 0x04; break;
        case DWT_STS_LEN_1024: hex->stsLength = 0x05; break;
        case DWT_STS_LEN_2048: hex->stsLength = 0x06; break;
        default:               
          hex->stsLength = 0x03; break; // Default 256
    }

    // 12. pdoaMode
    switch(cfg->pdoaMode) 
    {
        case DWT_PDOA_M0: hex->pdoaMode = 0x01; break;
        case DWT_PDOA_M1: hex->pdoaMode = 0x02; break;
        case DWT_PDOA_M3: hex->pdoaMode = 0x03; break;
        default:          
          hex->pdoaMode = 0x01; break; // Default M0
    }

  } else {
    // --- HEX TO CONFIG ---

    // 1. Channel
    switch (hex->chan) 
    {
        case 0x00: cfg->chan = 5; break;
        case 0x01: cfg->chan = 9; break;
        default:
            cfg->chan = 9; break;
    }

    // 2. txPreambLength
    switch(hex->txPreambLength) 
    {
        case 0x00: cfg->txPreambLength = DWT_PLEN_4096; break;
        case 0x01: cfg->txPreambLength = DWT_PLEN_2048; break;
        case 0x02: cfg->txPreambLength = DWT_PLEN_1536; break;
        case 0x03: cfg->txPreambLength = DWT_PLEN_1024; break;
        case 0x04: cfg->txPreambLength = DWT_PLEN_512;  break;
        case 0x05: cfg->txPreambLength = DWT_PLEN_256;  break;
        case 0x06: cfg->txPreambLength = DWT_PLEN_128;  break;
        case 0x07: cfg->txPreambLength = DWT_PLEN_72;   break;
        case 0x08: cfg->txPreambLength = DWT_PLEN_64;   break;
        case 0x09: cfg->txPreambLength = DWT_PLEN_32;   break;
        default:   
          cfg->txPreambLength = DWT_PLEN_128;  break;
    }

    // 3. rxPAC
    switch(hex->rxPAC) 
    {
        case 0x00: cfg->rxPAC = DWT_PAC8;  break;
        case 0x01: cfg->rxPAC = DWT_PAC16; break;
        case 0x02: cfg->rxPAC = DWT_PAC32; break;
        case 0x03: cfg->rxPAC = DWT_PAC64; break;
        default:   
          cfg->rxPAC = DWT_PAC16; break;
    }

    // 4.txCode, rxCode, sfdTO
    cfg->txCode = hex->txCode;
    cfg->rxCode = hex->rxCode;
    cfg->sfdTO  = hex->sfdTO;

    // 5. sfdType
    switch(hex->sfdType) 
    {
        case 0x01: cfg->sfdType = 1; break; // DW 8-bit
        case 0x02: cfg->sfdType = 2; break; // DW 16-bit
        case 0x03: cfg->sfdType = 3; break; // 4z BPRF
        default:   
          cfg->sfdType = 3; break;
    }

    // 6. dataRate
    switch(hex->dataRate) 
    {
        case 0x00: cfg->dataRate = DWT_BR_850K;   break;
        case 0x01: cfg->dataRate = DWT_BR_6M8;    break;
        case 0x02: cfg->dataRate = DWT_BR_NODATA; break;
        default:   
          cfg->dataRate = DWT_BR_850K;    break;
    }

    // 7. phrMode
    switch (hex->phrMode) 
    {
        case 0x00: cfg->phrMode = DWT_PHRMODE_STD; break;
        case 0x01: cfg->phrMode = DWT_PHRMODE_EXT; break;
        default:
            cfg->phrMode = DWT_PHRMODE_STD; break;
    }

    // 8. phrRate
    switch (hex->phrRate) 
    {
        case 0x00: cfg->phrRate = DWT_PHRRATE_STD; break;
        case 0x01: cfg->phrRate = DWT_PHRRATE_DTA; break;           
        default:
            cfg->phrRate = DWT_PHRRATE_STD; break;
    }

    // 9. stsMode
    switch(hex->stsMode) 
    {
        case 0x00: cfg->stsMode = DWT_STS_MODE_OFF;           break;
        case 0x01: cfg->stsMode = DWT_STS_MODE_1;             break;
        case 0x02: cfg->stsMode = DWT_STS_MODE_2;             break;
        case 0x03: cfg->stsMode = DWT_STS_MODE_ND;            break;
        case 0x04: cfg->stsMode = DWT_STS_MODE_SDC;           break;
        case 0x05: cfg->stsMode = DWT_STS_CONFIG_MASK;        break;
        default:   
          cfg->stsMode = DWT_STS_MODE_OFF;           break;
    }

    // 10. stsLength
    switch(hex->stsLength) 
    {
        case 0x00: cfg->stsLength = DWT_STS_LEN_32;   break;
        case 0x01: cfg->stsLength = DWT_STS_LEN_64;   break;
        case 0x02: cfg->stsLength = DWT_STS_LEN_128;  break;
        case 0x03: cfg->stsLength = DWT_STS_LEN_256;  break;
        case 0x04: cfg->stsLength = DWT_STS_LEN_512;  break;
        case 0x05: cfg->stsLength = DWT_STS_LEN_1024; break;
        case 0x06: cfg->stsLength = DWT_STS_LEN_2048; break;
        default:   
          cfg->stsLength = DWT_STS_LEN_256;  break;
    }

    // 11. pdoaMode
    switch(hex->pdoaMode) 
    {
        case 0x01: cfg->pdoaMode = DWT_PDOA_M0; break;
        case 0x02: cfg->pdoaMode = DWT_PDOA_M1; break;
        case 0x03: cfg->pdoaMode = DWT_PDOA_M3; break;
        default:  
          cfg->pdoaMode = DWT_PDOA_M0; break;
    }
  }
}
