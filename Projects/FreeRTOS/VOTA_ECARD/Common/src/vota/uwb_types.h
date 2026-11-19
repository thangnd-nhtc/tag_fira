#ifndef UWB_TYPES_H__
#define UWB_TYPES_H__

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

#include <deca_device_api.h>

/*
    uint8_t chan;                 //!< Channel number (5 or 9)
    uint16_t txPreambLength;      //!< DWT_PLEN_32..DWT_PLEN_4096
    dwt_pac_size_e rxPAC;         //!< Acquisition Chunk Size (Relates to RX preamble length)
    uint8_t txCode;               //!< TX preamble code (the code configures the PRF, e.g. 9 -> PRF of 64 MHz)
    uint8_t rxCode;               //!< RX preamble code (the code configures the PRF, e.g. 9 -> PRF of 64 MHz)
    dwt_sfd_type_e sfdType;       //!< SFD type (0 for short IEEE 8-bit standard, 1 for DW 8-bit, 2 for DW 16-bit, 3 for 4z BPRF)
    dwt_uwb_bit_rate_e dataRate;  //!< Data rate {DWT_BR_850K or DWT_BR_6M8}
    dwt_phr_mode_e phrMode;       //!< PHR mode {0x0 - standard DWT_PHRMODE_STD, 0x3 - extended frames DWT_PHRMODE_EXT}
    dwt_phr_rate_e phrRate;       //!< PHR rate {0x0 - standard DWT_PHRRATE_STD, 0x1 - at datarate DWT_PHRRATE_DTA}
    uint16_t sfdTO;               //!< SFD timeout value (in symbols)
    dwt_sts_mode_e stsMode;       //!< STS mode (no STS, STS before PHR or STS after data)
    dwt_sts_lengths_e stsLength;  //!< STS length (the allowed values are listed in dwt_sts_lengths_e
    dwt_pdoa_mode_e pdoaMode;     //!< PDOA mode
*/

typedef enum 
{
    CONFIG_TO_HEX = 0,
    HEX_TO_CONFIG = 1
} dw_map_dir_t;

typedef struct 
{
    uint8_t  chan;            // 0x00
    uint8_t  txPreambLength;  // 0x01
    uint8_t  rxPAC;           // 0x02
    uint8_t  txCode;          // 0x03
    uint8_t  rxCode;          // 0x04
    uint8_t  sfdType;         // 0x05
    uint8_t  dataRate;        // 0x06
    uint8_t  phrMode;         // 0x07
    uint8_t  phrRate;         // 0x08
    uint16_t sfdTO;           // 0x09
    uint8_t  stsMode;         // 0x0A
    uint8_t  stsLength;       // 0x0B
    uint8_t  pdoaMode;        // 0x0C
} dwt_config_hex_t;

extern dwt_config_t     UWB_CONFIG_T;
extern dwt_config_hex_t UWB_CONFIG_HEX_T;

extern dwt_config_t     UWB_CONFIG_DEFAULT;

void dwt_map_config(void *config_struct, void *hex_struct, dw_map_dir_t dir);


#endif // UWB_TYPES_H__