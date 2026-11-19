#ifndef UWB_CONFIG_H__
#define UWB_CONFIG_H__

#include <port.h>
#include <deca_spi.h>
#include <shared_defines.h>
#include <config_options.h>
#include <deca_device_api.h>
#include <shared_functions.h>
#include <example_selection.h>
#include "deca_probe_interface.h"

#include "uwb_types.h"
#include "sys_debug.h"
#include "sys_flags.h"

/******************************************

======== CONFIG FOR DEFAULT STATE =========

*******************************************/

/* Inter-ranging delay period, in milliseconds. */
/* Default antenna delay values for 64 MHz PRF. See NOTE 2 below. */
#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

/* Values for the PG_DELAY and TX_POWER registers reflect the bandwidth and power of the spectrum at the current
 * temperature. These values can be calibrated prior to taking reference measurements. See NOTE 6 below. */
extern dwt_txconfig_t txconfig_options_ch9;
extern dwt_txconfig_t txconfig_options;

/**************************************

======== CONFIG FOR TWR STATE =========

***************************************/
#if (DEVICE == ONTRAK_SIGNAL_RX)

  #define RESP_RX_TIMEOUT_UUS        300000
  #define POLL_RX_TO_RESP_TX_DLY_UUS 10000

#elif (DEVICE == VOTA_ECARD)

  #define RESP_RX_TIMEOUT_UUS        300000
  #define POLL_RX_TO_RESP_TX_DLY_UUS 3500

  //#define RESP_RX_TIMEOUT_UUS 5000
  //#define POLL_RX_TO_RESP_TX_DLY_UUS 3500

#endif

#define POLL_TX_TO_RESP_RX_DLY_UUS 240  // Delay between frames, in UWB microseconds.

/* Index to access some of the fields in the frames involved in the process. */
#define ALL_MSG_SN_IDX          2
#define RESP_MSG_POLL_RX_TS_IDX 10
#define RESP_MSG_RESP_TX_TS_IDX 14
#define RESP_MSG_TS_LEN         4

void uwb_config_init(void);
void uwb_config_init_no_sleep(void);
void uwb_config_update(void);

#endif // UWB_CONFIG_H__