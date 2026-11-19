#ifndef BEACON_TX_H__
#define BEACON_TX_H__

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>

#include "ble.h"
#include "ble_stack.h"
#include "beacon_rx.h"
#include "beacon_frame.h"

#include "sys_debug.h"   // Used DEBUG_BLE_REV
#include "uwb_types.h"   // Used UWB_CONFIG struct
#include "timer_types.h" // Used TIMER struct

//***********************************

extern uint8_t beacon_tx_index;
extern bool    beacon_tx_send_fragment_b; 

//***********************************

void beacon_tx_frame_ack();
void beacon_tx_request(uint8_t request_cmd);

#if (DEVICE == ONTRAK_SIGNAL_RX)

    void beacon_tx_frame_twr(void);

#elif (DEVICE == VOTA_ECARD)

  //HELLO

#endif

#endif // BEACON_TX_H__ 