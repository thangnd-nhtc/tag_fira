#ifndef BEACON_RX_H__
#define BEACON_RX_H__

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>

#include "ble.h"
#include "ble_stack.h"
#include "beacon_tx.h"
#include "beacon_frame.h"

#include "sys_flags.h"     // Used flag
#include "sys_debug.h"     // Used debug_beacon_rev
#include "timer_types.h"   // Used struct TIMER
#include "state_machine.h" // Used STATE

//***********************************

extern uint32_t beacon_request_time_out;

//***********************************

uint8_t calculate_crc8(uint8_t data);
void beacon_data_parse(ble_gap_evt_adv_report_t const * p_adv_report);
bool beacon_rx_is_waiting_fira_offer(void);

#endif // BEACON_RX_H__ 