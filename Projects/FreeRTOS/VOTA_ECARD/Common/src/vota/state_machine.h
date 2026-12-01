#ifndef STATE_MACHINE_H__
#define STATE_MACHINE_H__

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

#include "wdt_timer.h"     // Used wdt_loop_feed(); wdt_timer_feed();

#include "ble_stack.h"     // Used ble_scan_control();
#include "beacon_tx.h"     // Used beacon_tx_frame_ack(); beacon_tx_request(flag.ble.request.cmd);
#include "beacon_rx.h"     // Used beacon_request_time_out
#include "beacon_frame.h"  // Used packet_ble_ack

#include "sys_flags.h"     // Used flag

#include "button_led.h"    // Used LED1_ON(); 
#include "timer_millis.h"  // Used wakeup_timer_set;
#include "lis2de12_lib.h"  // Used lis2_timer_task();

#include "uwb_config.h"    // Used uwb_config_update();
#include "flash_storage.h" // Used flash_loop_task();

#include "state_machine.h"

#include "uart.h"

#if (DEVICE == ONTRAK_SIGNAL_RX)

  #include "os_rx_handle.h"

#endif

//***********************************

void handle_State_Loop();
void handle_State_Timer();
void handle_TwrState_Timer();
void handle_FiraState_Timer(void);

//***********************************

void handle_DefaultState_Loop();
void handle_DefaultState_Timer();
void default_state_clear_pending_tx(void);

//***********************************

extern volatile uint16_t time_out_twr;
extern volatile uint32_t time_out_fira;

#define DELAY_STOP_UWB_MS 5000

extern bool is_delaying_stop;
extern uint16_t time_out_stop_uwb;

#if (DEVICE == ONTRAK_SIGNAL_RX)

  #define RNG_DELAY_MS 100

  void handle_TwrState_Ini();

#elif (DEVICE == VOTA_ECARD)

  // HELLO

#endif

void handle_TwrState();
void handle_FiraState(void);
void fira_state_reset_retries(void);
bool fira_is_ul_tx_due(void);

#define VOTA_FIRA_BASE_SESSION_ID      42U
#define VOTA_FIRA_BASE2_SESSION_OFFSET 10U
#define VOTA_FIRA_MAX_SESSIONS_PROTO   8U
#define VOTA_FIRA_MAX_SLOTS_PER_SESS   8U
#define VOTA_FIRA_BLOCK_DURATION_MS    500U

void vota_fira_set_assigned_slot(uint32_t session_id, uint16_t short_addr);
void vota_fira_set_assigned_slot_ex(uint32_t session_id, uint16_t short_addr, uint32_t block_duration_ms);
void vota_fira_set_assigned_slot_dual(uint32_t session_id, uint16_t short_addr, uint32_t block_duration_ms, bool dual_base);
uint32_t vota_fira_get_block_duration_ms(void);
bool vota_fira_needs_reconfig(void);
void vota_fira_restart_with_new_slot(void);

//***********************************

void handle_button_airplan(uint16_t timer_int_ms);

//***********************************

void handle_sos(void);

#endif // STATE_MACHINE_H__ 
