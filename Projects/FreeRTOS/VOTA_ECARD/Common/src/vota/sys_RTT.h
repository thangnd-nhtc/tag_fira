#ifndef SYS_RTT_H__
#define SYS_RTT_H__

#include "nrf.h"
#include "nrf_delay.h"
#include "SEGGER_RTT.h"

#include "define_TRILE.h"

#include "sys_flags.h"
#include "sys_debug.h"

#include "beacon_frame.h"

#if (DEVICE == ONTRAK_SIGNAL_RX)

  #include "button_led.h"
  #include "uwb_frame.h"

#elif (DEVICE == VOTA_ECARD)

    // HELLO

#endif

#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>

#define RTT_RX_BUFFER_SIZE 64

typedef struct 
{
    bool init;
    bool led;
    bool motion;
    bool charge;
    bool id;
    bool mac;
    bool v_bat;

} rtt_test_flags_t;

extern rtt_test_flags_t flag_rtt;

void SEGGER_RTT_RX();

#endif // SYS_RTT_H__