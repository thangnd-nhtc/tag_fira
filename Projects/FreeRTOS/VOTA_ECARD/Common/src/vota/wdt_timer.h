#ifndef WDT_TIMER_H__
#define WDT_TIMER_H__

#include "nrf_drv_wdt.h"
#include "nrf_drv_clock.h"

#include "sys_debug.h"

#define WDT_TIMEOUT 30000 //ms

void wdt_init(void);
void wdt_event_handler(void);

void wdt_loop_feed(void);
void wdt_timer_feed(void);

#endif // WDT_TIMER_H__
