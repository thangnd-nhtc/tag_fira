#include "wdt_timer.h"

// Watchdog timer channel ID
nrf_drv_wdt_channel_id m_wdt_channel_loop;
nrf_drv_wdt_channel_id m_wdt_channel_timer;


void wdt_event_handler(void)
{

}

void wdt_init(void)
{  
    // 1. Set default WDT configuration
    nrf_drv_wdt_config_t config = NRF_DRV_WDT_DEAFULT_CONFIG;
    
    // Set timeout period in milliseconds.
    // The chip will reset if the watchdog is not reloaded within this window.
    config.reload_value = WDT_TIMEOUT; 

    // 2. Initialize the WDT driver with the defined handler
    TRILE_CHECK_ERROR(nrf_drv_wdt_init(&config, wdt_event_handler), "[WDT_TIMER] INIT", DEBUG_ON, NEWLINE);

    // 3. Allocate a channel for the watchdog timer
    TRILE_CHECK_ERROR(nrf_drv_wdt_channel_alloc(&m_wdt_channel_loop) , "[WDT_TIMER] ALLOC CHANEL LOOP", DEBUG_ON, NEWLINE_NONE);
    TRILE_CHECK_ERROR(nrf_drv_wdt_channel_alloc(&m_wdt_channel_timer), "[WDT_TIMER] ALLOC CHANEL TIMER", DEBUG_ON, NEWLINE_NONE);

    // 4. Start the watchdog timer
    nrf_drv_wdt_enable();
}


void wdt_loop_feed(void)
{
    nrf_drv_wdt_channel_feed(m_wdt_channel_loop);
}

void wdt_timer_feed(void)
{
    nrf_drv_wdt_channel_feed(m_wdt_channel_timer);
}