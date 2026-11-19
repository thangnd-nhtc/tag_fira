#include "define_TRILE.h"

#if (DEVICE == VOTA_ECARD)

#include "state_machine.h"

/** OK
 * @brief SOS Handler for Main Loop (Non-blocking).
 * @details Manages SOS timeout and LED blinking using timestamp comparison.
 */

#define MS_TO_TICKS(ms) ((ms * 32768) / 1000)

void handle_sos(void)
{
    // Get current system ticks 
    uint32_t current_tick_sos  = app_timer_cnt_get();

    // Initialization: Set start timestamps on the first run of the SOS event 
    if(m_btn.sos.active_tick == 0)
    {
        m_btn.sos.active_tick   = current_tick_sos;
        m_btn.sos.interval_tick = current_tick_sos;

        return;
    }

    /* * Calculate elapsed time (Delta) using circular subtraction.
     * Masking with 0x00FFFFFF ensures correct values during 24-bit RTC rollover.
     */
    uint32_t diff_total = (current_tick_sos - m_btn.sos.active_tick)   & 0x00FFFFFF;
    uint32_t diff_blink = (current_tick_sos - m_btn.sos.interval_tick) & 0x00FFFFFF;

    // Total SOS duration monitor (Timeout logic) 
    if (diff_total >= MS_TO_TICKS(TIMER_T.LED1.BLINK))
    {
        STATE = STATE_DEFAULT;
        return;
    }

    // Blink Logic: Toggle LED at specified intervals 
    if (diff_blink >= MS_TO_TICKS(TIMER_T.LED1.BLINK_MS))
    {
        LED1_TOGGLE();
        m_btn.sos.interval_tick = current_tick_sos; 

        if(flag.uart.sos && flag.uart.start)
        {
            flag.uart.sos = false;

            memset(uart_tx_buf, 0, sizeof uart_tx_buf);
            snprintf(uart_tx_buf, sizeof "SOS:OK\n", "SOS:OK\n");
            uart_send_str(uart_tx_buf);
        }
    }
}

#elif (DEVICE == ONTRAK_SIGNAL_RX)

    // HELLO

#endif
