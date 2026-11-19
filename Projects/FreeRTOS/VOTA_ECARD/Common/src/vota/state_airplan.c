#include "define_TRILE.h"

#if (DEVICE == VOTA_ECARD)

#include "state_machine.h"

/**
 * @brief Logic handler for Airplane Mode transitions (Enter/Exit).
 * @param timer_int_ms: Execution interval of this handler in milliseconds.
 * @note  Requires continuous long-press based on the threshold.
 */
void handle_button_airplan(uint16_t timer_int_ms)
{  
    // Pre-condition: Exit if NOT pressed OR SOS is already active -> Do nothing, return immediately.
    if (flag.state.sos || !IS_CHARGER_DETECTED() || !BUTTON_STATE()) 
    { 
        if(m_btn.airplan.cnt_enter != 0 || m_btn.airplan.cnt_exit != 0)
        {
            m_btn.airplan.cnt_enter = 0;
            m_btn.airplan.cnt_exit  = 0;
        }
        return; 
    }

    /* Calculate the number of cycles needed to reach the time threshold */
    uint32_t threshold_ticks = TIMER_T.AIRPLAN.MODE / timer_int_ms;

    /* --- CASE A: SYSTEM IN NORMAL OPERATION --- */
    if (!flag.state.airplan && m_btn.press)  
    {
        // Increment counter; if duration threshold reached -> Set configuration flag
        if (++m_btn.airplan.cnt_enter >= threshold_ticks) 
        {
            m_btn.press = false;
            m_btn.airplan.cnt_enter = 0;

            STATE = STATE_AIRPLAN;
        }
        printf_TRILE(  "\n>>> [BUTTON] : AIRPLAN = %d", m_btn.airplan.cnt_enter);
    }

    /* --- CASE B: SYSTEM IN AIRPLANE MODE --- */
    else if(m_btn.press)
    {
        if (++m_btn.airplan.cnt_exit >= threshold_ticks) 
        {
            m_btn.press = false;
            m_btn.airplan.cnt_exit = 0;
            STATE = STATE_DEFAULT;
        }
        printf_TRILE(  "\n>>> [BUTTON] : AIRPLAN = %d", m_btn.airplan.cnt_exit);
    }
}

#elif (DEVICE == ONTRAK_SIGNAL_RX)

    // HELLO

#endif