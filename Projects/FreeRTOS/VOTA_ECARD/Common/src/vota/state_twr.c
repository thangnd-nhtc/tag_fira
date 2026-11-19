#include "uwb_config.h"
#include "state_machine.h"
#include "FreeRTOS.h"
#include "task.h"

extern void vota_fira_twr_enter(void);
extern void vota_fira_twr_send_ultdoa(uint32_t elapsed_ms);
extern bool vota_is_fira_twr_active(void);

volatile uint16_t time_out_twr = 0;

static volatile bool     s_twr_ul_tx_due     = false;
static volatile uint16_t s_twr_ul_elapsed_ms = 0;
static uint32_t          s_twr_last_tick     = 0;

/* Called from FiRa TWR notification callback whenever ranging with Base C succeeds. */
void vota_twr_keepalive(void)
{
    time_out_twr = 0;
}

void handle_TwrState(void)
{
    flash_loop_task();

    if (!vota_is_fira_twr_active())
    {
        s_twr_ul_tx_due     = false;
        s_twr_ul_elapsed_ms = 0;
        s_twr_last_tick     = app_timer_cnt_get();
        vota_fira_twr_enter();
    }

#if TWR_UL_TDOA_ENABLE
    if (s_twr_ul_tx_due)
    {
        s_twr_ul_tx_due = false;

        uint32_t now_tick = app_timer_cnt_get();
        uint32_t elapsed_ms = 0;
        if (s_twr_last_tick != 0)
        {
            elapsed_ms = (uint32_t)(((now_tick - s_twr_last_tick) * 1000.0f) / 32768.0f);
        }
        s_twr_last_tick = now_tick;

        vota_fira_twr_send_ultdoa(elapsed_ms);
    }
#endif
}

void handle_TwrState_Timer(void)
{
    if (flag.ble.scan.evt)
    {
        flag.ble.scan.evt = false;
    }

#if (DEVICE == VOTA_ECARD)
    /* Keep battery, charger, motion and button tasks running in parallel during TWR. */
    handle_button_airplan(TIMER_INT.REF);
    if (!flag.state.airplan)
    {
        charge_timer_task();
        lis2_timer_task(TIMER_INT.REF);
        batt_timer_task(TIMER_INT.REF);
    }
#endif

#if TWR_UL_TDOA_ENABLE
    bool is_not_blocked  = !flag.state.airplan;
    bool is_can_transmit = ((!flag.state.off_uwb && (FLASH_T.SETTING.CHARGE_TX || flag.charge == 0)) ||
                            flag.state.sos || flag.state.tx);

    if (is_not_blocked && is_can_transmit)
    {
        s_twr_ul_elapsed_ms += TIMER_INT.REF;
        if (s_twr_ul_elapsed_ms >= TWR_UL_TDOA_INTERVAL_MS)
        {
            s_twr_ul_elapsed_ms = 0;
            s_twr_ul_tx_due     = true;
        }
    }
#endif

#if VOTA_TEST_ALWAYS_TWR
    time_out_twr = 0;
#else
    time_out_twr += TIMER_INT.REF;
    if (time_out_twr >= TWR_TIMEOUT_MS)
    {
        time_out_twr    = 0;
        s_twr_ul_tx_due = false;
        /* Only change STATE here; update_State_Loop() in vota_main_task performs vota_fira_twr_exit(). */
        STATE = STATE_DEFAULT;
    }
#endif
}
