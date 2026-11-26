#include "uwb_config.h"
#include "state_machine.h"
#include "FreeRTOS.h"
#include "task.h"

extern void vota_fira_twr_enter(void);
extern void vota_fira_twr_exit(void);
extern void vota_fira_twr_send_ultdoa(uint32_t elapsed_ms);
extern bool vota_is_fira_twr_active(void);

volatile uint16_t time_out_fira = 0;

static volatile bool       s_fira_ul_tx_due       = false;
static volatile uint16_t   s_fira_ul_elapsed_ms   = 0;
static uint32_t            s_fira_last_tick       = 0;
static uint8_t             s_fira_enter_retries   = 0;
static volatile bool       s_fira_inband_stopped  = false;
static volatile TickType_t s_fira_last_round_tick = 0;
static volatile bool       s_fira_round_seen      = false;

/* Inter-round guard window inside 1000ms FiRa Block (50ms active round + ~950ms idle):
 * Trigger TDM UL-TDoA immediately after SESSION_INFO_NTF ([10ms .. 550ms] after round end)
 * so UL-TDoA + FiRa restart (~20ms) finishes well before the next 1000ms FiRa round!
 * Fallback at 2500ms guarantees UL-TDoA still transmits even if Controller is temporarily silent. */
#define FIRA_TDM_MIN_GUARD_MS    10U
#define FIRA_TDM_MAX_GUARD_MS    550U
#define FIRA_TDM_FALLBACK_MAX_MS 2500U

void fira_vota_on_session_stopped(void)
{
    s_fira_inband_stopped = true;
}

void fira_vota_on_ranging_round_done(bool ok)
{
    s_fira_last_round_tick = xTaskGetTickCount();
    s_fira_round_seen      = true;
    if (ok)
    {
        /* Authenticated UWB ranging with DK-05 proves Base presence; refresh lease timer
         * so BLE packet loss or Windows BLE throttling never drops an active Tag! */
        time_out_fira = 0;
    }
}

void fira_state_reset_retries(void)
{
    s_fira_enter_retries   = 0;
    s_fira_ul_tx_due       = false;
    s_fira_ul_elapsed_ms   = 0;
    s_fira_inband_stopped  = false;
    s_fira_round_seen      = false;
    s_fira_last_round_tick = 0;
}

void handle_FiraState(void)
{
    flash_loop_task();

    if (s_fira_inband_stopped)
    {
        s_fira_inband_stopped = false;
        s_fira_ul_tx_due      = false;
#if VOTA_TEST_ALWAYS_FIRA
        printf_TRILE(">>> [STATE_FIRA]: IN-BAND STOP (TEST MODE -> RESTART)\n");
        vota_fira_twr_exit();
#else
        printf_TRILE(">>> [STATE_FIRA]: IN-BAND STOP -> STATE_DEFAULT\n");
        STATE = STATE_DEFAULT;
        return;
#endif
    }

    if (vota_is_fira_twr_active() && vota_fira_needs_reconfig())
    {
        printf_TRILE(">>> [STATE_FIRA]: DHCP SLOT CHANGED -> RESTART FIRA\n");
        s_fira_round_seen = false;
        vota_fira_restart_with_new_slot();
    }

    if (!vota_is_fira_twr_active())
    {
        s_fira_ul_tx_due     = false;
        s_fira_ul_elapsed_ms = 0;
        s_fira_round_seen    = false;
        s_fira_last_tick     = app_timer_cnt_get();
        vota_fira_twr_enter();

        if (!vota_is_fira_twr_active())
        {
            s_fira_enter_retries++;
            printf_TRILE(">>> [STATE_FIRA]: START FAIL (%u/3)\n", (unsigned)s_fira_enter_retries);
            if (s_fira_enter_retries >= 3U)
            {
                s_fira_enter_retries = 0;
#if VOTA_TEST_ALWAYS_FIRA
                vTaskDelay(pdMS_TO_TICKS(1000));
#else
                printf_TRILE(">>> [STATE_FIRA]: ABORT -> STATE_DEFAULT\n");
                STATE = STATE_DEFAULT;
                return;
#endif
            }
            else
            {
                vTaskDelay(pdMS_TO_TICKS(200));
            }
            return;
        }
        s_fira_enter_retries = 0;
    }

#if FIRA_UL_TDOA_ENABLE
    if (s_fira_ul_tx_due)
    {
        TickType_t now_rtos = xTaskGetTickCount();
        TickType_t since_round_ms = s_fira_round_seen
            ? (uint32_t)(((uint64_t)(now_rtos - s_fira_last_round_tick) * 1000ULL) / configTICK_RATE_HZ)
            : 0U;
        bool in_safe_gap = s_fira_round_seen &&
                           (since_round_ms >= FIRA_TDM_MIN_GUARD_MS) &&
                           (since_round_ms <= FIRA_TDM_MAX_GUARD_MS);
        bool fallback_due = (s_fira_ul_elapsed_ms >= (FIRA_UL_TDOA_INTERVAL_MS + FIRA_TDM_FALLBACK_MAX_MS));

        if (in_safe_gap || fallback_due)
        {
            s_fira_ul_tx_due     = false;
            s_fira_ul_elapsed_ms = 0;
            s_fira_round_seen    = false;

            uint32_t now_tick = app_timer_cnt_get();
            uint32_t elapsed_ms = 0;
            if (s_fira_last_tick != 0)
            {
                elapsed_ms = (uint32_t)(((now_tick - s_fira_last_tick) * 1000.0f) / 32768.0f);
            }
            s_fira_last_tick = now_tick;

            vota_fira_twr_send_ultdoa(elapsed_ms);
        }
    }
#endif
}

void handle_FiraState_Timer(void)
{
    if (flag.ble.scan.evt)
    {
        flag.ble.scan.evt = false;
    }

#if (DEVICE == VOTA_ECARD)
    /* Keep battery, charger, motion and button tasks running in parallel during FiRa 3D AoA. */
    handle_button_airplan(TIMER_INT.REF);
    if (!flag.state.airplan)
    {
        charge_timer_task();
        lis2_timer_task(TIMER_INT.REF);
        batt_timer_task(TIMER_INT.REF);
    }
#endif

#if FIRA_UL_TDOA_ENABLE
    bool is_not_blocked  = !flag.state.airplan;
    bool is_can_transmit = ((!flag.state.off_uwb && (FLASH_T.SETTING.CHARGE_TX || flag.charge == 0)) ||
                            flag.state.sos || flag.state.tx);

    if (is_not_blocked && is_can_transmit)
    {
        if (s_fira_ul_elapsed_ms < 60000U)
        {
            s_fira_ul_elapsed_ms += TIMER_INT.REF;
        }
        if (s_fira_ul_elapsed_ms >= FIRA_UL_TDOA_INTERVAL_MS)
        {
            s_fira_ul_tx_due = true;
        }
    }
#endif

#if VOTA_TEST_ALWAYS_FIRA
    time_out_fira = 0;
#else
    time_out_fira += TIMER_INT.REF;
    if (time_out_fira >= FIRA_TIMEOUT_MS)
    {
        time_out_fira    = 0;
        s_fira_ul_tx_due = false;
        printf_TRILE(">>> [STATE_FIRA]: BLE TIMEOUT (%ums) -> STATE_DEFAULT\n", (unsigned)FIRA_TIMEOUT_MS);
        /* Only change STATE here; update_State_Loop() in vota_main_task performs vota_fira_twr_exit(). */
        STATE = STATE_DEFAULT;
    }
#endif
}
