#include "uwb_config.h"
#include "state_machine.h"
#include "FreeRTOS.h"
#include "task.h"

extern void vota_fira_twr_enter(void);
extern void vota_fira_twr_exit(void);
extern void vota_fira_twr_send_ultdoa(uint32_t elapsed_ms);
extern bool vota_is_fira_twr_active(void);
extern void vota_fira_mark_good_round(uint32_t tick_now);
extern uint32_t fira_vota_poll_dual_session(bool is_moving);
extern bool fira_vota_needs_immediate_poll(void);
extern void vota_main_task_wake(void);

volatile uint32_t time_out_fira = 0;
static volatile uint32_t s_fira_recommended_wait_ms = 500U;

static volatile bool       s_fira_ul_tx_due        = false;
static volatile uint16_t   s_fira_ul_elapsed_ms    = 0;
static uint32_t            s_fira_last_tick        = 0;
static uint8_t             s_fira_enter_retries    = 0;
static volatile bool       s_fira_inband_stopped   = false;
static volatile TickType_t s_fira_last_round_tick  = 0;
static volatile bool       s_fira_round_seen       = false;
static volatile uint8_t    s_fira_good_since_start = 0;

/* Inter-round guard window adapts dynamically to negotiated FiRa BlockDuration (200..1000ms):
 * Trigger TDM UL-TDoA immediately after SESSION_INFO_NTF (only after >=3 good synced rounds
 * so Tag can NEVER lock into a 1-miss / 1-hit / teardown oscillation!) */
#define FIRA_TDM_MIN_GUARD_MS    8U
#define FIRA_TDM_MIN_GOOD_ROUNDS 3U
#define FIRA_TDM_FALLBACK_MAX_MS 4000U

void fira_vota_on_session_stopped(void)
{
    s_fira_inband_stopped = true;
    vota_main_task_wake();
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
        vota_fira_mark_good_round((uint32_t)s_fira_last_round_tick);
        if (s_fira_good_since_start < 255U)
        {
            s_fira_good_since_start++;
        }
    }
    /* Only wake vota_main_task when a Dual-Base burst switch or UL-TDoA TX is actually due —
     * avoids unnecessary CPU wakeups during phase-locked Deep-Sleep rounds! */
    if (fira_vota_needs_immediate_poll() || s_fira_ul_tx_due)
    {
        vota_main_task_wake();
    }
}

uint32_t fira_get_recommended_wait_ms(void)
{
    return s_fira_recommended_wait_ms;
}

bool fira_is_ul_tx_due(void)
{
    return s_fira_ul_tx_due;
}

void fira_state_reset_retries(void)
{
    s_fira_enter_retries    = 0;
    s_fira_ul_tx_due        = false;
    s_fira_ul_elapsed_ms    = 0;
    s_fira_inband_stopped   = false;
    s_fira_round_seen       = false;
    s_fira_last_round_tick  = 0;
    s_fira_good_since_start = 0;
}

void handle_FiraState(void)
{
    flash_loop_task();

    if (s_fira_inband_stopped)
    {
        s_fira_inband_stopped = false;
        s_fira_ul_tx_due      = false;
#if VOTA_TEST_ALWAYS_FIRA
        vota_printf(">>> [STATE_FIRA]: IN-BAND STOP (TEST MODE -> RESTART)\n");
        vota_fira_twr_exit();
#else
        vota_printf(">>> [STATE_FIRA]: IN-BAND STOP -> STATE_DEFAULT\n");
        STATE = STATE_DEFAULT;
        return;
#endif
    }

    if (vota_is_fira_twr_active() && vota_fira_needs_reconfig())
    {
        vota_printf(">>> [STATE_FIRA]: DHCP SLOT CHANGED -> RESTART FIRA\n");
        s_fira_round_seen       = false;
        s_fira_good_since_start = 0;
        vota_fira_restart_with_new_slot();
    }

    if (!vota_is_fira_twr_active())
    {
        s_fira_ul_tx_due        = false;
        s_fira_ul_elapsed_ms    = 0;
        s_fira_round_seen       = false;
        s_fira_good_since_start = 0;
        s_fira_last_tick        = app_timer_cnt_get();
        vota_fira_twr_enter();

        if (!vota_is_fira_twr_active())
        {
            s_fira_enter_retries++;
            vota_printf(">>> [STATE_FIRA]: START FAIL (%u/3)\n", (unsigned)s_fira_enter_retries);
            if (s_fira_enter_retries >= 3U)
            {
                s_fira_enter_retries = 0;
#if VOTA_TEST_ALWAYS_FIRA
                vTaskDelay(pdMS_TO_TICKS(1000));
#else
                vota_printf(">>> [STATE_FIRA]: ABORT -> STATE_DEFAULT\n");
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

    s_fira_recommended_wait_ms = fira_vota_poll_dual_session(flag.motion);

#if FIRA_UL_TDOA_ENABLE
    if (s_fira_ul_tx_due)
    {
        TickType_t now_rtos = xTaskGetTickCount();
        TickType_t since_round_ms = s_fira_round_seen
            ? (uint32_t)(((uint64_t)(now_rtos - s_fira_last_round_tick) * 1000ULL) / configTICK_RATE_HZ)
            : 0U;
        uint32_t blk_ms = vota_fira_get_block_duration_ms();
        uint32_t max_guard_ms = (blk_ms <= 220U) ? 80U : ((blk_ms <= 300U) ? 115U : ((blk_ms <= 600U) ? 260U : 550U));
        bool in_safe_gap = s_fira_round_seen &&
                           (s_fira_good_since_start >= FIRA_TDM_MIN_GOOD_ROUNDS) &&
                           (since_round_ms >= FIRA_TDM_MIN_GUARD_MS) &&
                           (since_round_ms <= max_guard_ms);
        bool fallback_due = (s_fira_ul_elapsed_ms >= (FIRA_UL_TDOA_INTERVAL_MS + FIRA_TDM_FALLBACK_MAX_MS));

        if (in_safe_gap || fallback_due)
        {
            s_fira_ul_tx_due        = false;
            s_fira_ul_elapsed_ms    = 0;
            s_fira_round_seen       = false;
            s_fira_good_since_start = 0;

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
        vota_printf(">>> [STATE_FIRA]: BLE TIMEOUT (%ums) -> STATE_DEFAULT\n", (unsigned)FIRA_TIMEOUT_MS);
        /* Only change STATE here; update_State_Loop() in vota_main_task performs vota_fira_twr_exit(). */
        STATE = STATE_DEFAULT;
    }
#endif
}
