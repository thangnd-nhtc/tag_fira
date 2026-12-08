#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "nrf_delay.h"
#include "nrf_gpio.h"
#include "deca_device_api.h"
#include "deca_interface.h"
#include "qplatform.h"
#include "shim/port.h"
#include "shim/deca_probe_interface.h"
#include "fira_app_config.h"
#include "SEGGER_RTT.h"
#include "button_led.h"
#include "state_machine.h"

extern bool fira_vota_start_ex(uint32_t session_id, uint16_t short_addr, uint32_t block_duration_ms, bool one_to_many);
extern bool fira_vota_start_dual(uint32_t session1_id, uint32_t session2_id, uint16_t short_addr, uint32_t block_duration_ms, bool one_to_many);
extern void fira_vota_stop(void);
extern void uwb_config_init(void);
extern void uwb_config_init_no_sleep(void);
extern void send_tx_tag_msg(uint32_t time_ms);

static bool s_qplat_active = false;
static bool s_fira_twr_active = false;

static volatile uint32_t s_fira_req_session_id   = VOTA_FIRA_BASE_SESSION_ID;
static volatile uint16_t s_fira_req_short_addr   = 0x0001U;
static volatile uint32_t s_fira_req_block_ms     = VOTA_FIRA_BLOCK_DURATION_MS;
static volatile bool     s_fira_req_dual_base    = false;
static uint32_t          s_fira_cur_session_id   = 0U;
static uint16_t          s_fira_cur_short_addr   = 0U;
static uint32_t          s_fira_cur_block_ms     = 0U;
static bool              s_fira_cur_dual_base    = false;
static volatile bool     s_fira_reconfig_pending = false;
static volatile uint32_t s_last_good_round_tick  = 0U;
static volatile bool     s_last_good_round_valid = false;

void vota_fira_mark_good_round(uint32_t tick_now)
{
    s_last_good_round_tick  = tick_now;
    s_last_good_round_valid = true;
}

const struct dwt_probe_s dw3000_probe_interf = {0};

dwt_txconfig_t txconfig_options = {
    0x34,       /* PG delay. */
    0xf2f2f0f2, /* TX power. */
    0x0         /* PG count */
};

dwt_txconfig_t txconfig_options_ch9 = {
    0x27,       /* PG delay. */
    0xFFFFFFFF, /* TX power. */
    0x0         /* PG count */
};

static fira_param_t s_vota_fira_param;

fira_param_t *get_fira_config(void)
{
    return &s_vota_fira_param;
}

const char *CMD_FN_RET_OK = "ok";
const char *CMD_FN_RET_KO = "ko";
uint8_t cmdBuf[4];
void *helpers_uci_node = NULL;

void command_parser(void *a, void *b)
{
    (void)a;
    (void)b;
}

uint32_t app_timer_cnt_get(void)
{
    return (uint32_t)(xTaskGetTickCount() * 32U);
}

void Sleep(uint32_t ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
    else
    {
        nrf_delay_ms(ms);
    }
}

void reset_DWIC(void)
{
    nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(0, 23));
    nrf_gpio_pin_clear(NRF_GPIO_PIN_MAP(0, 23));
    nrf_delay_ms(2);
    nrf_gpio_cfg_input(NRF_GPIO_PIN_MAP(0, 23), NRF_GPIO_PIN_NOPULL);
    nrf_delay_ms(5);
}

void port_set_dw_ic_spi_fastrate(void)
{
    /* Managed by qplatform SPI3 */
}

void port_set_dw_ic_spi_slowrate(void)
{
    /* Managed by qplatform SPI3 */
}

/* dwt_wakeup_ic is provided by deca_compat.c (via qpwr_uwb_wakeup).
 * Because state_default calls dwt_entersleep() directly without qpwr_uwb_sleep(),
 * qpwr's internal is_sleeping flag stays false and skips wakeup.
 * Pulse VOTA's hardware WAKEUP pin (P0.29) directly as in the original SDK. */
void vota_uwb_wakeup_pin(void)
{
    nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(0, 29));
    nrf_gpio_pin_set(NRF_GPIO_PIN_MAP(0, 29));
    nrf_delay_us(500);
    nrf_gpio_pin_clear(NRF_GPIO_PIN_MAP(0, 29));
}

static bool vota_is_valid_dw_devid(uint32_t id)
{
    return (id == DWT_QM33110_DEV_ID || id == DWT_QM33120_PDOA_DEV_ID ||
            id == DWT_DW3000_DEV_ID  || id == DWT_DW3000_PDOA_DEV_ID);
}

/* Wake QM33110/DW3000 from DEEPSLEEP and verify it is responsive.
 * Handles two QM33110 (dw3720) specifics:
 * 1) dwt_configure() ADC calibration clears SYS_STATUS.RCINIT while chip stays awake;
 *    checking dwt_readdevid() avoids false WAKE_UP FAIL when already awake.
 * 2) QM33110 wakeup latency is ~3.4 ms (longer than DW3000's 2 ms). */
bool vota_uwb_ensure_awake(void)
{
    if (dwt_checkidlerc() || vota_is_valid_dw_devid(dwt_readdevid()))
    {
        return true;
    }

    /* Primary wake: hardware WAKEUP pin (P0.29) */
    vota_uwb_wakeup_pin();
    nrf_delay_ms(4);
    for (int i = 0; i < 6; i++)
    {
        if (dwt_checkidlerc() || vota_is_valid_dw_devid(dwt_readdevid()))
        {
            return true;
        }
        nrf_delay_ms(1);
    }

    /* Fallback wake: SPI CSN (P0.20) low pulse >= 400 us (DWT_WAKE_CSN) */
    nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(0, 20));
    nrf_gpio_pin_clear(NRF_GPIO_PIN_MAP(0, 20));
    nrf_delay_us(500);
    nrf_gpio_pin_set(NRF_GPIO_PIN_MAP(0, 20));
    nrf_delay_ms(4);
    for (int i = 0; i < 6; i++)
    {
        if (dwt_checkidlerc() || vota_is_valid_dw_devid(dwt_readdevid()))
        {
            return true;
        }
        nrf_delay_ms(1);
    }

    return false;
}

void vota_uwb_raw_init(void)
{
    if (!s_qplat_active)
    {
        if (qplatform_init() == QERR_SUCCESS)
        {
            s_qplat_active = true;
        }
    }
}

void vota_fira_set_assigned_slot_dual(uint32_t session_id, uint16_t short_addr, uint32_t block_duration_ms, bool dual_base)
{
    if (short_addr == 0x0000U || short_addr == 0xFFFFU)
    {
        short_addr = 0x0001U;
    }
    if (block_duration_ms < 100U || block_duration_ms > 5000U)
    {
        block_duration_ms = VOTA_FIRA_BLOCK_DURATION_MS;
    }

    s_fira_req_session_id = session_id;
    s_fira_req_short_addr = short_addr;
    s_fira_req_block_ms   = block_duration_ms;
    s_fira_req_dual_base  = dual_base;

    if (s_fira_twr_active &&
        (session_id != s_fira_cur_session_id ||
         short_addr != s_fira_cur_short_addr ||
         block_duration_ms != s_fira_cur_block_ms ||
         dual_base != s_fira_cur_dual_base))
    {
        s_fira_reconfig_pending = true;
    }
}

void vota_fira_set_assigned_slot_ex(uint32_t session_id, uint16_t short_addr, uint32_t block_duration_ms)
{
    vota_fira_set_assigned_slot_dual(session_id, short_addr, block_duration_ms, s_fira_req_dual_base);
}

void vota_fira_set_assigned_slot(uint32_t session_id, uint16_t short_addr)
{
    vota_fira_set_assigned_slot_dual(session_id, short_addr, s_fira_req_block_ms, s_fira_req_dual_base);
}

uint32_t vota_fira_get_block_duration_ms(void)
{
    return s_fira_req_block_ms;
}

bool vota_fira_needs_reconfig(void)
{
    return s_fira_reconfig_pending;
}

void vota_fira_twr_enter(void)
{
    if (s_fira_twr_active)
        return;

    if (s_qplat_active)
    {
        qplatform_deinit();
        s_qplat_active = false;
    }

    uint32_t sid    = s_fira_req_session_id;
    uint16_t addr   = s_fira_req_short_addr;
    uint32_t blk_ms = s_fira_req_block_ms;
    bool     dual   = s_fira_req_dual_base;
    uint32_t sid2   = dual ? (sid + VOTA_FIRA_BASE2_SESSION_OFFSET) : 0U;
    s_fira_reconfig_pending = false;

    s_fira_twr_active = fira_vota_start_dual(sid, sid2, addr, blk_ms, true);
    if (s_fira_twr_active)
    {
        s_fira_cur_session_id = sid;
        s_fira_cur_short_addr = addr;
        s_fira_cur_block_ms   = blk_ms;
        s_fira_cur_dual_base  = dual;
        SEGGER_RTT_printf(0, "[FIRA_DHCP] started sid=%lu sid2=%lu addr=0x%04X block=%lums (1-to-N)\r\n",
                          (unsigned long)sid, (unsigned long)sid2, (unsigned)addr, (unsigned long)blk_ms);
    }
}

void vota_fira_restart_with_new_slot(void)
{
    if (!s_fira_reconfig_pending)
    {
        return;
    }

    if (s_fira_twr_active)
    {
        fira_vota_stop();
        s_fira_twr_active = false;
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    vota_fira_twr_enter();
}

void vota_fira_twr_exit(void)
{
    bool was_fira_active = s_fira_twr_active;
    s_fira_reconfig_pending = false;
    s_last_good_round_valid = false;

    if (s_fira_twr_active)
    {
        fira_vota_stop();
        s_fira_twr_active = false;
    }

    if (flag.charge == 0 && !flag.uart.led)
    {
        LED1_OFF();
        LED2_OFF();
    }

    /* Always restore SPI3 + raw UL-TDoA configuration even if fira_vota_start() failed
     * after qplatform_deinit() left s_qplat_active == false. */
    if (was_fira_active || !s_qplat_active)
    {
        vTaskDelay(pdMS_TO_TICKS(2));
        uwb_config_init();
    }
}

/* Session-level TDM: pause FiRa RESPF briefly, transmit one raw UL-TDoA frame,
 * then phase-locked sleep until just before the Base's next Poll before resuming FiRa.
 * Must be called from vota_main_task (single owner of UWB hardware). */
void vota_fira_twr_send_ultdoa(uint32_t elapsed_ms)
{
    static uint32_t s_tdm_cnt = 0;
    bool resume_fira = s_fira_twr_active;
    uint32_t sleep_ms = 0U;

    if (s_fira_twr_active)
    {
        fira_vota_stop();
        s_fira_twr_active = false;
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    uwb_config_init_no_sleep();
    send_tx_tag_msg(elapsed_ms);

    if (resume_fira)
    {
        uint32_t blk_ms = s_fira_req_block_ms;
        /* SESSION_INFO_NTF fires ~50ms after Poll start (25 slots * 2ms);
         * reserve ~35ms for fira_vota_start_ex() + DW3000 crystal settle -> wake_lead_ms = 85ms. */
        const uint32_t wake_lead_ms = 85U;
        if (!s_fira_req_dual_base && s_last_good_round_valid && blk_ms >= 200U && blk_ms > wake_lead_ms)
        {
            TickType_t now_tick = xTaskGetTickCount();
            uint32_t since_ntf_ms = (uint32_t)(((uint64_t)(now_tick - (TickType_t)s_last_good_round_tick) * 1000ULL) / configTICK_RATE_HZ);
            if (since_ntf_ms < (blk_ms * 4U))
            {
                uint32_t target_ms = blk_ms - wake_lead_ms;
                while (target_ms <= (since_ntf_ms + 15U))
                {
                    target_ms += blk_ms;
                }
                uint32_t candidate_sleep = target_ms - since_ntf_ms;
                if (candidate_sleep >= 20U && candidate_sleep <= (blk_ms + 100U))
                {
                    sleep_ms = candidate_sleep;
                    dwt_entersleep(DWT_DW_IDLE);
                    vTaskDelay(pdMS_TO_TICKS(sleep_ms));
                }
            }
        }

        if (s_qplat_active)
        {
            qplatform_deinit();
            s_qplat_active = false;
        }
        uint32_t sid    = s_fira_req_session_id;
        uint16_t addr   = s_fira_req_short_addr;
        bool     dual   = s_fira_req_dual_base;
        uint32_t sid2   = dual ? (sid + VOTA_FIRA_BASE2_SESSION_OFFSET) : 0U;
        s_fira_reconfig_pending = false;
        s_last_good_round_valid = false;
        s_fira_twr_active = fira_vota_start_dual(sid, sid2, addr, blk_ms, true);
        if (s_fira_twr_active)
        {
            s_fira_cur_session_id = sid;
            s_fira_cur_short_addr = addr;
            s_fira_cur_block_ms   = blk_ms;
            s_fira_cur_dual_base  = dual;
        }
        s_tdm_cnt++;
        SEGGER_RTT_printf(0, "[TWR_TDM] #%lu sid=%lu addr=0x%04X sleep=%lums heap=%u ok=%d\r\n",
                          (unsigned long)s_tdm_cnt,
                          (unsigned long)sid,
                          (unsigned)addr,
                          (unsigned long)sleep_ms,
                          (unsigned)xPortGetFreeHeapSize(),
                          s_fira_twr_active ? 1 : 0);
    }
    else
    {
        dwt_entersleep(DWT_DW_IDLE);
    }
}

bool vota_is_fira_twr_active(void)
{
    return s_fira_twr_active;
}

void waitforsysstatus(uint32_t *lo_result, uint32_t *hi_result, uint32_t lo_mask, uint32_t hi_mask)
{
    uint32_t lo_result_tmp = 0;
    uint32_t hi_result_tmp = 0;
    uint32_t timeout = 100000;

    while (timeout--)
    {
        lo_result_tmp = dwt_readsysstatuslo();
        hi_result_tmp = dwt_readsysstatushi();
        if (((lo_result_tmp & lo_mask) != 0) || ((hi_result_tmp & hi_mask) != 0))
        {
            break;
        }
    }

    if (lo_result != NULL)
    {
        *lo_result = lo_result_tmp;
    }
    if (hi_result != NULL)
    {
        *hi_result = hi_result_tmp;
    }
}

uint64_t get_rx_timestamp_u64(void)
{
    uint8_t ts_tab[5];
    uint64_t ts = 0;

    dwt_readrxtimestamp_ipatov(ts_tab);
    for (int8_t i = 4; i >= 0; i--)
    {
        ts <<= 8;
        ts |= ts_tab[i];
    }
    return ts;
}

void resp_msg_set_ts(uint8_t *ts_field, const uint64_t ts)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        ts_field[i] = (uint8_t)(ts >> (i * 8));
    }
}
