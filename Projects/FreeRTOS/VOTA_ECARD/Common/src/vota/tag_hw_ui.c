#include "tag_hw_ui.h"

#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "nrf.h"
#include "nrf_gpio.h"
#include "nrfx_gpiote.h"
#include "nrfx_saadc.h"
#include "SEGGER_RTT.h"

#include "ble_stack.h"
#include "button_led.h"

extern void vota_main_task_wake(void);

/* =========================================================================
 * 1. Exact VOTA_ECARD Battery Hardware Constants (from legacy battery.h)
 * ========================================================================= */
#define BATT_ADC_SAMPLES            5U
#define BATT_ADC_RESOLUTION         4095.0f
#define BATT_R_TOP_MOHM             4.3f
#define BATT_R_BOTTOM_MOHM          10.0f
#define BATT_DIVIDER_RATIO          ((BATT_R_TOP_MOHM + BATT_R_BOTTOM_MOHM) / BATT_R_BOTTOM_MOHM)
#define BATT_V_REF                  2.84f
#define BATT_V_OFFSET               0.72f
#define BATT_ADC_LSB_VOLTAGE        (BATT_V_REF / BATT_ADC_RESOLUTION)

#define BATT_VOLTAGE_MIN            3.40f
#define BATT_VOLTAGE_MAX            4.00f
#define BATT_FULL_PCT               100U

#define BATT_SAMPLE_NORMAL_MS       30000U
#define BATT_SAMPLE_FAST_MS         3000U
#define BATT_HYS_INC_MINUTES        1U
#define BATT_HYS_DEC_MINUTES        1U
#define BATT_HYS_HEALTH_MINUTES     5U

#define BATT_LOW_WARNING_THS        3U
#define BATT_LOW_SHUTDOWN_THS       11U

/* UICR 0x10001080 permanent 10-digit factory ID magic ("ASN1") & legacy VOTA Flash 0x76000 */
#define TAG_UICR_SN_MAGIC           0x314E5341UL
#define TAG_LEGACY_FLASH_MAGIC      0x14052002UL
#define TAG_LEGACY_DEFAULT_ID       1405020000UL

#define IS_BUTTON_PRESSED()         (nrf_gpio_pin_read(TAG_BUTTON_PIN) == 0UL)
#define IS_CHARGER_DETECTED()       (nrf_gpio_pin_read(TAG_DETECT_CHARGER_5V_PIN) == 1UL)

/* =========================================================================
 * 2. Module State
 * ========================================================================= */
static char                 s_serial10_str[11] = "0000000000";
static uint8_t              s_serial10_bcd[5]  = {0};
static uint8_t              s_ble_mac_msb[6]   = {0};

static float                s_v_batt           = 3.85f;
static uint8_t              s_batt_raw_pct     = 80U;
static uint8_t              s_batt_ref_pct     = 0U;
static uint8_t              s_low_batt_alert   = 0U;
static uint32_t             s_hys_acc_inc_ms   = 0U;
static uint32_t             s_hys_acc_dec_ms   = 0U;
static uint32_t             s_hys_acc_hlth_ms  = 0U;
static TickType_t           s_last_batt_tick   = 0U;
static bool                 s_batt_boot_done   = false;

static volatile uint8_t     s_charge_state     = TAG_CHARGE_UNPLUGGED;
static volatile bool        s_charger_irq_pend = false;

static volatile bool        s_btn_pressed      = false;
static volatile uint16_t    s_btn_hold_ticks   = 0U;

static volatile bool        s_sos_active       = false;
static volatile uint16_t    s_sos_ticks_rem    = 0U;
static volatile bool        s_sos_edge_pend    = false;
static volatile bool        s_sos_edge_val     = false;

static volatile bool        s_airplane_mode    = false;
static volatile bool        s_airplane_tog_req = false;
static volatile bool        s_eco_shutdown     = false;
static volatile bool        s_led_glow_busy    = false;

static TimerHandle_t        s_ui_timer         = NULL;

/* =========================================================================
 * 3. Identity Helpers (10-digit ID -> 5-byte Packed BCD + 6-byte HW BLE MAC)
 * ========================================================================= */
static uint16_t crc16_modbus(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i];
        for (uint8_t j = 0; j < 8U; j++)
        {
            crc = (crc & 1U) ? ((crc >> 1) ^ 0xA001U) : (crc >> 1);
        }
    }
    return crc;
}

static void encode_u64_to_bcd5(uint64_t val10, uint8_t out_bcd[5], char out_str[11])
{
    uint64_t v = val10 % 10000000000ULL;
    uint64_t tmp = v;
    for (int i = 4; i >= 0; i--)
    {
        uint8_t pair = (uint8_t)(tmp % 100ULL);
        out_bcd[i] = (uint8_t)(((pair / 10U) << 4) | (pair % 10U));
        tmp /= 100ULL;
    }
    tmp = v;
    for (int i = 9; i >= 0; i--)
    {
        out_str[i] = (char)('0' + (tmp % 10ULL));
        tmp /= 10ULL;
    }
    out_str[10] = '\0';
}

static void load_permanent_identity(void)
{
    ble_get_hw_mac_msb(s_ble_mac_msb);

    /* Priority 1: Permanent factory 10-digit serial in UICR 0x10001080 ("ASN1" + CRC16) */
    uint8_t raw[20];
    for (uint8_t i = 0; i < 5U; i++)
    {
        uint32_t w = NRF_UICR->CUSTOMER[i];
        raw[i * 4U + 0U] = (uint8_t)(w & 0xFFU);
        raw[i * 4U + 1U] = (uint8_t)((w >> 8) & 0xFFU);
        raw[i * 4U + 2U] = (uint8_t)((w >> 16) & 0xFFU);
        raw[i * 4U + 3U] = (uint8_t)((w >> 24) & 0xFFU);
    }
    uint32_t magic = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8) |
                     ((uint32_t)raw[2] << 16) | ((uint32_t)raw[3] << 24);
    uint16_t stored_crc = (uint16_t)raw[16] | ((uint16_t)raw[17] << 8);
    if (magic == TAG_UICR_SN_MAGIC && crc16_modbus(raw, 16U) == stored_crc)
    {
        bool digits_ok = true;
        uint64_t acc = 0ULL;
        for (uint8_t i = 0; i < 10U; i++)
        {
            uint8_t c = raw[4U + i];
            if (c < (uint8_t)'0' || c > (uint8_t)'9')
            {
                digits_ok = false;
                break;
            }
            acc = acc * 10ULL + (uint64_t)(c - (uint8_t)'0');
        }
        if (digits_ok)
        {
            encode_u64_to_bcd5(acc, s_serial10_bcd, s_serial10_str);
            SEGGER_RTT_printf(0, "[TAG_HW] ID10=%s (UICR) MAC=%02X:%02X:%02X:%02X:%02X:%02X\r\n",
                              s_serial10_str,
                              s_ble_mac_msb[0], s_ble_mac_msb[1], s_ble_mac_msb[2],
                              s_ble_mac_msb[3], s_ble_mac_msb[4], s_ble_mac_msb[5]);
            return;
        }
    }

    /* Priority 2: Legacy VOTA_ECARD Flash record at 0x76000 or 0x7E000 */
    static const uint32_t s_legacy_addrs[2] = { 0x00076000UL, 0x0007E000UL };
    for (uint8_t k = 0; k < 2U; k++)
    {
        const uint32_t *p = (const uint32_t *)s_legacy_addrs[k];
        uint32_t legacy_id    = p[0];
        uint32_t legacy_magic = p[1];
        if (legacy_magic == TAG_LEGACY_FLASH_MAGIC &&
            legacy_id != 0UL &&
            legacy_id != 0xFFFFFFFFUL &&
            legacy_id != TAG_LEGACY_DEFAULT_ID)
        {
            encode_u64_to_bcd5((uint64_t)legacy_id, s_serial10_bcd, s_serial10_str);
            SEGGER_RTT_printf(0, "[TAG_HW] ID10=%s (FLASH 0x%05lX) MAC=%02X:%02X:%02X:%02X:%02X:%02X\r\n",
                              s_serial10_str, (unsigned long)s_legacy_addrs[k],
                              s_ble_mac_msb[0], s_ble_mac_msb[1], s_ble_mac_msb[2],
                              s_ble_mac_msb[3], s_ble_mac_msb[4], s_ble_mac_msb[5]);
            return;
        }
    }

    /* Priority 3: Deterministic permanent 10-digit fallback from 64-bit FICR->DEVICEID */
    uint64_t uid = ((uint64_t)NRF_FICR->DEVICEID[1] << 32) | (uint64_t)NRF_FICR->DEVICEID[0];
    encode_u64_to_bcd5(uid % 10000000000ULL, s_serial10_bcd, s_serial10_str);
    SEGGER_RTT_printf(0, "[TAG_HW] ID10=%s (FICR) MAC=%02X:%02X:%02X:%02X:%02X:%02X\r\n",
                      s_serial10_str,
                      s_ble_mac_msb[0], s_ble_mac_msb[1], s_ble_mac_msb[2],
                      s_ble_mac_msb[3], s_ble_mac_msb[4], s_ble_mac_msb[5]);
}

/* =========================================================================
 * 4. Battery Median-5 + Hysteresis Algorithm (1:1 port of battery_algorithm.c)
 * ========================================================================= */
static int16_t batt_median_filter(int16_t buffer[], uint8_t size)
{
    if (size == 0U) return 0;
    if (size == 1U) return buffer[0];

    for (uint8_t i = 1U; i < size; i++)
    {
        int16_t key = buffer[i];
        int8_t j = (int8_t)i - 1;
        while (j >= 0 && buffer[j] > key)
        {
            buffer[j + 1] = buffer[j];
            j--;
        }
        buffer[j + 1] = key;
    }

    if ((size & 0x01U) == 0U)
    {
        return (int16_t)((buffer[(size >> 1) - 1U] + buffer[size >> 1]) >> 1);
    }
    return buffer[size >> 1];
}

static bool batt_hysteresis_filter(uint8_t  value_cur,
                                   uint8_t *value_ref,
                                   uint8_t  charge_state,
                                   uint32_t elapsed_ms)
{
    if ((*value_ref) == 0U && value_cur != 0U)
    {
        *value_ref = value_cur;
        return true;
    }

    if (charge_state != TAG_CHARGE_UNPLUGGED)
    {
        s_hys_acc_dec_ms = 0U;
        if (*value_ref < value_cur)
        {
            s_hys_acc_hlth_ms = 0U;
            s_hys_acc_inc_ms += elapsed_ms;
            uint32_t ms_per_pct = BATT_HYS_INC_MINUTES * 60000UL;
            if (s_hys_acc_inc_ms >= ms_per_pct)
            {
                s_hys_acc_inc_ms = 0U;
                if (*value_ref < 100U)
                {
                    (*value_ref)++;
                    return true;
                }
            }
        }
        else if (*value_ref > 85U)
        {
            s_hys_acc_hlth_ms += elapsed_ms;
            uint32_t ms_per_pct = BATT_HYS_HEALTH_MINUTES * 60000UL;
            if (s_hys_acc_hlth_ms >= ms_per_pct)
            {
                s_hys_acc_hlth_ms = 0U;
                if (*value_ref < 100U)
                {
                    (*value_ref)++;
                    return true;
                }
            }
        }
    }
    else
    {
        s_hys_acc_inc_ms  = 0U;
        s_hys_acc_hlth_ms = 0U;
        if (*value_ref > value_cur)
        {
            s_hys_acc_dec_ms += elapsed_ms;
            uint32_t ms_per_pct = BATT_HYS_DEC_MINUTES * 60000UL;
            if (s_hys_acc_dec_ms >= ms_per_pct)
            {
                s_hys_acc_dec_ms = 0U;
                if (*value_ref > 0U)
                {
                    (*value_ref)--;
                    return true;
                }
            }
        }
        else
        {
            s_hys_acc_dec_ms = 0U;
        }
    }
    return false;
}

static void saadc_noop_cb(nrfx_saadc_evt_t const *p_event)
{
    (void)p_event;
}

/* On-demand 5-sample SAADC burst (~100 us) followed by immediate uninit -> 0.0 uA sleep draw! */
static bool batt_sample_voltage_once(float *out_v_batt)
{
    nrfx_saadc_config_t saadc_cfg = NRFX_SAADC_DEFAULT_CONFIG;
    saadc_cfg.resolution = NRF_SAADC_RESOLUTION_12BIT;
    if (nrfx_saadc_init(&saadc_cfg, saadc_noop_cb) != NRFX_SUCCESS)
    {
        return false;
    }

    nrf_saadc_channel_config_t ch_cfg = NRFX_SAADC_DEFAULT_CHANNEL_CONFIG_SE(NRF_SAADC_INPUT_AIN0);
    if (nrfx_saadc_channel_init(0, &ch_cfg) != NRFX_SUCCESS)
    {
        nrfx_saadc_uninit();
        NRF_SAADC->ENABLE = 0;
        return false;
    }

    int16_t adc_buf[BATT_ADC_SAMPLES];
    uint8_t n_ok = 0U;
    for (uint8_t i = 0; i < BATT_ADC_SAMPLES; i++)
    {
        int16_t val = 0;
        if (nrfx_saadc_sample_convert(0, &val) == NRFX_SUCCESS)
        {
            if (val < 0) val = 0;
            adc_buf[n_ok++] = val;
        }
    }

    nrfx_saadc_uninit();
    NRF_SAADC->ENABLE = 0;

    if (n_ok == 0U)
    {
        return false;
    }

    int16_t raw_med = batt_median_filter(adc_buf, n_ok);
    float v_div = (float)raw_med * BATT_ADC_LSB_VOLTAGE;
    *out_v_batt = (v_div * BATT_DIVIDER_RATIO) + BATT_V_OFFSET;
    return true;
}

/* =========================================================================
 * 5. Charger LED & SOS / Airplane UI Timer (runs ONLY during SOS or button press!)
 * ========================================================================= */
void tag_hw_set_led_glow_busy(bool busy)
{
    s_led_glow_busy = busy;
}

void tag_hw_refresh_leds(void)
{
    if (s_led_glow_busy)
    {
        return;
    }

    if (s_airplane_mode || s_eco_shutdown)
    {
        LED1_OFF();
        LED2_OFF();
        return;
    }

    bool plugged = IS_CHARGER_DETECTED();
    if (!plugged)
    {
        s_charge_state = TAG_CHARGE_UNPLUGGED;
        LED2_OFF();
        if (!s_sos_active)
        {
            LED1_OFF();
        }
    }
    else
    {
        if (s_batt_ref_pct < BATT_FULL_PCT)
        {
            s_charge_state = TAG_CHARGE_CHARGING;
            LED2_OFF();
            if (!s_sos_active)
            {
                LED1_ON(); /* Charging (<100%): RED solid ON */
            }
        }
        else
        {
            s_charge_state = TAG_CHARGE_FULL;
            LED2_ON();     /* Full (100%): GREEN solid ON */
            if (!s_sos_active)
            {
                LED1_OFF();
            }
        }
    }
}

static void ui_timer_start_safe(void)
{
    if (s_ui_timer == NULL)
    {
        return;
    }
    if (__get_IPSR() != 0U)
    {
        BaseType_t woken = pdFALSE;
        (void)xTimerStartFromISR(s_ui_timer, &woken);
        portYIELD_FROM_ISR(woken);
    }
    else
    {
        (void)xTimerStart(s_ui_timer, 0);
    }
}

static void trigger_sos_internal(void)
{
    if (s_airplane_mode || s_eco_shutdown)
    {
        return;
    }
    s_sos_active    = true;
    s_sos_ticks_rem = (uint16_t)(TAG_SOS_DURATION_MS / TAG_SOS_BLINK_MS);
    s_sos_edge_val  = true;
    s_sos_edge_pend = true;
    LED1_ON();
    ui_timer_start_safe();
    vota_main_task_wake();
}

static void ui_timer_callback(TimerHandle_t xTimer)
{
    (void)xTimer;

    bool pressed = IS_BUTTON_PRESSED();
    bool plugged = IS_CHARGER_DETECTED();

    /* 1. Airplane Mode 3.0s hold (exact legacy rule: ONLY when on 5V charger & NOT in SOS!) */
    if (!s_sos_active && plugged && pressed && s_btn_pressed)
    {
        s_btn_hold_ticks++;
        if (s_btn_hold_ticks >= (TAG_AIRPLANE_HOLD_MS / TAG_SOS_BLINK_MS))
        {
            s_btn_pressed      = false;
            s_btn_hold_ticks   = 0U;
            s_airplane_tog_req = true;
            vota_main_task_wake();
        }
    }
    else
    {
        s_btn_hold_ticks = 0U;
    }

    /* 2. High-Priority SOS 100 ms Red LED blink & 10,000 ms duration countdown */
    if (s_sos_active)
    {
        if (s_sos_ticks_rem > 0U)
        {
            s_sos_ticks_rem--;
            if (!s_led_glow_busy)
            {
                LED1_TOGGLE();
            }
        }
        if (s_sos_ticks_rem == 0U)
        {
            s_sos_active    = false;
            s_sos_edge_val  = false;
            s_sos_edge_pend = true;
            tag_hw_refresh_leds();
            vota_main_task_wake();
        }
    }

    /* 3. Stop software timer completely when neither SOS nor button hold is active -> 0 sleep wakeups */
    if (!s_sos_active && (!s_btn_pressed || !pressed))
    {
        s_btn_pressed    = false;
        s_btn_hold_ticks = 0U;
        (void)xTimerStop(s_ui_timer, 0);
    }
}

/* =========================================================================
 * 6. Zero-Power PORT Sense Interrupt Handlers (P0.11 Button & P0.22 Charger)
 * ========================================================================= */
static void button_gpiote_handler(nrfx_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{
    (void)pin;
    (void)action;

    if (s_eco_shutdown)
    {
        return;
    }

    if (IS_BUTTON_PRESSED())
    {
        s_btn_pressed    = true;
        s_btn_hold_ticks = 0U;

        if (s_airplane_mode)
        {
            /* In Airplane Deep Sleep: only start 3s hold timer if 5V charger is connected */
            if (IS_CHARGER_DETECTED())
            {
                ui_timer_start_safe();
                vota_main_task_wake();
            }
            return;
        }

        if (!IS_CHARGER_DETECTED())
        {
            /* OFF-CHARGER SAFETY RULE: Instant High-Priority SOS on press-down (0 ms delay!).
             * Even if panicked user holds button >3s, it NEVER accidentally turns off the Tag! */
            if (!s_sos_active)
            {
                trigger_sos_internal();
            }
        }
        else
        {
            /* ON-CHARGER: start 100 ms timer to measure 3.0s hold for Airplane Mode */
            ui_timer_start_safe();
        }
    }
    else
    {
        /* BUTTON RELEASED */
        bool was_pressed = s_btn_pressed;
        s_btn_pressed    = false;
        s_btn_hold_ticks = 0U;

        /* Legacy quick-click SOS while on charger (released before 3.0s Airplane threshold) */
        if (!s_airplane_mode && IS_CHARGER_DETECTED() && !s_sos_active && was_pressed)
        {
            trigger_sos_internal();
        }
    }
}

static void charger_gpiote_handler(nrfx_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{
    (void)pin;
    (void)action;

    s_charger_irq_pend = true;
    if (s_eco_shutdown && IS_CHARGER_DETECTED())
    {
        s_eco_shutdown   = false;
        s_low_batt_alert = 0U;
        if (s_batt_ref_pct == 0U)
        {
            s_batt_ref_pct = 1U;
        }
    }
    tag_hw_refresh_leds();
    vota_main_task_wake();
}

/* =========================================================================
 * 7. Public API
 * ========================================================================= */
void tag_hw_ui_init(void)
{
    load_permanent_identity();

    if (s_ui_timer == NULL)
    {
        s_ui_timer = xTimerCreate("tag_ui",
                                  pdMS_TO_TICKS(TAG_SOS_BLINK_MS),
                                  pdTRUE,
                                  NULL,
                                  ui_timer_callback);
    }

    if (!nrfx_gpiote_is_init())
    {
        (void)nrfx_gpiote_init();
    }

    /* Configure P0.11 Button with low-power PORT sense (hi_accuracy = false -> 0.0 uA sleep draw) */
    nrfx_gpiote_in_config_t btn_cfg = NRFX_GPIOTE_CONFIG_IN_SENSE_TOGGLE(false);
    btn_cfg.pull = NRF_GPIO_PIN_PULLUP;
    if (nrfx_gpiote_in_init(TAG_BUTTON_PIN, &btn_cfg, button_gpiote_handler) == NRFX_SUCCESS)
    {
        nrfx_gpiote_in_event_enable(TAG_BUTTON_PIN, true);
    }

    /* Configure P0.22 5V Charger Detect with low-power PORT sense (0.0 uA sleep draw) */
    nrfx_gpiote_in_config_t chg_cfg = NRFX_GPIOTE_CONFIG_IN_SENSE_TOGGLE(false);
    chg_cfg.pull = NRF_GPIO_PIN_NOPULL;
    if (nrfx_gpiote_in_init(TAG_DETECT_CHARGER_5V_PIN, &chg_cfg, charger_gpiote_handler) == NRFX_SUCCESS)
    {
        nrfx_gpiote_in_event_enable(TAG_DETECT_CHARGER_5V_PIN, true);
    }

    /* Initial synchronous battery measurement + charger LED update at boot */
    s_batt_boot_done = false;
    tag_hw_poll();
    tag_hw_refresh_leds();

    SEGGER_RTT_printf(0, "[TAG_HW] Init OK: Batt=%u%% (%.2fV) Charge=%u\r\n",
                      (unsigned)s_batt_ref_pct, (double)s_v_batt, (unsigned)s_charge_state);
}

void tag_hw_poll(void)
{
    if (s_airplane_mode)
    {
        return;
    }

    bool chg_event = s_charger_irq_pend;
    s_charger_irq_pend = false;

    TickType_t now = xTaskGetTickCount();
    uint32_t elapsed_ms = (uint32_t)((now - s_last_batt_tick) * portTICK_PERIOD_MS);
    bool fast_mode = IS_CHARGER_DETECTED() || (s_batt_raw_pct == 0U) || (s_low_batt_alert > 0U);
    uint32_t target_ms = fast_mode ? BATT_SAMPLE_FAST_MS : BATT_SAMPLE_NORMAL_MS;

    if (!s_batt_boot_done || chg_event || elapsed_ms >= target_ms)
    {
        float v_now = 0.0f;
        if (batt_sample_voltage_once(&v_now))
        {
            s_v_batt = v_now;
            float pct_f = ((v_now - BATT_VOLTAGE_MIN) / (BATT_VOLTAGE_MAX - BATT_VOLTAGE_MIN)) * 100.0f;
            if (pct_f < 0.0f)   pct_f = 0.0f;
            if (pct_f > 100.0f) pct_f = 100.0f;
            s_batt_raw_pct = (uint8_t)(pct_f + 0.5f);

            if (!s_batt_boot_done)
            {
                s_batt_ref_pct   = s_batt_raw_pct;
                s_batt_boot_done = true;
            }
            else
            {
                uint8_t chg = IS_CHARGER_DETECTED() ? 1U : 0U;
                (void)batt_hysteresis_filter(s_batt_raw_pct, &s_batt_ref_pct, chg, elapsed_ms);
            }

            if (s_batt_ref_pct > 100U)
            {
                s_batt_ref_pct = 100U;
            }

            /* Critical Low-Battery Alert & ECO Protection (never interrupts active SOS or charging) */
            if (IS_CHARGER_DETECTED() || s_batt_raw_pct > 0U || s_sos_active)
            {
                s_low_batt_alert = 0U;
            }
            else
            {
                s_low_batt_alert++;
                if (s_low_batt_alert >= BATT_LOW_SHUTDOWN_THS)
                {
                    s_low_batt_alert = 0U;
                    s_batt_ref_pct   = 0U;
                    s_eco_shutdown   = true;
                    LED1_OFF();
                    LED2_OFF();
                    SEGGER_RTT_printf(0, "[TAG_HW] CRITICAL BATT (%.2fV) -> ECO DEEP SLEEP\r\n",
                                      (double)s_v_batt);
                }
                else if (s_low_batt_alert >= BATT_LOW_WARNING_THS)
                {
                    s_batt_ref_pct = 0U;
                    LED1_TOGGLE();
                }
            }

            s_last_batt_tick = now;
        }
    }

    if (s_low_batt_alert < BATT_LOW_WARNING_THS)
    {
        tag_hw_refresh_leds();
    }
}

uint8_t tag_hw_get_battery_percent(void)
{
    return (s_batt_ref_pct <= 100U) ? s_batt_ref_pct : 100U;
}

float tag_hw_get_battery_voltage(void)
{
    return s_v_batt;
}

uint8_t tag_hw_get_charge_state(void)
{
    return s_charge_state;
}

bool tag_hw_is_charger_plugged(void)
{
    return IS_CHARGER_DETECTED();
}

bool tag_hw_is_sos_active(void)
{
    return s_sos_active;
}

bool tag_hw_consume_sos_edge(bool *out_sos_now)
{
    if (!s_sos_edge_pend)
    {
        return false;
    }
    s_sos_edge_pend = false;
    if (out_sos_now != NULL)
    {
        *out_sos_now = s_sos_edge_val;
    }
    return true;
}

bool tag_hw_is_airplane_mode(void)
{
    return s_airplane_mode;
}

void tag_hw_set_airplane_mode(bool active)
{
    s_airplane_mode = active;
    if (active)
    {
        s_sos_active    = false;
        s_sos_ticks_rem = 0U;
    }
    else
    {
        s_batt_boot_done = false; /* Force fresh battery sample upon waking from Airplane */
    }
}

bool tag_hw_consume_airplane_toggle_req(void)
{
    if (!s_airplane_tog_req)
    {
        return false;
    }
    s_airplane_tog_req = false;
    return true;
}

bool tag_hw_is_eco_shutdown(void)
{
    return s_eco_shutdown;
}

bool tag_hw_has_urgent_event(void)
{
    return s_sos_edge_pend || s_airplane_tog_req || s_eco_shutdown || s_charger_irq_pend;
}

const char *tag_hw_get_serial10_str(void)
{
    return s_serial10_str;
}

void tag_hw_get_serial10_bcd(uint8_t out_bcd[5])
{
    if (out_bcd != NULL)
    {
        memcpy(out_bcd, s_serial10_bcd, 5U);
    }
}

void tag_hw_get_ble_mac_msb(uint8_t out_mac[6])
{
    if (out_mac != NULL)
    {
        memcpy(out_mac, s_ble_mac_msb, 6U);
    }
}
