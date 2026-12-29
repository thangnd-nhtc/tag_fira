#ifndef TAG_HW_UI_H__
#define TAG_HW_UI_H__

#include <stdbool.h>
#include <stdint.h>

/* =========================================================================
 * VOTA_ECARD Tag Hardware Management (ISP3080 / nRF52833 + QM33110)
 *  - Permanent 10-digit Tag ID (UICR 0x10001080 "ASN1" -> legacy Flash -> FICR)
 *  - On-demand zero-leakage SAADC Battery % (median-5 + hysteresis filter)
 *  - 5V Charger detection (P0.22) + Red/Green LED status indication
 *  - High-Priority Emergency SOS button (P0.11): instant wake + 10Hz Red blink (10s)
 *  - Airplane Deep-Sleep Mode: hold button >= 3.0s while on 5V charger
 * ========================================================================= */

#define TAG_BUTTON_PIN              11U /* P0.11: active-LOW with internal pull-up */
#define TAG_DETECT_CHARGER_5V_PIN   22U /* P0.22: active-HIGH when 5V charger connected */

#define TAG_SOS_DURATION_MS         10000U
#define TAG_SOS_BLINK_MS            100U
#define TAG_AIRPLANE_HOLD_MS        3000U
#define TAG_AIRPLANE_LED_GLOW_MS    2000U

/* Charge status values (matches legacy VOTA_ECARD flag.charge) */
#define TAG_CHARGE_UNPLUGGED        0U
#define TAG_CHARGE_CHARGING         1U  /* LED1 (Red) solid ON */
#define TAG_CHARGE_FULL             2U  /* LED2 (Green) solid ON */

void        tag_hw_ui_init(void);
void        tag_hw_poll(void);
void        tag_hw_refresh_leds(void);
void        tag_hw_set_led_glow_busy(bool busy);

uint8_t     tag_hw_get_battery_percent(void);
float       tag_hw_get_battery_voltage(void);
uint8_t     tag_hw_get_charge_state(void);
bool        tag_hw_is_charger_plugged(void);

bool        tag_hw_is_sos_active(void);
bool        tag_hw_consume_sos_edge(bool *out_sos_now);

bool        tag_hw_is_airplane_mode(void);
void        tag_hw_set_airplane_mode(bool active);
bool        tag_hw_consume_airplane_toggle_req(void);

bool        tag_hw_is_eco_shutdown(void);
bool        tag_hw_has_urgent_event(void);

const char *tag_hw_get_serial10_str(void);
void        tag_hw_get_serial10_bcd(uint8_t out_bcd[5]);
void        tag_hw_get_ble_mac_msb(uint8_t out_mac[6]);

#endif /* TAG_HW_UI_H__ */
