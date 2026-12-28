#include "button_led.h"

void led_init(void)
{
    nrf_gpio_cfg_output(LED_01_PIN);
    nrf_gpio_cfg_output(LED_02_PIN);

    LED1_OFF();
    LED2_OFF();

    /* Hold WAKEUP pin LOW during idle; pulsed HIGH by vota_uwb_wakeup_pin() */
    nrf_gpio_cfg_output(WAKEUP_PIN);
    nrf_gpio_pin_clear(WAKEUP_PIN);
}