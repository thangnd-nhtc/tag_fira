#ifndef BUTTON_LED_H__
#define BUTTON_LED_H__

#include <stdbool.h>
#include <stdint.h>
#include "nrf_gpio.h"

#define LED_01_PIN    NRF_GPIO_PIN_MAP(1, 9)
#define LED_02_PIN    NRF_GPIO_PIN_MAP(0, 7)
#define WAKEUP_PIN    29 /* nRF P0.29 -> DW3000/QM33 WAKEUP pin */

#define LED1_ON()     nrf_gpio_pin_set(LED_01_PIN)
#define LED1_OFF()    nrf_gpio_pin_clear(LED_01_PIN)
#define LED1_TOGGLE() nrf_gpio_pin_toggle(LED_01_PIN)

#define LED2_ON()     nrf_gpio_pin_set(LED_02_PIN)
#define LED2_OFF()    nrf_gpio_pin_clear(LED_02_PIN)
#define LED2_TOGGLE() nrf_gpio_pin_toggle(LED_02_PIN)

void led_init(void);

#endif /* BUTTON_LED_H__ */