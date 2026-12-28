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

static bool s_qplat_active = false;

const struct dwt_probe_s dw3000_probe_interf = {0};

dwt_txconfig_t txconfig_options = {
    0x34,       /* PG delay (Ch5) */
    0xf2f2f0f2, /* TX power */
    0x0         /* PG count */
};

dwt_txconfig_t txconfig_options_ch9 = {
    0x27,       /* PG delay (Ch9) */
    0xFFFFFFFF, /* TX power */
    0x0         /* PG count */
};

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
