#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "nrf_drv_clock.h"
#include "nrfx_nvmc.h"
#include "nrf_sdh.h"
#include "nrf_sdh_ble.h"
#include "nrf_sdh_freertos.h"
#include "HAL_error.h"
#include "HAL_cpu.h"
#include "nrf_gpio.h"
#include "qos.h"
#include "SEGGER_RTT.h"

#include "vota/tag_config.h"
#include "vota/sys_debug.h"
#include "vota/uwb_config.h"
#include "vota/ble_stack.h"
#include "vota/button_led.h"
#include "vota/wdt_timer.h"
#include "vota/tag_hw_ui.h"
#include "vota/dltdoa_rx.h"

#include "reporter.h"

#define DEAD_BEEF 0xDEADBEEF

static TaskHandle_t s_vota_main_task_handle = NULL;

/* Lightweight no-op reporter to avoid linking Qorvo's 32 KB USB/UART txHandle buffer. */
static void vota_reporter_init(void) {}
static error_e vota_reporter_print(char *buff, int len)
{
    (void)buff;
    (void)len;
    return _NO_ERR;
}

reporter_t reporter_instance = {
    .init  = vota_reporter_init,
    .print = vota_reporter_print,
};

/* Override Qorvo's unused USB/UART TX ring buffer (32 KB txHandle in usb_uart_tx.c). */
error_e port_tx_msg(uint8_t *str, int len)
{
    (void)str;
    (void)len;
    return _NO_ERR;
}

void vota_main_task_wake(void)
{
    if (s_vota_main_task_handle == NULL || xTaskGetSchedulerState() != taskSCHEDULER_RUNNING)
    {
        return;
    }

    if (__get_IPSR() != 0U)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(s_vota_main_task_handle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
    else
    {
        xTaskNotifyGive(s_vota_main_task_handle);
    }
}

static void get_mac_id_from_chip(uint8_t *p_uwb_id)
{
    uint32_t id_low  = NRF_FICR->DEVICEID[0];
    uint32_t id_high = NRF_FICR->DEVICEID[1];

    p_uwb_id[0] = (uint8_t)(id_low & 0xFFU);
    p_uwb_id[1] = (uint8_t)((id_low >> 8) & 0xFFU);
    p_uwb_id[2] = (uint8_t)((id_low >> 16) & 0xFFU);
    p_uwb_id[3] = (uint8_t)((id_low >> 24) & 0xFFU);
    p_uwb_id[4] = (uint8_t)(id_high & 0xFFU);
}

void assert_nrf_callback(uint16_t line_num, const uint8_t *p_file_name)
{
    SEGGER_RTT_printf(0, "[TAG] assert_nrf line=%u file=%s\r\n",
                      line_num, p_file_name ? (const char *)p_file_name : "?");
    app_error_handler(DEAD_BEEF, line_num, p_file_name);
}

void app_error_fault_handler(uint32_t id, uint32_t pc, uint32_t info)
{
    SEGGER_RTT_printf(0, "[TAG] FAULT id=0x%08X pc=0x%08X info=0x%08X\r\n",
                      (unsigned)id, (unsigned)pc, (unsigned)info);
    if (id == NRF_FAULT_ID_SDK_ERROR && info != 0)
    {
        error_info_t *ei = (error_info_t *)info;
        SEGGER_RTT_printf(0, "[TAG] ERR code=0x%08X line=%u file=%s\r\n",
                          (unsigned)ei->err_code, (unsigned)ei->line_num,
                          ei->p_file_name ? (const char *)ei->p_file_name : "?");
    }
    NVIC_SystemReset();
}

static void tag_main_task(void *pvParameters)
{
    (void)pvParameters;

    SEGGER_RTT_printf(0, "[TAG] FiRa 2.0 DL-TDoA Tag start (v%u)\r\n", (unsigned)FIRMWARE_VERSION);

    uwb_config_init_no_sleep();
    SEGGER_RTT_printf(0, "[TAG] uwb_config_init ok\r\n");

    led_init();
#if DLTDOA_LED_ENABLE
    LED1_ON(); LED2_ON();
    vTaskDelay(pdMS_TO_TICKS(150));
    LED1_OFF(); LED2_OFF();
#endif

    advertising_init();
    SEGGER_RTT_printf(0, "[TAG] ble init ok\r\n");

    get_mac_id_from_chip(ID_MAC_FRAME);

    wdt_init();
    tag_hw_ui_init();
    vTaskDelay(pdMS_TO_TICKS(50));

    dltdoa_rx_init();
    SEGGER_RTT_printf(0, "[TAG] entering DL-TDoA RX loop\r\n");

    for (;;)
    {
        dltdoa_rx_step();
    }
}

int main(void)
{
    handle_cpu_protect();
    handle_fpu_irq();

    ret_code_t ret = nrf_drv_clock_init();
    if ((ret != NRF_SUCCESS) && (ret != NRF_ERROR_MODULE_ALREADY_INITIALIZED))
    {
        error_handler(1, _ERR);
    }

    nrfx_clock_lfclk_start();
    while (!nrfx_clock_lfclk_is_running())
        ;

    nrfx_nvmc_icache_enable();

    /* Park unused VOTA_ECARD PCB GPIOs (UART/CHG_STAT/Buzzer) in disconnected 0 uA state.
     * P0.11 (BUTTON) and P0.22 (CHG_5V_DET) are managed by tag_hw_ui via 0 uA PORT sense. */
    static const uint8_t s_unused_pins[] = {
        3U,  /* P0.03 CHG_STAT */
        4U,  /* P0.04 EN_UART */
        12U, /* P0.12 BUZZER */
        14U, /* P0.14 UART_TX */
        21U  /* P0.21 UART_RX */
    };
    for (uint32_t i = 0U; i < (sizeof(s_unused_pins) / sizeof(s_unused_pins[0])); i++)
    {
        nrf_gpio_cfg_default(s_unused_pins[i]);
    }

    uint32_t rr = NRF_POWER->RESETREAS;
    NRF_POWER->RESETREAS = 0xFFFFFFFFU;
    SEGGER_RTT_printf(0, "[TAG] main boot RR=0x%08X\r\n", (unsigned)rr);

    ble_stack_init();
    nrf_sdh_freertos_init(NULL, NULL);

    BaseType_t ok = xTaskCreate(tag_main_task, "TAG", 1536, NULL, 1, &s_vota_main_task_handle);
    SEGGER_RTT_printf(0, "[TAG] xTaskCreate=%d\r\n", (int)ok);

    qos_start();

    for (;;)
    {
        APP_ERROR_HANDLER(NRF_ERROR_FORBIDDEN);
    }
}
