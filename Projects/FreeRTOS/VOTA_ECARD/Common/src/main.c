#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "nrf_drv_clock.h"
#include "nrfx_nvmc.h"
#include "nrf_sdh.h"
#include "nrf_sdh_ble.h"
#include "nrf_sdh_freertos.h"
#include "HAL_error.h"
#include "HAL_cpu.h"
#include "persistent_time.h"
#include "qos.h"
#include "SEGGER_RTT.h"

#include "vota/tag_config.h"
#include "vota/sys_flags.h"
#include "vota/sys_debug.h"
#include "vota/sys_RTT.h"
#include "vota/flash_types.h"
#include "vota/flash_storage.h"
#include "vota/uwb_config.h"
#include "vota/uwb_frame.h"
#include "vota/ble_stack.h"
#include "vota/button_led.h"
#include "vota/charge_state.h"
#include "vota/lis2de12_lib.h"
#include "vota/battery.h"
#include "vota/uart.h"
#include "vota/wdt_timer.h"
#include "vota/state_machine.h"
#include "vota/timer_millis.h"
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

    tx_tag.Data.TAG.Custom.ETAG.Low_MAC = id_low;
    tx_tag.Data.TAG.Custom.ETAG.Hi_MAC  = id_high;

    p_uwb_id[0] = (uint8_t)(id_low & 0xFF);
    p_uwb_id[1] = (uint8_t)((id_low >> 8) & 0xFF);
    p_uwb_id[2] = (uint8_t)((id_low >> 16) & 0xFF);
    p_uwb_id[3] = (uint8_t)((id_low >> 24) & 0xFF);
    p_uwb_id[4] = (uint8_t)(id_high & 0xFF);
}

void assert_nrf_callback(uint16_t line_num, const uint8_t *p_file_name)
{
    SEGGER_RTT_printf(0, "[VOTA] assert_nrf line=%u file=%s\r\n", line_num, p_file_name ? (const char *)p_file_name : "?");
    app_error_handler(DEAD_BEEF, line_num, p_file_name);
}

void app_error_fault_handler(uint32_t id, uint32_t pc, uint32_t info)
{
    SEGGER_RTT_printf(0, "[VOTA] FAULT id=0x%08X pc=0x%08X info=0x%08X\r\n", (unsigned)id, (unsigned)pc, (unsigned)info);
    if (id == NRF_FAULT_ID_SDK_ERROR && info != 0)
    {
        error_info_t *ei = (error_info_t *)info;
        SEGGER_RTT_printf(0, "[VOTA] ERR code=0x%08X line=%u file=%s\r\n",
                          (unsigned)ei->err_code, (unsigned)ei->line_num,
                          ei->p_file_name ? (const char *)ei->p_file_name : "?");
    }
    NVIC_SystemReset();
}

static void vota_main_task(void *pvParameters)
{
    (void)pvParameters;

    SEGGER_RTT_printf(0, "[VOTA] task start\r\n");

    tx_tag.Data.TAG.Custom.ETAG.Version = FIRMWARE_VERSION;

    flash_init();
    SEGGER_RTT_printf(0, "[VOTA] flash_init ok\r\n");

#if VOTA_DLTDOA_RX_TEST
    uwb_config_init_no_sleep();
#else
    uwb_config_init();
#endif
    SEGGER_RTT_printf(0, "[VOTA] uwb_config_init ok\r\n");

    led_init();
    LED1_ON(); LED2_ON();
    vTaskDelay(pdMS_TO_TICKS(150));
    LED1_OFF(); LED2_OFF();

#if !VOTA_DLTDOA_RX_TEST
    button_init();
    charger_pin_init();
    lis2_init();
    batt_saadc_init();

    scan_ble_default_init();
#endif
    advertising_init();
    SEGGER_RTT_printf(0, "[VOTA] ble init ok\r\n");

#if !VOTA_DLTDOA_RX_TEST
    wakeup_timer_init();
#endif

    get_mac_id_from_chip(ID_MAC_FRAME);

    nrf_gpio_cfg_input(EN_UART, NRF_GPIO_PIN_PULLUP);

    wdt_init();
#if VOTA_DLTDOA_RX_TEST
    vTaskDelay(pdMS_TO_TICKS(50));
    SEGGER_RTT_printf(0, "[VOTA] TEST MODE: FiRa 2.0 DL-TDoA RX Listener (Phase 1+2)\r\n");
    dltdoa_rx_init();
#elif VOTA_TEST_ALWAYS_FIRA
    STATE = STATE_FIRA;
    SEGGER_RTT_printf(0, "[VOTA] TEST MODE: ALWAYS STATE_FIRA (FiRa 2.0 RESPF)\r\n");
#endif
    SEGGER_RTT_printf(0, "[VOTA] entering main loop\r\n");

    for (;;)
    {
        uart_handle_check();
        SEGGER_RTT_RX();
#if VOTA_DLTDOA_RX_TEST
        dltdoa_rx_step();
        continue;
#endif
        handle_State_Loop();

        if (STATE != REF_STATE)
        {
            continue;
        }

        uint32_t wait_ms;
        if (REF_STATE == STATE_TWR)
        {
            wait_ms = 1U;
        }
        else if (flag.state.sos || flag.uart.start)
        {
            wait_ms = 5U;
        }
        else if (flag.ble.ack || (REF_STATE == STATE_FIRA && fira_is_ul_tx_due()))
        {
            wait_ms = 20U;
        }
        else if (REF_STATE == STATE_FIRA)
        {
            extern uint32_t fira_get_recommended_wait_ms(void);
            wait_ms = fira_get_recommended_wait_ms();
            if (wait_ms < 4U) wait_ms = 4U;
        }
        else if (REF_STATE == STATE_AIRPLAN || REF_STATE == STATE_ECO)
        {
            wait_ms = 2000U;
        }
        else
        {
            wait_ms = 500U;
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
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
    persistent_time_init(0);

    uint32_t rr = NRF_POWER->RESETREAS;
    NRF_POWER->RESETREAS = 0xFFFFFFFF;
    SEGGER_RTT_printf(0, "[VOTA] main boot RR=0x%08X\r\n", (unsigned)rr);
    ble_stack_init();
    SEGGER_RTT_printf(0, "[VOTA] ble_stack_init ok\r\n");
    nrf_sdh_freertos_init(NULL, NULL);
    SEGGER_RTT_printf(0, "[VOTA] sdh_freertos ok\r\n");

    BaseType_t ok = xTaskCreate(vota_main_task, "VOTA", 1536, NULL, 1, &s_vota_main_task_handle);
    SEGGER_RTT_printf(0, "[VOTA] xTaskCreate=%d\r\n", (int)ok);

    qos_start();

    for (;;)
    {
        APP_ERROR_HANDLER(NRF_ERROR_FORBIDDEN);
    }
}
