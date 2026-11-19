#include "uwb_config.h"
#include "state_machine.h"
#include "FreeRTOS.h"
#include "task.h"

extern void vota_fira_twr_enter(void);
extern void vota_fira_twr_exit(void);
extern bool vota_is_fira_twr_active(void);

volatile uint16_t time_out_twr = 0;

void handle_TwrState(void)
{
    if (!vota_is_fira_twr_active())
    {
        vota_fira_twr_enter();
    }
    vTaskDelay(pdMS_TO_TICKS(10));
}

void handle_TwrState_Timer(void)
{
#if VOTA_TEST_ALWAYS_TWR
    time_out_twr = 0;
#else
    time_out_twr += 100;
    if (time_out_twr >= 3000)
    {
        time_out_twr = 0;
        vota_fira_twr_exit();
        STATE = STATE_DEFAULT;
    }
#endif
}
