#include "sys_RTT.h"

rtt_test_flags_t flag_rtt = {0};

static char rtt_rx_buf[RTT_RX_BUFFER_SIZE];
static uint8_t rtt_rx_idx = 0;
static uint32_t interval_uart_led = 0;

static void handle_tx_rtt(void)
{
    if (flag_rtt.init)
    { 
        printf("Init:OK\n");
        flag_rtt.init = false;
    }

    if (flag_rtt.led)
    {
        if (interval_uart_led == 0)
        {
            printf("Led:OK\n");
        }

        LED1_ON();
        LED2_ON();

        while (interval_uart_led < 2000)
        {
            interval_uart_led++;
            nrf_delay_ms(1);
        }

        LED1_OFF();
        LED2_OFF();

        flag_rtt.led = false; 
        
    }

    if (flag_rtt.motion)
    {
        if (flag.motion == 0)
        {
            printf("Motion:OK\n");
        }

        flag_rtt.motion = false;
    }

    if (flag_rtt.charge)
    {
        if (flag.charge == 1 || flag.charge == 2)
        {
            printf("Charge:OK\n");
        }
        flag_rtt.charge = false;
    }

    if (flag_rtt.id)
    {
        printf("{\"Serial_ID\":\"%ld\"}\n", tx_tag.Src);
        flag_rtt.id = false;
    }

    if (flag_rtt.mac)
    {
        printf("{\"Mac_ID\":\"");
        for (int i = 0; i < 5; i++) 
        {
            printf("%02X", ID_MAC_FRAME[i]);
        }
        printf("\"}\n");
        
        flag_rtt.mac = false;
    }

    #if (DEVICE == VOTA_ECARD)

        if (flag_rtt.v_bat)
        {
            printf("{\"V_Pin\":\"%.1f\"}\n", m_batt.v_batt);
            flag_rtt.v_bat = false;
        }

    #endif
}

static void handle_rx_rtt(const char *s)
{ 
    if (strcmp(s, "Init:?") == 0) 
    {
        flag_rtt.init = true;
    }
    else if (strcmp(s, "Led:?") == 0) 
    {
        flag_rtt.led = true;
        interval_uart_led = 0; 
    }
    else if (strcmp(s, "Motion:?") == 0) 
    {
        flag_rtt.motion = true;
    }
    else if (strcmp(s, "Charge:?") == 0) 
    {
        flag_rtt.charge = true;
    }
    else if (strcmp(s, "Serial_ID:?") == 0) 
    {
        flag_rtt.id = true;
    }
    else if (strcmp(s, "Mac_ID:?") == 0) 
    {
        flag_rtt.mac = true;
    }
    else if (strcmp(s, "V_Pin:?") == 0) 
    {
        flag_rtt.v_bat = true;
    }

    if (flag_rtt.init || flag_rtt.led 
        || flag_rtt.motion || flag_rtt.charge 
        || flag_rtt.id || flag_rtt.v_bat || flag_rtt.mac) 
    {        
        handle_tx_rtt();
    }
}

static bool SEGGER_Handle_Setting(const char *p_buf)
{
    if (strcmp(p_buf, "CHARGE_TX:ON") == 0) 
    {
        FLASH_T.SETTING.CHARGE_TX = true;
        flag.flash.update = true;
        printf("\n\n>>> [RTT]: CHARGE_TX: ENABLED\n");
        return true;
    } 
    else if (strcmp(p_buf, "CHARGE_TX:OFF") == 0) 
    {
        FLASH_T.SETTING.CHARGE_TX = false;
        flag.flash.update = true;
        printf("\n\n>>> [RTT]: CHARGE_TX: DISABLED\n");
        return true;
    }
    else if (strncmp(p_buf, "ID:", 3) == 0) 
    {
        tx_tag.Src = (uint32_t)strtoul(&p_buf[3], NULL, 0);
        flag.flash.update = true;                                                                           
        printf("\n\n>>> [RTT]: SET_NEW_ID: %lu\n", tx_tag.Src);
        return true;
    }
    else if (strncmp(p_buf, "STATE:", 6) == 0) 
    {
        uint8_t state = (uint8_t)strtoul(&p_buf[6], NULL, 0);   
                                                                                   
        if (state < BCN_STATE_COUNT)
        {
            STATE = state;
            printf("\n\n>>> [RTT]: STATE_UPDATE: %ls\n", state_beacon_name[state]);
        }
        else
        {
            printf("\n\n>>> [RTT]: STATE_UPDATE: FAIL\n");   
        }      
        return true;
    }

    return false; 
}

static bool SEGGER_Handle_Debug(const char *p_buf)
{
    if (strcmp(p_buf, "d_config_uwb") == 0)
    {
        if (!DBG.CONFIG_UWB)
        {
            DBG.SYSTEM = true;
            DBG.CONFIG_UWB = true;
            printf("\n\n>>> [RTT]: DEBUG_CONFIG_UWB:ON\n");
        }
        else
        {
            printf("\n\n>>> [RTT]: DEBUG_CONFIG_UWB:OFF\n");
            DBG.CONFIG_UWB = false;
        }                        
        return true;
    }
    else if (strcmp(p_buf, "d_config_timer") == 0)
    {
        if (!DBG.CONFIG_TIMER)
        {
            DBG.SYSTEM = true;
            DBG.CONFIG_TIMER = true;
            printf("\n\n>>> [RTT]: DEBUG_CONFIG_TIMER:ON\n");
        }
        else
        {
            printf("\n\n>>> [RTT]: DEBUG_CONFIG_TIMER:OFF\n");
            DBG.CONFIG_TIMER = false;
        }                        
        return true;
    }

    #if (DEVICE == ONTRAK_SIGNAL_RX)

        else if (strcmp(p_buf, "d_os") == 0)
        {
            if (!DBG.OS)
            {
                DBG.SYSTEM = true;
                DBG.OS = true;
                printf("\n\n>>> [RTT]: DEBUG_ONTRAK_SIGNAL:ON\n");
            }
            else
            {
                printf("\n\n>>> [RTT]: DEBUG_ONTRAK_SIGNAL:OFF\n");
                DBG.OS = false;
            }                        
            return true;
        }

    #elif (DEVICE == VOTA_ECARD)

        // HELLO

    #endif

    else if (strcmp(p_buf, "d") == 0 || strcmp(p_buf, "D") == 0) 
    {
        if (!DBG.SYSTEM)
        {
            DBG.SYSTEM = true;
            printf("\n\n>>> [RTT]: DEBUG_SYSTEM:ON\n");
        }
        else
        {
            printf("\n\n>>> [RTT]: DEBUG_SYSTEM:OFF\n");
            DBG.SYSTEM = false;
        }
        return true;
    }
    else if (strcmp(p_buf, "r") == 0 || strcmp(p_buf, "R") == 0) 
    {
        sd_nvic_SystemReset();
        return true;
    }

    return false; 
}

void SEGGER_RTT_RX(void) 
{
    char c;
    
    while (SEGGER_RTT_Read(0, &c, 1) == 1) 
    {
        if (c == '\n' || c == '\r' || rtt_rx_idx >= (RTT_RX_BUFFER_SIZE - 1)) 
        {
            rtt_rx_buf[rtt_rx_idx] = '\0';
            
            if (rtt_rx_idx > 0) 
            {
                if (!SEGGER_Handle_Setting(rtt_rx_buf))
                {
                    if (!SEGGER_Handle_Debug(rtt_rx_buf))
                    {
                        handle_rx_rtt(rtt_rx_buf);
                    }
                }
            }
            
            rtt_rx_idx = 0;
        } 
        else 
        {
            rtt_rx_buf[rtt_rx_idx++] = c;
        }
    }
}