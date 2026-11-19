#include "define_TRILE.h" 

#include "uart.h"

/*
======================================================
================== GLOBAL VARIABLES ==================
======================================================
*/
char uart_tx_buf[UART_TX_BUF_SIZE];
char uart_rx_buf[UART_RX_BUF_SIZE];

uint16_t uart_rx_index     = 0;

#if (DEVICE == ONTRAK_SIGNAL_RX)

    uint32_t id_tag_os[NUM_ID_BUFF] = {0};

#elif (DEVICE == VOTA_ECARD)

    static uint32_t interval_uart_led = 0;

#endif

#if (DEVICE == ONTRAK_SIGNAL_RX)

    static void add_id_to_filter(uint32_t new_id)
    {
        // Step 1: Check if the ID already exists in the array (prevent duplicates)
        for (int i = 0; i < NUM_ID_BUFF; i++)
        {
            if (id_tag_os[i] == new_id) return; // Ignore if already present
        }

        // Step 2: Find the first available empty slot (value 0) to store the new ID
        for (int i = 0; i < NUM_ID_BUFF; i++)
        {
            if (id_tag_os[i] == 0)
            {
                id_tag_os[i] = new_id;
                return;
            }
        }
        // Note: If the array is full (no element is 0), the new ID will be discarded.
        // Consider adding a warning log here if the array overflows.
    }

    // Handle Broadcast or ID Filtering logic
    bool is_valid_tag_id(uint32_t incoming_tag_id)
    {
        bool is_array_empty = true; // Assume the array is completely empty (all 0s)

        for (int i = 0; i < NUM_ID_BUFF; i++)
        {
            if (id_tag_os[i] != 0)
            {
                is_array_empty = false; // At least one ID has been configured

                if (id_tag_os[i] == incoming_tag_id)
                {
                    if(DBG.OS)
                    {
                        printf_TRILE(">>> [UWB_BUFF]: ");
                        for (int j = 0; j < NUM_ID_BUFF; j++)
                        {
                            if (id_tag_os[j] != 0)
                            {
                                if (id_tag_os[j] == incoming_tag_id)
                                {
                                    printf_TRILE("{%u} ", id_tag_os[j]);
                                }
                                else
                                {
                                    printf_TRILE("%u ", id_tag_os[j]);
                                }
                            }
                        }

                        printf_TRILE("\n");
                    }

                    return true; // ID matches an entry in the array -> Accept
                }
            }
        }

        // Outcome:
        // - If is_array_empty == true (all 0s) -> return true (Broadcast mode, accept all)
        // - If is_array_empty == false (IDs configured but no match found) -> return false (Reject)
        return is_array_empty;
    }

#endif

/*
======================================================
========== DATA TRANSMISSION & PROCESSING ============
======================================================
*/

/**
 * @brief Sends a null-terminated string using app_uart.
 * @details Ideal for sending logs, text commands, or human-readable diagnostics.
 * @param[in] s Pointer to the null-terminated string.
 */
void uart_send_str(const char *s) {
    while (*s) 
    {
        while (app_uart_put((uint8_t)*s) != NRF_SUCCESS) 
        { 
          /* Wait if FIFO is full */
        }
        s++;
    }
}

#if (DEVICE == ONTRAK_SIGNAL_RX)

    /**
     * @brief Sends a raw binary buffer over UART based on the specified length.
     * @details Ideal for structural forward, streaming raw sensor data or packet payloads.
     * @param[in] p_data Pointer to the data buffer.
     * @param[in] len    Number of bytes to transmit.
     */
    void uart_send_buf(const uint8_t *p_data, uint32_t len)
    {
        //while (app_uart_put('*') != NRF_SUCCESS) { /* Wait if FIFO full */ }

        app_uart_put('*');

        for (uint32_t i = 0; i < len; i++)
        {
            // Block and retry until the byte is successfully placed in the UART TX FIFO
            while (app_uart_put(p_data[i]) != NRF_SUCCESS)
            {
                /* Wait/Retry if FIFO is full */
            }
        }

        app_uart_put('#');

        //while (app_uart_put('#') != NRF_SUCCESS) { /* Wait if FIFO full */ }
    }

#elif (DEVICE == VOTA_ECARD)

    static void handle_tx_uart()
    {
        if(!flag.uart.start)
        {
            return;
        }

        if(flag.uart.init)
        { 
            memset(uart_tx_buf, 0, sizeof uart_tx_buf);
            snprintf(uart_tx_buf, sizeof "Init:OK\n", "Init:OK\n");
            uart_send_str(uart_tx_buf);

            flag.uart.init = false;
        }

        if(flag.uart.led)
        {
            if (interval_uart_led == 0)
            {
                memset(uart_tx_buf, 0, sizeof uart_tx_buf);
                snprintf(uart_tx_buf, sizeof "Led:OK\n", "Led:OK\n");
                uart_send_str(uart_tx_buf);
            }

            LED1_ON();
            LED2_ON();

            while (interval_uart_led < 8000)
            {
                interval_uart_led++;
                nrf_delay_ms(1);
            }

            LED1_OFF();
            LED2_OFF();

            flag.uart.led = false; 
        }

        if(flag.uart.motion)
        {
          if(flag.motion == 0)
          {
              memset(uart_tx_buf, 0, sizeof uart_tx_buf);
              snprintf(uart_tx_buf, sizeof "Motion:OK\n", "Motion:OK\n");
              uart_send_str(uart_tx_buf);
          }

          flag.uart.motion = false;
        }

        if(flag.uart.charge)
        {
            if(flag.charge != 0)
            {
                memset(uart_tx_buf, 0, sizeof uart_tx_buf);
                snprintf(uart_tx_buf, sizeof "Charge:OK\n", "Charge:OK\n");
                uart_send_str(uart_tx_buf);
            }

            flag.uart.charge = false;
        }

        if(flag.uart.id)
        {
            memset(uart_tx_buf, 0, sizeof uart_tx_buf);
            snprintf(uart_tx_buf, sizeof uart_tx_buf, "{\"Serial_ID\":\"%ld\"}\n", tx_tag.Src);
            uart_send_str(uart_tx_buf);

            flag.uart.id = false;
        }

        if (flag.uart.mac)
        {
            memset(uart_tx_buf, 0, sizeof(uart_tx_buf));

            snprintf(uart_tx_buf, sizeof(uart_tx_buf), 
                     "{\"Mac_ID\":\"%02X%02X%02X%02X%02X\"}\n",
                     ID_MAC_FRAME[0], ID_MAC_FRAME[1], ID_MAC_FRAME[2],
                     ID_MAC_FRAME[3], ID_MAC_FRAME[4]);

            uart_send_str(uart_tx_buf);

            flag.uart.mac = false;
        }

        if(flag.uart.v_bat)
        {
            memset(uart_tx_buf, 0, sizeof uart_tx_buf);
            snprintf(uart_tx_buf, sizeof uart_tx_buf, "{\"V_Pin\":\"%.1f\"}\n", m_batt.v_batt);
            uart_send_str(uart_tx_buf);

            flag.uart.v_bat = false;
        }
    }

#endif

/**
 * @brief Processes incoming command strings received via UART.
 * @details Parses specific JSON format payloads (e.g., RSSI, DIST, ID configuration).
 * @param[in] s Pointer to the raw received character string.
 */
static void handle_rx_uart(char *s)
{ 
    #if (DEVICE == ONTRAK_SIGNAL_RX)

        if (strcmp(s, "{\"CMD\":\"RSSI\"}") == 0) 
        {
            STATE = STATE_RX;
        }

        if (strcmp(s, "{\"CMD\":\"DIST\"}") == 0) 
        {
            STATE = STATE_TWR_INI;
        }

        if (strncmp(s, "{\"ID\":", 6) == 0)
        {
            uint32_t id_update = 0;

            if (sscanf(s, "{\"ID\":%u}", &id_update) == 1)
            {
                if (id_update == 0)
                {
                    // Command to clear the buffer: Reset all elements to 0
                    // This will revert the system back to Broadcast mode
                    memset(id_tag_os, 0, sizeof(id_tag_os));
                }
                else
                {
                    // Automatically insert the parsed ID into the filter array
                    add_id_to_filter(id_update);
                }
            }
        }

    #elif (DEVICE == VOTA_ECARD)

        if (strcmp(s, "Init:?") == 0) 
        {
          flag.uart.init = true;
        }
        if (strcmp(s, "SOS:?") == 0) 
        {
          flag.uart.sos = true;
        }
        if (strcmp(s, "Led:?") == 0) 
        {
          flag.uart.led = true;
          interval_uart_led = 0;
        }
        if (strcmp(s, "Motion:?") == 0) 
        {
          flag.uart.motion = true;
        }
        if (strcmp(s, "Charge:?") == 0) 
        {
          flag.uart.charge = true;
        }
        if (strcmp(s, "Serial_ID:?") == 0) 
        {
          flag.uart.id = true;
        }
        else if (strncmp(s, "Serial_ID:", 10) == 0) 
        {
          tx_tag.Src = (uint32_t)strtoul(&s[10], NULL, 10);
          
          flag.flash.update = true;                                                      
          
          printf("\n>>> [UART_RX]: SET_NEW_ID: %lu\n", tx_tag.Src);
          
        }
        if (strcmp(s, "Mac_ID:?") == 0) 
        {
          flag.uart.mac = true;
        }
        if (strcmp(s, "V_Pin:?") == 0) 
        {
          flag.uart.v_bat = true;
        }

    #endif
}

/*
======================================================
============ INTERRUPT & EVENT HANDLERS ==============
======================================================
*/

/**
 * @brief App UART event handler callback.
 * @details Processes incoming data byte-by-byte, handles line termination,
 * and manages communication or FIFO overflow errors.
 * @param[in] p_event Pointer to the UART event structure.
 */
void uart_event_handle(app_uart_evt_t * p_event)
{
    uint8_t c;
    switch (p_event->evt_type)
    {
        case APP_UART_DATA:
            if (app_uart_get(&c) == NRF_SUCCESS)   
            {
                uart_rx_buf[uart_rx_index++] = c;

                // Check for line termination or buffer boundary safety
                if (c == '\n' || uart_rx_index >= UART_RX_BUF_SIZE - 1)
                {
                    // Strip trailing carriage returns and line feeds
                    while (uart_rx_index > 0 &&
                           (uart_rx_buf[uart_rx_index - 1] == '\r' ||
                            uart_rx_buf[uart_rx_index - 1] == '\n'))
                    {
                        uart_rx_index--;
                    }

                    // Null-terminate the string safely
                    uart_rx_buf[uart_rx_index] = '\0'; 
        
                    printf("\n>>> [UART_RX]: %s\n", uart_rx_buf);
                    handle_rx_uart(uart_rx_buf);
                    
                    // Flush the buffer and reset the index for the next packet
                    memset(uart_rx_buf, 0, sizeof uart_rx_buf);
                    uart_rx_index = 0;
                }
            } 
            break;

        case APP_UART_COMMUNICATION_ERROR:
            // printf_TRILE("\n>>> APP_UART_COMMUNICATION_ERROR <<<\n");
            app_uart_flush();
            break;

        case APP_UART_FIFO_ERROR:
            // printf_TRILE("\n>>> APP_UART_FIFO_ERROR <<<\n");
            app_uart_flush();
            break;

        default:
            break;
    }
}

/*
======================================================
================ DRIVER INITIALIZATION ===============
======================================================
*/

/**
 * @brief Initializes the UART peripheral with FIFO and specified configurations.
 * @return NRF_SUCCESS on successful initialization, or an error code.
 */
ret_code_t uart_init(void)
{
    if(!flag.uart.start)
    {
        ret_code_t err;
        nrf_gpio_cfg_input(UART_RX_PIN, NRF_GPIO_PIN_PULLUP);
        nrf_gpio_cfg_input(UART_TX_PIN, NRF_GPIO_PIN_PULLUP);

        const app_uart_comm_params_t params = {
          .rx_pin_no    = UART_RX_PIN,      // 21 (P0.21)
          .tx_pin_no    = UART_TX_PIN,      // 14 (P0.14)
          .rts_pin_no   = NRF_UART_PSEL_DISCONNECTED,
          .cts_pin_no   = NRF_UART_PSEL_DISCONNECTED,
          .flow_control = APP_UART_FLOW_CONTROL_DISABLED,
          .use_parity   = false,
          .baud_rate    = NRF_UART_BAUDRATE_115200,
        }; 

        APP_UART_FIFO_INIT(&params, UART_RX_BUF_SIZE, UART_TX_BUF_SIZE,
                           uart_event_handle, APP_IRQ_PRIORITY_LOWEST, err);

        if (err != NRF_SUCCESS) {
          printf_TRILE("\n>>> [UART]: COMMUNICATION_ERROR <<<\n");
          return err;
        }

        flag.uart.start = true;
        printf_TRILE("\n>>> [UART]: INIT SUCCESSFULL <<<\n");
        return err;
    }

    return NRF_SUCCESS;
}

/**
 * @brief De-initializes the UART peripheral and releases FIFO buffers.
 * @details Disables UART interrupts, flushes configurations, and releases GPIO pins.
 * @return NRF_SUCCESS on successful de-initialization, or an error code.
 */
ret_code_t uart_deinit(void)
{
    if(flag.uart.start)
    {
        ret_code_t err;

        // Call the Nordic SDK function to close and release UART resources
        err = app_uart_close();

        if (err != NRF_SUCCESS)
        {
            printf_TRILE("\n>>> [UART]: DEINIT ERROR = %lu <<<\n", (unsigned long)err);
            return err;
        }

        flag.uart.start = false;
        printf_TRILE("\n>>> [UART]: DEINIT SUCCESSFUL <<<\n");
        return err;
    }

    return NRF_SUCCESS;
}

#if (DEVICE == VOTA_ECARD)

    void uart_handle_check()
    {
        if(nrf_gpio_pin_read(EN_UART) == 0)
        {
            uart_init();
            handle_tx_uart();
        }
        else if(nrf_gpio_pin_read(EN_UART) == 1)
        {
            uart_deinit();
        }
    }

#endif