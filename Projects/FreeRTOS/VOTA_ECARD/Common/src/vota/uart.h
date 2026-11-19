#ifndef UART_H
#define UART_H

#include "define_TRILE.h"

/*
======================================================
============== INCLUDES & DEPENDENCIES ===============
======================================================
*/
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>

#include "app_uart.h"
#include "nrf_uart.h"
#include "nrf_gpio.h"
#include "nrf_strerror.h"

#include "sys_debug.h"
#include "sys_flags.h"

/*
======================================================
================ HARDWARE DEFINITIONS ================
======================================================
*/

#define EN_UART          4  // P0.4
#define UART_TX_PIN      14 // P0.14
#define UART_RX_PIN      21 // P0.21
#define UART_RTS_PIN     NRF_UART_PSEL_DISCONNECTED
#define UART_CTS_PIN     NRF_UART_PSEL_DISCONNECTED

#define UART_RX_BUF_SIZE 256
#define UART_TX_BUF_SIZE 256

#define NUM_ID_BUFF 10 

/*
======================================================
================== GLOBAL VARIABLES ==================
======================================================
*/
extern char uart_tx_buf[UART_TX_BUF_SIZE];
extern char uart_rx_buf[UART_RX_BUF_SIZE];

extern uint16_t uart_rx_index;

extern uint32_t id_tag_os[NUM_ID_BUFF];

/*
======================================================
================ FUNCTION PROTOTYPES =================
======================================================
*/
ret_code_t uart_init(void);
ret_code_t uart_deinit(void);

void uart_event_handle(app_uart_evt_t *p_event);

void uart_send_str(const char *s);
void uart_send_buf(const uint8_t *p_data, uint32_t len);

bool is_valid_tag_id(uint32_t incoming_tag_id);

void uart_handle_check();

#endif // UART_H