#include "uwb_config.h"
#include "state_machine.h"
#include "FreeRTOS.h"
#include "task.h"

/* Legacy VOTA SS-TWR Responder (WAVE / VEWA) for backward compatibility with old Base/ONTRAK system. */
static uint8_t rx_poll_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'W', 'A', 'V', 'E', 0xE0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0 };
static uint8_t tx_resp_msg[] = { 0x41, 0x88, 0, 0xCA, 0xDE, 'V', 'E', 'W', 'A', 0xE1, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0 };

#define RX_POLL_SIZE 22
#define TX_RESP_SIZE 32

/* Frame sequence number, incremented after each transmission. */
static uint8_t frame_seq_nb = 0;

/* Hold copy of status register state here for reference so that it can be examined at a debug breakpoint. */
static uint32_t status_reg = 0;

/* Timestamps of frames transmission/reception. */
static uint64_t poll_rx_ts;
static uint64_t resp_tx_ts;

static uint8_t rx_buffer[RX_POLL_SIZE];

static bool is_valid_frame_twr(uint8_t *p_rx_buf, uint8_t *p_target_id, uint8_t *p_target_mac)
{
    if (p_rx_buf == NULL || p_target_id == NULL || p_target_mac == NULL)
    {
        return false;
    }

    bool match_id  = (memcmp(&p_rx_buf[RX_POLL_SIZE - 7], p_target_id, 5) == 0);
    bool match_mac = (memcmp(&p_rx_buf[RX_POLL_SIZE - 7], p_target_mac, 5) == 0);

    bool is_id_match = match_id || match_mac;

    /* As the sequence number field of the frame is not relevant, it is cleared to simplify the validation of the frame. */
    p_rx_buf[ALL_MSG_SN_IDX]    = 0;
    rx_poll_msg[ALL_MSG_SN_IDX] = 0;

    printf_TRILE("\n[TWR ID CHECK]");

    printf_TRILE("\nTARGET ID (EXPECTED): ");
    for (int i = 0; i < 5; i++) {
        printf_TRILE("%02X ", p_target_id[i]);
    }

    printf_TRILE("\nTARGET MAC(EXPECTED): ");
    for (int i = 0; i < 5; i++) {
        printf_TRILE("%02X ", p_target_mac[i]);
    }

    printf_TRILE("\nRCV ID    (ACTUAL):   ");
    for (int i = RX_POLL_SIZE - 7; i < RX_POLL_SIZE - 2; i++) {
        printf_TRILE("%02X ", p_rx_buf[i]);
    }
    printf_TRILE("\nRESULT: %s\n\n", is_id_match ? "MATCHED" : "MISMATCH");

    return is_id_match;
}

void handle_TwrState(void)
{
    if (!vota_uwb_ensure_awake())
    {
        printf_TRILE(">>> [TWR]: DW_IC WAKE_UP FAIL\n");
        return;
    }

    if (dwt_checkidlerc())
    {
        dwt_restoreconfig(1);
        dwt_configuretxrf((UWB_CONFIG_T.chan == 5) ? &txconfig_options : &txconfig_options_ch9);
    }

    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS)
    {
        return;
    }

    /* Poll for reception of a frame or error/timeout. */
    while (!((status_reg = dwt_readsysstatuslo()) & (DWT_INT_RXFCG_BIT_MASK | DWT_INT_RXFTO_BIT_MASK | SYS_STATUS_ALL_RX_ERR)))
    {
        wdt_loop_feed();
        if (STATE != STATE_TWR)
        {
            dwt_forcetrxoff();
            return;
        }
        taskYIELD();
    }

    if (status_reg & DWT_INT_RXFCG_BIT_MASK)
    {
        uint16_t frame_len;

        /* Clear good RX frame event in the DW IC status register. */
        dwt_writesysstatuslo(DWT_INT_RXFCG_BIT_MASK);

        /* A frame has been received, read it into the local buffer. */
        frame_len = dwt_getframelength(0);

        if (frame_len <= sizeof(rx_buffer))
        {
            dwt_readrxdata(rx_buffer, frame_len, 0);

            /* Check that the frame is a poll sent by legacy SS-TWR initiator. */
            if (is_valid_frame_twr(rx_buffer, ID_TAG_FRAME, ID_MAC_FRAME))
            {
                uint32_t resp_tx_time;
                int ret;

                /* Retrieve poll reception timestamp. */
                poll_rx_ts = get_rx_timestamp_u64();

                /* Compute response message transmission time. */
                resp_tx_time = (uint32_t)((poll_rx_ts + ((uint64_t)POLL_RX_TO_RESP_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8);
                dwt_setdelayedtrxtime(resp_tx_time);

                /* Response TX timestamp is the transmission time we programmed plus the antenna delay. */
                resp_tx_ts = (((uint64_t)(resp_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

                /* Write all timestamps in the response message. */
                resp_msg_set_ts(&tx_resp_msg[RESP_MSG_POLL_RX_TS_IDX], poll_rx_ts);
                resp_msg_set_ts(&tx_resp_msg[RESP_MSG_RESP_TX_TS_IDX], resp_tx_ts);

                memcpy(&tx_resp_msg[18], &rx_buffer[15], 5);
                memcpy(&tx_resp_msg[23], &rx_buffer[10], 5);

                /* Write and send the response message. */
                tx_resp_msg[ALL_MSG_SN_IDX] = frame_seq_nb;

                dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
                dwt_writetxdata(sizeof(tx_resp_msg), tx_resp_msg, 0); /* Zero offset in TX buffer. */
                dwt_writetxfctrl(sizeof(tx_resp_msg), 0, 1);          /* Zero offset in TX buffer, ranging. */
                ret = dwt_starttx(DWT_START_TX_DELAYED);

                if (ret == DWT_SUCCESS)
                {
                    time_out_twr = 0;

                    printf_TRILE(">>> [TWR] TX_RESP_MSG:");
                    for (int j = 0; j < (int)sizeof(tx_resp_msg); j++) {
                        printf_TRILE("%02X ", tx_resp_msg[j]);
                    }
                    printf_TRILE("\n");

                    /* Poll DW IC until TX frame sent event set. */
                    uint32_t tx_wait = 100000;
                    while (!(dwt_readsysstatuslo() & DWT_INT_TXFRS_BIT_MASK) && (tx_wait-- > 0))
                    {
                        wdt_loop_feed();
                        if (STATE != STATE_TWR)
                        {
                            dwt_forcetrxoff();
                            return;
                        }
                    }

                    /* Clear TXFRS event. */
                    dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);

                    /* Increment frame sequence number after transmission. */
                    frame_seq_nb++;
                }
                else
                {
                    printf_TRILE(">>> [TWR] TX_RESP_MSG: ERROR\n");
                }
            }
        }
    }
    else
    {
        /* Clear RX error/timeout events in the DW IC status register. */
        dwt_writesysstatuslo(DWT_INT_RXFTO_BIT_MASK | SYS_STATUS_ALL_RX_ERR);
    }
}

#define TIME_OUT_TWR 3000
volatile uint16_t time_out_twr = 0;

void handle_TwrState_Timer(void)
{
    time_out_twr += TIMER_INT.REF;

    printf_TRILE("\n>>>[TWR]: TIMEOUT: %d\n", time_out_twr);

#if (DEVICE == ONTRAK_SIGNAL_RX)

    if (time_out_twr >= TIME_OUT_TWR)
    {
        time_out_twr = 0;
        STATE = STATE_TX;
    }

#elif (DEVICE == VOTA_ECARD)

    if (time_out_twr >= TIME_OUT_TWR)
    {
        time_out_twr = 0;
        STATE = STATE_DEFAULT;
    }

    handle_button_airplan(TIMER_INT.REF);

    if (REF_STATE != STATE_AIRPLAN)
    {
        charge_timer_task();
    }

#endif
}
