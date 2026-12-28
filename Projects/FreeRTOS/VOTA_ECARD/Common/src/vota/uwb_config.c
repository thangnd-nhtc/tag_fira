#include "uwb_config.h"

extern void vota_uwb_raw_init(void);
extern void vota_uwb_wakeup_pin(void);

/* Initial DW3000/QM33 RF config before dltdoa_rx_init() applies FiRa 2.0 STS RX config */
static dwt_config_t s_init_uwb_cfg = {
    9,                  /* Channel 9 */
    DWT_PLEN_64,        /* Preamble length */
    DWT_PAC8,           /* PAC size */
    10,                 /* TX preamble code */
    10,                 /* RX preamble code */
    DWT_SFD_DW_8,       /* SFD type */
    DWT_BR_6M8,         /* Data rate 6.8 Mbps */
    DWT_PHRMODE_STD,    /* Standard PHR */
    DWT_PHRRATE_STD,    /* Standard PHR rate */
    (65 + 8 - 8),       /* SFD timeout */
    DWT_STS_MODE_OFF,   /* STS off during bring-up */
    DWT_STS_LEN_64,     /* STS length */
    DWT_PDOA_M0         /* PDOA off */
};

void uwb_config_init_no_sleep(void)
{
    port_set_dw_ic_spi_fastrate();
    reset_DWIC();
    nrf_delay_ms(2);

    vota_uwb_raw_init();

    bool dw_ready = false;
    for (int retry = 0; retry < 6; retry++)
    {
        if (dwt_checkidlerc() || vota_uwb_ensure_awake())
        {
            dw_ready = true;
            break;
        }
        vota_printf(">>> [DW_IC] WAKEUP ERROR (%d) <<<\n", retry + 1);
        if (retry == 2)
        {
            reset_DWIC();
        }
        else
        {
            vota_uwb_wakeup_pin();
        }
        nrf_delay_ms(5);
    }
    if (!dw_ready)
    {
        vota_printf(">>> [DW_IC] WAKEUP ABORT <<<\n");
        return;
    }

    vota_printf(">>> [DW_IC] WAKEUP SUCCESSFUL <<<\n");

    VOTA_CHECK_ERROR(dwt_initialise(DWT_DW_INIT), "[DW_IC] INIT", DEBUG_ON, NEWLINE);
    VOTA_CHECK_ERROR(dwt_configure(&s_init_uwb_cfg), "[DW_IC] CONFIG", 1, 0);

    dwt_configuretxrf(&txconfig_options_ch9);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE);

    /* Disable all QM33 IRQ masks & clear status so IRQ pin is 0V low before sleep */
    dwt_setinterrupt(0xFFFFFFFFUL, 0xFFFFFFFFUL, DWT_DISABLE_INT);
    dwt_writesysstatuslo(0xFFFFFFFFUL);
    dwt_writesysstatushi(0xFFFFFFFFUL);

    /* Wake ONLY via P0.29 WAKEUP pin (no DWT_WAKE_CSN so SPI pin parking never wakes QM33) */
    dwt_configuresleep(DWT_CONFIG | DWT_LOADDGC | DWT_PGFCAL,
                       DWT_PRES_SLEEP | DWT_WAKE_WUP | DWT_SLP_EN);
}
