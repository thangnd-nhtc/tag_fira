#include "lis2de12_lib.h"

#include <stddef.h>
#include "nrf_gpio.h"
#include "nrf_delay.h"
#include "nrf_drv_twi.h"
#include "nrfx_gpiote.h"
#include "app_util_platform.h"

extern void vota_main_task_wake(void);

#define I2C_INSTANCE        1
#define PIN_SCL             NRF_GPIO_PIN_MAP(1, 7)  /* P1.07 */
#define PIN_SDA             NRF_GPIO_PIN_MAP(1, 2)  /* P1.02 */
#define ACCEL_EN            NRF_GPIO_PIN_MAP(1, 6)  /* P1.06 */
#define LIS2_INT1_PIN       NRF_GPIO_PIN_MAP(0, 24) /* P0.24 physical LIS2DE12 INT1 */

#define LIS2_ADDR           0x18U
#define WHO_AM_I            0x33U
#define REG_WHO_AM_I        0x0FU
#define CTRL_REG0           0x1EU
#define CTRL_REG1           0x20U
#define CTRL_REG2           0x21U
#define CTRL_REG3           0x22U
#define CTRL_REG4           0x23U
#define CTRL_REG5           0x24U
#define REFERENCE           0x26U
#define REG_OUT_X_L         0x28U
#define REG_INT1_CFG        0x30U
#define REG_INT1_SRC        0x31U
#define REG_INT1_THS        0x32U
#define REG_INT1_DUR        0x33U

#define CTRL_REG0_VAL       0x90U /* SDO_PU_DISC=1: disconnect internal SA0 pull-up (saves ~150 uA on SA0=GND!) */
#define CTRL_REG1_VAL       0x4FU /* 50 Hz Low-Power (~6 uA, 20 ms sample), X/Y/Z enabled */
#define CTRL_REG4_VAL       0x80U /* BDU=1, +/-2g full-scale (~15.6 mg/LSB) */

static const nrf_drv_twi_t s_twi = NRF_DRV_TWI_INSTANCE(I2C_INSTANCE);
static bool                s_lis2_dltdoa_ready = false;
static bool                s_lis2_gpiote_ready = false;
static volatile bool       s_lis2_irq_fired    = false;

static void lis2_gpiote_irq_handler(nrfx_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{
    (void)pin;
    (void)action;
    s_lis2_irq_fired = true;
    vota_main_task_wake();
}

static bool twi_session_open(void)
{
    nrf_gpio_cfg(PIN_SCL, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
                 NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
    nrf_gpio_cfg(PIN_SDA, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
                 NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);

    const nrf_drv_twi_config_t twi_cfg =
    {
        .scl                = PIN_SCL,
        .sda                = PIN_SDA,
        .frequency          = NRF_DRV_TWI_FREQ_400K,
        .interrupt_priority = APP_IRQ_PRIORITY_LOWEST,
        .clear_bus_init     = false,
        .hold_bus_uninit    = false
    };

    ret_code_t err = nrf_drv_twi_init(&s_twi, &twi_cfg, NULL, NULL);
    if (err != NRF_SUCCESS && err != NRF_ERROR_INVALID_STATE)
    {
        return false;
    }
    nrf_drv_twi_enable(&s_twi);
    return true;
}

static void twi_session_close(void)
{
    nrf_drv_twi_disable(&s_twi);
    nrf_drv_twi_uninit(&s_twi);

    /* nRF52833 Errata 89: power-cycle TWI1/TWIM1 peripheral at 0x40004000 to eliminate ~450 uA static current */
    *(volatile uint32_t *)0x40004FFCUL = 0UL;
    (void)*(volatile uint32_t *)0x40004FFCUL;
    *(volatile uint32_t *)0x40004FFCUL = 1UL;

    /* Keep SCL/SDA pulled high to VDD (0.0 uA idle current) with input buffer disconnected */
    nrf_gpio_cfg(PIN_SCL, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_DISCONNECT,
                 NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
    nrf_gpio_cfg(PIN_SDA, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_DISCONNECT,
                 NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
}

static ret_code_t i2c_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return nrf_drv_twi_tx(&s_twi, LIS2_ADDR, buf, sizeof(buf), false);
}

static ret_code_t i2c_read(uint8_t reg, uint8_t *val)
{
    ret_code_t err = nrf_drv_twi_tx(&s_twi, LIS2_ADDR, &reg, 1, true);
    if (err != NRF_SUCCESS)
    {
        return err;
    }
    return nrf_drv_twi_rx(&s_twi, LIS2_ADDR, val, 1);
}

bool lis2_init_dltdoa(void)
{
    s_lis2_dltdoa_ready = false;
    s_lis2_irq_fired    = false;

    nrf_gpio_cfg_output(ACCEL_EN);
    nrf_gpio_pin_set(ACCEL_EN);
    nrf_delay_ms(10);

    if (!twi_session_open())
    {
        return false;
    }

    uint8_t id = 0;
    for (uint8_t attempt = 0; attempt < 5U; attempt++)
    {
        if (i2c_read(REG_WHO_AM_I, &id) == NRF_SUCCESS && id == WHO_AM_I)
        {
            break;
        }
        nrf_delay_ms(5);
    }
    if (id != WHO_AM_I)
    {
        twi_session_close();
        return false;
    }

    /* Disconnect internal SA0 pull-up (SA0 tied to GND for 0x18 -> saves ~150 uA continuously) */
    (void)i2c_write(CTRL_REG0, CTRL_REG0_VAL);
    /* 50 Hz Low-Power (~6 uA, 20 ms sample), X/Y/Z enabled */
    (void)i2c_write(CTRL_REG1, CTRL_REG1_VAL);
    /* Normal HPF (~1.0 Hz cutoff @ 50 Hz) routed to BOTH OUT_XYZ (FDS=1) and INT1 (HP_IA1=1) */
    (void)i2c_write(CTRL_REG2, 0x29U);
    /* BDU=1, +/-2g full-scale (~15.6 mg/LSB in 8-bit LP mode) */
    (void)i2c_write(CTRL_REG4, CTRL_REG4_VAL);
    /* Route IA1 activity event directly to physical INT1 pin (P0.24) for <1 ms wake-on-motion */
    (void)i2c_write(CTRL_REG3, 0x40U);
    /* Latch INT1_SRC & INT1 pin HIGH until read so motion during multi-second sleep is never missed */
    (void)i2c_write(CTRL_REG5, 0x08U);
    /* >0x04 * 16 mg (>64 mg => >=5 LSB = 78 mg) + 0x01 duration (2 samples = 40 ms @ 50 Hz):
     * 100% immune to 8-bit LP +/-2..3 LSB (32..48 mg) stationary thermal noise so ZUPT & UWB sleep lock cleanly,
     * while waking in 40 ms on gentle pickup or walking step! */
    (void)i2c_write(REG_INT1_THS, 0x04U);
    (void)i2c_write(REG_INT1_DUR, 0x01U);
    /* High-event on any axis (XH | YH | ZH) */
    (void)i2c_write(REG_INT1_CFG, 0x2AU);

    /* Reset HPF reference baseline and clear initial interrupt latch (drops P0.24 LOW) */
    uint8_t dummy = 0;
    (void)i2c_read(REFERENCE, &dummy);
    (void)i2c_read(REG_INT1_SRC, &dummy);

    twi_session_close();

    /* Arm ultra-low-power (<0.1 uA) GPIOTE PORT rising-edge sense on P0.24 (hi_accuracy = false!) */
    if (!s_lis2_gpiote_ready)
    {
        if (!nrfx_gpiote_is_init())
        {
            (void)nrfx_gpiote_init();
        }
        nrfx_gpiote_in_config_t int_cfg = NRFX_GPIOTE_CONFIG_IN_SENSE_LOTOHI(false);
        int_cfg.pull = NRF_GPIO_PIN_NOPULL;
        if (nrfx_gpiote_in_init(LIS2_INT1_PIN, &int_cfg, lis2_gpiote_irq_handler) == NRFX_SUCCESS)
        {
            nrfx_gpiote_in_event_enable(LIS2_INT1_PIN, true);
            s_lis2_gpiote_ready = true;
        }
    }
    else
    {
        nrfx_gpiote_in_event_enable(LIS2_INT1_PIN, true);
    }

    s_lis2_dltdoa_ready = true;
    return true;
}

void lis2_enter_deepsleep(void)
{
    s_lis2_dltdoa_ready = false;
    s_lis2_irq_fired    = false;

    if (s_lis2_gpiote_ready)
    {
        nrfx_gpiote_in_event_disable(LIS2_INT1_PIN);
    }
    nrf_gpio_cfg_default(LIS2_INT1_PIN);

    /* Disconnect I2C pull-ups BEFORE cutting ACCEL_EN so 3.3V cannot leak into LIS2 ESD diodes */
    nrf_gpio_cfg_default(PIN_SCL);
    nrf_gpio_cfg_default(PIN_SDA);

    /* Cut power rail to LIS2DE12 (0.0 uA IMU current & zero motion wake during Airplane Deep Sleep) */
    nrf_gpio_cfg_output(ACCEL_EN);
    nrf_gpio_pin_clear(ACCEL_EN);
}

bool lis2_has_motion_irq_pin(void)
{
    if (!s_lis2_dltdoa_ready)
    {
        return false;
    }
    return s_lis2_irq_fired || (nrf_gpio_pin_read(LIS2_INT1_PIN) != 0UL);
}

bool lis2_poll_motion_mg(int16_t *acc_mag_mg_out, bool *int_latched_out)
{
    if (!s_lis2_dltdoa_ready)
    {
        return false;
    }

    s_lis2_irq_fired = false;

    if (!twi_session_open())
    {
        return false;
    }

    uint8_t src = 0;
    if (i2c_read(REG_INT1_SRC, &src) != NRF_SUCCESS)
    {
        twi_session_close();
        return false;
    }
    if (int_latched_out != NULL)
    {
        *int_latched_out = ((src & 0x40U) != 0U);
    }

    uint8_t raw[6];
    uint8_t start_reg = REG_OUT_X_L | 0x80U;
    if (nrf_drv_twi_tx(&s_twi, LIS2_ADDR, &start_reg, 1, true) != NRF_SUCCESS ||
        nrf_drv_twi_rx(&s_twi, LIS2_ADDR, raw, 6) != NRF_SUCCESS)
    {
        twi_session_close();
        return false;
    }

    twi_session_close();

    /* 8-bit LP mode @ +/-2g: 15.625 mg/LSB -> approximate integer mg = val * 16 */
    int32_t x = (int32_t)(int8_t)raw[1] * 16;
    int32_t y = (int32_t)(int8_t)raw[3] * 16;
    int32_t z = (int32_t)(int8_t)raw[5] * 16;

    /* Integer square root of (x^2 + y^2 + z^2) */
    uint32_t sum_sq = (uint32_t)(x * x + y * y + z * z);
    uint32_t res = 0;
    uint32_t bit = 1UL << 30;
    while (bit > sum_sq)
    {
        bit >>= 2;
    }
    while (bit != 0U)
    {
        if (sum_sq >= res + bit)
        {
            sum_sq -= res + bit;
            res = (res >> 1) + bit;
        }
        else
        {
            res >>= 1;
        }
        bit >>= 2;
    }

    if (acc_mag_mg_out != NULL)
    {
        *acc_mag_mg_out = (int16_t)res;
    }
    return true;
}
