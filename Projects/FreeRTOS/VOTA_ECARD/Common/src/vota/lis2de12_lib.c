#include "lis2de12_lib.h"

#include <stddef.h>
#include "nrf_gpio.h"
#include "nrf_delay.h"
#include "nrf_drv_twi.h"
#include "app_util_platform.h"

#define I2C_INSTANCE        1
#define PIN_SCL             NRF_GPIO_PIN_MAP(1, 7) /* P1.07 */
#define PIN_SDA             NRF_GPIO_PIN_MAP(1, 2) /* P1.02 */
#define ACCEL_EN            NRF_GPIO_PIN_MAP(1, 6) /* P1.06 */

#define LIS2_ADDR           0x18U
#define WHO_AM_I            0x33U
#define REG_WHO_AM_I        0x0FU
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

#define CTRL_REG1_VAL       0x5FU /* 100 Hz Low-Power, X/Y/Z enabled */
#define CTRL_REG4_VAL       0x80U /* BDU=1, +/-2g full-scale */

static const nrf_drv_twi_t s_twi = NRF_DRV_TWI_INSTANCE(I2C_INSTANCE);
static bool s_lis2_dltdoa_ready = false;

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

    nrf_gpio_cfg_output(ACCEL_EN);
    nrf_gpio_pin_set(ACCEL_EN);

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
    nrf_delay_ms(10);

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
        return false;
    }

    /* 100 Hz Low-Power, X/Y/Z enabled */
    (void)i2c_write(CTRL_REG1, CTRL_REG1_VAL);
    /* Normal HPF (~0.5 Hz cutoff) routed to BOTH OUT_XYZ (FDS=1) and INT1 (HP_IA1=1) */
    (void)i2c_write(CTRL_REG2, 0x29U);
    /* BDU=1, +/-2g full-scale (~15.6 mg/LSB in 8-bit LP mode) */
    (void)i2c_write(CTRL_REG4, CTRL_REG4_VAL);
    /* No physical INT1 pin routing needed (polled via REG_INT1_SRC latch) */
    (void)i2c_write(CTRL_REG3, 0x00U);
    /* Latch INT1_SRC until read so motion during 235 ms sleep is preserved */
    (void)i2c_write(CTRL_REG5, 0x08U);
    /* 0x02 * 16 mg = 32 mg HPF linear acceleration threshold (smooth handheld walk sensitivity) */
    (void)i2c_write(REG_INT1_THS, 0x02U);
    (void)i2c_write(REG_INT1_DUR, 0x00U);
    /* High-event on any axis (XH | YH | ZH) */
    (void)i2c_write(REG_INT1_CFG, 0x2AU);

    /* Reset HPF reference baseline and clear initial interrupt latch */
    uint8_t dummy = 0;
    (void)i2c_read(REFERENCE, &dummy);
    (void)i2c_read(REG_INT1_SRC, &dummy);

    /* Disable TWIM1 when idle to save ~1 mA EasyDMA/HFCLK current on nRF52833 */
    nrf_drv_twi_disable(&s_twi);

    s_lis2_dltdoa_ready = true;
    return true;
}

bool lis2_poll_motion_mg(int16_t *acc_mag_mg_out, bool *int_latched_out)
{
    if (!s_lis2_dltdoa_ready)
    {
        return false;
    }

    nrf_drv_twi_enable(&s_twi);

    uint8_t src = 0;
    if (i2c_read(REG_INT1_SRC, &src) != NRF_SUCCESS)
    {
        nrf_drv_twi_disable(&s_twi);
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
        nrf_drv_twi_disable(&s_twi);
        return false;
    }

    nrf_drv_twi_disable(&s_twi);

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
