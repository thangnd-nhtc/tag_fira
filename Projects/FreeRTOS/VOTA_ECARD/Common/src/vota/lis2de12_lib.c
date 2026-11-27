#include "lis2de12_lib.h"

#if (DEVICE == VOTA_ECARD)

static int x_mg = 0; // Acceleration along the X-axis 
static int y_mg = 0; // Acceleration along the Y-axis 
static int z_mg = 0; // Acceleration along the Z-axis 

static uint16_t interval_check_motion = 0; 

nrf_drv_twi_t m_twi = NRF_DRV_TWI_INSTANCE(I2C_INSTANCE);

/***********************************************

============== I2C READ AND WRITE ==============

***********************************************/

/**  OK
 * @brief Writes a single byte of data to a specific register over I2C.
 * @param[in] reg  The target register address.
 * @param[in] val  The data byte to be written.
 * @return NRF_SUCCESS on success, or an error code otherwise.
 */
static ret_code_t i2c_write(uint8_t reg, uint8_t val) 
{
    uint8_t buf[2] = {reg, val};
    return nrf_drv_twi_tx(&m_twi, LIS2_ADDR, buf, sizeof(buf), false);
}

/** OK
 * @brief Reads a single byte of data from a specific register over I2C.
 * @param[in]  reg  The target register address to read from.
 * @param[out] val  Pointer to store the received data byte.
 * @return NRF_SUCCESS on success, or an error code otherwise.
 */
static ret_code_t i2c_read(uint8_t reg, uint8_t *val) 
{
    ret_code_t err = nrf_drv_twi_tx(&m_twi, LIS2_ADDR, &reg, 1, true);
    if (err) return err;
    return nrf_drv_twi_rx(&m_twi, LIS2_ADDR, val, 1);
}

/***********************************************

============== LISDE12 INTERRUPT ==============

***********************************************/

/** OK
 * @brief Hardware interrupt handler for LIS2 accelerometer.
 * @details Detects motion events (Wake-up/Inertial) and triggers 
 */
void lis2_event_handler(nrf_drv_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{
    /* Ensure the interrupt source is from the accelerometer INT1 pin */
    if (pin == LIS2_INT1_PIN) 
    {
        uint8_t status = 0;

        /* Read the Interrupt Source register to clear the latched interrupt */
        if (i2c_read(REG_INT1_SRC, &status) == NRF_SUCCESS) 
        {
            /* Check the IA (Interrupt Active) bit (0x40) 
               This confirms that an event matching our threshold has occurred. */
            if (status & 0x40) 
            { 
                flag.motion    = 1;
                timer_send_tag = 1;
                tx_tag.Data.TAG.Motion = flag.motion;
                nrf_drv_gpiote_in_event_disable(LIS2_INT1_PIN);
            }
        }
    }
}

/***********************************************

=========== LISDE12 INIT AND CONFIG ============

***********************************************/

/** OK
 * @brief Configures LIS2DE12 hardware interrupts and nRF52 GPIOTE.
 * @details Sets up motion detection with a ~1.2g threshold and routes 
 */
static void lis2_interrupt_config(void)
{
    // Set Threshold: 1 LSB = 16mg @2g range. 
    // 0x4D (77) * 16mg = ~1.232g. Sensitivity for significant motion.
    i2c_write(REG_INT1_THS, 0x4D); 

   // Set Duration: 0x00 means the interrupt triggers immediately upon threshold crossing.
    i2c_write(REG_INT1_DUR, 0x00);

    // CTRL_REG3: Route IA1 (Interrupt Activity 1) to INT1 physical pin (P0.24)
    // 0x40 = 0b01000000 (I1_IA1 bit)
    i2c_write(CTRL_REG3, 0x40);
     
    // CTRL_REG5: Enable LIR (Latch Interrupt) on INT1. 
    // The interrupt signal stays high until REG_INT1_SRC is read.
    i2c_write(CTRL_REG5, 0x08);

    // REG_INT1_CFG: Enable XH, YH, ZH (High events)
    // 0x2A = 0b00101010
    i2c_write(REG_INT1_CFG, 0x2A);

    uint8_t dummy;
    i2c_read(REG_INT1_SRC, &dummy);
     
    // Initialize the GPIOTE driver
    // Ensure the driver is initialized once before configuration
    while(!nrf_drv_gpiote_is_init())
    {
        nrf_drv_gpiote_init();     
    }

    // Configure input pin for lis2 with interrupt on rising edge
    nrf_drv_gpiote_in_config_t lis2_config = GPIOTE_CONFIG_IN_SENSE_LOTOHI(true);
    lis2_config.pull = NRF_GPIO_PIN_NOPULL; 

    // Initialize the input event for the lis2 pin
    VOTA_CHECK_ERROR(nrf_drv_gpiote_in_init(LIS2_INT1_PIN, &lis2_config, lis2_event_handler), "[LISDE12]: INTERRUPT CONFIG", 1, 1);

    // Enable the interrupt event
    nrf_drv_gpiote_in_event_enable(LIS2_INT1_PIN, true);
}

/** OK
 * @brief Full initialization for the LIS2DH12 accelerometer.
 * @details Powers up the sensor, configures the I2C bus with Open-Drain topology,
 */
void lis2_init(void) 
{
    /* Enable power to the LIS2DE12 sensor via the EN pin */
    nrf_gpio_cfg_output(ACCEL_EN);
    nrf_gpio_pin_set(ACCEL_EN);

    /* Config SCL: Input with pull-up, Open-Drain (S0D1) to strictly follow I2C specs */
    nrf_gpio_cfg(PIN_SCL, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
                 NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
    
    /* Config SDA: Input with pull-up, Open-Drain (S0D1) */
    nrf_gpio_cfg(PIN_SDA, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
                 NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);

    /* TWI Driver Configuration */
    const nrf_drv_twi_config_t twi_cfg = 
    {
      .scl                = PIN_SCL, 
      .sda                = PIN_SDA, 
      .frequency          = NRF_DRV_TWI_FREQ_400K,
      .interrupt_priority = APP_IRQ_PRIORITY_LOWEST,
      .clear_bus_init     = false,
      .hold_bus_uninit    = false
    };

    /* Initialize TWI master and enable the peripheral */
    VOTA_CHECK_ERROR(nrf_drv_twi_init(&m_twi, &twi_cfg, NULL, NULL), "[LISDE12] TWI_INIT", 1, 1);
    nrf_drv_twi_enable(&m_twi);

    nrf_delay_ms(10);

    /* Device Verification */
    uint8_t id = 0;

    i2c_read(REG_WHO_AM_I, &id);

    while (id != WHO_AM_I) {    
        vota_printf(">>> [LISDE12] WRONG ID: WHO_AM_I=0x%02X (expected 0x33) <<<\n", id);
        i2c_read(REG_WHO_AM_I, &id);
    } 

    vota_printf(">>> [LISDE12] detected (0x33) <<<\n");

    // Enable internal Temperature Sensor
    i2c_write(TEMP_CFG_REG, TEMP_CFG_VAL);

    // Apply primary control registers (Data Rate, Axis enablement, Full-scale range)
    i2c_write(CTRL_REG1, CTRL_REG1_VAL);
    i2c_write(CTRL_REG2, CTRL_REG2_VAL);
    i2c_write(CTRL_REG4, CTRL_REG4_VAL);

    // Final step: Configure motion/activity interrupts
    lis2_interrupt_config();
}

/***********************************************

============= LISDE12 READ RAW DATA ============

***********************************************/

/** OK
 * @brief Reads raw accelerometer data (X, Y, Z) using burst read mode.
 * @details Utilizes the auto-increment feature to fetch 6 bytes of data 
 * in a single I2C transaction for efficiency.
 * @return true if read was successful, false otherwise.
 */
static bool lis2_acc_read_raw(void)
{
    uint8_t raw[6];

    /* Set the auto-increment bit (MSB = 1) on the start register address.
       This allows reading multiple consecutive registers (X_L, X_H, Y_L, Y_H, Z_L, Z_H). */
    uint8_t start_reg = REG_OUT_X_L | 0x80; // auto-increment

    /* Send the start register address with Repeated Start (no_stop = true) */
    ret_code_t err = nrf_drv_twi_tx(&m_twi, LIS2_ADDR, &start_reg, 1, true);
    if (err != NRF_SUCCESS) { return false; }

    // Receive 6 bytes of inertial data
    err = nrf_drv_twi_rx(&m_twi, LIS2_ADDR, raw, 6);
    if (err != NRF_SUCCESS) { return false; }

    /* Data Conversion.
       Using only High bytes (raw[1, 3, 5]) for 8-bit resolution (Low-Power Mode). */
    int8_t xh = (int8_t)raw[1];
    int8_t yh = (int8_t)raw[3];
    int8_t zh = (int8_t)raw[5];

    // �2 g  ~15.6 mg/LSB
    // �4 g  ~31.2 mg/LSB
    // �8 g  ~62.4 mg/LSB
    // �16 g ~124.8 mg/LSB

    /* Scale to milli-G (mg).
       Sensitivity factor for +/- 2g range in 8-bit mode: ~15.6 mg/LSB.
       Note: Adjust these factors if using +/- 4g, 8g, or 16g full-scale. */
    x_mg = xh * 15.6f;
    y_mg = yh * 15.6f;
    z_mg = zh * 15.6f;

    vota_printf("\n>>> [LISDE12]: X = %d Y = %d Z = %d",
           x_mg, y_mg, z_mg);

    return true;
}

/**
 * @brief Reads the internal temperature sensor of the LIS2DE12.
 * @details The sensor provides a delta value relative to a reference (typically 25�C).
 * @param[out] temp Pointer to store the calculated temperature in Celsius.
 * @return true if communication succeeded, false otherwise.
 */
static bool lis2_temp_read_raw(int16_t *temp)
{
    int8_t temp_l, temp_h;

    /* Read Low and High registers */
    if(i2c_read(OUT_TEMP_L, &temp_l) != NRF_SUCCESS) { return false; }
    if(i2c_read(OUT_TEMP_H, &temp_h) != NRF_SUCCESS) { return false; }

    /* * LIS2DH12 temperature data is left-aligned in 2's complement.
     * High byte (temp_h) represents the integral part in Celsius.
     */
    int16_t raw_temp   = (int16_t)((temp_h << 8) | (uint8_t)temp_l);

     /* * Calculation logic: 
     * Reference temperature is ~25�C. The delta is primarily in the High byte.
     * Shift right by 8 to get the signed delta from temp_h.
     */
    *temp = (*temp & 0xFF00) | (uint8_t)(25 + (int8_t)temp_h); 

    return true; 
}

/***********************************************

========== LISDE12 CHECK MOTION STATE ==========

***********************************************/

static bool is_device_stationary(void)
{
    // Check if X, Y, Z axis values are within the "noise" or "zero" range.
    // Assuming 15 and 0 are specific thresholds/error codes for this sensor driver.
    bool x_idle = (abs(x_mg) == 0 || abs(x_mg) == 15);
    bool y_idle = (abs(y_mg) == 0 || abs(y_mg) == 15);
    bool z_idle = (abs(z_mg) == 0 || abs(z_mg) == 15);

    return (x_idle && y_idle && z_idle);
}

/** OK
 * @brief Monitor and validate device motion status.
 * @details Checks if the device has returned to a stationary state after motion.
 * If stationary for a defined duration, it re-enables motion interrupts and 
 * updates environmental data.
 */
void lis2_timer_task(uint16_t timer_int_ms)
{
    /* --- CASE 1: DEVICE WAS PREVIOUSLY IN MOTION --- */
    if(flag.motion)
    {
        if(lis2_acc_read_raw() && is_device_stationary())
        {
            interval_check_motion += timer_int_ms;

            /* Verify if the stationary state has persisted long enough*/
            if(interval_check_motion >= TIMER_T.MOTION.OFF)
            {
                interval_check_motion = 0;

                // Return system to stationary mode
                flag.motion = 0;
                tx_tag.Data.TAG.Motion = flag.motion;
                int16_t temp_raw = (int16_t)tx_tag.Data.TAG.Custom.ETAG.Temp;
                if (lis2_temp_read_raw(&temp_raw))
                {
                    tx_tag.Data.TAG.Custom.ETAG.Temp = (uint16_t)temp_raw;
                }

                /* Re-enable Motion Interrupt: 
                   1. Clear latch by reading SRC 
                   2. Enable GPIOTE to detect next movement */
                uint8_t dummy;
                i2c_read(REG_INT1_SRC, &dummy);
                nrf_drv_gpiote_in_event_enable(LIS2_INT1_PIN, true);
            }
        }
        else 
        {
            /* Device is still moving, reset the stationary counter */
            interval_check_motion = 0;
        }
    }

    /* --- CASE 2: DEVICE IS ALREADY STATIONARY --- */
    else 
    {
        // Cleanup: Reset counters and ensure stationary flags are synced
        // Do not update timer_send_tag if SOS or TX is in progress
        if(!flag.state.sos && !flag.state.tx && timer_send_tag == 1)
        {
            timer_send_tag = 0;
        }

        interval_check_motion = 0;
        tx_tag.Data.TAG.Motion = flag.motion;  
    }  
}

#endif // (DEVICE == VOTA_ECARD)

