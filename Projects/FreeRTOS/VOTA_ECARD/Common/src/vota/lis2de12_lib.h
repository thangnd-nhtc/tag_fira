#ifndef LIS2DE12_LIB_H__
#define LIS2DE12_LIB_H__

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Non-blocking LIS2DE12 HPF initialization tuned for DL-TDoA Kalman ZUPT.
 * @return true if LIS2DE12 (WHO_AM_I == 0x33) is detected, false otherwise.
 */
bool lis2_init_dltdoa(void);

/**
 * @brief Silent I2C poll of LIS2DE12 HPF linear acceleration magnitude and INT1 latch.
 */
bool lis2_poll_motion_mg(int16_t *acc_mag_mg_out, bool *int_latched_out);

/**
 * @brief Zero-I2C (0 uA, 15 ns) hardware check of LIS2DE12 INT1 pin (P0.24) & PORT IRQ latch.
 */
bool lis2_has_motion_irq_pin(void);

/**
 * @brief Shut down LIS2DE12 completely (0.0 uA) and disable P0.24 wake-on-motion for Airplane Deep Sleep.
 */
void lis2_enter_deepsleep(void);

#endif /* LIS2DE12_LIB_H__ */