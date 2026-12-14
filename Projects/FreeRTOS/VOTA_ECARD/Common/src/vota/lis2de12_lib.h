#ifndef LIS2DE12_LIB_H__
#define LIS2DE12_LIB_H__

#include "tag_config.h"

#if (DEVICE == VOTA_ECARD)

#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <sdk_config.h>

#include "nrfx_twi.h"
#include "app_error.h"
#include "nrf_delay.h"
#include "nrf_drv_twi.h"
#include "nrf_drv_gpiote.h"
#include "app_util_platform.h"

#include "uwb_frame.h"    // Used tx_tag.Data.TAG.Motion 
#include "sys_debug.h"    // Used VOTA_CHECK_ERROR
#include "sys_flags.h"    // Used flag.motion
#include "timer_types.h" // Used TIMER_T.MOTION.OFF


/*
======================================================
==================== PIN I2C DEFINE ==================
======================================================
*/

#define I2C_INSTANCE 1

extern nrf_drv_twi_t m_twi;

#define PIN_SCL  NRF_GPIO_PIN_MAP(1,7) // P1.07
#define PIN_SDA  NRF_GPIO_PIN_MAP(1,2) // P1.02
#define ACCEL_EN NRF_GPIO_PIN_MAP(1,6) // P1.06


/*
======================================================
================== LISDE12 REGISTER ==================
======================================================
*/

// ---- LIS2DE12_ADDR ---- //
#define LIS2DE12_ADDR_SA0L  0x18
#define LIS2DE12_ADDR_SA0H  0x19

#ifndef LIS2_ADDR
  #define LIS2_ADDR LIS2DE12_ADDR_SA0L   // 0x19 if SA0=VDD
#endif

#define WHO_AM_I     0x33
#define REG_WHO_AM_I 0x0F

/* === STATUS_REG_AUX ===

REGISTER: __ TOR __ __ __ TDA __ __ 

TDA (Temperature Data Available): 1 = a new temperature sample is ready; 
                                  0 = no new data yet. 
                                  After you read the temperature registers, this flag clears until the next sample arrives.
TOR (Temperature Overrun): 1 = a new temperature sample overwrote the previous one because you read too slowly; 
                           0 = no overrun.                      
*/
#define STATUS_REG_AUX 0x07

/* === TEMP_CFG_REG === 

REGISTER: TEMP_EN1 TEMP_EN2 0 0 0 0 0 0

Temperature sensor (T) enable. Default value: 00
(00: T disabled; 11: T enabled)

*/ 
#define OUT_TEMP_L   0x0C
#define OUT_TEMP_H   0x0D
#define TEMP_CFG_REG 0x1F
#define TEMP_CFG_VAL 0b11000000

/* === CTRL_REG0 ===

REGISTER: SDO_PU_DISC 0 0 0 0 0 0 0
SDO_PU_DISC (bit 7): controls the internal pull-up connected to the SDO/SA0 pin.

0 pull-up connected to SDO/SA0 (default).
1 pull-up disconnected from SDO/SA0.

Bits 0..6: keep them at their default values to ensure correct operation. 
(Bit 4 is 1 by default, so the reset value of the register is typically 0x10.)

The SA0 pin selects the I�C address (0x18 when SA0=0, 0x19 when SA0=1).
- If SA0 is tied to GND (address 0x18) and you want to minimize leakage current, you can set SDO_PU_DISC=1 to disconnect the internal pull-up.
- If SA0 is tied to VDD or follows your module�s default design, just keep the default setting

*/
#define CTRL_REG0 0x1E

/* === CTRL_REG1 ===

REGISTER: ODR3 ODR2 ODR1 ODR0 LPen Zen Yen Xen

- ODR[3:0] Data rate selection. Default value: 0000
ODR3 ODR2 ODR1 ODR0 Power mode selection
+ 0 0 0 0 Power-down mode
+ 0 0 0 1 Normal mode (1 Hz)
+ 0 0 1 0 Normal mode (10 Hz)
+ 0 0 1 1 Normal mode (25 Hz)
+ 0 1 0 0 Normal mode (50 Hz)
+ 0 1 0 1 Normal mode (100 Hz)
+ 0 1 1 0 Normal mode (200 Hz)
+ 0 1 1 1 Normal mode (400 Hz)
+ 1 0 0 0 Normal mode (1.620 kHz)
+ 1 0 0 1 Normal mode (5.376 kHz)

LPen This bit must be set to '1' for the correct operation of the device. Default value: 0
Zen Z-axis enable. Default value: 1
                   (0: Z-axis disabled; 1: Z-axis enabled)
Yen Y-axis enable. Default value: 1
                   (0: Y-axis disabled; 1: Y-axis enabled)
Xen X-axis enable. Default value: 1
                   (0: X-axis disabled; 1: X-axis enabled)
*/
#define CTRL_REG1     0x20
#define CTRL_REG1_VAL 0b01010111

/* === CTRL_REG2 ===

REGISTER: HPM1 HPM0 HPCF2 HPCF1 FDS HPCLICK HP_IA2 HP_IA1

- HPM1:HPM0 (bits 7..6) � High-pass filter mode

+ 00 Normal (baseline is reset by reading REFERENCE (0x26)).
+ 01 Reference signal for filtering (baseline taken from REFERENCE).
+ 10 Normal mode (variant per datasheet).
+ 11 Autoreset on interrupt event (commonly used for motion detection).

- HPCF[1:0] (bits 5..4) � High-pass cutoff frequency (depends on ODR)
At ODR = 100 Hz (Low-Power) the approximate cutoffs are:

+ 00 2 Hz
+ 01 1 Hz
+ 10 0.5 Hz
+ 11 0.2 Hz
(For other ODRs, the cutoff changes per the datasheet table.)

- FDS (bit 3) � Filtered Data Selection
+ 0 HPF bypassed on OUT_x / FIFO (raw data).
+ 1 HPF-filtered data sent to OUT_x and FIFO.

- HPCLICK (bit 2) � Enable HPF for the CLICK function.
- HP_IA2 (bit 1)  � Enable HPF for Interrupt 2 (AOI2) engine.
- HP_IA1 (bit 0)  � Enable HPF for Interrupt 1 (AOI1) engine.

*/
#define CTRL_REG2     0x21
#define CTRL_REG2_VAL 0b00101000

#define CTRL_REG3 0x22

/* === CTRL_REG4 ===

REGISTER: BDU 0 FS1 FS0 0 ST1 ST0 SIM

- BDU (b7) � Block Data Update

+ 0: output registers are continuously updated (MSB/LSB may be inconsistent if read mid-update).
+ 1: output registers are not updated until both L and H have been read ? prevents torn frames. (Recommended ON.)

- FS1:FS0 (b5:b4) � full-scale selection

+ 00 �2 g
+ 01 �4 g
+ 10 �8 g
+ 11 �16 g

- ST1:ST0 (b2:b1) � self-test enable

+ 00 normal (self-test off)
+ 01 self-test 0
+ 10 self-test 1
+ 11 not used

- SIM (b0) � SPI mode

+ 0 4-wire SPI (default)
+ 1 3-wire SPI
(No effect in I�C mode.)

*/
#define CTRL_REG4     0x23
#define CTRL_REG4_VAL 0b10000000

#define CTRL_REG5 0x24
#define CTRL_REG6 0x25

#define REFERENCE  0x26
#define STATUS_REG 0x27

#define REG_OUT_X_L 0x28
#define REG_OUT_X_H 0x29
#define REG_OUT_Y_L 0x2A
#define REG_OUT_Y_H 0x2B
#define REG_OUT_Z_L 0x2C
#define REG_OUT_Z_H 0x2D

#define REG_INT1_CFG 0x30
#define REG_INT1_SRC 0x31
#define REG_INT1_THS 0x32
#define REG_INT1_DUR 0x33

#define LIS2_INT1_PIN 24

//*********************************** 

void lis2_init(void);
void lis2_timer_task(uint16_t timer_int_ms);

/* Non-blocking LIS2DE12 init & silent HPF motion poll for DL-TDoA Kalman ZUPT */
bool lis2_init_dltdoa(void);
bool lis2_poll_motion_mg(int16_t *acc_mag_mg_out, bool *int_latched_out);

//***********************************

#endif // (DEVICE == VOTA_ECARD)

#endif // LIS2DE12_LIB_H__