# SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
# SPDX-License-Identifier: LicenseRef-QORVO-2

set(MY_BOARD DWM3001CDK)
set(MY_OS FreeRTOS)
set(MY_SAMPLE "VOTA_ECARD")
set(MY_HAL nrfx)
set(MY_BSP Nordic)
set(MY_CPU NRF52833_XXAA)
set(MY_LD_FILE nRF52833.ld)
set(CMAKE_CUSTOM_C_FLAGS
    "-DBOARD_CUSTOM \
    -DBOARD_DWM3001_A1 \
    -DCONFIG_GPIO_AS_PINRESET \
    -D${MY_CPU} \
    -DVOTA_ECARD_BUILD \
    -DUSE_APP_CONFIG"
)

# Add Soft Device flags
set(SOFTDEVICE_NAME "s140")
string(
  CONCAT
    CMAKE_CUSTOM_C_FLAGS
    ${CMAKE_CUSTOM_C_FLAGS}
    " -DNRF_SD_BLE_API_VERSION=7 \
      -DS140 \
      -DSOFTDEVICE_PRESENT \
      -DINITIALIZE_USER_SECTIONS \
      -DNO_VTOR_CONFIG"
)

# Add Soft Device ASM flags
string(CONCAT CMAKE_ASM_FLAGS ${CMAKE_ASM_FLAGS} " -DDBOARD_CUSTOM \
                                                   -DS140 \
                                                   -DSOFTDEVICE_PRESENT"
)

set(MY_TARGET ${MY_BOARD}-${MY_SAMPLE}-${MY_OS})

add_definitions(-Os)

set(PROJECT_ARCH "m4")
set(PROJECT_FP "hard")
set(PROJECT_FPU "fpv4-sp-d16")

set(USE_DRV_DW3000 0)
set(USE_DRV_DW3720 1)

set(USE_CRYPTO_BACKEND_MBEDTLS 1)
set(USE_CRYPTO_SPEED_OPTIMIZATION 0)
