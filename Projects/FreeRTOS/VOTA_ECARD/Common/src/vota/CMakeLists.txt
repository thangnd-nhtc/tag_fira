set(VOTA_SDK ${PROJECT_BASE}/SDK_BSP/Nordic/SDK_17_1_0)

add_library(vota STATIC
    vota_uwb_adapter.c
    sys_debug.c
    uwb_config.c
    button_led.c
    wdt_timer.c
    ble_stack.c
    lis2de12_lib.c
    tag_hw_ui.c
    dltdoa_rx.c
    ${VOTA_SDK}/components/ble/common/ble_advdata.c
    ${VOTA_SDK}/modules/nrfx/drivers/src/nrfx_saadc.c
    ${VOTA_SDK}/modules/nrfx/drivers/src/nrfx_twim.c
    ${VOTA_SDK}/modules/nrfx/drivers/src/nrfx_twi.c
    ${VOTA_SDK}/integration/nrfx/legacy/nrf_drv_twi.c
)

target_include_directories(vota PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/shim
    ${PROJECT_BASE}/SDK_BSP/Nordic/custom/config
    ${CMAKE_SOURCE_DIR}/ProjectDefinition
    ${VOTA_SDK}/components/ble/common
    ${VOTA_SDK}/components/softdevice/common
    ${VOTA_SDK}/components/softdevice/s140/headers
    ${VOTA_SDK}/components/softdevice/s140/headers/nrf52
    ${VOTA_SDK}/components/libraries/delay
    ${VOTA_SDK}/components/libraries/util
    ${VOTA_SDK}/components/libraries/experimental_section_vars
    ${VOTA_SDK}/components/libraries/log
    ${VOTA_SDK}/components/libraries/log/src
    ${VOTA_SDK}/components/libraries/strerror
    ${VOTA_SDK}/components/libraries/atomic
    ${VOTA_SDK}/components/libraries/atomic_flags
    ${VOTA_SDK}/external/segger_rtt
    ${VOTA_SDK}/modules/nrfx
    ${VOTA_SDK}/modules/nrfx/hal
    ${VOTA_SDK}/modules/nrfx/drivers/include
    ${VOTA_SDK}/modules/nrfx/mdk
    ${VOTA_SDK}/integration/nrfx
    ${VOTA_SDK}/integration/nrfx/legacy
    ${VOTA_SDK}/components/toolchain/cmsis/include
    ${PROJECT_BASE}/Libs/dwt_uwb_driver
    ${PROJECT_BASE}/Libs/uwb-stack/libs/qplatform/include
    ${PROJECT_BASE}/Libs/uwb-stack/libs/qosal/include
    ${VOTA_SDK}/external/freertos/source/include
    ${VOTA_SDK}/external/freertos/portable/GCC/nrf52
    ${VOTA_SDK}/external/freertos/portable/CMSIS/nrf52
)

target_compile_definitions(vota PRIVATE DWT_PAC64=DWT_PAC4 DEBUG=0)
target_compile_options(vota PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-expansion-to-defined)
target_link_libraries(vota PUBLIC qplatform qhal qosal OS SDK)
