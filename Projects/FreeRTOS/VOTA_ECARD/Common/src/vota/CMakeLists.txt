set(VOTA_SDK ${PROJECT_BASE}/SDK_BSP/Nordic/SDK_17_1_0)

add_library(vota STATIC
    vota_uwb_adapter.c
    sys_flags.c
    sys_debug.c
    sys_RTT.c
    timer_types.c
    timer_millis.c
    uwb_types.c
    uwb_config.c
    uwb_frame.c
    flash_types.c
    flash_storage.c
    battery.c
    battery_algorithm.c
    button_led.c
    charge_state.c
    lis2de12_lib.c
    uart.c
    wdt_timer.c
    ble_stack.c
    beacon_frame.c
    beacon_rx.c
    beacon_tx.c
    state_machine.c
    state_default.c
    state_sos.c
    state_airplan.c
    state_twr.c
    state_fira.c
    dltdoa_rx.c
    ${VOTA_SDK}/components/ble/nrf_ble_scan/nrf_ble_scan.c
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
    ${VOTA_SDK}/components/ble/nrf_ble_scan
    ${VOTA_SDK}/components/ble/common
    ${VOTA_SDK}/components/softdevice/common
    ${VOTA_SDK}/components/softdevice/s140/headers
    ${VOTA_SDK}/components/softdevice/s140/headers/nrf52
    ${VOTA_SDK}/components/libraries/fstorage
    ${VOTA_SDK}/components/libraries/fds
    ${VOTA_SDK}/components/libraries/uart
    ${VOTA_SDK}/components/libraries/fifo
    ${VOTA_SDK}/components/libraries/delay
    ${VOTA_SDK}/components/libraries/timer
    ${VOTA_SDK}/components/libraries/util
    ${VOTA_SDK}/components/libraries/experimental_section_vars
    ${VOTA_SDK}/components/libraries/log
    ${VOTA_SDK}/components/libraries/log/src
    ${VOTA_SDK}/components/libraries/strerror
    ${VOTA_SDK}/components/libraries/atomic
    ${VOTA_SDK}/components/libraries/atomic_flags
    ${VOTA_SDK}/components/libraries/pwr_mgmt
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
    ${PROJECT_BASE}/Src/Apps/Src/fira/Inc
    ${PROJECT_BASE}/Src/Apps/Inc
)

target_compile_definitions(vota PRIVATE DWT_PAC64=DWT_PAC4 DEBUG=0)
target_compile_options(vota PRIVATE -Wno-error -Wno-unused-variable -Wno-unused-but-set-variable -Wno-format -Wno-pointer-sign -Wno-unused-value -Wno-enum-compare -Wno-return-type)
target_link_libraries(vota PUBLIC qplatform qhal qosal OS SDK)
