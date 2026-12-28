# SPDX-FileCopyrightText: Copyright (c) 2025 Qorvo US, Inc.
# SPDX-License-Identifier: LicenseRef-QORVO-2

cmake_minimum_required(VERSION 3.19)

enable_language(C ASM)

set(EXECUTABLE ${PROJECT_NAME}.elf)

message("Target is ${MY_TARGET}")

add_executable(${EXECUTABLE} ${PROJECT_COMMON}/src/main.c ${PROJECT_COMMON}/src/hooks.c)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Select the applications to use
# Pure FiRa 2.0 DL-TDoA Tag runs directly on dwt_uwbdriver (dltdoa_rx.c), no AppFira TWR/AoA needed
set(USE_FIRA 0)
set(USE_SOFTDEVICE 1)

set(USE_BOARD_LIB ON)
set(CONFIG_QM33 1)
# Để không in ra log trong fira state DucThang(lead)
if(NOT DEFINED CONFIG_LOG)
  set(CONFIG_LOG OFF)
endif()

# 0=NONE 1=ERROR 2=WARNING 3=INFO 4=DEBUG
set(CONFIG_QLOG_LEVEL 3)

set(CMAKE_C_FLAGS
    "-mcpu=cortex-${PROJECT_ARCH}\
        -mfpu=${PROJECT_FPU}\
        -mfloat-abi=${PROJECT_FP}\
        -mthumb\
        -specs=nano.specs\
        -specs=nosys.specs\
        -fdata-sections\
        -ffunction-sections\
        -std=c11\
        -Wall\
        -g3\
        -D${MY_CPU}\
        ${CMAKE_CUSTOM_C_FLAGS}"
)
set(CMAKE_ASM_FLAGS
    "-mcpu=cortex-${PROJECT_ARCH}\
        -mfpu=${PROJECT_FPU}\
        -mfloat-abi=${PROJECT_FP}\
        -mthumb\
        -fdata-sections\
        -ffunction-sections\
        -Wall\
        -g3\
        -D${MY_CPU}\
        -D__STACK_SIZE=2048\
        -D__HEAP_SIZE=0\
        ${CMAKE_CUSTOM_C_FLAGS}"
)

set(CMAKE_EXE_LINKER_FLAGS
    "${CMAKE_EXE_LINKER_FLAGS} -u _printf_float -Wl,--gc-sections,-T${CMAKE_SOURCE_DIR}/${MY_LD_FILE},-Map=${PROJECT_NAME}.map -Wl,--print-memory-usage"
)

# Flags for stack
set(CONFIG_QOSAL_IMPL_FREERTOS 1)

if(CONFIG_LOG)
  add_subdirectory(${PROJECT_BASE}/Src/Logger logger)
  list(APPEND LINK_LIB_LIST "logger")
endif()

# set l1 config needs (used on Src/UWB/CMakelists.txt)
set(CONFIG_L1_CONFIG_CUSTOM_DEFAULT_USE_DEDICATED_SECTION ON)
set(CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SHA256_SIZE 32)
set(CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SIZE 4096)
set(CMAKE_EXE_LINKER_FLAGS
    "${CMAKE_EXE_LINKER_FLAGS} \
-Wl,--defsym=CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SHA256_SIZE=${CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SHA256_SIZE}"
)
set(CMAKE_EXE_LINKER_FLAGS
    "${CMAKE_EXE_LINKER_FLAGS} \
-Wl,--defsym=CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SIZE=${CONFIG_SECURE_PARTITIONS_UWB_L1_CONFIG_SIZE}"
)

# Set qhal needs
set(CONFIG_QHAL_IMPL_NRFX ON)
set(CONFIG_QPLATFORM_IMPL_QM33_QHAL_NON_ZEPHYR ON)
set(CONFIG_QHAL_MAX_GPIO_CALLBACKS 6)

list(APPEND LINK_LIB_LIST "qhal")
add_subdirectory(${PROJECT_BASE}/${LIBS_PATH}/uwb-stack/libs/qhal qhal)

list(APPEND LINK_LIB_LIST "qplatform")
add_subdirectory(${PROJECT_BASE}/${LIBS_PATH}/uwb-stack/libs/qplatform qplatform)

target_compile_definitions(
  qhal PRIVATE CONFIG_QHAL_MAX_GPIO_CALLBACKS=${CONFIG_QHAL_MAX_GPIO_CALLBACKS}
)
target_compile_definitions(qplatform PRIVATE CONFIG_QPLATFORM_IMPL_NRF)

set(CONFIG_CFG_MANAGER_VOLATILE_MODE ON)
add_definitions(-DCONFIG_CFG_MANAGER_VOLATILE_MODE)

# Include external libraries
include(${COMMON_PATH}/uwbstack.cmake)
include(${COMMON_PATH}/dwt_uwbdriver.cmake)

# Include internal libraries
add_subdirectory(ProjectDefinition)
add_subdirectory(${PROJECT_BASE}/SDK_BSP/${MY_BSP} ${MY_BSP})
target_compile_options(SDK PRIVATE -Wno-array-bounds)
add_subdirectory(${PROJECT_BASE}/Src/OS/${MY_OS} ${MY_OS})

add_subdirectory(${PROJECT_BASE}/Src/OSAL/Src/${MY_OS} OSAL)
list(APPEND LINK_LIB_LIST "OSAL")

add_subdirectory(${PROJECT_BASE}/Src/AppConfig AppConfig)

add_subdirectory(${PROJECT_BASE}/Src/UWB UWB)
list(APPEND LINK_LIB_LIST "UWB")

add_subdirectory(${PROJECT_BASE}/Src/Boards/Src/${MY_BOARD} platform_l1)
list(APPEND LINK_LIB_LIST "platform_l1")

add_subdirectory(${PROJECT_BASE}/Src/HAL/Src/${MY_HAL} HAL)
list(APPEND LINK_LIB_LIST "HAL")

add_subdirectory(${PROJECT_BASE}/Src/Apps/Src/common AppCommon)
list(APPEND LINK_LIB_LIST "app_common")

target_link_libraries(qhal PUBLIC HAL)

list(APPEND LINK_LIB_LIST "qosal")

add_subdirectory(${PROJECT_BASE}/Src/Helpers Helpers)
list(APPEND LINK_LIB_LIST "Helpers")

add_subdirectory(${PROJECT_BASE}/Src/Comm Comm)
list(APPEND LINK_LIB_LIST "Interface")

add_subdirectory(${PROJECT_BASE}/Src/EventManager EventManager)
list(APPEND LINK_LIB_LIST "EventManager")

add_subdirectory(${PROJECT_BASE}/Src/Apps/Src/reporter reporter)
list(APPEND LINK_LIB_LIST "reporter")

if(USE_FIRA)
  add_subdirectory(${PROJECT_BASE}/Src/Apps/Src/fira AppFira)
  target_link_libraries(fira PUBLIC EventManager)
  list(APPEND LINK_LIB_LIST "fira")
endif()

add_subdirectory(${PROJECT_COMMON}/src/vota vota)
list(APPEND LINK_LIB_LIST "vota")

list(APPEND STATIC_LINK_LIB_LIST "uwbstack_core")

foreach(lib ${LINK_LIB_LIST})
  target_link_libraries(${EXECUTABLE} ${lib})
endforeach(lib in)

foreach(lib ${STATIC_LINK_LIB_LIST})
  target_link_libraries(${EXECUTABLE} ${lib})
endforeach(lib in)

target_link_libraries(${EXECUTABLE} -Wl,--no-whole-archive c m nosys)

# SoftDeviceS140 is used only to include the S140 SoftDevice in generated hex.
add_library(SoftDeviceS140 STATIC ${PROJECT_COMMON}/src/s140_nrf52_7.2.0_softdevice.c)
target_link_libraries(${EXECUTABLE} -Wl,--whole-archive SoftDeviceS140 -Wl,--no-whole-archive)

add_custom_command(
  TARGET ${PROJECT_NAME}.elf
  POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.hex
  COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.bin
  COMMAND ${CMAKE_OBJCOPY} -R .soft_device -R .l1_config_persist_storage_sha256 -R .l1_config_persist_storage -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}-app_only.hex
)

set(CONFIG_SOC_PROTECT 0)
