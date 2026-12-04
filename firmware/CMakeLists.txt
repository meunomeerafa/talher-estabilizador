cmake_minimum_required(VERSION 3.13)

# Placa: pico (RP2040). O port FreeRTOS usado aqui é o do RP2040.
set(PICO_BOARD pico CACHE STRING "Placa")

# ---- pico-sdk: usa PICO_SDK_PATH, ou baixa sozinho com -DPICO_SDK_FETCH_FROM_GIT=ON ----
include(pico_sdk_import.cmake)

# ---- FreeRTOS-Kernel: usa FREERTOS_KERNEL_PATH (variável ou ambiente), ./lib/FreeRTOS-Kernel, ou baixa ----
if (NOT FREERTOS_KERNEL_PATH AND DEFINED ENV{FREERTOS_KERNEL_PATH})
    set(FREERTOS_KERNEL_PATH $ENV{FREERTOS_KERNEL_PATH})
endif()
if (NOT FREERTOS_KERNEL_PATH AND EXISTS ${CMAKE_CURRENT_LIST_DIR}/lib/FreeRTOS-Kernel/tasks.c)
    set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/lib/FreeRTOS-Kernel)
endif()
if (NOT FREERTOS_KERNEL_PATH)
    message(STATUS "FreeRTOS-Kernel não encontrado: baixando V11.1.0 do GitHub")
    include(FetchContent)
    FetchContent_Declare(freertos_kernel
        GIT_REPOSITORY https://github.com/FreeRTOS/FreeRTOS-Kernel.git
        GIT_TAG        V11.1.0
        GIT_SHALLOW    TRUE)
    FetchContent_GetProperties(freertos_kernel)
    if (NOT freertos_kernel_POPULATED)
        FetchContent_Populate(freertos_kernel)
    endif()
    set(FREERTOS_KERNEL_PATH ${freertos_kernel_SOURCE_DIR})
endif()
include(FreeRTOS_Kernel_import.cmake)

project(colher_rtos C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(colher_rtos
    src/main.c
    src/shared.c
    src/calib.c
    src/drivers.c
    src/attitude.c
    src/tasks.c
    src/comm.c
    src/diag.c
    src/autocal.c
    src/ai_features.c
    src/ai.c
)
target_include_directories(colher_rtos PRIVATE ${CMAKE_CURRENT_LIST_DIR}/config ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_options(colher_rtos PRIVATE -Wall -Wextra -Wno-unused-parameter)
# terminal funciona mesmo em monitores seriais que não ativam DTR (senão o Pico não envia nem lê nada)
target_compile_definitions(colher_rtos PRIVATE PICO_STDIO_USB_CONNECTION_WITHOUT_DTR=1 FW_VERSION=\"2.6\")

target_link_libraries(colher_rtos
    pico_stdlib
    pico_flash
    hardware_i2c
    hardware_pwm
    hardware_adc
    hardware_flash
    hardware_watchdog
    FreeRTOS-Kernel
    FreeRTOS-Kernel-Heap4
)

option(COLHER_EMU_SINGLE_CORE "Build de teste para emulador de 1 núcleo" OFF)
if (COLHER_EMU_SINGLE_CORE)
    target_compile_definitions(colher_rtos PRIVATE COLHER_SINGLE_CORE=1)
endif()

pico_set_program_name(colher_rtos "Colher estabilizadora")
pico_enable_stdio_usb(colher_rtos 1)
pico_enable_stdio_uart(colher_rtos 0)
pico_add_extra_outputs(colher_rtos)    # gera colher_rtos.uf2
