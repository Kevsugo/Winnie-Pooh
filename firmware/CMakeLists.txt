cmake_minimum_required(VERSION 3.13)

# Requires a locally installed Raspberry Pi Pico SDK.
if(NOT DEFINED ENV{PICO_SDK_PATH} AND NOT DEFINED PICO_SDK_PATH)
    message(FATAL_ERROR "Set PICO_SDK_PATH to your Pico SDK directory")
endif()
if(DEFINED PICO_SDK_PATH)
    include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")
else()
    include("$ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake")
endif()
project(seguidor_linea C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(seguidor_linea seguidor_linea.c)
target_link_libraries(seguidor_linea
    pico_stdlib pico_multicore hardware_gpio hardware_adc hardware_pwm
    hardware_clocks hardware_sync hardware_uart hardware_flash pico_flash m
)
target_compile_definitions(seguidor_linea PRIVATE PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64)
pico_enable_stdio_usb(seguidor_linea 1)
pico_enable_stdio_uart(seguidor_linea 0)
pico_add_extra_outputs(seguidor_linea)
