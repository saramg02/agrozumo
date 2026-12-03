# Modulo del microfono: Pico 2W con MAX4466 -> filtros + Goertzel -> CAN al Zumo

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(Microfono C CXX ASM)

pico_sdk_init()

add_executable(Microfono
        main.c
        detector.c
        adquisicion.c
        goertzel.c
        fft.c
        filtros.c
        mcp2515.c)

pico_set_program_name(Microfono "Microfono")
pico_set_program_version(Microfono "0.1")

# salida por USB
pico_enable_stdio_uart(Microfono 0)
pico_enable_stdio_usb(Microfono 1)

target_link_libraries(Microfono
        pico_stdlib
        hardware_adc
        hardware_dma
        hardware_irq
        hardware_spi)

target_include_directories(Microfono PRIVATE ${CMAKE_CURRENT_LIST_DIR})

pico_add_extra_outputs(Microfono)
