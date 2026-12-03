# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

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

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(LocalPositioning C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

# el microfono corre en el nucleo 1; sus archivos estan en ../Microfono
set(MIC_DIR ${CMAKE_CURRENT_LIST_DIR}/../Microfono)
# LocalPositioning       programa normal
# LocalPositioning_demo  igual, pero imprime las lineas [TASK] (TASK_LOG=1)
foreach(t LocalPositioning LocalPositioning_demo)
add_executable(${t} LocalPositioning.c mcp2515.c
        ${MIC_DIR}/detector.c
        ${MIC_DIR}/adquisicion.c
        ${MIC_DIR}/goertzel.c
        ${MIC_DIR}/filtros.c)

pico_set_program_name(${t} "${t}")
pico_set_program_version(${t} "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(${t} 0)
pico_enable_stdio_usb(${t} 1)

# Add the standard library to the build
target_link_libraries(${t}
        pico_stdlib
        pico_multicore
        hardware_spi
        hardware_adc
        hardware_dma
        hardware_irq)

# Add the standard include files to the build
target_include_directories(${t} PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${MIC_DIR}
)

# Add any user requested libraries
target_link_libraries(${t}
        pico_cyw43_arch_lwip_threadsafe_background
        )

pico_add_extra_outputs(${t})
endforeach()
target_compile_definitions(LocalPositioning_demo PRIVATE TASK_LOG=1)

