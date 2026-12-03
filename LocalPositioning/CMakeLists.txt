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


# LocalPositioning_rtos: lo mismo repartido en tareas de FreeRTOS SMP (aparte, los
# programas de arriba no cambian). Se salta si no hay un kernel con el puerto de la placa.
if(NOT FREERTOS_KERNEL_PATH AND EXISTS ${CMAKE_CURRENT_LIST_DIR}/../../FreeRTOS-Kernel/tasks.c)
    get_filename_component(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/../../FreeRTOS-Kernel REALPATH)
endif()
if(PICO_PLATFORM STREQUAL "rp2040")
    set(RTOS_PORT_DIR RP2040)
else()
    set(RTOS_PORT_DIR RP2350_ARM_NTZ)
endif()
set(RTOS_IMPORT "")
foreach(d portable/ThirdParty/GCC portable/ThirdParty/Community-Supported-Ports/GCC)
    set(f ${FREERTOS_KERNEL_PATH}/${d}/${RTOS_PORT_DIR}/FreeRTOS_Kernel_import.cmake)
    if(NOT RTOS_IMPORT AND FREERTOS_KERNEL_PATH AND EXISTS ${f})
        set(RTOS_IMPORT ${f})
    endif()
endforeach()
if(RTOS_IMPORT)
    set(FREERTOS_CONFIG_FILE_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/rtos)
    include(${RTOS_IMPORT})
    add_executable(LocalPositioning_rtos LocalPositioning_rtos.c mcp2515.c
            ${MIC_DIR}/detector.c
            ${MIC_DIR}/adquisicion.c
            ${MIC_DIR}/goertzel.c
            ${MIC_DIR}/filtros.c)
    pico_set_program_name(LocalPositioning_rtos "LocalPositioning_rtos")
    pico_enable_stdio_uart(LocalPositioning_rtos 0)
    pico_enable_stdio_usb(LocalPositioning_rtos 1)
    target_compile_definitions(LocalPositioning_rtos PRIVATE ADQ_HOOK_ISR=1)
    # rtos va primero para que se use su lwipopts.h
    target_include_directories(LocalPositioning_rtos BEFORE PRIVATE
            ${CMAKE_CURRENT_LIST_DIR}/rtos ${CMAKE_CURRENT_LIST_DIR} ${MIC_DIR})
    target_link_libraries(LocalPositioning_rtos pico_stdlib hardware_spi hardware_adc
            hardware_dma hardware_irq pico_cyw43_arch_lwip_sys_freertos FreeRTOS-Kernel-Heap4)
    pico_add_extra_outputs(LocalPositioning_rtos)
else()
    message(STATUS "FreeRTOS-Kernel sin puerto ${RTOS_PORT_DIR}: no se compila LocalPositioning_rtos")
endif()
