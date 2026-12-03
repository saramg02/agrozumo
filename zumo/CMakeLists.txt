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
set(PICO_BOARD pololu_zumo_2040_robot CACHE STRING "Board type")

# cambiar si la libreria de pololu esta en otra carpeta
set(ZUMO_LIB ${CMAKE_CURRENT_LIST_DIR}/pololu_zumo_2040_robot CACHE PATH "Pololu library")

include(pico_sdk_import.cmake)
project(zumo_waypoints C CXX ASM)
pico_sdk_init()

add_subdirectory(${ZUMO_LIB} pololu_zumo_2040_robot)

# programas que usan la camara por CAN:
#   zumo_parte_a   parte A, avanza 50 cm
#   zumo_capturar  parte B, imprime los waypoints para waypoints.h
#   zumo_waypoints partes C y D, vuelta completa
add_executable(zumo_waypoints main.c route.c camera.c mcp2515.c)
add_executable(zumo_parte_a main.c route.c camera.c mcp2515.c)
target_compile_definitions(zumo_parte_a PRIVATE SOLO_PARTE_A=1)
add_executable(zumo_capturar capturar.c route.c camera.c mcp2515.c)
foreach(t zumo_waypoints zumo_parte_a zumo_capturar)
    target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_LIST_DIR})
    target_link_libraries(${t} pico_stdlib hardware_spi pololu_zumo_2040_robot)
    pico_enable_stdio_usb(${t} 1)
    pico_enable_stdio_uart(${t} 0)
    pico_add_extra_outputs(${t})
endforeach()

# parte D rapida: encoders + giroscopio, pure pursuit y perfil de velocidad
#   zumo_rapido    vuelta completa, main.c no se toca
add_executable(zumo_rapido main_rapido.c pista.c estimador.c control_giro.c sensores.c route.c camera.c mcp2515.c)
target_include_directories(zumo_rapido PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(zumo_rapido pico_stdlib hardware_spi hardware_i2c pololu_zumo_2040_robot)
pico_enable_stdio_usb(zumo_rapido 1)
pico_enable_stdio_uart(zumo_rapido 0)
pico_add_extra_outputs(zumo_rapido)

# mision completa: espera el tono en el granero, Dijkstra al campo, rutina del campo
# (A = vuelta verde, B = fertilizacion por zonas en el gris) y regreso al granero
# campo A usa la vuelta rapida (VUELTA_RAPIDA en mision.h)
add_executable(zumo_mision main_mision.c dijkstra.c fertilizar.c route.c camera.c mcp2515.c
        vuelta_rapida.c pista.c estimador.c control_giro.c sensores.c zumbador.c)
target_include_directories(zumo_mision PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(zumo_mision pico_stdlib hardware_spi hardware_i2c hardware_pwm hardware_clocks pololu_zumo_2040_robot)
pico_enable_stdio_usb(zumo_mision 1)
pico_enable_stdio_uart(zumo_mision 0)
pico_add_extra_outputs(zumo_mision)

# zumo_mision_demo: la misma mision, pero imprime las lineas [TASK] (TASK_LOG=1)
get_target_property(FUENTES_MISION zumo_mision SOURCES)
add_executable(zumo_mision_demo ${FUENTES_MISION})
target_compile_definitions(zumo_mision_demo PRIVATE TASK_LOG=1)
target_include_directories(zumo_mision_demo PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(zumo_mision_demo pico_stdlib hardware_spi hardware_i2c hardware_pwm hardware_clocks pololu_zumo_2040_robot)
pico_enable_stdio_usb(zumo_mision_demo 1)
pico_enable_stdio_uart(zumo_mision_demo 0)
pico_add_extra_outputs(zumo_mision_demo)

# prueba simple del microfono: recibe el campo (tono) por CAN desde la Pico 2W y se mueve
add_executable(zumo_microfono main_microfono.c mcp2515.c)
target_include_directories(zumo_microfono PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(zumo_microfono pico_stdlib hardware_spi pololu_zumo_2040_robot)
pico_enable_stdio_usb(zumo_microfono 1)
pico_enable_stdio_uart(zumo_microfono 0)
pico_add_extra_outputs(zumo_microfono)

# medicion del angulo alfa (parte E)
add_executable(alpha_angle alpha_angle.c)
target_include_directories(alpha_angle PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(alpha_angle pico_stdlib pololu_zumo_2040_robot)
pico_enable_stdio_usb(alpha_angle 1)
pico_enable_stdio_uart(alpha_angle 0)
pico_add_extra_outputs(alpha_angle)

# zumo_mision_rtos: la misma mision repartida en tareas de FreeRTOS (aparte, los
# programas de arriba no cambian). Se salta si no esta el kernel.
if(NOT FREERTOS_KERNEL_PATH)
    foreach(d ${CMAKE_CURRENT_LIST_DIR}/../../FreeRTOS-Kernel
              ${CMAKE_CURRENT_LIST_DIR}/../../rp2040-freertos-smp-labs/template_project/FreeRTOS-Kernel)
        if(NOT FREERTOS_KERNEL_PATH AND EXISTS ${d}/tasks.c)
            get_filename_component(FREERTOS_KERNEL_PATH ${d} REALPATH)
        endif()
    endforeach()
endif()
set(RTOS_PORT ${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2040)
if(FREERTOS_KERNEL_PATH AND EXISTS ${RTOS_PORT}/FreeRTOS_Kernel_import.cmake)
    set(FREERTOS_CONFIG_FILE_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/rtos)
    include(${RTOS_PORT}/FreeRTOS_Kernel_import.cmake)
    set(FUENTES_RTOS ${FUENTES_MISION})
    list(REMOVE_ITEM FUENTES_RTOS main_mision.c)
    add_executable(zumo_mision_rtos main_mision_rtos.c ${FUENTES_RTOS})
    target_include_directories(zumo_mision_rtos PRIVATE ${CMAKE_CURRENT_LIST_DIR})
    target_link_libraries(zumo_mision_rtos pico_stdlib hardware_spi hardware_i2c hardware_pwm
            hardware_clocks pololu_zumo_2040_robot FreeRTOS-Kernel-Heap4)
    pico_enable_stdio_usb(zumo_mision_rtos 1)
    pico_enable_stdio_uart(zumo_mision_rtos 0)
    pico_add_extra_outputs(zumo_mision_rtos)
else()
    message(STATUS "FreeRTOS-Kernel no encontrado: no se compila zumo_mision_rtos")
endif()
