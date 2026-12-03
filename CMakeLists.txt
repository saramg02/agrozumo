# Compila todos los programas del repositorio con un solo comando.
# Cada carpeta se configura aparte porque usan placas distintas
# (Pico 2W, Zumo 2040 y Pico), y sus CMakeLists.txt no se tocan.
# Los .uf2 quedan juntos en build/uf2

cmake_minimum_required(VERSION 3.13)
project(repoZumo NONE)
include(ExternalProject)

# que git ignore la carpeta de compilacion
file(WRITE ${CMAKE_BINARY_DIR}/.gitignore "*\n")
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/uf2)

foreach(p zumo LocalPositioning Microfono ZumoReflectanceStage1)
    ExternalProject_Add(${p}
        SOURCE_DIR ${CMAKE_CURRENT_LIST_DIR}/${p}
        BINARY_DIR ${CMAKE_BINARY_DIR}/${p}
        CMAKE_ARGS -DCMAKE_BUILD_TYPE=Release -DCMAKE_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}
        BUILD_ALWAYS 1
        INSTALL_COMMAND ${CMAKE_COMMAND} -DDE=<BINARY_DIR> -DA=${CMAKE_BINARY_DIR}/uf2
                        -P ${CMAKE_CURRENT_LIST_DIR}/copiar_uf2.cmake)
endforeach()
