cmake_minimum_required(VERSION 3.22)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    include(../cmake/arm-gcc.cmake)
    project(H7_heavy_rtos LANGUAGES C CXX ASM)
    include(../cmake/firmware.cmake)
endif()

h7_add_firmware(H7_chassis BOARD_ROLE_CHASSIS)
