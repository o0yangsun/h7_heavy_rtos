cmake_minimum_required(VERSION 3.22)
include(cmake/arm-gcc.cmake)
project(H7_heavy_rtos LANGUAGES C CXX ASM)

include(cmake/firmware.cmake)
add_subdirectory(Chassis)
add_subdirectory(Gimbal)
