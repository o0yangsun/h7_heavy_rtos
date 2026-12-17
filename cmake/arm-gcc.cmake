# Load before project() in both the dual-board and standalone CLion projects.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_VERSION 1)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(ARM_GCC_BIN "" CACHE PATH "Directory containing arm-none-eabi-gcc")
find_program(H7_GCC arm-none-eabi-gcc HINTS "${ARM_GCC_BIN}" REQUIRED)
get_filename_component(_bin "${H7_GCC}" DIRECTORY)
find_program(H7_GXX arm-none-eabi-g++ HINTS "${_bin}" REQUIRED)
find_program(H7_OBJCOPY arm-none-eabi-objcopy HINTS "${_bin}" REQUIRED)
set(CMAKE_C_COMPILER "${H7_GCC}")
set(CMAKE_CXX_COMPILER "${H7_GXX}")
set(CMAKE_ASM_COMPILER "${H7_GCC}")
