# Each board compiles Common with its own role, HAL headers and object directory.
function(h7_add_firmware name role)
    if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
        # Preserve existing standalone CLion and OpenOCD target names.
        set(name H7_heavy_rtos)
    endif()
    set(target "${name}.elf")
    # Normalize before passing -I paths to ARM GCC. On Windows, '..' can
    # produce //?/C:/... depfile entries that break the next MinGW Make build.
    get_filename_component(common "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../Common" ABSOLUTE)
    set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723VGTX_FLASH.ld")

    # Limit discovery to this board's CubeMX trees. Never scan the repository root.
    file(GLOB_RECURSE platform CONFIGURE_DEPENDS
        Core/*.c Core/*.h Core/*.s
        Drivers/*.c Drivers/*.h
        Middlewares/*.c Middlewares/*.h
        USB_DEVICE/*.c USB_DEVICE/*.h)
    file(GLOB_RECURSE application CONFIGURE_DEPENDS
        "${common}/Algorithm/*.c" "${common}/Algorithm/*.h"
        "${common}/Module/*.c" "${common}/Module/*.h"
        "${common}/Task/*.c" "${common}/Task/*.h")

    add_executable(${target} ${platform} ${application} "${linker_script}")
    set_target_properties(${target} PROPERTIES
        C_STANDARD 11 CXX_STANDARD 17 LINK_DEPENDS "${linker_script}")
    target_compile_definitions(${target} PRIVATE
        BOARD_ROLE=${role} DEBUG USE_PWR_LDO_SUPPLY USE_HAL_DRIVER STM32H723xx)

    set(includes "${common}")
    foreach(source IN LISTS application)
        if(source MATCHES "[.]h$")
            get_filename_component(dir "${source}" DIRECTORY)
            list(APPEND includes "${dir}")
        endif()
    endforeach()
    list(REMOVE_DUPLICATES includes)
    target_include_directories(${target} PRIVATE
        Core/Inc USB_DEVICE/App USB_DEVICE/Target
        Drivers/STM32H7xx_HAL_Driver/Inc Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
        Middlewares/ST/STM32_USB_Device_Library/Core/Inc
        Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
        Drivers/CMSIS/Device/ST/STM32H7xx/Include Drivers/CMSIS/Include
        Middlewares/Third_Party/FreeRTOS/Source/include
        Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS
        Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
        Middlewares/ST/ARM/DSP/Inc
        ${includes})

    set(cpu -mfloat-abi=hard -mfpu=fpv5-d16 -mcpu=cortex-m7 -mthumb -mthumb-interwork)
    target_compile_options(${target} PRIVATE ${cpu}
        -ffunction-sections -fdata-sections -fno-common -fmessage-length=0
        "$<$<COMPILE_LANGUAGE:ASM>:-x;assembler-with-cpp>"
        "$<$<CONFIG:Release>:-Ofast>"
        "$<$<CONFIG:RelWithDebInfo>:-Ofast;-g>"
        "$<$<CONFIG:MinSizeRel>:-Os>"
        "$<$<NOT:$<CONFIG:Release,RelWithDebInfo,MinSizeRel>>:-Og;-g>")
    target_link_options(${target} PRIVATE ${cpu}
        "-Wl,-gc-sections,--print-memory-usage,-Map=${CMAKE_CURRENT_BINARY_DIR}/${name}.map"
        -T "${linker_script}")
    target_link_libraries(${target} PRIVATE m)

    set(hex "${CMAKE_CURRENT_BINARY_DIR}/${name}.hex")
    set(bin "${CMAKE_CURRENT_BINARY_DIR}/${name}.bin")
    add_custom_command(TARGET ${target} POST_BUILD
        BYPRODUCTS "${hex}" "${bin}"
        COMMAND "${H7_OBJCOPY}" -Oihex $<TARGET_FILE:${target}> "${hex}"
        COMMAND "${H7_OBJCOPY}" -Obinary $<TARGET_FILE:${target}> "${bin}"
        VERBATIM)
endfunction()
