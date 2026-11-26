cmake_minimum_required(VERSION 3.22)
project(Mcontroller-v7-firmware LANGUAGES C CXX ASM)

# Source roots from the CubeIDE Debug configuration.
foreach(dir IN ITEMS Clibrary Core Cpplibrary Drivers FATFS Maincontroller Middlewares Modules USB_DEVICE)
    file(GLOB_RECURSE sources CONFIGURE_DEPENDS
        "${dir}/*.c" "${dir}/*.cpp" "${dir}/*.s" "${dir}/*.S")
    list(APPEND firmware_sources ${sources})
endforeach()
add_executable(${PROJECT_NAME} ${firmware_sources})
set_target_properties(${PROJECT_NAME} PROPERTIES SUFFIX ".elf" C_STANDARD 11 CXX_STANDARD 14)

target_include_directories(${PROJECT_NAME} PRIVATE
    Core/Inc Clibrary/include Cpplibrary/include Maincontroller/inc Modules/Inc
    Drivers/STM32H7xx_HAL_Driver/Inc Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Include Drivers/CMSIS/Device/ST/STM32H7xx/Include
    USB_DEVICE/App USB_DEVICE/Target FATFS/App FATFS/Target
    Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
    Middlewares/Third_Party/FreeRTOS/Source/include
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
    Middlewares/Third_Party/FatFs/src Middlewares/Third_Party/mavlink)
target_compile_definitions(${PROJECT_NAME} PRIVATE
    $<$<CONFIG:Debug>:DEBUG> STM32H743xx USE_HAL_DRIVER USE_PWR_LDO_SUPPLY)
set(cpu_flags -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)
target_compile_options(${PROJECT_NAME} PRIVATE ${cpu_flags} --specs=nano.specs
    -ffunction-sections -fdata-sections -Wall $<$<CONFIG:Debug>:-g3>
    "$<$<COMPILE_LANGUAGE:ASM>:-x;assembler-with-cpp>"
    "$<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti;-fno-use-cxa-atexit>")

set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/STM32H743VITX_FLASH.ld")
set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${linker_script}")
target_link_options(${PROJECT_NAME} PRIVATE ${cpu_flags} "-T${linker_script}"
    --specs=nano.specs --specs=nosys.specs -static
    -Wl,-u,_printf_float -Wl,-u,_scanf_float -Wl,--gc-sections
    "-Wl,-Map=${PROJECT_NAME}.map" -Wl,--print-memory-usage)
target_link_libraries(${PROJECT_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/libMcontroller-v7-FanciSwarm.a"
    -Wl,--start-group c m stdc++ supc++ -Wl,--end-group)

add_custom_command(OUTPUT "${PROJECT_NAME}.hex" "${PROJECT_NAME}.bin"
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${PROJECT_NAME}>" "${PROJECT_NAME}.hex"
    COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:${PROJECT_NAME}>" "${PROJECT_NAME}.bin"
    DEPENDS ${PROJECT_NAME} VERBATIM)
add_custom_target(firmware ALL DEPENDS "${PROJECT_NAME}.hex" "${PROJECT_NAME}.bin")
