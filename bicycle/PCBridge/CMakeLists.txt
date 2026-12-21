cmake_minimum_required(VERSION 3.22)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(CMAKE_SYSTEM_NAME Generic)
    set(CMAKE_SYSTEM_PROCESSOR arm)
    set(CMAKE_C_COMPILER arm-none-eabi-gcc)
    set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
    set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
    project(board_pc_inputs LANGUAGES C ASM)
endif()
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
get_filename_component(BICYCLE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(HAL "${BICYCLE_ROOT}/Drivers/STM32F1xx_HAL_Driver")
add_executable(board_pc_inputs
    main.c
    "${BICYCLE_ROOT}/startup_stm32f103xe.s"
    "${BICYCLE_ROOT}/Core/Src/system_stm32f1xx.c"
    "${BICYCLE_ROOT}/Core/Src/syscalls.c" "${BICYCLE_ROOT}/Core/Src/sysmem.c")
foreach(module hal hal_cortex hal_gpio hal_rcc hal_rcc_ex hal_dma hal_uart hal_i2c hal_adc hal_adc_ex hal_iwdg)
    target_sources(board_pc_inputs PRIVATE "${HAL}/Src/stm32f1xx_${module}.c")
endforeach()
set_target_properties(board_pc_inputs PROPERTIES SUFFIX ".elf")
target_include_directories(board_pc_inputs PRIVATE
    "${BICYCLE_ROOT}/Bringup" "${BICYCLE_ROOT}/Integrated" "${BICYCLE_ROOT}/Core/Inc" "${HAL}/Inc" "${HAL}/Inc/Legacy"
    "${BICYCLE_ROOT}/Drivers/CMSIS/Include" "${BICYCLE_ROOT}/Drivers/CMSIS/Device/ST/STM32F1xx/Include")
target_compile_definitions(board_pc_inputs PRIVATE USE_HAL_DRIVER STM32F103xE
    HAL_UART_MODULE_ENABLED HAL_IWDG_MODULE_ENABLED HSE_VALUE=8000000U)
target_compile_options(board_pc_inputs PRIVATE -mcpu=cortex-m3 -mthumb -Og -g3
    -Wall -Wextra -Werror -ffunction-sections -fdata-sections -fstack-usage)
target_link_options(board_pc_inputs PRIVATE -mcpu=cortex-m3 -mthumb
    -Wl,--gc-sections -Wl,--print-memory-usage
    -u _printf_float "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/board_pc_inputs.map")
# Cube's root toolchain already supplies these. GCC rejects duplicate nano.specs,
# and the linker must not evaluate the memory layout twice.
if(NOT CMAKE_EXE_LINKER_FLAGS MATCHES "--specs=nano[.]specs")
    target_link_options(board_pc_inputs PRIVATE --specs=nano.specs)
endif()
if(NOT CMAKE_EXE_LINKER_FLAGS MATCHES "STM32F103xx_FLASH[.]ld")
    include("${BICYCLE_ROOT}/cmake/memory-layout.cmake")
    target_link_options(board_pc_inputs PRIVATE "-T${BICYCLE_LD}")
    set_property(TARGET board_pc_inputs APPEND PROPERTY LINK_DEPENDS "${BICYCLE_LD}")
endif()
target_link_libraries(board_pc_inputs PRIVATE m)
find_program(ARM_OBJCOPY arm-none-eabi-objcopy REQUIRED)
add_custom_command(TARGET board_pc_inputs POST_BUILD
    COMMAND "${ARM_OBJCOPY}" -O ihex "$<TARGET_FILE:board_pc_inputs>" "${CMAKE_CURRENT_BINARY_DIR}/board_pc_inputs.hex"
    COMMAND "${ARM_OBJCOPY}" -O binary "$<TARGET_FILE:board_pc_inputs>" "${CMAKE_CURRENT_BINARY_DIR}/board_pc_inputs.bin"
    VERBATIM)
