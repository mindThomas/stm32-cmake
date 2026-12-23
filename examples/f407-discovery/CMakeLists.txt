# Bare-metal examples for the STM32F4 Discovery (STM32F407VG): no RTOS, no heap, no exceptions, no RTTI.
#
#   export STM32_TOOLCHAIN_PATH=<folder of the Arm GNU Toolchain, the one that contains bin/>
#   cmake --preset release && cmake --build --preset release
cmake_minimum_required(VERSION 3.21)

set(STM32_LIBRARIES_PATH
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../STM32-libraries"
    CACHE PATH "Checkout of STM32-libraries with the bare-metal STM32F4 classes")
if(NOT EXISTS "${STM32_LIBRARIES_PATH}/versions.cmake")
    message(FATAL_ERROR "STM32-libraries not found in '${STM32_LIBRARIES_PATH}'. Set STM32_LIBRARIES_PATH.")
endif()

include(${STM32_LIBRARIES_PATH}/versions.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/stm32.cmake)

project(f407-discovery C CXX ASM)

find_package(CMSIS COMPONENTS STM32F407VG REQUIRED)
find_package(HAL COMPONENTS STM32F4 REQUIRED)
add_subdirectory(${STM32_LIBRARIES_PATH} stm32-libraries)

add_library(Board INTERFACE)
target_sources(Board INTERFACE board/Board.cpp)
target_include_directories(Board INTERFACE board)
target_compile_definitions(Board INTERFACE HSE_VALUE=8000000) # crystal X2, UM1472
target_link_libraries(
    Board
    INTERFACE HAL::STM32::F4::RCC
              HAL::STM32::F4::RCCEx
              HAL::STM32::F4::PWR
              HAL::STM32::F4::FLASH
              HAL::STM32::F4::GPIO
              HAL::STM32::F4::CORTEX
              CMSIS::STM32::F407VG
              STM32::Nano
              DefaultInterrupts
              STM32F4_IO
              STM32F4_SPIMaster) # Board::Init() deselects the IMUs

# add_example(<name> <STM32-libraries that it uses>...)
function(add_example NAME)
    add_executable(${NAME} ${NAME}/main.cpp)
    target_link_libraries(${NAME} Board ${ARGN})
    enable_option(${NAME} DefaultInterrupts SYSTICK) # SysTick_Handler for the HAL
    # Only for our own code: the HAL is not free of these warnings
    set_source_files_properties(
        ${NAME}/main.cpp board/Board.cpp
        PROPERTIES COMPILE_OPTIONS
                   "-Wall;-Wextra;-Wdouble-promotion;-Wfloat-conversion;-Wstack-usage=512")
    stm32_assert_no_heap(${NAME})
endfunction()

add_example(blinky)
add_example(can_loopback STM32F4_CANBus STM32F4_CycleTimer)
add_example(
    peripherals
    STM32F4_CANBus
    STM32F4_CycleTimer
    STM32F4_SPISlave
    STM32F4_UARTDMA
    STM32F4_ADCInput)
