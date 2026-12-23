/* Copyright (C) 2026- Thomas Jespersen, TKJ Electronics. All rights reserved.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the MIT License
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the MIT License for further details.
 *
 * Contact information
 * ------------------------------------------
 * Thomas Jespersen, TKJ Electronics
 * Web      :  http://www.tkjelectronics.dk
 * e-mail   :  thomasj@tkjelectronics.dk
 * ------------------------------------------
 */

#pragma once

/* STM32F4 Discovery (STM32F407VG): the only file with pin numbers and clock settings.
 *
 * Sources: UM1472 rev 9 (board user manual), table 7 "MCU pin description versus board function"; DS8626 rev 12
 * (STM32F407 datasheet), table 9 "Alternate function mapping"; RM0090 rev 23 (reference manual), DMA request mapping.
 *
 * Taken by parts on the board and therefore not used here:
 *   accelerometer  PA5 PA6 PA7 PE0 PE1 PE3 (SPI1)
 *   audio codec    PA4 PB6 PB9 PC7 PC10 PC12 PD4
 *   microphone     PB10 (clock) PC3 (data)      see IMU_PINS
 *   USB            PA9 PA10 PA11 PA12 PC0 PD5
 *   debugger       PA13 PA14, and PB3 for the trace output (SWO)     see HOST_PINS
 * None of these depend on the revision of the board (MB997B to MB997G) as far as table 7 shows. The revision does
 * matter for the debugger: its serial port exists from MB997D (ST-LINK/V2-A) and is not wired to the STM32F407.
 */

#include <stm32f4xx_hal.h>

#include <CANBus/CANBitTiming.hpp>
#include <SPIMaster/SPIMaster.hpp>
#include <SPISlave/SPISlave.hpp>
#include <UARTDMA/UARTDMA.hpp>

// These two need HAL drivers that the build only enables for programs that link the class
#ifdef HAL_CAN_MODULE_ENABLED
#include <CANBus/CANBus.hpp>
#endif
#ifdef HAL_ADC_MODULE_ENABLED
#include <ADCInput/ADCInput.hpp>
#endif

namespace Board {

// Clocks, set by InitClocks(). The crystal X2 is 8 MHz (UM1472, "OSC clock supply"), HSE_VALUE in the CMake file.
constexpr uint32_t SYSTEM_CLOCK = 168000000;
constexpr uint32_t APB1_CLOCK   = 42000000; // CAN, SPI2, SPI3, USART2 (timers run at twice this clock)
constexpr uint32_t APB2_CLOCK   = 84000000; // ADC (timers run at twice this clock)

constexpr uint32_t CAN_BITRATE = 1000000; // the motors
static_assert(CANBitTiming::Calculate(APB1_CLOCK, CAN_BITRATE).valid, "CAN bitrate does not fit the clock");

// LEDs (active high) and the user button (high when pressed)
struct pin_t {
    GPIO_TypeDef* port;
    uint32_t      pin;
};
using led_t = pin_t;
const led_t LED_GREEN  = {GPIOD, GPIO_PIN_12};
const led_t LED_ORANGE = {GPIOD, GPIO_PIN_13};
const led_t LED_RED    = {GPIOD, GPIO_PIN_14};
const led_t LED_BLUE   = {GPIOD, GPIO_PIN_15};
const pin_t BUTTON     = {GPIOA, GPIO_PIN_0};

#ifdef HAL_CAN_MODULE_ENABLED
// CAN buses, each through a transceiver with 3.3 V logic. RX, TX
const CANBus::pins_t CAN1_PINS = {GPIOD, GPIO_PIN_0, GPIOD, GPIO_PIN_1};   // P2-36, P2-33
const CANBus::pins_t CAN2_PINS = {GPIOB, GPIO_PIN_12, GPIOB, GPIO_PIN_13}; // P1-36, P1-37
#endif

// Link to the Jetson, SPI3 slave. PB3 is also SWO, so trace output through the debugger is not available (solder
// bridge SB12 connects it; open it if the debugger loads the clock line). SWD debugging itself is not affected.
const SPISlave::pins_t HOST_PINS = {
  {GPIOB, GPIO_PIN_3},  // SCK,  P2-28
  {GPIOB, GPIO_PIN_4},  // MISO, P2-25
  {GPIOB, GPIO_PIN_5},  // MOSI, P2-26
  {GPIOA, GPIO_PIN_15}, // NSS,  P2-40
};
// Status lines to the Jetson, high = ready / OK. Init() drives both low, the safe state.
const pin_t STATE_READY = {GPIOD, GPIO_PIN_2}; // P2-34, to header pin 29
const pin_t ESTOP_OK    = {GPIOD, GPIO_PIN_6}; // P2-30, to header pin 31

// High when the motors have power (behind the e-stop): VBUS through 100 k / 18 k, so 3.84 V at 25.2 V. That needs a
// 5 V tolerant pin (PD3 is), which must stay a digital input. It reads high for certain above 13.8 V (0.7 x 3 V).
const pin_t MOTOR_POWER_PRESENT = {GPIOD, GPIO_PIN_3}; // P2-31

// Both IMUs share SPI2 (master) with a chip select each. The BMI088 allows at most 10 MHz, and 42 MHz / 4 = 10.5 MHz
// is too fast, so IMU_MAX_CLOCK gives 42 MHz / 8 = 5.25 MHz. PB10 also clocks the microphone on the board. That is an input of the microphone, but it makes the
// microphone drive PC3, so leave PC3 unconnected. (PB13, the other SCK pin, is needed for CAN2.)
const SPIMaster::pins_t IMU_PINS = {
  {GPIOB, GPIO_PIN_10}, // SCK,  P1-34
  {GPIOB, GPIO_PIN_14}, // MISO, P1-38
  {GPIOB, GPIO_PIN_15}, // MOSI, P1-39
};
constexpr uint32_t     IMU_MAX_CLOCK    = 10000000;
const SPIMaster::pin_t BMI088_CS_ACCEL  = {GPIOE, GPIO_PIN_10}; // P1-28
const SPIMaster::pin_t BMI088_CS_GYRO   = {GPIOE, GPIO_PIN_12}; // P1-30
const SPIMaster::pin_t LSM6DSV16X_CS    = {GPIOE, GPIO_PIN_8};  // P1-26
const pin_t            BMI088_INT_ACCEL = {GPIOE, GPIO_PIN_7};  // P1-25
const pin_t            BMI088_INT_GYRO  = {GPIOE, GPIO_PIN_9};  // P1-27
const pin_t            LSM6DSV16X_INT1  = {GPIOE, GPIO_PIN_11}; // P1-29, shares its interrupt vector with the host NSS

// Debug output, USART2 (the USART that UM1472 suggests for a serial connection). TX, RX
const UARTDMA::pins_t UART_PINS = {GPIOA, GPIO_PIN_2, GPIOA, GPIO_PIN_3}; // P1-14, P1-13

#ifdef HAL_ADC_MODULE_ENABLED
// Battery voltage through 100 k / 10 k: 2.29 V at 25.2 V. The board runs the STM32 at 3 V (UM1472), which is full scale
const ADCInput::channel_t ADC_BATTERY = {GPIOC, GPIO_PIN_1, ADC_CHANNEL_11}; // P1-7
#endif

void Init(); // HAL, clocks, GPIO clocks, LEDs, status lines and an unselected IMU bus
bool IsMotorPowerPresent();
void SetLED(const led_t& led, bool on);
void ToggleLED(const led_t& led);

[[noreturn]] void Trap(); // stop with interrupts disabled, at a breakpoint if a debugger is connected

} // namespace Board
