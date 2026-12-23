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

#include "Board.hpp"

namespace Board {

static void InitClocks()
{
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1); // needed above 144 MHz

    // 8 MHz / 8 * 336 / 2 = 168 MHz, and / 7 = 48 MHz for USB
    RCC_OscInitTypeDef oscillator = {};
    oscillator.OscillatorType     = RCC_OSCILLATORTYPE_HSE;
    oscillator.HSEState           = RCC_HSE_ON;
    oscillator.PLL.PLLState       = RCC_PLL_ON;
    oscillator.PLL.PLLSource      = RCC_PLLSOURCE_HSE;
    oscillator.PLL.PLLM           = HSE_VALUE / 1000000;
    oscillator.PLL.PLLN           = 336;
    oscillator.PLL.PLLP           = RCC_PLLP_DIV2;
    oscillator.PLL.PLLQ           = 7;
    // No fallback to the internal oscillator: it is too inaccurate for CAN at 1 Mbit/s
    if (HAL_RCC_OscConfig(&oscillator) != HAL_OK)
        Trap();

    RCC_ClkInitTypeDef clocks = {};
    clocks.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clocks.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clocks.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clocks.APB1CLKDivider = RCC_HCLK_DIV4;
    clocks.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_5) != HAL_OK)
        Trap();

    if (HAL_RCC_GetSysClockFreq() != SYSTEM_CLOCK || HAL_RCC_GetPCLK1Freq() != APB1_CLOCK ||
        HAL_RCC_GetPCLK2Freq() != APB2_CLOCK)
        Trap();
}

void Init()
{
    HAL_Init(); // 1 ms SysTick, flash caches
    InitClocks();

    // The peripheral classes configure their pins but leave the port clocks to the board
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {};
    GPIO_InitStruct.Mode             = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull             = GPIO_NOPULL;
    GPIO_InitStruct.Speed            = GPIO_SPEED_FREQ_LOW;
    const pin_t outputs[]            = {STATE_READY, ESTOP_OK, LED_GREEN, LED_ORANGE, LED_RED, LED_BLUE};
    for (const pin_t& output : outputs) {
        output.port->BSRR   = output.pin << 16; // low before it becomes an output
        GPIO_InitStruct.Pin = output.pin;
        HAL_GPIO_Init(output.port, &GPIO_InitStruct);
    }

    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pin  = MOTOR_POWER_PRESENT.pin;
    HAL_GPIO_Init(MOTOR_POWER_PRESENT.port, &GPIO_InitStruct);

    // All of them, also when a program uses only one: a floating chip select could disturb the shared bus
    SPIMaster::ConfigureChipSelect(BMI088_CS_ACCEL);
    SPIMaster::ConfigureChipSelect(BMI088_CS_GYRO);
    SPIMaster::ConfigureChipSelect(LSM6DSV16X_CS);
}

bool IsMotorPowerPresent()
{
    return (MOTOR_POWER_PRESENT.port->IDR & MOTOR_POWER_PRESENT.pin) != 0;
}

void SetLED(const led_t& led, bool on)
{
    led.port->BSRR = on ? led.pin : led.pin << 16;
}

void ToggleLED(const led_t& led)
{
    SetLED(led, (led.port->ODR & led.pin) == 0);
}

void Trap()
{
    __disable_irq();
    while (1) {
        if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)
            __BKPT(0);
    }
}

} // namespace Board
