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

/* Blinky: the green LED changes every 500 ms (1 Hz), counted by SysTick from the 168 MHz clock. Time 60 blinks: they
 * take 60 s only if the 8 MHz crystal and the PLL settings are right. The blue LED shows the user button.
 */

#include <Board.hpp>
#include <IO/IO.hpp>

int main()
{
    Board::Init();
    IO button(Board::BUTTON.port, Board::BUTTON.pin, IO::PULL_NONE); // external pull-down on the board

    uint32_t next = HAL_GetTick();
    while (1) {
        Board::SetLED(Board::LED_BLUE, button.Read());
        if (static_cast<int32_t>(HAL_GetTick() - next) >= 0) {
            next += 500;
            Board::ToggleLED(Board::LED_GREEN);
        }
    }
}
