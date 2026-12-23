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

/* CAN loopback: both controllers send to themselves inside the chip (silent loopback), so no transceiver, wiring or
 * second node is needed. Every 2 ms each bus gets six frames of 8 bytes, the traffic planned for six motors per bus,
 * and the next cycle checks that all of them came back once, in order and with the right data.
 *
 * Green LED: toggles every 0.5 s while everything is correct. Red LED: at least one error since the start.
 * With a debugger, look at "results".
 *
 * This checks the clocks, the bit timing registers, the filters, the interrupts and the queue. It can not check the bit
 * rate on the wire, the pins or the transceivers.
 */

#include <Board.hpp>
#include <CycleTimer/CycleTimer.hpp>
#include <string.h> // for memcpy, memcmp

static constexpr uint32_t CYCLE_MICROS  = 2000; // 500 Hz
static constexpr uint32_t MOTORS        = 6;
static constexpr uint32_t REPORT_CYCLES = 250;

struct results_t {
    uint32_t cycles;
    uint32_t framesOK[2];
    uint32_t wrongData[2]; // wrong data, order or identifier
    uint32_t missing[2];   // not back before the next cycle
    uint32_t refused[2];   // Transmit() returned false
    uint32_t longestMicros[2]; // from the start of the cycle to the last frame
};
volatile results_t results;

struct bus_t {
    uint32_t          index;
    volatile uint32_t received; // in this cycle
    uint32_t          cycleStart;
    uint8_t           expected[MOTORS][8];
};
static bus_t         buses[2];
static volatile bool cycleDue;

static void FrameReceived(void* param, const CANBus::package_t& package)
{
    bus_t&         bus = *static_cast<bus_t*>(param);
    const uint32_t n   = bus.received;
    if (n < MOTORS && package.ID == n + 1 && package.DataLength == 8 && memcmp(package.Data, bus.expected[n], 8) == 0)
        results.framesOK[bus.index] = results.framesOK[bus.index] + 1;
    else
        results.wrongData[bus.index] = results.wrongData[bus.index] + 1;
    bus.received = n + 1;

    const uint32_t micros = package.Timestamp - bus.cycleStart;
    if (n + 1 == MOTORS && micros > results.longestMicros[bus.index])
        results.longestMicros[bus.index] = micros;
}

static void CycleStarted(void*, uint32_t)
{
    cycleDue = true;
}

int main()
{
    Board::Init();

    static CycleTimer timer;
    CANBus::SetTimestampSource(CycleTimer::Micros);

    CANBus::config_t config;
    config.bitrate = Board::CAN_BITRATE;
    config.mode    = CANBus::MODE_SILENT_LOOPBACK;
    static CANBus can1(CANBus::PORT_CAN1, Board::CAN1_PINS, config);
    static CANBus can2(CANBus::PORT_CAN2, Board::CAN2_PINS, config);
    CANBus* const can[2] = {&can1, &can2};

    bool failed = false;
    for (uint32_t i = 0; i < 2; i++) {
        buses[i].index = i;
        // Three identifiers with a handler of their own, the rest through the default handler
        for (uint16_t id = 1; id <= MOTORS / 2; id++)
            failed |= !can[i]->registerCallback(id, FrameReceived, &buses[i]);
        can[i]->registerDefaultCallback(FrameReceived, &buses[i]);
        failed |= !can[i]->IsRunning();
    }
    failed |= !timer.Start(CYCLE_MICROS, CycleStarted);

    uint32_t cycle = 0;
    while (1) {
        while (!cycleDue) {}
        cycleDue = false;

        for (uint32_t i = 0; i < 2; i++) {
            bus_t& bus = buses[i];
            if (cycle > 0 && bus.received < MOTORS)
                results.missing[i] = results.missing[i] + MOTORS - bus.received;
            failed |= results.missing[i] || results.wrongData[i] || results.refused[i];

            // The interrupts must not see a half-prepared cycle
            __disable_irq();
            bus.received   = 0;
            bus.cycleStart = CycleTimer::Micros();
            for (uint32_t motor = 0; motor < MOTORS; motor++) {
                const uint32_t pattern[2] = {cycle, ~cycle ^ (motor << 8) ^ i};
                memcpy(bus.expected[motor], pattern, 8);
            }
            __enable_irq();

            for (uint32_t motor = 0; motor < MOTORS; motor++) {
                if (!can[i]->Transmit(motor + 1, bus.expected[motor], 8))
                    results.refused[i] = results.refused[i] + 1;
            }
        }

        cycle++;
        results.cycles = cycle;
        if (failed)
            Board::SetLED(Board::LED_RED, true);
        if (cycle % REPORT_CYCLES == 0 && !failed)
            Board::ToggleLED(Board::LED_GREEN);
    }
}
