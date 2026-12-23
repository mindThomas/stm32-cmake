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

/* All peripheral classes in one program. Its first purpose is to show at build time that they fit together (interrupt
 * vectors, DMA streams, memory); it is also a start for bringing up one peripheral at a time. It is not the bridge
 * firmware: the frames have no meaning.
 *
 * Every 2 ms it reads 8 bytes from the BMI088 accelerometer and sends one frame on both CAN buses (these need a transceiver and a node
 * that acknowledges). The SPI slave returns what it received in the frame before. Once per second it prints a line on
 * the UART (PA2, 921600 baud).
 */

#include <Board.hpp>
#include <CycleTimer/CycleTimer.hpp>
#include <string.h> // for memcpy

static constexpr uint32_t CYCLE_MICROS     = 2000;
static constexpr uint16_t HOST_FRAME_BYTES = 128;

static uint8_t hostReceive[2][HOST_FRAME_BYTES];
static uint8_t hostTransmit[2][HOST_FRAME_BYTES];
static uint8_t imuTransmit[8] = {0x80}; // read from register 0
static uint8_t imuReceive[8];

static volatile bool     cycleDue;
static volatile uint32_t imuTransfers;

static void CycleStarted(void*, uint32_t)
{
    cycleDue = true;
}

static void HostFrameReceived(void* param, const uint8_t* data, uint16_t length)
{
    SPISlave& host   = *static_cast<SPISlave*>(param);
    uint8_t*  buffer = host.GetTransmitBuffer();
    if (buffer) {
        memcpy(buffer, data, length);
        host.CommitTransmitBuffer();
    }
}

static void ImuTransferDone(void*, bool success)
{
    if (success)
        imuTransfers = imuTransfers + 1;
}

// printf() would pull in the heap
static char* AppendNumber(char* text, const char* name, uint32_t value)
{
    while (*name)
        *text++ = *name++;
    char digits[10];
    int  count = 0;
    do {
        digits[count++] = static_cast<char>('0' + value % 10);
        value /= 10;
    } while (value);
    while (count)
        *text++ = digits[--count];
    return text;
}

int main()
{
    Board::Init();

    static CycleTimer timer;
    static UARTDMA    uart(Board::UART_PINS, 921600);
    static ADCInput   adc(&Board::ADC_BATTERY, 1);

    CANBus::SetTimestampSource(CycleTimer::Micros);
    CANBus::config_t config;
    config.bitrate = Board::CAN_BITRATE;
    static CANBus can1(CANBus::PORT_CAN1, Board::CAN1_PINS, config);
    static CANBus can2(CANBus::PORT_CAN2, Board::CAN2_PINS, config);

    static SPIMaster imu(Board::IMU_PINS, Board::IMU_MAX_CLOCK, SPIMaster::MODE3);

    static SPISlave host(Board::HOST_PINS, {{hostReceive[0], hostReceive[1]}, {hostTransmit[0], hostTransmit[1]}},
                         HOST_FRAME_BYTES);
    host.RegisterCallback(HostFrameReceived, &host);
    host.Start();

    timer.Start(CYCLE_MICROS, CycleStarted);

    uint32_t cycle = 0;
    while (1) {
        while (!cycleDue) {}
        cycleDue = false;
        cycle++;

        imu.TransferAsync(Board::BMI088_CS_ACCEL, imuTransmit, imuReceive, sizeof(imuTransmit), ImuTransferDone);

        uint8_t payload[8] = {};
        memcpy(payload, &cycle, sizeof(cycle));
        can1.Transmit(1, payload, sizeof(payload));
        can2.Transmit(1, payload, sizeof(payload));

        if (cycle % 500 == 0) {
            char  line[200];
            char* end = line;
            end       = AppendNumber(end, "battery pin mV ", static_cast<uint32_t>(adc.GetVoltage(0) * 1000.0f));
            end       = AppendNumber(end, ", supply mV ", static_cast<uint32_t>(adc.GetSupplyVoltage() * 1000.0f));
            end       = AppendNumber(end, ", motor power ", Board::IsMotorPowerPresent());
            end       = AppendNumber(end, ", CAN1 sent ", can1.GetStatistics().transmitted);
            end       = AppendNumber(end, ", CAN2 sent ", can2.GetStatistics().transmitted);
            end       = AppendNumber(end, ", IMU ", imuTransfers);
            end       = AppendNumber(end, ", host frames ", host.GetStatistics().frames);
            *end++    = '\r';
            *end++    = '\n';
            uart.Write(line, static_cast<uint32_t>(end - line));
            Board::ToggleLED(Board::LED_GREEN);
        }
    }
}
