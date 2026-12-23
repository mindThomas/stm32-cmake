#ifndef PRIORITIES_H
#define PRIORITIES_H

/* Hardware interrupt priorities (HAL_NVIC_SetPriority), 0-15. A lower value means a higher priority.
 * SysTick keeps the lowest priority, so HAL_Delay() and HAL timeouts must not be used in interrupts.
 */
#define ENCODER_TIMER_OVERFLOW_PRIORITY 1
#define INPUT_CAPTURE_INTERRUPT_PRIORITY 2
#define CAN_INTERRUPT_PRIORITY 5 // three frames of buffer, 0.1 ms each at 1 Mbit/s
#define SPI_INTERRUPT_PRIORITY 6 // the slave has to be armed again before the next frame
#define CYCLE_TIMER_INTERRUPT_PRIORITY 7
#define UART_INTERRUPT_PRIORITY 8
#define TIMER_INTERRUPT_PRIORITY 9
#define IO_INTERRUPT_PRIORITY 10

#endif
