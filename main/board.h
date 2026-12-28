/* Pin map of the J1850 VPW <-> CAN bridge board, U3 = ESP32-WROOM-32E-N8.
 * Checked against the KiCad schematic and PCB nets (J1850_CAN_Bridge_PCB, 2026-12-23). */
#pragma once
#include "driver/gpio.h"
#include "driver/uart.h"

/* UART2 to the STM32 J1850 coprocessor (STM32 PB7 RX / PB6 TX, USART1) */
#define PIN_STM_UART_TX     GPIO_NUM_17     /* -> STM32 PB7 */
#define PIN_STM_UART_RX     GPIO_NUM_16     /* <- STM32 PB6 */
#define STM_UART            UART_NUM_2
#define STM_UART_BAUD       115200          /* must match J1850_CAN_Bridge_STM32_UART */
#define PIN_STM_RST         GPIO_NUM_4      /* STM32 NRST, open-drain, low = reset */

/* CAN transceiver (TCAN334G) */
#define PIN_CAN_TX          GPIO_NUM_21
#define PIN_CAN_RX          GPIO_NUM_22
#define PIN_CAN_STB         GPIO_NUM_23     /* low = normal, high = standby */
#define PIN_CAN_RX_ALT      GPIO_NUM_39     /* second tap on RXD, input only */

/* LEDs, active high */
#define PIN_LED_FAULT       GPIO_NUM_32     /* red  */
#define PIN_LED_CAN_ACT     GPIO_NUM_33     /* blue */

/* Console / programming header J3 */
#define CONSOLE_UART        UART_NUM_0
