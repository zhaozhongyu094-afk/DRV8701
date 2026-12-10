#ifndef COMMUNICATION_CONFIG_H
#define COMMUNICATION_CONFIG_H
#include "car_telemetry.h"
#define COMM_UART_BAUDRATE 115200U
#define COMM_UART_RX_BUFFER_SIZE 128U
#define COMM_UART_TX_BUFFER_SIZE 256U
#define COMM_COMMAND_BUFFER_SIZE 64U
/* Paired v2 only: a different address, fixed 32-byte payload, two-byte CRC.
 * No automatic fallback to the old four-byte joystick profile. */
#define COMM_NRF_JOYSTICK 0
#define COMM_NRF_CHANNEL 2U
#define COMM_NRF_RF_SETUP 0x0EU
#define COMM_NRF_CRC_CONFIG 0x0CU
#define COMM_NRF_ADDRESS_BYTES CP_ADDRESS
#define COMM_NRF_PAYLOAD_SIZE CP_SIZE
#define COMM_NRF_ADDRESS_WIDTH 5U
#define COMM_NRF_POLL_PERIOD_MS 10U
#endif
