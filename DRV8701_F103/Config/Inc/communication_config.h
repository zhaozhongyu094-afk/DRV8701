#ifndef COMMUNICATION_CONFIG_H
#define COMMUNICATION_CONFIG_H

#define COMM_UART_BAUDRATE               115200U
#define COMM_UART_RX_BUFFER_SIZE         128U
#define COMM_UART_TX_BUFFER_SIZE         256U
#define COMM_COMMAND_BUFFER_SIZE         64U

/* Set to 0 for the Remote_F103 keyboard transmitter. Both ends need one profile. */
#ifndef COMM_NRF_JOYSTICK
#ifdef COMM_NRF_BOAT_JOYSTICK
#define COMM_NRF_JOYSTICK                COMM_NRF_BOAT_JOYSTICK
#else
#define COMM_NRF_JOYSTICK                1
#endif
#endif
#ifndef COMM_NRF_BOAT_JOYSTICK
#define COMM_NRF_BOAT_JOYSTICK           COMM_NRF_JOYSTICK
#endif
#if COMM_NRF_JOYSTICK
#define COMM_NRF_CHANNEL                 2U
#define COMM_NRF_RF_SETUP                0x0EU  /* 2 Mbps */
#define COMM_NRF_CRC_CONFIG              0x08U  /* 1-byte CRC */
#define COMM_NRF_ADDRESS_BYTES           {0x11, 0x22, 0x33, 0x44, 0x55}
#define COMM_NRF_PAYLOAD_SIZE            4U
#else
#define COMM_NRF_CHANNEL                 76U
#define COMM_NRF_RF_SETUP                0x06U  /* 1 Mbps */
#define COMM_NRF_CRC_CONFIG              0x0CU  /* 2-byte CRC */
#define COMM_NRF_ADDRESS_BYTES           {'D','R','V','8','7'}
#define COMM_NRF_PAYLOAD_SIZE            32U
#endif
#define COMM_NRF_ADDRESS_WIDTH           5U
#define COMM_NRF_POLL_PERIOD_MS          10U

#endif
