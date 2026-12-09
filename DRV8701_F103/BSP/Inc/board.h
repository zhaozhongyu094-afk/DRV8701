#ifndef DRV8701_BOARD_H
#define DRV8701_BOARD_H

#include "stm32f1xx_hal.h"
#include "app_config.h"

#define MOTOR1_PWM_Pin             GPIO_PIN_0
#define MOTOR1_PWM_GPIO_Port       GPIOA
#define MOTOR2_PWM_Pin             GPIO_PIN_1
#define MOTOR2_PWM_GPIO_Port       GPIOA
#define MOTOR1_DIR_Pin             GPIO_PIN_2
#define MOTOR1_DIR_GPIO_Port       GPIOA
#define MOTOR2_DIR_Pin             GPIO_PIN_3
#define MOTOR2_DIR_GPIO_Port       GPIOA

#define MOTOR1_ENC_A_Pin           GPIO_PIN_6
#define MOTOR1_ENC_A_GPIO_Port     GPIOA
#define MOTOR1_ENC_B_Pin           GPIO_PIN_7
#define MOTOR1_ENC_B_GPIO_Port     GPIOA
#define MOTOR2_ENC_A_Pin           GPIO_PIN_6
#define MOTOR2_ENC_A_GPIO_Port     GPIOB
#define MOTOR2_ENC_B_Pin           GPIO_PIN_7
#define MOTOR2_ENC_B_GPIO_Port     GPIOB

#define EC11_A_Pin                 GPIO_PIN_4
#define EC11_A_GPIO_Port           GPIOA
#define EC11_B_Pin                 GPIO_PIN_5
#define EC11_B_GPIO_Port           GPIOA
#define EC11_KEY_Pin               GPIO_PIN_1
#define EC11_KEY_GPIO_Port         GPIOB
#define KEY1_Pin                   GPIO_PIN_13
#define KEY1_GPIO_Port             GPIOC
#define KEY2_Pin                   GPIO_PIN_5
#define KEY2_GPIO_Port             GPIOB
#define KEY3_Pin                   GPIO_PIN_11
#define KEY3_GPIO_Port             GPIOA
#define KEY4_Pin                   GPIO_PIN_12
#define KEY4_GPIO_Port             GPIOA
#define BUZZER_Pin                 GPIO_PIN_8
#define BUZZER_GPIO_Port           GPIOA

#define NFAULT1_Pin                GPIO_PIN_4
#define NFAULT1_GPIO_Port          GPIOB
#define NFAULT2_Pin                GPIO_PIN_3
#define NFAULT2_GPIO_Port          GPIOB

#define NRF_CE_Pin                 GPIO_PIN_0
#define NRF_CE_GPIO_Port           GPIOB
#define NRF_CSN_Pin                GPIO_PIN_12
#define NRF_CSN_GPIO_Port          GPIOB

#define BL_UART_TX_Pin             GPIO_PIN_9
#define BL_UART_TX_GPIO_Port       GPIOA
#define BL_UART_RX_Pin             GPIO_PIN_10
#define BL_UART_RX_GPIO_Port       GPIOA

#define MOTOR_PWM_TIMER_FREQUENCY_HZ APP_MOTOR_PWM_FREQUENCY_HZ

#endif
