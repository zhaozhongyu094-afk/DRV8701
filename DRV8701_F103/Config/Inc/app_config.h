#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "project_config.h"

#define APP_FEATURE_OLED                 1U
#define APP_FEATURE_INA3221              1U
#define APP_FEATURE_NRF24L01             1U
#define APP_FEATURE_UART_CLI             1U

#define APP_MOTOR_PWM_FREQUENCY_HZ       20000U
#define APP_MOTOR_MAX_DUTY_PERMILLE      500U
#define APP_MOTOR_RAMP_STEP_PERMILLE     10U
#define APP_MOTOR_REVERSE_DEADTIME_MS    100U

/* v2 receives logical throttle/steering from the handset.
 * Saved wheel parameters take priority over these default mapping macros.
 * Quick start permits these unverified defaults; commissioning mode requires
 * the on-device guided calibration before driving. */
#define APP_VEHICLE_LEFT_MOTOR           0U
#define APP_VEHICLE_RIGHT_MOTOR          1U
#define APP_VEHICLE_LEFT_POLARITY        1
#define APP_VEHICLE_RIGHT_POLARITY       1
#if ((APP_VEHICLE_LEFT_POLARITY != 1) && (APP_VEHICLE_LEFT_POLARITY != -1)) || \
    ((APP_VEHICLE_RIGHT_POLARITY != 1) && (APP_VEHICLE_RIGHT_POLARITY != -1))
#error Wheel polarity must be +1 or -1
#endif
#if APP_VEHICLE_LEFT_MOTOR == APP_VEHICLE_RIGHT_MOTOR || (APP_VEHICLE_LEFT_MOTOR != 0 && APP_VEHICLE_LEFT_MOTOR != 1) || (APP_VEHICLE_RIGHT_MOTOR != 0 && APP_VEHICLE_RIGHT_MOTOR != 1)
#error Select two different motor outputs for the wheels
#endif
#define APP_VEHICLE_DEFAULT_LIMIT        300U
#define APP_VEHICLE_REMOTE_TIMEOUT_MS    500U
#define APP_VEHICLE_JOYSTICK_DEADBAND    40

/* Encoder channel/sign/CPR are runtime guided-calibration parameters.
 * RPM stays invalid until the corresponding wheel has been calibrated. */
#define APP_WHEEL_ENCODER_IC_FILTER      2U /* TIM3/TIM4 ICxF, use 0 to bypass. */
#if APP_WHEEL_ENCODER_IC_FILTER > 15
#error Invalid timer input capture filter
#endif

#define APP_INPUT_DEBOUNCE_MS            30U
#define APP_INPUT_LONG_PRESS_MS          800U
/* EC11L1525G01: 15 cycles / 30 detents. Use 4 for a full-cycle detent knob. */
#define APP_EC11_EDGES_PER_DETENT        2
#define APP_EC11_DIRECTION               1
#define APP_EC11_STEP_PERMILLE           25
#if APP_INPUT_DEBOUNCE_MS < 1 || APP_INPUT_DEBOUNCE_MS > 255 || APP_EC11_STEP_PERMILLE < 1 || APP_EC11_STEP_PERMILLE > APP_MOTOR_MAX_DUTY_PERMILLE
#error Invalid panel debounce or duty step
#endif
#if (APP_EC11_EDGES_PER_DETENT != 2 && APP_EC11_EDGES_PER_DETENT != 4) || (APP_EC11_DIRECTION != 1 && APP_EC11_DIRECTION != -1)
#error Check EC11 detent resolution and direction
#endif
#define APP_BUZZER_FAULT_MS              80U  /* 0 disables automatic sound */
#define APP_POWER_MONITOR_PERIOD_MS      100U
#define APP_UI_PERIOD_MS                 100U
#define APP_CONTROL_PERIOD_MS            10U
#define APP_CONTROL_DEADLINE_MS          50U /* engineering bound; bench verification pending */
#define APP_FEATURE_WATCHDOG             1U
/* Current conversion assumptions, not verified calibration. */
#define APP_INA_SHUNT_CH1_MILLIOHM        10U
#define APP_INA_SHUNT_CH2_MILLIOHM        10U
#define APP_INA_SHUNT_CH3_MILLIOHM        10U
#define APP_POWER_STALE_MS               500U
#define APP_POWER_RETRY_MS               1000U
#define APP_FAULT_STARTUP_FILTER_MS       250U

#endif
