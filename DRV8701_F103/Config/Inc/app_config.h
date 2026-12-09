#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define APP_FEATURE_OLED                 1U
#define APP_FEATURE_INA3221              1U
#define APP_FEATURE_NRF24L01             1U
#define APP_FEATURE_UART_CLI             1U

#define APP_MOTOR_PWM_FREQUENCY_HZ       20000U
#define APP_MOTOR_DEFAULT_DUTY_PERMILLE  200U
#define APP_MOTOR_MIN_DUTY_PERMILLE      100U
#define APP_MOTOR_MAX_DUTY_PERMILLE      500U
#define APP_MOTOR_RAMP_STEP_PERMILLE     10U
#define APP_MOTOR_REVERSE_DEADTIME_MS    100U

/* 遥控映射：0 = 第一个数据字节 PA3，1 = 第二个数据字节 PA5。
 * SIGN: +1 保留这根轴的方向，-1 反向。只需修改本区，重新编译车端。 */
#define APP_RC_THROTTLE_BYTE             1
#define APP_RC_STEERING_BYTE             0
#define APP_RC_THROTTLE_SIGN             1
#define APP_RC_STEERING_SIGN             1
/* 左右轮接口：0 = M1，1 = M2。POLARITY: +1 正向，-1 反向。 */
#define APP_VEHICLE_LEFT_MOTOR           0U
#define APP_VEHICLE_RIGHT_MOTOR          1U
#define APP_VEHICLE_LEFT_POLARITY        1
#define APP_VEHICLE_RIGHT_POLARITY       1
#if APP_RC_THROTTLE_BYTE == APP_RC_STEERING_BYTE || (APP_RC_THROTTLE_BYTE != 0 && APP_RC_THROTTLE_BYTE != 1) || (APP_RC_STEERING_BYTE != 0 && APP_RC_STEERING_BYTE != 1)
#error Select two different joystick bytes (0 or 1)
#endif
#if (APP_RC_THROTTLE_SIGN != 1 && APP_RC_THROTTLE_SIGN != -1) || (APP_RC_STEERING_SIGN != 1 && APP_RC_STEERING_SIGN != -1)
#error Joystick axis sign must be +1 or -1
#endif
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

/* Set these to the quadrature counts per mechanical revolution to enable RPM. */
#define APP_MOTOR1_COUNTS_PER_REV        0U
#define APP_MOTOR2_COUNTS_PER_REV        0U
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
#define APP_FAULT_STARTUP_FILTER_MS       250U

#endif
