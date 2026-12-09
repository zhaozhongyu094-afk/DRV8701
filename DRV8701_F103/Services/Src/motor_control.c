#include "motor_control.h"
#include "app_config.h"
#include "parameters.h"
#include "bsp_encoder.h"
#include "bsp_fault.h"
#include "fault_manager.h"

typedef struct
{
    MotorStatus_t status;
    uint32_t stopped_at;
    int8_t stopped_direction;
    uint16_t local_duty;
    int8_t local_direction;
} MotorRuntime_t;

static MotorRuntime_t s_motor[MOTOR_COUNT];
static uint8_t s_fault_mask;
static uint8_t s_safety_inhibit;

static uint16_t Motor_Cpr(MotorId_t id)
{
    return (id == MOTOR_1) ? APP_MOTOR1_COUNTS_PER_REV : APP_MOTOR2_COUNTS_PER_REV;
}

void MotorControl_Init(void)
{
    uint8_t i;
    s_fault_mask = 0U;
    s_safety_inhibit = 0U;
    for (i = 0U; i < MOTOR_COUNT; ++i)
    {
        s_motor[i].status.state = MOTOR_STATE_STOPPED;
        s_motor[i].status.duty_permille = APP_MOTOR_DEFAULT_DUTY_PERMILLE;
        s_motor[i].status.direction = 1;
        s_motor[i].local_direction = 1;
        s_motor[i].local_duty = APP_MOTOR_DEFAULT_DUTY_PERMILLE;
        s_motor[i].status.run_requested = 0U;
        s_motor[i].status.output_permille = 0;
        s_motor[i].status.encoder_count = 0;
        s_motor[i].status.speed_rpm = 0;
        s_motor[i].stopped_direction = 0;
    }
    BspMotor_StopAll();
}

/* Keep the last powered direction across a zero command, a fault or handover.
 * Releasing and pressing again cannot shorten the physical reversing interval. */
static void Motor_RecordStop(MotorRuntime_t *motor, uint32_t now)
{
    int16_t previous = motor->status.output_permille;
    if (previous) {
        motor->stopped_direction = previous > 0 ? 1 : -1;
        motor->stopped_at = now;
        motor->status.output_permille = 0;
    }
}

void MotorControl_Task10ms(void)
{
    uint8_t i;
    uint32_t now = HAL_GetTick();
    for (i = 0U; i < MOTOR_COUNT; ++i)
    {
        MotorRuntime_t *motor = &s_motor[i];
        EncoderSample_t sample;
        uint16_t cpr = Motor_Cpr((MotorId_t)i);
        int16_t desired = 0;
        int16_t output = motor->status.output_permille;
        uint8_t reversing = 0U;
        int64_t rpm = 0;
        BspEncoder_Read((MotorId_t)i, &sample);
        motor->status.encoder_count = sample.count;
        if (cpr && sample.elapsed_ms)
            rpm = (int64_t)sample.delta * 60000 / ((int64_t)cpr * sample.elapsed_ms);
        if (rpm > INT32_MAX) rpm = INT32_MAX;
        if (rpm < INT32_MIN) rpm = INT32_MIN;
        motor->status.speed_rpm = (int32_t)rpm;

        if ((s_fault_mask & (1U << i)) != 0U)
        {
            motor->status.state = MOTOR_STATE_FAULT;
            motor->status.run_requested = 0U;
            Motor_RecordStop(motor,now);
            BspMotor_Stop((MotorId_t)i);
            continue;
        }

        if (s_safety_inhibit != 0U)
        {
            motor->status.state = MOTOR_STATE_STOPPED;
            motor->status.run_requested = 0U;
            Motor_RecordStop(motor,now);
            BspMotor_Stop((MotorId_t)i);
            continue;
        }

        if (motor->status.run_requested != 0U)
        {
            desired = (int16_t)((int32_t)motor->status.duty_permille * motor->status.direction);
        }

        if ((output != 0) && (((output < 0) && (desired > 0)) || ((output > 0) && (desired < 0))))
        {
            output = 0;
            Motor_RecordStop(motor,now);
            BspMotor_Stop((MotorId_t)i);
        }
        if (now - motor->stopped_at >= APP_MOTOR_REVERSE_DEADTIME_MS)
            motor->stopped_direction = 0;
        if ((desired > 0 && motor->stopped_direction < 0) ||
            (desired < 0 && motor->stopped_direction > 0))
        {
            desired = 0;
            reversing = 1U;
        }

        if (output < desired)
        {
            output += APP_MOTOR_RAMP_STEP_PERMILLE;
            if (output > desired) output = desired;
        }
        else if (output > desired)
        {
            output -= APP_MOTOR_RAMP_STEP_PERMILLE;
            if (output < desired) output = desired;
        }
        if (!output) Motor_RecordStop(motor,now);
        else {
            motor->stopped_direction = 0;
            motor->status.output_permille = output;
        }
        /* Status and telemetry use vehicle-forward signs. Apply installation
         * polarity exactly once, for local controls as well as remote drive. */
        if (Parameters_WheelMask() & (i == APP_VEHICLE_LEFT_MOTOR ? WHEEL_LEFT_REVERSED : WHEEL_RIGHT_REVERSED))
            output = (int16_t)-output;
        /* An EXTI trip can arrive after the periodic fault snapshot. Do not
         * overwrite its PWM stop on return from the interrupt. */
        {
            uint32_t irq = __get_PRIMASK();
            __disable_irq();
            if (FaultManager_InhibitMask() & (1U << i)) {
                motor->status.run_requested = 0;
                Motor_RecordStop(motor,now);
                motor->status.state = MOTOR_STATE_FAULT;
                BspMotor_Stop((MotorId_t)i);
                __set_PRIMASK(irq);
                continue;
            }
            BspMotor_SetOutput((MotorId_t)i, output);
            __set_PRIMASK(irq);
        }
        if (reversing) motor->status.state = MOTOR_STATE_REVERSING;
        else if (output != 0) motor->status.state = MOTOR_STATE_RUNNING;
        else motor->status.state = MOTOR_STATE_STOPPED;
    }
}

void MotorControl_Run(MotorId_t id)
{
    if ((id < MOTOR_COUNT) && (s_safety_inhibit == 0U) &&
        ((s_fault_mask & (1U << id)) == 0U)) s_motor[id].status.run_requested = 1U;
}

void MotorControl_Stop(MotorId_t id)
{
    if (id < MOTOR_COUNT) s_motor[id].status.run_requested = 0U;
}

void MotorControl_StopAll(void)
{
    MotorControl_Stop(MOTOR_1);
    MotorControl_Stop(MOTOR_2);
}

void MotorControl_StopAllImmediate(void)
{
    uint8_t i;
    uint32_t now = HAL_GetTick();
    for (i = 0U; i < MOTOR_COUNT; ++i)
    {
        s_motor[i].status.run_requested = 0U;
        Motor_RecordStop(&s_motor[i],now);
        s_motor[i].status.state = ((s_fault_mask & (1U << i)) != 0U) ?
                                  MOTOR_STATE_FAULT : MOTOR_STATE_STOPPED;
    }
    BspMotor_StopAll();
}

void MotorControl_Toggle(MotorId_t id)
{
    if (id >= MOTOR_COUNT) return;
    if (s_motor[id].status.run_requested != 0U) MotorControl_Stop(id);
    else MotorControl_Run(id);
}

void MotorControl_Reverse(MotorId_t id)
{
    if (id < MOTOR_COUNT) {
        s_motor[id].status.direction = (int8_t)-s_motor[id].status.direction;
        s_motor[id].local_direction = s_motor[id].status.direction;
    }
}

void MotorControl_RestoreLocalPresets(void)
{
    unsigned i;
    for (i=0; i<MOTOR_COUNT; ++i) {
        s_motor[i].status.direction = s_motor[i].local_direction;
        s_motor[i].status.duty_permille = s_motor[i].local_duty;
    }
}

void MotorControl_SetDuty(MotorId_t id, uint16_t permille)
{
    if (id >= MOTOR_COUNT) return;
    if (permille > APP_MOTOR_MAX_DUTY_PERMILLE) permille = APP_MOTOR_MAX_DUTY_PERMILLE;
    if ((permille != 0U) && (permille < APP_MOTOR_MIN_DUTY_PERMILLE)) permille = APP_MOTOR_MIN_DUTY_PERMILLE;
    s_motor[id].status.duty_permille = permille;
    s_motor[id].local_duty = permille;
    if (permille == 0U) s_motor[id].status.run_requested = 0U;
}

void MotorControl_CommandSigned(MotorId_t id, int16_t permille)
{
    int32_t command = permille;
    if (id >= MOTOR_COUNT) return;
    if (command > (int32_t)APP_MOTOR_MAX_DUTY_PERMILLE) command = APP_MOTOR_MAX_DUTY_PERMILLE;
    if (command < -(int32_t)APP_MOTOR_MAX_DUTY_PERMILLE) command = -(int32_t)APP_MOTOR_MAX_DUTY_PERMILLE;
    if (command == 0)
    {
        s_motor[id].status.run_requested = 0U;
        return;
    }
    s_motor[id].status.direction = (command > 0) ? 1 : -1;
    s_motor[id].status.duty_permille = (uint16_t)((command > 0) ? command : -command);
    if ((s_safety_inhibit == 0U) && ((s_fault_mask & (1U << id)) == 0U))
        s_motor[id].status.run_requested = 1U;
}

HAL_StatusTypeDef MotorControl_SetSpeed(MotorId_t id, int32_t rpm)
{
    (void)rpm;
    if ((id >= MOTOR_COUNT) || (Motor_Cpr(id) == 0U)) return HAL_ERROR;
    /* Closed-loop PID hook: enabled after counts/rev and motor limits are calibrated. */
    return HAL_ERROR;
}

void MotorControl_SetFaultMask(uint8_t mask)
{
    s_fault_mask = mask;
    if ((mask & BSP_FAULT_MOTOR1) != 0U) BspMotor_Stop(MOTOR_1);
    if ((mask & BSP_FAULT_MOTOR2) != 0U) BspMotor_Stop(MOTOR_2);
}

void MotorControl_SetSafetyInhibit(uint8_t inhibited)
{
    s_safety_inhibit = (inhibited != 0U) ? 1U : 0U;
    if (s_safety_inhibit != 0U) MotorControl_StopAllImmediate();
}

void MotorControl_GetStatus(MotorId_t id, MotorStatus_t *status)
{
    if ((id < MOTOR_COUNT) && (status != 0)) *status = s_motor[id].status;
}
