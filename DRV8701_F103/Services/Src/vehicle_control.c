#include "vehicle_control.h"
#include "app_config.h"
#include "bsp_motor.h"
#include "motor_control.h"

static VehicleStatus_t s_vehicle;
static uint32_t s_last_command_ms;
static uint8_t s_direction_setup;
static uint8_t s_wait_neutral;
static uint8_t s_local_claimed;
static uint32_t s_local_neutral_ms;

static int16_t Vehicle_ClampInput(int32_t value)
{
    if (value > 1000) return 1000;
    if (value < -1000) return -1000;
    return (int16_t)value;
}

static int16_t Vehicle_Deadband(int16_t value)
{
    if ((value > -APP_VEHICLE_JOYSTICK_DEADBAND) &&
        (value < APP_VEHICLE_JOYSTICK_DEADBAND)) return 0;
    return value;
}

static void Vehicle_Apply(void)
{
    int32_t left = (int32_t)s_vehicle.throttle + s_vehicle.steering;
    int32_t right = (int32_t)s_vehicle.throttle - s_vehicle.steering;
    int32_t peak = (left < 0) ? -left : left;
    int32_t right_abs = (right < 0) ? -right : right;

    if (right_abs > peak) peak = right_abs;
    if (peak > 1000)
    {
        left = (left * 1000) / peak;
        right = (right * 1000) / peak;
    }
    left = (left * s_vehicle.speed_limit) / 1000;
    right = (right * s_vehicle.speed_limit) / 1000;
    s_vehicle.left_output = (int16_t)left;
    s_vehicle.right_output = (int16_t)right;

    MotorControl_CommandSigned((MotorId_t)APP_VEHICLE_LEFT_MOTOR, (int16_t)left);
    MotorControl_CommandSigned((MotorId_t)APP_VEHICLE_RIGHT_MOTOR, (int16_t)right);
}

void VehicleControl_Init(void)
{
    s_direction_setup = 0U;
    s_wait_neutral = 1U;
    s_local_claimed = 0U;
    s_vehicle.mode = VEHICLE_MODE_LOCAL;
    s_vehicle.throttle = 0;
    s_vehicle.steering = 0;
    s_vehicle.left_output = 0;
    s_vehicle.right_output = 0;
    s_vehicle.speed_limit = APP_VEHICLE_DEFAULT_LIMIT;
    s_vehicle.link_age_ms = APP_VEHICLE_REMOTE_TIMEOUT_MS;
    s_vehicle.link_lost = 0U;
    s_vehicle.estop_latched = 0U;
}

void VehicleControl_Task10ms(void)
{
    uint32_t age;
    if (s_vehicle.mode != VEHICLE_MODE_REMOTE) return;
    age = HAL_GetTick() - s_last_command_ms;
    s_vehicle.link_age_ms = (age > UINT16_MAX) ? UINT16_MAX : (uint16_t)age;
    if (s_vehicle.link_lost != 0U) return;
    if (age >= APP_VEHICLE_REMOTE_TIMEOUT_MS)
    {
        s_vehicle.throttle = 0;
        s_vehicle.steering = 0;
        s_vehicle.left_output = 0;
        s_vehicle.right_output = 0;
        s_vehicle.link_lost = 1U;
        s_wait_neutral = 1U;
        MotorControl_StopAllImmediate();
        return;
    }
    if (s_vehicle.estop_latched == 0U) Vehicle_Apply();
}

void VehicleControl_EnterLocal(void)
{
    if (s_vehicle.mode == VEHICLE_MODE_REMOTE) {
        MotorControl_StopAllImmediate();
        MotorControl_RestoreLocalPresets();
    }
    s_local_claimed = 1U;
    s_wait_neutral = 1U;
    s_vehicle.mode = VEHICLE_MODE_LOCAL;
    s_vehicle.throttle = 0;
    s_vehicle.steering = 0;
    s_vehicle.left_output = 0;
    s_vehicle.right_output = 0;
    s_vehicle.link_lost = 0U;
}

uint8_t VehicleControl_SetRemoteCommand(int16_t throttle, int16_t steering)
{
    uint32_t now = HAL_GetTick();
    uint8_t centered;
    /* RX may run before the periodic timeout check on the first tick back. */
    if (s_vehicle.mode == VEHICLE_MODE_REMOTE && !s_vehicle.link_lost &&
        now - s_last_command_ms >= APP_VEHICLE_REMOTE_TIMEOUT_MS)
        VehicleControl_Task10ms();
    if (s_vehicle.estop_latched || s_direction_setup) return 0U;
    throttle = Vehicle_Deadband(Vehicle_ClampInput(throttle));
    steering = Vehicle_Deadband(Vehicle_ClampInput(steering));
    centered = throttle == 0 && steering == 0;
    if (s_local_claimed && centered) {
        /* The handset sends neutral continuously. Keep manual control until
         * the operator actually moves a stick after centering. */
        s_local_neutral_ms = now;
        s_wait_neutral = 0U;
        return 1U;
    }
    if (s_local_claimed && now - s_local_neutral_ms >= APP_VEHICLE_REMOTE_TIMEOUT_MS)
        s_wait_neutral = 1U;
    if (s_wait_neutral && !centered) return 0U;
    s_local_claimed = 0U;
    s_wait_neutral = 0U;
    s_vehicle.mode = VEHICLE_MODE_REMOTE;
    s_vehicle.throttle = throttle;
    s_vehicle.steering = steering;
    s_last_command_ms = now;
    s_vehicle.link_age_ms = 0U;
    s_vehicle.link_lost = 0U;
    Vehicle_Apply();
    return 1U;
}

/* Each axis uses five equal steps in each direction, in the same units as DRIVE. */
static uint8_t Vehicle_DecodeJoystickAxis(uint8_t code, int16_t *axis)
{
    if (code <= 5U) *axis = (int16_t)code * 200;
    else if ((code >= 0x11U) && (code <= 0x15U)) *axis = -(int16_t)(code - 0x10U) * 200;
    else return 0U;
    return 1U;
}

uint8_t VehicleControl_DecodeJoystick(const uint8_t *payload, uint8_t length, int16_t *throttle, int16_t *steering)
{
    if (!payload || !throttle || !steering || length != 4U) return 0U;
    if (!Vehicle_DecodeJoystickAxis(payload[APP_RC_STEERING_BYTE], steering) ||
        !Vehicle_DecodeJoystickAxis(payload[APP_RC_THROTTLE_BYTE], throttle)) return 0U;
    *steering *= APP_RC_STEERING_SIGN;
    *throttle *= APP_RC_THROTTLE_SIGN;
    return 1U;
}

uint8_t VehicleControl_SetJoystickPacket(const uint8_t *payload, uint8_t length)
{
    int16_t throttle, steering;
    if (!VehicleControl_DecodeJoystick(payload, length, &throttle, &steering)) return 0U;
    return VehicleControl_SetRemoteCommand(throttle, steering);
}

void VehicleControl_Stop(void)
{
    s_vehicle.throttle = 0;
    s_vehicle.steering = 0;
    s_vehicle.left_output = 0;
    s_vehicle.right_output = 0;
    s_vehicle.link_age_ms = 0U;
    s_last_command_ms = HAL_GetTick();
    MotorControl_StopAllImmediate();
}

void VehicleControl_EmergencyStop(void)
{
    s_vehicle.estop_latched = 1U;
    MotorControl_SetSafetyInhibit(1U);
    VehicleControl_Stop();
}

void VehicleControl_ClearEmergencyStop(void)
{
    /* A redundant CLEAR must not move a running remote drive into LOCAL and
     * orphan its last PWM command outside the link timeout. */
    if (!s_vehicle.estop_latched) return;
    MotorControl_RestoreLocalPresets();
    s_local_claimed = 0U;
    s_wait_neutral = 1U;
    MotorControl_SetSafetyInhibit(s_direction_setup);
    s_vehicle.estop_latched = 0U;
    s_vehicle.mode = VEHICLE_MODE_LOCAL;
    s_vehicle.link_lost = 0U;
}

void VehicleControl_SetDirectionSetup(uint8_t active)
{
    VehicleControl_EnterLocal();
    s_local_claimed = 0U;
    s_direction_setup = active;
    if (!active) s_wait_neutral = 1U;
    MotorControl_SetSafetyInhibit(active || s_vehicle.estop_latched);
}

uint8_t VehicleControl_InDirectionSetup(void) { return s_direction_setup; }
uint8_t VehicleControl_WaitingForNeutral(void) { return s_wait_neutral; }

void VehicleControl_SetSpeedLimit(uint16_t permille)
{
    if (permille > APP_MOTOR_MAX_DUTY_PERMILLE) permille = APP_MOTOR_MAX_DUTY_PERMILLE;
    s_vehicle.speed_limit = permille;
    if (s_vehicle.mode == VEHICLE_MODE_REMOTE) Vehicle_Apply();
}

void VehicleControl_GetStatus(VehicleStatus_t *status)
{
    if (status != 0) *status = s_vehicle;
}

uint8_t VehicleControl_IsRemoteLinkOk(void)
{
    return ((s_vehicle.mode == VEHICLE_MODE_REMOTE) &&
            (s_vehicle.link_lost == 0U) &&
            (s_vehicle.estop_latched == 0U)) ? 1U : 0U;
}

uint8_t VehicleControl_IsEmergencyStopped(void)
{
    return s_vehicle.estop_latched;
}
