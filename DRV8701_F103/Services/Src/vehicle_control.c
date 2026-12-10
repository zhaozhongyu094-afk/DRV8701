#include "vehicle_control.h"
#include "app_config.h"
#include "parameters.h"
#include "motor_control.h"
#include "bsp_motor.h"
#include "bsp_input.h"
#include "fault_manager.h"
#include "wheel_calibration.h"
#include <string.h>

#define ARM_NEUTRAL_MS 300U
#define ARM_MIN_FRAMES 5U
#define ARM_MAX_GAP_MS 75U
#define ARM_WAIT_MS 3000U
#define INPUT_MAX_AGE_MS 100U
#define CAL_PULSE_MS 500U
#define CAL_PWM_CAP 100U
static volatile VehicleStatus_t s_vehicle;
static volatile uint32_t s_last_drive_ms,s_arm_started,s_last_arm_frame,s_neutral_since;
static uint32_t s_session_counter,s_drive_seq;
static volatile uint8_t s_drive_seq_valid,s_neutral_frames,s_neutral_started;
static volatile uint8_t s_pulse_active,s_pulse_motor;
static volatile uint32_t s_pulse_started;
static volatile int16_t s_pulse_duty;
static uint32_t s_input_ms;
static int16_t s_input_throttle,s_input_steering;
static uint8_t s_input_seen;
static uint8_t s_drive_seen;

static int16_t Deadband(int16_t v)
{
    return v>=-APP_VEHICLE_JOYSTICK_DEADBAND && v<=APP_VEHICLE_JOYSTICK_DEADBAND?0:v;
}
static uint8_t Newer(uint32_t a,uint32_t b) { uint32_t d=a-b; return d && d<0x80000000UL; }
static uint8_t OutputsZero(void)
{
    return BspMotor_GetOutput(MOTOR_1)==0 && BspMotor_GetOutput(MOTOR_2)==0;
}
static uint8_t DriveConfigurationAllowed(void)
{
    const AppParameters_t *p=Parameters_Get();
    /* Quick start accepts a valid saved/default map without claiming calibration.
     * Keep this policy identical at ARM and at the final physical-output gate. */
    return Parameters_Validate(p) &&
           (!APP_REQUIRE_WHEEL_CALIBRATION || p->wheel_verified);
}
static void Revoke(void)
{
    s_vehicle.session=0; s_vehicle.throttle=0; s_vehicle.steering=0;
    s_vehicle.left_output=0; s_vehicle.right_output=0;
    s_pulse_active=0; s_neutral_frames=0; s_neutral_started=0; s_drive_seq_valid=0;
    MotorControl_StopAllImmediate();
}
void VehicleControl_Init(void)
{
    memset((void *)&s_vehicle,0,sizeof(s_vehicle));
    s_vehicle.mode=VEHICLE_MODE_STANDBY;
    s_vehicle.speed_limit=Parameters_Get()->remote_limit;
    s_vehicle.link_age_ms=UINT16_MAX;
    s_session_counter=0; s_input_seen=0; s_input_ms=0; s_drive_seen=0;
    s_input_throttle=s_input_steering=0;
    s_last_drive_ms=HAL_GetTick(); s_arm_started=s_last_drive_ms;
    s_pulse_active=0; s_drive_seq_valid=0; s_neutral_frames=0; s_neutral_started=0;
    Revoke();
    if(!Parameters_Validate(Parameters_Get())) VehicleControl_RequestStop(VEHICLE_STOP_CONFIG);
}
void VehicleControl_RequestStop(uint16_t reason)
{
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    s_vehicle.lock_mask|=reason;
    s_vehicle.mode=VEHICLE_MODE_LOCKED;
    s_vehicle.link_lost=(s_vehicle.lock_mask&VEHICLE_STOP_LINK)?1:0;
    s_vehicle.estop_latched=(s_vehicle.lock_mask&(VEHICLE_STOP_KEY|VEHICLE_STOP_REMOTE))?1:0;
    Revoke();
    __set_PRIMASK(irq);
}
void VehicleControl_RequestDisarm(void)
{
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    if(s_vehicle.mode==VEHICLE_MODE_CAL) {
        VehicleControl_RequestStop(VEHICLE_STOP_CAL_ABORT);
    } else {
        Revoke();
        s_vehicle.mode=s_vehicle.lock_mask?VEHICLE_MODE_LOCKED:VEHICLE_MODE_STANDBY;
    }
    __set_PRIMASK(irq);
}
uint8_t VehicleControl_IsCentered(void)
{
    if(!s_input_seen || HAL_GetTick()-s_input_ms>=APP_VEHICLE_REMOTE_TIMEOUT_MS) return 1;
    return Deadband(s_input_throttle)==0 && Deadband(s_input_steering)==0;
}
ControlResult_t VehicleControl_RequestArm(void)
{
    uint32_t irq=__get_PRIMASK(),now=HAL_GetTick();
    ControlResult_t result=CONTROL_PENDING;
    __disable_irq();
    if(FaultManager_InhibitMask()) result=CONTROL_DENIED_FAULT;
    else if(BspInput_StopPressed() || s_vehicle.lock_mask || s_vehicle.mode!=VEHICLE_MODE_STANDBY) result=CONTROL_DENIED_MODE;
    else if(!DriveConfigurationAllowed() || Parameters_Get()->remote_limit==0)
        result=CONTROL_DENIED_CONFIG;
    else if(!VehicleControl_IsCentered() || !OutputsZero()) result=CONTROL_DENIED_CENTER;
    else {
        Revoke();
        if(++s_session_counter==0) ++s_session_counter;
        s_vehicle.session=s_session_counter;
        s_vehicle.mode=VEHICLE_MODE_ARM_WAIT;
        s_arm_started=now; s_last_arm_frame=now;
    }
    __set_PRIMASK(irq); return result;
}
uint32_t VehicleControl_GetSession(void) { return s_vehicle.session; }
void VehicleControl_SafetyTick1ms(void)
{
    uint32_t now=HAL_GetTick();
    if(s_vehicle.mode==VEHICLE_MODE_REMOTE && now-s_last_drive_ms>=APP_VEHICLE_REMOTE_TIMEOUT_MS)
        VehicleControl_RequestStop(VEHICLE_STOP_LINK);
    else if(s_vehicle.mode==VEHICLE_MODE_ARM_WAIT && now-s_arm_started>=ARM_WAIT_MS)
        VehicleControl_RequestDisarm();
    if(s_pulse_active && (s_vehicle.mode!=VEHICLE_MODE_CAL || s_vehicle.lock_mask ||
       now-s_pulse_started>=CAL_PULSE_MS)) VehicleControl_EndPulse();
}
void VehicleControl_InvalidateArmNeutral(void)
{
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    if(s_vehicle.mode==VEHICLE_MODE_ARM_WAIT) { s_neutral_started=0; s_neutral_frames=0; }
    __set_PRIMASK(irq);
}
ControlResult_t VehicleControl_AcceptDrive(uint32_t session,uint32_t seq,int16_t throttle,
                                          int16_t steering,uint16_t age,uint8_t adc_valid)
{
    uint32_t irq,now=HAL_GetTick();
    uint8_t centered;
    if(throttle < -1000 || throttle > 1000 || steering < -1000 || steering > 1000 ||
       !adc_valid || age>INPUT_MAX_AGE_MS) { VehicleControl_InvalidateArmNeutral(); return CONTROL_RANGE; }
    VehicleControl_SafetyTick1ms();
    irq=__get_PRIMASK(); __disable_irq();
    if(s_vehicle.mode==VEHICLE_MODE_STANDBY && session==0) {
        /* Observe fresh input for safe settings; never grants permission/renews drive. */
        s_input_throttle=throttle; s_input_steering=steering; s_input_ms=now; s_input_seen=1;
        __set_PRIMASK(irq); return CONTROL_DENIED_MODE;
    }
    if(FaultManager_InhibitMask()) { __set_PRIMASK(irq); return CONTROL_DENIED_FAULT; }
    if(s_vehicle.lock_mask || !session || session!=s_vehicle.session ||
       (s_vehicle.mode!=VEHICLE_MODE_ARM_WAIT && s_vehicle.mode!=VEHICLE_MODE_REMOTE)) {
        VehicleControl_InvalidateArmNeutral(); __set_PRIMASK(irq); return CONTROL_DENIED_MODE;
    }
    if(s_drive_seq_valid && !Newer(seq,s_drive_seq)) { VehicleControl_InvalidateArmNeutral(); __set_PRIMASK(irq); return CONTROL_DENIED_MODE; }
    s_drive_seq=seq; s_drive_seq_valid=1;
    s_input_throttle=throttle; s_input_steering=steering; s_input_ms=now; s_input_seen=1;
    throttle=Deadband(throttle); steering=Deadband(steering);
    centered=throttle==0 && steering==0;
    if(s_vehicle.mode==VEHICLE_MODE_ARM_WAIT) {
        if(!centered || now-s_last_arm_frame>ARM_MAX_GAP_MS) {
            s_neutral_started=0; s_neutral_frames=0;
        }
        s_last_arm_frame=now;
        if(centered) {
            if(!s_neutral_started) { s_neutral_since=now; s_neutral_started=1; }
            if(s_neutral_frames<UINT8_MAX) ++s_neutral_frames;
            if(s_neutral_frames>=ARM_MIN_FRAMES && now-s_neutral_since>=ARM_NEUTRAL_MS) {
                s_vehicle.mode=VEHICLE_MODE_REMOTE;
                s_last_drive_ms=now; s_drive_seen=1;
                /* Grant frame is neutral; motion needs a subsequent fresh DRIVE. */
                s_vehicle.throttle=0; s_vehicle.steering=0;
                __set_PRIMASK(irq); return CONTROL_OK;
            }
        }
        __set_PRIMASK(irq); return CONTROL_PENDING;
    }
    s_vehicle.throttle=throttle; s_vehicle.steering=steering;
    s_last_drive_ms=now;
    __set_PRIMASK(irq); return CONTROL_OK;
}
static void ApplyDrive(void)
{
    const AppParameters_t *p=Parameters_Get();
    int32_t left=(int32_t)s_vehicle.throttle+s_vehicle.steering;
    int32_t right=(int32_t)s_vehicle.throttle-s_vehicle.steering;
    int32_t peak=left<0?-left:left,rabs=right<0?-right:right;
    if(rabs>peak) peak=rabs;
    if(peak>1000) { left=left*1000/peak; right=right*1000/peak; }
    left=left*p->remote_limit/1000; right=right*p->remote_limit/1000;
    MotorControl_CommandSigned((MotorId_t)p->wheel[0].motor_id,(int16_t)(left*p->wheel[0].drive_polarity));
    MotorControl_CommandSigned((MotorId_t)p->wheel[1].motor_id,(int16_t)(right*p->wheel[1].drive_polarity));
}
void VehicleControl_Task10ms(void)
{
    VehicleControl_SafetyTick1ms();
    if(FaultManager_InhibitMask()) {
        if(FaultManager_InStartupFilter()) MotorControl_StopAllImmediate();
        else VehicleControl_RequestStop(VEHICLE_STOP_FAULT);
        return;
    }
    if(s_vehicle.lock_mask) { MotorControl_StopAllImmediate(); return; }
    if(s_vehicle.mode==VEHICLE_MODE_REMOTE) ApplyDrive();
    else if(s_vehicle.mode==VEHICLE_MODE_CAL && s_pulse_active) {
        MotorControl_CommandSigned((MotorId_t)s_pulse_motor,s_pulse_duty);
        MotorControl_CommandSigned((MotorId_t)(s_pulse_motor^1U),0);
    } else MotorControl_StopAllImmediate();
}
ControlResult_t VehicleControl_RequestUnlock(void)
{
    uint32_t irq=__get_PRIMASK();
    ControlResult_t result=CONTROL_OK;
    __disable_irq();
    if(s_vehicle.mode!=VEHICLE_MODE_LOCKED) result=CONTROL_DENIED_MODE;
    else if(FaultManager_InhibitMask()) result=CONTROL_DENIED_FAULT;
    else if(s_vehicle.lock_mask&VEHICLE_STOP_OVERRUN) result=CONTROL_DENIED_MODE;
    else if(BspInput_StopPressed() || (BspInput_GetHeld()&BSP_INPUT_KEY4)) result=CONTROL_DENIED_MODE;
    else if(!VehicleControl_IsCentered() || !OutputsZero()) result=CONTROL_DENIED_CENTER;
    else if(!Parameters_Validate(Parameters_Get())) result=CONTROL_DENIED_CONFIG;
    else {
        Revoke(); s_vehicle.lock_mask=0; s_vehicle.link_lost=0; s_vehicle.estop_latched=0;
        s_vehicle.mode=VEHICLE_MODE_STANDBY;
    }
    __set_PRIMASK(irq); return result;
}
ControlResult_t VehicleControl_RequestLimit(uint16_t value,uint32_t expected,uint8_t remote)
{
    uint16_t old=Parameters_Get()->remote_limit;
    if(value>APP_MOTOR_MAX_DUTY_PERMILLE) return CONTROL_RANGE;
    if(expected!=Parameters_Revision()) return CONTROL_REV_CONFLICT;
    if(FaultManager_InhibitMask()) return CONTROL_DENIED_FAULT;
    if(remote && (s_vehicle.mode!=VEHICLE_MODE_STANDBY || s_vehicle.lock_mask)) return CONTROL_DENIED_MODE;
    if(s_vehicle.mode==VEHICLE_MODE_CAL) return CONTROL_DENIED_MODE;
    if(value>old && (!OutputsZero() || !VehicleControl_IsCentered())) return CONTROL_DENIED_CENTER;
    if(s_vehicle.mode!=VEHICLE_MODE_MAINT && (value>old || !value || s_vehicle.mode==VEHICLE_MODE_ARM_WAIT))
        VehicleControl_RequestDisarm();
    if(Parameters_SetRemoteLimit(value)!=HAL_OK) return CONTROL_RANGE;
    if(value<old) MotorControl_ClampImmediate(value);
    return CONTROL_OK;
}
uint8_t VehicleControl_CanEditConfiguration(void)
{
    return OutputsZero() && !s_pulse_active && !FaultManager_InhibitMask() &&
      (s_vehicle.mode==VEHICLE_MODE_STANDBY || s_vehicle.mode==VEHICLE_MODE_MAINT ||
       s_vehicle.mode==VEHICLE_MODE_CAL ||
       (s_vehicle.mode==VEHICLE_MODE_LOCKED && !(s_vehicle.lock_mask&~VEHICLE_STOP_CONFIG)));
}
uint8_t VehicleControl_CanSave(void)
{
    return OutputsZero() && !s_pulse_active && !s_vehicle.session && !FaultManager_InhibitMask() &&
           s_vehicle.mode!=VEHICLE_MODE_REMOTE && s_vehicle.mode!=VEHICLE_MODE_ARM_WAIT;
}
ControlResult_t VehicleControl_RequestSave(uint32_t expected)
{
    if(expected!=Parameters_Revision()) return CONTROL_REV_CONFLICT;
    if(!VehicleControl_CanSave()) return CONTROL_DENIED_MODE;
    return Parameters_Save()==HAL_OK?CONTROL_OK:CONTROL_SAVE_ERROR;
}
ControlResult_t VehicleControl_BeginMaintenance(void)
{
    if(FaultManager_InhibitMask()) return CONTROL_DENIED_FAULT;
    if(s_vehicle.lock_mask || s_vehicle.mode!=VEHICLE_MODE_STANDBY) return CONTROL_DENIED_MODE;
    if(!OutputsZero() || !VehicleControl_IsCentered()) return CONTROL_DENIED_CENTER;
    Revoke(); s_vehicle.mode=VEHICLE_MODE_MAINT; return CONTROL_OK;
}
void VehicleControl_EndMaintenance(void)
{
    if(s_vehicle.mode==VEHICLE_MODE_MAINT) VehicleControl_RequestDisarm();
}
ControlResult_t VehicleControl_BeginCalibration(void)
{
#if !APP_ENABLE_CALIBRATION_WIZARD
    return CONTROL_UNSUPPORTED;
#else
    if(FaultManager_InhibitMask()) return CONTROL_DENIED_FAULT;
    if(s_vehicle.lock_mask || (s_vehicle.mode!=VEHICLE_MODE_STANDBY && s_vehicle.mode!=VEHICLE_MODE_MAINT))
        return CONTROL_DENIED_MODE;
    if(!OutputsZero() || !VehicleControl_IsCentered()) return CONTROL_DENIED_CENTER;
    Revoke(); s_vehicle.mode=VEHICLE_MODE_CAL;
    return CONTROL_OK;
#endif
}
ControlResult_t VehicleControl_CalibrationPulse(uint8_t motor,int16_t duty)
{
    uint32_t irq=__get_PRIMASK();
    ControlResult_t result=CONTROL_OK;
    __disable_irq();
    if(motor>1 || duty==0 || duty>(int16_t)CAL_PWM_CAP || duty<-(int16_t)CAL_PWM_CAP) result=CONTROL_RANGE;
    else if(FaultManager_InhibitMask()) result=CONTROL_DENIED_FAULT;
    else if(BspInput_StopPressed() || !WheelCalibration_PulseAuthorized(motor,duty) ||
            s_vehicle.mode!=VEHICLE_MODE_CAL || s_vehicle.lock_mask || s_pulse_active || !OutputsZero())
        result=CONTROL_DENIED_MODE;
    else {
        s_pulse_motor=motor; s_pulse_duty=duty; s_pulse_started=HAL_GetTick(); s_pulse_active=1;
        MotorControl_CommandSigned((MotorId_t)motor,duty);
    }
    __set_PRIMASK(irq); return result;
}
void VehicleControl_EndPulse(void)
{
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    s_pulse_active=0; MotorControl_StopAllImmediate(); __set_PRIMASK(irq);
}
void VehicleControl_EndCalibration(uint8_t aborted)
{
    VehicleControl_RequestStop(aborted?VEHICLE_STOP_CAL_ABORT:VEHICLE_STOP_CAL_EXIT);
}
uint8_t VehicleControl_PulseActive(void) { return s_pulse_active; }
uint8_t VehicleControl_OutputAllowed(uint8_t motor)
{
    if(motor>1 || BspInput_StopPressed() || s_vehicle.lock_mask || FaultManager_InhibitMask()) return 0;
    if(s_vehicle.mode==VEHICLE_MODE_REMOTE)
        return s_vehicle.session!=0 && DriveConfigurationAllowed() &&
               HAL_GetTick()-s_last_drive_ms<APP_VEHICLE_REMOTE_TIMEOUT_MS;
    return s_vehicle.mode==VEHICLE_MODE_CAL && s_pulse_active && motor==s_pulse_motor &&
           HAL_GetTick()-s_pulse_started<CAL_PULSE_MS;
}
uint16_t VehicleControl_OutputLimit(void)
{
    if(s_vehicle.mode==VEHICLE_MODE_REMOTE) return Parameters_Get()->remote_limit;
    if(s_vehicle.mode==VEHICLE_MODE_CAL && s_pulse_active) return CAL_PWM_CAP;
    return 0;
}
void VehicleControl_GetStatus(VehicleStatus_t *out)
{
    uint32_t irq,age; const AppParameters_t *p;
    if(!out) return;
    irq=__get_PRIMASK(); __disable_irq();
    *out=s_vehicle; p=Parameters_Get();
    out->left_output=(int16_t)(BspMotor_GetOutput((MotorId_t)p->wheel[0].motor_id)*p->wheel[0].drive_polarity);
    out->right_output=(int16_t)(BspMotor_GetOutput((MotorId_t)p->wheel[1].motor_id)*p->wheel[1].drive_polarity);
    out->output_zero=OutputsZero(); out->speed_limit=p->remote_limit;
    out->wheel_verified=p->wheel_verified; out->config_revision=Parameters_Revision();
    age=HAL_GetTick()-s_last_drive_ms;
    out->link_age_ms=(!s_drive_seen || age>UINT16_MAX)?UINT16_MAX:(uint16_t)age;
    __set_PRIMASK(irq);
}
uint8_t VehicleControl_IsRemoteLinkOk(void)
{
    return s_vehicle.mode==VEHICLE_MODE_REMOTE && !s_vehicle.lock_mask &&
           HAL_GetTick()-s_last_drive_ms<APP_VEHICLE_REMOTE_TIMEOUT_MS;
}
uint8_t VehicleControl_IsEmergencyStopped(void) { return s_vehicle.lock_mask!=0; }
void VehicleControl_Stop(void) { VehicleControl_RequestDisarm(); }
void VehicleControl_EmergencyStop(void) { VehicleControl_RequestStop(VEHICLE_STOP_REMOTE); }
void VehicleControl_ClearEmergencyStop(void) { (void)VehicleControl_RequestUnlock(); }
void VehicleControl_EnterLocal(void) { VehicleControl_RequestDisarm(); }
uint8_t VehicleControl_InDirectionSetup(void) { return s_vehicle.mode==VEHICLE_MODE_CAL; }
uint8_t VehicleControl_WaitingForNeutral(void) { return s_vehicle.mode==VEHICLE_MODE_ARM_WAIT; }
