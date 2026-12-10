#include "vehicle_control.h"
#include "app_config.h"
#include "parameters.h"
#include "motor_control.h"
#include "bsp_motor.h"
#include "bsp_input.h"
#include "fault_manager.h"
#include "wheel_calibration.h"
#include "car_telemetry.h"
#include <string.h>

#define CAL_PULSE_MS 500U
#define CAL_PWM_CAP 100U
static volatile VehicleStatus_t s_vehicle;
static volatile uint32_t s_last_drive_ms;
static uint32_t s_drive_seq;
static uint8_t s_drive_seen;
static volatile uint8_t s_pulse_active,s_pulse_motor;
static volatile uint32_t s_pulse_started;
static volatile int16_t s_pulse_duty;

static int16_t Deadband(int16_t v)
{
    return v>=-APP_VEHICLE_JOYSTICK_DEADBAND && v<=APP_VEHICLE_JOYSTICK_DEADBAND?0:v;
}
static uint8_t Newer(uint32_t a,uint32_t b) { uint32_t d=a-b; return d && d<0x80000000UL; }
static uint8_t OutputsZero(void)
{
    return BspMotor_GetOutput(MOTOR_1)==0 && BspMotor_GetOutput(MOTOR_2)==0;
}
static void StopOutputs(void)
{
    s_vehicle.throttle=0; s_vehicle.steering=0;
    s_vehicle.left_output=0; s_vehicle.right_output=0;
    s_pulse_active=0;
    MotorControl_StopAllImmediate();
}
void VehicleControl_Init(void)
{
    memset((void *)&s_vehicle,0,sizeof(s_vehicle));
    s_vehicle.mode=VEHICLE_MODE_STANDBY;
    s_vehicle.speed_limit=Parameters_Get()->remote_limit;
    s_vehicle.link_age_ms=UINT16_MAX;
    s_drive_seen=0; s_last_drive_ms=HAL_GetTick();
    StopOutputs();
    if(!Parameters_Validate(Parameters_Get())) VehicleControl_RequestStop(VEHICLE_STOP_CONFIG);
}
void VehicleControl_RequestStop(uint16_t reason)
{
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    s_vehicle.lock_mask|=reason;
    s_vehicle.mode=VEHICLE_MODE_LOCKED;
    s_vehicle.estop_latched=(s_vehicle.lock_mask&(VEHICLE_STOP_KEY|VEHICLE_STOP_REMOTE))?1:0;
    StopOutputs();
    __set_PRIMASK(irq);
}
void VehicleControl_WaitForCenter(void)
{
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    if(s_vehicle.mode==VEHICLE_MODE_STANDBY || s_vehicle.mode==VEHICLE_MODE_REMOTE) {
        StopOutputs();
        s_vehicle.mode=VEHICLE_MODE_STANDBY;
    }
    __set_PRIMASK(irq);
}
uint8_t VehicleControl_IsCentered(void)
{
    /* Missing, stale and rejected samples cannot stand in for neutral. */
    return VehicleControl_IsRemoteLinkOk() && !s_vehicle.throttle && !s_vehicle.steering;
}
static void ExpireDrive(uint32_t now)
{
    if(s_vehicle.mode==VEHICLE_MODE_REMOTE && now-s_last_drive_ms>=APP_VEHICLE_REMOTE_TIMEOUT_MS) {
        StopOutputs();
        s_vehicle.mode=VEHICLE_MODE_STANDBY;
        s_vehicle.link_lost=1;
    }
}
void VehicleControl_SafetyTick1ms(void)
{
    uint32_t irq=__get_PRIMASK(),now;
    __disable_irq(); now=HAL_GetTick();
    ExpireDrive(now);
    if(s_pulse_active && (s_vehicle.mode!=VEHICLE_MODE_CAL || s_vehicle.lock_mask ||
       now-s_pulse_started>=CAL_PULSE_MS)) VehicleControl_EndPulse();
    __set_PRIMASK(irq);
}
ControlResult_t VehicleControl_AcceptDrive(uint32_t seq,int16_t throttle,
                                          int16_t steering,uint16_t age,uint8_t adc_valid)
{
    uint32_t irq=__get_PRIMASK(),now;
    ControlResult_t result=CONTROL_OK;
    __disable_irq(); now=HAL_GetTick();
    /* A first packet after a gap can precede the periodic timeout handler. */
    ExpireDrive(now);
    if(throttle < -1000 || throttle > 1000 || steering < -1000 || steering > 1000 ||
       !adc_valid || age>CP_ADC_AGE_MS) result=CONTROL_RANGE;
    else if(FaultManager_InhibitMask()) result=CONTROL_DENIED_FAULT;
    else if(s_vehicle.lock_mask || BspInput_StopPressed() ||
            (s_vehicle.mode!=VEHICLE_MODE_STANDBY && s_vehicle.mode!=VEHICLE_MODE_REMOTE))
        result=CONTROL_DENIED_MODE;
    else if(!Parameters_Validate(Parameters_Get()) || !Parameters_Get()->remote_limit)
        result=CONTROL_DENIED_CONFIG;
    else if(s_vehicle.mode==VEHICLE_MODE_REMOTE && !Newer(seq,s_drive_seq))
        result=CONTROL_DENIED_MODE;
    else {
        throttle=Deadband(throttle); steering=Deadband(steering);
        if(s_vehicle.mode==VEHICLE_MODE_STANDBY && (throttle || steering)) {
            result=CONTROL_DENIED_CENTER;
        } else {
            /* A new source starts with a real neutral sample. Only a newer
             * packet can command motion. Rejected frames never reset the age. */
            s_drive_seq=seq; s_last_drive_ms=now; s_drive_seen=1;
            s_vehicle.throttle=throttle; s_vehicle.steering=steering;
            s_vehicle.mode=VEHICLE_MODE_REMOTE;
            s_vehicle.link_lost=0;
        }
    }
    __set_PRIMASK(irq);
    return result;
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
    else if(!OutputsZero()) result=CONTROL_DENIED_CENTER;
    else if(!Parameters_Validate(Parameters_Get())) result=CONTROL_DENIED_CONFIG;
    else {
        StopOutputs(); s_vehicle.lock_mask=0; s_vehicle.link_lost=0; s_vehicle.estop_latched=0;
        s_vehicle.mode=VEHICLE_MODE_STANDBY;
    }
    __set_PRIMASK(irq); return result;
}
static uint8_t Parked(void)
{
    /* Offline local settings are available at rest. During live control both
     * the latest input and the actual, ramped outputs must be zero. */
    return OutputsZero() && !s_pulse_active &&
           (s_vehicle.mode!=VEHICLE_MODE_REMOTE || VehicleControl_IsCentered());
}
ControlResult_t VehicleControl_RequestLimit(uint16_t value,uint32_t expected,uint8_t remote)
{
    uint16_t old=Parameters_Get()->remote_limit;
    if(value>APP_MOTOR_MAX_DUTY_PERMILLE) return CONTROL_RANGE;
    if(expected!=Parameters_Revision()) return CONTROL_REV_CONFLICT;
    if(FaultManager_InhibitMask()) return CONTROL_DENIED_FAULT;
    if(s_vehicle.mode==VEHICLE_MODE_CAL || s_vehicle.lock_mask ||
       (remote && s_vehicle.mode!=VEHICLE_MODE_STANDBY && s_vehicle.mode!=VEHICLE_MODE_REMOTE))
        return CONTROL_DENIED_MODE;
    if((remote || value>old) && !Parked()) return CONTROL_DENIED_CENTER;
    if(value>old || !value) VehicleControl_WaitForCenter();
    if(Parameters_SetRemoteLimit(value)!=HAL_OK) return CONTROL_RANGE;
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
    return Parked() && !s_vehicle.lock_mask && !FaultManager_InhibitMask();
}
ControlResult_t VehicleControl_RequestSave(uint32_t expected)
{
    if(expected!=Parameters_Revision()) return CONTROL_REV_CONFLICT;
    if(!VehicleControl_CanSave()) return CONTROL_DENIED_MODE;
    return Parameters_Save()==HAL_OK?CONTROL_OK:CONTROL_SAVE_ERROR;
}
static ControlResult_t BeginLocal(VehicleMode_t mode)
{
    uint32_t irq=__get_PRIMASK();
    ControlResult_t result=CONTROL_OK;
    __disable_irq();
    if(FaultManager_InhibitMask()) result=CONTROL_DENIED_FAULT;
    else if(s_vehicle.lock_mask || BspInput_StopPressed() ||
            (s_vehicle.mode!=VEHICLE_MODE_STANDBY && s_vehicle.mode!=VEHICLE_MODE_REMOTE &&
             !(mode==VEHICLE_MODE_CAL && s_vehicle.mode==VEHICLE_MODE_MAINT)))
        result=CONTROL_DENIED_MODE;
    else if(!Parked()) result=CONTROL_DENIED_CENTER;
    else { StopOutputs(); s_vehicle.mode=mode; }
    __set_PRIMASK(irq);
    return result;
}
static void EndLocal(VehicleMode_t mode)
{
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    /* A concurrent physical stop or fault owns its own latch. */
    if(s_vehicle.mode==mode) {
        StopOutputs();
        s_vehicle.mode=VEHICLE_MODE_STANDBY;
    }
    __set_PRIMASK(irq);
}
ControlResult_t VehicleControl_BeginMaintenance(void)
{
    return BeginLocal(VEHICLE_MODE_MAINT);
}
void VehicleControl_EndMaintenance(void)
{
    EndLocal(VEHICLE_MODE_MAINT);
}
ControlResult_t VehicleControl_BeginCalibration(void)
{
#if !APP_ENABLE_CALIBRATION_WIZARD
    return CONTROL_UNSUPPORTED;
#else
    return BeginLocal(VEHICLE_MODE_CAL);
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
    (void)aborted;
    EndLocal(VEHICLE_MODE_CAL);
}
uint8_t VehicleControl_PulseActive(void) { return s_pulse_active; }
uint8_t VehicleControl_OutputAllowed(uint8_t motor)
{
    if(motor>1 || BspInput_StopPressed() || s_vehicle.lock_mask || FaultManager_InhibitMask()) return 0;
    if(s_vehicle.mode==VEHICLE_MODE_REMOTE)
        return Parameters_Validate(Parameters_Get()) && Parameters_Get()->remote_limit &&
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
uint8_t VehicleControl_IsEmergencyStopped(void) { return s_vehicle.estop_latched; }
uint8_t VehicleControl_WaitingForNeutral(void) { return s_vehicle.mode==VEHICLE_MODE_STANDBY; }
