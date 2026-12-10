#include "motor_control.h"
#include "app_config.h"
#include "parameters.h"
#include "vehicle_control.h"
#include "bsp_encoder.h"
#include "fault_manager.h"
#include <string.h>

typedef struct {
    MotorStatus_t status;
    uint32_t stopped_at, window_tick, window_count, speed_tick;
    int8_t stopped_direction;
} MotorRuntime_t;
static MotorRuntime_t s_motor[MOTOR_COUNT];
static volatile uint8_t s_fault_mask, s_safety_inhibit;

static const WheelParameters_t *WheelForMotor(unsigned motor)
{
    const AppParameters_t *p=Parameters_Get();
    return &p->wheel[p->wheel[0].motor_id==motor?0:1];
}
static void RecordStop(MotorRuntime_t *m,uint32_t now)
{
    if(m->status.output_permille) {
        m->stopped_direction=m->status.output_permille>0?1:-1;
        m->stopped_at=now;
    }
    m->status.output_permille=0;
}
static void WriteOutput(MotorId_t id,int16_t value)
{
    /* SetOutput(0) would raise DIR before clearing a negative PWM compare.
     * Keep the last pin direction until a nonzero command clears deadtime. */
    if(value) BspMotor_SetOutput(id,value);
    else BspMotor_Stop(id);
}
void MotorControl_ResetSpeedWindow(void)
{
    unsigned i;
    for(i=0;i<MOTOR_COUNT;i++) {
        const WheelParameters_t *w=WheelForMotor(i);
        s_motor[i].window_tick=HAL_GetTick();
        s_motor[i].window_count=(uint32_t)BspEncoder_GetCount((MotorId_t)w->encoder_id);
        s_motor[i].status.speed_rpm=0;
        s_motor[i].status.speed_valid=0;
        s_motor[i].speed_tick=0;
    }
}
void MotorControl_Init(void)
{
    unsigned i;
    memset(s_motor,0,sizeof(s_motor));
    s_fault_mask=0; s_safety_inhibit=0;
    for(i=0;i<MOTOR_COUNT;i++) s_motor[i].status.direction=1;
    MotorControl_ResetSpeedWindow();
    BspMotor_StopAll();
}
static void SpeedSample(unsigned i,uint32_t now)
{
    MotorRuntime_t *m=&s_motor[i];
    const WheelParameters_t *w=WheelForMotor(i);
    uint32_t count=(uint32_t)BspEncoder_GetCount((MotorId_t)w->encoder_id);
    uint32_t elapsed=now-m->window_tick;
    m->status.encoder_count=(int32_t)count;
    if(!w->encoder_verified || !w->cpr || now-BspEncoder_LastSampleMs()>20U || elapsed>250U) {
        m->status.speed_valid=0; m->status.speed_rpm=0;
        m->window_tick=now; m->window_count=count;
        return;
    }
    if(elapsed>=100U) {
        int32_t delta=(int32_t)(count-m->window_count);
        int64_t rpm=(int64_t)delta*w->encoder_sign*60000/((int64_t)w->cpr*elapsed);
        if(rpm>INT32_MAX) rpm=INT32_MAX;
        if(rpm<INT32_MIN) rpm=INT32_MIN;
        m->status.speed_rpm=(int32_t)rpm; m->status.speed_valid=1;
        m->speed_tick=now; m->window_tick=now; m->window_count=count;
    }
}
static uint8_t Allowed(unsigned motor)
{
    return !s_fault_mask && !s_safety_inhibit && !FaultManager_InhibitMask() &&
           VehicleControl_OutputAllowed((uint8_t)motor);
}
void MotorControl_Task10ms(void)
{
    unsigned i;
    uint32_t now=HAL_GetTick();
    for(i=0;i<MOTOR_COUNT;i++) {
        MotorRuntime_t *m=&s_motor[i];
        int16_t output=m->status.output_permille,desired=0;
        uint8_t reversing=0;
        uint16_t cap=VehicleControl_OutputLimit();
        uint32_t irq;
        SpeedSample(i,now);
        if(m->status.run_requested) desired=(int16_t)(m->status.direction*m->status.duty_permille);
        if(cap>APP_MOTOR_MAX_DUTY_PERMILLE) cap=APP_MOTOR_MAX_DUTY_PERMILLE;
        if(desired>(int16_t)cap) desired=(int16_t)cap;
        if(desired<-(int16_t)cap) desired=-(int16_t)cap;
        if(output>(int16_t)cap) output=(int16_t)cap;
        if(output<-(int16_t)cap) output=-(int16_t)cap;
        if(!Allowed(i)) {
            irq=__get_PRIMASK(); __disable_irq();
            m->status.run_requested=0;
            RecordStop(m,now);
            m->status.state=(s_fault_mask||FaultManager_InhibitMask())?MOTOR_STATE_FAULT:MOTOR_STATE_STOPPED;
            BspMotor_Stop((MotorId_t)i);
            __set_PRIMASK(irq);
            continue;
        }
        if(output && ((output<0 && desired>0)||(output>0 && desired<0))) {
            RecordStop(m,now); output=0;
        }
        if(now-m->stopped_at>=APP_MOTOR_REVERSE_DEADTIME_MS) m->stopped_direction=0;
        if((desired>0 && m->stopped_direction<0)||(desired<0 && m->stopped_direction>0)) {
            desired=0; reversing=1;
        }
        if(output<desired) { output+=APP_MOTOR_RAMP_STEP_PERMILLE; if(output>desired) output=desired; }
        else if(output>desired) { output-=APP_MOTOR_RAMP_STEP_PERMILLE; if(output<desired) output=desired; }
        irq=__get_PRIMASK(); __disable_irq();
        /* Atomic last-mile gate: no IRQ stop or expired pulse can be overwritten. */
        if(!Allowed(i)) {
            m->status.run_requested=0; RecordStop(m,now); BspMotor_Stop((MotorId_t)i);
            m->status.state=(s_fault_mask||FaultManager_InhibitMask())?MOTOR_STATE_FAULT:MOTOR_STATE_STOPPED;
        } else {
            if(output) { m->stopped_direction=0; m->status.output_permille=output; }
            else RecordStop(m,now);
            WriteOutput((MotorId_t)i,output);
            m->status.state=reversing?MOTOR_STATE_REVERSING:(output?MOTOR_STATE_RUNNING:MOTOR_STATE_STOPPED);
        }
        __set_PRIMASK(irq);
    }
}
void MotorControl_CommandSigned(MotorId_t id,int16_t value)
{
    int32_t v=value; uint32_t irq;
    if(id>=MOTOR_COUNT) return;
    if(v>(int32_t)APP_MOTOR_MAX_DUTY_PERMILLE) v=APP_MOTOR_MAX_DUTY_PERMILLE;
    if(v<-(int32_t)APP_MOTOR_MAX_DUTY_PERMILLE) v=-(int32_t)APP_MOTOR_MAX_DUTY_PERMILLE;
    irq=__get_PRIMASK(); __disable_irq();
    s_motor[id].status.direction=v<0?-1:1;
    s_motor[id].status.duty_permille=(uint16_t)(v<0?-v:v);
    s_motor[id].status.run_requested=(v!=0 && Allowed(id))?1:0;
    __set_PRIMASK(irq);
}
void MotorControl_Stop(MotorId_t id) { if(id<MOTOR_COUNT) s_motor[id].status.run_requested=0; }
void MotorControl_StopAll(void) { MotorControl_Stop(MOTOR_1); MotorControl_Stop(MOTOR_2); }
void MotorControl_StopAllImmediate(void)
{
    unsigned i; uint32_t irq=__get_PRIMASK(),now=HAL_GetTick();
    __disable_irq();
    for(i=0;i<MOTOR_COUNT;i++) {
        s_motor[i].status.run_requested=0; RecordStop(&s_motor[i],now);
        s_motor[i].status.state=s_fault_mask?MOTOR_STATE_FAULT:MOTOR_STATE_STOPPED;
    }
    BspMotor_StopAll(); __set_PRIMASK(irq);
}
void MotorControl_ClampImmediate(uint16_t cap)
{
    unsigned i; uint32_t irq=__get_PRIMASK();
    if(cap>APP_MOTOR_MAX_DUTY_PERMILLE) cap=APP_MOTOR_MAX_DUTY_PERMILLE;
    __disable_irq();
    for(i=0;i<MOTOR_COUNT;i++) {
        MotorRuntime_t *m=&s_motor[i]; int16_t value=m->status.output_permille;
        if(m->status.duty_permille>cap) m->status.duty_permille=cap;
        if(value>(int16_t)cap) value=(int16_t)cap;
        if(value<-(int16_t)cap) value=-(int16_t)cap;
        if(!Allowed(i)) value=0;
        if(value==0) RecordStop(m,HAL_GetTick()); else m->status.output_permille=value;
        WriteOutput((MotorId_t)i,value);
    }
    __set_PRIMASK(irq);
}
void MotorControl_SetFaultMask(uint8_t mask)
{
    s_fault_mask=mask;
    if(mask) MotorControl_StopAllImmediate();
}
void MotorControl_SetSafetyInhibit(uint8_t value)
{
    s_safety_inhibit=value?1:0;
    if(value) MotorControl_StopAllImmediate();
}
void MotorControl_GetStatus(MotorId_t id,MotorStatus_t *out)
{
    uint32_t irq,age;
    if(id>=MOTOR_COUNT || !out) return;
    irq=__get_PRIMASK(); __disable_irq();
    *out=s_motor[id].status;
    out->output_permille=BspMotor_GetOutput(id);
    age=HAL_GetTick()-s_motor[id].speed_tick;
    out->speed_age_ms=age;
    if(age>250U || HAL_GetTick()-BspEncoder_LastSampleMs()>20U) out->speed_valid=0;
    __set_PRIMASK(irq);
}
void MotorControl_GetWheelStatus(uint8_t wheel,MotorStatus_t *out)
{
    WheelParameters_t w;
    if(wheel>1U || !out) return;
    w=Parameters_Get()->wheel[wheel];
    MotorControl_GetStatus((MotorId_t)w.motor_id,out);
    out->output_permille=(int16_t)(out->output_permille*w.drive_polarity);
    out->direction=(int8_t)(out->direction*w.drive_polarity);
}
HAL_StatusTypeDef MotorControl_SetSpeed(MotorId_t id,int32_t rpm)
{
    (void)id; (void)rpm; return HAL_ERROR; /* Measurement only; no PI controller. */
}
