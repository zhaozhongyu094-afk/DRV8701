#include "wheel_calibration.h"
#include "app_config.h"
#include "bsp_encoder.h"
#include "fault_manager.h"
#include <string.h>

#define CAL_TOTAL_MS 300000UL
#define CAL_MAX_PULSES 12U
#define CAL_ERROR_OBSERVATION 1U
#define CAL_ERROR_ENCODER 2U
#define CAL_ERROR_TIMEOUT 3U
#define CAL_ERROR_LIMIT 4U
#define CAL_ERROR_SAFETY 5U
static WheelCalibrationStatus_t s_cal;
static uint32_t s_started,s_pulse_started,s_encoder_start[2];
static uint8_t s_pulses,s_failures,s_encoder_round;

static void InvalidateEncoder(uint8_t wheel)
{
    s_cal.candidate.wheel[wheel].encoder_verified=0;
    s_cal.candidate.wheel[wheel].cpr=0;
}
static void DiscardEncoderRound(void)
{
    uint8_t i;
    for(i=0;i<2;i++) {
        InvalidateEncoder(i);
        /* An incomplete cross-mapping can temporarily duplicate channels. */
        s_cal.candidate.wheel[i].encoder_id=i;
        s_cal.candidate.wheel[i].encoder_sign=1;
    }
    s_encoder_round=0;
}
uint8_t WheelCalibration_CandidateAuthorized(const AppParameters_t *p)
{
    return p==&s_cal.candidate && s_cal.state==CAL_REVIEW_ALL &&
           s_cal.left_ok && s_cal.right_ok && s_cal.candidate.wheel_verified &&
           s_encoder_round!=1U;
}

void WheelCalibration_Init(void) { memset(&s_cal,0,sizeof(s_cal)); }
uint8_t WheelCalibration_Active(void)
{
    return s_cal.state!=CAL_IDLE && s_cal.state!=CAL_DONE && s_cal.state!=CAL_ABORT;
}
uint8_t WheelCalibration_PulseAuthorized(uint8_t motor,int16_t duty)
{
    uint8_t wheel;
    const WheelParameters_t *w;
    if(s_cal.state==CAL_L_READY) wheel=0;
    else if(s_cal.state==CAL_R_READY && s_cal.left_ok) wheel=1;
    else return 0;
    w=&s_cal.candidate.wheel[wheel];
    return motor==w->motor_id && duty==(int16_t)(100*w->drive_polarity);
}
ControlResult_t WheelCalibration_Begin(void)
{
#if !APP_ENABLE_CALIBRATION_WIZARD
    return CONTROL_UNSUPPORTED;
#else
    ControlResult_t result;
    if(WheelCalibration_Active()) return CONTROL_DENIED_MODE;
    result=VehicleControl_BeginCalibration();
    if(result!=CONTROL_OK) return result;
    memset(&s_cal,0,sizeof(s_cal));
    Parameters_GetCopy(&s_cal.candidate);
    s_cal.candidate.wheel_verified=0;
    s_cal.state=CAL_SAFE; s_cal.turns=5;
    s_started=HAL_GetTick(); s_pulses=0; s_failures=0; s_encoder_round=0;
    return CONTROL_OK;
#endif
}
static void Abort(uint8_t error)
{
    s_cal.error=error;
    s_cal.state=CAL_ABORT;
    VehicleControl_EndCalibration(1);
}
static void Check(uint8_t error)
{
    VehicleControl_EndPulse();
    if(s_encoder_round==1U) DiscardEncoderRound();
    s_cal.error=error;
    s_cal.state=CAL_CHECK;
    if(++s_failures>=3U) Abort(error);
}
void WheelCalibration_Task10ms(void)
{
    VehicleStatus_t state;
    unsigned i;
    if(!WheelCalibration_Active()) return;
    VehicleControl_GetStatus(&state);
    /* SAVE follows a completed atomic apply and its intentional CAL_EXIT lock. */
    if(s_cal.state==CAL_SAVE && s_cal.applied) {
        if(state.lock_mask & ~VEHICLE_STOP_CAL_EXIT) Abort(CAL_ERROR_SAFETY);
        return;
    }
    if(state.mode!=VEHICLE_MODE_CAL || state.lock_mask || FaultManager_InhibitMask()) {
        Abort(CAL_ERROR_SAFETY); return;
    }
    if(HAL_GetTick()-s_started>=CAL_TOTAL_MS) { Abort(CAL_ERROR_TIMEOUT); return; }
    if(s_cal.state==CAL_L_PULSE || s_cal.state==CAL_R_PULSE) {
        uint32_t elapsed=HAL_GetTick()-s_pulse_started;
        s_cal.pulse_remaining_ms=elapsed>=500?0:500-elapsed;
        if(!VehicleControl_PulseActive())
            s_cal.state=s_cal.state==CAL_L_PULSE?CAL_L_SETTLE:CAL_R_SETTLE;
    }
    if(s_cal.state==CAL_ENC_L_RECORD || s_cal.state==CAL_ENC_R_RECORD)
        for(i=0;i<2;i++) s_cal.delta[i]=(int32_t)((uint32_t)BspEncoder_GetCount((MotorId_t)i)-s_encoder_start[i]);
}
static ControlResult_t StartPulse(uint8_t wheel)
{
    const WheelParameters_t *w=&s_cal.candidate.wheel[wheel];
    ControlResult_t result;
    if(s_pulses>=CAL_MAX_PULSES) { Abort(CAL_ERROR_LIMIT); return CONTROL_DENIED_MODE; }
    result=VehicleControl_CalibrationPulse(w->motor_id,(int16_t)(100*w->drive_polarity));
    if(result!=CONTROL_OK) return result;
    ++s_pulses; s_pulse_started=HAL_GetTick(); s_cal.pulse_remaining_ms=500;
    s_cal.state=wheel==0?CAL_L_PULSE:CAL_R_PULSE;
    return CONTROL_OK;
}
static void RestartWheels(void)
{
    s_cal.left_ok=0; s_cal.right_ok=0; s_cal.candidate.wheel_verified=0;
    s_cal.state=CAL_L_READY;
}
static void SwapMotors(void)
{
    uint8_t motor=s_cal.candidate.wheel[0].motor_id;
    int8_t polarity=s_cal.candidate.wheel[0].drive_polarity;
    s_cal.candidate.wheel[0].motor_id=s_cal.candidate.wheel[1].motor_id;
    s_cal.candidate.wheel[0].drive_polarity=s_cal.candidate.wheel[1].drive_polarity;
    s_cal.candidate.wheel[1].motor_id=motor;
    s_cal.candidate.wheel[1].drive_polarity=polarity;
    /* Keep drive polarity attached to physical output. Encoder association is
       independent and must be re-observed after a changed wheel mapping. */
    InvalidateEncoder(0);
    InvalidateEncoder(1);
    RestartWheels();
}
static void EncoderStart(uint8_t wheel)
{
    unsigned i;
    for(i=0;i<2;i++) {
        s_encoder_start[i]=(uint32_t)BspEncoder_GetCount((MotorId_t)i); s_cal.delta[i]=0;
    }
    s_cal.state=wheel==0?CAL_ENC_L_RECORD:CAL_ENC_R_RECORD;
}
static ControlResult_t EncoderFinish(uint8_t wheel)
{
    int64_t d[2],magnitude;
    uint32_t cpr;
    uint8_t channel;
    unsigned i;
    for(i=0;i<2;i++) {
        s_cal.delta[i]=(int32_t)((uint32_t)BspEncoder_GetCount((MotorId_t)i)-s_encoder_start[i]);
        d[i]=s_cal.delta[i]; if(d[i]<0) d[i]=-d[i];
    }
    /* No guessing when both encoders move or neither produces edges. */
    if((d[0] && d[1]) || (!d[0] && !d[1]) || HAL_GetTick()-BspEncoder_LastSampleMs()>20U) {
        Check(CAL_ERROR_ENCODER); return CONTROL_DENIED_CONFIG;
    }
    channel=d[0]?0:1;
    if(wheel==1 && channel==s_cal.candidate.wheel[0].encoder_id) {
        Check(CAL_ERROR_ENCODER); return CONTROL_DENIED_CONFIG;
    }
    magnitude=d[channel];
    cpr=(uint32_t)((magnitude+s_cal.turns/2U)/s_cal.turns);
    if(!cpr || cpr>UINT16_MAX) { Check(CAL_ERROR_ENCODER); return CONTROL_RANGE; }
    s_cal.candidate.wheel[wheel].encoder_id=channel;
    s_cal.candidate.wheel[wheel].encoder_sign=s_cal.delta[channel]<0?-1:1;
    s_cal.candidate.wheel[wheel].cpr=(uint16_t)cpr;
    s_cal.candidate.wheel[wheel].encoder_verified=1;
    if(wheel==1) s_encoder_round=2;
    /* Intermediate candidate may duplicate old right channel. It is never active. */
    s_cal.state=wheel==0?CAL_ENC_L_RESULT:CAL_ENC_R_RESULT;
    return CONTROL_OK;
}
ControlResult_t WheelCalibration_Confirm(uint8_t choice)
{
    ControlResult_t result=CONTROL_OK;
    WheelCalibration_Task10ms();
    switch(s_cal.state) {
    case CAL_SAFE: s_cal.state=CAL_L_READY; break;
    case CAL_L_READY: return StartPulse(0);
    case CAL_R_READY: return StartPulse(1);
    case CAL_L_SETTLE: s_cal.state=CAL_L_WHICH; break;
    case CAL_R_SETTLE: s_cal.state=CAL_R_WHICH; break;
    case CAL_L_WHICH:
        if(choice==0) s_cal.state=CAL_L_DIR;
        else if(choice==1) SwapMotors();
        else if(choice<=4) Check(CAL_ERROR_OBSERVATION);
        else result=CONTROL_RANGE;
        break;
    case CAL_R_WHICH:
        if(choice==1) s_cal.state=CAL_R_DIR;
        else if(choice<=4) Check(CAL_ERROR_OBSERVATION);
        else result=CONTROL_RANGE;
        break;
    case CAL_L_DIR:
        if(choice==0) { s_cal.left_ok=1; s_cal.state=CAL_R_READY; }
        else if(choice==1) {
            s_cal.candidate.wheel[0].drive_polarity=(int8_t)-s_cal.candidate.wheel[0].drive_polarity;
            InvalidateEncoder(0);
            s_cal.left_ok=0; s_cal.state=CAL_L_READY;
        } else if(choice==2) Check(CAL_ERROR_OBSERVATION);
        else result=CONTROL_RANGE;
        break;
    case CAL_R_DIR:
        if(choice==0 && s_cal.left_ok) { s_cal.right_ok=1; s_cal.state=CAL_REVIEW_MAP; }
        else if(choice==1) {
            s_cal.candidate.wheel[1].drive_polarity=(int8_t)-s_cal.candidate.wheel[1].drive_polarity;
            InvalidateEncoder(1);
            s_cal.right_ok=0; s_cal.state=CAL_R_READY;
        } else if(choice==2) Check(CAL_ERROR_OBSERVATION);
        else result=CONTROL_RANGE;
        break;
    case CAL_REVIEW_MAP:
        if(!s_cal.left_ok || !s_cal.right_ok) return CONTROL_DENIED_CONFIG;
        if(choice==0) {
            DiscardEncoderRound();
            s_encoder_round=1;
            s_cal.state=CAL_ENC_L_READY;
        } else if(choice==1) s_cal.state=CAL_REVIEW_ALL;
        else result=CONTROL_RANGE;
        break;
    case CAL_ENC_L_READY: EncoderStart(0); break;
    case CAL_ENC_R_READY: EncoderStart(1); break;
    case CAL_ENC_L_RECORD: return EncoderFinish(0);
    case CAL_ENC_R_RECORD: return EncoderFinish(1);
    case CAL_ENC_L_RESULT: s_cal.state=CAL_ENC_R_READY; break;
    case CAL_ENC_R_RESULT: s_cal.state=CAL_REVIEW_ALL; break;
    case CAL_REVIEW_ALL:
        if(choice==1) { WheelCalibration_Cancel(); break; }
        if(choice!=0) return CONTROL_RANGE;
        if(!s_cal.left_ok || !s_cal.right_ok) return CONTROL_DENIED_CONFIG;
        s_cal.candidate.wheel_verified=1;
        if(!Parameters_Validate(&s_cal.candidate) || Parameters_Set(&s_cal.candidate)!=HAL_OK)
            return CONTROL_DENIED_CONFIG;
        s_cal.applied=1; s_cal.state=CAL_SAVE;
        VehicleControl_EndCalibration(0);
        break;
    case CAL_SAVE:
        if(choice==0) {
            result=VehicleControl_RequestSave(Parameters_Revision());
            s_cal.save_error=result!=CONTROL_OK;
            if(result==CONTROL_OK) s_cal.state=CAL_DONE;
        } else if(choice==1) s_cal.state=CAL_DONE;
        else result=CONTROL_RANGE;
        break;
    case CAL_CHECK:
        if(choice==0) { s_cal.error=0; RestartWheels(); }
        else if(choice==1) WheelCalibration_Cancel();
        else result=CONTROL_RANGE;
        break;
    default: result=CONTROL_DENIED_MODE; break;
    }
    return result;
}
void WheelCalibration_AdjustTurns(int8_t delta)
{
    int16_t value;
    if(s_cal.state!=CAL_ENC_L_READY && s_cal.state!=CAL_ENC_R_READY) return;
    value=(int16_t)s_cal.turns+delta;
    if(value<1) value=1;
    if(value>10) value=10;
    s_cal.turns=(uint8_t)value;
}
void WheelCalibration_Cancel(void)
{
    if(s_cal.state==CAL_IDLE) return;
    VehicleControl_EndCalibration(0);
    /* An already applied whole RAM config remains active and explicitly dirty. */
    s_cal.state=CAL_ABORT;
}
void WheelCalibration_Close(void)
{
    if(WheelCalibration_Active()) WheelCalibration_Cancel();
    s_cal.state=CAL_IDLE;
}
void WheelCalibration_GetStatus(WheelCalibrationStatus_t *out)
{
    if(out) *out=s_cal;
}
