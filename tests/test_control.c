#define _GNU_SOURCE
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include "vehicle_control.h"
#include "parameters.h"
#include "motor_control.h"
#include "wheel_calibration.h"
#include "bsp_encoder.h"
#include "bsp_input.h"
#include "fault_manager.h"
#include "app_config.h"

#if !APP_ENABLE_CALIBRATION_WIZARD
#error This suite needs the optional wheel wizard
#endif

static uint32_t tick,irq,sample_tick,counts[2],seq;
static int16_t output[2];
static int8_t direction_pin[2];
static uint8_t fault,held;
static int flash_fail=-1,flash_ops;
static uint8_t timeout_after_commit;
uint32_t HAL_GetTick(void){return tick;}
uint32_t __get_PRIMASK(void){return irq;}
void __disable_irq(void){irq=1;}
void __set_PRIMASK(uint32_t x){irq=x;}
void BspMotor_Init(void){}
void BspMotor_SetOutput(MotorId_t id,int16_t value)
{
    assert(id<2);assert(value>=-500&&value<=500);
    /* bsp_motor.c writes DIR before the new compare value, even at zero.
     * BspMotor_Stop only clears the compare register. */
    direction_pin[id]=value>=0?1:-1;
    output[id]=value;
}
void BspMotor_Stop(MotorId_t id){output[id]=0;}
void BspMotor_StopAll(void){output[0]=output[1]=0;}
void BspMotor_EmergencyStop(void){BspMotor_StopAll();}
int16_t BspMotor_GetOutput(MotorId_t id){return output[id];}
int32_t BspEncoder_GetCount(MotorId_t id){return (int32_t)counts[id];}
uint32_t BspEncoder_LastSampleMs(void){return sample_tick;}
uint8_t BspInput_GetHeld(void){return held;}
uint8_t BspInput_StopPressed(void){return (held&BSP_INPUT_KEY4)!=0;}
uint8_t FaultManager_InhibitMask(void){return fault;}
uint8_t FaultManager_InStartupFilter(void){return 0;}
uint8_t FaultManager_GetActive(void){return fault;}
uint8_t FaultManager_GetLatched(void){return fault;}
HAL_StatusTypeDef HAL_FLASH_Unlock(void){return HAL_OK;}
HAL_StatusTypeDef HAL_FLASH_Lock(void){return HAL_OK;}
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *p,uint32_t *error)
{
    assert(p->PageAddress==0x0800F800 || p->PageAddress==0x0800FC00);assert(p->NbPages==1);
    *error=0;
    if(flash_ops++==flash_fail)return HAL_ERROR;
    memset((void *)(uintptr_t)p->PageAddress,0xff,1024);return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t kind,uint32_t address,uint64_t value)
{
    uint16_t *p=(uint16_t *)(uintptr_t)address;
    assert(kind==1&&address>=0x0800F800&&address<0x08010000&&!(address&1));
    if(flash_ops++==flash_fail)return HAL_ERROR;
    assert((*p&(uint16_t)value)==(uint16_t)value);*p=(uint16_t)value;
    /* The STM32 HAL waits for completion after storing each halfword. */
    if(timeout_after_commit && (address&1023U)==40U) return HAL_TIMEOUT;
    return HAL_OK;
}
static VehicleStatus_t state(void){VehicleStatus_t s;VehicleControl_GetStatus(&s);return s;}
static WheelCalibrationStatus_t cal(void){WheelCalibrationStatus_t s;WheelCalibration_GetStatus(&s);return s;}
static void run(unsigned ms,int foreground)
{
    while(ms--){++tick;sample_tick=tick;VehicleControl_SafetyTick1ms();
        if(foreground&&tick%10==0){WheelCalibration_Task10ms();VehicleControl_Task10ms();MotorControl_Task10ms();}}
}
static void boot(int clear)
{
    if(clear)memset((void *)0x08000000,0xff,65536);
    tick=1000;sample_tick=tick;irq=0;fault=held=0;seq=0;
    direction_pin[0]=direction_pin[1]=1;
    counts[0]=counts[1]=0;flash_ops=0;flash_fail=-1;timeout_after_commit=0;
    Parameters_Init();MotorControl_Init();VehicleControl_Init();WheelCalibration_Init();
}
static void finish_wheels(void)
{
    unsigned wheel;
    if(cal().state==CAL_SAFE) assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    for(wheel=0;wheel<2;wheel++) {
        assert(cal().state==(wheel?CAL_R_READY:CAL_L_READY));
        assert(WheelCalibration_Confirm(0)==CONTROL_OK);run(500,1);
        assert(WheelCalibration_Confirm(0)==CONTROL_OK); /* observed stopped */
        assert(WheelCalibration_Confirm((uint8_t)wheel)==CONTROL_OK);
        assert(WheelCalibration_Confirm(0)==CONTROL_OK); /* forward verified */
    }
    assert(cal().state==CAL_REVIEW_MAP);
}
static void finish_apply(void)
{
    assert(WheelCalibration_Confirm(0)==CONTROL_OK); /* complete candidate apply */
    assert(WheelCalibration_Confirm(1)==CONTROL_OK); /* defer persistence */
    assert(cal().state==CAL_DONE && state().mode==VEHICLE_MODE_STANDBY);
    assert(!state().lock_mask && state().output_zero);
    WheelCalibration_Close();
}
static void verified(void)
{
    AppParameters_t p=*Parameters_Get();p.wheel_verified=1;
    assert(Parameters_Set(&p)==HAL_ERROR); /* cannot mint a calibration flag */
    assert(WheelCalibration_Begin()==CONTROL_OK);finish_wheels();
    assert(WheelCalibration_Confirm(1)==CONTROL_OK);finish_apply();
}
static ControlResult_t drive(int16_t t,int16_t s)
{
    return VehicleControl_AcceptDrive(++seq,t,s,0,1);
}
static void center(void)
{
    assert(drive(0,0)==CONTROL_OK);
    assert(state().mode==VEHICLE_MODE_REMOTE && state().output_zero);
    assert(VehicleControl_IsCentered() && VehicleControl_IsRemoteLinkOk());
}
static void test_control(void)
{
    uint32_t rev;
    boot(1);
    assert(!state().wheel_verified && !VehicleControl_IsCentered() && state().link_age_ms==UINT16_MAX);
    assert(drive(1000,0)==CONTROL_DENIED_CENTER && state().output_zero);
    assert(state().mode==VEHICLE_MODE_STANDBY && !state().lock_mask);
    center();
    assert(drive(1000,1000)==CONTROL_OK);run(400,1);
    assert(output[0]==300 && output[1]==0);
    assert(Parameters_SetRemoteLimit(500)==HAL_ERROR);
    assert(Parameters_Get()->remote_limit==300);
    rev=Parameters_Revision();
    assert(VehicleControl_RequestLimit(150,rev,0)==CONTROL_OK);
    assert(output[0]==150);assert(Parameters_Revision()==rev+1);
    assert(VehicleControl_RequestLimit(500,Parameters_Revision(),0)==CONTROL_DENIED_CENTER);
    assert(VehicleControl_RequestLimit(140,rev,0)==CONTROL_REV_CONFLICT);
    assert(VehicleControl_RequestLimit(140,UINT32_MAX,0)==CONTROL_REV_CONFLICT);
    assert(VehicleControl_RequestSave(UINT32_MAX)==CONTROL_REV_CONFLICT);
    assert(VehicleControl_AcceptDrive(seq,1000,0,0,1)==CONTROL_DENIED_MODE);
    run(99,0);assert(state().mode==VEHICLE_MODE_REMOTE && output[0]>0);
    run(1,0);assert(state().output_zero && state().link_lost && !state().lock_mask);
    assert(state().mode==VEHICLE_MODE_STANDBY && !VehicleControl_IsCentered());
    assert(!VehicleControl_IsRemoteLinkOk() && !VehicleControl_IsEmergencyStopped());
    assert(drive(1000,0)==CONTROL_DENIED_CENTER);run(500,1);
    assert(state().link_age_ms==1000 && state().output_zero && !state().lock_mask);
    center();assert(!state().link_lost);
    assert(drive(1000,0)==CONTROL_OK);run(50,1);held=BSP_INPUT_KEY4;
    MotorControl_Task10ms();assert(!output[0]&&!output[1]);
    VehicleControl_RequestStop(VEHICLE_STOP_KEY);
    assert(VehicleControl_RequestUnlock()==CONTROL_DENIED_MODE);held=0;
    assert(VehicleControl_RequestUnlock()==CONTROL_OK);assert(!output[0]&&!output[1]);
    assert(drive(1000,0)==CONTROL_DENIED_CENTER);
    VehicleControl_RequestStop(VEHICLE_STOP_OVERRUN);assert(VehicleControl_RequestUnlock()==CONTROL_DENIED_MODE);
    puts("PASS default drive, ratio mixing, limit, 500ms ISR expiry without lock, fresh center recovery and K4");
}
static void test_neutral_rejection(void)
{
    boot(1);
    assert(VehicleControl_AcceptDrive(++seq,0,0,76,1)==CONTROL_RANGE);
    assert(VehicleControl_AcceptDrive(++seq,0,0,0,0)==CONTROL_RANGE);
    assert(VehicleControl_AcceptDrive(++seq,1001,0,0,1)==CONTROL_RANGE);
    assert(VehicleControl_AcceptDrive(++seq,0,-1001,0,1)==CONTROL_RANGE);
    assert(!VehicleControl_IsCentered() && state().link_age_ms==UINT16_MAX);
    assert(drive(41,0)==CONTROL_DENIED_CENTER && state().output_zero);
    assert(drive(0,-41)==CONTROL_DENIED_CENTER && state().output_zero);
    assert(VehicleControl_AcceptDrive(++seq,-40,40,75,1)==CONTROL_OK);
    assert(VehicleControl_IsCentered() && state().output_zero);
    assert(VehicleControl_AcceptDrive(seq,800,0,0,1)==CONTROL_DENIED_MODE);
    assert(VehicleControl_AcceptDrive(seq-1,800,0,0,1)==CONTROL_DENIED_MODE);
    run(100,1);assert(state().output_zero && state().link_age_ms==100);
    assert(drive(1000,0)==CONTROL_OK);run(100,1);assert(output[0]>0);
    /* Simulate a packet reaching the foreground before the periodic ISR. */
    tick+=400;
    assert(drive(1000,0)==CONTROL_DENIED_CENTER);
    assert(state().mode==VEHICLE_MODE_STANDBY && state().output_zero && !state().lock_mask);
    center();assert(drive(800,0)==CONTROL_OK);run(30,1);assert(output[0]>0);
    tick+=470;
    assert(VehicleControl_AcceptDrive(++seq,0,0,76,1)==CONTROL_RANGE);
    assert(state().mode==VEHICLE_MODE_STANDBY && state().output_zero && !state().lock_mask);
    center();assert(drive(800,0)==CONTROL_OK);run(30,1);assert(output[0]>0);
    VehicleControl_WaitForCenter();assert(state().mode==VEHICLE_MODE_STANDBY && state().output_zero);
    seq=0;assert(drive(800,0)==CONTROL_DENIED_CENTER);center();
    assert(drive(800,0)==CONTROL_OK);run(30,1);assert(output[0]>0);
    puts("PASS ADC validity and age, rejected duplicates, first post-gap sample, restart and new input sequence");
}
static void test_reverse_and_fault(void)
{
    boot(1);verified();center();assert(drive(1000,0)==CONTROL_OK);run(100,1);assert(output[0]>0);
    assert(drive(-1000,0)==CONTROL_OK);run(10,1);assert(output[0]==0);
    run(80,1);assert(output[0]==0);run(20,1);assert(output[0]<0);
    fault=2;VehicleControl_RequestStop(VEHICLE_STOP_FAULT);assert(!output[0]&&!output[1]);
    run(100,1);assert(VehicleControl_RequestUnlock()==CONTROL_DENIED_FAULT);
    fault=0;run(501,1);assert(VehicleControl_RequestUnlock()==CONTROL_OK);
    assert(VehicleControl_BeginMaintenance()==CONTROL_OK);
    assert(drive(0,0)==CONTROL_DENIED_MODE);
    VehicleControl_WaitForCenter();assert(state().mode==VEHICLE_MODE_MAINT);
    assert(VehicleControl_RequestLimit(200,Parameters_Revision(),1)==CONTROL_DENIED_MODE);
    VehicleControl_EndMaintenance();assert(state().mode==VEHICLE_MODE_STANDBY);
    assert(drive(1000,0)==CONTROL_DENIED_CENTER);
    puts("PASS reverse deadtime, both-wheel fault and exclusive local maintenance");
}
static void test_parked_control(void)
{
    boot(1);center();assert(drive(1000,0)==CONTROL_OK);run(100,1);
    assert(VehicleControl_BeginMaintenance()==CONTROL_DENIED_CENTER);
    assert(WheelCalibration_Begin()==CONTROL_DENIED_CENTER);
    assert(VehicleControl_RequestSave(Parameters_Revision())==CONTROL_DENIED_MODE);
    assert(drive(0,0)==CONTROL_OK && VehicleControl_IsCentered());
    /* Centered input alone does not mean ramped PWM is already zero. */
    assert(!state().output_zero && VehicleControl_BeginMaintenance()==CONTROL_DENIED_CENTER);
    run(100,1);assert(state().output_zero);
    assert(VehicleControl_RequestLimit(250,Parameters_Revision(),1)==CONTROL_OK);
    assert(VehicleControl_RequestSave(Parameters_Revision())==CONTROL_OK);
    assert(VehicleControl_BeginMaintenance()==CONTROL_OK);
    assert(VehicleControl_RequestLimit(300,Parameters_Revision(),0)==CONTROL_OK);
    assert(state().mode==VEHICLE_MODE_MAINT);
    assert(drive(0,0)==CONTROL_DENIED_MODE && state().output_zero);
    VehicleControl_EndMaintenance();assert(drive(200,0)==CONTROL_DENIED_CENTER);
    center();assert(WheelCalibration_Begin()==CONTROL_OK);
    VehicleControl_WaitForCenter();assert(state().mode==VEHICLE_MODE_CAL);
    assert(drive(0,0)==CONTROL_DENIED_MODE);
    WheelCalibration_Cancel();assert(state().mode==VEHICLE_MODE_STANDBY && !state().lock_mask);
    assert(drive(200,0)==CONTROL_DENIED_CENTER);center();
    WheelCalibration_Close();assert(state().mode==VEHICLE_MODE_REMOTE);
    assert(drive(900,0)==CONTROL_OK);run(100,1);assert(!state().output_zero);
    assert(VehicleControl_RequestLimit(0,Parameters_Revision(),0)==CONTROL_OK);
    assert(state().mode==VEHICLE_MODE_STANDBY && state().output_zero && !state().lock_mask);
    assert(drive(0,0)==CONTROL_DENIED_CONFIG);
    assert(VehicleControl_RequestLimit(300,Parameters_Revision(),0)==CONTROL_OK);
    assert(drive(900,0)==CONTROL_DENIED_CENTER);center();
    puts("PASS parked input and PWM required for local settings, optional calibration, remote limit and save");
}
static void test_direction_pin(void)
{
    boot(1);center();assert(drive(-1000,0)==CONTROL_OK);run(100,1);
    assert(output[0]==-100 && output[1]==-100);
    assert(direction_pin[0]==-1 && direction_pin[1]==-1);
    assert(drive(1000,0)==CONTROL_OK);run(10,1);
    assert(state().output_zero);
    assert(direction_pin[0]==-1 && direction_pin[1]==-1);
    assert(VehicleControl_RequestLimit(75,Parameters_Revision(),0)==CONTROL_OK);
    run(99,1);assert(state().output_zero);
    assert(direction_pin[0]==-1 && direction_pin[1]==-1);
    run(1,1);assert(output[0]==10 && output[1]==10);
    assert(direction_pin[0]==1 && direction_pin[1]==1);
    run(100,1);assert(output[0]==75 && output[1]==75);
    assert(drive(-1000,0)==CONTROL_OK);run(100,1);
    assert(state().output_zero && direction_pin[0]==1 && direction_pin[1]==1);
    run(10,1);assert(output[0]==-10 && output[1]==-10);
    assert(drive(0,0)==CONTROL_OK);run(10,1);
    assert(state().output_zero && direction_pin[0]==-1 && direction_pin[1]==-1);
    assert(VehicleControl_RequestLimit(0,Parameters_Revision(),0)==CONTROL_OK);
    assert(state().output_zero && direction_pin[0]==-1 && direction_pin[1]==-1);
    puts("PASS reverse-to-forward DIR stays unchanged through zero, 100 ms deadtime and limit edits");
}
static void test_calibration(void)
{
    boot(1);assert(WheelCalibration_Begin()==CONTROL_OK);
    assert(VehicleControl_CalibrationPulse(0,100)==CONTROL_DENIED_MODE);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(cal().state==CAL_L_READY);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);run(100,1);assert(output[0]>0&&output[1]==0);
    run(400,0);assert(!output[0]&&!output[1]);WheelCalibration_Task10ms();
    assert(cal().state==CAL_L_SETTLE);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(1)==CONTROL_OK);assert(cal().state==CAL_L_READY);
    assert(cal().candidate.wheel[0].motor_id==1 && !cal().left_ok&&!cal().right_ok);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);run(500,1);assert(cal().state==CAL_L_SETTLE);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(1)==CONTROL_OK);assert(cal().state==CAL_L_READY);
    assert(cal().candidate.wheel[0].drive_polarity==-1);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);run(500,1);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(cal().left_ok && cal().state==CAL_R_READY);assert(!output[0]&&!output[1]);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);run(500,1);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(1)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(cal().state==CAL_REVIEW_MAP);assert(!Parameters_Get()->wheel_verified);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    counts[1]=(uint32_t)-6500;assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(cal().candidate.wheel[0].cpr==1300&&cal().candidate.wheel[0].encoder_sign==-1);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    counts[0]=6500;assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(cal().state==CAL_REVIEW_ALL);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(Parameters_Get()->wheel_verified && state().mode==VEHICLE_MODE_CAL);
    assert(!state().lock_mask && cal().state==CAL_SAVE);
    assert(Parameters_Get()->wheel[0].motor_id==1&&Parameters_Get()->wheel[0].encoder_id==1);
    assert(Parameters_Dirty());
    assert(drive(0,0)==CONTROL_DENIED_MODE && drive(500,0)==CONTROL_DENIED_MODE);
    flash_ops=0;flash_fail=0;assert(WheelCalibration_Confirm(0)==CONTROL_SAVE_ERROR);
    assert(cal().state==CAL_SAVE && Parameters_Dirty() && state().mode==VEHICLE_MODE_CAL);
    assert(drive(0,0)==CONTROL_DENIED_MODE && state().output_zero);
    flash_fail=-1;assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(!Parameters_Dirty()&&cal().state==CAL_DONE);
    assert(state().mode==VEHICLE_MODE_STANDBY && !state().lock_mask);
    WheelCalibration_Close();assert(drive(600,0)==CONTROL_DENIED_CENTER);center();
    run(100,1);counts[1]-=260;run(100,1);
    {MotorStatus_t s;MotorControl_GetWheelStatus(0,&s);assert(s.speed_valid&&s.speed_rpm==120);}
    puts("PASS full left/right correction/retest/independent encoder map/CPR/apply/save/valid signed RPM");
}
static void seed_encoders(void)
{
    boot(1);assert(WheelCalibration_Begin()==CONTROL_OK);finish_wheels();
    assert(WheelCalibration_Confirm(0)==CONTROL_OK); /* choose encoders */
    assert(WheelCalibration_Confirm(0)==CONTROL_OK); /* left record */
    counts[0]+=6500;assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    counts[1]+=6500;assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);finish_apply();
    assert(Parameters_Get()->wheel[0].encoder_verified && Parameters_Get()->wheel[1].encoder_verified);
}
static void test_calibration_skip(void)
{
    /* Re-validating an unchanged installation may retain its completed encoder pair. */
    seed_encoders();assert(WheelCalibration_Begin()==CONTROL_OK);finish_wheels();
    assert(WheelCalibration_Confirm(1)==CONTROL_OK);finish_apply();
    assert(Parameters_Get()->wheel[0].encoder_verified && Parameters_Get()->wheel[1].encoder_verified);
    /* Polarity correction is evidence the old installation association is uncertain. */
    assert(WheelCalibration_Begin()==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);run(500,1);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(1)==CONTROL_OK);assert(!cal().candidate.wheel[0].encoder_verified);
    finish_wheels();assert(WheelCalibration_Confirm(1)==CONTROL_OK);finish_apply();
    assert(!Parameters_Get()->wheel[0].encoder_verified && Parameters_Get()->wheel[0].cpr==0);
    assert(Parameters_Get()->wheel[1].encoder_verified);
    /* Failed second encoder must not leave a partial successful first encoder. */
    seed_encoders();assert(WheelCalibration_Begin()==CONTROL_OK);finish_wheels();
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    counts[1]+=5000;assert(WheelCalibration_Confirm(0)==CONTROL_OK); /* left sensor crossed */
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(0)==CONTROL_DENIED_CONFIG); /* right zero edges */
    assert(cal().state==CAL_CHECK);
    assert(!cal().candidate.wheel[0].encoder_verified && !cal().candidate.wheel[1].encoder_verified);
    assert(cal().candidate.wheel[0].encoder_id!=cal().candidate.wheel[1].encoder_id);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);finish_wheels();
    assert(WheelCalibration_Confirm(1)==CONTROL_OK);finish_apply();
    assert(!Parameters_Get()->wheel[0].encoder_verified && !Parameters_Get()->wheel[1].encoder_verified);
    puts("PASS encoder skip retains only trusted complete data; corrections and failed rounds invalidate stale/partial data");
}
static void apply_reversed_left(void)
{
    assert(VehicleControl_BeginMaintenance()==CONTROL_OK);
    assert(WheelCalibration_Begin()==CONTROL_OK);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);run(500,1);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(WheelCalibration_Confirm(1)==CONTROL_OK); /* reverse left, retest both */
    finish_wheels();assert(WheelCalibration_Confirm(1)==CONTROL_OK);
    assert(Parameters_Get()->wheel[0].drive_polarity==1);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK && cal().state==CAL_SAVE);
    assert(Parameters_Get()->wheel[0].drive_polarity==-1 && Parameters_Dirty());
}
static void test_calibration_persistence(void)
{
    unsigned i;
    ControlResult_t result;
    uint8_t dirty;
    WheelCalibrationState_t step;
    seed_encoders();assert(Parameters_Save()==HAL_OK);
    assert(WheelCalibration_Begin()==CONTROL_OK);
    for(i=0;i<3;i++) {
        assert(WheelCalibration_Confirm(0)==CONTROL_OK); /* safe or retry */
        assert(WheelCalibration_Confirm(0)==CONTROL_OK);run(500,1);
        assert(WheelCalibration_Confirm(0)==CONTROL_OK);
        assert(WheelCalibration_Confirm(2)==CONTROL_OK); /* no movement */
        assert(cal().state==(i==2?CAL_ABORT:CAL_CHECK) && state().output_zero);
    }
    WheelCalibration_Close();
    assert(!Parameters_Dirty() && Parameters_Get()->wheel[0].cpr==1300);
    assert(state().mode==VEHICLE_MODE_STANDBY && !state().lock_mask);
    apply_reversed_left();
    flash_ops=0;flash_fail=21; /* incomplete second record, no commit marker */
    assert(WheelCalibration_Confirm(0)==CONTROL_SAVE_ERROR);
    assert(cal().state==CAL_SAVE && cal().save_error && Parameters_Dirty());
    assert(WheelCalibration_Confirm(1)==CONTROL_OK); /* later */
    assert(state().mode==VEHICLE_MODE_STANDBY && !state().lock_mask);
    assert(Parameters_Get()->wheel[0].drive_polarity==-1 && Parameters_Dirty());
    boot(0);assert(Parameters_Get()->wheel[0].drive_polarity==1);
    assert(Parameters_Get()->wheel[0].cpr==1300 && !Parameters_Dirty());
    apply_reversed_left();
    timeout_after_commit=1;
    result=WheelCalibration_Confirm(0);
    dirty=Parameters_Dirty();step=cal().state;
    boot(0);
    assert(Parameters_Get()->wheel[0].drive_polarity==-1 && !Parameters_Dirty());
    assert(Parameters_Get()->wheel[0].cpr==0 && Parameters_Get()->wheel[1].cpr==1300);
    if(result!=CONTROL_OK || dirty || step!=CAL_DONE)
        fprintf(stderr,"commit readback: result=%d dirty=%u step=%d, reboot loaded NEW map\n",result,dirty,step);
    assert(result==CONTROL_OK && !dirty && step==CAL_DONE);
    puts("PASS calibration retry after abort, actual failed save, reboot and verified commit after HAL timeout");
}
static void test_flash(void)
{
    uint8_t pages[2048];unsigned i;
    boot(1);verified();assert(Parameters_Save()==HAL_OK);memcpy(pages,(void *)0x0800F800,2048);
    for(i=0;i<22;i++) {
        memcpy((void *)0x0800F800,pages,2048);boot(0);
        assert(Parameters_Get()->remote_limit==300);
        assert(VehicleControl_RequestLimit(250,Parameters_Revision(),0)==CONTROL_OK);
        flash_ops=0;flash_fail=(int)i;
        assert(Parameters_Save()==HAL_ERROR);assert(Parameters_Dirty());
        flash_fail=-1;boot(0);assert(Parameters_Get()->remote_limit==300);assert(Parameters_Get()->wheel_verified);
    }
    assert(VehicleControl_RequestLimit(250,Parameters_Revision(),0)==CONTROL_OK);
    flash_fail=-1;assert(Parameters_Save()==HAL_OK);boot(0);
    assert(Parameters_Get()->remote_limit==250 && !Parameters_Dirty());
    puts("PASS every erase/program/commit failure preserves previous Flash record");
}
static void test_parameter_wrap(void)
{
    /* Valid persisted fixture generated with Python struct + zlib CRC32. */
    const uint8_t record[44]={0x44,0x52,0x56,0x32,0x02,0x00,0x2c,0x00,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x2c,0x01,0x01,0x00,0x00,0x01,0x00,0x01,0x00,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x00,0x00,0x00,0x00,0x5f,0x5d,0x2b,0x00,0x44,0x57,0xff,0xff};
    boot(1);memcpy((void *)0x0800F800,record,sizeof(record));boot(0);
    assert(Parameters_Revision()==UINT32_MAX && Parameters_Get()->remote_limit==300);
    assert(VehicleControl_RequestLimit(250,UINT32_MAX,0)==CONTROL_OK);
    assert(Parameters_Revision()==1U && Parameters_Save()==HAL_OK);
    boot(0);assert(Parameters_Revision()==1U && Parameters_Get()->remote_limit==250);
    assert(VehicleControl_RequestLimit(300,UINT32_MAX,1)==CONTROL_REV_CONFLICT);
    assert(VehicleControl_RequestSave(UINT32_MAX)==CONTROL_REV_CONFLICT);
    puts("PASS Flash sequence wrap and exact revision matching including UINT32_MAX");
}
static void test_legacy_migration(void)
{
    const uint8_t legacy[8]={0xff,0xff,0x72,0xd1,0xc3,0x78,0x44,0x57};
    boot(1);memcpy((void *)0x0800F800,legacy,8);boot(0);
    assert(Parameters_WasMigrated() && Parameters_Dirty());
    assert(Parameters_WheelMask()==WHEEL_RIGHT_REVERSED && !Parameters_Get()->wheel_verified);
    center();assert(drive(600,0)==CONTROL_OK);run(100,1);
    assert(output[0]>0 && output[1]<0);VehicleControl_WaitForCenter();
    assert(Parameters_Save()==HAL_OK);assert(!memcmp((void *)0x0800F800,legacy,8));
    boot(0);assert(!Parameters_WasMigrated() && Parameters_WheelMask()==WHEEL_RIGHT_REVERSED);
    assert(!Parameters_Get()->wheel_verified && !Parameters_Get()->wheel[0].encoder_verified);
    puts("PASS legacy polarity migration retains old page and never invents verification");
}
static void test_wrap_and_abort(void)
{
    boot(1);verified();tick=0xffffff00U;sample_tick=tick;seq=UINT32_MAX-1U;
    center();assert(drive(1000,0)==CONTROL_OK && seq==0);
    run(499,0);assert(state().mode==VEHICLE_MODE_REMOTE);run(1,0);
    assert(!state().lock_mask && state().output_zero && state().mode==VEHICLE_MODE_STANDBY);
    center();
    assert(WheelCalibration_Begin()==CONTROL_OK);WheelCalibration_Confirm(0);WheelCalibration_Confirm(0);
    run(100,1);WheelCalibration_Cancel();
    assert(cal().state==CAL_ABORT && state().mode==VEHICLE_MODE_STANDBY && state().output_zero && !state().lock_mask);
    assert(drive(800,0)==CONTROL_DENIED_CENTER);WheelCalibration_Close();
    boot(1);assert(WheelCalibration_Begin()==CONTROL_OK);finish_wheels();
    assert(WheelCalibration_Confirm(1)==CONTROL_OK && cal().state==CAL_REVIEW_ALL);
    assert(WheelCalibration_Confirm(0)==CONTROL_OK && cal().state==CAL_SAVE);
    WheelCalibration_Cancel();
    assert(state().mode==VEHICLE_MODE_STANDBY && !state().lock_mask && state().output_zero);
    assert(Parameters_Get()->wheel_verified && Parameters_Dirty() && !flash_ops);
    boot(0);assert(!Parameters_Get()->wheel_verified); /* canceled before saving */
    boot(1);assert(WheelCalibration_Begin()==CONTROL_OK);WheelCalibration_Confirm(0);WheelCalibration_Confirm(0);
    run(100,1);VehicleControl_RequestStop(VEHICLE_STOP_KEY);WheelCalibration_Task10ms();
    assert(cal().state==CAL_ABORT&&!output[0]&&!output[1]&&!Parameters_Get()->wheel_verified);
    assert(state().lock_mask==VEHICLE_STOP_KEY && state().mode==VEHICLE_MODE_LOCKED);
    WheelCalibration_Close();assert(state().lock_mask==VEHICLE_STOP_KEY);
    puts("PASS tick and sequence wrap, cancellation without lock and preserved real stop during calibration");
}
int main(void)
{
    assert(mmap((void *)0x08000000,65536,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANONYMOUS|MAP_FIXED,-1,0)!=(void *)-1);
    test_control();test_neutral_rejection();test_reverse_and_fault();test_parked_control();test_calibration();test_calibration_skip();test_flash();test_parameter_wrap();test_legacy_migration();test_wrap_and_abort();
    test_calibration_persistence();
    test_direction_pin();
    puts("All control tests passed.");return 0;
}
