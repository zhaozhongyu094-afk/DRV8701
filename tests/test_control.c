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

#if APP_SIMPLE_STARTUP || !APP_REQUIRE_WHEEL_CALIBRATION || !APP_ENABLE_CALIBRATION_WIZARD
#error The original control regression suite must use the commissioning profile
#endif

static uint32_t tick,irq,sample_tick,counts[2],seq;
static int16_t output[2];
static uint8_t fault,held;
static int flash_fail=-1,flash_ops;
uint32_t HAL_GetTick(void){return tick;}
uint32_t __get_PRIMASK(void){return irq;}
void __disable_irq(void){irq=1;}
void __set_PRIMASK(uint32_t x){irq=x;}
void BspMotor_Init(void){}
void BspMotor_SetOutput(MotorId_t id,int16_t value){assert(id<2);assert(value>=-500&&value<=500);output[id]=value;}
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
    assert((*p&(uint16_t)value)==(uint16_t)value);*p=(uint16_t)value;return HAL_OK;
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
    counts[0]=counts[1]=0;flash_ops=0;flash_fail=-1;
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
    WheelCalibration_Close();assert(VehicleControl_RequestUnlock()==CONTROL_OK);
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
    return VehicleControl_AcceptDrive(VehicleControl_GetSession(),++seq,t,s,0,1);
}
static void arm(void)
{
    unsigned i;
    assert(VehicleControl_RequestArm()==CONTROL_PENDING);
    for(i=0;i<14;i++){assert(drive(0,0)<=CONTROL_PENDING);run(25,1);}
    assert(state().mode==VEHICLE_MODE_REMOTE);assert(!output[0]&&!output[1]);
}
static void test_authority(void)
{
    uint32_t session,rev;
    boot(1);
    assert(VehicleControl_RequestArm()==CONTROL_DENIED_CONFIG);
    verified();
    assert(VehicleControl_AcceptDrive(0,1,1000,0,0,1)==CONTROL_DENIED_MODE);
    assert(VehicleControl_RequestArm()==CONTROL_DENIED_CENTER);
    run(501,1);arm();session=VehicleControl_GetSession();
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
    assert(VehicleControl_AcceptDrive(session,seq,1000,0,0,1)==CONTROL_DENIED_MODE);
    run(101,0);assert(!output[0]&&!output[1]);assert(state().lock_mask&VEHICLE_STOP_LINK);
    assert(drive(0,0)==CONTROL_DENIED_MODE);
    run(501,1);assert(VehicleControl_RequestUnlock()==CONTROL_OK);assert(state().mode==VEHICLE_MODE_STANDBY);
    assert(VehicleControl_AcceptDrive(session,++seq,1000,0,0,1)==CONTROL_DENIED_MODE);
    arm();assert(drive(1000,0)==CONTROL_OK);run(50,1);held=BSP_INPUT_KEY4;
    MotorControl_Task10ms();assert(!output[0]&&!output[1]);
    VehicleControl_RequestStop(VEHICLE_STOP_KEY);held=BSP_INPUT_KEY4;
    assert(VehicleControl_RequestUnlock()==CONTROL_DENIED_MODE);held=0;run(501,1);
    assert(VehicleControl_RequestUnlock()==CONTROL_OK);assert(!output[0]&&!output[1]);
    VehicleControl_RequestStop(VEHICLE_STOP_OVERRUN);assert(VehicleControl_RequestUnlock()==CONTROL_DENIED_MODE);
    puts("PASS boot/explicit ARM/new session/neutral/ratio mixing/strict limit/timeout ISR/stop lock");
}
static void test_neutral_rejection(void)
{
    unsigned i;
    boot(1);verified();assert(VehicleControl_RequestArm()==CONTROL_PENDING);
    for(i=0;i<8;i++){drive(0,0);run(25,1);}
    assert(VehicleControl_AcceptDrive(VehicleControl_GetSession(),++seq,0,0,101,1)==CONTROL_RANGE);
    for(i=0;i<8;i++){drive(0,0);run(25,1);}
    assert(state().mode==VEHICLE_MODE_ARM_WAIT);
    assert(VehicleControl_AcceptDrive(VehicleControl_GetSession(),seq,0,0,0,1)==CONTROL_DENIED_MODE);
    for(i=0;i<8;i++){drive(0,0);run(25,1);}
    assert(state().mode==VEHICLE_MODE_ARM_WAIT);
    for(i=0;i<6;i++){drive(0,0);run(25,1);}
    assert(state().mode==VEHICLE_MODE_REMOTE);
    puts("PASS rejected stale/duplicate ADC frames reset ARM neutral qualification");
}
static void test_reverse_and_fault(void)
{
    boot(1);verified();arm();assert(drive(1000,0)==CONTROL_OK);run(100,1);assert(output[0]>0);
    assert(drive(-1000,0)==CONTROL_OK);run(10,1);assert(output[0]==0);
    run(80,1);assert(output[0]==0);run(20,1);assert(output[0]<0);
    fault=2;VehicleControl_RequestStop(VEHICLE_STOP_FAULT);assert(!output[0]&&!output[1]);
    run(100,1);assert(VehicleControl_RequestUnlock()==CONTROL_DENIED_FAULT);
    fault=0;run(501,1);assert(VehicleControl_RequestUnlock()==CONTROL_OK);
    assert(VehicleControl_BeginMaintenance()==CONTROL_OK);
    assert(VehicleControl_RequestArm()==CONTROL_DENIED_MODE);
    assert(VehicleControl_RequestLimit(200,Parameters_Revision(),1)==CONTROL_DENIED_MODE);
    VehicleControl_EndMaintenance();assert(state().mode==VEHICLE_MODE_STANDBY);
    puts("PASS reverse deadtime/both-wheel fault/maintenance ownership");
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
    assert(Parameters_Get()->wheel_verified && state().lock_mask==VEHICLE_STOP_CAL_EXIT);
    assert(Parameters_Get()->wheel[0].motor_id==1&&Parameters_Get()->wheel[0].encoder_id==1);
    assert(Parameters_Dirty());assert(WheelCalibration_Confirm(0)==CONTROL_OK);
    assert(!Parameters_Dirty()&&cal().state==CAL_DONE);
    WheelCalibration_Close();assert(VehicleControl_RequestUnlock()==CONTROL_OK);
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
    assert(VehicleControl_RequestArm()==CONTROL_DENIED_CONFIG);
    assert(Parameters_Save()==HAL_OK);assert(!memcmp((void *)0x0800F800,legacy,8));
    boot(0);assert(!Parameters_WasMigrated() && Parameters_WheelMask()==WHEEL_RIGHT_REVERSED);
    assert(!Parameters_Get()->wheel_verified && !Parameters_Get()->wheel[0].encoder_verified);
    puts("PASS legacy polarity migration retains old page and never invents verification");
}
static void test_wrap_and_abort(void)
{
    boot(1);verified();tick=0xfffffe00U;sample_tick=tick;arm();assert(drive(1000,0)==CONTROL_OK);
    run(499,0);assert(state().mode==VEHICLE_MODE_REMOTE);run(1,0);assert(state().lock_mask&VEHICLE_STOP_LINK);
    boot(1);assert(WheelCalibration_Begin()==CONTROL_OK);WheelCalibration_Confirm(0);WheelCalibration_Confirm(0);
    run(100,1);VehicleControl_RequestStop(VEHICLE_STOP_KEY);WheelCalibration_Task10ms();
    assert(cal().state==CAL_ABORT&&!output[0]&&!output[1]&&!Parameters_Get()->wheel_verified);
    puts("PASS tick wrap/aborted calibration has no partial apply");
}
int main(void)
{
    assert(mmap((void *)0x08000000,65536,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANONYMOUS|MAP_FIXED,-1,0)!=(void *)-1);
    test_authority();test_neutral_rejection();test_reverse_and_fault();test_calibration();test_calibration_skip();test_flash();test_parameter_wrap();test_legacy_migration();test_wrap_and_abort();
    puts("All control tests passed.");return 0;
}
