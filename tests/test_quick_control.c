#define _GNU_SOURCE
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include "app_config.h"
#include "vehicle_control.h"
#include "parameters.h"
#include "motor_control.h"
#include "wheel_calibration.h"
#include "bsp_encoder.h"
#include "bsp_input.h"
#include "fault_manager.h"

#if APP_ENABLE_CALIBRATION_WIZARD
#error This suite checks operation with the optional wizard compiled out
#endif

static uint32_t tick,irq,sample_tick,seq,counts[2];
static int16_t output[2];
static uint8_t fault,held;
static unsigned flash_writes;
uint32_t HAL_GetTick(void){return tick;}
uint32_t __get_PRIMASK(void){return irq;}
void __disable_irq(void){irq=1;}
void __set_PRIMASK(uint32_t value){irq=value;}
void BspMotor_Init(void){}
void BspMotor_SetOutput(MotorId_t id,int16_t value)
{assert(id<2 && value>=-500 && value<=500);output[id]=value;}
void BspMotor_Stop(MotorId_t id){assert(id<2);output[id]=0;}
void BspMotor_StopAll(void){output[0]=output[1]=0;}
void BspMotor_EmergencyStop(void){BspMotor_StopAll();}
int16_t BspMotor_GetOutput(MotorId_t id){assert(id<2);return output[id];}
int32_t BspEncoder_GetCount(MotorId_t id){assert(id<2);return (int32_t)counts[id];}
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
    assert((p->PageAddress==0x0800F800 || p->PageAddress==0x0800FC00) && p->NbPages==1);
    *error=0;memset((void *)(uintptr_t)p->PageAddress,0xff,1024);++flash_writes;return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t kind,uint32_t address,uint64_t value)
{
    uint16_t *p=(uint16_t *)(uintptr_t)address;
    assert(kind==1 && address>=0x0800F800 && address<0x08010000 && !(address&1));
    assert((*p&(uint16_t)value)==(uint16_t)value);*p=(uint16_t)value;++flash_writes;return HAL_OK;
}
static VehicleStatus_t state(void){VehicleStatus_t s;VehicleControl_GetStatus(&s);return s;}
static void run(unsigned ms,int foreground)
{
    while(ms--) {
        ++tick;sample_tick=tick;VehicleControl_SafetyTick1ms();
        if(foreground && tick%10==0) {
            WheelCalibration_Task10ms();VehicleControl_Task10ms();MotorControl_Task10ms();
        }
    }
}
static void boot(int clear)
{
    if(clear)memset((void *)0x08000000,0xff,65536);
    tick=sample_tick=1000;irq=seq=0;fault=held=0;counts[0]=counts[1]=0;flash_writes=0;
    Parameters_Init();MotorControl_Init();VehicleControl_Init();WheelCalibration_Init();
    assert(state().mode==VEHICLE_MODE_STANDBY && state().output_zero);
    assert(flash_writes==0); /* Boot never persists invented verification. */
}
static ControlResult_t drive(int16_t throttle,int16_t steering)
{return VehicleControl_AcceptDrive(++seq,throttle,steering,0,1);}
static void center(void)
{
    assert(drive(0,0)==CONTROL_OK);
    assert(state().mode==VEHICLE_MODE_REMOTE && state().output_zero);
}
static void no_verification(void)
{
    const AppParameters_t *p=Parameters_Get();unsigned i;
    assert(!p->wheel_verified && !state().wheel_verified);
    for(i=0;i<2;i++) {
        MotorStatus_t s;MotorControl_GetWheelStatus((uint8_t)i,&s);
        assert(!p->wheel[i].encoder_verified && p->wheel[i].cpr==0 && !s.speed_valid);
    }
}
static void test_defaults_and_saved_map(void)
{
    AppParameters_t p;
    boot(1);no_verification();run(1000,1);assert(state().output_zero);
    center();assert(drive(1000,0)==CONTROL_OK);run(350,1);
    assert(output[0]==300 && output[1]==300);counts[0]=counts[1]=10000;run(100,1);
    no_verification();
    assert(VehicleControl_RequestLimit(150,Parameters_Revision(),0)==CONTROL_OK);
    assert(output[0]==150 && output[1]==150);
    assert(VehicleControl_RequestLimit(500,Parameters_Revision(),0)==CONTROL_DENIED_CENTER);
    assert(VehicleControl_RequestLimit(501,Parameters_Revision(),0)==CONTROL_RANGE);
    VehicleControl_WaitForCenter();run(501,1);
    p=*Parameters_Get();p.wheel[0].motor_id=1;p.wheel[1].motor_id=0;
    p.wheel[0].drive_polarity=-1;p.remote_limit=300;
    assert(Parameters_Set(&p)==HAL_OK && Parameters_Save()==HAL_OK && flash_writes>0);
    boot(0);assert(Parameters_Get()->wheel[0].motor_id==1 && Parameters_Get()->wheel[0].drive_polarity==-1);
    center();assert(drive(1000,1000)==CONTROL_OK);run(350,1);
    assert(output[0]==0 && output[1]==-300 && state().left_output==300 && state().right_output==0);
    no_verification();
    puts("PASS uncalibrated defaults, saved wheel map and actual polarity without fabricated RPM");
}
static void test_input_and_timeout(void)
{
    unsigned i;
    boot(1);
    assert(VehicleControl_AcceptDrive(++seq,0,0,76,1)==CONTROL_RANGE);
    assert(VehicleControl_AcceptDrive(++seq,0,0,0,0)==CONTROL_RANGE);
    assert(VehicleControl_AcceptDrive(++seq,1001,0,0,1)==CONTROL_RANGE);
    assert(drive(1000,0)==CONTROL_DENIED_CENTER && state().output_zero);center();
    assert(drive(1000,0)==CONTROL_OK);run(300,1);
    assert(output[0]==300 && output[1]==300);
    assert(VehicleControl_AcceptDrive(seq,1000,0,0,1)==CONTROL_DENIED_MODE);
    assert(VehicleControl_AcceptDrive(++seq,1000,0,76,1)==CONTROL_RANGE);
    run(199,0);assert(state().mode==VEHICLE_MODE_REMOTE);run(1,0);
    assert(state().link_lost && !state().lock_mask && state().output_zero);
    MotorControl_CommandSigned(MOTOR_1,300);MotorControl_Task10ms();
    assert(state().output_zero && !VehicleControl_IsRemoteLinkOk());
    for(i=0;i<40;i++) {
        assert(drive(1000,0)==CONTROL_DENIED_CENTER);run(25,1);
        assert(state().mode==VEHICLE_MODE_STANDBY && state().output_zero);
    }
    assert(state().link_age_ms==1500);
    center();assert(drive(600,0)==CONTROL_OK);run(100,1);assert(output[0]>0);
    puts("PASS invalid/stale/duplicate input rejection and automatic recovery only after fresh center");
}
static void test_stop_and_fault(void)
{
    uint8_t mask;
    boot(1);center();assert(drive(1000,0)==CONTROL_OK);run(100,1);
    VehicleControl_RequestStop(VEHICLE_STOP_REMOTE);
    assert(state().output_zero && state().mode==VEHICLE_MODE_LOCKED);
    run(1000,1);assert(state().mode==VEHICLE_MODE_LOCKED);
    VehicleControl_WaitForCenter();
    assert(drive(0,0)==CONTROL_DENIED_MODE && state().lock_mask==VEHICLE_STOP_REMOTE);
    held=BSP_INPUT_KEY4;assert(VehicleControl_RequestUnlock()==CONTROL_DENIED_MODE);
    held=0;assert(VehicleControl_RequestUnlock()==CONTROL_OK);
    assert(drive(1000,0)==CONTROL_DENIED_CENTER);
    center();assert(drive(1000,0)==CONTROL_OK);run(100,1);held=BSP_INPUT_KEY4;
    MotorControl_Task10ms();assert(state().output_zero);
    VehicleControl_RequestStop(VEHICLE_STOP_KEY);held=0;run(1000,1);
    assert(state().mode==VEHICLE_MODE_LOCKED);
    for(mask=1;mask<=2;mask++) {
        boot(1);fault=mask;assert(drive(0,0)==CONTROL_DENIED_FAULT);
        fault=0;center();assert(drive(1000,0)==CONTROL_OK);run(100,1);
        fault=mask;MotorControl_Task10ms();assert(state().output_zero);
        VehicleControl_Task10ms();assert(state().lock_mask&VEHICLE_STOP_FAULT);
        assert(VehicleControl_RequestUnlock()==CONTROL_DENIED_FAULT);
        fault=0;run(1000,1);assert(state().mode==VEHICLE_MODE_LOCKED);
    }
    puts("PASS explicit STOP, raw K4 and either driver fault inhibit both wheels and never self-unlock");
}
static void test_disabled_wizard_and_invalid_config(void)
{
    AppParameters_t p,*injected;WheelCalibrationStatus_t c;
    boot(1);
    assert(WheelCalibration_Begin()==CONTROL_UNSUPPORTED);
    assert(VehicleControl_BeginCalibration()==CONTROL_UNSUPPORTED);
    WheelCalibration_GetStatus(&c);assert(c.state==CAL_IDLE && !WheelCalibration_Active());
    assert(VehicleControl_CalibrationPulse(0,100)==CONTROL_DENIED_MODE);
    assert(state().mode==VEHICLE_MODE_STANDBY && state().output_zero);
    p=*Parameters_Get();p.wheel_verified=1;assert(Parameters_Set(&p)==HAL_ERROR);no_verification();
    p=*Parameters_Get();p.wheel[1].motor_id=p.wheel[0].motor_id;
    assert(Parameters_Set(&p)==HAL_ERROR);
    center();assert(drive(1000,0)==CONTROL_OK);run(100,1);
    assert(WheelCalibration_Begin()==CONTROL_UNSUPPORTED);
    assert(state().mode==VEHICLE_MODE_REMOTE && output[0]>0 && output[1]>0);
    /* Inject an invalid in-RAM field to verify the final gate repeats validation. */
    injected=(AppParameters_t *)(void *)Parameters_Get();injected->wheel[0].drive_polarity=0;
    assert(!VehicleControl_OutputAllowed(0) && !VehicleControl_OutputAllowed(1));
    MotorControl_Task10ms();assert(output[0]==0 && output[1]==0);
    VehicleControl_WaitForCenter();assert(drive(0,0)==CONTROL_DENIED_CONFIG);
    injected->wheel[0].drive_polarity=APP_VEHICLE_LEFT_POLARITY;
    assert(VehicleControl_RequestLimit(0,Parameters_Revision(),0)==CONTROL_OK);
    assert(drive(0,0)==CONTROL_DENIED_CONFIG);no_verification();
    assert(VehicleControl_RequestLimit(300,Parameters_Revision(),0)==CONTROL_OK);
    assert(drive(1000,0)==CONTROL_DENIED_CENTER && state().output_zero);center();
    puts("PASS wizard disabled, zero limit and structural validation at command and output gates");
}
int main(void)
{
    assert(mmap((void *)0x08000000,65536,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANONYMOUS|MAP_FIXED,-1,0)!=(void *)-1);
    test_defaults_and_saved_map();test_input_and_timeout();test_stop_and_fault();test_disabled_wizard_and_invalid_config();
    puts("All control tests with the wizard disabled passed.");return 0;
}
