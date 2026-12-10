#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app_config.h"
#include "app.h"
#include "communication.h"
#include "panel.h"
#include "ui.h"
#include "ssd1306.h"
#include "main.h"
#include "bsp_input.h"
#include "parameters.h"
#include "vehicle_control.h"
#include "wheel_calibration.h"
#include "power_monitor.h"
#include "motor_control.h"
#include "fault_manager.h"

static uint32_t tick=1000, revision=1;
static VehicleStatus_t vehicle;
static AppParameters_t parameters;
static MotorStatus_t motors[2];
static WheelCalibrationStatus_t calibration;
static InputEvent_t events[64];
static unsigned head,tail,stop_count,limit_count,cal_confirm_count,clip_count;
static unsigned cal_begin_count,save_count,unlock_count;
static uint32_t reset_flags,radio_age,control_age;
static uint8_t watchdog_ready;
static char rendered_text[4096];
static size_t rendered_length;
static unsigned tx_count, tx_data_offset;
static uint8_t tx_data[1024], fail_i2c, dirty;
I2C_HandleTypeDef hi2c1;

uint32_t HAL_GetTick(void) {return tick;}
uint32_t App_ResetFlags(void){return reset_flags;}
uint8_t App_WatchdogReady(void){return watchdog_ready;}
HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *h,uint16_t address,uint8_t *data,uint16_t length,uint32_t timeout)
{
    (void)h;(void)address;
    assert(timeout<=2U);++tx_count;
    if(fail_i2c) return HAL_ERROR;
    if(data[0]==0x40U) {
        assert(length==33U);
        if(tx_data_offset+length-1U<=sizeof(tx_data)) memcpy(tx_data+tx_data_offset,data+1,length-1U);
        tx_data_offset+=length-1U;
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *h,uint16_t address,uint32_t trials,uint32_t timeout)
{(void)h;(void)address;assert(trials==1 && timeout<=2);return fail_i2c?HAL_ERROR:HAL_OK;}
void UiTest_DrawText(unsigned x,unsigned y,const char *text,unsigned scale)
{
    size_t n=text?strlen(text):0U;
    if(n) {
        assert(!strstr(text,"ARM")&&!strstr(text,"QUICK"));
        assert(strspn(text,"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ:-+./% *>?=()")==n);
        assert(rendered_length+n+2U<=sizeof(rendered_text));
        memcpy(rendered_text+rendered_length,text,n);rendered_length+=n;
        rendered_text[rendered_length++]='\n';rendered_text[rendered_length]='\0';
#if !APP_ENABLE_CALIBRATION_WIZARD
        assert(!strstr(text,"WHEEL CAL")&&!strstr(text,"CALIBRATE WHEELS")&&!strstr(text,"ENCODER CAL"));
#endif
    }
    if(n && (x+(6U*n-1U)*scale>128U || y+7U*scale>64U)) {
        ++clip_count;fprintf(stderr,"CLIPPED (%u,%u)x%u %s\n",x,y,scale,text);
    }
}
uint8_t BspInput_Pop(InputEvent_t *e) {if(tail==head)return 0;*e=events[tail++];return 1;}
uint8_t BspInput_GetHeld(void) {return 0;}
const AppParameters_t *Parameters_Get(void){return &parameters;}
void Parameters_GetCopy(AppParameters_t *p){*p=parameters;}
uint32_t Parameters_Revision(void){return revision;}
uint8_t Parameters_Dirty(void){return dirty;}
void VehicleControl_GetStatus(VehicleStatus_t *v){*v=vehicle;v->speed_limit=parameters.remote_limit;v->config_revision=revision;}
void VehicleControl_WaitForCenter(void)
{
    if(vehicle.mode!=VEHICLE_MODE_STANDBY&&vehicle.mode!=VEHICLE_MODE_REMOTE)return;
    vehicle.mode=VEHICLE_MODE_STANDBY;vehicle.left_output=vehicle.right_output=0;vehicle.output_zero=1;
}
void VehicleControl_RequestStop(uint16_t reason)
{
    ++stop_count; vehicle.lock_mask|=reason; vehicle.mode=VEHICLE_MODE_LOCKED;
    vehicle.left_output=vehicle.right_output=0;vehicle.output_zero=1;
}
ControlResult_t VehicleControl_RequestUnlock(void){++unlock_count;if(vehicle.mode!=VEHICLE_MODE_LOCKED)return CONTROL_DENIED_MODE;vehicle.lock_mask=0;vehicle.mode=VEHICLE_MODE_STANDBY;return CONTROL_OK;}
ControlResult_t VehicleControl_RequestLimit(uint16_t v,uint32_t rev,uint8_t remote){assert(!remote);++limit_count;if(rev!=revision)return CONTROL_REV_CONFLICT;parameters.remote_limit=v;++revision;dirty=1;return CONTROL_OK;}
ControlResult_t VehicleControl_RequestSave(uint32_t rev){++save_count;if(rev!=revision)return CONTROL_REV_CONFLICT;dirty=0;return CONTROL_OK;}
uint8_t VehicleControl_CanEditConfiguration(void){return vehicle.output_zero&&!vehicle.lock_mask;}
static ControlResult_t BeginLocal(VehicleMode_t mode)
{
    if(vehicle.lock_mask)return CONTROL_DENIED_MODE;
    if(!vehicle.output_zero || (vehicle.mode==VEHICLE_MODE_REMOTE&&(vehicle.throttle||vehicle.steering)))return CONTROL_DENIED_CENTER;
    vehicle.mode=mode;return CONTROL_OK;
}
ControlResult_t VehicleControl_BeginMaintenance(void){return BeginLocal(VEHICLE_MODE_MAINT);}
void VehicleControl_EndMaintenance(void){if(vehicle.mode==VEHICLE_MODE_MAINT)vehicle.mode=VEHICLE_MODE_STANDBY;}
uint8_t FaultManager_GetActive(void){return 0;}
uint8_t FaultManager_GetLatched(void){return 0;}
uint8_t FaultManager_Clear(void){return 1;}
uint8_t Communication_GetRadioAge(uint32_t *age){*age=radio_age;return radio_age!=UINT32_MAX;}
uint8_t Communication_GetControlAge(uint32_t *age){*age=control_age;return control_age!=UINT32_MAX;}
uint8_t Communication_IsRadioReady(void){return 1;}
void MotorControl_GetWheelStatus(uint8_t wheel,MotorStatus_t *out){*out=motors[wheel];}
void PowerMonitor_GetStatus(PowerStatus_t *p)
{
    memset(p,0,sizeof(*p));p->ready=p->sample_valid=1;p->channel_valid_mask=7;
    p->bus_mv[0]=5020;p->bus_mv[1]=p->bus_mv[2]=12400;
    p->current_ma[0]=80;p->current_ma[1]=30;p->current_ma[2]=120;
    p->power_mw[0]=402;p->power_mw[1]=372;p->power_mw[2]=1488;
}
ControlResult_t WheelCalibration_Begin(void)
{
    ControlResult_t result=BeginLocal(VEHICLE_MODE_CAL);
    if(result!=CONTROL_OK)return result;
    ++cal_begin_count;calibration.state=CAL_SAFE;calibration.candidate=parameters;calibration.turns=5;return CONTROL_OK;
}
void WheelCalibration_Cancel(void)
{
    calibration.state=CAL_ABORT;
    if(vehicle.mode==VEHICLE_MODE_CAL) vehicle.mode=VEHICLE_MODE_STANDBY;
}
void WheelCalibration_Close(void){if(WheelCalibration_Active())WheelCalibration_Cancel();calibration.state=CAL_IDLE;}
uint8_t WheelCalibration_Active(void){return calibration.state!=CAL_IDLE&&calibration.state!=CAL_DONE&&calibration.state!=CAL_ABORT;}
void WheelCalibration_GetStatus(WheelCalibrationStatus_t *c){*c=calibration;}
void WheelCalibration_AdjustTurns(int8_t step){calibration.turns=(uint8_t)(calibration.turns+step);}
ControlResult_t WheelCalibration_Confirm(uint8_t choice){(void)choice;++cal_confirm_count;if(calibration.state==CAL_SAFE)calibration.state=CAL_L_READY;return CONTROL_OK;}
static void Reset(void)
{
    memset(&vehicle,0,sizeof(vehicle));memset(&parameters,0,sizeof(parameters));memset(motors,0,sizeof(motors));memset(&calibration,0,sizeof(calibration));
    parameters.remote_limit=300;parameters.wheel[0].motor_id=0;parameters.wheel[1].motor_id=1;
    parameters.wheel[0].encoder_id=0;parameters.wheel[1].encoder_id=1;
    parameters.wheel[0].drive_polarity=parameters.wheel[1].drive_polarity=1;
    parameters.wheel[0].encoder_sign=parameters.wheel[1].encoder_sign=1;
    vehicle.mode=VEHICLE_MODE_STANDBY;vehicle.output_zero=1;
    head=tail=stop_count=limit_count=cal_confirm_count=0;
    watchdog_ready=1;reset_flags=RCC_CSR_PORRSTF|RCC_CSR_PINRSTF;radio_age=25;control_age=30;
    cal_begin_count=save_count=unlock_count=0;dirty=0;Panel_Init();
}
static void Emit(InputEventType_t type,uint8_t key,int8_t step)
{assert(head<64);events[head].type=type;events[head].key=key;events[head].step=step;++head;}
static void Service(void){Panel_Task();if(head==tail)head=tail=0;}
static void Click(uint8_t key){Emit(INPUT_DOWN,key,0);Service();Emit(INPUT_CLICK,key,0);Service();}
static void Hold(uint8_t key){Emit(INPUT_DOWN,key,0);Service();Emit(INPUT_HOLD,key,0);Service();}
static void Turn(int8_t step){Emit(INPUT_TURN,0,step);Service();}
static void Flush(void){unsigned n=0;while(Oled_TransferPending()){unsigned before=tx_count;Ui_Service();assert(tx_count-before<=1);assert(++n<=60);}}
static void Snapshot(const char *directory,const char *name)
{
    char path[512];unsigned y,x;FILE *f;const uint8_t *buf;
    Flush();rendered_length=0;rendered_text[0]='\0';tick+=100;Ui_Task100ms();buf=Oled_Framebuffer();
    snprintf(path,sizeof(path),"%s/%s.pbm",directory,name);f=fopen(path,"wb");assert(f);
    fprintf(f,"P4\n128 64\n");
    for(y=0;y<64;++y) for(x=0;x<128;x+=8) {
        unsigned b,byte=0;for(b=0;b<8;++b)if(!(buf[(y/8)*128+x+b]&(1U<<(y%8))))byte|=0x80U>>b;
        fputc((int)byte,f);
    }
    fclose(f);
}
static void Gestures(void)
{
    unsigned i;
    Reset();
    for(i=0;i<5;++i)Click(BSP_INPUT_KEY2);
    assert(Panel_State()->page==PANEL_CAR&&!limit_count&&!stop_count);
    vehicle.mode=VEHICLE_MODE_REMOTE;
    Click(BSP_INPUT_KEY3);Click(BSP_INPUT_KEY3);Click(BSP_INPUT_EC_KEY);
    assert(Panel_State()->focus==0&&Panel_State()->view==PANEL_BROWSE&&vehicle.mode==VEHICLE_MODE_REMOTE);
    Click(BSP_INPUT_KEY3);assert(Panel_State()->focus==1);
    Turn(1);Turn(1);assert(parameters.remote_limit==300&&Panel_State()->draft_limit==350);
    Click(BSP_INPUT_EC_KEY);assert(parameters.remote_limit==350&&limit_count==1);
    Turn(-1);Hold(BSP_INPUT_EC_KEY);assert(parameters.remote_limit==350&&Panel_State()->view==PANEL_BROWSE);
    /* A page change invalidates a complete old queued EC click. */
    Emit(INPUT_DOWN,BSP_INPUT_KEY2,0);Emit(INPUT_CLICK,BSP_INPUT_KEY2,0);
    Emit(INPUT_DOWN,BSP_INPUT_EC_KEY,0);Emit(INPUT_CLICK,BSP_INPUT_EC_KEY,0);Service();
    assert(Panel_State()->page==PANEL_MOTOR&&Panel_State()->view==PANEL_BROWSE&&calibration.state==CAL_IDLE);
#if APP_ENABLE_CALIBRATION_WIZARD
    Click(BSP_INPUT_EC_KEY);assert(Panel_State()->view==PANEL_CAL_CONFIRM);
    Click(BSP_INPUT_EC_KEY);Service();assert(Panel_State()->view==PANEL_CALIBRATION&&calibration.state==CAL_SAFE);
    Click(BSP_INPUT_EC_KEY);Service();assert(calibration.state==CAL_L_READY&&cal_confirm_count==1);
    calibration.state=CAL_L_WHICH;Service();Click(BSP_INPUT_KEY2);assert(Panel_State()->choice==1);
    Click(BSP_INPUT_KEY2);assert(Panel_State()->choice==2);
    calibration.state=CAL_SAVE;calibration.applied=1;Service();
    assert(calibration.state==CAL_SAVE&&Panel_State()->view==PANEL_CALIBRATION&&vehicle.mode==VEHICLE_MODE_CAL&&!vehicle.lock_mask);
#else
    Click(BSP_INPUT_EC_KEY);assert(Panel_State()->view==PANEL_ENCODERS);
    Hold(BSP_INPUT_EC_KEY);Click(BSP_INPUT_KEY3);assert(Panel_State()->focus==0U);
    Click(BSP_INPUT_EC_KEY);assert(Panel_State()->view==PANEL_ENCODERS&&!cal_begin_count&&!cal_confirm_count);
#endif
    Click(BSP_INPUT_KEY4);assert(stop_count&&vehicle.output_zero&&vehicle.lock_mask==VEHICLE_STOP_KEY);
    Reset();Hold(BSP_INPUT_KEY3);assert(vehicle.mode==VEHICLE_MODE_STANDBY);
    Click(BSP_INPUT_EC_KEY);assert(Panel_State()->view==PANEL_SETTINGS&&vehicle.mode==VEHICLE_MODE_MAINT);
    Click(BSP_INPUT_EC_KEY);assert(Panel_State()->view==PANEL_EDIT_LIMIT);
    Hold(BSP_INPUT_EC_KEY);assert(Panel_State()->view==PANEL_SETTINGS&&vehicle.mode==VEHICLE_MODE_MAINT);
    Hold(BSP_INPUT_EC_KEY);assert(vehicle.mode==VEHICLE_MODE_STANDBY&&Panel_State()->view==PANEL_BROWSE);
    vehicle.mode=VEHICLE_MODE_REMOTE;vehicle.output_zero=0;vehicle.left_output=200;
    Hold(BSP_INPUT_KEY3);Click(BSP_INPUT_EC_KEY);
    assert(Panel_State()->view==PANEL_SETTINGS_CONFIRM&&vehicle.mode==VEHICLE_MODE_REMOTE&&vehicle.left_output==200);
    vehicle.output_zero=1;vehicle.left_output=0;vehicle.throttle=200;Click(BSP_INPUT_EC_KEY);
    assert(Panel_State()->view==PANEL_SETTINGS_CONFIRM&&vehicle.mode==VEHICLE_MODE_REMOTE);
    vehicle.throttle=0;Click(BSP_INPUT_EC_KEY);
    assert(Panel_State()->view==PANEL_SETTINGS&&vehicle.mode==VEHICLE_MODE_MAINT&&!stop_count);
    Click(BSP_INPUT_EC_KEY);Turn(1);Emit(INPUT_RESYNC,0,0);Service();
    assert(!vehicle.lock_mask&&vehicle.mode==VEHICLE_MODE_STANDBY&&Panel_State()->view==PANEL_BROWSE&&parameters.remote_limit==300);
#if APP_ENABLE_CALIBRATION_WIZARD
    Reset();radio_age=control_age=UINT32_MAX;
    Click(BSP_INPUT_KEY2);Click(BSP_INPUT_EC_KEY);Click(BSP_INPUT_EC_KEY);Service();
    assert(vehicle.mode==VEHICLE_MODE_CAL&&calibration.state==CAL_SAFE);
    Hold(BSP_INPUT_EC_KEY);assert(vehicle.mode==VEHICLE_MODE_STANDBY&&!vehicle.lock_mask&&!stop_count);
    vehicle.mode=VEHICLE_MODE_REMOTE;vehicle.throttle=300;
    Click(BSP_INPUT_EC_KEY);Click(BSP_INPUT_EC_KEY);
    assert(Panel_State()->view==PANEL_CAL_CONFIRM&&cal_begin_count==1);
    vehicle.throttle=0;Click(BSP_INPUT_EC_KEY);Service();assert(vehicle.mode==VEHICLE_MODE_CAL&&cal_begin_count==2);
    vehicle.mode=VEHICLE_MODE_LOCKED;vehicle.lock_mask=VEHICLE_STOP_FAULT;Service();
    assert(calibration.state==CAL_ABORT&&vehicle.lock_mask==VEHICLE_STOP_FAULT);
#endif
    puts("PASS panel navigation, local drafts, fresh presses, stopped setup, offline calibration and independent stop latches");
}
static void Renderer(const char *directory)
{
    static const char *const names[]={"car","motor","pwm","power","link"};
#if APP_ENABLE_CALIBRATION_WIZARD
    static const char *const calnames[]={"idle","safe","left_ready","left_pulse","left_settle","left_which","left_direction","right_ready","right_pulse","right_settle","right_which","right_direction","review_map","enc_left_ready","enc_left_record","enc_left_result","enc_right_ready","enc_right_record","enc_right_result","review_all","save","done","check","abort"};
    char name[80];
#endif
    unsigned i;
    Reset();Ui_Init();vehicle.mode=VEHICLE_MODE_REMOTE;vehicle.output_zero=0;
    vehicle.left_output=250;vehicle.right_output=200;
    for(i=0;i<2;++i){motors[i].speed_valid=1;motors[i].speed_rpm=i?105:120;parameters.wheel[i].cpr=1300;parameters.wheel[i].encoder_verified=1;}
    for(i=0;i<5;++i){
        Snapshot(directory,names[i]);
        if(i==PANEL_CAR)assert(strstr(rendered_text,"CAR 1/5")&&strstr(rendered_text,"+25%")&&strstr(rendered_text,"+20%"));
        if(i==PANEL_MOTOR)assert(strstr(rendered_text,"120RPM")&&strstr(rendered_text,"105RPM"));
        if(i==PANEL_POWER)assert(strstr(rendered_text,"5V")&&strstr(rendered_text,"VHV")&&strstr(rendered_text,"VMT")&&strstr(rendered_text,"1.49"));
        if(i==PANEL_LINK)assert(strstr(rendered_text,"RF AGE\n25MS\nCTRL AGE\n30MS"));
        Click(BSP_INPUT_KEY2);
    }
    vehicle.mode=VEHICLE_MODE_STANDBY;vehicle.output_zero=1;vehicle.left_output=vehicle.right_output=0;
    Click(BSP_INPUT_KEY3);Turn(1);Snapshot(directory,"limit_draft");Hold(BSP_INPUT_EC_KEY);
    Click(BSP_INPUT_KEY2);Click(BSP_INPUT_KEY3);Click(BSP_INPUT_EC_KEY);Snapshot(directory,"encoders");Hold(BSP_INPUT_EC_KEY);
    Hold(BSP_INPUT_KEY3);Click(BSP_INPUT_EC_KEY);Snapshot(directory,"settings");Hold(BSP_INPUT_EC_KEY);
#if APP_ENABLE_CALIBRATION_WIZARD
    Click(BSP_INPUT_EC_KEY);Click(BSP_INPUT_EC_KEY);Service();
    calibration.candidate=parameters;calibration.turns=5;calibration.left_ok=calibration.right_ok=1;
    calibration.delta[0]=6500;calibration.delta[1]=-6500;calibration.pulse_remaining_ms=350;
    for(i=1;i<sizeof(calnames)/sizeof(calnames[0]);++i){
        calibration.state=(WheelCalibrationState_t)i;
        vehicle.mode=(i==CAL_DONE||i==CAL_ABORT)?VEHICLE_MODE_STANDBY:VEHICLE_MODE_CAL;
        Service();snprintf(name,sizeof(name),"cal_%02u_%s",i,calnames[i]);Snapshot(directory,name);
        if(i==CAL_DONE||i==CAL_ABORT)assert(strstr(rendered_text,"CENTER")&&!strstr(rendered_text,"LOCK"));
    }
#endif
    /* Runtime worst cases: invalid RPM, negative outputs and compact overflow. */
    Reset();vehicle.left_output=-500;vehicle.right_output=1;vehicle.mode=VEHICLE_MODE_REMOTE;
    Snapshot(directory,"car_reverse");
    /* Negative left PWM fills to the LEFT of zero, never to the right. */
    assert(Oled_Framebuffer()[(38/8)*128+10]&(1U<<(38%8)));
    assert(!(Oled_Framebuffer()[(38/8)*128+50]&(1U<<(38%8))));
    Click(BSP_INPUT_KEY2);Snapshot(directory,"motor_uncalibrated");
    assert(strstr(rendered_text,"ENC N/A")&&strstr(rendered_text,"--RPM"));
    assert(clip_count==0);puts("PASS all native 128x64 firmware frames fit without clipped text");
}
static void SetupAndDiagnostics(const char *directory)
{
    Reset();radio_age=control_age=UINT32_MAX;
    Snapshot(directory,"standby");
    assert(strstr(rendered_text,"CAR 1/5")&&strstr(rendered_text,"CENTER"));
    Click(BSP_INPUT_KEY1);Snapshot(directory,"link_offline");
    assert(strstr(rendered_text,"RF AGE\n--\nCTRL AGE\n--"));
    radio_age=12;control_age=501;vehicle.link_lost=1;
    Snapshot(directory,"link_lost");
    assert(strstr(rendered_text,"RF AGE\n12MS\nCTRL AGE\n501MS")&&strstr(rendered_text,"RC LOST")&&!vehicle.lock_mask);
    Click(BSP_INPUT_EC_KEY);Snapshot(directory,"system");
    assert(strstr(rendered_text,"RST POWER")&&strstr(rendered_text,"WD READY"));
    reset_flags=RCC_CSR_IWDGRSTF|RCC_CSR_PINRSTF;watchdog_ready=0;
    Snapshot(directory,"system_reset");
    assert(strstr(rendered_text,"RST IWDG")&&strstr(rendered_text,"WD FAIL")&&!strstr(rendered_text,"OVERRUN"));
    Hold(BSP_INPUT_EC_KEY);

    /* The optional calibration entry never hides other local settings. */
    Hold(BSP_INPUT_KEY3);Click(BSP_INPUT_EC_KEY);
    assert(Panel_State()->view==PANEL_SETTINGS&&vehicle.mode==VEHICLE_MODE_MAINT);
    Click(BSP_INPUT_EC_KEY);Turn(1);Click(BSP_INPUT_EC_KEY);
    assert(parameters.remote_limit==325&&dirty&&Panel_State()->view==PANEL_SETTINGS);
    Click(BSP_INPUT_KEY2);
#if APP_ENABLE_CALIBRATION_WIZARD
    Click(BSP_INPUT_EC_KEY);assert(Panel_State()->view==PANEL_CAL_CONFIRM);
    Hold(BSP_INPUT_EC_KEY);Click(BSP_INPUT_KEY2);
#endif
    Click(BSP_INPUT_EC_KEY);Snapshot(directory,"encoders_uncalibrated");
    assert(Panel_State()->view==PANEL_ENCODERS&&strstr(rendered_text,"READ ONLY")&&strstr(rendered_text,"CPR 0")&&strstr(rendered_text,"--RPM"));
    Hold(BSP_INPUT_EC_KEY);Click(BSP_INPUT_KEY2);Click(BSP_INPUT_EC_KEY);
    assert(Panel_State()->view==PANEL_SAVE_CONFIRM&&!save_count);
    Snapshot(directory,"save");
    Click(BSP_INPUT_EC_KEY);assert(save_count==1&&!dirty&&Panel_State()->view==PANEL_SETTINGS);
    Click(BSP_INPUT_KEY2);Snapshot(directory,"settings_system");assert(strstr(rendered_text,"SYSTEM"));
    Click(BSP_INPUT_EC_KEY);assert(Panel_State()->view==PANEL_SYSTEM);
    Hold(BSP_INPUT_EC_KEY);Hold(BSP_INPUT_EC_KEY);
    assert(vehicle.mode==VEHICLE_MODE_STANDBY&&!vehicle.lock_mask&&!stop_count);

    /* Ordinary link loss is recoverable. Only explicit stop/fault latches
     * require the user to acknowledge after the cause is gone. */
    Reset();Click(BSP_INPUT_KEY4);assert(vehicle.lock_mask==VEHICLE_STOP_KEY&&vehicle.output_zero);
    Emit(INPUT_RESYNC,0,0);Service();assert(vehicle.lock_mask==VEHICLE_STOP_KEY);
    Snapshot(directory,"locked");assert(strstr(rendered_text,"STOP LOCK"));
    Hold(BSP_INPUT_KEY3);Snapshot(directory,"unlock");
    assert(Panel_State()->view==PANEL_UNLOCK_CONFIRM&&!unlock_count&&vehicle.lock_mask);
    Click(BSP_INPUT_EC_KEY);assert(!unlock_count&&vehicle.lock_mask);
    Hold(BSP_INPUT_EC_KEY);
    assert(unlock_count==1&&!vehicle.lock_mask&&vehicle.mode==VEHICLE_MODE_STANDBY&&Panel_State()->view==PANEL_BROWSE);
    Click(BSP_INPUT_KEY2);assert(Panel_State()->page==PANEL_MOTOR&&Panel_State()->view==PANEL_BROWSE);
    assert(!cal_begin_count&&!cal_confirm_count&&clip_count==0);
    puts("PASS independent RF/control ages, reboot and watchdog diagnostics, local settings, save and explicit STOP recovery");
}
static void Transfer(void)
{
    uint8_t expected[1024];unsigned i;
    Flush();Oled_Clear();Oled_DrawString(0,1,"A");memcpy(expected,Oled_Framebuffer(),1024);
    assert(Oled_Update()==HAL_OK);Oled_Clear();Oled_DrawString(0,1,"B");assert(Oled_Update()==HAL_BUSY);
    tx_data_offset=0;Flush();assert(tx_data_offset==1024&&!memcmp(expected,tx_data,1024));
    /* Pixel y is not rounded to an eight-row page. */
    for(i=0;i<5;++i)assert((expected[i]&1U)==0);
    Oled_Clear();assert(Oled_Update()==HAL_OK);fail_i2c=1;
    assert(Oled_Service()==HAL_ERROR&&!Oled_IsReady()&&!Oled_TransferPending());
    fail_i2c=0;puts("PASS frozen frame, true pixel y, one 32-byte bounded transfer and I2C failure invalidation");
}
int main(int argc,char **argv)
{
    assert(argc==2);Gestures();Renderer(argv[1]);
    SetupAndDiagnostics(argv[1]);
    Transfer();return 0;
}
