#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#define BOOT_SESSION_H
static uint32_t BootSession_Next(uint32_t salt) {(void)salt;return 1001;}
#include "../Handheld_F103/Core/Src/Menu.c"
TestIwdg test_iwdg;
TestRcc test_rcc={RCC_CSR_LSIRDY};
static uint32_t tick,reply_seq[6];
static uint8_t event,held,sent[32],incoming[8][32],in_head,in_tail,got_tx;
static StickConfig config;
static StickSample input;
uint8_t NRF24L01_TxPacket[32],NRF24L01_RxPacket[32];
uint32_t HAL_GetTick(void) {return tick;}
uint32_t __get_PRIMASK(void) {return 0;}
void __disable_irq(void) {}
void __enable_irq(void) {}
void HandsetParameters_Init(void) {HandsetParameters_Defaults(&config);config.cal_valid=APP_REQUIRE_STICK_CALIBRATION?1:0;}
const StickConfig *HandsetParameters_Get(void) {return &config;}
uint8_t HandsetParameters_Apply(const StickConfig *p) {if(!HandsetParameters_Validate(p)) return 0;config=*p;return 1;}
uint8_t HandsetParameters_Save(void) {return 1;}
uint8_t HandsetParameters_Dirty(void) {return 0;}
void Rocker_Init(void) {memset(&input,0,sizeof(input));input.raw[0]=input.raw[1]=2048;input.valid=input.raw_valid=1;input.sequence=1;}
void Rocker_Task(void) {}
void Rocker_Get(StickSample *p) {*p=input;}
uint8_t NRF24L01_ServiceTx(void) {if(got_tx) {got_tx=0;return 1;}return 0;}
uint8_t NRF24L01_Busy(void) {return 0;}
uint8_t NRF24L01_Send(void) {memcpy(sent,NRF24L01_TxPacket,32);got_tx=1;return 1;}
void NRF24L01_FlushRx(void) {in_head=in_tail=0;}
void NRF24L01_FlushTx(void) {}
uint8_t NRF24L01_Receive(void) {if(in_tail==in_head) return 0;memcpy(NRF24L01_RxPacket,incoming[in_tail++%8],32);return 1;}
uint8_t Key_GetEvents(void) {uint8_t e=event;event=0;return e;}
uint8_t Key_IsHeld(void) {return held;}
void Key_SetChordAllowed(uint8_t a) {(void)a;}
void OLED_UpdateArea(int16_t x,int16_t y,uint8_t w,uint8_t h) {(void)x;(void)y;(void)w;(void)h;}
void Dashboard_Draw(const HandsetView *v,uint32_t now)
{uint8_t i;(void)now;if(v->modal) {assert(strlen(v->title)<=21);assert(strlen(v->footer)<=21);for(i=0;i<5;i++)assert(strlen(v->lines[i])<=21);}}
static void incoming_frame(CpFrame *f)
{f->seq=++reply_seq[f->type-CP_HELLO_RSP];Cp_Encode(incoming[in_head++%8],f);Receive(tick);}
static void state_frame(uint8_t mode,uint32_t session,uint16_t status)
{CpFrame f;Cp_Init(&f,CP_STATE,car.boot?car.boot:2002,1001,1,session);f.payload[0]=mode;Cp_Put16(f.payload+1,mode==CP_LOCKED?2:0);Cp_Put16(f.payload+4,300);Cp_Put32(f.payload+6,1);Cp_Put16(f.payload+10,status);incoming_frame(&f);}
static void wheels(int16_t l,int16_t r)
{CpFrame f;Cp_Init(&f,CP_WHEELS,car.boot?car.boot:2002,1001,1,car.session);Cp_Put16(f.payload,(uint16_t)l);Cp_Put16(f.payload+2,(uint16_t)r);incoming_frame(&f);}
static void result(uint8_t type,uint32_t sequence,uint8_t r)
{CpFrame f;Cp_Init(&f,CP_RESULT,car.boot?car.boot:2002,1001,1,car.session);f.payload[0]=type;f.payload[1]=r;Cp_Put32(f.payload+2,sequence);Cp_Put32(f.payload+6,1);Cp_Put16(f.payload+10,300);incoming_frame(&f);}
static void run(uint32_t ms) {tick+=ms;input.sequence++;Handset_Task();}
static void setup(void)
{
    CpFrame f;tick=100;memset(reply_seq,0,sizeof(reply_seq));event=held=in_head=in_tail=0;Handset_Init();Rocker_Get(&stick);
    Cp_Init(&f,CP_HELLO_RSP,2002,1001,1,0);Cp_Put32(f.payload,CP_CAPABILITIES);Cp_Put16(f.payload+4,500);incoming_frame(&f);
    state_frame(CP_STANDBY,0,CP_STATUS_WHEEL_VERIFIED|CP_STATUS_OUTPUT_ZERO);assert(state==H_STANDBY);
}
#ifndef REMOTE_MENU_HARNESS_ONLY
static void arm(void)
{
    held=1;Keys(KEY_K1_HOLD);held=0;assert(txn.type==CP_ARM);assert(state==H_ARM_WAIT);
    state_frame(CP_STANDBY,0,3);assert(arm_requested && state==H_ARM_WAIT); /* old state cannot cancel new request */
    result(CP_ARM,txn.seq,CP_PENDING);state_frame(CP_ARM_WAIT,77,3);assert(active_session==77 && state==H_ARM_WAIT);
    run(25);assert(sent[2]==CP_DRIVE && Cp_Get32(sent+16)==77);
    state_frame(CP_REMOTE,77,3);assert(state==H_ARMED);
    run(25);assert(sent[2]==CP_DRIVE && Cp_Get16(sent+20)==0);
}
static void normal_and_stale(void)
{
    setup();arm();input.throttle=600;run(25);assert(sent[2]==CP_DRIVE && Cp_Get16(sent+20)==600);
    Keys(KEY_K2_CLICK);assert(page==1 && state==H_ARMED);Keys(KEY_K1_CLICK);assert(page==0 && state==H_ARMED);
    tick+=251;wheels(200,200);Handset_Task();assert(state==H_STOP_PENDING && !active_session);assert(sent[2]!=CP_DRIVE);
    Keys(KEY_K1_HOLD|KEY_CHORD);assert(state==H_STOP_PENDING && txn.type==CP_STOP);
    result(CP_STOP,txn.seq+1,CP_OK);assert(!stop_result);
    result(CP_STOP,txn.seq,CP_OK);assert(stop_result);
    state_frame(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO);Handset_Task();assert(state==H_STOP_PENDING);
    wheels(0,0);Handset_Task();assert(state==H_LOCKED && stop_confirmed);
}
static void unsafe_state(void)
{
    setup();state_frame(CP_REMOTE,998,0);assert(state==H_STOP_PENDING && !active_session);
    setup();arm();input.valid=0;run(10);assert(state==H_STOP_PENDING && !active_session);
    setup();arm();held=2;Keys(KEY_STOP);held=0;assert(state==H_STOP_PENDING);run(1001);assert(!stop_confirmed && !strcmp(message,"STOP UNCONFIRMED"));
}
static void stable_sample(uint16_t a,uint16_t b)
{
    unsigned i;input.raw[0]=a;input.raw[1]=b;input.sequence++;
    for(i=0;i<60;i++) {tick+=10;input.sequence++;Rocker_Get(&stick);car.received[0]=tick;WindowSample();}
    assert(window.stable);Keys(KEY_K1_HOLD);
}
static void peer_restart_during_stop(void)
{
    CpFrame f;uint32_t old;
    setup();arm();StartRequest(CP_STOP,0);old=txn.seq;
    result(CP_STOP,txn.seq,CP_OK);assert(stop_result && txn.done);
    Cp_Init(&f,CP_HELLO_RSP,3003,1001,1,0);Cp_Put32(f.payload,CP_CAPABILITIES);Cp_Put16(f.payload+4,500);incoming_frame(&f);
    assert(state==H_STOP_PENDING && car.boot==3003 && !stop_result && !txn.done && txn.seq!=old);
    setup();watchdog_ready=0;Keys(KEY_K1_HOLD);assert(!txn.type && state!=H_ARMED);
}
static void calibration(void)
{
    setup();config.cal_valid=0;input.valid=stick.valid=0;assert(SafeSettings());Keys(KEY_CHORD);assert(screen==1);
    Keys(KEY_K1_HOLD);assert(screen==3 && cal_step==0);Keys(KEY_K1_HOLD);assert(cal_step==1);
    stable_sample(2048,2048);assert(cal_step==2);
    stable_sample(2048,500);assert(cal_step==3);
    stable_sample(2048,3580);assert(cal_step==4);
    stable_sample(800,2048);assert(cal_step==5);
    stable_sample(3400,2048);assert(cal_step==6);
    stable_sample(2048,2048);assert(cal_step==7);Keys(KEY_K1_HOLD);
    assert(config.cal_valid && config.throttle_axis==1 && config.throttle_sign==-1 && config.steer_axis==0 && config.steer_sign==1);
    assert(!active_session && state!=H_ARMED);
}
int main(void)
{normal_and_stale();unsafe_state();peer_restart_during_stop();calibration();puts("PASS handset actual state machine: explicit arm, stale state/ADC stop, confirmation triple, wrong session, navigation, guided first calibration");return 0;}
#endif
