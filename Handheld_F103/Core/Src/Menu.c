#include "main.h"
#include "Menu.h"
#include "Key.h"
#include "NRF24L01.h"
#include "OLED.h"
#include "Rocker.h"
#include "Dashboard.h"
#include "handset_parameters.h"
#include "../../../Shared/boot_session.h"
#include <string.h>
#include <stdio.h>

#define REQUEST_RETRY_MS 100U
#define REQUEST_TIMEOUT_MS 1000U
#define REMOTE_STOP_LOCK 0x0002U

static CarReadings car;
static StickSample stick;
static StickConfig draft;
static uint32_t boot,previous_peer,control_seq,request_seq,rxseq[4],rejected;
static uint8_t rxseen,state,page,detail,screen,selection,edit,cal_step,lcd_row;
static uint8_t ack_window[100],ack_index,ack_count,ack_sum,tx_window_count;
static uint16_t tx_rate,draft_limit;
static uint32_t last_tx,last_draw,last_rx,rate_tick,draft_peer,draft_revision;
static uint8_t stop_active,stop_confirmed,stop_result,locked_seen,standby_seen,need_center;
static uint32_t center_fence,stop_result_tick;
static const char *message;
static struct {
    uint8_t type;
    uint16_t value;
    uint32_t seq,started,last_sent,revision,peer;
} txn;
static struct {uint32_t seq,started,sum[2];uint16_t min[2],max[2],count,mean[2];uint8_t stable;} window;
static uint8_t watchdog_ready;
static uint32_t last_task,watchdog_tick,reset_flags,watchdog_feeds;

static void WatchdogInit(void)
{
    uint32_t start;
    reset_flags=RCC->CSR & 0xFC000000UL;
    RCC->CSR|=RCC_CSR_RMVF;
    /* Start the independent clock before waiting for register synchronization.
     * The status is a local diagnostic, independent of control and telemetry. */
    IWDG->KR=0xCCCCU;
    IWDG->KR=0x5555U;
    IWDG->PR=4U;
    IWDG->RLR=624U;
    start=HAL_GetTick();
    while(IWDG->SR && HAL_GetTick()-start<100U) {}
    watchdog_ready=IWDG->SR==0U;
    IWDG->KR=0xAAAAU;
    watchdog_feeds=0;
    last_task=watchdog_tick=HAL_GetTick();
}
static uint8_t CanWriteCar(void)
{
    return car.boot && (car.seen&1U) && HAL_GetTick()-car.received[0]<=CP_STATE_AGE_MS &&
           car.mode==CP_STANDBY && !car.locks && !car.fault && (car.status&CP_STATUS_OUTPUT_ZERO);
}
enum {
    SET_STICK_CAL, SET_DEAD_ZONE, SET_RESPONSE, SET_RC_LIMIT,
    SET_STEER_GAIN, SET_LINK_INFO, SET_SAVE_HANDSET, SET_DEFAULTS
};
static const uint8_t settings_items[]={
#if APP_ENABLE_CALIBRATION_WIZARD
    SET_STICK_CAL,
#endif
    SET_DEAD_ZONE,SET_RESPONSE,SET_RC_LIMIT,SET_STEER_GAIN,
    SET_LINK_INFO,SET_SAVE_HANDSET,SET_DEFAULTS
};
static uint8_t SettingsCount(void) { return (uint8_t)sizeof(settings_items); }

static void RequireCenter(void)
{
    need_center=1;
    center_fence=stick.sequence;
}
static void StartRequest(uint8_t type)
{
    /* The emergency key always preempts a configuration request. Only a car
     * parameter write needs to know the target boot and configuration revision. */
    if(type==CP_STOP) {
        screen=edit=cal_step=0;
        stop_active=1;stop_confirmed=stop_result=locked_seen=standby_seen=0;
        RequireCenter();
    } else {
        screen=4;
        if(!CanWriteCar() || stop_active) {message="NEED CAR STANDBY";return;}
        if(draft_peer!=car.boot || draft_revision!=car.revision) {message="CHANGED / RELOAD";return;}
        message="WAIT CAR RESULT";
    }
    txn.type=type;txn.seq=++request_seq;txn.started=HAL_GetTick();
    txn.last_sent=txn.started-REQUEST_RETRY_MS;
    txn.value=draft_limit;txn.revision=draft_revision;txn.peer=type==CP_STOP?0:car.boot;
}
static void OnState(const CpFrame *f,uint32_t now)
{
    /* Both halves of a stop or release observation must be current.
     * Wheel/power traffic must not keep old STATE evidence alive. */
    if(!(car.seen&1U) || now-car.received[0]>CP_STATE_AGE_MS) locked_seen=standby_seen=0;
    car.mode=f->payload[0];car.locks=Cp_Get16(f->payload+1);car.fault=f->payload[3];
    car.limit=Cp_Get16(f->payload+4);car.revision=Cp_Get32(f->payload+6);car.status=Cp_Get16(f->payload+10);
    car.control_age=f->aux;car.received[0]=now;car.seen|=1;
    if(!stop_active) return;
    /* The only local latch follows an explicit STOP. Hardware ACK or RESULT
     * cannot certify output zero. Check the actual lock bit in a new STATE. */
    if(car.mode==CP_LOCKED && (car.locks&REMOTE_STOP_LOCK) && (car.status&CP_STATUS_OUTPUT_ZERO)) {
        if(locked_seen || (stop_result && now-stop_result_tick<=CP_STATE_AGE_MS)) {stop_confirmed=1;txn.type=0;}
        locked_seen=1;standby_seen=0;
    } else {
        locked_seen=0;
        if(!txn.type && CanWriteCar()) {
            /* Rebuilding a sequence window can admit one delayed snapshot.
             * Require corroborating evidence for stop and release alike. */
            if(standby_seen) {stop_active=stop_confirmed=0;RequireCenter();}
            standby_seen=1;
        } else standby_seen=0;
    }
}
static uint8_t CurrentConfig(uint32_t revision,uint16_t limit)
{
    /* STATE and RESULT have separate sequence counters. A config change
     * advances the revision; a repeated revision must carry the same limit. */
    if(!(car.seen&1U)) return 1;
    if(revision==car.revision) return limit==car.limit;
    return Cp_SeqNewer(revision,car.revision);
}
static void OnResult(const CpFrame *f,uint32_t now)
{
    uint8_t result=f->payload[1];
    uint32_t revision=Cp_Get32(f->payload+6);
    uint16_t limit=Cp_Get16(f->payload+10);
    if(txn.type==CP_STOP) {stop_result=result==CP_OK;stop_result_tick=now;return;}
    if(result==CP_OK && (!CurrentConfig(revision,limit) || limit!=txn.value ||
       (txn.type==CP_LIMIT_SAVE && revision!=txn.revision))) {
        rejected++;result=CP_REV_CONFLICT;
    }
    message=result==CP_OK?(txn.type==CP_LIMIT_SAVE?"SAVED ON CAR":"APPLIED / UNSAVED"):
            result==CP_REV_CONFLICT?"CHANGED / RELOAD":result==CP_SAVE_ERROR?"SAVE ERROR":"CAR REJECTED";
    if(result==CP_OK) {
        draft_revision=car.revision=revision;
        car.limit=limit;
    }
    txn.type=0;screen=4;
}
static void ResetStateWindow(void)
{
    /* A reboot can restore older saved parameters. Retire any local limit
     * draft before accepting the new baseline, even if the boot tag repeats. */
    rxseen&=(uint8_t)~(1U|(1U<<(CP_RESULT-CP_STATE)));
    car.seen&=(uint8_t)~1U;
    if(edit==SET_RC_LIMIT && (screen==2 || txn.type || !strcmp(message,"APPLIED / UNSAVED"))) {
        txn.type=0;message="CAR RESET / RELOAD";screen=4;
    }
    stop_confirmed=stop_result=locked_seen=standby_seen=0;
}
static void Receive(uint32_t now)
{
    uint8_t budget=3,i,rail,bit;
    CpFrame f;
    while(budget-- && NRF24L01_Receive()==1U) {
        if(!Cp_Decode(&f,NRF24L01_RxPacket,CP_SIZE) || f.receiver_boot!=boot ||
           f.type<CP_STATE || f.type>CP_RESULT) {rejected++;continue;}
        /* A delayed result from an unrelated request must not consume the
         * current transaction's reply sequence or displace its peer. */
        if(f.type==CP_RESULT && (!txn.type || f.payload[0]!=txn.type ||
           Cp_Get32(f.payload+2)!=txn.seq || (txn.peer && f.sender_boot!=txn.peer))) {
            rejected++;continue;
        }
        /* Boot tags can repeat after a cold start. Once every group has
         * expired, let the next real snapshot rebuild all sequence windows.
         * An unsolicited RESULT cannot assume ownership of a new window. */
        if(car.boot && now-last_rx>CP_POWER_AGE_MS) {
            if(f.type==CP_RESULT) {rejected++;continue;}
            car.boot=previous_peer=0;
        }
        if(f.sender_boot==previous_peer) {rejected++;continue;}
        if(car.boot!=f.sender_boot) {
            if(f.type==CP_RESULT && txn.type!=CP_STOP) {rejected++;continue;}
            previous_peer=car.boot;memset(&car,0,sizeof(car));car.boot=f.sender_boot;rxseen=0;
            ResetStateWindow();
        } else if(f.type==CP_STATE && (car.seen&1U) && now-car.received[0]>CP_POWER_AGE_MS) {
            /* WHEELS/POWER may still arrive after a same-tag reset. A new
             * STATE can restart this group after one second of silence. */
            if(f.seq==rxseq[0]) {rejected++;continue;}
            ResetStateWindow();
        }
        if(f.type==CP_STATE && !CurrentConfig(Cp_Get32(f.payload+6),Cp_Get16(f.payload+4))) {
            rejected++;continue;
        }
        i=f.type-CP_STATE;
        if((rxseen&(1U<<i)) && !Cp_SeqNewer(f.seq,rxseq[i])) {rejected++;continue;}
        rxseen|=1U<<i;rxseq[i]=f.seq;last_rx=now;
        if(f.type==CP_STATE) OnState(&f,now);
        else if(f.type==CP_WHEELS) {
            car.pwm[0]=(int16_t)Cp_Get16(f.payload);car.pwm[1]=(int16_t)Cp_Get16(f.payload+2);
            car.rpm[0]=(int32_t)Cp_Get32(f.payload+4);car.rpm[1]=(int32_t)Cp_Get32(f.payload+8);
            car.wheel_flags=f.flags;car.received[1]=now;car.seen|=2;
        } else if(f.type==CP_POWER) {
            rail=f.payload[10];bit=(uint8_t)(1U<<rail);
            car.mv[rail]=Cp_Get32(f.payload);car.ma[rail]=(int32_t)Cp_Get32(f.payload+4);
            car.source_age[rail]=Cp_Get16(f.payload+8);
            car.power_valid=(uint8_t)((car.power_valid&~bit)|((f.flags&1U)?bit:0U));
            car.received[2U+rail]=now;car.seen|=1U<<(2U+rail);
        } else OnResult(&f,now);
    }
}
static void WindowReset(void)
{memset(&window,0,sizeof(window));window.min[0]=window.min[1]=4095;window.started=HAL_GetTick();}
static void WindowSample(void)
{
    uint8_t i;
    if(!stick.raw_valid || stick.age_ms>CP_ADC_AGE_MS) {WindowReset();return;}
    if(window.seq==stick.sequence) return;
    window.seq=stick.sequence;
    for(i=0;i<2;i++) {
        if(stick.raw[i]<window.min[i]) window.min[i]=stick.raw[i];
        if(stick.raw[i]>window.max[i]) window.max[i]=stick.raw[i];
    }
    if(window.max[0]-window.min[0]>30 || window.max[1]-window.min[1]>30) {WindowReset();window.seq=stick.sequence;return;}
    if(!window.stable) {
        window.sum[0]+=stick.raw[0];window.sum[1]+=stick.raw[1];window.count++;
        if(window.count>=40 && HAL_GetTick()-window.started>=500U) {
            window.mean[0]=(uint16_t)(window.sum[0]/window.count);window.mean[1]=(uint16_t)(window.sum[1]/window.count);window.stable=1;
        }
    }
}
static int32_t Abs(int32_t x) {return x<0?-x:x;}
static void CalibrationConfirm(void)
{
    int32_t a,b,d;uint8_t axis,i;
    if(cal_step==0) {cal_step=1;WindowReset();message="RELEASE STICKS";return;}
    if(cal_step==7) {
        if(HandsetParameters_Apply(&draft)) {screen=4;state=H_SETTINGS;message="APPLIED / UNSAVED";}else message="CAL INVALID";
        return;
    }
    if(!window.stable) {message="HOLD STILL / WAIT";return;}
    if(cal_step==1) {for(i=0;i<2;i++) draft.center[i]=window.mean[i];}
    else if(cal_step==2 || cal_step==4) {
        a=(int32_t)window.mean[0]-draft.center[0];b=(int32_t)window.mean[1]-draft.center[1];
        axis=Abs(a)>Abs(b)?0:1;d=axis?b:a;
        if(Abs(d)<300 || Abs(axis?a:b)>150 || (cal_step==4 && axis==draft.throttle_axis)) {message="WRONG AXIS / RANGE";return;}
        if(cal_step==2) {draft.throttle_axis=axis;draft.throttle_sign=d>0?1:-1;}
        else {draft.steer_axis=axis;draft.steer_sign=d>0?-1:1;}
        if(d>0) draft.max[axis]=window.mean[axis];else draft.min[axis]=window.mean[axis];
    } else if(cal_step==3 || cal_step==5) {
        axis=cal_step==3?draft.throttle_axis:draft.steer_axis;d=(int32_t)window.mean[axis]-draft.center[axis];
        i=cal_step==3?(draft.throttle_sign>0):(draft.steer_sign<0);
        if(Abs(d)<300 || (d>0)==i || Abs((int32_t)window.mean[1-axis]-draft.center[1-axis])>150) {message="WRONG END / RANGE";return;}
        if(d>0) draft.max[axis]=window.mean[axis];else draft.min[axis]=window.mean[axis];
    } else if(cal_step==6) {
        draft.cal_valid=1;
        if(!HandsetParameters_Validate(&draft) || Stick_Normalize(window.mean[draft.throttle_axis],&draft,draft.throttle_axis,draft.throttle_sign) ||
           Stick_Normalize(window.mean[draft.steer_axis],&draft,draft.steer_axis,draft.steer_sign)) {message="CENTER / CHECK";return;}
    }
    cal_step++;WindowReset();message="K1 HOLD: CONFIRM";
}
static void Keys(uint8_t ev)
{
    StickConfig p;
    if(ev&KEY_STOP) {StartRequest(CP_STOP);return;}
    if(!ev || (ev&KEY_OVERFLOW)) return;
    if(ev&KEY_CHORD) {
        if(txn.type==CP_STOP) return;
        RequireCenter();
        if(screen) {screen=edit=cal_step=0;txn.type=0;}
        else {screen=1;selection=0;message="CONTROL PAUSED";}
        return;
    }
    if(!screen) {
        if(ev&KEY_K1_CLICK) page=(page+2U)%3U;
        if(ev&KEY_K2_CLICK) page=(page+1U)%3U;
        if(ev&(KEY_K1_CLICK|KEY_K2_CLICK)) detail=0;
        if((ev&KEY_K1_HOLD) && page==2) detail^=1U;
        return;
    }
    if(txn.type) return;
    if(screen==1) {
        uint8_t max=SettingsCount(),item;
        if(ev&KEY_K1_CLICK) selection=(selection+max-1U)%max;
        if(ev&KEY_K2_CLICK) selection=(selection+1U)%max;
        if(ev&KEY_K1_HOLD) {
            item=settings_items[selection];
            if(item==SET_STICK_CAL) {
                draft=*HandsetParameters_Get();draft.cal_valid=0;screen=3;cal_step=0;
                WindowReset();message="K1 HOLD: START";
            } else if(item==SET_DEAD_ZONE || item==SET_RESPONSE || item==SET_RC_LIMIT || item==SET_STEER_GAIN) {
                if(item==SET_RC_LIMIT && (!CanWriteCar() || stop_active)) {message="NEED CAR STANDBY";return;}
                draft=*HandsetParameters_Get();draft_limit=car.limit;
                draft_peer=car.boot;draft_revision=car.revision;screen=2;edit=item;
            } else if(item==SET_LINK_INFO) {screen=0;page=2;detail=0;RequireCenter();}
            else if(item==SET_SAVE_HANDSET) {message=HandsetParameters_Save()?"HANDSET SAVED":"SAVE ERROR";screen=4;}
            else {screen=5;message="RESET SETTINGS?";}
        }
    } else if(screen==2) {
        int16_t step=(ev&KEY_K2_CLICK)?1:(ev&KEY_K1_CLICK)?-1:0;
        if(edit==SET_DEAD_ZONE && step) {
            uint8_t i;
            for(i=0;i<2;i++) {
                int16_t d=(int16_t)draft.deadband[i]+step*10;
                if(d<0) d=0;
                if(d>150) d=150;
                draft.deadband[i]=(uint16_t)d;
            }
        } else if(edit==SET_RESPONSE && step) draft.response^=1U;
        else if(edit==SET_STEER_GAIN && step) {
            int gain=draft.steer_gain_percent+step*HANDSET_STEER_GAIN_STEP;
            if(gain>=HANDSET_STEER_GAIN_MIN && gain<=HANDSET_STEER_GAIN_MAX)
                draft.steer_gain_percent=(uint8_t)gain;
        } else if(edit==SET_RC_LIMIT && step) {
            int16_t d=(int16_t)draft_limit+step*25;
            if(d<0) d=0;
            if(d>(int16_t)CP_ABSOLUTE_LIMIT) d=CP_ABSOLUTE_LIMIT;
            draft_limit=(uint16_t)d;
        }
        if(ev&KEY_K1_HOLD) {
            if(edit==SET_RC_LIMIT) StartRequest(CP_LIMIT_SET);
            else {message=HandsetParameters_Apply(&draft)?"APPLIED / UNSAVED":"INVALID";screen=4;}
        }
    } else if(screen==3) {if(ev&KEY_K1_HOLD) CalibrationConfirm();}
    else if(screen==4 && (ev&KEY_K1_HOLD)) {
        if(edit==SET_RC_LIMIT && !strcmp(message,"APPLIED / UNSAVED")) StartRequest(CP_LIMIT_SAVE);
        else if(!strcmp(message,"APPLIED / UNSAVED")) message=HandsetParameters_Save()?"HANDSET SAVED":"SAVE ERROR";
        else {screen=1;edit=0;message="CONTROL PAUSED";}
    } else if(screen==5 && (ev&KEY_K1_HOLD)) {
        HandsetParameters_Defaults(&p);
        message=HandsetParameters_Apply(&p)?"APPLIED / UNSAVED":"INVALID";
        screen=4;
    }
}
static uint8_t InputReady(void)
{
    return stick.valid && stick.raw_valid && stick.age_ms<=CP_ADC_AGE_MS;
}
static void Send(uint32_t now)
{
    CpFrame f;
    uint8_t type=CP_PAUSE,request;
    /* No downlink state, remote boot, hardware ACK, or calibration flag
     * participates in local driving. Only fresh real samples can clear pause.
     * An observed center must itself be queued as a zero DRIVE before motion. */
    if(screen || stop_active || Key_IsHeld()==3U || !InputReady()) RequireCenter();
    if(screen) state=screen==3?H_STICK_CAL:H_SETTINGS;
    else if(stop_active) state=stop_confirmed?H_STOPPED:H_STOP_PENDING;
    else if(!InputReady()) state=H_WAIT;
    else state=need_center?H_CENTER:H_DRIVE;
    if(NRF24L01_Busy() || now-last_tx<CP_CONTROL_PERIOD_MS) return;
    request=txn.type && now-txn.last_sent>=REQUEST_RETRY_MS;
    if(request) {
        type=txn.type;
        Cp_Init(&f,type,boot,txn.peer,txn.seq,0);
        if(type==CP_LIMIT_SET) {Cp_Put16(f.payload,txn.value);Cp_Put32(f.payload+2,txn.revision);}
        else if(type==CP_LIMIT_SAVE) Cp_Put32(f.payload,txn.revision);
        else if(type==CP_STOP) f.payload[0]=1;
    } else {
        if(state==H_DRIVE || (state==H_CENTER && stick.sequence!=center_fence &&
           !stick.throttle && !stick.steering)) type=CP_DRIVE;
        Cp_Init(&f,type,boot,0,++control_seq,0);
        if(type==CP_DRIVE) {
            f.flags=CP_FLAG_ADC_VALID;
            Cp_Put16(f.payload,(uint16_t)stick.throttle);
            Cp_Put16(f.payload+2,(uint16_t)stick.steering);
            Cp_Put16(f.payload+4,stick.age_ms);
        }
    }
    last_tx=now;Cp_Encode(NRF24L01_TxPacket,&f);
    if(NRF24L01_Send()) {
        tx_window_count++;
        if(request) txn.last_sent=now;
        if(type==CP_DRIVE) {need_center=0;state=H_DRIVE;}
    }
}
static void Modal(HandsetView *v)
{
    static const char * const names[]={"STICK CAL","DEAD ZONE","RESPONSE","RC LIMIT","STEER GAIN","LINK INFO","SAVE HANDSET","DEFAULTS"};
    static const char * const steps[]={"CONTROL PAUSED","RELEASE STICKS","THR FULL FWD","THR FULL REV","STR FULL LEFT","STR FULL RIGHT","CENTER / CHECK","CAL OK / APPLY?"};
    uint8_t i,start;
    v->modal=1;strcpy(v->footer,"K1 HOLD:OK BOTH:EXIT");
    if(screen==1) {
        strcpy(v->title,"SETTINGS");start=selection>3?selection-3:0;
        for(i=0;i<4 && start+i<SettingsCount();i++) snprintf(v->lines[i],22,"%c%s",start+i==selection?'>':' ',names[settings_items[start+i]]);
        snprintf(v->lines[4],22,"%s",message);
    } else if(screen==2) {
        strcpy(v->title,names[edit]);strcpy(v->lines[0],"DRAFT / NOT APPLIED");
        if(edit==SET_DEAD_ZONE) for(i=0;i<2;i++) snprintf(v->lines[1+i],22,"AXIS %u  %u.%u%%",i,draft.deadband[i]/10,draft.deadband[i]%10);
        else if(edit==SET_RESPONSE) strcpy(v->lines[2],draft.response?"SOFT":"LINEAR");
        else if(edit==SET_STEER_GAIN) snprintf(v->lines[2],22,"FULL LOCK  %u%%",(unsigned)draft.steer_gain_percent);
        else {
            snprintf(v->lines[2],22,"DRAFT %u.%u%%",draft_limit/10,draft_limit%10);
            if(CanWriteCar()) snprintf(v->lines[3],22,"ACTIVE %u.%u%%",car.limit/10,car.limit%10);
            else strcpy(v->lines[3],"NEED CAR STANDBY");
        }
        strcpy(v->lines[4],"K1:- K2:+  HOLD:APPLY");
    } else if(screen==3) {
        snprintf(v->title,22,"STICK CAL %u/8",cal_step+1);strcpy(v->lines[0],steps[cal_step]);
        if(stick.raw_valid) snprintf(v->lines[2],22,"ADC %4u %4u",stick.raw[0],stick.raw[1]);
        else strcpy(v->lines[2],"ADC ERROR");
        snprintf(v->lines[3],22,"%s",window.stable?"STABLE":"HOLD STILL 0.5S");
        snprintf(v->lines[4],22,"%s",message);
    } else {
        strcpy(v->title,screen==5?"DEFAULTS?":"RESULT");snprintf(v->lines[1],22,"%s",message);
        if(edit==SET_RC_LIMIT && CanWriteCar()) {
            snprintf(v->lines[2],22,"CAR LIM %u.%u%%",car.limit/10,car.limit%10);
            snprintf(v->lines[3],22,"CAR REV %lu",(unsigned long)car.revision);
        }
        if(!strcmp(message,"APPLIED / UNSAVED")) strcpy(v->footer,"K1 HOLD: SAVE");
    }
}
void Handset_Init(void)
{
    memset(&car,0,sizeof(car));memset(&txn,0,sizeof(txn));memset(&stick,0,sizeof(stick));
    memset(rxseq,0,sizeof(rxseq));memset(ack_window,0,sizeof(ack_window));
    HandsetParameters_Init();Rocker_Init();boot=BootSession_Next(0x484E4433UL);
    state=H_WAIT;page=detail=screen=selection=edit=cal_step=rxseen=0;lcd_row=8;
    previous_peer=control_seq=request_seq=rejected=last_rx=0;
    stop_active=stop_confirmed=stop_result=locked_seen=standby_seen=0;
    ack_count=ack_sum=ack_index=tx_window_count=0;tx_rate=0;message="CONTROL PAUSED";
    RequireCenter();WatchdogInit();
    last_tx=HAL_GetTick()-CP_CONTROL_PERIOD_MS;last_draw=HAL_GetTick()-100U;rate_tick=HAL_GetTick();
}
void Handset_Task(void)
{
    uint32_t now=HAL_GetTick();
    uint8_t r=NRF24L01_ServiceTx();
    HandsetView v;
    if(r) {
        if(ack_count==100) ack_sum-=ack_window[ack_index];else ack_count++;
        ack_window[ack_index]=(r==1);ack_sum+=ack_window[ack_index];ack_index=(ack_index+1U)%100U;
    }
    Rocker_Task();Rocker_Get(&stick);
    if(now-last_task>100U) RequireCenter();
    /* Keep alternating STOP and PAUSE until OnState confirms the car's latch.
     * A link outage can outlast an ordinary settings transaction. */
    if(txn.type && txn.type!=CP_STOP && now-txn.started>=REQUEST_TIMEOUT_MS) {
        message="UNKNOWN / CHECK CAR";screen=4;
        txn.type=0;
    }
    if(stop_result && now-stop_result_tick>CP_STATE_AGE_MS) stop_result=0;
    Receive(now);
    if(screen==3) WindowSample();
    Keys(Key_GetEvents());
    /* A flash operation in the settings menu may have consumed time. */
    now=HAL_GetTick();Send(now);
    if(now-rate_tick>=1000U) {
        tx_rate=(uint16_t)((uint32_t)tx_window_count*1000U/(now-rate_tick));
        tx_window_count=0;rate_tick=now;
    }
    /* Rendering and I2C page transfers must leave PTX completion and return
     * to the receive pipe ahead of OLED work in the foreground. */
    if(lcd_row==8 && now-last_draw>=100U && !NRF24L01_Busy()) {
        memset(&v,0,sizeof(v));v.page=page;v.state=state;v.ack_count=ack_count;
        v.ack_percent=ack_count?(uint8_t)((uint16_t)ack_sum*100U/ack_count):0;
        v.tx_rate=tx_rate;v.stick=stick;v.car=car;v.detail=detail;
        v.message=stop_active?(now-txn.started<REQUEST_TIMEOUT_MS?"STOP PENDING":"STOP UNCONFIRMED"):message;
        v.watchdog_ready=watchdog_ready;v.watchdog_feeds=watchdog_feeds;
        v.reset_flags=reset_flags;v.rejected=rejected;NRF24L01_GetStats(&v.radio);
        if(screen) Modal(&v);
        Dashboard_Draw(&v,now);last_draw=now;lcd_row=0;
    }
    if(lcd_row<8 && !NRF24L01_Busy()) {OLED_UpdateArea(0,lcd_row*8,128,8);lcd_row++;}
    /* Feed only after the foreground has serviced input and transport. The
     * watchdog is diagnostic here and does not grant control eligibility. */
    if(now-last_task<=100U && now-watchdog_tick>=100U) {
        IWDG->KR=0xAAAAU;watchdog_tick=now;watchdog_feeds++;
    }
    last_task=now;
}
