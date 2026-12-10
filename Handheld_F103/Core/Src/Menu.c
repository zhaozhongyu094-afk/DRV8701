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
#define ARM_REQUEST_TIMEOUT_MS 3000U

static CarReadings car;
static uint32_t boot,txseq[22],rxseq[6];
static uint8_t rxseen,state,page,screen,selection,edit,cal_step,lcd_row;
static uint8_t ack_window[100],ack_index,ack_count,ack_sum,tx_window_count;
static uint16_t tx_rate,draft_limit;
static uint32_t last_tx,last_draw,rate_tick,active_session,armed_sample;
static uint8_t arm_requested,stop_confirmed,stop_result;
static uint8_t auto_arm_pending;
static uint8_t arm_expired;
static const char *arm_notice;
static uint32_t stop_started;
static const char *message="WAIT CAR";
static StickSample stick;
static StickConfig draft;
static struct {uint8_t type,attempts,result,done;uint32_t seq,started,last_sent;uint16_t value;uint32_t revision,session;} txn;
static uint8_t poll_group;
static uint8_t watchdog_ready;
static uint32_t last_task,watchdog_tick;
static void WatchdogInit(void)
{
    uint32_t start=HAL_GetTick();
    RCC->CSR|=RCC_CSR_LSION;
    while(!(RCC->CSR&RCC_CSR_LSIRDY) && HAL_GetTick()-start<10U) {}
    if(!(RCC->CSR&RCC_CSR_LSIRDY)) {watchdog_ready=0;last_task=watchdog_tick=HAL_GetTick();return;}
    start=HAL_GetTick();
    IWDG->KR=0x5555U;IWDG->PR=4U;IWDG->RLR=624U;
    while(IWDG->SR && HAL_GetTick()-start<10U) {}
    watchdog_ready=IWDG->SR==0U;
    if(watchdog_ready) {IWDG->KR=0xAAAAU;IWDG->KR=0xCCCCU;}
    last_task=watchdog_tick=HAL_GetTick();
}
static struct {uint32_t seq,started,sum[2];uint16_t min[2],max[2],count,mean[2];uint8_t stable;} window;

static uint8_t Fresh(uint8_t i,uint32_t age)
{return (car.seen&(1U<<i)) && HAL_GetTick()-car.received[i]<=age;}
static uint8_t Centered(void)
{return stick.valid && stick.raw_valid && stick.age_ms<=CP_ADC_AGE_MS && !stick.throttle && !stick.steering;}
static const char *InputProblem(void)
{
    if(!stick.raw_valid) return "ADC ERROR";
    if(!HandsetParameters_Validate(HandsetParameters_Get())) return "STICK CFG ERROR";
    return APP_REQUIRE_STICK_CALIBRATION?"CAL REQUIRED":"INPUT ERROR";
}
static const uint8_t settings_items[]={
#if APP_ENABLE_CALIBRATION_WIZARD
    0,
#endif
    1,2,3,4,5,6
};
static uint8_t SettingsCount(void)
{
#if APP_ENABLE_CALIBRATION_WIZARD && APP_REQUIRE_STICK_CALIBRATION
    if(!HandsetParameters_Get()->cal_valid) return 1;
#endif
    return (uint8_t)sizeof(settings_items);
}
static uint8_t SafeSettings(void)
{
    return Fresh(0,CP_STATE_AGE_MS) && car.mode==CP_STANDBY && !car.locks && !car.fault &&
      (car.status&CP_STATUS_OUTPUT_ZERO) && !active_session && !txn.type &&
      state!=H_STOP_PENDING;
}
static void StartRequest(uint8_t type,uint16_t value)
{
    /* A startup opportunity is consumed before any driving/stop transaction.
     * It is never restored by a rejection, unlock, reconnect or mode change. */
    if(type==CP_ARM || type==CP_STOP || type==CP_DISARM) auto_arm_pending=0;
    if(type==CP_ARM && !watchdog_ready) {message="WATCHDOG ERROR";return;}
    if(type!=CP_STOP && type!=CP_DISARM && txn.type) return;
    if(type==CP_ARM) {arm_expired=0;arm_notice=0;}
    else if(type==CP_STOP || type==CP_DISARM) arm_notice=0;
    memset(&txn,0,sizeof(txn));txn.type=type;txn.seq=++txseq[type];txn.started=HAL_GetTick();
    txn.last_sent=txn.started-REQUEST_RETRY_MS;txn.value=value;txn.revision=car.revision;txn.session=active_session?active_session:car.session;
    if(type==CP_STOP) {state=H_STOP_PENDING;stop_started=txn.started;stop_result=stop_confirmed=0;active_session=0;arm_requested=0;screen=0;message="STOP PENDING";}
    else if(type==CP_DISARM) {state=H_DISARM_PENDING;active_session=0;arm_requested=0;message="DISARM WAIT";}
    else if(type==CP_ARM) {arm_requested=1;state=H_ARM_WAIT;message="ARM WAIT";}
    else message="WAIT CAR";
}
static void RetireArmRequest(const char *notice)
{
    if(txn.type!=CP_ARM) return;
    txn.type=0;arm_requested=0;arm_expired=1;arm_notice=notice;
}
static void ExpireArmRequest(uint32_t now)
{
    if(txn.type!=CP_ARM || now-txn.started<ARM_REQUEST_TIMEOUT_MS) return;
    if(active_session) {StartRequest(CP_STOP,0);return;}
    /* No candidate session means this attempt has never sent DRIVE. The car
     * can only be stationary in ARM_WAIT and will expire its own candidate.
     * Do not turn a lost startup packet into a latched remote STOP. */
    RetireArmRequest("ARM TIMEOUT");
    state=Fresh(0,CP_STATE_AGE_MS) && car.mode==CP_STANDBY && !car.locks && !car.fault?H_STANDBY:H_WAIT;
    message=arm_notice;
}
static const char *ArmRejection(uint8_t result,uint16_t actual_limit)
{
    if(result==CP_DENIED_FAULT) return "CAR FAULT";
    if(result==CP_DENIED_CENTER) return "CHECK CENTER / ZERO";
    if(result==CP_DENIED_MODE) return "CAR STATE / LOCK";
    if(result==CP_DENIED_CONFIG) return actual_limit?"ARM CONFIG ERROR":"LIMIT ZERO";
    return "ARM REJECTED";
}
static void InvalidatePeer(void)
{
    if(car.boot) auto_arm_pending=0; /* first discovery is the only exception */
    arm_expired=0;arm_notice=0;
    active_session=0;arm_requested=0;car.seen=0;rxseen=0;memset(rxseq,0,sizeof(rxseq));
    screen=edit=cal_step=0;
    if(state==H_STOP_PENDING) StartRequest(CP_STOP,0);
    else {state=H_WAIT;memset(&txn,0,sizeof(txn));}
}
static void OnState(const CpFrame *f,uint32_t now)
{
    uint8_t old_mode=car.mode;uint32_t old_session=car.session;
    car.mode=f->payload[0];car.locks=Cp_Get16(f->payload+1);car.fault=f->payload[3];
    car.limit=Cp_Get16(f->payload+4);car.revision=Cp_Get32(f->payload+6);car.status=Cp_Get16(f->payload+10);
    car.session=f->session;car.received[0]=now;car.seen|=1;
    if(old_session!=car.session) car.seen&=1U; /* wheel/power snapshots belong to old authorization */
    if(state==H_STOP_PENDING) return;
    if(car.locks || car.fault || car.mode==CP_LOCKED) {
        RetireArmRequest(car.fault?"CAR FAULT":"CAR LOCKED");
        auto_arm_pending=0;state=H_LOCKED;active_session=0;arm_requested=0;screen=0;message=stop_confirmed?"STOP CONFIRMED":"CHECK CAR";return;
    }
    if(car.mode==CP_MAINT || car.mode==CP_CAL || car.mode==CP_BOOT) {
        RetireArmRequest(car.mode==CP_BOOT?"WAIT CAR":"CAR MAINT");
        if(car.mode!=CP_BOOT) auto_arm_pending=0;
        state=H_WAIT;active_session=0;arm_requested=0;screen=0;message="CAR MAINT";return;
    }
    if(car.mode==CP_STANDBY) {
        if(old_mode==CP_ARM_WAIT && old_session && state==H_ARM_WAIT && txn.type!=CP_ARM) {
            arm_expired=1;arm_notice="ARM EXPIRED";
        }
        active_session=0;
        if(txn.type!=CP_ARM) arm_requested=0;
        if(!screen && state!=H_DISARM_PENDING && txn.type!=CP_ARM) state=H_STANDBY;
        if(!txn.type && !screen) message=!watchdog_ready?"WATCHDOG ERROR":arm_notice?arm_notice:
          !stick.valid?InputProblem():!Centered()?"CENTER STICKS":"NOT ARMED";
        return;
    }
    if(car.mode==CP_ARM_WAIT && arm_expired && !arm_requested) {
        /* A delayed STATE from a retired radio request is not a new local
         * authorization. Only a new explicit request may clear this guard. */
        state=H_WAIT;active_session=0;message=arm_notice?arm_notice:"ARM EXPIRED";return;
    }
    if(car.mode==CP_ARM_WAIT && car.session && !screen && stick.valid && watchdog_ready && state!=H_DISARM_PENDING) {
        auto_arm_pending=0; /* a local car ARM also consumes the startup chance */
        /* Local car ARM is an explicit physical action too. An active old session
         * may never silently switch to a new one. */
        if(active_session && active_session!=car.session) {StartRequest(CP_STOP,0);return;}
        if(!active_session && (arm_requested || old_mode==CP_STANDBY || state==H_STANDBY)) {
            active_session=car.session;state=H_ARM_WAIT;message="CENTER STICKS";
            if(txn.type==CP_ARM) txn.type=0;
        }
        return;
    }
    if(car.mode==CP_REMOTE) {
        if(!active_session || active_session!=car.session || (state!=H_ARM_WAIT && state!=H_ARMED)) {StartRequest(CP_STOP,0);return;}
        if(state==H_ARM_WAIT) {
            if(!Centered()) {StartRequest(CP_STOP,0);message="CENTER / REARM";return;}
            state=H_ARMED;armed_sample=stick.sequence;message="ARMED";arm_requested=0;txn.type=0;
        }
    }
}
static void Receive(uint32_t now)
{
    uint8_t budget=3,i;CpFrame f;
    /* Retire before parsing so a reply at/after the deadline cannot revive it. */
    ExpireArmRequest(now);
    while(budget-- && NRF24L01_Receive()==1U) {
        if(!Cp_Decode(&f,NRF24L01_RxPacket,CP_SIZE) || f.receiver_boot!=boot || f.type<CP_HELLO_RSP) continue;
        if(f.type==CP_HELLO_RSP) {
            if((Cp_Get32(f.payload)&CP_CAPABILITIES)!=CP_CAPABILITIES || Cp_Get16(f.payload+4)!=CP_ABSOLUTE_LIMIT) {message="PROTO MISMATCH";continue;}
            if(car.boot!=f.sender_boot) {InvalidatePeer();car.boot=f.sender_boot;NRF24L01_FlushRx();}
        }
        if(!car.boot || car.boot!=f.sender_boot) continue;
        i=f.type-CP_HELLO_RSP;
        if((rxseen&(1U<<i)) && !Cp_SeqNewer(f.seq,rxseq[i])) continue;
        rxseen|=1U<<i;rxseq[i]=f.seq;
        if(f.type==CP_STATE) OnState(&f,now);
        else if(f.type==CP_WHEELS && f.session==car.session) {
            car.pwm[0]=(int16_t)Cp_Get16(f.payload);car.pwm[1]=(int16_t)Cp_Get16(f.payload+2);
            car.rpm[0]=(int32_t)Cp_Get32(f.payload+4);car.rpm[1]=(int32_t)Cp_Get32(f.payload+8);
            car.wheel_flags=f.flags;car.received[1]=now;car.seen|=2;
        } else if(f.type==CP_POWER && f.session==car.session) {
            car.mv=Cp_Get32(f.payload);car.ma=(int32_t)Cp_Get32(f.payload+4);car.source_age=Cp_Get16(f.payload+8);
            car.power_valid=(f.flags&1U) && car.source_age<=CP_POWER_AGE_MS;car.received[2]=now;car.seen|=4;
        } else if(f.type==CP_RESULT && txn.type==f.payload[0] && txn.seq==Cp_Get32(f.payload+2)) {
            txn.result=f.payload[1];txn.done=1;
            if(txn.type==CP_STOP) {stop_result=txn.result==CP_OK;}
            else if(txn.type==CP_DISARM) {if(txn.result!=CP_OK) {txn.type=0;StartRequest(CP_STOP,0);}}
            else if(txn.type==CP_ARM) {
                if(txn.result!=CP_PENDING && txn.result!=CP_OK) {
                    RetireArmRequest(ArmRejection(txn.result,Cp_Get16(f.payload+10)));
                    if(Fresh(0,CP_STATE_AGE_MS) && (car.locks || car.fault || car.mode==CP_LOCKED)) state=H_LOCKED;
                    else state=Fresh(0,CP_STATE_AGE_MS) && car.mode==CP_STANDBY?H_STANDBY:H_WAIT;
                    message=arm_notice;
                }
            } else {
                message=txn.result==CP_OK?(txn.type==CP_LIMIT_SAVE?"SAVED ON CAR":"APPLIED / UNSAVED"):
                  txn.result==CP_REV_CONFLICT?"CHANGED / RELOAD":txn.result==CP_SAVE_ERROR?"SAVE ERROR":"CAR REJECTED";
                if(txn.result==CP_OK) {car.revision=Cp_Get32(f.payload+6);car.limit=Cp_Get16(f.payload+10);}
                txn.type=0;screen=4;
            }
        }
    }
}
static void WindowReset(void)
{memset(&window,0,sizeof(window));window.min[0]=window.min[1]=4095;window.started=HAL_GetTick();}
static void WindowSample(void)
{
    uint8_t i;
    if(!stick.raw_valid) {WindowReset();return;}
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
    StickConfig p;uint8_t safe=SafeSettings();
    if(ev&(KEY_STOP|KEY_OVERFLOW)) {StartRequest(CP_STOP,0);return;}
    if(ev&KEY_CHORD) {
        if(!safe) return;
        auto_arm_pending=0;arm_notice=0;
        if(screen) {screen=0;state=H_STANDBY;edit=cal_step=0;message="NOT ARMED";}
        else {screen=1;selection=0;state=H_SETTINGS;message="SAFE SETTINGS";}
        return;
    }
    if(!screen) {
        if(ev&KEY_K1_CLICK) page=(page+2U)%3U;
        if(ev&KEY_K2_CLICK) page=(page+1U)%3U;
        if(ev&KEY_K1_HOLD) {
            auto_arm_pending=0;
            if(page) {message="USE DRIVE PAGE";return;}
            if(state==H_ARMED || state==H_ARM_WAIT) {StartRequest(CP_DISARM,0);return;}
            /* K1 is necessarily held here; only K2 must be released. */
            if(state==H_STANDBY && SafeSettings() && Centered() && !(Key_IsHeld()&2U)) StartRequest(CP_ARM,0);
            else message=stick.valid?"CHECK CAR / CENTER":InputProblem();
        }
        return;
    }
    if(!safe) return;
    if(screen==1) {
        uint8_t max=SettingsCount(),item;
        if(ev&KEY_K1_CLICK) selection=(selection+max-1U)%max;
        if(ev&KEY_K2_CLICK) selection=(selection+1U)%max;
        if(ev&KEY_K1_HOLD) {
            item=settings_items[selection];
            if(item==0) {draft=*HandsetParameters_Get();draft.cal_valid=0;screen=3;cal_step=0;state=H_STICK_CAL;WindowReset();}
            else if(item==1 || item==2 || item==3) {draft=*HandsetParameters_Get();draft_limit=car.limit;screen=2;edit=item;}
            else if(item==4) {screen=0;page=2;state=H_STANDBY;}
            else if(item==5) {message=HandsetParameters_Save()?"HANDSET SAVED":"SAVE ERROR";screen=4;}
            else {screen=5;message=APP_REQUIRE_STICK_CALIBRATION?"RESET CALIBRATION?":"RESET SETTINGS?";}
        }
    } else if(screen==2) {
        int16_t step=(ev&KEY_K2_CLICK)?1:(ev&KEY_K1_CLICK)?-1:0;
        if(edit==1) {int16_t d=(int16_t)draft.deadband[0]+step*10;if(d<0)d=0;if(d>150)d=150;draft.deadband[0]=draft.deadband[1]=(uint16_t)d;}
        else if(edit==2 && step) draft.response^=1U;
        else if(edit==3) {int16_t d=(int16_t)draft_limit+step*25;if(d<0)d=0;if(d>(int16_t)CP_ABSOLUTE_LIMIT)d=CP_ABSOLUTE_LIMIT;draft_limit=(uint16_t)d;}
        if(ev&KEY_K1_HOLD) {
            if(edit==3) {StartRequest(CP_LIMIT_SET,draft_limit);screen=4;}
            else {HandsetParameters_Apply(&draft);message="APPLIED / UNSAVED";screen=4;}
        }
    } else if(screen==3) {if(ev&KEY_K1_HOLD) CalibrationConfirm();}
    else if(screen==4 && (ev&KEY_K1_HOLD)) {
        if(edit==3 && !strcmp(message,"APPLIED / UNSAVED")) StartRequest(CP_LIMIT_SAVE,0);
        else if(!strcmp(message,"APPLIED / UNSAVED")) message=HandsetParameters_Save()?"HANDSET SAVED":"SAVE ERROR";
        else {screen=1;edit=0;}
    } else if(screen==5 && (ev&KEY_K1_HOLD)) {HandsetParameters_Defaults(&p);HandsetParameters_Apply(&p);message=APP_REQUIRE_STICK_CALIBRATION?"CAL REQUIRED / RAM":"PRESET / UNSAVED";screen=1;selection=0;}
}
static void AutoArm(void)
{
    /* Only the initial standby may make this request. Real ARM_WAIT, fresh
     * neutral frames and the car-issued session remain mandatory. */
    if(auto_arm_pending && state==H_STANDBY && !screen && !txn.type && !active_session &&
       car.boot && !car.session && car.limit && watchdog_ready && !Key_IsHeld() &&
       SafeSettings() && Centered()) StartRequest(CP_ARM,0);
}
static void Send(uint32_t now)
{
    CpFrame f;uint8_t type=0;uint32_t session=active_session;
    if(NRF24L01_Busy() || now-last_tx<25U) return;
    last_tx=now;
    if(!car.boot) {Cp_Init(&f,CP_HELLO,boot,0,++txseq[CP_HELLO],0);Cp_Put32(f.payload,CP_CAPABILITIES);}
    else {
        /* ARM retries are the same transaction, not new authorization attempts.
         * RESULT/PENDING alone is insufficient; a STATE must supply a session.
         * InvalidatePeer cancels the transaction before replacing car.boot. */
        if(txn.type && (txn.type==CP_ARM || !txn.done) && now-txn.last_sent>=REQUEST_RETRY_MS &&
           txn.attempts<(txn.type==CP_ARM?30U:10U)) type=txn.type;
        if(type) {
            Cp_Init(&f,type,boot,car.boot,txn.seq,type==CP_DISARM?txn.session:0);
            if(type==CP_LIMIT_SET) {Cp_Put16(f.payload,txn.value);Cp_Put32(f.payload+2,txn.revision);}
            if(type==CP_LIMIT_SAVE) Cp_Put32(f.payload,txn.revision);
            if(type==CP_STOP) f.payload[0]=1;
        } else if((state==H_ARMED || (state==H_ARM_WAIT && session)) && !screen && stick.valid && watchdog_ready && Fresh(0,CP_STATE_AGE_MS)) {
            Cp_Init(&f,CP_DRIVE,boot,car.boot,++txseq[CP_DRIVE],session);f.flags=CP_FLAG_ADC_VALID;
            Cp_Put16(f.payload,(uint16_t)((state==H_ARMED && stick.sequence==armed_sample)?0:stick.throttle));
            Cp_Put16(f.payload+2,(uint16_t)((state==H_ARMED && stick.sequence==armed_sample)?0:stick.steering));Cp_Put16(f.payload+4,stick.age_ms);
        } else {
            /* Re-discover rebooted car periodically; HELLO never renews driving. */
            if((poll_group++&7U)==7U) {Cp_Init(&f,CP_HELLO,boot,0,++txseq[CP_HELLO],0);Cp_Put32(f.payload,CP_CAPABILITIES);}
            else {Cp_Init(&f,CP_POLL,boot,car.boot,++txseq[CP_POLL],0);f.payload[0]=txn.type==CP_ARM?0:(poll_group&1U)?0:((poll_group&2U)?1:2);}
        }
    }
    Cp_Encode(NRF24L01_TxPacket,&f);
    if(NRF24L01_Send()) {
        tx_window_count++;
        if(type) {txn.last_sent=now;txn.attempts++;}
    }
}
static void Modal(HandsetView *v)
{
    static const char * const names[]={"STICK CAL","DEAD ZONE","RESPONSE","RC LIMIT","LINK INFO","SAVE HANDSET","DEFAULTS"};
    static const char * const steps[]={"CAR STOP?","RELEASE STICKS","THR FULL FWD","THR FULL REV","STR FULL LEFT","STR FULL RIGHT","CENTER / CHECK","CAL OK / APPLY?"};
    uint8_t i,start;v->modal=1;strcpy(v->footer,"K1 HOLD:OK BOTH:BACK");
    if(screen==1) {
        strcpy(v->title,"SETTINGS");start=selection>3?selection-3:0;
        for(i=0;i<4 && start+i<SettingsCount();i++) snprintf(v->lines[i],22,"%c%s",start+i==selection?'>':' ',names[settings_items[start+i]]);
        snprintf(v->lines[4],22,"%s",message);
    } else if(screen==2) {
        strcpy(v->title,names[edit]);strcpy(v->lines[0],"DRAFT / NOT APPLIED");
        if(edit==1) snprintf(v->lines[2],22,"DEAD ZONE %u%%",draft.deadband[0]/10);
        else if(edit==2) strcpy(v->lines[2],draft.response?"SOFT":"LINEAR");
        else {snprintf(v->lines[2],22,"DRAFT %u.%u%%",draft_limit/10,draft_limit%10);snprintf(v->lines[3],22,"ACTIVE %u.%u%%",car.limit/10,car.limit%10);}
        strcpy(v->lines[4],"K1:- K2:+  HOLD:APPLY");
    } else if(screen==3) {
        snprintf(v->title,22,"STICK CAL %u/8",cal_step+1);strcpy(v->lines[0],steps[cal_step]);
        snprintf(v->lines[2],22,"ADC %4u %4u",stick.raw[0],stick.raw[1]);
        snprintf(v->lines[3],22,"%s",window.stable?"STABLE":"HOLD STILL 0.5S");
        snprintf(v->lines[4],22,"%s",message);
    } else {
        strcpy(v->title,screen==5?"DEFAULTS?":"RESULT");snprintf(v->lines[1],22,"%s",message);
        if(screen!=5) {snprintf(v->lines[2],22,"CAR LIM %u.%u%%",car.limit/10,car.limit%10);snprintf(v->lines[3],22,"CAR REV %lu",(unsigned long)car.revision);}
        if(!strcmp(message,"APPLIED / UNSAVED")) strcpy(v->footer,"K1 HOLD: SAVE");
    }
}
void Handset_Init(void)
{
    memset(&car,0,sizeof(car));memset(&txn,0,sizeof(txn));memset(rxseq,0,sizeof(rxseq));memset(txseq,0,sizeof(txseq));
    HandsetParameters_Init();Rocker_Init();boot=BootSession_Next(0x484E4432UL);
    state=H_WAIT;page=screen=selection=edit=cal_step=rxseen=0;active_session=0;lcd_row=8;
    arm_requested=stop_confirmed=stop_result=0;auto_arm_pending=APP_AUTO_ARM_ON_POWERUP;
    arm_expired=0;arm_notice=0;
    last_tx=HAL_GetTick()-25U;last_draw=HAL_GetTick()-100U;rate_tick=HAL_GetTick();
    NRF24L01_FlushRx();NRF24L01_FlushTx();
    WatchdogInit();
}
void Handset_Task(void)
{
    uint32_t now=HAL_GetTick();uint8_t r,ev;HandsetView v;
    r=NRF24L01_ServiceTx();
    if(r) {if(ack_count==100) ack_sum-=ack_window[ack_index];else ack_count++;ack_window[ack_index]=(r==1);ack_sum+=ack_window[ack_index];ack_index=(ack_index+1U)%100U;}
    Rocker_Task();Rocker_Get(&stick);Receive(now);
    if(now-last_task>100U && (state==H_ARMED || (state==H_ARM_WAIT && active_session))) StartRequest(CP_STOP,0);
    if((state==H_ARMED || (state==H_ARM_WAIT && active_session)) && (!stick.valid || !Fresh(0,CP_STATE_AGE_MS))) StartRequest(CP_STOP,0);
    if(state==H_STOP_PENDING) {
        if(stop_result && Fresh(0,CP_STATE_AGE_MS) && Fresh(1,CP_WHEELS_AGE_MS) &&
           (int32_t)(car.received[0]-stop_started)>=0 && (int32_t)(car.received[1]-stop_started)>=0 &&
           car.mode==CP_LOCKED && (car.status&CP_STATUS_OUTPUT_ZERO) && !car.pwm[0] && !car.pwm[1]) {
            stop_confirmed=1;state=H_LOCKED;txn.type=0;message="STOP CONFIRMED";
        } else if(now-stop_started>=1000U) message="STOP UNCONFIRMED";
    } else if(state==H_DISARM_PENDING && txn.done && txn.result==CP_OK && Fresh(0,CP_STATE_AGE_MS) && car.mode==CP_STANDBY && (car.status&CP_STATUS_OUTPUT_ZERO)) {
        state=H_STANDBY;txn.type=0;message="DISARMED";
    } else if(txn.type && txn.type!=CP_ARM && now-txn.started>=REQUEST_TIMEOUT_MS) {
        if(txn.type==CP_DISARM) {txn.type=0;StartRequest(CP_STOP,0);}
        else {txn.type=0;message="UNKNOWN / CHECK CAR";screen=4;}
    }
    if(screen && (!Fresh(0,CP_STATE_AGE_MS) || car.mode!=CP_STANDBY || car.locks || car.fault || !(car.status&CP_STATUS_OUTPUT_ZERO))) {
        screen=0;active_session=0;state=H_WAIT;message="SETTINGS CANCELLED";
    }
    if(!Fresh(0,CP_STATE_AGE_MS) && state!=H_STOP_PENDING && state!=H_DISARM_PENDING) {
        /* An unused initial opportunity survives a brief discovery gap.
         * Any ARM/STOP/DISARM attempt already consumed it; never restore it. */
        state=H_WAIT;active_session=0;message=arm_notice?arm_notice:"STATE STALE";
    }
    if(!watchdog_ready && state!=H_STOP_PENDING) {auto_arm_pending=0;state=H_LOCKED;active_session=0;message="WATCHDOG ERROR";}
    Key_SetChordAllowed(SafeSettings());ev=Key_GetEvents();Keys(ev);
    if(screen==3) WindowSample();
    AutoArm(); /* keys, especially STOP, are processed first */
    Send(now);
    if(now-rate_tick>=1000U) {tx_rate=(uint16_t)((uint32_t)tx_window_count*1000U/(now-rate_tick));tx_window_count=0;rate_tick=now;}
    if(lcd_row==8 && now-last_draw>=100U) {
        memset(&v,0,sizeof(v));v.page=page;v.state=state;v.ack_count=ack_count;v.ack_percent=ack_count?(uint8_t)((uint16_t)ack_sum*100U/ack_count):0;
        v.tx_rate=tx_rate;v.message=message;v.stick=stick;v.car=car;
        if(screen) Modal(&v);
        Dashboard_Draw(&v,now);last_draw=now;lcd_row=0;
    }
    if(lcd_row<8 && !NRF24L01_Busy()) {OLED_UpdateArea(0,lcd_row*8,128,8);lcd_row++;}
    /* Feed only after input validity, state expiry, keys, transaction and radio
     * service all progressed. A blocked foreground cannot feed from SysTick. */
    if(watchdog_ready && now-last_task<=100U && now-watchdog_tick>=100U) {
        IWDG->KR=0xAAAAU;watchdog_tick=now;
    }
    last_task=now;
}
