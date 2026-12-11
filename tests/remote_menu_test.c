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
static uint8_t tx_outcome=1,queue_fail,saves;
static uint8_t async_radio,hold_tx_complete;
static uint16_t draw_count,oled_rows;
static uint16_t tx_count[22];
static StickConfig config;
static StickSample input;
uint8_t NRF24L01_TxPacket[32],NRF24L01_RxPacket[32];
uint32_t HAL_GetTick(void) {return tick;}
uint32_t __get_PRIMASK(void) {return 0;}
void __disable_irq(void) {}
void __enable_irq(void) {}
void HandsetParameters_Init(void) {HandsetParameters_Defaults(&config);}
const StickConfig *HandsetParameters_Get(void) {return &config;}
uint8_t HandsetParameters_Apply(const StickConfig *p) {if(!HandsetParameters_Validate(p)) return 0;config=*p;return 1;}
uint8_t HandsetParameters_Save(void) {saves++;return 1;}
uint8_t HandsetParameters_Dirty(void) {return 0;}
void Rocker_Init(void) {memset(&input,0,sizeof(input));input.raw[0]=input.raw[1]=2048;input.valid=input.raw_valid=1;input.sequence=1;}
void Rocker_Task(void) {}
void Rocker_Get(StickSample *p) {*p=input;}
uint8_t NRF24L01_ServiceTx(void) {if(got_tx && !hold_tx_complete) {got_tx=0;return tx_outcome;}return 0;}
uint8_t NRF24L01_Busy(void) {return async_radio && got_tx;}
uint8_t NRF24L01_Send(void) {if(queue_fail) return 0;memcpy(sent,NRF24L01_TxPacket,32);if(sent[2]<22)tx_count[sent[2]]++;got_tx=1;return 1;}
void NRF24L01_FlushRx(void) {in_head=in_tail=0;}
void NRF24L01_FlushTx(void) {}
uint8_t NRF24L01_Receive(void) {if(in_tail==in_head) return 0;memcpy(NRF24L01_RxPacket,incoming[in_tail++%8],32);return 1;}
uint8_t Key_GetEvents(void) {uint8_t e=event;event=0;return e;}
uint8_t Key_IsHeld(void) {return held;}
void NRF24L01_GetStats(HandsetRadioStats *s) {s->ready=!queue_fail;}
void OLED_UpdateArea(int16_t x,int16_t y,uint8_t w,uint8_t h) {(void)x;(void)y;(void)w;(void)h;oled_rows++;}
void Dashboard_Draw(const HandsetView *v,uint32_t now)
{uint8_t i;(void)now;draw_count++;if(v->modal) {assert(strlen(v->title)<=21);assert(strlen(v->footer)<=21);for(i=0;i<5;i++)assert(strlen(v->lines[i])<=21);}}
static void inject(CpFrame *f)
{Cp_Encode(incoming[in_head++%8],f);Receive(tick);}
static void incoming_frame(CpFrame *f)
{f->seq=++reply_seq[f->type-CP_STATE];inject(f);}
static void snapshot(uint8_t mode,uint32_t control_age,uint16_t status,uint32_t revision,uint16_t limit)
{
    CpFrame f;Cp_Init(&f,CP_STATE,car.boot?car.boot:2002,1001,1,control_age);
    f.payload[0]=mode;Cp_Put16(f.payload+1,mode==CP_LOCKED?2:0);Cp_Put16(f.payload+4,limit);
    Cp_Put32(f.payload+6,revision);Cp_Put16(f.payload+10,status);incoming_frame(&f);
}
static void state_frame(uint8_t mode,uint32_t control_age,uint16_t status)
{snapshot(mode,control_age,status,1,300);}
static void run(uint32_t ms) {tick+=ms;input.sequence++;Handset_Task();}
static void setup(void)
{
    tick=100;memset(reply_seq,0,sizeof(reply_seq));memset(tx_count,0,sizeof(tx_count));
    tx_outcome=1;event=held=in_head=in_tail=got_tx=queue_fail=saves=0;
    memset(&test_iwdg,0,sizeof(test_iwdg));test_rcc.CSR=0x20000002U;Handset_Init();Rocker_Get(&stick);
    async_radio=hold_tx_complete=0;draw_count=oled_rows=0;
}
#ifndef REMOTE_MENU_HARNESS_ONLY
static void key(uint8_t e) {event=e;run(20);}
static void result(uint8_t type,uint32_t sequence,uint8_t code)
{
    CpFrame f;Cp_Init(&f,CP_RESULT,car.boot?car.boot:2002,1001,1,0);
    f.payload[0]=type;f.payload[1]=code;Cp_Put32(f.payload+2,sequence);
    Cp_Put32(f.payload+6,2);Cp_Put16(f.payload+10,325);incoming_frame(&f);
}
static void radio_before_drawing(void)
{
    uint16_t i;
    setup();async_radio=hold_tx_complete=1;
    /* Sending starts PTX immediately. Rendering must not delay the next
     * ServiceTx call that restores the reply address and receive mode. */
    run(1);assert(NRF24L01_Busy() && !draw_count && !oled_rows && lcd_row==8);
    run(1);assert(NRF24L01_Busy() && !draw_count && !oled_rows);
    hold_tx_complete=0;run(1);
    assert(!NRF24L01_Busy() && draw_count==1 && oled_rows==1 && lcd_row==1);
    for(i=0;i<7;i++) run(1);
    assert(draw_count==1 && oled_rows==8 && lcd_row==8);
    /* STOP processing and queuing retain priority even when another entire
     * frame is due. Once TX completes (including failure), drawing resumes. */
    last_draw=tick-100U;last_tx=tick-25U;event=KEY_STOP;hold_tx_complete=1;
    run(1);assert(state==H_STOP_PENDING && sent[2]==CP_STOP && NRF24L01_Busy());
    assert(draw_count==1 && oled_rows==8);
    hold_tx_complete=0;tx_outcome=2;run(1);
    assert(!NRF24L01_Busy() && draw_count==2 && oled_rows==9);
}
static void explicit_stop(void)
{
    unsigned i;
    uint32_t id;
    setup();run(20);assert(sent[2]==CP_DRIVE);
    key(KEY_STOP);id=txn.seq;
    assert(sent[2]==CP_STOP && !Cp_Get32(sent+8) && sent[20]==1);
    for(i=0;i<4;i++) {run(20);assert(sent[2]==CP_PAUSE);}
    run(20);assert(sent[2]==CP_STOP && Cp_Get32(sent+12)==id);
    result(CP_STOP,id,CP_OK);run(20);
    assert(state==H_STOP_PENDING && ack_count && !stop_confirmed);
    state_frame(CP_LOCKED,UINT32_MAX,0);run(20);assert(!stop_confirmed);
    state_frame(CP_LOCKED,UINT32_MAX,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(stop_confirmed && state==H_STOPPED && sent[2]==CP_PAUSE && !txn.type);
    state_frame(CP_STANDBY,UINT32_MAX,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(state==H_STOPPED && sent[2]==CP_PAUSE);
    input.throttle=200;state_frame(CP_STANDBY,UINT32_MAX,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(!stop_confirmed && state==H_CENTER && sent[2]==CP_PAUSE);
    input.throttle=0;run(20);assert(state==H_DRIVE && sent[2]==CP_DRIVE);
    /* No reply means unconfirmed, never claim actual output zero. */
    setup();key(KEY_STOP);
    for(i=0;i<65;i++) run(20);
    assert(state==H_STOP_PENDING && !stop_confirmed && txn.type==CP_STOP && tx_count[CP_STOP]>10);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(20);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(stop_active && txn.type==CP_STOP && !tx_count[CP_DRIVE]);
    state_frame(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO);run(20);assert(!stop_confirmed);
    state_frame(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO);run(20);assert(stop_confirmed && state==H_STOPPED);
}
#if APP_ENABLE_CALIBRATION_WIZARD
static void stable(uint16_t a,uint16_t b)
{
    unsigned i;input.raw[0]=a;input.raw[1]=b;
    for(i=0;i<55;i++) {run(10);assert(sent[2]==CP_PAUSE);}
    assert(window.stable);key(KEY_K1_HOLD);
}
#endif
static void offline_first_setting(void)
{
    HandsetView v={0};
    setup();input.throttle=150;
    key(KEY_CHORD);assert(state==H_SETTINGS && sent[2]==CP_PAUSE && !car.boot);
    Modal(&v);
#if APP_ENABLE_CALIBRATION_WIZARD
    assert(SettingsCount()==8 && !strcmp(v.lines[0],">STICK CAL"));
    key(KEY_K1_HOLD);assert(screen==3 && state==H_STICK_CAL && !config.cal_valid);
    key(KEY_K1_HOLD);assert(cal_step==1);
    input.raw_valid=input.valid=0;key(KEY_K1_HOLD);assert(cal_step==1 && !window.stable);
    input.raw_valid=input.valid=1;
    stable(2030,2070);assert(cal_step==2);
    stable(2030,2070);assert(cal_step==2); /* insufficient movement */
    stable(2030,3900);stable(2030,100);stable(120,2070);stable(3800,2070);
    stable(2030,2070);assert(cal_step==7 && !config.cal_valid);
    key(KEY_K1_HOLD);assert(config.cal_valid && config.center[0]==2030 && config.max[1]==3900);
#else
    {
        unsigned i;
        uint16_t initial=config.deadband[0];
        assert(SettingsCount()==7 && !strcmp(v.lines[0],">DEAD ZONE"));
        for(i=0;i<SettingsCount();i++) {
            assert(settings_items[selection]==i+1U);
            key(KEY_K2_CLICK);
        }
        assert(!selection);
        key(KEY_K1_HOLD);assert(screen==2 && edit==1 && state==H_SETTINGS);
        key(KEY_K2_CLICK);key(KEY_K1_HOLD);
        assert(config.deadband[0]==initial+10U && !config.cal_valid);
    }
#endif
    key(KEY_K1_HOLD);assert(saves==1 && !car.boot && !tx_count[CP_STOP]);
    key(KEY_CHORD);assert(state==H_CENTER && sent[2]==CP_PAUSE);
    input.throttle=0;run(20);assert(state==H_DRIVE);
}
static void select_limit(void)
{
    HandsetView v={0};
    uint8_t i,position=APP_ENABLE_CALIBRATION_WIZARD?3U:2U;
    setup();key(KEY_CHORD);
    for(i=0;i<position;i++) key(KEY_K2_CLICK);
    Modal(&v);
    assert(selection==position && !strcmp(v.lines[position],">RC LIMIT"));
}
static void offline_steering_gain(void)
{
    HandsetView v={0};unsigned i;
    setup();key(KEY_CHORD);
    for(i=0;i<3U+APP_ENABLE_CALIBRATION_WIZARD;i++) key(KEY_K2_CLICK);
    key(KEY_K1_HOLD);Modal(&v);
    assert(!strcmp(v.title,"STEER GAIN") && !strcmp(v.lines[2],"FULL LOCK  60%"));
    for(i=0;i<20;i++) key(KEY_K1_CLICK);
    assert(draft.steer_gain_percent==20 && config.steer_gain_percent==60);
    key(KEY_CHORD);assert(config.steer_gain_percent==60 && !saves);
    key(KEY_CHORD);
    for(i=0;i<3U+APP_ENABLE_CALIBRATION_WIZARD;i++) key(KEY_K2_CLICK);
    key(KEY_K1_HOLD);
    for(i=0;i<20;i++) key(KEY_K2_CLICK);
    assert(draft.steer_gain_percent==100 && sent[2]==CP_PAUSE);
    key(KEY_K1_HOLD);assert(config.steer_gain_percent==100 && !saves);
    key(KEY_K1_HOLD);assert(saves==1 && !tx_count[CP_LIMIT_SET] && !tx_count[CP_LIMIT_SAVE]);
}
static void config_transactions(void)
{
    uint32_t id;
    select_limit();
    key(KEY_K1_HOLD);assert(screen==1 && !txn.type && !tx_count[CP_LIMIT_SET]);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);
    key(KEY_K1_HOLD);key(KEY_K2_CLICK);key(KEY_K1_HOLD);
    assert(sent[2]==CP_LIMIT_SET && Cp_Get32(sent+8)==2002 && Cp_Get16(sent+20)==325);
    id=txn.seq;result(CP_LIMIT_SET,id+1,CP_OK);assert(txn.type && car.limit==300);
    result(CP_LIMIT_SET,id,CP_OK);assert(!txn.type && car.revision==2 && car.limit==325);
    key(KEY_K1_HOLD);assert(sent[2]==CP_LIMIT_SAVE && Cp_Get32(sent+20)==2);
    result(CP_LIMIT_SAVE,txn.seq,CP_OK);assert(!txn.type && !strcmp(message,"SAVED ON CAR"));
    key(KEY_K1_HOLD);key(KEY_K1_HOLD);assert(screen==2);
    snapshot(CP_STANDBY,1,CP_STATUS_OUTPUT_ZERO,3,275);
    key(KEY_K1_HOLD);assert(!txn.type && !strcmp(message,"CHANGED / RELOAD"));
    key(KEY_K1_HOLD);key(KEY_K1_HOLD);key(KEY_K1_HOLD);assert(txn.type);
    key(KEY_STOP);assert(txn.type==CP_STOP && !screen && state==H_STOP_PENDING);
}
static void start_limit(void)
{
    select_limit();
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);
    key(KEY_K1_HOLD);key(KEY_K2_CLICK);key(KEY_K1_HOLD);
    assert(txn.type==CP_LIMIT_SET && txn.value==325 && txn.revision==1);
}
static void late_state(void)
{
    uint32_t received;
    start_limit();received=car.received[0];
    result(CP_LIMIT_SET,txn.seq,CP_OK);
    /* A pre-apply STATE may have a newer STATE sequence. The RESULT
     * confirming revision 2 is independently sequenced. */
    run(20);state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);
    assert(car.revision==2 && car.limit==325 && car.received[0]==received);
    key(KEY_K1_HOLD);assert(txn.type==CP_LIMIT_SAVE && Cp_Get32(sent+20)==2);
}
static void late_result(void)
{
    start_limit();
    snapshot(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO,3,275);
    result(CP_LIMIT_SET,txn.seq,CP_OK);
    assert(!txn.type && car.revision==3 && car.limit==275);
    assert(!strcmp(message,"CHANGED / RELOAD"));
    key(KEY_K1_HOLD);assert(!txn.type && !tx_count[CP_LIMIT_SAVE]);
}
static void late_save_result(void)
{
    start_limit();result(CP_LIMIT_SET,txn.seq,CP_OK);key(KEY_K1_HOLD);
    assert(txn.type==CP_LIMIT_SAVE);
    snapshot(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO,3,275);
    result(CP_LIMIT_SAVE,txn.seq,CP_OK);
    assert(!txn.type && car.revision==3 && car.limit==275 && !strcmp(message,"CHANGED / RELOAD"));
    /* The next valid revision skips zero on wrap, just like Parameters. */
    setup();snapshot(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO,UINT32_MAX,225);
    snapshot(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO,1,325);
    snapshot(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO,UINT32_MAX,225);
    assert(car.revision==1 && car.limit==325);
}
static void mismatched_success(void)
{
    CpFrame f;
    start_limit();Cp_Init(&f,CP_RESULT,car.boot,boot,1,0);
    f.payload[0]=CP_LIMIT_SET;f.payload[1]=CP_OK;Cp_Put32(f.payload+2,txn.seq);
    Cp_Put32(f.payload+6,2);Cp_Put16(f.payload+10,275);incoming_frame(&f);
    assert(car.limit!=275 && strcmp(message,"APPLIED / UNSAVED"));
    key(KEY_K1_HOLD);assert(!tx_count[CP_LIMIT_SAVE]);
}
static void unrelated_result(void)
{
    CpFrame f;
    start_limit();Cp_Init(&f,CP_RESULT,car.boot,boot,70,0);
    f.payload[0]=CP_LIMIT_SET;f.payload[1]=CP_OK;Cp_Put32(f.payload+2,txn.seq+8);
    Cp_Put32(f.payload+6,2);Cp_Put16(f.payload+10,325);inject(&f);
    result(CP_LIMIT_SET,txn.seq,CP_OK);
    assert(!txn.type && car.limit==325 && car.revision==2);
}
static void expired_stop_result(void)
{
    unsigned i;
    setup();key(KEY_STOP);result(CP_STOP,txn.seq,CP_OK);
    for(i=0;i<51;i++) {
        run(20);
        if(i==35) state_frame(CP_REMOTE,5,0);
    }
    assert(txn.type==CP_STOP && stop_active);
    state_frame(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(!stop_confirmed && state==H_STOP_PENDING);
}
static void interrupted_stop_release(void)
{
    unsigned i;
    setup();key(KEY_STOP);result(CP_STOP,txn.seq,CP_OK);
    state_frame(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(stop_confirmed && !txn.type);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);
    for(i=0;i<13;i++) run(20);
    /* Two observations separated by an expired STATE are not consecutive. */
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(stop_active && sent[2]==CP_PAUSE);
    input.throttle=300;state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(!stop_active && sent[2]==CP_PAUSE);
    input.throttle=0;run(20);assert(sent[2]==CP_DRIVE);
}
static void interrupted_stop_confirmation(void)
{
    unsigned i;
    setup();key(KEY_STOP);state_frame(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO);
    for(i=0;i<13;i++) run(20);
    state_frame(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(!stop_confirmed && state==H_STOP_PENDING);
    state_frame(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO);run(20);
    assert(stop_confirmed && state==H_STOPPED);
}
static void expired_draft(void)
{
    unsigned i;
    start_limit();result(CP_LIMIT_SET,txn.seq,CP_OK);
    for(i=0;i<55;i++) run(20);
    /* A repeated cold boot tag and revision do not identify the old draft. */
    snapshot(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO,2,275);
    key(KEY_K1_HOLD);assert(!tx_count[CP_LIMIT_SAVE]);
}
static void same_tag_restart(void)
{
    unsigned i;CpFrame f;
    start_limit();result(CP_LIMIT_SET,txn.seq,CP_OK);key(KEY_CHORD);
    key(KEY_STOP);result(CP_STOP,txn.seq,CP_OK);
    snapshot(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO,2,325);run(20);
    assert(stop_confirmed && state==H_STOPPED);
    /* A cold reset can repeat the boot tag with the last saved revision.
     * A still-live wheel stream cannot pin the pre-reset revision forever. */
    memset(reply_seq,0,sizeof(reply_seq));
    input.throttle=525;
    for(i=0;i<64;i++) {
        Cp_Init(&f,CP_WHEELS,car.boot,boot,0,0);incoming_frame(&f);
        state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(20);
        assert(sent[2]==CP_PAUSE);
    }
    assert(car.revision==1 && car.limit==300 && !stop_active && state==H_CENTER);
    input.throttle=0;run(20);assert(sent[2]==CP_DRIVE && !Cp_Get32(sent+20));
}
static void independent_telemetry(void)
{
    uint8_t rail;CpFrame f;
    setup();run(20);input.throttle=400;
    for(rail=0;rail<3;rail++) {
        Cp_Init(&f,CP_POWER,2002,1001,0,0);f.flags=rail!=1;f.payload[10]=rail;
        Cp_Put32(f.payload,5000+rail);Cp_Put32(f.payload+4,(uint32_t)-200);
        Cp_Put16(f.payload+8,12);incoming_frame(&f);run(20);
    }
    assert(car.seen==28 && car.power_valid==5 && car.mv[2]==5002 && car.ma[1]==-200);
    assert(car.received[2]==120 && car.received[4]==160 && sent[2]==CP_DRIVE);
    Cp_Init(&f,CP_WHEELS,2002,1001,0,0);f.flags=3;Cp_Put16(f.payload,250);
    Cp_Put32(f.payload+4,(uint32_t)-345);incoming_frame(&f);
    assert(car.wheel_flags==3 && car.pwm[0]==250 && car.rpm[0]==-345 && car.seen==30);
    Cp_Init(&f,CP_STATE,2002,1001,100,15);f.payload[0]=CP_REMOTE;inject(&f);
    assert(car.control_age==15 && car.mode==CP_REMOTE);
    f.payload[0]=CP_LOCKED;inject(&f);assert(car.mode==CP_REMOTE && rejected==1);
    f.receiver_boot=999;f.seq++;inject(&f);assert(rejected==2 && car.mode==CP_REMOTE);
    f.receiver_boot=1001;f.sender_boot=3003;f.seq=1;inject(&f);
    assert(car.boot==3003 && car.seen==1 && car.mode==CP_LOCKED);
    f.sender_boot=2002;inject(&f);assert(rejected==3 && car.boot==3003);
    for(rail=0;rail<51;rail++) run(20);
    inject(&f);assert(car.boot==2002 && car.mode==CP_LOCKED);
    f.seq=99;inject(&f);f.seq=1;f.payload[0]=CP_STANDBY;
    for(rail=0;rail<51;rail++) run(20);
    inject(&f);assert(car.mode==CP_STANDBY && rxseq[0]==1);
    assert(!tx_count[CP_STOP] && sent[2]==CP_DRIVE && Cp_Get16(sent+20)==400);
}
int main(void)
{
    radio_before_drawing();explicit_stop();offline_first_setting();offline_steering_gain();config_transactions();independent_telemetry();
    late_state();late_result();late_save_result();mismatched_success();expired_draft();
    unrelated_result();expired_stop_result();interrupted_stop_confirmation();interrupted_stop_release();same_tag_restart();
    puts(APP_ENABLE_CALIBRATION_WIZARD?"PASS optional wizard: offline calibration and fourth-row RC limit":
         "PASS hidden wizard: offline dead zone, all seven settings and third-row RC limit");
    puts("PASS remote menu: revision ordering and wrap, explicit STOP evidence, same-tag restart windows, independent telemetry and OLED scheduling");
    return 0;
}
#endif
