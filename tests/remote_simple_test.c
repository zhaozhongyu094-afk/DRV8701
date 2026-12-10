#define REMOTE_MENU_HARNESS_ONLY
#include "remote_menu_test.c"

static void one_way_driving(void)
{
    unsigned i;
    setup();assert(!config.cal_valid && !car.boot);
    input.throttle=125;run(1);assert(state==H_CENTER && sent[2]==CP_PAUSE);
    assert(!Cp_Get32(sent+8) && !Cp_Get32(sent+16) && !tx_count[CP_DRIVE]);
    input.throttle=0;run(19);assert(!tx_count[CP_DRIVE]);
    run(1);assert(sent[2]==CP_DRIVE && !Cp_Get16(sent+20) && state==H_DRIVE);
    assert(Cp_Get32(sent+12)==2 && sent[3]==CP_FLAG_ADC_VALID);
    input.throttle=527;input.steering=-640;input.age_ms=9;
    state_frame(CP_REMOTE,20,0);
    for(i=0;i<12;i++) run(20);
    run(11);assert(tick-car.received[0]==251 && state==H_DRIVE && !tx_count[CP_STOP]);
    run(9);assert(sent[2]==CP_DRIVE && Cp_Get16(sent+20)==527 && (int16_t)Cp_Get16(sent+22)==-640);
    assert(Cp_Get16(sent+24)==9 && tx_count[CP_DRIVE]==14);
    tx_outcome=2;
    for(i=0;i<300U*50U;i++) {
        run(20);
        assert(sent[2]==CP_DRIVE && Cp_Get16(sent+20)==527 && !Cp_Get32(sent+8));
    }
    assert(state==H_DRIVE && ack_count==100 && !ack_sum && !tx_count[CP_STOP]);
    assert(tx_rate==50 && watchdog_feeds && reset_flags==0x20000000UL && test_iwdg.KR==0xAAAAU);
    event=KEY_K1_HOLD;run(20);assert(sent[2]==CP_DRIVE && state==H_DRIVE);
    event=KEY_OVERFLOW;run(20);assert(!tx_count[CP_STOP] && state==H_DRIVE);
    event=KEY_K1_CLICK;run(20);assert(page==2);
    event=KEY_K1_HOLD;run(20);assert(detail && !tx_count[CP_STOP]);
    event=KEY_K2_CLICK;run(20);assert(page==0 && !detail);
}
static void valid_input_only(void)
{
    setup();input.raw_valid=input.valid=0;run(20);
    assert(sent[2]==CP_PAUSE && !sent[3] && !tx_count[CP_DRIVE] && state==H_WAIT);
    input.raw_valid=input.valid=1;input.throttle=1;run(20);assert(sent[2]==CP_PAUSE && state==H_CENTER);
    input.throttle=0;queue_fail=1;run(20);assert(need_center);
    queue_fail=0;input.throttle=1000;run(20);assert(sent[2]==CP_PAUSE);
    input.throttle=0;run(20);assert(sent[2]==CP_DRIVE && !need_center);
    input.throttle=600;input.age_ms=CP_ADC_AGE_MS+1;run(20);
    assert(state==H_WAIT && sent[2]==CP_PAUSE && !sent[3] && !tx_count[CP_STOP]);
    input.age_ms=0;run(20);assert(state==H_CENTER && sent[2]==CP_PAUSE);
    input.throttle=0;run(20);assert(state==H_DRIVE && sent[2]==CP_DRIVE);
    input.throttle=500;run(101);assert(state==H_CENTER && sent[2]==CP_PAUSE);
    input.throttle=0;watchdog_ready=0;run(20);assert(sent[2]==CP_DRIVE && !watchdog_ready);
    input.throttle=300;run(20);assert(sent[2]==CP_DRIVE && Cp_Get16(sent+20)==300 && !tx_count[CP_STOP]);
}
static void local_settings(void)
{
    unsigned i;uint16_t d0,d1;
    setup();run(20);input.throttle=480;held=3;run(20);
    assert(sent[2]==CP_PAUSE && need_center);
    event=KEY_CHORD;run(20);assert(state==H_SETTINGS && sent[2]==CP_PAUSE);
    held=0;
    if(APP_ENABLE_CALIBRATION_WIZARD) {event=KEY_K2_CLICK;run(20);}
    event=KEY_K1_HOLD;run(20);
    d0=config.deadband[0];d1=config.deadband[1];
    assert(screen==2 && edit==1);event=KEY_K2_CLICK;run(20);event=KEY_K1_HOLD;run(20);
    assert(config.deadband[0]==d0+10 && config.deadband[1]==d1+10 && !config.cal_valid);
    event=KEY_K1_HOLD;run(20);assert(saves==1);
    state_frame(CP_LOCKED,30,CP_STATUS_OUTPUT_ZERO);
    for(i=0;i<70;i++) {run(20);assert(state==H_SETTINGS && sent[2]==CP_PAUSE);}
    event=KEY_CHORD;run(20);assert(state==H_CENTER && sent[2]==CP_PAUSE);
    run(20);assert(state==H_CENTER && sent[2]==CP_PAUSE);
    input.throttle=0;run(20);assert(state==H_DRIVE && !tx_count[CP_STOP]);
}
static void center_fence_after_exit(void)
{
    setup();run(20);event=KEY_CHORD;run(20);assert(sent[2]==CP_PAUSE);
    event=KEY_CHORD;run(20);assert(sent[2]==CP_PAUSE && state==H_CENTER);
    /* A still-valid neutral captured in settings cannot re-enable a command.
     * The new centered sample must itself be sent successfully. */
    tick+=20;Handset_Task();assert(sent[2]==CP_PAUSE && state==H_CENTER);
    input.steering=150;run(20);assert(sent[2]==CP_PAUSE && state==H_CENTER);
    input.steering=0;queue_fail=1;run(20);assert(state==H_CENTER);
    queue_fail=0;input.throttle=155;run(20);assert(sent[2]==CP_PAUSE && state==H_CENTER);
    input.throttle=0;run(20);assert(sent[2]==CP_DRIVE && !Cp_Get32(sent+20));
    input.throttle=155;run(20);assert(sent[2]==CP_DRIVE && Cp_Get16(sent+20)==155);
}
int main(void)
{
    one_way_driving();valid_input_only();local_settings();center_fence_after_exit();
    puts("PASS direct control: 20 ms cadence, 251 ms and 5 min without STATE, no ACK, ADC recovery, real center, offline local editing and watchdog independence");
    return 0;
}
