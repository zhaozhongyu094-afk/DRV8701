/* Reuse the radio/HAL fixtures; execute the real Menu.c in the simple profile. */
#define REMOTE_MENU_HARNESS_ONLY
#include "remote_menu_test.c"

static void automatic_arm(void)
{
    assert(!config.cal_valid && HandsetParameters_InputReady(&config));
    assert(auto_arm_pending && state==H_STANDBY);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);
    run(25);assert(txn.type==CP_ARM && sent[2]==CP_ARM && !auto_arm_pending);
    assert(state==H_ARM_WAIT && !active_session);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);assert(state==H_ARM_WAIT);
    result(CP_ARM,txn.seq,CP_PENDING);
    state_frame(CP_ARM_WAIT,77,CP_STATUS_OUTPUT_ZERO);
    run(25);assert(sent[2]==CP_DRIVE && Cp_Get32(sent+16)==77 && !Cp_Get16(sent+20));
    state_frame(CP_REMOTE,77,CP_STATUS_OUTPUT_ZERO);assert(state==H_ARMED);
    /* Reusing the authorization sample must not produce motion. */
    input.throttle=600;tick+=25;Handset_Task();
    assert(sent[2]==CP_DRIVE && !Cp_Get16(sent+20));
    run(25);assert(sent[2]==CP_DRIVE && Cp_Get16(sent+20)==600);
    assert(!config.cal_valid);
}
static void confirm_stop_and_unlock(void)
{
    assert(state==H_STOP_PENDING && !active_session && !auto_arm_pending);
    result(CP_STOP,txn.seq,CP_OK);
    state_frame(CP_LOCKED,0,CP_STATUS_OUTPUT_ZERO);wheels(0,0);
    Handset_Task();assert(state==H_LOCKED && stop_confirmed);
    input.throttle=input.steering=0;
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(25);
    assert(state==H_STANDBY && !txn.type && !active_session && !auto_arm_pending);
    assert(sent[2]!=CP_ARM && sent[2]!=CP_DRIVE);
}
static void initial_gates(void)
{
    setup();input.throttle=300;run(25);assert(!txn.type && auto_arm_pending && state==H_STANDBY);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);assert(!strcmp(message,"CENTER STICKS"));
    assert(SafeSettings());Keys(KEY_CHORD);assert(screen==1 && !auto_arm_pending);
    Keys(KEY_CHORD);assert(!screen);input.throttle=0;run(25);assert(!txn.type);
    setup();input.throttle=300;run(25);assert(!txn.type && auto_arm_pending);
    input.throttle=0;run(25);assert(txn.type==CP_ARM);
    setup();input.valid=input.raw_valid=0;run(25);assert(!txn.type && auto_arm_pending);
    assert(strcmp(message,"CAL REQUIRED"));
    setup();input.raw_valid=0;run(25);assert(!txn.type); /* inconsistent validity cannot grant */
    setup();input.age_ms=CP_ADC_AGE_MS+1;run(25);assert(!txn.type);
    setup();held=1;run(25);assert(!txn.type);held=0;run(25);assert(txn.type==CP_ARM);
    setup();watchdog_ready=0;run(25);assert(!txn.type && !auto_arm_pending && state==H_LOCKED);
    watchdog_ready=1;state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(25);assert(!txn.type);
    setup();event=KEY_STOP;run(25);assert(txn.type==CP_STOP && !auto_arm_pending);
}
static void no_automatic_restart(void)
{
    setup();automatic_arm();Keys(KEY_STOP);confirm_stop_and_unlock();
    setup();automatic_arm();input.valid=input.raw_valid=0;run(25);assert(sent[2]!=CP_DRIVE);
    input.valid=input.raw_valid=1;confirm_stop_and_unlock();
    setup();automatic_arm();tick+=CP_STATE_AGE_MS+1;Handset_Task();confirm_stop_and_unlock();
    setup();automatic_arm();held=1;Keys(KEY_K1_HOLD);held=0;assert(txn.type==CP_DISARM);
    result(CP_DISARM,txn.seq,CP_OK);input.throttle=0;
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(25);
    assert(state==H_STANDBY && !auto_arm_pending && !txn.type && sent[2]!=CP_ARM);
    setup();run(25);result(CP_ARM,txn.seq,CP_DENIED_CONFIG);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(25);assert(!txn.type && !auto_arm_pending);
    setup();run(25);
    {unsigned i;for(i=0;i<124;i++)run(25);}
    assert(!txn.type && !active_session && !auto_arm_pending && !tx_count[CP_STOP]);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(25);assert(!txn.type && !auto_arm_pending);
}
static void discovery_and_settings(void)
{
    CpFrame f;HandsetView v;uint8_t i;uint16_t original_deadband;
    /* Before the first ARM, discovery gaps preserve the unused opportunity;
     * once a request starts, no timeout/STOP may create another opportunity. */
    tick=100;Handset_Init();run(25);assert(auto_arm_pending && !txn.type && sent[2]==CP_HELLO);
    setup();input.throttle=300;run(CP_STATE_AGE_MS+1);
    assert(auto_arm_pending && state==H_WAIT && !txn.type && !tx_count[CP_ARM] && !tx_count[CP_DRIVE]);
    input.throttle=0;state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(25);assert(txn.type==CP_ARM && !auto_arm_pending);
    setup();Cp_Init(&f,CP_HELLO_RSP,3003,1001,1,0);
    Cp_Put32(f.payload,CP_CAPABILITIES);Cp_Put16(f.payload+4,500);incoming_frame(&f);
    assert(!auto_arm_pending && car.boot==3003);
    state_frame(CP_STANDBY,0,CP_STATUS_OUTPUT_ZERO);run(25);assert(!txn.type);
    setup();Keys(KEY_CHORD);assert(screen==1 && !auto_arm_pending && SettingsCount()==6);
    for(i=0;i<SettingsCount();i++) assert(settings_items[i]!=0);
    memset(&v,0,sizeof(v));Modal(&v);assert(!strcmp(v.lines[0],">DEAD ZONE"));
    original_deadband=config.deadband[0];Keys(KEY_K1_HOLD);assert(screen==2 && edit==1);
    Keys(KEY_K2_CLICK);Keys(KEY_K1_HOLD);assert(!config.cal_valid && config.deadband[0]==original_deadband+10);
    Keys(KEY_CHORD);run(25);assert(!screen && !txn.type && !auto_arm_pending);
}
int main(void)
{
    assert(APP_SIMPLE_STARTUP && APP_AUTO_ARM_ON_POWERUP && !APP_REQUIRE_STICK_CALIBRATION && !APP_ENABLE_CALIBRATION_WIZARD);
    setup();automatic_arm();initial_gates();no_automatic_restart();discovery_and_settings();
    puts("PASS simple handset: uncalibrated preset, one startup ARM, neutral/fresh ADC/keys/watchdog gates, no restart after STOP/disarm/loss/rejection/reboot/settings");
    return 0;
}
