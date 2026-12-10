#include "ui.h"
#include "app.h"
#include "parameters.h"
#include "panel.h"
#include "app_config.h"
#include "communication.h"
#include "fault_manager.h"
#include "main.h"
#include "motor_control.h"
#include "power_monitor.h"
#include "vehicle_control.h"
#include "wheel_calibration.h"
#include "firmware_version.h"
#include "ssd1306.h"
#include <stdio.h>
#include <string.h>

#define HISTORY_POINTS 101U
#define UI_RETRY_MS 1000U
typedef struct { uint32_t tick; int16_t left, right; } WheelSample;
typedef struct {
    VehicleStatus_t vehicle;
    MotorStatus_t wheel[2];
    AppParameters_t parameters;
    PowerStatus_t power;
#if APP_ENABLE_CALIBRATION_WIZARD
    WheelCalibrationStatus_t calibration;
#endif
    PanelState_t panel;
    uint32_t tick, radio_age, control_age;
    uint8_t faults, radio_seen, radio_ready, control_seen;
} UiSnapshot;
static WheelSample s_history[HISTORY_POINTS];
static unsigned s_next, s_count;
static uint32_t s_last_retry;

static void Text(int x, int y, const char *text)
{
    if (x >= 0 && x < 128 && y >= 0 && y <= 57) Oled_DrawString((uint8_t)x,(uint8_t)y,text);
}
static void Right(int end, int y, const char *text)
{
    int x = end - (int)strlen(text)*6;
    if (x < 0) x = 0;
    Text(x,y,text);
}
static void Header(const char *name, const char *status)
{
    Text(0,0,name);
    Right(128,0,status);
    Oled_Line(0,8,127,8);
}
static const char *Mode(const VehicleStatus_t *v)
{
    if (v->lock_mask & VEHICLE_STOP_FAULT) return "FAULT";
    if (v->lock_mask & VEHICLE_STOP_OVERRUN) return "OVERRUN";
    if (v->lock_mask & (VEHICLE_STOP_KEY|VEHICLE_STOP_REMOTE)) return "STOP LOCK";
    if (v->lock_mask) return "LOCKED";
    switch (v->mode) {
    case VEHICLE_MODE_STANDBY:
        if (!v->speed_limit) return "LIMIT 0";
        return v->link_lost ? "RC LOST" : "CENTER";
    case VEHICLE_MODE_REMOTE: return "REMOTE";
    case VEHICLE_MODE_MAINT: return "SETUP";
    case VEHICLE_MODE_CAL: return "CAL";
    default: return "BOOT";
    }
}
static const char *Fault(uint8_t mask)
{
    static const char *const names[] = {"NO FLT","M1 FLT","M2 FLT","BOTH FLT"};
    return names[mask&3U];
}
static const char *NoticeText(PanelNotice_t notice)
{
    static const char *const text[] = {
        "", "APPLIED / UNSAVED", "SAVED", "DENIED / STOP FIRST", "OUT OF RANGE",
        "CHANGED / RELOAD", "SAVE ERROR / DIRTY", "CENTER STICKS", "CLEAR FAULT FIRST",
        "CHECK CONFIG", "INPUT RESET", "STOP LOCKED",
        "UNLOCKED / CENTER", "CLEARED / UNLOCK"
    };
    return (unsigned)notice < sizeof(text)/sizeof(text[0]) ? text[notice] : "ERROR";
}
static uint8_t NoticeActive(const UiSnapshot *s)
{
    return s->panel.notice != PANEL_NOTICE_NONE && s->tick-s->panel.notice_tick < 2000U;
}
/* Fixed point formatting is bounded and uses no floating-point printf library. */
static void Fixed(char *out, unsigned capacity, int32_t milli, unsigned places)
{
    uint32_t mag = milli < 0 ? 0U-(uint32_t)milli : (uint32_t)milli;
    uint32_t unit = places == 1U ? 100U : 10U;
    uint32_t scale = places == 1U ? 10U : 100U;
    uint32_t value = mag/unit + (mag%unit >= unit/2U);
    if (places == 1U) snprintf(out,capacity,"%s%lu.%lu",milli<0?"-":"",(unsigned long)(value/scale),(unsigned long)(value%scale));
    else snprintf(out,capacity,"%s%lu.%02lu",milli<0?"-":"",(unsigned long)(value/scale),(unsigned long)(value%scale));
}
static void Compact(char *out, int32_t milli, unsigned width)
{
    char buf[20];
    Fixed(buf,sizeof(buf),milli,2U);
    if (strlen(buf) > width) Fixed(buf,sizeof(buf),milli,1U);
    if (strlen(buf) > width) strcpy(buf,"OVR");
    strcpy(out,buf);
}
static void Percent(char *out, uint16_t permille)
{
    if (permille%10U) snprintf(out,12,"%u.%u%%",(unsigned)(permille/10U),(unsigned)(permille%10U));
    else snprintf(out,12,"%u%%",(unsigned)(permille/10U));
}
static void PwmText(char *out, int16_t pwm)
{
    /* Whole percent large readout; retain small nonzero values visibly. */
    if (pwm && pwm > -10 && pwm < 10) snprintf(out,12,"%s.%u%%",pwm<0?"-":"+",(unsigned)(pwm<0?-pwm:pwm));
    else snprintf(out,12,"%+d%%",(int)(pwm/10));
    if (!pwm) strcpy(out,"0%");
}
static void Bar(int x, int y, int16_t pwm)
{
    int middle=x+28, tip, row;
    if (pwm > (int)APP_MOTOR_MAX_DUTY_PERMILLE) pwm=APP_MOTOR_MAX_DUTY_PERMILLE;
    if (pwm < -(int)APP_MOTOR_MAX_DUTY_PERMILLE) pwm=-(int)APP_MOTOR_MAX_DUTY_PERMILLE;
    tip=middle+pwm*27/(int)APP_MOTOR_MAX_DUTY_PERMILLE;
    Oled_Line(x,y,x+56,y); Oled_Line(x,y+5,x+56,y+5);
    Oled_Line(x,y,x,y+5); Oled_Line(x+56,y,x+56,y+5);
    Oled_Line(middle,y-1,middle,y+6);
    if (pwm) for(row=y+1;row<y+5;++row) Oled_Line(middle,row,tip,row);
}
static void PowerFooter(const PowerStatus_t *p)
{
    char value[20], text[24];
    if (!p->sample_valid) { Text(0,56,"--V    --A*    --W*"); return; }
    Fixed(value,sizeof(value),p->bus_mv[2],1U);
    if(strlen(value)>5U) strcpy(value,"OVR");
    snprintf(text,sizeof(text),"%sV",value); Text(0,56,text);
    Compact(value,p->current_ma[2],4U);
    snprintf(text,sizeof(text),"%sA*",value); Text(42,56,text);
    Compact(value,p->power_mw[2],4U);
    snprintf(text,sizeof(text),"%sW*",value); Text(84,56,text);
}
static void Car(const UiSnapshot *s)
{
    char text[24], percent[12];
    Header("CAR 1/5",Mode(&s->vehicle));
    snprintf(text,sizeof(text),"L:M%u",(unsigned)s->parameters.wheel[0].motor_id+1U); Text(16,11,text);
    snprintf(text,sizeof(text),"R:M%u",(unsigned)s->parameters.wheel[1].motor_id+1U); Text(82,11,text);
    PwmText(text,s->vehicle.left_output); Oled_DrawLarge(4,20,text);
    PwmText(text,s->vehicle.right_output); Oled_DrawLarge(70,20,text);
    Oled_Line(63,10,63,43);
    Bar(3,36,s->vehicle.left_output); Bar(68,36,s->vehicle.right_output);
    Oled_Line(0,44,127,44);
    if (NoticeActive(s)) Text(0,47,NoticeText(s->panel.notice));
    else {
        Text(0,47,Fault(s->faults));
        Percent(percent,s->vehicle.speed_limit);
        snprintf(text,sizeof(text),"%sLIM %s",s->panel.focus==1U?">":"",percent); Right(128,47,text);
    }
    PowerFooter(&s->power);
}
static void RpmText(char *out, const MotorStatus_t *m)
{
    if (!m->speed_valid) strcpy(out,"--RPM");
    else if (m->speed_rpm>99999 || m->speed_rpm< -9999) strcpy(out,"OVR RPM");
    else snprintf(out,20,"%ldRPM",(long)m->speed_rpm);
}
static const char *EncoderState(const UiSnapshot *s, unsigned wheel)
{
    if (!s->parameters.wheel[wheel].cpr || !s->parameters.wheel[wheel].encoder_verified) {
        return "ENC N/A";
    }
    if (s->wheel[wheel].speed_valid) return "ENC OK";
    return s->wheel[wheel].speed_age_ms > 250U ? "ENC STALE" : "ENC WAIT";
}
static void Motor(const UiSnapshot *s)
{
    char text[24];
    Header("MOTOR 2/5",Mode(&s->vehicle));
    snprintf(text,sizeof(text),"L:M%u",(unsigned)s->parameters.wheel[0].motor_id+1U); Text(14,11,text);
    snprintf(text,sizeof(text),"R:M%u",(unsigned)s->parameters.wheel[1].motor_id+1U); Text(80,11,text);
    PwmText(text,s->vehicle.left_output); Oled_DrawLarge(3,20,text);
    PwmText(text,s->vehicle.right_output); Oled_DrawLarge(69,20,text);
    RpmText(text,&s->wheel[0]); Text(1,36,text);
    RpmText(text,&s->wheel[1]); Text(67,36,text);
    Text(1,45,EncoderState(s,0U));
    Text(67,45,EncoderState(s,1U));
    Oled_Line(63,10,63,52); Oled_Line(0,54,127,54);
#if APP_ENABLE_CALIBRATION_WIZARD
    Text(0,56,s->panel.focus==0U?"> WHEEL CAL":"> ENC INFO");
#else
    Text(0,56,"> ENC INFO");
#endif
    Right(128,56,"EC:OK");
}
static void Record(uint32_t now, int16_t left, int16_t right)
{
    s_history[s_next].tick=now; s_history[s_next].left=left; s_history[s_next].right=right;
    s_next=(s_next+1U)%HISTORY_POINTS;
    if (s_count<HISTORY_POINTS) ++s_count;
}
static void History(const UiSnapshot *s)
{
    unsigned n;
    uint32_t last_tick=0U, window=Panel_HistoryWindowMs();
    int px=-1, py_l=0, py_r=0, peak=0, i;
    char text[24], percent[12];
    snprintf(text,sizeof(text),"%s%luS",s->panel.focus?">":"",(unsigned long)(window/1000U));
    Header("PWM 3/5",s->vehicle.lock_mask?Mode(&s->vehicle):text);
    Text(0,16,"L"); Text(0,36,"R");
    PwmText(text,s->vehicle.left_output); Right(128,16,text);
    PwmText(text,s->vehicle.right_output); Right(128,36,text);
    for(i=9;i<=92;i+=4) {Oled_Pixel(i,24);Oled_Pixel(i,44);}
    for(n=0;n<s_count;++n) {
        const WheelSample *p=&s_history[(s_next+HISTORY_POINTS-s_count+n)%HISTORY_POINTS];
        uint32_t age=s->tick-p->tick;
        int x,yl,yr,al,ar;
        if(age>window) continue;
        x=92-(int)(age*82U/window);
        yl=24-p->left*8/(int)APP_MOTOR_MAX_DUTY_PERMILLE;
        yr=44-p->right*8/(int)APP_MOTOR_MAX_DUTY_PERMILLE;
        if(px>=0 && p->tick-last_tick<2U*APP_UI_PERIOD_MS) {
            Oled_Line(px,py_l,x,yl);Oled_Line(px,py_r,x,yr);
        } else {Oled_Pixel(x,yl);Oled_Pixel(x,yr);}
        px=x;py_l=yl;py_r=yr;last_tick=p->tick;
        al=p->left<0?-p->left:p->left; ar=p->right<0?-p->right:p->right;
        if(al>peak) peak=al;
        if(ar>peak) peak=ar;
    }
    Oled_Line(0,54,127,54);
    Percent(percent,(uint16_t)peak);snprintf(text,sizeof(text),"PK %s",percent);Text(0,56,text);
    Percent(percent,s->vehicle.speed_limit);snprintf(text,sizeof(text),"LIM %s",percent);Right(128,56,text);
}
static void Power(const UiSnapshot *s)
{
    static const char *const rails[]={"5V","VHV","VMT"};
    unsigned i;
    char text[24];
    Header("POWER 4/5",s->vehicle.lock_mask?Mode(&s->vehicle):s->power.ready?"INA":"OFFLINE");
    Text(0,12,"RAIL"); Text(36,12,"V");Text(72,12,"A*");Text(108,12,"W*");
    for(i=0;i<3U;++i) {
        unsigned y=23U+i*10U;
        Text(0,y,rails[i]);
        if(s->power.sample_valid && (s->power.channel_valid_mask&(1U<<i))) {
            Compact(text,s->power.bus_mv[i],5U);Right(55,y,text);
            Compact(text,s->power.current_ma[i],5U);Right(91,y,text);
            Compact(text,s->power.power_mw[i],5U);Right(127,y,text);
        } else {Right(55,y,"--");Right(91,y,"--");Right(127,y,"--");}
    }
    Oled_Line(0,53,127,53);Text(0,56,s->power.sample_valid?"* CURRENT UNVERIFIED":"NO VALID SAMPLE");
}
static void ShowAge(int y, uint8_t seen, uint32_t age)
{
    char text[24];
    if(!seen) strcpy(text,"--");
    else if(age>=10000U) strcpy(text,"10S+");
    else snprintf(text,sizeof(text),"%luMS",(unsigned long)age);
    Right(128,y,text);
}
static void Link(const UiSnapshot *s)
{
    Header("LINK 5/5",s->vehicle.lock_mask?Mode(&s->vehicle):s->radio_ready?"RF READY":"RF OFF");
    Text(0,12,"RF AGE"); ShowAge(12,s->radio_seen,s->radio_age);
    Text(0,22,"CTRL AGE"); ShowAge(22,s->control_seen,s->control_age);
    Text(0,32,"CTRL");Right(128,32,Mode(&s->vehicle));
    Text(0,42,"FAULT");Right(128,42,Fault(s->faults));
    Oled_Line(0,53,127,53);
    Text(0,56,s->panel.focus==0U?"> SYSTEM":s->panel.focus==1U?"> FLT CLEAR":"> UNLOCK");Right(128,56,"EC:OK");
}
static void Encoders(const UiSnapshot *s)
{
    char text[24];
    unsigned i;
    Header("ENC INFO",s->vehicle.lock_mask?Mode(&s->vehicle):"READ ONLY");
    for(i=0;i<2U;++i) {
        int x=(int)i*65;
        const WheelParameters_t *w=&s->parameters.wheel[i];
        snprintf(text,sizeof(text),"%c:E%u %c",i?'R':'L',(unsigned)w->encoder_id+1U,w->encoder_sign<0?'-':'+');Text(x,12,text);
        if(s->wheel[i].encoder_count>9999999 || s->wheel[i].encoder_count< -999999) strcpy(text,"CNT OVR");
        else snprintf(text,sizeof(text),"%ld",(long)s->wheel[i].encoder_count);
        Text(x,22,text);
        snprintf(text,sizeof(text),"CPR %u",(unsigned)w->cpr);Text(x,32,text);
        RpmText(text,&s->wheel[i]);Text(x,42,text);
    }
    Oled_Line(63,10,63,51);Oled_Line(0,53,127,53);
    Text(0,56,"LONG EC:BACK  K4:STOP");
}
static void Selected(int y, const char *text, uint8_t selected)
{
    Text(0,y,selected?">":" "); Text(12,y,text);
}
#if APP_ENABLE_CALIBRATION_WIZARD
static void CalMap(const WheelCalibrationStatus_t *c, int y)
{
    unsigned i;char text[24];
    for(i=0;i<2U;++i) {
        const WheelParameters_t *w=&c->candidate.wheel[i];
        snprintf(text,sizeof(text),"%c:M%u %c %s",i?'R':'L',(unsigned)w->motor_id+1U,w->drive_polarity<0?'-':'+',(i?c->right_ok:c->left_ok)?"OK":"--");
        Text(i?66:0,y,text);
    }
}
static void Calibration(const UiSnapshot *s)
{
    const WheelCalibrationStatus_t *c=&s->calibration;
    char text[24];unsigned i,which;
    uint8_t right=(c->state>=CAL_R_READY && c->state<=CAL_R_DIR) ||
                  (c->state>=CAL_ENC_R_READY && c->state<=CAL_ENC_R_RESULT);
    const char *title=right?"CAL R 2/2":"CAL L 1/2";
    const char *status=s->vehicle.mode!=VEHICLE_MODE_CAL ? Mode(&s->vehicle) :
        (c->state==CAL_L_PULSE||c->state==CAL_R_PULSE)?"TEST":"STOP";
    switch(c->state) {
    case CAL_SAFE: title="WHEEL CAL";break;
    case CAL_REVIEW_MAP:title="WHEEL MAP";break;
    case CAL_ENC_L_READY:case CAL_ENC_L_RECORD:case CAL_ENC_L_RESULT:title="ENC L 1/2";break;
    case CAL_ENC_R_READY:case CAL_ENC_R_RECORD:case CAL_ENC_R_RESULT:title="ENC R 2/2";break;
    case CAL_REVIEW_ALL:title="CAL REVIEW";break;
    case CAL_SAVE:title="SAVE FLASH";break;
    case CAL_DONE:title="CAL DONE";break;
    case CAL_CHECK:title="CAL CHECK";break;
    case CAL_ABORT:title="CAL ABORT";break;
    default:break;
    }
    Header(title,status);
    switch(c->state) {
    case CAL_SAFE:
        Text(0,12,"LIFT BOTH WHEELS");Text(0,23,"LIMIT POWER / CLEAR");Text(0,34,"BOTH STOPPED?");
        Text(0,45,"EC:CONFIRM SAFE");Text(0,56,"LONG:BACK  K4:STOP");break;
    case CAL_L_READY:case CAL_R_READY:
        Text(0,12,right?"EXPECTED RIGHT FWD":"EXPECTED LEFT FWD");
        snprintf(text,sizeof(text),"PORT M%u  TEST 10%%",(unsigned)c->candidate.wheel[right].motor_id+1U);Text(0,24,text);
        Text(0,36,"ONE PULSE / 500MS");Text(0,48,"EC:START TEST");Text(0,56,"LONG:CANCEL K4:STOP");break;
    case CAL_L_PULSE:case CAL_R_PULSE:
        Text(0,12,right?"RIGHT TEST ACTIVE":"LEFT TEST ACTIVE");
        snprintf(text,sizeof(text),"REMAIN %luMS",(unsigned long)c->pulse_remaining_ms);Text(0,25,text);
        Text(0,38,"AUTO STOP AT LIMIT");Text(0,56,"K4:STOP  LONG:CANCEL");break;
    case CAL_L_SETTLE:case CAL_R_SETTLE:
        Text(0,12,"OUTPUT IS ZERO");Text(0,25,"WAIT WHEEL STOP");Text(0,38,"OBSERVE BOTH WHEELS");Text(0,56,"EC:STOPPED K4:STOP");break;
    case CAL_L_WHICH:case CAL_R_WHICH:
        Text(0,11,"ACTUAL WHEEL?");
        {
            static const char *const labels[]={"LEFT","RIGHT","NONE","BOTH","UNSURE"};
            for(i=0;i<5U;++i) Selected(20+(int)i*8,labels[i],s->panel.choice==i);
        }
        break;
    case CAL_L_DIR:case CAL_R_DIR:
        Text(0,12,right?"RIGHT DIRECTION?":"LEFT DIRECTION?");
        Selected(24,"FORWARD",s->panel.choice==0U);Selected(34,"REVERSE",s->panel.choice==1U);Selected(44,"UNSURE",s->panel.choice==2U);
        Text(0,56,"K1/K2:SELECT EC:OK");break;
    case CAL_REVIEW_MAP:
        CalMap(c,12);Text(0,24,"BOTH FWD VERIFIED");Selected(36,"ENCODER CAL",s->panel.choice==0U);Selected(46,"SKIP ENCODERS",s->panel.choice==1U);Text(0,56,"EC:OK  LONG:CANCEL");break;
    case CAL_ENC_L_READY:case CAL_ENC_R_READY:
        Text(0,12,right?"HAND TURN RIGHT FWD":"HAND TURN LEFT FWD");
        snprintf(text,sizeof(text),"TURNS %u  EC:ADJUST",(unsigned)c->turns);Text(0,25,text);
        Text(0,38,"MOTORS DISABLED");Text(0,56,"EC:RECORD LONG:BACK");break;
    case CAL_ENC_L_RECORD:case CAL_ENC_R_RECORD:
        snprintf(text,sizeof(text),"HAND %c FWD %u TURNS",right?'R':'L',(unsigned)c->turns);Text(0,12,text);
        for(i=0;i<2U;++i) {snprintf(text,sizeof(text),"E%u %+ld",i+1U,(long)c->delta[i]);Text(0,25+(int)i*11,text);}
        Text(0,47,"COUNT TURNS YOURSELF");Text(0,56,"EC:DONE K4:STOP");break;
    case CAL_ENC_L_RESULT:case CAL_ENC_R_RESULT:
        which=right?1U:0U;
        snprintf(text,sizeof(text),"%c ENCODER E%u",right?'R':'L',(unsigned)c->candidate.wheel[which].encoder_id+1U);Text(0,12,text);
        snprintf(text,sizeof(text),"CPR %u",(unsigned)c->candidate.wheel[which].cpr);Text(0,25,text);
        snprintf(text,sizeof(text),"SIGN %+d",(int)c->candidate.wheel[which].encoder_sign);Text(0,38,text);Text(0,56,"EC:NEXT LONG:CANCEL");break;
    case CAL_REVIEW_ALL:
        CalMap(c,12);
        for(i=0;i<2U;++i) {snprintf(text,sizeof(text),"%c E%u CPR%u %c",i?'R':'L',(unsigned)c->candidate.wheel[i].encoder_id+1U,(unsigned)c->candidate.wheel[i].cpr,c->candidate.wheel[i].encoder_sign<0?'-':'+');Text(0,24+(int)i*10,text);}
        Selected(46,s->panel.choice==0U?"APPLY COMPLETE MAP":"CANCEL",1U);Text(0,56,"K1/K2:SELECT EC:OK");break;
    case CAL_SAVE:
        Text(0,12,"RAM APPLIED");Text(0,23,c->save_error?"SAVE ERROR / RETRY":"FLASH NOT SAVED");
        Selected(36,"SAVE TO FLASH",s->panel.choice==0U);Selected(46,"LATER",s->panel.choice==1U);Text(0,56,"EC:OK  K4:STOP");break;
    case CAL_DONE:
        Text(0,12,"CALIBRATION COMPLETE");Text(0,25,Parameters_Dirty()?"RAM ONLY / UNSAVED":"SAVED");CalMap(c,38);Text(0,56,"EC:EXIT K4:STOP");break;
    case CAL_CHECK:
        Text(0,12,"CHECK POWER / WIRING");snprintf(text,sizeof(text),"REASON %u",(unsigned)c->error);Text(0,24,text);
        Selected(36,"RETRY FROM LEFT",s->panel.choice==0U);Selected(46,"EXIT",s->panel.choice==1U);Text(0,56,"EC:OK  K4:STOP");break;
    case CAL_ABORT:
        Text(0,12,"CALIBRATION ABORTED");Text(0,25,c->applied?"RAM MAP RETAINED":"OLD MAP RETAINED");Text(0,38,s->vehicle.lock_mask?"CHECK STOP CAUSE":"EC TO RETURN");Text(0,56,"EC:EXIT K4:STOP");break;
    default:Text(0,20,"CALIBRATION IDLE");Text(0,56,"LONG EC:BACK");break;
    }
}
#endif
static void Settings(const UiSnapshot *s)
{
    static const char *const labels[PANEL_SETTING_COUNT]={"CONTROL LIMIT",
#if APP_ENABLE_CALIBRATION_WIZARD
        "WHEEL CAL",
#endif
        "ENC INFO","SAVE","SYSTEM"};
    unsigned i,start=s->panel.menu>3U?1U:0U;
    Header("SETTINGS",s->vehicle.lock_mask?Mode(&s->vehicle):"STOPPED");
    for(i=0;i<4U;++i) Selected(12+(int)i*10,labels[start+i],s->panel.menu==start+i);
    Oled_Line(0,53,127,53);Text(0,56,NoticeActive(s)?NoticeText(s->panel.notice):"K1/K2:SEL EC:ENTER");
}
static const char *ResetCause(void)
{
    uint32_t flags=App_ResetFlags();
    if (flags & RCC_CSR_IWDGRSTF) return "IWDG";
    if (flags & RCC_CSR_WWDGRSTF) return "WWDG";
    if (flags & RCC_CSR_SFTRSTF) return "SW";
    if (flags & RCC_CSR_LPWRRSTF) return "LPWR";
    if (flags & RCC_CSR_PORRSTF) return "POWER";
    if (flags & RCC_CSR_PINRSTF) return "PIN";
    return "--";
}
static void Dialog(const UiSnapshot *s)
{
    char text[24],percent[12];
    switch(s->panel.view) {
    case PANEL_EDIT_LIMIT:
        Header("RC LIMIT",s->vehicle.lock_mask?Mode(&s->vehicle):"DRAFT");
        Percent(percent,s->vehicle.speed_limit);snprintf(text,sizeof(text),"ACTIVE %s",percent);Text(0,12,text);
        Percent(percent,s->panel.draft_limit);Oled_DrawLarge(0,24,percent);
        Text(0,42,NoticeActive(s)?NoticeText(s->panel.notice):"INCREASE:STOP CENTER");Text(0,56,"EC:APPLY LONG:CANCEL");break;
    case PANEL_EDIT_WINDOW:
        Header("PWM WINDOW",s->vehicle.lock_mask?Mode(&s->vehicle):"DRAFT");
        snprintf(text,sizeof(text),"%u SEC",s->panel.draft_window==0U?1U:s->panel.draft_window==1U?2U:s->panel.draft_window==2U?5U:10U);
        Oled_DrawLarge(0,20,text);Text(0,43,"SCALE FIXED +/-50%");Text(0,56,"EC:APPLY LONG:CANCEL");break;
    case PANEL_SETTINGS_CONFIRM:
#if APP_ENABLE_CALIBRATION_WIZARD
    case PANEL_CAL_CONFIRM:
        Header(s->panel.view==PANEL_CAL_CONFIRM?"WHEEL CAL":"SETTINGS",Mode(&s->vehicle));
#else
        Header("SETTINGS",Mode(&s->vehicle));
#endif
        Text(0,12,"CENTER / RC OFFLINE");Text(0,25,"PAUSE RC FOR SETUP?");Text(0,38,NoticeActive(s)?NoticeText(s->panel.notice):"OUTPUT MUST BE ZERO");Text(0,56,"EC:CONFIRM LONG:BACK");break;
    case PANEL_UNLOCK_CONFIRM:
        Header("UNLOCK?",Mode(&s->vehicle));Text(0,12,"CLEAR CAUSE FIRST");Text(0,25,"CENTER / RC OFFLINE");Text(0,38,"RECENTER TO DRIVE");Text(0,56,"HOLD EC:OK K1:BACK");break;
    case PANEL_FAULT_CONFIRM:
        Header("CLEAR FAULT?",Mode(&s->vehicle));Text(0,12,"REMOVE FAULT CAUSE");Text(0,25,Fault(s->faults));Text(0,38,"UNLOCK IS SEPARATE");Text(0,56,"EC:CLEAR LONG:BACK");break;
    case PANEL_SAVE_CONFIRM:
        Header("SAVE FLASH?",Mode(&s->vehicle));Text(0,12,Parameters_Dirty()?"RAM UNSAVED":"NO CHANGES");Text(0,25,"WHEELS MUST STOP");Text(0,38,"SAVE CAR SETTINGS");Text(0,56,"EC:SAVE LONG:BACK");break;
    default:
        Header("SYSTEM",Mode(&s->vehicle));
        {
            char version[]="FW " FW_VERSION_STRING;
            unsigned i;
            /* The 5x7 ROM font has uppercase glyphs only. */
            for(i=0;version[i];++i)
                if(version[i]>='a' && version[i]<='z') version[i]=(char)(version[i]-'a'+'A');
            Text(0,12,version);
        }
        snprintf(text,sizeof(text),"RST %s",ResetCause());Text(0,22,text);
#if APP_FEATURE_WATCHDOG
        Right(128,22,App_WatchdogReady()?"WD READY":"WD FAIL");
#else
        Right(128,22,"WD OFF");
#endif
        snprintf(text,sizeof(text),"CFG %lu %s",(unsigned long)s->vehicle.config_revision,Parameters_Dirty()?"DIRTY":"SAVED");Text(0,32,text);
        snprintf(text,sizeof(text),"LOCK %04X",(unsigned)s->vehicle.lock_mask);Text(0,42,text);Text(0,56,"LONG EC:BACK K4:STOP");break;
    }
}
static void Capture(UiSnapshot *s)
{
    s->tick=HAL_GetTick();s->panel=*Panel_State();
    VehicleControl_GetStatus(&s->vehicle);
    MotorControl_GetWheelStatus(0U,&s->wheel[0]);MotorControl_GetWheelStatus(1U,&s->wheel[1]);
    Parameters_GetCopy(&s->parameters);PowerMonitor_GetStatus(&s->power);
#if APP_ENABLE_CALIBRATION_WIZARD
    WheelCalibration_GetStatus(&s->calibration);
#endif
    s->faults=FaultManager_GetActive()|FaultManager_GetLatched();
    s->radio_seen=Communication_GetRadioAge(&s->radio_age);
    s->control_seen=Communication_GetControlAge(&s->control_age);
    s->radio_ready=Communication_IsRadioReady();
}
void Ui_Init(void)
{
    s_next=s_count=0U;
    s_last_retry=HAL_GetTick();
#if APP_FEATURE_OLED
    (void)Oled_Init(&hi2c1);
#endif
}
void Ui_Service(void)
{
#if APP_FEATURE_OLED
    if(Oled_IsReady()) (void)Oled_Service();
#endif
}
void Ui_Task100ms(void)
{
    UiSnapshot s;
    Capture(&s);
    Record(s.tick,s.vehicle.left_output,s.vehicle.right_output);
#if APP_FEATURE_OLED
    if(!Oled_IsReady()) {
        /* Reinitialisation is a maintenance operation, never a driving stall. */
        if(s.vehicle.output_zero && s.vehicle.mode!=VEHICLE_MODE_REMOTE && s.vehicle.mode!=VEHICLE_MODE_CAL &&
           s.tick-s_last_retry>=UI_RETRY_MS) {s_last_retry=s.tick;(void)Oled_Init(&hi2c1);}
        return;
    }
    if(Oled_TransferPending()) return;
    Oled_Clear();
#if APP_ENABLE_CALIBRATION_WIZARD
    if(s.panel.view==PANEL_CALIBRATION) Calibration(&s);
    else
#endif
    if(s.panel.view==PANEL_ENCODERS) Encoders(&s);
    else if(s.panel.view==PANEL_SETTINGS) Settings(&s);
    else if(s.panel.view!=PANEL_BROWSE) Dialog(&s);
    else switch(s.panel.page) {
        case PANEL_CAR:Car(&s);break;case PANEL_MOTOR:Motor(&s);break;
        case PANEL_PWM:History(&s);break;case PANEL_POWER:Power(&s);break;
        default:Link(&s);break;
    }
    (void)Oled_Update();
#endif
}
