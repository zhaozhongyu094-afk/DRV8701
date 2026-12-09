#include "ui.h"
#include "parameters.h"
#include "panel.h"
#include "app_config.h"
#include "communication.h"
#include "fault_manager.h"
#include "main.h"
#include "motor_control.h"
#include "power_monitor.h"
#include "vehicle_control.h"
#include "ssd1306.h"
#include <stdio.h>
#include <string.h>

static uint8_t s_oled_ready;
static uint8_t s_retry_divider;
static void Ui_DrawWheelSetup(const PanelState_t *panel)
{
    Oled_DrawString(0, 0, "WHEEL DIRECTION");
    Oled_DrawString(0, 12, "K1 LEFT");
    Oled_DrawString(72, 12, (panel->draft_mask & WHEEL_LEFT_REVERSED) ? "-1 REV" : "+1 FWD");
    Oled_DrawString(0, 22, "K2 RIGHT");
    Oled_DrawString(72, 22, (panel->draft_mask & WHEEL_RIGHT_REVERSED) ? "-1 REV" : "+1 FWD");
    Oled_DrawString(0, 34, "K3 MACRO DEFAULTS");
    Oled_DrawString(0, 44, "EC SAVE   K4 CANCEL");
    Oled_DrawString(0, 56, panel->save_error ? "SAVE ERROR: RETRY" : "MOTORS STOPPED");
}

#define HISTORY_MS 2000U
#define HISTORY_POINTS (HISTORY_MS / APP_UI_PERIOD_MS + 1U)
typedef struct { uint32_t tick; int8_t left, right; } WheelSample;
static WheelSample s_history[HISTORY_POINTS];
static unsigned s_next, s_count;

static void Right(int end, int y, const char *text)
{
    Oled_DrawString((uint8_t)(end - 6 * (int)strlen(text)), (uint8_t)y, text);
}

static void Header(const char *name, const char *status)
{
    Oled_DrawString(2, 0, name);
    Oled_InvertRow(0, (uint8_t)(strlen(name)*6U+4U));
    Right(128, 0, status);
}

static const char *DriveFault(uint8_t mask)
{
    static const char *const names[] = {"NO FLT", "M1 FLT", "M2 FLT", "M1+M2 FLT"};
    return names[mask & 3U];
}

static void Fixed2(char *buf, int32_t milli, char unit)
{
    uint32_t magnitude = (milli < 0) ? 0U - (uint32_t)milli : (uint32_t)milli;
    uint32_t centi = (magnitude / 10U) + (magnitude % 10U >= 5U);
    sprintf(buf, "%s%lu.%02lu%c", milli < 0 ? "-" : "",
            (unsigned long)(centi / 100U), (unsigned long)(centi % 100U), unit);
}

static void WheelBar(unsigned x, const char *name, int percent)
{
    int middle = x + 28, tip = middle + percent * 27 / ((int)APP_MOTOR_MAX_DUTY_PERMILLE / 10);
    int i;
    char text[8];
    sprintf(text, "%+d%%", percent);
    Oled_DrawString((uint8_t)x, 40, name);
    Right(x+59, 40, percent ? text : "0%");
    for (i = x+1; i <= (int)x+55; i+=3) Oled_Pixel(i, 56);
    Oled_Line(middle, 52, middle, 60);
    if (percent) for (i=54; i<=57; ++i) Oled_Line(middle,i,tip,i);
}

static void Overview(const VehicleStatus_t *v, uint8_t faults, int l, int r)
{
    PowerStatus_t p;
    char text[20];
    uint32_t age;
    uint8_t rf_live = Communication_GetRadioAge(&age) && age < APP_VEHICLE_REMOTE_TIMEOUT_MS;
    const char *state = v->estop_latched ? "ESTOP" : v->link_lost ? "RC LOST" :
                        rf_live && VehicleControl_WaitingForNeutral() ? "CENTER" :
                        v->mode == VEHICLE_MODE_REMOTE ? (rf_live ? "RC OK" : "REMOTE") : "LOCAL";
    if (v->mode == VEHICLE_MODE_LOCAL && !v->estop_latched &&
        !(rf_live && VehicleControl_WaitingForNeutral())) {
        MotorStatus_t selected;
        MotorId_t id = Panel_State()->selected;
        MotorControl_GetStatus(id,&selected);
        sprintf(text,"M%u SET %u.%u%%",(unsigned)id+1U,(unsigned)selected.duty_permille/10U,
                (unsigned)selected.duty_permille%10U);
        state = text;
    }
    Header("CAR 1/3", state);
    PowerMonitor_GetStatus(&p);
    if (p.sample_valid) Fixed2(text, p.bus_mv[2], 'V');
    else strcpy(text, "--.--V");
    Oled_DrawLarge(1, 15, text);
    if (p.sample_valid) Fixed2(text, p.current_ma[2], 'A');
    else strcpy(text, "--.--A");
    Right(128, 8, text);
    Right(128, 24, DriveFault(faults));
    Oled_Line(0,36,127,36);
    Oled_Line(63,39,63,62);
    WheelBar(1, APP_VEHICLE_LEFT_MOTOR == 0 ? "L:M1" : "L:M2", l);
    WheelBar(66, APP_VEHICLE_RIGHT_MOTOR == 0 ? "R:M1" : "R:M2", r);
}

static void Record(uint32_t now, int left, int right)
{
    WheelSample *p = &s_history[s_next];
    p->tick = now;
    p->left = (int8_t)left;
    p->right = (int8_t)right;
    s_next = (s_next+1U) % HISTORY_POINTS;
    if (s_count < HISTORY_POINTS) ++s_count;
}

static void History(const VehicleStatus_t *v, uint32_t now, int l, int r)
{
    unsigned n;
    uint32_t last_tick=0;
    int px=-1, py_l=0, py_r=0, peak=0, i;
    char text[20];
    Header("PWM 2/3", "2 SEC");
    Oled_DrawString(1,16,"L"); Oled_DrawString(1,40,"R");
    sprintf(text,"%+d%%",l); Right(128,16,l ? text : "0%");
    sprintf(text,"%+d%%",r); Right(128,40,r ? text : "0%");
    for (i=11; i<=96; i+=4) { Oled_Pixel(i,23); Oled_Pixel(i,43); }
    for (n=0; n<s_count; ++n) {
        const WheelSample *p = &s_history[(s_next + HISTORY_POINTS - s_count + n) % HISTORY_POINTS];
        uint32_t age = now - p->tick;
        int x, yl, yr, al, ar;
        if (age > HISTORY_MS) continue;
        x = 96 - (int)(age*85U/HISTORY_MS);
        yl = 23 - p->left*9/((int)APP_MOTOR_MAX_DUTY_PERMILLE/10);
        yr = 43 - p->right*9/((int)APP_MOTOR_MAX_DUTY_PERMILLE/10);
        if (px >= 0 && p->tick-last_tick < 2U*APP_UI_PERIOD_MS) {
            Oled_Line(px,py_l,x,yl); Oled_Line(px,py_r,x,yr);
        } else { Oled_Pixel(x,yl); Oled_Pixel(x,yr); }
        px=x; py_l=yl; py_r=yr; last_tick=p->tick;
        al=p->left < 0 ? -p->left : p->left;
        ar=p->right < 0 ? -p->right : p->right;
        if (al>peak) peak=al;
        if (ar>peak) peak=ar;
    }
    Oled_Line(0,54,127,54);
    sprintf(text,"PEAK %d%%",peak); Oled_DrawString(1,56,text);
    sprintf(text,"LIM %u%%",(unsigned)v->speed_limit/10U); Right(128,56,text);
}

static void Link(const VehicleStatus_t *v, uint8_t faults)
{
    uint32_t age;
    uint8_t seen = Communication_GetRadioAge(&age);
    char text[20];
    Header("LINK 3/3",Communication_IsRadioReady() ? "RF READY" : "RF OFF");
    Oled_DrawString(1,16,"RF CMD AGE");
    if (!seen) strcpy(text,"--");
    else if (age >= 10000U) strcpy(text,"10S+");
    else sprintf(text,"%luMS",(unsigned long)age);
    Right(128,16,text);
    Oled_DrawString(1,24,"DRIVE"); Right(128,24,DriveFault(faults));
    Oled_DrawString(1,32,"ESTOP"); Right(128,32,v->estop_latched ? "ACTIVE" : "CLEAR");
    Oled_DrawString(1,40,"SELECTED"); Right(128,40,Panel_State()->selected == MOTOR_2 ? "M2" : "M1");
    Oled_Line(0,54,127,54);
    Oled_DrawString(1,56,"RF");
    Right(128,56,!seen ? "WAIT" : age >= APP_VEHICLE_REMOTE_TIMEOUT_MS ? "LOST" :
                      VehicleControl_WaitingForNeutral() ? "CENTER" : "OK");
}

void Ui_Init(void)
{
    s_next = s_count = 0;
    s_oled_ready = (Oled_Init(&hi2c1) == HAL_OK);
    s_retry_divider = 0;
}

void Ui_Task100ms(void)
{
    MotorStatus_t left, right;
    VehicleStatus_t v;
    uint32_t now = HAL_GetTick();
    int l, r;
    uint8_t faults = FaultManager_GetActive() | FaultManager_GetLatched();
    MotorControl_GetStatus((MotorId_t)APP_VEHICLE_LEFT_MOTOR, &left);
    MotorControl_GetStatus((MotorId_t)APP_VEHICLE_RIGHT_MOTOR, &right);
    l = left.output_permille / 10; r = right.output_permille / 10;
    Record(now,l,r);
    if (!s_oled_ready) {
        if (++s_retry_divider >= 10U) {
            s_retry_divider = 0;
            s_oled_ready = (Oled_Init(&hi2c1) == HAL_OK);
        }
        return;
    }
    VehicleControl_GetStatus(&v);
    Oled_Clear();
    if (VehicleControl_InDirectionSetup()) Ui_DrawWheelSetup(Panel_State());
    else if (Panel_State()->page == PANEL_CAR) Overview(&v,faults,l,r);
    else if (Panel_State()->page == PANEL_PWM) History(&v,now,l,r);
    else Link(&v,faults);
    if (Oled_Update() != HAL_OK) s_oled_ready = 0;
}
