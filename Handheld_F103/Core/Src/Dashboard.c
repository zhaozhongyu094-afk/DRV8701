#include "Dashboard.h"
#include "OLED.h"
#include "handset_config.h"
#include <stdio.h>
#include <string.h>
static void Text(uint8_t x,uint8_t y,const char *s) {OLED_ShowString(x,y,(char *)s,OLED_6X8);}
static void Right(uint8_t y,const char *s)
{uint16_t n=(uint16_t)strlen(s)*6U;Text(n<128?(uint8_t)(128U-n):0,y,s);}
static uint8_t Fresh(const CarReadings *c,uint8_t i,uint32_t now,uint32_t age)
{return (c->seen&(1U<<i)) && now-c->received[i]<=age;}
static const char *State(uint8_t s)
{
    switch(s) {case H_STANDBY:return "STANDBY";case H_ARM_WAIT:return "ARM WAIT";case H_ARMED:return "ARMED";
    case H_DISARM_PENDING:return "WAIT";case H_STOP_PENDING:return "STOP?";case H_LOCKED:return "LOCKED";
    case H_SETTINGS:case H_STICK_CAL:return "SETUP";default:return "WAIT";}
}
static const char *CarMode(uint8_t m)
{static const char * const modes[]={"BOOT","STANDBY","ARM WAIT","REMOTE","MAINT","CAL","LOCKED"};return m<=CP_LOCKED?modes[m]:"--";}
static void Header(const char *title,const char *state)
{Text(0,0,title);Right(0,state);OLED_DrawLine(0,9,127,9);}
static void Fixed(char *out,int32_t milli,const char *unit)
{
    uint32_t mag=milli<0?(uint32_t)(-(milli+1))+1U:(uint32_t)milli;
    if(mag>99999U || (milli<0 && mag>9999U)) snprintf(out,12,"OVR%s",unit);
    else snprintf(out,12,"%s%lu.%02lu%s",milli<0?"-":"",(unsigned long)(mag/1000),(unsigned long)((mag%1000)/10),unit);
}
static void DriveStatus(const HandsetView *v,uint8_t live)
{
    char line[22];const char *message=v->message;
    if(!message || !*message) message=live?"NOT ARMED":"WAIT CAR";
    if(!v->stick.raw_valid) message="ADC ERROR";
    else if(!v->stick.valid) message=APP_REQUIRE_STICK_CALIBRATION?"CAL REQUIRED":"STICK CFG ERROR";
    else if(!live && strcmp(message,"PROTO MISMATCH") && strcmp(message,"WATCHDOG ERROR"))
        message=(v->car.seen&1U)?"STATE STALE":"WAIT CAR";
    /* A fresh STATE proves the application link. It does not grant driving.
     * Keep the reason visible; ACK statistics remain on the LINK page. */
    if(live) snprintf(line,sizeof(line),"LINK %.16s",message);
    else snprintf(line,sizeof(line),"%.21s",message);
    Text(0,56,line);
}
void Dashboard_Draw(const HandsetView *v,uint32_t now)
{
    const CarReadings *c=&v->car;char b[24],p[12];uint8_t i,live,power;
    OLED_Clear();live=Fresh(c,0,now,CP_STATE_AGE_MS);
    power=Fresh(c,2,now,CP_POWER_AGE_MS) && c->power_valid && now-c->received[2]+c->source_age<=CP_POWER_AGE_MS;
    if(v->modal) {
        Header(v->title,"SAFE");for(i=0;i<5;i++) Text(0,(uint8_t)(13U+i*8U),v->lines[i]);Text(0,56,v->footer);return;
    }
    if(v->state==H_STOP_PENDING) {
        Header("REMOTE STOP","WAIT");Text(0,17,"DRIVE INHIBITED");
        Text(0,29,v->message);Text(0,41,"AWAIT CAR ZERO + LOCK");Text(0,56,"CHECK CAR IF NO REPLY");return;
    }
    if(v->page==0) {
        Header("DRIVE 1/3",State(v->state));Text(2,12,"THR");Text(70,12,"STR");
        if(v->stick.valid) {
            snprintf(b,sizeof(b),"%c%d%%",v->stick.throttle<0?'-':'+',v->stick.throttle<0?-v->stick.throttle/10:v->stick.throttle/10);OLED_ShowString(13,23,b,OLED_8X16);
            snprintf(b,sizeof(b),"%c%d%%",v->stick.steering<0?'L':'R',v->stick.steering<0?-v->stick.steering/10:v->stick.steering/10);OLED_ShowString(72,23,b,OLED_8X16);
            OLED_DrawRectangle(1,21,8,23,OLED_UNFILLED);OLED_DrawLine(1,32,8,32);
            if(v->stick.throttle) OLED_DrawRectangle(3,(int16_t)(v->stick.throttle>0?32-v->stick.throttle*10/1000:33),4,(uint8_t)(v->stick.throttle>0?v->stick.throttle*10/1000:-v->stick.throttle*10/1000),OLED_FILLED);
            OLED_DrawLine(70,43,124,43);OLED_DrawLine(97,40,97,45);OLED_DrawLine(97,42,(int16_t)(97+v->stick.steering*26/1000),42);
        } else {Text(8,27,"--");Text(80,27,"--");}
        if(power) {Fixed(p,(int32_t)c->mv,"V");Text(0,47,p);}else Text(0,47,"--V");
        if(live) snprintf(b,sizeof(b),"LIM %u.%u%%",c->limit/10,c->limit%10);else strcpy(b,"LIM --");Right(47,b);
        DriveStatus(v,live);
    } else if(v->page==1) {
        Header("CAR 2/3",live?(c->fault?"FAULT":c->locks?"LOCKED":"LIVE"):"STALE");Text(2,12,"LEFT");Text(76,12,"RIGHT");
        for(i=0;i<2;i++) {
            if(Fresh(c,1,now,CP_WHEELS_AGE_MS)) {
                uint16_t mag=(uint16_t)(c->pwm[i]<0?-c->pwm[i]:c->pwm[i]);
                snprintf(b,sizeof(b),"%c%u.%u%%",c->pwm[i]<0?'-':'+',mag/10,mag%10);
            } else strcpy(b,"--%");
            OLED_ShowString(i?72:2,23,b,OLED_8X16);
            if(Fresh(c,1,now,CP_WHEELS_AGE_MS) && (c->wheel_flags&(1U<<i))) {
                if(c->rpm[i]>9999 || c->rpm[i]<-9999) strcpy(b,"OVR RPM");else snprintf(b,sizeof(b),"%ldRPM",(long)c->rpm[i]);
            } else strcpy(b,"--RPM");Text(i?70:0,40,b);
        }
        if(live) {snprintf(b,sizeof(b),"%s LIM %u%%",c->locks?"LOCK":"READY",c->limit/10);Text(0,48,b);}else Text(0,48,"CAR STATE STALE");
        if(power) {
            int64_t mw=(int64_t)c->mv*c->ma/1000;
            Fixed(p,(int32_t)c->mv,"V");Text(0,56,p);
            Fixed(p,c->ma,"A*");Text(42,56,p);
            if(mw>99999 || mw< -99999) strcpy(p,"OVRW*");else Fixed(p,(int32_t)mw,"W*");Text(84,56,p);
        } else Text(0,56,"--V    --A*    --W*");
    } else {
        Header("LINK 3/3",live?"ONLINE":"NO STATE");
        snprintf(b,sizeof(b),"ACK %u%% N=%u",v->ack_percent,v->ack_count);Text(0,13,b);
        OLED_DrawRectangle(0,23,128,5,OLED_UNFILLED);if(v->ack_count && v->ack_percent) OLED_DrawRectangle(1,24,(uint8_t)(126U*v->ack_percent/100U),3,OLED_FILLED);
        snprintf(b,sizeof(b),"TX RATE %uHZ",v->tx_rate);Text(0,32,b);
        snprintf(b,sizeof(b),"CAR %s",live?CarMode(c->mode):"--");Text(0,40,b);
        if(c->seen&1U) {
            if(now-c->received[0]>99999U) strcpy(b,"STATE AGE >99S");
            else snprintf(b,sizeof(b),"STATE AGE %luMS",(unsigned long)(now-c->received[0]));
        } else strcpy(b,"STATE AGE --");
        Text(0,48,b);
        Text(0,56,v->state==H_LOCKED?v->message:"V2 32B / NO RSSI");
    }
}
