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
static const char *CarMode(const CarReadings *c,uint8_t live)
{
    static const char * const modes[]={"BOOT","STANDBY","--","REMOTE","MAINT","CAL","LOCKED"};
    if(!live) return (c->seen&1U)?"STALE":"NO STATE";
    if(c->fault) return "FAULT";
    if(c->locks) return "LOCKED";
    return c->mode<=CP_LOCKED?modes[c->mode]:"--";
}
static void Header(const char *title,const char *state)
{Text(0,0,title);Right(0,state);OLED_DrawLine(0,9,127,9);}
static uint8_t RailLive(const CarReadings *c,uint8_t rail,uint32_t now)
{
    return Fresh(c,2U+rail,now,CP_POWER_AGE_MS) && (c->power_valid&(1U<<rail)) &&
           now-c->received[2U+rail]+c->source_age[rail]<=CP_POWER_AGE_MS;
}
/* A five-character numeric cell. Preserve the sign and mark overflow. */
static void Fixed(char *out,int64_t milli)
{
    uint32_t mag;
    if(milli>99999 || milli< -9999) {strcpy(out,"OVR");return;}
    mag=(uint32_t)(milli<0?-milli:milli);
    snprintf(out,12,"%s%lu.%02lu",milli<0?"-":"",(unsigned long)(mag/1000),(unsigned long)((mag%1000)/10));
}
static void CarPage(const CarReadings *c,uint32_t now,uint8_t live)
{
    static const char * const names[]={"5V","VHV","VMT"};
    uint8_t i,y,wheels=Fresh(c,1,now,CP_WHEELS_AGE_MS);
    char b[24],val[12];
    Header("CAR 2/3",CarMode(c,live));
    for(i=0;i<2;i++) {
        if(wheels) {
            uint16_t mag=(uint16_t)(c->pwm[i]<0?-c->pwm[i]:c->pwm[i]);
            snprintf(b,sizeof(b),"%c %c%u.%u%%",i?'R':'L',c->pwm[i]<0?'-':'+',mag/10,mag%10);
        } else strcpy(b,i?"R --%":"L --%");
        Text(i?68:0,12,b);
        if(wheels && (c->wheel_flags&(1U<<i))) {
            if(c->rpm[i]>9999 || c->rpm[i]<-9999) strcpy(b,"OVR RPM");
            else snprintf(b,sizeof(b),"%ldRPM",(long)c->rpm[i]);
        } else strcpy(b,"--RPM");
        Text(i?68:0,20,b);
    }
    OLED_DrawLine(0,28,127,28);
    Text(0,30,"BUS");Text(24,30,"V");Text(60,30,"A*");Text(96,30,"W*");
    for(i=0;i<3;i++) {
        y=(uint8_t)(39U+i*8U);Text(0,y,names[i]);
        if(RailLive(c,i,now)) {
            Fixed(val,c->mv[i]);Text(24,y,val);
            Fixed(val,c->ma[i]);Text(60,y,val);
            Fixed(val,(int64_t)c->mv[i]*c->ma[i]/1000);Text(96,y,val);
        } else {Text(24,y,"--");Text(60,y,"--");Text(96,y,"--");}
    }
}
static void Age(uint8_t y,const char *label,uint32_t age)
{
    char b[22];
    if(age==UINT32_MAX) snprintf(b,sizeof(b),"%s --",label);
    else if(age>99999U) snprintf(b,sizeof(b),"%s >99S",label);
    else snprintf(b,sizeof(b),"%s %luMS",label,(unsigned long)age);
    Text(0,y,b);
}
static void LinkPage(const HandsetView *v,uint32_t now,uint8_t live)
{
    const CarReadings *c=&v->car;
    uint32_t delta=now-c->received[0];
    char b[24];
    if(v->detail) {
        Header("RADIO V3",v->radio.ready?"READY":"RETRY");
        snprintf(b,sizeof(b),"MAX RT %lu",(unsigned long)v->radio.max_rt);Text(0,13,b);
        snprintf(b,sizeof(b),"TIMEOUT %lu",(unsigned long)v->radio.timeouts);Text(0,21,b);
        snprintf(b,sizeof(b),"SPI ERR %lu",(unsigned long)v->radio.spi_errors);Text(0,29,b);
        snprintf(b,sizeof(b),"REINIT %lu",(unsigned long)v->radio.recoveries);Text(0,37,b);
        snprintf(b,sizeof(b),"REJECT %lu",(unsigned long)v->rejected);Text(0,45,b);
        snprintf(b,sizeof(b),"RST %02lX WD %s %lu",(unsigned long)(v->reset_flags>>24),
                 v->watchdog_ready?"OK":"ERR",(unsigned long)(v->watchdog_feeds%1000000U));
        Text(0,56,b);
        return;
    }
    Header("LINK 3/3",CarMode(c,live));
    if(v->ack_count) snprintf(b,sizeof(b),"ACK %u%% N=%u",v->ack_percent,v->ack_count);
    else strcpy(b,"ACK --");
    Text(0,13,b);
    snprintf(b,sizeof(b),"TX %uHZ  RF %s",v->tx_rate,v->radio.ready?"OK":"RETRY");Text(0,21,b);
    Age(29,"STATE AGE",(c->seen&1U)?delta:UINT32_MAX);
    Age(37,"CTRL AGE",live && c->control_age<UINT32_MAX-delta?c->control_age+delta:UINT32_MAX);
    Age(45,"ADC AGE",v->stick.raw_valid?v->stick.age_ms:UINT32_MAX);
    Text(0,56,"K1 HOLD: RADIO DIAG");
}
void Dashboard_Draw(const HandsetView *v,uint32_t now)
{
    const CarReadings *c=&v->car;
    char b[24],p[12];
    uint8_t i,live=Fresh(c,0,now,CP_STATE_AGE_MS);
    OLED_Clear();
    if(v->modal) {
        Header(v->title,"PAUSE");
        for(i=0;i<5;i++) Text(0,(uint8_t)(13U+i*8U),v->lines[i]);
        Text(0,56,v->footer);return;
    }
    if(v->state==H_STOP_PENDING || v->state==H_STOPPED) {
        Header("REMOTE STOP",live?"STATE":"OFFLINE");
        Text(0,17,"DRIVE PAUSED");
        if(v->state==H_STOP_PENDING) {
            Text(0,29,v->message);Text(0,41,"CHECK CAR ZERO + LOCK");
        } else if(c->mode==CP_LOCKED && (c->locks&2U) && (c->status&CP_STATUS_OUTPUT_ZERO)) {
            Text(0,29,live?"STOP CONFIRMED":"LAST STATE LOCKED");
            Text(0,41,live?"UNLOCK ON CAR":"CHECK CAR");
        } else {
            Text(0,29,live?CarMode(c,live):"STATE STALE");
            Text(0,41,live && c->mode==CP_STANDBY && !c->locks && !c->fault &&
                 (c->status&CP_STATUS_OUTPUT_ZERO)?"VERIFY STANDBY":"CHECK CAR");
        }
        Text(0,56,"CENTER AFTER UNLOCK");return;
    }
    if(v->page==0) {
        Header("DRIVE 1/3",CarMode(c,live));Text(2,12,"THR");Text(70,12,"STR");
        if(v->stick.valid && v->stick.raw_valid) {
            snprintf(b,sizeof(b),"%c%d%%",v->stick.throttle<0?'-':'+',v->stick.throttle<0?-v->stick.throttle/10:v->stick.throttle/10);OLED_ShowString(13,23,b,OLED_8X16);
            snprintf(b,sizeof(b),"%c%d%%",v->stick.steering<0?'L':'R',v->stick.steering<0?-v->stick.steering/10:v->stick.steering/10);OLED_ShowString(72,23,b,OLED_8X16);
            OLED_DrawRectangle(1,21,8,23,OLED_UNFILLED);OLED_DrawLine(1,32,8,32);
            if(v->stick.throttle) OLED_DrawRectangle(3,(int16_t)(v->stick.throttle>0?32-v->stick.throttle*10/1000:33),4,(uint8_t)(v->stick.throttle>0?v->stick.throttle*10/1000:-v->stick.throttle*10/1000),OLED_FILLED);
            OLED_DrawLine(70,43,124,43);OLED_DrawLine(97,40,97,45);OLED_DrawLine(97,42,(int16_t)(97+v->stick.steering*26/1000),42);
        } else {Text(8,27,"--");Text(80,27,"--");}
        if(RailLive(c,2,now)) {Fixed(p,c->mv[2]);snprintf(b,sizeof(b),"VMT %sV",p);Text(0,47,b);}
        else Text(0,47,"VMT --");
        if(live) snprintf(b,sizeof(b),"LIM %u.%u%%",c->limit/10,c->limit%10);else strcpy(b,"LIM --");
        Right(47,b);
        if(!v->stick.raw_valid) Text(0,56,"ADC ERROR / PAUSE");
        else if(!v->stick.valid) Text(0,56,"CFG ERROR / PAUSE");
        else if(v->state==H_CENTER) Text(0,56,"CENTER STICKS");
        else if(!v->radio.ready) Text(0,56,"RADIO RETRY");
        else if(live && (c->fault || c->locks)) Text(0,56,"CHECK CAR");
        else if(live && !c->limit) Text(0,56,"CAR LIMIT ZERO");
        else if(live && c->mode==CP_STANDBY) Text(0,56,"CENTER FOR CAR");
        else Text(0,56,live?"LOCAL INPUT":"LOCAL TX / NO STATE");
    } else if(v->page==1) CarPage(c,now,live);
    else LinkPage(v,now,live);
}
