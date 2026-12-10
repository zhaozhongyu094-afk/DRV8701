#include "Dashboard.h"
#include "OLED.h"
#include "handset_config.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Exercise the real dashboard with the firmware's actual bitmap fonts.
 * The optional output directory receives native 128x64 PGM review frames. */
static unsigned char pixels[64][128];
static struct { int x,y,w,h;char text[64]; } labels[32];
static unsigned label_count;
static const char *output_dir;

static void Point(int x,int y)
{assert(x>=0 && x<128 && y>=0 && y<64);pixels[y][x]=255;}
void OLED_Clear(void) {memset(pixels,0,sizeof(pixels));label_count=0;}
void OLED_ShowString(int16_t x,int16_t y,char *text,uint8_t font)
{
    size_t n=strlen(text),i;unsigned xx,yy,height=font==OLED_8X16?16:8,j;
    assert(font==OLED_6X8 || font==OLED_8X16);
    assert(x>=0 && y>=0 && x+(int)n*font<=128 && y+(int)height<=64);
    if(!n) return;
    assert(label_count<32 && n<sizeof(labels[0].text));
    for(j=0;j<label_count;j++)
        assert(x+(int)n*font<=labels[j].x || x>=labels[j].x+labels[j].w ||
               y+(int)height<=labels[j].y || y>=labels[j].y+labels[j].h);
    labels[label_count].x=x;labels[label_count].y=y;labels[label_count].w=(int)n*font;
    labels[label_count].h=(int)height;strcpy(labels[label_count++].text,text);
    for(i=0;i<n;i++) {
        const uint8_t *glyph;
        assert(text[i]>=' ' && text[i]<='~');
        glyph=font==OLED_8X16?OLED_F8x16[(unsigned char)text[i]-' ']:OLED_F6x8[(unsigned char)text[i]-' '];
        for(yy=0;yy<height;yy++) for(xx=0;xx<font;xx++)
            if(glyph[(yy/8)*font+xx]&(1U<<(yy%8))) Point(x+(int)i*font+(int)xx,y+(int)yy);
    }
}
void OLED_DrawLine(int16_t x0,int16_t y0,int16_t x1,int16_t y1)
{
    int dx=abs(x1-x0),sx=x0<x1?1:-1,dy=-abs(y1-y0),sy=y0<y1?1:-1,err=dx+dy;
    for(;;) {int e2;Point(x0,y0);if(x0==x1 && y0==y1) break;e2=2*err;
        if(e2>=dy) {err+=dy;x0=(int16_t)(x0+sx);}if(e2<=dx) {err+=dx;y0=(int16_t)(y0+sy);}}
}
void OLED_DrawRectangle(int16_t x,int16_t y,uint8_t width,uint8_t height,uint8_t filled)
{
    int xx,yy;
    if(!width || !height) return;
    assert(x>=0 && y>=0 && x+width<=128 && y+height<=64);
    for(yy=y;yy<y+height;yy++) for(xx=x;xx<x+width;xx++)
        if(filled || xx==x || xx==x+width-1 || yy==y || yy==y+height-1) Point(xx,yy);
}
static int Has(const char *text,int y)
{
    unsigned i;for(i=0;i<label_count;i++) if(labels[i].y==y && !strcmp(labels[i].text,text)) return 1;
    return 0;
}
static void Render(const char *name,const HandsetView *v,const char *footer)
{
    Dashboard_Draw(v,1000);
    if(footer) assert(Has(footer,56));
    if(output_dir) {
        char path[512];FILE *out;
        snprintf(path,sizeof(path),"%s/%s.pgm",output_dir,name);out=fopen(path,"wb");assert(out);
        assert(fprintf(out,"P5\n128 64\n255\n")>0);
        assert(fwrite(pixels,1,sizeof(pixels),out)==sizeof(pixels));assert(!fclose(out));
    }
}
int main(int argc,char **argv)
{
    HandsetView v;unsigned i;
    output_dir=argc>1?argv[1]:NULL;
    memset(&v,0,sizeof(v));v.car.seen=31;
    for(i=0;i<5;i++) v.car.received[i]=1000;
    v.car.mode=CP_STANDBY;v.car.limit=300;v.car.power_valid=7;
    v.car.mv[0]=5000;v.car.mv[1]=12400;v.car.mv[2]=12000;
    v.car.ma[0]=210;v.car.ma[1]=1123;v.car.ma[2]=1234;
    v.stick.valid=v.stick.raw_valid=1;v.ack_count=100;v.ack_percent=100;v.tx_rate=50;
    v.radio.ready=1;v.state=H_CENTER;Render("center_sticks",&v,"CENTER STICKS");
    v.state=H_DRIVE;Render("standby",&v,"CENTER FOR CAR");
    v.car.mode=CP_REMOTE;v.stick.throttle=-1000;v.stick.steering=1000;
    Render("drive",&v,"LOCAL INPUT");assert(Has("REMOTE",0));
    v.car.received[0]=0;Render("stale_state",&v,"LOCAL TX / NO STATE");assert(Has("STALE",0));
    v.car.seen=0;Render("no_car",&v,"LOCAL TX / NO STATE");assert(Has("NO STATE",0));
    v.car.seen=31;v.car.received[0]=1000;v.stick.raw_valid=0;
    Render("adc_failure",&v,"ADC ERROR / PAUSE");
    v.stick.raw_valid=1;v.stick.valid=0;Render("invalid_config",&v,"CFG ERROR / PAUSE");
    v.stick.valid=1;v.car.mode=CP_LOCKED;v.car.locks=2;Render("car_locked",&v,"CHECK CAR");
    v.state=H_STOP_PENDING;v.message="STOP UNCONFIRMED";Render("pending_stop",&v,NULL);
    v.state=H_STOPPED;v.car.status=CP_STATUS_OUTPUT_ZERO;
    Render("stop_confirmed",&v,NULL);assert(Has("STOP CONFIRMED",29));
    v.car.received[0]=0;Render("stop_offline",&v,NULL);assert(Has("LAST STATE LOCKED",29));
    v.car.received[0]=1000;v.car.mode=CP_STANDBY;v.car.locks=0;
    Render("stop_release_check",&v,NULL);assert(!Has("STOP CONFIRMED",29) && Has("VERIFY STANDBY",41));
    v.car.received[0]=0;Render("stop_release_stale",&v,NULL);
    assert(!Has("LAST STATE LOCKED",29));v.car.received[0]=1000;
    v.car.mode=CP_LOCKED;v.car.locks=4;v.car.fault=1;Render("stop_fault",&v,NULL);
    assert(!Has("STOP CONFIRMED",29));v.car.fault=0;
    v.state=H_DRIVE;v.car.locks=0;v.car.mode=CP_REMOTE;
    v.page=2;v.car.control_age=14;Render("link",&v,"K1 HOLD: RADIO DIAG");
    assert(Has("ACK 100% N=100",13) && Has("CTRL AGE 14MS",37));
    v.car.control_age=UINT32_MAX;Render("link_no_control",&v,NULL);assert(Has("CTRL AGE --",37));
    v.detail=1;v.radio.max_rt=v.radio.timeouts=v.radio.spi_errors=v.radio.recoveries=UINT32_MAX;
    v.watchdog_feeds=v.reset_flags=v.rejected=UINT32_MAX;Render("diagnostics",&v,NULL);
    v.page=1;v.car.pwm[0]=-500;v.car.pwm[1]=500;v.car.rpm[0]=-9999;v.car.rpm[1]=9999;v.car.wheel_flags=3;
    Render("wheel_power",&v,NULL);assert(Has("5.00",39) && Has("12.40",47) && Has("12.00",55));
    v.car.source_age[1]=900;v.car.received[3]=899;v.car.received[0]=0;
    Render("partial_power",&v,NULL);assert(Has("--",47) && Has("5.00",39) && Has("12.00",55));
    v.car.mv[2]=1000000;v.car.ma[2]=INT32_MIN;v.car.ma[0]=INT32_MAX;
    Render("power_overflow",&v,NULL);assert(Has("OVR",55) && Has("OVR",39));
    v.modal=1;strcpy(v.title,"STICK CAL 8/8");strcpy(v.footer,"K1 HOLD:OK BOTH:EXIT");
    for(i=0;i<5;i++) strcpy(v.lines[i],"123456789012345678901");
    Render("modal_bounds",&v,NULL);
    puts("PASS dashboard: actual-font 128x64 text bounds, telemetry independent of control, channel freshness, overflow, radio and watchdog diagnostics");
    return 0;
}
