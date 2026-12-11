#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "car_protocol_v2.h"
#include "handset_parameters.h"
static void protocol(void)
{
    CpFrame f,g;uint8_t w[32],i;
    Cp_Init(&f,CP_DRIVE,0x12345678UL,0,0xFFFFFFFFUL,0);
    f.flags=1;Cp_Put16(f.payload,(uint16_t)-1000);Cp_Put16(f.payload+2,1000);Cp_Put16(f.payload+4,75);
    Cp_Encode(w,&f);
    assert(w[0]==0xD7 && w[1]==3 && w[4]==0x78 && w[7]==0x12 && w[20]==0x18 && w[21]==0xFC);
    assert(Cp_Decode(&g,w,32));assert(g.sender_boot==f.sender_boot && !g.aux && !g.receiver_boot);
    assert((int16_t)Cp_Get16(g.payload)==-1000 && Cp_Get16(g.payload+2)==1000);
    for(i=0;i<32;i++) {uint8_t old=w[i];
        if(i==0 || i==1 || i==2 || i==3 || i>=26) {w[i]=0xFF;assert(!Cp_Decode(&g,w,32));w[i]=old;}
    }
    for(i=0;i<32;i++) assert(!Cp_Decode(&g,w,i));
    Cp_Put16(w+20,1001);assert(!Cp_Decode(&g,w,32));Cp_Put16(w+20,(uint16_t)-1001);assert(!Cp_Decode(&g,w,32));
    Cp_Put16(w+20,0);Cp_Put16(w+24,76);assert(!Cp_Decode(&g,w,32));
    Cp_Put16(w+24,0);Cp_Put32(w+16,1);assert(!Cp_Decode(&g,w,32));
    Cp_Put32(w+16,0);Cp_Put32(w+8,3);assert(!Cp_Decode(&g,w,32));
    Cp_Put32(w+8,0);Cp_Put32(w+4,0);assert(!Cp_Decode(&g,w,32));
    Cp_Init(&f,CP_PAUSE,1,0,1,0);Cp_Encode(w,&f);assert(Cp_Decode(&g,w,32));w[25]=1;assert(!Cp_Decode(&g,w,32));
    Cp_Init(&f,CP_STOP,1,0,1,0);f.payload[0]=1;Cp_Encode(w,&f);assert(Cp_Decode(&g,w,32));w[20]=0;assert(!Cp_Decode(&g,w,32));
    Cp_Init(&f,CP_LIMIT_SET,1,2,1,0);Cp_Put16(f.payload,500);Cp_Encode(w,&f);assert(Cp_Decode(&g,w,32));Cp_Put16(w+20,501);assert(!Cp_Decode(&g,w,32));
    Cp_Put16(w+20,500);Cp_Put32(w+8,0);assert(!Cp_Decode(&g,w,32));
    Cp_Init(&f,CP_POWER,2,1,1,0);f.payload[10]=2;Cp_Encode(w,&f);assert(Cp_Decode(&g,w,32));
    w[30]=3;assert(!Cp_Decode(&g,w,32));w[30]=0;w[31]=1;assert(!Cp_Decode(&g,w,32));
    Cp_Init(&f,CP_STATE,2,1,9,UINT32_MAX);f.payload[0]=CP_STANDBY;Cp_Put16(f.payload+4,300);Cp_Put16(f.payload+10,3);Cp_Encode(w,&f);assert(Cp_Decode(&g,w,32));w[31]=1;assert(!Cp_Decode(&g,w,32));
    assert(Cp_SeqNewer(0,0xFFFFFFFFUL));assert(!Cp_SeqNewer(1,1));assert(!Cp_SeqNewer(0xFFFFFFFFUL,0));assert(!Cp_SeqNewer(0x80000000UL,0));
    assert(Cp_Crc32("123456789",9)==0xCBF43926UL);
}
static void stick(void)
{
    StickConfig p;int32_t raw,last=-1001,v;HandsetParameters_Defaults(&p);
    assert(HandsetParameters_Validate(&p));assert(!p.cal_valid);
    assert(HandsetParameters_InputReady(&p));
    assert(Stick_Normalize(4095,&p,0,1)==1000);
    p.cal_valid=1;assert(Stick_Normalize(0,&p,0,1)==-1000);assert(Stick_Normalize(4095,&p,0,1)==1000);assert(!Stick_Normalize(2048,&p,0,1));
    for(raw=0;raw<=4095;raw++) {v=Stick_Normalize((uint16_t)raw,&p,0,1);assert(v>=-1000 && v<=1000 && v>=last);last=v;assert(v==-Stick_Normalize((uint16_t)raw,&p,0,-1));}
    p.response=1;last=-1001;
    for(raw=0;raw<=4095;raw++) {v=Stick_Normalize((uint16_t)raw,&p,0,1);assert(v>=last && v>=-1000 && v<=1000);last=v;}
    p.max[0]=p.center[0]+299;assert(!HandsetParameters_Validate(&p));assert(!HandsetParameters_InputReady(&p));assert(!Stick_Normalize(4095,&p,0,1));p.max[0]=4095;p.deadband[0]=151;assert(!HandsetParameters_Validate(&p));p.deadband[0]=40;p.throttle_axis=p.steer_axis;assert(!HandsetParameters_Validate(&p));
}
static void factory_neutral(void)
{
    StickConfig p;uint16_t raw;
    HandsetParameters_Defaults(&p);
    assert(!p.cal_valid);
    /* The original PA3/PA5 joystick code treated these complete ADC ranges as
     * neutral. Factory presets must retain them, including off-center rests. */
    p.cal_valid=1;
    for(raw=1851;raw<=2150;raw++) assert(Stick_Normalize(raw,&p,0,1)==0);
    for(raw=1951;raw<=2150;raw++) assert(Stick_Normalize(raw,&p,1,1)==0);
    assert(Stick_Normalize(1800,&p,0,1)<0);
    assert(Stick_Normalize(2250,&p,0,1)>0);
    assert(Stick_Normalize(1850,&p,1,1)<0);
    assert(Stick_Normalize(2250,&p,1,1)>0);
}
static void steering_gain(void)
{
    StickConfig p;int percent,raw;int16_t before,after,last;
    HandsetParameters_Defaults(&p);
    p.steer_axis=1;p.throttle_axis=0;
    for(percent=20;percent<=100;percent+=5) {
        p.steer_gain_percent=(uint8_t)percent;last=-1001;
        for(raw=0;raw<=4095;raw++) {
            p.steer_sign=1;
            before=Stick_Normalize((uint16_t)raw,&p,1,1);
            after=Stick_SteeringCommand((uint16_t)raw,&p);
            assert(after>=last && after>=-10*percent && after<=10*percent);
            if(before>40) assert(after>40 && after<=before);
            else if(before< -40) assert(after< -40 && after>=before);
            else assert(after==before);
            if(percent==100) assert(after==before);
            if(raw==0 || raw==4095) assert(after==(raw?10:-10)*percent);
            p.steer_sign=-1;
            assert(Stick_SteeringCommand((uint16_t)raw,&p)==-after);
            last=after;
        }
    }
}
int main(void) {protocol();factory_neutral();stick();steering_gain();puts("PASS protocol, normalization and steering gain: all ADC codes, neutral boundaries and full lock");return 0;}
