#include "handset_parameters.h"
#include <string.h>
void HandsetParameters_Defaults(StickConfig *p)
{
    memset(p,0,sizeof(*p));
    p->min[0]=HANDSET_AXIS0_MIN_ADC;p->center[0]=HANDSET_AXIS0_CENTER_ADC;p->max[0]=HANDSET_AXIS0_MAX_ADC;
    p->min[1]=HANDSET_AXIS1_MIN_ADC;p->center[1]=HANDSET_AXIS1_CENTER_ADC;p->max[1]=HANDSET_AXIS1_MAX_ADC;
    p->deadband[0]=HANDSET_AXIS0_DEADBAND;p->deadband[1]=HANDSET_AXIS1_DEADBAND;
    p->throttle_axis=HANDSET_THROTTLE_AXIS;p->steer_axis=HANDSET_STEERING_AXIS;
    p->throttle_sign=HANDSET_THROTTLE_SIGN;p->steer_sign=HANDSET_STEERING_SIGN;
    p->steer_gain_percent=HANDSET_DEFAULT_STEER_GAIN;
}
uint8_t HandsetParameters_Validate(const StickConfig *p)
{
    uint8_t i;
    if(!p || p->throttle_axis>1 || p->steer_axis>1 || p->throttle_axis==p->steer_axis ||
       (p->throttle_sign!=1 && p->throttle_sign!=-1) || (p->steer_sign!=1 && p->steer_sign!=-1) ||
       p->response>1 || p->cal_valid>1 ||
       p->steer_gain_percent<HANDSET_STEER_GAIN_MIN || p->steer_gain_percent>HANDSET_STEER_GAIN_MAX ||
       p->steer_gain_percent%HANDSET_STEER_GAIN_STEP) return 0;
    for(i=0;i<2;i++) if(p->min[i]>=p->center[i] || p->center[i]>=p->max[i] || p->max[i]>4095 ||
       p->center[i]-p->min[i]<300 || p->max[i]-p->center[i]<300 || p->deadband[i]>150) return 0;
    return 1;
}
uint8_t HandsetParameters_InputReady(const StickConfig *p)
{
    return HandsetParameters_Validate(p);
}
int16_t Stick_Normalize(uint16_t raw,const StickConfig *p,uint8_t axis,int8_t sign)
{
    int32_t x,m;uint16_t d;
    if(!HandsetParameters_InputReady(p) || axis>1 || raw>4095) return 0;
    x=(int32_t)raw-p->center[axis];
    x=x*1000/(x>=0?p->max[axis]-p->center[axis]:p->center[axis]-p->min[axis]);
    if(x>1000) x=1000;
    if(x< -1000) x=-1000;
    x*=sign;m=x<0?-x:x;d=p->deadband[axis];
    if(m<=d) return 0;
    m=(m-d)*1000/(1000-d);
    if(p->response) m=(m+(int32_t)((int64_t)m*m*m/1000000))/2;
    return (int16_t)(x<0?-m:m);
}

int16_t Stick_SteeringCommand(uint16_t raw,const StickConfig *p)
{
    const int32_t center=APP_VEHICLE_JOYSTICK_DEADBAND;
    const int32_t span=1000-center;
    int16_t steering=Stick_Normalize(raw,p,p->steer_axis,p->steer_sign);
    int32_t magnitude=steering<0?-steering:steering;
    int32_t full_lock=(int32_t)p->steer_gain_percent*10;
    if(magnitude<=center) return steering;
    /* Scale only the moving range. Round up so an off-center command
     * never becomes a neutral frame during a car restart or link recovery. */
    magnitude=center+((magnitude-center)*(full_lock-center)+span-1)/span;
    return (int16_t)(steering<0?-magnitude:magnitude);
}
