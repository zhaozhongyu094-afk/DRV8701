#include "handset_parameters.h"
#include <string.h>
void HandsetParameters_Defaults(StickConfig *p)
{
    memset(p,0,sizeof(*p));p->min[0]=p->min[1]=0;p->center[0]=p->center[1]=2048;
    p->max[0]=p->max[1]=4095;p->deadband[0]=p->deadband[1]=40;
    p->throttle_axis=1;p->steer_axis=0;p->throttle_sign=p->steer_sign=1;
}
uint8_t HandsetParameters_Validate(const StickConfig *p)
{
    uint8_t i;
    if(!p || p->throttle_axis>1 || p->steer_axis>1 || p->throttle_axis==p->steer_axis ||
       (p->throttle_sign!=1 && p->throttle_sign!=-1) || (p->steer_sign!=1 && p->steer_sign!=-1) ||
       p->response>1 || p->cal_valid>1) return 0;
    for(i=0;i<2;i++) if(p->min[i]>=p->center[i] || p->center[i]>=p->max[i] || p->max[i]>4095 ||
       p->center[i]-p->min[i]<300 || p->max[i]-p->center[i]<300 || p->deadband[i]>150) return 0;
    return 1;
}
int16_t Stick_Normalize(uint16_t raw,const StickConfig *p,uint8_t axis,int8_t sign)
{
    int32_t x,m;uint16_t d;
    if(!HandsetParameters_Validate(p) || !p->cal_valid || axis>1 || raw>4095) return 0;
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
