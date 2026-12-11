#ifndef HANDSET_PARAMETERS_H
#define HANDSET_PARAMETERS_H
#include <stdint.h>
#include "handset_config.h"
typedef struct {
    uint16_t min[2],center[2],max[2],deadband[2];
    uint8_t throttle_axis,steer_axis;
    int8_t throttle_sign,steer_sign;
    uint8_t response,cal_valid,steer_gain_percent;
} StickConfig;
void HandsetParameters_Init(void);
void HandsetParameters_Defaults(StickConfig *p);
uint8_t HandsetParameters_Validate(const StickConfig *p);
uint8_t HandsetParameters_InputReady(const StickConfig *p);
const StickConfig *HandsetParameters_Get(void);
uint8_t HandsetParameters_Apply(const StickConfig *p);
uint8_t HandsetParameters_Save(void);
uint8_t HandsetParameters_Dirty(void);
int16_t Stick_Normalize(uint16_t raw,const StickConfig *p,uint8_t axis,int8_t sign);
int16_t Stick_SteeringCommand(uint16_t raw,const StickConfig *p);
#endif
