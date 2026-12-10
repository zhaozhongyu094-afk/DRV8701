#ifndef HANDSET_DASHBOARD_H
#define HANDSET_DASHBOARD_H
#include <stdint.h>
#include "car_telemetry.h"
#include "Rocker.h"
enum { H_WAIT,H_STANDBY,H_ARM_WAIT,H_ARMED,H_DISARM_PENDING,H_STOP_PENDING,H_LOCKED,H_SETTINGS,H_STICK_CAL };
typedef struct {
    uint32_t boot,session,revision,received[3];
    uint8_t seen,mode,fault,wheel_flags,power_valid;
    uint16_t locks,limit,status;
    int16_t pwm[2];int32_t rpm[2],ma;uint32_t mv;
    uint16_t source_age;
} CarReadings;
typedef struct {
    uint8_t page,state,ack_count,ack_percent,modal;
    uint16_t tx_rate;
    const char *message;
    char title[22],lines[5][22],footer[22];
    StickSample stick;
    CarReadings car;
} HandsetView;
void Dashboard_Draw(const HandsetView *v,uint32_t now);
#endif
