#ifndef HANDSET_DASHBOARD_H
#define HANDSET_DASHBOARD_H
#include <stdint.h>
#include "car_telemetry.h"
#include "Rocker.h"
#include "NRF24L01.h"

/* Local UI and transmission states. The car reports its actual mode separately. */
enum { H_WAIT=0, H_CENTER=1, H_DRIVE=3, H_STOP_PENDING=5,
       H_STOPPED=6, H_SETTINGS=7, H_STICK_CAL=8 };
typedef struct {
    uint32_t boot,revision,control_age,received[5]; /* STATE, WHEELS, 5V, VHV, VMT */
    uint8_t seen,mode,fault,wheel_flags,power_valid;
    uint16_t locks,limit,status;
    int16_t pwm[2];
    int32_t rpm[2],ma[3];
    uint32_t mv[3];
    uint16_t source_age[3];
} CarReadings;
typedef struct {
    uint8_t page,state,ack_count,ack_percent,modal,detail,watchdog_ready;
    uint16_t tx_rate;
    uint32_t reset_flags,rejected,watchdog_feeds;
    HandsetRadioStats radio;
    const char *message;
    char title[22],lines[5][22],footer[22];
    StickSample stick;
    CarReadings car;
} HandsetView;
void Dashboard_Draw(const HandsetView *v,uint32_t now);
#endif
