#ifndef HANDSET_DASHBOARD_H
#define HANDSET_DASHBOARD_H
#include <stdint.h>
#include "car_telemetry.h"

typedef struct {
    uint32_t received[CAR_TELEM_FIELDS];
    uint16_t word[CAR_TELEM_FIELDS];
    uint8_t seen;
} CarReadings;

void Dashboard_Draw(uint8_t page, int8_t throttle, int8_t steer,
                    uint8_t acknowledged, const CarReadings *car, uint32_t now);
#endif
