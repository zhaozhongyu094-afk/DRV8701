#ifndef VEHICLE_CONTROL_H
#define VEHICLE_CONTROL_H

#include <stdint.h>

typedef enum
{
    VEHICLE_MODE_LOCAL = 0,
    VEHICLE_MODE_REMOTE
} VehicleMode_t;

typedef struct
{
    VehicleMode_t mode;
    int16_t throttle;
    int16_t steering;
    int16_t left_output;
    int16_t right_output;
    uint16_t speed_limit;
    uint16_t link_age_ms;
    uint8_t link_lost;
    uint8_t estop_latched;
} VehicleStatus_t;

void VehicleControl_Init(void);
void VehicleControl_Task10ms(void);
void VehicleControl_EnterLocal(void);
void VehicleControl_SetDirectionSetup(uint8_t active);
uint8_t VehicleControl_InDirectionSetup(void);
uint8_t VehicleControl_WaitingForNeutral(void);
uint8_t VehicleControl_DecodeJoystick(const uint8_t *payload, uint8_t length, int16_t *throttle, int16_t *steering);
uint8_t VehicleControl_SetRemoteCommand(int16_t throttle, int16_t steering);
uint8_t VehicleControl_SetJoystickPacket(const uint8_t *payload, uint8_t length);
/* Source compatibility with 1.2 callers. */
#define VehicleControl_SetBoatPacket VehicleControl_SetJoystickPacket
void VehicleControl_Stop(void);
void VehicleControl_EmergencyStop(void);
void VehicleControl_ClearEmergencyStop(void);
void VehicleControl_SetSpeedLimit(uint16_t permille);
void VehicleControl_GetStatus(VehicleStatus_t *status);
uint8_t VehicleControl_IsRemoteLinkOk(void);
uint8_t VehicleControl_IsEmergencyStopped(void);

#endif
