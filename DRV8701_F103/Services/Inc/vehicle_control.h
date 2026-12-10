#ifndef VEHICLE_CONTROL_H
#define VEHICLE_CONTROL_H
#include <stdint.h>

typedef enum {
    VEHICLE_MODE_BOOT=0, VEHICLE_MODE_STANDBY=1, VEHICLE_MODE_ARM_WAIT=2,
    VEHICLE_MODE_REMOTE=3, VEHICLE_MODE_MAINT=4, VEHICLE_MODE_CAL=5,
    VEHICLE_MODE_LOCKED=6
} VehicleMode_t;
#define VEHICLE_MODE_LOCAL VEHICLE_MODE_STANDBY

typedef enum {
    CONTROL_OK=0, CONTROL_PENDING=1, CONTROL_DENIED_MODE=2,
    CONTROL_DENIED_FAULT=3, CONTROL_DENIED_CENTER=4, CONTROL_DENIED_CONFIG=5,
    CONTROL_RANGE=6, CONTROL_REV_CONFLICT=7, CONTROL_SAVE_ERROR=8,
    CONTROL_UNSUPPORTED=9
} ControlResult_t;
#define VEHICLE_STOP_KEY       0x0001U
#define VEHICLE_STOP_REMOTE    0x0002U
#define VEHICLE_STOP_FAULT     0x0004U
#define VEHICLE_STOP_LINK      0x0008U
#define VEHICLE_STOP_OVERRUN   0x0010U
#define VEHICLE_STOP_CONFIG    0x0020U
#define VEHICLE_STOP_CAL_EXIT  0x0040U
#define VEHICLE_STOP_CAL_ABORT 0x0080U
#define VEHICLE_STOP_INPUT     0x0100U

typedef struct {
    VehicleMode_t mode;
    int16_t throttle, steering;
    int16_t left_output, right_output; /* actual, vehicle-forward sign */
    uint16_t speed_limit, link_age_ms, lock_mask;
    uint8_t link_lost, estop_latched, output_zero, wheel_verified;
    uint32_t session, config_revision;
} VehicleStatus_t;
void VehicleControl_Init(void);
void VehicleControl_Task10ms(void);
/* Bounded ISR-safe safety guard; call every 1 ms independently of UI/radio. */
void VehicleControl_SafetyTick1ms(void);
ControlResult_t VehicleControl_RequestArm(void);
void VehicleControl_RequestDisarm(void);
ControlResult_t VehicleControl_AcceptDrive(uint32_t session, uint32_t seq,
    int16_t throttle, int16_t steering, uint16_t sample_age_ms, uint8_t adc_valid);
uint32_t VehicleControl_GetSession(void);
/* Protocol parser calls this when rejecting a current-peer DRIVE. */
void VehicleControl_InvalidateArmNeutral(void);
void VehicleControl_RequestStop(uint16_t reason);
ControlResult_t VehicleControl_RequestUnlock(void);
ControlResult_t VehicleControl_RequestLimit(uint16_t permille, uint32_t expected_revision,
                                          uint8_t remote_request);
ControlResult_t VehicleControl_RequestSave(uint32_t expected_revision);
ControlResult_t VehicleControl_BeginMaintenance(void);
void VehicleControl_EndMaintenance(void);
ControlResult_t VehicleControl_BeginCalibration(void);
void VehicleControl_EndCalibration(uint8_t aborted);
ControlResult_t VehicleControl_CalibrationPulse(uint8_t physical_motor, int16_t duty);
void VehicleControl_EndPulse(void);
uint8_t VehicleControl_PulseActive(void);
uint8_t VehicleControl_OutputAllowed(uint8_t physical_motor);
uint16_t VehicleControl_OutputLimit(void);
uint8_t VehicleControl_CanEditConfiguration(void);
uint8_t VehicleControl_CanSave(void);
uint8_t VehicleControl_IsCentered(void);
void VehicleControl_GetStatus(VehicleStatus_t *status);
uint8_t VehicleControl_IsRemoteLinkOk(void);
uint8_t VehicleControl_IsEmergencyStopped(void);
/* Compatibility stop helpers never acquire motion permission. */
void VehicleControl_Stop(void);
void VehicleControl_EmergencyStop(void);
void VehicleControl_ClearEmergencyStop(void);
void VehicleControl_EnterLocal(void);
uint8_t VehicleControl_InDirectionSetup(void);
uint8_t VehicleControl_WaitingForNeutral(void);
#endif
