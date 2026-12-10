#ifndef WHEEL_CALIBRATION_H
#define WHEEL_CALIBRATION_H
#include <stdint.h>
#include "parameters.h"
#include "vehicle_control.h"
typedef enum {
    CAL_IDLE=0, CAL_SAFE, CAL_L_READY, CAL_L_PULSE, CAL_L_SETTLE,
    CAL_L_WHICH, CAL_L_DIR, CAL_R_READY, CAL_R_PULSE, CAL_R_SETTLE,
    CAL_R_WHICH, CAL_R_DIR, CAL_REVIEW_MAP, CAL_ENC_L_READY,
    CAL_ENC_L_RECORD, CAL_ENC_L_RESULT, CAL_ENC_R_READY,
    CAL_ENC_R_RECORD, CAL_ENC_R_RESULT, CAL_REVIEW_ALL, CAL_SAVE,
    CAL_DONE, CAL_CHECK, CAL_ABORT
} WheelCalibrationState_t;
/* WHICH: LEFT=0 RIGHT=1 NONE=2 BOTH=3 UNSURE=4; DIR: FWD=0 REV=1 UNSURE=2.
 * REVIEW_MAP: ENC=0 SKIP=1; REVIEW_ALL: APPLY=0 CANCEL=1;
 * SAVE: SAVE=0 LATER=1; CHECK: RETRY=0 EXIT=1; other confirms ignore choice. */
typedef struct {
    WheelCalibrationState_t state;
    AppParameters_t candidate;
    uint8_t turns, left_ok, right_ok, save_error, applied, error;
    int32_t delta[2];
    uint32_t pulse_remaining_ms;
} WheelCalibrationStatus_t;
void WheelCalibration_Init(void);
ControlResult_t WheelCalibration_Begin(void);
void WheelCalibration_Task10ms(void);
ControlResult_t WheelCalibration_Confirm(uint8_t choice);
void WheelCalibration_AdjustTurns(int8_t delta);
void WheelCalibration_Cancel(void);
void WheelCalibration_Close(void);
void WheelCalibration_GetStatus(WheelCalibrationStatus_t *out);
uint8_t WheelCalibration_Active(void);
/* Internal guard against calls that bypass the guided step. */
uint8_t WheelCalibration_PulseAuthorized(uint8_t motor, int16_t duty);
uint8_t WheelCalibration_CandidateAuthorized(const AppParameters_t *candidate);
#endif
