#include "panel.h"
#include "app_config.h"
#include "bsp_input.h"
#include "fault_manager.h"
#include "parameters.h"
#include "vehicle_control.h"
#include "wheel_calibration.h"
#include "stm32f1xx_hal.h"
#include <string.h>

static PanelState_t s_panel;
static uint8_t s_press_key, s_from_settings;
static uint32_t s_press_generation;
static uint16_t s_last_locks;
static WheelCalibrationState_t s_last_cal;
static const uint32_t s_windows[] = {1000U, 2000U, 5000U, 10000U};

static void Context(void)
{
    ++s_panel.generation;
    s_press_key = 0U;
    s_panel.choice = 0U;
}
static void Notice(PanelNotice_t notice)
{
    s_panel.notice = notice;
    s_panel.notice_tick = HAL_GetTick();
}
static void Result(ControlResult_t result)
{
    PanelNotice_t n = PANEL_NOTICE_DENIED;
    switch (result) {
    case CONTROL_OK: n = PANEL_NOTICE_APPLIED; break;
    case CONTROL_PENDING: n = PANEL_NOTICE_ARM_WAIT; break;
    case CONTROL_RANGE: n = PANEL_NOTICE_RANGE; break;
    case CONTROL_REV_CONFLICT: n = PANEL_NOTICE_CHANGED; break;
    case CONTROL_SAVE_ERROR: n = PANEL_NOTICE_SAVE_ERROR; break;
    case CONTROL_DENIED_CENTER: n = PANEL_NOTICE_CENTER; break;
    case CONTROL_DENIED_FAULT: n = PANEL_NOTICE_FAULT; break;
    case CONTROL_DENIED_CONFIG: n = PANEL_NOTICE_CONFIG; break;
    default: break;
    }
    Notice(n);
}
static void Browse(int step)
{
    s_panel.page = (PanelPage_t)(((int)s_panel.page + PANEL_PAGE_COUNT + step) % PANEL_PAGE_COUNT);
    s_panel.view = PANEL_BROWSE;
    s_panel.focus = 0U;
    Context();
}
static void Open(PanelView_t view)
{
    s_panel.view = view;
    Context();
}
static void Back(void)
{
    if (s_panel.view == PANEL_CALIBRATION) {
        WheelCalibration_Close();
        s_panel.page = PANEL_MOTOR;
        s_from_settings = 0U;
    } else if (s_from_settings && s_panel.view != PANEL_SETTINGS) {
        Open(PANEL_SETTINGS);
        return;
    }
    VehicleControl_EndMaintenance();
    s_from_settings = 0U;
    s_panel.view = PANEL_BROWSE;
    s_panel.focus = 0U;
    Context();
}
static void Stop(void)
{
    VehicleControl_RequestStop(VEHICLE_STOP_KEY);
    if (WheelCalibration_Active()) WheelCalibration_Cancel();
    s_from_settings = 0U;
    s_panel.view = PANEL_BROWSE;
    s_panel.focus = 0U;
    Context();
    Notice(PANEL_NOTICE_STOP);
}
void Panel_Init(void)
{
    memset(&s_panel, 0, sizeof(s_panel));
    s_panel.page = PANEL_CAR;
    s_panel.view = PANEL_BROWSE;
    s_panel.window_index = 1U;
    s_panel.generation = 1U;
    s_press_key = s_from_settings = 0U;
    s_last_locks = 0U;
    s_last_cal = CAL_IDLE;
}
const PanelState_t *Panel_State(void) { return &s_panel; }
uint32_t Panel_HistoryWindowMs(void) { return s_windows[s_panel.window_index]; }

static void BeginLimit(void)
{
    s_panel.draft_limit = Parameters_Get()->remote_limit;
    s_panel.draft_revision = Parameters_Revision();
    Open(PANEL_EDIT_LIMIT);
}
static void AdjustLimit(int step)
{
    int32_t draft = (int32_t)s_panel.draft_limit + step * APP_EC11_STEP_PERMILLE;
    if (draft < 0) draft = 0;
    if (draft > (int32_t)APP_MOTOR_MAX_DUTY_PERMILLE) draft = APP_MOTOR_MAX_DUTY_PERMILLE;
    s_panel.draft_limit = (uint16_t)draft;
}
#if APP_ENABLE_CALIBRATION_WIZARD
static uint8_t Choices(WheelCalibrationState_t state)
{
    if (state == CAL_L_WHICH || state == CAL_R_WHICH) return 5U;
    if (state == CAL_L_DIR || state == CAL_R_DIR) return 3U;
    if (state == CAL_REVIEW_MAP || state == CAL_REVIEW_ALL || state == CAL_SAVE || state == CAL_CHECK) return 2U;
    return 1U;
}
static void CalEvent(const InputEvent_t *e)
{
    WheelCalibrationStatus_t c;
    uint8_t count;
    WheelCalibration_GetStatus(&c);
    if (e->type == INPUT_HOLD && e->key == BSP_INPUT_EC_KEY) { Back(); return; }
    if (c.state == CAL_L_PULSE || c.state == CAL_R_PULSE) return;
    if (e->type == INPUT_TURN) {
        if (c.state == CAL_ENC_L_READY || c.state == CAL_ENC_R_READY)
            WheelCalibration_AdjustTurns(e->step);
        return;
    }
    if (e->type != INPUT_CLICK) return;
    count = Choices(c.state);
    if (e->key == BSP_INPUT_KEY1 || e->key == BSP_INPUT_KEY2 || e->key == BSP_INPUT_KEY3) {
        int step = e->key == BSP_INPUT_KEY1 ? -1 : 1;
        uint8_t next = (uint8_t)(((int)s_panel.choice + count + step) % count);
        Context();
        s_panel.choice = next;
        return;
    }
    if (e->key == BSP_INPUT_EC_KEY) {
        if (c.state == CAL_DONE || c.state == CAL_ABORT) {
            WheelCalibration_Close();
            Back();
        } else {
            ControlResult_t r = WheelCalibration_Confirm(s_panel.choice);
            if (r != CONTROL_OK) Result(r);
            Context();
        }
    }
}
#endif
static void ConfirmMain(void)
{
    VehicleStatus_t v;
    VehicleControl_GetStatus(&v);
    if (s_panel.page == PANEL_CAR) {
        if (s_panel.focus == 1U) BeginLimit();
        else if (s_panel.focus == 2U) {
            if (v.mode == VEHICLE_MODE_REMOTE || v.mode == VEHICLE_MODE_ARM_WAIT) {
                VehicleControl_RequestDisarm();
                Notice(PANEL_NOTICE_DISARMED);
            } else Result(VehicleControl_RequestArm());
            Context();
        }
    } else if (s_panel.page == PANEL_MOTOR) {
#if APP_ENABLE_CALIBRATION_WIZARD
        Open(s_panel.focus == 0U ? PANEL_CAL_CONFIRM : PANEL_ENCODERS);
#else
        Open(PANEL_ENCODERS);
#endif
    } else if (s_panel.page == PANEL_PWM && s_panel.focus) {
        s_panel.draft_window = s_panel.window_index;
        Open(PANEL_EDIT_WINDOW);
    } else if (s_panel.page == PANEL_LINK) {
        if (s_panel.focus == 0U) Open(PANEL_SYSTEM);
        else if (s_panel.focus == 1U) Open(PANEL_FAULT_CONFIRM);
        else Open(PANEL_UNLOCK_CONFIRM);
    }
}
static void ConfirmView(void)
{
    VehicleStatus_t v;
    ControlResult_t r;
    VehicleControl_GetStatus(&v);
    switch (s_panel.view) {
    case PANEL_EDIT_LIMIT:
        r = VehicleControl_RequestLimit(s_panel.draft_limit, s_panel.draft_revision, 0U);
        Result(r);
        if (r == CONTROL_OK) Open(s_from_settings ? PANEL_SETTINGS : PANEL_BROWSE);
        break;
    case PANEL_EDIT_WINDOW:
        s_panel.window_index = s_panel.draft_window;
        Open(PANEL_BROWSE);
        break;
    case PANEL_SETTINGS_CONFIRM:
#if APP_ENABLE_CALIBRATION_WIZARD
    case PANEL_CAL_CONFIRM:
#endif
        if ((v.mode == VEHICLE_MODE_REMOTE || v.mode == VEHICLE_MODE_ARM_WAIT) &&
            !VehicleControl_IsCentered()) { Notice(PANEL_NOTICE_CENTER); break; }
        VehicleControl_RequestDisarm();
#if APP_ENABLE_CALIBRATION_WIZARD
        if (s_panel.view == PANEL_CAL_CONFIRM) {
            r = WheelCalibration_Begin();
            if (r == CONTROL_OK) { s_from_settings = 0U; Open(PANEL_CALIBRATION); }
            else Result(r);
        } else
#endif
        {
#if !APP_ENABLE_CALIBRATION_WIZARD
            /* Locked settings expose the explicit UNLOCK action without
             * relaxing any service-side output, edit or save checks. */
            VehicleControl_GetStatus(&v);
            if (v.mode == VEHICLE_MODE_LOCKED && v.output_zero) {
                s_from_settings = 1U;
                Open(PANEL_SETTINGS);
                break;
            }
#endif
            r = VehicleControl_BeginMaintenance();
            if (r == CONTROL_OK) { s_from_settings = 1U; Open(PANEL_SETTINGS); }
            else Result(r);
        }
        break;
    case PANEL_SETTINGS:
        switch (s_panel.menu) {
        case 0U: BeginLimit(); break;
#if APP_ENABLE_CALIBRATION_WIZARD
        case 1U: Open(PANEL_CAL_CONFIRM); break;
        case 2U: Open(PANEL_ENCODERS); break;
        case 3U: s_panel.draft_revision = Parameters_Revision(); Open(PANEL_SAVE_CONFIRM); break;
#else
        case 1U: Open(PANEL_ENCODERS); break;
        case 2U: s_panel.draft_revision = Parameters_Revision(); Open(PANEL_SAVE_CONFIRM); break;
        case 3U: Open(PANEL_UNLOCK_CONFIRM); break;
#endif
        default: Open(PANEL_SYSTEM); break;
        }
        break;
    case PANEL_SAVE_CONFIRM:
        r = VehicleControl_RequestSave(s_panel.draft_revision);
        if (r == CONTROL_OK) Notice(PANEL_NOTICE_SAVED);
        else Result(r);
        Open(PANEL_SETTINGS);
        break;
    case PANEL_FAULT_CONFIRM:
        if (FaultManager_Clear()) Notice(PANEL_NOTICE_FAULT_CLEARED);
        else Notice(PANEL_NOTICE_FAULT);
        Open(PANEL_BROWSE);
        break;
    default: break;
    }
}
static void Handle(const InputEvent_t *e)
{
    if (e->key == BSP_INPUT_KEY4 && e->type == INPUT_DOWN) { Stop(); return; }
    if (e->type == INPUT_RESYNC) {
        VehicleControl_RequestStop(VEHICLE_STOP_INPUT);
        if (WheelCalibration_Active()) WheelCalibration_Cancel();
        Back();
        Notice(PANEL_NOTICE_STOP);
        return;
    }
    if (e->type == INPUT_DOWN) {
        s_press_key = e->key;
        s_press_generation = s_panel.generation;
        return;
    }
    if (e->type == INPUT_CLICK || e->type == INPUT_HOLD) {
        if (s_press_key != e->key || s_press_generation != s_panel.generation) return;
        s_press_key = 0U;
    }
    if (s_panel.view == PANEL_CALIBRATION) {
#if APP_ENABLE_CALIBRATION_WIZARD
        CalEvent(e);
#else
        Back();
#endif
        return;
    }
    if (e->type == INPUT_HOLD) {
        if (e->key == BSP_INPUT_KEY3 && s_panel.view == PANEL_BROWSE) Open(PANEL_SETTINGS_CONFIRM);
        else if (e->key == BSP_INPUT_EC_KEY) {
            if (s_panel.view == PANEL_UNLOCK_CONFIRM) {
                ControlResult_t r = VehicleControl_RequestUnlock();
                Result(r);
                if (r == CONTROL_OK) Notice(PANEL_NOTICE_UNLOCKED);
                VehicleControl_EndMaintenance();
                s_from_settings = 0U;
                Open(PANEL_BROWSE);
            } else Back();
        }
        return;
    }
    if (e->type == INPUT_TURN) {
        if (s_panel.view == PANEL_BROWSE && s_panel.page == PANEL_CAR && s_panel.focus == 1U) {
            BeginLimit(); AdjustLimit(e->step);
        } else if (s_panel.view == PANEL_EDIT_LIMIT) AdjustLimit(e->step);
        else if (s_panel.view == PANEL_BROWSE && s_panel.page == PANEL_PWM && s_panel.focus) {
            s_panel.draft_window = s_panel.window_index;
            Open(PANEL_EDIT_WINDOW);
            s_panel.draft_window = (uint8_t)(((int)s_panel.draft_window + 4 + e->step) % 4);
        } else if (s_panel.view == PANEL_EDIT_WINDOW) {
            s_panel.draft_window = (uint8_t)(((int)s_panel.draft_window + 4 + e->step) % 4);
        }
        return;
    }
    if (e->type != INPUT_CLICK) return;
    if (e->key == BSP_INPUT_EC_KEY) {
        if (s_panel.view == PANEL_BROWSE) ConfirmMain();
        else ConfirmView();
        return;
    }
    if (e->key == BSP_INPUT_KEY1 || e->key == BSP_INPUT_KEY2) {
        int step = e->key == BSP_INPUT_KEY1 ? -1 : 1;
        if (s_panel.view == PANEL_SETTINGS) {
            s_panel.menu = (uint8_t)(((int)s_panel.menu + 5 + step) % 5);
            Context();
        } else if (s_panel.view == PANEL_BROWSE || s_panel.view == PANEL_EDIT_LIMIT || s_panel.view == PANEL_EDIT_WINDOW) {
            if (s_from_settings) Back(); else Browse(step);
        } else Back();
    } else if (e->key == BSP_INPUT_KEY3) {
        if (s_panel.view == PANEL_EDIT_LIMIT || s_panel.view == PANEL_EDIT_WINDOW) Back();
        if (s_panel.view == PANEL_BROWSE) {
            unsigned count = s_panel.page == PANEL_CAR || s_panel.page == PANEL_LINK ? 3U :
                             s_panel.page == PANEL_PWM ? 2U : 1U;
#if APP_ENABLE_CALIBRATION_WIZARD
            if (s_panel.page == PANEL_MOTOR) count = 2U;
#endif
            s_panel.focus = (uint8_t)((s_panel.focus + 1U) % count);
            Context();
        }
    }
}
void Panel_Task(void)
{
    InputEvent_t e;
    VehicleStatus_t v;
    WheelCalibrationStatus_t c;
    uint32_t generation;
    uint8_t discard = 0U;
    VehicleControl_GetStatus(&v);
    WheelCalibration_GetStatus(&c);
    if (v.lock_mask != s_last_locks) {
        s_last_locks = v.lock_mask;
        if (v.lock_mask) {
            if (WheelCalibration_Active() &&
                !(c.state == CAL_SAVE && c.applied && v.lock_mask == VEHICLE_STOP_CAL_EXIT))
                WheelCalibration_Cancel();
            s_from_settings = 0U;
            if (s_panel.view != PANEL_CALIBRATION) s_panel.view = PANEL_BROWSE;
            s_panel.focus = 0U;
            Context();
            discard = 1U;
        }
    }
    if (s_panel.view == PANEL_CALIBRATION && c.state != s_last_cal) {
        s_last_cal = c.state;
        Context();
        if (c.state == CAL_R_WHICH) s_panel.choice = 1U;
        discard = 1U;
    }
    while (BspInput_Pop(&e)) {
        /* A new page/step requires a new press, never an old queued confirm. */
        if (discard) {
            if (e.type == INPUT_RESYNC || (e.type == INPUT_DOWN && e.key == BSP_INPUT_KEY4)) Handle(&e);
            continue;
        }
        generation = s_panel.generation;
        Handle(&e);
        if (s_panel.generation != generation) discard = 1U;
    }
}
