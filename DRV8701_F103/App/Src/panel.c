#include "panel.h"
#include "app_config.h"
#include "bsp_input.h"
#include "fault_manager.h"
#include "motor_control.h"
#include "parameters.h"
#include "vehicle_control.h"

static PanelState_t s_panel;

void Panel_Init(void)
{
    s_panel.selected = MOTOR_1;
    s_panel.page = PANEL_CAR;
    s_panel.draft_mask = 0;
    s_panel.save_error = 0;
}

const PanelState_t *Panel_State(void) { return &s_panel; }

static void Panel_Browse(int step)
{
    s_panel.page = (PanelPage_t)(((int)s_panel.page + PANEL_PAGE_COUNT + step) % PANEL_PAGE_COUNT);
}

static void Panel_Setup(const InputEvent_t *e)
{
    if (e->type == INPUT_DOWN) {
        if (e->key == BSP_INPUT_KEY4) VehicleControl_SetDirectionSetup(0);
        if (e->key == BSP_INPUT_KEY1) s_panel.draft_mask ^= WHEEL_LEFT_REVERSED;
        if (e->key == BSP_INPUT_KEY2) s_panel.draft_mask ^= WHEEL_RIGHT_REVERSED;
    } else if (e->type == INPUT_CLICK) {
        if (e->key == BSP_INPUT_KEY3) s_panel.draft_mask = Parameters_DefaultWheelMask();
        if (e->key == BSP_INPUT_EC_KEY) {
            s_panel.save_error = Parameters_SaveWheelMask(s_panel.draft_mask) != HAL_OK;
            if (!s_panel.save_error) VehicleControl_SetDirectionSetup(0);
        }
    }
}

static void Panel_AdjustDuty(int step)
{
    MotorStatus_t m;
    int32_t duty;
    MotorControl_GetStatus(s_panel.selected, &m);
    duty = (int32_t)m.duty_permille + step * APP_EC11_STEP_PERMILLE;
    /* Detents are 0, minimum running duty, then regular steps up to the limit. */
    if (step < 0 && duty < (int32_t)APP_MOTOR_MIN_DUTY_PERMILLE) duty = 0;
    if (duty > (int32_t)APP_MOTOR_MAX_DUTY_PERMILLE) duty = APP_MOTOR_MAX_DUTY_PERMILLE;
    MotorControl_SetDuty(s_panel.selected,(uint16_t)duty);
}

static void Panel_Toggle(MotorId_t id)
{
    uint8_t bit = (uint8_t)(1U << id);
    MotorStatus_t m;
    if (FaultManager_InhibitMask() & bit) {
        /* Acknowledge a cleared latch separately from requesting a start. */
        MotorControl_Stop(id);
        if (FaultManager_ClearMask(bit))
            MotorControl_SetFaultMask(FaultManager_InhibitMask());
        return;
    }
    MotorControl_GetStatus(id,&m);
    if (m.run_requested) MotorControl_Stop(id);
    else {
        if (m.duty_permille < APP_MOTOR_MIN_DUTY_PERMILLE)
            MotorControl_SetDuty(id,APP_MOTOR_DEFAULT_DUTY_PERMILLE);
        MotorControl_Run(id);
    }
}

static void Panel_Handle(const InputEvent_t *e)
{
    VehicleStatus_t vehicle;
    MotorId_t id;
    if (e->type == INPUT_RESYNC) {
        VehicleControl_GetStatus(&vehicle);
        if (vehicle.mode == VEHICLE_MODE_LOCAL) VehicleControl_Stop();
        return;
    }
    if (VehicleControl_InDirectionSetup()) { Panel_Setup(e); return; }
    VehicleControl_GetStatus(&vehicle);
    if (e->type == INPUT_TURN) {
        if (vehicle.mode == VEHICLE_MODE_REMOTE) Panel_Browse(e->step);
        else if (!vehicle.estop_latched) {
            VehicleControl_EnterLocal();
            Panel_AdjustDuty(e->step);
        }
        return;
    }
    if (e->type == INPUT_HOLD) {
        if (e->key == BSP_INPUT_EC_KEY) Panel_Browse(1);
        if (e->key == BSP_INPUT_KEY3) {
            s_panel.draft_mask = Parameters_WheelMask();
            s_panel.save_error = 0;
            VehicleControl_SetDirectionSetup(1);
        }
        return;
    }
    if (e->key == BSP_INPUT_KEY3 && e->type == INPUT_CLICK) {
        s_panel.selected = s_panel.selected == MOTOR_1 ? MOTOR_2 : MOTOR_1;
        return;
    }
    if (e->key == BSP_INPUT_EC_KEY && e->type == INPUT_CLICK) id = s_panel.selected;
    else if (e->type == INPUT_DOWN && e->key == BSP_INPUT_KEY1) id = MOTOR_1;
    else if (e->type == INPUT_DOWN && e->key == BSP_INPUT_KEY2) id = MOTOR_2;
    else if (e->type == INPUT_DOWN && e->key == BSP_INPUT_KEY4) id = s_panel.selected;
    else return;

    if (vehicle.estop_latched) return;
    VehicleControl_EnterLocal();
    if (vehicle.mode == VEHICLE_MODE_REMOTE) return; /* First drive key only stops and takes control. */
    if (e->key == BSP_INPUT_KEY4) MotorControl_Reverse(id);
    else Panel_Toggle(id);
}

void Panel_Task(void)
{
    InputEvent_t e;
    while (BspInput_Pop(&e)) Panel_Handle(&e);
}
