#ifndef DRV8701_PANEL_H
#define DRV8701_PANEL_H
#include <stdint.h>
#include "app_config.h"

typedef enum { PANEL_CAR, PANEL_MOTOR, PANEL_PWM, PANEL_POWER, PANEL_LINK, PANEL_PAGE_COUNT } PanelPage_t;
typedef enum {
    PANEL_BROWSE, PANEL_EDIT_LIMIT, PANEL_EDIT_WINDOW, PANEL_SETTINGS_CONFIRM,
    PANEL_SETTINGS, PANEL_CAL_CONFIRM, PANEL_CALIBRATION, PANEL_ENCODERS,
    PANEL_UNLOCK_CONFIRM, PANEL_FAULT_CONFIRM, PANEL_SAVE_CONFIRM, PANEL_SYSTEM
} PanelView_t;
typedef enum {
    PANEL_NOTICE_NONE, PANEL_NOTICE_APPLIED, PANEL_NOTICE_SAVED, PANEL_NOTICE_DENIED,
    PANEL_NOTICE_RANGE, PANEL_NOTICE_CHANGED, PANEL_NOTICE_SAVE_ERROR,
    PANEL_NOTICE_CENTER, PANEL_NOTICE_FAULT, PANEL_NOTICE_CONFIG,
    PANEL_NOTICE_RESYNC, PANEL_NOTICE_STOP,
    PANEL_NOTICE_UNLOCKED, PANEL_NOTICE_FAULT_CLEARED
} PanelNotice_t;
typedef enum {
    PANEL_SETTING_LIMIT,
#if APP_ENABLE_CALIBRATION_WIZARD
    PANEL_SETTING_WHEEL_CAL,
#endif
    PANEL_SETTING_ENCODERS, PANEL_SETTING_SAVE, PANEL_SETTING_SYSTEM, PANEL_SETTING_COUNT
} PanelSetting_t;
typedef struct {
    PanelPage_t page;
    PanelView_t view;
    uint8_t focus, choice, menu;
    uint8_t window_index, draft_window;
    uint16_t draft_limit;
    uint32_t draft_revision, generation, notice_tick;
    PanelNotice_t notice;
} PanelState_t;

void Panel_Init(void);
void Panel_Task(void);
const PanelState_t *Panel_State(void);
uint32_t Panel_HistoryWindowMs(void);
#endif
