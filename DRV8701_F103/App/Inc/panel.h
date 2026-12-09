#ifndef DRV8701_PANEL_H
#define DRV8701_PANEL_H
#include "bsp_motor.h"

typedef enum { PANEL_CAR, PANEL_PWM, PANEL_LINK, PANEL_PAGE_COUNT } PanelPage_t;
typedef struct {
    MotorId_t selected;
    PanelPage_t page;
    uint8_t draft_mask;
    uint8_t save_error;
} PanelState_t;

void Panel_Init(void);
void Panel_Task(void);
const PanelState_t *Panel_State(void);
#endif
