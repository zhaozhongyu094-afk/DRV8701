#include "app.h"
#include "app_config.h"
#include "main.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"
#include "bsp_input.h"
#include "bsp_buzzer.h"
#include "panel.h"
#include "fault_manager.h"
#include "motor_control.h"
#include "parameters.h"
#include "power_monitor.h"
#include "communication.h"
#include "vehicle_control.h"
#include "wheel_calibration.h"
#include "ui.h"
#include <string.h>

static volatile uint8_t s_initialized;
static volatile uint32_t s_control_tick, s_safety_tick;
static uint32_t s_power_tick, s_ui_tick, s_completed_tick, s_watchdog_tick;
static uint32_t s_last_fault_tick;
static uint32_t s_reset_flags;
static uint8_t s_sound_armed, s_key4_ms, s_key4_issued;
static AppHealth_t s_health;
#if APP_FEATURE_WATCHDOG
static uint8_t s_watchdog_started;
#endif

static void App_FaultFeedback(void)
{
    uint32_t now=HAL_GetTick();
    if (FaultManager_GetLatched()) {
        if (s_sound_armed && APP_BUZZER_FAULT_MS) (void)BspBuzzer_Beep(APP_BUZZER_FAULT_MS);
        s_sound_armed=0U; s_last_fault_tick=now;
    } else if (FaultManager_InhibitMask()) s_last_fault_tick=now;
    else if (now-s_last_fault_tick>=1000U) s_sound_armed=1U;
}

static uint8_t App_StartWatchdog(void)
{
#if APP_FEATURE_WATCHDOG
    uint32_t start=HAL_GetTick();
    s_watchdog_started=0U;
    RCC->CSR |= RCC_CSR_LSION;
    while ((RCC->CSR&RCC_CSR_LSIRDY)==0U) {
        if (HAL_GetTick()-start>100U) return 0U;
    }
    /* Start the watchdog clock domain before programming its shadow registers. */
    IWDG->KR=0xCCCCU;
    s_watchdog_started=1U;
    IWDG->KR=0x5555U;
    IWDG->PR=4U;       /* /64; 625 ticks is nominally 1 s at 40 kHz LSI. */
    IWDG->RLR=624U;    /* LSI tolerance and reset/output timing need bench checks. */
    start=HAL_GetTick();
    while (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) {
        if (HAL_GetTick()-start>100U) return 0U;
    }
    IWDG->KR=0xAAAAU;
    return 1U;
#else
    return 0U;
#endif
}
static void App_ServiceWatchdog(void)
{
#if APP_FEATURE_WATCHDOG
    uint32_t now=HAL_GetTick();
    VehicleStatus_t state;
    /* Once started, IWDG cannot be disabled. A register-update timeout stays
     * visible as WD FAIL, but healthy work still services the running timer. */
    if (!s_watchdog_started || now-s_watchdog_tick<50U) return;
    VehicleControl_GetStatus(&state);
    /* New completed control work AND live independent safety ticks are required. */
    if (now-s_completed_tick>APP_CONTROL_DEADLINE_MS || now-s_safety_tick>2U ||
        (state.lock_mask&VEHICLE_STOP_OVERRUN)!=0U) return;
    IWDG->KR=0xAAAAU;
    s_watchdog_tick=now;
    ++s_health.watchdog_feeds;
#endif
}
void App_Init(void)
{
    s_initialized=0U;
    s_reset_flags=RCC->CSR & (RCC_CSR_PINRSTF | RCC_CSR_PORRSTF | RCC_CSR_SFTRSTF |
                            RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF);
    RCC->CSR |= RCC_CSR_RMVF;
    (void)memset(&s_health,0,sizeof(s_health));
    s_key4_ms=s_key4_issued=0U;
    BspMotor_Init(); BspEncoder_Init(); BspInput_Init();
    Parameters_Init(); FaultManager_Init(); MotorControl_Init(); VehicleControl_Init();
    WheelCalibration_Init();
    MotorControl_SetFaultMask(FaultManager_InhibitMask());
    PowerMonitor_Init(); Communication_Init(); Panel_Init(); Ui_Init();
    BspMotor_StopAll();
    /* Initialization failures are reported independently of runtime deadlines. */
    s_health.watchdog_ready=App_StartWatchdog();
    s_last_fault_tick=HAL_GetTick();
    s_control_tick=s_completed_tick=s_safety_tick=s_power_tick=s_ui_tick=s_watchdog_tick=s_last_fault_tick;
    s_sound_armed=0U;
    s_initialized=1U;
}
void App_Run(void)
{
    uint32_t now=HAL_GetTick();
    uint32_t gap=now-s_control_tick;
    if (gap>=APP_CONTROL_PERIOD_MS) {
        if (gap>s_health.max_control_gap_ms) s_health.max_control_gap_ms=gap;
        if (gap>APP_CONTROL_DEADLINE_MS) ++s_health.control_overruns;
        s_control_tick=now;
        FaultManager_Task10ms();
        MotorControl_SetFaultMask(FaultManager_InhibitMask());
        Communication_Task10ms();
        Panel_Task();
        WheelCalibration_Task10ms();
        VehicleControl_Task10ms();
        MotorControl_Task10ms();
        App_FaultFeedback();
        ++s_health.control_cycles;
        s_completed_tick=HAL_GetTick();
    }
    Communication_Poll();
    now=HAL_GetTick();
    if (now-s_power_tick>=APP_POWER_MONITOR_PERIOD_MS) {
        s_power_tick=now; PowerMonitor_Task100ms();
    }
    if (now-s_ui_tick>=APP_UI_PERIOD_MS) {
        s_ui_tick=now; Ui_Task100ms();
    }
    /* Each service does one bounded transfer; no full-frame blocking refresh. */
    Ui_Service();
    PowerMonitor_Service();
    App_ServiceWatchdog();
}
void App_1msTick(void)
{
    uint32_t now;
    BspBuzzer_Service1ms();
    if (!s_initialized) return;
    now=HAL_GetTick();
    s_safety_tick=now;
    /* KEY4 is sampled outside the UI event queue, including boot-held/chords. */
    if (HAL_GPIO_ReadPin(KEY4_GPIO_Port,KEY4_Pin)==GPIO_PIN_RESET) {
        BspMotor_EmergencyStop();
        if (s_key4_ms<APP_INPUT_DEBOUNCE_MS) ++s_key4_ms;
        if (s_key4_ms>=APP_INPUT_DEBOUNCE_MS && !s_key4_issued) {
            s_key4_issued=1U;
            VehicleControl_RequestStop(VEHICLE_STOP_KEY);
        }
    } else { s_key4_ms=0U; s_key4_issued=0U; }
    BspInput_Service1ms();
    BspEncoder_Service1ms();
    VehicleControl_SafetyTick1ms();
    if (now-s_control_tick>APP_CONTROL_DEADLINE_MS &&
        (VehicleControl_OutputAllowed(0U)||VehicleControl_OutputAllowed(1U))) {
        VehicleControl_RequestStop(VEHICLE_STOP_OVERRUN);
    }
}
void App_FaultInputChanged(uint16_t gpio_pin)
{
    if (s_initialized) FaultManager_OnInterrupt(gpio_pin);
}
uint32_t App_ResetFlags(void) { return s_reset_flags; }
uint8_t App_WatchdogReady(void) { return s_health.watchdog_ready; }
void App_GetHealth(AppHealth_t *health) { if (health) *health=s_health; }
