#include "fault_manager.h"
#include "bsp_fault.h"
#include "bsp_motor.h"
#include "app_config.h"
#include "board.h"
#include "vehicle_control.h"

static volatile uint8_t s_pending;
static uint8_t s_active;
static uint8_t s_latched;
static uint32_t s_startup_tick;
static uint8_t s_startup;

static void Fault_StopMask(uint8_t mask)
{
    /* A drive fault stops the vehicle; the mask still records the actual source. */
    if (mask != 0U) BspMotor_EmergencyStop();
}

void FaultManager_Init(void)
{
    s_pending = 0U;
    s_active = BspFault_ReadActive();
    s_latched = 0U;
    s_startup_tick = HAL_GetTick();
    s_startup = 1U;
    Fault_StopMask(s_active);
}

void FaultManager_Task10ms(void)
{
    uint8_t falling;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    s_active = BspFault_ReadActive();
    falling = s_pending;
    s_pending = 0U;
    __set_PRIMASK(irq);
    if (s_startup && HAL_GetTick() - s_startup_tick < APP_FAULT_STARTUP_FILTER_MS) {
        Fault_StopMask(s_active);
        return;
    }
    s_startup = 0U;
    s_latched |= (uint8_t)(s_active | falling);
    Fault_StopMask((uint8_t)(s_active | falling));
}

void FaultManager_OnInterrupt(uint16_t gpio_pin)
{
    uint8_t mask;
    if (gpio_pin == NFAULT1_Pin) mask = BSP_FAULT_MOTOR1;
    else if (gpio_pin == NFAULT2_Pin) mask = BSP_FAULT_MOTOR2;
    else return;
    /* Falling-edge EXTI keeps the source even for a pulse shorter than a scan. */
    s_pending |= mask;
    Fault_StopMask(mask);
    if (!FaultManager_InStartupFilter()) VehicleControl_RequestStop(VEHICLE_STOP_FAULT);
}

uint8_t FaultManager_GetActive(void) { return s_active; }
uint8_t FaultManager_GetLatched(void) { return s_latched; }
uint8_t FaultManager_InhibitMask(void) { return s_pending | s_active | s_latched; }
uint8_t FaultManager_InStartupFilter(void)
{
    return s_startup && HAL_GetTick() - s_startup_tick < APP_FAULT_STARTUP_FILTER_MS;
}

uint8_t FaultManager_Clear(void)
{
    return FaultManager_ClearMask(BSP_FAULT_MOTOR1 | BSP_FAULT_MOTOR2);
}

uint8_t FaultManager_ClearMask(uint8_t mask)
{
    uint8_t allowed;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    s_active = BspFault_ReadActive();
    allowed = ((s_active | s_pending) & mask) == 0U;
    if (allowed) s_latched &= (uint8_t)~mask;
    __set_PRIMASK(irq);
    return allowed;
}
