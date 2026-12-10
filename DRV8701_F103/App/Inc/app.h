#ifndef DRV8701_APP_H
#define DRV8701_APP_H

#include <stdint.h>

void App_Init(void);
void App_Run(void);
void App_1msTick(void);
void App_FaultInputChanged(uint16_t gpio_pin);
/* Original STM32 RCC_CSR reset-cause bits, captured before clearing RMVF. */
uint32_t App_ResetFlags(void);
uint8_t App_WatchdogReady(void);
typedef struct {
    uint32_t control_cycles;
    uint32_t max_control_gap_ms;
    uint32_t control_overruns;
    uint32_t watchdog_feeds;
    uint8_t watchdog_ready;
} AppHealth_t;
void App_GetHealth(AppHealth_t *health);

#endif /* DRV8701_APP_H */
