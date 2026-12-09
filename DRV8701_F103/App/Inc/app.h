#ifndef DRV8701_APP_H
#define DRV8701_APP_H

#include <stdint.h>

void App_Init(void);
void App_Run(void);
void App_1msTick(void);
void App_FaultInputChanged(uint16_t gpio_pin);
uint8_t App_GetSelectedMotor(void);

#endif /* DRV8701_APP_H */
