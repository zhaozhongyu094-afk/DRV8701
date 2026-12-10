#ifndef DRV8701_UI_H
#define DRV8701_UI_H
#include <stdint.h>
void Ui_Init(void);
void Ui_Task100ms(void);
/* Foreground, once per scheduler pass; sends one small OLED bus transaction. */
void Ui_Service(void);
#endif
