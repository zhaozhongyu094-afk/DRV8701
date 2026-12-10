#ifndef DRV8701_SSD1306_H
#define DRV8701_SSD1306_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

#define OLED_WIDTH              128U
#define OLED_HEIGHT             64U
#define OLED_I2C_ADDRESS        (0x3CU << 1)

HAL_StatusTypeDef Oled_Init(I2C_HandleTypeDef *hi2c);
uint8_t Oled_IsReady(void);
void Oled_Clear(void);
void Oled_DrawString(uint8_t x, uint8_t y, const char *text);
void Oled_DrawLarge(uint8_t x, uint8_t y, const char *text);
void Oled_Pixel(int x, int y);
void Oled_Line(int x, int y, int end_x, int end_y);
void Oled_InvertRow(uint8_t page, uint8_t width);
void Oled_DrawInt(uint8_t x, uint8_t y, int32_t value);
/* Enqueue one immutable frame; HAL_BUSY leaves the existing frame intact. */
HAL_StatusTypeDef Oled_Update(void);
/* One foreground bus transaction per call, never called from an ISR. */
HAL_StatusTypeDef Oled_Service(void);
uint8_t Oled_TransferPending(void);
/* Read-only native 128x64 page-buffer access for snapshots and host tests. */
const uint8_t *Oled_Framebuffer(void);

#endif /* DRV8701_SSD1306_H */
