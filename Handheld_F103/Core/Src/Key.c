#include "Key.h"
#include "main.h"

static uint8_t last_raw, stable;
static uint32_t changed_at;

static uint8_t ReadKeys(void)
{
    uint8_t bits = 0;
    if (HAL_GPIO_ReadPin(GPIOB, PB1_Pin) == GPIO_PIN_RESET) bits |= 1;
    if (HAL_GPIO_ReadPin(GPIOB, PB10_Pin) == GPIO_PIN_RESET) bits |= 2;
    return bits;
}

void Key_Init(void)
{
    stable = last_raw = ReadKeys();
    changed_at = HAL_GetTick();
}

uint8_t Key_GetNum(void)
{
    uint8_t raw = ReadKeys();
    uint32_t now = HAL_GetTick();
    if (raw != last_raw) {
        last_raw = raw;
        changed_at = now;
    } else if (raw != stable && now - changed_at >= 20U) {
        uint8_t pressed = raw & (uint8_t)~stable;
        stable = raw;
        if (pressed == 1 || pressed == 2) return pressed;
    }
    return 0;
}
