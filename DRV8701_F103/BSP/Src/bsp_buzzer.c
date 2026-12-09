#include "bsp_buzzer.h"
#include "board.h"

static volatile uint16_t s_remaining_ms;
static volatile uint16_t s_block_ms;

void BspBuzzer_Init(void)
{
    GPIO_InitTypeDef init = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA8 sinks Q5 base current. Preload the latch before enabling open drain. */
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    init.Pin = BUZZER_Pin;
    init.Mode = GPIO_MODE_OUTPUT_OD;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BUZZER_GPIO_Port, &init);
    s_remaining_ms = 0U;
    s_block_ms = 0U;
}

void BspBuzzer_Off(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    s_remaining_ms = 0U;
    __set_PRIMASK(mask);
}

uint8_t BspBuzzer_Beep(uint16_t duration_ms)
{
    uint32_t mask;
    uint8_t started = 0U;
    if (!duration_ms) {
        BspBuzzer_Off();
        return 0U;
    }
    if (duration_ms > 200U) duration_ms = 200U;
    mask = __get_PRIMASK();
    __disable_irq();
    if (!s_block_ms) {
        s_remaining_ms = duration_ms;
        s_block_ms = (uint16_t)(duration_ms + 1000U);
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
        started = 1U;
    }
    __set_PRIMASK(mask);
    return started;
}

uint16_t BspBuzzer_RemainingMs(void) { return s_remaining_ms; }

void BspBuzzer_Service1ms(void)
{
    if (s_block_ms) --s_block_ms;
    if (s_remaining_ms && --s_remaining_ms == 0U)
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}
