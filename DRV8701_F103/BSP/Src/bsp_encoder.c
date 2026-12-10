#include "bsp_encoder.h"
#include "main.h"

static volatile uint32_t s_count[MOTOR_COUNT]; /* modular odometry, including reverse */
static uint32_t s_read_count[MOTOR_COUNT], s_read_tick[MOTOR_COUNT];
static uint16_t s_previous[MOTOR_COUNT];
static volatile uint32_t s_sample_ms;

static uint16_t Encoder_Counter(MotorId_t id)
{
    return (uint16_t)(id == MOTOR_1 ? __HAL_TIM_GET_COUNTER(&htim3) : __HAL_TIM_GET_COUNTER(&htim4));
}

void BspEncoder_Init(void)
{
    unsigned i;
    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    __HAL_TIM_SET_COUNTER(&htim4, 0U);
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK) Error_Handler();
    for (i=0; i<MOTOR_COUNT; ++i) BspEncoder_Reset((MotorId_t)i);
}

void BspEncoder_Service1ms(void)
{
    unsigned i;
    s_sample_ms = HAL_GetTick();
    for (i=0; i<MOTOR_COUNT; ++i) {
        uint16_t now = Encoder_Counter((MotorId_t)i);
        int16_t change = (int16_t)(uint16_t)(now - s_previous[i]);
        s_previous[i] = now;
        s_count[i] += (uint32_t)(int32_t)change;
    }
}

uint32_t BspEncoder_LastSampleMs(void) { return s_sample_ms; }

int32_t BspEncoder_GetCount(MotorId_t id)
{
    return (id < MOTOR_COUNT) ? (int32_t)s_count[id] : 0;
}

void BspEncoder_Read(MotorId_t id, EncoderSample_t *sample)
{
    if (id < MOTOR_COUNT && sample) {
        uint32_t irq = __get_PRIMASK();
        uint32_t count, now;
        __disable_irq();
        count = s_count[id];
        now = HAL_GetTick();
        sample->count = (int32_t)count;
        sample->delta = (int32_t)(count - s_read_count[id]);
        sample->elapsed_ms = now - s_read_tick[id];
        s_read_count[id] = count;
        s_read_tick[id] = now;
        __set_PRIMASK(irq);
    }
}

int32_t BspEncoder_TakeDelta(MotorId_t id)
{
    EncoderSample_t sample = {0};
    BspEncoder_Read(id,&sample);
    return sample.delta;
}

void BspEncoder_Reset(MotorId_t id)
{
    uint32_t irq;
    if (id >= MOTOR_COUNT) return;
    irq = __get_PRIMASK();
    __disable_irq();
    s_previous[id] = Encoder_Counter(id);
    s_count[id] = s_read_count[id] = 0;
    s_read_tick[id] = HAL_GetTick();
    __set_PRIMASK(irq);
}
