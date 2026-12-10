#ifndef BSP_INPUT_H
#define BSP_INPUT_H

#include <stdint.h>

#define BSP_INPUT_KEY1      (1U << 0)
#define BSP_INPUT_KEY2      (1U << 1)
#define BSP_INPUT_KEY3      (1U << 2)
#define BSP_INPUT_KEY4      (1U << 3)
#define BSP_INPUT_EC_KEY    (1U << 4)

typedef enum {
    INPUT_DOWN,
    INPUT_CLICK,
    INPUT_HOLD,
    INPUT_TURN,
    INPUT_RESYNC
} InputEventType_t;

typedef struct {
    InputEventType_t type;
    uint8_t key;
    int8_t step;
} InputEvent_t;

void BspInput_Init(void);
void BspInput_Service1ms(void);
uint8_t BspInput_Pop(InputEvent_t *event);
uint8_t BspInput_GetHeld(void);
/* Independent physical stop input; never affected by queue/chord suppression. */
uint8_t BspInput_StopPressed(void);

#endif
