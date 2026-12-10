#include "bsp_input.h"
#include "board.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t key;
    uint8_t differing_ms;
} Button_t;

static Button_t s_keys[] = {
    {KEY1_GPIO_Port, KEY1_Pin, BSP_INPUT_KEY1, 0},
    {KEY2_GPIO_Port, KEY2_Pin, BSP_INPUT_KEY2, 0},
    {KEY3_GPIO_Port, KEY3_Pin, BSP_INPUT_KEY3, 0},
    {KEY4_GPIO_Port, KEY4_Pin, BSP_INPUT_KEY4, 0},
    {EC11_KEY_GPIO_Port, EC11_KEY_Pin, BSP_INPUT_EC_KEY, 0}
};

#define INPUT_QUEUE_SIZE 16U
static InputEvent_t s_events[INPUT_QUEUE_SIZE];
static volatile uint8_t s_head, s_tail, s_held, s_overflow;
static uint8_t s_ignore_keys, s_hold_sent, s_press_turned;
static uint32_t s_press_tick;
static uint8_t s_ab, s_ab_sample, s_rest_phase, s_synced, s_knob_down;
static int8_t s_edges;

static uint8_t Input_ReadAB(void)
{
    /* Both phases are on GPIOA. Sample them from the same IDR read. */
    uint32_t pins = EC11_A_GPIO_Port->IDR;
    return (uint8_t)(((pins & EC11_A_Pin) ? 2U : 0U) | ((pins & EC11_B_Pin) ? 1U : 0U));
}

static void Input_Emit(InputEventType_t type, uint8_t key, int8_t step)
{
    uint8_t next = (uint8_t)((s_head + 1U) % INPUT_QUEUE_SIZE);
    if (s_overflow) return;
    if (next == s_tail) {
        /* Never replay a truncated sequence of motor buttons after a stall. */
        s_overflow = 1U;
        s_ignore_keys = 1U;
        return;
    }
    s_events[s_head].type = type;
    s_events[s_head].key = key;
    s_events[s_head].step = step;
    s_head = next;
}

void BspInput_Init(void)
{
    unsigned i;
    s_head = s_tail = s_held = s_overflow = 0U;
    for (i = 0; i < sizeof(s_keys)/sizeof(s_keys[0]); ++i) {
        s_keys[i].differing_ms = 0U;
        if (HAL_GPIO_ReadPin(s_keys[i].port, s_keys[i].pin) == GPIO_PIN_RESET)
            s_held |= s_keys[i].key;
    }
    s_ignore_keys = s_held != 0U; /* A boot-held key needs a full release. */
    s_hold_sent = s_press_turned = 0U;
    s_ab = s_ab_sample = Input_ReadAB();
    s_rest_phase = s_ab;
    s_synced = 1U;
    s_knob_down = (s_held & BSP_INPUT_EC_KEY) != 0U;
    s_edges = 0;
}

static uint8_t Input_Debounce(uint8_t *raw)
{
    unsigned i;
    uint8_t held = s_held;
    *raw = 0U;
    for (i = 0; i < sizeof(s_keys)/sizeof(s_keys[0]); ++i) {
        Button_t *b = &s_keys[i];
        if (HAL_GPIO_ReadPin(b->port,b->pin) == GPIO_PIN_RESET) *raw |= b->key;
        if (((*raw ^ held) & b->key) == 0U) b->differing_ms = 0U;
        else if (++b->differing_ms >= APP_INPUT_DEBOUNCE_MS) {
            held ^= b->key;
            b->differing_ms = 0U;
        }
    }
    return held;
}

static void Input_Buttons(uint8_t held, uint8_t raw, uint32_t tick)
{
    uint8_t previous = s_held;
    s_held = held;
    if (held == 0U) {
        if (previous && !s_ignore_keys && !s_hold_sent && !s_press_turned)
            Input_Emit(INPUT_CLICK,previous,0);
        s_ignore_keys = s_hold_sent = 0U;
        if (!(raw & BSP_INPUT_EC_KEY)) s_press_turned = 0U;
        return;
    }
    if ((held & (held-1U)) || (previous && previous != held)) s_ignore_keys = 1U;
    if (s_ignore_keys) return;
    if (previous == 0U) {
        s_press_tick = tick;
        s_hold_sent = 0U;
        /* A detent during initial EC-key debounce already cancels its click. */
        if (held != BSP_INPUT_EC_KEY) s_press_turned = 0U;
        Input_Emit(INPUT_DOWN,held,0);
    } else if (!s_hold_sent && raw == held && tick-s_press_tick >= APP_INPUT_LONG_PRESS_MS) {
        s_hold_sent = 1U;
        Input_Emit(INPUT_HOLD,held,0);
    }
}

static uint8_t Input_AtDetent(uint8_t ab)
{
    return ab == s_rest_phase ||
           (APP_EC11_EDGES_PER_DETENT == 2 && ab == (s_rest_phase ^ 3U));
}

static void Input_Knob(uint8_t down)
{
    static const int8_t transitions[16] = {
        0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0
    };
    uint8_t ab = Input_ReadAB();
    int8_t step;
    if (down != s_knob_down) {
        s_knob_down = down;
        s_edges = 0;
        s_ab = s_ab_sample = ab;
        s_synced = Input_AtDetent(ab);
        return;
    }
    if (ab != s_ab_sample) {
        s_ab_sample = ab;
        return; /* Require two consecutive equal samples. */
    }
    if (ab == s_ab) return;
    step = transitions[(s_ab << 2U) | ab];
    s_ab = ab;
    if (!step || !s_synced) {
        /* After a skipped phase, restart at a detent boundary, not mid-step. */
        s_edges = 0;
        s_synced = Input_AtDetent(ab);
        return;
    }
    s_edges += step;
    if (s_edges == APP_EC11_EDGES_PER_DETENT || s_edges == -APP_EC11_EDGES_PER_DETENT) {
        if (down) s_press_turned = 1U;
        else if (!s_held) Input_Emit(INPUT_TURN,0,(int8_t)(step * APP_EC11_DIRECTION));
        s_edges = 0;
    }
}

void BspInput_Service1ms(void)
{
    uint8_t raw;
    uint8_t held = Input_Debounce(&raw);
    Input_Buttons(held,raw,HAL_GetTick());
    Input_Knob(((raw | held) & BSP_INPUT_EC_KEY) != 0U);
}

uint8_t BspInput_GetHeld(void) { return s_held; }
uint8_t BspInput_StopPressed(void)
{
    return HAL_GPIO_ReadPin(KEY4_GPIO_Port, KEY4_Pin) == GPIO_PIN_RESET;
}

uint8_t BspInput_Pop(InputEvent_t *event)
{
    uint32_t irq = __get_PRIMASK();
    uint8_t found = 0U;
    __disable_irq();
    if (s_overflow) {
        s_tail = s_head;
        s_overflow = 0U;
        s_ignore_keys = s_held != 0U;
        s_edges = 0;
        s_synced = Input_AtDetent(s_ab);
        event->type = INPUT_RESYNC;
        event->key = 0U;
        event->step = 0;
        found = 1U;
    } else if (s_head != s_tail) {
        *event = s_events[s_tail];
        s_tail = (uint8_t)((s_tail + 1U) % INPUT_QUEUE_SIZE);
        found = 1U;
    }
    __set_PRIMASK(irq);
    return found;
}
