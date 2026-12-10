#include "Key.h"
#include "main.h"
static volatile uint8_t events,stop,allowed;
static uint8_t initialized,last_raw,stable,blocked,fired,gesture_safe,chord;
static uint32_t changed,pressed[2],chord_started,allowed_tick;
static uint8_t ReadKeys(void)
{
    uint8_t b=0;if(HAL_GPIO_ReadPin(GPIOB,PB1_Pin)==GPIO_PIN_RESET) b|=1;
    if(HAL_GPIO_ReadPin(GPIOB,PB10_Pin)==GPIO_PIN_RESET) b|=2;
    return b;
}
static void Event(uint8_t e) {if(events&e) events|=KEY_OVERFLOW;events|=e;}
void Key_Init(void)
{
    initialized=0;stable=last_raw=ReadKeys();blocked=stable;events=stop=allowed=fired=chord=0;
    if(stable&2U) stop=1;
    changed=HAL_GetTick();initialized=1;
}
void Key_SetChordAllowed(uint8_t a) {allowed=a;allowed_tick=HAL_GetTick();}
void Key_Service1ms(void)
{
    uint8_t raw,i,bit,was;uint32_t now;
    if(!initialized) return;
    raw=ReadKeys();now=HAL_GetTick();
    if(raw!=last_raw) {last_raw=raw;changed=now;}
    if(raw!=stable && now-changed>=25U) {
        was=stable;
        if(!was && raw) {gesture_safe=allowed && now-allowed_tick<50U;fired=0;chord=0;}
        for(i=0;i<2;i++) {bit=(uint8_t)(1U<<i);
            if((raw&bit) && !(was&bit)) pressed[i]=now;
            if(!(raw&bit) && (was&bit)) {
                if(!(blocked&bit) && !(fired&bit) && !chord) Event(bit==1?KEY_K1_CLICK:KEY_K2_CLICK);
                blocked&=(uint8_t)~bit;
            }
        }
        stable=raw;
        if(stable==3U && gesture_safe && !fired && !blocked) {chord=1;chord_started=now;}
        if(!stable) {chord=0;fired=0;gesture_safe=0;}
    }
    if(chord && (!allowed || now-allowed_tick>=50U)) {chord=0;gesture_safe=0;}
    if(chord) {
        if(stable==3U && now-chord_started>=1200U && !fired) {Event(KEY_CHORD);fired=3;}
        return;
    }
    if((stable&2U) && !(blocked&2U) && !(fired&2U) && now-pressed[1]>=800U) {stop=1;fired|=2;}
    if((stable&1U) && !(blocked&1U) && !(fired&1U) && now-pressed[0]>=800U) {Event(KEY_K1_HOLD);fired|=1;}
}
uint8_t Key_GetEvents(void)
{
    uint8_t e;uint32_t irq=__get_PRIMASK();__disable_irq();
    e=events;events=0;if(stop) {e|=KEY_STOP;stop=0;}
    if(!irq) __enable_irq();
    return e;
}
/* A new physical press inhibits permission before its debounce completes. */
uint8_t Key_IsHeld(void) {return (uint8_t)(stable|ReadKeys());}
