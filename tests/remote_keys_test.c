#include <assert.h>
#include <stdio.h>
#include "main.h"
#include "Key.h"
TestIwdg test_iwdg;TestRcc test_rcc;
static uint32_t tick;static uint8_t keys;
uint32_t HAL_GetTick(void) {return tick;}
uint32_t __get_PRIMASK(void) {return 0;}
void __disable_irq(void) {}
void __enable_irq(void) {}
int HAL_GPIO_ReadPin(void *port,uint16_t pin)
{(void)port;return (keys&(pin==PB1_Pin?1U:2U))?GPIO_PIN_RESET:1;}
static void run(uint32_t n) {while(n--) {tick++;Key_Service1ms();}}
static void press(uint8_t k,uint32_t n) {keys=k;run(n);keys=0;run(30);}
static void init(uint8_t k) {tick=100;keys=k;Key_Init();}
int main(void)
{
    unsigned i;
    init(1);run(1000);assert(!Key_GetEvents());keys=0;run(30);assert(!Key_GetEvents());press(1,80);assert(Key_GetEvents()==KEY_K1_CLICK);
    init(2);assert(Key_GetEvents()&KEY_STOP);run(1000);keys=0;run(30);assert(!Key_GetEvents());
    init(0);for(i=0;i<10;i++){keys=1;run(4);keys=0;run(4);}run(30);assert(!Key_GetEvents());
    init(0);keys=2;assert(Key_IsHeld()==2);run(5);assert(Key_IsHeld()==2 && !Key_GetEvents());
    run(25);keys=0;assert(Key_IsHeld()==2);run(30);assert(!Key_IsHeld());(void)Key_GetEvents();
    press(1,850);assert(Key_GetEvents()==KEY_K1_HOLD);press(2,850);assert(Key_GetEvents()==KEY_STOP);
    init(0);press(3,1250);assert(Key_GetEvents()==KEY_CHORD);
    init(0);keys=3;run(1250);assert(Key_GetEvents()==KEY_CHORD);
    keys=2;run(1800);assert(!Key_GetEvents());keys=0;run(40);assert(!Key_GetEvents());
    press(2,900);assert(Key_GetEvents()==KEY_STOP);
    init(0);keys=2;run(815);keys=3;run(1300);assert(Key_GetEvents()==KEY_CHORD);
    keys=2;run(1250);keys=0;run(50);assert(!Key_GetEvents());
    init(0);keys=3;run(100);keys=2;run(1200);keys=0;run(40);assert(!Key_GetEvents());
    init(0);press(1,80);press(1,80);assert(Key_GetEvents()&KEY_OVERFLOW);
    init(3);run(1800);keys=2;run(900);keys=0;run(40);assert(!Key_GetEvents());
    puts("PASS actual two-key ISR: boot hold, bounce, release click, one-shot hold, STOP only on K2, chord capture through partial release, overflow");return 0;
}
