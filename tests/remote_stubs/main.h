#ifndef REMOTE_TEST_MAIN_H
#define REMOTE_TEST_MAIN_H
#include <stdint.h>
typedef struct { uint32_t KR,PR,RLR,SR; } TestIwdg;
extern TestIwdg test_iwdg;
#define IWDG (&test_iwdg)
typedef struct {uint32_t CSR;} TestRcc;
extern TestRcc test_rcc;
#define RCC (&test_rcc)
#define RCC_CSR_RMVF (1UL<<24)
#define RCC_CSR_LSION 1U
#define RCC_CSR_LSIRDY 2U
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __enable_irq(void);
#define GPIO_PIN_RESET 0
#define GPIOB ((void *)1)
#define PB1_Pin 2U
#define PB10_Pin 1024U
int HAL_GPIO_ReadPin(void *port,uint16_t pin);
#endif
