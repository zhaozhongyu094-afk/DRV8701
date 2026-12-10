#ifndef UI_TEST_HAL_H
#define UI_TEST_HAL_H
#include <stdint.h>
typedef enum { HAL_OK=0, HAL_ERROR=1, HAL_BUSY=2, HAL_TIMEOUT=3 } HAL_StatusTypeDef;
typedef struct { unsigned unused; } I2C_HandleTypeDef;
#define RCC_CSR_PINRSTF (1UL<<26U)
#define RCC_CSR_PORRSTF (1UL<<27U)
#define RCC_CSR_SFTRSTF (1UL<<28U)
#define RCC_CSR_IWDGRSTF (1UL<<29U)
#define RCC_CSR_WWDGRSTF (1UL<<30U)
#define RCC_CSR_LPWRRSTF (1UL<<31U)
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *,uint16_t,uint8_t *,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *,uint16_t,uint32_t,uint32_t);
#endif
