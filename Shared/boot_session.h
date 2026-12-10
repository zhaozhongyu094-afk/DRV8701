#ifndef BOOT_SESSION_H
#define BOOT_SESSION_H
/* Warm-reset monotonic backup counter plus startup timing. This is a best-effort
 * boot tag, NOT randomness/authentication. Loss of backup power can repeat the
 * counter; every boot also clears FIFOs, authorization and all peer state. */
static uint32_t BootSession_Next(uint32_t salt)
{
    uint32_t n, id;
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_RCC_BKP_CLK_ENABLE();
    PWR->CR |= PWR_CR_DBP;
    n=((uint32_t)(BKP->DR2 & 0xFFFFU)<<16) | (BKP->DR1 & 0xFFFFU);
    ++n; if(!n) n=1U;
    BKP->DR1=n & 0xFFFFU; BKP->DR2=n>>16;
    id=n ^ (*(const uint32_t *)0x1FFFF7E8UL) ^ salt ^ SysTick->VAL;
    return id ? id : 1U;
}
#endif
