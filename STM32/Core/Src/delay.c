#include "delay.h"

/* DWT 周期计数器计时，无需占用 SysTick，避免与 HAL 的 SysTick 冲突。
 * delay_us 采用 DWT；delay_ms 采用 HAL_Delay（HAL 内部维护 1ms 时基）。 */

static u32 fac_us = 0;   /* 每微秒对应的 DWT 计数 */

void delay_init(void)
{
    /* 使能 DWT 计数器 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* SystemCoreClock / 1MHz = 每微秒计数值 */
    fac_us = SystemCoreClock / 1000000U;
}

void delay_us(u32 nus)
{
    u32 start = DWT->CYCCNT;
    u32 ticks = nus * fac_us;
    while ((u32)(DWT->CYCCNT - start) < ticks) {
        /* 等待 */
    }
}

void delay_ms(u16 nms)
{
    HAL_Delay(nms);
}
