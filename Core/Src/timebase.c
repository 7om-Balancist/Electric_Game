#include "timebase.h"

#include "main.h"

/*
 * timebase.c - STM32F407 版毫秒时基。
 *
 * 原工程在 TIMG6 的 5ms 中断里调用 Timebase_Advance5ms() 累加，
 * STM32 这边 HAL_Init() 已经把 SysTick 配成 1ms 并对 HAL_IncTick() 计数，
 * 所以 Timebase_NowMs() 直接返回 HAL_GetTick() 即可。
 *
 * 注意：SysTick 中断优先级是 15（最低），它不会被控制循环饿死，
 * 因为主循环里没有任何长时间关中断的代码。
 */

void Timebase_Reset(void)
{
    /* HAL 的 tick 从复位开始计，无需清零 */
}

void Timebase_Advance5ms(void)
{
    /* 空实现：时间由 SysTick 自动推进 */
}

uint32_t Timebase_NowMs(void)
{
    return HAL_GetTick();
}
