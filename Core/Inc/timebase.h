#ifndef TIMEBASE_H
#define TIMEBASE_H

#include <stdint.h>

/*
 * timebase.h - STM32F407 版毫秒时基。
 *
 * 与原 MSPM0 工程的区别：
 *   MSPM0 用 TIMG6 的 5ms 中断手动累加，分辨率只有 5ms；
 *   STM32 这边 HAL_Init() 已经把 SysTick 配成 1ms，直接用 HAL_GetTick()
 *   就有 1ms 分辨率，不需要自己再维护一个计数器。
 *
 * 对外接口保持和原工程一致，这样 ball_stepper_control.c 一行都不用改。
 * 所有时间比较仍然写成无符号差值形式 (uint32_t)(now - then) <= timeout，
 * 天然支持 32 位回绕。
 */

/* 保留接口：HAL_GetTick() 由 SysTick 维护，这里不需要清零 */
void Timebase_Reset(void);

/* 保留接口：STM32 上时间由 SysTick 自动推进，这里空实现 */
void Timebase_Advance5ms(void);

/* 读当前毫秒数，中断和主循环都可以安全调用 */
uint32_t Timebase_NowMs(void);

#endif
