#ifndef _TIMER_H_
#define _TIMER_H_

#include <stdint.h>

/* 1 ms 系统节拍，由 TIMER2 更新中断累加（上电从 0 开始） */
extern volatile uint32_t g_tick_ms;

/* TIMER2 初始化：252MHz / 252 / 1000 = 1kHz 更新中断，对应 Y75_Model 的 TIM2 */
void timer2_init(void);

#endif
