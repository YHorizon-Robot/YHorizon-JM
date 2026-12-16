#ifndef YFOC_GD32_BRIDGE_KILL_H
#define YFOC_GD32_BRIDGE_KILL_H

#include "gd32f30x.h"

/**
 * @brief 异常入口专用：清 TIMER0 POEN 关断功率桥。
 *
 * 只写一个寄存器，不调用驱动库、不依赖 RAM 中的状态，栈损坏时也可执行。
 * ISO/ISON 为低，POEN 清零后六路输出落到全关。TIMER0 未上电时写入无效，桥本就未开。
 */
static inline __attribute__((always_inline)) void Bridge_Kill(void)
{
  TIMER_CCHP(TIMER0) &= ~(uint32_t)TIMER_CCHP_POEN;
  __DSB();
}

#endif
