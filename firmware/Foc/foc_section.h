#ifndef FOC_SECTION_H
#define FOC_SECTION_H

/**
 * @brief 把函数放进 G4 的 CCM，专门给 PWM 中断这条热路径。
 *        170 MHz、Flash 5 个等待时，电流环和辨识抢同一块指令缓存，
 *        中断会超过 50 µs，主循环喂不了看门狗。CCM 取指不占这条缓存。
 *        其它芯片没有这段内存，宏是空的。只依赖编译器给的芯片宏，不依赖板卡配置。
 */
#ifdef STM32G431xx
#define YFOC_CCM __attribute__((section(".ccmram"), noinline))
#else
#define YFOC_CCM
#endif

#endif /* FOC_SECTION_H */
