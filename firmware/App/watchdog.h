#ifndef YFOC_WATCHDOG_H
#define YFOC_WATCHDOG_H

/**
 * @file watchdog.h
 * @brief 独立看门狗的喂狗监督。
 *
 * 只有主循环在跑、PWM 中断心跳在走、外环定时器已启动时外环心跳也在走，才喂狗。
 * 任一中断卡死会饿死优先级更低的主循环；中断被误关或定时器停摆则心跳不再前进。
 * 两种情况都在超时后复位，复位后定时器停止，PWM 引脚回到复位态（浮空输入）。
 */

/**
 * @brief 启动看门狗。在进入主循环前调用一次。
 */
void Watchdog_Start(void);

/**
 * @brief PWM 中断心跳，每个 PWM 周期调用。
 */
void Watchdog_BeatPwm(void);

/**
 * @brief 外环中断心跳，每个外环周期调用。
 */
void Watchdog_BeatCtrl(void);

/**
 * @brief 主循环每轮调用。自上次喂狗以来心跳都已前进才喂狗。
 */
void Watchdog_Service(void);

#endif
