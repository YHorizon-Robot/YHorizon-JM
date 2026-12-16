#ifndef YFOC_PROTECT_H
#define YFOC_PROTECT_H

#include <stdint.h>

/**
 * @file protect.h
 * @brief 母线电压和电机热保护的判定。
 *
 * 本模块只维护判定状态并返回结论，不操作桥臂。跳闸、限幅由伺服层执行，
 * 关桥路径仍只有 Servo_Trip 一条。母线部分只在 PWM ISR 中调用，热模型只在外环
 * ISR 中调用，各自写各自的状态。
 */

/**
 * @brief 复位全部判定状态，上电时调用。
 */
void Protect_Init(void);

/**
 * @brief 母线电压判定，PWM ISR 每个有效电流采样调用一次。
 * @param vbus    本拍母线电压，V。非有限值按欠压处理。
 * @param driving 1 表示桥臂正在输出。欠压只在输出时计数，过压始终计数。
 * @return 需要跳闸的故障位（SERVO_FAULT_*），0 表示无。
 */
uint16_t Protect_Bus(float vbus, uint8_t driving);

/**
 * @brief 重新开始母线确认计数。开桥、跳闸、清错时调用。
 */
void Protect_RearmBus(void);

/**
 * @brief 回馈电流允许比例，0～1。母线从 CFG_VBUS_REGEN_V 到 CFG_VBUS_OV_V 线性降到 0。
 */
float Protect_RegenScale(void);

/**
 * @brief I²t 热模型，外环 ISR 每拍调用一次。
 * @param i_sq 本拍电流幅值平方 id² + iq²，A²。
 * @return 需要跳闸的故障位（SERVO_FAULT_*），0 表示无。
 */
uint16_t Protect_Thermal(float i_sq);

/**
 * @brief 当前允许的 q 轴电流幅值，A。热降额时为额定电流，否则为 CFG_I_MAX_A。
 */
float Protect_CurrentLimit(void);

/**
 * @brief 保护相关的警告位（SERVO_WARN_*）。
 */
uint8_t Protect_Warning(void);

/**
 * @brief 判断已闩锁的保护故障是否满足清除条件。
 * @param fault 当前闩锁的故障位。
 * @param vbus  当前母线电压，V。
 * @return 1 表示可以清除。
 */
uint8_t Protect_FaultClearable(uint16_t fault, float vbus);

#endif
