#ifndef MULTI_AXIS_H
#define MULTI_AXIS_H
#include <stdint.h>

uint8_t MultiAxis_Busy(void);
void MultiAxis_Stop(void);
void MultiAxis_Command(const uint8_t data[8], uint8_t node, uint8_t calibrated);
void MultiAxis_OnSyncIrq(const uint8_t data[8]);
/**
 * @brief 外环每拍调用的参考生成器。也负责多轴自身的超时与偏差停机。
 * @param position     输出轴实测位置，rad。
 * @param velocity     输出轴实测速度，rad/s。
 * @param reference    输出：位置参考，rad。
 * @param feedforward  输出：速度前馈，rad/s。
 * @return 1 表示本拍已给出参考；0 表示未开始或已停止，位置环保持原给定。
 */
uint8_t MultiAxis_Reference(float position, float velocity, float *reference, float *feedforward);
void MultiAxis_Service(void);
#endif
