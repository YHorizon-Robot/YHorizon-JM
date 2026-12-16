#ifndef PIPELINE_H
#define PIPELINE_H

#include <stdint.h>

#include "can_protocol.h"
#include "foc_encoder.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PIPE_ECC_BINS FOC_ECC_BINS

/**
 * @brief 一键辨识的临时表。只在辨识运行期间使用，结果写入参数暂存后即可丢弃。
 */
typedef struct
{
  float cog_sum[PROFILE_COG_POINTS];
  float cog_hold[PROFILE_COG_POINTS];
  uint16_t cog_n[PROFILE_COG_POINTS];
  int16_t cog_ma[PROFILE_COG_POINTS];
  float ecc_sum[PIPE_ECC_BINS];
  uint16_t ecc_n[PIPE_ECC_BINS];
  int16_t ecc[PIPE_ECC_BINS];
} PipelineScratch;

/**
 * @brief 已提交参数记录 PRF2 区的解码结果。
 */
typedef struct
{
  float psi_wb;
  float kt_nm_a;
  float j_kgm2;
  float b_nm_s;
  float sin1_rad;
  float cos1_rad;
  float mit_kp;
  float mit_kd;
  float bandwidth_hz;
  float notch_hz;
  float notch_depth;
  float coulomb_a;
  int16_t ecc_mrad[PIPE_ECC_BINS];
} PipelineExt;

/**
 * @brief 把辨识临时表接到调用方提供的存储上。须在 Pipeline_Init 之前调用，
 *        且该存储在一次辨识从准备到写入暂存的全过程保持有效。
 * @param scratch  临时表。为空时后续辨识不能运行。
 */
void Pipeline_BindWork(PipelineScratch *scratch);

void Pipeline_Init(void);

/**
 * @brief 检查供电和温度并算好激励参数。不开桥，可在开中断时调用。
 * @return 0 可以开始；否则为校准错误码。
 */
uint8_t Pipeline_Prepare(uint16_t outer_deci_hz);
float Pipeline_OuterHz(void);

/**
 * @brief 打开下桥臂并开始流水线。须在 Pipeline_Prepare 成功之后、关中断时调用。
 * @return 0 可以进入运行；否则为校准错误码。
 */
uint8_t Pipeline_Start(void);

/**
 * @brief PWM 节拍上的流水线：采集、激励和保护。只在试验运行态调用。
 *        阶段求解交给主循环，等待期间保持输出、不推进节拍。
 * @return 0 继续；其他值为校准错误码。
 */
uint8_t Pipeline_OnPwm(uint16_t raw, float motor_rad, float motor_speed);

/**
 * @brief 主循环求解中断登记的任务。求解期间不写中断会读的状态。
 * @return 1 有结果等待 Pipeline_Commit。
 */
uint8_t Pipeline_Solve(void);

/**
 * @brief 推进到下一阶段。须在关中断且试验仍在运行时调用。
 * @return 0 继续；255 成功结束；其他值为校准错误码。
 */
uint8_t Pipeline_Commit(void);

/**
 * @brief 记录本拍电流。电角度是本拍控制使用的角度。
 */
void Pipeline_OnCurrent(float elec_rad, float ia_a, float ib_a);

/**
 * @brief 当前界面向导步骤，1 到 8。尚未开始时为 0。
 */
uint8_t Pipeline_UiStep(void);

/**
 * @brief 这次辨识已经接受的相电阻和 d 轴电感。还没测到的一项是 0。
 * @param[out] rs_ohm  相电阻，Ω。
 * @param[out] ld_h    d 轴电感，H。
 */
void Pipeline_MeasuredRl(float *rs_ohm, float *ld_h);

/**
 * @brief 把辨识结果写入参数暂存，含 PRF2 扩展。调用前须已经成功结束。
 */
void Pipeline_WriteStage(uint32_t *words);

/**
 * @brief 用暂存里的惯量、粘滞和转矩常数，按给定自然频率重算速度环、位置环和运控刚度。
 *        不改电流环、编码器和齿槽表，也不转动电机。不超过电流环带宽的 1/10，
 *        增益上限和 2 Hz 下限仍然有效。
 * @param words  已通过校验的参数暂存，须带 PRF2。
 * @param wn_hz  速度环自然频率，Hz，4～80。
 * @return 0 已写回增益；否则为校准错误码。
 */
uint8_t Pipeline_RedesignOuter(uint32_t *words, float wn_hz);

/**
 * @brief 本次测得的相电流零偏，随参数暂存一起提交。调用前须已经成功结束。
 * @param[out] ia_offset  A 相零偏，ADC count。
 * @param[out] ib_offset  B 相零偏，ADC count。
 * @return 1 表示有结果。
 */
uint8_t Pipeline_GetOffsets(float *ia_offset, float *ib_offset);

/**
 * @brief 结束激励和求解任务。试验改过的伺服配置由调用方整体放回。
 */
void Pipeline_Stop(void);

/**
 * @brief 用已提交参数整体替换运控前馈所用的磁链、惯量、粘滞和库仑摩擦。
 *        未提交的量填 0；转矩常数或惯量为 0 时不产生前馈。
 * @param ext  已提交参数；为空时不改动。
 */
void Pipeline_Restore(const PipelineExt *ext);

/**
 * @brief 已有可用的惯量和转矩常数，可以计算前馈。
 */
uint8_t Pipeline_HasPlant(void);

/**
 * @brief 加速度、粘滞和库仑前馈，折算到运控力矩单位。
 * @param v_out  输出轴速度指令，rad/s。
 * @param a_out  输出轴加速度指令，rad/s^2。
 */
float Pipeline_PlantTorquePu(float v_out, float a_out);

#ifdef __cplusplus
}
#endif

#endif /* PIPELINE_H */
