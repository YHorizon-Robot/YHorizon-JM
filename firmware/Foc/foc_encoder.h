#ifndef FOC_ENCODER_H
#define FOC_ENCODER_H

#include <stdint.h>
#include "foc_math.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FOC_ENCODER_HARMONIC_MAX_RAD (0.05f)
/**
 * @brief 外环速度的二阶 PLL 自然频率，Hz。阻尼取 1/√2。
 *        发布的是积分状态 ω，不把比例项上的角度量化直接送进速度环。
 */
#define FOC_ENCODER_PLL_HZ (200.0f)
/** @brief 每圈机械角误差表的点数。 */
#define FOC_ECC_BINS (32U)

typedef struct
{
  uint8_t pole_pairs;
  int8_t  direction;
  float   electrical_offset_rad;
  float   vel_lpf_hz;
  float   sample_hz;
} Foc_EncoderConfig_t;

typedef struct
{
  float b0, b1, b2, a1, a2;
  float x1, x2, y1, y2;
} Foc_EncoderVelocityLpf_t;

typedef struct
{
  uint8_t pole_pairs;
  int8_t  direction;
  float   electrical_offset_rad;
  uint8_t initialized;
  float   last_raw_mech;
  float   harmonic_sin2;
  float   harmonic_cos2;
  /** @brief 每机械转一周的偏心项，加在二阶谐波之前。 */
  float   harmonic_sin1;
  float   harmonic_cos1;
  float   last_raw_correction;
  float   zero_correction; /* Directed correction at the stored physical zero. */
  /* Turn tracking and the NV zero stay in the original directed sensor coordinates. */
  float   mech_wrapped;
  /** @brief 整圈数。多圈角度 = mech_turns × 2π + mech_wrapped，不逐周期累加浮点增量。 */
  int32_t mech_turns;
  float   mech_unwrapped;
  float   mech_zero;
  /** @brief 上一有效机械角采样后，已由预测覆盖的时间。 */
  float   missed_sample_s;
  float   vel_hat;
  float   elec_angle;
  float   lpf_b0;
  float   lpf_b1;
  float   lpf_b2;
  float   lpf_a1;
  float   lpf_a2;
  /** @brief 速度滤波器的输入和状态均为原始传感器方向的机械 rad/s。 */
  float   lpf_x1;
  float   lpf_x2;
  float   lpf_y1;
  float   lpf_y2;
  float control_dt_s;
  /* Separate outer-loop biquad; input is the measured angle difference, never
   * the original 500 Hz LPF output. State is in raw-direction mechanical rad/s. */
  float control_lpf_hz;
  Foc_EncoderVelocityLpf_t control_lpf;
  /**
   * @brief 跟踪修正后原始机械角的二阶 PLL。ω 在传感器原始方向，读出时再乘方向。
   */
  float pll_theta;
  float pll_omega;
  float pll_kp;
  float pll_ki;
} Foc_Encoder_t;

void Foc_EncoderInit(Foc_Encoder_t *encoder, const Foc_EncoderConfig_t *config);
void Foc_EncoderReset(Foc_Encoder_t *encoder, float raw_mech_angle_rad);
void Foc_EncoderSeedAbs(Foc_Encoder_t *encoder, float raw_mech_angle_rad, float aligned_abs_rad);
/* Restore a single-turn sensor in the revolution nearest the saved zero.
 * Initial position is in [-pi, pi); runtime updates still accumulate turns. */
void Foc_EncoderSeedSingleTurn(Foc_Encoder_t *encoder, float raw_mech_angle_rad, float zero_aligned_rad);
/**
 * @brief  把多圈角度平移整数圈，单圈角度、电角度和速度都不变。
 * @param[in,out] encoder  编码器状态。
 * @param[in]     turns    平移的电机圈数，可为负。
 */
void Foc_EncoderShiftTurns(Foc_Encoder_t *encoder, int32_t turns);
void Foc_EncoderSetZero(Foc_Encoder_t *encoder);
void Foc_EncoderSetZeroAbs(Foc_Encoder_t *encoder, float zero_aligned_rad);
uint8_t Foc_EncoderUpdate(Foc_Encoder_t *encoder, float raw_mech_angle_rad, float dt_s);
void Foc_EncoderPredict(Foc_Encoder_t *encoder, float dt_s);
void Foc_EncoderSetAlignment(Foc_Encoder_t *encoder, int8_t direction, float electrical_offset_rad);
void Foc_EncoderSetPolePairs(Foc_Encoder_t *encoder, uint8_t pole_pairs);
/* Add sin2_rad*sin(2*raw) + cos2_rad*cos(2*raw) to the motor angle before applying
 * direction. Returns 0 without changing the setting if the radius exceeds the limit
 * or either coefficient is non-finite. A zero pair disables the correction. */
uint8_t Foc_EncoderSetHarmonicCorrection(Foc_Encoder_t *encoder, float sin2_rad, float cos2_rad);

/**
 * @brief 设置每圈一次的偏心补偿 a·sin(raw) + b·cos(raw)。
 * @param encoder   编码器状态。
 * @param sin1_rad  正弦系数，电机轴弧度。
 * @param cos1_rad  余弦系数，电机轴弧度。
 * @return 1 已写入。系数非有限或半径超过 FOC_ENCODER_HARMONIC_MAX_RAD 时返回 0。
 */
uint8_t Foc_EncoderSetFirstHarmonic(Foc_Encoder_t *encoder, float sin1_rad, float cos1_rad);

/**
 * @brief 设置 32 点机械角误差表，单位 mrad。传空指针则关闭。
 * @param mrad_lut  32 个点，覆盖一整圈；空指针关闭补偿。
 */
void Foc_EncoderSetEccLut(const int16_t *mrad_lut);

/**
 * @brief 读回误差表。
 * @param[out] mrad_lut  FOC_ECC_BINS 个点，可为空。表关闭时全为 0。
 * @return 1 表示补偿开启。
 */
uint8_t Foc_EncoderGetEccLut(int16_t *mrad_lut);

/**
 * @brief 用当前谐波和误差表重算单圈修正量。
 * @param encoder  编码器状态。
 */
void Foc_EncoderRefreshCorrection(Foc_Encoder_t *encoder);
/* Optional outer-loop Butterworth on the raw difference, fc in Hz. Zero selects the
 * 200 Hz PLL instead. Nonzero fc must be finite, below Nyquist and numerically
 * representable. Returns 0 without changes on invalid input. Enabling or retuning
 * seeds from the current control speed. It never changes Foc_EncoderGetVelocity(). */
uint8_t Foc_EncoderSetControlVelocityLpf(Foc_Encoder_t *encoder, float fc_hz);
/* Select order 1 or 2 for the independent outer-loop path. First order uses a
 * bilinear single-pole low-pass; order 2 is identical to the API above. Invalid
 * orders return 0 without changes, even when fc is zero. The original encoder
 * velocity, angle and missing-frame prediction remain unaffected. */
uint8_t Foc_EncoderSetControlVelocityLpfOrder(Foc_Encoder_t *encoder, float fc_hz, uint8_t order);

float Foc_EncoderGetMechUnwrapped(const Foc_Encoder_t *encoder);
float Foc_EncoderGetPosition(const Foc_Encoder_t *encoder);
float Foc_EncoderGetVelocity(const Foc_Encoder_t *encoder);
float Foc_EncoderGetControlVelocity(const Foc_Encoder_t *encoder);
float Foc_EncoderGetElectrical(const Foc_Encoder_t *encoder);
float Foc_EncoderGetMechWrapped(const Foc_Encoder_t *encoder);
float Foc_EncoderGetLastRaw(const Foc_Encoder_t *encoder);
uint8_t Foc_EncoderIsReady(const Foc_Encoder_t *encoder);

#ifdef __cplusplus
}
#endif

#endif /* FOC_ENCODER_H */
