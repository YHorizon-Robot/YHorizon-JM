#include "foc_encoder.h"

#include "foc_section.h"

#include <math.h>
#include <string.h>

static int16_t s_ecc_mrad[FOC_ECC_BINS];
static uint8_t s_ecc_on;

#define FOC_VEL_LPF_SQRT2  (1.41421356237f)

static void Foc_EncoderInitVelLpf(Foc_Encoder_t *encoder, float sample_hz, float fc_hz)
{
  const float T = 1.0f / sample_hz;
  const float w = FOC_TWO_PI * fc_hz;
  const float K = 2.0f / T;
  const float w2 = w * w;
  const float a0 = (K * K) + (FOC_VEL_LPF_SQRT2 * K * w) + w2;

  encoder->lpf_b0 = w2 / a0;
  encoder->lpf_b1 = (2.0f * w2) / a0;
  encoder->lpf_b2 = encoder->lpf_b0;
  encoder->lpf_a1 = ((-2.0f * K * K) + (2.0f * w2)) / a0;
  encoder->lpf_a2 = ((K * K) - (FOC_VEL_LPF_SQRT2 * K * w) + w2) / a0;
}

static void Foc_EncoderClearVelLpf(Foc_Encoder_t *encoder)
{
  encoder->lpf_x1 = 0.0f;
  encoder->lpf_x2 = 0.0f;
  encoder->lpf_y1 = 0.0f;
  encoder->lpf_y2 = 0.0f;
}

static float Foc_EncoderLpfStep(Foc_Encoder_t *encoder, float x)
{
  const float y = (encoder->lpf_b0 * x)
                + (encoder->lpf_b1 * encoder->lpf_x1)
                + (encoder->lpf_b2 * encoder->lpf_x2)
                - (encoder->lpf_a1 * encoder->lpf_y1)
                - (encoder->lpf_a2 * encoder->lpf_y2);

  encoder->lpf_x2 = encoder->lpf_x1;
  encoder->lpf_x1 = x;
  encoder->lpf_y2 = encoder->lpf_y1;
  encoder->lpf_y1 = y;
  return y;
}

/**
 * @brief 把 PLL 角度对齐到当前修正角，不改速度。
 */
static void Foc_EncoderRebasePll(Foc_Encoder_t *encoder, float corrected_raw)
{
  encoder->pll_theta = Foc_WrapAngle0To2Pi(corrected_raw);
}

/**
 * @brief 用实测修正角走一步二阶 PLL。发布量是 ω，比例项只推进内部角度。
 */
static void Foc_EncoderPllStep(Foc_Encoder_t *encoder, float corrected_raw, float dt_s)
{
  const float error = Foc_WrapAngleToPi(corrected_raw - encoder->pll_theta);
  const float omega = encoder->pll_omega + (encoder->pll_ki * error * dt_s);

  encoder->pll_omega = omega;
  encoder->pll_theta = Foc_WrapAngle0To2Pi(
      encoder->pll_theta + ((omega + (encoder->pll_kp * error)) * dt_s));
}

static void Foc_EncoderSeedControlLpf(Foc_Encoder_t *encoder, float velocity)
{
  encoder->control_lpf.x1 = velocity;
  encoder->control_lpf.x2 = velocity;
  encoder->control_lpf.y1 = velocity;
  encoder->control_lpf.y2 = velocity;
}

static void Foc_EncoderControlLpfStep(Foc_Encoder_t *encoder, float measured_velocity)
{
  Foc_EncoderVelocityLpf_t *lpf = &encoder->control_lpf;
  const float y = lpf->b0 * measured_velocity + lpf->b1 * lpf->x1 + lpf->b2 * lpf->x2
                  - lpf->a1 * lpf->y1 - lpf->a2 * lpf->y2;
  lpf->x2 = lpf->x1;
  lpf->x1 = measured_velocity;
  lpf->y2 = lpf->y1;
  lpf->y1 = y;
}

/**
 * @brief 32 点误差表在单圈机械角上的线性插值，单位 rad。
 */
static float Foc_EncoderEcc(float raw)
{
  float wrapped;
  float index;
  float frac;
  unsigned i;
  unsigned j;

  if (s_ecc_on == 0U) { return 0.0f; }
  wrapped = Foc_WrapAngle0To2Pi(raw);
  index = wrapped * ((float)FOC_ECC_BINS / FOC_TWO_PI);
  i = (unsigned)index % FOC_ECC_BINS;
  j = (i + 1U) % FOC_ECC_BINS;
  frac = index - floorf(index);
  return 0.001f * ((float)s_ecc_mrad[i] + frac * ((float)s_ecc_mrad[j] - (float)s_ecc_mrad[i]));
}

static float Foc_EncoderHarmonic(const Foc_Encoder_t *encoder, float raw)
{
  float s1;
  float c1;
  float s2;
  float c2;
  float correction = Foc_EncoderEcc(raw);

  if (encoder->harmonic_sin1 != 0.0f || encoder->harmonic_cos1 != 0.0f)
  {
    Foc_SinCos(raw, &s1, &c1);
    correction += encoder->harmonic_sin1 * s1 + encoder->harmonic_cos1 * c1;
  }
  if (encoder->harmonic_sin2 != 0.0f || encoder->harmonic_cos2 != 0.0f)
  {
    Foc_SinCos(2.0f * raw, &s2, &c2);
    correction += encoder->harmonic_sin2 * s2 + encoder->harmonic_cos2 * c2;
  }
  return correction;
}

static float Foc_EncoderCorrectedMech(const Foc_Encoder_t *encoder)
{
  return encoder->mech_wrapped + (float)encoder->direction * encoder->last_raw_correction;
}

static void Foc_EncoderUpdateElectrical(Foc_Encoder_t *encoder)
{
  encoder->elec_angle = Foc_WrapAngle0To2Pi(
      (float)encoder->pole_pairs * Foc_EncoderCorrectedMech(encoder) + encoder->electrical_offset_rad);
}

/**
 * @brief 由整圈数和单圈角度合成多圈角度。
 *
 * 多圈角度到几十弧度以后，float 的最小刻度和一个编码器计数相当，逐周期累加增量
 * 会让每一步都按同一方向舍入，位置比例误差可到 0.5%。整圈数单独用整数记，
 * 多圈角度每次重新合成，误差不累积。
 */
static void Foc_EncoderCompose(Foc_Encoder_t *encoder)
{
  encoder->mech_unwrapped = ((float)encoder->mech_turns * FOC_TWO_PI) + encoder->mech_wrapped;
}

/**
 * @brief 把给定的多圈角度拆成整圈数，单圈部分以当前 mech_wrapped 为准。
 */
static void Foc_EncoderSplit(Foc_Encoder_t *encoder, float unwrapped_rad)
{
  encoder->mech_turns = (int32_t)floorf(
      ((unwrapped_rad - encoder->mech_wrapped) / FOC_TWO_PI) + 0.5f);
  Foc_EncoderCompose(encoder);
}

void Foc_EncoderInit(Foc_Encoder_t *encoder, const Foc_EncoderConfig_t *config)
{
  encoder->pole_pairs = config->pole_pairs;
  encoder->direction = (config->direction < 0) ? -1 : 1;
  encoder->electrical_offset_rad = config->electrical_offset_rad;
  encoder->initialized = 0U;
  encoder->last_raw_mech = 0.0f;
  encoder->harmonic_sin2 = 0.0f;
  encoder->harmonic_cos2 = 0.0f;
  encoder->harmonic_sin1 = 0.0f;
  encoder->harmonic_cos1 = 0.0f;
  encoder->last_raw_correction = 0.0f;
  encoder->zero_correction = 0.0f;
  encoder->mech_wrapped = 0.0f;
  encoder->mech_turns = 0;
  encoder->mech_unwrapped = 0.0f;
  encoder->mech_zero = 0.0f;
  encoder->missed_sample_s = 0.0f;
  encoder->vel_hat = 0.0f;
  encoder->elec_angle = 0.0f;
  encoder->control_dt_s = 1.0f / config->sample_hz;
  encoder->control_lpf_hz = 0.0f;
  encoder->control_lpf = (Foc_EncoderVelocityLpf_t){0};
  {
    const float wn = FOC_TWO_PI * FOC_ENCODER_PLL_HZ;
    const float zeta = 0.70710678118f;
    encoder->pll_kp = 2.0f * zeta * wn;
    encoder->pll_ki = wn * wn;
  }
  encoder->pll_theta = 0.0f;
  encoder->pll_omega = 0.0f;
  Foc_EncoderInitVelLpf(encoder, config->sample_hz, config->vel_lpf_hz);
  Foc_EncoderClearVelLpf(encoder);
}

void Foc_EncoderSetAlignment(Foc_Encoder_t *encoder, int8_t direction, float electrical_offset_rad)
{
  encoder->direction = (direction < 0) ? -1 : 1;
  encoder->electrical_offset_rad = electrical_offset_rad;
  encoder->vel_hat = Foc_ApplyEncoderDirToMechVelocity(encoder->lpf_y1, encoder->direction);
  Foc_EncoderSetZeroAbs(encoder, encoder->mech_zero);
}

void Foc_EncoderSetPolePairs(Foc_Encoder_t *encoder, uint8_t pole_pairs)
{
  encoder->pole_pairs = pole_pairs;
}

static void Foc_EncoderRefresh(Foc_Encoder_t *encoder)
{
  if (encoder->initialized == 0U) { return; }
  encoder->last_raw_correction = Foc_EncoderHarmonic(encoder, encoder->last_raw_mech);
  Foc_EncoderRebasePll(encoder, encoder->last_raw_mech + encoder->last_raw_correction);
  Foc_EncoderUpdateElectrical(encoder);
}

uint8_t Foc_EncoderSetHarmonicCorrection(Foc_Encoder_t *encoder, float sin2_rad, float cos2_rad)
{
  if (!(hypotf(sin2_rad, cos2_rad) <= FOC_ENCODER_HARMONIC_MAX_RAD)) { return 0U; }
  encoder->harmonic_sin2 = sin2_rad;
  encoder->harmonic_cos2 = cos2_rad;
  Foc_EncoderSetZeroAbs(encoder, encoder->mech_zero);
  Foc_EncoderRefresh(encoder);
  return 1U;
}

uint8_t Foc_EncoderSetFirstHarmonic(Foc_Encoder_t *encoder, float sin1_rad, float cos1_rad)
{
  if (!(hypotf(sin1_rad, cos1_rad) <= FOC_ENCODER_HARMONIC_MAX_RAD)) { return 0U; }
  encoder->harmonic_sin1 = sin1_rad;
  encoder->harmonic_cos1 = cos1_rad;
  Foc_EncoderSetZeroAbs(encoder, encoder->mech_zero);
  Foc_EncoderRefresh(encoder);
  return 1U;
}

void Foc_EncoderSetEccLut(const int16_t *mrad_lut)
{
  if (mrad_lut == 0)
  {
    memset(s_ecc_mrad, 0, sizeof(s_ecc_mrad));
    s_ecc_on = 0U;
    return;
  }
  memcpy(s_ecc_mrad, mrad_lut, sizeof(s_ecc_mrad));
  s_ecc_on = 1U;
}

uint8_t Foc_EncoderGetEccLut(int16_t *mrad_lut)
{
  if (mrad_lut != 0) { memcpy(mrad_lut, s_ecc_mrad, sizeof(s_ecc_mrad)); }
  return s_ecc_on;
}

void Foc_EncoderRefreshCorrection(Foc_Encoder_t *encoder)
{
  if (encoder == 0) { return; }
  Foc_EncoderRefresh(encoder);
}

uint8_t Foc_EncoderSetControlVelocityLpf(Foc_Encoder_t *encoder, float fc_hz)
{
  return Foc_EncoderSetControlVelocityLpfOrder(encoder, fc_hz, 2U);
}

uint8_t Foc_EncoderSetControlVelocityLpfOrder(Foc_Encoder_t *encoder, float fc_hz, uint8_t order)
{
  if (order != 1U && order != 2U) { return 0U; }
  if (!isfinite(fc_hz) || fc_hz < 0.0f) { return 0U; }
  if (fc_hz == 0.0f)
  {
    encoder->control_lpf_hz = 0.0f;
    Foc_EncoderSeedControlLpf(encoder, 0.0f);
    return 1U;
  }
  if (!(encoder->control_dt_s > 0.0f) ||
      fc_hz >= 0.5f / encoder->control_dt_s) { return 0U; }

  const float w = FOC_TWO_PI * fc_hz;
  const float K = 2.0f / encoder->control_dt_s;
  Foc_EncoderVelocityLpf_t lpf = {0};
  if (order == 1U)
  {
    lpf.b0 = w / (K + w);
    lpf.b1 = lpf.b0;
    lpf.a1 = (w - K) / (w + K);
  }
  else
  {
    const float w2 = w * w;
    const float a0 = K * K + FOC_VEL_LPF_SQRT2 * K * w + w2;
    lpf.b0 = w2 / a0;
    lpf.b1 = 2.0f * w2 / a0;
    lpf.b2 = lpf.b0;
    lpf.a1 = (-2.0f * K * K + 2.0f * w2) / a0;
    lpf.a2 = (K * K - FOC_VEL_LPF_SQRT2 * K * w + w2) / a0;
  }
  /* Reject a cutoff so small that float coefficients lose the stable DC pole. */
  if (!(lpf.b0 > 0.0f) || !(lpf.a2 < 1.0f) || !(1.0f + lpf.a1 + lpf.a2 > 0.0f))
    return 0U;
  const float velocity = (float)encoder->direction * Foc_EncoderGetControlVelocity(encoder);
  encoder->control_lpf = lpf;
  encoder->control_lpf_hz = fc_hz;
  Foc_EncoderSeedControlLpf(encoder, velocity);
  return 1U;
}

void Foc_EncoderReset(Foc_Encoder_t *encoder, float raw_mech_angle_rad)
{
  const float aligned = Foc_ApplyEncoderDirToMechTheta(raw_mech_angle_rad, encoder->direction);
  encoder->last_raw_mech = raw_mech_angle_rad;
  encoder->last_raw_correction = Foc_EncoderHarmonic(encoder, raw_mech_angle_rad);
  encoder->mech_wrapped = aligned;
  encoder->mech_turns = 0;
  encoder->mech_unwrapped = aligned;
  Foc_EncoderUpdateElectrical(encoder);
  encoder->missed_sample_s = 0.0f;
  encoder->vel_hat = 0.0f;
  encoder->pll_omega = 0.0f;
  Foc_EncoderRebasePll(encoder, raw_mech_angle_rad + encoder->last_raw_correction);
  Foc_EncoderClearVelLpf(encoder);
  Foc_EncoderSeedControlLpf(encoder, 0.0f);
  encoder->initialized = 1U;
}

void Foc_EncoderSeedAbs(Foc_Encoder_t *encoder, float raw_mech_angle_rad, float aligned_abs_rad)
{
  encoder->last_raw_mech = raw_mech_angle_rad;
  encoder->last_raw_correction = Foc_EncoderHarmonic(encoder, raw_mech_angle_rad);
  encoder->mech_wrapped = Foc_ApplyEncoderDirToMechTheta(raw_mech_angle_rad, encoder->direction);
  Foc_EncoderSplit(encoder, aligned_abs_rad);
  Foc_EncoderUpdateElectrical(encoder);
  encoder->missed_sample_s = 0.0f;
  Foc_EncoderRebasePll(encoder, raw_mech_angle_rad + encoder->last_raw_correction);
  encoder->initialized = 1U;
}

void Foc_EncoderSeedSingleTurn(Foc_Encoder_t *encoder, float raw_mech_angle_rad, float zero_aligned_rad)
{
  Foc_EncoderReset(encoder, raw_mech_angle_rad);
  /* A single-turn sensor cannot recover the old turn count. Choose the
   * equivalent directed angle nearest the persistent zero, including when
   * SET_ZERO was issued after several turns or across the sensor wrap. */
  Foc_EncoderSplit(encoder, zero_aligned_rad
                            + Foc_WrapAngleToPi(encoder->mech_wrapped - zero_aligned_rad));
  Foc_EncoderSetZeroAbs(encoder, zero_aligned_rad);
}

void Foc_EncoderShiftTurns(Foc_Encoder_t *encoder, int32_t turns)
{
  encoder->mech_turns += turns;
  Foc_EncoderCompose(encoder);
}

void Foc_EncoderSetZero(Foc_Encoder_t *encoder)
{
  encoder->mech_zero = encoder->mech_unwrapped;
  encoder->zero_correction = (float)encoder->direction * encoder->last_raw_correction;
}

void Foc_EncoderSetZeroAbs(Foc_Encoder_t *encoder, float zero_aligned_rad)
{
  encoder->mech_zero = zero_aligned_rad;
  const float raw_zero = Foc_WrapAngle0To2Pi((float)encoder->direction * zero_aligned_rad);
  encoder->zero_correction = (float)encoder->direction * Foc_EncoderHarmonic(encoder, raw_zero);
}

void Foc_EncoderPredict(Foc_Encoder_t *encoder, float dt_s)
{
  float d_mech;
  float d_elec;

  if ((encoder->initialized == 0U) || (dt_s <= 0.0f))
  {
    return;
  }

  d_mech = encoder->vel_hat * dt_s;
  d_elec = d_mech * (float)encoder->pole_pairs;
  {
    const float next = encoder->mech_wrapped + d_mech;
    if (next >= FOC_TWO_PI)
    {
      encoder->mech_turns++;
    }
    else if (next < 0.0f)
    {
      encoder->mech_turns--;
    }
    encoder->mech_wrapped = Foc_WrapAngle0To2Pi(next);
    Foc_EncoderCompose(encoder);
  }
  encoder->elec_angle = Foc_WrapAngle0To2Pi(encoder->elec_angle + d_elec);
  /* Hold the correction at its last measurement. Both angles extrapolate with the
   * same corrected velocity until the sensor provides a new observation. */
  encoder->pll_theta = Foc_WrapAngle0To2Pi(encoder->pll_theta + (encoder->pll_omega * dt_s));
  encoder->missed_sample_s += dt_s;
}

YFOC_CCM uint8_t Foc_EncoderUpdate(Foc_Encoder_t *encoder, float raw_mech_angle_rad, float dt_s)
{
  float aligned;
  float delta;
  float raw_velocity;

  aligned = Foc_ApplyEncoderDirToMechTheta(raw_mech_angle_rad, encoder->direction);

  if (encoder->initialized == 0U)
  {
    Foc_EncoderReset(encoder, raw_mech_angle_rad);
    return 1U;
  }

  if (dt_s <= 0.0f)
  {
    return 0U;
  }

  /** 单圈角度相邻两次相差超过半圈，说明跨过了 0/2π 接缝。 */
  delta = aligned - encoder->mech_wrapped;
  if (delta < -FOC_PI)
  {
    encoder->mech_turns++;
  }
  else if (delta >= FOC_PI)
  {
    encoder->mech_turns--;
  }
  /* Use only measured mechanical angles. Predictions and electrical realignment
   * do not supply a velocity observation. */
  const float correction = Foc_EncoderHarmonic(encoder, raw_mech_angle_rad);
  raw_velocity = Foc_WrapAngleToPi((raw_mech_angle_rad - encoder->last_raw_mech)
                                   + (correction - encoder->last_raw_correction))
                 / (dt_s + encoder->missed_sample_s);
  encoder->last_raw_mech = raw_mech_angle_rad;
  encoder->last_raw_correction = correction;
  encoder->missed_sample_s = 0.0f;
  encoder->mech_wrapped = aligned;
  Foc_EncoderCompose(encoder);
  Foc_EncoderUpdateElectrical(encoder);

  encoder->vel_hat = Foc_ApplyEncoderDirToMechVelocity(Foc_EncoderLpfStep(encoder, raw_velocity),
                                                       encoder->direction);
  Foc_EncoderPllStep(encoder, raw_mech_angle_rad + correction, dt_s);
  if (encoder->control_lpf_hz > 0.0f)
  {
    Foc_EncoderControlLpfStep(encoder, raw_velocity);
  }

  return 1U;
}

float Foc_EncoderGetMechUnwrapped(const Foc_Encoder_t *encoder)
{
  return encoder->mech_unwrapped + (float)encoder->direction * encoder->last_raw_correction;
}

float Foc_EncoderGetPosition(const Foc_Encoder_t *encoder)
{
  return (encoder->mech_unwrapped - encoder->mech_zero)
         + ((float)encoder->direction * encoder->last_raw_correction - encoder->zero_correction);
}

float Foc_EncoderGetVelocity(const Foc_Encoder_t *encoder)
{
  return encoder->vel_hat;
}

float Foc_EncoderGetControlVelocity(const Foc_Encoder_t *encoder)
{
  if (encoder->control_lpf_hz > 0.0f)
    return Foc_ApplyEncoderDirToMechVelocity(encoder->control_lpf.y1, encoder->direction);
  return Foc_ApplyEncoderDirToMechVelocity(encoder->pll_omega, encoder->direction);
}

float Foc_EncoderGetElectrical(const Foc_Encoder_t *encoder)
{
  return encoder->elec_angle;
}

float Foc_EncoderGetMechWrapped(const Foc_Encoder_t *encoder)
{
  return Foc_WrapAngle0To2Pi(Foc_EncoderCorrectedMech(encoder));
}

float Foc_EncoderGetLastRaw(const Foc_Encoder_t *encoder)
{
  return encoder->last_raw_mech;
}

uint8_t Foc_EncoderIsReady(const Foc_Encoder_t *encoder)
{
  return encoder->initialized;
}
