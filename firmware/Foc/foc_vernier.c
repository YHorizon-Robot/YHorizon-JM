#include "foc_vernier.h"

#include "encoder.h"
#include "foc_math.h"

#include <math.h>

/** @brief 校准得到的第二编码器零偏，单位是圈号（1 对应第二编码器 1/N2 圈）。 */
static float s_offset_index;

static float Foc_VernierWrap01(float x)
{
  x -= floorf(x);
  if (x < 0.0f)
  {
    x += 1.0f;
  }
  else if (x >= 1.0f)
  {
    x -= 1.0f;
  }
  return x;
}

void Foc_VernierSetOffset(float offset_index)
{
  s_offset_index = isfinite(offset_index) ? Foc_Clamp(offset_index, -0.5f, 0.5f) : 0.0f;
}

float Foc_VernierGetOffset(void)
{
  return s_offset_index;
}

float Foc_VernierIndexRaw(uint16_t raw1, uint16_t raw2)
{
  const float inv_cpr = 1.0f / (float)ENCODER_CPR;
  const float n1 = (float)CFG_VERNIER_TEETH1;
  const float n2 = (float)CFG_VERNIER_TEETH2;
  const float u = (float)raw1 * inv_cpr;
  float v = (float)CFG_ENC2_DIR * ((float)raw2 * inv_cpr);

  v = Foc_VernierWrap01(v - (CFG_ENC2_OFFSET_RAD * (1.0f / FOC_TWO_PI)));
  /* For motor position k + u turns and assembly offset b, external mesh
   * gives N2*v + N1*u = -N1*k + b (mod N2). */
  return Foc_VernierWrap01(v + ((n1 / n2) * u)) * n2;
}

uint8_t Foc_VernierRawAbs(uint16_t raw1, uint16_t raw2, float *raw_abs_out)
{
  const float n2 = (float)CFG_VERNIER_TEETH2;
  float phase;
  int32_t phase_index;
  int32_t motor_turn;

  if (raw_abs_out == 0)
  {
    return 0U;
  }

  phase = Foc_VernierIndexRaw(raw1, raw2) - s_offset_index;
  if (phase < 0.0f)
  {
    phase += n2;
  }
  else if (phase >= n2)
  {
    phase -= n2;
  }
  /** 相位索引在 [0, N2) 内，取整后可能等于 N2，对应圈号 0。 */
  phase_index = (int32_t)(phase + 0.5f);
  if (fabsf(phase - (float)phase_index) > CFG_VERNIER_RESIDUE_TOL)
  {
    return 0U;
  }
  if (phase_index >= (int32_t)CFG_VERNIER_TEETH2)
  {
    phase_index = 0;
  }

  /* With N1 = N2 - 1, the index is k. With N1 = N2 + 1 it is -k mod N2.
   * Apply this sign only after subtracting the measured sensor offset. */
#if (CFG_VERNIER_TEETH1 > CFG_VERNIER_TEETH2)
  motor_turn = (phase_index == 0) ? 0 : FOC_VERNIER_MOTOR_TURNS - phase_index;
#else
  motor_turn = phase_index;
#endif
  *raw_abs_out = (((float)motor_turn + ((float)raw1 / (float)ENCODER_CPR)) * FOC_TWO_PI);
  return 1U;
}

float Foc_VernierAlignAbs(float raw_abs, int8_t encoder_dir)
{
  if (encoder_dir >= 0)
  {
    return raw_abs;
  }
  return -raw_abs;
}
