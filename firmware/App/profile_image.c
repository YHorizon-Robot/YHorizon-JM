#include "profile_image.h"

#include <math.h>
#include <string.h>

#include "config.h"
#include "foc_encoder.h"
#include "foc_math.h"

_Static_assert(PROFILE_ECC_POINTS == FOC_ECC_BINS, "ECC table width");
_Static_assert(PROFILE_W_ECC + PROFILE_ECC_POINTS / 2U == PROFILE_WORDS, "profile layout");
_Static_assert(PROFILE_W_TABLE + PROFILE_COG_POINTS / 2U == PROFILE_TABLE_END, "cogging table layout");
CFG_STATIC_ASSERT(YP_CM_HARMONIC_MAX_MRAD == (uint16_t)(FOC_ENCODER_HARMONIC_MAX_RAD * 1000.0f + 0.5f),
                  "harmonic radius");
_Static_assert(sizeof(ProfileImage) <= 2048U, "profile exceeds a flash page");
_Static_assert(sizeof(ProfileImage) % 8U == 0U, "profile must fill whole flash double words");

float Profile_Float(uint32_t word)
{
  float value;
  memcpy(&value, &word, sizeof(value));
  return value;
}

uint32_t Profile_Word(float value)
{
  uint32_t word;
  memcpy(&word, &value, sizeof(word));
  return word;
}

static uint8_t InRange(uint32_t word, float min, float max)
{
  const float x = Profile_Float(word);
  return (uint8_t)(isfinite(x) && x >= min && x <= max);
}

static int16_t Half(const uint32_t *base, unsigned i)
{
  return (int16_t)(base[i / 2U] >> ((i & 1U) * 16U));
}

static uint8_t HarmonicOk(uint32_t sin_word, uint32_t cos_word)
{
  return (uint8_t)(hypotf(Profile_Float(sin_word), Profile_Float(cos_word)) <= FOC_ENCODER_HARMONIC_MAX_RAD);
}

static uint8_t ExtOk(const uint32_t *w)
{
  unsigned i;
  if (w[PROFILE_W_EXT_MAGIC] == 0U)
  {
    for (i = PROFILE_W_EXT_MAGIC + 1U; i < PROFILE_WORDS; ++i)
    {
      if (w[i] != 0U) { return 0U; }
    }
    return 1U;
  }
  if (w[PROFILE_W_EXT_MAGIC] != PROFILE_EXT_MAGIC ||
      !InRange(w[PROFILE_W_PSI], PROFILE_PSI_MIN, PROFILE_PSI_MAX) ||
      !InRange(w[PROFILE_W_KT], PROFILE_KT_MIN, PROFILE_KT_MAX) ||
      !InRange(w[PROFILE_W_J], PROFILE_J_MIN, PROFILE_J_MAX) ||
      !InRange(w[PROFILE_W_B], 0.0f, PROFILE_B_MAX) ||
      !InRange(w[PROFILE_W_COULOMB], 0.0f, CFG_FRICTION_MAX_A) ||
      !HarmonicOk(w[PROFILE_W_SIN1], w[PROFILE_W_COS1]) ||
      !InRange(w[PROFILE_W_MIT_KP], 0.0f, CFG_KP_MAX) ||
      !InRange(w[PROFILE_W_MIT_KD], 0.0f, CFG_KD_MAX) ||
      !InRange(w[PROFILE_W_BW], 0.0f, PROFILE_BW_MAX) ||
      !InRange(w[PROFILE_W_NOTCH_HZ], 0.0f, PROFILE_NOTCH_HZ_MAX) ||
      !InRange(w[PROFILE_W_NOTCH_DEPTH], 0.0f, PROFILE_NOTCH_DEPTH_MAX))
  {
    return 0U;
  }
  for (i = 0U; i < PROFILE_ECC_POINTS; ++i)
  {
    if (fabsf((float)Half(w + PROFILE_W_ECC, i)) > PROFILE_ECC_MAX_MRAD) { return 0U; }
  }
  return 1U;
}

uint8_t Profile_Validate(const uint32_t *w)
{
  const uint32_t flags = w[PROFILE_W_FLAGS];
  const uint32_t known = PROFILE_HAS_RL | PROFILE_HAS_CURRENT | PROFILE_HAS_PID | PROFILE_HAS_ENC |
                         PROFILE_HAS_AUX | PROFILE_HAS_COG | PROFILE_FRICTION_MASK |
                         PROFILE_HALF_POSITION_P;
  const uint32_t required = PROFILE_HAS_ENC | PROFILE_HAS_RL | PROFILE_HAS_CURRENT | PROFILE_HAS_PID;
  const uint32_t friction_ma = flags >> PROFILE_FRICTION_SHIFT;
  unsigned i;

  if ((flags & ~known) != 0U || ((flags & PROFILE_HAS_AUX) && !(flags & PROFILE_HAS_ENC))) { return 0U; }
  if ((flags & PROFILE_HALF_POSITION_P) && (flags & required) != required) { return 0U; }
  if (flags & PROFILE_HAS_FRICTION)
  {
    if ((flags & required) != required || friction_ma == 0U ||
        (float)friction_ma > CFG_FRICTION_MAX_A * 1000.0f) { return 0U; }
  }
  else if (friction_ma != 0U) { return 0U; }
  if ((flags & PROFILE_HAS_RL) &&
      (!InRange(w[PROFILE_W_RS], PROFILE_RS_MIN, PROFILE_RS_MAX) ||
       !InRange(w[PROFILE_W_LD], PROFILE_L_MIN, PROFILE_L_MAX) ||
       !InRange(w[PROFILE_W_LQ], PROFILE_L_MIN, PROFILE_L_MAX))) { return 0U; }
  if ((flags & PROFILE_HAS_CURRENT) &&
      (!InRange(w[PROFILE_W_CUR_KP], PROFILE_CUR_KP_MIN, CFG_CUR_KP_MAX) ||
       !InRange(w[PROFILE_W_CUR_KI], PROFILE_CUR_KI_MIN, CFG_CUR_KI_MAX))) { return 0U; }
  if (flags & PROFILE_HAS_ENC)
  {
    const uint8_t pp = (uint8_t)w[PROFILE_W_ENC];
    const int8_t dir = (int8_t)(w[PROFILE_W_ENC] >> 8);
    const int8_t torque = (int8_t)(w[PROFILE_W_ENC] >> 16);
    if (pp < CFG_CALI_PP_MIN || pp > CFG_CALI_PP_MAX ||
        (dir != 1 && dir != -1) || (torque != 1 && torque != -1) ||
        !InRange(w[PROFILE_W_OFFSET], 0.0f, FOC_TWO_PI)) { return 0U; }
  }
  if ((flags & PROFILE_HAS_PID) &&
      (!InRange(w[PROFILE_W_VEL_KP], 0.0f, CFG_KP_VEL_MAX) ||
       !InRange(w[PROFILE_W_VEL_KI], 0.0f, CFG_KI_VEL_MAX) ||
       !InRange(w[PROFILE_W_POS_KP], 0.0f, CFG_KP_POS_MAX) ||
       !InRange(w[PROFILE_W_POS_KI], 0.0f, CFG_KI_POS_MAX) ||
       !InRange(w[PROFILE_W_POS_KD], 0.0f, CFG_KD_POS_MAX))) { return 0U; }
  if (w[PROFILE_W_HARMONIC] != 0U &&
      (w[PROFILE_W_HARMONIC] != PROFILE_HARMONIC_MAGIC ||
       !HarmonicOk(w[PROFILE_W_SIN2], w[PROFILE_W_COS2]))) { return 0U; }
  if (flags & PROFILE_HAS_COG)
  {
    for (i = 0U; i < PROFILE_COG_POINTS; ++i)
    {
      if (fabsf((float)Half(w + PROFILE_W_TABLE, i)) > PROFILE_COG_MAX_MA) { return 0U; }
    }
  }
  return ExtOk(w);
}

uint8_t Profile_PersistedOk(const uint32_t *w)
{
  return (uint8_t)((w[PROFILE_W_FLAGS] & PROFILE_ALIGNMENT_FLAGS) == 0U &&
                   w[PROFILE_W_ENC] == 0U && w[PROFILE_W_OFFSET] == 0U);
}
