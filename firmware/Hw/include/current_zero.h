#ifndef CURRENT_ZERO_H
#define CURRENT_ZERO_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#define CURRENT_ZERO_WINDOW_SAMPLES (512U)
#define CURRENT_ZERO_MAX_CHANGE (8.0f)
/* Disabled G4 hardware measures about 4.9 ADC counts RMS per channel. */
#define CURRENT_ZERO_MAX_VARIANCE (64.0f)

/* Zero tracking learns only from fresh, disabled-bridge, stationary samples.
   The driver owns those gates; this helper never infers zero from small Iq. */
typedef struct
{
  float initial_a, initial_b;
  float mean_a, mean_b, m2_a, m2_b;
  uint32_t settle_samples, stable_samples;
  uint16_t raw_min, raw_max, count;
  volatile uint8_t ready;
} CurrentZero_t;

static inline void CurrentZero_Reset(CurrentZero_t *zero)
{
  zero->stable_samples = 0U;
  zero->count = 0U;
  zero->mean_a = zero->mean_b = zero->m2_a = zero->m2_b = 0.0f;
  zero->ready = 0U;
}

static inline void CurrentZero_Init(CurrentZero_t *zero, float initial_a, float initial_b,
                                    uint32_t settle_samples, uint16_t raw_min, uint16_t raw_max)
{
  memset(zero, 0, sizeof(*zero));
  zero->initial_a = initial_a;
  zero->initial_b = initial_b;
  zero->settle_samples = settle_samples;
  zero->raw_min = raw_min;
  zero->raw_max = raw_max;
}

/* Both channels commit together. The +/-8-count bound is anchored to startup,
   so repeated accepted windows cannot walk the offset towards real current. */
static inline uint8_t CurrentZero_Observe(CurrentZero_t *zero, uint8_t allowed, uint8_t fresh,
                                         float raw_a, float raw_b,
                                         volatile float *offset_a, volatile float *offset_b)
{
  if (!allowed || !fresh || !isfinite(raw_a) || !isfinite(raw_b) ||
      raw_a < zero->raw_min || raw_a > zero->raw_max ||
      raw_b < zero->raw_min || raw_b > zero->raw_max)
  {
    CurrentZero_Reset(zero);
    return 0U;
  }
  if (zero->stable_samples < zero->settle_samples)
  {
    ++zero->stable_samples;
    return 0U;
  }
  ++zero->count;
  const float delta_a = (float)raw_a - zero->mean_a;
  const float delta_b = (float)raw_b - zero->mean_b;
  zero->mean_a += delta_a / (float)zero->count;
  zero->mean_b += delta_b / (float)zero->count;
  zero->m2_a += delta_a * ((float)raw_a - zero->mean_a);
  zero->m2_b += delta_b * ((float)raw_b - zero->mean_b);
  if (zero->count < CURRENT_ZERO_WINDOW_SAMPLES) { return 0U; }

  if (!(fabsf(zero->mean_a - zero->initial_a) <= CURRENT_ZERO_MAX_CHANGE) ||
      !(fabsf(zero->mean_b - zero->initial_b) <= CURRENT_ZERO_MAX_CHANGE) ||
      !(zero->m2_a <= CURRENT_ZERO_MAX_VARIANCE * (float)zero->count) ||
      !(zero->m2_b <= CURRENT_ZERO_MAX_VARIANCE * (float)zero->count))
  {
    CurrentZero_Reset(zero);
    return 0U;
  }
  *offset_a = zero->mean_a;
  *offset_b = zero->mean_b;
  zero->ready = 1U;
  zero->count = 0U;
  zero->mean_a = zero->mean_b = zero->m2_a = zero->m2_b = 0.0f;
  return 1U;
}

#endif
