#include "foc_encoder.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static const float dt = 0.00005f;

static void Near(const char *what, float actual, float expected, float tolerance)
{
  if (!isfinite(actual) || fabsf(actual - expected) > tolerance)
  {
    fprintf(stderr, "%s: got %.7f, expected %.7f\n", what, actual, expected);
    exit(1);
  }
}

static Foc_Encoder_t Init(int8_t direction, float raw)
{
  const Foc_EncoderConfig_t config = {14U, direction, 0.3f, 500.0f, 20000.0f};
  Foc_Encoder_t encoder;
  Foc_EncoderInit(&encoder, &config);
  Foc_EncoderUpdate(&encoder, raw, dt);
  return encoder;
}

static void TestElectricalAlignment(void)
{
  const float raw = 1.2f;
  Foc_Encoder_t encoder = Init(1, raw);
  Foc_EncoderSetPolePairs(&encoder, 7U);
  Foc_EncoderUpdate(&encoder, raw, dt);
  Near("stationary after pole pair change", Foc_EncoderGetVelocity(&encoder), 0.0f, 1e-6f);
  Foc_EncoderSetAlignment(&encoder, 1, -1.7f);
  Foc_EncoderUpdate(&encoder, raw, dt);
  Near("stationary after offset change", Foc_EncoderGetVelocity(&encoder), 0.0f, 1e-6f);
  Near("electrical alignment applied", Foc_EncoderGetElectrical(&encoder),
       Foc_WrapAngle0To2Pi(7.0f * raw - 1.7f), 1e-5f);

  Foc_Encoder_t reference = Init(1, raw);
  for (unsigned i = 1; i <= 160; ++i)
  {
    const float next = Foc_WrapAngle0To2Pi(raw + i * 0.04f);
    if (i == 80U)
    {
      Foc_EncoderSetAlignment(&encoder, 1, 2.1f);
      Foc_EncoderSetPolePairs(&encoder, 11U);
    }
    Foc_EncoderUpdate(&encoder, next, dt);
    Foc_EncoderUpdate(&reference, next, dt);
    Near("moving after electrical alignment", Foc_EncoderGetVelocity(&encoder),
         Foc_EncoderGetVelocity(&reference), 0.01f);
  }
  Near("steady mechanical rad/s", Foc_EncoderGetVelocity(&encoder), 800.0f, 0.03f);
}

static void TestMissedSamples(int8_t direction, int travel_sign, unsigned missed)
{
  const float displacement_per_tick = (float)travel_sign * 0.012f;
  const float raw = travel_sign > 0 ? FOC_TWO_PI - 0.004f : 0.004f;
  Foc_Encoder_t encoder = Init(direction, raw - (float)travel_sign * 0.001f);
  Foc_EncoderUpdate(&encoder, raw, dt);
  Foc_Encoder_t reference = encoder;
  const float start = Foc_EncoderGetMechUnwrapped(&encoder);
  const float velocity = Foc_EncoderGetVelocity(&encoder);
  float gap = 0.0f;
  for (unsigned i = 0; i < missed; ++i)
  {
    const float interval = (1.0f + 0.25f * i) * dt;
    Foc_EncoderPredict(&encoder, interval);
    gap += interval;
    Near("hold velocity on prediction", Foc_EncoderGetVelocity(&encoder), velocity, 1e-6f);
    Near("prediction advances position", Foc_EncoderGetMechUnwrapped(&encoder),
         start + velocity * gap, 3e-6f);
    Near("prediction keeps measured angle", Foc_EncoderGetLastRaw(&encoder), raw, 1e-6f);
  }
  const float full_displacement = displacement_per_tick * (gap + dt) / dt;
  const float recovered = Foc_WrapAngle0To2Pi(raw + full_displacement);
  Foc_EncoderUpdate(&encoder, recovered, dt);
  /* A single good interval with the same average velocity must drive the same LPF step. */
  Foc_EncoderUpdate(&reference, Foc_WrapAngle0To2Pi(raw + displacement_per_tick), dt);
  Near("recovery averages the entire measured interval", Foc_EncoderGetVelocity(&encoder),
       Foc_EncoderGetVelocity(&reference), 0.0004f);
  Near("recovery preserves turns at wrap", Foc_EncoderGetMechUnwrapped(&encoder),
       start + (float)direction * full_displacement, 3e-6f);
  Near("electrical angle on recovery", Foc_EncoderGetElectrical(&encoder),
       Foc_WrapAngle0To2Pi(14.0f * Foc_ApplyEncoderDirToMechTheta(recovered, direction) + 0.3f),
       1e-5f);
  /* The time represented by missing samples is consumed by the first real sample only. */
  Foc_EncoderUpdate(&encoder, Foc_WrapAngle0To2Pi(recovered + displacement_per_tick), dt);
  Foc_EncoderUpdate(&reference, Foc_WrapAngle0To2Pi(raw + 2.0f * displacement_per_tick), dt);
  Near("normal interval after recovery", Foc_EncoderGetVelocity(&encoder),
       Foc_EncoderGetVelocity(&reference), 0.0008f);
}

static void TestReseedAndDirection(void)
{
  const float raw = 0.3f;
  Foc_Encoder_t encoder = Init(1, raw);
  Foc_EncoderUpdate(&encoder, raw + 0.015625f, dt);
  Foc_Encoder_t reference = encoder;
  const float before = Foc_EncoderGetVelocity(&encoder);
  Foc_EncoderPredict(&encoder, dt);
  Foc_EncoderSetAlignment(&encoder, -1, 1.2f);
  Near("direction change preserves speed magnitude", Foc_EncoderGetVelocity(&encoder),
       -before, 1e-6f);

  const float seed = 1.25f;
  Foc_EncoderSeedAbs(&encoder, seed, 3.0f * FOC_TWO_PI - seed);
  Near("absolute seed preserves speed", Foc_EncoderGetVelocity(&encoder), -before, 1e-6f);
  Foc_EncoderShiftTurns(&encoder, -2);
  Near("late turn correction preserves speed", Foc_EncoderGetVelocity(&encoder), -before, 1e-6f);
  Foc_EncoderUpdate(&encoder, seed + 0.015625f, dt);
  Foc_EncoderUpdate(&reference, raw + 0.03125f, dt);
  Near("absolute seed establishes current measured angle and time", Foc_EncoderGetVelocity(&encoder),
       -Foc_EncoderGetVelocity(&reference), 0.0001f);
  Near("absolute position after late turn correction", Foc_EncoderGetMechUnwrapped(&encoder),
       FOC_TWO_PI - (seed + 0.015625f), 2e-6f);

  Foc_EncoderPredict(&encoder, dt);
  Foc_EncoderSeedSingleTurn(&encoder, seed, 3.0f * FOC_TWO_PI - seed);
  Near("single-turn startup clears speed", Foc_EncoderGetVelocity(&encoder), 0.0f, 1e-6f);
  Foc_EncoderUpdate(&encoder, seed, dt);
  Near("stationary after startup", Foc_EncoderGetVelocity(&encoder), 0.0f, 1e-6f);
}

static float Corrected(float raw, float sine, float cosine)
{
  return raw + sine * sinf(2.0f * raw) + cosine * cosf(2.0f * raw);
}

static void TestCorrectionCoordinates(int8_t direction)
{
  const float sine = -0.004f, cosine = 0.028f;
  const float raw_zero = FOC_TWO_PI - 0.008f; /* The correction crosses the raw seam. */
  const float raw_abs = 5.0f * FOC_TWO_PI + (float)direction * raw_zero;
  Foc_Encoder_t enc = Init(direction, raw_zero);
  Foc_EncoderSeedAbs(&enc, raw_zero, raw_abs);
  Foc_EncoderSetZero(&enc);
  Near("correction accepted", Foc_EncoderSetHarmonicCorrection(&enc, sine, cosine), 1, 0);
  Near("retune preserves physical zero", Foc_EncoderGetPosition(&enc), 0, 3e-6f);
  Near("stored NV zero remains raw", enc.mech_zero, raw_abs, 4e-6f);
  Near("uncorrected last raw", Foc_EncoderGetLastRaw(&enc), raw_zero, 0);
  const float corrected_zero = Corrected(raw_zero, sine, cosine);
  const float corrected_abs = 5.0f * FOC_TWO_PI + (float)direction * corrected_zero;
  Near("corrected turns at seam", Foc_EncoderGetMechUnwrapped(&enc), corrected_abs, 5e-6f);
  Near("corrected wrapped at seam", Foc_EncoderGetMechWrapped(&enc),
       Foc_WrapAngle0To2Pi((float)direction * corrected_zero), 3e-6f);
  Near("corrected electrical angle", Foc_EncoderGetElectrical(&enc),
       Foc_WrapAngle0To2Pi(14.0f * (float)direction * corrected_zero + 0.3f), 5e-5f);
  Foc_EncoderUpdate(&enc, raw_zero, dt);
  Near("retune stationary has no derivative impulse", Foc_EncoderGetVelocity(&enc), 0, 1e-6f);

  Near("reject out-of-radius vector", Foc_EncoderSetHarmonicCorrection(&enc, 0.04f, 0.04f), 0, 0);
  Near("reject infinity", Foc_EncoderSetHarmonicCorrection(&enc, INFINITY, 0), 0, 0);
  Near("reject NaN", Foc_EncoderSetHarmonicCorrection(&enc, 0, NAN), 0, 0);
  Near("invalid setter leaves old correction", Foc_EncoderGetMechUnwrapped(&enc), corrected_abs, 5e-6f);
  Foc_EncoderSeedAbs(&enc, raw_zero, raw_abs);
  Foc_EncoderSetZeroAbs(&enc, raw_abs);
  Foc_EncoderShiftTurns(&enc, 2);
  Near("vernier integer shift is applied once", Foc_EncoderGetPosition(&enc), 2.0f * FOC_TWO_PI, 6e-6f);
  Foc_EncoderSeedSingleTurn(&enc, raw_zero, raw_abs);
  Near("single turn boot with saved raw zero", Foc_EncoderGetPosition(&enc), 0, 5e-6f);
  const float raw_next = 0.31f;
  Foc_EncoderUpdate(&enc, raw_next, dt);
  Near("output through raw wrap", Foc_EncoderGetPosition(&enc),
       (float)direction * (Corrected(raw_next, sine, cosine) + FOC_TWO_PI - corrected_zero), 7e-6f);
  Near("accept limit", Foc_EncoderSetHarmonicCorrection(&enc, 0, FOC_ENCODER_HARMONIC_MAX_RAD), 1, 0);
  Near("disable", Foc_EncoderSetHarmonicCorrection(&enc, 0, 0), 1, 0);
  Near("disabled returns raw position", Foc_EncoderGetPosition(&enc),
       (float)direction * (raw_next + FOC_TWO_PI - raw_zero), 6e-6f);
}

static void TestDistortedMotion(int8_t direction, float speed)
{
  const float sine = -0.004f, cosine = 0.028f;
  Foc_Encoder_t enc = Init(direction, 1.0f);
  Foc_Encoder_t plain = enc;
  Foc_EncoderSetHarmonicCorrection(&enc, sine, cosine);
  Foc_EncoderSetControlVelocityLpf(&enc, 300.0f);
  float max_fixed = 0.0f, max_plain = 0.0f;
  float max_control = 0.0f;
  for (unsigned i = 0; i < 2200; i++)
  {
    const float truth = Foc_WrapAngle0To2Pi(1.0f + speed * i * dt);
    /* Invert the synthetic sensor map to generate its independently known raw angle. */
    float raw = truth;
    for (unsigned j = 0; j < 5; j++) { raw += truth - Corrected(raw, sine, cosine); }
    raw = Foc_WrapAngle0To2Pi(raw);
    if (i == 1333 || i == 1334)
    {
      Foc_EncoderPredict(&enc, dt);
      Foc_EncoderPredict(&plain, dt);
      continue;
    }
    Foc_EncoderUpdate(&enc, raw, dt);
    Foc_EncoderUpdate(&plain, raw, dt);
    if (i > 200)
    {
      const float expected = (float)direction * speed;
      max_fixed = fmaxf(max_fixed, fabsf(Foc_EncoderGetVelocity(&enc) - expected));
      max_control = fmaxf(max_control, fabsf(Foc_EncoderGetControlVelocity(&enc) - expected));
      max_plain = fmaxf(max_plain, fabsf(Foc_EncoderGetVelocity(&plain) - expected));
      Near("corrected angle during motion",
           Foc_WrapAngleToPi(Foc_EncoderGetMechWrapped(&enc) - (float)direction * truth), 0, 6e-6f);
    }
  }
  Near("corrected constant speed including missing frames", max_fixed, 0, 0.15f);
  Near("control velocity uses corrected sensor coordinates", max_control, 0, 0.15f);
  if (max_plain < 12.0f) { fprintf(stderr, "synthetic ripple missing\n"); exit(1); }
}

static float RawAngle(double angle, int quantized)
{
  const double tau = 6.2831853071795864769;
  angle = fmod(angle, tau);
  if (angle < 0.0) { angle += tau; }
  if (quantized)
  {
    const unsigned counts = (unsigned)floor(angle * 16384.0 / tau + 0.5) & 16383U;
    return (float)counts * (FOC_TWO_PI / 16384.0f);
  }
  return (float)angle;
}

static void TestControlLpfIsolation(void)
{
  const float start = 6.1f;
  Foc_Encoder_t enc = Init(1, start);
  Foc_Encoder_t original = enc;
  const Foc_EncoderConfig_t config = {14U, 1, 0.3f, 300.0f, 20000.0f};
  Foc_Encoder_t reference;
  Foc_EncoderInit(&reference, &config);
  Foc_EncoderUpdate(&reference, start, dt);
  Near("enable independent control LPF", Foc_EncoderSetControlVelocityLpf(&enc, 300), 1, 0);
  Near("LPF rejects negative cutoff", Foc_EncoderSetControlVelocityLpf(&enc, -1), 0, 0);
  Near("LPF rejects nonfinite cutoff", Foc_EncoderSetControlVelocityLpf(&enc, NAN), 0, 0);
  Near("LPF rejects infinite cutoff", Foc_EncoderSetControlVelocityLpf(&enc, INFINITY), 0, 0);
  Near("LPF rejects Nyquist cutoff", Foc_EncoderSetControlVelocityLpf(&enc, 10000), 0, 0);
  Near("LPF rejects unrepresentable cutoff", Foc_EncoderSetControlVelocityLpf(&enc, 1e-30f), 0, 0);
  for (unsigned i = 1; i <= 20000U; ++i)
  {
    const double t = (double)i * dt;
    const float raw = RawAngle(start + 40.0 * t + 0.02 * sin(2.0 * 3.141592653589793 * 70.0 * t), 1);
    Foc_Encoder_t *all[] = {&enc, &original, &reference};
    for (unsigned j = 0; j < 3; ++j)
    {
      if (i == 1000U) { Foc_EncoderSetHarmonicCorrection(all[j], 0.007f, 0.005f); }
      if (i == 1200U) { Foc_EncoderSetPolePairs(all[j], 7U); }
      if (i == 2000U) { Foc_EncoderSetAlignment(all[j], -1, -0.4f); }
      if (i == 3000U) { Foc_EncoderSeedAbs(all[j], raw, 500.0f * FOC_TWO_PI - raw); }
      if (i == 4000U) { Foc_EncoderReset(all[j], raw); }
      if (i == 6000U) { Foc_EncoderSeedSingleTurn(all[j], raw, 0); }
    }
    const float previous = Foc_EncoderGetControlVelocity(&enc);
    const uint8_t missing = (i % 1000U == 19U) || (i % 1000U == 20U);
    for (unsigned j = 0; j < 3; ++j)
    {
      if (missing) { Foc_EncoderPredict(all[j], dt); }
      else { Foc_EncoderUpdate(all[j], raw, dt); }
    }
    if (missing)
      Near("independent LPF holds on missing frames", Foc_EncoderGetControlVelocity(&enc), previous, 0);
    Near("independent LPF exactly matches a standalone 300 Hz path",
         Foc_EncoderGetControlVelocity(&enc), Foc_EncoderGetVelocity(&reference), 0);
    Near("control LPF cannot change original protection speed",
         Foc_EncoderGetVelocity(&enc), Foc_EncoderGetVelocity(&original), 0);
    Near("control LPF cannot change electrical angle",
         Foc_EncoderGetElectrical(&enc), Foc_EncoderGetElectrical(&original), 0);
    Near("control LPF cannot change position or prediction",
         Foc_EncoderGetPosition(&enc), Foc_EncoderGetPosition(&original), 0);
  }
  const float previous = Foc_EncoderGetControlVelocity(&enc);
  Near("retune control LPF", Foc_EncoderSetControlVelocityLpf(&enc, 250), 1, 0);
  Near("retune preserves current speed", Foc_EncoderGetControlVelocity(&enc), previous, 0);
  Near("disable control LPF", Foc_EncoderSetControlVelocityLpf(&enc, 0), 1, 0);
  Near("disabled path is the PLL", Foc_EncoderGetControlVelocity(&enc),
       Foc_ApplyEncoderDirToMechVelocity(enc.pll_omega, enc.direction), 0);
  const float pll_speed = Foc_EncoderGetControlVelocity(&enc);
  Foc_EncoderSetControlVelocityLpf(&enc, 300);
  Near("enable LPF seeds current control speed", Foc_EncoderGetControlVelocity(&enc), pll_speed, 0);
  Foc_EncoderReset(&enc, 1.3f);
  for (unsigned i = 0; i < 1000; ++i)
  {
    Foc_EncoderUpdate(&enc, 1.3f, dt);
    Near("reset stationary LPF remains zero", Foc_EncoderGetControlVelocity(&enc), 0, 0);
  }
}

static void TestControlLpfFrequency(void)
{
  const double tau = 6.2831853071795864769;
  const float frequencies[] = {30, 100, 300, 600, 1000};
  for (unsigned f = 0; f < sizeof(frequencies) / sizeof(frequencies[0]); ++f)
  {
    Foc_Encoder_t enc = Init(1, 1.2f);
    Foc_EncoderSetControlVelocityLpf(&enc, 300);
    double cosine_sum = 0, sine_sum = 0;
    const double omega = tau * frequencies[f];
    for (unsigned i = 1; i <= 21000U; ++i)
    {
      const double phase = omega * (double)i * dt;
      /* Integrate a known unit-amplitude continuous velocity cosine. */
      Foc_EncoderUpdate(&enc, (float)(1.2 + sin(phase) / omega), dt);
      if (i > 1000U)
      {
        const double v = Foc_EncoderGetControlVelocity(&enc);
        cosine_sum += v * cos(phase);
        sine_sum += v * sin(phase);
      }
    }
    const double warped = 2.0 / dt * tan(omega * dt / 2.0);
    const double ratio = warped / (tau * 300.0);
    const double difference_gain = sin(omega * dt / 2.0) / (omega * dt / 2.0);
    const double expected_gain = difference_gain / sqrt(1.0 + pow(ratio, 4));
    const double expected_phase = -atan2(sqrt(2.0) * ratio, 1.0 - ratio * ratio) - omega * dt / 2.0;
    const double gain = 2.0 * hypot(cosine_sum, sine_sum) / 20000.0;
    const double phase = atan2(-sine_sum, cosine_sum);
    Near("control LPF has its own second-order magnitude response", (float)gain, (float)expected_gain, 0.002f);
    Near("control LPF phase excludes the original 500 Hz filter", (float)phase, (float)expected_phase, 0.004f);
    printf("control LPF %.0f Hz input: gain %.5f, phase %.4f rad\n", frequencies[f], gain, phase);
  }
}

static void TestFirstOrderControlLpf(void)
{
  const double tau = 6.2831853071795864769;
  const unsigned frequencies[] = {20U, 50U, 100U, 200U, 300U, 500U, 1000U};
  for (unsigned f = 0; f < sizeof(frequencies) / sizeof(frequencies[0]); ++f)
  {
    Foc_Encoder_t enc = Init(1, 1.2f);
    Foc_Encoder_t original = enc;
    Near("enable independent first-order LPF", Foc_EncoderSetControlVelocityLpfOrder(&enc, 100, 1U), 1, 0);
    Near("reject LPF order zero", Foc_EncoderSetControlVelocityLpfOrder(&enc, 0, 0U), 0, 0);
    Near("reject unsupported LPF order", Foc_EncoderSetControlVelocityLpfOrder(&enc, 300, 3U), 0, 0);
    Near("first-order rejects negative cutoff", Foc_EncoderSetControlVelocityLpfOrder(&enc, -1, 1U), 0, 0);
    Near("first-order rejects nonfinite cutoff", Foc_EncoderSetControlVelocityLpfOrder(&enc, NAN, 1U), 0, 0);
    Near("first-order rejects Nyquist cutoff", Foc_EncoderSetControlVelocityLpfOrder(&enc, 10000, 1U), 0, 0);
    const double omega = tau * frequencies[f];
    double cosine_sum = 0, sine_sum = 0;
    for (unsigned i = 1; i <= 21000U; ++i)
    {
      const double phase = omega * (double)i * dt;
      const float raw = (float)(1.2 + sin(phase) / omega);
      Foc_EncoderUpdate(&enc, raw, dt);
      Foc_EncoderUpdate(&original, raw, dt);
      Near("first order leaves protection speed unchanged", Foc_EncoderGetVelocity(&enc), Foc_EncoderGetVelocity(&original), 0);
      Near("first order leaves electrical angle unchanged", Foc_EncoderGetElectrical(&enc), Foc_EncoderGetElectrical(&original), 0);
      if (i > 1000U)
      {
        const double v = Foc_EncoderGetControlVelocity(&enc);
        cosine_sum += v * cos(phase); sine_sum += v * sin(phase);
      }
    }
    const double ratio = 2.0 / dt * tan(omega * dt / 2.0) / (tau * 100.0);
    const double difference_gain = sin(omega * dt / 2.0) / (omega * dt / 2.0);
    const double gain = 2.0 * hypot(cosine_sum, sine_sum) / 20000.0;
    const double phase = atan2(-sine_sum, cosine_sum);
    Near("first-order magnitude", (float)gain, (float)(difference_gain / sqrt(1.0 + ratio * ratio)), 0.002f);
    Near("first-order phase", (float)phase, (float)(-atan(ratio) - omega * dt / 2.0), 0.004f);
    printf("first-order 100 Hz LPF, input %u Hz: gain %.5f, phase %.4f rad\n", frequencies[f], gain, phase);
  }

  Foc_Encoder_t enc = Init(1, 6.28f);
  Foc_EncoderSetControlVelocityLpfOrder(&enc, 100, 1U);
  double truth = 6.28;
  for (unsigned i = 0; i < 600U; ++i)
  {
    truth += 10.0 * dt;
    Foc_EncoderUpdate(&enc, RawAngle(truth, 0), dt);
  }
  Near("first-order DC velocity", Foc_EncoderGetControlVelocity(&enc), 10, 0.002f);
  const float before = Foc_EncoderGetControlVelocity(&enc);
  Foc_EncoderSetAlignment(&enc, -1, 0.3f);
  Near("first-order direction", Foc_EncoderGetControlVelocity(&enc), -before, 0);
  for (unsigned i = 0; i < 3U; ++i)
  {
    truth += 10.0 * dt;
    Foc_EncoderPredict(&enc, dt);
    Near("first-order missing samples hold speed", Foc_EncoderGetControlVelocity(&enc), -before, 0);
  }
  truth += 10.0 * dt;
  Foc_EncoderUpdate(&enc, RawAngle(truth, 0), dt);
  Near("first-order recovery accounts for entire measured interval", Foc_EncoderGetControlVelocity(&enc), -10, 0.002f);
  Foc_EncoderSeedAbs(&enc, 1.3f, 1000.0f * FOC_TWO_PI - 1.3f);
  Near("first-order absolute seed preserves speed", Foc_EncoderGetControlVelocity(&enc), -10, 0.002f);
  Foc_EncoderSetControlVelocityLpfOrder(&enc, 0, 1U);
  Near("disabled first-order returns the PLL", Foc_EncoderGetControlVelocity(&enc),
       Foc_ApplyEncoderDirToMechVelocity(enc.pll_omega, enc.direction), 0);
  Near("PLL tracked the constant speed", Foc_EncoderGetControlVelocity(&enc), -10.0f, 0.05f);
  Foc_EncoderSetControlVelocityLpfOrder(&enc, 100, 1U);
  Foc_EncoderReset(&enc, 1.3f);
  Foc_EncoderSetHarmonicCorrection(&enc, 0.01f, -0.02f);
  for (unsigned i = 0; i < 1000U; ++i)
  {
    Foc_EncoderUpdate(&enc, 1.3f, dt);
    Near("first-order reset/correction at rest", Foc_EncoderGetControlVelocity(&enc), 0, 0);
  }
}

static void TestPll(void)
{
  Foc_Encoder_t enc = Init(1, 1.0f);
  double angle = 1.0;
  for (unsigned i = 0; i < 4000U; ++i)
  {
    angle += 20.0 * (double)dt;
    Foc_EncoderUpdate(&enc, RawAngle(angle, 0), dt);
  }
  Near("PLL settles on constant speed", Foc_EncoderGetControlVelocity(&enc), 20.0f, 0.02f);

  Foc_Encoder_t still = Init(-1, 1.0f);
  const float step = FOC_TWO_PI / 16384.0f;
  Foc_EncoderUpdate(&still, 1.0f, dt);
  Foc_EncoderUpdate(&still, 1.0f + step, dt);
  Near("one count stays inside the PLL integrator", Foc_EncoderGetControlVelocity(&still),
       (float)still.direction * (still.pll_ki * step * dt), 0.002f);
}

int main(void)
{
  Foc_MathInit();
  for (int8_t direction = -1; direction <= 1; direction += 2)
  {
    TestCorrectionCoordinates(direction);
    TestDistortedMotion(direction, 310.0f);
    TestDistortedMotion(direction, -310.0f);
  }
  TestElectricalAlignment();
  for (unsigned missed = 1; missed <= 3; ++missed)
  {
    for (int8_t direction = -1; direction <= 1; direction += 2)
    {
      TestMissedSamples(direction, -1, missed);
      TestMissedSamples(direction, 1, missed);
    }
  }
  TestReseedAndDirection();
  TestPll();
  TestControlLpfIsolation();
  TestControlLpfFrequency();
  TestFirstOrderControlLpf();
  printf("encoder state size: %u bytes\n", (unsigned)sizeof(Foc_Encoder_t));
  puts("encoder velocity tests passed");
  return 0;
}
