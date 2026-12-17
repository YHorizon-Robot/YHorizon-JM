#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "foc_current.h"
#include "foc_svpwm.h"

#define TEST_DT (0.00005f)
#define TEST_BW CFG_CUR_BW_HZ
#define TEST_VLIM (0.45f)
#define TEST_ILIM (5.0f)
#define TEST_STEPS (800U)

typedef struct
{
  Foc_Current_t cur;
  float r;
  float l;
  float bus;
  float angle;
  float alpha;
  float beta;
  Foc_AlphaBeta_t delayed[2];
  unsigned delay;
} Plant;

typedef struct
{
  float settle_ms;
  float overshoot_pct;
} Metrics;

static unsigned s_checks;

static void Check(int ok, const char *what)
{
  ++s_checks;
  if (!ok)
  {
    fprintf(stderr, "FAIL: %s\n", what);
    exit(1);
  }
}

static void Near(float actual, float expected, float tolerance, const char *what)
{
  if ((!isfinite(actual)) || (fabsf(actual - expected) > tolerance))
  {
    fprintf(stderr, "%s: actual=%g expected=%g tolerance=%g\n",
            what, (double)actual, (double)expected, (double)tolerance);
    Check(0, what);
  }
  ++s_checks;
}

static void InitPlant(Plant *p, float r, float l, float r_factor, float l_factor,
                      unsigned delay, float angle)
{
  memset(p, 0, sizeof(*p));
  p->r = r * r_factor;
  p->l = l * l_factor;
  p->bus = 24.0f;
  p->angle = angle;
  p->delay = delay;
  Foc_CurrentInit(&p->cur, r, l, TEST_BW, p->bus, TEST_ILIM, TEST_VLIM);
}

/* Stationary, balanced RL load with exact zero-order-hold discretization.
 * The real Clarke/Park, inverse Park and SVPWM implementations are exercised.
 * One/two complete PWM periods of command delay model processing/PWM latency.
 * This does not model rotor back-EMF, switching ripple, ADC or amplifier errors. */
static Foc_Dq_t Tick(Plant *p, float id_ref, float iq_ref)
{
  const float ia = p->alpha;
  const float ib = (-0.5f * p->alpha) + (FOC_SQRT3_2 * p->beta);
  const float decay = expf(-p->r * TEST_DT / p->l);
  Foc_Dq_t requested;
  Foc_AlphaBeta_t voltage;
  Foc_AlphaBeta_t apply = p->delayed[0];
  Foc_AlphaBeta_t measured;
  float da;
  float db;
  float dc;
  unsigned i;

  Foc_CurrentSetVbus(&p->cur, p->bus);
  Foc_CurrentStep(&p->cur, ia, ib, p->angle, id_ref, iq_ref, TEST_DT, 1U);
  Check(isfinite(p->cur.vd) && isfinite(p->cur.vq), "finite PI output");
  Check(hypotf(p->cur.vd, p->cur.vq) <= TEST_VLIM + 0.000001f,
        "voltage vector stays inside radial limit");
  Check(hypotf(p->cur.id_i, p->cur.iq_i) <= p->bus * TEST_VLIM + 0.00001f,
        "integrator voltage vector stays bounded");

  requested.d = p->cur.vd;
  requested.q = p->cur.vq;
  voltage = Foc_InversePark(requested, p->angle);
  Foc_SvpwmOffsetOptimized(voltage.alpha, voltage.beta, &da, &db, &dc);
  voltage.alpha = ((2.0f * da) - db - dc) / 3.0f;
  voltage.beta = (db - dc) * FOC_INV_SQRT3;
  for (i = 1U; i < p->delay; ++i)
  {
    p->delayed[i - 1U] = p->delayed[i];
  }
  p->delayed[p->delay - 1U] = voltage;
  p->alpha = (decay * p->alpha) + ((1.0f - decay) * apply.alpha * p->bus / p->r);
  p->beta = (decay * p->beta) + ((1.0f - decay) * apply.beta * p->bus / p->r);
  measured.alpha = p->alpha;
  measured.beta = p->beta;
  return Foc_Park(measured, p->angle);
}

static Metrics MeasureStep(Plant *p, float target)
{
  Metrics m = {0.0f, 0.0f};
  Foc_Dq_t measured = {0.0f, 0.0f};
  const float sign = target > 0.0f ? 1.0f : -1.0f;
  float peak = 0.0f;
  unsigned last_outside = 0U;
  unsigned n;

  for (n = 0U; n < TEST_STEPS; ++n)
  {
    measured = Tick(p, 0.0f, target);
    if (sign * measured.q > peak) { peak = sign * measured.q; }
    if (fabsf(measured.q - target) > 0.02f * fabsf(target))
    {
      last_outside = n + 1U;
    }
  }
  m.settle_ms = (float)last_outside * TEST_DT * 1000.0f;
  m.overshoot_pct = fmaxf(0.0f, (peak / fabsf(target) - 1.0f) * 100.0f);
  Near(measured.q, target, 0.002f, "steady-state current");
  Near(measured.d, 0.0f, 0.002f, "orthogonal current");
  Check(m.settle_ms < 10.0f, "2 percent settling below 10 ms");
  Check(m.overshoot_pct < 28.0f, "step overshoot below 28 percent");
  return m;
}

static void ParameterSweep(void)
{
  static const float factors[3] = {0.7f, 1.0f, 1.3f};
  static const float angles[2] = {0.0f, 1.137f};
  unsigned r;
  unsigned l;
  unsigned delay;
  unsigned angle;
  unsigned sign;

  float worst_settle = 0.0f;
  float worst_overshoot = 0.0f;
  for (r = 0U; r < 3U; ++r)
  for (l = 0U; l < 3U; ++l)
  for (delay = 1U; delay <= 2U; ++delay)
  for (angle = 0U; angle < 2U; ++angle)
  for (sign = 0U; sign < 2U; ++sign)
  {
    Plant p;
    Metrics m;
    InitPlant(&p, CFG_MOTOR_R_OHM, CFG_MOTOR_L_H, factors[r], factors[l],
              delay, angles[angle]);
    m = MeasureStep(&p, sign == 0U ? 1.0f : -1.0f);
    worst_settle = fmaxf(worst_settle, m.settle_ms);
    worst_overshoot = fmaxf(worst_overshoot, m.overshoot_pct);
    if ((r == 1U) && (l == 1U) && (angle == 0U) && (sign == 0U))
    {
      printf("%s nominal, delay=%u: settle_2pct=%.3f ms overshoot=%.3f%%\n",
             BOARD_NAME, delay, (double)m.settle_ms, (double)m.overshoot_pct);
    }
  }
  printf("%s independent R/L +/-30%% sweep: worst_settle=%.3f ms worst_overshoot=%.3f%%\n",
         BOARD_NAME, (double)worst_settle, (double)worst_overshoot);
}

#ifdef TEST_YH_JM
/* 两轮 24 V 辨识和设备已保存的参数，分别验证缺省 PI 及各次整定 PI。 */
static void JmPeakAndReversal(void)
{
  static const struct { float r, lq, bw; } samples[] = {
    {3.0038f, 0.000532f, 1000.0f}, {3.0097f, 0.000459f, 1000.0f},
    {3.10549f, 0.00100471f, 885.49f}
  };
  const float commands[] = {CFG_I_MAX_A, -CFG_I_MAX_A, CFG_I_MAX_A, CFG_MOTOR_RATED_A};
  float peak = 0.0f;
  for (unsigned i = 0U; i < sizeof(samples) / sizeof(samples[0]); ++i)
  for (unsigned tuned = 0U; tuned <= 1U; ++tuned)
  for (unsigned delay = 1U; delay <= 2U; ++delay)
  {
    Plant p;
    InitPlant(&p, CFG_MOTOR_R_OHM, CFG_MOTOR_L_H, 1.0f, 1.0f, delay, 1.137f);
    p.r = samples[i].r;
    p.l = samples[i].lq;
    if (tuned)
    {
      Foc_CurrentInit(&p.cur, p.r, p.l, samples[i].bw, p.bus, CFG_I_LIMIT_A, CFG_V_LIMIT);
    }
    for (unsigned j = 0U; j < sizeof(commands) / sizeof(commands[0]); ++j)
    {
      Foc_Dq_t dq = {0};
      for (unsigned n = 0U; n < TEST_STEPS; ++n)
      {
        dq = Tick(&p, 0.0f, commands[j]);
        peak = fmaxf(peak, hypotf(dq.d, dq.q));
      }
      Near(dq.q, commands[j], 0.002f, "JM peak, reversal and folded current tracking");
    }
  }
  Check(peak < CFG_I_TRIP_A, "JM simulated peak below unchanged phase trip");
  printf("YH_JM: simulated peak %.3f A, phase trip %.2f A\n", (double)peak, (double)CFG_I_TRIP_A);
}
#endif

static void SaturationAndReversal(void)
{
  Plant p;
  Foc_Dq_t measured = {0.0f, 0.0f};
  unsigned n;
  unsigned last_outside = 0U;
  /* 沿用固定的高阻 RL 负载验证深饱和及退出，5 A 仅送给裸 PI。
   * 当前 JM 的真实上限和绕组参数由 JmPeakAndReversal 单独验证。 */
  const float r = 5.16f, l = 0.00238f;
  const float feasible = 24.0f * TEST_VLIM / r;
  InitPlant(&p, r, l, 1.0f, 1.0f, 2U, 0.0f);
  for (n = 0U; n < 400U; ++n) { measured = Tick(&p, 0.0f, 5.0f); }
  Near(measured.q, feasible, 0.003f, "5 A request is voltage-limited by RL plant");
  printf("High-R test load at 24 V, 0.45 pu: %.4f A (5 A simulated request)\n",
         (double)measured.q);
  for (n = 0U; n < TEST_STEPS; ++n)
  {
    measured = Tick(&p, 0.0f, 0.0f);
    if (fabsf(measured.q) > 0.02f) { last_outside = n + 1U; }
  }
  Check(last_outside * TEST_DT < 0.010f, "saturation release settles within 10 ms");
  Near(measured.q, 0.0f, 0.002f, "saturation release has no residual integral");
  printf("JM saturation release to zero: settle_20mA=%.3f ms\n",
         (double)(last_outside * TEST_DT * 1000.0f));
  (void)MeasureStep(&p, 1.0f);
  (void)MeasureStep(&p, -1.0f);
  (void)MeasureStep(&p, 1.0f);

  /* Exercise diagonal saturation as well as the q-only operating case. */
  InitPlant(&p, r, l, 1.0f, 1.0f, 2U, 2.317f);
  for (n = 0U; n < 400U; ++n) { measured = Tick(&p, 4.0f, -4.0f); }
  Near(hypotf(measured.d, measured.q), feasible, 0.005f, "diagonal voltage saturation");
  Near(measured.d, -measured.q, 0.005f, "radial saturation preserves direction");
  for (n = 0U; n < TEST_STEPS; ++n) { measured = Tick(&p, 0.2f, -0.4f); }
  Near(measured.d, 0.2f, 0.002f, "d-axis recovers after vector saturation");
  Near(measured.q, -0.4f, 0.002f, "q-axis recovers after vector saturation");
}

static void BusChanges(void)
{
  Plant p;
  Foc_Dq_t measured;
  const float supplies[3] = {12.0f, 36.0f, 24.0f};
  unsigned supply;
  unsigned n;
  InitPlant(&p, CFG_MOTOR_R_OHM, CFG_MOTOR_L_H, 1.0f, 1.0f, 2U, 0.637f);
  (void)MeasureStep(&p, 1.0f);
  for (supply = 0U; supply < 3U; ++supply)
  {
    const float integral_volts = p.cur.iq_i;
    unsigned last_outside = 0U;
    p.bus = supplies[supply];
    Foc_CurrentSetVbus(&p.cur, p.bus);
    Near(p.cur.iq_i, integral_volts, 0.000001f, "Vbus update preserves integral volts");
    for (n = 0U; n < TEST_STEPS; ++n)
    {
      measured = Tick(&p, 0.0f, 1.0f);
      if (fabsf(measured.q - 1.0f) > 0.02f) { last_outside = n + 1U; }
    }
    Near(measured.q, 1.0f, 0.002f, "current after bus-voltage step");
    Check(last_outside * TEST_DT < 0.010f, "bus step recovery within 10 ms");
    printf("JM Vbus -> %.0f V, delay=2: settle_2pct=%.3f ms\n", (double)p.bus,
           (double)(last_outside * TEST_DT * 1000.0f));
  }
}

static void CheckZeroPi(const Foc_Current_t *cur)
{
  Near(cur->vd, 0.0f, 0.0f, "invalid input gives zero vd");
  Near(cur->vq, 0.0f, 0.0f, "invalid input gives zero vq");
  Near(cur->id_i, 0.0f, 0.0f, "invalid input clears d integral");
  Near(cur->iq_i, 0.0f, 0.0f, "invalid input clears q integral");
}

static void InvalidInputs(void)
{
  static const float invalid[3] = {NAN, INFINITY, -INFINITY};
  Foc_Current_t cur;
  unsigned n;
  unsigned field;

  Foc_CurrentInit(NULL, CFG_MOTOR_R_OHM, CFG_MOTOR_L_H, TEST_BW, 24.0f, TEST_ILIM, TEST_VLIM);
  Foc_CurrentSetVbus(NULL, 24.0f);
  Foc_CurrentReset(NULL);
  Foc_CurrentStep(NULL, 0, 0, 0, 0, 0, TEST_DT, 1U);
  for (n = 0U; n < 3U; ++n)
  {
    for (field = 0U; field < 6U; ++field)
    {
      float inputs[6] = {0, 0, 0, 0, 1, TEST_DT};
      Foc_CurrentInit(&cur, CFG_MOTOR_R_OHM, CFG_MOTOR_L_H, TEST_BW, 24, TEST_ILIM, TEST_VLIM);
      Foc_CurrentStep(&cur, 0, 0, 0, 0, 1, TEST_DT, 1U);
      inputs[field] = invalid[n];
      Foc_CurrentStep(&cur, inputs[0], inputs[1], inputs[2], inputs[3], inputs[4], inputs[5], 1U);
      CheckZeroPi(&cur);
    }
    Foc_CurrentSetVbus(&cur, invalid[n]);
    Check(cur.vbus_valid == 0U, "nonfinite Vbus is invalid");
    CheckZeroPi(&cur);
  }
  Foc_CurrentInit(&cur, CFG_MOTOR_R_OHM, CFG_MOTOR_L_H, TEST_BW, 24, TEST_ILIM, TEST_VLIM);
  Foc_CurrentSetVbus(&cur, 0.0f);
  Check(cur.vbus_valid == 0U, "zero bus cannot fall back to nominal");
  Foc_CurrentStep(&cur, 0, 0, 0, 0, 1, TEST_DT, 1U);
  CheckZeroPi(&cur);
  Foc_CurrentSetVbus(&cur, 7.99f);
  Check(cur.vbus_valid == 0U, "undervoltage bus is invalid");
  Foc_CurrentSetVbus(&cur, 24.0f);
  Foc_CurrentStep(&cur, 0, 0, 0, 0, 1, TEST_DT, 1U);
  Check(cur.vbus_valid != 0U && cur.vq > 0, "valid bus permits recovery");
  Foc_CurrentStep(&cur, 0, 0, 0, 0, 1, 0.0f, 1U);
  CheckZeroPi(&cur);
  Foc_CurrentStep(&cur, 0, 0, 0, 0, 1, -TEST_DT, 1U);
  CheckZeroPi(&cur);
  Foc_CurrentStep(&cur, 0, 0, FLT_MAX, 0, 1, TEST_DT, 1U);
  Check(isfinite(cur.vd) && isfinite(cur.vq), "large finite angle is reduced safely");
  Foc_CurrentStep(&cur, FLT_MAX, FLT_MAX, 0, 0, 1, TEST_DT, 1U);
  CheckZeroPi(&cur);
  Foc_CurrentStep(&cur, 0, 0, 0, 0, FLT_MAX, TEST_DT, 1U);
  Check(isfinite(cur.vd) && isfinite(cur.vq), "large finite reference is vector-limited");
  Foc_CurrentStep(&cur, 0, 0, 0, 0, 1, FLT_MAX, 1U);
  CheckZeroPi(&cur);
  Foc_CurrentInit(&cur, NAN, CFG_MOTOR_L_H, TEST_BW, 24, TEST_ILIM, TEST_VLIM);
  Foc_CurrentStep(&cur, 0, 0, 0, 0, 1, TEST_DT, 1U);
  CheckZeroPi(&cur);
  Foc_CurrentInit(&cur, CFG_MOTOR_R_OHM, CFG_MOTOR_L_H, 0, 24, TEST_ILIM, TEST_VLIM);
  Foc_CurrentStep(&cur, 0, 0, 0, 0, 1, TEST_DT, 1U);
  CheckZeroPi(&cur);
  Foc_CurrentInit(&cur, CFG_MOTOR_R_OHM, CFG_MOTOR_L_H, TEST_BW, 24, TEST_ILIM, TEST_VLIM);
  Foc_CurrentStep(&cur, 0, 0, 0, 0, 1, TEST_DT, 1U);
  Foc_CurrentStep(&cur, 1, -0.5f, 0, 0, 0, TEST_DT, 0U);
  CheckZeroPi(&cur);
  Near(cur.id, 1.0f - expf(-FOC_TWO_PI * CFG_I_LPF_HZ * TEST_DT), 0.0001f,
       "observe-only retains filtered current measurement");
}

int main(void)
{
  Foc_MathInit();
#ifdef TEST_YH_JM
  JmPeakAndReversal();
#endif
  ParameterSweep();
  SaturationAndReversal();
  BusChanges();
  InvalidInputs();
  printf("current_loop_test: %u checks passed; simulation only, not hardware validation\n", s_checks);
  return 0;
}
