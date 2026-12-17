#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "config.h"
#include "protect.h"
#include "servo.h"

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
#define NEAR(x,y,e) CHECK(fabsf((x)-(y)) < (e))

/** @brief 以固定负载运行热模型，返回首次报出过载前的拍数；到上限仍未报出返回 limit。 */
static unsigned RunThermal(float amps, unsigned limit)
{
  for (unsigned i = 0U; i < limit; ++i)
  {
    if (Protect_Thermal(amps * amps) != 0U) { return i; }
  }
  return limit;
}

static void TestDefaults(void)
{
  Protect_Init();
  CHECK(CFG_I_MAX_A <= CFG_I_LIMIT_A);
  CHECK(CFG_I_MAX_A <= 2.0f * CFG_MOTOR_RATED_A + 1e-6f);
#ifdef TEST_YH_JM
  CHECK(CFG_I_MAX_A == 3.2f && CFG_MOTOR_RATED_A == 1.7f);
  CHECK(CFG_I_TRIP_A == 3.6f && CFG_TUNE_TRIAL_TRIP_A == 3.6f);
  CHECK(CFG_TUNE_PIPE_I_A == 2.4f && CFG_TUNE_TRIAL_I_A == 1.0f);
  CHECK(CFG_TUNE_LOCK_I_A == 0.30f && CFG_STOP_I_A == 0.60f);
  CHECK(CFG_FRICTION_MAX_A == 0.30f && CFG_PLANT_FF_MAX_A == 1.2f);
  CHECK(CFG_I2T_FOLD == 1.05f && CFG_I2T_TAU_S == 120.0f);
#else
  CHECK(CFG_I2T_FOLD == 1.0f && CFG_I2T_TAU_S == 60.0f);
#endif
  CHECK(CFG_I2T_RELEASE == 0.9f && CFG_I2T_TRIP == 1.2f);
  CHECK(CFG_I_TRIP_A <= CFG_I_TRIP_HW_A && CFG_I_TRIP_A <= 1.5f * CFG_I_MAX_A + 1e-6f);
  CHECK(Protect_CurrentLimit() == CFG_I_MAX_A);
  CHECK(Protect_RegenScale() == 1.0f);
  CHECK(Protect_Warning() == 0U);
}

static void TestBus(void)
{
  Protect_Init();
  CHECK(Protect_Bus(24.0f, 1U) == 0U);
  for (unsigned i = 0U; i < CFG_VBUS_OV_CONFIRM - 1U; ++i) { CHECK(Protect_Bus(61.0f, 0U) == 0U); }
  CHECK(Protect_Bus(61.0f, 0U) == SERVO_FAULT_OVER_VOLTAGE);
  Protect_RearmBus();
  CHECK(Protect_Bus(61.0f, 0U) == 0U);
  /** 单拍回落即重新计数。 */
  for (unsigned i = 0U; i < CFG_VBUS_OV_CONFIRM - 2U; ++i) { (void)Protect_Bus(61.0f, 0U); }
  CHECK(Protect_Bus(59.0f, 0U) == 0U);
  CHECK(Protect_Bus(61.0f, 0U) == 0U);

  NEAR(Protect_RegenScale(), 0.0f, 1e-6f);
  CHECK(Protect_Bus(57.5f, 1U) == 0U);
  NEAR(Protect_RegenScale(), 0.5f, 1e-5f);
  CHECK(Protect_Warning() == SERVO_WARN_BUS_VOLTAGE);
  CHECK(Protect_Bus(54.0f, 1U) == 0U);
  CHECK(Protect_RegenScale() == 1.0f && Protect_Warning() == SERVO_WARN_BUS_VOLTAGE);
  CHECK(Protect_Bus(52.0f, 1U) == 0U && Protect_Warning() == 0U);

  /** 欠压只在输出时计数，非有限值按欠压处理。 */
  for (unsigned i = 0U; i < 1000U; ++i) { CHECK(Protect_Bus(0.0f, 0U) == 0U); }
  for (unsigned i = 0U; i < CFG_VBUS_UV_CONFIRM - 1U; ++i) { CHECK(Protect_Bus(NAN, 1U) == 0U); }
  CHECK(Protect_Bus(0.0f, 1U) == SERVO_FAULT_UNDERVOLTAGE);
  CHECK(Protect_Bus(24.0f, 1U) == 0U);

  CHECK(Protect_FaultClearable(SERVO_FAULT_OVER_VOLTAGE, 56.0f) == 0U);
  CHECK(Protect_FaultClearable(SERVO_FAULT_OVER_VOLTAGE, NAN) == 0U);
  CHECK(Protect_FaultClearable(SERVO_FAULT_OVER_VOLTAGE, 54.0f) == 1U);
  CHECK(Protect_FaultClearable(SERVO_FAULT_UNDERVOLTAGE, 56.0f) == 1U);
}

static void TestThermal(void)
{
  const unsigned tau = (unsigned)(CFG_I2T_TAU_S * (float)CFG_CTRL_HZ);
  Protect_Init();

  /** 额定电流可连续运行：10 个时间常数后既不降额也不跳闸。 */
  CHECK(RunThermal(CFG_MOTOR_RATED_A, 10U * tau) == 10U * tau);
  CHECK(Protect_CurrentLimit() == CFG_I_MAX_A && Protect_Warning() == 0U);

  /** 两倍额定，按各配置的降额点校验。继续强制超额采样仍应触发过载。 */
  Protect_Init();
  unsigned fold = 0U;
  for (unsigned i = 0U; i < tau; ++i)
  {
    (void)Protect_Thermal(4.0f * CFG_MOTOR_RATED_A * CFG_MOTOR_RATED_A);
    if (Protect_Warning() != 0U) { fold = i; break; }
  }
  NEAR((float)fold / (float)tau, -logf(1.0f - CFG_I2T_FOLD / 4.0f), 0.01f);
  CHECK(Protect_Warning() == SERVO_WARN_CURRENT_LIMIT);
  CHECK(Protect_CurrentLimit() == fminf(CFG_MOTOR_RATED_A, CFG_I_MAX_A));
  const unsigned trip = fold + RunThermal(2.0f * CFG_MOTOR_RATED_A, tau);
  NEAR((float)trip / (float)tau, -logf(1.0f - 1.2f / 4.0f), 0.01f);
  CHECK(Protect_FaultClearable(SERVO_FAULT_OVERLOAD, 24.0f) == 0U);

  /** 冷却到 0.9 以下才撤销降额并允许清错，约 0.29τ。 */
  unsigned cool = 0U;
  while (Protect_FaultClearable(SERVO_FAULT_OVERLOAD, 24.0f) == 0U && cool < tau)
  {
    (void)Protect_Thermal(0.0f);
    ++cool;
  }
  NEAR((float)cool / (float)tau, logf(1.2f / 0.9f), 0.01f);
  CHECK(Protect_Warning() == 0U && Protect_CurrentLimit() == CFG_I_MAX_A);

  /** 非有限电流按满量程计入。 */
  Protect_Init();
  CHECK(RunThermal(NAN, tau) < tau);
}

#ifdef TEST_YH_JM
static void TestPeakFold(float amps)
{
  Protect_Init();
  unsigned ticks = 0U;
  while (Protect_Warning() == 0U && ticks < 100U * CFG_CTRL_HZ)
  {
    CHECK(Protect_Thermal(amps * amps) == 0U);
    ++ticks;
  }
  const float seconds = ticks * CFG_CTRL_DT_S;
  const float original = -60.0f * logf(1.0f - 1.2f * 1.2f / (amps * amps));
  NEAR(seconds / original, 5.0f, 0.5f);
  CHECK(Protect_Warning() == SERVO_WARN_CURRENT_LIMIT && Protect_CurrentLimit() == 1.7f);
  CHECK(RunThermal(1.7f, 60U * CFG_CTRL_HZ) == 60U * CFG_CTRL_HZ);
  CHECK(Protect_CurrentLimit() == 1.7f);
  CHECK(RunThermal(0.0f, 10U * CFG_CTRL_HZ) == 10U * CFG_CTRL_HZ);
  CHECK(Protect_CurrentLimit() == 1.7f);
  CHECK(RunThermal(0.0f, 12U * CFG_CTRL_HZ) == 12U * CFG_CTRL_HZ);
  CHECK(Protect_Warning() == 0U && Protect_CurrentLimit() == 3.2f);
  printf("YH_JM: %.1f A cold model fold at %.3f s (%.2fx), recovery verified\n",
         (double)amps, (double)seconds, (double)(seconds / original));
}
#endif

int main(void)
{
  TestDefaults();
  TestBus();
  TestThermal();
#ifdef TEST_YH_JM
  TestPeakFold(2.4f);
  TestPeakFold(CFG_I_MAX_A);
#endif
  printf("protect: %u checks passed (I_MAX %.1f A, trip %.1f A)\n", checks,
         (double)CFG_I_MAX_A, (double)CFG_I_TRIP_A);
  return 0;
}
