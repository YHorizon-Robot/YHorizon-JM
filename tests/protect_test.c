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

  /** 两倍额定：x 从 0 起约 0.29τ 降额，0.36τ 跳闸。 */
  Protect_Init();
  unsigned fold = 0U;
  for (unsigned i = 0U; i < tau; ++i)
  {
    (void)Protect_Thermal(4.0f * CFG_MOTOR_RATED_A * CFG_MOTOR_RATED_A);
    if (Protect_Warning() != 0U) { fold = i; break; }
  }
  NEAR((float)fold / (float)tau, -logf(0.75f), 0.01f);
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

int main(void)
{
  TestDefaults();
  TestBus();
  TestThermal();
  printf("protect: %u checks passed (I_MAX %.1f A, trip %.1f A)\n", checks,
         (double)CFG_I_MAX_A, (double)CFG_I_TRIP_A);
  return 0;
}
