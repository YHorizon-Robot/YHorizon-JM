#include "protect.h"

#include "config.h"
#include "servo.h"

#include <math.h>

/** @brief 母线状态，只在 PWM ISR 中写（复位除外）。 */
static uint16_t s_uv_hits;
static uint16_t s_ov_hits;
static volatile float s_regen_scale = 1.0f;
static volatile uint8_t s_bus_warn;

/** @brief 热模型状态，只在外环 ISR 中写（复位除外）。 */
static volatile float s_heat;
static volatile uint8_t s_fold;

void Protect_Init(void)
{
  s_uv_hits = 0U;
  s_ov_hits = 0U;
  s_regen_scale = 1.0f;
  s_bus_warn = 0U;
  s_heat = 0.0f;
  s_fold = 0U;
}

void Protect_RearmBus(void)
{
  s_uv_hits = 0U;
  s_ov_hits = 0U;
}

uint16_t Protect_Bus(float vbus, uint8_t driving)
{
  uint16_t fault = 0U;

  /**
   * 0 V 或非有限值多半是这一拍规则组没转成，不是母线真的没了。
   * 只有输出期间连续读到低于 CFG_VBUS_GAIN_MIN_V 才判欠压。
   */
  if (!(vbus >= CFG_VBUS_GAIN_MIN_V))
  {
    s_ov_hits = 0U;
    if ((driving != 0U) && (++s_uv_hits >= CFG_VBUS_UV_CONFIRM))
    {
      s_uv_hits = CFG_VBUS_UV_CONFIRM;
      fault |= SERVO_FAULT_UNDERVOLTAGE;
    }
    return fault;
  }
  s_uv_hits = 0U;

  if (vbus > CFG_VBUS_OV_V)
  {
    if (++s_ov_hits >= CFG_VBUS_OV_CONFIRM)
    {
      s_ov_hits = CFG_VBUS_OV_CONFIRM;
      fault |= SERVO_FAULT_OVER_VOLTAGE;
    }
  }
  else
  {
    s_ov_hits = 0U;
  }

  if (vbus >= CFG_VBUS_REGEN_V) { s_bus_warn = 1U; }
  else if (vbus < CFG_VBUS_WARN_CLEAR_V) { s_bus_warn = 0U; }

  {
    const float scale = (CFG_VBUS_OV_V - vbus) / (CFG_VBUS_OV_V - CFG_VBUS_REGEN_V);
    s_regen_scale = (scale >= 1.0f) ? 1.0f : ((scale > 0.0f) ? scale : 0.0f);
  }
  return fault;
}

float Protect_RegenScale(void)
{
  return s_regen_scale;
}

uint16_t Protect_Thermal(float i_sq)
{
  const float rated_sq = CFG_MOTOR_RATED_A * CFG_MOTOR_RATED_A;
  const float alpha = CFG_CTRL_DT_S / CFG_I2T_TAU_S;
  float heat = s_heat;

  /** 非有限采样按满量程计入，宁可早降额也不漏算。 */
  const float load = isfinite(i_sq) ? (i_sq / rated_sq)
                                    : ((CFG_I_LIMIT_A * CFG_I_LIMIT_A) / rated_sq);
  heat += alpha * (load - heat);
  if (!(heat >= 0.0f)) { heat = 0.0f; }
  s_heat = heat;

  if (heat >= CFG_I2T_FOLD) { s_fold = 1U; }
  else if (heat < CFG_I2T_RELEASE) { s_fold = 0U; }
  return (heat >= CFG_I2T_TRIP) ? SERVO_FAULT_OVERLOAD : 0U;
}

float Protect_CurrentLimit(void)
{
  if (s_fold != 0U)
  {
    return (CFG_MOTOR_RATED_A < CFG_I_MAX_A) ? CFG_MOTOR_RATED_A : CFG_I_MAX_A;
  }
  return CFG_I_MAX_A;
}

uint8_t Protect_Warning(void)
{
  return (uint8_t)(((s_bus_warn != 0U) ? SERVO_WARN_BUS_VOLTAGE : 0U) |
                   ((s_fold != 0U) ? SERVO_WARN_CURRENT_LIMIT : 0U));
}

uint8_t Protect_FaultClearable(uint16_t fault, float vbus)
{
  if (((fault & SERVO_FAULT_OVER_VOLTAGE) != 0U) && !(vbus < CFG_VBUS_REGEN_V)) { return 0U; }
  if (((fault & SERVO_FAULT_OVERLOAD) != 0U) && !(s_heat < CFG_I2T_RELEASE)) { return 0U; }
  return 1U;
}
