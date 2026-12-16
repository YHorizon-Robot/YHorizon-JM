#include "servo.h"
#include "multi_axis.h"

#include "adc.h"
#include "config.h"
#include "encoder.h"
#include "foc_current.h"
#include "foc_math.h"
#include "foc_section.h"
#include "foc_svpwm.h"
#include "foc_vernier.h"
#include "ntc.h"
#include "pwm.h"
#include "board.h"
#include "protect.h"
#if (CFG_COMMISSION != 0U)
#include "commission.h"
#include "pipeline.h"
#endif

#include <math.h>

static Foc_Encoder_t s_enc;
static Foc_Current_t s_cur;
static volatile ServoMode_t s_mode = SERVO_IDLE;
static volatile uint8_t s_ctrl_mode = SERVO_CTRL_MOTION;
static volatile uint8_t s_inner_loop = CFG_INNER_LOOP;
static volatile uint8_t s_direct_iq;
static volatile uint8_t s_cmd_valid = 0U;

static volatile float s_p_set;
static volatile float s_v_set;
static volatile float s_v_max;
/** @brief 位置模式的速度前馈，输出轴 rad/s。只有参考生成器（多轴）写入，普通位置指令为 0。 */
static volatile float s_v_ff;
static volatile float s_kp;
static volatile float s_kd;
static volatile float s_t_ff;
static volatile float s_t_ref;
static volatile float s_vel_kp;
static volatile float s_vel_ki;
static volatile float s_pos_kp;
static volatile float s_pos_ki;
static volatile float s_pos_kd;
static volatile int8_t s_closed_loop_dir = 1;

static float s_vel_i;
static float s_pos_i;
static float s_v_ref_prev;
static float s_a_ref;
static float s_plant_pu;
static uint8_t s_a_ready;
static float s_notch_b0, s_notch_b1, s_notch_b2, s_notch_a1, s_notch_a2;
static float s_notch_x1, s_notch_x2, s_notch_y1, s_notch_y2;
static float s_notch_depth;
static uint8_t s_notch_on;
/** @brief 最近一次 Servo_SetNotch 的入参，关闭时全为 0。 */
static float s_notch_hz, s_notch_q, s_notch_req_depth;

static volatile float s_ol_d;
static volatile float s_ol_q;
static volatile float s_ol_rate;
static volatile float s_ol_elec;
static volatile uint8_t s_lowside;
static volatile uint8_t s_axis_override;
static volatile float s_axis_id;
static volatile float s_axis_iq;

static volatile float s_volt_d;
static volatile float s_volt_q;
static float s_d_out;
static float s_q_out;
static volatile uint16_t s_enc1_raw;
static volatile uint16_t s_enc1_rejected;
static volatile uint8_t s_enc1_ok;
static float s_ia;
static float s_ib;
static float s_iq_ref;
static volatile uint16_t s_fault;
static uint8_t s_current_missing;
static uint8_t s_current_valid;
static uint8_t s_encoder_missing;
static volatile uint8_t s_encoder_good;
static uint8_t s_command_outputs_disabled;
static uint8_t s_neutral_updates;
static volatile uint8_t s_enable_blank;
static uint8_t s_oc_hits;
static volatile uint8_t s_warning;

/**
 * @brief 实时指令租约。
 *
 * NONE：没有主机保持的指令。校准、多轴、关桥和清环路状态后都处于此态。
 * HELD：主机指令有效，外环每拍递减剩余拍数，只有被执行的实时帧续约。
 * STOPPING：已到期并闩锁 SERVO_FAULT_CMD_TIMEOUT，外环接管为软停机。
 */
typedef enum
{
  SERVO_LEASE_NONE = 0,
  SERVO_LEASE_HELD,
  SERVO_LEASE_STOPPING
} ServoLease_t;

#define SERVO_CTRL_TICKS(ms)       ((uint16_t)(((uint32_t)(ms) * CFG_CTRL_HZ) / 1000UL))

static volatile ServoLease_t s_lease = SERVO_LEASE_NONE;
static volatile uint16_t s_lease_left;
static volatile uint16_t s_lease_reload = SERVO_CTRL_TICKS(YP_CMD_LEASE_MS_DEFAULT);
static float s_stop_v;
static uint16_t s_stop_still;
static uint16_t s_stop_settle;

#if (BOARD_HAS_ENCODER2 != 0U)
/** @brief 上电定圈：连续多少次解码一致才采信，最多读多少次（间隔 1 ms）。 */
#define SERVO_VERNIER_SEED_HITS    (5U)
#define SERVO_VERNIER_SEED_TRIES   (20U)
/** @brief 定圈失败后补定圈：关桥且无指令时每毫秒读一次，连续多少次解码一致才采信。 */
#define SERVO_VERNIER_LATE_HITS    (20U)
#define SERVO_VERNIER_PERIOD_RAD   ((float)FOC_VERNIER_MOTOR_TURNS * FOC_TWO_PI)

static volatile uint8_t s_abs_valid;
static uint8_t s_vernier_late_hits;
static int32_t s_vernier_late_turns;
static uint32_t s_vernier_late_ms;
#endif

static uint8_t s_temp_valid;
static float s_temp_c;
static uint8_t s_temp_hot;
static uint8_t s_temp_over;
static uint32_t s_temp_ms;

static void Servo_ResetOuterGains(void)
{
  s_kp = 0.0f;
  s_kd = 0.0f;
  s_t_ff = 0.0f;
  /* Current torque gain differs from the old voltage controller. Require
   * explicit velocity/position tuning instead of silently reusing it. */
  s_vel_kp = (s_inner_loop == YP_INNER_LOOP_CURRENT) ? 0.0f : CFG_VEL_KP_DEFAULT;
  s_vel_ki = (s_inner_loop == YP_INNER_LOOP_CURRENT) ? 0.0f : CFG_VEL_KI_DEFAULT;
  s_pos_kp = CFG_POS_KP_DEFAULT;
  s_pos_ki = CFG_POS_KI_DEFAULT;
  s_pos_kd = CFG_POS_KD_DEFAULT;
}


static void Servo_ClearLoopState(void)
{
  s_vel_i = 0.0f;
  s_pos_i = 0.0f;
  s_t_ref = 0.0f;
  s_v_ff = 0.0f;
  s_a_ref = 0.0f;
  s_a_ready = 0U;
  s_plant_pu = 0.0f;
  s_cmd_valid = 0U;
  s_direct_iq = 0U;
  s_iq_ref = 0.0f;
  s_lease = SERVO_LEASE_NONE;
}

static void Servo_Trip(uint16_t fault)
{
  s_fault |= fault;
  s_mode = SERVO_FAULT;
  Pwm_DisableOutputs();
  s_command_outputs_disabled = 1U;
  s_neutral_updates = 2U;
  s_enable_blank = 0U;
  s_oc_hits = 0U;
  Protect_RearmBus();
  Servo_ClearLoopState();
  Foc_CurrentReset(&s_cur);
  s_d_out = 0.0f;
  s_q_out = 0.0f;
  Pwm_ApplyDuty(0.5f, 0.5f, 0.5f);
}

static float Servo_PiBounds(float *i, float err, float kp, float ki, float dt, float lower, float upper)
{
  const float increment = ki * err * dt;
  const float next_i = Foc_Clamp(*i + increment, lower, upper);
  const float unsaturated = kp * err + next_i;
  /* Do not accumulate torque that the downstream actuator cannot deliver.
   * An error that unwinds saturation must still be integrated. */
  if (!((unsaturated > upper && increment > 0.0f) ||
        (unsaturated < lower && increment < 0.0f)))
  {
    *i = next_i;
  }
  *i = Foc_Clamp(*i, lower, upper);
  return Foc_Clamp(kp * err + *i, lower, upper);
}

static float Servo_PosSpeedLimit(float ep, float vmax, float acc)
{
  float lim = vmax;

  if ((acc > 0.0f) && (lim > 0.0f))
  {
    const float v_dec = sqrtf(2.0f * acc * fabsf(ep));
    if (v_dec < lim)
    {
      lim = v_dec;
    }
  }
  return lim;
}

static float Servo_Slew(float current, float target, float max_step)
{
  const float delta = target - current;

  if (delta > max_step)
  {
    return current + max_step;
  }
  if (delta < -max_step)
  {
    return current - max_step;
  }
  return target;
}

static float Servo_MotorToOut(float motor_rad)
{
  return motor_rad * CFG_GEAR_RATIO_INV;
}

#if (BOARD_HAS_ENCODER2 != 0U)
/**
 * @brief  把角度差折到 (-period/2, period/2]。
 */
static float Servo_WrapSym(float x, float period)
{
  return x - (period * floorf((x / period) + 0.5f));
}

static void Servo_VernierResetLate(void)
{
  s_vernier_late_hits = 0U;
  s_vernier_late_ms = Board_GetTickMs();
}

/**
 * @brief 上电定圈失败后的补定圈，在主循环里调用。
 *
 * 多圈位置由电机编码器逐 PWM 周期累加，一旦建立就是连续的，运行中不再读第二编码器。
 * 只有上电定圈失败时才在这里继续尝试：关桥且没有指令时每毫秒读一次游标，
 * 连续 SERVO_VERNIER_LATE_HITS 次解出同一个整圈修正量才采信，补的是整数圈，
 * 单圈角度和电角度不受影响。
 */
static void Servo_LateSeed(void)
{
  uint16_t raw1;
  uint16_t raw2;
  float raw_abs;
  float aligned_abs;
  float target;
  int32_t turns;
  uint32_t primask;
  const uint32_t now = Board_GetTickMs();

  if (s_abs_valid != 0U)
  {
    return;
  }
  if ((s_mode != SERVO_RUN) || (s_command_outputs_disabled == 0U) || (s_cmd_valid != 0U))
  {
    s_vernier_late_hits = 0U;
    return;
  }
  if ((now - s_vernier_late_ms) < 1U)
  {
    return;
  }
  s_vernier_late_ms = now;
  /** 读坏一帧不带任何信息，跳过即可；解不出圈号才说明当前位置不可信，要重新计数。 */
  if (Servo_SampleVernier(&raw1, &raw2) == 0U)
  {
    return;
  }
  if (Foc_VernierRawAbs(raw1, raw2, &raw_abs) == 0U)
  {
    s_vernier_late_hits = 0U;
    return;
  }
  aligned_abs = Foc_VernierAlignAbs(raw_abs, s_enc.direction);
  primask = Board_IrqLock();
  target = s_enc.mech_zero + Servo_WrapSym(aligned_abs - s_enc.mech_zero, SERVO_VERNIER_PERIOD_RAD);
  turns = (int32_t)floorf(((target - s_enc.mech_unwrapped) / FOC_TWO_PI) + 0.5f);
  Board_IrqUnlock(primask);
  if ((s_vernier_late_hits != 0U) && (turns != s_vernier_late_turns))
  {
    s_vernier_late_hits = 0U;
  }
  s_vernier_late_turns = turns;
  if (++s_vernier_late_hits < SERVO_VERNIER_LATE_HITS)
  {
    return;
  }
  s_vernier_late_hits = 0U;
  /** PWM 中断也在累加多圈角度，平移要关中断；期间若来了指令就放弃这次。 */
  primask = Board_IrqLock();
  if ((s_mode == SERVO_RUN) && (s_command_outputs_disabled != 0U) && (s_cmd_valid == 0U))
  {
    Foc_EncoderShiftTurns(&s_enc, turns);
    s_abs_valid = 1U;
    s_warning &= (uint8_t)~SERVO_WARN_ABS_UNKNOWN;
  }
  Board_IrqUnlock(primask);
}
#endif

static inline void Servo_ApplyDq(float d_v, float q_v, float elec, uint8_t slew, uint8_t early)
{
  Foc_Dq_t dq;
  Foc_AlphaBeta_t ab;
  float duty_a;
  float duty_b;
  float duty_c;

  dq.d = d_v;
  dq.q = q_v;
  Foc_LimitDQ(CFG_V_LIMIT, &dq.d, &dq.q);
  if (slew != 0U)
  {
    const float max_step = CFG_V_SLEW_PU_S * CFG_PWM_DT_S;
    s_d_out = Servo_Slew(s_d_out, dq.d, max_step);
    s_q_out = Servo_Slew(s_q_out, dq.q, max_step);
  }
  else
  {
    s_d_out = dq.d;
    s_q_out = dq.q;
  }
  dq.d = s_d_out;
  dq.q = s_q_out;
  ab = Foc_InversePark(dq, elec);
  Foc_SvpwmOffsetOptimized(ab.alpha, ab.beta, &duty_a, &duty_b, &duty_c);
#if CFG_CURRENT_EARLY_PWM
  if (early != 0U)
  {
    Pwm_ApplyDutyEarly(duty_a, duty_b, duty_c);
    return;
  }
#else
  (void)early;
#endif
  Pwm_ApplyDuty(duty_a, duty_b, duty_c);
}

void Servo_Init(void)
{
  Foc_EncoderConfig_t cfg;

  Foc_MathInit();
  cfg.pole_pairs = (uint8_t)CFG_POLE_PAIRS;
  cfg.direction = 1;
  cfg.electrical_offset_rad = 0.0f;
  cfg.vel_lpf_hz = CFG_VEL_LPF_HZ;
  cfg.sample_hz = (float)CFG_PWM_HZ;

  Foc_EncoderInit(&s_enc, &cfg);
  Foc_CurrentInit(&s_cur, CFG_MOTOR_R_OHM, CFG_MOTOR_L_H, CFG_CUR_BW_HZ,
                  CFG_VBUS_NOMINAL_V, CFG_I_LIMIT_A, CFG_V_LIMIT);
  s_mode = SERVO_IDLE;
  s_ctrl_mode = SERVO_CTRL_MOTION;
#if (BOARD_HAS_CURRENT_SENSE != 0U)
  s_inner_loop = CFG_INNER_LOOP;
#else
  s_inner_loop = YP_INNER_LOOP_VOLTAGE;
#endif
  s_closed_loop_dir = 1;
  s_p_set = 0.0f;
  s_v_set = 0.0f;
  s_v_max = CFG_POS_VMAX_DEFAULT;
  s_kp = 0.0f;
  s_kd = 0.0f;
  s_t_ff = 0.0f;
  s_t_ref = 0.0f;
  s_vel_kp = Foc_Clamp(CFG_VEL_KP_DEFAULT, 0.0f, CFG_KP_VEL_MAX);
  s_vel_ki = Foc_Clamp(CFG_VEL_KI_DEFAULT, 0.0f, CFG_KI_VEL_MAX);
  s_pos_kp = Foc_Clamp(CFG_POS_KP_DEFAULT, 0.0f, CFG_KP_POS_MAX);
  s_pos_ki = Foc_Clamp(CFG_POS_KI_DEFAULT, 0.0f, CFG_KI_POS_MAX);
  s_pos_kd = Foc_Clamp(CFG_POS_KD_DEFAULT, 0.0f, CFG_KD_POS_MAX);
  s_vel_i = 0.0f;
  s_pos_i = 0.0f;
  s_cmd_valid = 0U;
  s_direct_iq = 0U;
  s_d_out = 0.0f;
  s_q_out = 0.0f;
  s_ia = 0.0f;
  s_ib = 0.0f;
  s_iq_ref = 0.0f;
  s_fault = 0U;
  s_current_missing = 0U;
  s_current_valid = 0U;
  s_enc1_raw = 0U;
  s_enc1_rejected = 0U;
  s_encoder_missing = 0U;
  s_encoder_good = 0U;
  s_command_outputs_disabled = 1U;
  s_lowside = 0U;
  s_axis_override = 0U;
  s_neutral_updates = 2U;
  s_enable_blank = 0U;
  s_oc_hits = 0U;
  Protect_Init();
  s_warning = 0U;
  s_temp_valid = 0U;
  s_temp_c = 0.0f;
  s_temp_hot = 0U;
  s_temp_over = 0U;
  s_temp_ms = Board_GetTickMs();
#if (BOARD_HAS_ENCODER2 != 0U)
  s_abs_valid = 0U;
  Servo_VernierResetLate();
#endif
  Servo_ResetOuterGains();
}

/**
 * @brief 打开桥臂并屏蔽随后 CFG_PWM_ENABLE_BLANK 个采样。
 *
 * 开桥首个周期下管导通给自举电容充电，电流流经采样电阻，运放也需恢复，
 * 该期间的采样不代表相电流。量程内的大电流和 ADC 贴轨都只消耗屏蔽计数。
 * 屏蔽结束后贴轨仍立即判采样故障。调用方须保证 CCR 已是中性占空比，且在
 * 关中断或 PWM ISR 内调用。
 */
static void Servo_EnableOutputsBlanked(void)
{
  s_enable_blank = (uint8_t)CFG_PWM_ENABLE_BLANK;
  s_oc_hits = 0U;
  Protect_RearmBus();
  Pwm_EnableOutputs();
}

static void Servo_ApplyEncoderSample(uint8_t ok, uint16_t raw)
{
  if (ok != 0U)
  {
    const float mech = ((float)raw * FOC_TWO_PI) / (float)ENCODER_CPR;
    (void)Foc_EncoderUpdate(&s_enc, mech, CFG_PWM_DT_S);
  }
  else
  {
    Foc_EncoderPredict(&s_enc, CFG_PWM_DT_S);
  }
}

/**
 * @brief 相电流硬跳闸阈值，A。
 *
 * 校准试验由自身的相电流上限保护电机并以 CURRENT_LIMIT 结束试验，该检查在本判定之后，
 * 因此试验期间这里只保留功率级硬上限，不让板卡阈值抢先闩锁过流。
 */
static float Servo_PhaseTripA(void)
{
#if (CFG_COMMISSION != 0U)
  return (Commission_Active() != 0U) ? CFG_I_TRIP_HW_A : CFG_I_TRIP_A;
#else
  return CFG_I_TRIP_A;
#endif
}

/**
 * @brief 当前允许的 q 轴电流幅值，A。校准试验期间由试验限幅，其余时间由保护模块给出。
 */
static float Servo_IqCeiling(void)
{
#if (CFG_COMMISSION != 0U)
  return Commission_IqLimit();
#else
  return Protect_CurrentLimit();
#endif
}

/**
 * @brief 母线偏高时收缩回馈方向的电流，驱动方向不受影响。
 * @param amps 相电流指令，A，已含闭环方向。
 */
static float Servo_LimitRegen(float amps)
{
  const float scale = Protect_RegenScale();
  const float power = amps * (float)s_closed_loop_dir * Foc_EncoderGetVelocity(&s_enc);
  return ((scale < 1.0f) && (power < 0.0f)) ? (amps * scale) : amps;
}

YFOC_CCM static uint8_t Servo_UpdateCurrent(float elec, float sample_offset_s, uint8_t run_pi, float iq_ref)
{
  float ia;
  float ib;
  Adc_SetCurrentZeroTracking(s_command_outputs_disabled && !s_cmd_valid &&
      (s_mode == SERVO_IDLE || s_mode == SERVO_RUN) && Servo_EncoderStable() &&
      fabsf(Foc_EncoderGetVelocity(&s_enc)) < 0.1f);
  const uint8_t result = Adc_ReadPhaseCurrents(&ia, &ib);
  const uint8_t active = (s_mode == SERVO_RUN) || (s_mode == SERVO_OPENLOOP) ||
                         (s_mode == SERVO_VOLTAGE);

  s_current_valid = 0U;
  if ((result != 1U) || !isfinite(ia) || !isfinite(ib))
  {
    /**
     * 开桥尖峰在 48 V 下会把运放打到轨。屏蔽拍内的贴轨和非有限值只丢弃，
     * 不闩锁采样故障。没有新转换仍按缺样计数。屏蔽结束后贴轨立即跳闸。
     */
    if ((s_enable_blank != 0U) && (result != 0U))
    {
      s_enable_blank--;
      s_current_missing = 0U;
      return 0U;
    }
    if (s_current_missing < 255U) { s_current_missing++; }
    if (active && ((result == 2U) ||
                   ((result == 1U) && (!isfinite(ia) || !isfinite(ib))) ||
                   (s_current_missing >= CFG_CURRENT_MISSING_MAX)))
    {
      Servo_Trip(SERVO_FAULT_CURRENT_SENSE);
    }
    /* Never integrate the previous sample a second time. */
    return 0U;
  }
  s_current_missing = 0U;
  if (s_enable_blank != 0U)
  {
    s_enable_blank--;
    return 0U;
  }
  s_ia = ia;
  s_ib = ib;
  s_current_valid = 1U;
  const float trip = Servo_PhaseTripA();
  if (active && ((fabsf(ia) > trip) || (fabsf(ib) > trip) || (fabsf(ia + ib) > trip)))
  {
    if (++s_oc_hits >= (uint8_t)CFG_I_TRIP_CONFIRM)
    {
      Servo_Trip(SERVO_FAULT_OVERCURRENT);
    }
    /** 未确认的越限采样也不送入 PI。 */
    return 0U;
  }
  s_oc_hits = 0U;
#if CFG_G4_CURRENT_ABBA
  sample_offset_s += Adc_CurrentSampleDelaySeconds();
#endif
  elec += Foc_EncoderGetVelocity(&s_enc) * (float)s_enc.pole_pairs * sample_offset_s;
  /**
   * 低于 CFG_VBUS_GAIN_MIN_V 的读数不更新增益，沿用上一笔。欠压只在桥臂实际输出时
   * 计数（含校准开环和电压模式），过压始终计数。
   */
  {
    const float vbus = Adc_GetVbusVolts();
    const uint8_t driving = active && !((s_mode == SERVO_RUN) && (s_command_outputs_disabled != 0U));
    const uint16_t bus_fault = (uint16_t)(Protect_Bus(vbus, driving) & (uint16_t)~s_fault);
    if (vbus >= CFG_VBUS_GAIN_MIN_V) { Foc_CurrentSetVbus(&s_cur, vbus); }
    if (bus_fault != 0U)
    {
      Servo_Trip(bus_fault);
      return 0U;
    }
  }
#if (CFG_COMMISSION != 0U)
  if (!Commission_Current(elec, ia, ib, iq_ref)) { return 0U; }
  if (s_axis_override != 0U)
    Foc_CurrentStep(&s_cur, s_ia, s_ib, elec, s_axis_id, s_axis_iq, CFG_PWM_DT_S, run_pi);
  else if (Commission_DAxisStep())
    Foc_CurrentStep(&s_cur, s_ia, s_ib, elec, iq_ref, 0.0f, CFG_PWM_DT_S, run_pi);
  else
#endif
    Foc_CurrentStep(&s_cur, s_ia, s_ib, elec, 0.0f, iq_ref, CFG_PWM_DT_S, run_pi);
  return 1U;
}

static uint8_t Servo_UpdatePwmEncoder(void)
{
  uint16_t raw = 0U;
  const uint8_t ok = Encoder_ReadRawFast(&raw);
  s_enc1_ok = ok;
  if (ok != 0U)
  {
    s_enc1_raw = raw;
    s_encoder_missing = 0U;
    if (s_encoder_good < 255U) { s_encoder_good++; }
  }
  else
  {
    s_enc1_rejected++;
    if (s_encoder_missing < 255U) { s_encoder_missing++; }
    s_encoder_good = 0U;
  }
  Servo_ApplyEncoderSample(ok, raw);
  if ((s_encoder_missing >= 4U) && (s_mode != SERVO_IDLE) && (s_mode != SERVO_FAULT))
  {
    Servo_Trip(SERVO_FAULT_ENCODER);
    return 0U;
  }
  return 1U;
}

/**
 * @brief 二阶陷波。关闭时原样返回。
 */
static float Servo_Notch(float sample)
{
  float y;
  if (s_notch_on == 0U || !isfinite(sample)) { return sample; }
  y = s_notch_b0 * sample + s_notch_b1 * s_notch_x1 + s_notch_b2 * s_notch_x2
      - s_notch_a1 * s_notch_y1 - s_notch_a2 * s_notch_y2;
  if (!isfinite(y))
  {
    s_notch_x1 = s_notch_x2 = s_notch_y1 = s_notch_y2 = 0.0f;
    return sample;
  }
  s_notch_x2 = s_notch_x1;
  s_notch_x1 = sample;
  s_notch_y2 = s_notch_y1;
  s_notch_y1 = y;
  return sample + s_notch_depth * (y - sample);
}

/**
 * @brief 由速度指令差分得到加速度，供惯量前馈使用。
 */
static void Servo_NoteAccel(float velocity_ref)
{
  if (!isfinite(velocity_ref)) { return; }
  if (s_a_ready == 0U)
  {
    s_v_ref_prev = velocity_ref;
    s_a_ref = 0.0f;
    s_a_ready = 1U;
    return;
  }
  s_a_ref += CFG_ACCEL_FF_ALPHA * (((velocity_ref - s_v_ref_prev) / CFG_CTRL_DT_S) - s_a_ref);
  s_v_ref_prev = velocity_ref;
  if (!isfinite(s_a_ref)) { s_a_ref = 0.0f; }
  s_a_ref = Foc_Clamp(s_a_ref, -CFG_ACCEL_FF_MAX_RAD_S2, CFG_ACCEL_FF_MAX_RAD_S2);
}

YFOC_CCM static void Servo_RunCurrent(float elec, float signed_ref, uint8_t early)
{
  float amps = signed_ref * (CFG_I_LIMIT_A / CFG_V_LIMIT);
#if (CFG_COMMISSION != 0U)
  const float compensation = s_cmd_valid && !s_direct_iq ? Commission_Cogging(s_enc1_raw) : 0.0f;
  if (s_direct_iq == 0U)
  {
    const float plant = (float)s_closed_loop_dir * s_plant_pu * (CFG_I_LIMIT_A / CFG_V_LIMIT);
    amps = Servo_Notch(amps - plant) + plant + compensation;
  }
  amps = Commission_LimitIq(amps, s_closed_loop_dir);
#else
  if (s_direct_iq == 0U) { amps = Servo_Notch(amps); }
#endif
  const float ceiling = Servo_IqCeiling();
  const float target = Servo_LimitRegen(Foc_Clamp(amps, -ceiling, ceiling));
  const uint8_t valid = s_cmd_valid;
  /* The current sample is near the peak. The encoder angle is from the
   * preceding valley on the ADC path, or the following valley on fallback. */
  const float sample_offset = (early != 0U) ? 0.5f * CFG_PWM_DT_S : -0.5f * CFG_PWM_DT_S;
  s_iq_ref = (valid != 0U) ? Servo_Slew(s_iq_ref, target, CFG_I_REF_SLEW_A_S * CFG_PWM_DT_S) : 0.0f;
  if (Servo_UpdateCurrent(elec, sample_offset, valid, s_iq_ref) != 0U)
  {
    if (early != 0U)
    {
      /* The early compares should latch at the next valley. */
      elec += Foc_EncoderGetVelocity(&s_enc) * (float)s_enc.pole_pairs * CFG_PWM_DT_S;
    }
    Servo_ApplyDq(s_cur.vd, s_cur.vq, elec, 0U, early);
  }
}

#if CFG_CURRENT_EARLY_PWM
uint8_t Servo_OnCurrentSampleIsr(void)
{
#if (CFG_COMMISSION != 0U)
  if (Commission_Active()) { return 0U; }
#endif
  if ((s_mode != SERVO_RUN) || (s_inner_loop != YP_INNER_LOOP_CURRENT) ||
      (s_cmd_valid == 0U) || (s_command_outputs_disabled != 0U) || (s_enable_blank != 0U))
  {
    return 0U;
  }
  Servo_RunCurrent(Foc_EncoderGetElectrical(&s_enc), (float)s_closed_loop_dir * s_t_ref, 1U);
  return 1U;
}

void Servo_OnPwmEncoderIsr(void)
{
  (void)Servo_UpdatePwmEncoder();
}
#endif

YFOC_CCM void Servo_OnPwmIsr(void)
{
  const ServoMode_t mode = s_mode;
  const float sample_offset = -0.5f * CFG_PWM_DT_S;
  float elec;

  if (Servo_UpdatePwmEncoder() == 0U) { return; }
#if (CFG_COMMISSION != 0U)
  if (Commission_Pwm(s_enc1_raw, Foc_EncoderGetMechUnwrapped(&s_enc), Foc_EncoderGetVelocity(&s_enc)))
  {
    return;
  }
#endif
  if ((s_enable_blank != 0U) && (mode != SERVO_IDLE) && (mode != SERVO_FAULT))
  {
    (void)Servo_UpdateCurrent(Foc_EncoderGetElectrical(&s_enc), sample_offset, 0U, 0.0f);
    s_iq_ref = 0.0f;
    Pwm_ApplyDuty(0.5f, 0.5f, 0.5f);
    return;
  }

  if (mode == SERVO_OPENLOOP)
  {
    if (s_lowside != 0U)
    {
      (void)Servo_UpdateCurrent(0.0f, sample_offset, 0U, 0.0f);
      if (s_mode == mode) { Pwm_ApplyDuty(0.0f, 0.0f, 0.0f); }
    }
    else
    {
      s_ol_elec = Foc_WrapAngle0To2Pi(s_ol_elec + (s_ol_rate * CFG_PWM_DT_S));
      elec = s_ol_elec;
      if (s_axis_override != 0U)
      {
        if ((Servo_UpdateCurrent(elec, sample_offset, 1U, 0.0f) != 0U) && (s_mode == mode))
        {
          Servo_ApplyDq(s_cur.vd, s_cur.vq, elec, 0U, 0U);
        }
      }
      else
      {
        (void)Servo_UpdateCurrent(elec, sample_offset, 0U, 0.0f);
        if (s_mode == mode) { Servo_ApplyDq(s_ol_d, s_ol_q, elec, 1U, 0U); }
      }
    }
  }
  else if (mode == SERVO_VOLTAGE)
  {
    elec = Foc_EncoderGetElectrical(&s_enc);
    (void)Servo_UpdateCurrent(elec, sample_offset, 0U, 0.0f);
    if (s_mode == mode) { Servo_ApplyDq(s_volt_d, s_volt_q, elec, 1U, 0U); }
  }
  else if (mode == SERVO_RUN)
  {
    const float signed_ref = (float)s_closed_loop_dir * s_t_ref;
    elec = Foc_EncoderGetElectrical(&s_enc);
    if (s_command_outputs_disabled != 0U)
    {
      const uint8_t fresh = Servo_UpdateCurrent(elec, sample_offset, 0U, 0.0f);
      Servo_ApplyDq(0.0f, 0.0f, elec, 0U, 0U);
      s_iq_ref = 0.0f;
      /* CCR is preloaded: a command can arrive in the same RX batch as a
       * mode switch. Wait for neutral to cross two real update boundaries
       * before re-enabling MOE, so the old active duty cannot return. */
      if (s_neutral_updates != 0U) { s_neutral_updates--; }
      if ((fresh != 0U) && (s_fault == 0U) && (s_neutral_updates == 0U) &&
          (s_cmd_valid != 0U) && (s_enc1_ok != 0U))
      {
        if (Adc_GetVbusVolts() < CFG_VBUS_GAIN_MIN_V) { Servo_Trip(SERVO_FAULT_UNDERVOLTAGE); }
        else
        {
          Servo_EnableOutputsBlanked();
          s_command_outputs_disabled = 0U;
        }
      }
      return;
    }
    if (s_inner_loop == YP_INNER_LOOP_CURRENT)
    {
      Servo_RunCurrent(elec, signed_ref, 0U);
    }
    else
    {
      (void)Servo_UpdateCurrent(elec, sample_offset, 0U, 0.0f);
      if (s_mode == mode) { Servo_ApplyDq(0.0f, signed_ref, elec, 1U, 0U); }
    }
  }
  else
  {
    Servo_UpdateCurrent(Foc_EncoderGetElectrical(&s_enc), sample_offset, 0U, 0.0f);
  }
}

static float Servo_MotionReference(float position, float velocity)
{
  float plant = 0.0f;
#if (CFG_COMMISSION != 0U)
  if (Commission_Active() == 0U && Pipeline_HasPlant() != 0U)
  {
    plant = Pipeline_PlantTorquePu(s_v_set, s_a_ref);
  }
#endif
  s_plant_pu = plant;
  const float ref = s_kd * (s_v_set - velocity) + s_kp * (s_p_set - position) + s_t_ff + plant;
  return Foc_Clamp(ref, -CFG_V_LIMIT, CFG_V_LIMIT);
}

static inline float Servo_FrictionReference(float velocity_ref)
{
#if (CFG_COMMISSION != 0U)
  if (s_inner_loop == YP_INNER_LOOP_CURRENT)
  {
    if (Commission_Active() == 0U && Pipeline_HasPlant() != 0U)
    {
      s_plant_pu = Pipeline_PlantTorquePu(velocity_ref, s_a_ref);
      return s_plant_pu;
    }
    s_plant_pu = 0.0f;
    return Commission_Friction(velocity_ref, Foc_EncoderGetVelocity(&s_enc)) *
           (CFG_V_LIMIT / CFG_I_LIMIT_A);
  }
#else
  (void)velocity_ref;
#endif
  s_plant_pu = 0.0f;
  return 0.0f;
}

/**
 * @brief 一级软停机，在外环 ISR 中每拍执行。
 *
 * 参考速度从到期时的实测速度按 CFG_STOP_DECEL_RAD_S2 斜坡到零，力矩为阻尼项
 * kd·(v_ref − v)，限幅到 CFG_STOP_I_A 和外环边界。参考到零后停稳或超时即二级关输出。
 */
static void Servo_SoftStop(float v_act, float lower, float upper)
{
  const float t_max = fminf(CFG_STOP_I_A, CFG_I_MAX_A) * (CFG_V_LIMIT / CFG_I_LIMIT_A);
  const float kd = t_max / CFG_STOP_SAT_RAD_S;
  float t = 0.0f;

  s_stop_v = (CFG_STOP_DECEL_RAD_S2 > 0.0f)
                 ? Servo_Slew(s_stop_v, 0.0f, CFG_STOP_DECEL_RAD_S2 * CFG_CTRL_DT_S)
                 : 0.0f;
  if (isfinite(v_act))
  {
    t = Foc_Clamp(kd * (s_stop_v - v_act), -t_max, t_max);
  }
  s_t_ref = Foc_Clamp(t, lower, upper);
  if (s_stop_v != 0.0f)
  {
    return;
  }
  s_stop_still = (isfinite(v_act) && (fabsf(v_act) < CFG_STOP_STILL_RAD_S))
                     ? (uint16_t)(s_stop_still + 1U) : 0U;
  s_stop_settle++;
  if ((s_stop_still >= SERVO_CTRL_TICKS(CFG_STOP_STILL_MS)) ||
      (s_stop_settle >= SERVO_CTRL_TICKS(CFG_STOP_SETTLE_MS)))
  {
    const uint32_t lock = Board_IrqLock();
    Servo_Trip(SERVO_FAULT_CMD_TIMEOUT);
    Board_IrqUnlock(lock);
  }
}

/**
 * @brief 租约计时。到期时闩锁故障并转入软停机。
 * @return 1 表示本拍力矩已由软停机给出，调用方不再执行外环。
 */
static uint8_t Servo_LeaseStep(float v_act, float lower, float upper)
{
  if (s_lease == SERVO_LEASE_HELD)
  {
    if (--s_lease_left != 0U)
    {
      return 0U;
    }
    const uint32_t lock = Board_IrqLock();
    s_fault |= SERVO_FAULT_CMD_TIMEOUT;
    Board_IrqUnlock(lock);
    s_lease = SERVO_LEASE_STOPPING;
    s_direct_iq = 0U;
    s_plant_pu = 0.0f;
    s_vel_i = 0.0f;
    s_pos_i = 0.0f;
    s_stop_v = isfinite(v_act) ? v_act : 0.0f;
    s_stop_still = 0U;
    s_stop_settle = 0U;
  }
  if (s_lease != SERVO_LEASE_STOPPING)
  {
    return 0U;
  }
  Servo_SoftStop(v_act, lower, upper);
  return 1U;
}

void Servo_OnCtrlIsr(void)
{
  float p_act;
  float v_act;
  const float dt = CFG_CTRL_DT_S;
  float lower = -CFG_V_LIMIT;
  float upper = CFG_V_LIMIT;
  {
    const uint16_t overload = (uint16_t)(Protect_Thermal(s_cur.id * s_cur.id + s_cur.iq * s_cur.iq) &
                                         (uint16_t)~s_fault);
    if (overload != 0U)
    {
      const uint32_t lock = Board_IrqLock();
      Servo_Trip(overload);
      Board_IrqUnlock(lock);
    }
  }
  if (s_inner_loop == YP_INNER_LOOP_CURRENT)
  {
    const float scale = CFG_V_LIMIT / CFG_I_LIMIT_A;
    const float limit = Servo_IqCeiling();
#if (CFG_COMMISSION != 0U)
    const float feedforward = (float)s_closed_loop_dir * Commission_Cogging(s_enc1_raw);
#else
    const float feedforward = 0.0f;
#endif
    lower = (-limit - feedforward) * scale;
    upper = (limit - feedforward) * scale;
  }

  p_act = Servo_MotorToOut(Foc_EncoderGetPosition(&s_enc));
  v_act = Servo_MotorToOut(Foc_EncoderGetControlVelocity(&s_enc));
#if CFG_MULTIAXIS
  float axis_ref = 0.0f;
  float axis_ff = 0.0f;
  /** @note 多轴只提供位置参考和速度前馈，每拍都要调用，它自己的超时和停机检查不依赖模式。 */
  const uint8_t axis = MultiAxis_Busy() ? MultiAxis_Reference(p_act, v_act, &axis_ref, &axis_ff) : 0U;
#endif
  if (s_mode != SERVO_RUN)
  {
    return;
  }
  if (s_cmd_valid == 0U)
  {
    s_t_ref = 0.0f;
    return;
  }

  if (Servo_LeaseStep(v_act, lower, upper) != 0U) { return; }
  if (s_direct_iq) { return; }

  if (s_ctrl_mode == SERVO_CTRL_MOTION)
  {
    Servo_NoteAccel(s_v_set);
    s_t_ref = Servo_MotionReference(p_act, v_act);
  }
  else if (s_ctrl_mode == SERVO_CTRL_VELOCITY)
  {
    Servo_NoteAccel(s_v_set);
    const float ff = Servo_FrictionReference(s_v_set);
    s_t_ref = ff + Servo_PiBounds(&s_vel_i, s_v_set - v_act, s_vel_kp, s_vel_ki, dt,
                                  lower - ff, upper - ff);
  }
  else
  {
#if CFG_MULTIAXIS
    if (axis != 0U)
    {
      s_p_set = axis_ref;
      s_v_ff = axis_ff;
    }
#endif
    const float v_ff = s_v_ff;
    const float ep = s_p_set - p_act;
    const float vmax = s_v_max;
    const float v_lim = Servo_PosSpeedLimit(ep, vmax, CFG_POS_ACC_DEFAULT);
    float v_ref;

    /**
     * @brief 串级位置环只留比例。速度指令等于 Kp·位置误差 + 指令速度。
     *        位置积分和微分不参与：前者把环路变成 III 型，后者把测速噪声灌进外环。
     */
    s_pos_i = 0.0f;
    if (vmax <= 0.0f)
    {
      v_ref = 0.0f;
    }
    else
    {
      v_ref = Foc_Clamp(v_ff + Foc_Clamp(s_pos_kp * ep, -v_lim, v_lim), -vmax, vmax);
    }

    Servo_NoteAccel(v_ref);
    const float ff = Servo_FrictionReference(v_ref);
    float velocity_kp = s_vel_kp;
#if (CFG_COMMISSION != 0U)
    if (s_inner_loop == YP_INNER_LOOP_CURRENT)
      velocity_kp = Commission_PositionVelocityKp(velocity_kp);
#endif
    s_t_ref = ff + Servo_PiBounds(&s_vel_i, v_ref - v_act, velocity_kp, s_vel_ki, dt,
                                  lower - ff, upper - ff);
  }
}

void Servo_SetMode(ServoMode_t mode)
{
  const uint32_t primask = Board_IrqLock();
  if ((s_fault != 0U) && (mode != SERVO_FAULT))
  {
    Board_IrqUnlock(primask);
    return;
  }
  if (mode != SERVO_RUN)
  {
    Servo_ClearLoopState();
    Foc_CurrentReset(&s_cur);
  }
  s_mode = mode;
  Board_IrqUnlock(primask);
}

ServoMode_t Servo_GetMode(void)
{
  return s_mode;
}

void Servo_SetOpenloop(float d_v, float q_v, float elec_rate_rad_s, float elec_angle_rad)
{
  const uint32_t primask = Board_IrqLock();
  if (s_fault != 0U || !isfinite(d_v) || !isfinite(q_v) || !isfinite(elec_rate_rad_s) ||
      !isfinite(elec_angle_rad))
  {
    Board_IrqUnlock(primask);
    return;
  }
  s_lowside = 0U;
  s_axis_override = 0U;
  s_ol_d = d_v;
  s_ol_q = q_v;
  s_ol_rate = elec_rate_rad_s;
  s_ol_elec = Foc_WrapAngle0To2Pi(elec_angle_rad);
  /* Cali/openloop must not slew from the previous closed-loop voltage. */
  s_d_out = d_v;
  s_q_out = q_v;
  s_mode = SERVO_OPENLOOP;
  Board_IrqUnlock(primask);
}

void Servo_SetOpenloopRate(float elec_rate_rad_s)
{
  const uint32_t lock = Board_IrqLock();
  if (s_fault == 0U && isfinite(elec_rate_rad_s))
  {
    s_ol_rate = elec_rate_rad_s;
    s_mode = SERVO_OPENLOOP;
  }
  Board_IrqUnlock(lock);
}

float Servo_GetOpenloopElec(void)
{
  return s_ol_elec;
}

void Servo_ClearExcitation(void)
{
  s_lowside = 0U;
  s_axis_override = 0U;
}

/**
 * @brief 三相下桥臂直通，绕组短路，用于零电流偏置采样。
 */
void Servo_SetLowSideZero(void)
{
  const uint32_t lock = Board_IrqLock();
  if (s_fault != 0U) { Board_IrqUnlock(lock); return; }
  s_lowside = 1U;
  s_axis_override = 0U;
  s_ol_d = 0.0f;
  s_ol_q = 0.0f;
  s_ol_rate = 0.0f;
  s_mode = SERVO_OPENLOOP;
  s_command_outputs_disabled = 0U;
  Board_IrqUnlock(lock);
}

/**
 * @brief 在强制电角度上闭合电流环。角度不读取编码器。
 * @param id_a             d 轴电流，A。
 * @param iq_a             q 轴电流，A。
 * @param elec_rad         起始电角度，rad。
 * @param elec_rate_rad_s  电角速度，rad/s。
 */
void Servo_SetForcedCurrent(float id_a, float iq_a, float elec_rad, float elec_rate_rad_s)
{
  const uint32_t lock = Board_IrqLock();
  if (s_fault != 0U || !isfinite(id_a) || !isfinite(iq_a) || !isfinite(elec_rate_rad_s) ||
      !isfinite(elec_rad))
  {
    Board_IrqUnlock(lock);
    return;
  }
  s_lowside = 0U;
  s_axis_override = 1U;
  s_axis_id = id_a;
  s_axis_iq = iq_a;
  s_ol_rate = elec_rate_rad_s;
  s_ol_elec = Foc_WrapAngle0To2Pi(elec_rad);
  s_mode = SERVO_OPENLOOP;
  s_command_outputs_disabled = 0U;
  Board_IrqUnlock(lock);
}

/**
 * @brief 用当前电流环进入速度模式。速度指令是输出轴 rad/s。
 */
void Servo_EnterVelocity(float output_rad_s, float kp, float ki)
{
  const uint32_t lock = Board_IrqLock();
  if (s_fault != 0U || !isfinite(output_rad_s) || !isfinite(kp) || !isfinite(ki))
  {
    Board_IrqUnlock(lock);
    return;
  }
  s_lowside = 0U;
  s_axis_override = 0U;
  s_direct_iq = 0U;
  s_ctrl_mode = SERVO_CTRL_VELOCITY;
  s_vel_kp = Foc_Clamp(kp, 0.0f, CFG_KP_VEL_MAX);
  s_vel_ki = Foc_Clamp(ki, 0.0f, CFG_KI_VEL_MAX);
  s_vel_i = 0.0f;
  s_v_set = Foc_Clamp(output_rad_s, CFG_VEL_CMD_MIN, CFG_VEL_CMD_MAX);
  s_cmd_valid = 1U;
  s_command_outputs_disabled = 0U;
  s_mode = SERVO_RUN;
  Board_IrqUnlock(lock);
}

/**
 * @brief 纯力矩模式，直接给出 q 轴电流。
 * @param iq_a  q 轴电流，A。正方向再乘闭环转矩方向。
 */
void Servo_EnterTorque(float iq_a)
{
  const uint32_t lock = Board_IrqLock();
  if (s_fault != 0U || !isfinite(iq_a)) { Board_IrqUnlock(lock); return; }
  s_lowside = 0U;
  s_axis_override = 0U;
  s_ctrl_mode = SERVO_CTRL_MOTION;
  s_direct_iq = 1U;
  s_plant_pu = 0.0f;
  s_t_ref = Foc_Clamp(iq_a * (CFG_V_LIMIT / CFG_I_LIMIT_A), -CFG_V_LIMIT, CFG_V_LIMIT);
  s_cmd_valid = 1U;
  s_command_outputs_disabled = 0U;
  s_mode = SERVO_RUN;
  Board_IrqUnlock(lock);
}

/**
 * @brief 上一拍电流环输出的 d/q 电压，单位 V。
 */
void Servo_GetPhaseVoltage(float *vd_v, float *vq_v)
{
  const uint32_t lock = Board_IrqLock();
  const float vd = s_cur.vd * s_cur.vbus_v;
  const float vq = s_cur.vq * s_cur.vbus_v;
  Board_IrqUnlock(lock);
  if (vd_v != 0) { *vd_v = vd; }
  if (vq_v != 0) { *vq_v = vq; }
}

void Servo_SetVoltageCmd(float d_v, float q_v)
{
  const uint32_t primask = Board_IrqLock();
  if (s_fault != 0U || !isfinite(d_v) || !isfinite(q_v)) { Board_IrqUnlock(primask); return; }
  s_volt_d = d_v;
  s_volt_q = q_v;
  s_d_out = d_v;
  s_q_out = q_v;
  s_mode = SERVO_VOLTAGE;
  Board_IrqUnlock(primask);
}

void Servo_SetDirectIq(float amps)
{
  const uint32_t lock = Board_IrqLock();
  if (s_mode == SERVO_RUN && s_fault == 0U && s_ctrl_mode == SERVO_CTRL_MOTION &&
      s_inner_loop == YP_INNER_LOOP_CURRENT && isfinite(amps))
  {
    s_t_ref = Foc_Clamp(amps * (CFG_V_LIMIT / CFG_I_LIMIT_A), -CFG_V_LIMIT, CFG_V_LIMIT);
    s_direct_iq = 1U;
    s_cmd_valid = 1U;
  }
  Board_IrqUnlock(lock);
}

void Servo_SetMotion(float p_set, float v_set, float t_ff)
{
  const uint32_t primask = Board_IrqLock();
  if (s_fault != 0U || !isfinite(p_set) || !isfinite(v_set) || !isfinite(t_ff))
  {
    Board_IrqUnlock(primask);
    return;
  }
  s_p_set = p_set;
  s_v_set = Foc_Clamp(v_set, CFG_VEL_CMD_MIN, CFG_VEL_CMD_MAX);
  s_t_ff = Foc_Clamp(t_ff, -1.0f, 1.0f);
  if (s_direct_iq)
  {
    /* Publish the new torque and its compensation policy together. */
    s_t_ref = Servo_MotionReference(Servo_MotorToOut(Foc_EncoderGetPosition(&s_enc)),
                                    Servo_MotorToOut(Foc_EncoderGetControlVelocity(&s_enc)));
    s_direct_iq = 0U;
  }
  s_cmd_valid = 1U;
  Board_IrqUnlock(primask);
}

void Servo_SetVelocityCmd(float v_set)
{
  const uint32_t primask = Board_IrqLock();
  if (s_fault != 0U || !isfinite(v_set)) { Board_IrqUnlock(primask); return; }
  s_v_set = Foc_Clamp(v_set, CFG_VEL_CMD_MIN, CFG_VEL_CMD_MAX);
  s_cmd_valid = 1U;
  Board_IrqUnlock(primask);
}

/**
 * @brief 同一临界区写入位置、速度上限和指令速度。
 * @param p_set         输出轴位置，rad。
 * @param v_max         速度上限，输出轴 rad/s。
 * @param output_rad_s  指令速度，输出轴 rad/s。
 */
void Servo_SetPositionWithFeedforward(float p_set, float v_max, float output_rad_s)
{
  const uint32_t primask = Board_IrqLock();
  if (s_fault != 0U || !isfinite(p_set) || !isfinite(v_max) || !isfinite(output_rad_s))
  {
    Board_IrqUnlock(primask);
    return;
  }
  s_p_set = p_set;
  s_v_max = Foc_Clamp(v_max, 0.0f, CFG_VEL_CMD_MAX);
  s_v_ff = Foc_Clamp(output_rad_s, CFG_VEL_CMD_MIN, CFG_VEL_CMD_MAX);
  s_cmd_valid = 1U;
  Board_IrqUnlock(primask);
}

void Servo_SetPositionFeedforward(float output_rad_s)
{
  const uint32_t primask = Board_IrqLock();
  if (!isfinite(output_rad_s))
  {
    Board_IrqUnlock(primask);
    return;
  }
  s_v_ff = Foc_Clamp(output_rad_s, CFG_VEL_CMD_MIN, CFG_VEL_CMD_MAX);
  Board_IrqUnlock(primask);
}

void Servo_SetPositionCmd(float p_set, float v_max)
{
  Servo_SetPositionWithFeedforward(p_set, v_max, 0.0f);
}

uint8_t Servo_EngagePosition(float v_max)
{
  const uint32_t lock = Board_IrqLock();
  const uint8_t driving = (s_cmd_valid != 0U) && (s_command_outputs_disabled == 0U);
  if (s_fault != 0U || s_mode != SERVO_RUN || !isfinite(v_max) || v_max <= 0.0f)
  {
    Board_IrqUnlock(lock);
    return 0U;
  }
  s_lowside = 0U;
  s_axis_override = 0U;
  s_vel_i = driving ? s_t_ref : 0.0f;
  s_direct_iq = 0U;
  s_plant_pu = 0.0f;
  s_ctrl_mode = SERVO_CTRL_POSITION;
  s_p_set = Servo_MotorToOut(Foc_EncoderGetPosition(&s_enc));
  s_v_max = Foc_Clamp(v_max, 0.0f, CFG_VEL_CMD_MAX);
  s_v_ff = 0.0f;
  s_pos_i = 0.0f;
  s_a_ready = 0U;
  s_lease = SERVO_LEASE_NONE;
  s_cmd_valid = 1U;
  Board_IrqUnlock(lock);
  return 1U;
}

void Servo_EnterImpedance(float output_rad, float kp, float kd)
{
  const uint32_t lock = Board_IrqLock();
  if (s_fault != 0U || !isfinite(output_rad) || !isfinite(kp) || !isfinite(kd))
  {
    Board_IrqUnlock(lock);
    return;
  }
  s_lowside = 0U;
  s_axis_override = 0U;
  s_direct_iq = 0U;
  s_ctrl_mode = SERVO_CTRL_MOTION;
  s_kp = Foc_Clamp(kp, CFG_KP_MIN, CFG_KP_MAX);
  s_kd = Foc_Clamp(kd, CFG_KD_MIN, CFG_KD_MAX);
  s_p_set = output_rad;
  s_v_set = 0.0f;
  s_t_ff = 0.0f;
  s_a_ready = 0U;
  s_cmd_valid = 1U;
  s_command_outputs_disabled = 0U;
  s_mode = SERVO_RUN;
  Board_IrqUnlock(lock);
}

void Servo_SetNotch(float hz, float q, float depth)
{
  float b0, b1, b2, a1, a2, w0, alpha, a0, cw;
  const uint32_t lock = Board_IrqLock();
  if (!(hz > 1.0f) || !(q >= 0.2f) || !isfinite(q) || !(depth > 0.0f) ||
      !(hz < 0.45f * (float)CFG_PWM_HZ))
  {
    s_notch_on = 0U;
    s_notch_x1 = s_notch_x2 = s_notch_y1 = s_notch_y2 = 0.0f;
    s_notch_hz = s_notch_q = s_notch_req_depth = 0.0f;
    Board_IrqUnlock(lock);
    return;
  }
  s_notch_hz = hz;
  s_notch_q = q;
  s_notch_req_depth = depth;
  w0 = FOC_TWO_PI * hz / (float)CFG_PWM_HZ;
  cw = cosf(w0);
  alpha = sinf(w0) / (2.0f * q);
  a0 = 1.0f + alpha;
  b0 = 1.0f / a0;
  b1 = -2.0f * cw / a0;
  b2 = b0;
  a1 = -2.0f * cw / a0;
  a2 = (1.0f - alpha) / a0;
  s_notch_on = 0U;
  s_notch_b0 = b0;
  s_notch_b1 = b1;
  s_notch_b2 = b2;
  s_notch_a1 = a1;
  s_notch_a2 = a2;
  s_notch_depth = Foc_Clamp(depth, 0.0f, 1.0f);
  s_notch_x1 = s_notch_x2 = s_notch_y1 = s_notch_y2 = 0.0f;
  s_notch_on = 1U;
  Board_IrqUnlock(lock);
}

void Servo_SetGains(float kp, float kd)
{
  if (!isfinite(kp) || !isfinite(kd)) { return; }
  const uint32_t primask = Board_IrqLock();
  s_kp = Foc_Clamp(kp, CFG_KP_MIN, CFG_KP_MAX);
  s_kd = Foc_Clamp(kd, CFG_KD_MIN, CFG_KD_MAX);
  Board_IrqUnlock(primask);
}

void Servo_RenewCommandLease(void)
{
  const uint32_t lock = Board_IrqLock();
  if ((s_mode == SERVO_RUN) && (s_fault == 0U) && (s_cmd_valid != 0U))
  {
    s_lease_left = s_lease_reload;
    s_lease = SERVO_LEASE_HELD;
  }
  Board_IrqUnlock(lock);
}

uint8_t Servo_SetCommandLease(uint16_t ms)
{
  if ((ms < YP_CMD_LEASE_MS_MIN) || (ms > YP_CMD_LEASE_MS_MAX))
  {
    return 0U;
  }
  s_lease_reload = SERVO_CTRL_TICKS(ms);
  return 1U;
}

void Servo_GetGains(float *kp, float *kd)
{
  if (kp != 0)
  {
    *kp = s_kp;
  }
  if (kd != 0)
  {
    *kd = s_kd;
  }
}

void Servo_SetVelocityGains(float kp, float ki)
{
  if (!isfinite(kp) || !isfinite(ki)) { return; }
  const uint32_t primask = Board_IrqLock();
  s_vel_kp = Foc_Clamp(kp, 0.0f, CFG_KP_VEL_MAX);
  s_vel_ki = Foc_Clamp(ki, 0.0f, CFG_KI_VEL_MAX);
  if (s_vel_ki == 0.0f)
  {
    s_vel_i = 0.0f;
  }
  Board_IrqUnlock(primask);
}

void Servo_GetVelocityGains(float *kp, float *ki)
{
  if (kp != 0)
  {
    *kp = s_vel_kp;
  }
  if (ki != 0)
  {
    *ki = s_vel_ki;
  }
}

void Servo_SetPositionGains(float kp, float ki, float kd)
{
  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd)) { return; }
  const uint32_t primask = Board_IrqLock();
  s_pos_kp = Foc_Clamp(kp, 0.0f, CFG_KP_POS_MAX);
  s_pos_ki = Foc_Clamp(ki, 0.0f, CFG_KI_POS_MAX);
  s_pos_kd = Foc_Clamp(kd, 0.0f, CFG_KD_POS_MAX);
  if (s_pos_ki == 0.0f)
  {
    s_pos_i = 0.0f;
  }
  Board_IrqUnlock(primask);
}

void Servo_GetPositionGains(float *kp, float *ki, float *kd)
{
  if (kp != 0)
  {
    *kp = s_pos_kp;
  }
  if (ki != 0)
  {
    *ki = s_pos_ki;
  }
  if (kd != 0)
  {
    *kd = s_pos_kd;
  }
}

void Servo_SetCtrlMode(uint8_t mode)
{
  const uint32_t primask = Board_IrqLock();
  const ServoMode_t previous = Servo_PauseForFlash();
  s_ctrl_mode = mode;
  Servo_ResumeAfterFlash(previous);
  Board_IrqUnlock(primask);
}

uint8_t Servo_GetCtrlMode(void)
{
  return s_ctrl_mode;
}

void Servo_SetInnerLoop(uint8_t mode)
{
  const uint32_t primask = Board_IrqLock();
#if (BOARD_CURRENT_CONTROL_SUPPORTED == 0U)
  (void)mode;
  s_inner_loop = YP_INNER_LOOP_VOLTAGE;
#else
  s_inner_loop = (mode == YP_INNER_LOOP_CURRENT) ? YP_INNER_LOOP_CURRENT
                                                  : YP_INNER_LOOP_VOLTAGE;
#endif
  Servo_ClearLoopState();
  Servo_ResetOuterGains();
  Foc_CurrentReset(&s_cur);
  s_d_out = 0.0f;
  s_q_out = 0.0f;
  Board_IrqUnlock(primask);
}

uint8_t Servo_GetInnerLoop(void)
{
  return s_inner_loop;
}

void Servo_SetCurrentGains(float kp, float ki)
{
  Servo_SetDqCurrentGains(kp, kp, ki);
}

void Servo_SetDqCurrentGains(float kp_d, float kp_q, float ki)
{
  if (!isfinite(kp_d) || !isfinite(kp_q) || !isfinite(ki)) { return; }
  const uint32_t lock = Board_IrqLock();
  s_cur.kp_v = kp_d;
  s_cur.kp_v_q = kp_q;
  s_cur.ki_v = ki;
  Foc_CurrentReset(&s_cur);
  Board_IrqUnlock(lock);
}

/**
 * @brief 读回电流环比例和积分。比例取 q 轴，与参数记录中保存的是同一个数。
 *        d 轴比例由电感比还原，不写入这份记录。
 */
void Servo_GetCurrentGains(float *kp, float *ki)
{
  const uint32_t lock = Board_IrqLock();
  *kp = (s_cur.kp_v_q > 0.0f) ? s_cur.kp_v_q : s_cur.kp_v;
  *ki = s_cur.ki_v;
  Board_IrqUnlock(lock);
}

uint16_t Servo_GetFault(void)
{
  return s_fault;
}

/**
 * @brief 每 CFG_TEMP_POLL_MS 取一次板温，处理警告和过温故障。
 *
 * NTC 没焊在上电时已经排除。运行中读数超出范围（松脱、短路）只当作读不到：
 * 温度报无效并撤销警告，不跳闸，因为两种情况在读数上分不开，宁可漏报也不误报。
 */
static void Servo_MonitorTemperature(void)
{
  uint16_t raw = 0U;
  float t;
  uint32_t primask;
  const uint32_t now = Board_GetTickMs();

  if ((now - s_temp_ms) < CFG_TEMP_POLL_MS)
  {
    return;
  }
  s_temp_ms = now;
  if ((Adc_GetTempRaw(&raw) == 0U) || (Ntc_RawInRange(raw) == 0U))
  {
    s_temp_valid = 0U;
    s_temp_hot = 0U;
    s_temp_over = 0U;
    s_warning &= (uint8_t)~SERVO_WARN_TEMP;
    return;
  }
  t = Ntc_RawToCelsius(raw);
  s_temp_c = t;
  s_temp_valid = 1U;

  if (t >= CFG_TEMP_WARN_C)
  {
    if (s_temp_hot < CFG_TEMP_CONFIRM) { s_temp_hot++; }
    if (s_temp_hot >= CFG_TEMP_CONFIRM) { s_warning |= SERVO_WARN_TEMP; }
  }
  else
  {
    s_temp_hot = 0U;
    if (t < CFG_TEMP_WARN_CLEAR_C) { s_warning &= (uint8_t)~SERVO_WARN_TEMP; }
  }

  if (t >= CFG_TEMP_FAULT_C)
  {
    if (s_temp_over < CFG_TEMP_CONFIRM) { s_temp_over++; }
    if ((s_temp_over >= CFG_TEMP_CONFIRM) && ((s_fault & SERVO_FAULT_OVER_TEMP) == 0U))
    {
      primask = Board_IrqLock();
      Servo_Trip(SERVO_FAULT_OVER_TEMP);
      Board_IrqUnlock(primask);
    }
  }
  else
  {
    s_temp_over = 0U;
  }
}

void Servo_Service(void)
{
  Servo_MonitorTemperature();
#if (BOARD_HAS_ENCODER2 != 0U)
  Servo_LateSeed();
#endif
}

uint8_t Servo_GetTemperature(float *celsius_out)
{
  if (s_temp_valid == 0U)
  {
    return 0U;
  }
  *celsius_out = s_temp_c;
  return 1U;
}

uint8_t Servo_ClearFault(void)
{
  const uint32_t primask = Board_IrqLock();
  const float vbus = Adc_GetVbusVolts();
  if ((Adc_CurrentSenseReady() == 0U) || (s_current_valid == 0U) ||
      (s_encoder_missing != 0U) || !isfinite(vbus) || (vbus < CFG_VBUS_GAIN_MIN_V) ||
      (fabsf(s_ia) > 1.0f) || (fabsf(s_ib) > 1.0f) || (fabsf(s_ia + s_ib) > 1.0f) ||
      (((s_fault & SERVO_FAULT_OVER_TEMP) != 0U) && (s_temp_valid != 0U) &&
       (s_temp_c >= CFG_TEMP_WARN_CLEAR_C)) ||
      (Protect_FaultClearable(s_fault, vbus) == 0U))
  {
    Board_IrqUnlock(primask);
    return 0U;
  }
  s_fault = 0U;
  s_temp_over = 0U;
  s_mode = SERVO_IDLE;
  Servo_ClearLoopState();
  Foc_CurrentReset(&s_cur);
  Pwm_DisableOutputs();
  Pwm_ApplyDuty(0.5f, 0.5f, 0.5f);
  s_command_outputs_disabled = 1U;
  s_neutral_updates = 2U;
  s_enable_blank = 0U;
  s_oc_hits = 0U;
  Protect_RearmBus();
  Board_IrqUnlock(primask);
  return 1U;
}

uint8_t Servo_EnableCalibrationOutputs(void)
{
  uint32_t primask;
  Adc_RefreshVbus();
  primask = Board_IrqLock();
  if ((s_fault != 0U) || (Adc_CurrentSenseReady() == 0U) ||
      !(Adc_GetVbusVolts() >= CFG_VBUS_GAIN_MIN_V))
  {
    Board_IrqUnlock(primask);
    return 0U;
  }
  Pwm_ApplyDuty(0.5f, 0.5f, 0.5f);
  Servo_EnableOutputsBlanked();
  Board_IrqUnlock(primask);
  return 1U;
}

ServoMode_t Servo_PauseForFlash(void)
{
  const uint32_t primask = Board_IrqLock();
  const ServoMode_t previous = s_mode;
  s_mode = (s_fault != 0U || previous == SERVO_FAULT) ? SERVO_FAULT : SERVO_IDLE;
  Pwm_DisableOutputs();
  s_lowside = 0U;
  s_axis_override = 0U;
  s_command_outputs_disabled = 1U;
  s_neutral_updates = 2U;
  s_enable_blank = 0U;
  s_oc_hits = 0U;
  Protect_RearmBus();
  Servo_ClearLoopState();
  Foc_CurrentReset(&s_cur);
  s_d_out = 0.0f;
  s_q_out = 0.0f;
  Pwm_ApplyDuty(0.5f, 0.5f, 0.5f);
  Board_IrqUnlock(primask);
  return previous;
}

void Servo_ResumeAfterFlash(ServoMode_t previous)
{
  const uint32_t primask = Board_IrqLock();
  Servo_ClearLoopState();
  Foc_CurrentReset(&s_cur);
  s_current_missing = 0U;
  if ((s_fault == 0U) && (previous == SERVO_RUN)) { s_mode = SERVO_RUN; }
  /* Bridge stays disabled until a fresh command. Faults remain latched. */
  Board_IrqUnlock(primask);
}

void Servo_SetZero(void)
{
  const uint32_t primask = Board_IrqLock();
  Foc_EncoderSetZero(&s_enc);
  s_p_set = 0.0f;
  s_vel_i = 0.0f;
  s_pos_i = 0.0f;
  Board_IrqUnlock(primask);
}

uint8_t Servo_EncoderStable(void)
{
  return (s_encoder_good >= (uint8_t)CFG_ENC_STABLE_SAMPLES) ? 1U : 0U;
}

uint8_t Servo_SeedMultiTurn(float zero_motor_rad)
{
  uint16_t raw1 = 0U;
  float raw_single;
  uint32_t primask;
#if (BOARD_HAS_ENCODER2 == 0U)
  if (Encoder_ReadFrame(&raw1, 0) == 0U)
  {
    return 0U;
  }
  raw_single = ((float)raw1 * FOC_TWO_PI) / (float)ENCODER_CPR;

  primask = Board_IrqLock();
  Foc_EncoderSeedSingleTurn(&s_enc, raw_single, zero_motor_rad);
#else
  uint16_t raw2 = 0U;
  float raw_abs;
  float aligned_abs = 0.0f;
  float last_abs = 0.0f;
  uint8_t hits = 0U;
  uint8_t attempt;

  /**
   * 单次解码可能因齿隙差一整圈，也可能赶上第二编码器还没上电完成。
   * 连续多次解码落在同一处才采信。
   */
  for (attempt = 0U; (attempt < SERVO_VERNIER_SEED_TRIES) && (hits < SERVO_VERNIER_SEED_HITS); attempt++)
  {
    if (attempt != 0U)
    {
      Board_DelayMs(1U);
    }
    if ((Encoder_ReadFrame(&raw1, 0) == 0U) || (Encoder2_ReadFrame(&raw2, 0) == 0U) ||
        (Foc_VernierRawAbs(raw1, raw2, &raw_abs) == 0U))
    {
      hits = 0U;
      continue;
    }
    aligned_abs = Foc_VernierAlignAbs(raw_abs, s_enc.direction);
    if ((hits != 0U) &&
        (fabsf(Servo_WrapSym(aligned_abs - last_abs, SERVO_VERNIER_PERIOD_RAD)) > FOC_PI))
    {
      hits = 0U;
    }
    last_abs = aligned_abs;
    hits++;
  }
  if (hits < SERVO_VERNIER_SEED_HITS)
  {
    return 0U;
  }
  raw_single = ((float)raw1 * FOC_TWO_PI) / (float)ENCODER_CPR;
  /**
   * 游标每 N2 圈重复一次。在等价角度里取离零点最近的一个，
   * 这样零点两侧各有半个周期的行程，不会在周期接缝处差出一整个周期。
   */
  aligned_abs = zero_motor_rad +
                Servo_WrapSym(aligned_abs - zero_motor_rad, SERVO_VERNIER_PERIOD_RAD);

  primask = Board_IrqLock();
  Foc_EncoderSeedAbs(&s_enc, raw_single, aligned_abs);
  Foc_EncoderSetZeroAbs(&s_enc, zero_motor_rad);
  s_abs_valid = 1U;
  s_warning &= (uint8_t)~SERVO_WARN_ABS_UNKNOWN;
  Servo_VernierResetLate();
#endif
  s_enc1_raw = raw1;
  s_enc1_ok = 1U;
  Board_IrqUnlock(primask);
  return 1U;
}

void Servo_SeedFallback(float raw_mech_rad, float zero_motor_rad)
{
  const uint32_t primask = Board_IrqLock();

  Foc_EncoderSeedSingleTurn(&s_enc, raw_mech_rad, zero_motor_rad);
#if (BOARD_HAS_ENCODER2 != 0U)
  s_abs_valid = 0U;
  s_warning |= SERVO_WARN_ABS_UNKNOWN;
  Servo_VernierResetLate();
#endif
  Board_IrqUnlock(primask);
}

uint8_t Servo_SampleVernier(uint16_t *raw1_out, uint16_t *raw2_out)
{
#if (BOARD_HAS_ENCODER2 == 0U)
  (void)raw1_out;
  (void)raw2_out;
  return 0U;
#else
  uint16_t raw2 = 0U;
  uint8_t ok;
  const uint32_t primask = Board_IrqLock();

  ok = ((s_enc1_ok != 0U) && (Encoder2_ReadFrame(&raw2, 0) != 0U)) ? 1U : 0U;
  *raw1_out = s_enc1_raw;
  *raw2_out = raw2;
  Board_IrqUnlock(primask);
  return ok;
#endif
}

uint8_t Servo_GetWarning(void)
{
  return (uint8_t)(s_warning | Protect_Warning());
}

float Servo_GetZeroMotor(void)
{
  return s_enc.mech_zero;
}

/**
 * @brief 此刻桥不按编码器角换相，改对齐或修正不会让电流矢量跳变。须持锁调用。
 */
static uint8_t Servo_EncoderAngleUnused(void)
{
  const ServoMode_t mode = s_mode;
  if (mode == SERVO_IDLE || mode == SERVO_FAULT || mode == SERVO_OPENLOOP) { return 1U; }
  return (uint8_t)(mode == SERVO_RUN && s_command_outputs_disabled != 0U && s_cmd_valid == 0U);
}

uint8_t Servo_ApplyAlignment(const ServoAlignment_t *alignment)
{
  uint8_t applied = 0U;
  if (alignment == 0 || alignment->pole_pairs == 0U ||
      !isfinite(alignment->electrical_offset_rad) || !isfinite(alignment->vernier_offset))
  {
    return 0U;
  }
  const uint32_t primask = Board_IrqLock();
  if (Servo_EncoderAngleUnused() != 0U)
  {
    const int8_t dir = (alignment->encoder_dir < 0) ? -1 : 1;
    const float sign = (float)(s_enc.direction * dir);
    const float raw = s_enc.last_raw_mech;
    /** @note SeedAbs 要的是未修正的累计角，用修正后的角会把谐波再加一遍。 */
    const float absolute = s_enc.mech_unwrapped * sign;
    const float zero = s_enc.mech_zero * sign;
    const uint8_t seeded = s_enc.initialized;
    Foc_EncoderSetPolePairs(&s_enc, alignment->pole_pairs);
    Foc_EncoderSetAlignment(&s_enc, dir, alignment->electrical_offset_rad);
    if (seeded != 0U) { Foc_EncoderSeedAbs(&s_enc, raw, absolute); }
    Foc_EncoderSetZeroAbs(&s_enc, zero);
    s_closed_loop_dir = (alignment->closed_loop_dir < 0) ? -1 : 1;
    Foc_VernierSetOffset(alignment->vernier_offset);
    applied = 1U;
  }
  Board_IrqUnlock(primask);
  return applied;
}

void Servo_GetAlignment(ServoAlignment_t *out)
{
  if (out == 0) { return; }
  const uint32_t primask = Board_IrqLock();
  out->pole_pairs = s_enc.pole_pairs;
  out->encoder_dir = s_enc.direction;
  out->closed_loop_dir = s_closed_loop_dir;
  out->electrical_offset_rad = s_enc.electrical_offset_rad;
  out->vernier_offset = Foc_VernierGetOffset();
  Board_IrqUnlock(primask);
}

uint8_t Servo_ApplyEncoderCorrection(const ServoEncoderCorrection_t *correction)
{
  uint8_t applied = 0U;
  if (correction == 0 ||
      !(hypotf(correction->sin1_rad, correction->cos1_rad) <= FOC_ENCODER_HARMONIC_MAX_RAD) ||
      !(hypotf(correction->sin2_rad, correction->cos2_rad) <= FOC_ENCODER_HARMONIC_MAX_RAD))
  {
    return 0U;
  }
  const uint32_t primask = Board_IrqLock();
  if (Servo_EncoderAngleUnused() != 0U)
  {
    Foc_EncoderSetEccLut(correction->ecc_on != 0U ? correction->ecc_mrad : 0);
    (void)Foc_EncoderSetFirstHarmonic(&s_enc, correction->sin1_rad, correction->cos1_rad);
    (void)Foc_EncoderSetHarmonicCorrection(&s_enc, correction->sin2_rad, correction->cos2_rad);
    applied = 1U;
  }
  Board_IrqUnlock(primask);
  return applied;
}

void Servo_GetEncoderCorrection(ServoEncoderCorrection_t *out)
{
  if (out == 0) { return; }
  const uint32_t primask = Board_IrqLock();
  out->sin1_rad = s_enc.harmonic_sin1;
  out->cos1_rad = s_enc.harmonic_cos1;
  out->sin2_rad = s_enc.harmonic_sin2;
  out->cos2_rad = s_enc.harmonic_cos2;
  out->ecc_on = Foc_EncoderGetEccLut(out->ecc_mrad);
  Board_IrqUnlock(primask);
}

void Servo_SnapshotConfig(ServoConfig_t *out)
{
  if (out == 0) { return; }
  const uint32_t primask = Board_IrqLock();
  out->cur_kp_d = s_cur.kp_v;
  out->cur_kp_q = s_cur.kp_v_q;
  out->cur_ki = s_cur.ki_v;
  out->vel_kp = s_vel_kp;
  out->vel_ki = s_vel_ki;
  out->pos_kp = s_pos_kp;
  out->pos_ki = s_pos_ki;
  out->pos_kd = s_pos_kd;
  out->mit_kp = s_kp;
  out->mit_kd = s_kd;
  out->notch_hz = s_notch_hz;
  out->notch_q = s_notch_q;
  out->notch_depth = s_notch_req_depth;
  out->ctrl_mode = s_ctrl_mode;
  Board_IrqUnlock(primask);
  Servo_GetAlignment(&out->alignment);
  Servo_GetEncoderCorrection(&out->correction);
}

uint8_t Servo_RestoreConfig(const ServoConfig_t *config)
{
  uint8_t restored;
  if (config == 0) { return 0U; }
  restored = Servo_ApplyAlignment(&config->alignment);
  restored &= Servo_ApplyEncoderCorrection(&config->correction);
  Servo_SetDqCurrentGains(config->cur_kp_d, config->cur_kp_q, config->cur_ki);
  Servo_SetVelocityGains(config->vel_kp, config->vel_ki);
  Servo_SetPositionGains(config->pos_kp, config->pos_ki, config->pos_kd);
  Servo_SetGains(config->mit_kp, config->mit_kd);
  Servo_SetNotch(config->notch_hz, config->notch_q, config->notch_depth);
  Servo_SetCtrlMode(config->ctrl_mode);
  return restored;
}

void Servo_HoldPosition(void)
{
  const uint32_t primask = Board_IrqLock();
  s_p_set = Servo_MotorToOut(Foc_EncoderGetPosition(&s_enc));
  s_v_set = 0.0f;
  s_v_max = CFG_POS_VMAX_DEFAULT;
  s_direct_iq = 0U;
  s_t_ff = 0.0f;
  s_t_ref = 0.0f;
  s_v_ff = 0.0f;
  s_a_ref = 0.0f;
  s_a_ready = 0U;
  s_vel_i = 0.0f;
  s_pos_i = 0.0f;
  if ((s_ctrl_mode == SERVO_CTRL_MOTION) || (s_ctrl_mode == SERVO_CTRL_POSITION))
  {
    s_cmd_valid = 1U;
  }
  else
  {
    s_cmd_valid = 0U;
  }
  Board_IrqUnlock(primask);
}

void Servo_GetTelemetry(ServoTelemetry_t *out)
{
  uint32_t primask;
  if (out == 0)
  {
    return;
  }
  primask = Board_IrqLock();
  out->p_set = s_p_set;
  out->v_set = s_v_set;
  out->kp = s_kp;
  out->kd = s_kd;
  out->t_ff = s_t_ff;
  out->t_ref = s_t_ref;
  out->p_act = Servo_MotorToOut(Foc_EncoderGetPosition(&s_enc));
  out->v_act = Servo_MotorToOut(Foc_EncoderGetControlVelocity(&s_enc));
  out->elec = Foc_EncoderGetElectrical(&s_enc);
  out->ia = s_cur.ia;
  out->ib = s_cur.ib;
  out->id = s_cur.id;
  out->iq = s_cur.iq;
  out->iq_ref = s_iq_ref;
  out->torque_nm = Cfg_MotorTorqueNm(s_cur.iq);
  out->vq = s_q_out;
  out->closed_loop_dir = s_closed_loop_dir;
  out->ctrl_mode = s_ctrl_mode;
  out->inner_loop = s_inner_loop;
  Board_IrqUnlock(primask);
}

void Servo_GetDriveDiagnostic(ServoDriveDiagnostic_t *out)
{
  if (out == 0) { return; }

  const uint32_t primask = Board_IrqLock();
  out->encoder_raw = s_enc1_raw;
  out->vd = s_d_out;
  out->vq = s_q_out;
  out->encoder_rejected = s_enc1_rejected;
  Board_IrqUnlock(primask);
}

const Foc_Encoder_t *Servo_GetEncoder(void)
{
  return &s_enc;
}
