#include "pipeline.h"

#include "adc.h"
#include "config.h"
#include "encoder.h"
#include "foc_encoder.h"
#include "foc_math.h"
#include "foc_section.h"
#include "servo.h"
#include "profile_image.h"

#include <math.h>
#include <stdatomic.h>
#include <stddef.h>
#include <string.h>

#define PIPE_DONE 255U
#define PIPE_OFFSET_N 1000U
#define PIPE_STD_MAX 8.0f
/** @brief 电流环目标带宽。比例受限时 d、q 轴一起降低带宽。 */
#define PIPE_CUR_HZ 1000.0f
/** @brief 编码器开环每圈秒数。 */
#define PIPE_REV_S 4.0f
/**
 * @brief 齿槽扫掠速度，电机轴 rad/s。6 RPM 让齿槽脉动落在速度环跟得上的范围。
 *        每向共 1.2 圈：前 0.2 圈只稳速，后面一整圈才入表。
 */
#define PIPE_COG_W (6.0f * FOC_TWO_PI / 60.0f)
#define PIPE_COG_SKIP (0.2f * FOC_TWO_PI)
#define PIPE_COG_TURN (1.2f * FOC_TWO_PI)
#define PIPE_COG_LATE (1.3f)
/**
 * @brief 转矩方向判定的 q 轴电流爬坡时间，终值为 s_ilock。
 *        开环拖转已证明 s_ilock 能带动负载，静摩擦和齿槽都在这个电流以内。
 */
#define PIPE_TDIR_RAMP_MS 300U
/** @brief 爬到 s_ilock 后仍不见位移的等待上限。 */
#define PIPE_TDIR_TIMEOUT_MS 600U
/** @brief 磁链回归至少要的滑行样本时长。 */
#define PIPE_BEMF_MS 200U
/** @brief 磁链回归要求组内电机轴速度的均方根离散不低于这个值，rad/s。 */
#define PIPE_BEMF_SPAN 3.0f
/** @brief 磁链回归丢掉断流后这段时间，等电流环把 iq 压到 0。 */
#define PIPE_BEMF_BLANK_MS 10U
/** @brief 联合辨识每 1 ms 记录一次位置，10 个点的首尾相隔 9 ms。 */
#define PIPE_DYN_SPEED_TICKS (CFG_PWM_HZ / 1000U)
#define PIPE_DYN_SPEED_SAMPLES 10U
#define PIPE_DYN_SPAN_TICKS ((PIPE_DYN_SPEED_SAMPLES - 1U) * PIPE_DYN_SPEED_TICKS)
CFG_STATIC_ASSERT(CFG_PWM_HZ % 1000U == 0U, "dynamic sampling requires integer ticks per ms");
/** @brief 联合辨识的积分窗。加速和滑行都按这个长度收一帧。 */
#define PIPE_DYN_WIN_MS 15U
#define PIPE_DYN_NEED 30U
/** @brief 加速电流的起始值和下限，A。换向后沿用上一段自适应得到的电流。 */
#define PIPE_DYN_I_MIN 0.02f
CFG_STATIC_ASSERT(CFG_TUNE_DYN_I_A >= PIPE_DYN_I_MIN && CFG_TUNE_PIPE_I_A >= PIPE_DYN_I_MIN,
                  "dynamic current limit below starting current");
CFG_STATIC_ASSERT(CFG_TUNE_DYN_RAMP_A_PER_MS > 0.0f, "dynamic current ramp must be positive");
/**
 * @brief 从静止赶到切换速度的目标时间，s。
 *        位置差分和 15 ms 积分窗都要落在这一段里；固定大电流会让轻转子在窗口出现前越过去。
 */
#define PIPE_DYN_RISE_S 0.12f
/** @brief 至少要有这么多个加速窗口。只有零电流滑行的回归不能通过。 */
#define PIPE_DYN_ACCEL_N 8U
/** @brief 位置差分有滞后，实际峰值可能高于滑行切换速度。 */
#define PIPE_DYN_W_HI CFG_TUNE_DYN_SPEED_RAD_S
/** @brief 滑行收到这个速度以下就停稳换向。 */
#define PIPE_DYN_W_LO 4.0f
CFG_STATIC_ASSERT(PIPE_DYN_W_HI > PIPE_DYN_W_LO, "dynamic switch speed below coast window");
/** @brief 加速段丢掉低于这个速度的窗口。 */
#define PIPE_DYN_W_FLOOR 3.0f
/** @brief 滑行 200 ms 速度几乎不掉时，改用这个反向电流，且不让速度过零。 */
#define PIPE_DYN_COAST_I 0.25f
/** @brief 换向前的制动电流。速度符号一变就松开。 */
#define PIPE_DYN_STOP_I 0.40f
CFG_STATIC_ASSERT(CFG_TUNE_DYN_ROUNDS >= 1U && CFG_TUNE_DYN_ROUNDS <= 127U,
                  "dynamic half rounds must fit in uint8_t");
/**
 * @brief 电感方波的目标电流，A。电压取刚测到的电阻乘这个电流。
 *        仍不超过 PIPE_L_VOLT_MAX，也不超过母线的 5%。
 */
#define PIPE_L_INJECT_A 1.0f
/** @brief 电感方波电压上限，V。电阻很高时不再跟着抬。 */
#define PIPE_L_VOLT_MAX 0.50f
/**
 * @brief 电流环比例的封顶。锁轴电流那么大的误差，在电阻上对应的电流
 *        不得超过试验相电流跳闸的这个比例。
 */
#define PIPE_KP_TRIP_FRACTION 0.5f

enum
{
  PH_SETTLE, PH_OFFSET, PH_ALIGN, PH_RES_LO, PH_RES_HI, PH_LD, PH_PI,
  PH_LOCK, PH_SPIN, PH_ECC, PH_ZERO, PH_TDIR, PH_FINE_D, PH_FINE_Q, PH_DYN,
  PH_COG, PH_END
};

static uint8_t s_phase;
static uint8_t s_ui;
static uint8_t s_sub;
static uint8_t s_started;
static uint32_t s_ticks;
static uint32_t s_half;
static float s_vbus;
static float s_v_cmd;
static float s_v_lo;
static float s_v_hi;
static float s_rs;
static float s_ld;
static float s_lq;
static float s_kp;
static float s_kp_d;
static float s_ki;
static float s_pos_kd;
static float s_bw;
static float s_ilock;
static float s_we;
static int8_t s_dir;
static int8_t s_torque;
static uint8_t s_pp;
static float s_offset;
static float s_zero_sin;
static float s_zero_cos;
static uint32_t s_zero_need;
static uint32_t s_zero_gone;
static uint16_t s_zero_calm;
static uint8_t s_zero_n;
/** @brief 转矩方向判定起点，电机轴 rad。 */
static float s_tdir_from;
static float s_psi;
static float s_kt;
static float s_j;
static float s_b;
static float s_coulomb_a;
static float s_viscous_a;
static float s_std_a;
static float s_std_b;
static float s_temp;
static float s_sin1;
static float s_cos1;
static float s_sin2;
static float s_cos2;
static float s_mit_kp;
static float s_mit_kd;
static uint16_t s_outer_deci_hz;
static float s_outer_hz;
static float s_notch_hz;
static float s_notch_depth;
static float s_vel_kp;
static float s_vel_ki;
static float s_pos_kp;
static float s_pos_ki;
static uint8_t s_have_cog;
static uint8_t s_finished;

static float s_mean_a, s_mean_b, s_m2_a, s_m2_b;
static uint32_t s_off_n;
static float s_sum_i, s_sum_v;
static uint32_t s_avg_n;
static float s_i_lo, s_i_hi;
static float s_l_sum;
static uint32_t s_l_n;
static int8_t s_square;
static uint32_t s_edge;
static float s_i_edge;
#if CFG_TUNE_L_INTEGRAL
static struct
{
  float prev_i, flux;
  float pos_di, pos_flux;
  float total_di;
  uint8_t valid;
} s_l_window;
#endif
static uint8_t s_have_i;
static float s_id, s_iq;
static float s_vd, s_vq;
static uint16_t s_prev_raw;
static int32_t s_raw_acc;
/** @brief 整定模块提供的临时表，与采样缓冲重叠。辨识之外不得使用。 */
static PipelineScratch *s_work;
static uint16_t s_last_raw;
static float s_sum_w;
static uint16_t s_calm;
/** @brief 滑行反电势回归，下标 0 正转、1 反转。均值和协方差按 Welford 递推。 */
static uint32_t s_bemf_n[2];
static float s_bemf_mx[2];
static float s_bemf_my[2];
static float s_bemf_sxx[2];
static float s_bemf_sxy[2];
static float s_ls_a[6];
static float s_ls_b[3];
static uint16_t s_ls_n;
static uint16_t s_ls_pos;
static uint16_t s_ls_neg;
/** @brief 加速方向收进来的窗口数。滑行窗口不算。 */
static uint16_t s_ls_accel;
/** @brief 本段加速开始时的 s_ls_n。用来判断这段有没有新窗口。 */
static uint16_t s_ls_mark;
/** @brief 当前加速电流，A。换向后保留，下一段从这里继续收放。 */
static float s_dyn_i;
/** @brief 本轮用过的最大加速电流，A。滑行制动按它缩小，避免轻转子被固定制动电流打反。 */
static float s_dyn_ipeak;
/** @brief 上一拍的沿运动方向速度，rad/s。只用来认出刚越过切换速度的那一拍。 */
static float s_dyn_along_prev;
static float s_win_charge0;
static float s_win_th0;
static float s_win_w0;
static uint8_t s_win_points;
static uint32_t s_half_mark;
static int8_t s_win_sign;
static int8_t s_iq_sign;
static uint8_t s_dyn_phase;
static uint8_t s_dyn_round;
static uint8_t s_dyn_brake;
static float s_dyn_w0;
static uint32_t s_dyn_ticks;
static float s_spd_hist[PIPE_DYN_SPEED_SAMPLES];
/** @brief 每拍累计 Iq，单位 A·s。与位置在同一拍入环形缓冲。 */
static float s_dyn_charge;
static float s_charge_hist[PIPE_DYN_SPEED_SAMPLES];
static uint16_t s_charge_ticks;
static uint8_t s_spd_i;
static uint8_t s_spd_n;
static uint16_t s_spd_div;
static float s_origin;
static uint8_t s_have_origin;

/** @brief 已提交参数里的机械量，由 Commission 在加载和保存后写入。运控前馈只读这一份。 */
static PipelineExt s_loaded;

/**
 * @brief 主循环求解任务。PWM 中断在阶段末尾登记任务并给出保持输出，之后只做保护检查；
 *        主循环求解，再在关中断的提交里推进阶段。
 */
enum { JOB_NONE, JOB_ECC, JOB_DYN, JOB_COG, JOB_FINISH };
static volatile uint8_t s_job;
static volatile uint8_t s_job_solved;
static uint8_t s_job_code;

static uint32_t Ms(uint32_t ms)
{
  return ms * (CFG_PWM_HZ / 1000U);
}

static float Wrap(float angle)
{
  return Foc_WrapAngle0To2Pi(angle);
}

static uint8_t OkNum(float x, float lo, float hi)
{
  return (uint8_t)(isfinite(x) && x >= lo && x <= hi);
}

static void ClrAvg(void)
{
  s_sum_i = 0.0f;
  s_sum_v = 0.0f;
  s_sum_w = 0.0f;
  s_avg_n = 0U;
}

static void Enter(uint8_t phase, uint8_t ui)
{
  s_phase = phase;
  s_ui = ui;
  s_ticks = 0U;
  s_sub = 0U;
  ClrAvg();
}

static void ApplyVoltage(float volts)
{
  const float pu = (s_vbus > 1.0f) ? Foc_Clamp(volts / s_vbus, -CFG_V_LIMIT, CFG_V_LIMIT) : 0.0f;
  s_v_cmd = pu * s_vbus;
  Servo_SetOpenloop(pu, 0.0f, 0.0f, 0.0f);
}

static void ApplySquare(float volts, float q_axis)
{
  const uint32_t period = s_half * 2U;
  const uint32_t at = (period == 0U) ? 0U : (s_ticks % period);
  const float sign = (at < s_half) ? 1.0f : -1.0f;
  const float pu = Foc_Clamp(sign * volts / s_vbus, -CFG_V_LIMIT, CFG_V_LIMIT);
  s_v_cmd = pu * s_vbus;
  if (q_axis != 0.0f) { Servo_SetOpenloop(0.0f, pu, 0.0f, 0.0f); }
  else { Servo_SetOpenloop(pu, 0.0f, 0.0f, 0.0f); }
  if ((int8_t)sign != s_square)
  {
    s_square = (int8_t)sign;
    s_edge = s_ticks;
  }
}

/**
 * @brief 在已经标定的电角度上注入方波。角度每拍跟编码器走，所以 d、q 是转子坐标。
 */
static void ApplySquareAligned(float volts, float q_axis)
{
  const uint32_t period = s_half * 2U;
  const uint32_t at = (period == 0U) ? 0U : (s_ticks % period);
  const float sign = (at < s_half) ? 1.0f : -1.0f;
  const float pu = Foc_Clamp(sign * volts / fmaxf(s_vbus, 1.0f), -CFG_V_LIMIT, CFG_V_LIMIT);
  const float elec = Foc_EncoderGetElectrical(Servo_GetEncoder());
  s_v_cmd = pu * s_vbus;
  if (q_axis != 0.0f) { Servo_SetOpenloop(0.0f, pu, 0.0f, elec); }
  else { Servo_SetOpenloop(pu, 0.0f, 0.0f, elec); }
  if ((int8_t)sign != s_square)
  {
    s_square = (int8_t)sign;
    s_edge = s_ticks;
  }
}

static uint8_t GuardMotion(float motor, float speed)
{
  if (s_have_origin != 0U && fabsf(motor - s_origin) > 120.0f) { return YP_CM_ERR_TRAVEL; }
  if (fabsf(speed) > fmaxf(90.0f, 1.6f * CFG_MOTOR_RATED_RAD_S)) { return YP_CM_ERR_SPEED; }
  if (!OkNum(Adc_GetVbusVolts(), CFG_VBUS_GAIN_MIN_V, CFG_VBUS_OV_V)) { return YP_CM_ERR_SUPPLY; }
  if (Servo_GetFault() != 0U) { return YP_CM_ERR_FAULT; }
  return 0U;
}

static void NoteCurrent(void)
{
  if (s_have_i == 0U) { return; }
  s_sum_i += s_id;
  s_sum_v += s_v_cmd;
  s_avg_n++;
}

static void NoteL(uint8_t q_axis)
{
  const float current = (q_axis != 0U) ? s_iq : s_id;
#if CFG_TUNE_L_INTEGRAL
  /* PWM 预装、ADC 采样及下一拍消费有延迟。跳过首周期和翻转后的前 4 拍，
   * 在半周的 3/4 处结束，避免只用接近稳态的末端小斜率。 */
  const uint32_t at = s_ticks - s_edge;
  const uint32_t end = 3U * s_half / 4U;
  if (s_ticks < 2U * s_half || at < 4U || at > end) { return; }
  if (at == 4U)
  {
    if (s_square > 0) { s_l_window.pos_di = 0.0f; }
    s_l_window.valid = s_have_i;
    s_i_edge = current;
    s_l_window.prev_i = current;
    s_l_window.flux = 0.0f;
    return;
  }
  if (!s_have_i) { s_l_window.valid = 0U; }
  if (!s_l_window.valid) { return; }
  s_l_window.flux += (s_v_cmd - 0.5f * s_rs * (s_l_window.prev_i + current)) * CFG_PWM_DT_S;
  s_l_window.prev_i = current;
  if (at != end) { return; }

  /* L·Δi = ∫(v − R·i)dt。正负两窗相减抵消恒定偏置，先累加后相除。 */
  const float di = current - s_i_edge;
  if (s_square > 0)
  {
    s_l_window.pos_di = di;
    s_l_window.pos_flux = s_l_window.flux;
  }
  else if (s_l_window.pos_di > 0.05f && di < -0.05f &&
           s_l_window.pos_flux > 0.0f && s_l_window.flux < 0.0f)
  {
    s_l_window.total_di += s_l_window.pos_di - di;
    s_l_sum += s_l_window.pos_flux - s_l_window.flux;
    s_l_n++;
  }
#else
  const uint32_t sample = s_edge + s_half - 4U;
  const uint32_t score = s_edge + s_half - 1U;
  if (s_half < 4U) { return; }
  if (s_have_i == 0U || s_ticks == sample) { s_i_edge = current; }
  if (s_have_i == 0U || s_ticks != score) { return; }
  const float dt = 3.0f * CFG_PWM_DT_S;
  const float slope = (current - s_i_edge) / dt;
  if (!(fabsf(slope) > 20.0f) || slope * s_v_cmd <= 0.0f) { return; }
  const float l = (s_v_cmd - s_rs * 0.5f * (current + s_i_edge)) / slope;
  if (OkNum(l, PROFILE_L_MIN, PROFILE_L_MAX))
  {
    s_l_sum += l;
    s_l_n++;
  }
#endif
}

static uint8_t FinishRs(void)
{
  if (s_avg_n < 100U) { return YP_CM_ERR_DATA; }
  s_i_hi = s_sum_i / (float)s_avg_n;
  const float di = s_i_hi - s_i_lo;
  if (!(di > 0.05f)) { return YP_CM_ERR_DATA; }
  s_rs = (s_v_hi - s_v_lo) / di;
  return OkNum(s_rs, PROFILE_RS_MIN, PROFILE_RS_MAX) ? 0U : YP_CM_ERR_DATA;
}

static uint8_t FinishL(float *out)
{
  if (s_l_n < 4U) { return YP_CM_ERR_DATA; }
#if CFG_TUNE_L_INTEGRAL
  if (!(s_l_window.total_di > 0.0f)) { return YP_CM_ERR_DATA; }
  *out = s_l_sum / s_l_window.total_di;
#else
  *out = s_l_sum / (float)s_l_n;
#endif
  return OkNum(*out, PROFILE_L_MIN, PROFILE_L_MAX) ? 0U : YP_CM_ERR_DATA;
}

/**
 * @brief 电感方波电压，V。有实测电阻时按 1 A 计算，否则用电压上限。
 */
static float InductanceVolts(void)
{
  float volts = PIPE_L_VOLT_MAX;
  const float bus_cap = 0.05f * s_vbus;
  if (bus_cap < volts) { volts = bus_cap; }
  if (s_rs > 0.0f)
  {
    const float by_r = PIPE_L_INJECT_A * s_rs;
    if (by_r < volts) { volts = by_r; }
  }
  return volts;
}

/**
 * @brief 按这次的注入电压安排方波半周，使斜率落在翻转完成之后。
 */
static void ArmSquare(void)
{
  s_l_n = 0U;
  s_l_sum = 0.0f;
  s_square = 0;
#if CFG_TUNE_L_INTEGRAL
  memset(&s_l_window, 0, sizeof(s_l_window));
#endif
  const float inj = InductanceVolts();
  float half = 0.30f * CFG_MOTOR_L_H / fmaxf(inj, 1.0e-4f);
  float freq = 1.0f / (2.0f * half);
  const float step = CFG_V_SLEW_PU_S * CFG_PWM_DT_S;
  unsigned settle = 4U;
  unsigned min_half;
  if (step > 1.0e-6f)
  {
    settle = (unsigned)((2.0f * inj / fmaxf(s_vbus, 1.0f) / step) + 1.5f);
  }
  min_half = settle + 4U;
  freq = Foc_Clamp(freq, 200.0f, (float)CFG_PWM_HZ / (2.0f * (float)min_half));
  s_half = (uint32_t)((float)CFG_PWM_HZ / (2.0f * freq) + 0.5f);
  if (s_half < min_half) { s_half = min_half; }
  s_v_cmd = inj;
}

/**
 * @brief 锁轴电流那么大的误差所允许的最大比例，V/A。
 *        没有实测电阻时不封顶。
 */
static float KpCap(void)
{
  const float step = fmaxf(s_ilock, PIPE_L_INJECT_A);
  if (!(s_rs > 0.0f) || !(step > 0.0f)) { return 1.0e6f; }
  return PIPE_KP_TRIP_FRACTION * CFG_TUNE_TRIAL_TRIP_A * s_rs / step;
}

/**
 * @brief 两轴共用 Ki，按较大的电感限制共同带宽，保证两轴 Kp 都在上限内。
 *        参数只保存 q 轴比例，重载时按 Ld × Ki / Rs 还原 d 轴比例。
 */
static void DesignCurrent(void)
{
  const float wc = fminf(FOC_TWO_PI * PIPE_CUR_HZ, KpCap() / fmaxf(s_ld, s_lq));
  s_kp_d = s_ld * wc;
  s_kp = s_lq * wc;
  s_bw = wc / FOC_TWO_PI;
  s_ki = wc * s_rs;
  Servo_SetDqCurrentGains(s_kp_d, s_kp, s_ki);
}

/**
 * @brief 运控力矩单位到电机轴力矩的比例，已计入减速比。
 * @param kt_nm_a  转矩常数，Nm/A。
 */
static float PlantGainOf(float kt_nm_a)
{
  return kt_nm_a / ((CFG_V_LIMIT / CFG_I_LIMIT_A) * CFG_GEAR_RATIO);
}

/**
 * @brief 一键校准未指定频率时，速度环自然频率的上限，Hz。
 *        上位机指定频率时改用指定值。
 */
#define PIPE_WN_CAP_HZ (40.0f)
/** @brief 速度环自然频率与电流环带宽之比的上限，保证内外环分离。 */
#define PIPE_WN_PER_BW (0.1f)

/**
 * @brief 由惯量、粘滞、转矩常数和目标自然频率计算外环增益。
 *        阻尼比 0.9。增益上限会把自然频率再压低，最低保持 2 Hz。
 *        位置环是纯比例，取最终自然频率的 1/4。运控 Kd 按临界阻尼配平。
 * @param cap_hz  额外上限，Hz。不大于 0 时不再额外截断。
 * @param wn_rad  可空。写出经过上限、增益约束和 2 Hz 下限之后的自然频率，rad/s。
 * @return 0 已写出增益；YP_CM_ERR_DATA 表示植物模型不能用。
 */
static uint8_t SolveOuter(float j, float b, float kt, float wn_hz, float cap_hz,
                          float *vel_kp, float *vel_ki, float *pos_kp,
                          float *mit_kp, float *mit_kd, float *wn_rad)
{
  const float zeta = 0.9f;
  const float k = PlantGainOf(kt);
  float wn = FOC_TWO_PI * wn_hz;
  float wn_kp;
  float wn_ki;
  float kp;
  float kp_tau;
  float kd_tau;
  if (!(k > 1.0e-8f) || !(j > 0.0f) || !isfinite(b)) { return YP_CM_ERR_DATA; }
  if (cap_hz > 0.0f && wn > FOC_TWO_PI * cap_hz) { wn = FOC_TWO_PI * cap_hz; }
  wn_kp = (k * CFG_KP_VEL_MAX + fmaxf(b, 0.0f)) / (2.0f * zeta * j);
  wn_ki = sqrtf((k * CFG_KI_VEL_MAX) / j);
  if (wn > wn_kp) { wn = wn_kp; }
  if (wn > wn_ki) { wn = wn_ki; }
  if (wn < FOC_TWO_PI * 2.0f) { wn = FOC_TWO_PI * 2.0f; }
  kp = (2.0f * zeta * wn * j - b) / k;
  if (kp < 0.0f) { kp = 0.0f; }
  *vel_kp = Foc_Clamp(kp, 0.0f, CFG_KP_VEL_MAX);
  *vel_ki = Foc_Clamp((j * wn * wn) / k, 0.0f, CFG_KI_VEL_MAX);
  *pos_kp = Foc_Clamp(wn / 4.0f, 0.0f, CFG_KP_POS_MAX);
  /**
   * @brief 串级位置环不再加积分和微分。速度环自己的积分加上 1/s 已是 II 型，
   *        外环再积分会在减速器齿隙上晃。跟踪靠指令速度前馈。
   *        运控刚度按临界阻尼：Kd = 2 √(J Kp)。
   */
  kp_tau = j * (wn / 4.0f) * (wn / 4.0f);
  kd_tau = 2.0f * sqrtf(fmaxf(j * kp_tau, 0.0f));
  *mit_kp = Foc_Clamp(kp_tau / k, 0.0f, CFG_KP_MAX);
  *mit_kd = Foc_Clamp(kd_tau / k, 0.0f, CFG_KD_MAX);
  if (wn_rad != 0) { *wn_rad = wn; }
  return 0U;
}

/**
 * @brief 速度环二阶极点配置。电流环带宽的 1/10 与本次频率上限共同生效。
 */
static void DesignSpeed(void)
{
  float wn = 0.0f;
  float vel_kp;
  float vel_ki;
  float pos_kp;
  float mit_kp;
  float mit_kd;
  const float cap_hz = s_outer_deci_hz != 0U ? (float)s_outer_deci_hz * 0.1f : PIPE_WN_CAP_HZ;
  if (SolveOuter(s_j, s_b, s_kt, s_bw * PIPE_WN_PER_BW, cap_hz,
                 &vel_kp, &vel_ki, &pos_kp, &mit_kp, &mit_kd, &wn) != 0U)
  {
    s_vel_kp = s_vel_ki = s_pos_kp = s_pos_ki = s_pos_kd = 0.0f;
    s_outer_hz = 0.0f;
    return;
  }
  s_vel_kp = vel_kp;
  s_vel_ki = vel_ki;
  s_pos_kp = pos_kp;
  s_pos_ki = 0.0f;
  s_pos_kd = 0.0f;
  s_mit_kp = mit_kp;
  s_mit_kd = mit_kd;
  s_outer_hz = wn / FOC_TWO_PI;
}

float Pipeline_OuterHz(void)
{
  return s_outer_hz;
}

static void AddRaw(uint16_t raw)
{
  int32_t delta = (int32_t)raw - (int32_t)s_prev_raw;
  const int32_t half = (int32_t)ENCODER_CPR / 2;
  if (s_prev_raw != 0U || s_raw_acc != 0)
  {
    /**
     * @brief MT6701 的一圈是 16384，不是 65536。差值要折回半圈以内，
     *        否则过零时 int16 容得下这一跳，一整圈会被抵消成接近 0。
     */
    if (delta > half) { delta -= (int32_t)ENCODER_CPR; }
    else if (delta < -half) { delta += (int32_t)ENCODER_CPR; }
    s_raw_acc += delta;
  }
  s_prev_raw = raw;
}

static uint8_t FinishSpin(void)
{
  const float dmech = (float)s_raw_acc * FOC_TWO_PI / (float)ENCODER_CPR;
  const float delec = s_we * ((float)s_ticks * CFG_PWM_DT_S);
  const float ratio = fabsf(delec) / fmaxf(fabsf(dmech), 1.0e-3f);
  const float pp = roundf(ratio);
  if (!(fabsf(dmech) > 1.0f) || !OkNum(pp, (float)CFG_CALI_PP_MIN, (float)CFG_CALI_PP_MAX) ||
      fabsf(ratio - pp) > 0.15f * pp) { return YP_CM_ERR_SPIN; }
  s_pp = (uint8_t)pp;
  s_dir = (s_raw_acc > 0) ? 1 : -1;
  return 0U;
}

static void FitEcc(void)
{
  float mean = 0.0f;
  unsigned n = 0U;
  unsigned i;
  for (i = 0U; i < PIPE_ECC_BINS; ++i)
  {
    if (s_work->ecc_n[i] == 0U) { continue; }
    mean += s_work->ecc_sum[i] / (float)s_work->ecc_n[i];
    n++;
  }
  if (n == 0U) { return; }
  mean /= (float)n;
  s_sin1 = s_cos1 = s_sin2 = s_cos2 = 0.0f;
  for (i = 0U; i < PIPE_ECC_BINS; ++i)
  {
    float th, e, s, c;
    if (s_work->ecc_n[i] == 0U) { continue; }
    th = ((float)i + 0.5f) * FOC_TWO_PI / (float)PIPE_ECC_BINS;
    e = s_work->ecc_sum[i] / (float)s_work->ecc_n[i] - mean;
    Foc_SinCos(th, &s, &c);
    s_sin1 += e * s;
    s_cos1 += e * c;
    Foc_SinCos(2.0f * th, &s, &c);
    s_sin2 += e * s;
    s_cos2 += e * c;
  }
  s_sin1 *= 2.0f / (float)n;
  s_cos1 *= 2.0f / (float)n;
  s_sin2 *= 2.0f / (float)n;
  s_cos2 *= 2.0f / (float)n;
  if (hypotf(s_sin1, s_cos1) > FOC_ENCODER_HARMONIC_MAX_RAD)
  {
    const float scale = FOC_ENCODER_HARMONIC_MAX_RAD / hypotf(s_sin1, s_cos1);
    s_sin1 *= scale;
    s_cos1 *= scale;
  }
  if (hypotf(s_sin2, s_cos2) > FOC_ENCODER_HARMONIC_MAX_RAD)
  {
    const float scale = FOC_ENCODER_HARMONIC_MAX_RAD / hypotf(s_sin2, s_cos2);
    s_sin2 *= scale;
    s_cos2 *= scale;
  }
  for (i = 0U; i < PIPE_ECC_BINS; ++i)
  {
    float th, e, s, c, model, residual;
    th = ((float)i + 0.5f) * FOC_TWO_PI / (float)PIPE_ECC_BINS;
    e = (s_work->ecc_n[i] == 0U) ? 0.0f : s_work->ecc_sum[i] / (float)s_work->ecc_n[i] - mean;
    Foc_SinCos(th, &s, &c);
    model = s_sin1 * s + s_cos1 * c;
    Foc_SinCos(2.0f * th, &s, &c);
    model += s_sin2 * s + s_cos2 * c;
    residual = Foc_Clamp((e - model) * 1000.0f, -20.0f, 20.0f);
    s_work->ecc[i] = (int16_t)residual;
  }
}

/**
 * @brief 把一次静止锁定折算成电角度零点，并累加到圆平均。
 * @param raw 编码器原码。磁场停在当前开环电角度上。
 * @return 0 表示已记录，YP_CM_ERR_ZERO 表示极数超出表长。
 */
static uint8_t NoteZero(uint16_t raw)
{
  const float mech = (float)raw * FOC_TWO_PI / (float)ENCODER_CPR;
  float s;
  float c;
  float corr;
  float directed;
  float off;
  if (s_zero_n >= CFG_CALI_PP_MAX) { return YP_CM_ERR_ZERO; }
  Foc_SinCos(mech, &s, &c);
  corr = s_sin1 * s + s_cos1 * c;
  Foc_SinCos(2.0f * mech, &s, &c);
  corr += s_sin2 * s + s_cos2 * c;
  directed = Foc_ApplyEncoderDirToMechTheta(mech, s_dir);
  off = Wrap(Servo_GetOpenloopElec() - (float)s_pp * (directed + (float)s_dir * corr));
  Foc_SinCos(off, &s, &c);
  s_zero_sin += s;
  s_zero_cos += c;
  s_zero_n++;
  return 0U;
}

/**
 * @brief 对各极距的静止零点做圆平均。扫掠均值含拖滞，不参与。
 * @return 0 表示 s_offset 已更新，YP_CM_ERR_ZERO 表示样本互相抵消。
 */
static uint8_t FinishZero(void)
{
  float mag;
  if (s_zero_n < s_pp) { return YP_CM_ERR_ZERO; }
  mag = hypotf(s_zero_sin, s_zero_cos);
  if (!(mag >= 0.50f * (float)s_zero_n)) { return YP_CM_ERR_ZERO; }
  s_offset = Wrap(atan2f(s_zero_sin, s_zero_cos));
  return 0U;
}

/**
 * @brief 改对齐。伺服会按新方向换算多圈位置，行程原点跟着换算，保护量保持连续。
 * @return 0 已生效；否则为校准错误码。
 */
static uint8_t SetAlignment(uint8_t pole_pairs, int8_t encoder_dir, float offset, int8_t torque_dir)
{
  ServoAlignment_t alignment;
  Servo_GetAlignment(&alignment);
  const float sign = (float)(alignment.encoder_dir * ((encoder_dir < 0) ? -1 : 1));
  alignment.pole_pairs = pole_pairs;
  alignment.encoder_dir = encoder_dir;
  alignment.electrical_offset_rad = offset;
  alignment.closed_loop_dir = torque_dir;
  if (Servo_ApplyAlignment(&alignment) == 0U) { return YP_CM_ERR_FAULT; }
  s_origin *= sign;
  return 0U;
}

/**
 * @brief 用本次求出的对齐和角度修正替换当前值，转矩方向先取正。
 */
static uint8_t ApplyAlignment(void)
{
  ServoEncoderCorrection_t correction = {
    .sin1_rad = s_sin1,
    .cos1_rad = s_cos1,
    .sin2_rad = s_sin2,
    .cos2_rad = s_cos2,
    .ecc_on = 1U,
  };
  const uint8_t error = SetAlignment(s_pp, s_dir, s_offset, 1);
  if (error != 0U) { return error; }
  memcpy(correction.ecc_mrad, s_work->ecc, sizeof(correction.ecc_mrad));
  return Servo_ApplyEncoderCorrection(&correction) ? 0U : YP_CM_ERR_CORRECTION;
}

/**
 * @brief 记一拍闭环滑行的反电势。电流指令为 0，uq 扣掉电阻压降后只剩 ωe·ψ 和死区压降。
 *        死区压降随转向变号，所以按转向分两组，各组只累计对本组均值的协方差。
 * @param wm 电机轴速度，rad/s。
 */
static void NoteBemf(float wm)
{
  const float we = (float)s_pp * wm;
  const float u = s_vq - (s_rs * s_iq);
  const unsigned k = (we >= 0.0f) ? 0U : 1U;
  float dx;
  if (!isfinite(we) || !isfinite(u)) { return; }
  s_bemf_n[k]++;
  dx = we - s_bemf_mx[k];
  s_bemf_mx[k] += dx / (float)s_bemf_n[k];
  s_bemf_my[k] += (u - s_bemf_my[k]) / (float)s_bemf_n[k];
  s_bemf_sxx[k] += dx * (we - s_bemf_mx[k]);
  s_bemf_sxy[k] += dx * (u - s_bemf_my[k]);
}

/**
 * @brief 两组合并求 uq 对电角速度的斜率，即磁链。
 *        闭环转矩方向为 -1 时 q 轴与转动方向相反，反电势在 uq 上同样反号。
 * @return 0 表示 s_psi、s_kt 已更新，否则为 YP_CM_ERR_DATA。
 */
static uint8_t SolveBemf(void)
{
  const uint32_t n = s_bemf_n[0] + s_bemf_n[1];
  const float sxx = s_bemf_sxx[0] + s_bemf_sxx[1];
  const float span = (float)s_pp * PIPE_BEMF_SPAN;
  float psi;
  if (n < Ms(PIPE_BEMF_MS) || !(sxx >= (float)n * span * span)) { return YP_CM_ERR_DATA; }
  psi = (float)s_torque * (s_bemf_sxy[0] + s_bemf_sxy[1]) / sxx;
  if (!OkNum(psi, PROFILE_PSI_MIN, PROFILE_PSI_MAX)) { return YP_CM_ERR_DATA; }
  s_psi = psi;
  s_kt = 1.5f * (float)s_pp * psi;
  return 0U;
}

/**
 * @brief 力矩保持为 0，等摩擦把轴停住。电流环把电流压在 0，反电势不会把电流积起来。
 * @param speed 电机轴速度，rad/s。
 * @return 1 已连续停稳，2 超过 3 s 仍未停，0 继续等。
 */
static uint8_t WaitStopped(float speed)
{
  if (s_ticks == 1U)
  {
    s_calm = 0U;
    Servo_EnterTorque(0.0f);
  }
  if (fabsf(speed) < 0.60f)
  {
    if (s_calm < 65535U) { s_calm++; }
  }
  else
  {
    s_calm = 0U;
  }
  if (s_calm >= (uint16_t)Ms(50U) && s_ticks >= Ms(40U)) { return 1U; }
  if (s_ticks >= Ms(3000U)) { return 2U; }
  return 0U;
}

static uint8_t DynSpeedReady(void)
{
  return (uint8_t)(s_spd_n >= PIPE_DYN_SPEED_SAMPLES);
}

/** @brief 位置差分速度。首尾时间跨度由采样间隔数和每次采样的 PWM 拍数决定。 */
static float DynSpeed(float theta)
{
  const float span_s = (float)PIPE_DYN_SPAN_TICKS * CFG_PWM_DT_S;
  float oldest;
  float newest;
  if (s_have_i != 0U)
  {
    s_dyn_charge += s_iq * CFG_PWM_DT_S;
    if (s_charge_ticks < PIPE_DYN_SPAN_TICKS) { s_charge_ticks++; }
  }
  else { s_charge_ticks = 0U; }
  if (++s_spd_div >= PIPE_DYN_SPEED_TICKS)
  {
    s_spd_div = 0U;
    s_spd_hist[s_spd_i] = theta;
    s_charge_hist[s_spd_i] = s_dyn_charge;
    s_spd_i = (uint8_t)((s_spd_i + 1U) % PIPE_DYN_SPEED_SAMPLES);
    if (!DynSpeedReady()) { s_spd_n++; }
  }
  if (!DynSpeedReady()) { return 0.0f; }
  oldest = s_spd_hist[s_spd_i];
  newest = s_spd_hist[(s_spd_i + PIPE_DYN_SPEED_SAMPLES - 1U) % PIPE_DYN_SPEED_SAMPLES];
  return (newest - oldest) / span_s;
}

static void DynClearSpeed(void)
{
  s_spd_n = 0U;
  s_spd_i = 0U;
  s_spd_div = 0U;
  s_dyn_charge = 0.0f;
  s_charge_ticks = 0U;
  s_win_points = 0U;
}

/**
 * @brief 静止检查与联合辨识不同时运行，复用同一位置缓冲。不同停靠点不能跨段差分。
 *        自检和零偏连续监视位移，其他阶段须收满差分窗口才开始计停稳时间。
 */
static float SettleSpeed(float motor_rad, float motor_speed)
{
  if (!CFG_TUNE_SETTLE_DIFF) { return motor_speed; }
  if (s_phase <= PH_ALIGN || ((s_phase == PH_ZERO || s_phase == PH_FINE_D) && s_sub == 0U))
  {
    if (s_ticks == 0U && s_phase != PH_OFFSET) { DynClearSpeed(); }
    const float speed = DynSpeed(motor_rad);
    if (s_phase > PH_OFFSET && !DynSpeedReady()) { return INFINITY; }
    return speed;
  }
  return motor_speed;
}

/**
 * @brief 差分速度是过去 9 ms 的平均速度。位移和电流积分取同一时段的梯形平均，
 *        使回归三项的时间中心一致。只在积分窗的端点计算。
 */
static float DynMean(const float *history)
{
  const unsigned newest = (s_spd_i + PIPE_DYN_SPEED_SAMPLES - 1U) % PIPE_DYN_SPEED_SAMPLES;
  const float base = history[s_spd_i];
  float sum = -0.5f * (history[newest] - base);
  for (unsigned k = 0U; k < PIPE_DYN_SPEED_SAMPLES; ++k) { sum += history[k] - base; }
  return base + sum / (float)(PIPE_DYN_SPEED_SAMPLES - 1U);
}

/**
 * @brief 把一个同向窗口收成最小二乘的一行。
 *        ∫iq = (J/Kt)·Δω + (B/Kt)·Δθ + ic·sgn(ω)·Δt。磁链和这些窗口同批采样，求解时再乘 Kt。
 * @param wm         电机轴速度，rad/s。
 * @param along_sign 沿运动方向的 Δω 符号。+1 加速，-1 滑行。
 */
static void NoteDyn(float wm, int8_t along_sign)
{
  const int8_t sign = (wm >= 0.0f) ? 1 : -1;
  /* 缺流样后等满一个差分跨度再开窗，速度仍可用于切换和制动。 */
  if (s_charge_ticks < PIPE_DYN_SPAN_TICKS)
  {
    s_win_points = 0U;
    return;
  }
  /* 只在新的 1 ms 采样点处理。16 个连续端点正好覆盖 15 ms。 */
  if (s_spd_div != 0U) { return; }
  if (sign != s_win_sign) { s_win_points = 0U; }
  if (s_win_points != 0U)
  {
    s_win_points++;
    if (s_win_points <= PIPE_DYN_WIN_MS) { return; }
  }
  const float theta = DynMean(s_spd_hist);
  const float charge = DynMean(s_charge_hist);
  const float along = (wm - s_win_w0) * (float)sign;
  if (s_win_points != 0U && along * (float)along_sign > 0.05f)
  {
    const float dt = (float)Ms(PIPE_DYN_WIN_MS) * CFG_PWM_DT_S;
    /* 原始 Iq 按电角度取向，回归的速度和位移按机械正方向取向。 */
    const float y = (float)s_torque * (charge - s_win_charge0);
    const float x1 = (wm - s_win_w0) / 10.0f;
    const float x2 = (theta - s_win_th0) / 0.20f;
    const float x3 = (float)s_win_sign * dt / 0.020f;
    s_ls_a[0] += x1 * x1;
    s_ls_a[1] += x1 * x2;
    s_ls_a[2] += x1 * x3;
    s_ls_a[3] += x2 * x2;
    s_ls_a[4] += x2 * x3;
    s_ls_a[5] += x3 * x3;
    s_ls_b[0] += x1 * y;
    s_ls_b[1] += x2 * y;
    s_ls_b[2] += x3 * y;
    s_ls_n++;
    if (sign > 0) { s_ls_pos++; }
    else { s_ls_neg++; }
    if (along_sign > 0) { s_ls_accel++; }
  }
  s_win_points = 1U;
  s_win_sign = sign;
  s_win_charge0 = charge;
  s_win_th0 = theta;
  s_win_w0 = wm;
}

/**
 * @brief 解 3×3 正规方程。列已按 10 rad/s、0.2 rad、20 ms 缩放过。
 */
static uint8_t SolveDyn(void)
{
  float m[3][4];
  float beta[3] = {0.0f, 0.0f, 0.0f};
  int col;
  int row;
  int pivot;
  int r;
  if (s_ls_n < PIPE_DYN_NEED || s_ls_pos < 8U || s_ls_neg < 8U ||
      s_ls_accel < PIPE_DYN_ACCEL_N)
  {
    return YP_CM_ERR_DATA;
  }
  m[0][0] = s_ls_a[0]; m[0][1] = s_ls_a[1]; m[0][2] = s_ls_a[2]; m[0][3] = s_ls_b[0];
  m[1][0] = s_ls_a[1]; m[1][1] = s_ls_a[3]; m[1][2] = s_ls_a[4]; m[1][3] = s_ls_b[1];
  m[2][0] = s_ls_a[2]; m[2][1] = s_ls_a[4]; m[2][2] = s_ls_a[5]; m[2][3] = s_ls_b[2];
  for (col = 0; col < 3; ++col)
  {
    pivot = col;
    for (row = col + 1; row < 3; ++row)
    {
      if (fabsf(m[row][col]) > fabsf(m[pivot][col])) { pivot = row; }
    }
    if (!(fabsf(m[pivot][col]) > 1.0e-12f)) { return YP_CM_ERR_DATA; }
    if (pivot != col)
    {
      for (r = col; r < 4; ++r)
      {
        const float tmp = m[col][r];
        m[col][r] = m[pivot][r];
        m[pivot][r] = tmp;
      }
    }
    for (row = col + 1; row < 3; ++row)
    {
      const float factor = m[row][col] / m[col][col];
      for (r = col; r < 4; ++r) { m[row][r] -= factor * m[col][r]; }
    }
  }
  for (row = 2; row >= 0; --row)
  {
    float acc = m[row][3];
    for (col = row + 1; col < 3; ++col) { acc -= m[row][col] * beta[col]; }
    if (!(fabsf(m[row][row]) > 1.0e-12f)) { return YP_CM_ERR_DATA; }
    beta[row] = acc / m[row][row];
  }
  s_j = s_kt * beta[0] / 10.0f;
  s_b = s_kt * beta[1] / 0.20f;
  s_coulomb_a = beta[2] / 0.020f;
  if (s_b < 0.0f) { s_b = 0.0f; }
  if (s_coulomb_a < 0.0f) { s_coulomb_a = 0.0f; }
  /** 超出档案上限的辨识结果说明负载或接线异常，拒收而不是截断。 */
  if (!OkNum(s_j, PROFILE_J_MIN, PROFILE_J_MAX) || !OkNum(s_b, 0.0f, PROFILE_B_MAX) ||
      !OkNum(s_coulomb_a, 0.0f, CFG_FRICTION_MAX_A))
  {
    return YP_CM_ERR_DATA;
  }
  s_viscous_a = (s_kt > 1.0e-6f) ? s_b / s_kt : 0.0f;
  return 0U;
}

static void BeginDyn(void)
{
  memset(s_ls_a, 0, sizeof(s_ls_a));
  memset(s_ls_b, 0, sizeof(s_ls_b));
  memset(s_bemf_n, 0, sizeof(s_bemf_n));
  memset(s_bemf_mx, 0, sizeof(s_bemf_mx));
  memset(s_bemf_my, 0, sizeof(s_bemf_my));
  memset(s_bemf_sxx, 0, sizeof(s_bemf_sxx));
  memset(s_bemf_sxy, 0, sizeof(s_bemf_sxy));
  s_ls_n = 0U;
  s_ls_pos = 0U;
  s_ls_neg = 0U;
  s_ls_accel = 0U;
  s_ls_mark = 0U;
  s_dyn_i = PIPE_DYN_I_MIN;
  s_dyn_ipeak = PIPE_DYN_I_MIN;
  s_dyn_along_prev = 0.0f;
  s_win_points = 0U;
  s_half_mark = 0U;
  s_iq_sign = 1;
  s_dyn_phase = 0U;
  s_dyn_round = 0U;
  s_dyn_brake = 0U;
  s_dyn_w0 = 0.0f;
  s_dyn_ticks = 0U;
  DynClearSpeed();
}

/**
 * @brief 切到断流滑行，丢掉切换后的速度滞后。
 * @param wm 进入滑行时的电机轴速度，rad/s。
 */
static void DynEnterCoast(float wm)
{
  s_dyn_phase = 1U;
  s_dyn_brake = 0U;
  s_dyn_w0 = wm;
  s_ticks = 0U;
  s_win_points = 0U;
  Servo_EnterTorque(0.0f);
}

/**
 * @brief 制动到停稳。这一段不收窗口。
 */
static void DynEnterStop(void)
{
  s_dyn_phase = 2U;
  s_dyn_brake = 0U;
  s_ticks = 0U;
  s_win_points = 0U;
  s_calm = 0U;
  Servo_EnterTorque(0.0f);
}

/**
 * @brief 加速电流上限，A。不超过试验电流，也不超过这台电机的加速上限。
 */
static float DynCeiling(void)
{
  return fminf(CFG_TUNE_DYN_I_A, CFG_TUNE_PIPE_I_A);
}

/**
 * @brief 按本段已经用过的最大加速电流给出反向电流，A。不小于起步值，不超过 cap。
 * @param cap 这种反向电流原来的固定值，A。
 */
static float DynOppose(float cap)
{
  float amps = s_dyn_ipeak;
  if (amps < PIPE_DYN_I_MIN) { amps = PIPE_DYN_I_MIN; }
  if (amps > cap) { amps = cap; }
  return amps;
}

/**
 * @brief 速度估计每来一个新点，把加速电流收到目标爬升率附近。
 *        还没转起来就往上加；已经比目标快就按比例收，单毫秒最多收到 0.85 倍。
 * @param along 沿本次转矩方向的电机轴速度，rad/s。
 */
static void DynAdapt(float along)
{
  const float ceiling = DynCeiling();
  const float t = fmaxf((float)s_ticks * CFG_PWM_DT_S, 1.0e-3f);
  if (along < PIPE_DYN_W_FLOOR)
  {
    s_dyn_i = fminf(ceiling, s_dyn_i + CFG_TUNE_DYN_RAMP_A_PER_MS);
  }
  else
  {
    const float alpha = along / t;
    const float alpha_target = PIPE_DYN_W_HI / PIPE_DYN_RISE_S;
    if (alpha > alpha_target)
    {
      float scale = alpha_target / alpha;
      if (scale < 0.85f) { scale = 0.85f; }
      s_dyn_i *= scale;
    }
    else if (along < 0.85f * PIPE_DYN_W_HI)
    {
      s_dyn_i = fminf(ceiling, s_dyn_i + CFG_TUNE_DYN_RAMP_A_PER_MS);
    }
  }
  if (s_dyn_i < PIPE_DYN_I_MIN) { s_dyn_i = PIPE_DYN_I_MIN; }
  if (s_dyn_i > ceiling) { s_dyn_i = ceiling; }
  if (s_dyn_i > s_dyn_ipeak) { s_dyn_ipeak = s_dyn_i; }
}

/**
 * @brief 同一方向先加速再滑行，停稳后换向。
 * @param wm    电机轴速度，rad/s。
 * @return 1 可以求解，2 超时且样本不够，0 继续。
 */
static uint8_t DynExcite(float wm)
{
  const float along = wm * (float)s_iq_sign;
  const uint8_t speed_ready = DynSpeedReady();
  s_dyn_ticks++;
  if (s_dyn_phase == 0U && s_ticks == 1U)
  {
    s_win_points = 0U;
    s_ls_mark = s_ls_n;
    s_dyn_along_prev = 0.0f;
    if (s_dyn_i < PIPE_DYN_I_MIN) { s_dyn_i = PIPE_DYN_I_MIN; }
  }
  if (s_dyn_phase == 0U)
  {
    /* 切换点可能正好是首个窗口的末点，先收样再判断是否需要卸力。 */
    if (speed_ready && along >= PIPE_DYN_W_FLOOR) { NoteDyn(wm, 1); }
    else { s_win_points = 0U; }
    if (speed_ready && along >= PIPE_DYN_W_HI && s_ls_n == s_ls_mark)
    {
      if (s_dyn_along_prev < PIPE_DYN_W_HI)
      {
        s_dyn_i = fmaxf(PIPE_DYN_I_MIN, 0.5f * s_dyn_i);
      }
      s_win_points = 0U;
      Servo_EnterTorque(0.0f);
    }
    else if (s_spd_div == 0U && speed_ready)
    {
      DynAdapt(along);
      Servo_EnterTorque((float)s_iq_sign * s_dyn_i);
    }
    else if (s_ticks == 1U)
    {
      Servo_EnterTorque((float)s_iq_sign * s_dyn_i);
    }
    s_dyn_along_prev = along;
    if (speed_ready && along >= PIPE_DYN_W_HI && s_ls_n > s_ls_mark)
    {
      DynEnterCoast(wm);
    }
    else if (s_ticks >= Ms(600U))
    {
      DynEnterCoast(wm);
    }
  }
  else if (s_dyn_phase == 1U)
  {
    uint32_t blank = Ms(10U);
    if (s_ticks == 1U)
    {
      s_win_points = 0U;
      Servo_EnterTorque(0.0f);
    }
    if (speed_ready && along <= 0.0f)
    {
      DynEnterStop();
    }
    else
    {
      if (s_dyn_brake == 0U && s_ticks >= Ms(200U) && speed_ready &&
          (fabsf(s_dyn_w0) - fabsf(wm)) < 8.0f && fabsf(wm) > 15.0f)
      {
        s_dyn_brake = 1U;
        s_half_mark = s_ticks;
        s_win_points = 0U;
        Servo_EnterTorque(-(float)s_iq_sign * DynOppose(PIPE_DYN_COAST_I));
      }
      if (s_dyn_brake != 0U) { blank = s_half_mark + Ms(10U); }
      if (s_ticks > blank && speed_ready && along >= PIPE_DYN_W_LO)
      {
        NoteDyn(wm, -1);
      }
      else { s_win_points = 0U; }
      if ((speed_ready && fabsf(wm) < PIPE_DYN_W_LO) || s_ticks >= Ms(500U))
      {
        DynEnterStop();
      }
    }
  }
  else
  {
    if (s_ticks == 1U)
    {
      s_calm = 0U;
      s_win_points = 0U;
    }
    if (speed_ready)
    {
      /**
       * @brief 只在原方向、速度还高时制动一次。松手后再加力会围着零速来回抖。
       */
      if (s_dyn_brake == 0U && fabsf(wm) >= 2.0f && along > 0.0f)
      {
        s_calm = 0U;
        Servo_EnterTorque(-(float)s_iq_sign * DynOppose(PIPE_DYN_STOP_I));
      }
      else
      {
        s_dyn_brake = 1U;
        Servo_EnterTorque(0.0f);
        if (fabsf(wm) < 0.50f)
        {
          if (s_calm < 65535U) { s_calm++; }
        }
        else
        {
          s_calm = 0U;
        }
      }
      if (s_calm >= (uint16_t)Ms(50U) || s_ticks >= Ms(400U))
      {
        s_dyn_round++;
        if (s_dyn_round >= CFG_TUNE_DYN_ROUNDS * 2U)
        {
          Servo_EnterTorque(0.0f);
          return 1U;
        }
        s_iq_sign = (int8_t)-s_iq_sign;
        s_dyn_phase = 0U;
        s_dyn_brake = 0U;
        s_ticks = 0U;
        s_win_points = 0U;
      }
    }
  }
  if (s_dyn_ticks >= Ms(8000U))
  {
    Servo_EnterTorque(0.0f);
    return (s_ls_n >= PIPE_DYN_NEED && s_ls_pos >= 8U && s_ls_neg >= 8U &&
            s_ls_accel >= PIPE_DYN_ACCEL_N) ? 1U : 2U;
  }
  return 0U;
}

/**
 * @brief 齿槽表下标，允许负数，结果落在 0 .. PROFILE_COG_POINTS-1。
 */
static unsigned CogMod(int index)
{
  int wrapped = index % (int)PROFILE_COG_POINTS;
  if (wrapped < 0) { wrapped += (int)PROFILE_COG_POINTS; }
  return (unsigned)wrapped;
}

/**
 * @brief 关掉齿槽前馈。时间或覆盖率不合格时不保留粘滑打出来的表。
 */
static void CogReject(void)
{
  memset(s_work->cog_ma, 0, sizeof(s_work->cog_ma));
  s_have_cog = 0U;
  Servo_EnterTorque(0.0f);
  Enter(PH_END, 8U);
}

static void FinishCog(void)
{
  unsigned covered = 0U;
  unsigned i;
  float mean = 0.0f;
  float min_a = 1.0f;
  float max_a = -1.0f;
  for (i = 0U; i < PROFILE_COG_POINTS; ++i)
  {
    float amps = 0.0f;
    if (s_work->cog_n[i] != 0U) { amps = s_work->cog_sum[i] / (float)s_work->cog_n[i]; }
    amps = Foc_Clamp(amps, -0.4f, 0.4f);
    if (s_sub == 0U) { s_work->cog_hold[i] = (s_work->cog_n[i] != 0U) ? amps : NAN; }
    else if (s_work->cog_n[i] != 0U && isfinite(s_work->cog_hold[i]))
    {
      /**
       * @brief 同角度正反电流平均。恒定库仑和粘性在两向里反号，相加后抵消。
       */
      s_work->cog_hold[i] = 0.5f * (s_work->cog_hold[i] + amps);
      covered++;
    }
    else { s_work->cog_hold[i] = NAN; }
    s_work->cog_n[i] = 0U;
    s_work->cog_sum[i] = 0.0f;
  }
  if (s_sub == 0U) { return; }
  if (covered * 100U < 95U * PROFILE_COG_POINTS)
  {
    memset(s_work->cog_ma, 0, sizeof(s_work->cog_ma));
    s_have_cog = 0U;
    return;
  }
  for (i = 0U; i < PROFILE_COG_POINTS; ++i)
  {
    int past;
    int next;
    float left;
    float right;
    if (isfinite(s_work->cog_hold[i]))
    {
      s_work->cog_sum[i] = s_work->cog_hold[i];
      continue;
    }
    past = 1;
    while (past < (int)PROFILE_COG_POINTS && !isfinite(s_work->cog_hold[CogMod((int)i - past)])) { past++; }
    next = 1;
    while (next < (int)PROFILE_COG_POINTS && !isfinite(s_work->cog_hold[CogMod((int)i + next)])) { next++; }
    if (past >= (int)PROFILE_COG_POINTS || next >= (int)PROFILE_COG_POINTS)
    {
      memset(s_work->cog_ma, 0, sizeof(s_work->cog_ma));
      s_have_cog = 0U;
      return;
    }
    left = s_work->cog_hold[CogMod((int)i - past)];
    right = s_work->cog_hold[CogMod((int)i + next)];
    s_work->cog_sum[i] = left + (right - left) * ((float)past / (float)(past + next));
  }
  for (i = 0U; i < PROFILE_COG_POINTS; ++i) { mean += s_work->cog_sum[i]; }
  mean /= (float)PROFILE_COG_POINTS;
  for (i = 0U; i < PROFILE_COG_POINTS; ++i) { s_work->cog_sum[i] -= mean; }
  /**
   * @brief 五点对称卷积，圆周上没有相位滞后。权重 1、2、3、2、1。
   */
  for (i = 0U; i < PROFILE_COG_POINTS; ++i)
  {
    const float smoothed = (s_work->cog_sum[CogMod((int)i - 2)]
                            + 2.0f * s_work->cog_sum[CogMod((int)i - 1)]
                            + 3.0f * s_work->cog_sum[i]
                            + 2.0f * s_work->cog_sum[CogMod((int)i + 1)]
                            + s_work->cog_sum[CogMod((int)i + 2)]) / 9.0f;
    s_work->cog_ma[i] = (int16_t)Foc_Clamp(smoothed * 1000.0f, -PROFILE_COG_MAX_MA, PROFILE_COG_MAX_MA);
    if (smoothed < min_a) { min_a = smoothed; }
    if (smoothed > max_a) { max_a = smoothed; }
  }
  s_have_cog = (uint8_t)((max_a - min_a) > 0.015f);
  if (s_have_cog == 0U) { memset(s_work->cog_ma, 0, sizeof(s_work->cog_ma)); }
}

/**
 * @brief 校验档案之外的结果。档案字段由提交前的 Profile_Validate 统一校验。
 */
static uint8_t FinishAll(void)
{
  return OkNum(s_kp_d, PROFILE_CUR_KP_MIN, CFG_CUR_KP_MAX) ? 0U : YP_CM_ERR_DATA;
}

/**
 * @brief 中断里登记求解任务。调用前已经给出这段等待期间的保持输出。
 */
static void Request(uint8_t job)
{
  s_job_solved = 0U;
  atomic_signal_fence(memory_order_release);
  s_job = job;
}

void Pipeline_BindWork(PipelineScratch *scratch)
{
  s_work = scratch;
}

void Pipeline_Init(void)
{
  memset(&s_loaded, 0, sizeof(s_loaded));
  s_started = 0U;
  s_finished = 0U;
}

uint8_t Pipeline_Prepare(uint16_t outer_deci_hz)
{
  float temp = 0.0f;
  const float nominal = CFG_VBUS_NOMINAL_V;
  s_started = 0U;
  s_job = JOB_NONE;
  s_job_solved = 0U;
  s_off_n = 0U;
  s_mean_a = s_mean_b = s_m2_a = s_m2_b = 0.0f;
  s_have_origin = 0U;
  s_have_i = 0U;
  s_finished = 0U;
  s_have_cog = 0U;
  s_outer_deci_hz = outer_deci_hz;
  s_outer_hz = 0.0f;
  s_notch_hz = 0.0f;
  s_notch_depth = 0.0f;
  Servo_SetNotch(0.0f, 0.0f, 0.0f);
  s_l_n = 0U;
  s_l_sum = 0.0f;
  s_rs = 0.0f;
  s_ld = 0.0f;
  s_lq = 0.0f;
  s_raw_acc = 0;
  s_prev_raw = 0U;
  s_square = 0;
  ClrAvg();
  memset(s_work->ecc, 0, sizeof(s_work->ecc));
  memset(s_work->cog_ma, 0, sizeof(s_work->cog_ma));
  const float lo = fmaxf(CFG_VBUS_GAIN_MIN_V, 0.75f * nominal);
  const float hi = fminf(CFG_VBUS_OV_V, 1.25f * nominal);
  s_vbus = Adc_GetVbusVolts();
  if (!OkNum(s_vbus, lo, hi)) { return YP_CM_ERR_SUPPLY; }
  /**
   * @brief 温度门限沿用上电探测。没焊 NTC 时不采样、不告警，辨识同样放行。
   *        探测到传感器后，读数无效或达到告警温度才停试验。
   */
  if (Adc_TempSensorPresent() != 0U)
  {
    if ((Servo_GetTemperature(&temp) == 0U) || !(temp < CFG_TEMP_WARN_C))
    {
      return YP_CM_ERR_TEMPERATURE;
    }
    s_temp = temp;
  }
  else
  {
    s_temp = 0.0f;
  }
  s_v_hi = Foc_Clamp(CFG_TUNE_RS_A * CFG_MOTOR_R_OHM, 0.08f, 0.15f * s_vbus);
  s_v_lo = 0.5f * s_v_hi;
  s_ilock = Foc_Clamp(0.25f * CFG_MOTOR_RATED_A, 0.25f, 2.0f);
  s_we = (float)CFG_POLE_PAIRS * FOC_TWO_PI / PIPE_REV_S;
  return 0U;
}

uint8_t Pipeline_Start(void)
{
  if (Servo_EnableCalibrationOutputs() == 0U) { return YP_CM_ERR_FAULT; }
  Servo_SetLowSideZero();
  s_started = 1U;
  s_finished = 0U;
  Enter(PH_SETTLE, 1U);
  return 0U;
}

YFOC_CCM void Pipeline_OnCurrent(float elec_rad, float ia_a, float ib_a)
{
  const Foc_Dq_t dq = Foc_Park(Foc_Clarke(ia_a, ib_a), elec_rad);
  uint16_t raw_a = 0U;
  uint16_t raw_b = 0U;
  s_id = dq.d;
  s_iq = dq.q;
  s_have_i = 1U;
  Servo_GetPhaseVoltage(&s_vd, &s_vq);
  if (s_phase != PH_OFFSET) { return; }
  Adc_GetLastPhaseRaw(&raw_a, &raw_b);
  if (raw_a < CFG_ADC_I_OFFSET_MIN || raw_a > CFG_ADC_I_OFFSET_MAX ||
      raw_b < CFG_ADC_I_OFFSET_MIN || raw_b > CFG_ADC_I_OFFSET_MAX) { return; }
  s_off_n++;
  {
    const float da = (float)raw_a - s_mean_a;
    const float db = (float)raw_b - s_mean_b;
    s_mean_a += da / (float)s_off_n;
    s_mean_b += db / (float)s_off_n;
    s_m2_a += da * ((float)raw_a - s_mean_a);
    s_m2_b += db * ((float)raw_b - s_mean_b);
  }
}

uint8_t Pipeline_UiStep(void)
{
  return s_ui;
}

void Pipeline_MeasuredRl(float *rs_ohm, float *ld_h)
{
  if (rs_ohm != 0) { *rs_ohm = s_rs; }
  if (ld_h != 0) { *ld_h = s_ld; }
}

static uint8_t OffsetDone(void)
{
  if (s_off_n < PIPE_OFFSET_N) { return YP_CM_ERR_DATA; }
  s_std_a = sqrtf(s_m2_a / (float)s_off_n);
  s_std_b = sqrtf(s_m2_b / (float)s_off_n);
  if (!(s_std_a <= PIPE_STD_MAX) || !(s_std_b <= PIPE_STD_MAX)) { return YP_CM_ERR_NOISE; }
  Adc_SetCurrentOffset(s_mean_a, s_mean_b);
  return 0U;
}

/**
 * @brief 用刚配好的速度环走齿槽扫掠。指令是输出轴 rad/s。
 */
static void ArmCog(void)
{
  const float motor = (s_sub == 0U) ? PIPE_COG_W : -PIPE_COG_W;
  Servo_EnterVelocity(motor * CFG_GEAR_RATIO_INV, s_vel_kp, s_vel_ki);
}

uint8_t Pipeline_OnPwm(uint16_t raw, float motor_rad, float motor_speed)
{
  uint8_t error = 0U;
  if (s_started == 0U) { return YP_CM_ERR_FAULT; }
  s_last_raw = raw;
  if (s_have_origin == 0U)
  {
    s_origin = motor_rad;
    s_have_origin = 1U;
  }
  const float settle_speed = SettleSpeed(motor_rad, motor_speed);
  if (s_phase <= PH_OFFSET)
  {
    if (fabsf(motor_rad - s_origin) > 0.05f || fabsf(settle_speed) > 0.8f) { return YP_CM_ERR_TRAVEL; }
  }
  else
  {
    error = GuardMotion(motor_rad, motor_speed);
    if (error != 0U) { return error; }
#ifdef CFG_TUNE_RS_LIMIT_A
    if (s_phase >= PH_ALIGN && s_phase <= PH_RES_HI && s_have_i &&
        s_id * s_id + s_iq * s_iq > CFG_TUNE_RS_LIMIT_A * CFG_TUNE_RS_LIMIT_A)
    { return YP_CM_ERR_CURRENT_LIMIT; }
#endif
  }
  if (s_job != JOB_NONE)
  {
    s_have_i = 0U;
    return 0U;
  }
  s_ticks++;

  switch (s_phase)
  {
    case PH_SETTLE:
      if (s_ticks >= Ms(40U)) { Enter(PH_OFFSET, 1U); }
      break;
    case PH_OFFSET:
      if (s_ticks >= Ms(80U))
      {
        error = OffsetDone();
        if (error != 0U) { return error; }
        ApplyVoltage(s_v_hi);
        Enter(PH_ALIGN, 2U);
      }
      break;
    case PH_ALIGN:
      /** @note 转子若停在反向平衡点附近，起步力矩近 0，要等它真正停稳再测电阻。 */
      if (s_ticks == 1U) { s_calm = 0U; }
      if (fabsf(settle_speed) <= 0.8f) { if (s_calm < 65535U) { s_calm++; } }
      else { s_calm = 0U; }
      if (s_ticks >= Ms(150U) && s_calm >= (uint16_t)Ms(50U))
      {
        ApplyVoltage(s_v_lo);
        Enter(PH_RES_LO, 2U);
      }
      else if (s_ticks >= Ms(1000U)) { return YP_CM_ERR_DATA; }
      break;
    case PH_RES_LO:
      if (s_ticks > Ms(50U)) { NoteCurrent(); }
      if (s_ticks >= Ms(100U))
      {
        if (s_avg_n < 100U) { return YP_CM_ERR_DATA; }
        s_i_lo = s_sum_i / (float)s_avg_n;
        ApplyVoltage(s_v_hi);
        Enter(PH_RES_HI, 2U);
      }
      break;
    case PH_RES_HI:
      if (s_ticks > Ms(50U)) { NoteCurrent(); }
      if (s_ticks >= Ms(100U))
      {
        error = FinishRs();
        if (error != 0U) { return error; }
        ArmSquare();
        Enter(PH_LD, 2U);
      }
      break;
    case PH_LD:
      ApplySquare(InductanceVolts(), 0.0f);
      NoteL(0U);
      if (s_ticks >= Ms(80U))
      {
        error = FinishL(&s_ld);
        if (error != 0U) { return error; }
        s_lq = s_ld;
        Enter(PH_PI, 3U);
      }
      break;
    case PH_PI:
      if (s_ticks == 1U)
      {
        /** @brief 方波到这里结束。继续保持最后一拍电压会让低电阻电机的电流爬过试验限流。 */
        ApplyVoltage(0.0f);
        DesignCurrent();
      }
      if (s_ticks >= Ms(30U))
      {
        error = SetAlignment((uint8_t)CFG_POLE_PAIRS, 1, 0.0f, 1);
        if (error != 0U) { return error; }
        Servo_SetForcedCurrent(0.0f, 0.0f, 0.0f, 0.0f);
        Enter(PH_LOCK, 4U);
      }
      break;
    case PH_LOCK:
      if (s_ticks <= Ms(80U))
      {
        Servo_SetForcedCurrent(s_ilock * ((float)s_ticks / (float)Ms(80U)), 0.0f, 0.0f, 0.0f);
      }
      if (s_ticks >= Ms(400U))
      {
        s_prev_raw = raw;
        s_raw_acc = 0;
        Servo_SetForcedCurrent(s_ilock, 0.0f, Servo_GetOpenloopElec(), s_we);
        Enter(PH_SPIN, 4U);
      }
      break;
    case PH_SPIN:
      AddRaw(raw);
      if (s_ticks >= (uint32_t)(PIPE_REV_S * (float)CFG_PWM_HZ))
      {
        error = FinishSpin();
        if (error != 0U) { return error; }
        memset(s_work->ecc_sum, 0, sizeof(s_work->ecc_sum));
        memset(s_work->ecc_n, 0, sizeof(s_work->ecc_n));
        s_prev_raw = raw;
        s_raw_acc = 0;
        Servo_SetForcedCurrent(s_ilock, 0.0f, Servo_GetOpenloopElec(), s_we);
        Enter(PH_ECC, 4U);
      }
      break;
    case PH_ECC:
      AddRaw(raw);
      if (s_ticks > Ms(30U))
      {
        const float meas = (float)s_raw_acc * FOC_TWO_PI / (float)ENCODER_CPR * (float)s_dir;
        const float ideal = (s_we / (float)s_pp) * ((float)s_ticks * CFG_PWM_DT_S);
        const float err = Foc_WrapAngleToPi(meas - ideal) * (float)s_dir;
        const unsigned bin = ((uint32_t)raw * PIPE_ECC_BINS) / ENCODER_CPR;
        s_work->ecc_sum[bin] += err;
        if (s_work->ecc_n[bin] < 65535U) { s_work->ecc_n[bin]++; }
      }
      if (s_ticks >= (uint32_t)(2.0f * PIPE_REV_S * (float)CFG_PWM_HZ))
      {
        unsigned covered = 0U;
        for (unsigned i = 0U; i < PIPE_ECC_BINS; ++i) { covered += (s_work->ecc_n[i] != 0U); }
        if (covered < 24U) { return YP_CM_ERR_ECC; }
        Servo_SetForcedCurrent(s_ilock, 0.0f, Servo_GetOpenloopElec(), 0.0f);
        Request(JOB_ECC);
      }
      break;
    case PH_ZERO:
      if (s_sub == 1U)
      {
        if (s_zero_gone < s_zero_need)
        {
          Servo_SetOpenloopRate(s_we);
          s_zero_gone++;
        }
        else
        {
          Servo_SetOpenloopRate(0.0f);
          s_zero_calm = 0U;
          s_ticks = 0U;
          s_sub = 0U;
        }
        break;
      }
      if (fabsf(settle_speed) < 0.25f) { s_zero_calm++; }
      else { s_zero_calm = 0U; }
      if (s_zero_calm < Ms(50U) && s_ticks < Ms(1200U)) { break; }
      if (s_zero_calm < Ms(50U)) { return YP_CM_ERR_ZERO; }
      error = NoteZero(raw);
      if (error != 0U) { return error; }
      if (s_zero_n >= s_pp)
      {
        error = FinishZero();
        if (error != 0U) { return error; }
        error = ApplyAlignment();
        if (error != 0U) { return error; }
        Servo_EnterTorque(0.0f);
        s_tdir_from = motor_rad;
        Enter(PH_TDIR, 4U);
        break;
      }
      s_zero_need = (uint32_t)(FOC_TWO_PI / (s_we * CFG_PWM_DT_S) + 0.5f);
      if (s_zero_need < 1U || s_zero_need > 200000U) { return YP_CM_ERR_ZERO; }
      s_zero_gone = 0U;
      s_sub = 1U;
      break;
    case PH_TDIR:
    {
      /** @note 判定位移取半个电周期。齿槽周期不超过半个电周期，松开锁定时的齿槽回弹到不了这么远。 */
      const float moved = motor_rad - s_tdir_from;
      if (fabsf(moved) < FOC_PI / (float)s_pp)
      {
        if (s_ticks >= Ms(PIPE_TDIR_TIMEOUT_MS)) { return YP_CM_ERR_TDIR; }
        Servo_SetDirectIq(s_ilock * fminf(1.0f, (float)s_ticks / (float)Ms(PIPE_TDIR_RAMP_MS)));
      }
      else
      {
        s_torque = (moved > 0.0f) ? 1 : -1;
        /** @note 闭环转矩方向只能在不按编码器角换相时改，先转成零电流强制角。 */
        Servo_SetForcedCurrent(0.0f, 0.0f, Foc_EncoderGetElectrical(Servo_GetEncoder()), 0.0f);
        error = SetAlignment(s_pp, s_dir, s_offset, s_torque);
        if (error != 0U) { return error; }
        Enter(PH_FINE_D, 5U);
      }
      break;
    }
    case PH_FINE_D:
      if (s_sub == 0U)
      {
        const uint8_t stopped = WaitStopped(settle_speed);
        if (stopped == 2U) { return YP_CM_ERR_DATA; }
        if (stopped == 1U)
        {
          ArmSquare();
          s_sub = 1U;
          s_ticks = 0U;
        }
        break;
      }
      ApplySquareAligned(InductanceVolts(), 0.0f);
      NoteL(0U);
      if (s_ticks >= Ms(80U))
      {
        error = FinishL(&s_ld);
        if (error != 0U) { return error; }
        ArmSquare();
        Enter(PH_FINE_Q, 5U);
      }
      break;
    case PH_FINE_Q:
      ApplySquareAligned(InductanceVolts(), 1.0f);
      NoteL(1U);
      if (s_ticks >= Ms(80U))
      {
        error = FinishL(&s_lq);
        if (error != 0U) { return error; }
        DesignCurrent();
        Enter(PH_DYN, 6U);
      }
      break;
    case PH_DYN:
      if (s_sub == 0U)
      {
        const float wm = DynSpeed(motor_rad);
        if (s_ticks == 1U)
        {
          DynClearSpeed();
          s_calm = 0U;
          Servo_EnterTorque(0.0f);
        }
        if (DynSpeedReady())
        {
          if (fabsf(wm) < 0.6f) { s_calm++; }
          else { s_calm = 0U; }
        }
        if ((s_calm >= (uint16_t)Ms(20U) && s_ticks >= Ms(40U)) || s_ticks >= Ms(500U))
        {
          s_sub = 1U;
          s_ticks = 0U;
          BeginDyn();
        }
        break;
      }
      {
        const float wm = DynSpeed(motor_rad);
        uint8_t done;
        if (s_dyn_phase == 1U && s_dyn_brake == 0U && s_ticks > Ms(PIPE_BEMF_BLANK_MS) &&
            s_have_i != 0U && fabsf(motor_speed) >= PIPE_DYN_W_LO)
        {
          NoteBemf(motor_speed);
        }
        done = DynExcite(wm);
        if (done == 2U) { return YP_CM_ERR_DATA; }
        if (done == 1U)
        {
          Servo_EnterTorque(0.0f);
          Request(JOB_DYN);
        }
      }
      break;
    case PH_COG:
    {
      const float travel = (s_ticks == 1U) ? 0.0f : fabsf(motor_rad - s_win_th0);
      const uint32_t limit = (uint32_t)(PIPE_COG_LATE * PIPE_COG_TURN / PIPE_COG_W * (float)CFG_PWM_HZ);
      if (s_ticks == 1U)
      {
        s_win_th0 = motor_rad;
        ArmCog();
      }
      /**
       * @brief 分格用编码器原始计数，和运行时 Commission_Cogging 的查表角相同。
       *        偏心补偿后的机械角只用来判断转过了多少。
       */
      if (s_ticks > 1U && travel >= PIPE_COG_SKIP && travel < PIPE_COG_TURN && s_have_i != 0U)
      {
        const unsigned bin = ((uint32_t)raw * PROFILE_COG_POINTS) / ENCODER_CPR;
        s_work->cog_sum[bin] += s_iq;
        if (s_work->cog_n[bin] < 65535U) { s_work->cog_n[bin]++; }
      }
      if (s_ticks > 1U && travel >= PIPE_COG_TURN)
      {
        Servo_EnterTorque(0.0f);
        Request(JOB_COG);
      }
      else if (s_ticks >= limit)
      {
        CogReject();
      }
      break;
    }
    case PH_END:
      Request(JOB_FINISH);
      break;
    default:
      return YP_CM_ERR_FAULT;
  }
  s_have_i = 0U;
  return 0U;
}

uint8_t Pipeline_Solve(void)
{
  const uint8_t job = s_job;
  atomic_signal_fence(memory_order_acquire);
  if (job == JOB_NONE || s_job_solved != 0U) { return 0U; }
  s_job_code = 0U;
  switch (job)
  {
    case JOB_ECC:
      FitEcc();
      break;
    case JOB_DYN:
      s_job_code = SolveBemf();
      if (s_job_code == 0U) { s_job_code = SolveDyn(); }
      if (s_job_code != 0U) { break; }
      s_notch_hz = 0.0f;
      s_notch_depth = 0.0f;
      DesignSpeed();
      memset(s_work->cog_sum, 0, sizeof(s_work->cog_sum));
      memset(s_work->cog_n, 0, sizeof(s_work->cog_n));
      break;
    case JOB_COG:
      FinishCog();
      break;
    default:
      s_job_code = FinishAll();
      break;
  }
  atomic_signal_fence(memory_order_release);
  s_job_solved = 1U;
  return 1U;
}

uint8_t Pipeline_Commit(void)
{
  const uint8_t job = s_job;
  if (job == JOB_NONE || s_job_solved == 0U) { return 0U; }
  s_job = JOB_NONE;
  s_job_solved = 0U;
  if (s_job_code != 0U) { return s_job_code; }
  switch (job)
  {
    case JOB_ECC:
      s_zero_sin = 0.0f;
      s_zero_cos = 0.0f;
      s_zero_n = 0U;
      s_zero_calm = 0U;
      Enter(PH_ZERO, 4U);
      break;
    case JOB_DYN:
      Enter(PH_COG, 7U);
      break;
    case JOB_COG:
      if (s_sub == 0U)
      {
        s_sub = 1U;
        s_ticks = 0U;
      }
      else { Enter(PH_END, 8U); }
      break;
    default:
      s_finished = 1U;
      s_ui = 8U;
      return PIPE_DONE;
  }
  return 0U;
}

void Pipeline_WriteStage(uint32_t *words)
{
  unsigned i;
  const int coulomb_ma = (int)(s_coulomb_a * 1000.0f + 0.5f);
  if (words == 0 || s_finished == 0U) { return; }
  memset(words, 0, PROFILE_WORDS * sizeof(uint32_t));
  words[PROFILE_W_FLAGS] = PROFILE_HAS_RL | PROFILE_HAS_CURRENT | PROFILE_HAS_PID | PROFILE_HAS_ENC;
  words[PROFILE_W_RS] = Profile_Word(s_rs);
  words[PROFILE_W_LD] = Profile_Word(s_ld);
  words[PROFILE_W_LQ] = Profile_Word(s_lq);
  words[PROFILE_W_CUR_KP] = Profile_Word(s_kp);
  words[PROFILE_W_CUR_KI] = Profile_Word(s_ki);
  words[PROFILE_W_ENC] = (uint32_t)s_pp | ((uint32_t)(uint8_t)s_dir << 8) |
                 ((uint32_t)(uint8_t)s_torque << 16);
  words[PROFILE_W_OFFSET] = Profile_Word(s_offset);
  words[PROFILE_W_VEL_KP] = Profile_Word(s_vel_kp);
  words[PROFILE_W_VEL_KI] = Profile_Word(s_vel_ki);
  words[PROFILE_W_POS_KP] = Profile_Word(s_pos_kp);
  words[PROFILE_W_POS_KI] = Profile_Word(s_pos_ki);
  words[PROFILE_W_POS_KD] = Profile_Word(s_pos_kd);
  if (s_sin2 != 0.0f || s_cos2 != 0.0f)
  {
    words[PROFILE_W_SIN2] = Profile_Word(s_sin2);
    words[PROFILE_W_COS2] = Profile_Word(s_cos2);
    words[PROFILE_W_HARMONIC] = PROFILE_HARMONIC_MAGIC;
  }
  if (s_have_cog != 0U)
  {
    words[PROFILE_W_FLAGS] |= PROFILE_HAS_COG;
    for (i = 0U; i < PROFILE_COG_POINTS; i += 2U)
    {
      words[PROFILE_W_TABLE + i / 2U] = (uint16_t)s_work->cog_ma[i] |
                                ((uint32_t)(uint16_t)s_work->cog_ma[i + 1U] << 16);
    }
  }
  if (coulomb_ma >= 1)
  {
    words[PROFILE_W_FLAGS] |= PROFILE_HAS_FRICTION | ((uint32_t)coulomb_ma << PROFILE_FRICTION_SHIFT);
  }
  words[PROFILE_W_EXT_MAGIC] = PROFILE_EXT_MAGIC;
  words[PROFILE_W_PSI] = Profile_Word(s_psi);
  words[PROFILE_W_KT] = Profile_Word(s_kt);
  words[PROFILE_W_J] = Profile_Word(s_j);
  words[PROFILE_W_B] = Profile_Word(s_b);
  words[PROFILE_W_COULOMB] = Profile_Word(s_coulomb_a);
  words[PROFILE_W_SIN1] = Profile_Word(s_sin1);
  words[PROFILE_W_COS1] = Profile_Word(s_cos1);
  words[PROFILE_W_MIT_KP] = Profile_Word(s_mit_kp);
  words[PROFILE_W_MIT_KD] = Profile_Word(s_mit_kd);
  words[PROFILE_W_BW] = Profile_Word(s_bw);
  words[PROFILE_W_NOTCH_HZ] = Profile_Word(s_notch_hz);
  words[PROFILE_W_NOTCH_DEPTH] = Profile_Word(s_notch_depth);
  for (i = 0U; i < PIPE_ECC_BINS; i += 2U)
  {
    words[PROFILE_W_ECC + i / 2U] = (uint16_t)s_work->ecc[i] |
                            ((uint32_t)(uint16_t)s_work->ecc[i + 1U] << 16);
  }
}

uint8_t Pipeline_GetOffsets(float *ia_offset, float *ib_offset)
{
  if (s_finished == 0U || ia_offset == 0 || ib_offset == 0) { return 0U; }
  *ia_offset = s_mean_a;
  *ib_offset = s_mean_b;
  return 1U;
}

void Pipeline_Stop(void)
{
  Servo_ClearExcitation();
  s_started = 0U;
  s_job = JOB_NONE;
  s_job_solved = 0U;
}

void Pipeline_Restore(const PipelineExt *ext)
{
  if (ext == 0) { return; }
  s_loaded = *ext;
}

uint8_t Pipeline_HasPlant(void)
{
  return (uint8_t)(s_loaded.kt_nm_a > 0.005f && s_loaded.j_kgm2 > 1.0e-7f);
}

uint8_t Pipeline_RedesignOuter(uint32_t *words, float wn_hz)
{
  float j;
  float b;
  float kt;
  float bw;
  float vel_kp;
  float vel_ki;
  float pos_kp;
  float mit_kp;
  float mit_kd;
  if (words == 0 || !isfinite(wn_hz) ||
      wn_hz < (float)YP_CM_WN_DECI_MIN * 0.1f || wn_hz > (float)YP_CM_WN_DECI_MAX * 0.1f)
  {
    return YP_CM_ERR_LIMIT;
  }
  if (words[PROFILE_W_EXT_MAGIC] != PROFILE_EXT_MAGIC) { return YP_CM_ERR_NO_CALI; }
  j = Profile_Float(words[PROFILE_W_J]);
  b = Profile_Float(words[PROFILE_W_B]);
  kt = Profile_Float(words[PROFILE_W_KT]);
  bw = Profile_Float(words[PROFILE_W_BW]);
  if (!(bw > 0.0f)) { return YP_CM_ERR_DATA; }
  if (SolveOuter(j, b, kt, wn_hz, bw * PIPE_WN_PER_BW,
                 &vel_kp, &vel_ki, &pos_kp, &mit_kp, &mit_kd, 0) != 0U)
  {
    return YP_CM_ERR_DATA;
  }
  words[PROFILE_W_VEL_KP] = Profile_Word(vel_kp);
  words[PROFILE_W_VEL_KI] = Profile_Word(vel_ki);
  words[PROFILE_W_POS_KP] = Profile_Word(pos_kp);
  words[PROFILE_W_POS_KI] = Profile_Word(0.0f);
  words[PROFILE_W_POS_KD] = Profile_Word(0.0f);
  words[PROFILE_W_MIT_KP] = Profile_Word(mit_kp);
  words[PROFILE_W_MIT_KD] = Profile_Word(mit_kd);
  return 0U;
}

float Pipeline_PlantTorquePu(float v_out, float a_out)
{
  const PipelineExt *ext = &s_loaded;
  float sign;
  float tau;
  float iq;
  if (!isfinite(v_out) || !isfinite(a_out) ||
      !(ext->kt_nm_a > 0.005f) || !(ext->j_kgm2 > 1.0e-7f))
  {
    return 0.0f;
  }
  sign = v_out / sqrtf(v_out * v_out + 0.01f);
  tau = ext->j_kgm2 * CFG_GEAR_RATIO * a_out + ext->b_nm_s * CFG_GEAR_RATIO * v_out +
        ext->coulomb_a * ext->kt_nm_a * sign;
  iq = Foc_Clamp(tau / ext->kt_nm_a, -CFG_PLANT_FF_MAX_A, CFG_PLANT_FF_MAX_A);
  return iq * (CFG_V_LIMIT / CFG_I_LIMIT_A);
}
