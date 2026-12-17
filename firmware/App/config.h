#ifndef YFOC_CONFIG_H
#define YFOC_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

#define CFG_ENCODER_MT6701          (0U)
#define CFG_ENCODER_KTH7812         (1U)

#include "board_config.h"
#include "can_protocol.h"

/**
 * @brief 在编译期检查由浮点常量推导出的整数条件。
 *
 * C11 不把浮点运算后再转整数算作整数常量表达式；GCC 能折叠，`__extension__` 只关掉对应的 pedantic 警告。
 */
#define CFG_STATIC_ASSERT(cond, msg) __extension__ _Static_assert((cond), msg)

/* Untagged calibration and commissioning records belong to the original profiles. */
#ifndef CFG_MOTOR_MODEL
#define CFG_MOTOR_MODEL             (0U)
#endif

#define CFG_NODE_ID                 (1U)
#define CFG_NODE_ID_MIN             (1U)
#define CFG_NODE_ID_MAX             (63U)

#ifndef CFG_POLE_PAIRS
#define CFG_POLE_PAIRS              (14U)
#endif

#ifndef CFG_MOTOR_R_LL_OHM
#define CFG_MOTOR_R_LL_OHM          (10.32f)
#endif
#ifndef CFG_MOTOR_L_LL_H
#define CFG_MOTOR_L_LL_H            (4.76e-3f)
#endif
#define CFG_MOTOR_R_OHM             (CFG_MOTOR_R_LL_OHM * 0.5f)
#define CFG_MOTOR_L_H               (CFG_MOTOR_L_LL_H * 0.5f)
/**
 * @brief 转矩常数，Nm/A，对应相电流峰值。未写在板卡配置里时力矩按 0 计算。
 */
#ifndef CFG_MOTOR_KT_NM_A
#define CFG_MOTOR_KT_NM_A           (0.0f)
#endif
/**
 * @brief 关节电机额定相电流峰值，单位 A。校准锁轴默认取其中的 25%。
 *        各板按 24 V 和相电阻覆盖，未单独给出时用 3 A。
 */
#ifndef CFG_MOTOR_RATED_A
#define CFG_MOTOR_RATED_A           (3.0f)
#endif
/**
 * @brief 电机轴额定转速，单位 rad/s。校准流水线的超速保护取它的 1.6 倍。
 *        各板按 Kt 和母线电压估算，未单独给出时用 40。
 */
#ifndef CFG_MOTOR_RATED_RAD_S
#define CFG_MOTOR_RATED_RAD_S       (40.0f)
#endif
/** @brief 1 kHz 电流环在现有电机上的 Kp、Ki 大约是 0.7～15 和 1000～33000。上限留约一倍。 */
#define CFG_CUR_KP_MAX              (40.0f)
#define CFG_CUR_KI_MAX              (80000.0f)
CFG_STATIC_ASSERT(CFG_CUR_KP_MAX / YP_CUR_KP_LSB <= YP_U16_MAX, "current Kp max exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_CUR_KI_MAX / YP_CUR_KI_LSB <= YP_U16_MAX, "current Ki max exceeds its CAN field");
#ifndef CFG_VBUS_NOMINAL_V
#define CFG_VBUS_NOMINAL_V          (24.0f)
#endif
#define CFG_VBUS_GAIN_MIN_V         (8.0f)

#ifndef CFG_ENCODER_TYPE
#define CFG_ENCODER_TYPE            CFG_ENCODER_MT6701
#endif

/**
 * @name Vernier dual encoder
 * @brief Motor-end teeth1 + aux teeth2. Output position is motor angle / gear ratio.
 *        Boards without a second encoder ignore the tooth counts.
 */
/** @{ */
#ifndef CFG_VERNIER_TEETH1
#define CFG_VERNIER_TEETH1          (30U)
#endif
#ifndef CFG_VERNIER_TEETH2
#define CFG_VERNIER_TEETH2          (31U)
#endif
#define CFG_ENC2_DIR                (1)
#define CFG_ENC2_OFFSET_RAD         (0.0f)
/**
 * @brief 圈号余数离整数超过这个值就不采信本次游标解码。0.5 是相邻圈的分界。
 *
 * YH_JM 实测：零偏修正后余数在一圈内摆动，三圈范围内落在 -0.37..+0.33
 *（编码器非线性叠加齿隙），读数噪声约 0.02。取 0.40 让这样的电机全程可解，
 * 同时留出 0.40..0.60 的拒收带。
 */
#define CFG_VERNIER_RESIDUE_TOL     (0.40f)
#ifndef CFG_GEAR_RATIO
#define CFG_GEAR_RATIO              (8.0f)
#endif
#define CFG_GEAR_RATIO_INV          (1.0f / CFG_GEAR_RATIO)
/** @} */

#ifndef CFG_HXTAL_HZ
#define CFG_HXTAL_HZ                (32000000UL)
#endif
#ifndef CFG_SYSCLK_HZ
#define CFG_SYSCLK_HZ               (112000000UL)
#endif
#define CFG_PWM_HZ                  (20000UL)
#define CFG_CTRL_HZ                 (4000UL)
#define CFG_PWM_DT_S                (1.0f / (float)CFG_PWM_HZ)
#define CFG_CTRL_DT_S               (1.0f / (float)CFG_CTRL_HZ)

#define CFG_TIM1_ARR                ((uint32_t)((CFG_SYSCLK_HZ / (2UL * CFG_PWM_HZ)) - 1UL))

/**
 * @brief 高级定时器 CKD=DIV1 时，DTG 一档等于一个内核时钟。
 *        100 ns 在 112 MHz 为 11，120 MHz 为 12，170 MHz 为 17。
 */
#ifndef BOARD_DEADTIME_NS
#define BOARD_DEADTIME_NS           (100U)
#endif
#define CFG_TIM1_DEADTIME_DTG       ((uint32_t)(((uint64_t)BOARD_DEADTIME_NS * (uint64_t)CFG_SYSCLK_HZ + 500000000ULL) / 1000000000ULL))
#define CFG_CTRL_TIM_PSC            ((CFG_SYSCLK_HZ / (CFG_CTRL_HZ * 250UL)) - 1UL)
#define CFG_CTRL_TIM_ARR            (249U)

#define CFG_V_LIMIT                 (0.45f)
#define CFG_V_SLEW_PU_S             (100.0f)
#define CFG_VEL_LPF_HZ              (500.0f)
#ifndef CFG_CONTROL_VELOCITY_LPF_HZ
#define CFG_CONTROL_VELOCITY_LPF_HZ (0.0f)
#endif
#ifndef CFG_CONTROL_VELOCITY_LPF_ORDER
#define CFG_CONTROL_VELOCITY_LPF_ORDER (2U)
#endif

#if (BOARD_CURRENT_CONTROL_SUPPORTED != 0U)
#define CFG_INNER_LOOP              YP_INNER_LOOP_CURRENT
#else
#define CFG_INNER_LOOP              YP_INNER_LOOP_VOLTAGE
#endif
#define CFG_SHUNT_OHM               (0.001f)
#define CFG_CSA_GAIN                (20.0f)
/**
 * @brief 标幺满量程对应的相电流，A。1 pu 指令 = CFG_I_LIMIT_A / CFG_V_LIMIT 换算，
 *        已存增益和协议都依赖它，各板相同。实际允许的电流见 CFG_I_MAX_A。
 */
#define CFG_I_LIMIT_A               (20.0f)
/**
 * @brief 按板卡的指令电流上限，A。默认 2 倍额定，不超过 CFG_I_LIMIT_A。
 *        热降额时进一步降到 CFG_MOTOR_RATED_A。
 */
#ifndef CFG_I_MAX_A
#define CFG_I_MAX_A                 ((2.0f * CFG_MOTOR_RATED_A < CFG_I_LIMIT_A) ? \
                                     (2.0f * CFG_MOTOR_RATED_A) : CFG_I_LIMIT_A)
#endif
/**
 * @brief 功率级和采样链路允许的相电流硬上限，A。校准试验期间由试验自身的相电流上限
 *        保护电机，伺服层只保留此硬上限。
 */
#define CFG_I_TRIP_HW_A             (30.0f)
/**
 * @brief 相电流跳闸阈值，A。默认 1.5 倍指令上限，不超过 CFG_I_TRIP_HW_A。
 *        连续 CFG_I_TRIP_CONFIRM 个有效采样超过才关桥。
 */
#ifndef CFG_I_TRIP_A
#define CFG_I_TRIP_A                ((1.5f * CFG_I_MAX_A < CFG_I_TRIP_HW_A) ? \
                                     (1.5f * CFG_I_MAX_A) : CFG_I_TRIP_HW_A)
#endif

#define CFG_MIN(a, b)               (((a) < (b)) ? (a) : (b))
#define CFG_CLAMP(x, lo, hi)        (((x) < (lo)) ? (lo) : (((x) > (hi)) ? (hi) : (x)))

/**
 * @name 整定参数表
 * @brief 试验与一键辨识按电机推导的限值，板卡可在 board_config.h 覆盖。
 *        INFO 第 4 页上报激励电压，第 7 页上报最低扫描电压、单项试验限流和摩擦上限。
 */
/** @{ */
/** @brief 库仑摩擦上限，A。辨识、暂存校验和摩擦补偿共用。 */
#ifndef CFG_FRICTION_MAX_A
#define CFG_FRICTION_MAX_A          (0.25f * CFG_MOTOR_RATED_A)
#endif
/** @brief 已提交模型给出的惯量、粘滞和库仑前馈上限，A。 */
#ifndef CFG_PLANT_FF_MAX_A
#define CFG_PLANT_FF_MAX_A          (CFG_MOTOR_RATED_A)
#endif
/** @brief 单项试验的 iq 上限，A。 */
#ifndef CFG_TUNE_TRIAL_I_A
#define CFG_TUNE_TRIAL_I_A          CFG_MIN(1.0f, CFG_I_MAX_A)
#endif
/** @brief 试验期间的相电流跳闸阈值，A。 */
#ifndef CFG_TUNE_TRIAL_TRIP_A
#define CFG_TUNE_TRIAL_TRIP_A       CFG_MIN(6.0f, CFG_I_TRIP_A)
#endif
/** @brief 一键辨识的闭环 iq 上限，A。I/f 强拖要用到额定电流的 35%。 */
#ifndef CFG_TUNE_PIPE_I_A
#define CFG_TUNE_PIPE_I_A           CFG_MIN(4.5f, CFG_I_MAX_A)
#endif
/** @brief 一键辨识锁轴电流，仍受流水线的绝对上下限约束。 */
#ifndef CFG_TUNE_LOCK_I_A
#define CFG_TUNE_LOCK_I_A           (0.25f * CFG_MOTOR_RATED_A)
#endif
/** @brief 一键校准的静止判定使用 9 ms 位置差分，避免高频测速噪声反复打断等待。 */
#ifndef CFG_TUNE_SETTLE_DIFF
#define CFG_TUNE_SETTLE_DIFF        (0U)
#endif
/** @brief 一键测阻高档电压按此电流乘默认相电阻计算，低档取一半。 */
#ifndef CFG_TUNE_RS_A
#define CFG_TUNE_RS_A               (0.70f)
#endif
/** @brief 电感方波正负半周配对积分。仅适用于留有足够采样窗口的板卡。 */
#ifndef CFG_TUNE_L_INTEGRAL
#define CFG_TUNE_L_INTEGRAL         (0U)
#endif
/** @brief 一键联合辨识的加速 iq 上限，A。实际指令还受 CFG_TUNE_PIPE_I_A 限制。 */
#ifndef CFG_TUNE_DYN_I_A
#define CFG_TUNE_DYN_I_A            (0.70f)
#endif
/** @brief 联合辨识未起转或加速偏慢时的 iq 增量，A/ms。 */
#ifndef CFG_TUNE_DYN_RAMP_A_PER_MS
#define CFG_TUNE_DYN_RAMP_A_PER_MS  (0.002f)
#endif
/** @brief 联合辨识从加速切到滑行的电机轴速度，rad/s。 */
#ifndef CFG_TUNE_DYN_SPEED_RAD_S
#define CFG_TUNE_DYN_SPEED_RAD_S    (40.0f)
#endif
/** @brief 联合辨识的正反向往返次数。 */
#ifndef CFG_TUNE_DYN_ROUNDS
#define CFG_TUNE_DYN_ROUNDS         (3U)
#endif
/** @brief 编码器扫描、方向和电阻平台的激励电压，mV。默认按相电阻取 0.85、0.5、0.9 A。 */
#ifndef CFG_TUNE_SWEEP_MV
#define CFG_TUNE_SWEEP_MV           CFG_CLAMP(850.0f * CFG_MOTOR_R_OHM, 150.0f, 9000.0f)
#endif
#ifndef CFG_TUNE_DIR_MV
#define CFG_TUNE_DIR_MV             CFG_CLAMP(500.0f * CFG_MOTOR_R_OHM, 200.0f, 3000.0f)
#endif
#ifndef CFG_TUNE_RES_MV
#define CFG_TUNE_RES_MV             CFG_CLAMP(900.0f * CFG_MOTOR_R_OHM, 188.0f, 6000.0f)
#endif
/** @brief 主机可请求的最低扫描电压，mV。 */
#ifndef CFG_TUNE_MIN_SWEEP_MV
#define CFG_TUNE_MIN_SWEEP_MV       (150U)
#endif
/** @} */
CFG_STATIC_ASSERT(CFG_FRICTION_MAX_A * 1000.0f <= YP_U16_MAX, "friction must fit the profile flag field");
CFG_STATIC_ASSERT(CFG_TUNE_SWEEP_MV >= (float)CFG_TUNE_MIN_SWEEP_MV && CFG_TUNE_SWEEP_MV <= 9000.0f,
                  "sweep voltage out of range");
CFG_STATIC_ASSERT(CFG_TUNE_DIR_MV >= 200.0f && CFG_TUNE_DIR_MV <= 3000.0f, "direction voltage out of range");
CFG_STATIC_ASSERT(CFG_TUNE_RES_MV >= 188.0f && CFG_TUNE_RES_MV <= 6000.0f, "resistance voltage out of range");

#ifndef CFG_G4_CURRENT_ABBA
#define CFG_G4_CURRENT_ABBA         (0U)
#endif

/**
 * @brief 电机轴力矩，单位 Nm。Iq 为相电流峰值。
 *        输出轴理想力矩再乘 CFG_GEAR_RATIO，不含效率。
 */
static inline float Cfg_MotorTorqueNm(float iq_a)
{
  return CFG_MOTOR_KT_NM_A * iq_a;
}

/**
 * @brief 1 pu 指令对应的输出轴力矩，Nm。
 *        输出轴力矩 = 电机轴力矩 × 减速比。Kt 未配置时为 0。
 */
static inline float Cfg_OutputNmPerPu(void)
{
  if (!(CFG_V_LIMIT > 0.0f))
  {
    return 0.0f;
  }
  return (CFG_MOTOR_KT_NM_A * CFG_I_LIMIT_A * CFG_GEAR_RATIO) / CFG_V_LIMIT;
}

/**
 * @brief 输出轴牛·米换成电流环标幺指令。
 */
static inline float Cfg_NmToPu(float torque_nm)
{
  const float scale = Cfg_OutputNmPerPu();

  if (!(scale > 0.0f))
  {
    return 0.0f;
  }
  return torque_nm / scale;
}

/**
 * @brief 电流环标幺指令换成输出轴牛·米。
 */
static inline float Cfg_PuToNm(float pu)
{
  return pu * Cfg_OutputNmPerPu();
}
#ifndef CFG_CUR_BW_HZ
#define CFG_CUR_BW_HZ               (300.0f)
#endif
#ifndef CFG_CURRENT_EARLY_PWM
#define CFG_CURRENT_EARLY_PWM       (0U)
#endif
#define CFG_I_REF_SLEW_A_S          (1000.0f)
/** @brief 连续多少个有效采样超过 CFG_I_TRIP_A 才判过流。 */
#define CFG_I_TRIP_CONFIRM          (2U)
/**
 * @brief Id/Iq 一阶低通截止频率，单位 Hz。板卡可覆盖默认值。
 *        作用于电流环反馈和上报，过流比较仍使用未滤波的相电流。
 */
#ifndef CFG_I_LPF_HZ
#define CFG_I_LPF_HZ                (1000.0f)
#endif
/**
 * @brief 开桥后保持中性占空比并丢弃的采样数（自举电容充电、运放恢复）。
 *        这几拍里 ADC 贴轨同样丢弃。屏蔽结束后贴轨仍判电流采样故障。
 */
#define CFG_PWM_ENABLE_BLANK        (3U)
#define CFG_CURRENT_MISSING_MAX     (2U)
/* Low-side turn-on + amplifier settling before the first sample. */
#define CFG_ADC_I_BLANK_TICKS       (CFG_SYSCLK_HZ / 500000UL)
#define CFG_ADC_I_SAMPLE_END_TICKS  (124U)
#define CFG_ADC_I_OFFSET_MIN        (1500U)
#define CFG_ADC_I_OFFSET_MAX        (2600U)
#define CFG_ADC_I_RAW_MIN           (16U)
#define CFG_ADC_I_RAW_MAX           (4079U)

#define CFG_ADC_VREF_V              (3.3f)
#define CFG_ADC_FULLSCALE           (4095.0f)
#ifndef CFG_VBUS_SCALE
#define CFG_VBUS_SCALE              (31.303f)
#endif
/** @brief 母线采样周期。GD32 上 NTC 在 ADC1，母线固定在 ADC0 规则组。 */
#define CFG_VBUS_POLL_MS            (5U)
/** @brief 超过这么久没有新的成功采样，母线读数才作废。单次转换失败仍沿用上一笔。 */
#define CFG_VBUS_STALE_MS           (100U)
/** @brief 电流环里连续多少个 PWM 周期读到低于 8 V 才判欠压。20 kHz 下 200 次约 10 ms。 */
#define CFG_VBUS_UV_CONFIRM         (200U)
/**
 * @brief 母线过压跳闸阈值，V。连续 CFG_VBUS_OV_CONFIRM 个电流采样超过才跳闸，
 *        不论桥臂是否输出。校准试验和流水线的供电上限也取此值。
 */
#ifndef CFG_VBUS_OV_V
#define CFG_VBUS_OV_V               (60.0f)
#endif
#define CFG_VBUS_OV_CONFIRM         (200U)
/**
 * @brief 回馈限制起点，V。高于此值时回馈方向的电流按 (OV − Vbus)/(OV − 起点) 线性收缩，
 *        并报 BUS_VOLTAGE_WARNING；过压故障也要降到此值以下才能清除。
 */
#ifndef CFG_VBUS_REGEN_V
#define CFG_VBUS_REGEN_V            (55.0f)
#endif
/** @brief 母线警告撤销阈值，V，与 CFG_VBUS_REGEN_V 形成回差。 */
#define CFG_VBUS_WARN_CLEAR_V       (CFG_VBUS_REGEN_V - 2.0f)

/**
 * @brief 电机 I²t 热模型时间常数，s。额定电流 CFG_MOTOR_RATED_A 可连续运行。
 *        归一化热状态 x 以 (I/I_rated)² 为稳态值一阶趋近。
 */
#ifndef CFG_I2T_TAU_S
#define CFG_I2T_TAU_S               (60.0f)
#endif
/** @brief x 达到该值时电流上限降到额定，报 CURRENT_LIMIT_ACTIVE。 */
#ifndef CFG_I2T_FOLD
#define CFG_I2T_FOLD                (1.0f)
#endif
/** @brief x 低于该值时撤销降额；过载故障也要冷却到此值以下才能清除。 */
#define CFG_I2T_RELEASE             (0.9f)
/** @brief x 达到该值时跳 STALL_OVERLOAD。降额后仍持续超额（如电压模式、堵转反电势）才会到达。 */
#define CFG_I2T_TRIP                (1.2f)

CFG_STATIC_ASSERT(CFG_I2T_TAU_S > CFG_CTRL_DT_S &&
                  CFG_I2T_RELEASE < CFG_I2T_FOLD && CFG_I2T_FOLD < CFG_I2T_TRIP,
                  "thermal fold must lie between release and overload trip");
CFG_STATIC_ASSERT(CFG_I_MAX_A > 0.0f && CFG_I_MAX_A <= CFG_I_LIMIT_A &&
                  CFG_I_MAX_A < CFG_I_TRIP_A && CFG_I_TRIP_A <= CFG_I_TRIP_HW_A,
                  "invalid command or phase trip current");

/**
 * @brief 板载 NTC（PA3）温度。没焊 NTC 的板子上电探测后不再采样，温度报 0，不报警告和故障。
 *
 * GD32 上 NTC 单独用 ADC1，不和母线、相电流共用转换器和标志。
 * G4 的 PA3 只接到 ADC1，温度仍和母线分时用 ADC1 规则组。
 * 温度连续 CFG_TEMP_CONFIRM 次（每次间隔 CFG_TEMP_POLL_MS）达到阈值才置警告或跳闸；
 * 警告降到 CFG_TEMP_WARN_CLEAR_C 以下才撤销，过温故障在温度低于该值后才能 CLEAR_FAULT。
 * 测的是驱动板温度，不是电机绕组温度。
 */
#define CFG_TEMP_POLL_MS            (100U)
#define CFG_TEMP_PROBE_SETTLE_MS    (20U)
#define CFG_TEMP_CONFIRM            (10U)
#define CFG_TEMP_WARN_C             (80.0f)
#define CFG_TEMP_WARN_CLEAR_C       (75.0f)
#define CFG_TEMP_FAULT_C            (100.0f)

#ifndef CFG_MULTIAXIS
#define CFG_MULTIAXIS               (0U)
#endif
/** @brief 多轴轨迹的输出轴速度上限，rad/s。LIMITS 应答、轨迹校验和位置环限速共用。 */
#define CFG_MULTIAXIS_V_MAX         (30.0f)
#ifndef CFG_COMMISSION
#define CFG_COMMISSION              (0U)
#endif
#define CFG_CAN_RX_SLOTS            (16U)

#ifndef BOARD_APB1_HZ
#define BOARD_APB1_HZ               (CFG_SYSCLK_HZ / 2UL)
#endif
#ifndef BOARD_APB2_HZ
#define BOARD_APB2_HZ               (CFG_SYSCLK_HZ)
#endif
#define CFG_CAN_BITRATE_HZ          (1000000UL)
#define CFG_CAN_PRESCALER           (4U)
#define CFG_CAN_BS2_TQ              (3U)
#define CFG_CAN_TQ_TOTAL            (BOARD_APB1_HZ / (CFG_CAN_PRESCALER * CFG_CAN_BITRATE_HZ))
#define CFG_CAN_BS1_TQ              (CFG_CAN_TQ_TOTAL - 1U - CFG_CAN_BS2_TQ)

#if (CFG_ENCODER_TYPE == CFG_ENCODER_KTH7812)
#define CFG_ENC_SCLK_MAX_HZ         (7500000UL)
#else
#define CFG_ENC_SCLK_MAX_HZ         (15000000UL)
#endif

/**
 * @brief 运控力矩与运控 Kp/Kd 的十进制指数，经 GET_CURRENT_CONFIG 第 2 页上报。
 *
 * 协议 LSB 乘 10^CFG_TORQUE_EXP 后才是本板的实际 LSB。默认 1，力矩小的板卡在
 * board_config.h 里改成 0。下面的断言保证额定范围装得进线上的整数字段。
 */
#ifndef CFG_TORQUE_EXP
#define CFG_TORQUE_EXP              (1U)
#endif
#if (CFG_TORQUE_EXP == 0U)
#define CFG_TORQUE_SCALE            (1.0f)
#elif (CFG_TORQUE_EXP == 1U)
#define CFG_TORQUE_SCALE            (10.0f)
#elif (CFG_TORQUE_EXP == 2U)
#define CFG_TORQUE_SCALE            (100.0f)
#else
#error "CFG_TORQUE_EXP must be 0..2"
#endif
#define CFG_TORQUE_LSB              (YP_TORQUE_LSB * CFG_TORQUE_SCALE)
#define CFG_KP_LSB                  (YP_KP_LSB_MOTION * CFG_TORQUE_SCALE)
#define CFG_KD_LSB                  (YP_KD_LSB_MOTION * CFG_TORQUE_SCALE)
/** @brief 1 pu 指令对应的输出轴力矩，Nm，供编译期断言使用；运行时用 Cfg_OutputNmPerPu()。 */
#define CFG_OUTPUT_NM_PER_PU        ((CFG_MOTOR_KT_NM_A * CFG_I_LIMIT_A * CFG_GEAR_RATIO) / CFG_V_LIMIT)

#define CFG_VEL_CMD_MIN             (-3276.8f)
#define CFG_VEL_CMD_MAX             (3276.7f)
#define CFG_POS_VMAX_DEFAULT        (640.0f / CFG_GEAR_RATIO)
#define CFG_POS_ACC_DEFAULT         (80.0f / CFG_GEAR_RATIO)
/**
 * @brief 惯量前馈用的指令加速度：速度指令逐拍差分后一阶低通的系数，以及限幅（输出轴 rad/s²）。
 *        限幅只挡住指令跳变造成的差分尖峰，正常轨迹远低于它。
 */
#define CFG_ACCEL_FF_ALPHA          (0.2f)
#define CFG_ACCEL_FF_MAX_RAD_S2     (2000.0f)
#define CFG_VEL_KP_DEFAULT          (0.01f / CFG_GEAR_RATIO)
#define CFG_VEL_KI_DEFAULT          (0.3f / CFG_GEAR_RATIO)
#define CFG_POS_KP_DEFAULT          (3.0f / CFG_GEAR_RATIO)
#define CFG_POS_KI_DEFAULT          (0.1f / CFG_GEAR_RATIO)
#define CFG_POS_KD_DEFAULT          (0.0f)
#define CFG_KP_MIN                  (0.0f)
#define CFG_KP_MAX                  (5.0f)
#define CFG_KD_MIN                  (0.0f)
#define CFG_KD_MAX                  (1.0f)
#define CFG_KP_VEL_MAX              (1.0f)
#define CFG_KI_VEL_MAX              (40.0f)
#define CFG_KP_POS_MAX              (200.0f)
/**
 * @brief 位置环积分的协议上限。串级位置环不使用这项，字段仍要能装下旧记录。
 */
#define CFG_KI_POS_MAX              (65.0f)
#define CFG_KD_POS_MAX              (5.0f)

CFG_STATIC_ASSERT(CFG_KP_VEL_MAX / YP_KP_LSB_VEL <= YP_U16_MAX, "velocity Kp max exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_KI_VEL_MAX / YP_KI_LSB_VEL <= YP_U16_MAX, "velocity Ki max exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_KP_POS_MAX / YP_KP_LSB_POS <= YP_U16_MAX, "position Kp max exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_KI_POS_MAX / YP_KI_LSB_POS <= YP_U16_MAX, "position Ki max exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_KD_POS_MAX / YP_KD_LSB_POS <= YP_U16_MAX, "position Kd max exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_KP_MAX * CFG_OUTPUT_NM_PER_PU / CFG_KP_LSB <= YP_U16_MAX,
                  "motion Kp max exceeds its CAN field, raise CFG_TORQUE_EXP");
CFG_STATIC_ASSERT(CFG_KD_MAX * CFG_OUTPUT_NM_PER_PU / CFG_KD_LSB <= YP_U16_MAX,
                  "motion Kd max exceeds its CAN field, raise CFG_TORQUE_EXP");
CFG_STATIC_ASSERT(CFG_MOTOR_KT_NM_A * CFG_I_MAX_A * CFG_GEAR_RATIO / CFG_TORQUE_LSB <= YP_I16_MAX,
                  "rated output torque exceeds its CAN field, raise CFG_TORQUE_EXP");
CFG_STATIC_ASSERT(CFG_I_MAX_A / YP_CURRENT_LSB <= YP_I16_MAX, "current command exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_I_LIMIT_A / YP_CURRENT_LSB <= YP_U16_MAX, "current limit exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_V_LIMIT / YP_VOLT_PU_LSB <= YP_U16_MAX, "voltage limit exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_MOTOR_KT_NM_A / YP_KT_LSB <= YP_U16_MAX, "Kt exceeds its CAN field");
CFG_STATIC_ASSERT(CFG_GEAR_RATIO / YP_GEAR_LSB <= YP_U16_MAX, "gear ratio exceeds its CAN field");
/**
 * @brief 租约到期后一级软停机的参考减速度，输出轴 rad/s²。
 *        高减速比关节斜坡减速以防打齿和母线泵升；取 0 时参考立即为零，即准直驱的纯阻尼软刹车。
 */
#ifndef CFG_STOP_DECEL_RAD_S2
#define CFG_STOP_DECEL_RAD_S2       (CFG_POS_ACC_DEFAULT)
#endif
/** @brief 软停机制动电流上限，A。限制回馈能量；不超过 CFG_I_MAX_A。 */
#ifndef CFG_STOP_I_A
#define CFG_STOP_I_A                (0.5f * CFG_MOTOR_RATED_A)
#endif
/** @brief 速度跟踪误差达到该值时制动电流饱和，输出轴 rad/s。由此确定阻尼系数。 */
#define CFG_STOP_SAT_RAD_S          (2.0f)
/** @brief 参考到零后速度低于该值并持续 CFG_STOP_STILL_MS，视为停稳，转二级关输出。 */
#define CFG_STOP_STILL_RAD_S        (0.2f)
#define CFG_STOP_STILL_MS           (100U)
/** @brief 参考到零后最多再等多久，ms。到时无论是否停稳都转二级关输出。 */
#define CFG_STOP_SETTLE_MS          (1000U)

/**
 * @brief 独立看门狗最短超时，ms。须覆盖一次 Flash 页擦除（擦写期间关中断，擦除前后各喂一次）。
 *        按低速振荡器上限换算，实际超时在 GD32 上最长约 2 倍、G4 上约 1.15 倍。
 */
#define CFG_WDT_TIMEOUT_MS          (300U)

/** @brief 上电后编码器须连续有效的 PWM 采样数（10 ms），满足后才加载或开始校准。 */
#define CFG_ENC_STABLE_SAMPLES      (200U)
#define CFG_ENC_STARTUP_MS          (500U)

#define CFG_CALI_PP_MIN             (2U)
#define CFG_CALI_PP_MAX             (30U)

#ifndef CFG_FACTORY_TEST
#define CFG_FACTORY_TEST            (0U)
#endif
#define CFG_FACTORY_DRAG_V            (0.10f)
#define CFG_FACTORY_DRAG_ELEC_RAD_S   (3.14159265f)
#define CFG_FACTORY_PRINT_MS          (200U)
#define CFG_FACTORY_MOTION_MS         (1000U)
#define CFG_FACTORY_MOTION_MIN_CNT    (100U)
#define CFG_FACTORY_XTAL_SLOW_US      (20000UL)
#define CFG_FACTORY_VBUS_MIN_V        (8.0f)
#define CFG_FACTORY_VBUS_MAX_V        (60.0f)
#define CFG_FACTORY_IOFF_MIN          (1500U)
#define CFG_FACTORY_IOFF_MAX          (2600U)
#define CFG_FACTORY_I_OC_A            (3.0f)
#define CFG_FACTORY_I_MIN_RATIO       (0.35f)

#define CFG_FW_MAJOR                (1U)
#define CFG_FW_MINOR                (8U)

#define CFG_NVIC_PWM                (1U)
#define CFG_NVIC_CTRL               (3U)
#define CFG_NVIC_CAN                (5U)

#ifdef __cplusplus
}
#endif

#endif /* YFOC_CONFIG_H */
