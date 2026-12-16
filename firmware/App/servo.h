#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>
#include "can_protocol.h"
#include "foc_encoder.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  SERVO_IDLE = 0,
  SERVO_OPENLOOP,
  SERVO_VOLTAGE,
  SERVO_RUN,
  SERVO_FAULT
} ServoMode_t;

/** @brief 外环模式与协议 MODE_* 同值，状态帧直接上报。 */
#define SERVO_CTRL_MOTION           YP_MODE_MOTION
#define SERVO_CTRL_VELOCITY         YP_MODE_VELOCITY
#define SERVO_CTRL_POSITION         YP_MODE_POSITION

/** @brief 故障位与协议 FAULT_* 同位，ACK 与状态帧直接上报。 */
#define SERVO_FAULT_OVER_TEMP       YP_FAULT_OVER_TEMP
#define SERVO_FAULT_OVERCURRENT     YP_FAULT_OVER_CURRENT
/** @brief 母线超过 CFG_VBUS_OV_V。降到 CFG_VBUS_REGEN_V 以下才能清除。 */
#define SERVO_FAULT_OVER_VOLTAGE    YP_FAULT_OVER_VOLTAGE
#define SERVO_FAULT_UNDERVOLTAGE    YP_FAULT_UNDER_VOLTAGE
#define SERVO_FAULT_ENCODER         YP_FAULT_ENCODER
/** @brief I²t 热状态达到 CFG_I2T_TRIP。冷却到 CFG_I2T_RELEASE 以下才能清除。 */
#define SERVO_FAULT_OVERLOAD        YP_FAULT_STALL_OVERLOAD
/** @brief 实时指令租约到期。置位即闩锁并拒绝新指令；先软停机，停稳或超时后关输出。 */
#define SERVO_FAULT_CMD_TIMEOUT     YP_FAULT_CMD_TIMEOUT
#define SERVO_FAULT_CURRENT_SENSE   YP_FAULT_CURRENT_SENSE

/** @brief 板温达到 CFG_TEMP_WARN_C。 */
#define SERVO_WARN_TEMP             YP_WARN_TEMP
/** @brief 母线高于 CFG_VBUS_REGEN_V，回馈电流受限。 */
#define SERVO_WARN_BUS_VOLTAGE      YP_WARN_BUS_VOLTAGE
/** @brief I²t 降额中，电流上限为额定值。 */
#define SERVO_WARN_CURRENT_LIMIT    YP_WARN_CURRENT_LIMIT
/** @brief 双编码器板上电定圈失败，位置只在零点所在的那一圈内有效。含义由能力 bit5 声明。 */
#define SERVO_WARN_ABS_UNKNOWN      YP_WARN_ABS_UNKNOWN

typedef struct
{
  float p_set;
  float v_set;
  float kp;
  float kd;
  float t_ff;
  float t_ref;
  float p_act;
  float v_act;
  float elec;
  float ia;
  float ib;
  float id;
  float iq;
  float iq_ref;
  /** @brief 电机轴力矩，Nm。由实测 Iq 和 CFG_MOTOR_KT_NM_A 计算。 */
  float torque_nm;
  float vq;
  int8_t closed_loop_dir;
  uint8_t ctrl_mode;
  uint8_t inner_loop;
} ServoTelemetry_t;

typedef struct
{
  uint16_t encoder_raw;
  uint16_t encoder_rejected;
  float vd;
  float vq;
} ServoDriveDiagnostic_t;

void Servo_Init(void);
void Servo_OnPwmIsr(void);
/** Process a fresh conversion in steady closed-current mode. Returns 1 if consumed. */
uint8_t Servo_OnCurrentSampleIsr(void);
/** Valley after an early current iteration. Advance only the encoder and its protection. */
void Servo_OnPwmEncoderIsr(void);
void Servo_OnCtrlIsr(void);
/**
 * @brief  主循环里调用：板温监测；双编码器板定圈失败后的补定圈。
 */
void Servo_Service(void);
/**
 * @brief  最近一次板温。
 * @param[out] celsius_out  温度，°C。
 * @return 1 表示 NTC 在位且读数有效。
 */
uint8_t Servo_GetTemperature(float *celsius_out);

void Servo_SetMode(ServoMode_t mode);
ServoMode_t Servo_GetMode(void);
void Servo_SetOpenloop(float d_v, float q_v, float elec_rate_rad_s, float elec_angle_rad);
void Servo_SetOpenloopRate(float elec_rate_rad_s);
float Servo_GetOpenloopElec(void);
void Servo_ClearExcitation(void);
void Servo_SetLowSideZero(void);
void Servo_SetForcedCurrent(float id_a, float iq_a, float elec_rad, float elec_rate_rad_s);
void Servo_EnterVelocity(float output_rad_s, float kp, float ki);
void Servo_EnterTorque(float iq_a);
void Servo_GetPhaseVoltage(float *vd_v, float *vq_v);
void Servo_SetVoltageCmd(float d_v, float q_v);
void Servo_SetDirectIq(float amps);
void Servo_SetMotion(float p_set, float v_set, float t_ff);
void Servo_SetVelocityCmd(float v_set);
void Servo_SetPositionCmd(float p_set, float v_max);
/**
 * @brief 同一临界区写入位置、速度上限和指令速度。
 *
 * 点位接口会把指令速度清零。若先发位置再另调前馈，4 kHz 外环可能插在两次写之间，
 * 这一拍速度指令会掉成纯比例。轨迹跟踪用本函数一次写完。
 * @param p_set         输出轴位置，rad。
 * @param v_max         速度上限，输出轴 rad/s。
 * @param output_rad_s  指令速度，输出轴 rad/s。
 */
void Servo_SetPositionWithFeedforward(float p_set, float v_max, float output_rad_s);
/**
 * @brief 只改位置环的指令速度，输出轴 rad/s。
 * @param output_rad_s  指令速度。点位指令和定点保持都会清掉它。
 */
void Servo_SetPositionFeedforward(float output_rad_s);
/**
 * @brief 无扰切到位置模式并保持当前位置。
 *
 * 速度环积分接住切换前的力矩，桥臂不关；关桥状态下则从零力矩开桥。
 * 之后位置参考由参考生成器经外环写入。撤销实时指令租约。
 * @param v_max 位置环速度上限，输出轴 rad/s。
 * @return 1 已切换；故障、非 RUN 或 v_max 非法返回 0。
 */
uint8_t Servo_EngagePosition(float v_max);
void Servo_SetGains(float kp, float kd);

/**
 * @brief 本节点的实时控制帧被执行后续约。
 *
 * 只在 RUN、无故障且指令有效时生效。租约只由主机实时帧建立；校准、多轴和关桥都会撤销它。
 */
void Servo_RenewCommandLease(void);
/**
 * @brief 设置实时指令租约时长，下一次续约起生效。
 * @param ms  YP_CMD_LEASE_MS_MIN 至 YP_CMD_LEASE_MS_MAX。
 * @return 超出范围返回 0，不修改。
 */
uint8_t Servo_SetCommandLease(uint16_t ms);

/**
 * @brief 进入 MIT 阻抗模式并给出输出轴位置指令。
 * @param output_rad  输出轴位置，rad。
 */
void Servo_EnterImpedance(float output_rad, float kp, float kd);

/**
 * @brief 配置电流指令上的陷波。频率不大于 0 时关闭。
 * @param hz     中心频率，Hz。
 * @param q      品质因数。
 * @param depth  深度，0 到 1。
 */
void Servo_SetNotch(float hz, float q, float depth);
void Servo_GetGains(float *kp, float *kd);
void Servo_SetVelocityGains(float kp, float ki);
void Servo_GetVelocityGains(float *kp, float *ki);
void Servo_SetPositionGains(float kp, float ki, float kd);
void Servo_GetPositionGains(float *kp, float *ki, float *kd);
void Servo_SetCurrentGains(float kp, float ki);

/**
 * @brief 分别设置 d、q 轴电流比例。积分仍共用，对应同一带宽下的 Rs。
 */
void Servo_SetDqCurrentGains(float kp_d, float kp_q, float ki);
void Servo_GetCurrentGains(float *kp, float *ki);
void Servo_SetCtrlMode(uint8_t mode);
uint8_t Servo_GetCtrlMode(void);

/**
 * @brief  选择运控内环：`YP_INNER_LOOP_VOLTAGE` 或 `YP_INNER_LOOP_CURRENT`。
 *         开环/电压校准路径始终走电压；切换时复位电流 PI。
 */
void Servo_SetInnerLoop(uint8_t mode);
uint8_t Servo_GetInnerLoop(void);
uint16_t Servo_GetFault(void);
uint8_t Servo_ClearFault(void);
/**
 * @brief 中性占空比开桥，并丢弃随后 CFG_PWM_ENABLE_BLANK 个电流采样。
 * @return 有故障、采样未就绪或母线欠压时返回 0，不开桥。
 */
uint8_t Servo_EnableCalibrationOutputs(void);
/* Gate the bridge before blocking Flash access. Resume requires a new command. */
ServoMode_t Servo_PauseForFlash(void);
void Servo_ResumeAfterFlash(ServoMode_t previous);
void Servo_SetZero(void);
/**
 * @brief  编码器已连续 CFG_ENC_STABLE_SAMPLES 个 PWM 周期读到有效帧。
 */
uint8_t Servo_EncoderStable(void);
/**
 * @brief  建立多圈位置。
 *
 * 双编码器板要求连续多次游标解码一致，并在等价角度里取离零点最近的一个；
 * 单编码器板取零点所在的那一圈。
 *
 * @param[in] zero_motor_rad  保存的零点，电机端角度。
 * @return 1 表示成功；失败时调用方应改用 Servo_SeedFallback。
 */
uint8_t Servo_SeedMultiTurn(float zero_motor_rad);
/**
 * @brief  定圈失败时的退路：按单圈角度取零点所在的那一圈。
 *
 * 双编码器板同时置 SERVO_WARN_ABS_UNKNOWN，之后在关桥且无指令时由 Servo_Service 补定圈。
 *
 * @param[in] raw_mech_rad    电机编码器单圈角度（传感器方向）。
 * @param[in] zero_motor_rad  保存的零点，电机端角度。
 */
void Servo_SeedFallback(float raw_mech_rad, float zero_motor_rad);
/**
 * @brief  同时取一组电机编码器和第二编码器的计数，供校准测量游标零偏。
 * @param[out] raw1_out  电机编码器最近一次有效计数。
 * @param[out] raw2_out  第二编码器计数。
 * @return 1 表示两路都有效；没有第二编码器的板始终返回 0。
 */
uint8_t Servo_SampleVernier(uint16_t *raw1_out, uint16_t *raw2_out);
/**
 * @brief  当前警告位，SERVO_WARN_*。
 */
uint8_t Servo_GetWarning(void);
float Servo_GetZeroMotor(void);

/**
 * @brief 电角度对齐和转矩方向。
 */
typedef struct
{
  uint8_t pole_pairs;
  int8_t encoder_dir;
  int8_t closed_loop_dir;
  float electrical_offset_rad;
  /** @brief 第二编码器零偏，圈。 */
  float vernier_offset;
} ServoAlignment_t;

/**
 * @brief 编码器角度修正：每圈一次、两次谐波和误差表。
 */
typedef struct
{
  float sin1_rad;
  float cos1_rad;
  float sin2_rad;
  float cos2_rad;
  /** @brief 0 表示误差表关闭，ecc_mrad 不使用。 */
  uint8_t ecc_on;
  int16_t ecc_mrad[FOC_ECC_BINS];
} ServoEncoderCorrection_t;

/**
 * @brief 试验会改动的全部运行配置。试验开始时整体取下，结束时整体放回。
 */
typedef struct
{
  float cur_kp_d;
  float cur_kp_q;
  float cur_ki;
  float vel_kp;
  float vel_ki;
  float pos_kp;
  float pos_ki;
  float pos_kd;
  float mit_kp;
  float mit_kd;
  float notch_hz;
  float notch_q;
  float notch_depth;
  uint8_t ctrl_mode;
  ServoAlignment_t alignment;
  ServoEncoderCorrection_t correction;
} ServoConfig_t;

/**
 * @brief 设置电角度对齐。编码器已初始化时按新方向换算多圈位置和零点，物理位置不变。
 *
 * 只在不按编码器角换相时生效：IDLE、FAULT、OPENLOOP，或 RUN 且关桥、无指令。
 * @return 0 表示参数非法或此刻不允许，未作任何修改。
 */
uint8_t Servo_ApplyAlignment(const ServoAlignment_t *alignment);
void Servo_GetAlignment(ServoAlignment_t *out);

/**
 * @brief 整体替换编码器角度修正。允许条件同 Servo_ApplyAlignment。
 * @return 0 表示系数超限、非有限或此刻不允许，未作任何修改。
 */
uint8_t Servo_ApplyEncoderCorrection(const ServoEncoderCorrection_t *correction);
void Servo_GetEncoderCorrection(ServoEncoderCorrection_t *out);

void Servo_SnapshotConfig(ServoConfig_t *out);
/**
 * @brief 放回 Servo_SnapshotConfig 取下的配置。须在关桥后调用。
 * @return 0 表示对齐或修正未能放回。
 */
uint8_t Servo_RestoreConfig(const ServoConfig_t *config);

void Servo_HoldPosition(void);
void Servo_GetTelemetry(ServoTelemetry_t *out);
void Servo_GetDriveDiagnostic(ServoDriveDiagnostic_t *out);
const Foc_Encoder_t *Servo_GetEncoder(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_H */
