#include "comm.h"
#include <stdlib.h>

#include "adc.h"
#include "bytes.h"
#include "cali_nv.h"
#include "can.h"
#include "multi_axis.h"
#include "config.h"
#if (CFG_COMMISSION != 0U)
#include "commission.h"
#endif
#include "foc_math.h"
#include "node.h"
#include "pwm.h"
#include "servo.h"

#define COMM_RT_DIRECT_IQ           (4U)
static uint8_t s_last_cmd;
static uint8_t s_last_seq;
static uint8_t s_have_cache;
static uint32_t s_cache_id;
static uint8_t s_cache_data[8];
static uint8_t s_drop_pending_rt;
static uint8_t s_mode_cleared_rt;
static uint8_t s_calibrated;
static uint8_t s_fault_event;
static uint16_t s_fault_seen;
static uint8_t s_warning_seen;

/**
 * @brief 对外状态，由伺服故障字和标定结果推导，不另存副本。
 *
 * 伺服故障锁存到 CLEAR_FAULT 成功为止；未标定是一种状态，不占故障位。
 */
static uint8_t Comm_State(void)
{
  if (Servo_GetFault() != 0U) { return YP_STATE_FAULT; }
#if (CFG_COMMISSION != 0U)
  if (Commission_BlocksDrive() != 0U) { return YP_STATE_CALIBRATING; }
#endif
  return (s_calibrated != 0U) ? YP_STATE_RUNNING : YP_STATE_DISABLED;
}

/**
 * @brief 出现新的故障位或警告位时置位事件，由 Comm_Process 主动上报一帧状态。
 */
static void Comm_SyncFault(void)
{
  const uint16_t fault = Servo_GetFault();
  const uint8_t warning = Servo_GetWarning();

  if (((uint16_t)(fault & (uint16_t)~s_fault_seen) != 0U) ||
      ((uint8_t)(warning & (uint8_t)~s_warning_seen) != 0U))
  {
    s_fault_event = 1U;
  }
  s_fault_seen = fault;
  s_warning_seen = warning;
}

static int32_t Comm_FloatToI32(float x, float lsb)
{
  const float scaled = x / lsb;
  return (int32_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

static int16_t Comm_FloatToI16(float x, float lsb)
{
  const int32_t v = Comm_FloatToI32(x, lsb);
  if (v > 32767)
  {
    return (int16_t)32767;
  }
  if (v < -32768)
  {
    return (int16_t)-32768;
  }
  return (int16_t)v;
}

static uint16_t Comm_FloatToU16(float x, float lsb)
{
  const int32_t v = Comm_FloatToI32(x, lsb);
  if (v < 0)
  {
    return 0U;
  }
  if (v > 65535)
  {
    return 65535U;
  }
  return (uint16_t)v;
}

static uint8_t Comm_ReservedZero(const uint8_t *p, uint8_t offset)
{
  uint8_t i;
  for (i = offset; i < 8U; i++)
  {
    if (p[i] != 0U)
    {
      return 0U;
    }
  }
  return 1U;
}

static void Comm_SendRaw(uint32_t id, const uint8_t data[8])
{
  (void)Can_Send(id, data);
}

static void Comm_FlushRx(void)
{
  CanFrame_t dump;

  while (Can_PopRx(&dump) != 0U)
  {
  }
}

static void Comm_CacheSend(uint32_t id, uint8_t cmd, uint8_t seq, const uint8_t data[8])
{
  uint8_t i;
  s_last_cmd = cmd;
  s_last_seq = seq;
  s_have_cache = 1U;
  s_cache_id = id;
  for (i = 0U; i < 8U; i++)
  {
    s_cache_data[i] = data[i];
  }
  Comm_SendRaw(id, data);
}

/**
 * @brief 主机重发同一序号时，只对重复执行会多出副作用的命令回放缓存应答。
 *
 * DISABLE、CLEAR_FAULT、设置类和查询类命令每次都执行：安全命令不能被吞掉，查询要拿到新值。
 * @return 1 表示已回放，调用方不再执行。
 */
static uint8_t Comm_ReplayIfDup(uint8_t cmd, uint8_t seq)
{
  const uint8_t once = (cmd == YP_CMD_SET_ZERO) || (cmd == YP_CMD_SET_NODE_ID) ||
                       (cmd == YP_CMD_SAVE_USER_PARAMS);
  if ((once != 0U) && (s_have_cache != 0U) && (s_last_cmd == cmd) && (s_last_seq == seq))
  {
    Comm_SendRaw(s_cache_id, s_cache_data);
    return 1U;
  }
  return 0U;
}

static uint32_t Comm_Nid(void)
{
  return (uint32_t)Node_GetId();
}

static void Comm_SendAckArg(uint8_t cmd, uint8_t seq, uint8_t result, uint8_t arg)
{
  uint8_t data[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
  data[0] = cmd;
  data[1] = seq;
  data[2] = result;
  data[3] = Comm_State();
  Le_Put16(&data[4], Servo_GetFault());
  data[6] = arg;
  Comm_CacheSend(YP_CAN_ACK + Comm_Nid(), cmd, seq, data);
}

static void Comm_SendAck(uint8_t cmd, uint8_t seq, uint8_t result)
{
  Comm_SendAckArg(cmd, seq, result, 0U);
}

/**
 * @brief GET_DEVICE_INFO。基本页 Byte4..7 是板卡号、能力、固件主次版本；扩展页 Byte4 是扩展能力。
 */
static void Comm_SendDeviceInfo(uint8_t seq, uint8_t page)
{
  uint8_t data[8] = {YP_CMD_GET_DEVICE_INFO, seq, YP_RES_OK, 0U, 0U, 0U, 0U, 0U};
  data[3] = Comm_State();
  if (page == YP_DEVICE_INFO_EXT)
  {
    data[4] = (uint8_t)(CFG_MULTIAXIS ? YP_XCAP_SYNC : 0U);
  }
  else
  {
    data[4] = (uint8_t)BOARD_ID;
    data[5] = (uint8_t)((BOARD_HAS_ENCODER2 ? YP_CAP_ENCODER2 : 0U) |
                        (BOARD_HAS_CURRENT_SENSE ? YP_CAP_CURRENT : 0U) |
                        (CFG_FACTORY_TEST ? YP_CAP_FACTORY : 0U) |
                        (BOARD_CURRENT_CONTROL_SUPPORTED ? YP_CAP_CURRENT_LOOP : 0U) |
                        YP_CAP_CONTROL_EXT | YP_CAP_POSITION_WARN |
                        (Adc_TempSensorPresent() ? YP_CAP_TEMP_SENSOR : 0U) |
                        (CFG_COMMISSION ? YP_CAP_COMMISSION : 0U));
    data[6] = (uint8_t)CFG_FW_MAJOR;
    data[7] = (uint8_t)CFG_FW_MINOR;
  }
  Comm_CacheSend(YP_CAN_ACK + Comm_Nid(), YP_CMD_GET_DEVICE_INFO, seq, data);
}

static void Comm_BuildStatus(uint8_t data[8])
{
  int32_t vbus_raw;
  float temp_c = 0.0f;
  uint8_t i;

  for (i = 0U; i < 8U; i++)
  {
    data[i] = 0U;
  }
  data[0] = Comm_State();
  Le_Put16(&data[1], Servo_GetFault());
  vbus_raw = Comm_FloatToI32(Adc_GetVbusVolts(), YP_VBUS_LSB);
  if (vbus_raw < 0)
  {
    vbus_raw = 0;
  }
  if (vbus_raw > 65535)
  {
    vbus_raw = 65535;
  }
  Le_Put16(&data[3], (uint16_t)vbus_raw);
  if (Servo_GetTemperature(&temp_c) != 0U)
  {
    Le_Put16(&data[5], (uint16_t)Comm_FloatToI16(temp_c, YP_TEMP_LSB));
  }
  data[7] = (uint8_t)(Servo_GetWarning() & YP_STATUS_WARN_MASK);
  data[7] |= (uint8_t)((Servo_GetCtrlMode() & YP_STATUS_MODE_MASK) << YP_STATUS_MODE_SHIFT);
  data[7] |= (uint8_t)((Servo_GetInnerLoop() & 1U) << YP_STATUS_INNER_SHIFT);
}

static void Comm_SendStatus(uint8_t seq)
{
  uint8_t data[8];
  Comm_BuildStatus(data);
  Comm_CacheSend(YP_CAN_STATUS + Comm_Nid(), YP_CMD_GET_STATUS, seq, data);
}

/**
 * @brief 故障事件：不经过重发缓存，直接发一帧与 GET_STATUS 应答相同的状态帧。
 */
static void Comm_SendFaultEvent(void)
{
  uint8_t data[8];
  Comm_BuildStatus(data);
  Comm_SendRaw(YP_CAN_STATUS + Comm_Nid(), data);
}

/**
 * @brief 关桥并清掉保持的实时目标，状态仍为 RUNNING，收到新实时命令后恢复输出。
 */
static void Comm_Disable(void)
{
#if CFG_MULTIAXIS
  MultiAxis_Stop();
#endif
#if (CFG_COMMISSION != 0U)
  Commission_Abort();
#endif
  const ServoMode_t previous = Servo_PauseForFlash();
  Servo_ResumeAfterFlash(previous);
  s_mode_cleared_rt = 1U;
}

/**
 * @brief 应答 GET_CURRENT_STATE。电流帧只在被请求时发送，不随运动反馈上报。
 */
static void Comm_SendCurrent(uint8_t seq)
{
  ServoTelemetry_t tel;
  uint8_t data[8];
  Servo_GetTelemetry(&tel);
  Le_Put16(&data[0], (uint16_t)Comm_FloatToI16(tel.id, YP_CURRENT_LSB));
  Le_Put16(&data[2], (uint16_t)Comm_FloatToI16(tel.iq, YP_CURRENT_LSB));
  Le_Put16(&data[4], (uint16_t)Comm_FloatToI16(tel.iq_ref, YP_CURRENT_LSB));
  Le_Put16(&data[6], (uint16_t)Comm_FloatToI16(tel.vq, YP_VOLT_PU_LSB));
  Comm_CacheSend(YP_CAN_CURRENT + Comm_Nid(), YP_CMD_GET_CURRENT_STATE, seq, data);
}

static void Comm_SendDriveDiagnostic(uint8_t seq)
{
  ServoDriveDiagnostic_t diagnostic;
  uint8_t data[8];
  Servo_GetDriveDiagnostic(&diagnostic);
  Le_Put16(&data[0], diagnostic.encoder_raw);
  Le_Put16(&data[2], (uint16_t)Comm_FloatToI16(diagnostic.vd, YP_VOLT_PU_LSB));
  Le_Put16(&data[4], (uint16_t)Comm_FloatToI16(diagnostic.vq, YP_VOLT_PU_LSB));
  Le_Put16(&data[6], diagnostic.encoder_rejected);
  Comm_CacheSend(YP_CAN_DRIVE_DIAG + Comm_Nid(), YP_CMD_GET_DRIVE_DIAG, seq, data);
}

static void Comm_SendCurrentConfig(uint8_t page, uint8_t seq)
{
  uint8_t data[8] = {page, seq, 0U, 0U, 0U, 0U, 0U, 0U};
  if (page == 0U)
  {
    Le_Put16(&data[2], Comm_FloatToU16(CFG_I_LIMIT_A, YP_CURRENT_LSB));
    Le_Put16(&data[4], Comm_FloatToU16(CFG_V_LIMIT, YP_VOLT_PU_LSB));
#if (CFG_COMMISSION != 0U)
    Le_Put16(&data[6], Comm_FloatToU16(Commission_CurrentBandwidth(), 1.0f));
#else
    Le_Put16(&data[6], Comm_FloatToU16(CFG_CUR_BW_HZ, 1.0f));
#endif
  }
  else if (page == 1U)
  {
    float kp, ki;
    Servo_GetCurrentGains(&kp, &ki);
    Le_Put16(&data[2], Comm_FloatToU16(kp, YP_CUR_KP_LSB));
    Le_Put16(&data[4], Comm_FloatToU16(ki, YP_CUR_KI_LSB));
    Le_Put16(&data[6], (uint16_t)CFG_PWM_HZ);
  }
  else if (page == 2U)
  {
    Le_Put16(&data[2], Comm_FloatToU16(CFG_MOTOR_KT_NM_A, YP_KT_LSB));
    Le_Put16(&data[4], Comm_FloatToU16(CFG_GEAR_RATIO, YP_GEAR_LSB));
    data[6] = BOARD_CURRENT_CONTROL_SUPPORTED ? 1U : 0U; /* Dedicated signed mA command. */
    data[YP_CURRENT_CONFIG_TORQUE_EXP_BYTE] = (uint8_t)CFG_TORQUE_EXP;
  }
  Comm_CacheSend(YP_CAN_CURRENT_CONFIG + Comm_Nid(), YP_CMD_GET_CURRENT_CONFIG, seq, data);
}

static void Comm_SendFeedback(void)
{
  ServoTelemetry_t tel;
  uint8_t data[8];

  Servo_GetTelemetry(&tel);
  Le_Put32(&data[0], (uint32_t)Comm_FloatToI32(tel.p_act, YP_POS_LSB));
  Le_Put16(&data[4], (uint16_t)Comm_FloatToI16(tel.v_act, YP_VEL_LSB));
  /* 运控指令对应的输出轴力矩，不是实测转矩。 */
  Le_Put16(&data[6], (uint16_t)Comm_FloatToI16(Cfg_PuToNm(tel.t_ref), CFG_TORQUE_LSB));
  Comm_SendRaw(YP_CAN_FB + Comm_Nid(), data);
}

static uint8_t Comm_ParseMotion(const uint8_t *d, float *p, float *v, float *ff)
{
  const float vel = (float)((int16_t)Le_Get16(&d[4])) * YP_VEL_LSB;

  *p = (float)(int32_t)Le_Get32(&d[0]) * YP_POS_LSB;
  *v = Foc_Clamp(vel, CFG_VEL_CMD_MIN, CFG_VEL_CMD_MAX);
  *ff = Foc_Clamp(Cfg_NmToPu((float)((int16_t)Le_Get16(&d[6])) * CFG_TORQUE_LSB),
                 -1.0f, 1.0f);
  return 1U;
}

static uint8_t Comm_ParseVelocity(const uint8_t *d, float *v)
{
  const float vel = (float)(int32_t)Le_Get32(&d[0]) * YP_VEL_LSB;

  if (Comm_ReservedZero(d, 4U) == 0U)
  {
    return 0U;
  }
  *v = Foc_Clamp(vel, CFG_VEL_CMD_MIN, CFG_VEL_CMD_MAX);
  return 1U;
}

static uint8_t Comm_ParsePosition(const uint8_t *d, float *p, float *vmax)
{
  const float max_vel = (float)Le_Get32(&d[4]) * YP_VEL_LSB;

  *p = (float)(int32_t)Le_Get32(&d[0]) * YP_POS_LSB;
  *vmax = Foc_Clamp(max_vel, 0.0f, CFG_VEL_CMD_MAX);
  return 1U;
}

static void Comm_HandleGains(const uint8_t *d)
{
  const uint8_t mode = d[0];
  const uint8_t seq = d[1];
  const uint16_t kp_raw = Le_Get16(&d[2]);
  const uint16_t ki_raw = Le_Get16(&d[4]);
  const uint16_t kd_raw = Le_Get16(&d[6]);
  float kp;
  float ki;
  float kd;

  if (mode > YP_MODE_POSITION)
  {
    Comm_SendAck(YP_CMD_SET_GAINS, seq, YP_RES_OUT_OF_RANGE);
    return;
  }

  if (mode == YP_MODE_MOTION)
  {
    if (ki_raw != 0U)
    {
      Comm_SendAck(YP_CMD_SET_GAINS, seq, YP_RES_OUT_OF_RANGE);
      return;
    }
    kp = Cfg_NmToPu((float)kp_raw * CFG_KP_LSB);
    kd = Cfg_NmToPu((float)kd_raw * CFG_KD_LSB);
    if ((!(CFG_MOTOR_KT_NM_A > 0.0f) && ((kp_raw != 0U) || (kd_raw != 0U))) ||
        (kp < CFG_KP_MIN) || (kp > CFG_KP_MAX) || (kd < CFG_KD_MIN) || (kd > CFG_KD_MAX))
    {
      Comm_SendAck(YP_CMD_SET_GAINS, seq, YP_RES_OUT_OF_RANGE);
      return;
    }
    Servo_SetGains(kp, kd);
  }
  else if (mode == YP_MODE_VELOCITY)
  {
    if (kd_raw != 0U)
    {
      Comm_SendAck(YP_CMD_SET_GAINS, seq, YP_RES_OUT_OF_RANGE);
      return;
    }
    kp = (float)kp_raw * YP_KP_LSB_VEL;
    ki = (float)ki_raw * YP_KI_LSB_VEL;
    if ((kp > CFG_KP_VEL_MAX) || (ki > CFG_KI_VEL_MAX))
    {
      Comm_SendAck(YP_CMD_SET_GAINS, seq, YP_RES_OUT_OF_RANGE);
      return;
    }
    Servo_SetVelocityGains(kp, ki);
  }
  else
  {
    kp = (float)kp_raw * YP_KP_LSB_POS;
    ki = (float)ki_raw * YP_KI_LSB_POS;
    kd = (float)kd_raw * YP_KD_LSB_POS;
    if ((kp > CFG_KP_POS_MAX) || (ki > CFG_KI_POS_MAX) || (kd > CFG_KD_POS_MAX))
    {
      Comm_SendAck(YP_CMD_SET_GAINS, seq, YP_RES_OUT_OF_RANGE);
      return;
    }
    Servo_SetPositionGains(kp, ki, kd);
  }
  Comm_SendAck(YP_CMD_SET_GAINS, seq, YP_RES_OK);
}

static void Comm_SendGainsReply(uint8_t seq, uint8_t mode,
                                float kp, float ki, float kd,
                                float kp_lsb, float ki_lsb, float kd_lsb)
{
  uint8_t data[8];

  data[0] = mode;
  data[1] = seq;
  Le_Put16(&data[2], Comm_FloatToU16(kp, kp_lsb));
  Le_Put16(&data[4], Comm_FloatToU16(ki, ki_lsb));
  Le_Put16(&data[6], Comm_FloatToU16(kd, kd_lsb));
  Comm_CacheSend(YP_CAN_GAINS + Comm_Nid(), YP_CMD_GET_GAINS, seq, data);
}

static void Comm_HandleGetGains(const uint8_t *d)
{
  const uint8_t seq = d[1];
  const uint8_t mode = d[2];
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;

  if ((mode > YP_MODE_POSITION) || (Comm_ReservedZero(d, 3U) == 0U))
  {
    Comm_SendAck(YP_CMD_GET_GAINS, seq, YP_RES_OUT_OF_RANGE);
    return;
  }

  if (mode == YP_MODE_MOTION)
  {
    Servo_GetGains(&kp, &kd);
    Comm_SendGainsReply(seq, mode, Cfg_PuToNm(kp), 0.0f, Cfg_PuToNm(kd),
                        CFG_KP_LSB, CFG_KP_LSB, CFG_KD_LSB);
  }
  else if (mode == YP_MODE_VELOCITY)
  {
    Servo_GetVelocityGains(&kp, &ki);
    Comm_SendGainsReply(seq, mode, kp, ki, 0.0f, YP_KP_LSB_VEL, YP_KI_LSB_VEL, CFG_KD_LSB);
  }
  else
  {
    Servo_GetPositionGains(&kp, &ki, &kd);
    Comm_SendGainsReply(seq, mode, kp, ki, kd, YP_KP_LSB_POS, YP_KI_LSB_POS, YP_KD_LSB_POS);
  }
}

static void Comm_HandleSaveUserParams(uint8_t seq)
{
  float vel_kp = 0.0f;
  float vel_ki = 0.0f;
  float pos_kp = 0.0f;
  float pos_ki = 0.0f;
  float pos_kd = 0.0f;
  uint8_t ok;
  ServoMode_t previous;

  Servo_GetVelocityGains(&vel_kp, &vel_ki);
  Servo_GetPositionGains(&pos_kp, &pos_ki, &pos_kd);
  previous = Servo_PauseForFlash();
#if (CFG_COMMISSION != 0U)
  if (Commission_OwnsGains())
  {
    ok = Commission_SaveGains();
  }
  else
#endif
  {
    Can_StopForFlash();
    ok = CaliNv_SaveUserGains(Node_GetId(), Servo_GetInnerLoop(),
                              Comm_FloatToU16(vel_kp, YP_KP_LSB_VEL),
                              Comm_FloatToU16(vel_ki, YP_KI_LSB_VEL),
                              Comm_FloatToU16(pos_kp, YP_KP_LSB_POS),
                              Comm_FloatToU16(pos_ki, YP_KI_LSB_POS),
                              Comm_FloatToU16(pos_kd, YP_KD_LSB_POS));
    Can_Restart();
    Adc_RefreshVbus();
  }
  Servo_ResumeAfterFlash(previous);
  Comm_FlushRx();
  s_drop_pending_rt = 1U;
  Comm_SendAck(YP_CMD_SAVE_USER_PARAMS, seq,
               (ok != 0U) ? YP_RES_OK : YP_RES_INTERNAL_ERROR);
}

static void Comm_HandleMgmt(const uint8_t *d)
{
  const uint8_t cmd = d[0];
  const uint8_t seq = d[1];

  if (Comm_ReplayIfDup(cmd, seq) != 0U)
  {
    return;
  }

  switch (cmd)
  {
    case YP_CMD_DISABLE:
      if (Comm_ReservedZero(d, 2U) == 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Comm_Disable();
      Comm_SendAck(cmd, seq, YP_RES_OK);
      break;

    case YP_CMD_GET_FEEDBACK:
      if (Comm_ReservedZero(d, 2U) == 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Comm_SendFeedback();
      break;

    case YP_CMD_SET_ZERO:
      if (Comm_ReservedZero(d, 2U) == 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      if (Servo_GetFault() != 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_FAULT_ACTIVE);
        break;
      }
      if ((s_calibrated == 0U) || ((Servo_GetWarning() & SERVO_WARN_ABS_UNKNOWN) != 0U))
      {
        /** 多圈位置没建立时存下的零点，重启后会落到别的圈上。 */
        Comm_SendAck(cmd, seq, YP_RES_INVALID_STATE);
        break;
      }
      {
        uint8_t ok;
        const ServoMode_t previous = Servo_PauseForFlash();
        Servo_SetZero();
        Can_StopForFlash();
        ok = CaliNv_SaveMtZero(Servo_GetZeroMotor(), Node_GetId());
        Can_Restart();
        Adc_RefreshVbus();
        Servo_ResumeAfterFlash(previous);
        Comm_FlushRx();
        s_drop_pending_rt = 1U;
        Comm_SendAck(cmd, seq, (ok != 0U) ? YP_RES_OK : YP_RES_INTERNAL_ERROR);
      }
      break;

    case YP_CMD_CLEAR_FAULT:
      if (Comm_ReservedZero(d, 2U) == 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      if (Servo_GetFault() != 0U)
      {
        if (Servo_ClearFault() == 0U)
        {
          Comm_SendAck(cmd, seq, YP_RES_FAULT_ACTIVE);
          break;
        }
        Servo_SetMode(SERVO_IDLE);
        Pwm_DisableOutputs();
        if (s_calibrated != 0U) { Servo_ResumeAfterFlash(SERVO_RUN); }
        Comm_FlushRx();
        s_drop_pending_rt = 1U;
      }
      Comm_SendAck(cmd, seq, YP_RES_OK);
      break;

    case YP_CMD_SET_INNER_LOOP:
      if ((d[2] > YP_INNER_LOOP_CURRENT) || (Comm_ReservedZero(d, 3U) == 0U))
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      if ((Comm_State() != YP_STATE_RUNNING) ||
          ((d[2] == YP_INNER_LOOP_CURRENT) &&
           ((BOARD_CURRENT_CONTROL_SUPPORTED == 0U) || (Adc_CurrentSenseReady() == 0U))))
      {
        Comm_SendAck(cmd, seq, YP_RES_INVALID_STATE);
        break;
      }
      {
        const ServoMode_t previous = Servo_PauseForFlash();
        Servo_SetInnerLoop(d[2]);
#if (CFG_COMMISSION != 0U)
        Commission_ApplyControl();
#endif
        Servo_ResumeAfterFlash(previous);
      }
      s_mode_cleared_rt = 1U;
      Comm_SendAckArg(cmd, seq, YP_RES_OK, d[2]);
      break;

    case YP_CMD_SET_CMD_TIMEOUT:
      if ((Comm_ReservedZero(d, 4U) == 0U) ||
          (Servo_SetCommandLease(Le_Get16(&d[2])) == 0U))
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Comm_SendAck(cmd, seq, YP_RES_OK);
      break;

    case YP_CMD_SET_MODE:
      if ((d[2] > YP_MODE_POSITION) || (Comm_ReservedZero(d, 3U) == 0U))
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      if (Servo_GetFault() != 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_INVALID_STATE);
        break;
      }
      Servo_SetCtrlMode(d[2]);
      s_mode_cleared_rt = 1U;
      Comm_SendAck(cmd, seq, YP_RES_OK);
      break;

    case YP_CMD_SET_NODE_ID:
      if ((d[2] < CFG_NODE_ID_MIN) || (d[2] > CFG_NODE_ID_MAX) ||
          (Comm_ReservedZero(d, 3U) == 0U))
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Servo_HoldPosition();
      if (Node_ApplyAndReset(d[2]) == 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_INTERNAL_ERROR);
        break;
      }
      Comm_SendAckArg(cmd, seq, YP_RES_OK, d[2]);
      break;

    case YP_CMD_GET_DEVICE_INFO:
      if ((d[2] > YP_DEVICE_INFO_EXT) || (Comm_ReservedZero(d, 3U) == 0U))
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Comm_SendDeviceInfo(seq, d[2]);
      break;

    case YP_CMD_SAVE_USER_PARAMS:
      if (Comm_ReservedZero(d, 2U) == 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Comm_HandleSaveUserParams(seq);
      break;

    case YP_CMD_GET_GAINS:
      Comm_HandleGetGains(d);
      break;

    case YP_CMD_GET_STATUS:
      if (Comm_ReservedZero(d, 2U) == 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Comm_SendStatus(seq);
      break;

    case YP_CMD_GET_CURRENT_CONFIG:
      if ((d[2] > 2U) || (Comm_ReservedZero(d, 3U) == 0U))
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Comm_SendCurrentConfig(d[2], seq);
      break;

    case YP_CMD_GET_CURRENT_STATE:
      if (Comm_ReservedZero(d, 2U) == 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Comm_SendCurrent(seq);
      break;

    case YP_CMD_GET_DRIVE_DIAG:
      if (Comm_ReservedZero(d, 2U) == 0U)
      {
        Comm_SendAck(cmd, seq, YP_RES_OUT_OF_RANGE);
        break;
      }
      Comm_SendDriveDiagnostic(seq);
      break;

    default:
      Comm_SendAck(cmd, seq, YP_RES_INVALID_COMMAND);
      break;
  }
}

void Comm_Init(uint8_t cali_ok)
{
  s_calibrated = cali_ok;
  s_have_cache = 0U;
  s_drop_pending_rt = 0U;
  s_mode_cleared_rt = 0U;
  s_fault_event = 0U;
  s_fault_seen = 0U;
  s_warning_seen = 0U;
}

void Comm_Process(void)
{
  CanFrame_t frame;
  uint8_t have_rt = 0U;
  float iq_amps = 0.0f;
  float p_set = 0.0f;
  float v_set = 0.0f;
  float t_ff = 0.0f;
  float v_max = 0.0f;
  const uint32_t nid = Comm_Nid();

  Comm_SyncFault();
  while (Can_PopRx(&frame) != 0U)
  {
    Comm_SyncFault();
#if CFG_MULTIAXIS
    if (frame.id == YP_CAN_MGMT + nid && frame.data[0] >= YP_SY_OP_CAPS && frame.data[0] <= YP_SY_OP_LIMITS)
    {
#if CFG_COMMISSION
      if (Commission_BlocksDrive()) { have_rt = 0U; continue; }
#endif
      MultiAxis_Command(frame.data, (uint8_t)nid, s_calibrated);
      have_rt = 0U;
      continue;
    }
    if (MultiAxis_Busy() &&
        !((frame.id == YP_CAN_MGMT + nid || frame.id == YP_CAN_BROADCAST) &&
          frame.data[0] == YP_CMD_DISABLE))
    { have_rt = 0U; continue; }
#endif
#if (CFG_COMMISSION != 0U)
    if (frame.id == YP_CAN_MGMT + nid &&
        frame.data[0] >= YP_CM_OP_INFO && frame.data[0] <= YP_CM_OP_PROFILE)
    {
      if (Commission_Handle(frame.data, nid, s_calibrated))
      {
        s_calibrated = 1U;
      }
      have_rt = 0U;
      continue;
    }
    if (Commission_BlocksDrive() &&
        !((frame.id == YP_CAN_MGMT + nid || frame.id == YP_CAN_BROADCAST) &&
          frame.data[0] == YP_CMD_DISABLE))
    {
      have_rt = 0U;
      continue;
    }
#endif
    if (frame.id == (YP_CAN_MOTION + nid))
    {
      float p;
      float v;
      float ff;
      if ((Servo_GetCtrlMode() == YP_MODE_MOTION) && (Comm_ParseMotion(frame.data, &p, &v, &ff) != 0U))
      {
        p_set = p;
        v_set = v;
        t_ff = ff;
        have_rt = YP_MODE_MOTION + 1U;
      }
    }
    else if (frame.id == (YP_CAN_IQ_CMD + nid))
    {
      const int16_t ma = (int16_t)Le_Get16(frame.data);
      if (Servo_GetCtrlMode() == YP_MODE_MOTION && Servo_GetInnerLoop() == YP_INNER_LOOP_CURRENT &&
          Comm_ReservedZero(frame.data, 2U) && abs((int)ma) <= (int)(CFG_I_MAX_A * 1000.0f))
      {
        iq_amps = (float)ma * YP_CURRENT_LSB;
        have_rt = COMM_RT_DIRECT_IQ;
      }
    }
    else if (frame.id == (YP_CAN_VEL + nid))
    {
      float v;
      if ((Servo_GetCtrlMode() == YP_MODE_VELOCITY) && (Comm_ParseVelocity(frame.data, &v) != 0U))
      {
        v_set = v;
        have_rt = YP_MODE_VELOCITY + 1U;
      }
    }
    else if (frame.id == (YP_CAN_POS + nid))
    {
      float p;
      float vmax;
      if ((Servo_GetCtrlMode() == YP_MODE_POSITION) && (Comm_ParsePosition(frame.data, &p, &vmax) != 0U))
      {
        p_set = p;
        v_max = vmax;
        have_rt = YP_MODE_POSITION + 1U;
      }
    }
    else if (frame.id == (YP_CAN_GAINS + nid))
    {
      Comm_HandleGains(frame.data);
    }
    else if (frame.id == (YP_CAN_MGMT + nid))
    {
      Comm_HandleMgmt(frame.data);
      if (s_mode_cleared_rt != 0U)
      {
        s_mode_cleared_rt = 0U;
        have_rt = 0U;
      }
    }
    else if ((frame.id == YP_CAN_BROADCAST) && (frame.data[0] == YP_CMD_DISABLE) &&
             (Comm_ReservedZero(frame.data, 2U) != 0U))
    {
      /** @brief 广播停止不回 ACK，否则全部节点会同时应答。 */
      Comm_Disable();
      s_mode_cleared_rt = 0U;
      have_rt = 0U;
    }
  }

  Comm_SyncFault();
  if (s_fault_event != 0U)
  {
    s_fault_event = 0U;
    Comm_SendFaultEvent();
  }

  if (s_drop_pending_rt != 0U)
  {
    s_drop_pending_rt = 0U;
    have_rt = 0U;
  }
  if (have_rt == 0U)
  {
    return;
  }
  if (Comm_State() != YP_STATE_RUNNING)
  {
    return;
  }
  if (Servo_GetMode() != SERVO_RUN)
  {
    return;
  }

  if (have_rt == (YP_MODE_MOTION + 1U))
  {
    Servo_SetMotion(p_set, v_set, t_ff);
  }
  else if (have_rt == COMM_RT_DIRECT_IQ)
  {
    Servo_SetDirectIq(iq_amps);
  }
  else if (have_rt == (YP_MODE_VELOCITY + 1U))
  {
    Servo_SetVelocityCmd(v_set);
  }
  else
  {
    Servo_SetPositionCmd(p_set, v_max);
  }
  Servo_RenewCommandLease();
  Comm_SendFeedback();
}

uint8_t Comm_IsCalibrated(void) { return s_calibrated; }
