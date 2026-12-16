#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adc.h"
#include "board.h"
#include "cali.h"
#include "cali_nv.h"
#include "can.h"
#include "comm.h"
#include "config.h"
#include "debug.h"
#include "encoder.h"
#include "foc_vernier.h"
#include "mt6701.h"
#include "node.h"
#include "nv_flash.h"
#include "pwm.h"
#include "servo.h"

/**
 * 双编码器板的游标与 MT6701 帧解析测试。
 *
 * 伺服、校准、通信、NV 打包都是产品代码，只替换硬件边界。机械模型是一根电机轴
 * 通过板卡配置的齿对带动第二编码器。第二编码器有固定装配偏差和齿隙，开环时转子跟随
 * 电角度，电压探测时匀速转动，闭环时由测试直接给定转角。
 */
#define TWO_PI_D   (6.283185307179586)
#define TEETH1     ((double)CFG_VERNIER_TEETH1)
#define TEETH2     ((double)CFG_VERNIER_TEETH2)
#define TURN       ((float)TWO_PI_D)

static unsigned s_checks;
static uint32_t s_tick, s_pwm_steps;
static uint8_t s_pwm_on, s_enc1_ok, s_enc2_ok, s_enc2_glitch_frames;
static double s_motor, s_gear, s_bias_index, s_backlash_index, s_sensor_sign = 1.0;
static double s_inl1_index, s_inl2_index;
static unsigned s_enc2_fast_fail_every, s_enc2_fast_reads;
static float s_previous_elec;
static ServoMode_t s_previous_mode;
static uint8_t s_flash[2][64], s_seq;
static CanFrame_t s_rx[4], s_tx[16];
static unsigned s_rx_read, s_rx_count, s_tx_count;

#define CHECK(x) do { ++s_checks; if (!(x)) { \
  fprintf(stderr, "FAIL line %d at %lu ms: %s\n", __LINE__, (unsigned long)s_tick, #x); \
  exit(1); } } while (0)
#define NEAR(x, y, e) CHECK(fabs((double)(x) - (double)(y)) < (double)(e))

static double Wrap01(double x) { return x - floor(x); }

/** 齿隙：第二编码器的齿轮只有被推到间隙边缘才跟着走。 */
static void Mech(double motor)
{
  const double backlash = s_backlash_index * TWO_PI_D / TEETH1;
  s_motor = motor;
  if (s_gear < motor - backlash) { s_gear = motor - backlash; }
  if (s_gear > motor + backlash) { s_gear = motor + backlash; }
}
/**
 * s_sensor_sign 为 -1 时两个编码器的计数方向都与电角度正方向相反，校准应得到 encoder_dir = -1。
 * s_inl1_index、s_inl2_index 是两个编码器每圈两次的非线性，按它在圈号上造成的摆幅给出。
 */
static uint16_t Raw1(void)
{
  double u = Wrap01(s_sensor_sign * s_motor / TWO_PI_D);
  u = Wrap01(u + ((s_inl1_index / TEETH1) * sin(2.0 * TWO_PI_D * u)));
  return (uint16_t)(u * (double)ENCODER_CPR);
}
static uint16_t Raw2(void)
{
  double v = Wrap01((s_bias_index / TEETH2) - ((TEETH1 / TEETH2) * (s_sensor_sign * s_gear / TWO_PI_D)));
  v = Wrap01(v + ((s_inl2_index / TEETH2) * sin(2.0 * TWO_PI_D * v)));
  return (uint16_t)(v * (double)ENCODER_CPR);
}

uint32_t Board_IrqLock(void) { return 0U; }
void Board_IrqUnlock(uint32_t mask) { (void)mask; }
uint32_t Board_GetTickMs(void) { return s_tick; }
void Board_LedSet(uint8_t on) { (void)on; }

static void PwmStep(void)
{
  const ServoMode_t mode = Servo_GetMode();
  const float elec = Servo_GetOpenloopElec();
  if ((s_pwm_on != 0U) && (mode == SERVO_OPENLOOP) && (s_previous_mode == SERVO_OPENLOOP))
  {
    Mech(s_motor + (double)(Foc_WrapAngleToPi(elec - s_previous_elec) / (float)CFG_POLE_PAIRS));
  }
  else if ((s_pwm_on != 0U) && (mode == SERVO_VOLTAGE))
  {
    ServoTelemetry_t tel;
    Servo_GetTelemetry(&tel);
    if (tel.vq > 0.0f) { Mech(s_motor + (double)CFG_PWM_DT_S); }
  }
  s_previous_mode = mode;
  s_previous_elec = elec;
  if ((s_pwm_steps++ % (CFG_PWM_HZ / CFG_CTRL_HZ)) == 0U) { Servo_OnCtrlIsr(); }
  Servo_OnPwmIsr();
}
void Board_DelayMs(uint32_t ms)
{
  for (uint32_t m = 0U; m < ms; ++m)
  {
    for (uint32_t p = 0U; p < CFG_PWM_HZ / 1000U; ++p) { PwmStep(); }
    s_tick++;
    /** 与固件主循环一样，每毫秒跑一次板温监测和补定圈。 */
    Servo_Service();
  }
}

void Encoder_Init(void) {}
uint8_t Encoder_ReadRawFast(uint16_t *raw) { *raw = Raw1(); return s_enc1_ok; }
uint8_t Encoder_ReadFrame(uint16_t *raw, uint8_t *status)
{
  *raw = Raw1();
  if (status != NULL) { *status = 0U; }
  return s_enc1_ok;
}
/** s_enc2_fast_fail_every 不为 0 时每隔这么多次读坏一帧，模拟被 PWM 中断打断的传输。 */
uint8_t Encoder2_ReadRawFast(uint16_t *raw)
{
  *raw = Raw2();
  if ((s_enc2_fast_fail_every != 0U) && ((++s_enc2_fast_reads % s_enc2_fast_fail_every) == 0U))
  {
    return 0U;
  }
  return s_enc2_ok;
}
uint8_t Encoder2_ReadFrame(uint16_t *raw, uint8_t *status)
{
  *raw = Raw2();
  if (s_enc2_glitch_frames != 0U)
  {
    /** 正好差一个圈号：解出来是相邻的一圈，余数看上去完全正常。 */
    s_enc2_glitch_frames--;
    *raw = (uint16_t)((*raw + (ENCODER_CPR / CFG_VERNIER_TEETH2)) % ENCODER_CPR);
  }
  if (status != NULL) { *status = 0U; }
  return s_enc2_ok;
}
uint8_t Adc_ReadPhaseCurrents(float *a, float *b) { *a = *b = 0.0f; return 1U; }
float Adc_GetVbusVolts(void) { return 24.0f; }
uint8_t Adc_CurrentSenseReady(void) { return 1U; }
void Adc_SetCurrentZeroTracking(uint8_t allowed) { (void)allowed; }
void Adc_Service(void) {}
void Adc_RefreshVbus(void) {}
uint8_t Adc_TempSensorPresent(void) { return 0U; }
uint8_t Adc_GetTempRaw(uint16_t *raw) { (void)raw; return 0U; }
void Pwm_ApplyDuty(float a, float b, float c) { (void)a; (void)b; (void)c; }
void Pwm_ApplyDutyEarly(float a, float b, float c) { Pwm_ApplyDuty(a, b, c); }
void Pwm_EnableOutputs(void) { s_pwm_on = 1U; }
void Pwm_DisableOutputs(void) { s_pwm_on = 0U; }
void CtrlTimer_Start(void) {}
void Can_Service(void) {}
void Can_StopForFlash(void) {}
void Can_Restart(void) {}
uint8_t Can_Send(uint32_t id, const uint8_t data[8])
{
  /** 校准期间的进度帧很多，只留最近一批。 */
  if (s_tx_count == 16U) { s_tx_count = 0U; }
  s_tx[s_tx_count].id = id;
  memcpy(s_tx[s_tx_count++].data, data, 8U);
  return 1U;
}
uint8_t Can_PopRx(CanFrame_t *frame)
{
  if (s_rx_read == s_rx_count) { return 0U; }
  *frame = s_rx[s_rx_read++];
  return 1U;
}
uint8_t Node_GetId(void) { return 1U; }
uint8_t Node_ApplyAndReset(uint8_t id) { (void)id; return 1U; }
void Dbg_Printf(const char *fmt, ...) { (void)fmt; }
void NvFlash_ReadSlot(NvArea_t area, uint8_t slot, uint32_t offset, void *dst, uint32_t len)
{
  if (area != NV_AREA_CALI) { memset(dst, 0xff, len); return; }
  CHECK(slot < 2U && offset + len <= sizeof(s_flash[0]));
  memcpy(dst, s_flash[slot] + offset, len);
}
uint8_t NvFlash_WriteSlot(NvArea_t area, uint8_t slot, const void *data, uint32_t len)
{
  CHECK(s_pwm_on == 0U);
  CHECK(area == NV_AREA_CALI && slot < 2U && len <= sizeof(s_flash[0]));
  memset(s_flash[slot], 0xff, sizeof(s_flash[slot]));
  memcpy(s_flash[slot], data, len);
  return 1U;
}

static void Begin(void) { s_rx_read = s_rx_count = s_tx_count = 0U; }
static void Mgmt(uint8_t cmd)
{
  Begin();
  s_rx[0].id = YP_CAN_MGMT + 1U;
  memset(s_rx[0].data, 0, 8U);
  s_rx[0].data[0] = cmd;
  s_rx[0].data[1] = ++s_seq;
  s_rx_count = 1U;
  Comm_Process();
  CHECK(s_tx_count > 0U);
}
/** 电机端相对零点的角度。 */
static double PosMotor(void)
{
  ServoTelemetry_t tel;
  Servo_GetTelemetry(&tel);
  return (double)tel.p_act * (double)CFG_GEAR_RATIO;
}
/** 以给定的每周期步长把转子拖到目标角度。 */
static void MoveTo(double target, double step)
{
  while (fabs(target - s_motor) > step)
  {
    Mech(s_motor + ((target > s_motor) ? step : -step));
    PwmStep();
  }
  Mech(target);
  PwmStep();
}
static void Run(unsigned ms) { Board_DelayMs(ms); }
static void PowerOn(double motor, double bias, double backlash)
{
  s_tick = s_pwm_steps = 0U;
  s_pwm_on = s_enc2_glitch_frames = 0U;
  s_enc1_ok = s_enc2_ok = 1U;
  s_bias_index = bias;
  s_backlash_index = backlash;
  s_inl1_index = s_inl2_index = 0.0;
  s_enc2_fast_fail_every = 0U;
  s_motor = s_gear = motor;
  s_previous_elec = 0.0f;
  s_previous_mode = SERVO_IDLE;
  Foc_VernierSetOffset(0.0f);
  Servo_Init();
  PwmStep();
}
static void Boot(void)
{
  const uint8_t ok = Cali_Start();
  CHECK(ok == 1U);
  Comm_Init(ok);
  Begin();
}

/** 组一帧合法的 MT6701 SSI 数据。 */
static void MtFrame(uint16_t angle, uint8_t status, uint8_t out[3])
{
  const uint32_t data18 = ((uint32_t)angle << 4U) | status;
  const uint32_t frame = (data18 << 6U) | Mt6701_CalcCrc6(data18);
  out[0] = (uint8_t)(frame >> 16U);
  out[1] = (uint8_t)(frame >> 8U);
  out[2] = (uint8_t)frame;
}

static void TestMt6701Frame(void)
{
  static const uint8_t zero[3] = {0U, 0U, 0U};
  static const uint8_t ones[3] = {0xFFU, 0xFFU, 0xFFU};
  Mt6701_Link_t link = {0U, 0U};
  uint8_t frame[3];
  uint16_t angle = 0x1234U;
  uint8_t status = 0xAAU;

  /** 角度 0、状态 0 的合法帧就是全零。 */
  MtFrame(0U, 0U, frame);
  CHECK(memcmp(frame, zero, 3U) == 0);
  /** 上电阶段还没有读到过有效角度，全零帧不采信。 */
  CHECK(Mt6701_Decode(&link, zero, &angle, &status) == 0U);
  CHECK(Mt6701_Decode(&link, ones, &angle, &status) == 0U);
  CHECK(angle == 0x1234U);

  MtFrame(8000U, 5U, frame);
  CHECK(Mt6701_Decode(&link, frame, &angle, &status) == 1U);
  CHECK(angle == 8000U && status == 5U);
  /** 远离零点时的全零帧是数据线故障。 */
  CHECK(Mt6701_Decode(&link, zero, &angle, 0) == 0U);
  frame[2] ^= 1U;
  CHECK(Mt6701_Decode(&link, frame, &angle, 0) == 0U);
  MtFrame((uint16_t)(MT6701_ZERO_WINDOW + 1U), 0U, frame);
  CHECK(Mt6701_Decode(&link, frame, &angle, 0) == 1U);
  CHECK(Mt6701_Decode(&link, zero, &angle, 0) == 0U);

  /** 紧邻零点（两侧）时全零帧是角度 0。 */
  MtFrame((uint16_t)MT6701_ZERO_WINDOW, 0U, frame);
  CHECK(Mt6701_Decode(&link, frame, &angle, 0) == 1U);
  CHECK(Mt6701_Decode(&link, zero, &angle, &status) == 1U);
  CHECK(angle == 0U && status == 0U);
  CHECK(Mt6701_Decode(&link, zero, &angle, 0) == 1U);
  MtFrame((uint16_t)(MT6701_CPR - MT6701_ZERO_WINDOW), 0U, frame);
  CHECK(Mt6701_Decode(&link, frame, &angle, 0) == 1U);
  CHECK(Mt6701_Decode(&link, zero, &angle, 0) == 1U);

  /** 原故障：0.26 rad/s 过零时零点这一格连续读到 4 次，现在每次都有效。 */
  for (int count = 6; count >= -6; --count)
  {
    const uint16_t raw = (uint16_t)((count + (int)MT6701_CPR) % (int)MT6701_CPR);
    MtFrame(raw, 0U, frame);
    for (unsigned repeat = 0U; repeat < 4U; ++repeat)
    {
      CHECK(Mt6701_Decode(&link, frame, &angle, 0) == 1U);
      CHECK(angle == raw);
    }
  }
}

static void TestVernierDecode(void)
{
  float abs_rad = 0.0f;

  for (int which = 0; which < 2; ++which)
  {
    const double bias = (which == 0) ? 0.3 : -0.55;
    s_backlash_index = 0.15;
    s_bias_index = bias;
    Foc_VernierSetOffset((float)bias);
    s_motor = s_gear = 0.0;
    for (int dir = 1; dir >= -1; dir -= 2)
    {
      for (unsigned step = 0U; step < CFG_VERNIER_TEETH2 * 16U; ++step)
      {
        const double turns = (dir > 0) ? ((double)step / 16.0) + 0.01 : TEETH2 - ((double)step / 16.0) - 0.01;
        Mech(turns * TWO_PI_D);
        CHECK(Foc_VernierRawAbs(Raw1(), Raw2(), &abs_rad) == 1U);
        NEAR(abs_rad, turns * TWO_PI_D, 0.002);
      }
    }
    /**
     * 不扣零偏时，装配偏差叠加齿隙：余数 0.45 解不出；
     * 余数 -0.7 会被当成相邻一圈的 0.3 而通过检查，这就是实机整圈跳变的来源。
     */
    Foc_VernierSetOffset(0.0f);
    if (which == 0)
    {
      Mech(5.0 * TWO_PI_D);
      Mech(5.25 * TWO_PI_D);
      CHECK(Foc_VernierRawAbs(Raw1(), Raw2(), &abs_rad) == 0U);
    }
    else
    {
      Mech(5.5 * TWO_PI_D);
      Mech(5.25 * TWO_PI_D);
      CHECK(Foc_VernierRawAbs(Raw1(), Raw2(), &abs_rad) == 1U);
      const double wrong_turns = (TEETH1 < TEETH2) ? 4.25 : 6.25;
      NEAR(abs_rad, wrong_turns * TWO_PI_D, 0.002);
    }
  }
  Foc_VernierSetOffset(0.0f);
}

/* The motor code is exact here, including both encoder counts bordering each
 * motor revolution. The auxiliary code is generated from the physical mesh. */
static void TestVernierTurnBoundaries(void)
{
  static const uint16_t codes[] = {0U, 1U, ENCODER_CPR - 1U};
  for (unsigned turn = 0U; turn < CFG_VERNIER_TEETH2; ++turn)
  {
    for (unsigned i = 0U; i < sizeof(codes) / sizeof(codes[0]); ++i)
    {
      const double motor = (double)turn + (double)codes[i] / (double)ENCODER_CPR;
      const double aux = Wrap01(-motor * TEETH1 / TEETH2);
      const uint16_t raw2 = (uint16_t)(aux * (double)ENCODER_CPR);
      float decoded = 0.0f;
      CHECK(Foc_VernierRawAbs(codes[i], raw2, &decoded) == 1U);
      NEAR(decoded, motor * TWO_PI_D, 0.00005);
    }
  }
}

static void StoredAlignment(int8_t offset)
{
  CaliNvData_t calibration = {0};
  calibration.pole_pairs = CFG_POLE_PAIRS;
  calibration.encoder_dir = (int8_t)s_sensor_sign;
  calibration.closed_loop_dir = 1;
  calibration.enc2_offset_valid = 1U;
  calibration.enc2_offset_raw = offset;
  calibration.node_id = 1U;
  CHECK(CaliNv_Save(&calibration));
}

/** 载入已有游标零偏后，掉电重启按离零点最近取角。 */
static void TestCalibrationAndSeed(void)
{
  CaliNvData_t nv;
  double zero;

  memset(s_flash, 0xff, sizeof(s_flash));
  PowerOn((5.0 * TWO_PI_D) + 1.0, 0.3, 0.1);
  StoredAlignment(77);
  Boot();
  CHECK(CaliNv_Load(&nv) == 1U);
  CHECK(nv.enc2_offset_valid == 1U);
  NEAR((double)nv.enc2_offset_raw / 256.0, 0.3, 0.03);
  NEAR(Foc_VernierGetOffset(), (double)nv.enc2_offset_raw / 256.0, 1.0e-6);
  CHECK(nv.encoder_dir == (int8_t)s_sensor_sign);
  CHECK(Servo_GetMode() == SERVO_RUN);
  CHECK(Servo_GetWarning() == 0U);
  NEAR(PosMotor(), s_motor, 0.01);

  /** 零点设在游标周期接缝前 0.1 圈。 */
  MoveTo(30.9 * TWO_PI_D, 0.3);
  Mgmt(0x03U);
  CHECK(s_tx[0].data[0] == 0x03U && s_tx[0].data[2] == 0U);
  zero = s_motor;
  NEAR(PosMotor(), 0.0, 0.002);
  CHECK(CaliNv_Load(&nv) == 1U);
  CHECK(nv.enc2_offset_valid == 1U);

  static const double offsets[] = {0.3, -0.3, 15.0, -15.0};
  for (unsigned i = 0U; i < sizeof(offsets) / sizeof(offsets[0]); ++i)
  {
    const double target = zero + (offsets[i] * TWO_PI_D);
    PowerOn(target, 0.3, 0.1);
    Run(15U);
    Boot();
    CHECK(Servo_GetWarning() == 0U);
    NEAR(PosMotor(), offsets[i] * TWO_PI_D, 0.01);
  }
  /** 已知限制：离零点超过半个游标周期，重启后落到另一侧的等价位置。 */
  PowerOn(zero + (16.0 * TWO_PI_D), 0.3, 0.1);
  Run(15U);
  Boot();
  NEAR(PosMotor(), -15.0 * TWO_PI_D, 0.01);

  /** 上电头几次读到相邻圈，随后恢复：多次表决不会把错的那一圈定下来。 */
  PowerOn(zero + (2.25 * TWO_PI_D), 0.3, 0.1);
  Run(15U);
  s_enc2_glitch_frames = 3U;
  Boot();
  CHECK(s_enc2_glitch_frames == 0U);
  CHECK(Servo_GetWarning() == 0U);
  NEAR(PosMotor(), 2.25 * TWO_PI_D, 0.01);
}

/**
 * 运行中不再读第二编码器：即使游标会解成相邻一圈，累计位置也不改写、不报游标警告。
 * YH_JM 常用范围（零点两侧各约 1 圈输出轴）远小于游标唯一区间，上电定圈一次就够。
 */
static void TestRuntimeNoMonitor(void)
{
  const double zero = 30.9 * TWO_PI_D;

  PowerOn(zero + 1.0, 0.3, 0.1);
  Run(15U);
  Boot();
  NEAR(PosMotor(), 1.0, 0.01);

  MoveTo(zero + 20.0, 0.002);
  MoveTo(zero - 20.0, 0.002);
  NEAR(PosMotor(), -20.0, 0.01);
  CHECK(Servo_GetWarning() == 0U);

  s_bias_index = 1.3;
  MoveTo(s_motor + 2.0, 0.002);
  NEAR(PosMotor(), s_motor - zero, 0.01);
  CHECK(Servo_GetWarning() == 0U);
  Begin();
  Comm_Process();
  CHECK(s_tx_count == 0U);
}

/** 上电定圈失败：置警告、拒绝存零点；关桥且无指令时由游标补定圈。 */
static void TestSeedFailure(void)
{
  const double zero = 30.9 * TWO_PI_D;

  PowerOn(zero + (3.2 * TWO_PI_D), 0.3, 0.1);
  s_enc2_ok = 0U;
  Run(15U);
  Boot();
  CHECK((Servo_GetWarning() & SERVO_WARN_ABS_UNKNOWN) != 0U);
  CHECK(Servo_GetMode() == SERVO_RUN);
  /** 退路只保证落在零点所在的那一圈。 */
  NEAR(PosMotor(), 0.2 * TWO_PI_D, 0.01);
  Comm_Process();
  CHECK(s_tx_count == 1U);
  CHECK(s_tx[0].id == YP_CAN_STATUS + 1U);
  CHECK((s_tx[0].data[7] & SERVO_WARN_ABS_UNKNOWN) != 0U);
  Mgmt(0x03U);
  CHECK(s_tx[0].data[0] == 0x03U && s_tx[0].data[2] == 0x02U);

  /** 有指令在执行时不补定圈，避免位置在闭环里跳变。 */
  Servo_SetGains(0.0f, 0.0f);
  Servo_SetMotion(0.0f, 0.0f, 0.0f);
  s_enc2_ok = 1U;
  Run(50U);
  CHECK(s_pwm_on != 0U);
  CHECK((Servo_GetWarning() & SERVO_WARN_ABS_UNKNOWN) != 0U);
  NEAR(PosMotor(), 0.2 * TWO_PI_D, 0.01);

  Mgmt(0x02U);
  CHECK(s_pwm_on == 0U);
  /** 主循环每毫秒读一次，连续 20 次一致才补。 */
  Run(10U);
  CHECK((Servo_GetWarning() & SERVO_WARN_ABS_UNKNOWN) != 0U);
  Run(15U);
  CHECK((Servo_GetWarning() & SERVO_WARN_ABS_UNKNOWN) == 0U);
  NEAR(PosMotor(), 3.2 * TWO_PI_D, 0.01);
  Mgmt(0x03U);
  CHECK(s_tx[0].data[2] == 0U);
  NEAR(PosMotor(), 0.0, 0.002);
}

/**
 * 定圈失败后的补定圈只在主循环读第二编码器：连续读坏只是延迟补定，
 * 不会另置警告；解不出圈号会打断一致计数。
 */
static void TestLateSeedResilience(void)
{
  const double zero = (30.9 + 3.2) * TWO_PI_D;

  PowerOn(zero + (2.2 * TWO_PI_D), 0.75, 0.0);
  Run(15U);
  Boot();
  CHECK(Servo_GetWarning() == SERVO_WARN_ABS_UNKNOWN);
  s_enc2_ok = 0U;
  Run(50U);
  CHECK(Servo_GetWarning() == SERVO_WARN_ABS_UNKNOWN);

  s_enc2_ok = 1U;
  s_bias_index = 0.3;
  s_enc2_glitch_frames = 5U;
  Run(10U);
  CHECK(Servo_GetWarning() == SERVO_WARN_ABS_UNKNOWN);
  Run(30U);
  CHECK(Servo_GetWarning() == 0U);
  NEAR(PosMotor(), 2.2 * TWO_PI_D, 0.01);
}

/** 数一遍 31 圈正反各走一趟，有多少个位置解不出、多少个位置解错圈。 */
static void CountDecode(unsigned *rejected, unsigned *wrong)
{
  float abs_rad = 0.0f;

  *rejected = 0U;
  *wrong = 0U;
  s_motor = s_gear = 0.0;
  for (int dir = 1; dir >= -1; dir -= 2)
  {
    for (unsigned step = 0U; step < CFG_VERNIER_TEETH2 * 32U; ++step)
    {
      const double turns = (dir > 0) ? ((double)step / 32.0) + 0.01 : TEETH2 - ((double)step / 32.0) - 0.01;
      Mech(turns * TWO_PI_D);
      if (Foc_VernierRawAbs(Raw1(), Raw2(), &abs_rad) == 0U)
      {
        (*rejected)++;
      }
      else if (fabs((double)abs_rad - (s_sensor_sign * turns * TWO_PI_D) -
                    (TEETH2 * TWO_PI_D * floor(0.5 - (s_sensor_sign * 0.5)))) > 0.1)
      {
        (*wrong)++;
      }
    }
  }
}

/**
 * 实机 YH_JM 测到的情况：固定偏差约 0.36 个圈号，圈号小数每圈摆动两次、幅度约 0.24，
 * 正反转相差约 0.06。校准要扫满一整圈才能把零偏定在摆动的正中间。
 */
static void TestNonlinearity(void)
{
  CaliNvData_t nv;
  unsigned rejected;
  unsigned wrong;

  memset(s_flash, 0xff, sizeof(s_flash));
  PowerOn((2.4 * TWO_PI_D) + 1.0, 0.36, 0.03);
  s_inl1_index = s_inl2_index = 0.12;
  StoredAlignment(92);
  Boot();
  CHECK(CaliNv_Load(&nv) == 1U);
  CHECK(nv.enc2_offset_valid == 1U);
  NEAR((double)nv.enc2_offset_raw / 256.0, 0.36, 0.04);
  CHECK(Servo_GetMode() == SERVO_RUN);
  CHECK(Servo_GetWarning() == 0U);

  /** 修正后 31 圈内每个位置都解得出，也都解对。 */
  CountDecode(&rejected, &wrong);
  CHECK(rejected == 0U);
  CHECK(wrong == 0U);
  /** 不修正时同样的位置里有一批解成了相邻一圈，这就是实机整圈跳变的来源。 */
  Foc_VernierSetOffset(0.0f);
  CountDecode(&rejected, &wrong);
  CHECK(wrong > 0U);

}

/** 旧记录没有零偏标志时按 0 加载；重新校准失败的零偏不会留下旧值。 */
static void TestNvCompatibility(void)
{
  CaliNvData_t nv;
  CaliNvData_t in;

  CHECK(CaliNv_Load(&nv) == 1U);
  CHECK(nv.enc2_offset_valid == 1U);
  in = nv;
  in.enc2_offset_valid = 0U;
  in.enc2_offset_raw = 55;
  CHECK(CaliNv_Save(&in) == 1U);
  CHECK(CaliNv_Load(&nv) == 1U);
  CHECK(nv.enc2_offset_valid == 0U && nv.enc2_offset_raw == 0);
  in.enc2_offset_valid = 1U;
  in.enc2_offset_raw = -128;
  CHECK(CaliNv_Save(&in) == 1U);
  CHECK(CaliNv_SaveUserGains(1U, YP_INNER_LOOP_CURRENT, 16U, 80U, 1400U, 0U, 0U) == 1U);
  CHECK(CaliNv_Load(&nv) == 1U);
  CHECK(nv.enc2_offset_valid == 1U && nv.enc2_offset_raw == -128);
  CHECK(nv.user_gains_valid == 1U && nv.user_gains_inner_loop == YP_INNER_LOOP_CURRENT);
  CHECK(nv.vel_kp_raw == 16U && nv.pos_kp_raw == 1400U);
}

/** JM2 的位置命令、闭环反馈和 CAN 反馈均用最终输出轴弧度。 */
static void TestJm2PositionScale(void)
{
  const int32_t targets[] = {7500, -7500, 60000};
  memset(s_flash, 0xff, sizeof(s_flash));
  PowerOn(0.0, 0.0, 0.0);
  StoredAlignment(0);
  Boot();
  Servo_SetCtrlMode(YP_MODE_POSITION);
  for (unsigned i = 0U; i < sizeof(targets) / sizeof(targets[0]); ++i)
  {
    ServoTelemetry_t tel;
    const double output = (double)targets[i] * 0.0001;
    /* 从两级传动独立算出电机转角。6 rad 需要连续跟踪超过 31 圈。 */
    MoveTo(output * (30.0 / 7.0) * 8.0, 0.005);
    Begin();
    s_rx[0] = (CanFrame_t){.id = YP_CAN_POS + 1U, .data = {0U, 0U, 0U, 0U, 10U}};
    for (unsigned j = 0U; j < 4U; ++j)
      s_rx[0].data[j] = (uint8_t)((uint32_t)targets[i] >> (8U * j));
    s_rx_count = 1U;
    Comm_Process();
    Servo_GetTelemetry(&tel);
    NEAR(tel.p_set, output, 1e-5);
    NEAR(tel.p_act, output, 1e-5);
    CHECK(s_tx_count == 1U && s_tx[0].id == YP_CAN_FB + 1U);
    CHECK(memcmp(s_tx[0].data, s_rx[0].data, 4U) == 0);
    Mgmt(YP_CMD_DISABLE);
  }
}

int main(void)
{
  TestMt6701Frame();
  TestVernierDecode();
  TestVernierTurnBoundaries();
  for (int sign = 1; sign >= -1; sign -= 2)
  {
    s_sensor_sign = (double)sign;
    if (BOARD_ID == YP_BOARD_YH_JM2) { TestJm2PositionScale(); }
    TestCalibrationAndSeed();
    TestRuntimeNoMonitor();
    TestSeedFailure();
    TestLateSeedResilience();
    TestNvCompatibility();
    TestNonlinearity();
  }
  printf("PASS: %u vernier and MT6701 checks\n", s_checks);
  return 0;
}
