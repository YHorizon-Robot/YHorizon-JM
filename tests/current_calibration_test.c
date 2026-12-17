#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adc.h"
#include "board.h"
#include "cali.h"
#include "commission.h"
#include "can.h"
#include "comm.h"
#include "node.h"
#include "nv_flash.h"
#include "config.h"
#include "encoder.h"
#include "profile_image.h"
#include "protect.h"
#include "pwm.h"
#include "servo.h"

/* 鐩存帴杩涘叆绗?6 姝ワ紝娉ㄥ叆妯℃嫙鐨勭數娴佸拰鐢靛帇锛屼娇鐢ㄥ疄闄呯殑婵€鍔变笌姹傝В浠ｇ爜銆?*/
#include "../firmware/App/pipeline.c"

static unsigned checks, writes;
static uint32_t ticks;
static uint8_t pwm, current_ready, bad_current, interrupted_write;
static uint8_t current_zero_ready = 1U;
static uint8_t reply[8];
static uint8_t flash[2][2048];
static uint8_t metadata[2][2048];
static float supply;
static float current_a, current_b;

#define CHECK(x) do { ++checks; if (!(x)) { \
  fprintf(stderr, "commissioning line %d at %lu ms: %s\n", __LINE__, (unsigned long)ticks, #x); \
  exit(1); } } while (0)

uint32_t Board_IrqLock(void) { return 0U; }
void Board_IrqUnlock(uint32_t mask) { (void)mask; }
uint32_t Board_GetTickMs(void) { return ticks; }
void Board_DelayMs(uint32_t ms)
{
  while (ms-- != 0U)
  {
    for (unsigned p = 0; p < CFG_PWM_HZ / 1000U; ++p) { Servo_OnPwmIsr(); }
    ++ticks;
  }
}
static void Simulate(unsigned ms)
{
  while (ms-- != 0U)
  {
    Board_DelayMs(1);
    Commission_Service();
  }
}

uint8_t Encoder_ReadRawFast(uint16_t *raw) { *raw = 100U; return 1U; }
uint8_t Encoder_ReadFrame(uint16_t *raw, uint8_t *status)
{
  if (status) { *status = 0U; }
  return Encoder_ReadRawFast(raw);
}
#if BOARD_HAS_ENCODER2
/* Static motor position for protocol/storage tests. Mechanical vernier motion
   and gear backlash are exercised independently by vernier_test.c. */
uint8_t Encoder2_ReadRawFast(uint16_t *raw)
{
  const float auxiliary = Foc_WrapAngle0To2Pi(-100.0f * FOC_TWO_PI /
      (float)ENCODER_CPR * (float)CFG_VERNIER_TEETH1 / (float)CFG_VERNIER_TEETH2);
  *raw = (uint16_t)(auxiliary * (float)ENCODER_CPR / FOC_TWO_PI);
  return 1U;
}
uint8_t Encoder2_ReadFrame(uint16_t *raw, uint8_t *status)
{
  if (status) { *status = 0U; }
  return Encoder2_ReadRawFast(raw);
}
#endif
uint8_t Adc_ReadPhaseCurrents(float *a, float *b)
{
  *a = current_a;
  *b = current_b;
  return bad_current ? 2U : 1U;
}
float Adc_GetVbusVolts(void) { return supply; }
uint8_t Adc_CurrentSenseReady(void) { return current_ready; }
float Adc_CurrentSampleDelaySeconds(void) { return 0.0f; }
void Adc_SetCurrentZeroTracking(uint8_t allowed) { (void)allowed; }
uint8_t Adc_CurrentZeroReady(void) { return current_zero_ready; }
void Adc_Service(void) {}
void Adc_RefreshVbus(void) {}
void Adc_GetLastPhaseRaw(uint16_t *a, uint16_t *b)
{
  if (a) { *a = 2048U; }
  if (b) { *b = 2048U; }
}
static float adc_offset[2] = {2048.0f, 2048.0f};
void Adc_GetCurrentOffset(float *a, float *b)
{
  if (a) { *a = adc_offset[0]; }
  if (b) { *b = adc_offset[1]; }
}
void Adc_SetCurrentOffset(float a, float b)
{
  adc_offset[0] = a;
  adc_offset[1] = b;
}
uint8_t Adc_TempSensorPresent(void) { return 0U; }
uint8_t Adc_GetTempRaw(uint16_t *raw) { (void)raw; return 0U; }

void Pwm_ApplyDuty(float a, float b, float c) { (void)a; (void)b; (void)c; }
void Pwm_ApplyDutyEarly(float a, float b, float c) { Pwm_ApplyDuty(a, b, c); }
void Pwm_EnableOutputs(void) { pwm = 1U; }
void Pwm_DisableOutputs(void) { pwm = 0U; }
void CtrlTimer_Start(void) {}
void Can_StopForFlash(void) { CHECK(!pwm); }
void Can_Restart(void) {}
static CanFrame_t request;
static uint8_t pending;
#ifdef TEST_YH_JM
static unsigned fold_events;
#endif
uint8_t Node_GetId(void) { return 1U; }
uint8_t Node_ApplyAndReset(uint8_t id) { (void)id; return 0U; }
uint8_t Can_PopRx(CanFrame_t *out)
{
  if (!pending) { return 0U; }
  *out = request;
  pending = 0U;
  return 1U;
}
static float DriveFrame(uint32_t base, uint16_t word)
{
  ServoTelemetry_t telemetry;
  request = (CanFrame_t){.id = base + 1U, .data = {(uint8_t)word, (uint8_t)(word >> 8)}};
  pending = 1U;
  Comm_Process();
  Servo_OnCtrlIsr();
  Simulate(5);
  Servo_GetTelemetry(&telemetry);
  return telemetry.iq_ref;
}
uint8_t Can_Send(uint32_t id, const uint8_t data[8])
{
#ifdef TEST_YH_JM
  if (id == YP_CAN_STATUS + 1U)
  {
    CHECK(data[0] == YP_STATE_RUNNING && data[1] == 0U && data[2] == 0U);
    CHECK((data[7] & YP_STATUS_WARN_MASK) == YP_WARN_CURRENT_LIMIT);
    ++fold_events;
    return 1U;
  }
#endif
  CHECK(id == YP_CAN_COMMISSION + 1U || id == YP_CAN_ACK + 1U || id == YP_CAN_FB + 1U ||
        id == YP_CAN_CURRENT_CONFIG + 1U);
  memcpy(reply, data, sizeof(reply));
  return 1U;
}
void Dbg_Printf(const char *fmt, ...) { (void)fmt; }
void NvFlash_ReadSlot(NvArea_t area, uint8_t slot, uint32_t offset, void *data, uint32_t size)
{
  CHECK(slot < 2U && offset <= 2048U && size <= 2048U - offset);
  memcpy(data, (area == NV_AREA_CALI ? metadata[slot] : flash[slot]) + offset, size);
}

uint8_t NvFlash_WriteSlot(NvArea_t area, uint8_t slot, const void *data, uint32_t size)
{
  CHECK(!pwm && slot < 2U && size <= 2048U);
  if (area == NV_AREA_CALI)
  {
    if (interrupted_write) { return 0U; }
    memset(metadata[slot], 0xff, sizeof(metadata[slot]));
    memcpy(metadata[slot], data, size);
    return 1U;
  }
  ++writes;
  memset(flash[slot], 0xff, sizeof(flash[slot]));
  memcpy(flash[slot], data, interrupted_write ? size / 2U : size);
  return !interrupted_write;
}

static void Frame(uint8_t op, uint8_t a, uint8_t b, uint32_t val, uint8_t calibrated)
{
  const uint8_t request[8] = {op, 12U, a, b, (uint8_t)val,
                             (uint8_t)(val >> 8), (uint8_t)(val >> 16), (uint8_t)(val >> 24)};
  (void)Commission_Handle(request, 1, calibrated);
  CHECK(reply[1] == 12U);
}

static uint16_t ReplyWord(unsigned byte)
{
  return (uint16_t)((uint16_t)reply[byte] | ((uint16_t)reply[byte + 1U] << 8));
}

static void Begin(uint8_t calibrated)
{
  uint16_t sweep_mv = 1500U;
  Frame(0x30, 0, 0, 0, calibrated);
  CHECK(reply[0] == 0x30);
  if (reply[4] & 8U)
  {
    Frame(0x30, 4, 0, 0, calibrated);
    CHECK(reply[0] == 0x30);
    sweep_mv = ReplyWord(2);
  }
  Frame(0x37, 0, 0, 0, calibrated);
  CHECK(reply[0] == 0x37);
  Frame(0x31, 1, 1, (21UL << 16) | sweep_mv, calibrated);
  CHECK(reply[0] == 0x31);
}

static void Status(void) { Frame(0x32, 21, 0, 0, 0); }

static void Reboot(void)
{
  pwm = 0;
  supply = 24.0f;
  current_a = current_b = 0.0f;
  current_ready = 1;
  current_zero_ready = 1U;
  bad_current = 0;
  Servo_Init();
  Commission_Init();
  Simulate(20);
}

static void TestGuards(void)
{
  Reboot();
  CHECK(!Cali_Start());
  CHECK(Servo_GetMode() == SERVO_IDLE && !pwm);

  Begin(0);
  Simulate(30);
  CHECK(pwm);
  Simulate(390);
  Status();
  CHECK(reply[2] == 4 && reply[6] == 6 && !pwm && !writes);
  CHECK(Commission_BlocksDrive());
  Frame(0x34, 0, 0, 0, 0);
  CHECK(!Commission_BlocksDrive());

  current_ready = 0;
  Begin(0);
  Simulate(20);
  Status();
  CHECK(reply[2] == 4 && reply[6] == 5 && !pwm && !writes);
  Frame(0x34, 0, 0, 0, 0);

  current_ready = 1;
  Begin(0);
  Simulate(15);
  CHECK(pwm);
  bad_current = 1;
  Simulate(1);
  Status();
  CHECK(Servo_GetFault() == SERVO_FAULT_CURRENT_SENSE);
  CHECK(reply[2] == 4 && reply[6] == 5 && !pwm && !writes);
}

static uint32_t Bits(float x)
{
  uint32_t value;
  memcpy(&value, &x, sizeof(value));
  return value;
}

static uint32_t ByteCrc(const void *data, size_t len)
{
  const uint8_t *bytes = data;
  uint32_t value = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; ++i)
  {
    value ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      value = (value >> 1) ^ (0xEDB88320UL & (0U - (value & 1U)));
  }
  return ~value;
}

static uint32_t Crc(const uint32_t words[PROFILE_WORDS])
{
  return ByteCrc(words, PROFILE_WORDS * sizeof(*words));
}

static void ReadStage(uint32_t w[PROFILE_WORDS], uint8_t calibrated)
{
  Frame(0x37, 0, 0, 0, calibrated);
  CHECK(reply[0] == 0x37);
  for (unsigned i = 0; i < PROFILE_WORDS; ++i)
  {
    Frame(0x35, (uint8_t)i, 0, 0, calibrated);
    CHECK(reply[0] == 0x35);
    w[i] = (uint32_t)reply[2] | ((uint32_t)reply[3] << 8U) |
        ((uint32_t)reply[4] << 16U) | ((uint32_t)reply[5] << 24U);
  }
}

static void StageAlignment(float angle, uint8_t calibrated, uint32_t *crc)
{
  uint32_t w[PROFILE_WORDS];
  ReadStage(w, calibrated);
  w[0] = 8U;
  w[6] = 0x0001FF00UL | CFG_POLE_PAIRS;
  w[7] = Bits(angle);
  Frame(0x36, 0, 0, w[0], calibrated);
  Frame(0x36, 6, 0, w[6], calibrated);
  Frame(0x36, 7, 0, w[7], calibrated);
  *crc = Crc(w);
}

static void TestStorage(void)
{
  uint32_t crc;
  Reboot();
  StageAlignment(0.55f, 0U, &crc);
  Frame(0x37, 1, 0, crc ^ 1U, 0);
  CHECK(reply[0] == 0xb7 && !writes);
  Frame(0x37, 1, 0, crc, 0);
  CHECK(reply[0] == 0x37 && writes == 1 && !pwm);
  CHECK(Servo_GetEncoder()->electrical_offset_rad == 0.55f);

  StageAlignment(0.72f, 1U, &crc);
  interrupted_write = 1;
  Frame(0x37, 1, 0, crc, 1);
  CHECK(reply[0] == 0xb7 && reply[2] == 8 && writes == 1 && !pwm);
  Reboot();
  CHECK(Cali_Start() && !pwm);
  CHECK(Servo_GetEncoder()->direction == -1 && Servo_GetEncoder()->electrical_offset_rad == 0.55f);
}

static void TestHarmonicProfile(void)
{
  uint32_t w[PROFILE_WORDS];
  const unsigned saved = writes;
  Reboot();
  CHECK(Cali_Start());
  Simulate(1U);
  const Foc_Encoder_t *enc = Servo_GetEncoder();
  const float base = Foc_EncoderGetElectrical(enc);
  const float raw = Foc_EncoderGetLastRaw(enc);
  const float zero = Servo_GetZeroMotor();
  const float correction = (float)(enc->direction * enc->pole_pairs) * 0.03f * cosf(2.0f * raw);

  Frame(0x30, 5U, 0, 0, 1U);
  CHECK(reply[0] == 0x30 && ReplyWord(2) == 0x4345U && ReplyWord(4) == 0x3248U && ReplyWord(6) == 50U);
  ReadStage(w, 1U);
  CHECK(w[13] == 0U && w[14] == 0U && w[15] == 0U);
  w[15] = 1U;
  Frame(0x36, 15, 0, w[15], 1U);
  Frame(0x37, 1, 0, Crc(w), 1U);
  CHECK(reply[0] == 0xb7 && reply[2] == 1U && writes == saved);

  w[13] = Bits(0.04f);
  w[14] = Bits(0.04f);
  w[15] = 0x32484345UL;
  Frame(0x36, 13, 0, w[13], 1U);
  Frame(0x36, 14, 0, w[14], 1U);
  Frame(0x36, 15, 0, w[15], 1U);
  Frame(0x37, 1, 0, Crc(w), 1U);
  CHECK(reply[0] == 0xb7 && reply[2] == 1U && writes == saved);
  w[13] = Bits(NAN);
  Frame(0x36, 13, 0, w[13], 1U);
  Frame(0x37, 1, 0, Crc(w), 1U);
  CHECK(reply[0] == 0xb7 && reply[2] == 1U && writes == saved);

  w[13] = Bits(0.0f);
  w[14] = Bits(0.03f);
  Frame(0x36, 13, 0, w[13], 1U);
  Frame(0x36, 14, 0, w[14], 1U);
  Frame(0x31, 6, 0, (21UL << 16) | 200U, 1U);
  CHECK(reply[0] == 0x31);
  Simulate(208U);
  {
    const ServoEncoderCorrection_t none = {0};
    ServoAlignment_t alignment;
    Servo_GetAlignment(&alignment);
    CHECK(pwm && !Servo_ApplyEncoderCorrection(&none) && !Servo_ApplyAlignment(&alignment));
  }
  CHECK(fabsf(Foc_WrapAngleToPi(Foc_EncoderGetElectrical(enc) - base) - correction) < 0.001f);
  Frame(0x34, 0, 0, 0, 1U);
  Simulate(1U);
  CHECK(fabsf(Foc_WrapAngleToPi(Foc_EncoderGetElectrical(enc) - base)) < 0.001f);
  CHECK(!pwm && writes == saved);

  Frame(0x37, 1, 0, Crc(w), 1U);
  CHECK(reply[0] == 0x37 && !pwm && writes == saved + 1U);
  Simulate(1U);
  CHECK(fabsf(Foc_WrapAngleToPi(Foc_EncoderGetElectrical(enc) - base) - correction) < 0.001f);
  Reboot();
  CHECK(Cali_Start());
  Simulate(1U);
  CHECK(fabsf(Foc_WrapAngleToPi(Foc_EncoderGetElectrical(enc) - base) - correction) < 0.001f);
  CHECK(Foc_EncoderGetLastRaw(enc) == raw && Servo_GetZeroMotor() == zero);

  ReadStage(w, 1U);
  CHECK(w[13] == Bits(0.0f) && w[14] == Bits(0.03f) && w[15] == 0x32484345UL);
  w[13] = w[14] = w[15] = 0U;
  for (unsigned i = 13U; i <= 15U; ++i) { Frame(0x36, (uint8_t)i, 0, w[i], 1U); }
  Frame(0x37, 1, 0, Crc(w), 1U);
  CHECK(reply[0] == 0x37 && !pwm && writes == saved + 2U);
  Simulate(1U);
  CHECK(fabsf(Foc_WrapAngleToPi(Foc_EncoderGetElectrical(enc) - base)) < 0.001f);
}

static void TestCoggingFollowsMotion(void)
{
  uint32_t words[PROFILE_WORDS];
  uint32_t crc;
  float motion;
  float velocity;
  float position;
  const unsigned saved = writes;

  interrupted_write = 0U;
  Reboot();
  Frame(0x37, 0, 0, 0, 0);
  CHECK(reply[0] == 0x37);
  for (unsigned i = 0; i < PROFILE_WORDS; ++i)
  {
    Frame(0x35, (uint8_t)i, 0, 0, 0);
    CHECK(reply[0] == 0x35);
    words[i] = (uint32_t)reply[2] | ((uint32_t)reply[3] << 8) |
        ((uint32_t)reply[4] << 16) | ((uint32_t)reply[5] << 24);
  }
  words[0] = 32U;
  for (unsigned i = 16U; i < PROFILE_TABLE_END; ++i) { words[i] = 250U | (250U << 16); }
  for (unsigned i = 0; i < PROFILE_WORDS; ++i) { Frame(0x36, (uint8_t)i, 0, words[i], 0); }
  crc = Crc(words);
  Frame(0x37, 1, 0, crc, 0);
  CHECK(reply[0] == 0x37 && writes == saved + 1U && !pwm);

  Servo_SetCtrlMode(SERVO_CTRL_MOTION);
  motion = Commission_Cogging(0U);
  Servo_SetCtrlMode(SERVO_CTRL_VELOCITY);
  velocity = Commission_Cogging(0U);
  Servo_SetCtrlMode(SERVO_CTRL_POSITION);
  position = Commission_Cogging(0U);
  CHECK(motion > 0.24f && motion < 0.26f);
  CHECK(velocity == motion && position == motion);

  Servo_SetCtrlMode(SERVO_CTRL_MOTION);
  Comm_Init(1U);
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  Servo_SetMode(SERVO_RUN);
  Servo_SetGains(0, 0);
  CHECK(DriveFrame(YP_CAN_MOTION, 0) == motion && pwm);
  CHECK(DriveFrame(YP_CAN_IQ_CMD, 0) == 0.0f && pwm);
  CHECK(DriveFrame(YP_CAN_MGMT, 2) == 0.0f && !pwm);
  Frame(0x31, 6, 0, (21UL << 16) | 200U, 1);
  CHECK(reply[0] == 0x31);
  Simulate(208);
  Status();
  CHECK(reply[2] == 2 && Commission_Cogging(0U) == 0.0f);
  Frame(0x34, 0, 0, 0, 1);
  Commission_Service();
  CHECK(Commission_Cogging(0U) == motion && !pwm);
}

static void SetZero(uint8_t seq, uint8_t expected_result)
{
  request = (CanFrame_t){.id = YP_CAN_MGMT + 1U, .data = {0x03, seq}};
  pending = 1U;
  Comm_Process();
  CHECK(reply[0] == 0x03 && reply[1] == seq && reply[2] == expected_result);
}

static void TestZero(void)
{
  CaliNvData_t saved;
  Reboot();
  CHECK(Cali_Start());
  Comm_Init(0U);
  SetZero(1U, 2U); /* INVALID_STATE锛氭湭鏍囧畾鐨勯浂鐐规病鏈夋剰涔夈€?*/
  Comm_Init(1U);
  CHECK(CaliNv_Load(&saved));
  const float before = saved.mt_zero_rad;
  interrupted_write = 1;
  SetZero(2U, 6U); /* INTERNAL_ERROR */
  CHECK(CaliNv_Load(&saved) && saved.mt_zero_rad == before);
  interrupted_write = 0;
  SetZero(3U, 0U);
  const float zero = Servo_GetZeroMotor();
  CHECK(CaliNv_Load(&saved) && saved.mt_zero_rad == zero && saved.node_id == Node_GetId());
  Reboot();
  CHECK(Cali_Start() && Servo_GetZeroMotor() == zero);
}

static void Test6006Voltages(void)
{
  /* The same YH-JM hardware formerly selected these defaults at 24 V. */
  const uint16_t legacy_mv[] = {4320U, 2200U, 4750U};
  Reboot();
  CHECK(Cali_Start() && !pwm);
  Frame(0x30, 0, 0, 0, 1);
  CHECK(reply[0] == 0x30 && (reply[4] & 8U));
  Frame(0x30, 4, 0, 0, 1);
  CHECK(reply[0] == 0x30);
  const uint16_t model_mv[] = {ReplyWord(2), ReplyWord(4), ReplyWord(6)};
  CHECK(model_mv[0] == 150U && model_mv[1] == 200U && model_mv[2] == 188U);

  Frame(0x37, 0, 0, 0, 1);
  CHECK(reply[0] == 0x37);
  for (unsigned i = 0; i < 3U; ++i)
  {
    const uint8_t kind = (uint8_t)(i + 1U); /* ENC, DIR, RES */
    const uint8_t variant = (i == 0U) ? 1U : 0U;
    Frame(0x31, kind, variant, (21UL << 16) | legacy_mv[i], 1);
    CHECK(reply[0] == 0xb1 && reply[2] == 3U); /* LIMIT */
    Simulate(5);
    CHECK(!pwm && !Commission_Active());
    Frame(0x31, kind, variant, (21UL << 16) | model_mv[i], 1);
    CHECK(reply[0] == 0x31);
    Simulate(5);
    Status();
    CHECK(reply[2] == 2U && reply[3] == kind && pwm); /* RUN */
    Frame(0x34, 0, 0, 0, 1);
    Commission_Service();
    CHECK(!pwm);
  }
}

static uint16_t ResistanceSampleMv(unsigned ms)
{
  /* The first sample is one decimated period after the trial begins. */
  const unsigned index = ms * (CFG_PWM_HZ / 10000U) - 1U;
  Frame(0x33, (uint8_t)index, (uint8_t)(index >> 8), 21U, 1U);
  CHECK(reply[0] == 0x33);
  return ReplyWord(4);
}

static void TestResistancePlateaus(void)
{
  /* Check the same ramp fractions without going below the board's minimum. */
  const uint16_t amplitude = CFG_TUNE_MIN_SWEEP_MV > 400U ? 600U : 400U;
  const float scale = (float)amplitude / 400.0f;
  Reboot();
  CHECK(Cali_Start());
  Frame(0x37, 0U, 0U, 0U, 1U);
  CHECK(reply[0] == 0x37);
  Frame(0x31, 3U, 0U, (21UL << 16) | amplitude, 1U);
  CHECK(reply[0] == 0x31);
  for (unsigned i = 0; i < 5U; ++i)
  {
    Simulate(170U);
    Status();
  }
  CHECK(reply[2] == 3U && reply[7] == 1U && !pwm);

  const uint16_t first = ResistanceSampleMv(5U);
  const uint16_t second = ResistanceSampleMv(205U);
  const uint16_t third = ResistanceSampleMv(405U);
  const uint16_t fourth = ResistanceSampleMv(605U);
  CHECK(first > 60.0f * scale && first < 80.0f * scale);
  CHECK(second > 190.0f * scale && second < 210.0f * scale);
  CHECK(third > 320.0f * scale && third < 340.0f * scale);
  CHECK(fourth > 290.0f * scale && fourth < 310.0f * scale);
  CHECK(ResistanceSampleMv(100U) == (uint16_t)(140.0f * scale));
  CHECK(ResistanceSampleMv(300U) == (uint16_t)(260.0f * scale));
  CHECK(ResistanceSampleMv(500U) == amplitude);
  CHECK(ResistanceSampleMv(700U) == (uint16_t)(200.0f * scale));
  Frame(0x34, 0U, 0U, 0U, 1U);

  /* Protection is active during a ramp, including the reconstructed phase. */
  Frame(0x37, 0U, 0U, 0U, 1U);
  CHECK(reply[0] == 0x37);
  Frame(0x31, 3U, 0U, (21UL << 16) | amplitude, 1U);
  CHECK(reply[0] == 0x31);
  Simulate(6U);
  CHECK(pwm);
  current_a = current_b = 3.1f;
  Simulate(1U);
  Status();
  CHECK(reply[2] == 4U && reply[6] == 11U && !pwm);
  Frame(0x34, 0U, 0U, 0U, 1U);
}

static void TestForeignProfile(void)
{
  /* TestStorage and TestCoggingFollowsMotion wrote valid alignments and cogging
   * tables into the two slots. Retag both with valid CRCs as another motor. */
  const size_t model_offset = offsetof(ProfileImage, motor_model);
  const size_t crc_offset = offsetof(ProfileImage, crc);
  const uint32_t foreign_model = CFG_MOTOR_MODEL == 0U ? 6006U : 0U;
  for (unsigned slot = 0; slot < 2U; ++slot)
  {
    uint32_t model;
    memcpy(&model, flash[slot] + model_offset, sizeof(model));
    CHECK(model == CFG_MOTOR_MODEL);
    memcpy(flash[slot] + model_offset, &foreign_model, sizeof(foreign_model));
    const uint32_t crc = ByteCrc(flash[slot], crc_offset);
    memcpy(flash[slot] + crc_offset, &crc, sizeof(crc));
  }
  Reboot();
  /* 瀵归綈瑙掑綊鏍囧畾璁板綍鎵€鏈夛紝鍒殑鐢垫満鐨勬暣瀹氭。妗堝彧鏄寮冪敤銆?*/
  CHECK(Cali_Start());
  CHECK(Commission_Cogging(0U) == 0.0f);
}

static void CheckOuterGains(const float expected[5])
{
  float actual[5];
  Servo_GetVelocityGains(&actual[0], &actual[1]);
  Servo_GetPositionGains(&actual[2], &actual[3], &actual[4]);
  for (unsigned i = 0; i < 5U; ++i) { CHECK(actual[i] == expected[i]); }
}

static void TestAlignmentCommitGains(uint8_t loop, uint8_t has_pid)
{
  const float running[] = {0.0625f, 0.375f, 20.0f, 0.5f, 1.25f};
  const float staged[] = {0.125f, 0.625f, 16.0f, 0.75f, 0.25f};
  const float legacy[] = {20U * YP_KP_LSB_VEL, 100U * YP_KI_LSB_VEL, 800U * YP_KP_LSB_POS,
                          25U * YP_KI_LSB_POS, 30U * YP_KD_LSB_POS};
  const uint8_t owns = has_pid && loop == YP_INNER_LOOP_CURRENT;
  uint32_t words[PROFILE_WORDS], readback[PROFILE_WORDS];
  memset(metadata, 0xff, sizeof(metadata));
  memset(flash, 0xff, sizeof(flash));
  Reboot();
  Servo_SetInnerLoop(loop);
  CHECK(CaliNv_SaveUserGains(1U, loop, 20U, 100U, 800U, 25U, 30U));
  Servo_SetVelocityGains(running[0], running[1]);
  Servo_SetPositionGains(running[2], running[3], running[4]);
  ReadStage(words, 0U);
  words[0] = 8U | (has_pid ? 4U : 0U);
  words[6] = 0x00010100UL | CFG_POLE_PAIRS;
  words[7] = Bits(0.625f);
  Frame(0x36, 0U, 0U, words[0], 0U);
  Frame(0x36, 6U, 0U, words[6], 0U);
  Frame(0x36, 7U, 0U, words[7], 0U);
  if (has_pid)
  {
    for (unsigned i = 0; i < 5U; ++i)
    {
      words[8U + i] = Bits(staged[i]);
      Frame(0x36, (uint8_t)(8U + i), 0U, words[8U + i], 0U);
    }
  }
  Frame(0x37, 1U, 0U, Crc(words), 0U);
  CHECK(reply[0] == 0x37 && !pwm && Servo_GetEncoder()->electrical_offset_rad == 0.625f);
  CheckOuterGains(owns ? staged : running);
  ReadStage(readback, 1U);
  CHECK(memcmp(words, readback, sizeof(words)) == 0);

  Reboot();
  Servo_SetInnerLoop(loop);
  CHECK(Cali_Start() && !pwm);
  CheckOuterGains(owns ? staged : legacy);
}

static void Test6012SingleEncoderMigration(void)
{
  uint32_t words[PROFILE_WORDS], readback[PROFILE_WORDS];
  memset(metadata, 0xff, sizeof(metadata));
  memset(flash, 0xff, sizeof(flash));
  Reboot();
  CHECK(BOARD_HAS_ENCODER2 == 0U && CFG_GEAR_RATIO == 7.75f);
  ReadStage(words, 0U);
  /* The previous dual-encoder firmware stored the same motor-model identity. */
  words[0] = 31U; /* R/L, current PI, PID, alignment and legacy HAS_AUX. */
  words[1] = Bits(0.29f);
  words[2] = words[3] = Bits(0.00017f);
  words[4] = Bits(1.0f);
  words[5] = Bits(3000.0f);
  words[6] = (28UL << 24) | 0x00010100UL | CFG_POLE_PAIRS;
  words[7] = Bits(0.625f);
  words[8] = Bits(0.125f);
  words[9] = Bits(0.625f);
  words[10] = Bits(16.0f);
  words[11] = Bits(0.75f);
  words[12] = Bits(0.25f);
  words[13] = Bits(-0.0025f);
  words[14] = Bits(0.026f);
  words[15] = 0x32484345UL;
  for (unsigned i = 0U; i < 16U; ++i) { Frame(0x36, (uint8_t)i, 0U, words[i], 0U); }
  Frame(0x37, 1U, 0U, Crc(words), 0U);
  CHECK(reply[0] == 0x37 && !pwm);
  Reboot();
  CHECK(Cali_Start() && !pwm);
  CHECK((Servo_GetWarning() & SERVO_WARN_ABS_UNKNOWN) == 0U);
  ReadStage(readback, 1U);
  CHECK(memcmp(words, readback, sizeof(words)) == 0);
  Frame(0x30, 0U, 0U, 0U, 1U);
  CHECK(reply[0] == 0x30 && (reply[4] & 2U) == 0U && reply[6] == 0U && reply[7] == 0U);

  /* The fixture provides no Encoder2 implementation: the complete scan must
     collect main samples without linking or calling the auxiliary driver. */
  Begin(1U);
  for (unsigned i = 0U; i < 85U; ++i) { Simulate(100U); Status(); }
  CHECK(reply[2] == 3U && reply[7] == 1U && !pwm);
  CHECK(ReplyWord(4) == 40U + 50U * CFG_POLE_PAIRS);
  for (unsigned i = 0U; i < 740U; i += 37U)
  {
    Frame(0x33, (uint8_t)i, (uint8_t)(i >> 8), 21U, 1U);
    CHECK(reply[0] == 0x33 && ReplyWord(2) == 100U && ReplyWord(4) == 0U);
  }
  Frame(0x34, 0U, 0U, 0U, 1U);

  /* Match the host's successful full single-encoder calibration commit. */
  ReadStage(readback, 1U);
  CHECK(memcmp(words, readback, sizeof(words)) == 0);
  words[0] &= ~16UL;
  words[6] &= 0x00ffffffUL;
  words[7] = Bits(0.75f);
  Frame(0x36, 0U, 0U, words[0], 1U);
  Frame(0x36, 6U, 0U, words[6], 1U);
  Frame(0x36, 7U, 0U, words[7], 1U);
  Frame(0x37, 1U, 0U, Crc(words), 1U);
  CHECK(reply[0] == 0x37 && !pwm);
  Reboot();
  CHECK(Cali_Start() && !pwm);
  ReadStage(readback, 1U);
  CHECK(memcmp(words, readback, sizeof(words)) == 0);
  CHECK(Servo_GetEncoder()->electrical_offset_rad == 0.75f);
  CHECK((Servo_GetWarning() & SERVO_WARN_ABS_UNKNOWN) == 0U);
}

/* Feed the commissioning state machine a controlled encoder speed. Real servo
   PWM remains covered by the storage, current and resistance tests above. */
static void TrialTime(unsigned ms, float motor_speed, uint8_t heartbeat)
{
  const float origin = Foc_EncoderGetMechUnwrapped(Servo_GetEncoder());
  for (unsigned elapsed = 0U; elapsed < ms; ++elapsed)
  {
    for (unsigned p = 0U; p < CFG_PWM_HZ / 1000U; ++p)
      (void)Commission_Pwm(100U, origin, motor_speed);
    ++ticks;
    Commission_Service();
    if (heartbeat && (elapsed + 1U) % 100U == 0U) { Status(); }
  }
}

static void StartTrial(uint8_t kind, uint8_t variant, int16_t arg)
{
  Frame(0x31, kind, variant, (21UL << 16) | (uint16_t)arg, 1U);
  CHECK(reply[0] == 0x31 && !pwm);
}

static void StopTrial(void)
{
  Frame(0x34, 0U, 0U, 0U, 1U);
  CHECK(reply[0] == 0x34 && !pwm);
  Commission_Service();
  CHECK(!Commission_Active() && !Commission_BlocksDrive());
  CHECK(Commission_IqLimit() == CFG_I_MAX_A);
}

static void TestStagedCommissioning(void)
{
  uint32_t w[PROFILE_WORDS];
  const unsigned before = writes;
  memset(metadata, 0xff, sizeof(metadata));
  memset(flash, 0xff, sizeof(flash));
  Reboot();
  CHECK(!Cali_Start());
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  ReadStage(w, 0U);
  const int8_t original_dir = Servo_GetEncoder()->direction;
  const float original_offset = Servo_GetEncoder()->electrical_offset_rad;
  const float original_position = Foc_EncoderGetPosition(Servo_GetEncoder());
  w[0] = 8U;
  w[6] = 0x00010000UL | ((uint32_t)(uint8_t)-original_dir << 8) | CFG_POLE_PAIRS;
  w[7] = Bits(0.3f);
  w[14] = Bits(0.025f);
  w[15] = 0x32484345UL;
  for (unsigned i = 0; i < 16U; ++i) { Frame(0x36, (uint8_t)i, 0, w[i], 0U); }
  Frame(0x31, 3U, 1U, (21UL << 16) | 90U, 0U);
  CHECK(reply[0] == 0xb1 && reply[2] == 4U && !pwm);
  Frame(0x31, 2U, 0U, (21UL << 16) | 200U, 0U);
  CHECK(reply[0] == 0x31);
  Simulate(3U);
  CHECK(pwm && Servo_GetEncoder()->direction == -original_dir);
  const float origin = Foc_EncoderGetMechUnwrapped(Servo_GetEncoder());
  /* Synthetic measured travel proves negative torque direction. */
  for (unsigned i = 0U; i < 230U * (CFG_PWM_HZ / 1000U); ++i)
    (void)Commission_Pwm(100U, origin - 0.10f, 0.0f);
  Commission_Service();
  Status();
  CHECK(reply[2] == 3U && reply[7] == 1U && !pwm);
  StopTrial();
  Frame(0x31, 3U, 1U, (21UL << 16) | 90U, 0U);
  CHECK(reply[0] == 0xb1 && reply[2] == 4U && !pwm); /* wrong sign */
  w[6] |= 0xffU << 16;
  Frame(0x36, 6U, 0U, w[6], 0U);
  Frame(0x31, 3U, 1U, (21UL << 16) | 49U, 0U);
  CHECK(reply[0] == 0xb1 && reply[2] == 3U && !pwm);
  Frame(0x31, 3U, 1U, (21UL << 16) | 90U, 0U);
  CHECK(reply[0] == 0x31);
  Simulate(6U);
  CHECK(pwm && Servo_GetEncoder()->electrical_offset_rad == 0.3f);
  CHECK(Servo_GetEncoder()->harmonic_cos2 == 0.025f);
  StopTrial();
  CHECK(Servo_GetEncoder()->direction == original_dir);
  CHECK(Servo_GetEncoder()->electrical_offset_rad == original_offset);
  CHECK(fabsf(Foc_EncoderGetPosition(Servo_GetEncoder()) - original_position) < 1e-5f);
  CHECK(Servo_GetMode() == SERVO_IDLE && Servo_GetEncoder()->harmonic_cos2 == 0.0f);

  ServoConfig_t prior, during, after;
  memset(&prior, 0, sizeof(prior));
  memset(&during, 0, sizeof(during));
  memset(&after, 0, sizeof(after));
  Servo_SetDqCurrentGains(0.7f, 0.9f, 300.0f);
  Servo_SetGains(5.0f, 0.2f);
  Servo_SetNotch(200.0f, 4.0f, 0.5f);
  Servo_SetCtrlMode(SERVO_CTRL_VELOCITY);
  Servo_SnapshotConfig(&prior);
  Frame(0x31, 6U, 1U, (21UL << 16) | 201U, 0U);
  CHECK(reply[0] == 0xb1 && reply[2] == 3U && !pwm);
  Frame(0x31, 6U, 1U, (21UL << 16) | 150U, 0U);
  CHECK(reply[0] == 0x31);
  TrialTime(212U, 0.0f, 1U);
  Servo_SnapshotConfig(&during);
  CHECK(during.notch_hz == 0.0f && during.ctrl_mode == SERVO_CTRL_MOTION);
  CHECK(during.alignment.electrical_offset_rad == 0.3f);
  CHECK(!Commission_DAxisStep());
  CHECK(fabsf(Commission_LimitIq(0.0f, -1) + 0.15f) < 1e-6f);
  CHECK(Commission_Current(0.0f, 0.0f, 0.4330127f, -0.15f));
  TrialTime(30U, 0.0f, 1U);
  Frame(0x33, 0U, 0U, 21U, 0U);
  CHECK(reply[0] == 0x33 && ReplyWord(2) == 500U && (int16_t)ReplyWord(6) == -150);
  StopTrial();
  Servo_SnapshotConfig(&after);
  CHECK(memcmp(&prior, &after, sizeof(prior)) == 0);
  Frame(0x36, 7U, 0U, Bits(0.4f), 0U);
  Frame(0x31, 7U, 1U, (21UL << 16) | 250U, 0U);
  CHECK(reply[0] == 0xb1 && reply[2] == 4U && !pwm && writes == before);
}

static void TestFrictionFeedforward(void)
{
  uint32_t w[PROFILE_WORDS];
  memset(metadata, 0xff, sizeof(metadata));
  memset(flash, 0xff, sizeof(flash));
  Reboot();
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  ReadStage(w, 0U);
  w[0] = 15U | 64U | (100UL << 16);
  w[1] = Bits(0.5f);
  w[2] = w[3] = Bits(0.00025f);
  w[4] = Bits(0.1f);
  w[5] = Bits(100.0f);
  w[6] = 0x00ff0100UL | CFG_POLE_PAIRS;
  w[7] = Bits(0.2f);
  w[8] = w[9] = 0U;
  w[10] = Bits(10.0f);
  w[11] = w[12] = 0U;
  for (unsigned i = 0; i < 16U; ++i) { Frame(0x36, (uint8_t)i, 0U, w[i], 0U); }
  Frame(0x37, 1U, 0U, Crc(w), 0U);
  CHECK(reply[0] == 0x37 && !pwm);
  uint32_t flash_flags;
  memcpy(&flash_flags, flash[1] + offsetof(ProfileImage, words), sizeof(flash_flags));
  CHECK(flash_flags == (7U | 64U | (100UL << 16))); /* 瀵归綈瑙掑彧瀛樺湪鏍囧畾璁板綍閲屻€?*/
  Reboot();
  CHECK(Cali_Start());
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  CHECK(Commission_Friction(0.2f, 0.0f) == 0.0f); /* gains reset; no stale FF */
  Commission_ApplyControl();
  ReadStage(w, 1U);
  CHECK(w[0] == (15U | 64U | (100UL << 16)));
  CHECK(Commission_Friction(0.0f, 0.1f) == 0.0f);
  CHECK(Commission_Friction(0.2f, 12.0f) == 0.0f);
  CHECK(Commission_Friction(-0.2f, 12.1f) == 0.0f);
  const float ff = Commission_Friction(0.2f, 0.0f);
  /* JM2 鍦ㄨ緭鍑鸿酱 0.2 rad/s 鏃剁數鏈鸿酱涓?48/7 rad/s锛岃惤鍦?5锝?2 rad/s 琛板噺鍖洪棿銆?*/
  const float fade = BOARD_ID == YP_BOARD_YH_JM2 ? 36.0f / 49.0f : 1.0f;
  CHECK(fabsf(ff - 0.08944272f * fade) < 1e-6f && Commission_Friction(-0.2f, 0.0f) == -ff);
  Servo_SetCtrlMode(SERVO_CTRL_VELOCITY);
  Servo_SetVelocityCmd(0.2f);
  Servo_OnCtrlIsr();
  Simulate(5U);
  ServoTelemetry_t tel;
  Servo_GetTelemetry(&tel);
  CHECK(fabsf(tel.iq_ref + ff) < 1e-5f); /* torque direction applied once */
  Servo_SetCtrlMode(SERVO_CTRL_POSITION);
  Servo_SetPositionCmd(tel.p_act - 0.02f, 16.0f);
  Servo_OnCtrlIsr();
  Simulate(5U);
  Servo_GetTelemetry(&tel);
  CHECK(fabsf(tel.iq_ref - ff) < 1e-5f); /* 10/s * -0.02 rad */
  Servo_SetCtrlMode(SERVO_CTRL_MOTION);
  Servo_SetMotion(0.0f, 0.2f, 0.0f);
  Servo_OnCtrlIsr();
  Servo_GetTelemetry(&tel);
  CHECK(tel.t_ref == 0.0f);
  Frame(0x36, 0U, 0U, 15U | 64U | (((uint32_t)(CFG_FRICTION_MAX_A * 1000.0f) + 1UL) << 16), 1U);
  Frame(0x31, 7U, 1U, (21UL << 16) | 200U, 1U);
  CHECK(reply[0] == 0xb1 && reply[2] == 1U);
  Frame(0x36, 0U, 0U, 15U | 64U | (50UL << 16), 1U);
  StartTrial(7U, 1U, 200);
  TrialTime(200U, 0.0f, 1U);
  CHECK(Commission_Friction(0.2f, 0.0f) == 0.5f * ff);
  StopTrial();
  CHECK(Commission_Friction(0.2f, 0.0f) == ff);
  /* Damage the newer extension. Recover both gains and FF from the older
     complete generation, never the new gains plus old or disabled FF. */
  ReadStage(w, 1U);
  w[0] = 15U | 64U | (50UL << 16);
  w[10] = Bits(20.0f);
  Frame(0x36, 0U, 0U, w[0], 1U);
  Frame(0x36, 10U, 0U, w[10], 1U);
  Frame(0x37, 1U, 0U, Crc(w), 1U);
  CHECK(reply[0] == 0x37 && Commission_Friction(0.2f, 0.0f) == 0.5f * ff);
  flash[0][offsetof(ProfileImage, crc)] ^= 1U;
  Reboot();
  CHECK(Cali_Start());
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  Commission_ApplyControl();
  ReadStage(w, 1U);
  CHECK(w[10] == Bits(10.0f) && Commission_Friction(0.2f, 0.0f) == ff);
  /* With neither slot trustworthy, the alignment survives but no tuning is applied. */
  flash[1][offsetof(ProfileImage, crc)] ^= 1U;
  Reboot();
  CHECK(Cali_Start() && Commission_Friction(0.2f, 0.0f) == 0.0f);
}

static void TestAutotuneTrials(void)
{
  uint32_t words[PROFILE_WORDS];
  ServoTelemetry_t tel;
  memset(metadata, 0xff, sizeof(metadata));
  memset(flash, 0xff, sizeof(flash));
  Reboot();
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  ReadStage(words, 0U);
  words[0] = 8U | 2U | 4U | 32U;
  words[4] = Bits(1.0f);
  words[5] = Bits(100.0f);
  words[6] = 0x00010100UL | CFG_POLE_PAIRS;
  words[7] = Bits(0.5f);
  words[8] = Bits(0.01f);
  words[9] = Bits(0.01f);
  words[10] = Bits(1.0f);
  words[11] = words[12] = 0U;
  for (unsigned i = 16U; i < PROFILE_TABLE_END; ++i) { words[i] = 125U | (125U << 16); }
  for (unsigned i = 0U; i < PROFILE_WORDS; ++i) { Frame(0x36, (uint8_t)i, 0U, words[i], 0U); }
  Frame(0x37, 1U, 0U, Crc(words), 0U);
  CHECK(reply[0] == 0x37 && !pwm);
  ReadStage(words, 1U);
  /* The staged and saved tables differ, so compensation source is observable. */
  for (unsigned i = 16U; i < PROFILE_TABLE_END; ++i)
  {
    words[i] = 250U | (250U << 16);
    Frame(0x36, (uint8_t)i, 0U, words[i], 1U);
  }
  CHECK(Commission_Cogging(0U) == 0.125f);
  CHECK(Commission_IqLimit() == CFG_I_MAX_A);
  Frame(0x30, 6U, 0U, 0U, 1U);
  CHECK(reply[0] == 0x30 && ReplyWord(2) == 0x5441U && ReplyWord(4) == 0x324eU && ReplyWord(6) == 0x1ffU);

  const uint8_t invalid[][2] = {
    {1U, 0U}, {2U, 1U}, {3U, 2U}, {4U, 1U}, {5U, 1U}, {6U, 2U},
    {7U, 5U}, {7U, 255U}, {8U, 2U}, {8U, 255U}, {9U, 1U}, {10U, 1U}
  };
  for (unsigned i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
  {
    Frame(0x31, invalid[i][0], invalid[i][1], (21UL << 16) | 200U, 1U);
    CHECK(reply[0] == 0xb1 && !pwm && !Commission_Active());
  }

  current_zero_ready = 0U;
  StartTrial(7U, 1U, 650);
  TrialTime(250U, 0.0f, 1U);
  Status();
  CHECK(reply[2] == 1U && !pwm);
  current_zero_ready = 1U;
  Commission_Service();
  Status();
  CHECK(reply[2] == 2U);
  StopTrial();

  /* Every motion/current trial waits for a contiguous 200 ms of rest. A
     sample above the output-speed threshold must restart the entire window. */
  for (uint8_t kind = 6U; kind <= 10U; ++kind)
  {
    int16_t goal = 200;
    if (kind >= YP_CM_KIND_COG && (float)goal * CFG_GEAR_RATIO > 4500.0f)
    {
      /* JM2 鐨?0.2 rad/s 杈撳嚭杞撮€熷害浼氳秴杩囬娇妲芥壂鎻忕殑鐢垫満杞撮檺閫?4.5 rad/s銆?*/
      Frame(YP_CM_OP_START, kind, 0U, (21UL << 16) | (uint16_t)goal, 1U);
      CHECK(reply[0] == 0xb1 && reply[2] == YP_CM_ERR_LIMIT && !pwm && !Commission_Active());
      goal = 100;
    }
    StartTrial(kind, 0U, goal);
    CHECK(Commission_IqLimit() == CFG_I_MAX_A);
    TrialTime(199U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 1U && !pwm);
    TrialTime(1U, 0.11f * CFG_GEAR_RATIO, 1U);
    TrialTime(199U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 1U && !pwm);
    TrialTime(1U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 2U && Commission_IqLimit() == 1.0f);
    CHECK(Commission_Cogging(0U) == (kind == 10U ? 0.25f : 0.0f));
    Simulate(1U);
    CHECK(pwm);
    StopTrial(); /* STOP must gate outputs before the next service/PWM tick. */
    CHECK(Commission_Cogging(0U) == 0.125f);
  }

  StartTrial(7U, 1U, 650);
  TrialTime(199U, 0.0f, 1U);
  TrialTime(1U, NAN, 1U);
  TrialTime(199U, 0.0f, 1U);
  Status();
  CHECK(reply[2] == 1U && !pwm);
  StopTrial();

  StartTrial(7U, 1U, 650);
  TrialTime(4000U, 0.11f * CFG_GEAR_RATIO, 1U);
  Status();
  CHECK(reply[2] == 4U && reply[6] == 13U && reply[7] == 1U && !pwm);
  StopTrial();
  StartTrial(7U, 1U, 650);
  TrialTime(401U, 0.11f * CFG_GEAR_RATIO, 0U);
  Status();
  CHECK(reply[2] == 4U && reply[6] == 6U && !pwm);
  StopTrial();

  /* Encoder, direction and R/L retain their original 3 ms preparation. */
  for (uint8_t kind = 1U; kind <= 5U; ++kind)
  {
    StartTrial(kind, kind == 1U ? 1U : 0U, (kind == 1U || kind == 3U) ? 600 : 200);
    TrialTime(2U, 0.11f * CFG_GEAR_RATIO, 1U);
    Status();
    CHECK(reply[2] == 1U && !pwm);
    TrialTime(1U, 0.11f * CFG_GEAR_RATIO, 1U);
    Status();
    CHECK(reply[2] == 2U);
    StopTrial();
  }

  for (uint8_t variant = 0U; variant <= 2U; ++variant)
  {
    const int16_t arg = variant == 1U ? -650 : 650;
    const float target = (float)arg * 0.001f;
    StartTrial(7U, variant, arg);
    TrialTime(200U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 2U);
    Servo_GetTelemetry(&tel);
    CHECK(fabsf(tel.v_set - (variant == 0U ? target : 0.0f)) < 0.0001f);
    CHECK(Commission_Cogging(0U) == (variant == 2U ? 0.25f : 0.0f));
    CHECK(Commission_LimitIq(5.0f, 1) == 1.0f && Commission_LimitIq(-5.0f, 1) == -1.0f);
    TrialTime(125U, 0.5f * CFG_GEAR_RATIO, 1U);
    Servo_GetTelemetry(&tel);
    CHECK(fabsf(tel.v_set - (variant == 0U ? target : target * 0.5f)) < 0.0001f);
    TrialTime(125U, 0.5f * CFG_GEAR_RATIO, 1U);
    Servo_GetTelemetry(&tel);
    CHECK(fabsf(tel.v_set - target) < 0.0001f);
    TrialTime(649U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 2U);
    TrialTime(1U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == (variant == 0U ? 3U : 2U));
    if (variant != 0U) { TrialTime(900U, 0.0f, 1U); Status(); }
    CHECK(reply[2] == 3U && reply[7] == 1U && !pwm);
    CHECK(ReplyWord(4) == (variant == 0U ? 179U : 359U));
    Frame(0x33, 0U, 0U, 21U, 1U);
    /* Trial velocity comes from the control estimator telemetry, while the
       independent speed above is still used by protection. */
    CHECK(reply[0] == 0x33 && ReplyWord(4) == 0U);
    StopTrial();
  }

  for (uint8_t variant = 3U; variant <= 4U; ++variant)
  {
#if CFG_COMMISSION_DIAGNOSTICS
    StartTrial(7U, variant, 650);
    TrialTime(200U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 2U && ReplyWord(4) == 0U);
    Servo_GetTelemetry(&tel);
    CHECK(tel.v_set == 0.0f);
    CHECK(Commission_Cogging(0U) == (variant == 4U ? 0.25f : 0.0f));
    CHECK(Commission_IqLimit() == 1.0f && Commission_LimitIq(5.0f, 1) == 1.0f);
    TrialTime(775U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 2U && ReplyWord(4) == 0U);
    Servo_GetTelemetry(&tel);
    CHECK(fabsf(tel.v_set - 0.65f) < 0.0001f);
    TrialTime(1U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 2U && ReplyWord(4) == 1U);
    TrialTime(1U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 2U && ReplyWord(4) == 3U);
    TrialTime(1022U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 2U && ReplyWord(4) == 2047U);
    /* Data cannot be read while acquisition still owns the buffer. */
    Frame(0x33, 0U, 0U, 21U, 1U);
    CHECK(reply[0] == 0xb3 && reply[2] == 7U);
    TrialTime(1U, 0.0f, 1U);
    Status();
    CHECK(reply[2] == 3U && ReplyWord(4) == 2048U && reply[7] == 1U && !pwm);
    for (unsigned index = 0U; index < 2048U; ++index)
    {
      Frame(0x33, (uint8_t)index, (uint8_t)(index >> 8), 21U, 1U);
      CHECK(reply[0] == 0x33 && ReplyWord(2) == 100U && ReplyWord(4) == 0U);
    }
    Frame(0x33, 0U, 8U, 21U, 1U);
    CHECK(reply[0] == 0xb3 && reply[2] == 7U);
    StopTrial();

    StartTrial(7U, variant, -650);
    TrialTime(200U, 0.0f, 1U);
    Simulate(1U);
    CHECK(pwm);
    TrialTime(3U, 3.0f * CFG_GEAR_RATIO, 1U);
    Status();
    CHECK(reply[2] == 4U && reply[6] == 10U && !pwm);
    StopTrial();

    StartTrial(7U, variant, 650);
    TrialTime(200U, 0.0f, 1U);
    Simulate(1U);
    CHECK(pwm);
    StopTrial();
#else
    Frame(0x31, 7U, variant, (21UL << 16) | 650U, 1U);
    CHECK(reply[0] == 0xb1 && reply[2] == 1U && !pwm && !Commission_Active());
#endif
  }

  StartTrial(8U, 1U, 200);
  TrialTime(200U, 0.0f, 1U);
  CHECK(Commission_Cogging(0U) == 0.25f);
  StopTrial();
  Frame(0x36, 0U, 0U, words[0] & ~32UL, 1U);
  StartTrial(7U, 2U, 650);
  TrialTime(200U, 0.0f, 1U);
  CHECK(Commission_Cogging(0U) == 0.0f);
  StopTrial();
}

/* Observe the production position controller through an unsaturated, P-only
 * velocity loop. Inject observer outputs, not a duplicate position algorithm;
 * all five board configurations run these checks against App/servo.c. */
#define POSITION_TEST_VEL_KP 0.001f
static void ResetPositionLoop(float kp, float ki, float kd)
{
  memset(metadata, 0xff, sizeof(metadata));
  memset(flash, 0xff, sizeof(flash));
  Reboot();
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  Servo_SetCtrlMode(SERVO_CTRL_POSITION);
  Servo_SetZero();
  Servo_SetVelocityGains(POSITION_TEST_VEL_KP, 0.0f);
  Servo_SetPositionGains(kp, ki, kd);
  Servo_SetMode(SERVO_RUN);
}

static ServoTelemetry_t PositionStep(float error, float vmax, float speed)
{
  Foc_Encoder_t *enc = (Foc_Encoder_t *)Servo_GetEncoder();
  ServoTelemetry_t tel;
  enc->vel_hat = speed * CFG_GEAR_RATIO;
  enc->pll_omega = enc->vel_hat * (float)enc->direction;
  enc->control_lpf.y1 = enc->pll_omega;
  Servo_GetTelemetry(&tel);
  Servo_SetPositionCmd(tel.p_act + error, vmax);
  Servo_OnCtrlIsr();
  Servo_GetTelemetry(&tel);
  CHECK(Servo_GetFault() == 0U);
  return tel;
}

static float PositionReference(float error, float vmax, float speed)
{
  const ServoTelemetry_t tel = PositionStep(error, vmax, speed);
  CHECK(fabsf(tel.t_ref) < CFG_V_LIMIT);
  return tel.t_ref / POSITION_TEST_VEL_KP + tel.v_act;
}

static void TestPositionVelocityReduction(void)
{
  uint32_t w[PROFILE_WORDS];
  ResetPositionLoop(10.0f, 0.0f, 0.0f);
  ReadStage(w, 0U);
  w[0] = 15U | 128U;
  w[1] = Bits(0.5f);
  w[2] = w[3] = Bits(0.00025f);
  w[4] = Bits(0.1f);
  w[5] = Bits(100.0f);
  w[6] = 0x00010100UL | CFG_POLE_PAIRS;
  w[7] = Bits(0.2f);
  w[8] = Bits(0.1f);
  w[9] = 0U;
  w[10] = Bits(10.0f);
  w[11] = w[12] = 0U;
  for (unsigned i = 1; i < 16U; ++i) { Frame(0x36, (uint8_t)i, 0U, w[i], 0U); }
  for (uint32_t missing = 1; missing <= 8; missing <<= 1)
  {
    w[0] = (15U | 128U) & ~missing;
    Frame(0x36, 0U, 0U, w[0], 0U);
    Frame(0x37, 1U, 0U, Crc(w), 0U);
    CHECK(reply[0] == 0xb7 && reply[2] == 1U);
  }
  w[0] = 15U | 128U;
  Frame(0x36, 0U, 0U, w[0], 0U);
  Frame(0x37, 1U, 0U, Crc(w), 0U);
  CHECK(reply[0] == 0x37 && !pwm);
  Reboot();
  CHECK(Cali_Start());
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  Commission_ApplyControl();
  ReadStage(w, 1U);
  CHECK(w[0] == (15U | 128U));
  float kp, ki;
  Servo_GetVelocityGains(&kp, &ki);
  CHECK(kp == 0.1f && ki == 0.0f);
  Servo_SetCtrlMode(SERVO_CTRL_POSITION);
  Servo_SetMode(SERVO_RUN);
  CHECK(fabsf(PositionStep(0.01f, 0.45f, 0.0f).t_ref - 0.005f) < 1e-5f);
  Servo_SetCtrlMode(SERVO_CTRL_VELOCITY);
  Servo_SetVelocityCmd(0.1f);
  Servo_OnCtrlIsr();
  ServoTelemetry_t tel;
  Servo_GetTelemetry(&tel);
  CHECK(fabsf(tel.t_ref - 0.01f) < 1e-5f);
  /* A candidate that clears the flag must get full P during its trial.
   * After STOP the active profile must still apply the reduction. */
  Frame(0x36, 0U, 0U, 15U, 1U);
  StartTrial(8U, 1U, 20);
  TrialTime(200U, 0.0f, 1U);
  CHECK(Commission_PositionVelocityKp(0.1f) == 0.1f);
  StopTrial();
  CHECK(Commission_PositionVelocityKp(0.1f) == 0.05f);
  Frame(0x36, 0U, 0U, 15U | 128U, 1U);
  StartTrial(8U, 0U, 20);
  TrialTime(200U, 0.0f, 1U);
  CHECK(Commission_PositionVelocityKp(0.1f) == 0.1f);
  StopTrial();
  StartTrial(8U, 1U, 20);
  TrialTime(200U, 0.0f, 1U);
  CHECK(Commission_PositionVelocityKp(0.1f) == 0.05f);
  StopTrial();
}

static void TestPositionEnvelope(void)
{
  const float gains[] = {CFG_POS_KP_DEFAULT, 30.0f, 50.0f};
  const float limits[] = {0.05f, 0.45f, 5.0f, 100.0f};
  for (unsigned g = 0U; g < sizeof(gains) / sizeof(gains[0]); ++g)
  {
    ResetPositionLoop(gains[g], 0.0f, 0.0f);
    for (unsigned l = 0U; l < sizeof(limits) / sizeof(limits[0]); ++l)
    {
      float previous = 0.0f;
      for (unsigned point = 0U; point <= 2000U; ++point)
      {
        const float error = (2.0f / CFG_GEAR_RATIO) * (float)point / 2000.0f;
        const float positive = PositionReference(error, limits[l], 0.0f);
        const float negative = PositionReference(-error, limits[l], 0.0f);
        const float braking = sqrtf(2.0f * CFG_POS_ACC_DEFAULT * error);
        CHECK(positive >= previous - 0.00001f);
        CHECK(positive >= 0.0f && positive <= limits[l] + 0.00001f);
        CHECK(positive <= braking + 0.00001f);
        CHECK(fabsf(positive + negative) < 0.00001f);
        previous = positive;
      }
    }
    const float near[] = {0.00001f, 0.0001f, 0.001f};
    for (unsigned i = 0U; i < sizeof(near) / sizeof(near[0]); ++i)
      CHECK(fabsf(PositionReference(near[i], 5.0f, 0.0f) - gains[g] * near[i]) < 0.000001f);
  }

  if (CFG_MOTOR_MODEL == 6012U)
  {
    /* Saved Kp=30: the old blend rose while error fell from 129 to 100 mrad,
     * and requested 1.478 rad/s at 60 mrad despite a 1.113 rad/s bound. */
    const float errors[] = {0.020f, 0.060f, 0.080f, 0.100f, 0.120f, 0.129f};
    ResetPositionLoop(30.0f, 0.0f, 0.0f);
    float previous = 0.0f;
    for (unsigned i = 0U; i < sizeof(errors) / sizeof(errors[0]); ++i)
    {
      const float speed = PositionReference(errors[i], 100.0f, 0.0f);
      CHECK(speed >= previous);
      CHECK(speed <= sqrtf(2.0f * CFG_POS_ACC_DEFAULT * errors[i]) + 0.00001f);
      previous = speed;
    }
    CHECK(fabsf(PositionReference(0.020f, 100.0f, 0.0f) - 0.6f) < 0.00001f);
  }
}

static void TestPositionProportional(void)
{
  for (int sign = -1; sign <= 1; sign += 2)
  {
    const float direction = (float)sign;
    ResetPositionLoop(2.0f, 4.0f, 0.3f);
    const float still = PositionReference(direction * 0.02f, 5.0f, 0.0f) * direction;
    const float moving = PositionReference(direction * 0.02f, 5.0f, direction) * direction;
    CHECK(fabsf(still - 0.04f) < 0.00001f);
    CHECK(fabsf(moving - still) < 0.00001f);

    ResetPositionLoop(30.0f, 1.0f, 0.5f);
    for (unsigned i = 0U; i < 4000U; ++i)
      (void)PositionReference(direction * 0.2f, 0.45f, 0.0f);
    CHECK(fabsf(PositionReference(direction * 0.001f, 5.0f, 0.0f) * direction - 0.03f) < 0.00001f);
    CHECK(fabsf(PositionReference(0.1f, 0.0f, direction * 5.0f)) < 0.00001f);
  }

  ResetPositionLoop(10.0f, 1.0f, 1.0f);
  {
    Foc_Encoder_t *enc = (Foc_Encoder_t *)Servo_GetEncoder();
    ServoTelemetry_t tel;
    enc->pll_omega = 0.0f;
    Servo_GetTelemetry(&tel);
    Servo_SetPositionWithFeedforward(tel.p_act + 0.01f, 5.0f, 0.2f);
    Servo_OnCtrlIsr();
    Servo_GetTelemetry(&tel);
    CHECK(fabsf(tel.t_ref / POSITION_TEST_VEL_KP + tel.v_act - 0.3f) < 0.0001f);
    Servo_HoldPosition();
    enc->pll_omega = 0.0f;
    Servo_OnCtrlIsr();
    Servo_GetTelemetry(&tel);
    CHECK(fabsf(tel.t_ref) < 0.00001f);
  }
}

static void TestProfileExtension(void)
{
  uint32_t w[PROFILE_WORDS];
  memset(flash, 0xff, sizeof(flash));
  Reboot();
  ReadStage(w, 0U);
  w[PROFILE_W_EXT_MAGIC] = PROFILE_EXT_MAGIC;
  w[PROFILE_W_KT] = Bits(0.105f);
  w[PROFILE_W_J] = Bits(9.6e-5f);
  w[PROFILE_W_PSI] = Bits(0.00501f);
  w[PROFILE_W_ECC] = (uint16_t)-2 | (4UL << 16);
  for (unsigned i = 0; i < PROFILE_WORDS; ++i) { Frame(0x36, (uint8_t)i, 0, w[i], 0U); }
  /* 鍙鍓?144 瀛楃畻鐨?CRC 涓嶅啀鎺ュ彈銆?*/
  Frame(0x37, 1, 0, ByteCrc(w, PROFILE_TABLE_END * sizeof(uint32_t)), 0U);
  CHECK(reply[0] == 0xb7);
  Frame(0x37, 1, 0, Crc(w), 0U);
  CHECK(reply[0] == 0x37);
  Reboot();
  ReadStage(w, 1U);
  CHECK(w[PROFILE_W_EXT_MAGIC] == PROFILE_EXT_MAGIC);
  CHECK(w[PROFILE_W_KT] == Bits(0.105f));
  CHECK((int16_t)w[PROFILE_W_ECC] == -2);
  CHECK((int16_t)(w[PROFILE_W_ECC] >> 16) == 4);

  w[PROFILE_W_PSI] = Bits(0.00501f);
  for (unsigned i = 0; i < PROFILE_WORDS; ++i) { Frame(0x36, (uint8_t)i, 0, w[i], 1U); }
  Frame(0x37, 1, 0, Crc(w), 1U);
  CHECK(reply[0] == 0x37);
  Reboot();
  ReadStage(w, 1U);
  CHECK(w[PROFILE_W_PSI] == Bits(0.00501f));
  w[PROFILE_W_EXT_MAGIC] = 1U;
  Frame(0x36, (uint8_t)PROFILE_W_EXT_MAGIC, 0, w[PROFILE_W_EXT_MAGIC], 1U);
  Frame(0x37, 1, 0, Crc(w), 1U);
  CHECK(reply[0] == 0xb7);
}

/**
 * @brief 涓?Pipeline 澶栫幆鍏紡鐩稿悓鐨勬湡鏈涘鐩娿€傚崟鐙噸绠楀彧鍙楃數娴佺幆甯﹀ 1/10 鐨勭害鏉熴€?
 */
static void ExpectedOuter(float j, float b, float kt, float wn_hz, float bw_hz,
                          float *vel_kp, float *vel_ki, float *pos_kp)
{
  const float zeta = 0.9f;
  const float k = kt / ((CFG_V_LIMIT / CFG_I_LIMIT_A) * CFG_GEAR_RATIO);
  float wn = FOC_TWO_PI * fminf(wn_hz, 0.1f * bw_hz);
  const float wn_kp = (k * CFG_KP_VEL_MAX + fmaxf(b, 0.0f)) / (2.0f * zeta * j);
  const float wn_ki = sqrtf((k * CFG_KI_VEL_MAX) / j);
  float kp;
  if (wn > wn_kp) { wn = wn_kp; }
  if (wn > wn_ki) { wn = wn_ki; }
  if (wn < FOC_TWO_PI * 2.0f) { wn = FOC_TWO_PI * 2.0f; }
  kp = (2.0f * zeta * wn * j - b) / k;
  if (kp < 0.0f) { kp = 0.0f; }
  *vel_kp = Foc_Clamp(kp, 0.0f, CFG_KP_VEL_MAX);
  *vel_ki = Foc_Clamp((j * wn * wn) / k, 0.0f, CFG_KI_VEL_MAX);
  *pos_kp = Foc_Clamp(wn / 4.0f, 0.0f, CFG_KP_POS_MAX);
}

static uint32_t StageWord(uint8_t index)
{
  Frame(0x35, index, 0, 0, 1U);
  CHECK(reply[0] == 0x35);
  return (uint32_t)reply[2] | ((uint32_t)reply[3] << 8) |
      ((uint32_t)reply[4] << 16) | ((uint32_t)reply[5] << 24);
}

static void TestRedesignOuter(void)
{
  uint32_t w[PROFILE_WORDS];
  const float kt = 0.105f;
  const float j = 9.6e-5f;
  const float b = 1.0e-4f;
  float vel_kp;
  float vel_ki;
  float pos_kp;
  memset(w, 0, sizeof(w));
  w[PROFILE_W_FLAGS] = PROFILE_HAS_RL | PROFILE_HAS_CURRENT | PROFILE_HAS_PID | PROFILE_HAS_ENC;
  w[PROFILE_W_RS] = Bits(0.5f);
  w[PROFILE_W_LD] = Bits(0.0002f);
  w[PROFILE_W_LQ] = Bits(0.0002f);
  w[PROFILE_W_CUR_KP] = Bits(0.2f);
  w[PROFILE_W_CUR_KI] = Bits(50.0f);
  w[PROFILE_W_ENC] = (uint32_t)CFG_POLE_PAIRS | (1UL << 8) | (1UL << 16);
  w[PROFILE_W_OFFSET] = Bits(1.0f);
  w[PROFILE_W_VEL_KP] = Bits(0.05f);
  w[PROFILE_W_VEL_KI] = Bits(1.0f);
  w[PROFILE_W_POS_KP] = Bits(2.0f);
  w[PROFILE_W_EXT_MAGIC] = PROFILE_EXT_MAGIC;
  w[PROFILE_W_PSI] = Bits(0.01f);
  w[PROFILE_W_KT] = Bits(kt);
  w[PROFILE_W_J] = Bits(j);
  w[PROFILE_W_B] = Bits(b);
  w[PROFILE_W_BW] = Bits(800.0f);
  memset(flash, 0xff, sizeof(flash));
  Reboot();
  Frame(0x37, YP_CM_PROFILE_LOAD, 0, 0, 1U);
  CHECK(reply[0] == 0x37);
  for (unsigned i = 0; i < PROFILE_WORDS; ++i)
  {
    Frame(0x36, (uint8_t)i, 0, w[i], 1U);
    CHECK(reply[0] == 0x36);
  }
  Servo_SetInnerLoop(YP_INNER_LOOP_VOLTAGE);
  Frame(0x37, YP_CM_PROFILE_DESIGN, 0, 240U, 1U);
  CHECK(reply[0] == 0xb7 && reply[2] == YP_CM_ERR_INVALID);
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  Frame(0x37, YP_CM_PROFILE_DESIGN, 1, 240U, 1U);
  CHECK(reply[0] == 0xb7 && reply[2] == YP_CM_ERR_INVALID);
  Frame(0x37, YP_CM_PROFILE_DESIGN, 0, 240U | (1UL << 16), 1U);
  CHECK(reply[0] == 0xb7 && reply[2] == YP_CM_ERR_INVALID);
  Frame(0x37, YP_CM_PROFILE_DESIGN, 0, 39U, 1U);
  CHECK(reply[0] == 0xb7 && reply[2] == YP_CM_ERR_LIMIT);
  Frame(0x37, YP_CM_PROFILE_DESIGN, 0, 801U, 1U);
  CHECK(reply[0] == 0xb7 && reply[2] == YP_CM_ERR_LIMIT);
  Frame(0x37, 3, 0, 0, 1U);
  CHECK(reply[0] == 0xb7 && reply[2] == YP_CM_ERR_INVALID);
  CHECK(StageWord(PROFILE_W_VEL_KP) == Bits(0.05f));
  CHECK(!pwm);
  pwm = 0U;
  Frame(0x37, YP_CM_PROFILE_DESIGN, 0, 800U, 1U);
  CHECK(reply[0] == 0x37 && !pwm);
  ExpectedOuter(j, b, kt, 80.0f, 800.0f, &vel_kp, &vel_ki, &pos_kp);
  CHECK(StageWord(PROFILE_W_VEL_KP) == Bits(vel_kp));
  CHECK(StageWord(PROFILE_W_VEL_KI) == Bits(vel_ki));
  CHECK(StageWord(PROFILE_W_POS_KP) == Bits(pos_kp));
  CHECK(pos_kp > 37.7f);
  CHECK(StageWord(PROFILE_W_POS_KI) == Bits(0.0f));
  CHECK(StageWord(PROFILE_W_POS_KD) == Bits(0.0f));
  CHECK(StageWord(PROFILE_W_RS) == Bits(0.5f));
  CHECK(StageWord(PROFILE_W_CUR_KP) == Bits(0.2f));
  CHECK(StageWord(PROFILE_W_KT) == Bits(kt));
  CHECK(StageWord(PROFILE_W_BW) == Bits(800.0f));
  Frame(0x37, YP_CM_PROFILE_DESIGN, 0, 40U, 1U);
  CHECK(reply[0] == 0x37);
  ExpectedOuter(j, b, kt, 4.0f, 800.0f, &vel_kp, &vel_ki, &pos_kp);
  CHECK(StageWord(PROFILE_W_POS_KP) == Bits(pos_kp));
  CHECK(pos_kp > 6.0f && pos_kp < 7.0f);
  /* 鐢垫祦鐜?200 Hz 鏃讹紝璇锋眰 80 Hz 鍙兘寰楀埌 20 Hz銆?*/
  Frame(0x36, PROFILE_W_BW, 0, Bits(200.0f), 1U);
  CHECK(reply[0] == 0x36);
  Frame(0x37, YP_CM_PROFILE_DESIGN, 0, 800U, 1U);
  CHECK(reply[0] == 0x37);
  ExpectedOuter(j, b, kt, 80.0f, 200.0f, &vel_kp, &vel_ki, &pos_kp);
  CHECK(StageWord(PROFILE_W_POS_KP) == Bits(pos_kp));
  CHECK(pos_kp > 31.0f && pos_kp < 32.0f);
}

static void TestPipelineOuterRequest(void)
{
  const uint16_t token = 0x1234U;
  const uint16_t accepted[] = {0U, YP_CM_WN_DECI_MIN, YP_CM_WN_DECI_MAX};
  const uint16_t rejected[] = {YP_CM_WN_DECI_MIN - 1U, YP_CM_WN_DECI_MAX + 1U, UINT16_MAX};
  for (unsigned i = 0; i < sizeof(accepted) / sizeof(accepted[0]); ++i)
  {
    Reboot();
    Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
    Frame(YP_CM_OP_INFO, YP_CM_INFO_PAGE_PIPE_OUTER, 0U, 0U, 1U);
    CHECK(reply[0] == YP_CM_OP_INFO && ReplyWord(2) == 0U && ReplyWord(4) == 0U && ReplyWord(6) == 0U);
    Frame(YP_CM_OP_PROFILE, YP_CM_PROFILE_LOAD, 0U, 0U, 1U);
    Frame(YP_CM_OP_START, YP_CM_KIND_PIPE, 0U, (uint32_t)token << 16 | rejected[i], 1U);
    CHECK(reply[0] == (YP_CM_OP_START | YP_CM_OP_ERROR) && reply[2] == YP_CM_ERR_LIMIT && !pwm);
    Frame(YP_CM_OP_START, YP_CM_KIND_PIPE, 0U, (uint32_t)token << 16 | accepted[i], 1U);
    CHECK(reply[0] == YP_CM_OP_START);
    Frame(YP_CM_OP_STATUS, (uint8_t)token, (uint8_t)(token >> 8), 0U, 1U);
    CHECK(reply[0] == YP_CM_OP_STATUS && reply[2] == YP_CM_ST_PREPARE);
    Frame(YP_CM_OP_STOP, 0U, 0U, 0U, 1U);
    CHECK(!pwm);
  }
}

static void TestPipelineSettle(void)
{
  Reboot();
  /* 棣栨鍜岃秺鐣屽悗鐨勯噸璇曢兘蹇呴』瀹屾暣绛夊緟 40 ms锛岄噸璇曟椂涓嶉噸鍚帶鍒跺櫒銆?*/
  for (unsigned attempt = 0U; attempt < 2U; ++attempt)
  {
    const float origin = (float)attempt;
    CHECK(Pipeline_Prepare(0U) == 0U);
    CHECK(Pipeline_Start() == 0U);
    CHECK(s_phase == PH_SETTLE && s_ticks == 0U && s_sub == 0U);
    for (uint32_t k = 1U; k <= Ms(45U); ++k)
    {
      /* 宸垎鍒ょǔ鐨勬澘鍗″湪闈欐鏃跺厑璁搁€熷害閫氶亾鏈夊崟鎷嶅皷宄般€?*/
      const float sign = ((k / Ms(1U)) & 1U) ? 1.0f : -1.0f;
      const float jitter = CFG_TUNE_SETTLE_DIFF ? sign : 0.0f;
      const float speed = k % Ms(1U) == 0U ? jitter * 1.1f : 0.0f;
      CHECK(Pipeline_OnPwm(100U, origin + jitter * 0.0007f, speed) == 0U);
      CHECK(s_phase == (k < Ms(40U) ? PH_SETTLE : PH_OFFSET));
    }
    CHECK(s_ticks == Ms(5U));
    CHECK(Pipeline_OnPwm(100U, origin + 0.051f, 0.0f) == YP_CM_ERR_TRAVEL);
    Pipeline_Stop();
    if (attempt == 0U) { s_sub = 1U; } /* 妯℃嫙涓柇鏃堕仐鐣欑殑瀛愰樁娈点€?*/
  }
}

static void TestJm2Defaults(void)
{
  ServoConfig_t cfg;
  Reboot();
  CHECK(fabsf(CFG_MOTOR_R_OHM - 0.65f) < 1e-6f);
  CHECK(fabsf(CFG_MOTOR_KT_NM_A - 0.14f) < 1e-6f);
  CHECK(fabsf(CFG_GEAR_RATIO - (30.0f / 7.0f) * 8.0f) < 1e-6f);
  CHECK(CFG_VERNIER_TEETH1 == 30U && CFG_VERNIER_TEETH2 == 31U);
  Servo_SnapshotConfig(&cfg);
  CHECK(fabsf(cfg.cur_ki - 0.65f * FOC_TWO_PI * CFG_CUR_BW_HZ) < 0.01f);
  Frame(YP_CM_OP_INFO, YP_CM_INFO_PAGE_ENCODER, 0U, 0U, 0U);
  CHECK(reply[0] == YP_CM_OP_INFO && ReplyWord(4) == 34286U);
  Comm_Init(0U);
  request = (CanFrame_t){.id = YP_CAN_MGMT + 1U, .data = {YP_CMD_GET_CURRENT_CONFIG, 17U, 2U}};
  pending = 1U;
  Comm_Process();
  CHECK(ReplyWord(4) == 3429U);
}

static void SimulateJm2L(float henry, uint8_t q_axis, unsigned periods, unsigned drop_every)
{
  const unsigned delay = q_axis ? 3U : 2U;
  const float lsb = CFG_ADC_VREF_V / (CFG_ADC_FULLSCALE * CFG_CSA_GAIN * CFG_SHUNT_OHM);
  const float gain = 1.0f - expf(-CFG_PWM_DT_S * s_rs / henry);
  float voltage[3] = {0}, current = 0.0f;
  uint32_t seed = 11U;
  ArmSquare();
  CHECK(s_half == 24U && fabsf(InductanceVolts() - 0.5f) < 1e-6f);
  for (s_ticks = 1U; s_ticks < periods * 2U * s_half; ++s_ticks)
  {
    if (q_axis) { ApplySquareAligned(InductanceVolts(), 1.0f); }
    else { ApplySquare(InductanceVolts(), 0.0f); }
    /* 鐢ㄥ欢杩熺殑瀹為檯鎸囦护绮剧‘绂绘暎 RL锛屽啀鍙犲姞鍗婄爜鍣０銆丄DC 閲忓寲鍜屽浐瀹氶浂鍋忋€?*/
    current += gain * (voltage[s_ticks % delay] / s_rs - current);
    voltage[s_ticks % delay] = s_v_cmd;
    seed = seed * 1664525U + 1013904223U;
    const float noise = ((float)(seed >> 24) - 127.5f) / 256.0f;
    const float measured = lsb * roundf(current / lsb + noise) + 0.035f;
    s_id = q_axis ? 0.0f : measured;
    s_iq = q_axis ? measured : 0.0f;
    /* 浠呭湪姝ｅ崐鍛ㄤ腑闂翠涪涓€鎷嶏紝棣栨湯閲囨牱浠嶆湁鏁堛€?*/
    s_have_i = drop_every == 0U || s_ticks % (drop_every * 2U * s_half) != 11U;
    NoteL(q_axis);
  }
}

static void TestJm2Inductance(void)
{
  const float loads[] = {0.20e-3f, 0.454e-3f, 0.70e-3f};
  float result;
  Reboot();
  CHECK(Pipeline_Prepare(0U) == 0U);
  CHECK(fabsf(s_v_hi - 1.30f) < 1e-6f && fabsf(s_v_lo - 0.65f) < 1e-6f);
  CHECK(Pipeline_Start() == 0U);
  Enter(PH_RES_HI, 2U);
  /* 娴嬮樆鍏佽 2 A锛屽悎鎴愮數娴佽秴杩囬瀹氬€兼椂绔嬪嵆鍋滄銆?*/
  s_have_i = 1U;
  s_id = 2.0f;
  s_iq = 0.0f;
  CHECK(Pipeline_OnPwm(100U, 0.0f, 0.0f) == 0U);
  s_have_i = 1U;
  s_iq = 1.6f;
  CHECK(Pipeline_OnPwm(100U, 0.0f, 0.0f) == YP_CM_ERR_CURRENT_LIMIT);
  Pipeline_Stop();
  s_rs = 0.7666f;
  for (unsigned i = 0U; i < sizeof(loads) / sizeof(loads[0]); ++i)
  {
    for (uint8_t axis = 0U; axis < 2U; ++axis)
    {
      SimulateJm2L(loads[i], axis, 33U, 4U);
      CHECK(FinishL(&result) == 0U && fabsf(result / loads[i] - 1.0f) < 0.02f);
    }
  }
  SimulateJm2L(loads[0], 0U, 33U, 1U); /* 鍙湁璐熷崐鍛ㄥ畬鏁淬€?*/
  CHECK(FinishL(&result) == YP_CM_ERR_DATA);
  SimulateJm2L(loads[1], 1U, 4U, 0U); /* 蹇界暐棣栧懆鏈熷悗鍙墿涓夊銆?*/
  CHECK(FinishL(&result) == YP_CM_ERR_DATA);
  SimulateJm2L(loads[1], 1U, 5U, 0U);
  CHECK(FinishL(&result) == 0U);
}

static void TestDiffStartupMotion(void)
{
  Reboot();
  /* 浣嶇疆宸垎灏氭湭灏辩华鏃讹紝缁濆浣嶇Щ淇濇姢涔熻鍦ㄨ秺鐣屽綋鎷嶇敓鏁堛€?*/
  CHECK(Pipeline_Prepare(0U) == 0U);
  CHECK(Pipeline_Start() == 0U);
  CHECK(Pipeline_OnPwm(100U, 0.0f, 0.0f) == 0U);
  CHECK(Pipeline_OnPwm(100U, -0.051f, 0.0f) == YP_CM_ERR_TRAVEL);
  Pipeline_Stop();

  /* 鍗充娇鐬椂閫熷害璇绘暟涓洪浂锛屾鍙嶅悜鎸佺画杩愬姩涔熷簲鍦ㄨ秺杩?0.05 rad 涔嬪墠琚瘑鍒€?*/
  for (int dir = -1; dir <= 1; dir += 2)
  {
    uint8_t error = 0U;
    CHECK(Pipeline_Prepare(0U) == 0U);
    CHECK(Pipeline_Start() == 0U);
    for (uint32_t k = 0U; k < Ms(15U) && error == 0U; ++k)
    {
      const float theta = (float)dir * 1.2f * (float)k * CFG_PWM_DT_S;
      error = Pipeline_OnPwm(100U, theta, 0.0f);
    }
    CHECK(error == YP_CM_ERR_TRAVEL && s_phase == PH_SETTLE);
    Pipeline_Stop();
  }
}

static void TestDiffStopWindows(void)
{
  const uint8_t phases[] = {PH_ALIGN, PH_ZERO, PH_FINE_D};
  Reboot();
  CHECK(Pipeline_Prepare(0U) == 0U && Pipeline_Start() == 0U);
  /* 姣忔鍋滈潬浣嶇疆涓嶅悓銆傛柊绐楀彛濉弧涔嬪墠涓嶈兘璁″仠绋筹紝濉弧鍚庝笉鑳借鍗曟媿鍣０鎵撴柇銆?*/
  for (unsigned j = 0U; j < sizeof(phases) / sizeof(phases[0]); ++j)
  {
    Enter(phases[j], 2U);
    s_zero_calm = 0U;
    for (uint32_t k = 1U; k <= Ms(55U); ++k)
    {
      const float jitter = (k / Ms(1U)) % 2U ? 0.0007f : -0.0007f;
      const float speed = k % Ms(1U) == 0U ? 1.1f : 0.0f;
      CHECK(Pipeline_OnPwm(100U, (float)j + jitter, speed) == 0U);
      const uint32_t held = phases[j] == PH_ZERO ? s_zero_calm : s_calm;
      CHECK(held == (k < Ms(10U) ? 0U : k - Ms(10U) + 1U));
    }
  }
  Pipeline_Stop();
}

static void TestZeroSettleTimeout(void)
{
  Reboot();
  CHECK(Pipeline_Prepare(0U) == 0U && Pipeline_Start() == 0U);
  Enter(PH_ZERO, 4U);
  s_zero_calm = 0U;
  s_zero_n = 0U;
  s_pp = 14U;
  /* 鎸佺画鎱㈡紓鏃朵笉鑳介攣闆躲€備娇鐢ㄥ樊鍒嗗垽绋崇殑鏉垮崱鍗充娇鐬椂閫氶亾鎶ラ浂涔熷簲瓒呮椂銆?*/
  for (uint32_t k = 1U; k <= Ms(1200U); ++k)
  {
    const float position = 0.40f * (float)k * CFG_PWM_DT_S;
    const uint8_t error = Pipeline_OnPwm(100U, position, CFG_TUNE_SETTLE_DIFF ? 0.0f : 0.40f);
    CHECK(error == (k == Ms(1200U) ? YP_CM_ERR_ZERO_SETTLE : 0U));
  }
  CHECK(s_zero_n == 0U);
  s_zero_n = s_pp;
  s_zero_sin = s_zero_cos = 0.0f;
  CHECK(FinishZero() == YP_CM_ERR_ZERO);
  Pipeline_Stop();
}

/* GUI 淇濆瓨鍓嶄細 LOAD 澶嶆牳鍘熷弬鏁帮紝鍐嶆寜宸紓鍐欏洖鍊欓€夈€傞浂鍋忎笉鍦?173 瀛椾腑銆?*/
static void TestPipelineSaveOffsets(void)
{
  for (unsigned changed = 0U; changed < 2U; ++changed)
  {
    uint32_t candidate[PROFILE_WORDS], live[PROFILE_WORDS];
    memset(flash, 0xff, sizeof(flash));
    memset(metadata, 0xff, sizeof(metadata));
    Reboot();
    Adc_SetCurrentOffset(2047.0f, 2049.0f);
    ReadStage(live, 0U);
    Frame(YP_CM_OP_START, YP_CM_KIND_PIPE, 0U, 21UL << 16, 0U);
    CHECK(reply[0] == YP_CM_OP_START);
    Simulate(5U);
    CHECK(s_started && s_phase == PH_SETTLE);
    /* 璺冲埌鏍″噯鏈€鍚庝竴涓眰瑙ｄ换鍔★紝璧板疄闄呮殏瀛樸€佸叧妗ュ拰鎭㈠璺緞銆?*/
    s_rs = 0.63f;
    s_ld = 0.00028f;
    s_lq = 0.00036f;
    s_mean_a = 2008.25f;
    s_mean_b = 2009.5f;
    s_pp = CFG_POLE_PAIRS;
    s_offset = 1.5f;
    s_dir = s_torque = 1;
    s_psi = 0.0067f;
    s_j = 0.00005f;
    s_kt = 0.14f;
    s_b = s_coulomb_a = 0.0f;
    DesignCurrent();
    DesignSpeed();
    Request(JOB_FINISH);
    Commission_Service();
    Status();
    CHECK(reply[2] == YP_CM_ST_DONE && !pwm);
    Pipeline_WriteStage(candidate);
    Frame(YP_CM_OP_STOP, 0U, 0U, 0U, 0U);
    CHECK(adc_offset[0] == 2047.0f && adc_offset[1] == 2049.0f);
    ReadStage(live, 0U);
    if (changed) { candidate[PROFILE_W_OFFSET] = Bits(1.6f); }
    for (unsigned i = 0; i < PROFILE_WORDS; ++i)
    {
      if (live[i] != candidate[i]) { Frame(YP_CM_OP_WRITE, (uint8_t)i, 0U, candidate[i], 0U); }
    }
    Frame(YP_CM_OP_PROFILE, YP_CM_PROFILE_COMMIT, 0U, Crc(candidate), 0U);
    CHECK(reply[0] == YP_CM_OP_PROFILE && !pwm);
    Adc_SetCurrentOffset(2048.0f, 2048.0f);
    Reboot();
    CHECK(adc_offset[0] == (changed ? 2047.0f : 2008.25f));
    CHECK(adc_offset[1] == (changed ? 2049.0f : 2009.5f));
  }
}

static void TestSaveAfterCommandTimeout(void)
{
  uint32_t before[PROFILE_WORDS], after[PROFILE_WORDS], crc;
  const unsigned initial_writes = writes;
  memset(flash, 0xff, sizeof(flash));
  memset(metadata, 0xff, sizeof(metadata));
  Reboot();
  Servo_ResumeAfterFlash(SERVO_RUN);
  Servo_SetCtrlMode(SERVO_CTRL_POSITION);
  ReadStage(before, 1U);
  Servo_SetPositionCmd(0.0f, 1.0f);
  Servo_RenewCommandLease();
  for (unsigned i = 0U; i < CFG_CTRL_HZ && !Servo_GetFault(); ++i) { Servo_OnCtrlIsr(); }
  CHECK(Servo_GetFault() == SERVO_FAULT_CMD_TIMEOUT);
  /* DISABLE 鍏虫ˉ浣嗕笉娓呴櫎鏁呴殰銆傚悎娉曞€欓€変篃蹇呴』鎷掓敹锛屼笖涓嶆敼鍙樺師璁板綍銆?*/
  (void)Servo_PauseForFlash();
  StageAlignment(1.25f, 1U, &crc);
  Frame(YP_CM_OP_PROFILE, YP_CM_PROFILE_COMMIT, 0U, crc, 1U);
  CHECK(reply[0] == (YP_CM_OP_PROFILE | 0x80U) && reply[2] == YP_CM_ERR_FAULT);
  CHECK(!pwm && writes == initial_writes && Servo_GetFault() == SERVO_FAULT_CMD_TIMEOUT);
  ReadStage(after, 1U);
  CHECK(memcmp(before, after, sizeof(before)) == 0);
}

static void TestPipelineCurrentGains(void)
{
  /* G4 鍘嗗彶鍙傛暟銆佷氦鎹?d/q 鐢垫劅鍜屾湭闄愬箙鐨勫鐓х粍銆?*/
  const float inductance[][2] = {{91e-6f, 123e-6f}, {123e-6f, 91e-6f}, {30e-6f, 40e-6f}};
  for (unsigned i = 0; i < sizeof(inductance) / sizeof(inductance[0]); ++i)
  {
    uint32_t words[PROFILE_WORDS];
    ServoConfig_t trial, loaded;
    memset(flash, 0xff, sizeof(flash));
    memset(metadata, 0xff, sizeof(metadata));
    Reboot();
    CHECK(Pipeline_Prepare(0U) == 0U);
    s_rs = 0.2033f;
    s_ld = inductance[i][0];
    s_lq = inductance[i][1];
    DesignCurrent();
    Servo_SnapshotConfig(&trial);
    CHECK(fmaxf(trial.cur_kp_d, trial.cur_kp_q) <= KpCap() + 1e-6f);
    CHECK(fabsf(trial.cur_kp_d / s_ld - trial.cur_ki / s_rs) < 0.002f);
    CHECK(fabsf(trial.cur_kp_q / s_lq - trial.cur_ki / s_rs) < 0.002f);
    if (i == 2U) { CHECK(fabsf(s_bw - 1000.0f) < 0.001f); }

    /* 鏆傚瓨浠呭啓 q 杞存瘮渚嬶紝浣跨敤鐪熷疄鐨勬彁浜ゃ€佸垵濮嬪寲鍜屽鐩婃仮澶嶈矾寰勩€?*/
    ReadStage(words, 0U);
    words[PROFILE_W_FLAGS] = PROFILE_HAS_RL | PROFILE_HAS_CURRENT;
    words[PROFILE_W_RS] = Bits(s_rs);
    words[PROFILE_W_LD] = Bits(s_ld);
    words[PROFILE_W_LQ] = Bits(s_lq);
    for (unsigned j = 0U; j <= PROFILE_W_LQ; ++j)
    {
      Frame(YP_CM_OP_WRITE, (uint8_t)j, 0U, words[j], 0U);
      CHECK(reply[0] == YP_CM_OP_WRITE);
    }
    Frame(YP_CM_OP_PROFILE, YP_CM_PROFILE_COMMIT, 0U, Crc(words), 0U);
    CHECK(reply[0] == YP_CM_OP_PROFILE && !pwm);
    Reboot();
    Commission_ApplyControl();
    Servo_SnapshotConfig(&loaded);
    CHECK(fabsf(loaded.cur_kp_d - trial.cur_kp_d) < 1e-6f);
    CHECK(loaded.cur_kp_q == trial.cur_kp_q && loaded.cur_ki == trial.cur_ki);
  }
}

static void TestDynSpeed(void)
{
  /* 姝ｅ弽杞潎璺ㄨ繃澶氭鐜舰缂撳啿鍥炵粫銆傛竻绌哄悗瑕佸啀娆℃敹婊?10 涓偣銆?*/
  const float speeds[] = {40.0f, -40.0f, 0.0f};
  for (unsigned i = 0U; i < sizeof(speeds) / sizeof(speeds[0]); ++i)
  {
    DynClearSpeed();
    for (uint32_t k = 1U; k <= Ms(35U); ++k)
    {
      const float theta = speeds[i] * (float)k * CFG_PWM_DT_S;
      const float measured = DynSpeed(theta);
      if (k < Ms(10U)) { CHECK(measured == 0.0f); }
      else { CHECK(fabsf(measured - speeds[i]) < 1e-3f); }
    }
  }
}

static void TestDynWindow(void)
{
  /* 鎭掑姞閫熷害 100 rad/s虏锛孖q 姣忕澧為暱 10 A銆傞灏惧樊鍒嗛€熷害瀵瑰簲 5.5 鍜?20.5 ms銆?*/
  BeginDyn();
  s_have_i = 1U;
  s_torque = 1;
  for (uint32_t k = 1U; k <= Ms(25U); ++k)
  {
    const float t = (float)k * CFG_PWM_DT_S;
    s_iq = 10.0f * t;
    const float wm = DynSpeed(10.0f * t + 50.0f * t * t);
    if (DynSpeedReady()) { NoteDyn(wm, 1); }
    if (k < Ms(25U)) { CHECK(s_ls_n == 0U); }
  }
  /* 15 ms 鍐呭钩鍧囬€熷害 11.3 rad/s锛岀數娴佹寜姣忎釜 PWM 闂撮殧鐨勫彸绔偣绉垎銆?*/
  const float charge = 0.015f * 10.0f * (0.013f + 0.5f * CFG_PWM_DT_S);
  CHECK(s_ls_n == 1U && s_win_points == 1U);
  CHECK(fabsf(s_ls_b[0] - 0.15f * charge) < 1.0e-7f);
  CHECK(fabsf(s_ls_b[1] - 11.3f * 0.015f / 0.20f * charge) < 1.0e-7f);
  CHECK(fabsf(s_ls_b[2] - 0.75f * charge) < 1.0e-7f);
  /* 閲囨牱涓€斿洖钀藉埌閫熷害闂ㄦ浠ヤ笅锛屽凡缁忓紑鍚殑绐楀彛蹇呴』浣滃簾銆?*/
  s_ticks = Ms(25U) + 1U;
  (void)DynSpeed(0.0f);
  CHECK(DynExcite(2.0f) == 0U && s_win_points == 0U);

  /* 鐢垫祦婕忛噰涓€鎷嶏紝閫熷害涓嶆柇娴併€傛弧 9 ms 鐨勬湁鏁堢Н鍒嗗巻鍙插悗鎵嶅彲閲嶆柊寮€绐椼€?*/
  BeginDyn();
  for (uint32_t k = 1U; k <= Ms(20U); ++k)
  {
    s_have_i = (uint8_t)(k != Ms(11U));
    const float wm = DynSpeed(10.0f * (float)k * CFG_PWM_DT_S);
    if (DynSpeedReady()) { NoteDyn(wm, 1); }
    if (k >= Ms(11U) && k < Ms(20U))
    {
      CHECK(fabsf(wm - 10.0f) < 1.0e-3f && s_win_points == 0U);
    }
  }
  CHECK(s_win_points == 1U);
  /* 棣栦釜鏈夋晥绐楀彛鐨勬渶鍚庝竴鐐规濂借揪鍒版粦琛屽垏鎹㈤€熷害銆?*/
  for (uint32_t k = 1U; k <= Ms(15U); ++k)
  {
    s_ticks = Ms(20U) + k;
    (void)DynSpeed(10.0f * (float)s_ticks * CFG_PWM_DT_S);
    CHECK(DynExcite(k == Ms(15U) ? PIPE_DYN_W_HI : 10.0f) == 0U);
  }
  CHECK(s_ls_accel == 1U && s_dyn_phase == 1U);
}

static void TestPipelineDyn(uint8_t locked, int8_t torque_dir)
{
  /* 6006 鐢ㄤ竴缁勫巻鍙插€欓€夊弬鏁帮紝璧锋鎸?705 mA 娴嬭瘯杈圭晫銆?*/
  const uint8_t is6006 = CFG_MOTOR_MODEL == 6006U;
  const float breakaway = is6006 ? 0.705f : (CFG_MOTOR_MODEL == 6012U ? 0.80f : 0.35f);
  const float inertia = is6006 ? 0.0000673f : 0.00018f;
  const float kt = is6006 ? 0.05457f : CFG_MOTOR_KT_NM_A;
  const float coulomb = is6006 ? 0.336f : 0.15f;
  const float limit = is6006 ? 0.90f : (CFG_MOTOR_MODEL == 6012U ? 1.50f : 0.70f);
  const float ramp = CFG_MOTOR_MODEL == 6012U ? 0.006f : 0.002f;
  const float switch_speed = BOARD_ID == YP_BOARD_YH_JM2 ? 23.0f : 40.0f;
  float theta = 0.0f, speed = 0.0f, iq = 0.0f;
  float peak = 0.0f, max_step = 0.0f, previous = 0.0f;
  unsigned coasts = 0U;
  Reboot();
  CHECK(Pipeline_Prepare(240U) == 0U);
  CHECK(Pipeline_Start() == 0U);
  s_pp = CFG_POLE_PAIRS;
  s_torque = torque_dir;
  s_rs = is6006 ? 0.2102f : (CFG_MOTOR_MODEL == 6012U ? 0.285f : CFG_MOTOR_R_OHM);
  s_bw = 1000.0f;
  Enter(PH_DYN, 6U);
  for (uint32_t k = 0U; k < Ms(8500U); ++k)
  {
    ServoTelemetry_t tel;
    Servo_GetTelemetry(&tel);
    const float cmd = tel.t_ref * (CFG_I_LIMIT_A / CFG_V_LIMIT);
    peak = fmaxf(peak, fabsf(cmd));
    if (s_dyn_round == 0U && previous > 0.0f) { max_step = fmaxf(max_step, cmd - previous); }
    previous = cmd;

    /* 鍔涚煩鎸囦护鍜屾満姊版柟绋嬫寜姝ｆ柟鍚戯紝鐢垫祦涓庣數鍘嬮噰鏍锋寜瀹為檯 q 杞存柟鍚戙€?*/
    iq += 0.25f * (cmd - iq);
    if (!locked && (speed != 0.0f || fabsf(iq) >= breakaway))
    {
      const float friction = copysignf(coulomb, speed == 0.0f ? iq : speed);
      const float torque = (iq - friction) * kt - 0.00012f * speed;
      const float next = speed + CFG_PWM_DT_S * torque / inertia;
      speed = next * speed < 0.0f ? 0.0f : next;
      theta += speed * CFG_PWM_DT_S;
    }
    s_iq = (float)torque_dir * iq;
    s_vq = (float)torque_dir * (s_rs * iq + speed * kt / 1.5f);
    s_have_i = 1U;
    const uint8_t phase = s_dyn_phase;
    CHECK(Pipeline_OnPwm(100U, theta, speed) == 0U);
    if (phase == 0U && s_dyn_phase == 1U)
    {
      coasts++;
      if (!locked) { CHECK(fabsf(s_dyn_w0) >= switch_speed && fabsf(s_dyn_w0) < switch_speed + 2.0f); }
    }
    if (Pipeline_Solve()) { break; }
  }
  CHECK(fabsf(max_step - ramp) < 1e-6f && peak <= limit + 1e-6f);
  CHECK(coasts == (BOARD_ID == YP_BOARD_YH_JM2 ? 8U : 6U));
  CHECK(s_job_solved && s_job == JOB_DYN);
  if (locked)
  {
    CHECK(fabsf(peak - limit) < 1e-6f);
    CHECK(Pipeline_Commit() == YP_CM_ERR_DATA);
  }
  else
  {
    CHECK(Pipeline_Commit() == 0U && Pipeline_UiStep() == 7U);
    CHECK(fabsf(s_j - inertia) < 0.02f * inertia);
  }
  Pipeline_Stop();
}

static void TestNonFiniteInputs(void)
{
  float kp = 0.0f;
  float ki = 0.0f;
  ServoAlignment_t alignment;
  ServoEncoderCorrection_t correction;
  CHECK(Foc_Clamp(NAN, -1.0f, 1.0f) == 0.0f && Foc_Clamp(NAN, 2.0f, 3.0f) == 2.0f);
  Servo_SetVelocityGains(0.3f, 0.0f);
  Servo_SetVelocityGains(NAN, 1.0f);
  Servo_SetVelocityGains(0.1f, INFINITY);
  Servo_GetVelocityGains(&kp, &ki);
  CHECK(kp == 0.3f && ki == 0.0f);
  Servo_GetAlignment(&alignment);
  alignment.electrical_offset_rad = NAN;
  CHECK(!Servo_ApplyAlignment(&alignment));
  Servo_GetEncoderCorrection(&correction);
  correction.sin1_rad = NAN;
  CHECK(!Servo_ApplyEncoderCorrection(&correction));
}

#ifdef TEST_YH_JM
static void TestJmCurrentLimits(void)
{
  Reboot();
  Comm_Init(1U);
  Servo_SetCtrlMode(SERVO_CTRL_MOTION);
  Servo_SetInnerLoop(YP_INNER_LOOP_CURRENT);
  Servo_SetMode(SERVO_RUN);
  Servo_SetGains(0, 0);
  CHECK(DriveFrame(YP_CAN_IQ_CMD, 3201) == 0.0f && !pwm);
  CHECK(fabsf(DriveFrame(YP_CAN_IQ_CMD, 3200) - 3.2f) < 0.001f && pwm);
  for (unsigned i = 0U; i < 43U * CFG_CTRL_HZ; ++i)
  {
    CHECK(Protect_Thermal(3.2f * 3.2f) == 0U);
  }
  CHECK(Protect_Warning() == SERVO_WARN_CURRENT_LIMIT);
  CHECK(fabsf(DriveFrame(YP_CAN_IQ_CMD, 3200) - 1.7f) < 0.001f);
  CHECK(fabsf(DriveFrame(YP_CAN_IQ_CMD, (uint16_t)-3200) + 1.7f) < 0.001f);
  CHECK(fold_events == 1U);
  CHECK(DriveFrame(YP_CAN_MGMT, 2) == 0.0f && !pwm);
}
#endif

int main(void)
{
  memset(flash, 0xff, sizeof(flash));
  memset(metadata, 0xff, sizeof(metadata));
  TestPipelineSettle();
  if (BOARD_ID == YP_BOARD_YH_JM2)
  {
    TestJm2Defaults();
    TestJm2Inductance();
  }
  if (CFG_TUNE_SETTLE_DIFF)
  {
    TestDiffStartupMotion();
    TestDiffStopWindows();
  }
  TestZeroSettleTimeout();
  TestDynSpeed();
  TestDynWindow();
  TestPipelineDyn(1U, 1);
  TestPipelineDyn(0U, 1);
  TestPipelineDyn(0U, -1);
  TestNonFiniteInputs();
  TestGuards();
  TestStorage();
  TestZero();
  if (CFG_MOTOR_MODEL == 6006U) { Test6006Voltages(); }
  TestResistancePlateaus();
  TestHarmonicProfile();
  TestCoggingFollowsMotion();
  TestForeignProfile();
  TestProfileExtension();
  TestRedesignOuter();
  TestPipelineOuterRequest();
  TestAlignmentCommitGains(YP_INNER_LOOP_CURRENT, 0U);
  TestAlignmentCommitGains(YP_INNER_LOOP_CURRENT, 1U);
  TestAlignmentCommitGains(YP_INNER_LOOP_VOLTAGE, 1U);
  if (CFG_MOTOR_MODEL == 6012U) { Test6012SingleEncoderMigration(); }
  TestAutotuneTrials();
  TestStagedCommissioning();
  TestFrictionFeedforward();
  TestPositionVelocityReduction();
  TestPositionEnvelope();
  TestPositionProportional();
  TestPipelineCurrentGains();
  TestPipelineSaveOffsets();
  TestSaveAfterCommandTimeout();
#ifdef TEST_YH_JM
  TestJmCurrentLimits();
#endif
  printf("commissioning: %u checks passed\n", checks);
  return 0;
}
