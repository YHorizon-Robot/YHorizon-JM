#include "commission.h"

#include "adc.h"
#include "board.h"
#include "cali.h"
#include "can.h"
#include "config.h"
#include "encoder.h"
#include "foc_encoder.h"
#include "foc_math.h"
#include "cali_nv.h"
#include "node.h"
#include "nv_flash.h"
#include "pipeline.h"
#include "profile_image.h"
#include "protect.h"
#include "pwm.h"
#include "servo.h"

#include "bytes.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/**
 * @brief 试验内部的过渡态，不上报。只在 Commission_Service 一次调用内出现：锁外写试验配置，
 *        桥仍关着，中断不推进试验；开桥与 YP_CM_ST_RUN 一起在锁内提交。
 */
#define ARMING (YP_CM_ST_FAILED + 1U)
#define SAMPLES 2048U
#define PWM_MS (CFG_PWM_HZ / 1000U)
#define RES_LEVEL_TICKS (200U * PWM_MS)
#define RES_RAMP_TICKS (10U * PWM_MS)
#define SETTLE_TICKS (200U * PWM_MS)
#define SETTLE_TIMEOUT_MS 4000U
#define VELOCITY_RAMP_TICKS (250U * PWM_MS)
/** @brief 试验租约：主机 STATUS 轮询的最长间隔。 */
#define LEASE_TICKS (400U * PWM_MS)
#ifndef CFG_COMMISSION_MOTOR_EXCITATION
#define CFG_COMMISSION_MOTOR_EXCITATION 0U
#endif
#ifndef CFG_COMMISSION_DIAGNOSTICS
#define CFG_COMMISSION_DIAGNOSTICS 0U
#endif
#if CFG_COMMISSION_DIAGNOSTICS
#if (CFG_PWM_HZ % 2000U) != 0U
#error "Commissioning diagnostic sampling requires PWM_HZ divisible by 2000"
#endif
#define DIAGNOSTIC_PERIOD (CFG_PWM_HZ / 2000U)
#define DIAGNOSTIC_START (1800U * PWM_MS - SAMPLES * DIAGNOSTIC_PERIOD)
#define VELOCITY_VARIANT_MAX 4
#else
#define VELOCITY_VARIANT_MAX 2
#endif

typedef struct { uint16_t a, b, c; } Sample;

/**
 * @brief 试验采样和一键辨识临时表共用的工作区。
 *
 * 辨识运行期间只写 scratch。Pipeline_WriteStage 把齿槽表和偏心表拷进参数暂存之后，
 * 这块内存才重新作为采样点。采样读取要等试验结束并恢复配置。
 */
typedef union
{
  Sample samples[SAMPLES];
  PipelineScratch scratch;
} CommissionWork;

/** @brief 最新一槽的参数页镜像。s_have_image 为 0 时没有已保存的参数页。 */
static ProfileImage s_image;
static uint8_t s_have_image;
/** @brief 已提交参数的 RAM 视图：参数页字加上标定记录里的对齐。 */
static uint32_t s_record[PROFILE_WORDS];
static uint8_t s_slot;
static uint32_t s_stage[PROFILE_WORDS];
static uint8_t s_stage_ready;
/** @brief 零偏不在参数字中。上位机保存前会重新 LOAD 并重写候选，用 CRC 绑定本轮零偏。 */
static float s_stage_offset[2];
static uint32_t s_stage_offset_crc;
static uint8_t s_stage_offset_ok;
static uint8_t s_drive_held;
static uint32_t s_drive_seen;
static CommissionWork s_work;
_Static_assert(sizeof(s_work.scratch) <= sizeof(s_work.samples),
               "pipeline scratch exceeds the sample buffer");
static uint32_t s_verified_alignment[5];
static uint8_t s_verified;

static struct
{
  volatile uint8_t state;
  volatile uint8_t error;
  uint8_t kind;
  int8_t variant;
  int16_t arg;
  uint16_t token;
  uint8_t was_calibrated;
  /** @brief 试验开始前的伺服配置和相电流零偏，结束时整体放回。 */
  ServoConfig_t prior;
  float prior_offset[2];
  uint32_t preparation_ms;
  volatile uint32_t settle_ticks;
  uint32_t ticks;
  uint32_t end;
  uint16_t speed_hits;
  uint16_t last_angle_slot;
  volatile uint32_t lease;
  volatile uint16_t count;
  float origin;
  float fixed_elec;
  float vbus;
  float delayed_v;
  float sampled_v;
  float d_pu;
  float q_pu;
  uint16_t raw;
  uint8_t restored;
} s;

static int16_t Milli(float x)
{
  return (int16_t)Foc_Clamp(roundf(1000.0f * x), -32768.0f, 32767.0f);
}

static int16_t CogAt(const uint32_t *words, unsigned i)
{
  return (int16_t)(words[PROFILE_W_TABLE + i / 2U] >> ((i & 1U) * 16U));
}

static uint8_t InRange(float x, float min, float max)
{
  return (uint8_t)(isfinite(x) && x >= min && x <= max);
}

static uint8_t OffsetInRange(float count)
{
  return (uint8_t)(isfinite(count) && count >= (float)CFG_ADC_I_OFFSET_MIN &&
                   count <= (float)CFG_ADC_I_OFFSET_MAX);
}

/**
 * @brief 写入要保存的相电流零偏。
 * @param offsets  流水线测得的 A、B 相零偏；为空时取 ADC 当前值。
 */
static void CaptureOffsets(ProfileImage *image, const float *offsets)
{
  float a = 0.0f;
  float b = 0.0f;
  if (offsets != 0)
  {
    a = offsets[0];
    b = offsets[1];
  }
  else { Adc_GetCurrentOffset(&a, &b); }
  if (OffsetInRange(a)) { image->i_offset_a = a; }
  if (OffsetInRange(b)) { image->i_offset_b = b; }
}

/**
 * @brief 从参数字还原流水线用的机械量。没有 PRF2 时只留下标志里的库仑电流，其余为 0。
 */
static void UnpackExt(const uint32_t *w)
{
  PipelineExt ext;
  unsigned i;
  memset(&ext, 0, sizeof(ext));
  if (w[PROFILE_W_EXT_MAGIC] != PROFILE_EXT_MAGIC)
  {
    if ((w[PROFILE_W_FLAGS] & PROFILE_HAS_FRICTION) != 0U)
    {
      ext.coulomb_a = (float)(w[PROFILE_W_FLAGS] >> PROFILE_FRICTION_SHIFT) * 0.001f;
    }
    Pipeline_Restore(&ext);
    return;
  }
  ext.psi_wb = Profile_Float(w[PROFILE_W_PSI]);
  ext.kt_nm_a = Profile_Float(w[PROFILE_W_KT]);
  ext.j_kgm2 = Profile_Float(w[PROFILE_W_J]);
  ext.b_nm_s = Profile_Float(w[PROFILE_W_B]);
  ext.coulomb_a = Profile_Float(w[PROFILE_W_COULOMB]);
  ext.sin1_rad = Profile_Float(w[PROFILE_W_SIN1]);
  ext.cos1_rad = Profile_Float(w[PROFILE_W_COS1]);
  ext.mit_kp = Profile_Float(w[PROFILE_W_MIT_KP]);
  ext.mit_kd = Profile_Float(w[PROFILE_W_MIT_KD]);
  ext.bandwidth_hz = Profile_Float(w[PROFILE_W_BW]);
  ext.notch_hz = Profile_Float(w[PROFILE_W_NOTCH_HZ]);
  ext.notch_depth = Profile_Float(w[PROFILE_W_NOTCH_DEPTH]);
  for (i = 0U; i < PROFILE_ECC_POINTS; ++i)
  {
    ext.ecc_mrad[i] = (int16_t)(w[PROFILE_W_ECC + i / 2U] >> ((i & 1U) * 16U));
  }
  Pipeline_Restore(&ext);
}

static void DecodeAlignment(const uint32_t *w, CaliNvData_t *nv)
{
  nv->pole_pairs = (uint8_t)w[PROFILE_W_ENC];
  nv->encoder_dir = (int8_t)(w[PROFILE_W_ENC] >> 8);
  nv->closed_loop_dir = (int8_t)(w[PROFILE_W_ENC] >> 16);
  nv->enc2_offset_raw = (int8_t)(w[PROFILE_W_ENC] >> 24);
  nv->enc2_offset_valid = (w[PROFILE_W_FLAGS] & PROFILE_HAS_AUX) != 0U;
  nv->electrical_offset_rad = Profile_Float(w[PROFILE_W_OFFSET]);
}

static void DetachAlignment(uint32_t *w)
{
  w[PROFILE_W_FLAGS] &= ~PROFILE_ALIGNMENT_FLAGS;
  w[PROFILE_W_ENC] = 0U;
  w[PROFILE_W_OFFSET] = 0U;
}

/**
 * @brief 用标定记录里的对齐填参数字的对齐字段。标定记录是对齐的唯一来源。
 */
static void AttachAlignment(uint32_t *w)
{
  CaliNvData_t nv;
  DetachAlignment(w);
  if (!CaliNv_Load(&nv)) { return; }
  w[PROFILE_W_FLAGS] |= PROFILE_HAS_ENC | (nv.enc2_offset_valid ? PROFILE_HAS_AUX : 0U);
  w[PROFILE_W_ENC] = (uint32_t)nv.pole_pairs | ((uint32_t)(uint8_t)nv.encoder_dir << 8) |
                     ((uint32_t)(uint8_t)nv.closed_loop_dir << 16) |
                     (nv.enc2_offset_valid ? (uint32_t)(uint8_t)nv.enc2_offset_raw << 24 : 0U);
  w[PROFILE_W_OFFSET] = Profile_Word(nv.electrical_offset_rad);
}

/**
 * @brief 重建已提交参数的 RAM 视图，并加载其中的流水线机械量。
 */
static void RefreshRecord(void)
{
  if (s_have_image) { memcpy(s_record, s_image.words, sizeof(s_record)); }
  else { memset(s_record, 0, sizeof(s_record)); }
  AttachAlignment(s_record);
  UnpackExt(s_record);
}

static uint8_t ImageOk(const ProfileImage *image, uint32_t *scratch)
{
  if (image->magic != PROFILE_MAGIC || image->motor_model != CFG_MOTOR_MODEL ||
      image->crc != Crc32(image, (uint32_t)offsetof(ProfileImage, crc)) ||
      !Profile_PersistedOk(image->words)) { return 0U; }
  memcpy(scratch, image->words, PROFILE_WORDS * sizeof(uint32_t));
  AttachAlignment(scratch);
  return Profile_Validate(scratch);
}

void Commission_Init(void)
{
  memset(&s_image, 0, sizeof(s_image));
  memset(&s, 0, sizeof(s));
  Pipeline_BindWork(&s_work.scratch);
  Pipeline_Init();
  s_have_image = 0U;
  s_slot = 0U;
  s_stage_ready = 0U;
  s_stage_offset_ok = 0U;
  s_drive_held = 0U;
  s_verified = 0U;
  for (uint8_t slot = 0; slot < 2U; ++slot)
  {
    ProfileImage image;
    NvFlash_ReadSlot(NV_AREA_PROFILE, slot, 0U, &image, sizeof(image));
    if (!ImageOk(&image, s_stage)) { continue; }
    if (!s_have_image || (int32_t)(image.generation - s_image.generation) > 0)
    {
      s_image = image;
      s_have_image = 1U;
      s_slot = slot;
    }
  }
  RefreshRecord();
  if (s_have_image && OffsetInRange(s_image.i_offset_a) && OffsetInRange(s_image.i_offset_b))
  {
    Adc_SetCurrentOffset(s_image.i_offset_a, s_image.i_offset_b);
  }
}

/**
 * @brief 写入另一槽并读回校验，成功后作为已提交参数加载。对齐字段不写入参数页。
 * @param offsets  随参数一起提交的相电流零偏；为空时取 ADC 当前值。
 */
static uint8_t Save(const uint32_t *words, const float *offsets)
{
  ProfileImage image = s_image;
  const uint8_t slot = s_slot ^ 1U;
  image.magic = PROFILE_MAGIC;
  image.generation = s_image.generation + 1U;
  image.motor_model = CFG_MOTOR_MODEL;
  memcpy(image.words, words, sizeof(image.words));
  DetachAlignment(image.words);
  CaptureOffsets(&image, offsets);
  image.pad = 0U;
  image.crc = Crc32(&image, (uint32_t)offsetof(ProfileImage, crc));
  Can_StopForFlash();
  const uint8_t written = NvFlash_WriteSlot(NV_AREA_PROFILE, slot, &image, sizeof(image));
  Can_Restart();
  Adc_RefreshVbus();
  if (!written) { return 0U; }
  /* Read back the new slot before selecting it. The prior slot stays intact. */
  {
    ProfileImage check;
    NvFlash_ReadSlot(NV_AREA_PROFILE, slot, 0U, &check, sizeof(check));
    if (memcmp(&check, &image, sizeof(check)) != 0) { return 0U; }
  }
  s_image = image;
  s_have_image = 1U;
  s_slot = slot;
  s_stage_offset_ok = 0U;
  RefreshRecord();
  if (OffsetInRange(image.i_offset_a) && OffsetInRange(image.i_offset_b))
  {
    Adc_SetCurrentOffset(image.i_offset_a, image.i_offset_b);
  }
  return 1U;
}

/**
 * @brief 把暂存里的对齐写进标定记录。编码器方向改变时零点随之换向，按旧方向存的用户增益作废。
 */
static uint8_t SaveAlignment(const uint32_t *w)
{
  CaliNvData_t nv;
  const uint8_t had = CaliNv_Load(&nv);
  if (!had && !CaliNv_LoadMetadata(&nv)) { memset(&nv, 0, sizeof(nv)); }
  const int8_t old_dir = (had && nv.encoder_dir < 0) ? -1 : 1;
  if (nv.node_id == 0U) { nv.node_id = Node_GetId(); }
  DecodeAlignment(w, &nv);
  if (old_dir != nv.encoder_dir)
  {
    nv.mt_zero_rad = -nv.mt_zero_rad;
    nv.user_gains_valid = 0U;
  }
  Can_StopForFlash();
  const uint8_t ok = CaliNv_Save(&nv);
  Can_Restart();
  Adc_RefreshVbus();
  return ok;
}

/**
 * @brief 设置参数字里的电流环增益，以及参数拥有的外环和 MIT 增益。
 */
static void ApplyGains(const uint32_t *w)
{
  if (w[PROFILE_W_FLAGS] & PROFILE_HAS_CURRENT)
  {
    const float kp_q = Profile_Float(w[PROFILE_W_CUR_KP]);
    const float ki = Profile_Float(w[PROFILE_W_CUR_KI]);
    const float rs = Profile_Float(w[PROFILE_W_RS]);
    const float ld = Profile_Float(w[PROFILE_W_LD]);
    const float lq = Profile_Float(w[PROFILE_W_LQ]);
    float kp_d = kp_q;
    /* 同一带宽下 Kp_q / Lq 应等于 Ki / Rs，据此还原 d 轴比例。 */
    if (rs > 0.03f && ld > 0.0f && lq > 0.0f && ki > 1.0f && kp_q > 0.0f)
    {
      const float from_i = ki / rs;
      const float from_q = kp_q / lq;
      if (fabsf(from_i - from_q) < 0.25f * from_i) { kp_d = ld * from_i; }
    }
    Servo_SetDqCurrentGains(kp_d, kp_q, ki);
  }
  if ((w[PROFILE_W_FLAGS] & PROFILE_HAS_PID) && Servo_GetInnerLoop() == YP_INNER_LOOP_CURRENT)
  {
    Servo_SetVelocityGains(Profile_Float(w[PROFILE_W_VEL_KP]), Profile_Float(w[PROFILE_W_VEL_KI]));
    Servo_SetPositionGains(Profile_Float(w[PROFILE_W_POS_KP]), Profile_Float(w[PROFILE_W_POS_KI]), Profile_Float(w[PROFILE_W_POS_KD]));
    if (w[PROFILE_W_EXT_MAGIC] == PROFILE_EXT_MAGIC) { Servo_SetGains(Profile_Float(w[PROFILE_W_MIT_KP]), Profile_Float(w[PROFILE_W_MIT_KD])); }
  }
}

/**
 * @brief 设置参数字里的电流指令陷波，没有 PRF2 时关闭。
 */
static void ApplyNotch(const uint32_t *w)
{
  if (w[PROFILE_W_EXT_MAGIC] == PROFILE_EXT_MAGIC)
  {
    Servo_SetNotch(Profile_Float(w[PROFILE_W_NOTCH_HZ]), 4.0f, Profile_Float(w[PROFILE_W_NOTCH_DEPTH]));
  }
  else { Servo_SetNotch(0.0f, 0.0f, 0.0f); }
}

/**
 * @brief 用参数字整体替换编码器角度修正：两次谐波在主区，一次谐波和误差表在 PRF2。
 * @return 0 表示系数超限或此刻不允许修改。
 */
static uint8_t ApplyCorrection(const uint32_t *w)
{
  ServoEncoderCorrection_t c;
  memset(&c, 0, sizeof(c));
  if (w[PROFILE_W_HARMONIC] == PROFILE_HARMONIC_MAGIC)
  {
    c.sin2_rad = Profile_Float(w[PROFILE_W_SIN2]);
    c.cos2_rad = Profile_Float(w[PROFILE_W_COS2]);
  }
  if (w[PROFILE_W_EXT_MAGIC] == PROFILE_EXT_MAGIC)
  {
    c.sin1_rad = Profile_Float(w[PROFILE_W_SIN1]);
    c.cos1_rad = Profile_Float(w[PROFILE_W_COS1]);
    c.ecc_on = 1U;
    for (unsigned i = 0U; i < FOC_ECC_BINS; ++i)
    {
      c.ecc_mrad[i] = (int16_t)(w[PROFILE_W_ECC + i / 2U] >> ((i & 1U) * 16U));
    }
  }
  return Servo_ApplyEncoderCorrection(&c);
}

static uint8_t ApplyControl(const uint32_t *w)
{
  ApplyGains(w);
  ApplyNotch(w);
  return ApplyCorrection(w);
}

void Commission_ApplyControl(void)
{
  (void)ApplyControl(s_record);
}

float Commission_CurrentBandwidth(void)
{
  const uint32_t *w = s_record;
  return (w[PROFILE_W_FLAGS] & (PROFILE_HAS_RL | PROFILE_HAS_CURRENT)) == (PROFILE_HAS_RL | PROFILE_HAS_CURRENT) ?
      Profile_Float(w[PROFILE_W_CUR_KI]) / (Profile_Float(w[PROFILE_W_RS]) * FOC_TWO_PI) : CFG_CUR_BW_HZ;
}

uint8_t Commission_OwnsGains(void)
{
  return (s_record[PROFILE_W_FLAGS] & PROFILE_HAS_PID) && Servo_GetInnerLoop() == YP_INNER_LOOP_CURRENT;
}

static void ReadControl(float values[7])
{
  Servo_GetCurrentGains(&values[0], &values[1]);
  Servo_GetVelocityGains(&values[2], &values[3]);
  Servo_GetPositionGains(&values[4], &values[5], &values[6]);
}

/* An operator can change live gains without updating the validated profile.
 * In that case the old optional feedforward is no longer qualified. */
static uint8_t FrictionGainsMatch(const uint32_t *w, const float values[7])
{
  if (Profile_Word(values[0]) != w[PROFILE_W_CUR_KP] || Profile_Word(values[1]) != w[PROFILE_W_CUR_KI]) { return 0U; }
  for (unsigned i = 0; i < 5U; ++i)
    if (Profile_Word(values[i + 2U]) != w[PROFILE_W_VEL_KP + i]) { return 0U; }
  return 1U;
}

static void StoreControl(uint32_t *w)
{
  float values[7];
  ReadControl(values);
  if ((w[PROFILE_W_FLAGS] & PROFILE_HAS_FRICTION) && Servo_GetInnerLoop() == YP_INNER_LOOP_CURRENT &&
      !FrictionGainsMatch(w, values)) { w[PROFILE_W_FLAGS] &= ~PROFILE_FRICTION_MASK; }
  w[PROFILE_W_CUR_KP] = Profile_Word(values[0]);
  w[PROFILE_W_CUR_KI] = Profile_Word(values[1]);
  /* The persisted outer gains belong to the current-loop control scale. */
  if (!(w[PROFILE_W_FLAGS] & PROFILE_HAS_PID) || Servo_GetInnerLoop() == YP_INNER_LOOP_CURRENT)
    for (unsigned i = 0; i < 5U; ++i) { w[PROFILE_W_VEL_KP + i] = Profile_Word(values[i + 2U]); }
}

uint8_t Commission_SaveGains(void)
{
  uint32_t w[PROFILE_WORDS];
  memcpy(w, s_record, sizeof(w));
  float v[7];
  ReadControl(v);
  for (unsigned i = 0; i < 5U; ++i) { w[PROFILE_W_VEL_KP + i] = Profile_Word(v[i + 2U]); }
  if (memcmp(w + PROFILE_W_VEL_KP, s_record + PROFILE_W_VEL_KP, 5U * sizeof(uint32_t)))
    w[PROFILE_W_FLAGS] &= ~PROFILE_FRICTION_MASK;
  return Save(w, 0);
}

static void ReadAlignment(CaliNvData_t *nv)
{
  ServoAlignment_t alignment;
  Servo_GetAlignment(&alignment);
  nv->pole_pairs = alignment.pole_pairs;
  nv->encoder_dir = alignment.encoder_dir;
  nv->electrical_offset_rad = alignment.electrical_offset_rad;
  nv->closed_loop_dir = alignment.closed_loop_dir;
  nv->enc2_offset_raw = (int8_t)roundf(alignment.vernier_offset * 256.0f);
  nv->mt_zero_rad = Servo_GetZeroMotor();
}

static void StageFromLive(void)
{
  memcpy(s_stage, s_record, sizeof(s_stage));
  StoreControl(s_stage);
  s_stage_ready = 1U;
}

uint8_t Commission_Active(void)
{
  return s.state != YP_CM_ST_IDLE && !s.restored;
}

static uint8_t DriveHeld(void)
{
  return s_drive_held && (uint32_t)(Board_GetTickMs() - s_drive_seen) < 2000U;
}

uint8_t Commission_BlocksDrive(void)
{
  return Commission_Active() || DriveHeld();
}

static void End(uint8_t error)
{
  (void)Servo_PauseForFlash();
  s.error = error;
  s.state = error == 0U ? YP_CM_ST_DONE : YP_CM_ST_FAILED;
}

void Commission_Abort(void)
{
  const uint32_t lock = Board_IrqLock();
  s_drive_held = 0U;
  if (s.state == YP_CM_ST_PREPARE || s.state == YP_CM_ST_RUN) { End(YP_CM_ERR_TIMEOUT); }
  Board_IrqUnlock(lock);
}

static void Push(uint16_t a, uint16_t b, uint16_t c)
{
  if (s.count >= SAMPLES) { End(YP_CM_ERR_DATA); return; }
  s_work.samples[s.count++] = (Sample){a, b, c};
}

static uint8_t ApplyAlignment(const CaliNvData_t *a)
{
  const ServoAlignment_t alignment = {
    .pole_pairs = a->pole_pairs,
    .encoder_dir = a->encoder_dir,
    .closed_loop_dir = a->closed_loop_dir,
    .electrical_offset_rad = a->electrical_offset_rad,
    .vernier_offset = (float)a->enc2_offset_raw / 256.0f,
  };
  return Servo_ApplyAlignment(&alignment);
}

static void AlignmentKey(uint32_t key[5])
{
  key[0] = s_stage[PROFILE_W_ENC];
  key[1] = s_stage[PROFILE_W_OFFSET];
  memcpy(key + 2, s_stage + PROFILE_W_SIN2, 3U * sizeof(uint32_t));
}

static void Restore(void)
{
  if (s.kind == YP_CM_KIND_PIPE) { Pipeline_Stop(); }
  if (s.kind == YP_CM_KIND_DIR && s.state == YP_CM_ST_DONE && s.count)
  {
    const int16_t delta = (int16_t)s_work.samples[s.count - 1U].a;
    if (delta >= 45 || delta <= -45)
    {
      AlignmentKey(s_verified_alignment);
      s_verified_alignment[0] = (s_verified_alignment[0] & ~(255UL << 16)) |
                                ((delta > 0 ? 1UL : 255UL) << 16);
      s_verified = 1U;
    }
  }
  (void)Servo_RestoreConfig(&s.prior);
  Adc_SetCurrentOffset(s.prior_offset[0], s.prior_offset[1]);
  if (s.was_calibrated) { Servo_ResumeAfterFlash(SERVO_RUN); }
  s.restored = 1U;
}

/**
 * @brief 写入试验用的对齐、谐波和控制配置。桥关着，在开中断时调用。
 */
static uint8_t Configure(void)
{
  if (s.kind >= YP_CM_KIND_DIR && (s_stage[PROFILE_W_FLAGS] & PROFILE_HAS_ENC))
  {
    CaliNvData_t a = {0};
    DecodeAlignment(s_stage, &a);
    if (!ApplyAlignment(&a)) { return YP_CM_ERR_FAULT; }
  }
  if (s.kind > YP_CM_KIND_LQ && s.kind != YP_CM_KIND_PIPE)
  {
    if (!ApplyControl(s_stage)) { return YP_CM_ERR_FAULT; }
  }
  else if (!ApplyCorrection(s_stage)) { return YP_CM_ERR_FAULT; }
  if (s.kind == YP_CM_KIND_PIPE)
  {
    /**
     * @brief 流水线的 YP_CM_PIPE_LIMIT_MS 上限用这次试验自己的节拍。
     *        不清掉的话，同一次上电里的下一次会接着上次的计数，提前报心跳超时。
     */
    s.ticks = 0U;
    CtrlTimer_Start();
    return Pipeline_Prepare((uint16_t)s.arg);
  }
  if (s.kind > YP_CM_KIND_LQ)
  {
    /* On a blank drive Cali_Start has never enabled the outer-loop timer.
     * SERVO_IDLE and the command gate remain in force outside the trial. */
    if (!s.was_calibrated) { CtrlTimer_Start(); }
    Servo_SetCtrlMode(s.kind == YP_CM_KIND_CURRENT ? SERVO_CTRL_MOTION :
                      s.kind == YP_CM_KIND_POSITION ? SERVO_CTRL_POSITION : SERVO_CTRL_VELOCITY);
  }
  return 0U;
}

/**
 * @brief 开桥并给出第一拍指令。须在关中断时调用，与 YP_CM_ST_RUN 一起提交。
 */
static uint8_t Start(void)
{
  const Foc_Encoder_t *enc = Servo_GetEncoder();
  if (s.kind == YP_CM_KIND_PIPE) { return Pipeline_Start(); }
  s.origin = Foc_EncoderGetMechUnwrapped(enc);
  s.fixed_elec = Foc_EncoderGetElectrical(enc);
  s.ticks = 0U;
  s.speed_hits = 0U;
  s.last_angle_slot = 0U;
  s.d_pu = 0.0f;
  s.q_pu = 0.0f;
  s.delayed_v = 0.0f;
  s.sampled_v = 0.0f;
  s.vbus = Adc_GetVbusVolts();

  if (!Servo_EncoderStable() || !Adc_CurrentSenseReady() ||
      !InRange(s.vbus, CFG_VBUS_GAIN_MIN_V, CFG_VBUS_OV_V)) { return YP_CM_ERR_FAULT; }
  if (s.kind <= YP_CM_KIND_LQ)
  {
    if (!Servo_EnableCalibrationOutputs()) { return YP_CM_ERR_FAULT; }
    if (s.kind == YP_CM_KIND_ENC)
    {
      s.fixed_elec = s.was_calibrated ? Foc_EncoderGetElectrical(enc) : 0.0f;
      Servo_SetOpenloop(0.0f, 0.0f, 0.0f, s.fixed_elec);
    }
    else if (s.kind == YP_CM_KIND_RES) { Servo_SetOpenloop(0.0f, 0.0f, 0.0f, s.fixed_elec); }
    else { Servo_SetVoltageCmd(0.0f, 0.0f); }
  }
  else
  {
    Servo_ResumeAfterFlash(SERVO_RUN);
    if (s.kind == YP_CM_KIND_POSITION)
    {
      ServoTelemetry_t tel;
      Servo_GetTelemetry(&tel);
      Servo_SetPositionCmd(tel.p_act + (float)s.arg * 0.001f, 0.45f);
    }
    else if (s.kind >= YP_CM_KIND_VELOCITY)
      Servo_SetVelocityCmd(s.kind == YP_CM_KIND_VELOCITY && s.variant != 0 ? 0.0f : (float)s.arg * 0.001f);
    else
    {
      /* A zero target establishes current samples before the test step. */
      Servo_SetDirectIq(0.0f);
    }
  }
  return 0U;
}

static void Arm(void)
{
  uint8_t error = Configure();
  const uint32_t lock = Board_IrqLock();
  if (error == 0U) { error = Start(); }
  if (error != 0U) { End(error); }
  else { s.state = YP_CM_ST_RUN; }
  Board_IrqUnlock(lock);
}

/**
 * @brief 提交主循环求出的流水线阶段。成功结束后在锁外写参数暂存并校验。
 */
static void CommitPipeline(void)
{
  const uint32_t lock = Board_IrqLock();
  const uint8_t code = s.state == YP_CM_ST_RUN ? Pipeline_Commit() : 0U;
  if (code != 0U) { End(code == 255U ? 0U : code); }
  Board_IrqUnlock(lock);
  if (code != 255U) { return; }
  Pipeline_WriteStage(s_stage);
  if (!Profile_Validate(s_stage))
  {
    s.error = YP_CM_ERR_DATA;
    s.state = YP_CM_ST_FAILED;
    return;
  }
  s_stage_offset_ok = Pipeline_GetOffsets(&s_stage_offset[0], &s_stage_offset[1]);
  s_stage_offset_crc = Crc32(s_stage, sizeof(s_stage));
  for (uint8_t i = 0U; i < 8U; ++i) { Push((uint16_t)(i * 10U), 0U, 0U); }
}

void Commission_Service(void)
{
  if ((s.state == YP_CM_ST_PREPARE || s.state == YP_CM_ST_RUN) && Servo_GetFault())
  {
    const uint32_t lock = Board_IrqLock();
    if (s.state == YP_CM_ST_PREPARE || s.state == YP_CM_ST_RUN) { End(YP_CM_ERR_FAULT); }
    Board_IrqUnlock(lock);
  }
  if (s.state == YP_CM_ST_PREPARE)
  {
    uint8_t ready = 0U;
    const uint32_t lock = Board_IrqLock();
    const uint32_t elapsed = Board_GetTickMs() - s.preparation_ms;
    if (s.state == YP_CM_ST_PREPARE)
    {
      if (s.kind >= YP_CM_KIND_CURRENT && elapsed >= SETTLE_TIMEOUT_MS) { End(YP_CM_ERR_SETTLE_TIMEOUT); }
      else if ((s.kind >= YP_CM_KIND_CURRENT && s.kind != YP_CM_KIND_PIPE && s.settle_ticks >= SETTLE_TICKS &&
                Adc_CurrentZeroReady()) ||
               ((s.kind < YP_CM_KIND_CURRENT || s.kind == YP_CM_KIND_PIPE) && elapsed >= 3U))
      {
        s.state = ARMING;
        ready = 1U;
      }
    }
    Board_IrqUnlock(lock);
    if (ready) { Arm(); }
  }
  if (s.state == YP_CM_ST_RUN && s.kind == YP_CM_KIND_PIPE && Pipeline_Solve()) { CommitPipeline(); }
  if (s.state == YP_CM_ST_RUN && s.kind == YP_CM_KIND_ENC)
  {
    /* The second SPI encoder is read outside the PWM ISR. Index gaps are rejected
       by the upper-level angular travel and phase-consistency tests. */
    const uint16_t expected = (uint16_t)(s.ticks / (10U * PWM_MS));
    if (expected != s.last_angle_slot && s.ticks > 650U * PWM_MS)
    {
      s.last_angle_slot = expected;
      uint16_t raw1 = 0U, raw2 = 0U;
#if BOARD_HAS_ENCODER2 != 0U
      const uint8_t ok = Servo_SampleVernier(&raw1, &raw2);
#else
      const uint8_t ok = 1U;
      raw1 = s.raw;
#endif
      const uint32_t lock = Board_IrqLock();
      if (s.state == YP_CM_ST_RUN && ok)
      {
        const uint16_t elec = (uint16_t)((uint32_t)(Servo_GetOpenloopElec() * (65536.0f / FOC_TWO_PI)));
        Push(raw1, raw2, elec);
      }
      Board_IrqUnlock(lock);
    }
  }
  if ((s.state == YP_CM_ST_DONE || s.state == YP_CM_ST_FAILED) && !s.restored) { Restore(); }
}

static float LimitTravel(uint8_t kind)
{
  if (kind == YP_CM_KIND_ENC) { return 9.5f; }
  if (kind == YP_CM_KIND_DIR) { return 3.5f; }
  if (kind >= YP_CM_KIND_RES && kind <= YP_CM_KIND_LQ) { return 0.14f; }
  if (kind == YP_CM_KIND_CURRENT) { return 5.0f; }
  if (kind >= YP_CM_KIND_COG) { return 26.0f; }
  return Foc_Clamp(CFG_GEAR_RATIO * 0.85f, 3.0f, 26.0f);
}

uint8_t Commission_Pwm(uint16_t raw, float motor_rad, float motor_speed)
{
  s.raw = raw;
  if (s.state != YP_CM_ST_PREPARE && s.state != YP_CM_ST_RUN) { return 0U; }
  if (s.lease == 0U || --s.lease == 0U) { End(YP_CM_ERR_TIMEOUT); return 1U; }
  if (s.state == YP_CM_ST_PREPARE)
  {
    /* Keep the bridge disabled until every sample in the settling window is
       valid and slow. A rejected sample or any renewed motion restarts it. */
    if (s.kind >= YP_CM_KIND_CURRENT && Servo_EncoderStable() &&
        isfinite(motor_speed) && fabsf(motor_speed) < 0.1f * CFG_GEAR_RATIO)
    {
      if (s.settle_ticks < SETTLE_TICKS) { ++s.settle_ticks; }
    }
    else { s.settle_ticks = 0U; }
    return 0U;
  }
  if (s.kind == YP_CM_KIND_PIPE)
  {
    if (++s.ticks >= s.end) { End(YP_CM_ERR_TIMEOUT); return 1U; }
    const uint8_t code = (Servo_GetFault() != 0U) ? (uint8_t)YP_CM_ERR_FAULT : Pipeline_OnPwm(raw, motor_rad, motor_speed);
    if (code == 0U) { return 0U; }
    End(code);
    return 1U;
  }
  s.sampled_v = s.delayed_v;
  s.delayed_v = (s.kind == YP_CM_KIND_LQ ? s.q_pu : s.d_pu) * s.vbus;
  if (Servo_GetFault() != 0U || !Servo_EncoderStable()) { End(YP_CM_ERR_FAULT); return 1U; }
  if (fabsf(motor_rad - s.origin) > LimitTravel(s.kind)) { End(YP_CM_ERR_TRAVEL); return 1U; }
  const float speed_limit = s.kind >= YP_CM_KIND_COG ? 9.0f :
      s.kind == YP_CM_KIND_ENC || s.kind == YP_CM_KIND_DIR ? 20.0f :
      s.kind >= YP_CM_KIND_VELOCITY ? 2.0f * CFG_GEAR_RATIO : 16.0f;
  if (fabsf(motor_speed) > speed_limit)
  {
    if (++s.speed_hits >= PWM_MS * 3U) { End(YP_CM_ERR_SPEED); return 1U; }
  }
  else { s.speed_hits = 0U; }
  if (++s.ticks >= s.end) { End(0); return 1U; }

  if (s.kind == YP_CM_KIND_VELOCITY && s.variant != 0 && s.ticks <= VELOCITY_RAMP_TICKS)
    Servo_SetVelocityCmd((float)s.arg * 0.001f * (float)s.ticks / (float)VELOCITY_RAMP_TICKS);

  if (s.kind == YP_CM_KIND_ENC)
  {
    const uint32_t ramp_ticks = 90U * PWM_MS;
    if (s.ticks <= ramp_ticks)
    {
      const float ramp = (float)s.ticks / (float)ramp_ticks;
      Servo_SetOpenloop((float)s.arg * 0.001f / s.vbus * ramp, 0.0f, 0.0f, s.fixed_elec);
    }
    if (s.ticks == 500U * PWM_MS)
      Servo_SetOpenloopRate((float)s.variant * 2.0f * FOC_TWO_PI);
  }
  else if (s.kind == YP_CM_KIND_DIR)
  {
    if (s.ticks == 4U * PWM_MS)
      Servo_SetVoltageCmd(0.0f, ((float)s.arg * 0.001f) / s.vbus);
    if (s.ticks % (5U * PWM_MS) == 0U)
      Push((uint16_t)Milli(motor_rad - s.origin), (uint16_t)Milli(motor_speed), raw);
  }
  else if (s.kind >= YP_CM_KIND_RES && s.kind <= YP_CM_KIND_LQ)
  {
    float v;
    if (s.kind == YP_CM_KIND_RES)
    {
      /* Ramp each change before the host's steady-state measurement window. */
      const float levels[] = {0.0f, 0.35f, 0.65f, 1.0f, 0.5f};
      const uint32_t step = s.ticks / RES_LEVEL_TICKS;
      const uint32_t elapsed = s.ticks % RES_LEVEL_TICKS;
      float level = levels[step + 1U];
      if (elapsed < RES_RAMP_TICKS)
      {
        const float alpha = (float)elapsed / (float)RES_RAMP_TICKS;
        level = levels[step] + alpha * (level - levels[step]);
      }
      v = level * (float)s.arg * 0.001f;
    }
    else
    {
      const uint32_t period = (s.ticks < (s.end / 2U)) ? 16U : 28U;
      v = s.ticks < 4U * PWM_MS ? 0.0f :
            ((s.ticks % period < period / 2U) ? 1.0f : -1.0f) * (float)s.arg * 0.001f;
    }
    s.vbus = Adc_GetVbusVolts();
    if (!InRange(s.vbus, CFG_VBUS_GAIN_MIN_V, CFG_VBUS_OV_V)) { End(YP_CM_ERR_FAULT); return 1U; }
    const float pu = Foc_Clamp(v / s.vbus, -CFG_V_LIMIT, CFG_V_LIMIT);
    s.d_pu = s.kind == YP_CM_KIND_LQ ? 0.0f : pu;
    s.q_pu = s.kind == YP_CM_KIND_LQ ? pu : 0.0f;
    if (s.kind == YP_CM_KIND_RES) { Servo_SetOpenloop(s.d_pu, 0.0f, 0.0f, s.fixed_elec); }
    else { Servo_SetVoltageCmd(s.d_pu, s.q_pu); }
  }
  uint8_t sample_motion = s.kind >= YP_CM_KIND_VELOCITY && s.ticks % (5U * PWM_MS) == 0U;
  uint8_t sample_raw = s.kind >= YP_CM_KIND_COG;
#if CFG_COMMISSION_DIAGNOSTICS
  if (s.kind == YP_CM_KIND_VELOCITY && s.variant >= 3)
  {
    /* Capture the final 1024 ms into the existing 12 KiB buffer. The end tick
       above stops before capture, so [776,1800) ms contains exactly 2048 points.
       No CAN traffic or sample draining occurs in the PWM ISR. */
    sample_motion = s.ticks >= DIAGNOSTIC_START &&
                    (s.ticks - DIAGNOSTIC_START) % DIAGNOSTIC_PERIOD == 0U;
    sample_raw = 1U;
  }
#endif
  if (sample_motion)
  {
    ServoTelemetry_t tel;
    Servo_GetTelemetry(&tel);
    const uint16_t position = sample_raw ? raw :
        (uint16_t)Milli((motor_rad - s.origin) * CFG_GEAR_RATIO_INV);
    Push(position, (uint16_t)Milli(tel.v_act), (uint16_t)Milli(tel.iq));
  }
  return s.state != YP_CM_ST_RUN;
}

float Commission_IqLimit(void)
{
  if (s.state == YP_CM_ST_RUN && s.kind == YP_CM_KIND_PIPE) { return CFG_TUNE_PIPE_I_A; }
  return s.state == YP_CM_ST_RUN ? CFG_TUNE_TRIAL_I_A : Protect_CurrentLimit();
}

float Commission_PhaseCurrentLimit(void)
{
  return s.state == YP_CM_ST_RUN ? CFG_TUNE_TRIAL_TRIP_A : CFG_I_TRIP_A;
}

float Commission_LimitIq(float target, int8_t direction)
{
  if (s.state != YP_CM_ST_RUN) { return target; }
  if (s.kind == YP_CM_KIND_CURRENT)
    return s.ticks < 10U * PWM_MS ? 0.0f : (float)(s.arg * direction) * 0.001f;
  if (s.kind == YP_CM_KIND_PIPE) { return Foc_Clamp(target, -CFG_TUNE_PIPE_I_A, CFG_TUNE_PIPE_I_A); }
  return Foc_Clamp(target, -CFG_TUNE_TRIAL_I_A, CFG_TUNE_TRIAL_I_A);
}

uint8_t Commission_DAxisStep(void) { return s.state == YP_CM_ST_RUN && s.kind == YP_CM_KIND_CURRENT && s.variant == 0; }

uint8_t Commission_Current(float elec, float ia, float ib, float iq_ref)
{
  if (s.state != YP_CM_ST_RUN) { return 1U; }
  if (fabsf(ia) > CFG_TUNE_TRIAL_TRIP_A || fabsf(ib) > CFG_TUNE_TRIAL_TRIP_A ||
      fabsf(ia + ib) > CFG_TUNE_TRIAL_TRIP_A)
  { End(YP_CM_ERR_CURRENT_LIMIT); return 0U; }
  if (!InRange(Adc_GetVbusVolts(), CFG_VBUS_GAIN_MIN_V, CFG_VBUS_OV_V))
  { End(YP_CM_ERR_SUPPLY); return 0U; }
  if ((s.kind == YP_CM_KIND_RES && s.ticks % 10U == 0U) ||
      (s.kind >= YP_CM_KIND_LD && s.kind <= YP_CM_KIND_CURRENT))
  {
    const Foc_Dq_t dq = Foc_Park(Foc_Clarke(ia, ib), elec);
    const float measured = (s.kind == YP_CM_KIND_LQ || (s.kind == YP_CM_KIND_CURRENT && s.variant == 1)) ? dq.q : dq.d;
    Push((uint16_t)Milli(measured), (uint16_t)Milli(s.sampled_v),
         s.kind == YP_CM_KIND_CURRENT ? (uint16_t)Milli(iq_ref) : (uint16_t)s.ticks);
  }
  if (s.kind == YP_CM_KIND_PIPE && s.state == YP_CM_ST_RUN) { Pipeline_OnCurrent(elec, ia, ib); }
  return s.state == YP_CM_ST_RUN;
}

/**
 * @brief 按电机单圈编码器原始值给出齿槽补偿电流。
 * @param raw 电机端编码器单圈原始值。
 * @return 补偿电流，单位 A。表未启用、或试验未请求暂存补偿时为 0。
 *
 * 一键流水线按同一个原始计数分 256 格。偏心补偿后的机械角不参与入表或查表，
 * 否则会和按原始计数生成的表错开。运控、速度和位置模式使用同一张表。
 * 补偿从电机轴约 5 rad/s 开始衰减，12 rad/s 时为 0。
 */
float Commission_Cogging(uint16_t raw)
{
  const uint8_t staged = s.state == YP_CM_ST_RUN && (s.kind == YP_CM_KIND_COG_CHECK ||
      (s.kind == YP_CM_KIND_VELOCITY && (s.variant == 2
#if CFG_COMMISSION_DIAGNOSTICS
                             || s.variant == 4
#endif
                            )) || (s.kind == YP_CM_KIND_POSITION && s.variant == 1));
  const uint32_t *w = staged ? s_stage : s_record;
  if (!(w[PROFILE_W_FLAGS] & PROFILE_HAS_COG) || (s.state == YP_CM_ST_RUN && !staged)) { return 0.0f; }
  const float idx = (float)raw * ((float)PROFILE_COG_POINTS / (float)ENCODER_CPR);
  const unsigned i = (unsigned)idx & (PROFILE_COG_POINTS - 1U);
  const float a = (float)CogAt(w, i);
  const float b = (float)CogAt(w, (i + 1U) & (PROFILE_COG_POINTS - 1U));
  /* Fade out above the low-speed region where this map was measured. */
  const float speed = fabsf(Foc_EncoderGetVelocity(Servo_GetEncoder()));
  return 0.001f * (a + (idx - (float)i) * (b - a)) * Foc_Clamp((12.0f - speed) / 7.0f, 0.0f, 1.0f);
}

float Commission_PositionVelocityKp(float kp)
{
  const uint32_t *w = s_record;
  if (s.state == YP_CM_ST_RUN)
  {
    if (s.kind != YP_CM_KIND_POSITION || s.variant != 1) { return kp; }
    w = s_stage;
  }
  return (w[PROFILE_W_FLAGS] & PROFILE_HALF_POSITION_P) ? 0.5f * kp : kp;
}

float Commission_Friction(float velocity_ref, float motor_speed)
{
  const uint32_t *w = s_record;
  if (s.state == YP_CM_ST_RUN)
  {
    /* Keep friction identical during both halves of a cogging comparison.
     * Variant zero is reserved for the original, uncompensated short trial. */
    if (!((s.kind == YP_CM_KIND_VELOCITY && s.variant != 0) ||
          (s.kind == YP_CM_KIND_POSITION && s.variant == 1) || s.kind == YP_CM_KIND_COG || s.kind == YP_CM_KIND_COG_CHECK))
      return 0.0f;
    w = s_stage;
  }
  if (!(w[PROFILE_W_FLAGS] & PROFILE_HAS_FRICTION) || !isfinite(velocity_ref) || !isfinite(motor_speed))
    return 0.0f;
  if (s.state != YP_CM_ST_RUN)
  {
    float values[7];
    ReadControl(values);
    if (!FrictionGainsMatch(w, values)) { return 0.0f; }
  }
  /* Smooth sign near standstill. Never use measured speed to select torque
   * direction: that would feed velocity noise back as positive torque. */
  const float speed = fmaxf(fabsf(motor_speed), fabsf(velocity_ref) * CFG_GEAR_RATIO);
  const float fade = Foc_Clamp((12.0f - speed) / 7.0f, 0.0f, 1.0f);
  return 0.001f * (float)(w[PROFILE_W_FLAGS] >> PROFILE_FRICTION_SHIFT) * fade * velocity_ref /
         sqrtf(velocity_ref * velocity_ref + 0.01f);
}

static uint8_t Begin(const uint8_t *p, uint8_t calibrated)
{
  const uint8_t kind = p[0];
  const int8_t variant = (int8_t)p[1];
  const int16_t arg = (int16_t)Le_Get16(p + 2);
  const uint16_t token = Le_Get16(p + 4);
  const int amount = arg < 0 ? -(int)arg : (int)arg;
  if (Commission_Active()) { return YP_CM_ERR_BUSY; }
  if (DriveHeld() && token != s.token) { return YP_CM_ERR_BUSY; }
  if (Servo_GetFault()) { return YP_CM_ERR_FAULT; }
  if (!s_stage_ready || !token || kind < YP_CM_KIND_ENC || (kind > YP_CM_KIND_COG_CHECK && kind != YP_CM_KIND_PIPE)) { return YP_CM_ERR_INVALID; }
  if (kind != YP_CM_KIND_PIPE && !Profile_Validate(s_stage)) { return YP_CM_ERR_INVALID; }
  if (kind == YP_CM_KIND_PIPE && arg != 0 &&
      (arg < (int16_t)YP_CM_WN_DECI_MIN || arg > (int16_t)YP_CM_WN_DECI_MAX))
  {
    return YP_CM_ERR_LIMIT;
  }
  if ((kind == YP_CM_KIND_VELOCITY && (variant < 0 || variant > VELOCITY_VARIANT_MAX)) ||
      (kind == YP_CM_KIND_POSITION && (variant < 0 || variant > 1)) ||
      ((kind == YP_CM_KIND_RES || kind == YP_CM_KIND_CURRENT) && (variant < 0 || variant > 1)) ||
      (kind != YP_CM_KIND_ENC && kind != YP_CM_KIND_RES && kind != YP_CM_KIND_CURRENT && kind != YP_CM_KIND_VELOCITY &&
       kind != YP_CM_KIND_POSITION && variant != 0)) { return YP_CM_ERR_INVALID; }
  if (kind >= YP_CM_KIND_RES && kind != YP_CM_KIND_PIPE)
  {
    CaliNvData_t live = {0};
    ReadAlignment(&live);
    CaliNvData_t staged = {0};
    DecodeAlignment(s_stage, &staged);
    if (!calibrated || ((s_stage[PROFILE_W_FLAGS] & PROFILE_HAS_ENC) &&
        (live.pole_pairs != staged.pole_pairs || live.encoder_dir != staged.encoder_dir ||
         live.closed_loop_dir != staged.closed_loop_dir ||
         live.electrical_offset_rad != staged.electrical_offset_rad)))
    {
      uint32_t key[5];
      AlignmentKey(key);
      if (!(s_stage[PROFILE_W_FLAGS] & PROFILE_HAS_ENC) || !s_verified ||
          memcmp(key, s_verified_alignment, sizeof(key))) { return YP_CM_ERR_NO_CALI; }
    }
  }
  if (kind == YP_CM_KIND_DIR && !(s_stage[PROFILE_W_FLAGS] & PROFILE_HAS_ENC)) { return YP_CM_ERR_NO_CALI; }
  if (kind >= YP_CM_KIND_CURRENT && Servo_GetInnerLoop() != YP_INNER_LOOP_CURRENT) { return YP_CM_ERR_INVALID; }
  /* Check voltage requests from all hosts before enabling the bridge. */
  const int min_mv = (int)CFG_TUNE_MIN_SWEEP_MV;
#if CFG_COMMISSION_MOTOR_EXCITATION
  if ((kind == YP_CM_KIND_ENC || kind == YP_CM_KIND_DIR || kind == YP_CM_KIND_RES) &&
      arg > 1000.0f * CFG_MOTOR_R_OHM * CFG_TUNE_TRIAL_TRIP_A) { return YP_CM_ERR_LIMIT; }
#endif
  if ((kind == YP_CM_KIND_ENC && ((variant != 1 && variant != -1) || arg < min_mv || arg > 9000)) ||
      (kind == YP_CM_KIND_DIR && (arg < 200 || arg > 3000)) ||
      (kind == YP_CM_KIND_RES && (variant == 1 ? (arg < 50 || arg > 500) : (arg < min_mv || arg > 6000))) ||
      ((kind == YP_CM_KIND_LD || kind == YP_CM_KIND_LQ) && (arg < 150 || arg > 3000)) ||
      (kind == YP_CM_KIND_CURRENT && (amount < 100 || amount > (variant == 1 ? 200 : 500))) ||
      (kind == YP_CM_KIND_VELOCITY && (amount < 100 || amount > 1200)) ||
      (kind == YP_CM_KIND_POSITION && (amount < 20 || amount > 400)) ||
      (kind >= YP_CM_KIND_COG && kind != YP_CM_KIND_PIPE && (amount < 70 || (float)amount * CFG_GEAR_RATIO > 4500.0f))) { return YP_CM_ERR_LIMIT; }
  (void)Servo_PauseForFlash();
  Servo_SnapshotConfig(&s.prior);
  Adc_GetCurrentOffset(&s.prior_offset[0], &s.prior_offset[1]);
  s_stage_offset_ok = 0U;
  if (kind == YP_CM_KIND_DIR || kind == YP_CM_KIND_ENC) { s_verified = 0U; }
  s.kind = kind;
  s.variant = variant;
  s.arg = arg;
  s.token = token;
  s_drive_held = 1U;
  s_drive_seen = Board_GetTickMs();
  s.was_calibrated = calibrated;
  s.lease = LEASE_TICKS;
  s.preparation_ms = Board_GetTickMs();
  s.settle_ticks = 0U;
  s.count = 0U;
  s.error = 0U;
  s.restored = 0U;
  if (kind == YP_CM_KIND_ENC) { s.end = PWM_MS * (1050U + 500U * CFG_POLE_PAIRS); }
  else if (kind == YP_CM_KIND_DIR) { s.end = 230U * PWM_MS; }
  else if (kind == YP_CM_KIND_RES) { s.end = 4U * RES_LEVEL_TICKS; }
  else if (kind == YP_CM_KIND_LD || kind == YP_CM_KIND_LQ) { s.end = 60U * PWM_MS; }
  else if (kind == YP_CM_KIND_CURRENT) { s.end = 42U * PWM_MS; }
  else if (kind == YP_CM_KIND_POSITION) { s.end = 1800U * PWM_MS; }
  else if (kind == YP_CM_KIND_VELOCITY) { s.end = (variant == 0 ? 900U : 1800U) * PWM_MS; }
  else if (kind == YP_CM_KIND_PIPE) { s.end = YP_CM_PIPE_LIMIT_MS * PWM_MS; }
  else
  {
    const float ms = 900.0f + 3.05f * FOC_TWO_PI / ((float)amount * 0.001f * CFG_GEAR_RATIO) * 1000.0f;
    s.end = (uint32_t)Foc_Clamp(ms, 2600.0f, 9800.0f) * PWM_MS;
  }
  s.state = YP_CM_ST_PREPARE;
  return 0U;
}

static void Reply(uint32_t node, uint8_t op, uint8_t seq, const uint8_t *bytes, uint8_t error)
{
  uint8_t reply[8] = {op, seq};
  if (error != 0U) { reply[0] |= 0x80U; reply[2] = error; }
  else { memcpy(reply + 2, bytes, 6U); }
  (void)Can_Send(YP_CAN_COMMISSION + node, reply);
}

/**
 * @brief 把正的有限数乘上倍率，四舍五入后装进 16 位。无效或非正数为 0。
 */
static uint16_t ScaleToU16(float value, float scale)
{
  const float scaled = value * scale + 0.5f;
  if (!isfinite(value) || value <= 0.0f || !(scaled < 65535.0f)) { return 0U; }
  return (uint16_t)scaled;
}

/**
 * @brief 把正的有限数乘上倍率，四舍五入后装进 32 位。无效或非正数为 0。
 */
static uint32_t ScaleToU32(float value, float scale)
{
  const float scaled = value * scale + 0.5f;
  if (!isfinite(value) || value <= 0.0f || !(scaled < 4294967295.0f)) { return 0U; }
  return (uint32_t)scaled;
}

uint8_t Commission_Handle(const uint8_t data[8], uint32_t node, uint8_t calibrated)
{
  const uint8_t *p = data + 2;
  uint8_t bytes[6] = {0};
  uint8_t error = 0U;
  uint8_t aligned = 0U;
  switch (data[0])
  {
    case YP_CM_OP_INFO:
      if (p[0] == YP_CM_INFO_PAGE_BOARD)
      {
        bytes[0] = YP_CM_VERSION;
        bytes[1] = BOARD_ID;
        bytes[2] = (calibrated ? YP_CM_INFO_CALIBRATED : 0U) |
                   (BOARD_HAS_ENCODER2 ? YP_CM_INFO_DUAL : 0U) |
                   ((Servo_GetInnerLoop() == YP_INNER_LOOP_CURRENT) ? YP_CM_INFO_CURRENT_LOOP : 0U) |
                   (CFG_COMMISSION_MOTOR_EXCITATION ? YP_CM_INFO_EXCITATION : 0U);
        bytes[3] = CFG_POLE_PAIRS;
        bytes[4] = BOARD_HAS_ENCODER2 ? CFG_VERNIER_TEETH1 : 0U;
        bytes[5] = BOARD_HAS_ENCODER2 ? CFG_VERNIER_TEETH2 : 0U;
      }
      else if (p[0] == YP_CM_INFO_PAGE_ENCODER)
      {
        bytes[0] = ENCODER_CPR == 65536U ? 16U : 14U;
        bytes[1] = (uint8_t)CFG_ENC2_DIR;
        Le_Put16(bytes + 2, ScaleToU16(CFG_GEAR_RATIO, 1000.0f));
        Le_Put16(bytes + 4, (uint16_t)(CFG_VERNIER_RESIDUE_TOL * 1000.0f));
      }
      else if (p[0] == YP_CM_INFO_PAGE_LIVE)
      {
        Le_Put16(bytes, (uint16_t)Foc_Clamp(1000.0f * Adc_GetVbusVolts(), 0.0f, 65535.0f));
        Le_Put16(bytes + 2, (uint16_t)Milli(CFG_MOTOR_KT_NM_A));
        bytes[4] = (uint8_t)s_record[PROFILE_W_FLAGS];
        bytes[5] = (Servo_GetWarning() & SERVO_WARN_ABS_UNKNOWN) != 0U;
      }
      else if (p[0] == YP_CM_INFO_PAGE_ZERO) { Le_Put32(bytes, Profile_Word(Servo_GetZeroMotor())); }
      else if (p[0] == YP_CM_INFO_PAGE_VOLTAGES)
      {
        /* The host repeats the resistance plateau at 80%. */
        Le_Put16(bytes, (uint16_t)(CFG_TUNE_SWEEP_MV + 0.5f));
        Le_Put16(bytes + 2, (uint16_t)(CFG_TUNE_DIR_MV + 0.5f));
        Le_Put16(bytes + 4, (uint16_t)(CFG_TUNE_RES_MV + 0.5f));
      }
      else if (p[0] == YP_CM_INFO_PAGE_HARMONIC)
      {
        Le_Put32(bytes, PROFILE_HARMONIC_MAGIC);
        Le_Put16(bytes + 4, YP_CM_HARMONIC_MAX_MRAD);
      }
      else if (p[0] == YP_CM_INFO_PAGE_AUTOTUNE)
      {
        Le_Put32(bytes, YP_CM_AUTOTUNE_MAGIC);
        Le_Put16(bytes + 4, YP_CM_CAPS_ALL);
      }
      else if (p[0] == YP_CM_INFO_PAGE_TUNING)
      {
        Le_Put16(bytes, (uint16_t)CFG_TUNE_MIN_SWEEP_MV);
        Le_Put16(bytes + 2, (uint16_t)(CFG_TUNE_TRIAL_I_A * 1000.0f + 0.5f));
        Le_Put16(bytes + 4, (uint16_t)(CFG_FRICTION_MAX_A * 1000.0f + 0.5f));
      }
      else if (p[0] == YP_CM_INFO_PAGE_RL)
      {
        float rs = 0.0f;
        float ld = 0.0f;
        Pipeline_MeasuredRl(&rs, &ld);
        Le_Put16(bytes, ScaleToU16(rs, 1000.0f));
        Le_Put32(bytes + 2, ScaleToU32(ld, 1.0e6f));
      }
      else if (p[0] == YP_CM_INFO_PAGE_PIPE_OUTER)
      {
        const uint32_t lock = Board_IrqLock();
        if (s.kind == YP_CM_KIND_PIPE && s.state == YP_CM_ST_DONE && s.restored)
        {
          Le_Put16(bytes, s.token);
          Le_Put16(bytes + 2, (uint16_t)s.arg);
          Le_Put16(bytes + 4, ScaleToU16(Pipeline_OuterHz(), 10.0f));
        }
        Board_IrqUnlock(lock);
      }
      else { error = YP_CM_ERR_INVALID; }
      break;
    case YP_CM_OP_START:
      error = Begin(p, calibrated);
      break;
    case YP_CM_OP_STATUS:
    {
      const uint32_t lock = Board_IrqLock();
      if (Le_Get16(p) != s.token || s.token == 0U) { error = YP_CM_ERR_INVALID; }
      else
      {
        s.lease = LEASE_TICKS;
        s_drive_seen = Board_GetTickMs();
        bytes[0] = s.state;
        bytes[1] = s.kind;
        Le_Put16(bytes + 2, s.count);
        bytes[4] = s.error;
        bytes[5] = (s.state == YP_CM_ST_RUN && s.kind == YP_CM_KIND_PIPE) ? Pipeline_UiStep() : s.restored;
      }
      Board_IrqUnlock(lock);
      break;
    }
    case YP_CM_OP_SAMPLE:
    {
      const uint16_t i = Le_Get16(p);
      if (Le_Get16(p + 2) != s.token || s.state != YP_CM_ST_DONE || !s.restored || i >= s.count) { error = YP_CM_ERR_DATA; }
      else
      {
        s_drive_seen = Board_GetTickMs();
        Le_Put16(bytes, s_work.samples[i].a);
        Le_Put16(bytes + 2, s_work.samples[i].b);
        Le_Put16(bytes + 4, s_work.samples[i].c);
      }
      break;
    }
    case YP_CM_OP_STOP:
      Commission_Abort();
      break;
    case YP_CM_OP_READ:
      if (Commission_Active()) { error = YP_CM_ERR_BUSY; }
      else if (p[0] >= PROFILE_WORDS || !s_stage_ready) { error = YP_CM_ERR_INVALID; }
      else { Le_Put32(bytes, s_stage[p[0]]); }
      break;
    case YP_CM_OP_WRITE:
      if (Commission_Active()) { error = YP_CM_ERR_BUSY; }
      else if (p[0] >= PROFILE_WORDS || !s_stage_ready) { error = YP_CM_ERR_INVALID; }
      else { s_stage[p[0]] = Le_Get32(p + 2); }
      break;
    case YP_CM_OP_PROFILE:
      if (Commission_BlocksDrive()) { error = YP_CM_ERR_BUSY; }
      else if (p[0] == YP_CM_PROFILE_LOAD) { StageFromLive(); }
      else if (p[0] == YP_CM_PROFILE_DESIGN)
      {
        const uint16_t deci_hz = Le_Get16(p + 2);
        if (p[1] != 0U || p[4] != 0U || p[5] != 0U || !s_stage_ready ||
            Servo_GetInnerLoop() != YP_INNER_LOOP_CURRENT || !Profile_Validate(s_stage))
        {
          error = YP_CM_ERR_INVALID;
        }
        else if (deci_hz < YP_CM_WN_DECI_MIN || deci_hz > YP_CM_WN_DECI_MAX)
        {
          error = YP_CM_ERR_LIMIT;
        }
        else
        {
          error = Pipeline_RedesignOuter(s_stage, (float)deci_hz / 10.0f);
        }
      }
      else if (p[0] != YP_CM_PROFILE_COMMIT || !s_stage_ready || !Profile_Validate(s_stage) ||
               Le_Get32(p + 2) != Crc32(s_stage, sizeof(s_stage)))
      {
        error = YP_CM_ERR_INVALID;
      }
      else if (Servo_GetFault() || !Servo_EncoderStable()) { error = YP_CM_ERR_FAULT; }
      else
      {
        const ServoMode_t previous = Servo_PauseForFlash();
        const float *offsets = s_stage_offset_ok && Le_Get32(p + 2) == s_stage_offset_crc
                             ? s_stage_offset : 0;
        const uint8_t angle_changed = (s_stage[PROFILE_W_FLAGS] & PROFILE_HAS_ENC) &&
            ((s_record[PROFILE_W_FLAGS] & PROFILE_ALIGNMENT_FLAGS) != (s_stage[PROFILE_W_FLAGS] & PROFILE_ALIGNMENT_FLAGS) ||
             s_stage[PROFILE_W_ENC] != s_record[PROFILE_W_ENC] || s_stage[PROFILE_W_OFFSET] != s_record[PROFILE_W_OFFSET]);
        if ((angle_changed && !SaveAlignment(s_stage)) ||
            !Save(s_stage, offsets)) { error = YP_CM_ERR_STORAGE; }
        else if (angle_changed)
        {
          CaliNvData_t nv;
          /* This is a live alignment update. Keep the running outer gains until
             ApplyControl applies any gains owned by the committed profile. */
          const uint8_t valid = CaliNv_Load(&nv);
          nv.user_gains_valid = 0U;
          if (!valid || !Cali_ApplySaved(&nv)) { error = YP_CM_ERR_FAULT; }
          else { aligned = 1U; }
        }
        if (error == 0U) { Commission_ApplyControl(); }
        if (!aligned) { Servo_ResumeAfterFlash(previous); }
      }
      break;
    default: error = YP_CM_ERR_INVALID; break;
  }
  Reply(node, data[0], data[1], bytes, error);
  return aligned;
}
