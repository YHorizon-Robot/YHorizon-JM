#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "adc.h"
#include "board.h"
#include "cali.h"
#include "cali_nv.h"
#include "can.h"
#include "config.h"
#include "debug.h"
#include "encoder.h"
#include "node.h"
#include "pwm.h"
#include "servo.h"

static uint16_t s_raw;
static uint8_t s_frame_fail;
static uint32_t s_tick;
static CaliNvData_t s_nv;
static unsigned s_checks;

static void CheckNear(const char *what, float actual, float expected)
{
  s_checks++;
  if (!isfinite(actual) || fabsf(actual - expected) > 0.002f)
  {
    fprintf(stderr, "%s: got %.6f, expected %.6f\n", what, actual, expected);
    exit(1);
  }
}

/* Only hardware and NV I/O are replaced; calibration loading, servo and FOC
 * are the production implementations compiled for the single-encoder board. */
uint32_t Board_IrqLock(void) { return 0U; }
void Board_IrqUnlock(uint32_t mask) { (void)mask; }
uint32_t Board_GetTickMs(void) { return s_tick; }
void Board_DelayMs(uint32_t ms) { s_tick += ms; Servo_OnPwmIsr(); }
void Board_LedSet(uint8_t on) { (void)on; }
void Encoder_Init(void) {}
uint8_t Encoder_ReadFrame(uint16_t *raw, uint8_t *status)
{
  if (s_frame_fail != 0U) { return 0U; }
  *raw = s_raw;
  if (status != NULL) { *status = 0U; }
  return 1U;
}
uint8_t Encoder_ReadRawFast(uint16_t *raw) { *raw = s_raw; return 1U; }
uint8_t Adc_ReadPhaseCurrents(float *a, float *b) { *a = 0; *b = 0; return 1U; }
float Adc_CurrentSampleDelaySeconds(void) { return 0.0f; }
float Adc_GetVbusVolts(void) { return 24.0f; }
uint8_t Adc_CurrentSenseReady(void) { return 1U; }
void Adc_SetCurrentZeroTracking(uint8_t allowed) { (void)allowed; }
void Adc_Service(void) {}
void Adc_RefreshVbus(void) {}
uint8_t Adc_TempSensorPresent(void) { return 0U; }
uint8_t Adc_GetTempRaw(uint16_t *raw) { (void)raw; return 0U; }
void Pwm_ApplyDuty(float a, float b, float c) { (void)a; (void)b; (void)c; }
void Pwm_ApplyDutyEarly(float a, float b, float c) { Pwm_ApplyDuty(a, b, c); }
void Pwm_EnableOutputs(void) {}
void Pwm_DisableOutputs(void) {}
void CtrlTimer_Start(void) {}
void Can_Service(void) {}
void Can_StopForFlash(void) {}
void Can_Restart(void) {}
uint8_t Can_Send(uint32_t id, const uint8_t data[8]) { (void)id; (void)data; return 1U; }
uint8_t Node_GetId(void) { return 1U; }
void Dbg_Printf(const char *fmt, ...) { (void)fmt; }
uint8_t CaliNv_Load(CaliNvData_t *out) { *out = s_nv; return 1U; }
uint8_t CaliNv_Save(const CaliNvData_t *in) { (void)in; abort(); }

static void Sample(float angle)
{
  float wrapped = fmodf(angle, FOC_TWO_PI);
  if (wrapped < 0.0f) { wrapped += FOC_TWO_PI; }
  s_raw = (uint16_t)(wrapped * (float)ENCODER_CPR / FOC_TWO_PI);
  Servo_OnPwmIsr();
}

static float Position(void)
{
  ServoTelemetry_t tel;
  Servo_GetTelemetry(&tel);
  return tel.p_act;
}

static void Boot(int8_t direction, float angle, float zero, uint8_t frame_fail)
{
  Servo_Init();
  Sample(angle); /* Last valid ISR sample is also available to the fallback. */
  s_nv = (CaliNvData_t){0};
  s_nv.pole_pairs = CFG_POLE_PAIRS;
  s_nv.encoder_dir = direction;
  s_nv.closed_loop_dir = 1;
  s_nv.mt_zero_rad = zero;
  s_frame_fail = frame_fail;
  if (Cali_Start() == 0U) { fprintf(stderr, "NV startup failed\n"); exit(1); }
  s_frame_fail = 0U;
}

static void CheckGainCompatibility(void)
{
  Boot(1, 0.8f, 0.0f, 0U);
  s_nv.user_gains_valid = 1U;
  s_nv.vel_kp_raw = 123U;
  s_nv.vel_ki_raw = 456U;
  for (unsigned which=0U; which<3U; ++which)
  {
    float kp, ki;
    s_nv.user_gains_inner_loop = (which==0U) ? YP_INNER_LOOP_VOLTAGE : YP_INNER_LOOP_CURRENT;
    s_nv.user_gains_scale_milli = (which==2U) ? 44444U : 1000U;
    Servo_Init(); Sample(0.8f);
    if (Cali_Start()==0U) { fprintf(stderr,"gain load failed\n"); exit(1); }
    Servo_GetVelocityGains(&kp,&ki);
    CheckNear("only matching current gains load",kp,(which==2U)?0.123f:0.0f);
    CheckNear("only matching current gains load",ki,(which==2U)?0.456f:0.0f);
  }
}

int main(void)
{
  static const float starts[] = {0.8f, 0.02f, 6.26f};
  static const float offsets[] = {-0.1f, 0.0f, 0.1f};
  for (int direction = -1; direction <= 1; direction += 2)
  {
    for (unsigned start = 0U; start < sizeof(starts) / sizeof(starts[0]); start++)
    {
      for (int turns = -3; turns <= 3; turns++)
      {
        const float travel = (float)turns * FOC_TWO_PI + 0.2f;
        const float end = starts[start] + travel;
        Boot((int8_t)direction, starts[start], 0.0f, 0U);
        const float initial = Position();
        for (unsigned step = 1U; step <= 256U; step++)
        {
          Sample(starts[start] + travel * (float)step / 256.0f);
        }
        CheckNear("runtime turn accumulation", Position() - initial, direction * travel / CFG_GEAR_RATIO);
        Servo_SetZero();
        const float saved_zero = Servo_GetZeroMotor();
        CheckNear("SET_ZERO", Position(), 0.0f);

        for (uint8_t fallback = 0U; fallback <= 1U; fallback++)
        {
          for (unsigned offset = 0U; offset < sizeof(offsets) / sizeof(offsets[0]); offset++)
          {
            Boot((int8_t)direction, end + offsets[offset], saved_zero, fallback);
            CheckNear("reboot near zero", Position(), direction * offsets[offset] / CFG_GEAR_RATIO);
            Sample(end + offsets[offset] + 0.05f);
            CheckNear("direction after reboot", Position(), direction * (offsets[offset] + 0.05f) / CFG_GEAR_RATIO);
          }
        }
      }
    }
  }
  /* Documented single-turn limit: a restart chooses the saved zero's nearest
   * revolution, not the runtime turn count before power loss. */
  Boot(1, 4.0f, 0.0f, 0U);
  CheckNear("nearest revolution on startup", Position(), (4.0f - FOC_TWO_PI) / CFG_GEAR_RATIO);
  CheckGainCompatibility();
  printf("PASS: %u single-encoder checks, including calibration-load fallback\n", s_checks);
  return 0;
}
