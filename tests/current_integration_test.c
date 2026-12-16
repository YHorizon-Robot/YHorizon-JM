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
#include "current_sample_timing.h"
#include "encoder.h"
#include "node.h"
#include "multi_axis.h"
#include "nv_flash.h"
#include "pwm.h"
#include "servo.h"

static unsigned checks, writes;
static unsigned sample_reads, early_writes;
static uint8_t pwm_on, sample_result, encoder_ok, sense_ready;
static uint16_t encoder_raw;
static float sample_a, sample_b, vbus, duty[3];
static uint8_t flash[2][64], seq;
static CanFrame_t rx[16], tx[32];
static unsigned rx_read, rx_count, tx_count;
#define CHECK(x) do { ++checks; if (!(x)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
#define NEAR(x,y,e) CHECK(fabsf((x)-(y)) < (e))

uint32_t Board_IrqLock(void) { return 0U; }
void Board_IrqUnlock(uint32_t mask) { (void)mask; }
uint32_t Board_GetTickMs(void) { return 0U; }
uint8_t Encoder_ReadRawFast(uint16_t *raw) { *raw = encoder_raw; return encoder_ok; }
uint8_t Encoder_ReadFrame(uint16_t *raw, uint8_t *status) { (void)status; return Encoder_ReadRawFast(raw); }
uint8_t Adc_ReadPhaseCurrents(float *a, float *b) { ++sample_reads; *a = sample_a; *b = sample_b; return sample_result; }
uint8_t Adc_CurrentSenseReady(void) { return sense_ready; }
float Adc_CurrentSampleDelaySeconds(void) { return 0.0f; }
float Adc_GetVbusVolts(void) { return vbus; }
void Adc_Service(void) {}
void Adc_RefreshVbus(void) {}
uint8_t Adc_TempSensorPresent(void) { return 0U; }
uint8_t Adc_GetTempRaw(uint16_t *raw) { (void)raw; return 0U; }
void Pwm_EnableOutputs(void) { pwm_on = 1U; }
void Pwm_DisableOutputs(void) { pwm_on = 0U; }
void Pwm_ApplyDuty(float a, float b, float c) { duty[0]=a; duty[1]=b; duty[2]=c; }
void Pwm_ApplyDutyEarly(float a, float b, float c) { ++early_writes; Pwm_ApplyDuty(a,b,c); }
uint8_t Node_GetId(void) { return 1U; }
uint8_t Node_ApplyAndReset(uint8_t id) { (void)id; return 1U; }
void Can_StopForFlash(void) {}
void Can_Restart(void) {}
uint8_t Can_Send(uint32_t id, const uint8_t data[8])
{
  CHECK(tx_count < 32U);
  tx[tx_count].id = id;
  memcpy(tx[tx_count++].data, data, 8U);
  return 1U;
}
uint8_t Can_PopRx(CanFrame_t *frame)
{
  if (rx_read == rx_count) { return 0U; }
  *frame = rx[rx_read++]; return 1U;
}
void NvFlash_ReadSlot(NvArea_t area, uint8_t slot, uint32_t offset, void *dst, uint32_t len)
{
  if (area != NV_AREA_CALI) { memset(dst, 0xff, len); return; }
  CHECK(slot < 2U && offset + len <= sizeof(flash[0]));
  memcpy(dst, flash[slot] + offset, len);
}
uint8_t NvFlash_WriteSlot(NvArea_t area, uint8_t slot, const void *data, uint32_t len)
{
  CHECK(pwm_on == 0U); CHECK(area == NV_AREA_CALI && slot < 2U && len <= sizeof(flash[0]));
  memset(flash[slot], 0xff, sizeof(flash[slot])); memcpy(flash[slot], data, len); ++writes; return 1U;
}
/** @brief 槽内记录的代号，紧跟在魔数之后。 */
static uint32_t Generation(unsigned slot)
{
  uint32_t gen;
  memcpy(&gen, flash[slot] + 4, 4);
  return gen == 0xffffffffU ? 0U : gen;
}
static const uint8_t *Newest(void) { return flash[(int32_t)(Generation(1) - Generation(0)) > 0]; }
static uint16_t U16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static void Put16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v >> 8); }
static uint32_t Crc(const uint8_t *data, unsigned n)
{
  uint32_t crc=0xffffffffU;
  for (unsigned i=0; i<n; ++i) { crc^=data[i]; for (unsigned j=0; j<8; ++j) { crc=(crc >> 1)^((0U-(crc&1U))&0xedb88320U); } }
  return ~crc;
}
static void Queue(uint32_t id, const uint8_t data[8])
{
  CHECK(rx_count < 16U); rx[rx_count].id=id; memcpy(rx[rx_count++].data,data,8);
}
static void Begin(void) { rx_read=rx_count=tx_count=0U; }
static void Mgmt(uint8_t cmd, uint8_t arg)
{
  const uint8_t data[8]={cmd,++seq,arg,0,0,0,0,0};
  Begin(); Queue(YP_CAN_MGMT+1U,data); Comm_Process(); CHECK(tx_count > 0U);
}
static void Ack(uint8_t cmd, uint8_t result)
{
  CHECK(tx[0].id==YP_CAN_ACK+1U); CHECK(tx[0].data[0]==cmd); CHECK(tx[0].data[2]==result);
}
static ServoTelemetry_t Telemetry(void) { ServoTelemetry_t t; Servo_GetTelemetry(&t); return t; }
static void Tick(void) { Servo_OnCtrlIsr(); Servo_OnPwmIsr(); }
static void Boot(void)
{
  sample_result=1U; sample_a=sample_b=0; vbus=24; sense_ready=encoder_ok=1;
  encoder_raw=0U;
  pwm_on=0; Servo_Init(); Servo_OnPwmIsr(); Servo_SetMode(SERVO_RUN); Comm_Init(1U); Begin();
}
static void Drive(void)
{
  Servo_SetGains(0,0); Servo_SetMotion(0,0,0.1f);
  for (unsigned i=0;i<40;++i) { Tick(); }
}
static void Recover(void)
{
  sample_result=1U; sample_a=sample_b=0; encoder_ok=sense_ready=1U; vbus=24;
  Servo_OnPwmIsr(); Mgmt(0x04,0); Ack(0x04,0);
  CHECK(Servo_GetFault()==0U); CHECK(Servo_GetMode()==SERVO_RUN); CHECK(pwm_on==0U);
  NEAR(Telemetry().iq_ref,0,0.00001f);
}
/** 静止时 Id/Iq 一阶低通：单拍只跟上一部分，随后收敛到相电流。 */
static void TestCurrentFilter(void)
{
  Boot();
  sample_a = 1.0f;
  sample_b = -0.5f;
  Servo_OnPwmIsr();
  CHECK(Telemetry().id > 0.15f);
  CHECK(Telemetry().id < 0.45f);
  for (unsigned i = 0U; i < 200U; i++) { Servo_OnPwmIsr(); }
  NEAR(Telemetry().id, 1.0f, 0.02f);
  NEAR(Telemetry().iq, 0.0f, 0.02f);
  sample_a = sample_b = 0.0f;
}
static void TestFaults(void)
{
  Boot(); Drive(); CHECK(Telemetry().vq>0);
  const float old_vq=Telemetry().vq;
  sample_result=0; Servo_OnPwmIsr(); CHECK(Servo_GetFault()==0U); NEAR(Telemetry().vq,old_vq,0.00001f);
  Servo_OnPwmIsr(); CHECK(Servo_GetFault()==SERVO_FAULT_CURRENT_SENSE); CHECK(pwm_on==0U);
  Mgmt(0x10,0); CHECK(tx[0].id==YP_CAN_STATUS+1U); CHECK(U16(tx[0].data+1)&SERVO_FAULT_CURRENT_SENSE);
  Mgmt(0x04,0); Ack(0x04,4); Recover(); Drive(); CHECK(pwm_on!=0U);
  sample_result=2; Servo_OnPwmIsr(); CHECK(Servo_GetFault()==SERVO_FAULT_CURRENT_SENSE); Recover();
  /** 单个过流采样被丢弃，连续两个才跳闸。 */
  sample_a=16; sample_b=16; Servo_OnPwmIsr(); CHECK(Servo_GetFault()==0U);
  sample_a=sample_b=0; Servo_OnPwmIsr(); CHECK(Servo_GetFault()==0U);
  sample_a=16; sample_b=16; Servo_OnPwmIsr(); CHECK(Servo_GetFault()==0U);
  Servo_OnPwmIsr(); CHECK(Servo_GetFault()==SERVO_FAULT_OVERCURRENT); Recover();
  sample_a=NAN; Servo_OnPwmIsr(); CHECK(Servo_GetFault()==SERVO_FAULT_CURRENT_SENSE); Recover();
  Drive(); vbus=0;
  for (unsigned i = 0U; i < (CFG_VBUS_UV_CONFIRM - 1U); i++) { Servo_OnPwmIsr(); }
  CHECK(Servo_GetFault()==0U);
  Servo_OnPwmIsr(); CHECK(Servo_GetFault()==SERVO_FAULT_UNDERVOLTAGE); Recover();
  /** 过压不论是否输出都计数；母线降到回馈限制起点以下才能清错。 */
  Drive(); vbus=61;
  for (unsigned i = 0U; i < (CFG_VBUS_OV_CONFIRM - 1U); i++) { Servo_OnPwmIsr(); }
  CHECK(Servo_GetFault()==0U);
  Servo_OnPwmIsr(); CHECK(Servo_GetFault()==SERVO_FAULT_OVER_VOLTAGE); CHECK(pwm_on==0U);
  vbus=56; Servo_OnPwmIsr(); CHECK(Servo_ClearFault()==0U);
  CHECK(Servo_GetWarning()&SERVO_WARN_BUS_VOLTAGE);
  Recover(); CHECK((Servo_GetWarning()&SERVO_WARN_BUS_VOLTAGE)==0U);
  encoder_ok=0; for (unsigned i=0;i<4;++i) { Servo_OnPwmIsr(); }
  CHECK(Servo_GetFault()==SERVO_FAULT_ENCODER); Recover();
}

static void TestDriveDiagnostic(void)
{
  Boot();
  encoder_raw = 0x1234U;
  Servo_SetVoltageCmd(-0.125f, 0.0625f);
  Servo_OnPwmIsr();
  const unsigned writes_before = writes;
  const uint8_t pwm_before = pwm_on;

  Mgmt(0x24, 1);
  Ack(0x24, 3);
  Mgmt(0x24, 0);
  CHECK(tx_count == 1U && tx[0].id == 0x581U);
  CHECK(U16(&tx[0].data[0]) == 0x1234U);
  CHECK((int16_t)U16(&tx[0].data[2]) == -1250);
  CHECK((int16_t)U16(&tx[0].data[4]) == 625);
  CHECK(U16(&tx[0].data[6]) == 0U);
  CHECK(writes == writes_before && pwm_on == pwm_before && Servo_GetMode() == SERVO_VOLTAGE);

  encoder_raw = 0x0100U;
  encoder_ok = 0U;
  Servo_OnPwmIsr();
  Mgmt(0x24, 0);
  CHECK(U16(&tx[0].data[0]) == 0x1234U);
  CHECK(U16(&tx[0].data[6]) == 1U);

  encoder_ok = 1U;
  Servo_OnPwmIsr();
  Mgmt(0x24, 0);
  CHECK(U16(&tx[0].data[0]) == 0x0100U);
  CHECK(U16(&tx[0].data[6]) == 1U);

  Servo_SetMode(SERVO_IDLE);
  encoder_ok = 0U;
  for (uint32_t i = 0U; i < UINT16_MAX - 1U; i++) { Servo_OnPwmIsr(); }
  Mgmt(0x24, 0);
  CHECK(U16(&tx[0].data[6]) == UINT16_MAX);
  Servo_OnPwmIsr();
  Mgmt(0x24, 0);
  CHECK(U16(&tx[0].data[6]) == 0U);

  Servo_OnPwmIsr();
  Boot();
  Mgmt(0x24, 0);
  CHECK(U16(&tx[0].data[6]) == 0U);
}

/** 1.3 运控扩展：DISABLE 关桥、广播停止不回 ACK、GET_FEEDBACK 回反馈、新故障主动上报一次。 */
static void TestControlExt(void)
{
  Boot(); Drive(); CHECK(pwm_on!=0U);
  Mgmt(0x02,0); Ack(0x02,0); CHECK(pwm_on==0U); NEAR(Telemetry().t_ref,0,0.00001f);
  CHECK(Servo_GetMode()==SERVO_RUN);
  Drive(); CHECK(pwm_on!=0U);
  /* DISABLE 不按序号去重：与上一条同序号也必须再次关桥。 */
  {
    const uint8_t again[8]={0x02,seq,0,0,0,0,0,0};
    Begin(); Queue(YP_CAN_MGMT+1U,again); Comm_Process();
    Ack(0x02,0); CHECK(pwm_on==0U);
  }
  Drive(); CHECK(pwm_on!=0U);

  const uint8_t stop[8]={0x02,0,0,0,0,0,0,0};
  Begin(); Queue(YP_CAN_BROADCAST,stop); Comm_Process();
  CHECK(tx_count==0U); CHECK(pwm_on==0U);
  const uint8_t junk[8]={0x04,0,0,0,0,0,0,0};
  Drive(); Begin(); Queue(YP_CAN_BROADCAST,junk); Comm_Process();
  CHECK(tx_count==0U); CHECK(pwm_on!=0U);

  Mgmt(0x11,0); CHECK(tx_count==1U); CHECK(tx[0].id==YP_CAN_FB+1U);
  Mgmt(0x11,0); CHECK(tx[0].id==YP_CAN_FB+1U);

  sample_result=0; Servo_OnPwmIsr(); Servo_OnPwmIsr(); CHECK(Servo_GetFault()==SERVO_FAULT_CURRENT_SENSE);
  Begin(); Comm_Process();
  CHECK(tx_count==1U); CHECK(tx[0].id==YP_CAN_STATUS+1U);
  CHECK(tx[0].data[0]==0x03U); CHECK(U16(tx[0].data+1)&SERVO_FAULT_CURRENT_SENSE);
  Begin(); Comm_Process(); CHECK(tx_count==0U);
  Recover();
}

static void TestEarlyCurrent(void)
{
  Boot();
  const unsigned idle_reads = sample_reads;
  CHECK(Servo_OnCurrentSampleIsr()==0U);
  CHECK(sample_reads==idle_reads && pwm_on==0U);
  Drive();
  const unsigned before = sample_reads;
  const unsigned writes_before = early_writes;
  CHECK(Servo_OnCurrentSampleIsr()==1U);
  CHECK(sample_reads==before+1U && early_writes==writes_before+1U);
  Servo_OnPwmEncoderIsr();
  CHECK(sample_reads==before+1U);

  /* On ADC IRQ loss the valley path retains the missing-sample protection. */
  sample_result=0;
  Servo_OnPwmIsr(); CHECK(Servo_GetFault()==0U);
  Servo_OnPwmIsr(); CHECK(Servo_GetFault()==SERVO_FAULT_CURRENT_SENSE && pwm_on==0U);
  Recover(); Drive();

  /* A ready IRQ with a rail sample consumes the sample and trips immediately. */
  sample_result=2;
  CHECK(Servo_OnCurrentSampleIsr()==1U);
  CHECK(Servo_GetFault()==SERVO_FAULT_CURRENT_SENSE && pwm_on==0U);
  Recover(); Drive();
  Mgmt(0x02,0); Ack(0x02,0);
  CHECK(Servo_OnCurrentSampleIsr()==0U && pwm_on==0U);
}
static void TestProtocolAndFlash(void)
{
  Boot(); Mgmt(0x09,0); CHECK(tx[0].data[5]&8U); CHECK(tx[0].data[5]&0x10U); CHECK(tx[0].data[5]&0x20U); CHECK(tx[0].data[7]==CFG_FW_MINOR);
  Mgmt(0x10,0); CHECK(tx[0].data[7]&0x80U); CHECK((tx[0].data[7]&0x1FU)==0U);
  Mgmt(0x22,0); CHECK(tx[0].id==YP_CAN_CURRENT_CONFIG+1U);
  CHECK(U16(tx[0].data+2)==20000U); CHECK(U16(tx[0].data+4)==4500U); CHECK(U16(tx[0].data+6)==(uint16_t)(CFG_CUR_BW_HZ+0.5f));
  { float kp, ki; Servo_GetCurrentGains(&kp,&ki); Mgmt(0x22,1); CHECK(U16(tx[0].data+2)==(uint16_t)(kp/YP_CUR_KP_LSB+0.5f)); CHECK(U16(tx[0].data+4)==(uint16_t)(ki/YP_CUR_KI_LSB+0.5f)); } CHECK(U16(tx[0].data+6)==20000U);
  Mgmt(0x22,2); CHECK(tx[0].id==YP_CAN_CURRENT_CONFIG+1U);
  CHECK(tx[0].data[0]==2U);
  CHECK(U16(tx[0].data+2)==(uint16_t)(CFG_MOTOR_KT_NM_A*1000.0f+0.5f));
  CHECK(U16(tx[0].data+4)==(uint16_t)(CFG_GEAR_RATIO*100.0f+0.5f));
  Mgmt(0x22,3); Ack(0x22,3);
  /** Iq 指令按 CFG_I_REF_SLEW_A_S 斜坡上升，再多走若干周期让 4.444 A 稳定。 */
  Drive(); for (unsigned i=0;i<60;++i) { Tick(); } Mgmt(0x23,0);
  CHECK(tx[0].id==YP_CAN_CURRENT+1U); CHECK(U16(tx[0].data+4)==4444U);
  Servo_SetVelocityGains(0.01f,0.02f);
  Mgmt(0x08,0); Ack(0x08,0); CHECK(pwm_on==0U); CHECK(Servo_GetMode()==SERVO_RUN);
  CHECK(U16(Newest()+8)==5U); CaliNvData_t saved;
  CHECK(CaliNv_Load(&saved)); CHECK(saved.user_gains_inner_loop==1U); CHECK(saved.user_gains_scale_milli==44444U);
  CHECK(saved.vel_kp_raw==10U && saved.vel_ki_raw==20U);
  Tick(); NEAR(Telemetry().t_ref,0,0.00001f); NEAR(Telemetry().vq,0,0.00001f);
  Drive(); Mgmt(0x03,0); Ack(0x03,0); CHECK(pwm_on==0U); NEAR(Telemetry().t_ref,0,0.00001f);
  Drive(); Mgmt(0x0a,0); Ack(0x0a,0); CHECK(Servo_GetInnerLoop()==0U); CHECK(pwm_on==0U);
  NEAR(Telemetry().t_ref,0,0.00001f); NEAR(Telemetry().kp,0,0.00001f);
  Mgmt(0x10,0); CHECK((tx[0].data[7]&0x80U)==0U);
  Mgmt(0x0a,1); Ack(0x0a,0); float kp,ki; Servo_GetVelocityGains(&kp,&ki); NEAR(kp,0,0.00001f); NEAR(ki,0,0.00001f);
  /* A queued real-time frame preceding Flash save must not re-arm output. */
  Begin(); const uint8_t motion[8]={0,0,0,0,0,0,0xff,0x0f};
  uint8_t save[8]={0x08,++seq,0,0,0,0,0,0};
  Queue(YP_CAN_MOTION+1U,motion); Queue(YP_CAN_MGMT+1U,save); Comm_Process(); Tick();
  CHECK(pwm_on==0U); NEAR(Telemetry().t_ref,0,0.00001f);
  /* Saving while faulted must never clear/re-enable the bridge. */
  sample_result=2; Servo_OnPwmIsr(); Mgmt(0x08,0); CHECK(Servo_GetMode()==SERVO_FAULT); CHECK(pwm_on==0U); Recover();
  CHECK(writes>=4U);
}
static void TestDeferredEnable(void)
{
  Boot(); Drive(); CHECK(pwm_on!=0U);
  for (unsigned path=0U; path<2U; ++path)
  {
    /* Emulate a nonneutral active CCR and a switch plus a new command in
       one foreground turn, before the next timer update. */
    if (path==0U) { Servo_SetCtrlMode(SERVO_CTRL_MOTION); }
    else { Mgmt(0x0a,1); Ack(0x0a,0); }
    CHECK(pwm_on==0U);
    Servo_SetMotion(0,0,0.1f); Servo_OnCtrlIsr(); CHECK(pwm_on==0U);
    Servo_OnPwmIsr(); CHECK(pwm_on==0U);
    NEAR(duty[0],0.5f,0.00001f); NEAR(duty[1],0.5f,0.00001f); NEAR(duty[2],0.5f,0.00001f);
    Servo_OnPwmIsr(); CHECK(pwm_on!=0U); NEAR(Telemetry().iq_ref,0,0.00001f);
    /** 开桥后自举尖峰可能超出 ADC 量程。屏蔽拍内贴轨不跳闸，占空比保持中性。 */
    sample_result=2U;
    sample_b=-64;
    for (unsigned i=0U; i<CFG_PWM_ENABLE_BLANK; ++i)
    {
      Servo_OnPwmIsr(); CHECK(Servo_GetFault()==0U); NEAR(Telemetry().iq_ref,0,0.00001f);
      NEAR(duty[0],0.5f,0.00001f); NEAR(duty[1],0.5f,0.00001f); NEAR(duty[2],0.5f,0.00001f);
    }
    sample_result=1U;
    sample_b=0;
    Servo_OnPwmIsr(); NEAR(Telemetry().iq_ref,0.05f,0.00001f);
  }
  (void)Servo_PauseForFlash(); Servo_ResumeAfterFlash(SERVO_RUN);
  Servo_SetMotion(0,0,0.1f); sample_result=2;
  Servo_OnPwmIsr(); CHECK(pwm_on==0U); CHECK(Servo_GetFault()==SERVO_FAULT_CURRENT_SENSE);
}
/** @brief 早期固件写下的 V3 记录（CRC 完整）不再读取，节点号也不沿用。 */
static void TestNvRejectsOldFormat(void)
{
  uint8_t record[40]={0x43,0x4f,0x46,0x59};
  Put16(record+4,3); Put16(record+6,14); Put16(record+8,1); Put16(record+10,1);
  record[16]=23; record[17]=1;
  uint32_t crc=Crc(record,36); memcpy(record+36,&crc,4);
  memset(flash,0xff,sizeof(flash)); memcpy(flash[0],record,40);
  CaliNvData_t data;
  CHECK(!CaliNv_LoadMetadata(&data)); CHECK(CaliNv_LoadNodeId()==0U);
  CHECK(CaliNv_SaveNodeId(23U)); CHECK(CaliNv_LoadNodeId()==23U); CHECK(Generation(0)==1U);
}
static void TestSampleWindows(void)
{
  const uint32_t clocks[]={112000000U,120000000U,170000000U};
  for (unsigned i=0;i<3;++i)
  {
    const uint32_t arr=clocks[i]/40000U-1U, blank=clocks[i]/500000U;
    const uint32_t sample=(i==2)?166U:148U;
    const uint32_t compare=CurrentSample_Compare(arr,0.45f,blank,sample);
    CHECK(compare>0U && compare<arr);
    for (unsigned a=0;a<3600;++a)
    {
      const float angle=(float)a*FOC_TWO_PI/3600.0f;
      const float va=0.45f*cosf(angle), vb=0.45f*cosf(angle-FOC_TWO_PI/3), vc=0.45f*cosf(angle+FOC_TWO_PI/3);
      const float hi=fmaxf(va,fmaxf(vb,vc)), lo=fminf(va,fminf(vb,vc));
      const uint32_t edge=(uint32_t)((0.5f+0.5f*(hi-lo))*(float)arr+0.5f);
      CHECK(compare>=edge+blank); CHECK(compare+sample<=2U*arr-edge);
    }
    CHECK(CurrentSample_Compare(arr,0.58f,blank,sample)==0U);
    CHECK(CurrentSample_Compare(arr,NAN,blank,sample)==0U);
    CHECK(CurrentSample_Compare(arr,0.45f,arr,sample)==0U);
  }
}
static void TestSyncGroup(void)
{
  Boot();
  for (unsigned i=0; i<=CFG_ENC_STABLE_SAMPLES; ++i) { Tick(); }
  Servo_SetVelocityGains(0.01f, 0.1f);
  Servo_SetPositionGains(30.0f, 0.0f, 0.0f);
  uint8_t prep[8]={0x41,3,1,2,40,0,0,0};
  uint8_t arm[8]={0x42,4,1,2,200,0,15,1};
  Begin(); Queue(YP_CAN_MGMT+1U,prep); Comm_Process();
  CHECK(tx_count==1 && tx[0].id==YP_CAN_SYNC_REPLY+1U && tx[0].data[2]==0);
  CHECK(MultiAxis_Busy() && pwm_on==0);
  prep[0]=0x43; prep[4]=0;
  Begin(); Queue(YP_CAN_MGMT+1U,prep); Queue(YP_CAN_MGMT+1U,arm); Comm_Process();
  CHECK(tx_count==2 && tx[1].data[2]==0);
  uint8_t clock[8]={1,0,0,2,0,0,0,0};
  /* ARM engages the position loop at the current shaft angle; the axis holds before START. */
  MultiAxis_OnSyncIrq(clock); Tick(); CHECK(pwm_on && Servo_GetCtrlMode()==SERVO_CTRL_POSITION);
  NEAR(Telemetry().p_set,0,0.001f);
  clock[2]=1; MultiAxis_OnSyncIrq(clock);
  Begin();
  for(unsigned i=0;i<15;++i) { Tick(); MultiAxis_Service(); }
  CHECK(tx_count==0 && pwm_on);
  Tick(); MultiAxis_Service();
  CHECK(tx_count==1 && tx[0].id==YP_CAN_SYNC_FB+1U && U16(tx[0].data)==513U);
  for(unsigned i=16;i<20;++i) { Tick(); }
  clock[0]=2;
  for(unsigned cycle=1;cycle<=400;++cycle) {
    Put16(clock+4,(uint16_t)cycle); MultiAxis_OnSyncIrq(clock);
    for(unsigned i=0;i<20;++i) { Tick(); }
    if(cycle==200) { NEAR(Telemetry().p_set,0.040f,0.001f); }
  }
  NEAR(Telemetry().p_set,0,0.001f);
  /* Replays do not refresh the 30 ms watchdog. */
  for(unsigned i=0;i<100;++i) { MultiAxis_OnSyncIrq(clock); Tick(); }
  CHECK(!MultiAxis_Busy() && pwm_on==0 && Servo_GetCtrlMode()==SERVO_CTRL_MOTION);
  clock[0]=1; Put16(clock+4,0); MultiAxis_OnSyncIrq(clock); Tick(); CHECK(pwm_on==0);
}

/* A blocked rotor must not accumulate a full positive integral while the
 * proportional command already saturates, then keep pushing after reversal. */
static void TestVelocityAntiWindup(void)
{
  Boot();
  Servo_SetCtrlMode(SERVO_CTRL_VELOCITY);
  Servo_SetVelocityGains(0.1f, 0.2f);
  Servo_SetVelocityCmd(10.0f);
  for (unsigned i = 0; i < 8000; ++i) { Servo_OnCtrlIsr(); }
  NEAR(Telemetry().t_ref, CFG_V_LIMIT, 0.00001f);
  Servo_SetVelocityCmd(-0.2f);
  Servo_OnCtrlIsr();
  CHECK(Telemetry().t_ref < 0.0f);

  Servo_SetVelocityCmd(-10.0f);
  for (unsigned i = 0; i < 8000; ++i) { Servo_OnCtrlIsr(); }
  NEAR(Telemetry().t_ref, -CFG_V_LIMIT, 0.00001f);
  Servo_SetVelocityCmd(0.2f);
  Servo_OnCtrlIsr();
  CHECK(Telemetry().t_ref > 0.0f);
}

static uint8_t current_zero_allowed;
void Adc_SetCurrentZeroTracking(uint8_t allowed) { current_zero_allowed = allowed; }

static void TestCurrentZeroAuthorization(void)
{
  Boot();
  for (unsigned i = 0; i < 1000; ++i) { Servo_OnPwmIsr(); }
  CHECK(current_zero_allowed);
  Drive();
  CHECK(!current_zero_allowed);
  Mgmt(0x02, 0); Ack(0x02, 0);
  for (unsigned i = 0; i < 100; ++i)
  {
    encoder_raw = (uint16_t)(encoder_raw + 2U);
    Servo_OnPwmIsr();
  }
  CHECK(!current_zero_allowed);
  for (unsigned i = 0; i < 1000; ++i) { Servo_OnPwmIsr(); }
  CHECK(current_zero_allowed);
}
int main(void)
{
  memset(flash,0xff,sizeof(flash));
  CaliNvData_t initial={0}; initial.pole_pairs=14; initial.encoder_dir=initial.closed_loop_dir=1; initial.node_id=1;
  CHECK(CaliNv_Save(&initial));
  TestCurrentFilter(); TestFaults(); TestDriveDiagnostic(); TestControlExt(); TestEarlyCurrent(); TestProtocolAndFlash();
  TestDeferredEnable(); TestNvRejectsOldFormat(); TestSampleWindows(); TestSyncGroup(); TestVelocityAntiWindup();
  TestCurrentZeroAuthorization();
  printf("PASS: %u current integration checks (faults, Flash gating, CAN, NV format, sample windows)\n",checks);
  return 0;
}
