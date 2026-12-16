#include "adc.h"
#include "board.h"
#include "cali.h"
#include "can.h"
#include "can_protocol.h"
#include "comm.h"
#include "commission.h"
#include "multi_axis.h"
#include "config.h"
#include "debug.h"
#include "encoder.h"
#include "node.h"
#include "pwm.h"
#include "servo.h"
#include "watchdog.h"

#if (CFG_FACTORY_TEST != 0U)
#include "factory.h"
#endif

/**
 * @brief 镜像的板卡标识，格式见协议规格 IMAGE_IDENT_MAGIC。烧录工具在镜像中查找它并比对所选板卡。
 */
__attribute__((section(".image_ident"), used))
static const uint32_t s_image_ident[3] = {YP_IMAGE_IDENT_MAGIC, BOARD_ID, ~(uint32_t)BOARD_ID};

int main(void)
{
#if (CFG_FACTORY_TEST != 0U)
  Board_Init();
  Dbg_Init();
  Factory_Run();
  for (;;)
  {
  }
#else
  uint8_t cali_ok;

  Board_Init();
  Dbg_Init();
  Encoder_Init();
  Servo_Init();
  Node_Init();
  Can_Init(Node_GetId());

  Dbg_Printf("YFOCV3 %s\r\n", BOARD_NAME);
  Pwm_StartTimer();
  Board_LedSet(1U);
  Commission_Init();
  cali_ok = Cali_Start();
  Comm_Init(cali_ok);
  if (cali_ok == 0U)
  {
    Dbg_Printf("cali failed\r\n");
  }
  else
  {
    Dbg_Printf("run\r\n");
  }

  /** 上电阶段的等待都有上限（编码器 ≤ CFG_ENC_STARTUP_MS），看门狗随主循环开始监督。 */
  Watchdog_Start();
  for (;;)
  {
    Watchdog_Service();
    Can_Service();
    Adc_Service();
    Servo_Service();
    Commission_Service();
    Comm_Process();
    MultiAxis_Service();
    if (!Commission_BlocksDrive() && !MultiAxis_Busy()) { Node_Service(Comm_IsCalibrated()); }
  }
#endif
}
