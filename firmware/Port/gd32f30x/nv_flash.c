#include "nv_flash.h"

#include "board.h"
#include "config.h"
#include "gd32f30x.h"
#include "nv_layout.h"

#include <string.h>

void NvFlash_ReadSlot(NvArea_t area, uint8_t slot, uint32_t offset, void *dst, uint32_t len)
{
  const uint8_t *src;
  uint8_t *out = (uint8_t *)dst;
  uint32_t i;

  if ((dst == 0) || (len == 0U))
  {
    return;
  }
  if ((area > NV_AREA_PROFILE) || (slot > 1U) || (offset > NV_PAGE_BYTES) ||
      (len > NV_PAGE_BYTES - offset))
  {
    memset(dst, 0xFF, len);
    return;
  }
  src = (const uint8_t *)(NvLayout_SlotAddr(area, slot) + offset);

  __DSB();
  for (i = 0U; i < len; i++)
  {
    out[i] = src[i];
  }
  __DSB();
}

/**
 * @brief  擦写期间屏蔽中断。恢复前清掉 PWM、运控和 CAN 的挂起请求，
 *         避免擦写期间积压的中断在开中断后连着进。
 */
static uint32_t NvFlash_IrqQuiesce(void)
{
  const uint32_t primask = __get_PRIMASK();

  __disable_irq();
  __DSB();
  __ISB();
  return primask;
}

static void NvFlash_IrqResume(uint32_t primask)
{
  timer_interrupt_flag_clear(TIMER0, TIMER_INT_FLAG_UP);
  timer_interrupt_flag_clear(TIMER5, TIMER_INT_FLAG_UP);
  NVIC_ClearPendingIRQ(TIMER0_UP_IRQn);
  NVIC_ClearPendingIRQ(TIMER5_IRQn);
  NVIC_ClearPendingIRQ(USBD_LP_CAN0_RX0_IRQn);
  NVIC_ClearPendingIRQ(CAN0_EWMC_IRQn);
  SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
  __DSB();
  __ISB();
  __set_PRIMASK(primask);
}

static uint8_t NvFlash_WriteAt(uint32_t addr, const void *data, uint32_t len)
{
  uint32_t i;
  uint8_t ok = 0U;
  uint32_t primask;
  const uint32_t nwords = len / 4U;

  if ((data == 0) || (len == 0U) || ((len & 3U) != 0U) || (len > NV_PAGE_BYTES))
  {
    return 0U;
  }

  primask = NvFlash_IrqQuiesce();
  /** 擦写期间中断全部屏蔽、心跳停止；擦除和编程各自有上限，前后直接喂狗。 */
  Board_WatchdogFeed();
  fmc_unlock();
  if (FMC_READY == fmc_page_erase(addr))
  {
    Board_WatchdogFeed();
    ok = 1U;
    for (i = 0U; i < nwords; i++)
    {
      uint32_t word;
      /** 首字是魔数，最后写；中途掉电的槽因此读不出有效记录。 */
      const uint32_t index = (i + 1U == nwords) ? 0U : (i + 1U);
      memcpy(&word, (const uint8_t *)data + index * 4U, sizeof(word));
      if (FMC_READY != fmc_word_program(addr + (index * 4UL), word))
      {
        ok = 0U;
        break;
      }
    }
  }
  fmc_lock();
  __DSB();
  Board_WatchdogFeed();
  NvFlash_IrqResume(primask);
  return ok;
}

uint8_t NvFlash_WriteSlot(NvArea_t area, uint8_t slot, const void *data, uint32_t len)
{
  if ((area > NV_AREA_PROFILE) || (slot > 1U)) { return 0U; }
  return NvFlash_WriteAt(NvLayout_SlotAddr(area, slot), data, len);
}
