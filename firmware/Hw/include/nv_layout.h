#ifndef NV_LAYOUT_H
#define NV_LAYOUT_H

#include <stdint.h>

#include "config.h"
#include "nv_flash.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 参数页长度。F303 与 G431 都是 2 KB 一页。 */
#define NV_PAGE_BYTES (2048U)

/** @brief 末尾四页都归参数区，链接脚本的代码区停在这之前。 */
#define NV_PAGE_COUNT (4U)

/**
 * @brief 槽的起始地址。末页往前依次为：标定槽 0、参数槽 1、参数槽 0、标定槽 1。
 */
static inline uint32_t NvLayout_SlotAddr(NvArea_t area, uint8_t slot)
{
  static const uint8_t below_last[2][2] = { { 0U, 3U }, { 2U, 1U } };
  return BOARD_NV_PAGE_ADDR - (uint32_t)below_last[area][slot] * NV_PAGE_BYTES;
}

#ifdef __cplusplus
}
#endif

#endif /* NV_LAYOUT_H */
