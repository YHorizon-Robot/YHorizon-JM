#ifndef NV_FLASH_H
#define NV_FLASH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 双槽存储区。每区两页，写入只擦写其中一槽，首个写入单元最后写：
 *        掉电时这一槽读不出有效魔数，另一槽保持原样。选哪一槽由记录自带的代数决定。
 */
typedef enum
{
  NV_AREA_CALI = 0,    /**< 节点号、编码器对齐、多圈零点和用户增益。 */
  NV_AREA_PROFILE = 1  /**< 调试参数记录 ProfileImage。 */
} NvArea_t;

/**
 * @brief  读一槽中从 offset 起的 len 字节。槽号无效时填 0xFF，与擦除态一致。
 */
void NvFlash_ReadSlot(NvArea_t area, uint8_t slot, uint32_t offset, void *dst, uint32_t len);

/**
 * @brief  关中断、擦除这一槽、写入 len 字节，再清掉期间挂起的控制中断。
 * @param len 字节数，须为 8 的倍数且不超过一页。
 * @return 1 成功，0 失败。
 */
uint8_t NvFlash_WriteSlot(NvArea_t area, uint8_t slot, const void *data, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* NV_FLASH_H */
