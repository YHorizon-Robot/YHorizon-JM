#ifndef PROFILE_IMAGE_H
#define PROFILE_IMAGE_H

#include <stdint.h>

#include "can_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file profile_image.h
 * @brief 试验参数记录。字序号、标志位和魔数由 protocol/yfoc_protocol.toml 生成（PROFILE_*）。
 *
 * 主区 0..143：16 字头加 128 字齿槽表。扩展区从 PROFILE_W_EXT_MAGIC 起：
 * 标记后是 12 个小端 IEEE754 单精度，再是 32 点偏心（毫弧度，两个点合一个字）。
 *
 * 对齐（PROFILE_HAS_ENC、PROFILE_HAS_AUX、PROFILE_W_ENC、PROFILE_W_OFFSET）只存于标定记录
 * cali_nv；RAM 里的记录和主机看到的暂存区由标定记录补齐，写 Flash 时清掉。
 */

/** @brief 只属于对齐、不随参数页保存的标志。 */
#define PROFILE_ALIGNMENT_FLAGS (PROFILE_HAS_ENC | PROFILE_HAS_AUX)

/**
 * @brief 一页参数，双槽各存一份，上电选用代数更新的一槽。
 *
 * 电流采样零偏由设备在保存时写入，不进入上位机提交的 CRC。
 */
typedef struct
{
  uint32_t magic;
  uint32_t generation;
  uint32_t motor_model;
  uint32_t words[PROFILE_WORDS];
  float i_offset_a;
  float i_offset_b;
  uint32_t crc;
  /**
   * @brief 补齐到 8 字节的 Flash 编程单位，固定写 0。
   *        G4 按双字编程，长度不是 8 的倍数时整页写入会被拒绝。
   */
  uint32_t pad;
} ProfileImage;

/**
 * @brief 参数字里的单精度值。
 */
float Profile_Float(uint32_t word);

/**
 * @brief 单精度值的参数字编码。
 */
uint32_t Profile_Word(float value);

/**
 * @brief 参数记录的唯一校验：标志组合、每个量的边界和扩展区。
 *
 * 辨识结束、试验开始、提交和上电加载都用这一个函数。
 * @param w  PROFILE_WORDS 个字，含由标定记录补齐的对齐。
 * @return 1 表示有效。
 */
uint8_t Profile_Validate(const uint32_t *w);

/**
 * @brief 已持久化的参数页不带对齐字段。
 */
uint8_t Profile_PersistedOk(const uint32_t *w);

#ifdef __cplusplus
}
#endif

#endif /* PROFILE_IMAGE_H */
