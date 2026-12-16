#ifndef YFOC_BYTES_H
#define YFOC_BYTES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file bytes.h
 * @brief CAN 帧与 Flash 记录共用的小端读写和 CRC32。
 */

static inline uint16_t Le_Get16(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t Le_Get32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void Le_Put16(uint8_t *p, uint16_t value)
{
  p[0] = (uint8_t)value;
  p[1] = (uint8_t)(value >> 8);
}

static inline void Le_Put32(uint8_t *p, uint32_t value)
{
  Le_Put16(p, (uint16_t)value);
  Le_Put16(p + 2, (uint16_t)(value >> 16));
}

/**
 * @brief 标准 CRC-32（反射多项式 0xEDB88320，初值与结果取反）。按位计算，只在主循环里调用。
 */
static inline uint32_t Crc32(const void *data, uint32_t len)
{
  const uint8_t *p = (const uint8_t *)data;
  uint32_t crc = 0xFFFFFFFFUL;
  uint32_t i;
  uint32_t j;

  for (i = 0U; i < len; i++)
  {
    crc ^= (uint32_t)p[i];
    for (j = 0U; j < 8U; j++)
    {
      crc = (crc >> 1) ^ (0xEDB88320UL & (0U - (crc & 1UL)));
    }
  }
  return ~crc;
}

#ifdef __cplusplus
}
#endif

#endif /* YFOC_BYTES_H */
