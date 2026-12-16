#include "cali_nv.h"
#include "config.h"
#include "nv_flash.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
static uint8_t page[2][48];
static uint8_t torn;

void NvFlash_ReadSlot(NvArea_t area, uint8_t slot, uint32_t offset, void *dst, uint32_t len)
{
  CHECK(area == NV_AREA_CALI && slot < 2U);
  CHECK(offset <= sizeof(page[0]) && len <= sizeof(page[0]) - offset);
  memcpy(dst, page[slot] + offset, len);
}
/** @brief torn 置位时模拟写到一半掉电：页已擦除，首个双字（最后写）还没落下。 */
uint8_t NvFlash_WriteSlot(NvArea_t area, uint8_t slot, const void *src, uint32_t len)
{
  CHECK(area == NV_AREA_CALI && slot < 2U && len == sizeof(page[0]));
  memset(page[slot], 0xFF, sizeof(page[slot]));
  memcpy(page[slot] + (torn ? 8U : 0U), (const uint8_t *)src + (torn ? 8U : 0U), len - (torn ? 8U : 0U));
  return torn ? 0U : 1U;
}

static uint32_t Generation(unsigned slot)
{
  uint32_t gen;
  memcpy(&gen, page[slot] + 4, sizeof(gen));
  return gen == 0xFFFFFFFFUL ? 0U : gen;
}
static unsigned NewestSlot(void) { return (int32_t)(Generation(1) - Generation(0)) > 0; }

/** @brief 按线上布局改写一槽的魔数、代号或版本，并重算 CRC。 */
static void Rewrite(unsigned slot, uint32_t magic, uint32_t generation, uint16_t version)
{
  uint8_t *const p = page[slot];
  uint32_t crc = 0xFFFFFFFFUL;
  memcpy(p, &magic, sizeof(magic));
  memcpy(p + 4, &generation, sizeof(generation));
  memcpy(p + 8, &version, sizeof(version));
  for (size_t i = 0; i < 44U; ++i)
  {
    crc ^= p[i];
    for (unsigned bit = 0; bit < 8U; ++bit)
      crc = (crc >> 1) ^ (0xEDB88320UL & (0U - (crc & 1U)));
  }
  crc = ~crc;
  memcpy(p + 44, &crc, sizeof(crc));
}

static void CheckNodeOnly(uint8_t node)
{
  CaliNvData_t loaded;
  CHECK(CaliNv_LoadNodeId() == node);
  CHECK(!CaliNv_Load(&loaded));
  CHECK(CaliNv_LoadMetadata(&loaded));
  CHECK(loaded.node_id == node && loaded.pole_pairs == 0U);
  CHECK(!loaded.user_gains_valid && !loaded.enc2_offset_valid);
  CHECK(loaded.mt_zero_rad == 0.0f && loaded.electrical_offset_rad == 0.0f);
}

int main(void)
{
  CaliNvData_t input = {
    .pole_pairs = 14U, .encoder_dir = -1, .closed_loop_dir = 1, .node_id = 23U,
    .electrical_offset_rad = 1.25f, .mt_zero_rad = -2.5f,
    .enc2_offset_valid = 1U, .enc2_offset_raw = -17
  };
  CaliNvData_t loaded;
  const uint32_t magic = 0x594D0000UL | CFG_MOTOR_MODEL;
  memset(page, 0xFF, sizeof(page));
  CHECK(!CaliNv_LoadMetadata(&loaded) && !CaliNv_LoadNodeId());
  CHECK(CaliNv_Save(&input));
  CHECK(Generation(0) == 1U && Generation(1) == 0U);
  CHECK(CaliNv_SaveUserGains(23U, 1U, 11U, 12U, 13U, 14U, 15U));
  CHECK(Generation(1) == 2U);
  CHECK(CaliNv_Load(&loaded) && loaded.user_gains_valid && loaded.pos_kd_raw == 15U);
  CHECK(loaded.user_gains_inner_loop == 1U && loaded.vel_kp_raw == 11U);
  CHECK(loaded.enc2_offset_valid && loaded.enc2_offset_raw == -17);
  CHECK(loaded.encoder_dir == -1 && loaded.electrical_offset_rad == 1.25f && loaded.mt_zero_rad == -2.5f);
  uint32_t saved_magic;
  memcpy(&saved_magic, page[NewestSlot()], sizeof(saved_magic));
  CHECK(saved_magic == magic);

  /* 换刷另一型号的固件：记录只认节点号。 */
  const unsigned latest = NewestSlot();
  Rewrite(latest, magic ^ 1U, Generation(latest), 5U);
  CheckNodeOnly(23U);
  CHECK(CaliNv_SaveNodeId(24U));
  CHECK(CaliNv_LoadNodeId() == 24U && !CaliNv_Load(&loaded));

  /* 版本号不符（含早期固件的 V1～V4）一律无效。 */
  CHECK(CaliNv_Save(&input));
  for (uint16_t version = 1U; version <= 6U; ++version)
  {
    if (version == 5U) { continue; }
    Rewrite(0U, magic, 100U, version);
    Rewrite(1U, magic, 101U, version);
    CHECK(!CaliNv_LoadMetadata(&loaded) && !CaliNv_LoadNodeId());
  }

  /* 较新的一槽损坏时退回较旧的一槽；下次写入覆盖损坏的那一槽。 */
  memset(page, 0xFF, sizeof(page));
  CHECK(CaliNv_Save(&input));
  CHECK(CaliNv_SaveNodeId(31U) && CaliNv_LoadNodeId() == 31U);
  const unsigned damaged = NewestSlot();
  page[damaged][16] ^= 1U;
  CHECK(CaliNv_LoadNodeId() == 23U && CaliNv_Load(&loaded) && loaded.mt_zero_rad == -2.5f);
  CHECK(CaliNv_SaveNodeId(32U) && NewestSlot() == damaged && CaliNv_LoadNodeId() == 32U);

  /* 代号在 CRC 之内：只改代号不重算 CRC，该槽作废。 */
  page[damaged][4] ^= 0x10U;
  CHECK(CaliNv_LoadNodeId() == 23U);
  CHECK(CaliNv_SaveNodeId(32U));

  /* 写到一半掉电：被写的那一槽没有魔数，上一次的记录照常加载。 */
  torn = 1U;
  CHECK(!CaliNv_SaveNodeId(40U));
  torn = 0U;
  CHECK(CaliNv_LoadNodeId() == 32U && CaliNv_Load(&loaded) && loaded.mt_zero_rad == -2.5f);

  /* 代号回绕后仍按先后比较。 */
  CHECK(CaliNv_SaveNodeId(41U));
  const unsigned newest = NewestSlot();
  Rewrite(newest, magic, 0U, 5U);
  Rewrite(newest ^ 1U, magic, 0xFFFFFFFFUL, 5U);
  CHECK(CaliNv_LoadNodeId() == 41U);

  page[0][16] ^= 1U;
  page[1][16] ^= 1U;
  CHECK(!CaliNv_LoadMetadata(&loaded) && !CaliNv_LoadNodeId());
  return 0;
}
