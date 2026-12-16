#include "cali_nv.h"

#include <stddef.h>
#include <string.h>

#include "bytes.h"
#include "config.h"
#include "nv_flash.h"

/** @brief "YM" 加 16 位电机型号。型号不同的记录只取节点号，其余字段属于另一台电机。 */
#define CALI_NV_MODEL_PREFIX (0x594D0000UL)
#define CALI_NV_MAGIC        (CALI_NV_MODEL_PREFIX | CFG_MOTOR_MODEL)
_Static_assert(CFG_MOTOR_MODEL <= 0xFFFFU, "Motor model ID must fit the NV record");
#define CALI_NV_VERSION (5U)
#define CALI_NV_FLAG_GAINS       (1U)
/** @brief 记录带有游标第二编码器零偏。 */
#define CALI_NV_FLAG_ENC2_OFFSET (2U)

/**
 * @brief 标定槽记录，两槽各存一份。CRC 覆盖 crc32 之前的全部字节，代号也在其中。
 */
typedef struct
{
  uint32_t magic;
  uint32_t generation;
  uint16_t version;
  uint8_t  flags;
  uint8_t  node_id;
  uint8_t  pole_pairs;
  int8_t   encoder_dir;
  int8_t   closed_loop_dir;
  int8_t   enc2_offset_raw;
  float    electrical_offset_rad;
  float    mt_zero_rad;
  uint16_t user_gains_scale_milli;
  uint16_t vel_kp_raw;
  uint16_t vel_ki_raw;
  uint16_t pos_kp_raw;
  uint16_t pos_ki_raw;
  uint16_t pos_kd_raw;
  uint8_t  user_gains_inner_loop;
  /** @brief 补齐到 8 字节的 Flash 编程单位，写 0。 */
  uint8_t  pad[7];
  uint32_t crc32;
} CaliNvRecord_t;

_Static_assert(sizeof(CaliNvRecord_t) == 48U, "CaliNvRecord_t must be 48 bytes");
_Static_assert(sizeof(CaliNvRecord_t) % 8U == 0U, "record must fill whole flash double words");

static uint32_t CaliNv_RecordCrc(const CaliNvRecord_t *rec)
{
  return Crc32(rec, (uint32_t)offsetof(CaliNvRecord_t, crc32));
}

static uint8_t CaliNv_HeaderOk(const CaliNvRecord_t *rec)
{
  return ((rec->magic & 0xFFFF0000UL) == CALI_NV_MODEL_PREFIX) &&
         (rec->version == CALI_NV_VERSION) &&
         (rec->crc32 == CaliNv_RecordCrc(rec));
}

static uint8_t CaliNv_NodeIdOk(uint32_t id)
{
  const uint8_t nid = (uint8_t)(id & 0xFFU);
  return ((nid >= CFG_NODE_ID_MIN) && (nid <= CFG_NODE_ID_MAX)) ? 1U : 0U;
}

static void CaliNv_Unpack(const CaliNvRecord_t *rec, CaliNvData_t *out)
{
  memset(out, 0, sizeof(*out));
  out->node_id = CaliNv_NodeIdOk(rec->node_id) ? rec->node_id : 0U;
  if (rec->magic != CALI_NV_MAGIC)
  {
    return;
  }
  out->pole_pairs = rec->pole_pairs;
  out->encoder_dir = rec->encoder_dir;
  out->closed_loop_dir = rec->closed_loop_dir;
  out->electrical_offset_rad = rec->electrical_offset_rad;
  out->mt_zero_rad = rec->mt_zero_rad;
  out->user_gains_inner_loop = rec->user_gains_inner_loop;
  out->user_gains_scale_milli = rec->user_gains_scale_milli;
  if ((rec->flags & CALI_NV_FLAG_GAINS) != 0U)
  {
    out->user_gains_valid = 1U;
    out->vel_kp_raw = rec->vel_kp_raw;
    out->vel_ki_raw = rec->vel_ki_raw;
    out->pos_kp_raw = rec->pos_kp_raw;
    out->pos_ki_raw = rec->pos_ki_raw;
    out->pos_kd_raw = rec->pos_kd_raw;
  }
  if ((rec->flags & CALI_NV_FLAG_ENC2_OFFSET) != 0U)
  {
    out->enc2_offset_valid = 1U;
    out->enc2_offset_raw = rec->enc2_offset_raw;
  }
}

static void CaliNv_Pack(CaliNvRecord_t *rec, const CaliNvData_t *in, uint32_t generation)
{
  memset(rec, 0, sizeof(*rec));
  rec->magic = CALI_NV_MAGIC;
  rec->generation = generation;
  rec->version = CALI_NV_VERSION;
  rec->node_id = CaliNv_NodeIdOk(in->node_id) ? in->node_id : 0U;
  rec->pole_pairs = in->pole_pairs;
  rec->encoder_dir = (int8_t)((in->encoder_dir < 0) ? -1 : 1);
  rec->closed_loop_dir = (int8_t)((in->closed_loop_dir < 0) ? -1 : 1);
  rec->electrical_offset_rad = in->electrical_offset_rad;
  rec->mt_zero_rad = in->mt_zero_rad;
  rec->user_gains_inner_loop = in->user_gains_inner_loop;
  rec->user_gains_scale_milli = in->user_gains_scale_milli;
  if (in->user_gains_valid != 0U)
  {
    rec->flags |= CALI_NV_FLAG_GAINS;
    rec->vel_kp_raw = in->vel_kp_raw;
    rec->vel_ki_raw = in->vel_ki_raw;
    rec->pos_kp_raw = in->pos_kp_raw;
    rec->pos_ki_raw = in->pos_ki_raw;
    rec->pos_kd_raw = in->pos_kd_raw;
  }
  if (in->enc2_offset_valid != 0U)
  {
    rec->flags |= CALI_NV_FLAG_ENC2_OFFSET;
    rec->enc2_offset_raw = in->enc2_offset_raw;
  }
  rec->crc32 = CaliNv_RecordCrc(rec);
}

/**
 * @brief 两槽中代号较新的有效记录。
 * @param[out] slot 记录所在槽；没有有效记录时为 1，首次写入落在槽 0。
 */
static uint8_t CaliNv_ReadNewest(CaliNvData_t *out, uint8_t *slot, uint32_t *generation)
{
  uint8_t found = 0U;
  *slot = 1U;
  *generation = 0U;
  for (uint8_t i = 0U; i < 2U; i++)
  {
    CaliNvRecord_t rec;
    NvFlash_ReadSlot(NV_AREA_CALI, i, 0U, &rec, sizeof(rec));
    if (CaliNv_HeaderOk(&rec) == 0U) { continue; }
    if ((found == 0U) || ((int32_t)(rec.generation - *generation) > 0))
    {
      CaliNv_Unpack(&rec, out);
      *slot = i;
      *generation = rec.generation;
      found = 1U;
    }
  }
  return found;
}

static uint8_t CaliNv_ReadData(CaliNvData_t *out)
{
  uint8_t slot;
  uint32_t generation;
  return (out != 0) ? CaliNv_ReadNewest(out, &slot, &generation) : 0U;
}

/**
 * @brief 写到较旧的一槽，代号加一。写入中途掉电时，较新的那一槽仍然有效。
 */
static uint8_t CaliNv_WriteData(const CaliNvData_t *in)
{
  CaliNvRecord_t rec;
  CaliNvData_t current;
  uint8_t slot;
  uint32_t generation;

  (void)CaliNv_ReadNewest(&current, &slot, &generation);
  CaliNv_Pack(&rec, in, generation + 1U);
  return NvFlash_WriteSlot(NV_AREA_CALI, (uint8_t)(slot ^ 1U), &rec, sizeof(rec));
}

static uint8_t CaliNv_DataValid(const CaliNvData_t *data)
{
  if ((data->pole_pairs < CFG_CALI_PP_MIN) || (data->pole_pairs > CFG_CALI_PP_MAX))
  {
    return 0U;
  }
  if ((data->encoder_dir != 1) && (data->encoder_dir != -1))
  {
    return 0U;
  }
  if ((data->closed_loop_dir != 1) && (data->closed_loop_dir != -1))
  {
    return 0U;
  }
  return 1U;
}

uint8_t CaliNv_Load(CaliNvData_t *out)
{
  if ((out == 0) || (CaliNv_ReadData(out) == 0U))
  {
    return 0U;
  }
  return CaliNv_DataValid(out);
}

uint8_t CaliNv_LoadNodeId(void)
{
  CaliNvData_t data;

  if (CaliNv_ReadData(&data) == 0U)
  {
    return 0U;
  }
  return data.node_id;
}

uint8_t CaliNv_LoadMetadata(CaliNvData_t *out)
{
  return (out != 0) ? CaliNv_ReadData(out) : 0U;
}

uint8_t CaliNv_Save(const CaliNvData_t *in)
{
  CaliNvData_t rec;
  uint8_t ok;

  if (in == 0)
  {
    return 0U;
  }
  if ((in->pole_pairs < CFG_CALI_PP_MIN) || (in->pole_pairs > CFG_CALI_PP_MAX))
  {
    return 0U;
  }

  if (CaliNv_ReadData(&rec) == 0U)
  {
    memset(&rec, 0, sizeof(rec));
  }
  rec.pole_pairs = in->pole_pairs;
  rec.encoder_dir = (in->encoder_dir < 0) ? -1 : 1;
  rec.closed_loop_dir = (in->closed_loop_dir < 0) ? -1 : 1;
  rec.electrical_offset_rad = in->electrical_offset_rad;
  rec.mt_zero_rad = in->mt_zero_rad;
  rec.node_id = CaliNv_NodeIdOk(in->node_id) ? in->node_id : rec.node_id;
  rec.enc2_offset_valid = (in->enc2_offset_valid != 0U) ? 1U : 0U;
  rec.enc2_offset_raw = (in->enc2_offset_valid != 0U) ? in->enc2_offset_raw : 0;
  /** 调用方清掉 user_gains_valid 表示已存增益不再适用（如编码器换向）；置位不会凭空生成增益。 */
  rec.user_gains_valid = (uint8_t)((rec.user_gains_valid != 0U) && (in->user_gains_valid != 0U));

  ok = CaliNv_WriteData(&rec);
  if (ok != 0U)
  {
    CaliNvData_t check;
    if ((CaliNv_Load(&check) == 0U) ||
        (check.pole_pairs != rec.pole_pairs) ||
        (check.encoder_dir != rec.encoder_dir) ||
        (check.closed_loop_dir != rec.closed_loop_dir) ||
        (check.enc2_offset_valid != rec.enc2_offset_valid) ||
        (check.enc2_offset_raw != rec.enc2_offset_raw))
    {
      ok = 0U;
    }
  }
  return ok;
}

uint8_t CaliNv_SaveNodeId(uint8_t node_id)
{
  CaliNvData_t rec;

  if (CaliNv_NodeIdOk(node_id) == 0U)
  {
    return 0U;
  }

  if (CaliNv_ReadData(&rec) == 0U)
  {
    memset(&rec, 0, sizeof(rec));
  }
  rec.node_id = node_id;
  if (CaliNv_WriteData(&rec) == 0U)
  {
    return 0U;
  }
  return (CaliNv_LoadNodeId() == node_id) ? 1U : 0U;
}

uint8_t CaliNv_SaveUserGains(uint8_t node_id,
                             uint8_t inner_loop,
                             uint16_t vel_kp_raw,
                             uint16_t vel_ki_raw,
                             uint16_t pos_kp_raw,
                             uint16_t pos_ki_raw,
                             uint16_t pos_kd_raw)
{
  CaliNvData_t rec;

  if (inner_loop > YP_INNER_LOOP_CURRENT) { return 0U; }
  if (CaliNv_ReadData(&rec) == 0U)
  {
    memset(&rec, 0, sizeof(rec));
    rec.node_id = CaliNv_NodeIdOk(node_id) ? node_id : 0U;
  }
  rec.user_gains_valid = 1U;
  rec.user_gains_inner_loop = inner_loop;
  rec.user_gains_scale_milli = (inner_loop == YP_INNER_LOOP_CURRENT)
      ? (uint16_t)((CFG_I_LIMIT_A / CFG_V_LIMIT) * 1000.0f + 0.5f) : 1000U;
  rec.vel_kp_raw = vel_kp_raw;
  rec.vel_ki_raw = vel_ki_raw;
  rec.pos_kp_raw = pos_kp_raw;
  rec.pos_ki_raw = pos_ki_raw;
  rec.pos_kd_raw = pos_kd_raw;
  if (CaliNv_WriteData(&rec) == 0U)
  {
    return 0U;
  }
  if (CaliNv_ReadData(&rec) == 0U)
  {
    return 0U;
  }
  return ((rec.user_gains_valid != 0U) &&
          (rec.user_gains_inner_loop == inner_loop) &&
          (rec.vel_kp_raw == vel_kp_raw) &&
          (rec.vel_ki_raw == vel_ki_raw) &&
          (rec.pos_kp_raw == pos_kp_raw) &&
          (rec.pos_ki_raw == pos_ki_raw) &&
          (rec.pos_kd_raw == pos_kd_raw)) ? 1U : 0U;
}

uint8_t CaliNv_SaveMtZero(float mt_zero_rad, uint8_t node_if_missing)
{
  CaliNvData_t rec;

  if (CaliNv_ReadData(&rec) == 0U)
  {
    if (!CaliNv_NodeIdOk(node_if_missing)) { return 0U; }
    memset(&rec, 0, sizeof(rec));
    rec.node_id = node_if_missing;
  }
  rec.mt_zero_rad = mt_zero_rad;
  if (CaliNv_WriteData(&rec) == 0U)
  {
    return 0U;
  }
  if (CaliNv_ReadData(&rec) == 0U)
  {
    return 0U;
  }
  return (rec.mt_zero_rad == mt_zero_rad) ? 1U : 0U;
}
