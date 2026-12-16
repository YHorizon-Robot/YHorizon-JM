#ifndef YH_JM_6012_BOARD_CONFIG_H
#define YH_JM_6012_BOARD_CONFIG_H

#include "../YH_JM/hardware.h"

#define BOARD_NAME                  "YH-JM-6012"
#define CFG_MOTOR_MODEL             (6012U)
#define CFG_COMMISSION_MOTOR_EXCITATION (1U)
#define BOARD_HAS_ENCODER2          (0U) /* Use only the motor-side encoder. */

#define CFG_POLE_PAIRS              (14U)
/* The controller expects line-to-line values. The supplied R/L are per phase. */
#define CFG_MOTOR_R_LL_OHM          (0.58f)
#define CFG_MOTOR_L_LL_H            (339.0e-6f)
/** @brief 一键辨识实测磁链 4.98 mWb，Kt = 1.5 × 极对数 × 磁链 ≈ 0.105 Nm/A（相电流峰值）。 */
#define CFG_MOTOR_KT_NM_A           (0.105f)
/** @brief 24 V 下相电阻允许约 12 A；转速上限取 18 rad/s，作为辨识超速保护的保守基准。 */
#define CFG_MOTOR_RATED_A           (12.0f)
#define CFG_MOTOR_RATED_RAD_S       (18.0f)
/** @brief 带减速器起转约需 0.5～0.8 A，联合辨识需在单段 600 ms 内留出加速采样时间。 */
#define CFG_TUNE_DYN_I_A            (1.50f)
#define CFG_TUNE_DYN_RAMP_A_PER_MS  (0.006f)
/* Physical gear geometry is retained for reference; vernier decoding is disabled. */
#define CFG_VERNIER_TEETH1          (32U)
#define CFG_VERNIER_TEETH2          (31U)
#define CFG_GEAR_RATIO              (7.75f)

#endif /* YH_JM_6012_BOARD_CONFIG_H */
