#ifndef YH_JM_BOARD_CONFIG_H
#define YH_JM_BOARD_CONFIG_H

#include "hardware.h"

/**
 * @brief YH_JM：GD32F303，32 MHz 晶振，双编码器游标，WK4310 + 减速比 8。
 */
#define BOARD_NAME                  "YH_JM"
#define BOARD_HAS_ENCODER2          (1U)

#define CFG_POLE_PAIRS              (14U)
#define CFG_MOTOR_R_LL_OHM          (10.32f)
#define CFG_MOTOR_L_LL_H            (4.76e-3f)
/* WK4310: 425 Hz with early PWM loading, 350 Hz on the valley-only path. */
#ifndef CFG_CUR_BW_HZ
#if CFG_CURRENT_EARLY_PWM
#define CFG_CUR_BW_HZ               (425.0f)
#else
#define CFG_CUR_BW_HZ               (350.0f)
#endif
#endif
#ifndef CFG_I_LPF_HZ
#define CFG_I_LPF_HZ                (1500.0f)
#endif
/** @brief 转矩常数，Nm/A。对应电流环的相电流峰值 Iq，不是有效值。 */
#define CFG_MOTOR_KT_NM_A           (0.23f)
/** @brief 相电阻 5.16 Ω，24 V 只能推出约 1 A。扣掉电阻压降后速度约 36 rad/s。 */
#define CFG_MOTOR_RATED_A           (1.2f)
#define CFG_MOTOR_RATED_RAD_S       (36.0f)
/** @brief 整定激励电压，mV。高阻电机按 24 V 母线实测取值。 */
#define CFG_TUNE_SWEEP_MV           (4320.0f)
#define CFG_TUNE_DIR_MV             (2200.0f)
#define CFG_TUNE_RES_MV             (4750.0f)
#define CFG_TUNE_MIN_SWEEP_MV       (500U)

#define CFG_VERNIER_TEETH1          (30U)
#define CFG_VERNIER_TEETH2          (31U)
#define CFG_GEAR_RATIO              (8.0f)

#endif /* YH_JM_BOARD_CONFIG_H */
