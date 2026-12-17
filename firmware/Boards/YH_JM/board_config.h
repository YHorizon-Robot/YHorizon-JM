#ifndef YH_JM_BOARD_CONFIG_H
#define YH_JM_BOARD_CONFIG_H

#include "hardware.h"

/**
 * @brief YH_JM：GD32F303，32 MHz 晶振，双编码器游标，WK4310 + 减速比 8。
 */
#define BOARD_NAME                  "YH_JM"
#define BOARD_HAS_ENCODER2          (1U)

#define CFG_POLE_PAIRS              (14U)
/** @brief 两轮辨识得到相电阻约 3.01 Ω，配置采用线间值。 */
#define CFG_MOTOR_R_LL_OHM          (6.02f)
#define CFG_MOTOR_L_LL_H            (900e-6f)
/* 线间电感 0.9 mH 时，425 Hz 默认 PI 在 R/L 偏差和两拍延迟下超调超过 30%。
 * 350 Hz 仅用于缺省 PI，已保存的整定增益仍由参数记录加载。 */
#ifndef CFG_CUR_BW_HZ
#define CFG_CUR_BW_HZ               (350.0f)
#endif
#ifndef CFG_I_LPF_HZ
#define CFG_I_LPF_HZ                (1500.0f)
#endif
/** @brief 转矩常数，Nm/A。对应电流环的相电流峰值 Iq，不是有效值。 */
#define CFG_MOTOR_KT_NM_A           (0.23f)
/** @brief I²t 模型的持续相电流峰值基准，独立于短时指令上限。 */
#define CFG_MOTOR_RATED_A           (1.7f)
#define CFG_MOTOR_RATED_RAD_S       (36.0f)
/** @brief 24 V × 0.45 / 3.01 Ω ≈ 3.59 A 仅为零速电压上限。保持原相过流保护。 */
#define CFG_I_MAX_A                 (3.2f)
#define CFG_I_TRIP_A                (3.6f)
/** @brief 绕组热容量尚未实测。时间常数同时影响加热、过载停机和冷却。 */
#define CFG_I2T_TAU_S               (120.0f)
#define CFG_I2T_FOLD                (1.05f)
/** @brief 校准、前馈和软停机保持原来的限制。 */
#define CFG_TUNE_PIPE_I_A           (2.4f)
#define CFG_TUNE_LOCK_I_A           (0.30f)
#define CFG_FRICTION_MAX_A          (0.30f)
#define CFG_PLANT_FF_MAX_A          (1.2f)
#define CFG_STOP_I_A                (0.60f)
/** @brief 原版 JM 在锁轴时有微小往复，校准判稳用 9 ms 位移差分。 */
#define CFG_TUNE_SETTLE_DIFF        (1U)
/** @brief 整定激励电压，mV。高阻电机按 24 V 母线实测取值。 */
#define CFG_TUNE_SWEEP_MV           (4320.0f)
#define CFG_TUNE_DIR_MV             (2200.0f)
#define CFG_TUNE_RES_MV             (4750.0f)
#define CFG_TUNE_MIN_SWEEP_MV       (500U)

#define CFG_VERNIER_TEETH1          (30U)
#define CFG_VERNIER_TEETH2          (31U)
#define CFG_GEAR_RATIO              (8.0f)

#endif /* YH_JM_BOARD_CONFIG_H */
