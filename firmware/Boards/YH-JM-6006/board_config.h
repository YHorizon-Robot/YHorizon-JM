#ifndef YH_JM_6006_BOARD_CONFIG_H
#define YH_JM_6006_BOARD_CONFIG_H

#include "../YH_JM/hardware.h"

#define BOARD_NAME                  "YH-JM-6006"
#define CFG_MOTOR_MODEL             (6006U)
#define CFG_COMMISSION_MOTOR_EXCITATION (1U)
#define BOARD_HAS_ENCODER2          (0U)

#define CFG_POLE_PAIRS              (14U)
/* The controller expects line-to-line values. The supplied R/L are per phase. */
#define CFG_MOTOR_R_LL_OHM          (0.33f)
#define CFG_MOTOR_L_LL_H            (305.0e-6f)
#define CFG_MOTOR_KT_NM_A           (0.61f) /* Kt has not been measured. */
#define CFG_GEAR_RATIO              (6.0f)
/** @brief 24 V 下相电阻允许约 12 A；反电势速度约 27 rad/s，取 30。 */
#define CFG_MOTOR_RATED_A           (12.0f)
#define CFG_MOTOR_RATED_RAD_S       (30.0f)
/** @brief 低速试验起步曾达到 0.705 A。只给联合辨识留出起步余量，沿用原爬升率。 */
#define CFG_TUNE_DYN_I_A            (0.90f)

#endif /* YH_JM_6006_BOARD_CONFIG_H */
