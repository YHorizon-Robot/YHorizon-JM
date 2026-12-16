#ifndef YH_JM_4310_BOARD_CONFIG_H
#define YH_JM_4310_BOARD_CONFIG_H

#include "../YH_JM/hardware.h"

#define BOARD_NAME                  "YH-JM-4310"
#define CFG_MOTOR_MODEL             (4310U)
#define CFG_COMMISSION_MOTOR_EXCITATION (1U)
#define BOARD_HAS_ENCODER2          (0U)

#define CFG_POLE_PAIRS              (14U)
#define CFG_MOTOR_R_LL_OHM          (1.9f)
#define CFG_MOTOR_L_LL_H            (668.0e-6f)
#define CFG_MOTOR_KT_NM_A           (0.78f) /* Kt has not been measured. */
#define CFG_GEAR_RATIO              (10.0f)
/** @brief 24 V 下相电阻约能到 5.7 A；反电势速度约 21 rad/s，取 24。 */
#define CFG_MOTOR_RATED_A           (6.0f)
#define CFG_MOTOR_RATED_RAD_S       (24.0f)

#endif /* YH_JM_4310_BOARD_CONFIG_H */
