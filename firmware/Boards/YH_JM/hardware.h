#ifndef YH_JM_HARDWARE_H
#define YH_JM_HARDWARE_H

#define BOARD_ID                    YP_BOARD_YH_JM
#define BOARD_HAS_CURRENT_SENSE     (1U)
#define BOARD_CURRENT_CONTROL_SUPPORTED (1U)
/* INA2181: positive motor phase current flows ground -> low-side shunt. */
#define CFG_CURRENT_SENSE_SIGN      (-1.0f)
#define BOARD_DEADTIME_NS           (100U)
#define BOARD_NV_PAGE_ADDR          (0x0803F800UL)

#define CFG_HXTAL_HZ                (32000000UL)
#define CFG_SYSCLK_HZ               (112000000UL)
#define BOARD_APB1_HZ               (CFG_SYSCLK_HZ / 2UL)
#define BOARD_APB2_HZ               (CFG_SYSCLK_HZ)
#define CFG_VBUS_NOMINAL_V          (24.0f)
#define CFG_VBUS_SCALE              (31.303f)

#define CFG_ENCODER_TYPE            CFG_ENCODER_MT6701
#ifndef CFG_CURRENT_EARLY_PWM
#define CFG_CURRENT_EARLY_PWM       (1U)
#endif

#endif /* YH_JM_HARDWARE_H */
