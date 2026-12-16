#ifndef YH_JM2_BOARD_CONFIG_H
#define YH_JM2_BOARD_CONFIG_H

/**
 * @brief YH_JM2：GD32F303，8 MHz 晶振，KTH7812。
 *        极对数 14，线电阻 1.30 Ω（相电阻 0.65 Ω），线电感 4 mH，总减速比 240/7。
 *        游标齿数与 YH_JM 相同，30/31。
 */
#define BOARD_NAME                  "YH_JM2"
#define BOARD_ID                    YP_BOARD_YH_JM2
#define BOARD_HAS_ENCODER2          (1U)
#define BOARD_HAS_CURRENT_SENSE     (1U)
#define BOARD_CURRENT_CONTROL_SUPPORTED (1U)
#define CFG_CURRENT_SENSE_SIGN      (-1.0f)
#define BOARD_DEADTIME_NS           (100U)
#define BOARD_NV_PAGE_ADDR          (0x0803F800UL)

#define CFG_HXTAL_HZ                (8000000UL)
#define CFG_SYSCLK_HZ               (120000000UL)
#define BOARD_APB1_HZ               (CFG_SYSCLK_HZ / 2UL)
#define BOARD_APB2_HZ               (CFG_SYSCLK_HZ)

#define CFG_ENCODER_TYPE            CFG_ENCODER_KTH7812

#define CFG_POLE_PAIRS              (14U)
#define CFG_MOTOR_R_LL_OHM          (1.30f)
#define CFG_MOTOR_L_LL_H            (4.0e-3f)
/** @brief 转矩常数，Nm/A。对应电流环的相电流峰值 Iq，不是有效值。 */
#define CFG_MOTOR_KT_NM_A           (0.14f)
/** @brief 额定相电流和电机轴额定速度。 */
#define CFG_MOTOR_RATED_A           (2.5f)
#define CFG_MOTOR_RATED_RAD_S       (25.0f)
/** @brief KTH7812 静止时 500 Hz 速度反馈偶发超过 0.8 rad/s。只对校准静止判定做差分。 */
#define CFG_TUNE_SETTLE_DIFF        (1U)
/** @brief 测阻用同极性 0.65 / 1.30 V，增大两档电流差。对齐及测阻时另查额定电流。 */
#define CFG_TUNE_RS_A               (2.0f)
#define CFG_TUNE_RS_LIMIT_A         CFG_MOTOR_RATED_A
/** @brief 方波末段电流变化接近 ADC 量化步长，改用正负半周配对积分。 */
#define CFG_TUNE_L_INTEGRAL         (1U)
/** @brief 在额定速度 25 rad/s 前切到滑行，给位置差分滞后留余量。 */
#define CFG_TUNE_DYN_SPEED_RAD_S    (23.0f)
/** @brief 切换速度较低，滑行时间较短，增加一次往返以补足采样窗口。 */
#define CFG_TUNE_DYN_ROUNDS         (4U)
/** @brief 整定激励电压，mV。按 24 V 母线实测取值。 */
#define CFG_TUNE_SWEEP_MV           (2900.0f)
#define CFG_TUNE_DIR_MV             (1500.0f)
#define CFG_TUNE_RES_MV             (2500.0f)
#define CFG_TUNE_MIN_SWEEP_MV       (500U)
#define CFG_VBUS_NOMINAL_V          (24.0f)
#define CFG_VBUS_SCALE              (31.303f)

#define CFG_VERNIER_TEETH1          (30U)
#define CFG_VERNIER_TEETH2          (31U)
/** @brief 电机轴到最终输出轴的总减速比。30/31 齿游标仅用于定圈。 */
#define CFG_GEAR_RATIO              (240.0f / 7.0f)

#endif /* YH_JM2_BOARD_CONFIG_H */
