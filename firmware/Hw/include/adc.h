#ifndef ADC_H
#define ADC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Regular group samples Vbus in software. The injected group samples
 *         both phase currents in the low-side conduction window at the PWM peak.
 */
void Adc_Init(void);
void Adc_Service(void);
/** Force a new regular conversion in main context, e.g. after Flash writes. */
void Adc_RefreshVbus(void);
/** @return 最近一次母线电压。转换失败或超过 5 个采样周期没更新时返回 0。 */
float Adc_GetVbusVolts(void);
uint16_t Adc_GetVbusRaw(void);

/**
 * @brief  上电探测到 PA3 上焊了 NTC 时返回 1。没焊、上拉到满量程或悬空都返回 0。
 */
uint8_t Adc_TempSensorPresent(void);

/**
 * @brief  最近一次 NTC 读数，约 100 ms 更新一次。
 * @param[out] raw_out  ADC 原始值。
 * @return 1 表示 NTC 在位且最近 500 ms 内有新读数；读数是否在范围内由调用方判断。
 */
uint8_t Adc_GetTempRaw(uint16_t *raw_out);

/**
 * @brief 当前相电流零点，单位 ADC count；支持零跟踪的平台可在静止关桥时更新。
 * @param[out] ia_offset  A 相零偏，可为空。
 * @param[out] ib_offset  B 相零偏，可为空。
 */
void Adc_GetCurrentOffset(float *ia_offset, float *ib_offset);

/**
 * @brief 最近一次成功转换的相电流 ADC 原始值。两电阻采样只有 A/B。
 * @param[out] ia_raw  A 相原始值。
 * @param[out] ib_raw  B 相原始值。
 */
void Adc_GetLastPhaseRaw(uint16_t *ia_raw, uint16_t *ib_raw);

/**
 * @brief 更新 A/B 相电流零偏，并把它作为后续零点跟踪的锚点。
 * @param ia_offset  A 相零偏，单位 ADC count。
 * @param ib_offset  B 相零偏，单位 ADC count。
 */
void Adc_SetCurrentOffset(float ia_offset, float ib_offset);

/** @return 1 only when every startup offset sample passed validation. */
uint8_t Adc_CurrentSenseReady(void);

/** Permit zero learning only with no drive command and a stable, still encoder.
 * The platform driver also verifies that its bridge is physically disabled. */
void Adc_SetCurrentZeroTracking(uint8_t allowed);
/** Fresh stationary zero window accepted; false immediately after permission is revoked. */
uint8_t Adc_CurrentZeroReady(void);

/**
 * @brief  Consume one finished injected pair.
 * @return 1: a fresh valid pair; 0: no completed pair; 2: invalid calibration
 *         or rail-clipped sample (also an individual-rank overcurrent in the
 *         G4 ABBA sampling path). Output arguments are written only on success.
 */
uint8_t Adc_ReadPhaseCurrents(float *ia_a, float *ib_a);
/* STM32G4 ABBA sampling: mean aperture timestamp relative to the PWM peak.
 * Call only when that platform/averaging path is enabled. Other ports do not
 * implement this optional API. Add to the normal peak-based Park offset. */
float Adc_CurrentSampleDelaySeconds(void);

#ifdef __cplusplus
}
#endif

#endif /* ADC_H */
