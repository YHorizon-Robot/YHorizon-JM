#ifndef COMMISSION_H
#define COMMISSION_H

#include <stdint.h>

void Commission_Init(void);
void Commission_Service(void);
uint8_t Commission_Active(void);
uint8_t Commission_BlocksDrive(void);
void Commission_Abort(void);
/* Called at the PWM valley, after the encoder update and before the next duty is written. */
uint8_t Commission_Pwm(uint16_t raw, float motor_rad, float motor_speed);
uint8_t Commission_Current(float elec, float ia, float ib, float iq_ref);
/* Current authority in amperes: the trial limit while a trial runs, otherwise
 * Protect_CurrentLimit(). Bounds both the outer loop and the final iq clamp. */
float Commission_IqLimit(void);
/* Instantaneous phase limit; also protects individual oversampling ranks. */
float Commission_PhaseCurrentLimit(void);
float Commission_LimitIq(float target, int8_t direction);
uint8_t Commission_DAxisStep(void);
/* Optional private diagnostics (CFG_COMMISSION_DIAGNOSTICS): velocity variants
 * 3/4 keep the 1800 ms trial/ramp/guards, with no/staged cogging respectively.
 * Samples are raw encoder, control velocity mrad/s, Iq mA at 2 kHz, starting
 * 776 ms after RUN. No ATN2 capability bit is added for this diagnostic format. */
uint8_t Commission_Handle(const uint8_t data[8], uint32_t node, uint8_t calibrated);
void Commission_ApplyControl(void);
uint8_t Commission_OwnsGains(void);
uint8_t Commission_SaveGains(void);
float Commission_CurrentBandwidth(void);
float Commission_Cogging(uint16_t raw);
/* ATN2 bit 7. Only for the velocity PI nested inside current-mode position
 * control. The stored/reported velocity gains remain in their original units. */
float Commission_PositionVelocityKp(float kp);
/* Current in output-axis sign, before torque-direction conversion. Caller
 * reserves the same current headroom in both integrators. ATN2 0x08. */
float Commission_Friction(float velocity_ref, float motor_speed);

#endif
