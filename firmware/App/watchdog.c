#include "watchdog.h"

#include "board.h"
#include "config.h"
#include "pwm.h"

#include <stdint.h>

static volatile uint32_t s_pwm_beats;
static volatile uint32_t s_ctrl_beats;
static uint32_t s_pwm_seen;
static uint32_t s_ctrl_seen;

void Watchdog_Start(void)
{
  s_pwm_seen = s_pwm_beats;
  s_ctrl_seen = s_ctrl_beats;
  Board_WatchdogStart(CFG_WDT_TIMEOUT_MS);
}

void Watchdog_BeatPwm(void)
{
  s_pwm_beats++;
}

void Watchdog_BeatCtrl(void)
{
  s_ctrl_beats++;
}

void Watchdog_Service(void)
{
  const uint32_t pwm = s_pwm_beats;
  const uint32_t ctrl = s_ctrl_beats;

  if ((pwm == s_pwm_seen) || ((ctrl == s_ctrl_seen) && (CtrlTimer_IsRunning() != 0U)))
  {
    return;
  }
  s_pwm_seen = pwm;
  s_ctrl_seen = ctrl;
  Board_WatchdogFeed();
}
