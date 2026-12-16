#ifndef GD32_ADC_TEST_NTC_H
#define GD32_ADC_TEST_NTC_H
#include <stdint.h>
static inline uint8_t Ntc_ProbeOk(uint16_t low, uint16_t high)
{
  (void)low;
  (void)high;
  return 0U;
}
#endif
