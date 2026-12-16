/* Compile the real GD32 driver against a small peripheral mock. This checks
 * its sample/bridge gates, not just the platform-independent statistics. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../firmware/Port/gd32f30x/adc.c"

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
  fprintf(stderr, "GD32 ADC line %d: %s\n", __LINE__, #x); exit(1); \
} } while (0)

uint32_t mock_timer_cchp;
static uint32_t mock_flags[2];
static uint16_t mock_raw[2];
static uint32_t mock_triggers, mock_bad_sample, mock_failed_sample, mock_source;
static uint32_t mock_tick;

uint32_t Board_GetTickMs(void) { return mock_tick; }
void Board_DelayMs(uint32_t ms) { mock_tick += ms; }
uint16_t adc_routine_data_read(uint32_t adc) { (void)adc; return 2048U; }
uint16_t adc_inserted_data_read(uint32_t adc, uint32_t rank)
{
  CHECK(adc == ADC0 && rank <= ADC_INSERTED_CHANNEL_1);
  return mock_raw[rank];
}
void adc_flag_clear(uint32_t adc, uint32_t flags) { mock_flags[adc] &= ~flags; }
uint32_t adc_flag_get(uint32_t adc, uint32_t flags)
{
  return (mock_flags[adc] & flags) ? SET : RESET;
}
void adc_external_trigger_source_config(uint32_t adc, uint32_t group, uint32_t source)
{
  if (adc == ADC0 && group == ADC_INSERTED_CHANNEL) { mock_source = source; }
}
void adc_software_trigger_enable(uint32_t adc, uint32_t group)
{
  if (group == ADC_ROUTINE_CHANNEL) { mock_flags[adc] |= ADC_FLAG_EOC; return; }
  CHECK(adc == ADC0);
  const uint32_t sample = mock_triggers++;
  if (sample == mock_failed_sample) { return; }
  mock_raw[0] = (uint16_t)(2010U + (sample & 1U));
  mock_raw[1] = (uint16_t)(2020U + (sample & 1U));
  if (sample == mock_bad_sample) { mock_raw[0] = 0U; }
  mock_flags[adc] |= ADC_FLAG_EOIC;
}

static void Boot(uint32_t bad, uint32_t failed)
{
  mock_timer_cchp = 0U;
  mock_flags[0] = mock_flags[1] = 0U;
  mock_triggers = 0U;
  mock_bad_sample = bad;
  mock_failed_sample = failed;
  s_ia_offset = s_ib_offset = 0.0f;
  Adc_CalibrateCurrentOffset();
  CHECK(mock_source == ADC0_1_EXTTRIG_INSERTED_T0_TRGO);
}

static uint8_t Sample(uint16_t a, uint16_t b, uint8_t fresh, float *ia, float *ib)
{
  mock_raw[0] = a;
  mock_raw[1] = b;
  mock_flags[0] = fresh ? ADC_FLAG_EOIC : 0U;
  const uint8_t result = Adc_ReadPhaseCurrents(ia, ib);
  if (fresh && s_current_ready && ia && ib)
    CHECK((mock_flags[0] & ADC_FLAG_EOIC) == 0U);
  return result;
}

static void Feed(uint32_t count, uint16_t a, uint16_t b)
{
  float ia, ib;
  while (count--) { CHECK(Sample(a, b, 1U, &ia, &ib) == 1U); }
}

static void StartupAndCurrentConversion(void)
{
  Boot(UINT32_MAX, UINT32_MAX);
  CHECK(mock_triggers == 264U);
  CHECK(Adc_CurrentSenseReady() && !Adc_CurrentZeroReady());
  CHECK(s_ia_offset == 2010.5f && s_ib_offset == 2020.5f);
  float a, b;
  Adc_GetCurrentOffset(&a, &b);
  CHECK(a == s_ia_offset && b == s_ib_offset);
  float ia = 99.0f, ib = 99.0f;
  CHECK(Sample(2010U, 2021U, 1U, &ia, &ib) == 1U);
  const float half_lsb_a = -0.5f * CFG_CURRENT_SENSE_SIGN * CFG_ADC_VREF_V /
                          (CFG_ADC_FULLSCALE * CFG_CSA_GAIN * CFG_SHUNT_OHM);
  CHECK(fabsf(ia - half_lsb_a) < 0.000001f);
  CHECK(fabsf(ib + half_lsb_a) < 0.000001f);
  CHECK(!Adc_CurrentZeroReady());
  /* A missing or invalid retained startup sample cannot silently arm sensing. */
  Boot(10U, UINT32_MAX);
  CHECK(!Adc_CurrentSenseReady());
  ia = ib = 99.0f;
  CHECK(Sample(2010U, 2020U, 1U, &ia, &ib) == 2U && ia == 99.0f && ib == 99.0f);
  Boot(UINT32_MAX, 10U);
  CHECK(!Adc_CurrentSenseReady());
  Boot(0U, UINT32_MAX); /* Discarded settling samples do not count as calibration. */
  CHECK(Adc_CurrentSenseReady() && s_ia_offset == 2010.5f);
}

static void HardwareAndPermissionGates(void)
{
  Boot(UINT32_MAX, UINT32_MAX);
  const float initial_a = s_ia_offset, initial_b = s_ib_offset;
  Feed(4512U, 2013U, 2023U);
  CHECK(!Adc_CurrentZeroReady() && s_ia_offset == initial_a);
  Adc_SetCurrentZeroTracking(1U);
  mock_timer_cchp = TIMER_CCHP_POEN;
  Feed(4512U, 2013U, 2023U);
  CHECK(!Adc_CurrentZeroReady() && s_ia_offset == initial_a);
  mock_timer_cchp = 0U;
  Feed(4511U, 2013U, 2023U);
  CHECK(!Adc_CurrentZeroReady() && s_ia_offset == initial_a);
  Feed(1U, 2013U, 2023U);
  CHECK(Adc_CurrentZeroReady() && s_ia_offset == 2013.0f && s_ib_offset == 2023.0f);
  mock_timer_cchp = TIMER_CCHP_POEN;
  CHECK(!Adc_CurrentZeroReady()); /* The hardware veto is visible without another read. */
  Feed(1U, 2013U, 2023U);
  mock_timer_cchp = 0U;
  CHECK(!Adc_CurrentZeroReady());
  Feed(4512U, 2013U, 2023U);
  CHECK(Adc_CurrentZeroReady());
  (void)initial_b;
  Adc_SetCurrentZeroTracking(0U);
  CHECK(!Adc_CurrentZeroReady() && s_zero.count == 0U && s_zero.stable_samples == 0U);
}

static void InterruptedAndUnsafeWindows(void)
{
  float ia, ib;
  for (unsigned reason = 0U; reason < 4U; ++reason)
  {
    Boot(UINT32_MAX, UINT32_MAX);
    Adc_SetCurrentZeroTracking(1U);
    Feed(4300U, 2013U, 2023U);
    CHECK(s_zero.count == 300U);
    ia = ib = 99.0f;
    uint8_t result = Sample(reason == 1U ? 0U : 2013U, reason == 2U ? 4095U : 2023U,
                            reason != 0U, reason == 3U ? NULL : &ia, &ib);
    CHECK(result == (reason == 0U ? 0U : 2U));
    CHECK(ia == 99.0f && ib == 99.0f && !Adc_CurrentZeroReady());
    CHECK(s_zero.count == 0U && s_zero.stable_samples == 0U);
    Feed(4511U, 2013U, 2023U);
    CHECK(!Adc_CurrentZeroReady() && s_ia_offset == 2010.5f);
    Feed(1U, 2013U, 2023U);
    CHECK(Adc_CurrentZeroReady());
    /* A consumed pair cannot be learned a second time. */
    CHECK(Adc_ReadPhaseCurrents(&ia, &ib) == 0U && !Adc_CurrentZeroReady());
  }
  Boot(UINT32_MAX, UINT32_MAX);
  Adc_SetCurrentZeroTracking(1U);
  Feed(4512U, 2019U, 2023U); /* Beyond startup +8, although well inside ADC rails. */
  CHECK(!Adc_CurrentZeroReady() && s_ia_offset == 2010.5f && s_ib_offset == 2020.5f);
  Feed(4000U, 2010U, 2020U);
  for (unsigned i = 0U; i < 512U; ++i)
    Feed(1U, (uint16_t)(i & 1U ? 2019U : 2001U), 2020U);
  CHECK(!Adc_CurrentZeroReady() && s_ia_offset == 2010.5f && s_ib_offset == 2020.5f);
}

int main(void)
{
  StartupAndCurrentConversion();
  HardwareAndPermissionGates();
  InterruptedAndUnsafeWindows();
  printf("GD32 current zero: %u checks passed (mock peripherals)\n", checks);
  return 0;
}
