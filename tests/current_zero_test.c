#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "current_zero.h"

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
  fprintf(stderr, "current zero line %d: %s\n", __LINE__, #x); exit(1); \
} } while (0)

static unsigned Feed(CurrentZero_t *zero, unsigned n, uint8_t allowed, uint8_t fresh,
                      uint16_t a, uint16_t b, float *offset_a, float *offset_b)
{
  unsigned updates = 0U;
  while (n-- != 0U)
    updates += CurrentZero_Observe(zero, allowed, fresh, a, b, offset_a, offset_b);
  return updates;
}

static void TestStationaryWindow(void)
{
  CurrentZero_t zero;
  float a = 2010.0f, b = 2011.0f;
  CurrentZero_Init(&zero, a, b, 4000U, 1500U, 2600U);
  CHECK(Feed(&zero, 3999U, 1U, 1U, 2011U, 2012U, &a, &b) == 0U);
  CHECK(!zero.ready && zero.count == 0U && a == 2010.0f && b == 2011.0f);
  CHECK(Feed(&zero, 1U, 1U, 1U, 2011U, 2012U, &a, &b) == 0U);
  CHECK(zero.stable_samples == 4000U && zero.count == 0U);
  /* 5.5-count RMS is deliberately above the earlier proposed 4-count gate,
     matching the noise observed on disabled hardware. Preserve fractional mean. */
  for (unsigned i = 0U; i < 512U; ++i)
  {
    const uint8_t updated = CurrentZero_Observe(&zero, 1U, 1U,
        i & 1U ? 2016U : 2005U, i & 1U ? 2017U : 2006U, &a, &b);
    CHECK(updated == (i == 511U));
    if (i != 511U) { CHECK(!zero.ready && a == 2010.0f && b == 2011.0f); }
  }
  CHECK(zero.ready && fabsf(a - 2010.5f) < 0.001f && fabsf(b - 2011.5f) < 0.001f);
  CHECK(Feed(&zero, 512U, 1U, 1U, 2012U, 2013U, &a, &b) == 1U);
  CHECK(zero.ready && a == 2012.0f && b == 2013.0f);
  CHECK(Feed(&zero, 1U, 0U, 1U, 2200U, 2200U, &a, &b) == 0U);
  CHECK(!zero.ready && zero.stable_samples == 0U && zero.count == 0U);
  CHECK(a == 2012.0f && b == 2013.0f);
}

static void TestInterruptedWindows(void)
{
  CurrentZero_t zero;
  float a = 2010.0f, b = 2011.0f;
  for (unsigned failure = 0U; failure < 4U; ++failure)
  {
    CurrentZero_Init(&zero, a, b, 4000U, 1500U, 2600U);
    CHECK(Feed(&zero, 4300U, 1U, 1U, 2012U, 2013U, &a, &b) == 0U);
    CHECK(zero.count == 300U);
    CHECK(!CurrentZero_Observe(&zero, failure != 0U, failure != 1U,
        failure == 2U ? 2700U : 2012U, failure == 3U ? 1400U : 2013U, &a, &b));
    CHECK(zero.stable_samples == 0U && zero.count == 0U && !zero.ready);
    CHECK(Feed(&zero, 4511U, 1U, 1U, 2012U, 2013U, &a, &b) == 0U);
    CHECK(!zero.ready && a == 2010.0f && b == 2011.0f);
    /* No powered/moving or missing-sample interval can contribute to a later window. */
  }
}

static void TestVarianceAndAbsoluteBound(void)
{
  CurrentZero_t zero;
  float a = 2010.0f, b = 2011.0f;
  CurrentZero_Init(&zero, a, b, 1U, 1500U, 2600U);
  CHECK(Feed(&zero, 513U, 1U, 1U, 2017U, 2018U, &a, &b) == 1U);
  CHECK(a == 2017.0f && b == 2018.0f && zero.ready);
  /* Seven more counts relative to the last accepted mean exceed the startup
     bound. Reject both channels, rather than permitting cumulative drift. */
  CHECK(Feed(&zero, 512U, 1U, 1U, 2024U, 2011U, &a, &b) == 0U);
  CHECK(!zero.ready && a == 2017.0f && b == 2018.0f);
  CHECK(Feed(&zero, 513U, 1U, 1U, 2010U, 2020U, &a, &b) == 0U);
  CHECK(!zero.ready && a == 2017.0f && b == 2018.0f);
  for (unsigned channel = 0U; channel < 2U; ++channel)
  {
    CurrentZero_Reset(&zero);
    CHECK(Feed(&zero, 1U, 1U, 1U, 2010U, 2011U, &a, &b) == 0U);
    for (unsigned i = 0U; i < 512U; ++i)
    {
      const int noise = i & 1U ? 9 : -9;
      CHECK(!CurrentZero_Observe(&zero, 1U, 1U,
          (uint16_t)(2010 + (channel == 0U ? noise : 0)),
          (uint16_t)(2011 + (channel == 1U ? noise : 0)), &a, &b));
    }
    CHECK(!zero.ready && a == 2017.0f && b == 2018.0f);
  }
}

int main(void)
{
  TestStationaryWindow();
  TestInterruptedWindows();
  TestVarianceAndAbsoluteBound();
  printf("current zero: %u checks passed\n", checks);
  return 0;
}
