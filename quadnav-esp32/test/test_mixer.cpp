#include "check.h"
#include "fc_mixer.h"
#include <cmath>
using namespace qn;

TEST(mix_signs) {
  MixOut a = mixQuadX(1500, 100, 0, 0, 1100, 2000);
  CHECK_NEAR(a.motor_us[0], 1600, 1e-3); CHECK_NEAR(a.motor_us[1], 1600, 1e-3);
  CHECK_NEAR(a.motor_us[2], 1400, 1e-3); CHECK_NEAR(a.motor_us[3], 1400, 1e-3);
  MixOut b = mixQuadX(1500, 0, 100, 0, 1100, 2000);
  CHECK_NEAR(b.motor_us[0], 1600, 1e-3); CHECK_NEAR(b.motor_us[3], 1600, 1e-3);
  CHECK_NEAR(b.motor_us[1], 1400, 1e-3); CHECK_NEAR(b.motor_us[2], 1400, 1e-3);
  MixOut c = mixQuadX(1500, 0, 0, 100, 1100, 2000);
  CHECK_NEAR(c.motor_us[0], 1600, 1e-3); CHECK_NEAR(c.motor_us[2], 1600, 1e-3);
  CHECK_NEAR(c.motor_us[1], 1400, 1e-3); CHECK_NEAR(c.motor_us[3], 1400, 1e-3);
  CHECK(!a.saturated);
}

TEST(desat_preserves_differential_at_top) {
  MixOut m = mixQuadX(1950, 200, 0, 0, 1100, 2000);
  CHECK_NEAR(m.motor_us[0] - m.motor_us[2], 400, 1e-3);
  for (float u : m.motor_us) CHECK(u <= 2000.001f);
  CHECK(!m.saturated);
}

TEST(desat_preserves_differential_at_idle) {
  MixOut m = mixQuadX(1100, 200, 0, 0, 1100, 2000);
  CHECK_NEAR(m.motor_us[0] - m.motor_us[2], 400, 1e-3);
  for (float u : m.motor_us) CHECK(u >= 1099.999f);
}

TEST(desat_scales_when_range_exceeds_window) {
  MixOut m = mixQuadX(1500, 600, 0, 0, 1100, 2000);
  CHECK_NEAR(m.motor_us[0] - m.motor_us[2], 900, 1e-2);
  CHECK(m.saturated);
  CHECK_NEAR(m.mix_range, 1.3333f, 1e-3);
}

TEST(mix_nonfinite_goes_idle) {
  MixOut m = mixQuadX(1500, NAN, 0, 0, 1100, 2000);
  for (float u : m.motor_us) CHECK_NEAR(u, 1100, 1e-3);
  CHECK(m.saturated);
  MixOut n = mixQuadX(INFINITY, 0, 0, 0, 1100, 2000);
  for (float u : n.motor_us) CHECK_NEAR(u, 1100, 1e-3);
}
