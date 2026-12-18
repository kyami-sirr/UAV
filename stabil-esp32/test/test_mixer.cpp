#include <cmath>
#include <random>
#include "check.h"
#include "sb_mixer.h"
using namespace sb;

static Settings defs(float lin = 0) { Settings s; settingsDefaults(&s); s.thrust_linear = lin; return s; }
static float rollDiff(const MixOut& o) { return ((o.us[0] + o.us[1]) - (o.us[2] + o.us[3])) / 4.f; }

TEST(mixer_rows_sign) {
  Settings s = defs();
  MixOut r = mix(1300, 50, 0, 0, s);
  CHECK(r.us[0] > 1300 && r.us[1] > 1300 && r.us[2] < 1300 && r.us[3] < 1300);
  MixOut p = mix(1300, 0, 50, 0, s);
  CHECK(p.us[0] > 1300 && p.us[3] > 1300 && p.us[1] < 1300 && p.us[2] < 1300);
  MixOut y = mix(1300, 0, 0, 50, s);
  CHECK(y.us[0] > 1300 && y.us[2] > 1300 && y.us[1] < 1300 && y.us[3] < 1300);
  CHECK(!r.saturated);
}

TEST(yaw_cut_before_roll_pitch) {
  Settings s = defs();
  MixOut o = mix(1300, 100, 0, 400, s);
  CHECK_NEAR(rollDiff(o), 100, 1);
  CHECK(o.yaw_scale < 1); CHECK(o.saturated);
}

TEST(throttle_shift_keeps_authority) {
  Settings s = defs();
  MixOut o = mix(1150, 100, 0, 0, s);
  CHECK_NEAR(rollDiff(o), 100, 1);
  int mn = 9999; for (int i = 0; i < 4; i++) mn = std::min<int>(mn, o.us[i]);
  CHECK(mn >= 1100);
}

TEST(roll_pitch_scaled_when_span_exceeded) {
  Settings s = defs();
  MixOut o = mix(1300, 400, 0, 0, s);  // needs 800 us spread, span is 500
  CHECK(o.saturated);
  CHECK_NEAR(rollDiff(o), 250, 1);
}

TEST(thrust_linear_inverse) {
  for (float x : {0.f, 0.25f, 0.5f, 1.f}) {
    const float k = 0.3f, l = thrustLin(x, k);
    CHECK_NEAR((1 - k) * l + k * l * l, x, 1e-4);
  }
  CHECK_NEAR(thrustLin(0.4f, 0), 0.4f, 1e-6);
}

TEST(outputs_clamped) {
  Settings s = defs(0.3f); std::mt19937 rng(7); std::uniform_real_distribution<float> u(-1000, 1000), t(900, 2100);
  bool ok = true;
  for (int i = 0; i < 1000; i++) {
    MixOut o = mix(t(rng), u(rng), u(rng), u(rng), s);
    for (int m = 0; m < 4; m++) ok &= o.us[m] >= 1100 && o.us[m] <= 1600;
  }
  CHECK(ok);
}
