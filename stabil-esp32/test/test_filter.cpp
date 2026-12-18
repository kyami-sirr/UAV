#include <cmath>
#include "check.h"
#include "sb_filter.h"
using namespace sb;

// Steady-state amplitude of f driven by a unit sine (last 0.5 s of 1 s).
template <class F>
static float gainAt(F f, float hz, float fs) {
  float peak = 0;
  int n = (int)fs;
  for (int i = 0; i < n; i++) {
    float y = f(std::sin(2.f * 3.14159265f * hz * i / fs));
    if (i > n / 2 && std::fabs(y) > peak) peak = std::fabs(y);
  }
  return peak;
}

TEST(pt1_cutoff_gain) {
  Pt1 p;
  p.init(60, 0.001f);
  CHECK_NEAR(gainAt([&](float x) { return p.apply(x); }, 60, 1000), 0.707, 0.03);
}

TEST(biquad_lpf_gain) {
  Biquad a, b;
  a.initLpf(50, 1000);
  b.initLpf(50, 1000);
  CHECK_NEAR(gainAt([&](float x) { return a.apply(x); }, 50, 1000), 0.707, 0.03);
  CHECK(gainAt([&](float x) { return b.apply(x); }, 300, 1000) < 0.05f);
}

TEST(notch_kills_center) {
  Biquad a, b;
  a.initNotch(100, 3, 1000);
  b.initNotch(100, 3, 1000);
  CHECK(gainAt([&](float x) { return a.apply(x); }, 100, 1000) < 0.05f);
  CHECK(gainAt([&](float x) { return b.apply(x); }, 20, 1000) > 0.9f);
}

TEST(filters_passthrough_when_disabled) {
  Pt1 p;
  p.init(0, 0.001f);
  CHECK_NEAR(p.apply(3.f), 3.f, 1e-6);
  Biquad b;
  b.initLpf(0, 1000);
  CHECK_NEAR(b.apply(3.f), 3.f, 1e-6);
  b.initLpf(450, 1000);
  CHECK_NEAR(b.apply(3.f), 3.f, 1e-6);
  b.initNotch(0, 3, 1000);
  CHECK_NEAR(b.apply(3.f), 3.f, 1e-6);
}

TEST(notch_center_update_keeps_state) {
  Biquad n; n.initNotch(100, 3, 1000);
  float y = 0;
  for (int i = 0; i < 1000; i++) y = n.apply(std::sin(2 * 3.14159265f * 100 * i / 1000.f));
  n.setNotchCenter(101, 3, 1000);
  float y2 = n.apply(std::sin(2 * 3.14159265f * 100 * 1000 / 1000.f));
  CHECK(std::fabs(y2 - y) < 0.2f);
}
