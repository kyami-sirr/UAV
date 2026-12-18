#include <cmath>
#include <random>
#include "check.h"
#include "sb_dynnotch.h"
using namespace sb;

static const float PI2 = 6.28318531f;

TEST(fft_finds_sine) {
  float in[128], mag[65];
  for (int i = 0; i < 128; i++) in[i] = std::sin(PI2 * 125.f * i / 1000.f);
  fftReal128(in, mag);
  int best = 1;
  for (int k = 1; k < 65; k++) if (mag[k] > mag[best]) best = k;
  CHECK(std::abs(best - 16) <= 1);
}

static Settings defs() { Settings s; settingsDefaults(&s); return s; }

// Runs a tone (hz, may change) plus noise through axis 0 for secs; returns output rms of the last 0.5 s.
static float run(DynNotch& n, float hz, float secs, std::mt19937& rng, float amp = 1.f, float noise = 0.2f,
                 float* in_rms = nullptr) {
  std::normal_distribution<float> nd(0, noise);
  static float phase = 0;
  int N = (int)(secs * 1000); double so = 0, si = 0; int c = 0;
  for (int i = 0; i < N; i++) {
    phase += PI2 * hz / 1000.f;
    float x = amp * std::sin(phase) + nd(rng);
    float y = n.apply(0, x);
    n.update();
    if (i >= N - 500) { so += y * y; si += x * x; c++; }
  }
  if (in_rms) *in_rms = (float)std::sqrt(si / c);
  return (float)std::sqrt(so / c);
}

TEST(dyn_notch_tracks_tone) {
  Settings s = defs(); DynNotch n; n.init(s, 1000); std::mt19937 rng(1);
  run(n, 110, 2, rng);
  CHECK(n.active(0)); CHECK_NEAR(n.centerHz(0), 110, 3);
  run(n, 150, 2, rng);
  CHECK_NEAR(n.centerHz(0), 150, 3);
}

TEST(dyn_notch_attenuates) {
  Settings s = defs(); DynNotch n; n.init(s, 1000); std::mt19937 rng(2);
  float in_rms = 0; float out = run(n, 110, 3, rng, 1.f, 0.f, &in_rms);
  CHECK(out < 0.3f * in_rms);
}

TEST(dyn_notch_ignores_flat_noise) {
  Settings s = defs(); DynNotch n; n.init(s, 1000); std::mt19937 rng(3);
  run(n, 110, 2, rng); CHECK(n.active(0));  // lock first, then lose the tone
  run(n, 0, 2, rng, 0.f, 1.f);
  CHECK(!n.active(0));
}

TEST(dyn_notch_off_setting_passes_through) {
  Settings s = defs(); s.dyn_notch_on = 0; DynNotch n; n.init(s, 1000); std::mt19937 rng(4);
  float in_rms = 0; float out = run(n, 110, 2, rng, 1.f, 0.f, &in_rms);
  CHECK(!n.active(0)); CHECK_NEAR(out, in_rms, 1e-3);
}
