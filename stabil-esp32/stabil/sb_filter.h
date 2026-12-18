// Pt1 and Biquad filters (INAV filter.c style).
#pragma once

namespace sb {

struct Pt1 {
  float k = 1.f, state = 0.f;
  void init(float cutoff_hz, float dt) { setCutoff(cutoff_hz, dt); }
  void setCutoff(float hz, float dt);  // hz <= 0: pass-through
  float apply(float x) { return state += k * (x - state); }
  void reset(float v) { state = v; }
};

struct Biquad {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float z1 = 0, z2 = 0;  // transposed direct form II
  void initLpf(float hz, float sample_hz);
  void initNotch(float center_hz, float q, float sample_hz);
  void setNotchCenter(float center_hz, float q, float sample_hz);  // keeps z1/z2
  float apply(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
  void reset() { z1 = z2 = 0; }
};

}  // namespace sb
