#include "sb_filter.h"
#include <cmath>

namespace sb {

static const float PI_F = 3.14159265358979f;

void Pt1::setCutoff(float hz, float dt) {
  if (hz <= 0 || dt <= 0) { k = 1.f; return; }
  // Exact exponential form: INAV's dt/(RC+dt) reads 0.65 instead of 0.707 at fc = 0.06*fs.
  k = 1.f - std::exp(-2.f * PI_F * hz * dt);
}

// RBJ cookbook, coefficients normalised by a0.
static void setCoef(Biquad* f, float b0, float b1, float b2, float a0, float a1, float a2) {
  f->b0 = b0 / a0; f->b1 = b1 / a0; f->b2 = b2 / a0;
  f->a1 = a1 / a0; f->a2 = a2 / a0;
  f->reset();
}

static bool bypass(Biquad* f, float hz, float fs) {
  if (hz <= 0 || fs <= 0 || hz >= 0.45f * fs) {
    f->b0 = 1; f->b1 = f->b2 = f->a1 = f->a2 = 0;
    f->reset();
    return true;
  }
  return false;
}

void Biquad::initLpf(float hz, float fs) {
  if (bypass(this, hz, fs)) return;
  float w = 2.f * PI_F * hz / fs, cs = std::cos(w), alpha = std::sin(w) / (2.f * 0.7071f);
  setCoef(this, (1 - cs) / 2, 1 - cs, (1 - cs) / 2, 1 + alpha, -2 * cs, 1 - alpha);
}

void Biquad::initNotch(float hz, float q, float fs) {
  if (bypass(this, hz, fs) || q <= 0) { if (q <= 0) bypass(this, 0, fs); return; }
  float w = 2.f * PI_F * hz / fs, cs = std::cos(w), alpha = std::sin(w) / (2.f * q);
  setCoef(this, 1, -2 * cs, 1, 1 + alpha, -2 * cs, 1 - alpha);
}

void Biquad::setNotchCenter(float hz, float q, float fs) {
  const float z1s = z1, z2s = z2;  // retune in place: no transient when the dynamic notch moves
  initNotch(hz, q, fs);
  z1 = z1s; z2 = z2s;
}

}  // namespace sb
