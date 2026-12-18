// Betaflight-style dynamic notch: FFT of the roll/pitch gyro finds the prop/frame vibration peak
// and a biquad notch follows it.
#pragma once
#include "sb_filter.h"
#include "sb_settings.h"

namespace sb {

// Hann-windowed radix-2 FFT of 128 real samples; magnitudes of bins 0..64 (bin width = fs/128).
void fftReal128(const float in[128], float mag_out[65]);

class DynNotch {
 public:
  void init(const Settings& s, float sample_hz);
  float apply(int axis, float x);  // axis 0 roll, 1 pitch
  void update();                   // once per sample; analyses one axis every 16 calls (alternating)
  float centerHz(int axis) const { return center_[axis]; }
  bool active(int axis) const { return active_[axis]; }

 private:
  void analyse(int axis);
  bool on_ = false;
  float fs_ = 1000, min_hz_ = 60, max_hz_ = 300, q_ = 3;
  float ring_[2][128] = {};
  int head_ = 0, tick_ = 0, turn_ = 0;
  float center_[2] = {0, 0};
  bool active_[2] = {false, false};
  int misses_[2] = {0, 0};
  Biquad notch_[2];
};

}  // namespace sb
