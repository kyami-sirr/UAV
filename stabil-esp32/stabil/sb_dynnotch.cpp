#include "sb_dynnotch.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace sb {

static const float PI_F = 3.14159265358979f;

// Twiddles and window computed once: sin/cos per butterfly would cost ~1 ms on the ESP32.
struct FftTables {
  float wr[64], wi[64], hann[128];
  uint8_t rev[128];
  FftTables() {
    for (int k = 0; k < 64; k++) { wr[k] = std::cos(-2.f * PI_F * k / 128); wi[k] = std::sin(-2.f * PI_F * k / 128); }
    for (int i = 0; i < 128; i++) {
      hann[i] = 0.5f * (1.f - std::cos(2.f * PI_F * i / 127));
      int r = 0;
      for (int b = 0, v = i; b < 7; b++, v >>= 1) r = (r << 1) | (v & 1);
      rev[i] = (uint8_t)r;
    }
  }
};

void fftReal128(const float in[128], float mag[65]) {
  static const FftTables t;
  const int N = 128;
  float re[N], im[N];
  for (int i = 0; i < N; i++) { re[t.rev[i]] = in[i] * t.hann[i]; im[t.rev[i]] = 0; }  // bit-reversed, windowed
  for (int len = 2; len <= N; len <<= 1) {
    const int step = N / len;
    for (int i = 0; i < N; i += len)
      for (int k = 0; k < len / 2; k++) {
        const float wr = t.wr[k * step], wi = t.wi[k * step];
        const int u = i + k, v = u + len / 2;
        const float tr = re[v] * wr - im[v] * wi, ti = re[v] * wi + im[v] * wr;
        re[v] = re[u] - tr; im[v] = im[u] - ti;
        re[u] += tr; im[u] += ti;
      }
  }
  for (int k = 0; k <= N / 2; k++) mag[k] = std::sqrt(re[k] * re[k] + im[k] * im[k]);
}

void DynNotch::init(const Settings& s, float fs) {
  *this = DynNotch();
  on_ = s.dyn_notch_on != 0;
  fs_ = fs; min_hz_ = s.dyn_notch_min_hz; max_hz_ = s.dyn_notch_max_hz; q_ = s.dyn_notch_q;
}

float DynNotch::apply(int axis, float x) {
  if (axis == 0) head_ = (head_ + 1) & 127;
  ring_[axis][head_] = x;
  return active_[axis] ? notch_[axis].apply(x) : x;
}

void DynNotch::update() {
  if (!on_ || ++tick_ < 16) return;
  tick_ = 0;
  analyse(turn_);
  turn_ ^= 1;
}

void DynNotch::analyse(int axis) {
  float buf[128], mag[65];
  for (int i = 0; i < 128; i++) buf[i] = ring_[axis][(head_ + 1 + i) & 127];  // oldest first
  fftReal128(buf, mag);
  const float bw = fs_ / 128.f;
  const int lo = std::max(1, (int)std::ceil(min_hz_ / bw)), hi = std::min(63, (int)std::floor(max_hz_ / bw));
  if (hi - lo < 2) return;
  int best = lo;
  float sorted[65]; int n = 0;
  for (int k = lo; k <= hi; k++) { sorted[n++] = mag[k]; if (mag[k] > mag[best]) best = k; }
  std::nth_element(sorted, sorted + n / 2, sorted + n);
  const float median = sorted[n / 2];
  if (!(mag[best] > 4.f * median) || median <= 0) {
    if (++misses_[axis] >= 10) active_[axis] = false;
    return;
  }
  misses_[axis] = 0;
  float off = 0;  // parabolic interpolation between neighbouring bins
  const float a = mag[best - 1], b = mag[best], c = mag[best + 1], den = a - 2 * b + c;
  if (den < 0) off = 0.5f * (a - c) / den;
  const float peak = (best + off) * bw;
  if (!active_[axis]) {
    center_[axis] = peak;
    notch_[axis].initNotch(peak, q_, fs_);
    active_[axis] = true;
  } else {
    center_[axis] += 0.3f * (peak - center_[axis]);
    notch_[axis].setNotchCenter(center_[axis], q_, fs_);
  }
}

}  // namespace sb
