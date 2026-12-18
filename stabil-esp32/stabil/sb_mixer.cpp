#include "sb_mixer.h"
#include <cmath>
#include "sb_math.h"

namespace sb {

// M1 FL CCW, M2 RL CW, M3 RR CCW, M4 FR CW
static const float kR[4] = {1, 1, -1, -1}, kP[4] = {1, -1, -1, 1}, kY[4] = {1, -1, 1, -1};

float thrustLin(float x, float k) {
  x = constrainf(x, 0, 1);
  if (k <= 1e-4f) return x;
  return (-(1 - k) + std::sqrt((1 - k) * (1 - k) + 4 * k * x)) / (2 * k);
}

static float spread(const float v[4], float* lo, float* hi) {
  *lo = *hi = v[0];
  for (int i = 1; i < 4; i++) { *lo = std::fmin(*lo, v[i]); *hi = std::fmax(*hi, v[i]); }
  return *hi - *lo;
}

MixOut mix(float thr, float r, float p, float y, const Settings& s) {
  MixOut o{};
  o.yaw_scale = 1;
  const float idle = s.motor_idle_us, top = s.motor_max_us, span = top - idle;
  if (!std::isfinite(thr) || !std::isfinite(r) || !std::isfinite(p) || !std::isfinite(y)) { thr = idle; r = p = y = 0; }
  float rp[4], m[4], lo, hi;
  for (int i = 0; i < 4; i++) rp[i] = r * kR[i] + p * kP[i];
  const float s_rp = spread(rp, &lo, &hi);
  if (s_rp > span) {  // roll/pitch alone do not fit: keep their ratio
    for (float& v : rp) v *= span / s_rp;
    o.saturated = true; y = 0; o.yaw_scale = 0;
  }
  for (int i = 0; i < 4; i++) m[i] = rp[i] + y * kY[i];
  if (spread(m, &lo, &hi) > span) {  // cut yaw until it fits (bisection: spread is convex in the scale)
    float a = 0, b = 1;
    for (int it = 0; it < 16; it++) {
      const float k = 0.5f * (a + b);
      for (int i = 0; i < 4; i++) m[i] = rp[i] + k * y * kY[i];
      (spread(m, &lo, &hi) > span ? b : a) = k;
    }
    o.yaw_scale = a; o.saturated = true;
    for (int i = 0; i < 4; i++) m[i] = rp[i] + a * y * kY[i];
    spread(m, &lo, &hi);
  }
  const float t = constrainf(thr, idle - lo, top - hi);  // shift throttle to keep the differences
  if (t != thr) o.saturated = true;
  for (int i = 0; i < 4; i++) {
    const float x = (t + m[i] - idle) / span;
    o.us[i] = (uint16_t)std::lround(constrainf(idle + span * thrustLin(x, s.thrust_linear), idle, top));
  }
  return o;
}

}  // namespace sb
