#include "fc_mixer.h"
#include "fc_math.h"

namespace qn {

MixOut mixQuadX(float T, float r, float p, float y, float idle, float mx) {
  MixOut o{{idle, idle, idle, idle}, true, 1.f};
  float window = mx - idle;
  if (!std::isfinite(T) || !std::isfinite(r) || !std::isfinite(p) || !std::isfinite(y) ||
      !std::isfinite(idle) || !std::isfinite(mx) || window <= 0.f)
    return o;

  float rpy[4] = {r + p + y, r - p - y, -r - p + y, -r + p - y};
  float lo = rpy[0], hi = rpy[0];
  for (float v : rpy) { lo = v < lo ? v : lo; hi = v > hi ? v : hi; }
  float range = hi - lo;
  o.saturated = false;
  o.mix_range = range / window;
  if (range > window) {
    float s = window / range;
    for (float& v : rpy) v *= s;
    lo *= s; hi *= s;
    o.saturated = true;
  }
  float tlo = idle - lo, thi = mx - hi;
  if (tlo > thi) tlo = thi = 0.5f * (tlo + thi);  // inverted window guard
  float Ts = constrainf(T, tlo, thi);
  for (int i = 0; i < 4; i++) o.motor_us[i] = constrainf(Ts + rpy[i], idle, mx);
  return o;
}

}  // namespace qn
