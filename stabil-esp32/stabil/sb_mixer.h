// QuadX mixer with PX4-style priorities (roll/pitch never cut; yaw cut first; throttle shifts)
// and Betaflight-style thrust linearisation.
#pragma once
#include <cstdint>
#include "sb_settings.h"

namespace sb {

struct MixOut {
  uint16_t us[4];
  bool saturated;
  float yaw_scale;
};

// Inverse of t = (1-k)x + kx^2 on [0,1]: the command that gives thrust fraction x.
float thrustLin(float x, float k);
MixOut mix(float thr_us, float r, float p, float y, const Settings& s);

}  // namespace sb
