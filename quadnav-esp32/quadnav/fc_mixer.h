// Quad X mixer with symmetric INAV-style desaturation.
#pragma once

namespace qn {

struct MixOut {
  float motor_us[4];
  bool saturated;   // rpy had to be scaled down, or inputs were invalid
  float mix_range;  // range / (max - idle), before scaling
};

// throttle and r/p/y torque commands in us. M1 FL, M2 RL, M3 RR, M4 FR.
MixOut mixQuadX(float throttle_us, float r, float p, float y, float idle_us, float max_us);

}  // namespace qn
