// Core + RigSim at 1 kHz for closed-loop tests.
#pragma once
#include <cstdio>
#include <functional>
#include "check.h"
#include "rig.h"
#include "sb_core.h"

struct Bench {
  using Settings = sb::Settings; using Core = sb::Core; using CoreOut = sb::CoreOut; using CoreIn = sb::CoreIn;
  Settings s; Core c; RigSim rig; CoreOut out{}; uint32_t t_us = 0;
  std::function<void()> after_step;  // runs between the core and the plant (CLI tick, autotune)
  explicit Bench(float roll0 = 0, float pitch0 = 0, uint32_t seed = 1) : rig(seed) {
    sb::settingsDefaults(&s); c.init(s); rig.reset(roll0, pitch0);
    for (auto& m : out.motor_us) m = 1000;
  }
  void tick() {
    CoreIn in{}; rig.imuRaw(in.acc_raw, in.gyr_raw); in.imu_ok = true; in.t_us = t_us;
    c.step(in, &out); if (after_step) after_step(); rig.step(0.001f, out.motor_us); t_us += 1000;
  }
  void run(int ms) { for (int i = 0; i < ms; i++) tick(); }
  void calibrate() { for (int i = 0; i < 20000 && !c.calibDone(); i++) tick(); CHECK(c.calibDone()); }
  bool arm() { char why[64] = ""; bool ok = c.cmdArm(why, sizeof why); if (!ok) std::printf("  arm refused: %s\n", why); return ok; }
};
