#include <algorithm>
#include <cmath>
#include <cstring>
#include "check.h"
#include "rig.h"
#include "sb_autotune.h"
#include "sb_core.h"
using namespace sb;

struct AtBench {
  Settings s; Core c; RigSim rig; CoreOut out{}; uint32_t t_us = 0; Autotune at;
  AtBench() : rig(5) { settingsDefaults(&s); c.init(s); rig.reset(0, 0); }
  void tick() {
    CoreIn in{}; rig.imuRaw(in.acc_raw, in.gyr_raw); in.imu_ok = true; in.t_us = t_us;
    c.step(in, &out); rig.step(0.001f, out.motor_us); t_us += 1000;
    if (at.running()) at.step(c, s);
  }
  void hover() {
    for (int i = 0; i < 20000 && !c.calibDone(); i++) tick();
    char why[64]; CHECK(c.cmdArm(why, sizeof why)); c.setThrottleTarget(s.hover_thr_us);
    for (int i = 0; i < 3000; i++) tick();
  }
};

TEST(autotune_converges_roll) {
  AtBench b; b.hover();
  b.at.start(b.c, b.s, 1);
  for (int i = 0; i < 400000 && b.at.running(); i++) b.tick();
  CHECK(b.at.finished());
  std::printf("  autotune roll: P %.3f I %.3f D %.4f angle_p %.2f (%s)\n", b.s.rate_rp_p, b.s.rate_rp_i, b.s.rate_rp_d,
              b.s.angle_p, b.at.state());
  CHECK(b.s.rate_rp_d > 0); CHECK(b.s.rate_rp_p >= 0.5f && b.s.rate_rp_p <= 20);
  CHECK_NEAR(b.s.rate_rp_i, b.s.rate_rp_p * 1.5f, 1e-4);
  CHECK(b.s.angle_p >= 2 && b.s.angle_p <= 4.5f);
  // hold with the tuned gains (autotune disarms at the end)
  char why[64]; CHECK(b.c.cmdArm(why, sizeof why)); b.c.setThrottleTarget(b.s.hover_thr_us);
  for (int i = 0; i < 5000; i++) b.tick();
  double sr = 0; for (int i = 0; i < 5000; i++) { b.tick(); sr += b.rig.rollDeg() * b.rig.rollDeg(); }
  CHECK(std::sqrt(sr / 5000) < 0.5);
}

TEST(autotune_abort_restores_gains) {
  AtBench b; b.hover();
  const Settings before = b.s;
  b.at.start(b.c, b.s, 1);
  for (int i = 0; i < 6000 && b.at.running(); i++) b.tick();  // into the D phase
  CHECK(b.at.running());
  b.at.abort(b.c, b.s, "DIBATALKAN");
  CHECK(!b.at.running()); CHECK(!b.at.finished());
  CHECK(b.s.rate_rp_p == before.rate_rp_p && b.s.rate_rp_i == before.rate_rp_i && b.s.rate_rp_d == before.rate_rp_d);
  CHECK(b.s.angle_p == before.angle_p);
  CHECK(b.c.pid(0).d == before.rate_rp_d);
  CHECK(std::strstr(b.at.state(), "DIBATALKAN") != nullptr);
}

TEST(autotune_tilt_aborts) {
  AtBench b; b.hover();
  const Settings before = b.s;
  b.at.start(b.c, b.s, 1);
  for (int i = 0; i < 2000; i++) b.tick();
  // shove it toward the stop over 100 ms (a single huge kick would clip the +-500 dps gyro)
  for (int i = 0; i < 500 && b.at.running(); i++) { if (i < 100) b.rig.push(0, 40); b.tick(); }
  CHECK(!b.at.running()); CHECK(std::strstr(b.at.state(), "MIRING") != nullptr);
  CHECK(b.s.rate_rp_d == before.rate_rp_d);
}

TEST(autotune_needs_level) {
  AtBench b; b.hover();
  b.at.start(b.c, b.s, 1);
  for (int i = 0; i < 10500 && b.at.running(); i++) { if (i % 300 == 0) b.rig.push(0, 80); b.tick(); }  // knocked every 0.3 s
  CHECK(!b.at.running()); CHECK(std::strstr(b.at.state(), "TIDAK STABIL") != nullptr);
}

TEST(autotune_gain_growth_capped) {
  AtBench b; b.hover();
  const float p0 = b.s.rate_rp_p, d0 = b.s.rate_rp_d;
  b.at.start(b.c, b.s, 1);
  for (int i = 0; i < 400000 && b.at.running(); i++) b.tick();
  CHECK(b.at.finished());
  CHECK(b.s.rate_rp_p <= 3 * p0 + 1e-4f); CHECK(b.s.rate_rp_d <= 4 * d0 + 1e-5f);
  CHECK(b.s.angle_p <= 1.5f * 3 + 1e-4f);  // rig: angle_p 4 with stiff rate gains oscillated
}

TEST(autotune_disarm_aborts) {
  AtBench b; b.hover(); const Settings before = b.s;
  b.at.start(b.c, b.s, 1);
  for (int i = 0; i < 3000; i++) b.tick();
  b.c.cmdKill(); b.tick();
  CHECK(!b.at.running()); CHECK(b.s.rate_rp_d == before.rate_rp_d);
}

TEST(autotune_rests_with_warning) {
  AtBench b; b.s.at_on_s = 10; b.s.at_off_s = 3; b.hover();
  b.at.start(b.c, b.s, 7);
  int i = 0;
  while (i < 60000 && !std::strstr(b.at.state(), "ISTIRAHAT")) { b.tick(); i++; }
  CHECK(std::strstr(b.at.state(), "ISTIRAHAT") != nullptr);
  CHECK(i >= 10000);  // runs at_on_s before the first rest
  for (int k = 0; k < 4000; k++) b.tick();  // 3 s ramp down 1300 -> 1000 at 100 us/s
  for (int m = 0; m < 4; m++) CHECK(b.out.motor_us[m] == 1000);
  CHECK(b.c.armed()); CHECK(b.at.running());
  for (int k = 0; k < 1900; k++) b.tick();  // stopped at ~3 s; at_off_s counts from there, so still resting
  for (int m = 0; m < 4; m++) CHECK(b.out.motor_us[m] == 1000);
  i = 0;
  while (i < 2000 && !std::strstr(b.at.state(), "AWAS")) { b.tick(); i++; }
  CHECK(std::strstr(b.at.state(), "AWAS") != nullptr);
  int mx = 0; bool back_to_stop = false;
  for (int k = 0; k < 3400; k++) {  // warning pulse: slow spin at idle, then stop
    b.tick();
    for (int m = 0; m < 4; m++) mx = std::max(mx, (int)b.out.motor_us[m]);
    if (mx >= 1090 && b.out.motor_us[0] <= 1001) back_to_stop = true;
  }
  CHECK(mx >= 1090 && mx < 1100); CHECK(back_to_stop);
  for (int k = 0; k < 600000 && b.at.running(); k++) b.tick();
  CHECK(b.at.finished());
}

TEST(autotune_no_rest_when_off_zero) {
  AtBench b; b.s.at_on_s = 10; b.s.at_off_s = 0; b.hover();
  b.at.start(b.c, b.s, 7);
  bool rested = false;
  for (int k = 0; k < 400000 && b.at.running(); k++) { b.tick(); if (std::strstr(b.at.state(), "ISTIRAHAT")) rested = true; }
  CHECK(!rested); CHECK(b.at.finished());
}

TEST(autotune_tolerates_motor_vibration) {
  // real rig: a 92 Hz tone survives the filters and puts single gyro samples over 10 dps while the drone is still
  AtBench b; b.s.gyro_lpf_hz = 60; b.s.dterm_lpf_hz = 30; b.s.dyn_notch_on = 0; b.c.init(b.s);
  b.rig.vib_hz = 92; b.rig.vib_amp = 25;  // filtered p99 ~15-25 dps as measured on the rig
  b.hover();
  int over = 0;
  for (int i = 0; i < 1000; i++) { b.tick(); if (std::fabs(b.c.t().gyro_f[2]) > 10 || std::fabs(b.c.t().gyro_f[0]) > 10) over++; }
  CHECK(over > 100);  // the vibration really is there
  b.at.start(b.c, b.s, 1);
  for (int i = 0; i < 400000 && b.at.running(); i++) b.tick();
  std::printf("  vibration: P %.3f D %.4f (%s)\n", b.s.rate_rp_p, b.s.rate_rp_d, b.at.state());
  CHECK(b.at.finished());
  CHECK(b.s.rate_rp_p >= 2.0f);  // noise must not read as overshoot and talk the gains down
}
