#include <cmath>
#include <cstring>
#include "check.h"
#include "bench.h"
#include "sb_core.h"
using namespace sb;


struct Stats { float rms_r, rms_p, max_r, max_p; };
static Stats measure(Bench& b, int ms) {
  double sr = 0, sp = 0; float mr = 0, mp = 0;
  for (int i = 0; i < ms; i++) {
    b.tick();
    const float r = b.rig.rollDeg(), p = b.rig.pitchDeg();
    sr += r * r; sp += p * p; mr = std::fmax(mr, std::fabs(r)); mp = std::fmax(mp, std::fabs(p));
  }
  return {(float)std::sqrt(sr / ms), (float)std::sqrt(sp / ms), mr, mp};
}

TEST(hold_level_default_gains) {
  Bench b(18, 0);
  b.calibrate(); CHECK(b.arm());
  b.c.setThrottleTarget(b.s.hover_thr_us);
  b.run(5000);
  Stats st = measure(b, 5000);
  std::printf("  hold: roll rms %.2f max %.2f, pitch rms %.2f max %.2f\n", st.rms_r, st.max_r, st.rms_p, st.max_p);
  CHECK(st.rms_r < 0.5f && st.rms_p < 0.5f && st.max_r < 2.f && st.max_p < 2.f);
}

TEST(dyn_notch_locks_on_vibration) {
  Bench b; b.calibrate(); CHECK(b.arm()); b.c.setThrottleTarget(b.s.hover_thr_us);
  b.run(3000);
  CHECK_NEAR(b.c.t().notch_hz[0], 105, 5);
}

TEST(iterm_held_during_ramp) {
  Bench b(10, 0); b.calibrate(); CHECK(b.arm()); b.c.setThrottleTarget(b.s.hover_thr_us);
  float worst = 0;
  for (;;) {
    b.tick();
    if (b.c.t().thr >= b.s.hover_thr_us - 50) break;  // from this tick on the I-term is allowed
    worst = std::fmax(worst, std::fabs(b.c.pid(0).i_term));
  }
  CHECK(worst == 0);
}

TEST(tilt_disarms) {
  Bench b; b.s.tilt_disarm_deg = 15; b.c.init(b.s);  // rig stops are at 20 deg, so test with a 15 deg limit
  b.calibrate(); CHECK(b.arm()); b.c.setThrottleTarget(b.s.hover_thr_us); b.run(2000);
  b.rig.push(0, 400);  // knock it onto the stop
  for (int i = 0; i < 400 && b.c.t().armed; i++) b.tick();
  CHECK(!b.c.t().armed); CHECK(std::strcmp(b.c.t().last_disarm, "MIRING") == 0);
}

TEST(max_arm_time_disarms) {
  Bench b; b.s.max_arm_s = 10; b.c.init(b.s); b.calibrate(); CHECK(b.arm());
  b.c.setThrottleTarget(b.s.hover_thr_us);
  b.run(9990); CHECK(b.c.t().armed);
  b.run(20); CHECK(!b.c.t().armed); CHECK(std::strcmp(b.c.t().last_disarm, "WAKTU HABIS") == 0);
}

TEST(kill_any_state) {
  Bench b; b.calibrate(); CHECK(b.arm()); b.c.setThrottleTarget(b.s.hover_thr_us); b.run(1000);
  b.c.cmdKill(); b.tick();
  for (int i = 0; i < 4; i++) CHECK(b.out.motor_us[i] == 1000);
  CHECK(std::strcmp(b.c.t().last_disarm, "KILL") == 0);
}

TEST(arm_refused_without_cal) {
  Bench b; b.run(100);
  char why[64] = ""; CHECK(!b.c.cmdArm(why, sizeof why)); CHECK(std::strstr(why, "kalibrasi") != nullptr);
}

TEST(arm_refused_when_imu_failed) {
  Bench b; b.calibrate();
  CoreIn in{}; in.imu_ok = false; b.c.step(in, &b.out);
  char why[64] = ""; CHECK(!b.c.cmdArm(why, sizeof why)); CHECK(std::strstr(why, "IMU") != nullptr);
}

TEST(nan_gyro_held) {
  Bench b; b.calibrate(); CHECK(b.arm()); b.c.setThrottleTarget(b.s.hover_thr_us); b.run(2500);  // past spin-up
  b.c.injectGyroForTest(NAN); b.tick();
  for (int i = 0; i < 4; i++) CHECK(b.out.motor_us[i] >= 1100 && b.out.motor_us[i] <= 1600);
  CHECK(b.c.t().bad_samples == 1);
}

TEST(disarmed_outputs_1000) {
  Bench b; b.calibrate(); b.run(10);
  for (int i = 0; i < 4; i++) CHECK(b.out.motor_us[i] == 1000);
}

TEST(arm_spins_up_gradually) {
  Bench b; b.calibrate(); CHECK(b.arm());
  b.c.setThrottleTarget(b.s.hover_thr_us);
  b.tick();
  for (int i = 0; i < 4; i++) CHECK(b.out.motor_us[i] <= 1002);  // no jump to idle at arm
  b.run(499);
  for (int i = 0; i < 4; i++) CHECK(b.out.motor_us[i] >= 1040 && b.out.motor_us[i] <= 1060);
  int ms = 500;
  while (b.c.t().thr < b.s.hover_thr_us - 0.5f && ms < 10000) { b.tick(); ms++; }
  CHECK(ms >= 2900 && ms <= 3100);  // 1000 -> 1300 at 100 us/s
}
