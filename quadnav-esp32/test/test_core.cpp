#include <cmath>
#include <cstring>
#include "check.h"
#include "core_helpers.h"

using namespace qn;
using th::CoreRig;

TEST(calibrates_then_allows_arm) {
  CoreRig r;
  r.run(10);
  CHECK(r.out.led);  // solid while calibrating
  CHECK(r.t().calib == CalibState::Gyro);
  char why[64] = "";
  CHECK(!r.core.cmdArm(why, sizeof why));
  CHECK(std::strstr(why, "CH6") != nullptr);
  r.ch(6, 2000);
  r.run(5);
  CHECK(!r.core.cmdArm(why, sizeof why));  // still calibrating
  r.calibrate();
  CHECK(r.t().calib == CalibState::None);
  CHECK(r.core.cmdArm(why, sizeof why));
  CHECK(r.core.isArmed());
  r.run(5);
  CHECK(r.t().armed);
  CHECK(r.t().home_set);
}

TEST(arm_refused_without_rc) {
  CoreRig r;
  r.calibrate();
  r.in.rc.frame_age_ms = 600;
  r.run(5);
  CHECK(!r.arm());
  CHECK(!r.t().rc_ok);
  r.in.rc.frame_age_ms = 5;
  r.ch(3, 1300);  // throttle not low
  r.run(5);
  CHECK(!r.arm());
  r.ch(3, 1000);
  r.run(5);
  CHECK(r.arm());
}

TEST(stick_arm_and_disarm_gestures) {
  CoreRig r;
  r.calibrate();
  r.ch(4, 2000);
  r.run(500);
  CHECK(!r.core.isArmed());
  r.run(600);
  CHECK(r.core.isArmed());
  r.ch(4, 1500);
  r.run(100);
  r.ch(4, 1000);
  r.run(500);
  CHECK(r.core.isArmed());
  r.run(600);
  CHECK(!r.core.isArmed());
  CHECK(r.t().last_disarm == DisarmReason::Stick);
}

static void takeoff3(CoreRig& r) {
  r.calibrate();
  CHECK(r.arm());
  char why[64] = "";
  bool ok = r.core.cmdTakeoff(3, why, sizeof why);
  if (!ok) std::printf("  takeoff refused: %s\n", why);
  CHECK(ok);
  CHECK(r.runUntil([&] { return r.t().alt_up > 2.7f; }, 20000));
  r.run(3000);  // settle
}

TEST(rc_failsafe_values_trigger_rc_lost) {
  CoreRig r;
  takeoff3(r);
  CHECK(r.t().mode == FlightMode::Auto);
  CHECK(r.t().rc_ok);
  r.ch(3, 900);  // receiver failsafe values, frames still valid
  r.ch(6, 1000);
  r.run(100);
  CHECK(!r.t().rc_ok);
  CHECK(r.t().mode == FlightMode::Auto);
  CHECK(r.t().nav_state == NavState::Rth || r.t().nav_state == NavState::Landing);
  CHECK(r.t().failsafe & FS_RC);
  CHECK(r.core.isArmed());
  r.run(3000);
  CHECK(r.core.isArmed());  // never disarm mid-air
  CHECK(r.t().alt_up > 1.5f);
  // RC comes back with the pilot's switches unchanged: failsafe stays until a stick moves.
  r.ch(3, 1000);
  r.run(200);
  CHECK(r.t().rc_ok);
  CHECK(r.t().mode == FlightMode::Auto);
  r.ch(2, 1300);
  r.run(100);
  CHECK(r.t().mode != FlightMode::Auto);
  CHECK(r.core.isArmed());
}

TEST(takeover_holds_altitude_until_throttle_centered) {
  CoreRig r;
  takeoff3(r);  // CH3 rests at 1000 the whole time
  CHECK(r.t().mode == FlightMode::Auto);
  CHECK(r.core.isArmed());
  float alt0 = r.t().alt_up;
  r.ch(1, 1700);
  r.run(100);
  CHECK(r.t().mode == FlightMode::AltHold);
  CHECK_NEAR(r.t().target_alt, alt0, 0.5);
  bool found = false;
  for (int i = 0; i < Telemetry::EVENTS; i++) found |= std::strstr(r.t().events[i], "AMBIL ALIH PILOT") != nullptr;
  CHECK(found);
  r.run(3000);
  CHECK(r.t().mode == FlightMode::AltHold);
  CHECK_NEAR(r.t().alt_up, alt0, 0.6);  // throttle stick at 1000 does not make it descend
  r.ch(3, 1500);
  r.run(100);
  CHECK(r.t().mode == FlightMode::Angle);  // CH5 = Angle applies now
}

TEST(rig_pwm_mapping) {
  Settings s;
  settingsDefaults(&s);
  CHECK(rigPwm(1700, s) == 1550);
  CHECK(rigPwm(1900, s) == 1600);
  CHECK(rigPwm(1000, s) == 1000);
  CHECK(rigPwm(1100, s) == 1000);
  // and through the core: idle 1100 on the ground reaches the rig as 1000
  CoreRig r;
  r.calibrate();
  CHECK(r.arm());
  r.run(20);
  for (int i = 0; i < 4; i++) {
    CHECK(r.out.motor_cmd_us[i] == 1100);
    CHECK(r.out.motor_us[i] == 1000);
  }
}

TEST(rig_tilt_disarms) {
  CoreRig r;
  r.calibrate();
  CHECK(r.arm());
  r.run(20);
  // 40 deg roll, right side down: FRD acc (0, -sin40, -cos40) g
  r.in.acc_raw[0] = (int16_t)std::lround(std::sin(40 * DEG2RAD) * 4096);
  r.in.acc_raw[2] = (int16_t)std::lround(std::cos(40 * DEG2RAD) * 4096);
  r.run(60);
  CHECK(r.core.isArmed());  // shorter than 0.1 s over the limit
  r.run(140);
  CHECK(!r.core.isArmed());
  CHECK(r.t().last_disarm == DisarmReason::RigTilt);
}

TEST(motor_test_rules) {
  CoreRig r;
  r.calibrate();
  CHECK(r.arm());
  char why[64] = "";
  CHECK(!r.core.cmdMotorTest(1, 1200, 1, why, sizeof why));
  CHECK(r.core.cmdDisarm());
  r.in.rc.frame_age_ms = 600;
  r.run(5);
  CHECK(!r.core.cmdMotorTest(1, 1200, 1, why, sizeof why));  // RC invalid
  r.in.rc.frame_age_ms = 5;
  r.run(5);
  CHECK(r.core.cmdMotorTest(1, 1500, 0.5f, why, sizeof why));
  r.run(10);
  CHECK(r.out.motor_us[0] == 1300);  // clamped, no rig offset
  CHECK(r.out.motor_cmd_us[0] == 1300);
  for (int i = 1; i < 4; i++) CHECK(r.out.motor_us[i] == 1000);
  r.run(600);
  CHECK(r.out.motor_us[0] == 1000);
  CHECK(r.core.cmdMotorTest(0, 1200, 30, why, sizeof why));  // duration capped at 5 s
  r.run(4900);
  for (int i = 0; i < 4; i++) CHECK(r.out.motor_us[i] == 1200);
  r.run(200);
  for (int i = 0; i < 4; i++) CHECK(r.out.motor_us[i] == 1000);
}

TEST(kill_is_immediate) {
  CoreRig r;
  takeoff3(r);
  bool spinning = false;
  for (int i = 0; i < 4; i++) spinning |= r.out.motor_cmd_us[i] > 1300;
  CHECK(spinning);
  CHECK(r.core.cmdKill());
  r.run(1);
  for (int i = 0; i < 4; i++) {
    CHECK(r.out.motor_us[i] == 1000);
    CHECK(r.out.motor_cmd_us[i] == 1000);
  }
  CHECK(!r.core.isArmed());
  CHECK(r.t().last_disarm == DisarmReason::Kill);
}
