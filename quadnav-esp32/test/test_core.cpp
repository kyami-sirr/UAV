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

static void takeoffN(CoreRig& r, float m) {
  r.calibrate();
  CHECK(r.arm());
  char why[64] = "";
  CHECK(r.core.cmdTakeoff(m, why, sizeof why));
  r.run(500);
}

TEST(no_home_without_fix_outside_rig) {
  CoreRig r(0);
  takeoffN(r, 3);
  r.baroAlt(1.f);  // above the 0.5 m airborne latch
  r.run(500);
  CHECK(r.core.isArmed());
  CHECK(!r.t().home_set);  // no fix at arm: rig_home is not used outside rig mode
  char why[64] = "";
  CHECK(!r.core.cmdRth(why, sizeof why));
  CHECK(!r.core.cmdMissionStart(why, sizeof why));
  r.gpsFix(true);
  r.in.mag_new = true;
  r.run(100);
  CHECK(r.t().gps_fix == 3);
  CHECK(!r.t().home_set);  // a fix arriving mid-air never becomes home
  CHECK(!r.eventSeen("HOME DISET"));
  CHECK(!r.core.cmdRth(why, sizeof why));
}

TEST(home_set_on_ground_when_fix_arrives_after_arm) {
  CoreRig r(0);
  r.calibrate();
  CHECK(r.arm());
  r.run(100);
  CHECK(!r.t().home_set);
  r.gpsFix(true);
  r.run(100);
  CHECK(r.t().home_set);
  CHECK(r.eventSeen("HOME DISET"));
  CHECK_NEAR(r.t().pos.x, 0, 0.5);
}

TEST(stale_fix_is_not_used_for_home) {
  CoreRig r(0);
  r.gpsFix(true);
  r.run(20);
  r.gpsFix(false);
  r.in.gps.valid_fix = true;  // last solution still says valid, but it is 3 s old at arm
  r.calibrate();
  r.run(1000);
  CHECK(r.arm());
  r.run(5);
  CHECK(!r.t().home_set);
}

TEST(flying_latched_no_ground_idle_midair) {
  CoreRig r(0);
  takeoffN(r, 3);  // real baro is constant: the controller climbs open-loop
  r.baroAlt(0.3f);
  r.run(2000);
  r.ch(1, 1700);  // takeover: hold altitude with CH3 resting at 1000
  r.run(100);
  CHECK(r.t().mode == FlightMode::AltHold);
  // Force a throttle dip below 0.8*hover (threshold only: the AltController keeps its own copy).
  r.core.settings().hover_thr_us = 2400;
  r.run(2000);
  CHECK(r.t().flying);
  CHECK(r.core.isArmed());
  bool idle = true;
  for (int i = 0; i < 4; i++) idle &= r.out.motor_cmd_us[i] == 1100;
  CHECK(!idle);  // still under control, not flat ground idle
}

TEST(ch6_off_takes_over_mid_auto) {
  CoreRig r;
  takeoff3(r);
  CHECK(r.t().mode == FlightMode::Auto);
  r.ch(6, 1000);
  r.run(100);
  CHECK(r.t().mode != FlightMode::Auto);
  CHECK(r.eventSeen("AMBIL ALIH PILOT"));
  CHECK(r.core.isArmed());
}

TEST(rc_lost_on_ground_disarms) {
  CoreRig r;
  r.calibrate();
  CHECK(r.arm());
  r.run(100);
  r.in.rc.frame_age_ms = 600;
  r.run(50);
  CHECK(!r.core.isArmed());
  CHECK(r.t().last_disarm == DisarmReason::RcLostGround);
  CHECK(r.eventSeen("RC HILANG"));
}

TEST(rc_lost_without_position_lands_level) {
  CoreRig r(0);  // no GPS: no home, no xy
  takeoffN(r, 3);
  r.in.rc.frame_age_ms = 600;
  r.run(100);
  CHECK(r.t().mode == FlightMode::Auto);
  CHECK(r.t().nav_state == NavState::Landing);
  CHECK(r.core.isArmed());
}

TEST(tilt_over_60_disarms_outside_rig) {
  CoreRig r(0);
  r.calibrate();
  CHECK(r.arm());
  r.run(20);
  r.in.gyr_raw[1] = (int16_t)std::lround(-200 * 65.5);  // FRD x = -cy: +200 dps roll
  r.run(350);                                              // ~70 deg
  r.in.gyr_raw[1] = 0;
  r.in.acc_raw[0] = (int16_t)std::lround(std::sin(70 * DEG2RAD) * 4096);
  r.in.acc_raw[2] = (int16_t)std::lround(std::cos(70 * DEG2RAD) * 4096);
  r.run(200);
  CHECK(!r.core.isArmed());
  CHECK(r.t().last_disarm == DisarmReason::Tilt);
}

TEST(battery_crit_triggers_failsafe) {
  CoreRig r;
  takeoff3(r);
  r.in.vbat = 2.0f;  // USB bench: ignored
  r.run(6000);
  CHECK(r.t().failsafe == 0);
  CHECK(r.t().nav_state == NavState::Idle);
  r.in.vbat = 9.0f;  // below warn 10.5 and crit 9.9
  r.run(1000);
  CHECK(r.t().failsafe & FS_BAT_WARN);
  CHECK(!(r.t().failsafe & FS_BAT_CRIT));
  r.run(4500);
  CHECK(r.t().failsafe & FS_BAT_CRIT);
  CHECK(r.t().nav_state == NavState::Rth);
  CHECK(r.core.isArmed());
}

TEST(rig_mapping_on_armed_output) {
  CoreRig r;
  takeoff3(r);
  Settings s;
  settingsDefaults(&s);
  bool above = false;
  for (int i = 0; i < 4; i++) {
    above |= r.out.motor_cmd_us[i] > 1300;
    CHECK(r.out.motor_us[i] == rigPwm(r.out.motor_cmd_us[i], s));
    CHECK(r.out.motor_us[i] <= 1600);
  }
  CHECK(above);
}

TEST(rig_mixer_respects_physical_cap) {
  CoreRig r;
  takeoff3(r);
  r.ch(1, 2000);  // full roll stick: takeover, AltHold, 30 deg that the fixed attitude never reaches
  r.run(200);
  Settings s;
  settingsDefaults(&s);
  const float cap = s.rig_pwm_max + s.rig_pwm_offset;  // 1750 command = 1600 physical
  bool at_cap = false;
  for (int i = 0; i < 4; i++) {
    CHECK(r.out.motor_cmd_us[i] <= cap);
    at_cap |= r.out.motor_cmd_us[i] == cap;
    CHECK(r.out.motor_us[i] <= 1600);
  }
  CHECK(at_cap);
  CHECK(r.t().mix_sat);
  CHECK(r.t().throttle <= cap);
}

TEST(motor_test_refused_while_calibrating) {
  CoreRig r;
  r.run(100);
  char why[64] = "";
  CHECK(!r.core.cmdMotorTest(1, 1200, 1, why, sizeof why));
}

TEST(laptop_mode_cleared_on_disarm) {
  CoreRig r;
  r.calibrate();
  CHECK(r.arm());
  char why[64] = "";
  CHECK(r.core.cmdMode(FlightMode::PosHold, why, sizeof why));
  CHECK(r.core.cmdDisarm());
  r.ch(5, 1000);
  r.run(50);
  CHECK(r.t().mode == FlightMode::Angle);  // CH5, not the old laptop override
}

TEST(pilot_landing_unlatches_flying) {
  CoreRig r(0);  // constant real baro: on the ground
  r.calibrate();
  CHECK(r.arm());
  r.ch(3, 1700);  // Angle, throttle up: latches flying
  r.run(1000);
  CHECK(r.t().flying);
  r.ch(3, 1000);  // throttle down, no vertical motion: landed after 1 s
  r.run(300);
  CHECK(r.t().flying);
  r.run(1000);
  CHECK(!r.t().flying);
  for (int i = 0; i < 4; i++) CHECK(r.out.motor_cmd_us[i] == 1100);  // ground idle
  r.ch(4, 1000);  // stick disarm works again
  r.run(1100);
  CHECK(!r.core.isArmed());
  CHECK(r.t().last_disarm == DisarmReason::Stick);
}

TEST(home_uses_last_good_fix_not_latest_epoch) {
  CoreRig r(0);
  r.calibrate();
  r.gpsFix(true);  // good fix at the default lat/lon
  r.run(20);
  r.gpsFix(false);
  r.in.gps_new = true;  // one degraded epoch at 0/0 arrives after it
  r.run(1);
  r.in.gps_new = false;
  CHECK(r.arm());
  r.run(5);
  CHECK(r.t().home_set);
  r.gpsFix(true);
  r.run(50);
  CHECK_NEAR(r.t().pos.x, 0, 1.0);  // home == the good fix, not 0/0
  CHECK_NEAR(r.t().pos.y, 0, 1.0);
}

TEST(hold_above_target_low_down_is_not_landing) {
  CoreRig r(0);
  takeoffN(r, 3);
  r.baroAlt(0.f);
  r.run(2000);
  r.ch(1, 1700);  // takeover hold, CH3 resting at 1000; target = current altitude
  r.run(100);
  CHECK(r.t().mode == FlightMode::AltHold);
  r.core.settings().hover_thr_us = 2400;  // every throttle reads below hover (threshold only)
  r.baroAlt(0.45f);  // ~0.45 m above the hold target, still under the 0.5 m latch
  bool always = true;
  for (int i = 0; i < 3000; i++) { r.run(1); always &= r.t().flying; }
  CHECK(always);
  CHECK(r.core.isArmed());
}

TEST(imu_loss_while_armed_disarms) {
  CoreRig r;
  takeoff3(r);
  r.in.imu_ok = false;  // I2C read errors
  r.run(40);
  CHECK(r.core.isArmed());  // shorter than 50 ms
  r.in.imu_ok = true;
  r.run(10);
  r.in.imu_ok = false;
  r.run(60);
  CHECK(!r.core.isArmed());
  CHECK(r.t().last_disarm == DisarmReason::ImuFail);
  CHECK(r.eventSeen("IMU HILANG"));
  // a reset chip: reads succeed but every register is zero
  CoreRig z;
  z.calibrate();
  CHECK(z.arm());
  z.run(20);
  for (int i = 0; i < 3; i++) z.in.acc_raw[i] = z.in.gyr_raw[i] = 0;
  z.run(60);
  CHECK(!z.core.isArmed());
  CHECK(z.t().last_disarm == DisarmReason::ImuFail);
  CHECK(!z.arm());  // and arming is refused while it lasts
}

TEST(rate_gains_change_live_while_armed) {
  CoreRig a, b;  // identical, stepped in lockstep
  takeoff3(a);
  takeoff3(b);
  a.core.settings().rate_rp_p = 0;  // what 'set rate_rp_p 0' does mid-flight
  a.core.settings().rate_rp_d = 0;
  for (CoreRig* r : {&a, &b}) {
    r->in.gyr_raw[1] = (int16_t)std::lround(-50 * 65.5);  // +50 dps roll rate
    r->run(3);
  }
  auto roll = [](const CoreRig& r) {  // mixer: m1 + m2 - m3 - m4 = 4 * roll term
    const uint16_t* m = r.out.motor_cmd_us;
    return (m[0] + m[1] - m[2] - m[3]) / 4.f;
  };
  CHECK(std::fabs(roll(b)) > 50);
  CHECK(std::fabs(roll(a)) < 2);  // P and D now zero (harness I is zero), no re-arm needed
  CHECK(a.core.isArmed());
}

// Free flight with GPS and compass, 3 m up in PosHold.
static void freePosHold(CoreRig& r) {
  r.gpsFix(true);
  r.in.mag_new = true;
  r.calibrate();
  CHECK(r.arm());
  char why[64] = "";
  CHECK(r.core.cmdTakeoff(3, why, sizeof why));
  r.baroAlt(3.f);
  r.run(2000);
  CHECK(r.core.cmdMode(FlightMode::PosHold, why, sizeof why));
  r.run(100);
  CHECK(r.t().mode == FlightMode::PosHold);
}

TEST(free_flight_needs_compass_for_position) {
  CoreRig r(0);
  freePosHold(r);
  char why[64] = "";
  r.in.mag_new = false;  // compass dies
  r.run(1100);
  CHECK(r.t().mode == FlightMode::AltHold);
  CHECK(r.eventSeen("KOMPAS HILANG"));
  CHECK(!r.core.cmdRth(why, sizeof why));
  CHECK(std::strstr(why, "kompas") != nullptr);
  CHECK(!r.core.cmdMissionStart(why, sizeof why));
  CHECK(!r.core.cmdMode(FlightMode::PosHold, why, sizeof why));
  CHECK(!r.core.cmdTakeoff(2, why, sizeof why));
  r.in.mag_new = true;
  r.run(100);
  CHECK(r.t().mode == FlightMode::PosHold);
  CHECK(r.core.cmdRth(why, sizeof why));
  r.run(100);
  CHECK(r.t().nav_state == NavState::Rth);
  r.in.mag_new = false;  // in-flight loss during RTH: land without position hold
  r.run(1100);
  CHECK(r.t().nav_state == NavState::Landing);
  CHECK(r.core.isArmed());
}

TEST(free_flight_baro_loss_descends) {
  CoreRig r(0);
  freePosHold(r);
  r.in.baro_new = false;  // baro dies
  r.run(1600);            // estimator z times out after 1.5 s
  CHECK(!r.t().z_valid);
  CHECK(r.eventSeen("BARO HILANG"));
  Settings d;
  settingsDefaults(&d);
  CHECK_NEAR(r.t().throttle, d.hover_thr_us - 0.1f * (d.hover_thr_us - d.motor_idle_us), 0.5);
  char why[64] = "";
  CHECK(!r.core.cmdMode(FlightMode::AltHold, why, sizeof why));
  CHECK(r.core.isArmed());
}

TEST(rig_mode_ignores_compass_and_baro_gates) {
  CoreRig r;  // rig: no compass samples at all in this harness
  takeoff3(r);
  char why[64] = "";
  CHECK(r.core.cmdMode(FlightMode::PosHold, why, sizeof why));
  r.in.baro_new = false;
  r.run(2000);
  CHECK(r.t().mode == FlightMode::PosHold);
  CHECK(!r.eventSeen("BARO HILANG") && !r.eventSeen("KOMPAS HILANG"));
}

TEST(no_receiver_rig_mode_laptop_flies_alone) {
  CoreRig r;
  r.s.rx_enable = 0;
  r.core.init(r.s);
  r.in.rc.frame_age_ms = 0xFFFFFFFFu;  // no receiver frames at all
  r.in.rc.ch[2] = 1500;                // a floating PPM pin must be ignored, not read as throttle
  r.calibrate();
  char why[64] = "";
  CHECK(r.core.cmdArm(why, sizeof why));
  CHECK(r.core.cmdTakeoff(3, why, sizeof why));
  r.run(3000);
  CHECK(r.core.isArmed());
  CHECK(!r.eventSeen("RC HILANG") && !r.eventSeen("AMBIL ALIH"));
  CHECK(r.core.cmdKill());
  CHECK(!r.core.isArmed());
}

TEST(no_receiver_refused_outside_rig) {
  CoreRig r(0);
  r.s.rx_enable = 0;
  r.core.init(r.s);
  r.in.rc.frame_age_ms = 0xFFFFFFFFu;
  r.calibrate();
  char why[64] = "";
  CHECK(!r.core.cmdArm(why, sizeof why));
  CHECK(std::strstr(why, "RC") != nullptr);
}

// A 10 deg pitch on the rig; returns ((front M1+M4) - (rear M2+M3)) * sign(measured pitch):
// a correct correction pushes the raised end down, so this is negative without the flip.
static float frontMinusRear(int flip) {
  CoreRig r;
  r.s.mix_pitch_flip = (uint8_t)flip;
  r.core.init(r.s);
  takeoff3(r);
  r.in.acc_raw[1] = (int16_t)(-4096 * std::sin(0.1745f));
  r.in.acc_raw[2] = (int16_t)(4096 * std::cos(0.1745f));
  r.run(3000);
  const auto& m = r.out.motor_cmd_us;
  const float pitch = r.core.telem().pitch;
  CHECK(std::fabs(pitch) > 2);  // gyro says still, so the AHRS leans in slowly
  return ((float)m[0] + m[3] - m[1] - m[2]) * (pitch > 0 ? 1.f : -1.f);
}

TEST(mix_pitch_flip_reverses_pitch_correction) {
  const float normal = frontMinusRear(0), flipped = frontMinusRear(1);
  CHECK(normal < -20);  // nose up -> rear motors up to push the nose down
  CHECK(flipped > 20);  // M2/M3 are the real front: the correction moves to the other pair
}

TEST(no_receiver_althold_holds_altitude) {
  CoreRig r;
  r.s.rx_enable = 0;
  r.core.init(r.s);
  r.in.rc.frame_age_ms = 0xFFFFFFFFu;
  r.calibrate();
  char why[64] = "";
  CHECK(r.core.cmdArm(why, sizeof why));
  CHECK(r.core.cmdTakeoff(3, why, sizeof why));
  r.run(8000);
  CHECK(r.core.cmdMode(FlightMode::AltHold, why, sizeof why));
  r.run(20000);
  CHECK(r.core.isArmed());
  CHECK(r.t().mode == FlightMode::AltHold);
  CHECK(r.t().alt_up > 2.0f);  // a low virtual throttle would have descended and landed
}

// Largest yaw split |(M1+M3) - (M2+M4)| on a leg 20 m east of home (rig home 0,0).
static float yawSplitOnLeg(int face) {
  CoreRig r;
  r.s.nav_face_wp = (uint8_t)face;
  r.core.init(r.s);
  takeoff3(r);
  r.core.mission().clear();
  CHECK(r.core.mission().add(Wp{0, 1797, 3, WpAction::Waypoint, 0, 0}));  // ~20 m east
  char why[64] = "";
  CHECK(r.core.cmdMissionStart(why, sizeof why));
  float worst = 0;
  for (int i = 0; i < 40; i++) {
    r.run(100);
    const auto& m = r.out.motor_cmd_us;
    worst = std::fmax(worst, std::fabs((float)m[0] + m[2] - m[1] - m[3]));
  }
  return worst;
}

TEST(nav_face_wp_off_keeps_heading) {
  CHECK(yawSplitOnLeg(1) > 100);  // INAV default: yaws to face the waypoint (east, from north)
  CHECK(yawSplitOnLeg(0) < 20);   // rig: no yaw demand, the mixer keeps its authority for attitude
}
