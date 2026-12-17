// Shared FlightCore test harness: a level, still quad with valid RC, stepped at 1 kHz.
#pragma once
#include <cmath>
#include <cstring>
#include "fc_core.h"

namespace th {

struct CoreRig {
  qn::Settings s{};
  qn::FlightCore core;
  qn::CoreInputs in{};
  qn::CoreOutputs out{};
  uint32_t t_us = 0;

  explicit CoreRig(int rig_mode = 1) {
    qn::settingsDefaults(&s);
    s.rig_mode = (uint8_t)rig_mode;
    // Open loop: the attitude here never responds to the motors, so a rate I-term would only wind up
    // (it skews the virtual rig thrust). Closed-loop I behaviour is covered by the sim scenarios.
    s.rate_rp_i = 0;
    core.init(s);
    in.imu_ok = true;
    in.acc_raw[0] = in.acc_raw[1] = 0; in.acc_raw[2] = 4096;  // chip +z up = level
    for (int i = 0; i < 8; i++) in.rc.ch[i] = 1500;
    in.rc.ch[2] = 1000; in.rc.ch[4] = 1000; in.rc.ch[5] = 1000;
    in.rc.frame_age_ms = 5;
    in.vbat = 0;  // USB bench: battery checks ignored
    in.baro_new = true;  // real baro every step, constant ground pressure (used when rig_mode = 0)
    in.baro_pa = 101325.f;
  }
  // Real baro reading for an altitude (m) above the boot pressure.
  void baroAlt(float h) { in.baro_pa = 101325.f * std::pow(1.f - h / 44330.f, 1.f / 0.1903f); }
  // Real GPS: a good 3D fix at (lat, lon) arriving every step, or none.
  void gpsFix(bool on, int32_t lat = -62001234, int32_t lon = 1068166000) {
    in.gps_new = on;
    in.gps = qn::GpsSolution{};
    if (!on) return;
    in.gps.lat_e7 = lat; in.gps.lon_e7 = lon;
    in.gps.fix_type = 3; in.gps.valid_fix = true; in.gps.num_sv = 10; in.gps.hacc_m = 1.f;
  }
  bool eventSeen(const char* text) const {
    for (int i = 0; i < qn::Telemetry::EVENTS; i++)
      if (std::strstr(core.telem().events[i], text)) return true;
    return false;
  }
  void ch(int n /*1-based*/, int us) { in.rc.ch[n - 1] = (uint16_t)us; }
  void run(int ms) {
    for (int i = 0; i < ms; i++) {
      t_us += 1000;
      in.now_us = t_us;
      core.step(in, &out);
    }
  }
  // Runs until pred() holds or max_ms elapses; returns true if pred() held.
  template <class F> bool runUntil(F pred, int max_ms) {
    for (int i = 0; i < max_ms; i++) { run(1); if (pred()) return true; }
    return false;
  }
  void calibrate() { run(2200); }
  bool arm() {
    ch(6, 2000);
    run(30);  // let the core see the switch
    char why[64] = "";
    return core.cmdArm(why, sizeof why);
  }
  const qn::Telemetry& t() const { return core.telem(); }
};

}  // namespace th
