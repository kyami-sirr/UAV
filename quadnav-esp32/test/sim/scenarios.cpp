// Closed-loop scenarios: FlightCore flies the 6-DOF plant at 1 kHz with its physical outputs fed back.
// Prints one PASS/FAIL line per scenario, "SCENARIOS n/7 PASS", exits non-zero on any FAIL.
// Telemetry CSV (50 Hz) per scenario in test/out/<name>.csv. Optional argv[1]: run only that scenario.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <sys/stat.h>
#include "plant.h"

#ifndef OUT_DIR
#define OUT_DIR "out"  // the Makefile passes test/out as an absolute path
#endif

using namespace qn;
using sim::Plant;
using sim::PlantMode;

namespace {

struct Sim {
  Settings s{};
  FlightCore core;
  Plant plant;
  RcInput rc{};
  CoreOutputs out{};
  uint32_t t_us = 0;
  int stall_period_ms = 0, stall_ms = 0;  // S7: loop stall injection
  uint16_t max_phys = 0;
  long armed_ticks = 0, clipped_ticks = 0;  // rig: armed steps with a command above the physical cap
  FILE* csv = nullptr;
  std::function<void()> probe;  // per-tick metric hook

  Sim(const char* name, bool rig, int seed) {
    settingsDefaults(&s);
    s.rig_mode = rig;
    s.rig_home_lat_e7 = Plant::HOME_LAT;
    s.rig_home_lon_e7 = Plant::HOME_LON;
    core.init(s);
    plant.reset(rig ? PlantMode::BallJointRig : PlantMode::Free, seed);
    for (auto& c : rc.ch) c = 1500;
    rc.ch[2] = 1000;  // throttle low
    rc.ch[4] = 1000;  // CH5 ANGLE
    rc.ch[5] = 2000;  // CH6 laptop permission ON
    rc.frame_age_ms = 5;
    for (auto& m : out.motor_us) m = 1000;
    mkdir(OUT_DIR, 0755);
    char path[512];
    std::snprintf(path, sizeof path, "%s/%s.csv", OUT_DIR, name);
    csv = std::fopen(path, "w");
    if (csv)
      std::fprintf(csv, "t,armed,mode,nav,wp,true_n,true_e,true_alt,est_n,est_e,est_alt,target_alt,true_roll,"
                        "true_pitch,roll,pitch,heading,thr,m1,m2,m3,m4,p1,p2,p3,p4,rc_ok,disarm\n");
  }
  ~Sim() { if (csv) std::fclose(csv); }
  Sim(const Sim&) = delete;
  Sim& operator=(const Sim&) = delete;

  const Telemetry& tm() const { return core.telem(); }
  float t() const { return t_us * 1e-6f; }
  float trueAlt() const { return -plant.truePos().z; }
  void trueRP(float* r, float* p) const { float y; plant.trueAtt().toEuler(r, p, &y); *r *= RAD2DEG; *p *= RAD2DEG; }
  float distTo(float n, float e) const { Vec3 p = plant.truePos(); return std::hypot(p.x - n, p.y - e); }

  void plantMs() {
    plant.step(0.001f, out.motor_us);
    t_us += 1000;
  }
  void tick() {
    if (stall_period_ms && t_us / 1000 % stall_period_ms == 0)
      for (int i = 0; i < stall_ms; i++) plantMs();  // core stalled, ESCs keep the last outputs
    CoreInputs in = plant.sensors(t_us, rc);
    core.step(in, &out);
    for (auto m : out.motor_us) if (m > max_phys) max_phys = m;
    if (s.rig_mode && tm().armed) {
      armed_ticks++;
      bool clip = false;
      for (auto c : out.motor_cmd_us) clip |= c > s.rig_pwm_max + s.rig_pwm_offset;
      clipped_ticks += clip;
    }
    plantMs();
    if (probe) probe();
    if (csv && t_us / 1000 % 20 == 0) log();
  }
  void log() {
    const Telemetry& m = tm();
    float tr, tp;
    trueRP(&tr, &tp);
    Vec3 p = plant.truePos();
    std::fprintf(csv, "%.3f,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.1f,%.0f,"
                      "%u,%u,%u,%u,%u,%u,%u,%u,%d,%d\n",
                 t(), m.armed, (int)m.mode, (int)m.nav_state, m.wp_index, p.x, p.y, -p.z, m.pos.x, m.pos.y, m.alt_up,
                 m.target_alt, tr, tp, m.roll, m.pitch, m.heading, m.throttle, m.motor_cmd[0], m.motor_cmd[1],
                 m.motor_cmd[2], m.motor_cmd[3], m.motor_phys[0], m.motor_phys[1], m.motor_phys[2], m.motor_phys[3],
                 m.rc_ok, (int)m.last_disarm);
  }
  void run(float sec) { for (int i = 0, n = (int)(sec * 1000); i < n; i++) tick(); }
  template <class F> bool runUntil(F pred, float max_sec) {
    for (int i = 0, n = (int)(max_sec * 1000); i < n; i++) { tick(); if (pred()) return true; }
    return false;
  }
  bool ok(bool r, const char* what, const char* why) {
    if (!r) std::printf("  [%s] ditolak: %s\n", what, why);
    return r;
  }
  bool arm() { char w[64] = ""; return ok(core.cmdArm(w, sizeof w), "arm", w); }
  bool takeoff(float a) { char w[64] = ""; return ok(core.cmdTakeoff(a, w, sizeof w), "takeoff", w); }
  bool land() { char w[64] = ""; return ok(core.cmdLand(w, sizeof w), "land", w); }
  bool missionStart() { char w[64] = ""; return ok(core.cmdMissionStart(w, sizeof w), "mission start", w); }
  void addWp(float n, float e, float alt, WpAction a = WpAction::Waypoint, float param = 0) {
    Wp w{};
    geoFromNE(plant.home(), n, e, &w.lat_e7, &w.lon_e7);
    w.alt_m = alt; w.action = a; w.param = param;
    core.mission().add(w);
  }
};

int g_pass = 0, g_total = 0;
void report(const char* name, bool pass, const char* metrics) {
  g_total++;
  if (pass) g_pass++;
  std::printf("%s %-24s %s\n", pass ? "PASS" : "FAIL", name, metrics);
}

// ---------------- S1 / S7: takeoff, hold, land ----------------
void takeoffHoldLand(const char* name, int stall_period_ms) {
  Sim m(name, false, 1);
  m.run(3);  // gyro calibration, GPS fix
  m.stall_period_ms = stall_period_ms; m.stall_ms = 40;
  bool armed = m.arm() && m.takeoff(5);
  Vec3 p0 = m.plant.truePos();
  float drift = 0, alt_err = 0;
  bool settled = false;
  m.probe = [&] {
    drift = std::fmax(drift, m.distTo(p0.x, p0.y));
    if (settled) alt_err = std::fmax(alt_err, std::fabs(m.trueAlt() - 5.f));
  };
  bool reached = armed && m.runUntil([&] { return m.trueAlt() >= 4.5f; }, 15);
  float t_reach = m.t();
  m.run(3);  // settle
  settled = true;
  m.run(17);  // hold 20 s total
  settled = false;
  bool landing = reached && m.land();
  bool disarmed = landing && m.runUntil([&] { return !m.tm().armed; }, 40);
  bool landed = disarmed && m.tm().last_disarm == DisarmReason::Landed;
  char buf[200];
  std::snprintf(buf, sizeof buf, "reach=%.1fs alt_err=%.2fm(<0.5) drift=%.2fm(<1.5) disarm=%s@%.1fs overruns=%u",
                t_reach, alt_err, drift, landed ? "Landed" : "NO", m.t(), m.tm().overruns);
  report(name, reached && alt_err < 0.5f && drift < 1.5f && landed, buf);
}

// ---------------- S2 / S3 / S4: square mission ----------------
// 4 WPs on a 20 m square at 5 m, then a HOLD 10 s at the square centre (last WP: holds forever).
const float kSq[5][2] = {{20, 0}, {20, 20}, {0, 20}, {0, 0}, {10, 10}};

void squareMission(const char* name, Vec3 wind, bool rc_lost) {
  Sim m(name, false, rc_lost ? 4 : (wind.x != 0 ? 3 : 2));
  m.plant.wind = wind;
  for (int i = 0; i < 4; i++) m.addWp(kSq[i][0], kSq[i][1], 5);
  m.addWp(kSq[4][0], kSq[4][1], 5, WpAction::Hold, 10);
  m.run(3);
  bool ok = m.arm() && m.takeoff(5) && m.runUntil([&] { return m.trueAlt() >= 4.5f; }, 15);
  m.run(3);
  ok = ok && m.missionStart();
  float min_d[5] = {1e9, 1e9, 1e9, 1e9, 1e9}, tilt = 0, hold_s = 0, hold_drift = 0;
  bool in_forever = false, rth_seen = false, home_seen = false;
  float t_lost = -1, t_rth = -1;
  m.probe = [&] {
    for (int i = 0; i < 5; i++) min_d[i] = std::fmin(min_d[i], m.distTo(kSq[i][0], kSq[i][1]));
    if (m.tm().armed) tilt = std::fmax(tilt, m.plant.tiltDeg());
    if (m.tm().nav_state == NavState::Holding) hold_s += 0.001f;
    if (in_forever) hold_drift = std::fmax(hold_drift, m.distTo(kSq[4][0], kSq[4][1]));
    if (rc_lost && t_lost < 0 && m.tm().wp_index >= 2) {  // WP2 reached: receiver failsafe values
      m.rc.ch[2] = 900; m.rc.ch[5] = 1000; t_lost = m.t();
    }
    if (t_lost >= 0 && t_rth < 0 && m.tm().nav_state == NavState::Rth) { t_rth = m.t(); rth_seen = true; }
    if (rth_seen && m.distTo(0, 0) < m.s.wp_radius) home_seen = true;
  };
  char buf[300];
  if (!rc_lost) {
    ok = ok && m.runUntil([&] { return m.tm().nav_state == NavState::HoldForever; }, 120);
    float t_hf = m.t();
    in_forever = true;
    m.run(20);
    bool all = true;
    for (float d : min_d) all = all && d <= m.s.wp_radius;
    bool still = m.tm().armed && m.tm().nav_state == NavState::HoldForever;
    std::snprintf(buf, sizeof buf,
                  "minWPdist=%.1f/%.1f/%.1f/%.1f/%.1f(<=%.1f) tilt=%.1fdeg(<=25) hold=%.2fs(10+-0.5) final=%.2fm(<1.5) "
                  "done@%.0fs",
                  min_d[0], min_d[1], min_d[2], min_d[3], min_d[4], m.s.wp_radius, tilt, hold_s, hold_drift, t_hf);
    bool pass = ok && still && all && hold_drift < 1.5f;
    if (wind.x == 0 && wind.y == 0) pass = pass && tilt <= 25.f && std::fabs(hold_s - 10.f) <= 0.5f;
    report(name, pass, buf);
  } else {
    bool disarmed = ok && m.runUntil([&] { return !m.tm().armed; }, 150);
    bool landed = disarmed && m.tm().last_disarm == DisarmReason::Landed;
    float rth_delay = t_rth >= 0 ? t_rth - t_lost : -1;
    Vec3 p = m.plant.truePos();
    std::snprintf(buf, sizeof buf, "rth_after=%.2fs(<=0.6) home=%s touchdown=(%.1f,%.1f) disarm=%s@%.0fs",
                  rth_delay, home_seen ? "yes" : "NO", p.x, p.y, landed ? "Landed" : "NO", m.t());
    report(name, t_lost >= 0 && rth_seen && rth_delay <= 0.6f && home_seen && landed, buf);
  }
}

// ---------------- S5: rig attitude steps ----------------
void rigAttitudeHold() {
  const char* name = "rig_attitude_hold";
  Sim m(name, true, 5);
  m.run(3);
  bool ok = m.arm();
  m.rc.ch[2] = 1500;  // manual throttle in ANGLE
  m.run(0.5);
  m.plant.held = false;  // hand off the frame
  m.run(2);
  // stick deflection for 10 deg: stick() = (d - 20) / 480, angle = stick * max_angle
  const int d10 = 20 + (int)std::lround(10.f / m.s.max_angle * 480.f);
  struct Step { int axis; float target; };
  const Step steps[] = {{0, 10}, {0, -10}, {0, 0}, {1, 10}, {1, -10}, {1, 0}};
  float worst_os = 0, worst_settle = 0;
  float prev[2] = {0, 0};
  for (const Step& st : steps) {
    float from = prev[st.axis], size = std::fabs(st.target - from), dir = st.target > from ? 1.f : -1.f;
    // pitch: stick forward = nose down, so ch2 = 1500 - deflection for nose up
    int us = 1500 + (int)std::lround(st.target / 10.f * d10) * (st.axis == 0 ? 1 : -1);
    m.rc.ch[st.axis] = (uint16_t)us;
    float peak = 0, last_out = 0, t0 = m.t();
    m.probe = [&] {
      float r, p;
      m.trueRP(&r, &p);
      float a = st.axis == 0 ? r : p;
      peak = std::fmax(peak, (a - from) * dir - size);
      if (std::fabs(a - st.target) > 0.05f * size) last_out = m.t() - t0;
    };
    m.run(3);
    worst_os = std::fmax(worst_os, peak / size);
    worst_settle = std::fmax(worst_settle, last_out);
    prev[st.axis] = st.target;
  }
  m.probe = nullptr;
  bool armed = m.tm().armed;
  char buf[200];
  std::snprintf(buf, sizeof buf, "overshoot=%.0f%%(<30) settle=%.2fs(<1.5, 5%% band) stops=%s armed=%d", worst_os * 100,
                worst_settle, m.plant.hit_stop ? "HIT" : "no", armed);
  report(name, ok && armed && worst_os < 0.3f && worst_settle < 1.5f && !m.plant.hit_stop, buf);
}

// ---------------- S6: virtual mission on the rig ----------------
void rigVirtualMission() {
  const char* name = "rig_virtual_mission";
  Sim m(name, true, 6);
  // 3 WPs 15 m apart, then a HOLD 5 s back at home (a 15 m square)
  const float wp[4][2] = {{15, 0}, {15, 15}, {0, 15}, {0, 0}};
  for (int i = 0; i < 3; i++) m.addWp(wp[i][0], wp[i][1], 3);
  m.addWp(wp[3][0], wp[3][1], 3, WpAction::Hold, 5);
  m.run(3);
  bool ok = m.arm() && m.takeoff(3);
  m.plant.held = false;
  float tilt = 0, min_d[4] = {1e9, 1e9, 1e9, 1e9};
  m.probe = [&] {
    tilt = std::fmax(tilt, m.plant.tiltDeg());
    Vec3 p = m.tm().pos;  // the virtual (estimated) position
    for (int i = 0; i < 4; i++) min_d[i] = std::fmin(min_d[i], std::hypot(p.x - wp[i][0], p.y - wp[i][1]));
  };
  ok = ok && m.runUntil([&] { return m.tm().alt_up >= 2.7f; }, 15);
  m.run(3);
  ok = ok && m.missionStart() && m.runUntil([&] { return m.tm().nav_state == NavState::HoldForever; }, 120);
  m.run(5);
  bool all = true;
  for (float d : min_d) all = all && d <= m.s.wp_radius;
  float clipped = m.armed_ticks ? (float)m.clipped_ticks / (float)m.armed_ticks : 1.f;
  char buf[260];
  std::snprintf(buf, sizeof buf,
                "minWPdist=%.1f/%.1f/%.1f/%.1f(<=%.1f) rig_tilt=%.1fdeg(<=30) clipped=%.2f%%(=0) max_phys=%u(<=1600) "
                "armed=%d",
                min_d[0], min_d[1], min_d[2], min_d[3], m.s.wp_radius, tilt, clipped * 100, m.max_phys, m.tm().armed);
  report(name, ok && all && tilt <= 30.f && m.clipped_ticks == 0 && m.max_phys <= 1600 && m.tm().armed, buf);
}

}  // namespace

int main(int argc, char** argv) {
  const char* only = argc > 1 ? argv[1] : nullptr;
  auto want = [&](const char* n) { return !only || std::strcmp(only, n) == 0; };
  if (want("free_takeoff_hold_land")) takeoffHoldLand("free_takeoff_hold_land", 0);
  if (want("free_square_mission")) squareMission("free_square_mission", {0, 0, 0}, false);
  if (want("free_square_wind")) squareMission("free_square_wind", {1.41421356f, 1.41421356f, 0}, false);
  if (want("free_rc_lost_rth")) squareMission("free_rc_lost_rth", {0, 0, 0}, true);
  if (want("rig_attitude_hold")) rigAttitudeHold();
  if (want("rig_virtual_mission")) rigVirtualMission();
  if (want("stall_robustness")) takeoffHoldLand("stall_robustness", 2000);
  std::printf("SCENARIOS %d/%d PASS\n", g_pass, g_total);
  return g_pass == g_total && g_total > 0 ? 0 : 1;
}
