// One 1 kHz tick: gyro cal -> LPF -> dynamic notch -> AHRS -> attitude P -> rate PID -> priority mixer,
// plus arming rules and the safety disarms. Pure C++: the sketch feeds raw IMU and writes the motors.
#pragma once
#include <cstdint>
#include "sb_ahrs.h"
#include "sb_dynnotch.h"
#include "sb_filter.h"
#include "sb_mixer.h"
#include "sb_pid.h"
#include "sb_sensors.h"
#include "sb_settings.h"

namespace sb {

struct CoreIn { int16_t acc_raw[3], gyr_raw[3]; bool imu_ok; uint32_t t_us; };
struct CoreOut { uint16_t motor_us[4]; };

struct Telemetry {
  float roll, pitch, yaw_deg, gyro_raw[3], gyro_f[3], sp[3], pid[3];
  uint16_t m[4];
  float thr;
  bool armed;
  float notch_hz[2];
  uint32_t dt_max_us, bad_samples;
  const char* last_disarm;
  uint32_t t_ms;
};

class Core {
 public:
  void init(const Settings& s);
  void reconfigure(const Settings& s);  // disarmed only: filters/limits/offsets, keeps the gyro calibration
  void step(const CoreIn& in, CoreOut* out);
  bool cmdArm(char* why, int n);
  void cmdDisarm(const char* reason);
  void cmdKill() { cmdDisarm("KILL"); }
  void setThrottleTarget(float us);  // ramps at thr_ramp_us_s
  // stay armed, ramp to a level below idle where all motors get the same value and nothing is controlled
  void rest() { restAt(1000); }
  void restAt(float us) { thr_target_ = constrainf(us, 1000, s_.motor_idle_us - 1); }
  float thrTarget() const { return thr_target_; }
  void setGainsLive(const Settings& s);  // gains only, keeps the I-terms
  void setRateOverride(int axis, float dps, bool on);
  void setSessionArmLimit(float s) { arm_limit_s_ = s; }  // this arm session only (autotune); reset at arm
  const Telemetry& t() const { return t_; }
  bool armed() const { return armed_; }  // current; t().armed is as of the last step
  bool calibDone() const { return cal_.done(); }
  bool calibFailed() const { return cal_.failed(); }
  RatePid& pid(int axis) { return pid_[axis]; }
  const Ahrs& ahrs() const { return ahrs_; }
  Vec3 accUnoffset() const { return acc_unoff_; }  // for calib level
  void injectGyroForTest(float v) { inject_ = v; inject_on_ = true; }

 private:
  Settings s_{};
  Telemetry t_{};
  GyroCal cal_;
  Ahrs ahrs_;
  Pt1 glpf_[3], alpf_[3];
  DynNotch notch_;
  RatePid pid_[3];
  Vec3 last_gyro_{0, 0, 0}, acc_unoff_{0, 0, 0};
  bool imu_ok_ = false, armed_ = false, sat_ = false;
  float thr_ = 1000, thr_target_ = 1000, yaw_target_ = 0, armed_s_ = 0, arm_limit_s_ = 0;
  float ovr_[3] = {0, 0, 0};
  bool ovr_on_[3] = {false, false, false};
  uint32_t last_t_us_ = 0;
  bool have_t_ = false;
  float inject_ = 0;
  bool inject_on_ = false;
};

}  // namespace sb
