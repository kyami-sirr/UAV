// FlightCore: wires sensors, AHRS, estimator, nav and controllers into one 1 kHz step().
// Owns arming, flight modes, RC loss / pilot takeover rules, failsafe and rig-mode safety.
#pragma once
#include <cstdint>
#include "fc_ahrs.h"
#include "fc_estimator.h"
#include "fc_filter.h"
#include "fc_math.h"
#include "fc_mission.h"
#include "fc_navctrl.h"
#include "fc_pid.h"
#include "fc_rigsim.h"
#include "fc_sensors.h"
#include "fc_settings.h"
#include "fc_ubx.h"

namespace qn {

struct RcInput {
  uint16_t ch[8];  // ch[0] = CH1 ... µs
  uint32_t frame_age_ms;
};

struct CoreInputs {
  uint32_t now_us;
  bool imu_ok;
  int16_t acc_raw[3], gyr_raw[3];  // MPU9250 chip axes
  bool mag_new;
  int16_t mag_raw[3];  // AK8963 registers
  bool baro_new;
  float baro_pa;
  bool gps_new;
  GpsSolution gps;
  RcInput rc;
  float vbat;  // volts, already scaled by the HAL
};

struct CoreOutputs {
  uint16_t motor_us[4];      // physical, after rig mapping
  uint16_t motor_cmd_us[4];  // commanded (what the virtual model and telemetry use)
  bool led;
};

enum class FlightMode : uint8_t { Angle, AltHold, PosHold, Auto /*mission, rth, land, laptop takeoff*/ };
// CalibFail is kept from the plan's interface but never raised: a failed gyro calibration restarts while disarmed.
enum class DisarmReason : uint8_t { None, Stick, Command, Kill, Tilt, RigTilt, Landed, RcLostGround, CalibFail, ImuFail };
enum class CalibState : uint8_t { None, Gyro, Level, Mag };

enum FailsafeFlags : uint8_t { FS_RC = 1, FS_BAT_WARN = 2, FS_BAT_CRIT = 4 };

struct Telemetry {
  static const int EVENTS = 8, EVENT_LEN = 40;
  uint32_t t_ms;
  bool armed, flying;
  FlightMode mode;
  NavState nav_state;
  int wp_index;
  float wp_dist, hold_left;
  float roll, pitch, heading;  // deg
  float rate[3];               // dps, FRD
  Vec3 pos, vel;               // NED, m and m/s
  float alt_up, target_alt, eph;
  bool xy_valid, z_valid, home_set;
  uint16_t motor_cmd[4], motor_phys[4];
  float throttle;  // µs, mixer throttle input
  bool mix_sat;    // mixer desaturated last step (rig mode: against the physical cap)
  bool rc_ok;
  uint16_t ch5, ch6;
  uint8_t gps_sats, gps_fix;
  float gps_hacc;
  float vbat;
  float loop_dt_mean_us, loop_dt_max_us;  // last complete 1 s window
  uint32_t overruns;
  bool rig_mode;
  uint8_t failsafe;  // FailsafeFlags
  DisarmReason last_disarm;
  CalibState calib;
  // Text event ring: the newest is events[(event_seq - 1) % EVENTS]; event_seq counts every event ever logged.
  char events[EVENTS][EVENT_LEN];
  uint32_t event_seq;
};

// Rig-mode physical PWM: cmd - offset, capped at rig_pwm_max, never below 1000.
uint16_t rigPwm(float cmd_us, const Settings& s);

class FlightCore {
 public:
  void init(const Settings& s);
  void step(const CoreInputs& in, CoreOutputs* out);

  Settings& settings() { return s_; }
  Mission& mission() { return mission_; }
  const Telemetry& telem() const { return tm_; }
  bool isArmed() const { return armed_; }
  // Estimated position as lat/lon e7; false unless xy and home are valid (used by 'wp here').
  bool hereLatLon(int32_t* lat_e7, int32_t* lon_e7) const;

  bool cmdArm(char* why, int len);
  bool cmdDisarm(char* why = nullptr, int len = 0);
  bool cmdKill();
  bool cmdTakeoff(float alt_m, char* why, int len);
  bool cmdMode(FlightMode m, char* why, int len);
  bool cmdMissionStart(char* why, int len);
  bool cmdMissionPause();
  bool cmdMissionResume(char* why, int len);
  bool cmdMissionGoto(int idx, char* why, int len);
  bool cmdMissionAbort();
  bool cmdRth(char* why, int len);
  bool cmdLand(char* why, int len);
  bool cmdMotorTest(int motor /*0=all,1..4*/, int us, float seconds, char* why, int len);
  bool cmdCalib(const char* what /*"level"|"mag"|"magstop"*/, char* why, int len);

 private:
  enum class Auto : uint8_t { None, Takeoff, Nav };

  void applySettings();
  bool armCheck(char* why, int len) const;
  void doArm();
  void disarm(DisarmReason r);
  void event(const char* fmt, ...);
  bool laptopOk(char* why, int len) const;
  bool magFresh() const;  // free flight: compass sample within the last 1 s
  bool navXyOk() const;   // position usable for PosHold/nav: xy valid and (rig or fresh compass)
  void beginLaptop(Auto a);
  void endLaptop(const char* ev);
  void startFailsafe(const char* why);
  void sensors(const CoreInputs& in, float dt);
  void modeTick(const CoreInputs& in, float dt);
  void control(float dt, CoreOutputs* out);
  void fillTelem(const CoreInputs& in, const CoreOutputs& out);

  Settings s_{};
  Mission mission_;
  Telemetry tm_{};

  // modules
  Ahrs ahrs_;
  PosEstimator est_;
  RigSim rig_;
  NavFsm nav_;
  AltController alt_;
  PosController posc_;
  AxisRatePid pid_[3];
  GyroCal gcal_;
  AccLevelCal lcal_;
  MagCal mcal_;
  Pt1 gyro_lpf_[3], acc_lpf_[3];
  Biquad gyro_notch_[3];

  // sensor state
  Vec3 gyro_dps_{0, 0, 0}, acc_g_{0, 0, 0}, mag_{0, 0, 0};
  bool mag_seen_ = false, primed_ = false, imu_ok_ = false;
  uint32_t mag_ms_ = 0;      // last compass sample (core clock)
  float imu_bad_s_ = 0;      // consecutive time with no IMU data (read error or chip reset)
  bool mag_lost_ev_ = false, z_lost_ = false;
  float baro_p0_ = 0, real_baro_alt_ = 0, baro_alt_ = 0;  // baro_alt_: what the estimator gets (real or rig)
  uint32_t rig_baro_ms_ = 0;
  float vbat_ = 0;
  GpsSolution gps_{};
  uint32_t gps_good_ms_ = 0;  // last good 3D fix (core clock)
  bool gps_good_seen_ = false;
  int32_t gps_good_lat_ = 0, gps_good_lon_ = 0;
  CalibState calib_ = CalibState::None;

  // timing
  uint32_t last_us_ = 0, nav_us_ = 0;
  uint64_t clock_us_ = 0;  // own monotonic clock: now_us wraps after ~71 min
  bool started_ = false;
  uint32_t win_start_us_ = 0, win_n_ = 0, overruns_ = 0;
  float win_sum_ = 0, win_max_ = 0;

  // RC
  uint16_t ch_[8] = {1500, 1500, 1000, 1500, 1000, 1000, 1500, 1500};
  bool rc_ok_ = false;
  bool virt_rc_ = false;  // rx_enable 0 on the rig: ch_ is the still virtual RC
  uint16_t ref_[4] = {1500, 1500, 1000, 1500};  // takeover stick reference
  bool ref_valid_ = false;
  float arm_gesture_s_ = 0, disarm_gesture_s_ = 0;

  // arming / modes
  bool armed_ = false, flying_ = false, airborne_ = false;  // airborne_: latched flying, without the Auto clause
  uint8_t fs_flags_ = 0;
  DisarmReason last_disarm_ = DisarmReason::None;
  FlightMode base_mode_ = FlightMode::Angle, mode_ = FlightMode::Angle;
  bool laptop_mode_ = false;  // cmdMode override while CH6 ON
  FlightMode laptop_mode_val_ = FlightMode::Angle;
  Auto auto_ = Auto::None;
  bool failsafe_ = false;      // RC-loss / battery failsafe owns Auto until a stick takeover
  bool takeover_hold_ = false;  // hold altitude until the throttle stick is centred
  bool alt_on_ = false, pos_on_ = false, alt_rate_ = false;  // controller used last tick / alt in climb-rate mode
  float takeoff_alt_ = 0, latch_n_ = 0, latch_e_ = 0;
  float hdg_hold_ = 0;
  float thr_hi_s_ = 0, landed_s_ = 0, tilt_s_ = 0, bat_crit_s_ = 0;
  bool bat_crit_done_ = false;

  // setpoints computed in modeTick (50 Hz), used by control() at 1 kHz
  float sp_roll_ = 0, sp_pitch_ = 0, sp_yaw_rate_ = 0, thr_ = 1000;
  bool ground_idle_ = true;
  NavCmd navcmd_{};

  // outputs
  float motor_cmd_[4] = {1000, 1000, 1000, 1000};
  bool mix_sat_ = false;
  int mt_motor_ = -1, mt_us_ = 1000;
  float mt_left_s_ = 0;
};

}  // namespace qn
