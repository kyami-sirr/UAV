// Settings: one X-macro list drives the struct, defaults, name table and persistence.
#pragma once
#include <cstdint>

namespace qn {

// X(type, name, default, min, max); type is F (float), I32 (int32_t) or U8 (uint8_t).
#define QN_SETTINGS(X) \
  X(I32, looptime_us, 1000, 500, 2000) \
  X(F, gyro_lpf_hz, 60, 0, 250) \
  X(F, gyro_notch_hz, 0, 0, 400) \
  X(F, gyro_notch_q, 3, 0.5, 10) \
  X(F, dterm_lpf_hz, 50, 0, 200) \
  X(F, acc_lpf_hz, 15, 0, 100) \
  X(F, ahrs_kp, 0.2, 0, 2) \
  X(F, ahrs_ki, 0.005, 0, 0.1) \
  X(F, ahrs_kp_mag, 0.2, 0, 2) \
  X(F, mag_decl_deg, 0, -30, 30) \
  X(F, angle_p, 4.2, 0, 15) \
  X(F, max_angle, 30, 10, 45) \
  X(F, max_rate_rp, 200, 50, 500) \
  X(F, max_yaw_rate, 150, 30, 360) \
  X(F, rate_rp_p, 3.8, 0, 20) \
  X(F, rate_rp_i, 8, 0, 10) \
  X(F, rate_rp_d, 0.06, 0, 2) \
  X(F, rate_y_p, 3.2, 0, 20) \
  X(F, rate_y_i, 1.5, 0, 10) \
  X(F, rate_y_d, 0, 0, 2) \
  X(F, pid_sum_limit, 400, 100, 500) \
  X(F, iterm_limit, 200, 0, 400) \
  X(F, motor_idle_us, 1100, 1000, 1300) \
  X(F, motor_max_us, 2000, 1500, 2000) \
  X(F, throttle_max_us, 1850, 1300, 2000) \
  X(F, esc_rate_hz, 400, 50, 490) \
  X(F, hover_thr_us, 1540, 1200, 1800) \
  X(F, alt_p, 0.5, 0, 3) \
  X(F, vz_p, 120, 0, 500) \
  X(F, vz_i, 40, 0, 300) \
  X(F, vz_d, 5, 0, 100) \
  X(F, max_climb, 1.5, 0.2, 5) \
  X(F, max_descent, 1.0, 0.2, 3) \
  X(F, land_speed, 0.5, 0.2, 2) \
  X(F, pos_p, 0.65, 0, 3) \
  X(F, vel_p, 2.0, 0, 10) \
  X(F, vel_i, 0.15, 0, 2) \
  X(F, vel_d, 1.0, 0, 5) \
  X(F, vel_d_lpf_hz, 2, 0.5, 20) \
  X(F, nav_max_bank, 20, 5, 35) \
  X(F, nav_speed, 2.0, 0.3, 8) \
  X(U8, nav_face_wp, 1, 0, 1) \
  X(F, nav_climb, 1.0, 0.2, 3) \
  X(F, wp_radius, 2.0, 0.5, 10) \
  X(F, wp_max_dist, 500, 10, 2000) \
  X(F, rth_alt, 10, 2, 60) \
  X(U8, rth_land, 1, 0, 1) \
  X(F, w_xy_gps_p, 1.0, 0, 5) \
  X(F, w_xy_gps_v, 2.0, 0, 10) \
  X(F, w_z_baro_p, 0.35, 0, 5) \
  X(F, w_acc_bias, 0.01, 0, 0.1) \
  X(F, gps_min_sats, 6, 4, 12) \
  X(F, max_eph, 3.0, 0.5, 20) \
  X(F, rx_failsafe_us, 950, 800, 1000) \
  X(U8, rx_enable, 1, 0, 1) \
  X(U8, mix_pitch_flip, 0, 0, 1) \
  X(F, rc_timeout_ms, 500, 100, 2000) \
  X(F, bat_scale, 1.0, 0.5, 1.5) \
  X(F, bat_warn_v, 10.5, 6, 13) \
  X(F, bat_crit_v, 9.9, 6, 13) \
  X(F, max_tilt_disarm, 60, 30, 90) \
  X(F, acc_off_x, 0, -0.5, 0.5) \
  X(F, acc_off_y, 0, -0.5, 0.5) \
  X(F, acc_off_z, 0, -0.5, 0.5) \
  X(F, gyro_off_x, 0, -20, 20) \
  X(F, gyro_off_y, 0, -20, 20) \
  X(F, gyro_off_z, 0, -20, 20) \
  X(F, mag_bias_x, -136.79, -2000, 2000) \
  X(F, mag_bias_y, 442.25, -2000, 2000) \
  X(F, mag_bias_z, 55.97, -2000, 2000) \
  X(F, mag_scale_x, 1.0016, 0.5, 2) \
  X(F, mag_scale_y, 0.9838, 0.5, 2) \
  X(F, mag_scale_z, 1.0150, 0.5, 2) \
  X(F, mag_dev_sin2, 0.63, -15, 15) \
  X(F, mag_dev_cos2, -3.25, -15, 15) \
  X(U8, rig_mode, 1, 0, 1) \
  X(F, rig_pwm_max, 1600, 1100, 2000) \
  X(F, rig_pwm_offset, 150, 0, 400) \
  X(F, rig_tilt_max, 35, 10, 60) \
  X(U8, rig_acc_inject, 1, 0, 1) \
  X(F, rig_wind_n, 0, -8, 8) \
  X(F, rig_wind_e, 0, -8, 8) \
  X(I32, rig_home_lat_e7, 0, -2147483648, 2147483647) \
  X(I32, rig_home_lon_e7, 0, -2147483648, 2147483647)

#define QN_T_F float
#define QN_T_I32 int32_t
#define QN_T_U8 uint8_t
struct Settings {
#define QN_FIELD(t, n, d, lo, hi) QN_T_##t n;
  QN_SETTINGS(QN_FIELD)
#undef QN_FIELD
};

void settingsDefaults(Settings* s);
int settingsCount();
const char* settingName(int i);
// Parses the whole text as a number and range-checks it; on failure writes a reason to err.
bool settingSet(Settings* s, const char* name, const char* value_text, char* err, int errlen);
bool settingGet(const Settings& s, const char* name, char* out, int outlen);
// True for settings that must not change while armed (rig_mode, looptime, ESC rate, calibration, rig/tilt limits).
bool settingIsArmedLocked(const char* name);
// True for settings that take effect only at the next arm (filters, alt/pos controller, estimator weights).
bool settingAppliesAtArm(const char* name);

uint16_t crc16ccitt(const uint8_t* data, int len);  // poly 0x1021, init 0xFFFF
// Format: 'QNS1', u8 version, u16 count, count*{u32 fnv1a(name), 4-byte value}, u16 CRC (big endian). Little endian fields.
// Returns bytes written, or 0 if cap is too small.
int settingsSerialize(const Settings& s, uint8_t* buf, int cap);
// All-or-nothing: false on bad magic/version/length/CRC leaves *s untouched.
bool settingsDeserialize(Settings* s, const uint8_t* buf, int len);

}  // namespace qn
