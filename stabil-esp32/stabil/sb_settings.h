// Settings: one X-macro list drives the struct, defaults, name table and persistence.
#pragma once
#include <cstdint>

namespace sb {

// X(type, name, default, min, max); type is F (float), I32 (int32_t) or U8 (uint8_t).
#define SB_SETTINGS(X) \
  X(F, gyro_lpf_hz, 100, 0, 250) \
  X(F, dterm_lpf_hz, 70, 0, 200) \
  X(F, acc_lpf_hz, 15, 0, 100) \
  X(U8, dyn_notch_on, 1, 0, 1) \
  X(F, dyn_notch_min_hz, 60, 20, 200) \
  X(F, dyn_notch_max_hz, 300, 100, 450) \
  X(F, dyn_notch_q, 3, 0.5, 10) \
  X(F, ahrs_kp, 0.2, 0, 2) \
  X(F, ahrs_ki, 0.005, 0, 0.1) \
  X(F, ahrs_kp_mag, 0, 0, 2) \
  X(F, mag_decl_deg, 0, -30, 30) \
  X(F, angle_p, 3, 0, 15) \
  X(F, max_rate_rp, 200, 50, 500) \
  X(F, max_rate_y, 90, 30, 360) \
  X(F, rate_rp_p, 2, 0, 20) \
  X(F, rate_rp_i, 3, 0, 20) \
  X(F, rate_rp_d, 0.03, 0, 2) \
  X(F, rate_rp_ff, 0, 0, 1) \
  X(F, rate_y_p, 3.2, 0, 20) \
  X(F, rate_y_i, 1.5, 0, 20) \
  X(F, rate_y_d, 0, 0, 2) \
  X(F, iterm_limit, 150, 0, 400) \
  X(F, iterm_relax_dps, 15, 0, 200) \
  X(F, thrust_linear, 0.3, 0, 0.7) \
  X(F, motor_idle_us, 1100, 1000, 1300) \
  X(F, motor_max_us, 1600, 1300, 1700) \
  X(F, hover_thr_us, 1300, 1100, 1600) \
  X(F, thr_ramp_us_s, 100, 20, 300) \
  X(F, esc_rate_hz, 490, 50, 490) \
  X(F, tilt_disarm_deg, 35, 10, 60) \
  X(F, max_arm_s, 120, 10, 600) \
  X(F, link_timeout_ms, 500, 200, 2000) \
  X(F, acc_off_x, 0, -0.5, 0.5) \
  X(F, acc_off_y, 0, -0.5, 0.5) \
  X(F, acc_off_z, 0, -0.5, 0.5) \
  X(F, at_step_dps, 60, 20, 150) \
  X(F, at_step_ms, 120, 50, 300) \
  X(F, at_on_s, 30, 10, 120) \
  X(F, at_off_s, 30, 0, 120)

#define SB_T_F float
#define SB_T_I32 int32_t
#define SB_T_U8 uint8_t
struct Settings {
#define SB_FIELD(t, n, d, lo, hi) SB_T_##t n;
  SB_SETTINGS(SB_FIELD)
#undef SB_FIELD
};

void settingsDefaults(Settings* s);
int settingsCount();
const char* settingName(int i);
// Parses the whole text as a number and range-checks it; on failure writes a reason to err.
bool settingSet(Settings* s, const char* name, const char* value_text, char* err, int errlen);
bool settingGet(const Settings& s, const char* name, char* out, int outlen);
// True for settings that must not change while armed (filters, notch, ESC/motor limits, safety, calibration).
bool settingIsArmedLocked(const char* name);
uint16_t crc16ccitt(const uint8_t* data, int len);  // poly 0x1021, init 0xFFFF
// Format: 'SBS1', u8 version, u16 count, count*{u32 fnv1a(name), 4-byte value}, u16 CRC (big endian). Little endian fields.
// Returns bytes written, or 0 if cap is too small.
int settingsSerialize(const Settings& s, uint8_t* buf, int cap);
// All-or-nothing: false on bad magic/version/length/CRC leaves *s untouched.
bool settingsDeserialize(Settings* s, const uint8_t* buf, int len);

}  // namespace sb
