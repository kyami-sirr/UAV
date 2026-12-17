#include "fc_settings.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cerrno>
#include <cmath>
#include <cstddef>

namespace qn {

namespace {
enum Type : uint8_t { T_F, T_I32, T_U8 };
struct Entry { const char* name; Type type; uint16_t off; double def, lo, hi; uint32_t hash; };

constexpr uint32_t fnv1a(const char* s) {
  uint32_t h = 2166136261u;
  for (; *s; ++s) h = (h ^ (uint8_t)*s) * 16777619u;
  return h;
}

const Entry kTable[] = {
#define QN_ROW(t, n, d, lo, hi) {#n, T_##t, (uint16_t)offsetof(Settings, n), d, lo, hi, fnv1a(#n)},
    QN_SETTINGS(QN_ROW)
#undef QN_ROW
};
constexpr int kCount = (int)(sizeof(kTable) / sizeof(kTable[0]));

const Entry* find(const char* name) {
  for (const Entry& e : kTable)
    if (std::strcmp(e.name, name) == 0) return &e;
  return nullptr;
}

double load(const Settings& s, const Entry& e) {
  const uint8_t* p = (const uint8_t*)&s + e.off;
  if (e.type == T_F) { float v; std::memcpy(&v, p, 4); return v; }
  if (e.type == T_I32) { int32_t v; std::memcpy(&v, p, 4); return v; }
  return *p;
}

void store(Settings* s, const Entry& e, double v) {
  uint8_t* p = (uint8_t*)s + e.off;
  if (e.type == T_F) { float f = (float)v; std::memcpy(p, &f, 4); }
  else if (e.type == T_I32) { int32_t i = (int32_t)v; std::memcpy(p, &i, 4); }
  else *p = (uint8_t)v;
}

// Range check in the stored representation, so a float stored at exactly max still passes.
bool inRange(const Entry& e, double v) {
  if (e.type == T_F) {
    float f = (float)v;
    return f >= (float)e.lo && f <= (float)e.hi;  // NaN fails
  }
  return v >= e.lo && v <= e.hi;
}

bool persisted(const Entry& e) { return std::strncmp(e.name, "gyro_off_", 9) != 0; }
}  // namespace

void settingsDefaults(Settings* s) {
  std::memset(s, 0, sizeof(*s));
  for (const Entry& e : kTable) store(s, e, e.def);
}

int settingsCount() { return kCount; }
const char* settingName(int i) { return (i >= 0 && i < kCount) ? kTable[i].name : nullptr; }

bool settingSet(Settings* s, const char* name, const char* text, char* err, int errlen) {
  const Entry* e = find(name);
  if (!e) {
    if (err && errlen > 0) std::snprintf(err, errlen, "unknown setting %s", name);
    return false;
  }
  char* end = nullptr;
  errno = 0;
  double v;
  if (e->type == T_F) v = std::strtod(text, &end);
  else v = (double)std::strtoll(text, &end, 10);
  while (end && *end && std::isspace((unsigned char)*end)) ++end;
  if (!end || end == text || *end || errno || !std::isfinite(v)) {
    if (err && errlen > 0) std::snprintf(err, errlen, "bad value for %s", name);
    return false;
  }
  if (!inRange(*e, v)) {
    if (err && errlen > 0)
      std::snprintf(err, errlen, e->type == T_F ? "%s out of range [%g, %g]" : "%s out of range [%.0f, %.0f]",
                    name, e->lo, e->hi);
    return false;
  }
  store(s, *e, v);
  return true;
}

bool settingGet(const Settings& s, const char* name, char* out, int outlen) {
  const Entry* e = find(name);
  if (!e || outlen <= 0) return false;
  double v = load(s, *e);
  if (e->type == T_F) std::snprintf(out, outlen, "%.7g", v);
  else std::snprintf(out, outlen, "%ld", (long)v);
  return true;
}

bool settingIsArmedLocked(const char* name) {
  static const char* const kExact[] = {"rig_mode", "rx_enable", "mix_pitch_flip", "looptime_us", "esc_rate_hz", "rig_pwm_max", "rig_pwm_offset",
                                       "rig_tilt_max", "max_tilt_disarm"};
  static const char* const kPrefix[] = {"acc_off_", "gyro_off_", "mag_bias_", "mag_scale_", "mag_dev_"};
  for (const char* n : kExact) if (std::strcmp(name, n) == 0) return true;
  for (const char* p : kPrefix) if (std::strncmp(name, p, std::strlen(p)) == 0) return true;
  return false;
}

bool settingAppliesAtArm(const char* name) {
  // copied into filters/controllers/estimator by FlightCore::applySettings (some also read live: the copy wins)
  static const char* const kExact[] = {"gyro_lpf_hz", "gyro_notch_hz", "gyro_notch_q", "dterm_lpf_hz", "acc_lpf_hz",
                                       "pid_sum_limit", "iterm_limit", "alt_p", "max_climb", "max_descent",
                                       "hover_thr_us", "motor_idle_us", "motor_max_us", "throttle_max_us", "pos_p",
                                       "nav_max_bank", "gps_min_sats", "max_eph", "rig_wind_n", "rig_wind_e",
                                       "rig_home_lat_e7", "rig_home_lon_e7"};
  static const char* const kPrefix[] = {"vz_", "vel_", "w_"};
  for (const char* n : kExact) if (std::strcmp(name, n) == 0) return true;
  for (const char* p : kPrefix) if (std::strncmp(name, p, std::strlen(p)) == 0) return true;
  return false;
}

uint16_t crc16ccitt(const uint8_t* data, int len) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

namespace {
constexpr int kHeader = 7, kEntry = 8;
void put32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = v >> (8 * i); }
uint32_t get32(const uint8_t* p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
}  // namespace

int settingsSerialize(const Settings& s, uint8_t* buf, int cap) {
  int count = 0;
  for (const Entry& e : kTable) count += persisted(e);
  int n = kHeader + count * kEntry + 2;
  if (cap < n) return 0;
  std::memcpy(buf, "QNS1", 4);
  buf[4] = 1;
  buf[5] = count & 0xFF;
  buf[6] = count >> 8;
  uint8_t* p = buf + kHeader;
  for (const Entry& e : kTable) {
    if (!persisted(e)) continue;
    put32(p, e.hash);
    if (e.type == T_F) { float f = (float)load(s, e); std::memcpy(p + 4, &f, 4); }
    else put32(p + 4, (uint32_t)(int32_t)load(s, e));
    p += kEntry;
  }
  uint16_t crc = crc16ccitt(buf, n - 2);
  buf[n - 2] = crc >> 8;
  buf[n - 1] = crc & 0xFF;
  return n;
}

bool settingsDeserialize(Settings* s, const uint8_t* buf, int len) {
  if (len < kHeader + 2 || std::memcmp(buf, "QNS1", 4) != 0 || buf[4] != 1) return false;
  int count = buf[5] | buf[6] << 8;
  if (len != kHeader + count * kEntry + 2) return false;
  if (crc16ccitt(buf, len - 2) != (uint16_t)(buf[len - 2] << 8 | buf[len - 1])) return false;
  const uint8_t* p = buf + kHeader;
  for (int i = 0; i < count; i++, p += kEntry) {
    uint32_t h = get32(p);
    for (const Entry& e : kTable) {
      if (e.hash != h || !persisted(e)) continue;
      double v;
      if (e.type == T_F) { float f; std::memcpy(&f, p + 4, 4); v = f; }
      else v = (int32_t)get32(p + 4);
      if (inRange(e, v)) store(s, e, v);
      break;
    }
  }
  return true;
}

}  // namespace qn
