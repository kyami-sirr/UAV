#include "sb_log.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include "sb_settings.h"

namespace sb {

static const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static int16_t q(float v, float k) { return (int16_t)std::lround(constrainf(std::isfinite(v) ? v * k : 0, -32768, 32767)); }

void BlackBox::push(const Telemetry& t) {
  if (!recording()) return;
  odd_ = !odd_;
  if (!odd_) return;
  LogRec& r = buf_[n_++];
  for (int a = 0; a < 3; a++) {
    r.gyro_raw[a] = q(t.gyro_raw[a], 10); r.gyro_f[a] = q(t.gyro_f[a], 10);
    r.sp[a] = q(t.sp[a], 10); r.pid[a] = q(t.pid[a], 10);
  }
  for (int m = 0; m < 4; m++) r.m[m] = t.m[m];
  r.notch_hz = (uint16_t)std::lround(constrainf(t.notch_hz[0], 0, 65535));
  r.roll_cdeg = q(t.roll, 100); r.pitch_cdeg = q(t.pitch, 100);
}

int BlackBox::dump(void (*write)(const char*)) const {
  char line[80];
  std::snprintf(line, sizeof line, "BBX1 %d 500", n_);
  write(line);
  int lines = 1;
  const uint8_t* p = reinterpret_cast<const uint8_t*>(buf_);
  const int len = n_ * (int)sizeof(LogRec);
  for (int i = 0; i < len;) {  // 57 bytes -> 76 chars
    int k = 0;
    for (int g = 0; g < 19 && i < len; g++, i += 3) {
      const int n = len - i < 3 ? len - i : 3;
      const uint32_t v = (uint32_t)p[i] << 16 | (n > 1 ? (uint32_t)p[i + 1] << 8 : 0) | (n > 2 ? p[i + 2] : 0);
      line[k++] = kB64[v >> 18 & 63]; line[k++] = kB64[v >> 12 & 63];
      line[k++] = n > 1 ? kB64[v >> 6 & 63] : '=';
      line[k++] = n > 2 ? kB64[v & 63] : '=';
    }
    line[k] = 0;
    write(line); lines++;
  }
  std::snprintf(line, sizeof line, "BBX END %04X", crc16ccitt(p, len));
  write(line);
  return lines + 1;
}

bool decodeDump(const std::vector<std::string>& lines, std::vector<LogRec>* out) {
  if (lines.size() < 2) return false;
  int count = 0, rate = 0;
  if (std::sscanf(lines.front().c_str(), "BBX1 %d %d", &count, &rate) != 2 || count < 0) return false;
  unsigned crc = 0;
  if (std::sscanf(lines.back().c_str(), "BBX END %x", &crc) != 1) return false;
  std::vector<uint8_t> bytes;
  for (size_t i = 1; i + 1 < lines.size(); i++) {
    const std::string& l = lines[i];
    if (l.size() % 4) return false;
    for (size_t j = 0; j + 4 <= l.size(); j += 4) {
      uint32_t v = 0; int pad = 0;
      for (int k = 0; k < 4; k++) {
        const char c = l[j + k];
        const char* f = std::strchr(kB64, c);
        if (c == '=') { pad++; v <<= 6; continue; }
        if (!f || !c) return false;
        v = v << 6 | (uint32_t)(f - kB64);
      }
      bytes.push_back(v >> 16 & 255);
      if (pad < 2) bytes.push_back(v >> 8 & 255);
      if (pad < 1) bytes.push_back(v & 255);
    }
  }
  if ((int)bytes.size() != count * (int)sizeof(LogRec)) return false;
  if (crc16ccitt(bytes.data(), (int)bytes.size()) != crc) return false;
  out->resize(count);
  if (count) std::memcpy(out->data(), bytes.data(), bytes.size());
  return true;
}

}  // namespace sb
