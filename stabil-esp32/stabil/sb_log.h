// Blackbox: 500 Hz records in RAM, dumped as base64 text over the serial link (Betaflight blackbox idea,
// read by tools/analyse.py).
#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include "sb_core.h"

namespace sb {

// All 16-bit, no padding (38 bytes). Rates in dps*10, angles in centidegrees.
struct LogRec {
  int16_t gyro_raw[3], gyro_f[3], sp[3], pid[3];
  uint16_t m[4];
  uint16_t notch_hz;
  int16_t roll_cdeg, pitch_cdeg;
};
static_assert(sizeof(LogRec) == 38, "LogRec must stay packed for analyse.py");

class BlackBox {
 public:
  void init(LogRec* buf, int cap) { buf_ = buf; cap_ = cap; n_ = 0; on_ = false; }
  void start() { n_ = 0; odd_ = false; on_ = cap_ > 0; }
  void push(const Telemetry& t);  // keeps every second call (1 kHz -> 500 Hz)
  bool full() const { return n_ >= cap_; }
  bool recording() const { return on_ && !full(); }
  int count() const { return n_; }
  int capacity() const { return cap_; }
  // "BBX1 <count> 500", base64 lines of 76 chars, "BBX END <crc16 hex>". Returns lines written.
  int dump(void (*write)(const char*)) const;

 private:
  LogRec* buf_ = nullptr;
  int cap_ = 0, n_ = 0;
  bool on_ = false, odd_ = false;
};

bool decodeDump(const std::vector<std::string>& lines, std::vector<LogRec>* out);

}  // namespace sb
