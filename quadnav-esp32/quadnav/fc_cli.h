// Serial command shell and telemetry text. No allocation: parses a copy of the line in a fixed buffer.
#pragma once
#include <cstdint>
#include "fc_core.h"

namespace qn {

struct TextSink {
  virtual void write(const char* s) = 0;
  virtual ~TextSink() {}
};

class Cli {
 public:
  static const int MAX_LINE = 120;
  void execute(const char* line, FlightCore& fc, TextSink& out);
  bool wantsSave() const { return save_; }
  bool wantsMissionSave() const { return msave_; }
  bool wantsMissionLoad() const { return mload_; }
  void clearSave() { save_ = msave_ = mload_ = false; }
  int teleHz() const { return tele_hz_; }  // 0 = off
  void formatTeleHeader(TextSink& out) const;
  void formatTele(const Telemetry& t, TextSink& out) const;

 private:
  bool save_ = false, msave_ = false, mload_ = false;
  int tele_hz_ = 0;
};

}  // namespace qn
