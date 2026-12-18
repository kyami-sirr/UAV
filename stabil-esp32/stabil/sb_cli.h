// Text CLI over USB serial (Indonesian messages, QuadNav style) plus the timed jobs it starts:
// hold, motor test, calib level, telemetry and the autotune driver.
#pragma once
#include <cstdint>
#include "sb_autotune.h"
#include "sb_core.h"
#include "sb_log.h"
#include "sb_sensors.h"
#include "sb_settings.h"

namespace sb {

struct TextSink { void (*w)(void*, const char*); void* ctx; };
struct CliHooks { bool (*save)(const Settings&); void (*setEscRate)(uint16_t); };

class Cli {
 public:
  void handle(const char* line, Core& c, Settings& s, Autotune& at, BlackBox& bb, const CliHooks& h, TextSink& o);
  // Every 1 kHz tick, after Core::step and before the motors are written (may override them for motor test).
  void tick(Core& c, Settings& s, Autotune& at, BlackBox& bb, const CliHooks& h, TextSink& o, CoreOut* out);
  bool busy() const { return hold_ms_ > 0 || mt_ms_ > 0 || level_on_; }

 private:
  void finishHold(Core& c, TextSink& o, const char* why);
  int hold_ms_ = 0, hold_total_ = 0, settle_ms_ = 0, mt_ms_ = 0, mt_mask_ = 0, tele_every_ = 0, tele_cnt_ = 0;
  uint16_t mt_us_ = 1000;
  float mt_now_ = 1000;
  double sr_ = 0, sp_ = 0;
  float mr_ = 0, mp_ = 0, nsum_[2] = {0, 0};
  int n_ = 0;
  bool level_on_ = false, was_running_ = false;
  AccLevelCal level_;
  char at_msg_[80] = "";
};

}  // namespace sb
