// On-rig autotune after ArduPilot's AutoTune "twitch": rate steps with the angle loop bypassed,
// D raised until the response bounces back, then P raised until it overshoots; both backed off 25%.
#pragma once
#include <cstdint>
#include "sb_core.h"
#include "sb_settings.h"

namespace sb {

class Autotune {
 public:
  void start(Core& c, Settings& s, uint8_t axes_mask /*1 roll, 2 pitch, 4 yaw*/);
  void step(Core& c, Settings& s);  // every tick while running()
  void abort(Core& c, Settings& s, const char* why);
  bool running() const { return state_ != St::Idle; }
  bool finished() const { return finished_; }
  const char* state() const { return msg_; }
  float result(int axis, int which /*0 P, 1 I, 2 D*/) const { return res_[axis][which]; }

 private:
  enum class St : uint8_t { Idle, WaitLevel, Twitch, Rest, Warn };
  enum class Ph : uint8_t { D, P };
  void beginAxis(Core& c, Settings& s);
  void endAxis(Core& c, Settings& s);
  void apply(Core& c, Settings& s);
  void say(const char* fmt, ...);
  float stepDps() const;

  St state_ = St::Idle;
  Ph phase_ = Ph::D;
  Settings saved_{};
  uint8_t mask_ = 0;
  int axis_ = 0, round_ = 0, twitch_ = 0;
  float p_ = 0, d_ = 0, good_p_ = 0, good_d_ = 0, p_cap_ = 0, d_cap_ = 0;
  float wait_s_ = 0, level_s_ = 0, tw_s_ = 0;
  float on_s_ = 0, rest_s_ = 0, resume_thr_ = 0;
  float calm_[3] = {}, meas1_ = 0, meas_ = 0;  // meas: twitch axis through 2x PT1 25 Hz, motor vibration out  // gyro_f smoothed at 5 Hz: is the drone moving, ignoring motor vibration  // motor cooling: at_on_s running, at_off_s stopped
  float peak_ = 0, min_after_ = 0, rise_s_ = 0;
  float peaks_[4], bounces_[4], rises_[4];
  float rise_good_ = 0.05f;
  float res_[3][3] = {};
  float angle_rp_ = 0;
  bool done_rp_ = false, finished_ = false;
  char msg_[80] = "";
};

}  // namespace sb
