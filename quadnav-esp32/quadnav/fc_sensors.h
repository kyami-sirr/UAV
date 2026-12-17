// Raw sensor -> FRD mapping and calibration helpers.
#pragma once
#include <cstdint>
#include "fc_math.h"
#include "fc_settings.h"

namespace qn {

Vec3 mapAccRaw(const int16_t raw[3], const Settings& s);   // g, FRD, minus acc_off
Vec3 mapGyroRaw(const int16_t raw[3]);                     // dps, FRD, no bias
Vec3 mapMagRaw(const int16_t hxyz[3], const Settings& s);  // FRD, calibrated + deviation-corrected

class GyroCal {
 public:
  void start(int samples = 2000);
  bool feed(Vec3 gyro_dps, Vec3 acc_g);  // true once done
  bool done() const { return done_; }
  bool failed() const { return restarts_ >= 5; }
  Vec3 bias() const { return mean_; }
 private:
  int want_ = 2000, n_ = 0, restarts_ = 0;
  bool done_ = false;
  Vec3 mean_{0, 0, 0};
};

class AccLevelCal {
 public:
  void start(int samples = 1000);
  bool feed(Vec3 acc_g_uncalibrated);
  bool done() const { return n_ >= want_; }
  Vec3 offset() const { return mean_ - Vec3{0, 0, -1}; }
 private:
  int want_ = 1000, n_ = 0;
  Vec3 mean_{0, 0, 0};
};

class MagCal {
 public:
  void start();
  void feed(const int16_t hxyz[3]);
  bool finish(Settings* s, char* report, int len);
 private:
  float mn_[3], mx_[3];
  int n_ = 0;
};

}  // namespace qn
