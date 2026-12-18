#include "sb_sensors.h"
#include <cstdio>

namespace sb {

Vec3 mapAccRaw(const int16_t r[3], const Settings& s) {
  const float k = 1.f / 4096.f;
  return {-r[1] * k - s.acc_off_x, -r[0] * k - s.acc_off_y, -r[2] * k - s.acc_off_z};
}

Vec3 mapGyroRaw(const int16_t r[3]) {
  const float k = 1.f / 65.5f;
  return {-r[1] * k, -r[0] * k, -r[2] * k};
}

void GyroCal::start(int samples) {
  want_ = samples; n_ = 0; restarts_ = 0; done_ = false; mean_ = {0, 0, 0};
}

bool GyroCal::feed(Vec3 g, Vec3 acc) {
  if (done_ || failed()) return done_;
  bool moving = std::fabs(acc.norm() - 1.f) > 0.1f ||
                (n_ > 0 && (g - mean_).norm() > 3.f);  // |dev| > 3 dps from running mean
  if (moving) { n_ = 0; mean_ = {0, 0, 0}; restarts_++; return false; }
  n_++;
  mean_ = mean_ + (g - mean_) * (1.f / n_);
  done_ = n_ >= want_;
  return done_;
}

void AccLevelCal::start(int samples) { want_ = samples; n_ = 0; mean_ = {0, 0, 0}; }

bool AccLevelCal::feed(Vec3 a) {
  if (done()) return true;
  n_++;
  mean_ = mean_ + (a - mean_) * (1.f / n_);
  return done();
}

}  // namespace sb
