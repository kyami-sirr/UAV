#include "fc_sensors.h"
#include <cstdio>

namespace qn {

Vec3 mapAccRaw(const int16_t r[3], const Settings& s) {
  const float k = 1.f / 4096.f;
  return {-r[1] * k - s.acc_off_x, -r[0] * k - s.acc_off_y, -r[2] * k - s.acc_off_z};
}

Vec3 mapGyroRaw(const int16_t r[3]) {
  const float k = 1.f / 65.5f;
  return {-r[1] * k, -r[0] * k, -r[2] * k};
}

Vec3 mapMagRaw(const int16_t h[3], const Settings& s) {
  float ux = (-h[0] - s.mag_bias_x) * s.mag_scale_x;
  float uy = (h[1] - s.mag_bias_y) * s.mag_scale_y;
  float uz = (-h[2] - s.mag_bias_z) * s.mag_scale_z;
  float a = -s.mag_dev_sin2 * 0.01745329f, b = s.mag_dev_cos2 * 0.01745329f;
  float det = (1.f + a) * (1.f - a) - b * b;
  float vx = ((1.f - a) * ux - b * uy) / det;
  float vy = (-b * ux + (1.f + a) * uy) / det;
  return {vx, -vy, -uz};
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

void MagCal::start() {
  n_ = 0;
  for (int i = 0; i < 3; i++) { mn_[i] = 1e9f; mx_[i] = -1e9f; }
}

void MagCal::feed(const int16_t h[3]) {
  const float m[3] = {(float)-h[0], (float)h[1], (float)-h[2]};  // v36 mount frame
  for (int i = 0; i < 3; i++) {
    if (m[i] < mn_[i]) mn_[i] = m[i];
    if (m[i] > mx_[i]) mx_[i] = m[i];
  }
  n_++;
}

bool MagCal::finish(Settings* s, char* report, int len) {
  const char* nm = "XYZ";
  if (n_ == 0) { std::snprintf(report, len, "no samples"); return false; }
  float r[3];
  for (int i = 0; i < 3; i++) {
    float span = mx_[i] - mn_[i];
    if (span < 200.f) {
      std::snprintf(report, len, "axis %c span %.0f < 200: rotate more", nm[i], span);
      return false;
    }
    r[i] = span * 0.5f;
  }
  float avg = (r[0] + r[1] + r[2]) / 3.f;
  s->mag_bias_x = (mx_[0] + mn_[0]) * 0.5f; s->mag_bias_y = (mx_[1] + mn_[1]) * 0.5f;
  s->mag_bias_z = (mx_[2] + mn_[2]) * 0.5f;
  s->mag_scale_x = avg / r[0]; s->mag_scale_y = avg / r[1]; s->mag_scale_z = avg / r[2];
  std::snprintf(report, len, "bias %.1f %.1f %.1f scale %.4f %.4f %.4f", s->mag_bias_x, s->mag_bias_y,
                s->mag_bias_z, s->mag_scale_x, s->mag_scale_y, s->mag_scale_z);
  return true;
}

}  // namespace qn
