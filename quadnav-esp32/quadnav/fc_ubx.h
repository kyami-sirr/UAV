// UBX NAV-PVT parser and u-blox config message builder.
#pragma once
#include <cstdint>

namespace qn {

struct GpsSolution {
  int32_t lat_e7 = 0, lon_e7 = 0;
  float alt_msl_m = 0;
  float vel_ned[3] = {0, 0, 0};
  float hacc_m = 0, vacc_m = 0, sacc_mps = 0;
  uint8_t num_sv = 0, fix_type = 0;
  bool valid_fix = false;
  uint32_t itow_ms = 0;
};

class UbxParser {
 public:
  bool feed(uint8_t b);  // true when a valid NAV-PVT (len 92) completes
  const GpsSolution& solution() const { return sol_; }
  uint32_t checksumErrors() const { return cks_err_; }

 private:
  static constexpr uint16_t kMaxPayload = 100;
  enum State { S1, S2, CLS, ID, L0, L1, PAY, CKA, CKB } st_ = S1;
  uint8_t cls_ = 0, id_ = 0, ca_ = 0, cb_ = 0, buf_[kMaxPayload];
  uint16_t len_ = 0, n_ = 0;
  uint32_t cks_err_ = 0;
  GpsSolution sol_;
  void sum(uint8_t b) { ca_ += b; cb_ += ca_; }
  void decode();
};

int ubxBuild(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len, uint8_t* out, int cap);
int ubxConfigSequence(uint8_t* out, int cap, uint32_t target_baud);

}  // namespace qn
