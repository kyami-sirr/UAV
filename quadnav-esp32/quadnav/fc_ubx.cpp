#include "fc_ubx.h"

namespace qn {

static int32_t rd32(const uint8_t* p) {
  return (int32_t)((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24);
}
static uint32_t rdu32(const uint8_t* p) { return (uint32_t)rd32(p); }

void UbxParser::decode() {
  sol_.itow_ms = rdu32(buf_ + 0);
  sol_.fix_type = buf_[20];
  sol_.valid_fix = buf_[20] == 3 && (buf_[21] & 0x01);
  sol_.num_sv = buf_[23];
  sol_.lon_e7 = rd32(buf_ + 24);
  sol_.lat_e7 = rd32(buf_ + 28);
  sol_.alt_msl_m = rd32(buf_ + 36) * 1e-3f;
  sol_.hacc_m = rdu32(buf_ + 40) * 1e-3f;
  sol_.vacc_m = rdu32(buf_ + 44) * 1e-3f;
  for (int i = 0; i < 3; i++) sol_.vel_ned[i] = rd32(buf_ + 48 + 4 * i) * 1e-3f;
  sol_.sacc_mps = rdu32(buf_ + 68) * 1e-3f;
}

bool UbxParser::feed(uint8_t b) {
  switch (st_) {
    case S1: if (b == 0xB5) st_ = S2; break;
    case S2: st_ = (b == 0x62) ? CLS : (b == 0xB5 ? S2 : S1); break;
    case CLS: cls_ = b; ca_ = cb_ = 0; sum(b); st_ = ID; break;
    case ID: id_ = b; sum(b); st_ = L0; break;
    case L0: len_ = b; sum(b); st_ = L1; break;
    case L1:
      len_ |= (uint16_t)b << 8; sum(b); n_ = 0;
      if (len_ > kMaxPayload) st_ = S1;  // bound payload so garbage cannot overflow buf_
      else st_ = len_ ? PAY : CKA;
      break;
    case PAY:
      buf_[n_++] = b; sum(b);
      if (n_ == len_) st_ = CKA;
      break;
    case CKA: st_ = (b == ca_) ? CKB : S1; if (st_ == S1) cks_err_++; break;
    case CKB:
      st_ = S1;
      if (b != cb_) { cks_err_++; break; }
      if (cls_ == 0x01 && id_ == 0x07 && len_ == 92) { decode(); return true; }
      break;
  }
  return false;
}

int ubxBuild(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len, uint8_t* out, int cap) {
  if (cap < len + 8) return -1;
  out[0] = 0xB5; out[1] = 0x62; out[2] = cls; out[3] = id; out[4] = len & 0xFF; out[5] = len >> 8;
  for (int i = 0; i < len; i++) out[6 + i] = payload[i];
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6 + len; i++) { a += out[i]; b += a; }
  out[6 + len] = a; out[7 + len] = b;
  return len + 8;
}

int ubxConfigSequence(uint8_t* out, int cap, uint32_t baud) {
  uint8_t prt[20] = {1, 0, 0, 0, 0xD0, 0x08, 0, 0};  // portID 1, txReady 0, mode 8N1
  for (int i = 0; i < 4; i++) prt[8 + i] = baud >> (8 * i);
  prt[12] = 1; prt[14] = 1;  // inProtoMask / outProtoMask = UBX
  const uint8_t rate[6] = {0xC8, 0x00, 0x01, 0x00, 0x01, 0x00};
  const uint8_t msg[3] = {0x01, 0x07, 1};
  uint8_t nav5[36] = {1, 0, 7};  // mask dyn, dynModel 7 (airborne <1g)
  int n = 0, r;
  r = ubxBuild(0x06, 0x00, prt, 20, out + n, cap - n);
  if (r < 0) return -1;
  n += r;
  r = ubxBuild(0x06, 0x08, rate, 6, out + n, cap - n);
  if (r < 0) return -1;
  n += r;
  r = ubxBuild(0x06, 0x01, msg, 3, out + n, cap - n);
  if (r < 0) return -1;
  n += r;
  r = ubxBuild(0x06, 0x24, nav5, 36, out + n, cap - n);
  if (r < 0) return -1;
  n += r;
  return n;
}

}  // namespace qn
