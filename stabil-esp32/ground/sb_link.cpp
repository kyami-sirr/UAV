#include "sb_link.h"
#include <cstring>

namespace sb {

int linkEncode(LinkType t, uint8_t seq, const uint8_t* payload, int len, uint8_t* buf, int cap) {
  if (len < 0 || len > kLinkMaxPayload || cap < 4 + len) return 0;
  buf[0] = 'S'; buf[1] = 'B'; buf[2] = (uint8_t)t; buf[3] = seq;
  if (len) std::memcpy(buf + 4, payload, len);
  return 4 + len;
}

bool linkDecode(const uint8_t* buf, int n, LinkType* t, uint8_t* seq, const uint8_t** payload, int* len) {
  if (n < 4 || n > 4 + kLinkMaxPayload || buf[0] != 'S' || buf[1] != 'B') return false;
  if (buf[2] < (uint8_t)LinkType::Line || buf[2] > (uint8_t)LinkType::Beacon) return false;
  *t = (LinkType)buf[2]; *seq = buf[3]; *payload = buf + 4; *len = n - 4;
  return true;
}

}  // namespace sb
