// ESP-NOW link frame and loss detector, shared by the drone and the ground bridge
// (ground/sb_link.* must stay byte-identical: the test Makefile checks it).
// Frame: 'S','B', type, seq, payload (0..240 bytes).
#pragma once
#include <cstdint>

namespace sb {

enum class LinkType : uint8_t { Line = 1, Out = 2, Hb = 3, Beacon = 4 };
static const int kLinkMaxPayload = 240;

// Returns the frame length, or 0 if the payload is too long or the buffer too small.
int linkEncode(LinkType t, uint8_t seq, const uint8_t* payload, int len, uint8_t* buf, int cap);
bool linkDecode(const uint8_t* buf, int n, LinkType* t, uint8_t* seq, const uint8_t** payload, int* len);

class LinkWatch {
 public:
  void heard(uint32_t now_ms) { last_ = now_ms; paired_ = true; }
  bool paired() const { return paired_; }
  // True when a ground station was heard before, the drone is armed, and nothing arrived for timeout_ms.
  bool lost(uint32_t now_ms, bool armed, uint32_t timeout_ms) const {
    return paired_ && armed && (uint32_t)(now_ms - last_) > timeout_ms;
  }

 private:
  uint32_t last_ = 0;
  bool paired_ = false;
};

}  // namespace sb
