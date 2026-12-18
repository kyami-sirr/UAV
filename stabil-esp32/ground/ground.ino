// Stabil ground bridge (ESP32-S3 on the laptop): USB serial lines <-> ESP-NOW to the drone.
// Pairs automatically on the drone's beacon. Sends a heartbeat at 10 Hz: if this board loses power or
// the radio link drops while the drone is armed, the drone stops its motors (link_timeout_ms).
// BOOT button (GPIO0) = KILL.
#include <WiFi.h>
#include <atomic>
#include <esp_now.h>
#include <esp_wifi.h>
#include "sb_link.h"

static const int PIN_BOOT = 0;
static uint8_t drone_mac[6];
static volatile bool paired = false, just_paired = false;
static uint8_t seq = 0;
static uint32_t mute_until = 0;  // "!diam <s>": stop all radio traffic to test the drone's link failsafe

// OUT text from the drone, handed from the WiFi task to loop()
static const int RXQ = 8192;
static uint8_t rxq[RXQ];
static std::atomic<uint32_t> rx_head{0}, rx_tail{0};  // single producer (WiFi task), single consumer (loop)

static void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int n) {
  sb::LinkType t; uint8_t s; const uint8_t* p; int len;
  if (!sb::linkDecode(data, n, &t, &s, &p, &len)) return;
  if (t == sb::LinkType::Beacon && !paired) {
    memcpy(drone_mac, info->src_addr, 6);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, drone_mac, 6);
    peer.channel = 1;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) == ESP_OK) { paired = true; just_paired = true; }
    return;
  }
  if (t != sb::LinkType::Out || !paired || memcmp(info->src_addr, drone_mac, 6) != 0) return;
  for (int i = 0; i < len; i++) {
    const uint32_t h = rx_head.load();
    if (h - rx_tail.load() >= (uint32_t)RXQ) break;  // laptop too slow: drop
    rxq[h % RXQ] = p[i];
    rx_head.store(h + 1);
  }
}

static bool muted() { return (int32_t)(mute_until - millis()) > 0; }

static void sendLine(const char* s, int len) {
  if (!paired || muted()) return;
  uint8_t f[4 + sb::kLinkMaxPayload];
  int n = sb::linkEncode(sb::LinkType::Line, seq++, (const uint8_t*)s, len, f, sizeof f);
  if (n > 0) esp_now_send(drone_mac, f, n);
}

void setup() {
  Serial.setRxBufferSize(2048);
  Serial.begin(115200);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  delay(200);
  Serial.printf("\n=== Stabil ground ESP-NOW (MAC %s, kanal 1) ===\n", WiFi.macAddress().c_str());
  if (esp_now_init() != ESP_OK) { Serial.println("ERR ESP-NOW gagal"); return; }
  esp_now_register_recv_cb(onRecv);
  Serial.println("# mencari drone... (tombol BOOT = KILL)");
}

void loop() {
  static char line[sb::kLinkMaxPayload + 1];
  static int n = 0;
  static uint32_t hb_ms = 0, search_ms = 0, kill_ms = 0;

  if (just_paired) {
    just_paired = false;
    Serial.printf("# TERHUBUNG ke drone %02X:%02X:%02X:%02X:%02X:%02X\n", drone_mac[0], drone_mac[1], drone_mac[2],
                  drone_mac[3], drone_mac[4], drone_mac[5]);
  }
  if (!paired && millis() - search_ms > 3000) { search_ms = millis(); Serial.println("# mencari drone..."); }

  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (n > 0 && !strncmp(line, "!diam ", 6)) {
        line[n] = 0;
        float secs = atof(line + 6);
        if (secs > 0 && secs <= 10) { mute_until = millis() + (uint32_t)(secs * 1000); Serial.printf("# radio diam %.1f s (uji failsafe)\n", secs); }
        else Serial.println("ERR pakai: !diam <0.1-10 detik>");
      } else if (n > 0) {
        if (!paired) Serial.println("ERR belum terhubung ke drone");
        else sendLine(line, n);
      }
      n = 0;
    } else if (n < sb::kLinkMaxPayload) {
      line[n++] = (char)c;
    }
  }

  while (rx_tail != rx_head) {  // drone text to the laptop
    int k = 0;
    uint8_t chunk[256];
    uint32_t t = rx_tail.load();
    while (t != rx_head.load() && k < (int)sizeof chunk) chunk[k++] = rxq[t++ % RXQ];
    rx_tail.store(t);
    Serial.write(chunk, k);
  }

  if (paired && !muted() && millis() - hb_ms >= 100) {
    hb_ms = millis();
    uint8_t f[8];
    int k = sb::linkEncode(sb::LinkType::Hb, seq++, nullptr, 0, f, sizeof f);
    esp_now_send(drone_mac, f, k);
  }

  // held: repeat at 10 Hz. Note: on CH340 boards closing the laptop's serial port also pulls GPIO0 low -> KILL.
  if (digitalRead(PIN_BOOT) == LOW && millis() - kill_ms > 100) {
    if (kill_ms == 0 || millis() - kill_ms > 1000) Serial.println("# KILL (tombol BOOT)");
    kill_ms = millis();
    sendLine("kill", 4);
  }
}
