// Stabil: rig stabiliser for the F450 (ESP32). Laptop-only control over USB; no RC, no navigation.
// Core 1 (Arduino loop): MPU read -> sb::Core::step -> CLI tick -> ESCs, every 1000 us.
// Core 0 (core0Task): Serial RX line assembly, Serial TX drain mirrored to ESP-NOW, beacons. Core 1 never touches Serial.
// ESP-NOW: a ground bridge (ground/ground.ino) pairs on our beacon; its lines arrive like USB lines.
#include <WiFi.h>
#include <atomic>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_heap_caps.h>
#include <string.h>
#include "hal_board.h"
#include "hal_io.h"
#include "hal_sensors.h"
#include "sb_autotune.h"
#include "sb_cli.h"
#include "sb_core.h"
#include "sb_link.h"
#include "sb_log.h"

static const char* VERSION = "Stabil v0.1";
static const int CMD_MAX = 120;

static sb::Settings settings;
static sb::Core core;
static sb::Cli cli;
static sb::Autotune autotune;
static sb::BlackBox bb;

// ---- core 0 -> core 1: command lines ----
static QueueHandle_t rx_queue;
static std::atomic<uint32_t> rx_lost{0};

// ---- core 1 -> core 0: TX ring ----
static const uint32_t RING = 8192;  // power of two
static char ring[RING];
static std::atomic<uint32_t> ring_head{0}, ring_tail{0};
static uint32_t tx_dropped = 0;

static bool ringPut(const char* s, uint32_t n) {
  uint32_t h = ring_head.load(std::memory_order_relaxed), t = ring_tail.load(std::memory_order_acquire);
  if (RING - (h - t) < n) return false;
  for (uint32_t i = 0; i < n; i++) ring[(h + i) & (RING - 1)] = s[i];
  ring_head.store(h + n, std::memory_order_release);
  return true;
}

static void ringDrain() {
  uint32_t t = ring_tail.load(std::memory_order_relaxed), h = ring_head.load(std::memory_order_acquire);
  while (h != t) {
    uint32_t room = Serial.availableForWrite();
    if (room == 0) break;
    uint32_t n = h - t, off = t & (RING - 1);
    if (n > RING - off) n = RING - off;
    if (n > room) n = room;
    Serial.write((const uint8_t*)&ring[off], n);
    espnowMirror(&ring[off], n);
    t += n;
    ring_tail.store(t, std::memory_order_release);
  }
}

static void putLine(void*, const char* s) {  // never blocks core 1: drops the line if the ring is full
  char b[256];
  int n = snprintf(b, sizeof b - 1, "%s", s);
  if (n < 0) return;
  if (n > (int)sizeof b - 2) n = sizeof b - 2;
  b[n++] = '\n';
  if (!ringPut(b, n)) tx_dropped++;
}
static sb::TextSink sink{putLine, nullptr};

static void putLineWait(const char* s) {  // log dump only (disarmed): waits for room instead of dropping
  char b[100];
  int n = snprintf(b, sizeof b, "%s\n", s);
  while (!ringPut(b, n)) delay(1);
}

// ---- ESP-NOW (callbacks run in the WiFi task on core 0) ----
static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint8_t ground_mac[6];
static std::atomic<bool> ground_paired{false}, ground_new{false};
static std::atomic<uint32_t> link_last_ms{0};
static bool espnow_ok = false;
static uint8_t tx_seq = 0;
static uint8_t out_buf[sb::kLinkMaxPayload];
static int out_n = 0;
static uint32_t out_ms = 0;

static void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int n) {
  sb::LinkType t; uint8_t seq; const uint8_t* p; int len;
  if (!sb::linkDecode(data, n, &t, &seq, &p, &len) || t == sb::LinkType::Out || t == sb::LinkType::Beacon) return;
  if (!ground_paired.load()) {  // first ground station wins until reboot
    memcpy(ground_mac, info->src_addr, 6);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, ground_mac, 6);
    peer.channel = 1;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
    ground_paired = true; ground_new = true;
  } else if (memcmp(info->src_addr, ground_mac, 6) != 0) {
    return;
  }
  link_last_ms = millis();
  if (t == sb::LinkType::Line && len > 0) {
    char line[CMD_MAX + 1];
    int k = len < CMD_MAX ? len : CMD_MAX;
    memcpy(line, p, k);
    while (k > 0 && (line[k - 1] == '\n' || line[k - 1] == '\r')) k--;
    line[k] = 0;
    if (k > 0 && xQueueSend(rx_queue, line, 0) != pdTRUE) rx_lost++;
  }
}

static void espnowFlush() {
  if (out_n == 0) return;
  if (ground_paired.load()) {
    uint8_t f[4 + sb::kLinkMaxPayload];
    int n = sb::linkEncode(sb::LinkType::Out, tx_seq++, out_buf, out_n, f, sizeof f);
    esp_now_send(ground_mac, f, n);  // best effort: a lost chunk only loses text
  }
  out_n = 0;
  out_ms = millis();
}

static void espnowMirror(const char* s, uint32_t n) {
  if (!espnow_ok || !ground_paired.load()) return;
  for (uint32_t i = 0; i < n; i++) {
    out_buf[out_n++] = (uint8_t)s[i];
    if (out_n == sb::kLinkMaxPayload) espnowFlush();
  }
}

static void espnowBegin() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) return;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6);
  peer.channel = 1;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onRecv);
  espnow_ok = true;
}

static bool saveHook(const sb::Settings& s) { return storageSaveSettings(s); }
static void escHook(uint16_t hz) { motorsSetRate(hz); }
static const sb::CliHooks hooks{saveHook, escHook};

static void core0Task(void*) {
  char line[CMD_MAX + 1];
  int n = 0;
  bool overlong = false;
  for (;;) {
    while (Serial.available() > 0) {
      int c = Serial.read();
      if (c == '\n') {
        if (overlong) rx_lost++;
        else if (n > 0) { line[n] = 0; if (xQueueSend(rx_queue, line, 0) != pdTRUE) rx_lost++; }
        n = 0; overlong = false;
      } else if (c == '\r') {
      } else if (n < CMD_MAX) line[n++] = (char)c;
      else overlong = true;
    }
    ringDrain();
    if (out_n > 0 && millis() - out_ms >= 10) espnowFlush();  // small text goes out within 10 ms
    static uint32_t beacon_ms = 0;
    if (espnow_ok && millis() - beacon_ms >= 1000) {  // ground stations pair on this
      beacon_ms = millis();
      uint8_t f[8];
      int n = sb::linkEncode(sb::LinkType::Beacon, 0, nullptr, 0, f, sizeof f);
      esp_now_send(BCAST, f, n);
    }
    vTaskDelay(1);  // lets IDLE0 run (task watchdog)
  }
}

void setup() {
  // Settings first so the ESCs get a valid 1000 us signal at the right rate immediately.
  const bool loaded = storageLoadSettings(&settings);
  const bool motors_ok = motorsInit((uint16_t)settings.esc_rate_hz);
  pinMode(PIN_LED, OUTPUT);

  Serial.setTxBufferSize(8192);
  Serial.begin(USB_BAUD);
  Serial.printf("\n=== %s - stabilisasi rig F450 ===\n", VERSION);
  Serial.println("HANYA UNTUK RIG, TANPA REMOTE: laptop memegang kendali. Darurat: ketik kill atau putus daya power supply.");
  Serial.printf("Motor maks %.0f us, mati otomatis setelah %.0f s armed atau miring > %.0f derajat.\n",
                settings.motor_max_us, settings.max_arm_s, settings.tilt_disarm_deg);
  Serial.println("Serial: 115200 baud, line ending \"Newline\". Ketik help.");
  if (!motors_ok) Serial.println("ERR output motor (LEDC) gagal dipasang - ESC tidak mendapat sinyal!");
  Serial.println(loaded ? "Setting dimuat dari flash." : "Setting default dipakai (belum ada yang tersimpan).");

  i2cBegin();
  if (!mpuInit()) Serial.printf("ERR MPU9250 tidak terdeteksi / gagal (WHO_AM_I 0x%02X): arm ditolak\n", mpuWhoAmI());

  // Blackbox: the largest RAM block that is free, at most 10 s at 500 Hz.
  int cap = (int)((heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) - 24 * 1024) / sizeof(sb::LogRec));
  if (cap > 5000) cap = 5000;
  sb::LogRec* buf = cap > 0 ? (sb::LogRec*)heap_caps_malloc(cap * sizeof(sb::LogRec), MALLOC_CAP_8BIT) : nullptr;
  bb.init(buf, buf ? cap : 0);
  Serial.printf("Blackbox: %d rekaman (%.1f s)\n", bb.capacity(), bb.capacity() / 500.f);

  core.init(settings);
  rx_queue = xQueueCreate(4, CMD_MAX + 1);
  espnowBegin();
  Serial.printf("ESP-NOW %s, MAC drone %s, kanal 1. Failsafe: armed + tautan hilang > %.0f ms -> motor mati.\n",
                espnow_ok ? "aktif" : "GAGAL", WiFi.macAddress().c_str(), settings.link_timeout_ms);
  xTaskCreatePinnedToCore(core0Task, "sb_core0", 4096, nullptr, 1, nullptr, 0);
  Serial.println("# KALIBRASI GYRO, JANGAN DIGERAKKAN");
}

void loop() {
  static uint32_t last_us = micros();
  static bool cal_said = false;
  static sb::CoreIn in;
  static sb::CoreOut out;

  while ((uint32_t)(micros() - last_us) < 1000) {
  }
  const uint32_t now = micros();
  last_us = (now - last_us > 2000) ? now : last_us + 1000;  // after a stall, resync instead of bursting

  in.t_us = now;
  in.imu_ok = mpuRead(in.acc_raw, in.gyr_raw);
  core.step(in, &out);
  cli.tick(core, settings, autotune, bb, hooks, sink, &out);
  motorsWrite(out.motor_us);
  digitalWrite(PIN_LED, core.armed());

  static sb::LinkWatch link;
  if (ground_paired.load()) link.heard(link_last_ms.load());
  if (ground_new.exchange(false)) sink.w(nullptr, "# GROUND ESP-NOW TERHUBUNG");
  if (link.lost(millis(), core.armed(), (uint32_t)settings.link_timeout_ms)) {
    core.cmdDisarm("TAUTAN HILANG");
    sink.w(nullptr, "# DISARM: TAUTAN ESP-NOW HILANG");
  }

  if (!cal_said && core.calibDone()) { cal_said = true; sink.w(nullptr, "# KALIBRASI GYRO SELESAI"); }

  char line[CMD_MAX + 1];
  if (xQueueReceive(rx_queue, line, 0) == pdTRUE) {
    if (!strcmp(line, "log dump") && !core.armed()) {
      const uint16_t idle[4] = {1000, 1000, 1000, 1000};
      motorsWrite(idle);
      bb.dump(putLineWait);  // seconds long; disarmed, motors held at 1000
      last_us = micros();
    } else {
      cli.handle(line, core, settings, autotune, bb, hooks, sink);
      if (!strcmp(line, "status")) {
        char b[96];
        snprintf(b, sizeof b, "hal: i2c err imu %u, serial drop %u, heap bebas %u", (unsigned)i2c_err.imu,
                 (unsigned)tx_dropped, (unsigned)ESP.getFreeHeap());
        sink.w(nullptr, b);
      }
    }
  }
  if (rx_lost.exchange(0)) sink.w(nullptr, "ERR baris perintah dibuang (terlalu panjang / antrean penuh)");
}
