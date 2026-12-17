// QuadNav: ESP32 flight controller for the F450.
// Core 1 (Arduino loop): sensors -> FlightCore::step -> ESCs at looptime_us, plus one CLI line per tick.
// Core 0 (core0Task): GPS UBX parsing, Serial RX line assembly, Serial TX drain. Core 1 never touches Serial.
#include <atomic>
#include <string.h>
#include "fc_cli.h"
#include "fc_core.h"
#include "hal_board.h"
#include "hal_io.h"
#include "hal_sensors.h"

static const char* VERSION = "QuadNav v0.1";

static qn::FlightCore core;  // large: static storage, never on a task stack
static qn::Cli cli;
static qn::UbxParser ubx;    // core 0 only
static qn::Settings boot_settings;

// ---- core 0 -> core 1: GPS solution ----
static portMUX_TYPE gps_mux = portMUX_INITIALIZER_UNLOCKED;
static qn::GpsSolution gps_shared;
static bool gps_fresh = false;

// ---- core 0 -> core 1: command lines ----
static const int LINE_CAP = qn::Cli::MAX_LINE + 1;
static QueueHandle_t rx_queue;
static std::atomic<uint32_t> rx_lost{0};  // lines dropped: too long or queue full

// ---- core 1 -> core 0: TX ring (single producer core 1, single consumer core 0) ----
static const uint32_t RING = 4096;  // power of two
static char ring[RING];
static std::atomic<uint32_t> ring_head{0}, ring_tail{0};
static uint32_t tx_dropped = 0;  // lines dropped because the ring was full

static void ringPut(const char* s, uint32_t n) {
  uint32_t h = ring_head.load(std::memory_order_relaxed);
  uint32_t t = ring_tail.load(std::memory_order_acquire);
  if (RING - (h - t) < n) { tx_dropped++; return; }  // never block core 1: drop the whole line
  for (uint32_t i = 0; i < n; i++) ring[(h + i) & (RING - 1)] = s[i];
  ring_head.store(h + n, std::memory_order_release);
}

static void ringDrain() {
  uint32_t t = ring_tail.load(std::memory_order_relaxed);
  uint32_t h = ring_head.load(std::memory_order_acquire);
  while (h != t) {
    uint32_t room = Serial.availableForWrite();
    if (room == 0) break;
    uint32_t n = h - t, off = t & (RING - 1);
    if (n > RING - off) n = RING - off;
    if (n > room) n = room;
    Serial.write((const uint8_t*)&ring[off], n);
    t += n;
    ring_tail.store(t, std::memory_order_release);
  }
}

// Collects one line (Cli writes text and "\n" separately) and puts it into the ring whole.
struct RingSink : qn::TextSink {
  char buf[384];
  uint32_t n = 0;
  void write(const char* s) override {
    while (*s) {
      char c = *s++;
      if (c == '\n') {
        buf[n++] = '\n';  // n <= sizeof buf - 1 here, so a truncated line still ends with a newline
        ringPut(buf, n);
        n = 0;
      } else if (n < sizeof buf - 1) {
        buf[n++] = c;
      }
    }
  }
};
static RingSink sink;

static void sayf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void sayf(const char* fmt, ...) {
  char b[200];
  va_list a;
  va_start(a, fmt);
  vsnprintf(b, sizeof b, fmt, a);
  va_end(a);
  sink.write(b);
  sink.write("\n");
}

// ---------------- core 0 ----------------
static void core0Task(void*) {
  char line[LINE_CAP];
  int n = 0;
  bool overlong = false;
  for (;;) {
    if (gpsPoll(ubx)) {
      portENTER_CRITICAL(&gps_mux);
      gps_shared = ubx.solution();
      gps_fresh = true;
      portEXIT_CRITICAL(&gps_mux);
    }
    while (Serial.available() > 0) {
      int c = Serial.read();
      if (c == '\n') {
        if (overlong) rx_lost++;
        else if (n > 0) {
          line[n] = 0;
          if (xQueueSend(rx_queue, line, 0) != pdTRUE) rx_lost++;
        }
        n = 0;
        overlong = false;
      } else if (c == '\r') {
      } else if (n < qn::Cli::MAX_LINE) {
        line[n++] = (char)c;
      } else {
        overlong = true;
      }
    }
    ringDrain();
    vTaskDelay(1);  // lets IDLE0 run (task watchdog)
  }
}

// ---------------- setup ----------------
void setup() {
  // Settings first (NVS read, no delay) so the ESCs get a valid 1000 us signal at the right rate immediately.
  bool loaded = storageLoadSettings(&boot_settings);
  bool motors_ok = motorsInit((uint16_t)boot_settings.esc_rate_hz);
  pinMode(PIN_LED, OUTPUT);

  Serial.setTxBufferSize(8192);
  Serial.begin(USB_BAUD);
  Serial.printf("\n=== %s - flight controller ESP32 F450 ===\n", VERSION);
  if (boot_settings.rig_mode)
    Serial.printf("RIG MODE AKTIF: PWM fisik = perintah - %.0f us, maks %.0f us\n", boot_settings.rig_pwm_offset,
                  boot_settings.rig_pwm_max);
  else
    Serial.println("MODE TERBANG BEBAS (rig_mode 0) - lepas baling-baling saat uji di meja!");
  if (!boot_settings.rx_enable)
    Serial.println(boot_settings.rig_mode ? "TANPA REMOTE (rx_enable 0): laptop memegang kendali penuh, tanpa failsafe RC. Hentikan dengan: kill"
                                          : "ERR rx_enable 0 hanya berlaku di rig: tanpa remote, arm ditolak");
  Serial.println("Serial Monitor: 115200 baud, line ending \"Newline\". Ketik help.");
  if (!motors_ok) Serial.println("ERR output motor (LEDC) gagal dipasang - ESC tidak mendapat sinyal!");
  Serial.println(loaded ? "Setting dimuat dari flash." : "Setting default dipakai (belum ada yang tersimpan).");
  if (storageImportOldAccCal(&boot_settings))
    Serial.printf("Kalibrasi accelerometer lama (v36) diimpor: %.4f %.4f %.4f g. Ketik save untuk menyimpan.\n",
                  boot_settings.acc_off_x, boot_settings.acc_off_y, boot_settings.acc_off_z);

  i2cBegin();
  if (!mpuInit()) Serial.printf("ERR MPU9250 tidak terdeteksi / gagal (WHO_AM_I 0x%02X): IMU tidak dipakai, arm ditolak\n", mpuWhoAmI());
  if (!akInit()) Serial.println("ERR kompas AK8963 gagal diinisialisasi");
  if (!bmpInit()) Serial.println("ERR barometer BMP280 gagal diinisialisasi");
  ppmBegin();
  Serial.println("Mengonfigurasi GPS...");
  gpsBegin();

  core.init(boot_settings);
  if (storageLoadMission(&core.mission())) Serial.printf("Misi dimuat dari flash: %d WP\n", core.mission().count());

  rx_queue = xQueueCreate(4, LINE_CAP);
  xTaskCreatePinnedToCore(core0Task, "qn_core0", 8192, nullptr, 1, nullptr, 0);

  // 3 s warm-up with the LED blinking; the ESCs keep receiving 1000 us.
  for (int i = 0; i < 30; i++) {
    digitalWrite(PIN_LED, i & 1);
    delay(100);
  }
}

// ---------------- core 1 loop ----------------
static void handleLine(const char* line) {
  cli.execute(line, core, sink);
  if (!strncmp(line, "status", 6) && (line[6] == 0 || !strcmp(line + 6, " loop")))
    sayf("hal: i2c err imu %u mag %u baro %u, ppm buang %u, serial drop %u, gps cks %u", (unsigned)i2c_err.imu,
         (unsigned)i2c_err.mag, (unsigned)i2c_err.baro, (unsigned)ppmFramesDropped(), (unsigned)tx_dropped,
         (unsigned)ubx.checksumErrors());
  // NVS writes stall tens of ms: only while disarmed (the Cli already refuses these when armed).
  if (!core.isArmed()) {
    if (cli.wantsSave())
      sayf(storageSaveSettings(core.settings()) ? "# setting tersimpan ke flash" : "ERR gagal menyimpan setting");
    if (cli.wantsMissionSave())
      sayf(storageSaveMission(core.mission()) ? "# misi tersimpan ke flash" : "ERR gagal menyimpan misi");
    if (cli.wantsMissionLoad()) {
      if (storageLoadMission(&core.mission())) sayf("# misi dimuat: %d WP", core.mission().count());
      else sayf("ERR tidak ada misi tersimpan / rusak");
    }
  }
  cli.clearSave();
}

void loop() {
  static uint32_t last_us = micros(), slot = 0, bat_ms = 0, tele_ms = 0, ev_done = 0;
  static float vbat = 0;
  static int tele_prev = 0;
  static qn::CoreInputs in;
  static qn::CoreOutputs out;

  const uint32_t lt = (uint32_t)core.settings().looptime_us;
  while ((uint32_t)(micros() - last_us) < lt) {
  }
  uint32_t now = micros();
  last_us = (now - last_us > 2 * lt) ? now : last_us + lt;  // after a stall, resync instead of bursting

  in.now_us = now;
  in.imu_ok = mpuRead(in.acc_raw, in.gyr_raw);
  uint32_t s = slot++ % 20;
  in.mag_new = s == 3 && akRead(in.mag_raw);
  in.baro_new = s == 13 && bmpReadPa(&in.baro_pa);
  if (millis() - bat_ms >= 100) {
    bat_ms = millis();
    vbat = batteryVolts(core.settings().bat_scale);
  }
  in.vbat = vbat;

  in.gps_new = false;
  portENTER_CRITICAL(&gps_mux);
  if (gps_fresh) {
    in.gps = gps_shared;
    in.gps_new = true;
    gps_fresh = false;
  }
  portEXIT_CRITICAL(&gps_mux);
  rcSnapshot(&in.rc);

  core.step(in, &out);
  motorsWrite(out.motor_us);
  digitalWrite(PIN_LED, out.led);
  if (!core.isArmed()) motorsSetRate((uint16_t)core.settings().esc_rate_hz);

  char line[LINE_CAP];
  if (xQueueReceive(rx_queue, line, 0) == pdTRUE) handleLine(line);
  if (rx_lost.exchange(0)) sayf("ERR baris perintah dibuang (lebih dari %d karakter / antrean penuh)", qn::Cli::MAX_LINE);

  const qn::Telemetry& t = core.telem();
  if (t.event_seq - ev_done > (uint32_t)qn::Telemetry::EVENTS) ev_done = t.event_seq - qn::Telemetry::EVENTS;
  for (; ev_done != t.event_seq; ev_done++) sayf("# %s", t.events[ev_done % qn::Telemetry::EVENTS]);

  int hz = cli.teleHz();
  if (hz > 0 && tele_prev == 0) cli.formatTeleHeader(sink);
  tele_prev = hz;
  if (hz > 0 && millis() - tele_ms >= 1000u / (uint32_t)hz) {
    tele_ms = millis();
    cli.formatTele(t, sink);
  }
}
