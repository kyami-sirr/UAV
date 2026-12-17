#include <driver/ledc.h>
#include <soc/ledc_struct.h>
#include "hal_io.h"
#include <Arduino.h>
#include <Preferences.h>
#include "hal_board.h"

// ---------------- PPM (v36 t3.3 whole-frame ISR) ----------------
// A frame is used only when every pulse is valid, it has >= 6 channels, and the channel count matches the
// previous frame; otherwise the whole frame is dropped and the previous values are kept.
static portMUX_TYPE ppm_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t ppm_last_time = 0, ppm_good_time = 0, ppm_dropped = 0;
static volatile uint8_t ppm_channel = 0;
static volatile bool ppm_bad = false, ppm_seen = false;
static volatile uint16_t ppm_tmp[8];
static volatile uint16_t ppm_val[8] = {1500, 1500, 1000, 1500, 1000, 1000, 1500, 1500};

static void IRAM_ATTR ppmIsr() {
  static uint8_t n_prev = 0;
  uint32_t now = micros();
  uint32_t width = now - ppm_last_time;
  ppm_last_time = now;
  if (width > 3000) {  // sync gap = end of frame
    if (!ppm_bad && ppm_channel >= 6 && ppm_channel == n_prev) {
      int nk = ppm_channel < 8 ? ppm_channel : 8;
      portENTER_CRITICAL_ISR(&ppm_mux);
      for (int i = 0; i < nk; i++) ppm_val[i] = ppm_tmp[i];
      ppm_good_time = now;
      ppm_seen = true;
      portEXIT_CRITICAL_ISR(&ppm_mux);
    } else if (ppm_channel > 0 && n_prev != 0) {
      ppm_dropped = ppm_dropped + 1;
    }
    n_prev = ppm_channel;
    ppm_channel = 0;
    ppm_bad = false;
  } else if (ppm_channel < 16) {
    if (ppm_channel < 8 && width > 900 && width < 2100) ppm_tmp[ppm_channel] = (uint16_t)width;
    else if (ppm_channel < 8) ppm_bad = true;
    ppm_channel = ppm_channel + 1;
  }
}

void ppmBegin() {
  pinMode(PIN_PPM, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_PPM), ppmIsr, RISING);
}

void rcSnapshot(qn::RcInput* rc) {
  portENTER_CRITICAL(&ppm_mux);
  for (int i = 0; i < 8; i++) rc->ch[i] = ppm_val[i];
  uint32_t good = ppm_good_time;
  bool seen = ppm_seen;
  portEXIT_CRITICAL(&ppm_mux);
  uint32_t age = seen ? (micros() - good) / 1000u : 0xFFFFFFFFu;
  if (age > 10000u) {  // micros() wraps after ~71.6 min: forget a stale frame so it can never look fresh again
    portENTER_CRITICAL(&ppm_mux);
    if (ppm_good_time == good) ppm_seen = false;
    portEXIT_CRITICAL(&ppm_mux);
    age = 0xFFFFFFFFu;
  }
  rc->frame_age_ms = age;
}

uint32_t ppmFramesDropped() { return ppm_dropped; }

// ---------------- Motors (LEDC, 14-bit) ----------------
static const uint8_t MOTOR_BITS = 14;
static uint32_t motor_rate = 400;
static uint16_t motor_last[4] = {1000, 1000, 1000, 1000};

bool motorsInit(uint16_t esc_rate_hz) {
  motor_rate = esc_rate_hz;
  bool ok = true;
  for (int i = 0; i < 4; i++) ok &= ledcAttachChannel(PIN_MOTOR[i], motor_rate, MOTOR_BITS, i);  // channel i: motorsWrite writes it directly
  motorsWrite(motor_last);
  return ok;
}

void motorsSetRate(uint16_t esc_rate_hz) {
  if (esc_rate_hz == motor_rate) return;
  motor_rate = esc_rate_hz;
  for (int i = 0; i < 4; i++) ledcChangeFrequency(PIN_MOTOR[i], motor_rate, MOTOR_BITS);
  motorsWrite(motor_last);  // duty depends on the rate: rewrite so the pulse width stays the same
}

void motorsWrite(const uint16_t us[4]) {
  for (int i = 0; i < 4; i++) {
    motor_last[i] = us[i];
    uint32_t u = us[i] > 2000 ? 2000 : us[i];
    // ledcWrite -> ledc_update_duty blocks ~1 ms per channel on core 3.x (loop ran at 5 ms).
    // v36 path: set the duty, then latch it with duty_start; takes effect at the next PWM period.
    ledc_set_duty(LEDC_HIGH_SPEED_MODE, (ledc_channel_t)i, (uint32_t)((uint64_t)u * motor_rate * (1u << MOTOR_BITS) / 1000000u));
    LEDC.channel_group[0].channel[i].conf1.duty_start = 1;
  }
}

// ---------------- Battery ----------------
float batteryVolts(float scale) {
  int raw = analogRead(PIN_BAT);
  return ((float)raw / 4095.0f) * 3.3f / BAT_DIVIDER * scale;
}

// ---------------- GPS ----------------
void gpsBegin() {
  uint8_t seq[128];
  int n = qn::ubxConfigSequence(seq, sizeof seq, 115200);
  if (n <= 0) return;
  // First message is CFG-PRT: 6-byte header + payload length + 2 checksum bytes.
  int prt_len = 8 + (seq[4] | seq[5] << 8);
  static const uint32_t old_baud[] = {9600, 38400, 57600, 115200};
  for (uint32_t b : old_baud) {
    Serial2.begin(b, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    Serial2.write(seq, prt_len);
    Serial2.flush();
    delay(100);
  }
  Serial2.begin(115200, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  delay(100);
  Serial2.write(seq + prt_len, n - prt_len);  // RATE, MSG (NAV-PVT), NAV5
  Serial2.flush();
}

bool gpsPoll(qn::UbxParser& p) {
  bool got = false;
  int n = Serial2.available();
  while (n-- > 0) got |= p.feed((uint8_t)Serial2.read());
  return got;
}

// ---------------- Storage (NVS) ----------------
static Preferences prefs;
static uint8_t blob[1024];

bool storageLoadSettings(qn::Settings* s) {
  qn::settingsDefaults(s);
  if (!prefs.begin("quadnav", true)) return false;
  size_t n = prefs.getBytes("settings", blob, sizeof blob);
  prefs.end();
  return n > 0 && qn::settingsDeserialize(s, blob, (int)n);
}

bool storageSaveSettings(const qn::Settings& s) {
  int n = qn::settingsSerialize(s, blob, sizeof blob);
  if (n <= 0 || !prefs.begin("quadnav", false)) return false;
  bool ok = prefs.putBytes("settings", blob, n) == (size_t)n;
  prefs.end();
  return ok;
}

bool storageLoadMission(qn::Mission* m) {
  if (!prefs.begin("quadnav", true)) return false;
  size_t n = prefs.getBytes("mission", blob, sizeof blob);
  prefs.end();
  return n > 0 && m->deserialize(blob, (int)n);
}

bool storageSaveMission(const qn::Mission& m) {
  int n = m.serialize(blob, sizeof blob);
  if (n <= 0 || !prefs.begin("quadnav", false)) return false;
  bool ok = prefs.putBytes("mission", blob, n) == (size_t)n;
  prefs.end();
  return ok;
}

bool storageImportOldAccCal(qn::Settings* s) {
  if (s->acc_off_x != 0 || s->acc_off_y != 0 || s->acc_off_z != 0) return false;
  if (!prefs.begin("drone_data", true)) return false;
  bool has = prefs.isKey("AccX") && prefs.isKey("AccY") && prefs.isKey("AccZ");
  float x = prefs.getFloat("AccX", 0), y = prefs.getFloat("AccY", 0), z = prefs.getFloat("AccZ", 0);
  has = has && fabsf(x) <= 0.5f && fabsf(y) <= 0.5f && fabsf(z) <= 0.5f;  // settings range for acc_off_*
  if (has) {
    // v36 stored FLU offsets with 1 g already removed from Z; FRD = (x, -y, -z).
    s->acc_off_x = x;
    s->acc_off_y = -y;
    s->acc_off_z = -z;
  }
  prefs.end();
  return has;
}
