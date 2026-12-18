// Motors (LEDC with the direct duty write proven in QuadNav) and NVS settings.
#include "hal_io.h"
#include <Arduino.h>
#include <Preferences.h>
#include <driver/ledc.h>
#include <soc/ledc_struct.h>
#include "hal_board.h"

static const uint8_t MOTOR_BITS = 14;
static uint32_t motor_rate = 490;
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
    // ledcWrite -> ledc_update_duty blocks ~1 ms per channel on core 3.x; set the duty and latch it with duty_start.
    ledc_set_duty(LEDC_HIGH_SPEED_MODE, (ledc_channel_t)i, (uint32_t)((uint64_t)u * motor_rate * (1u << MOTOR_BITS) / 1000000u));
    LEDC.channel_group[0].channel[i].conf1.duty_start = 1;
  }
}

static Preferences prefs;
static uint8_t blob[512];

bool storageLoadSettings(sb::Settings* s) {
  sb::settingsDefaults(s);
  if (!prefs.begin("stabil", true)) return false;
  size_t n = prefs.getBytes("settings", blob, sizeof blob);
  prefs.end();
  return n > 0 && sb::settingsDeserialize(s, blob, (int)n);
}

bool storageSaveSettings(const sb::Settings& s) {
  int n = sb::settingsSerialize(s, blob, sizeof blob);
  if (n <= 0 || !prefs.begin("stabil", false)) return false;
  bool ok = prefs.putBytes("settings", blob, n) == (size_t)n;
  prefs.end();
  return ok;
}
