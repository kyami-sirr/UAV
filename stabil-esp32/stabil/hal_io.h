#pragma once
#include <stdint.h>
#include "sb_settings.h"

bool motorsInit(uint16_t esc_rate_hz);  // writes 1000 us on all four outputs immediately; false if LEDC attach failed
void motorsSetRate(uint16_t esc_rate_hz);
void motorsWrite(const uint16_t us[4]);
bool storageLoadSettings(sb::Settings* s);  // defaults first; true if a stored copy was applied
bool storageSaveSettings(const sb::Settings& s);
