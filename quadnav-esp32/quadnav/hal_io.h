// PPM input, ESC outputs, battery ADC, GPS UART and NVS storage.
#pragma once
#include <stdint.h>
#include "fc_core.h"

void ppmBegin();
void rcSnapshot(qn::RcInput* rc);  // last complete frame + its age
uint32_t ppmFramesDropped();

bool motorsInit(uint16_t esc_rate_hz);  // writes 1000 us on all four outputs immediately; false if LEDC attach failed
void motorsSetRate(uint16_t esc_rate_hz);
void motorsWrite(const uint16_t us[4]);

float batteryVolts(float scale);

void gpsBegin();                   // blocking (~1 s): configures the u-blox and leaves UART2 at 115200
bool gpsPoll(qn::UbxParser& p);    // drains UART2; true if a NAV-PVT completed

bool storageLoadSettings(qn::Settings* s);  // defaults first; true if a stored copy was applied
bool storageSaveSettings(const qn::Settings& s);
bool storageLoadMission(qn::Mission* m);
bool storageSaveMission(const qn::Mission& m);
bool storageImportOldAccCal(qn::Settings* s);  // true if v36's acc calibration was imported
