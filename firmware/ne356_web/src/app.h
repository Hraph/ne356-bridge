// Shared application state and services (main.cpp) used by the web server.
#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "ne356_cmd.h"
#include "ne356_emu.h"
#include "ne356_json.h"
#include "ne356_model.h"
#include "ne356_settings.h"

#define FW_VERSION "1.0.0"
#define FW_BUILD __DATE__ " " __TIME__

namespace app {

// The bus model. Every access must hold `lock` (bus task + loop task).
extern ne356::Model model;
extern SemaphoreHandle_t lock;
// Bus commands (SPEC section 11). Guarded by `lock` too; only the bus task transmits.
extern ne356::CmdEngine cmd;
// Screen emulation (SPEC section 13): master while the screen is off. Guarded by `lock`.
extern ne356::ScreenEmu emu;
// Commands may be sent now: the real screen polls, or the emulation is ready. Caller holds lock.
bool busReady();
// Ends the screen emulation cleanly (screen-off frame), waiting up to 1.5 s.
// Loop task only, without holding lock (before an OTA or a restart).
void stopEmu(uint8_t reason);
// Isolation relay follows the emulation (no-op without option emu_isolate).
void relayStep();
// true when bus writing is active: setting write_on + admin password + setup done (fixed at boot).
bool writeEnabled();

// RAII guard for app::lock.
struct Lock {
  Lock() { xSemaphoreTake(lock, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(lock); }
  Lock(const Lock&) = delete;
  Lock& operator=(const Lock&) = delete;
};

// Settings: only touched from the loop task (setup, web handlers).
extern ne356::Settings settings;
extern ne356::Settings defaults;

// Adds a "note" event (<= 40 bytes) and logs it on the USB serial port.
void note(uint8_t code, const char* arg = "");  // journal note (NoteCode)
// Restart after delay_ms (lets the HTTP response go out first).
void requestReboot(uint32_t delay_ms);
// Saves settings to flash (Preferences, namespace "ne356").
bool saveSettings();
// Applies the settings that do not need a restart (BLE interval, calibration, LED, sleep).
void applyLiveSettings();
// Erases all settings (factory reset); the caller reboots.
void eraseSettings();
// Writes the /api/info object.
void writeInfo(ne356::JsonOut& j);
// Called by the web server when the AP interface comes up (captive DNS).
bool apOn();
// Before a Wi-Fi scan: pauses a station that is trying to connect (the IDF
// refuses to scan meanwhile). The Wi-Fi loop resumes it after the scan.
void wifiScanHold();

}  // namespace app

// Preferences adapter (settings_store.cpp).
void settings_load(ne356::Settings& s, const ne356::Settings& defaults);
bool settings_save(const ne356::Settings& s);
void settings_erase();
