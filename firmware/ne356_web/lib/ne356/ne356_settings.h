// User settings: defaults, validation, JSON in/out. Pure C++ (no Arduino);
// persistence (Preferences) lives in src/settings_store.cpp.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "ne356_json.h"

namespace ne356 {

enum ApMode : uint8_t { AP_ALWAYS, AP_FALLBACK };
enum LedMode : uint8_t { LED_OFF, LED_ACTIVITY, LED_STATUS };
enum Chem : uint8_t { CHEM_LEAD, CHEM_AGM, CHEM_LITHIUM };

struct Settings {
  char ap_ssid[33];
  char ap_pass[64];
  uint8_t ap_mode;
  char sta_ssid[33];
  char sta_pass[64];
  char hostname[25];
  char admin_pass[33];
  bool ble_on;
  char ble_name[21];
  uint16_t ble_interval_ms;
  bool sleep_on;
  uint16_t sleep_idle_s;
  uint8_t led_mode;
  int8_t b1_cal_dv, b2_cal_dv;
  uint8_t b1_chem, b2_chem;
  bool write_on;    // bus commands allowed (SPEC section 11); needs admin_pass
  bool write_emu;   // + screen emulation while the screen is off (SPEC section 13); needs write_on
  uint16_t emu_sleep_min;  // emulated screen: sleep after this many minutes without action, 0 = never
  bool emu_isolate;  // relay disconnects the real screen while emulating (SPEC section 13); needs write_emu
  bool relay_low;    // relay input active low (relay module), else active high (transistor)
  bool setup_done;  // false = first-boot setup mode (open AP "<ap_ssid>-setup")
};

// Defaults. mac: base MAC (6 bytes), used for "NE356-XXXX" (last 2 bytes).
void settings_defaults(Settings& s, const uint8_t mac[6]);

// Replace every invalid field by its default (after loading from flash).
// Returns the number of fields that were replaced.
int settings_sanitize(Settings& s, const Settings& defaults);

struct PatchResult {
  bool ok;
  bool reboot;       // a changed key needs a restart
  bool changed;      // at least one value changed
  const char* code;  // on error: bad_json, bad_value, required, need_admin_pass, need_write_on, need_write_emu
  const char* hint;  // on error: the English hint, e.g. "8 to 63 characters" (static string)
  char field[20];    // on error: the key at fault ("" for bad_json)
  char error[96];    // on error: English text, "ap_pass: 8 to 63 characters"
};

// Apply a partial JSON object (POST /api/settings). All keys are validated
// before anything is changed: on error, s is left untouched.
// Empty string for ap_pass / sta_pass / admin_pass = unchanged;
// "-" clears admin_pass (and sta_pass). Unknown keys are ignored.
PatchResult settings_patch(Settings& s, const char* json, size_t len);

// POST /api/setup (setup mode only). Same keys and validation as settings_patch,
// plus: ap_pass and admin_pass are required (non-empty, not "-"); when sta_ssid
// is given and ap_mode is not, ap_mode becomes "fallback". On success sets
// setup_done = true (reboot is always true). On error s is left untouched.
PatchResult settings_setup(Settings& s, const char* json, size_t len);

// GET /api/settings: everything except the passwords (replaced by *_set flags).
void settings_write_json(const Settings& s, JsonOut& j);

const char* ap_mode_name(uint8_t m);
const char* led_mode_name(uint8_t m);
const char* chem_name(uint8_t c);

}  // namespace ne356
