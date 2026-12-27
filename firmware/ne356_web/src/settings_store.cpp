// Preferences (NVS) persistence of ne356::Settings, namespace "ne356".
// Every key is optional: a missing or invalid value falls back to its default.
#include <Preferences.h>

#include "app.h"

using namespace ne356;

static const char* NS = "ne356";

static void get_str(Preferences& p, const char* key, char* out, size_t size) {
  if (!p.isKey(key)) return;
  char tmp[72];
  size_t n = p.getString(key, tmp, sizeof tmp);
  if (n == 0 || n > size) return;  // n includes the NUL; 0 = error
  memcpy(out, tmp, n);
  out[n - 1] = 0;
}

void settings_load(Settings& s, const Settings& defaults) {
  s = defaults;
  Preferences p;
  if (!p.begin(NS, false)) return;
  get_str(p, "ap_ssid", s.ap_ssid, sizeof s.ap_ssid);
  get_str(p, "ap_pass", s.ap_pass, sizeof s.ap_pass);
  get_str(p, "sta_ssid", s.sta_ssid, sizeof s.sta_ssid);
  get_str(p, "sta_pass", s.sta_pass, sizeof s.sta_pass);
  get_str(p, "hostname", s.hostname, sizeof s.hostname);
  get_str(p, "admin_pass", s.admin_pass, sizeof s.admin_pass);
  get_str(p, "ble_name", s.ble_name, sizeof s.ble_name);
  if (p.isKey("ap_mode")) s.ap_mode = p.getUChar("ap_mode", s.ap_mode);
  if (p.isKey("ble_on")) s.ble_on = p.getBool("ble_on", s.ble_on);
  if (p.isKey("ble_interval_ms")) s.ble_interval_ms = p.getUShort("ble_interval_ms", s.ble_interval_ms);
  if (p.isKey("sleep_on")) s.sleep_on = p.getBool("sleep_on", s.sleep_on);
  if (p.isKey("sleep_idle_s")) s.sleep_idle_s = p.getUShort("sleep_idle_s", s.sleep_idle_s);
  if (p.isKey("led_mode")) s.led_mode = p.getUChar("led_mode", s.led_mode);
  if (p.isKey("b1_cal_dv")) s.b1_cal_dv = p.getChar("b1_cal_dv", s.b1_cal_dv);
  if (p.isKey("b2_cal_dv")) s.b2_cal_dv = p.getChar("b2_cal_dv", s.b2_cal_dv);
  if (p.isKey("b1_chem")) s.b1_chem = p.getUChar("b1_chem", s.b1_chem);
  if (p.isKey("b2_chem")) s.b2_chem = p.getUChar("b2_chem", s.b2_chem);
  if (p.isKey("write_on")) s.write_on = p.getBool("write_on", false);
  if (p.isKey("write_emu")) s.write_emu = p.getBool("write_emu", false);
  if (p.isKey("emu_sleep_min")) s.emu_sleep_min = p.getUShort("emu_sleep_min", s.emu_sleep_min);
  if (p.isKey("emu_isolate")) s.emu_isolate = p.getBool("emu_isolate", false);
  if (p.isKey("relay_low")) s.relay_low = p.getBool("relay_low", false);
  if (p.isKey("setup_done")) s.setup_done = p.getBool("setup_done", false);
  p.end();
  int fixed = settings_sanitize(s, defaults);
  if (fixed) Serial.printf("settings: %d invalid value(s) replaced by defaults\n", fixed);
}

bool settings_save(const Settings& s) {
  Preferences p;
  if (!p.begin(NS, false)) return false;
  bool ok = true;
  ok &= p.putString("ap_ssid", s.ap_ssid) == strlen(s.ap_ssid);
  ok &= p.putString("ap_pass", s.ap_pass) == strlen(s.ap_pass);
  ok &= p.putString("sta_ssid", s.sta_ssid) == strlen(s.sta_ssid);
  ok &= p.putString("sta_pass", s.sta_pass) == strlen(s.sta_pass);
  ok &= p.putString("hostname", s.hostname) == strlen(s.hostname);
  ok &= p.putString("admin_pass", s.admin_pass) == strlen(s.admin_pass);
  ok &= p.putString("ble_name", s.ble_name) == strlen(s.ble_name);
  ok &= p.putUChar("ap_mode", s.ap_mode) == 1;
  ok &= p.putBool("ble_on", s.ble_on) == 1;
  ok &= p.putUShort("ble_interval_ms", s.ble_interval_ms) == 2;
  ok &= p.putBool("sleep_on", s.sleep_on) == 1;
  ok &= p.putUShort("sleep_idle_s", s.sleep_idle_s) == 2;
  ok &= p.putUChar("led_mode", s.led_mode) == 1;
  ok &= p.putChar("b1_cal_dv", s.b1_cal_dv) == 1;
  ok &= p.putChar("b2_cal_dv", s.b2_cal_dv) == 1;
  ok &= p.putUChar("b1_chem", s.b1_chem) == 1;
  ok &= p.putUChar("b2_chem", s.b2_chem) == 1;
  ok &= p.putBool("write_on", s.write_on) == 1;
  if (p.isKey("write_floor")) p.remove("write_floor");  // removed option (firmware of 27/12/2026)
  ok &= p.putBool("write_emu", s.write_emu) == 1;
  ok &= p.putUShort("emu_sleep_min", s.emu_sleep_min) == 2;
  ok &= p.putBool("emu_isolate", s.emu_isolate) == 1;
  ok &= p.putBool("relay_low", s.relay_low) == 1;
  ok &= p.putBool("setup_done", s.setup_done) == 1;
  p.end();
  return ok;
}

void settings_erase() {
  Preferences p;
  if (p.begin(NS, false)) {
    p.clear();
    p.end();
  }
}
