#include "ne356_settings.h"

#include <ArduinoJson.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

namespace ne356 {

static const char* const AP_MODES[] = {"always", "fallback"};
static const char* const LED_MODES[] = {"off", "activity", "status"};
static const char* const CHEMS[] = {"lead", "agm", "lithium"};

const char* ap_mode_name(uint8_t m) { return m < 2 ? AP_MODES[m] : AP_MODES[0]; }
const char* led_mode_name(uint8_t m) { return m < 3 ? LED_MODES[m] : LED_MODES[1]; }
const char* chem_name(uint8_t c) { return c < 3 ? CHEMS[c] : CHEMS[1]; }

namespace {

enum FType : uint8_t { T_STR, T_BOOL, T_U16, T_I8, T_ENUM };
enum : uint8_t {
  F_REBOOT = 1,
  F_PASS = 2,       // write-only; "" = unchanged
  F_CLEAR = 4,      // "-" clears it
  F_HOST = 8,       // [a-z0-9-] only
  F_ZERO_OK = 16,   // length 0 allowed besides [min, max]
};

struct Field {
  const char* key;
  FType type;
  size_t off;
  size_t size;      // storage size (strings: buffer size)
  int32_t min, max; // length for strings, value for numbers
  uint8_t flags;
  const char* const* names;  // T_ENUM
  uint8_t nnames;
  const char* err;  // hint after "key: " (PatchResult.hint)
};

#define OFF(f) offsetof(Settings, f), sizeof(((Settings*)0)->f)

const Field FIELDS[] = {
    {"ap_ssid", T_STR, OFF(ap_ssid), 1, 32, F_REBOOT, nullptr, 0, "1 to 32 characters"},
    {"ap_pass", T_STR, OFF(ap_pass), 8, 63, F_REBOOT | F_PASS, nullptr, 0, "8 to 63 characters"},
    {"ap_mode", T_ENUM, OFF(ap_mode), 0, 0, F_REBOOT, AP_MODES, 2, "always or fallback"},
    {"sta_ssid", T_STR, OFF(sta_ssid), 0, 32, F_REBOOT, nullptr, 0, "0 to 32 characters"},
    {"sta_pass", T_STR, OFF(sta_pass), 8, 63, F_REBOOT | F_PASS | F_CLEAR | F_ZERO_OK, nullptr, 0,
     "0 or 8 to 63 characters"},
    {"hostname", T_STR, OFF(hostname), 1, 24, F_REBOOT | F_HOST, nullptr, 0, "1 to 24 characters among a-z, 0-9 and -"},
    {"admin_pass", T_STR, OFF(admin_pass), 0, 32, F_PASS | F_CLEAR, nullptr, 0, "0 to 32 characters"},
    {"ble_on", T_BOOL, OFF(ble_on), 0, 1, F_REBOOT, nullptr, 0, "true or false"},
    {"ble_name", T_STR, OFF(ble_name), 1, 20, F_REBOOT, nullptr, 0, "1 to 20 characters"},
    {"ble_interval_ms", T_U16, OFF(ble_interval_ms), 100, 10000, 0, nullptr, 0, "integer from 100 to 10000"},
    {"sleep_on", T_BOOL, OFF(sleep_on), 0, 1, 0, nullptr, 0, "true or false"},
    {"sleep_idle_s", T_U16, OFF(sleep_idle_s), 30, 3600, 0, nullptr, 0, "integer from 30 to 3600"},
    {"led_mode", T_ENUM, OFF(led_mode), 0, 0, 0, LED_MODES, 3, "off, activity or status"},
    {"b1_cal_dv", T_I8, OFF(b1_cal_dv), -20, 20, 0, nullptr, 0, "integer from -20 to 20"},
    {"b2_cal_dv", T_I8, OFF(b2_cal_dv), -20, 20, 0, nullptr, 0, "integer from -20 to 20"},
    {"b1_chem", T_ENUM, OFF(b1_chem), 0, 0, 0, CHEMS, 3, "lead, agm or lithium"},
    {"write_on", T_BOOL, OFF(write_on), 0, 1, F_REBOOT, nullptr, 0, "true or false"},
    {"write_emu", T_BOOL, OFF(write_emu), 0, 1, F_REBOOT, nullptr, 0, "true or false"},
    {"emu_sleep_min", T_U16, OFF(emu_sleep_min), 0, 1440, 0, nullptr, 0, "integer from 0 (never) to 1440"},
    {"emu_isolate", T_BOOL, OFF(emu_isolate), 0, 1, F_REBOOT, nullptr, 0, "true or false"},
    {"relay_low", T_BOOL, OFF(relay_low), 0, 1, F_REBOOT, nullptr, 0, "true or false"},
    {"b2_chem", T_ENUM, OFF(b2_chem), 0, 0, 0, CHEMS, 3, "lead, agm or lithium"},
};
const size_t NFIELDS = sizeof(FIELDS) / sizeof(FIELDS[0]);

#undef OFF

inline uint8_t* ptr(Settings& s, const Field& f) { return (uint8_t*)&s + f.off; }
inline const uint8_t* ptr(const Settings& s, const Field& f) { return (const uint8_t*)&s + f.off; }

bool str_ok(const Field& f, const char* v, size_t n) {
  if (n >= f.size) return false;
  if (!(n == 0 && (f.flags & F_ZERO_OK)) && (n < (size_t)f.min || n > (size_t)f.max)) return false;
  if (memchr(v, 0, n)) return false;
  if (f.flags & F_HOST) {
    for (size_t i = 0; i < n; i++) {
      char c = v[i];
      if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-')) return false;
    }
  }
  return true;
}

// Is the stored value of f valid?
bool field_ok(const Settings& s, const Field& f) {
  const uint8_t* p = ptr(s, f);
  switch (f.type) {
    case T_STR: {
      const char* v = (const char*)p;
      size_t n = strnlen(v, f.size);
      return n < f.size && str_ok(f, v, n);
    }
    case T_BOOL: return *p <= 1;
    case T_U16: {
      uint16_t v;
      memcpy(&v, p, 2);
      return v >= f.min && v <= f.max;
    }
    case T_I8: {
      int8_t v = (int8_t)*p;
      return v >= f.min && v <= f.max;
    }
    case T_ENUM: return *p < f.nnames;
  }
  return false;
}

bool field_equal(const Settings& a, const Settings& b, const Field& f) {
  if (f.type == T_STR) return strncmp((const char*)ptr(a, f), (const char*)ptr(b, f), f.size) == 0;
  return memcmp(ptr(a, f), ptr(b, f), f.size) == 0;
}

void copy_field(Settings& dst, const Settings& src, const Field& f) { memcpy(ptr(dst, f), ptr(src, f), f.size); }

// Validate v for field f and store it into s. Returns false on error.
bool set_field(Settings& s, const Field& f, JsonVariantConst v) {
  uint8_t* p = ptr(s, f);
  switch (f.type) {
    case T_STR: {
      if (!v.is<const char*>()) return false;
      const char* str = v.as<const char*>();
      size_t n = strlen(str);
      if ((f.flags & F_PASS) && n == 0) return true;  // unchanged
      if ((f.flags & F_CLEAR) && n == 1 && str[0] == '-') {
        memset(p, 0, f.size);
        return true;
      }
      if (!str_ok(f, str, n)) return false;
      memset(p, 0, f.size);
      memcpy(p, str, n);
      return true;
    }
    case T_BOOL:
      if (!v.is<bool>()) return false;
      *p = v.as<bool>() ? 1 : 0;
      return true;
    case T_U16:
    case T_I8: {
      if (!v.is<int32_t>()) return false;
      int32_t x = v.as<int32_t>();
      if (x < f.min || x > f.max) return false;
      if (f.type == T_U16) {
        uint16_t u = (uint16_t)x;
        memcpy(p, &u, 2);
      } else {
        *p = (uint8_t)(int8_t)x;
      }
      return true;
    }
    case T_ENUM: {
      if (!v.is<const char*>()) return false;
      const char* str = v.as<const char*>();
      for (uint8_t i = 0; i < f.nnames; i++) {
        if (strcmp(str, f.names[i]) == 0) {
          *p = i;
          return true;
        }
      }
      return false;
    }
  }
  return false;
}

}  // namespace

void settings_defaults(Settings& s, const uint8_t mac[6]) {
  memset(&s, 0, sizeof(s));
  snprintf(s.ap_ssid, sizeof s.ap_ssid, "NE356-%02X%02X", mac[4], mac[5]);
  strcpy(s.ap_pass, "westfalia");
  s.ap_mode = AP_ALWAYS;
  strcpy(s.hostname, "ne356");
  s.ble_on = true;
  strcpy(s.ble_name, "NE356");
  s.ble_interval_ms = 500;
  s.sleep_on = false;
  s.sleep_idle_s = 120;
  s.emu_sleep_min = 10;
  s.led_mode = LED_ACTIVITY;
  s.b1_cal_dv = s.b2_cal_dv = 0;
  s.b1_chem = s.b2_chem = CHEM_AGM;
}

int settings_sanitize(Settings& s, const Settings& defaults) {
  int fixed = 0;
  for (size_t i = 0; i < NFIELDS; i++) {
    if (!field_ok(s, FIELDS[i])) {
      copy_field(s, defaults, FIELDS[i]);
      fixed++;
    }
  }
  return fixed;
}

// Records an error: stable code, field (may be ""), hint (may be ""), and
// the English text "field: hint" (or the bare text when there is no field).
static void fail(PatchResult& r, const char* code, const char* field, const char* hint) {
  r.ok = false;
  r.code = code;
  r.hint = hint;
  snprintf(r.field, sizeof r.field, "%s", field);
  if (field[0]) snprintf(r.error, sizeof r.error, "%s: %s", field, hint);
  else snprintf(r.error, sizeof r.error, "%s", hint);
}

static void clear(PatchResult& r) {
  r.ok = false;
  r.reboot = false;
  r.changed = false;
  r.code = "";
  r.hint = "";
  r.field[0] = 0;
  r.error[0] = 0;
}

PatchResult settings_patch(Settings& s, const char* json, size_t len) {
  PatchResult r;
  clear(r);

  JsonDocument doc;
  DeserializationError de = deserializeJson(doc, json, len);
  if (de || !doc.is<JsonObjectConst>()) {
    fail(r, "bad_json", "", "invalid JSON");
    return r;
  }
  Settings tmp = s;
  for (JsonPairConst kv : doc.as<JsonObjectConst>()) {
    const char* key = kv.key().c_str();
    const Field* f = nullptr;
    for (size_t i = 0; i < NFIELDS; i++) {
      if (strcmp(FIELDS[i].key, key) == 0) {
        f = &FIELDS[i];
        break;
      }
    }
    if (!f) continue;  // unknown keys (e.g. "ap_pass_set" from an export) are ignored
    if (!set_field(tmp, *f, kv.value())) {
      fail(r, "bad_value", f->key, f->err);
      return r;
    }
  }
  // Bus commands need an admin password (they would otherwise be open to
  // anyone on the access point).
  if (tmp.write_on && !tmp.admin_pass[0]) {
    fail(r, "need_admin_pass", "write_on", "set an admin password first");
    return r;
  }
  // The screen emulation depends on write_on: asking for it without write_on
  // is an error, turning write_on off clears it.
  if (tmp.write_emu && !tmp.write_on) {
    if (doc["write_emu"] == true) {
      fail(r, "need_write_on", "write_emu", "enable box control first (write_on)");
      return r;
    }
    tmp.write_emu = false;
  }
  if (tmp.emu_isolate && !tmp.write_emu) {  // isolation only serves the emulation
    if (doc["emu_isolate"] == true) {
      fail(r, "need_write_emu", "emu_isolate", "enable the emulated screen first (write_emu)");
      return r;
    }
    tmp.emu_isolate = false;
  }
  for (size_t i = 0; i < NFIELDS; i++) {
    if (!field_equal(tmp, s, FIELDS[i])) {
      r.changed = true;
      if (FIELDS[i].flags & F_REBOOT) r.reboot = true;
    }
  }
  s = tmp;
  r.ok = true;
  return r;
}

PatchResult settings_setup(Settings& s, const char* json, size_t len) {
  PatchResult r;
  clear(r);

  JsonDocument doc;
  if (deserializeJson(doc, json, len) || !doc.is<JsonObjectConst>()) {
    fail(r, "bad_json", "", "invalid JSON");
    return r;
  }
  JsonObjectConst o = doc.as<JsonObjectConst>();
  // Required secrets: an empty string would mean "unchanged" for settings_patch.
  static const char* const REQUIRED[] = {"ap_pass", "admin_pass"};
  for (const char* k : REQUIRED) {
    JsonVariantConst v = o[k];
    if (!v.is<const char*>() || !v.as<const char*>()[0] || strcmp(v.as<const char*>(), "-") == 0) {
      fail(r, "required", k, "required");
      return r;
    }
  }
  Settings tmp = s;
  PatchResult p = settings_patch(tmp, json, len);
  if (!p.ok) return p;
  if (tmp.sta_ssid[0] && o["ap_mode"].isNull()) tmp.ap_mode = AP_FALLBACK;
  tmp.setup_done = true;
  s = tmp;
  r.ok = true;
  r.changed = true;
  r.reboot = true;
  return r;
}

void settings_write_json(const Settings& s, JsonOut& j) {
  j.beginObj();
  j.kv("ap_ssid", s.ap_ssid);
  j.kvB("ap_pass_set", s.ap_pass[0] != 0);
  j.kv("ap_mode", ap_mode_name(s.ap_mode));
  j.kv("sta_ssid", s.sta_ssid);
  j.kvB("sta_pass_set", s.sta_pass[0] != 0);
  j.kv("hostname", s.hostname);
  j.kvB("admin_pass_set", s.admin_pass[0] != 0);
  j.kvB("ble_on", s.ble_on);
  j.kv("ble_name", s.ble_name);
  j.kvU("ble_interval_ms", s.ble_interval_ms);
  j.kvB("sleep_on", s.sleep_on);
  j.kvU("sleep_idle_s", s.sleep_idle_s);
  j.kv("led_mode", led_mode_name(s.led_mode));
  j.kvI("b1_cal_dv", s.b1_cal_dv);
  j.kvI("b2_cal_dv", s.b2_cal_dv);
  j.kv("b1_chem", chem_name(s.b1_chem));
  j.kv("b2_chem", chem_name(s.b2_chem));
  j.kvB("write_on", s.write_on);
  j.kvB("write_emu", s.write_emu);
  j.kvU("emu_sleep_min", s.emu_sleep_min);
  j.kvB("emu_isolate", s.emu_isolate);
  j.kvB("relay_low", s.relay_low);
  j.kvB("setup", !s.setup_done);
  j.endObj();
}

}  // namespace ne356
