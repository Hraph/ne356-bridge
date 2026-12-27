// HTTP API (SPEC section 3). JSON is produced by the pure C++ model/settings
// code through sinks: small answers are rendered into a buffer under the model
// lock, large ones (history, frames, events) are copied to a heap snapshot
// under the lock and streamed (chunked) after releasing it.
#include "web.h"

#include <ArduinoJson.h>
#include <DNSServer.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_task_wdt.h>
#include <lwip/sockets.h>

#include <new>

#include <esp_timer.h>

#include "app.h"
#include "web_index.h"

using namespace ne356;

// WebServer that gives up on a client as soon as one write comes back short.
// A phone that leaves the AP or locks its screen does not close the TCP
// connection: each WiFiClient::write() to it then waits ~10 s (10 select()
// retries of 1 s) and a streamed answer is ~30 chunks of 3 writes. After the
// first short write the socket is dropped and the chunked mode cleared, so the
// remaining writes and _finalizeResponse() return at once.
class NeServer : public WebServer {
 public:
  using WebServer::WebServer;
  bool aborted() const { return aborted_; }
  void newRequest() { aborted_ = false; }

 protected:
  size_t _currentClientWrite(const char* b, size_t l) override { return guard(_currentClient.write(b, l), l); }
  size_t _currentClientWrite_P(PGM_P b, size_t l) override { return guard(_currentClient.write_P(b, l), l); }

 private:
  size_t guard(size_t written, size_t wanted) {
    if (aborted_ || written != wanted) {
      aborted_ = true;
      _chunked = false;
      _currentClient.stop();
    }
    return written;
  }
  bool aborted_ = false;
};

static NeServer server(80);
static DNSServer dns;
static bool dnsOn = false;
static uint32_t lastRequestMs = 0;
static bool scanStarted = false;

static const char* JSON_TYPE = "application/json; charset=utf-8";

// ------------------------------------------------------------------ helpers

static void touch() {
  lastRequestMs = millis();
  if (!lastRequestMs) lastRequestMs = 1;
}

static void noCache() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
}

static void sendJson(int code, const char* body) {
  noCache();
  server.send(code, JSON_TYPE, body);
}

// Error body: {"ok":false,"error":"<English text>","code":"<stable id>"}
// plus an optional extra key (OTA "detail"). The page translates the code;
// other clients can show the text.
static void sendError(int status, const char* code, const char* msg, const char* extraKey = nullptr,
                      const char* extraVal = nullptr) {
  char buf[320];
  BufSink bs(buf, sizeof buf);
  {
    JsonOut j(BufSink::write, &bs);
    j.beginObj();
    j.kvB("ok", false);
    j.kv("error", msg);
    j.kv("code", code);
    if (extraKey) j.kv(extraKey, extraVal ? extraVal : "");
    j.endObj();
  }
  if (bs.overflow) return sendJson(status, "{\"ok\":false,\"error\":\"error\",\"code\":\"too_long\"}");
  sendJson(status, buf);
}

// Settings validation error: adds "field" and "hint" (SPEC section 9).
static void sendPatchError(const PatchResult& r) {
  char buf[320];
  BufSink bs(buf, sizeof buf);
  {
    JsonOut j(BufSink::write, &bs);
    j.beginObj();
    j.kvB("ok", false);
    j.kv("error", r.error);
    j.kv("code", r.code);
    j.kv("field", r.field);
    j.kv("hint", r.hint);
    j.endObj();
  }
  sendJson(400, buf);
}

static bool viaAP() {
  return (WiFi.getMode() & WIFI_AP) && server.client().localIP() == WiFi.softAPIP();
}

static void redirectTo(const String& url) {
  noCache();
  server.sendHeader("Location", url);
  server.send(302, "text/plain", "");
}

static String apHome() { return String("http://") + WiFi.softAPIP().toString() + "/"; }

// The loop task is watched by the task watchdog (main.cpp). Long transfers
// call this after every piece that made progress.
static void wdtFeed() { esp_task_wdt_reset(); }

// Cross-site request check for every POST. A browser always sends Origin on a
// cross-origin POST (also in no-cors mode): it must name this host. Requests
// without Origin (curl, scripts) are accepted.
static bool sameOrigin() {
  String o = server.header("Origin");
  if (!o.length()) return true;
  int p = o.indexOf("://");
  if (p >= 0) o = o.substring(p + 3);
  return o.equalsIgnoreCase(server.hostHeader());
}

// JSON POST bodies must be sent as application/json: a cross-site form or a
// no-cors fetch can only send text/plain, urlencoded or multipart without a
// preflight (which this server never answers). Sends the 415 itself.
static bool jsonPostOk() {
  String ct = server.header("Content-Type");
  ct.toLowerCase();
  if (!ct.startsWith("application/json")) {
    sendError(415, "bad_content_type", "Content-Type: application/json required");
    return false;
  }
  return true;
}

// Basic auth (user "admin") when admin_pass is set. Sends the 401 itself.
static bool authorized() {
  if (!app::settings.admin_pass[0]) return true;
  if (server.authenticate("admin", app::settings.admin_pass)) return true;
  server.sendHeader("WWW-Authenticate", "Basic realm=\"NE356\"");
  sendError(401, "auth_required", "authentication required");
  return false;
}

// Chunked response writer: collects sink output into ~1.4 kB TCP chunks.
struct StreamSink {
  char buf[1400];
  size_t n = 0;
  static void write(const char* s, size_t len, void* ctx) {
    StreamSink* st = (StreamSink*)ctx;
    while (len) {
      size_t k = sizeof(st->buf) - st->n;
      if (k > len) k = len;
      memcpy(st->buf + st->n, s, k);
      st->n += k;
      s += k;
      len -= k;
      if (st->n == sizeof(st->buf)) st->flush();
    }
  }
  void flush() {
    // Never a 0-length chunk mid-stream; nothing more once the client is gone.
    if (n && !server.aborted()) {
      server.sendContent(buf, n);
      if (!server.aborted()) wdtFeed();
    }
    n = 0;
  }
};

static void beginStream(const char* type) {
  noCache();
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, type, "");
}

static void endStream(StreamSink& st) {
  st.flush();
  if (!server.aborted()) server.sendContent("", 0);  // last chunk
}

// Small JSON object rendered into a heap buffer, then sent.
template <typename F>
static void sendRendered(size_t cap, F render) {
  char* buf = (char*)malloc(cap);
  if (!buf) {
    sendError(503, "no_memory", "out of memory");
    return;
  }
  BufSink bs(buf, cap);
  {
    JsonOut j(BufSink::write, &bs);
    render(j);
  }
  if (bs.overflow) sendError(500, "too_long", "response too long");
  else sendJson(200, buf);
  free(buf);
}

static bool argU32(const char* name, uint32_t& out) {
  if (!server.hasArg(name)) return false;
  String v = server.arg(name);
  char* end = nullptr;
  unsigned long x = strtoul(v.c_str(), &end, 10);
  if (end == v.c_str()) return false;
  out = (uint32_t)x;
  return true;
}

// ------------------------------------------------------------------- routes

static void handleRoot() {
  touch();
  noCache();
  server.sendHeader("Content-Encoding", "gzip");
  server.send_P(200, "text/html; charset=utf-8", (const char*)WEB_INDEX_GZ, WEB_INDEX_GZ_LEN);
}

static void handleCaptiveProbe() {
  touch();
  redirectTo(viaAP() ? apHome() : String("/"));
}

static void handleNotFound() {
  touch();
  if (server.method() == HTTP_GET && !server.uri().startsWith("/api/") && viaAP()) {
    redirectTo(apHome());
    return;
  }
  sendError(404, "not_found", "not found");
}

static void handleState() {
  touch();
  sendRendered(1536, [](JsonOut& j) {
    uint32_t now = millis();
    app::Lock l;
    app::model.writeState(j, now);
  });
}

static void handleEvents() {
  touch();
  EventsSnap* s = new (std::nothrow) EventsSnap;
  if (!s) return sendError(503, "no_memory", "out of memory");
  uint32_t since = 0;
  bool all = !argU32("since", since);
  {
    app::Lock l;
    app::model.copyEvents(since, all, *s);
  }
  beginStream(JSON_TYPE);
  StreamSink st;
  {
    JsonOut j(StreamSink::write, &st);
    Model::writeEvents(*s, j);
  }
  endStream(st);
  delete s;
}

static void handleFrames() {
  touch();
  FramesSnap* s = new (std::nothrow) FramesSnap;
  if (!s) return sendError(503, "no_memory", "out of memory");
  uint32_t since = 0;
  bool all = !argU32("since", since);
  bool polls = server.hasArg("polls") && server.arg("polls") == "1";
  {
    app::Lock l;
    app::model.copyFrames(since, all, polls, *s);
  }
  beginStream(JSON_TYPE);
  StreamSink st;
  {
    JsonOut j(StreamSink::write, &st);
    Model::writeFrames(*s, j);
  }
  endStream(st);
  delete s;
}

static void handleFramesTxt() {
  touch();
  FramesSnap* s = new (std::nothrow) FramesSnap;
  if (!s) return sendError(503, "no_memory", "out of memory");
  {
    app::Lock l;
    app::model.copyFrames(0, true, true, *s);
  }
  server.sendHeader("Content-Disposition", "attachment; filename=\"ne356_trames.txt\"");
  beginStream("text/plain; charset=utf-8");
  StreamSink st;
  Model::writeFramesTxt(*s, StreamSink::write, &st);
  endStream(st);
  delete s;
}

static void handleHistory() {
  touch();
  HistorySnap* s = new (std::nothrow) HistorySnap;
  if (!s) return sendError(503, "no_memory", "out of memory");
  {
    uint32_t now = millis();
    app::Lock l;
    app::model.copyHistory(now, *s);
  }
  beginStream(JSON_TYPE);
  StreamSink st;
  {
    JsonOut j(StreamSink::write, &st);
    Model::writeHistory(*s, j);
  }
  endStream(st);
  delete s;
}

static void handleInfo() {
  touch();
  sendRendered(2048, [](JsonOut& j) { app::writeInfo(j); });
}

static void handleGetSettings() {
  touch();
  if (!authorized()) return;
  sendRendered(1536, [](JsonOut& j) { settings_write_json(app::settings, j); });
}

static const char SETUP_FIRST[] = "finish the setup first";

static void handlePostSettings() {
  touch();
  if (!sameOrigin()) return sendError(403, "bad_origin", "origin refused");
  if (!app::settings.setup_done) return sendError(403, "setup_first", SETUP_FIRST);
  if (!authorized() || !jsonPostOk()) return;
  const String& body = server.arg("plain");
  // Patch a copy: the live settings change only once they are in flash, so a
  // failed save (500) really leaves everything as it was (admin_pass included).
  Settings tmp = app::settings;
  PatchResult r = settings_patch(tmp, body.c_str(), body.length());
  if (!r.ok) return sendPatchError(r);
  if (r.changed) {
    if (!settings_save(tmp)) return sendError(500, "flash_write", "cannot write to flash");
    app::settings = tmp;
    app::applyLiveSettings();
    app::note(r.reboot ? NOTE_SETTINGS_REBOOT : NOTE_SETTINGS_SAVED);
  }
  sendJson(200, r.reboot ? "{\"ok\":true,\"reboot\":true}" : "{\"ok\":true,\"reboot\":false}");
}

static void handleReboot() {
  touch();
  if (!sameOrigin()) return sendError(403, "bad_origin", "origin refused");
  if (!authorized() || !jsonPostOk()) return;
  app::note(NOTE_REBOOT);
  sendJson(200, "{\"ok\":true}");
  app::requestReboot(500);
}

static void handleFactoryReset() {
  touch();
  if (!sameOrigin()) return sendError(403, "bad_origin", "origin refused");
  if (!app::settings.setup_done) return sendError(403, "setup_first", SETUP_FIRST);
  if (!authorized() || !jsonPostOk()) return;
  JsonDocument doc;
  const String& body = server.arg("plain");
  if (deserializeJson(doc, body.c_str(), body.length()) || !doc["confirm"].is<const char*>() ||
      strcmp(doc["confirm"].as<const char*>(), "RESET") != 0)
    return sendError(400, "confirm_required", "confirmation required: {\"confirm\":\"RESET\"}");
  app::eraseSettings();
  app::note(NOTE_FACTORY_RESET);
  sendJson(200, "{\"ok\":true}");
  app::requestReboot(500);
}

// POST /api/output {"output":"interior|exterior|pump|aux","on":true|false}
// Sets an output (SPEC section 11). Nothing is sent if it is already in that
// state. The bus task sends the press/release in a quiet gap; this handler
// waits (at most ~3.5 s) for the outcome.
// English text of a failed result; "result" carries the stable code.
static const char* cmdError(uint8_t r) {
  switch (r) {
    case CR_PENDING: return "no result in time";
    case CR_NO_WINDOW: return "no free slot on the bus (or the box did not wake up): nothing was sent";
    case CR_NO_REPLY: return "the box did not answer (wiring: RX-I to 33 and RTS to 25?)";
    case CR_NOT_APPLIED: return "the box answered but the output did not change";
    case CR_SIDE_EFFECT: return "unexpected effect: other outputs changed (no retry)";
    default: return "";
  }
}

static void handleOutput() {
  touch();
  if (!sameOrigin()) return sendError(403, "bad_origin", "origin refused");
  if (!app::settings.setup_done) return sendError(403, "setup_first", SETUP_FIRST);
  if (!authorized() || !jsonPostOk()) return;
  if (!app::writeEnabled()) return sendError(403, "write_disabled", "box control is off (Settings)");
  JsonDocument doc;
  const String& body = server.arg("plain");
  int out = -1;
  if (!deserializeJson(doc, body.c_str(), body.length()) && doc["output"].is<const char*>())
    out = cmd_output_from_name(doc["output"].as<const char*>());
  if (out < 0 || !doc["on"].is<bool>())
    return sendError(400, "bad_request", "expected: output (interior, exterior, pump, aux) and on (true/false)");
  bool on = doc["on"].as<bool>();
  bool async = doc["async"] | false;  // result through /api/stream (SPEC section 12)
  CmdSubmit sr;
  uint32_t id;
  uint8_t outputs;
  bool waking = false, standby = false;
  {
    app::Lock l;
    uint64_t now = esp_timer_get_time();
    BusView v;
    v.active = app::busReady();
    // Screen off: the emulation (SPEC section 13) may wake the box first. It
    // is started only once the command is accepted. Never while the real
    // screen still talks (standby): it would put the box back to sleep.
    standby = !app::emu.master() && app::model.screenStandby(millis());
    // With the isolation relay, a screen in standby (off, but talking) is
    // simply disconnected: only a screen that is really on blocks the wake.
    v.can_wake = app::emu.allowed() && app::emu.state() != EMU_STOPPING && !web_ota_running() &&
                 (app::emu.isolated() ? !app::model.screenPolling(millis()) : !app::model.screenTalking(millis()));
    if (app::emu.isolated()) standby = false;
    v.valid = app::model.valid();
    v.outputs = app::model.state().outputs();
    v.last_byte_us = v.last_reply_us = 0;
    v.last_was_reply = false;
    sr = app::cmd.submit((uint8_t)out, on, v, now);
    id = app::cmd.id();
    outputs = v.outputs;
    if (sr == SUB_QUEUED && app::cmd.waking()) waking = app::emu.wake(now);
    else if (sr == SUB_QUEUED || sr == SUB_NO_CHANGE) app::emu.keep(now);  // restarts the sleep delay
  }
  char buf[200];
  switch (sr) {
    case SUB_NO_CHANGE:
      snprintf(buf, sizeof buf, "{\"ok\":true,\"result\":\"no_change\",\"outputs\":%u}", outputs);
      return sendJson(200, buf);
    case SUB_BUSY: return sendError(429, "busy", "a command is already running");
    case SUB_TOO_SOON: return sendError(429, "too_soon", "wait one second between two commands");
    case SUB_BUS_INACTIVE:
      if (standby)
        return sendError(409, "screen_standby",
                         "original screen in standby: it sends the off order back to the box, command refused "
                         "(switch the screen on)");
      return sendError(409, "bus_inactive", "screen off or bus inactive: command refused");
    case SUB_BAD_OUTPUT: return sendError(400, "bad_request", "unknown output");
    case SUB_QUEUED: break;
  }
  {
    char arg[24];
    snprintf(arg, sizeof arg, "%s %s", cmd_output_name((uint8_t)out), on ? "on" : "off");
    app::note(waking ? NOTE_COMMAND_WAKE : NOTE_COMMAND, arg);
  }
  if (async) {
    snprintf(buf, sizeof buf, "{\"ok\":true,\"result\":\"pending\",\"id\":%u,\"waking\":%s}", (unsigned)id,
             waking ? "true" : "false");
    return sendJson(202, buf);
  }
  uint8_t res = CR_PENDING;
  uint32_t t0 = millis();
  const uint32_t waitMs = waking ? 11000 : 3500;  // waking: listen 2.5 s + wake + settle 2.5 s
  while (millis() - t0 < waitMs) {
    delay(20);
    wdtFeed();
    app::Lock l;
    if (app::cmd.id() != id || !app::cmd.busy()) {
      res = app::cmd.id() == id ? app::cmd.result() : CR_PENDING;
      outputs = app::cmd.lastOutputs();
      break;
    }
  }
  if (res == CR_OK) {
    snprintf(buf, sizeof buf, "{\"ok\":true,\"result\":\"ok\",\"outputs\":%u}", outputs);
    return sendJson(200, buf);
  }
  BufSink bs(buf, sizeof buf);
  {
    JsonOut j(BufSink::write, &bs);
    j.beginObj();
    j.kvB("ok", false);
    j.kv("result", cmd_result_name(res));
    j.kvU("outputs", outputs);
    {
      app::Lock l;
      j.kvU("before", app::cmd.outputsBefore());
    }
    j.kv("error", cmdError(res));
    j.endObj();
  }
  sendJson(200, buf);
}

// POST /api/screen {"action":"wake"|"keep"|"sleep"} (SPEC section 13).
static void handleScreen() {
  touch();
  if (!sameOrigin()) return sendError(403, "bad_origin", "origin refused");
  if (!app::settings.setup_done) return sendError(403, "setup_first", SETUP_FIRST);
  if (!authorized() || !jsonPostOk()) return;
  bool allowed;
  {
    app::Lock l;
    allowed = app::emu.allowed();
  }
  if (!allowed) return sendError(403, "emu_disabled", "emulated screen is off (Settings)");
  JsonDocument doc;
  const String& body = server.arg("plain");
  const char* action = "";
  if (!deserializeJson(doc, body.c_str(), body.length()) && doc["action"].is<const char*>())
    action = doc["action"].as<const char*>();
  const bool wake = strcmp(action, "wake") == 0, keep = strcmp(action, "keep") == 0,
             sleep = strcmp(action, "sleep") == 0;
  if (!wake && !keep && !sleep) return sendError(400, "bad_request", "expected: action (wake, keep or sleep)");
  const char* err = nullptr;
  const char* code = nullptr;
  EmuState st;
  {
    app::Lock l;
    uint64_t now = esp_timer_get_time();
    bool master = app::emu.master() || app::emu.state() == EMU_LISTEN;
    if (wake) {
      if (web_ota_running()) code = "ota_running", err = "update in progress";
      else if (!master && app::model.screenPolling(millis()))
        code = "screen_on", err = "original screen is on: nothing to emulate";
      else if (!master && !app::emu.isolated() && app::model.screenTalking(millis())) {
        if (app::model.screenStandby(millis()))
          code = "screen_standby", err = "original screen in standby but talking on the bus: cannot emulate";
        else
          code = "screen_talking", err = "the original screen talks on the bus: cannot emulate";
      } else if (!app::emu.wake(now))
        code = "emu_stopping", err = "going to sleep, try again";
    } else if (!master) {
      code = "emu_inactive", err = "the emulated screen is not running";
    } else if (keep) {
      app::emu.keep(now);
    } else {
      app::emu.sleep(now, ER_USER);
    }
    st = app::emu.state();
  }
  if (err) return sendError(409, code, err);
  if (wake) app::note(NOTE_EMU_WAKE);
  else if (sleep) app::note(NOTE_EMU_SLEEP);
  char buf[64];
  snprintf(buf, sizeof buf, "{\"ok\":true,\"state\":\"%s\"}", emu_state_name(st));
  sendJson(200, buf);
}

// First-boot setup (open AP): chooses the AP password, the Wi-Fi to join and
// the admin password in one go, then restarts with the protected network.
static void handleSetup() {
  touch();
  if (!sameOrigin()) return sendError(403, "bad_origin", "origin refused");
  if (app::settings.setup_done) return sendError(409, "setup_done", "setup already done");
  if (!jsonPostOk()) return;
  const String& body = server.arg("plain");
  Settings tmp = app::settings;
  PatchResult r = settings_setup(tmp, body.c_str(), body.length());
  if (!r.ok) return sendPatchError(r);
  if (!settings_save(tmp)) return sendError(500, "flash_write", "cannot write to flash");
  app::settings = tmp;
  app::note(NOTE_SETUP_DONE);
  sendJson(200, "{\"ok\":true,\"reboot\":true}");
  app::requestReboot(1500);
}

static void handleScan() {
  touch();
  int16_t st = WiFi.scanComplete();
  if (st == WIFI_SCAN_RUNNING) return sendJson(200, "{\"running\":true}");
  if (scanStarted && st >= 0) {
    scanStarted = false;
    // 24 SSIDs of 32 bytes, worst case fully \u-escaped: ~5.7 kB.
    sendRendered(6144, [st](JsonOut& j) {
      j.beginObj();
      j.kvB("running", false);
      j.key("networks");
      j.beginArr();
      // Unique SSIDs, strongest first (results are sorted by RSSI), at most 24.
      int shown = 0;
      for (int i = 0; i < st && shown < 24; i++) {
        String ssid = WiFi.SSID(i);
        if (!ssid.length()) continue;
        bool dup = false;
        for (int k = 0; k < i && !dup; k++) dup = WiFi.SSID(k) == ssid;
        if (dup) continue;
        j.beginObj();
        j.kv("ssid", ssid.c_str());
        j.kvI("rssi", WiFi.RSSI(i));
        j.kvB("secure", WiFi.encryptionType(i) != WIFI_AUTH_OPEN);
        j.endObj();
        shown++;
      }
      j.endArr();
      j.endObj();
    });
    WiFi.scanDelete();
    return;
  }
  if (scanStarted && st == WIFI_SCAN_FAILED) {
    scanStarted = false;
    return sendJson(200, "{\"running\":false,\"networks\":[]}");
  }
  // Start an asynchronous scan (needs the STA interface).
  if (!(WiFi.getMode() & WIFI_STA)) WiFi.mode(WIFI_AP_STA);
  // The IDF refuses to scan while the station is connecting, which an
  // unreachable saved network does nonstop: pause it (main.cpp resumes it).
  app::wifiScanHold();
  WiFi.scanDelete();
  for (int i = 0; i < 5 && !scanStarted; i++) {
    if (i) delay(100);
    scanStarted = WiFi.scanNetworks(true) == WIFI_SCAN_RUNNING;
  }
  if (!scanStarted) return sendJson(200, "{\"running\":false,\"networks\":[]}");
  sendJson(200, "{\"running\":true}");
}

// ---------------------------------------------------------------------- OTA

static const size_t OTA_MAX_BYTES = 2u * 1024u * 1024u;  // > any app partition of this board
static bool otaSeen = false;     // an upload started in this request
static bool otaAuthOk = false;
static bool otaOrigin = false;   // Origin header absent or this host
static bool otaBegun = false;    // Update.begin() done
static bool otaRunning = false;
static const char* otaError = nullptr;  // error code, nullptr if none
static String otaDetail;                 // Update library message (English)

static const char* otaErrorText(const char* code) {
  if (!strcmp(code, "ota_no_file")) return "no file received (field firmware)";
  if (!strcmp(code, "setup_first")) return SETUP_FIRST;
  if (!strcmp(code, "ota_bad_magic")) return "invalid file (magic byte 0xE9 missing)";
  if (!strcmp(code, "ota_begin")) return "cannot start the update";
  if (!strcmp(code, "ota_write")) return "write failed";
  if (!strcmp(code, "ota_empty")) return "empty file";
  if (!strcmp(code, "ota_verify")) return "verification failed";
  if (!strcmp(code, "ota_aborted")) return "transfer interrupted";
  return "update failed";
}

static void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  switch (up.status) {
    case UPLOAD_FILE_START: {
      touch();
      // WebServer reads the file body with no timeout while the peer looks
      // connected. TCP keepalive makes lwIP drop a vanished phone within
      // ~11 s (5 s idle + 3 probes 2 s apart), which ends the read with
      // UPLOAD_FILE_ABORTED. A client that is alive but stops sending is
      // caught by the loop task watchdog (fed below for every block).
      WiFiClient c = server.client();
      int one = 1, idle = 5, intvl = 2, cnt = 3;
      c.setSocketOption(SOL_SOCKET, SO_KEEPALIVE, &one, sizeof one);
      c.setSocketOption(IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
      c.setSocketOption(IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof intvl);
      c.setSocketOption(IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof cnt);
      otaSeen = true;
      otaBegun = false;
      otaError = nullptr;
      otaDetail = "";
      otaOrigin = sameOrigin();
      otaAuthOk = otaOrigin && (!app::settings.admin_pass[0] || server.authenticate("admin", app::settings.admin_pass));
      if (otaAuthOk && up.name != "firmware") otaError = "ota_no_file";
      if (otaAuthOk && !otaError && !app::settings.setup_done) otaError = "setup_first";
      if (otaAuthOk && !otaError) {
        // Flash writes stall the tasks: not while this device polls the box.
        app::stopEmu(ER_REBOOT);
        otaRunning = true;
        app::note(NOTE_OTA_START);
      }
      break;
    }
    case UPLOAD_FILE_WRITE:
      // Data is flowing: feed the watchdog, but only up to a plausible image
      // size, so an endless upload cannot hold the loop task forever.
      if (up.totalSize + up.currentSize <= OTA_MAX_BYTES) wdtFeed();
      if (!otaAuthOk || otaError) break;
      if (!otaBegun) {
        if (up.currentSize == 0) break;
        if (up.buf[0] != 0xE9) {
          otaError = "ota_bad_magic";
          break;
        }
        if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
          otaError = "ota_begin";
          otaDetail = Update.errorString();
          break;
        }
        otaBegun = true;
      }
      if (Update.write(up.buf, up.currentSize) != up.currentSize) {
        otaError = "ota_write";
        otaDetail = Update.errorString();
        Update.abort();
        otaBegun = false;
      }
      break;
    case UPLOAD_FILE_END:
      if (!otaAuthOk || otaError) break;
      if (!otaBegun) {
        otaError = "ota_empty";
        break;
      }
      if (!Update.end(true)) {
        otaError = "ota_verify";
        otaDetail = Update.errorString();
      }
      otaBegun = false;
      break;
    case UPLOAD_FILE_ABORTED:
      if (otaBegun) Update.abort();
      otaBegun = false;
      otaRunning = false;
      otaSeen = false;  // no response is sent for an aborted upload
      otaError = "ota_aborted";
      break;
  }
}

static void handleOtaDone() {
  touch();
  bool seen = otaSeen;
  otaSeen = false;
  otaRunning = false;
  if (!seen) {
    if (!sameOrigin()) return sendError(403, "bad_origin", "origin refused");
    if (!authorized()) return;
    return sendError(400, "ota_no_file", otaErrorText("ota_no_file"));
  }
  if (!otaOrigin) return sendError(403, "bad_origin", "origin refused");
  if (!otaAuthOk) {
    server.sendHeader("WWW-Authenticate", "Basic realm=\"NE356\"");
    return sendError(401, "auth_required", "authentication required");
  }
  if (otaError) {
    app::note(NOTE_OTA_FAILED, otaError);
    return sendError(400, otaError, otaErrorText(otaError), "detail", otaDetail.c_str());
  }
  app::note(NOTE_OTA_OK);
  sendJson(200, "{\"ok\":true}");
  app::requestReboot(800);
}

// ------------------------------------------------------------- event stream
// GET /api/stream (SPEC section 12): server-sent events. The handler takes a
// copy of the client socket and answers nothing through the WebServer, which
// then drops its own reference without closing the socket. Messages are
// written from web_loop() with a non-blocking send(): a client that cannot
// take a whole message at once is dropped (EventSource reconnects by itself),
// so a phone that left the Wi-Fi never stalls the loop.
static const uint8_t SSE_MAX = 3;
struct SseClient {
  WiFiClient c;
  uint32_t since_ms = 0;
  bool used = false;
};
static SseClient sse[SSE_MAX];
static uint8_t sseCount = 0;
static uint32_t sseTickMs = 0, sseStateMs = 0, sseAliveMs = 0;
static uint32_t sseChange = 0, sseEvNext = 0, sseCmdId = 0;

static void sseDrop(SseClient& s) {
  if (!s.used) return;
  s.c.stop();
  s.c = WiFiClient();
  s.used = false;
  sseCount--;
}

static bool sseSendTo(SseClient& s, const char* b, size_t n) {
  if (!s.used) return false;
  int fd = s.c.fd();
  ssize_t r = fd >= 0 ? lwip_send(fd, b, n, MSG_DONTWAIT) : -1;
  if (r == (ssize_t)n) return true;
  sseDrop(s);
  return false;
}

static void sseBroadcast(const char* b, size_t n) {
  for (auto& s : sse) sseSendTo(s, b, n);
}

// "event: <name>\ndata: <json>\n\n" into buf; 0 if it does not fit.
template <typename F>
static size_t sseRender(char* buf, size_t cap, const char* name, F render) {
  int p = snprintf(buf, cap, "event: %s\ndata: ", name);
  if (p < 0 || (size_t)p + 3 >= cap) return 0;
  BufSink bs(buf + p, cap - p - 2);
  {
    JsonOut j(BufSink::write, &bs);
    render(j);
  }
  if (bs.overflow) return 0;
  size_t n = p + bs.len;
  buf[n++] = '\n';
  buf[n++] = '\n';
  buf[n] = 0;
  return n;
}

static size_t sseState(char* buf, size_t cap) {
  return sseRender(buf, cap, "state", [](JsonOut& j) {
    uint32_t now = millis();
    app::Lock l;
    app::model.writeState(j, now);
  });
}

static void sseEvents(uint32_t since) {
  EventsSnap* snap = new (std::nothrow) EventsSnap;
  char* buf = snap ? (char*)malloc(3072) : nullptr;
  size_t n = 0;
  if (buf) {
    {
      app::Lock l;
      app::model.copyEvents(since, false, *snap);
    }
    n = sseRender(buf, 3072, "events", [snap](JsonOut& j) { Model::writeEvents(*snap, j); });
  }
  if (n) {
    sseBroadcast(buf, n);
  } else {
    static const char R[] = "event: resync\ndata: {}\n\n";  // page fetches /api/events
    sseBroadcast(R, sizeof R - 1);
  }
  free(buf);
  delete snap;
}

static void sseCmd() {
  char buf[256];
  size_t n = sseRender(buf, sizeof buf, "cmd", [](JsonOut& j) {
    app::Lock l;
    uint8_t r = app::cmd.result();
    j.beginObj();
    j.kvU("id", app::cmd.id());
    j.kvB("ok", r == CR_OK);
    j.kv("result", cmd_result_name(r));
    j.kv("output", cmd_output_name(app::cmd.output()));
    j.kvB("on", app::cmd.wanted());
    j.kvU("outputs", app::cmd.lastOutputs());
    j.kvU("before", app::cmd.outputsBefore());
    j.kv("error", cmdError(r));
    j.endObj();
  });
  if (n) sseBroadcast(buf, n);
}

static void handleStream() {
  touch();
  {
    app::Lock l;
    if (!sseCount) {  // first client: start from the current point
      sseChange = app::model.changeCounter();
      sseEvNext = app::model.nextEventSeq();
      sseCmdId = app::cmd.busy() ? app::cmd.id() - 1 : app::cmd.id();
    }
  }
  SseClient* s = nullptr;
  for (auto& c : sse)
    if (!c.used) {
      s = &c;
      break;
    }
  if (!s) {  // full: replace the oldest (often a page that went away)
    s = &sse[0];
    for (auto& c : sse)
      if ((int32_t)(c.since_ms - s->since_ms) < 0) s = &c;
    sseDrop(*s);
  }
  s->c = server.client();
  s->used = true;
  s->since_ms = millis();
  sseCount++;
  static const char H[] =
      "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n"
      "Cache-Control: no-store\r\nConnection: keep-alive\r\n\r\nretry: 2000\n\n";
  if (!sseSendTo(*s, H, sizeof H - 1)) return;
  char buf[1536];
  size_t n = sseRender(buf, sizeof buf, "hello", [](JsonOut& j) {
    j.beginObj();
    j.kvU("events_next", sseEvNext);
    j.kvU("clients", sseCount);
    j.endObj();
  });
  if (n && !sseSendTo(*s, buf, n)) return;
  n = sseState(buf, sizeof buf);
  if (n) sseSendTo(*s, buf, n);
}

static void sseTick() {
  if (!sseCount) return;
  uint32_t now = millis();
  if (now - sseTickMs < 50) return;
  sseTickMs = now;
  uint32_t change, evNext, cid;
  bool done;
  {
    app::Lock l;
    change = app::model.changeCounter();
    evNext = app::model.nextEventSeq();
    cid = app::cmd.id();
    done = !app::cmd.busy();
  }
  if (cid != sseCmdId && done) {
    sseCmdId = cid;
    sseCmd();
  }
  if (evNext != sseEvNext) {
    uint32_t since = sseEvNext;
    sseEvNext = evNext;
    sseEvents(since);
  }
  if ((change != sseChange && now - sseStateMs >= 200) || now - sseStateMs >= 1000) {
    sseChange = change;
    sseStateMs = now;
    char buf[1536];
    size_t n = sseState(buf, sizeof buf);
    if (n) sseBroadcast(buf, n);
  }
  if (now - sseAliveMs >= 1000) {  // closed by the browser: free the slot
    sseAliveMs = now;
    for (auto& c : sse)
      if (c.used && !c.c.connected()) sseDrop(c);
    if (sseCount) touch();  // an open page counts as activity (sleep_on)
  }
}

uint8_t web_stream_clients() { return sseCount; }

// -------------------------------------------------------------------- setup

void web_ap_started() {
  if (dnsOn) return;
  dns.setErrorReplyCode(DNSReplyCode::NoError);
  dnsOn = dns.start(53, "*", WiFi.softAPIP());
}

void web_begin() {
  static const char* hdrs[] = {"Origin", "Content-Type"};
  server.collectHeaders(hdrs, 2);
  server.on("/", HTTP_GET, handleRoot);
  server.on("/index.html", HTTP_GET, handleRoot);
  server.on("/generate_204", HTTP_GET, handleCaptiveProbe);       // Android
  server.on("/gen_204", HTTP_GET, handleCaptiveProbe);            // Android (variant)
  server.on("/hotspot-detect.html", HTTP_GET, handleCaptiveProbe);  // iOS / macOS
  server.on("/connecttest.txt", HTTP_GET, handleCaptiveProbe);    // Windows
  server.on("/ncsi.txt", HTTP_GET, handleCaptiveProbe);           // Windows (older)
  server.on("/api/state", HTTP_GET, handleState);
  server.on("/api/events", HTTP_GET, handleEvents);
  server.on("/api/frames", HTTP_GET, handleFrames);
  server.on("/api/frames.txt", HTTP_GET, handleFramesTxt);
  server.on("/api/history", HTTP_GET, handleHistory);
  server.on("/api/info", HTTP_GET, handleInfo);
  server.on("/api/settings", HTTP_GET, handleGetSettings);
  server.on("/api/settings", HTTP_POST, handlePostSettings);
  server.on("/api/reboot", HTTP_POST, handleReboot);
  server.on("/api/factory_reset", HTTP_POST, handleFactoryReset);
  server.on("/api/setup", HTTP_POST, handleSetup);
  server.on("/api/output", HTTP_POST, handleOutput);
  server.on("/api/screen", HTTP_POST, handleScreen);
  server.on("/api/stream", HTTP_GET, handleStream);
  server.on("/api/wifi/scan", HTTP_GET, handleScan);
  server.on("/api/ota", HTTP_POST, handleOtaDone, handleOtaUpload);
  server.onNotFound(handleNotFound);
  server.begin();
  if (app::apOn()) web_ap_started();
}

void web_loop() {
  if (dnsOn) dns.processNextRequest();
  server.newRequest();  // handleClient() serves at most one request per call
  server.handleClient();
  sseTick();
}

uint32_t web_last_request_ms() { return lastRequestMs; }

bool web_ota_running() { return otaRunning; }
