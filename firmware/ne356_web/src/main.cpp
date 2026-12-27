// NE356-RA bus monitor: RS485 sniffer + Wi-Fi web page + BLE advertising.
// LOLIN32 Lite (ESP32) + SP3485 module. Listen only by default: the UART TX
// pin is attached, and DE driven, only when the option write_on is set
// (commands, SPEC section 11; screen emulation, SPEC section 13). Option
// emu_isolate: a relay (GPIO26, closed at rest) disconnects the real screen
// while emulating, and a second receiver (GPIO27, UART2) watches its side.
//
// Tasks:
//   busTask (core 1, prio 5): Serial1 bytes -> Model (parser, rings), gap detection
//   loop()  (core 1, prio 1): HTTP server, captive DNS, model tick, BLE, LED, sleep
// The Model is protected by one FreeRTOS mutex (app::lock).
#include <Arduino.h>
// NimBLE instead of the core BLE library (Bluedroid): Bluedroid + Wi-Fi left no
// heap for the web server on the classic ESP32 (abort in web_begin()).
#include <NimBLEDevice.h>
#include <esp_bt.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <esp_bt.h>
#include <esp_idf_version.h>
#include <driver/uart.h>
#include <esp_mac.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>

#include "app.h"
#include "web.h"

using namespace ne356;

// ------------------------------------------------------------- constants

static const int PIN_RX = 32;   // SP3485 RO (module TX-O). RTC GPIO: deep-sleep wake source.
static const int PIN_LED = 22;  // on-board LED, active low
static const int PIN_TX = 33;   // SP3485 DI (module RX-I), attached only when writing is enabled
static const int PIN_DE = 25;   // SP3485 DE + /RE (module RTS); 10 kOhm pull-down to GND on the board
// Isolation (option emu_isolate, SPEC section 13). Relay coil driver: at rest
// (pin low / high-Z, or high with relay_low) the relay is released and its
// NC contacts keep the real screen on the bus. No strapping pins.
static const int PIN_RELAY = 26;
static const int PIN_SCR_RX = 27;  // second SP3485 RO, screen side, receive only (UART2)
static const uint32_t GAP_US = 2000;          // idle time that ends a frame
static const uint32_t RX_IDLE_SAMPLE_US = 50000;
static const uint32_t STA_FALLBACK_MS = 20000;
static const uint32_t STA_RETRY_MS = 60000;   // unreachable network: one attempt per minute
static const uint32_t SCAN_HOLD_MS = 4000;    // station kept paused this long after a scan
static const uint32_t LOOP_WDT_S = 30;        // loop task watchdog (panic + restart)
static const uint32_t SLEEP_HTTP_IDLE_MS = 5UL * 60UL * 1000UL;
static const uint8_t MAX_EMPTY_WAKES = 3;
static const uint64_t BACKOFF_US = 60ULL * 1000000ULL;

// ------------------------------------------------------------- shared state

namespace app {
Model model;
CmdEngine cmd;
ScreenEmu emu;
SemaphoreHandle_t lock = nullptr;
Settings settings;
Settings defaults;
}  // namespace app

RTC_DATA_ATTR static uint8_t emptyWakes = 0;
static bool isoOn = false;       // option emu_isolate in effect (fixed at boot)
static bool relayIsOpen = false; // real screen disconnected (under app::lock)
static uint32_t scrBytes = 0, scrReq = 0, scrPoll = 0;  // screen side (under app::lock)
static uint32_t relaySwitches = 0;  // bumped on each relay change (under app::lock), noted by emuReport

static TaskHandle_t busTaskHandle = nullptr;
static bool writeOn = false;  // fixed at boot (TX pin attached or not)
static volatile uint32_t txErrors = 0, echoSeen = 0;
static volatile uint32_t rxOverflows = 0;
static esp_sleep_wakeup_cause_t wakeCause = ESP_SLEEP_WAKEUP_UNDEFINED;
static uint32_t sketchKb = 0;
static uint32_t rebootAtMs = 0;

// Wi-Fi
static bool apActive = false;
static bool staEnabled = false;
static bool staConnected = false;
static uint32_t staStartMs = 0;      // WiFi.begin() at boot (fallback AP timing)
static uint32_t staDownSinceMs = 0;  // start of the current unconnected period
static bool staManual = false;       // auto-reconnect off, retried every STA_RETRY_MS
static uint32_t staRetryAtMs = 0;
static uint32_t scanHoldMs = 0;      // last scan request that paused the station, 0 = none

// BLE
static bool bleActive = false;
static NimBLEAdvertising* adv = nullptr;
static uint8_t advSent[ADV_LEN];
static bool advEverSent = false;
static uint16_t advIntervalMs = 0;

// LED
static uint32_t ledRepliesSeen = 0;
static uint32_t ledOffAtMs = 0;
static bool ledPulse = false;

// Sleep
static uint32_t idleSinceMs = 0;
static bool idleTracking = false;

// ---------------------------------------------------------------- helpers

namespace app {

void note(uint8_t code, const char* arg) {
  uint32_t now = millis();
  {
    Lock l;
    model.note(now, code, arg);
  }
  char text[NOTE_LEN + 64];
  note_format(text, sizeof text, code, arg);
  Serial.printf("%8lu NOTE %s\n", (unsigned long)now, text);
}

void requestReboot(uint32_t delay_ms) {
  rebootAtMs = millis() + delay_ms;
  if (!rebootAtMs) rebootAtMs = 1;
}

bool saveSettings() { return settings_save(settings); }

void eraseSettings() { settings_erase(); }

bool apOn() { return apActive; }

bool writeEnabled() { return writeOn; }

bool busReady() {
  if (emu.master()) return emu.ready() && model.status() == BUS_ACTIVE;
  return model.status() == BUS_ACTIVE && model.screenPolling(millis());
}

void stopEmu(uint8_t reason) {
  bool on;
  {
    Lock l;
    emu.sleep(esp_timer_get_time(), reason);
    on = emu.state() != EMU_OFF;
  }
  for (uint32_t t0 = millis(); on && millis() - t0 < 1500;) {
    delay(10);
    Lock l;
    on = emu.state() != EMU_OFF;
  }
  for (uint32_t t0 = millis(); isoOn && millis() - t0 < 300; delay(10)) {
    relayStep();  // the bus task may be blocked (OTA): reconnect the screen ourselves
    Lock l;
    if (!relayIsOpen) break;
  }
}

// Isolation relay: follows emu.relayOpen(). Called by the bus task every
// iteration, and by stopEmu().
static void relayDrive(bool open) {
  // open = coil energised (NC contacts open: real screen disconnected).
  digitalWrite(PIN_RELAY, (open != settings.relay_low) ? HIGH : LOW);
}

void relayStep() {
  if (!isoOn) return;
  Lock l;
  bool open = emu.relayOpen(esp_timer_get_time());
  if (open == relayIsOpen) return;
  relayDrive(open);
  relayIsOpen = open;
  relaySwitches++;  // journal entry written by emuReport() (loop task, larger stack)
}

}  // namespace app

static const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_EXT: return "external";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "sdio";
    default: return "unknown";
  }
}

// ---------------------------------------------------------------- bus task

static void onUartError(hardwareSerial_error_t e) {
  if (e == UART_BUFFER_FULL_ERROR || e == UART_FIFO_OVF_ERROR) rxOverflows++;
}

// ---------------------------------------------------------------- bus write
// Commands (SPEC section 11). The transceiver's DE + /RE (module RTS) are
// driven by PIN_DE, set LOW on the first line of setup(); a 10 kOhm pull-down
// on the board keeps it low through reset, flashing and deep sleep. The UART TX
// pin is attached only when writing is enabled. Only this task transmits.

static void deLow() { digitalWrite(PIN_DE, LOW); }

// One 5-byte frame, driver enabled only for its duration. Returns the time the
// last stop bit left, 0 if nothing was sent.
static uint64_t busTransmit(const uint8_t f[REQ_LEN]) {
  if (!writeOn) return 0;
  digitalWrite(PIN_DE, HIGH);
  delayMicroseconds(10);  // driver enable time (SP3485: well under 1 us)
  Serial1.write(f, REQ_LEN);
  esp_err_t e = uart_wait_tx_done(UART_NUM_1, pdMS_TO_TICKS(10));
  deLow();
  if (e != ESP_OK) txErrors++;
  return esp_timer_get_time();
}

// Adds the "cmd" event once per finished command. Caller holds app::lock.
static void reportCmd() {
  static uint32_t reported = 0;
  if (app::cmd.busy() || app::cmd.id() == reported || app::cmd.result() == CR_NONE) return;
  reported = app::cmd.id();
  app::model.cmdEvent(millis(), cmd_mask(app::cmd.output()), app::cmd.wanted(), app::cmd.result());
}

struct LineState {
  uint64_t lastByteUs, lastReplyUs;
  bool lastWasReply;
};

// Sends one of our frames (command or emulation), drops its echo, logs it.
// Returns the time the last stop bit left, 0 if nothing was sent.
static uint64_t txOwn(const uint8_t f[REQ_LEN], LineState& ln) {
  if (Serial1.available()) return 0;  // a byte is arriving: not now (the engines ask again)
  uint64_t t0 = esp_timer_get_time();
  uint64_t t1 = busTransmit(f);
  if (!t1) return 0;
  delayMicroseconds(300);
  // A module whose /RE is not tied to DE echoes our frame: drop exactly that.
  uint8_t echo[REQ_LEN];
  int n = 0;
  while (n < REQ_LEN && Serial1.available()) echo[n++] = (uint8_t)Serial1.read();
  app::Lock l;
  if (n == REQ_LEN && memcmp(echo, f, REQ_LEN) == 0) {
    echoSeen++;
  } else {
    for (int i = 0; i < n; i++) app::model.push(echo[i], t1);
  }
  app::model.pushOwn(f, REQ_LEN, t0);
  ln.lastByteUs = t1;
  ln.lastWasReply = false;
  return t1;
}

static void cmdStep(uint64_t now, LineState& ln) {
  uint8_t f[REQ_LEN];
  CmdAction a;
  {
    app::Lock l;
    if (!app::cmd.busy()) return;
    BusView v;
    v.active = app::busReady();
    v.can_wake = false;
    v.valid = app::model.valid();
    v.outputs = app::model.state().outputs();
    v.last_byte_us = ln.lastByteUs;
    v.last_reply_us = ln.lastReplyUs;
    v.last_was_reply = ln.lastWasReply;
    a = app::cmd.poll(v, now, f);
    reportCmd();
  }
  if (a != ACT_SEND) return;
  uint64_t t1 = txOwn(f, ln);
  if (!t1) return;
  app::Lock l;
  app::cmd.sent(t1);
}

// Screen emulation (SPEC section 13): polls while it is master. Runs after
// cmdStep(), and never while a command is between its press and last reply.
static void emuStep(uint64_t now, LineState& ln) {
  uint8_t f[REQ_LEN];
  EmuAction a;
  {
    app::Lock l;
    if (app::emu.state() == EMU_OFF) return;
    EmuView v;
    v.last_byte_us = ln.lastByteUs;
    v.rx_pending = Serial1.available() > 0;
    v.line_high = digitalRead(PIN_RX) == HIGH && app::model.rxIdleLevel() != 0;
    v.cmd_locked = app::cmd.locked();
    a = app::emu.poll(v, now, f);
  }
  if (a != EMU_SEND) return;
  uint64_t t1 = txOwn(f, ln);
  if (!t1) return;
  app::Lock l;
  app::emu.sent(t1);
}

// Screen side (isolation): requests of the real screen, seen by the second
// receiver. Logged and passed to the emulation only while the relay is open
// (closed, it is the same bus as the main receiver). Caller holds app::lock.
static uint64_t scrNowUs = 0;
static void onScrReq(const uint8_t* req, ReqKind kind, void*) {
  scrReq++;
  if (kind == REQ_POLL) scrPoll++;
  if (!relayIsOpen) return;
  app::model.screenSideFrame(req, (uint8_t)kind, scrNowUs);
  app::emu.onScreenSide((uint8_t)kind, scrNowUs);
}
static void onScrRep(const State&, const uint8_t*, void*) {}
static Parser scrParser(onScrReq, onScrRep, nullptr);

static void screenSideStep(uint64_t& lastScrUs, bool& scrGap) {
  int avail = Serial2.available();
  if (avail > 0) {
    uint8_t buf[32];
    size_t n = Serial2.read(buf, avail > (int)sizeof buf ? sizeof buf : (size_t)avail);
    uint64_t now = esp_timer_get_time();
    app::Lock l;
    scrBytes += n;
    for (size_t i = 0; i < n; i++) {
      scrNowUs = now - (uint64_t)(n - 1 - i) * 260u;
      scrParser.push(buf[i]);
    }
    lastScrUs = now;
    scrGap = true;
  } else if (scrGap && esp_timer_get_time() - lastScrUs > GAP_US) {
    app::Lock l;
    scrParser.gap();
    scrGap = false;
  }
}

static void busTask(void*) {
  uint8_t buf[64];
  LineState ln;
  ln.lastByteUs = esp_timer_get_time();
  ln.lastReplyUs = 0;
  ln.lastWasReply = false;
  uint64_t lastIdleSampleUs = 0;
  bool pendingGap = false;
  uint64_t lastScrUs = 0;
  bool scrGap = false;
  for (;;) {
    if (isoOn) {
      screenSideStep(lastScrUs, scrGap);
      app::relayStep();
    }
    int avail = Serial1.available();
    if (avail > 0) {
      size_t n = Serial1.read(buf, avail > (int)sizeof buf ? sizeof buf : (size_t)avail);
      uint64_t now = esp_timer_get_time();
      // Bytes are read as soon as they arrive; spread their times back from
      // "now" at the byte period (10 bits at 38400 baud = 260 us).
      {
        app::Lock l;
        const Counters& c = app::model.counters();
        uint32_t reqs0 = c.requests, reps0 = c.replies, drop0 = c.dropped;
        for (size_t i = 0; i < n; i++) app::model.push(buf[i], now - (uint64_t)(n - 1 - i) * 260u);
        if (c.requests != reqs0) {  // our own frames never come through here: another master
          ln.lastWasReply = false;
          app::cmd.onForeignRequest(now);
          app::emu.onForeignRequest(now);
        }
        if (c.replies != reps0) {
          ln.lastWasReply = true;
          ln.lastReplyUs = now;
          app::cmd.onReply(app::model.state().outputs(), now);
          app::emu.onReply(now);
          reportCmd();
        }
        if (c.dropped != drop0) app::emu.onBadFrame(now);
      }
      ln.lastByteUs = now;
      pendingGap = true;
      continue;
    }
    uint64_t now = esp_timer_get_time();
    if (pendingGap && now - ln.lastByteUs > GAP_US) {
      app::Lock l;
      uint32_t drop0 = app::model.counters().dropped;
      app::model.gap(now);
      if (app::model.counters().dropped != drop0) app::emu.onBadFrame(now);
      pendingGap = false;
    }
    if (writeOn) {
      cmdStep(now, ln);
      emuStep(esp_timer_get_time(), ln);
    }
    // Line level after > 50 ms of silence: 1 = idle high (normal), 0 = A/B
    // swapped. Re-sampled every second while quiet. The UART driver enables
    // the pad pull-up on RX, so an unplugged module or a loose TX-O wire also
    // reads 1: only "silent with no byte at all" hints at that.
    if (now - ln.lastByteUs > RX_IDLE_SAMPLE_US && now - lastIdleSampleUs > 1000000) {
      int8_t lvl = (int8_t)digitalRead(PIN_RX);
      lastIdleSampleUs = now;
      app::Lock l;
      app::model.setRxIdleLevel(lvl);
    }
    vTaskDelay(1);
  }
}

static void busBegin() {
  Serial1.setRxBufferSize(4096);  // before begin()
  // TX pin only when writing is enabled; DE stays low except inside busTransmit().
  Serial1.begin(38400, SERIAL_8N1, PIN_RX, writeOn ? PIN_TX : -1);
  Serial1.setRxFIFOFull(1);  // bytes delivered as they come, gaps measurable
  Serial1.setRxTimeout(1);
  Serial1.onReceiveError(onUartError);
  {
    app::Lock l;
    app::model.setWriteOn(writeOn);
    app::emu.setAllowed(writeOn && app::settings.write_emu);
    app::emu.setSleepUs((uint64_t)app::settings.emu_sleep_min * 60000000ULL);
    app::emu.setIsolate(isoOn);
  }
  if (isoOn) {  // screen-side receiver: RX only
    Serial2.setRxBufferSize(1024);
    Serial2.begin(38400, SERIAL_8N1, PIN_SCR_RX, -1);
    Serial2.setRxFIFOFull(1);
    Serial2.setRxTimeout(1);
  }
  xTaskCreatePinnedToCore(busTask, "bus", 4096, nullptr, 5, &busTaskHandle, 1);
}

// ------------------------------------------------------------------- Wi-Fi

static void startAP() {
  if (apActive) return;
  // Setup mode (first boot or after a factory reset): open network "<ap_ssid>-setup",
  // so the phone joins without typing anything; the page then forces the user to
  // choose the AP password, the Wi-Fi and the admin password (POST /api/setup).
  const bool setup = !app::settings.setup_done;
  char ssid[33];
  if (setup) {
    snprintf(ssid, sizeof ssid, "%.26s-setup", app::settings.ap_ssid);
  } else {
    snprintf(ssid, sizeof ssid, "%s", app::settings.ap_ssid);
  }
  if (!WiFi.softAP(ssid, setup ? nullptr : app::settings.ap_pass)) {
    app::note(NOTE_WIFI_AP_FAILED);
    return;
  }
  apActive = true;
  if (setup) app::note(NOTE_WIFI_SETUP);
  else app::note(NOTE_WIFI_AP, WiFi.softAPIP().toString().c_str());
  web_ap_started();
}

static void staConnect() {
  const Settings& s = app::settings;
  WiFi.begin(s.sta_ssid, s.sta_pass[0] ? s.sta_pass : nullptr);
}

void app::wifiScanHold() {
  if (!staEnabled || WiFi.status() == WL_CONNECTED) return;  // scanning works while connected
  if (!scanHoldMs) {
    WiFi.setAutoReconnect(false);
    WiFi.disconnect(false, false);  // stops the current attempt (reason ASSOC_LEAVE: no retry)
  }
  scanHoldMs = millis();
  if (!scanHoldMs) scanHoldMs = 1;
}

static void wifiBegin() {
  const Settings& s = app::settings;
  WiFi.persistent(false);
  WiFi.setHostname(s.hostname);  // before mode() on core 2.x
  staEnabled = s.setup_done && s.sta_ssid[0] != 0;  // setup mode: AP only
  bool ap = !staEnabled || s.ap_mode == AP_ALWAYS;
  WiFi.mode(staEnabled && ap ? WIFI_AP_STA : staEnabled ? WIFI_STA : WIFI_AP);
  WiFi.setSleep(true);  // modem sleep is mandatory when Bluetooth runs too
  if (ap) startAP();
  if (staEnabled) {
    WiFi.setAutoReconnect(true);
    staConnect();
    staStartMs = staDownSinceMs = millis();
  }
  if (MDNS.begin(s.hostname)) MDNS.addService("http", "tcp", 80);
}

static void wifiLoop(uint32_t now) {
  if (!staEnabled) return;
  bool conn = WiFi.status() == WL_CONNECTED;
  if (conn != staConnected) {
    staConnected = conn;
    if (conn) app::note(NOTE_WIFI_UP, WiFi.localIP().toString().c_str());
    else app::note(NOTE_WIFI_DOWN);
    if (!conn) staDownSinceMs = now;
  }
  if (conn) {
    // Connected: let the core reconnect at once after a short drop.
    if (staManual) {
      staManual = false;
      WiFi.setAutoReconnect(true);
    }
  } else if (scanHoldMs) {
    // Paused for a scan: resume a few seconds after it ended (the results stay
    // available to /api/wifi/scan; a page that stops polling cannot keep the
    // station off).
    if (WiFi.scanComplete() != WIFI_SCAN_RUNNING && now - scanHoldMs > SCAN_HOLD_MS) {
      scanHoldMs = 0;
      staManual = true;
      staRetryAtMs = now;
    }
  } else if (!staManual) {
    // With auto-reconnect, an unreachable network is retried back to back and
    // each attempt scans every channel: the soft-AP loses airtime and the IDF
    // refuses Wi-Fi scans. After STA_FALLBACK_MS, one attempt per minute.
    if (now - staDownSinceMs > STA_FALLBACK_MS) {
      staManual = true;
      WiFi.setAutoReconnect(false);
      staRetryAtMs = now + STA_RETRY_MS;
    }
  } else if ((int32_t)(now - staRetryAtMs) >= 0) {
    staRetryAtMs = now + STA_RETRY_MS;
    staConnect();
  }
  // Fallback AP: only if the station is still not connected after 20 s.
  // Once started it stays on until the next restart (no flapping).
  if (!apActive && app::settings.ap_mode == AP_FALLBACK && !conn && now - staStartMs > STA_FALLBACK_MS) {
    WiFi.mode(WIFI_AP_STA);
    startAP();
  }
}

static const char* staStatusName() {
  if (!staEnabled) return "disabled";
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) return "connected";
  if (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL || staManual || scanHoldMs ||
      millis() - staDownSinceMs > STA_FALLBACK_MS)
    return "failed";
  return "connecting";
}

// --------------------------------------------------------------------- BLE

static void bleSetInterval(uint16_t ms) {
  if (!bleActive || ms == advIntervalMs) return;
  uint32_t units = (uint32_t)ms * 1000u / 625u;  // 0.625 ms units
  if (units < 0xA0) units = 0xA0;                // 100 ms: minimum for non-connectable
  if (units > 0x4000) units = 0x4000;
  adv->stop();
  adv->setMinInterval((uint16_t)units);
  adv->setMaxInterval((uint16_t)units);
  adv->start();
  advIntervalMs = ms;
}

static void bleUpdate() {
  if (!bleActive) return;
  uint8_t buf[ADV_LEN];
  {
    app::Lock l;
    app::model.buildAdv(buf);
  }
  if (advEverSent && memcmp(buf, advSent, ADV_LEN) == 0) return;
  NimBLEAdvertisementData d;
  d.setFlags(0x06);  // LE general discoverable, BR/EDR not supported
  d.setManufacturerData(std::string((const char*)buf, ADV_LEN));
  adv->setAdvertisementData(d);  // updates the live advertisement
  memcpy(advSent, buf, ADV_LEN);
  advEverSent = true;
}

static void bleBegin() {
  if (!app::settings.ble_on) {
    esp_bt_controller_mem_release(ESP_BT_MODE_BTDM);  // gives ~ 60 kB of RAM back
    return;
  }
  NimBLEDevice::init(app::settings.ble_name);
  adv = NimBLEDevice::getAdvertising();
  adv->setAdvertisementType(BLE_GAP_CONN_MODE_NON);  // NOT connectable; scannable via the scan response
  NimBLEAdvertisementData sr;
  sr.setName(app::settings.ble_name);
  adv->setScanResponseData(sr);
  bleActive = true;
  bleUpdate();
  uint32_t units = (uint32_t)app::settings.ble_interval_ms * 1000u / 625u;
  adv->setMinInterval((uint16_t)units);
  adv->setMaxInterval((uint16_t)units);
  advIntervalMs = app::settings.ble_interval_ms;
  adv->start();
}

// --------------------------------------------------------------- settings

void app::applyLiveSettings() {
  {
    Lock l;
    model.setCal(settings.b1_cal_dv, settings.b2_cal_dv);
    emu.setSleepUs((uint64_t)settings.emu_sleep_min * 60000000ULL);
    emu.keep(esp_timer_get_time());  // a new delay counts from now
  }
  bleSetInterval(settings.ble_interval_ms);
  idleTracking = false;  // restart the sleep countdown
}

// --------------------------------------------------------------------- LED

static void ledWrite(bool on) { digitalWrite(PIN_LED, on ? LOW : HIGH); }

static void ledLoop(uint32_t now, BusStatus st, int8_t rxIdle, uint32_t replies) {
  bool on = false;
  switch (app::settings.led_mode) {
    case LED_ACTIVITY:
      if (replies != ledRepliesSeen) {
        ledRepliesSeen = replies;
        ledOffAtMs = now + 20;
        ledPulse = true;
      }
      // Latched flag: a bare time comparison would light up again once
      // millis() is 2^31 ms (24.8 days) past the last reply.
      if (ledPulse && (int32_t)(now - ledOffAtMs) >= 0) ledPulse = false;
      on = ledPulse;
      break;
    case LED_STATUS:
      if (st == BUS_ACTIVE) on = true;
      else if (st == BUS_BOOT || st == BUS_OFF || st == BUS_STANDBY) on = (now / 500) % 2;  // slow blink
      else if (rxIdle == 0) on = (now / 100) % 2;                       // fast: check A/B wiring
      break;
    default:
      break;
  }
  ledWrite(on);
}

// ------------------------------------------------------------------- sleep

static void goToSleep(bool sawReply) {
  if (sawReply) emptyWakes = 0;
  else if (emptyWakes < 255) emptyWakes++;
  Serial.printf("sleep: empty wakes %u\n", emptyWakes);

  if (bleActive) adv->stop();
  MDNS.end();
  WiFi.mode(WIFI_OFF);
  vTaskSuspend(busTaskHandle);
  deLow();  // even if the task was suspended mid-frame
  gpio_hold_en((gpio_num_t)PIN_DE);
  if (isoOn) {  // released during sleep: real screen on the bus
    digitalWrite(PIN_RELAY, app::settings.relay_low ? HIGH : LOW);
    gpio_hold_en((gpio_num_t)PIN_RELAY);
  }
  Serial1.end();

  ledWrite(false);  // keep the LED off during sleep
  gpio_hold_en((gpio_num_t)PIN_LED);
  gpio_deep_sleep_hold_en();

  bool lineHigh = digitalRead(PIN_RX) == HIGH;
  if (emptyWakes >= MAX_EMPTY_WAKES || !lineHigh) {
    Serial.printf("sleep: timer %llus (RX %s)\n", BACKOFF_US / 1000000ULL, lineHigh ? "high" : "LOW");
    esp_sleep_enable_timer_wakeup(BACKOFF_US);
  } else {
    Serial.println("sleep: wake on RX");
    rtc_gpio_pullup_en((gpio_num_t)PIN_RX);  // only matters if the module is unplugged
    rtc_gpio_pulldown_dis((gpio_num_t)PIN_RX);
    esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_RX, 0);
  }
  Serial.flush();
  esp_deep_sleep_start();
}

// Deep sleep when: option on, bus off/silent for sleep_idle_s, no HTTP request
// for 5 min, no client on the AP, no OTA in progress.
static void sleepLoop(uint32_t now, BusStatus st, uint32_t replies) {
  bool emuOn;
  {
    app::Lock l;
    emuOn = app::emu.state() != EMU_OFF;
  }
  // Never while emulating the screen: the box would lose its master.
  if (!app::settings.sleep_on || web_ota_running() || rebootAtMs || emuOn) {
    idleTracking = false;
    return;
  }
  if (st != BUS_OFF && st != BUS_SILENT) {
    idleTracking = false;
    return;
  }
  if (!idleTracking) {
    idleTracking = true;
    idleSinceMs = now;
  }
  if (now - idleSinceMs < (uint32_t)app::settings.sleep_idle_s * 1000u) return;
  uint32_t lastHttp = web_last_request_ms();
  if (lastHttp && now - lastHttp < SLEEP_HTTP_IDLE_MS) return;
  if (apActive && WiFi.softAPgetStationNum() > 0) return;
  goToSleep(replies > 0);
}

// -------------------------------------------------------------------- info

void app::writeInfo(JsonOut& j) {
  char buf[64];
  j.beginObj();
  j.kv("fw", FW_VERSION);
  j.kv("build", FW_BUILD);
  snprintf(buf, sizeof buf, "%d.%d.%d", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR,
           ESP_ARDUINO_VERSION_PATCH);
  j.kv("core", buf);
  j.kv("idf", esp_get_idf_version());
  snprintf(buf, sizeof buf, "%s rev %d", ESP.getChipModel(), (int)ESP.getChipRevision());
  j.kv("chip", buf);
  j.kv("mac", WiFi.macAddress().c_str());
  j.kvU("flash_mb", ESP.getFlashChipSize() / (1024u * 1024u));
  j.kvU("sketch_kb", sketchKb);
  j.kvU("ota_free_kb", ESP.getFreeSketchSpace() / 1024u);
  j.kvU("heap_free", ESP.getFreeHeap());
  j.kvU("heap_min", ESP.getMinFreeHeap());
  j.kv("reset_reason", resetReasonName(esp_reset_reason()));
  j.kvU("wake_cause", (uint32_t)wakeCause);
  j.kvB("setup", !settings.setup_done);

  j.key("wifi");
  j.beginObj();
  j.kvB("ap_on", apActive);
  if (settings.setup_done) {
    j.kv("ap_ssid", settings.ap_ssid);
  } else {
    char ssid[33];
    snprintf(ssid, sizeof ssid, "%.26s-setup", settings.ap_ssid);
    j.kv("ap_ssid", ssid);
  }
  j.kv("ap_ip", apActive ? WiFi.softAPIP().toString().c_str() : "");
  j.kvU("ap_clients", apActive ? WiFi.softAPgetStationNum() : 0);
  j.kv("sta_ssid", settings.sta_ssid);
  j.kv("sta_status", staStatusName());
  bool conn = staEnabled && WiFi.status() == WL_CONNECTED;
  j.kv("sta_ip", conn ? WiFi.localIP().toString().c_str() : "");
  j.kvI("rssi", conn ? WiFi.RSSI() : 0);
  j.kv("hostname", settings.hostname);
  j.endObj();

  j.key("ble");
  j.beginObj();
  j.kvB("on", bleActive);
  j.kv("name", settings.ble_name);
  j.kvU("interval_ms", settings.ble_interval_ms);
  uint8_t advBuf[ADV_LEN];
  {
    Lock l;
    model.buildAdv(advBuf);
  }
  char hex[ADV_LEN * 3];
  hex_bytes(advBuf, ADV_LEN, hex);
  j.kv("adv_hex", hex);
  j.endObj();

  j.key("bus_task");
  j.beginObj();
  j.kvU("stack_free", busTaskHandle ? uxTaskGetStackHighWaterMark(busTaskHandle) : 0);
  j.kvU("rx_overflows", rxOverflows);
  j.endObj();

  j.key("write");
  j.beginObj();
  j.kvB("on", writeOn);
  j.kvB("setting", settings.write_on);
  j.kvB("emu", writeOn && settings.write_emu);
  j.kvU("tx_pin", PIN_TX);
  j.kvU("de_pin", PIN_DE);
  {
    Lock l;
    j.kvU("frames_sent", cmd.sentFrames());
    j.kv("last_result", cmd_result_name(cmd.result()));
    j.kv("emu_state", emu_state_name(emu.state()));
    j.kvU("emu_frames", emu.sentFrames());
  }
  j.kvB("iso", isoOn);
  j.kvU("relay_pin", PIN_RELAY);
  j.kvU("scr_rx_pin", PIN_SCR_RX);
  j.kvB("relay_low", settings.relay_low);
  {
    Lock l;
    j.kvB("relay_open", relayIsOpen);
    j.kvU("scr_bytes", scrBytes);
    j.kvU("scr_req", scrReq);
  }
  j.kvU("echo_seen", echoSeen);
  j.kvU("tx_errors", txErrors);
  j.endObj();
  j.kvU("stream_clients", web_stream_clients());

  j.kvB("auth", settings.admin_pass[0] != 0);
  j.endObj();
}

// ------------------------------------------------------------ setup / loop

// Publishes the emulation state to the model (/api/state) and logs each
// change as an "emu" event. Caller holds app::lock.
static void emuReport(uint32_t now) {
  static uint32_t seen = 0;
  Model::EmuInfo e;
  e.allowed = app::emu.allowed();
  e.state = app::emu.state();
  e.reason = app::emu.reason();
  e.master = app::emu.master();
  e.sleep_s = (uint32_t)(app::emu.sleepUs() / 1000000ULL);
  e.left_s = (uint32_t)((app::emu.sleepLeftUs(esp_timer_get_time()) + 999999ULL) / 1000000ULL);
  e.iso = isoOn;
  e.relay_open = relayIsOpen;
  e.scr_req = scrReq;
  e.scr_poll = scrPoll;
  app::model.setEmu(e);
  static uint32_t relaySeen = 0;
  if (relaySwitches != relaySeen) {
    relaySeen = relaySwitches;
    const uint8_t code = relayIsOpen ? NOTE_RELAY_OPEN : NOTE_RELAY_CLOSED;
    app::model.note(now, code);
    Serial.printf("%8lu NOTE %s\n", (unsigned long)now, note_text(code));
  }
  if (app::emu.changes() != seen) {
    seen = app::emu.changes();
    app::model.emuEvent(now, e.state, e.reason);
    Serial.printf("%8lu EMU %s (%s)\n", (unsigned long)now, emu_state_name(e.state), emu_reason_name(e.reason));
  }
}

// The loop task (HTTP, DNS, model tick, BLE, LED, sleep) is watched by the
// task watchdog: if it stays blocked for LOOP_WDT_S (a client that stalls in
// the middle of an upload, ...), the chip restarts (reset reason task_wdt)
// instead of freezing. The core feeds it at every loop(); long transfers feed
// it after each block (web.cpp).
static void loopWatchdogBegin() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t c = {};
  c.timeout_ms = LOOP_WDT_S * 1000u;
  c.idle_core_mask = 1;  // as the core's default: idle task of CPU 0
  c.trigger_panic = true;
  esp_task_wdt_reconfigure(&c);
#else
  esp_task_wdt_init(LOOP_WDT_S, true);  // already running: updates the timeout
#endif
  enableLoopWDT();
}

void setup() {
  // FIRST: transceiver driver off (DE low) before anything else can run.
  pinMode(PIN_DE, OUTPUT);
  deLow();
  gpio_hold_dis((gpio_num_t)PIN_DE);
  deLow();
  gpio_hold_dis((gpio_num_t)PIN_LED);
  gpio_hold_dis((gpio_num_t)PIN_RELAY);
  gpio_deep_sleep_hold_dis();
  pinMode(PIN_LED, OUTPUT);
  ledWrite(false);

  Serial.begin(115200);
  wakeCause = esp_sleep_get_wakeup_cause();
  if (wakeCause == ESP_SLEEP_WAKEUP_TIMER) emptyWakes = 0;  // after back-off, listen for RX again
  if (wakeCause == ESP_SLEEP_WAKEUP_EXT0) rtc_gpio_deinit((gpio_num_t)PIN_RX);
  Serial.printf("\nNE356 web %s (%s), wake cause %d, reset %s\n", FW_VERSION, FW_BUILD, (int)wakeCause,
                resetReasonName(esp_reset_reason()));

  app::lock = xSemaphoreCreateMutex();
  app::model.fwBoot(millis(), (uint16_t)wakeCause);

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  settings_defaults(app::defaults, mac);
  settings_load(app::settings, app::defaults);
  app::model.setCal(app::settings.b1_cal_dv, app::settings.b2_cal_dv);
  writeOn = app::settings.write_on && app::settings.admin_pass[0] && app::settings.setup_done;
  isoOn = writeOn && app::settings.write_emu && app::settings.emu_isolate;
  if (isoOn) {  // released: real screen on the bus
    pinMode(PIN_RELAY, OUTPUT);
    digitalWrite(PIN_RELAY, app::settings.relay_low ? HIGH : LOW);
  }
  sketchKb = ESP.getSketchSize() / 1024u;

  busBegin();
  bleBegin();
  wifiBegin();
  web_begin();
  loopWatchdogBegin();
  Serial.printf("heap: free %u, min %u, largest block %u\n", (unsigned)ESP.getFreeHeap(),
                (unsigned)ESP.getMinFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
}

void loop() {
  static uint32_t lastTickMs = 0;
  web_loop();
  uint32_t now = millis();
  wifiLoop(now);

  BusStatus st;
  int8_t rxIdle;
  uint32_t replies;
  bool tick = now - lastTickMs >= 100;
  {
    app::Lock l;
    if (tick) {
      app::model.tick(now);
      emuReport(now);
    }
    st = app::model.status();
    rxIdle = app::model.rxIdleLevel();
    replies = app::model.counters().replies;
  }
  if (tick) {
    lastTickMs = now;
    bleUpdate();
    sleepLoop(now, st, replies);
  }
  ledLoop(now, st, rxIdle, replies);

  if (rebootAtMs && (int32_t)(now - rebootAtMs) >= 0) {
    // Emulating the screen: switch the box off cleanly (screen-off frame,
    // outputs remembered) rather than leaving it without a master.
    app::stopEmu(ER_REBOOT);
    Serial.println("restart");
    Serial.flush();
    ESP.restart();
  }
  delay(2);
}
