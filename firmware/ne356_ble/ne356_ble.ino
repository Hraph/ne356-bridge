// NE356-RA bus sniffer -> BLE advertising. LISTEN ONLY: this sketch never
// transmits on the RS485 bus (UART TX is not attached, transceiver DE/RE tied to GND).
//
// Prototype target: LOLIN32 Lite (classic ESP32), Arduino-ESP32 core 2.x or 3.x.
// Board in the IDE: "WEMOS LOLIN32 Lite" (or "ESP32 Dev Module").
//
// Wiring (SP3485 breakout, SparkFun BOB-10124 clone):
//   module TX-O (= SP3485 RO, pin 1) -> GPIO32
//   module RTS                       -> GND   (receive only)
//   module RX-I                      -> not connected
//   module VCC -> 3V, GND -> GND (common with the van ground)
//   A / B -> JP11 pins, A = the wire that is HIGH at idle (measure it)
//
// Behaviour:
//   - decodes requests/replies (see PROTOCOLE.md and ne356_proto.h)
//   - advertises the last reply in BLE manufacturer data (company 0xFFFF),
//     name "NE356" in the scan response; no connection needed
//   - debug log on USB serial at 115200
//   - after IDLE_SLEEP_MS of bus silence: deep sleep, wake when RX goes low
//   - 3 wakes in a row without any valid reply -> timer-only sleep (back-off)

#include <BLEDevice.h>
#include <BLEAdvertising.h>
#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include "driver/gpio.h"
#include "ne356_proto.h"

using namespace ne356;

static const int PIN_RX = 32;   // RTC GPIO: can wake the chip from deep sleep
static const int PIN_LED = 22;  // on-board LED, active low, kept off

static const uint32_t GAP_US = 2000;          // idle time that ends a frame
static const uint32_t BUS_ACTIVE_MS = 2000;   // reply seen recently -> "bus active"
static const uint32_t IDLE_SLEEP_MS = 10000;  // silence before deep sleep
static const uint8_t  MAX_EMPTY_WAKES = 3;
static const uint64_t BACKOFF_US = 60ULL * 1000000ULL;
static const uint16_t ADV_INTERVAL = 800;     // x 0.625 ms = 500 ms

RTC_DATA_ATTR static uint8_t emptyWakes = 0;
RTC_DATA_ATTR static uint8_t changeCounter = 0;

static BLEAdvertising* adv = nullptr;
static State lastState;
static bool haveState = false;
static bool sawReplyThisWake = false;
static bool offCmd = false;
static bool bootMode = false;
static uint32_t lastByteUs = 0, lastByteMs = 0, lastReplyMs = 0;
static uint8_t advBuf[ADV_LEN];
static uint8_t advSent[ADV_LEN];
static bool advEverSent = false;

static const char* kindName(ReqKind k) {
  switch (k) {
    case REQ_POLL: return "poll";
    case REQ_BOOT: return "boot";
    case REQ_PRESENCE: return "presence";
    case REQ_RELEASE: return "release";
    case REQ_SCREEN_OFF: return "screen_off";
    case REQ_BUTTON: return "button";
    default: return "other";
  }
}

static void onRequest(const uint8_t* r, ReqKind k, void*) {
  if (k == REQ_SCREEN_OFF) offCmd = true;
  else if (k == REQ_POLL || k == REQ_BOOT) offCmd = false;
  if (k == REQ_BOOT) bootMode = true;
  else if (k == REQ_POLL) bootMode = false;
  if (k != REQ_POLL && k != REQ_PRESENCE)
    Serial.printf("%8lu REQ %-10s %02X %02X %02X %02X %02X\n", (unsigned long)millis(), kindName(k), r[0], r[1],
                  r[2], r[3], r[4]);
}

static void onReply(const State& s, const uint8_t*, void*) {
  lastReplyMs = millis();
  sawReplyThisWake = true;
  if (haveState && memcmp(lastState.raw, s.raw, REP_LEN - 1) == 0) return;
  lastState = s;
  haveState = true;
  changeCounter++;
  uint16_t v1 = State::decivolts(s.b1_raw()), v2 = State::decivolts(s.b2_raw());
  Serial.printf("%8lu REP water %u/4 grey %s B1 %u.%u V B2 %u.%u V outputs %02X 230V %s byte4 %u | ",
                (unsigned long)millis(), s.water_quarters(), s.grey_full() ? "PLEIN" : "ok", v1 / 10, v1 % 10,
                v2 / 10, v2 % 10, s.outputs(), s.mains() ? "oui" : "non", s.byte4());
  for (uint8_t i = 0; i < REP_LEN; i++) Serial.printf("%02X ", s.raw[i]);
  Serial.println();
}

static Parser parser(onRequest, onReply, nullptr);

static void updateAdvertising() {
  uint8_t status = 0;
  if (haveState) status |= ST_VALID;
  if (lastReplyMs && millis() - lastReplyMs < BUS_ACTIVE_MS) status |= ST_BUS;
  if (offCmd) status |= ST_OFF_CMD;
  if (bootMode) status |= ST_BOOT;
  build_adv(advBuf, haveState ? &lastState : nullptr, status, changeCounter);
  if (advEverSent && memcmp(advBuf, advSent, ADV_LEN) == 0) return;

  BLEAdvertisementData d;
  d.setFlags(0x06);  // LE general discoverable, BR/EDR not supported
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  d.setManufacturerData(String((const char*)advBuf, ADV_LEN));
#else
  d.setManufacturerData(std::string((const char*)advBuf, ADV_LEN));
#endif
  adv->setAdvertisementData(d);  // updates the live advertisement
  memcpy(advSent, advBuf, ADV_LEN);
  advEverSent = true;
}

static void goToSleep() {
  if (sawReplyThisWake) emptyWakes = 0;
  else emptyWakes++;

  adv->stop();
  Serial1.end();

  // Keep the LED off during sleep.
  digitalWrite(PIN_LED, HIGH);
  gpio_hold_en((gpio_num_t)PIN_LED);
  gpio_deep_sleep_hold_en();

  bool lineHigh = digitalRead(PIN_RX) == HIGH;
  if (emptyWakes >= MAX_EMPTY_WAKES || !lineHigh) {
    Serial.printf("sleep: back-off %llus (empty wakes %u, RX %s)\n", BACKOFF_US / 1000000ULL, emptyWakes,
                  lineHigh ? "high" : "LOW");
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

void setup() {
  gpio_hold_dis((gpio_num_t)PIN_LED);
  gpio_deep_sleep_hold_dis();
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);

  Serial.begin(115200);
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  if (cause == ESP_SLEEP_WAKEUP_TIMER) emptyWakes = 0;  // after back-off, listen for RX again
  if (cause == ESP_SLEEP_WAKEUP_EXT0) rtc_gpio_deinit((gpio_num_t)PIN_RX);
  Serial.printf("\nNE356 sniffer, wake cause %d, empty wakes %u\n", (int)cause, emptyWakes);

  Serial1.setRxBufferSize(512);
  Serial1.begin(38400, SERIAL_8N1, PIN_RX, -1);  // RX only, TX not attached
  Serial1.setRxFIFOFull(1);  // deliver bytes as they come, so gaps are measurable
  Serial1.setRxTimeout(1);

  BLEDevice::init("NE356");
  adv = BLEDevice::getAdvertising();
  adv->setAdvertisementType(ADV_TYPE_SCAN_IND);  // scannable, not connectable
  adv->setMinInterval(ADV_INTERVAL);
  adv->setMaxInterval(ADV_INTERVAL);
  BLEAdvertisementData sr;
  sr.setName("NE356");
  adv->setScanResponseData(sr);
  updateAdvertising();
  adv->start();

  lastByteUs = micros();
  lastByteMs = millis();
}

void loop() {
  while (Serial1.available()) {
    parser.push((uint8_t)Serial1.read());
    lastByteUs = micros();
    lastByteMs = millis();
  }
  if (micros() - lastByteUs > GAP_US) parser.gap();

  updateAdvertising();

  if (millis() - lastByteMs > IDLE_SLEEP_MS) goToSleep();
  delay(1);
}
