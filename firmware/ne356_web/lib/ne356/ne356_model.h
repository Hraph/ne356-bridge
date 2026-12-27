// NE356 bus model: current state, bus status machine, counters, and the
// event / frame / history rings, with their JSON serialisation.
// Pure C++ (no Arduino), so it is unit-tested on the host (env native).
//
// Not thread-safe: the firmware protects one Model instance with a mutex.
// Large responses are produced in two steps: copy*() into a snapshot while
// holding the lock, then write*() from the snapshot after releasing it.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "ne356_json.h"
#include "ne356_proto.h"

namespace ne356 {

static const uint32_t BUS_TIMEOUT_MS = 2000;     // no reply/request for this long -> silent
static const uint16_t EVENT_RING = 256;
static const uint16_t FRAME_RING = 512;
static const uint16_t HIST_LEN = 2880;           // 24 h at 30 s
static const uint32_t HIST_INTERVAL_MS = 30000;
// One text slot per ring entry: a "note" event keeps its text as long as the
// event itself is in the ring (SPEC section 2).
static const uint16_t NOTE_SLOTS = EVENT_RING;
static_assert(NOTE_SLOTS <= 256, "Event.note is a uint8_t slot index");
static const uint8_t NOTE_LEN = 40;              // bytes, without the terminating NUL

// BUS_STANDBY: the real screen sent its screen-off command but keeps talking
// (off, release, FF 00 00 80 7F every ~440 ms, seen on the van on 27/12/2026
// once this device had polled the box): display off, box held in standby.
enum BusStatus : uint8_t { BUS_SILENT, BUS_ACTIVE, BUS_BOOT, BUS_OFF, BUS_STANDBY };
const char* bus_name(BusStatus s);

enum EvType : uint8_t {
  EV_FW_BOOT,
  EV_BUTTON,
  EV_RELEASE,
  EV_SCREEN_OFF,
  EV_SCREEN_ON,
  EV_SCREEN_BOOT,
  EV_BUS_LOST,
  EV_OUTPUTS,
  EV_WATER,
  EV_GREY,
  EV_MAINS,
  EV_BYTE4,
  EV_UNKNOWN_REQ,
  EV_RAW_CHANGE,
  EV_NOTE,
  EV_CMD,  // command sent by this device: a = mask, b = (wanted on ? 0x100 : 0) | CmdResult
  EV_EMU,  // screen emulation (SPEC section 13): a = EmuState, b = EmuReason
  EV_SCREEN_STANDBY,  // the real screen is off but keeps sending requests (BUS_STANDBY)
  EV_COUNT
};
const char* event_name(uint8_t type);

struct Event {
  uint32_t seq;
  uint32_t t_ms;
  uint16_t a, b;  // EV_NOTE: a = NoteCode
  uint8_t type;
  uint8_t note;   // EV_NOTE: slot of the argument in the note table
};

// Journal notes of the firmware: a stable code (its name is the API value,
// "note" in /api/events) and an optional argument. The English text is built
// from note_text(code), where "%s" stands for the argument.
enum NoteCode : uint8_t {
  NOTE_TEXT,             // free text: the argument
  NOTE_SETTINGS_SAVED,
  NOTE_SETTINGS_REBOOT,  // saved, restart needed
  NOTE_REBOOT,
  NOTE_FACTORY_RESET,
  NOTE_COMMAND,          // argument: "<output> on|off"
  NOTE_COMMAND_WAKE,     // same, the box is woken first
  NOTE_EMU_WAKE,
  NOTE_EMU_SLEEP,
  NOTE_SETUP_DONE,
  NOTE_OTA_START,
  NOTE_OTA_FAILED,       // argument: OTA error code
  NOTE_OTA_OK,
  NOTE_WIFI_AP_FAILED,
  NOTE_WIFI_SETUP,
  NOTE_WIFI_AP,          // argument: IP
  NOTE_WIFI_UP,          // argument: IP
  NOTE_WIFI_DOWN,
  NOTE_RELAY_OPEN,
  NOTE_RELAY_CLOSED,
  NOTE_COUNT
};
const char* note_name(uint8_t code);  // "text", "settings_saved", ...
const char* note_text(uint8_t code);  // English, "%s" = argument
// English text of a note into buf (always NUL-terminated).
void note_format(char* buf, size_t size, uint8_t code, const char* arg);

// DIR_TX: sent by this device. DIR_SCR: request of the isolated real screen
// (screen-side receiver, SPEC section 13).
enum FrameDir : uint8_t { DIR_REQ, DIR_REP, DIR_BAD, DIR_TX, DIR_SCR };
// Frame.kind: ReqKind (0..REQ_OTHER) for requests, then these two.
static const uint8_t KIND_REPLY = REQ_OTHER + 1;
static const uint8_t KIND_BAD = REQ_OTHER + 2;
const char* frame_kind_name(uint8_t kind);
enum : uint8_t {
  FF_CHANGED = 1,     // reply differs from the previous reply
  FF_AFTER_POLL = 2,  // reply answers a poll or presence request
};

struct Frame {
  uint64_t t_us;  // time of the first byte (uptime, us)
  uint32_t seq;
  uint8_t dir, len, kind, flags;
  uint8_t bytes[REP_LEN];
};

enum : uint8_t { HF_GREY = 1, HF_MAINS = 2, HF_NODATA = 4 };
struct HistPoint {
  uint8_t b1_raw, b2_raw, water_q, flags;
};

struct EventsSnap {
  uint32_t next;
  uint16_t n;
  Event ev[EVENT_RING];
  char notes[NOTE_SLOTS][NOTE_LEN + 1];
  uint32_t note_seq[NOTE_SLOTS];
};

struct FramesSnap {
  uint32_t next;
  uint16_t n;
  Frame f[FRAME_RING];
};

struct HistorySnap {
  uint32_t now_ms, last_ms;
  uint16_t n;
  int8_t cal1, cal2;
  HistPoint p[HIST_LEN];
};

class Model {
 public:
  Model();
  Model(const Model&) = delete;
  Model& operator=(const Model&) = delete;

  // ---- bus input (bus task) ----
  void push(uint8_t b, uint64_t t_us);  // one received byte
  // A request this device just transmitted (the transceiver does not echo it
  // back): logged as a "tx" frame, so the box's reply is attributed to it.
  // It does not count as screen activity (status, events, byte counter).
  void pushOwn(const uint8_t* req, uint8_t n, uint64_t t_us);
  // A request of the isolated real screen (screen-side receiver): frame ring only.
  void screenSideFrame(const uint8_t* req, uint8_t kind, uint64_t t_us);
  void cmdEvent(uint32_t t_ms, uint8_t mask, bool on, uint8_t result);
  void gap(uint64_t t_us);              // line idle > 2 ms
  // ---- periodic (every ~100 ms) ----
  void tick(uint32_t now_ms);
  // ---- firmware events ----
  void fwBoot(uint32_t t_ms, uint16_t wake_cause);
  void note(uint32_t t_ms, uint8_t code, const char* arg = "");
  void note(uint32_t t_ms, const char* text) { note(t_ms, NOTE_TEXT, text); }
  void setCal(int8_t b1_dv, int8_t b2_dv) { cal1_ = b1_dv; cal2_ = b2_dv; }
  void setRxIdleLevel(int8_t lvl) { rxIdle_ = lvl; }
  void setWriteOn(bool on) { writeOn_ = on; }  // reported in /api/state
  // Screen emulation, reported in /api/state ("screen", "emu").
  struct EmuInfo {
    bool allowed = false;
    uint8_t state = 0, reason = 0;  // EmuState, EmuReason
    bool master = false;            // this device polls the box
    uint32_t sleep_s = 0;           // sleep delay, 0 = never
    uint32_t left_s = 0;            // before sleep (0 if not running)
    bool iso = false;               // isolation relay in use (option emu_isolate)
    bool relay_open = false;        // real screen disconnected right now
    uint32_t scr_req = 0, scr_poll = 0;  // requests / polls seen on the screen side
  };
  void setEmu(const EmuInfo& e) { emu_ = e; }
  void emuEvent(uint32_t t_ms, uint8_t state, uint8_t reason);

  // ---- read access ----
  BusStatus status() const { return status_; }
  // The real screen polls: a foreign FF 00 00 C0 BF (or button) within
  // BUS_TIMEOUT_MS, no screen-off since, not in standby (our own frames,
  // screen emulation included, never count). A lone release or presence
  // frame is not enough: a standby screen sends those too.
  bool screenPolling(uint32_t now_ms) const;
  // The real screen sends requests (on, booting or in BUS_STANDBY).
  bool screenTalking(uint32_t now_ms) const;
  // The real screen is in BUS_STANDBY: off, but still talking.
  bool screenStandby(uint32_t now_ms) const;
  bool valid() const { return valid_; }
  const State& state() const { return state_; }
  uint32_t lastReplyMs() const { return lastReplyMs_; }
  uint32_t changeCounter() const { return change_; }
  const Counters& counters() const { return parser_.c; }
  uint32_t bytes() const { return bytes_; }
  uint32_t nextEventSeq() const { return nextEv_; }
  uint32_t nextFrameSeq() const { return nextFr_; }
  int8_t rxIdleLevel() const { return rxIdle_; }
  bool offCmd() const { return offCmd_; }
  uint8_t bleStatus() const;
  void buildAdv(uint8_t out[ADV_LEN]) const;
  // Corrected battery voltage (decivolts) for a raw reading, 0 stays 0.
  static int32_t corrected_dv(uint8_t raw, int8_t cal);

  // ---- JSON ----
  void writeState(JsonOut& j, uint32_t now_ms) const;
  // since: first sequence number wanted; all = ignore since.
  void copyEvents(uint32_t since, bool all, EventsSnap& s) const;
  void copyFrames(uint32_t since, bool all, bool polls, FramesSnap& s) const;
  void copyHistory(uint32_t now_ms, HistorySnap& s) const;
  static void writeEvents(const EventsSnap& s, JsonOut& j);
  static void writeFrames(const FramesSnap& s, JsonOut& j);
  static void writeFramesTxt(const FramesSnap& s, Sink sink, void* ctx);
  static void writeHistory(const HistorySnap& s, JsonOut& j);

 private:
  static void onReqCb(const uint8_t* req, ReqKind kind, void* ctx);
  static void onRepCb(const State& st, const uint8_t* last_req, void* ctx);
  static void onDropCb(const uint8_t* bytes, uint8_t n, void* ctx);
  void onRequest(const uint8_t* req, ReqKind kind);
  void onReply(const State& st, const uint8_t* last_req);
  void onDrop(const uint8_t* bytes, uint8_t n);

  uint64_t popTs(uint8_t n);
  void flushBad();
  void addEvent(uint8_t type, uint32_t t_ms, uint16_t a = 0, uint16_t b = 0, uint8_t note = 0);
  void addFrame(uint8_t dir, uint64_t t_us, const uint8_t* bytes, uint8_t len, uint8_t kind, uint8_t flags);
  BusStatus computeStatus(uint32_t now_ms) const;
  void updateStatus(uint32_t now_ms);
  void pushHistory(uint32_t t_ms);
  uint32_t oldestEvent() const { return nextEv_ > EVENT_RING ? nextEv_ - EVENT_RING : 0; }
  uint32_t oldestFrame() const { return nextFr_ > FRAME_RING ? nextFr_ - FRAME_RING : 0; }

  Parser parser_;
  bool own_ = false;  // inside pushOwn()
  uint32_t bytes_ = 0;
  uint64_t curUs_ = 0;

  // Receive times of the bytes still held by the parser (its buffer is 32).
  uint64_t ts_[64];
  uint8_t tsHead_ = 0, tsCount_ = 0;

  // Dropped bytes, coalesced into "bad" frames.
  uint8_t bad_[REP_LEN];
  uint8_t badLen_ = 0;
  uint64_t badT_ = 0;

  // State and status machine.
  State state_;
  bool valid_ = false;
  uint32_t lastReplyMs_ = 0;
  bool haveReq_ = false;
  ReqKind lastReqKind_ = REQ_OTHER;
  uint32_t lastReqMs_ = 0;
  bool offCmd_ = false;
  // Foreign screen-off command seen within BUS_TIMEOUT_MS (offRecent_), and
  // the screen kept talking after it (standby_). standbyEnded_: standby just
  // expired, the next request starts a new episode.
  bool offRecent_ = false, standby_ = false, standbyEnded_ = false;
  uint32_t lastOffMs_ = 0;
  // Foreign poll (FF 00 00 C0 BF) or button within BUS_TIMEOUT_MS.
  bool pollFresh_ = false;
  uint32_t lastPollMs_ = 0;
  // Latched "seen within BUS_TIMEOUT_MS" flags, cleared by updateStatus(), so
  // millis() wraparound (49.7 days) can never make old data look fresh.
  bool reqFresh_ = false, replyFresh_ = false;
  BusStatus status_ = BUS_SILENT;
  uint32_t change_ = 0;
  int8_t rxIdle_ = -1;
  bool writeOn_ = false;
  EmuInfo emu_;
  int8_t cal1_ = 0, cal2_ = 0;

  // Events.
  Event ev_[EVENT_RING];
  uint32_t nextEv_ = 0;
  char notes_[NOTE_SLOTS][NOTE_LEN + 1];
  uint32_t noteSeq_[NOTE_SLOTS];
  uint32_t nextNote_ = 0;

  // Frames.
  Frame fr_[FRAME_RING];
  uint32_t nextFr_ = 0;

  // History.
  HistPoint hist_[HIST_LEN];
  uint16_t histHead_ = 0, histCount_ = 0;
  bool histStarted_ = false;
  uint32_t nextHistMs_ = 0, lastHistMs_ = 0;
  uint32_t sum1_ = 0, sum2_ = 0, sumN_ = 0;
};

}  // namespace ne356
