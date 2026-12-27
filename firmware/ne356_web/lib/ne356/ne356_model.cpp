#include "ne356_model.h"

#include <stdio.h>

#include "ne356_emu.h"

namespace ne356 {

const char* bus_name(BusStatus s) {
  switch (s) {
    case BUS_ACTIVE: return "active";
    case BUS_BOOT: return "boot";
    case BUS_OFF: return "off";
    case BUS_STANDBY: return "standby";
    default: return "silent";
  }
}

const char* event_name(uint8_t type) {
  static const char* const names[EV_COUNT] = {
      "fw_boot", "button", "release", "screen_off", "screen_on", "screen_boot", "bus_lost", "outputs",
      "water",   "grey",   "mains",   "byte4",      "unknown_req", "raw_change", "note", "cmd", "emu", "screen_standby"};
  return type < EV_COUNT ? names[type] : "note";
}

const char* frame_kind_name(uint8_t kind) {
  switch (kind) {
    case REQ_POLL: return "poll";
    case REQ_BOOT: return "boot";
    case REQ_PRESENCE: return "presence";
    case REQ_RELEASE: return "release";
    case REQ_SCREEN_OFF: return "screen_off";
    case REQ_BUTTON: return "button";
    case REQ_OTHER: return "other";
    case KIND_REPLY: return "reply";
    default: return "bad";
  }
}

static const char* dir_name(uint8_t d) {
  return d == DIR_REQ ? "req" : d == DIR_REP ? "rep" : d == DIR_TX ? "tx" : d == DIR_SCR ? "scr" : "bad";
}

// Age in ms. The bus task may timestamp a byte slightly after the loop sampled
// "now": a time up to ~65 s "in the future" counts as age 0.
static inline uint32_t age_ms(uint32_t now, uint32_t then) {
  uint32_t d = now - then;
  return d >= 0xFFFF0000u ? 0 : d;
}

Model::Model() : parser_(onReqCb, onRepCb, this, onDropCb) {
  memset(&state_, 0, sizeof(state_));
  memset(ev_, 0, sizeof(ev_));
  memset(notes_, 0, sizeof(notes_));
  memset(noteSeq_, 0xFF, sizeof(noteSeq_));
  memset(fr_, 0, sizeof(fr_));
  memset(hist_, 0, sizeof(hist_));
  memset(ts_, 0, sizeof(ts_));
}

// ---------------------------------------------------------------- bus input

void Model::push(uint8_t b, uint64_t t_us) {
  curUs_ = t_us;
  bytes_++;
  // Keep the receive time of every byte the parser holds, so frames get the
  // time of their first byte. The parser holds at most 32 bytes (+1 here).
  if (tsCount_ == sizeof(ts_) / sizeof(ts_[0])) popTs(1);
  ts_[(tsHead_ + tsCount_) % (sizeof(ts_) / sizeof(ts_[0]))] = t_us;
  tsCount_++;
  parser_.push(b);
}

void Model::pushOwn(const uint8_t* req, uint8_t n, uint64_t t_us) {
  own_ = true;
  for (uint8_t i = 0; i < n; i++) {
    push(req[i], t_us + (uint64_t)i * 260u);
    bytes_--;  // not received from the bus
  }
  own_ = false;
}

void Model::cmdEvent(uint32_t t_ms, uint8_t mask, bool on, uint8_t result) {
  addEvent(EV_CMD, t_ms, mask, (uint16_t)((on ? 0x100 : 0) | result));
}

void Model::screenSideFrame(const uint8_t* req, uint8_t kind, uint64_t t_us) {
  addFrame(DIR_SCR, t_us, req, REQ_LEN, kind, 0);
}

bool Model::screenTalking(uint32_t now) const {
  return haveReq_ && reqFresh_ && age_ms(now, lastReqMs_) < BUS_TIMEOUT_MS;
}

bool Model::screenStandby(uint32_t now) const {
  return standby_ && offRecent_ && age_ms(now, lastOffMs_) < BUS_TIMEOUT_MS;
}

bool Model::screenPolling(uint32_t now) const {
  return pollFresh_ && age_ms(now, lastPollMs_) < BUS_TIMEOUT_MS && !offCmd_ && !screenStandby(now);
}

void Model::emuEvent(uint32_t t_ms, uint8_t state, uint8_t reason) { addEvent(EV_EMU, t_ms, state, reason); }

void Model::gap(uint64_t t_us) {
  curUs_ = t_us;
  parser_.gap();
  flushBad();
}

uint64_t Model::popTs(uint8_t n) {
  const uint8_t cap = sizeof(ts_) / sizeof(ts_[0]);
  uint64_t first = tsCount_ ? ts_[tsHead_] : curUs_;
  if (n > tsCount_) n = tsCount_;
  tsHead_ = (uint8_t)((tsHead_ + n) % cap);
  tsCount_ = (uint8_t)(tsCount_ - n);
  return first;
}

void Model::onReqCb(const uint8_t* req, ReqKind kind, void* ctx) { ((Model*)ctx)->onRequest(req, kind); }
void Model::onRepCb(const State& st, const uint8_t* last_req, void* ctx) { ((Model*)ctx)->onReply(st, last_req); }
void Model::onDropCb(const uint8_t* bytes, uint8_t n, void* ctx) { ((Model*)ctx)->onDrop(bytes, n); }

void Model::onDrop(const uint8_t* bytes, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) {
    uint64_t t = popTs(1);
    if (badLen_ == REP_LEN) flushBad();
    if (badLen_ == 0) badT_ = t;
    bad_[badLen_++] = bytes[i];
  }
}

void Model::flushBad() {
  if (!badLen_) return;
  addFrame(DIR_BAD, badT_, bad_, badLen_, KIND_BAD, 0);
  badLen_ = 0;
}

void Model::onRequest(const uint8_t* req, ReqKind kind) {
  flushBad();
  uint64_t t0 = popTs(REQ_LEN);
  uint32_t now = (uint32_t)(curUs_ / 1000);

  uint32_t tev = (uint32_t)(t0 / 1000);  // events carry the time of the first byte
  if (own_) {  // our own frame: logged, never counted as screen activity
    addFrame(DIR_TX, t0, req, REQ_LEN, (uint8_t)kind, 0);
    // Screen emulation: our polls wake the box, our screen-off frame puts it
    // in standby, exactly as the screen's own frames would.
    if (kind == REQ_POLL || kind == REQ_PRESENCE || kind == REQ_SCREEN_OFF) {
      offCmd_ = kind == REQ_SCREEN_OFF;
      lastReqKind_ = kind;
      updateStatus(now);
    }
    return;
  }
  // "fresh": first request after a silence (or ever), or after a standby
  // episode ended.
  const bool offRecent = offRecent_ && age_ms(now, lastOffMs_) < BUS_TIMEOUT_MS;
  const bool inStandby = standby_ && offRecent;
  bool fresh = !haveReq_ || !reqFresh_ || age_ms(now, lastReqMs_) >= BUS_TIMEOUT_MS || standbyEnded_ ||
               (standby_ && !offRecent);
  standbyEnded_ = false;
  if (!offRecent) offRecent_ = standby_ = false;
  // Screen events, once per transition (a standby screen repeats off,
  // release and FF 00 00 80 7F every ~440 ms: one event, not three).
  if (kind == REQ_SCREEN_OFF) {
    if (!inStandby) addEvent(EV_SCREEN_OFF, tev);
    offRecent_ = true;
    lastOffMs_ = now;
    pollFresh_ = false;
  } else if (kind == REQ_POLL || kind == REQ_BUTTON) {  // the screen is really on
    if (fresh || offCmd_ || offRecent) addEvent(EV_SCREEN_ON, tev);
    offRecent_ = standby_ = false;
    pollFresh_ = true;
    lastPollMs_ = now;
  } else if (offRecent && kind != REQ_RELEASE) {  // off, yet still talking: standby
    if (!inStandby) addEvent(EV_SCREEN_STANDBY, tev);
    standby_ = true;
  } else if (kind == REQ_BOOT) {
    if (fresh || offCmd_ || lastReqKind_ != REQ_BOOT) addEvent(EV_SCREEN_BOOT, tev);
  } else if (fresh && !offRecent) {
    addEvent(EV_SCREEN_ON, tev);
  }
  if (kind == REQ_BUTTON) addEvent(EV_BUTTON, tev, req[1]);
  else if (kind == REQ_RELEASE && !offRecent) addEvent(EV_RELEASE, tev);
  else if (kind == REQ_OTHER) addEvent(EV_UNKNOWN_REQ, tev, req[1], (uint16_t)((req[2] << 8) | req[3]));

  // A release right after the screen-off command does not switch it back on.
  offCmd_ = kind == REQ_SCREEN_OFF || (offCmd_ && kind == REQ_RELEASE);
  haveReq_ = true;
  lastReqKind_ = kind;
  lastReqMs_ = now;
  reqFresh_ = true;
  addFrame(DIR_REQ, t0, req, REQ_LEN, (uint8_t)kind, 0);
  updateStatus(now);
}

void Model::onReply(const State& st, const uint8_t* last_req) {
  flushBad();
  uint64_t t0 = popTs(REP_LEN);
  uint32_t now = (uint32_t)(curUs_ / 1000);
  uint32_t tev = (uint32_t)(t0 / 1000);

  bool changed = !valid_ || memcmp(state_.raw, st.raw, REP_LEN - 1) != 0;
  if (valid_ && changed) {
    const State& o = state_;
    if (o.outputs() != st.outputs()) addEvent(EV_OUTPUTS, tev, o.outputs(), st.outputs());
    if (o.water_quarters() != st.water_quarters()) addEvent(EV_WATER, tev, o.water_quarters(), st.water_quarters());
    if (o.grey_full() != st.grey_full()) addEvent(EV_GREY, tev, o.grey_full(), st.grey_full());
    if (o.mains() != st.mains()) addEvent(EV_MAINS, tev, o.mains(), st.mains());
    if (o.byte4() != st.byte4()) addEvent(EV_BYTE4, tev, o.byte4(), st.byte4());
    static const uint8_t others[] = {1, 3, 5, 6, 9, 12, 13};
    for (uint8_t i : others)
      if (o.raw[i] != st.raw[i]) addEvent(EV_RAW_CHANGE, tev, i, st.raw[i]);
  }
  if (changed) change_++;
  state_ = st;
  valid_ = true;
  lastReplyMs_ = now;
  replyFresh_ = true;
  sum1_ += st.b1_raw();
  sum2_ += st.b2_raw();
  sumN_++;

  uint8_t flags = changed ? FF_CHANGED : 0;
  if (last_req) {
    ReqKind k = classify(last_req);
    if (k == REQ_POLL || k == REQ_PRESENCE) flags |= FF_AFTER_POLL;
  }
  addFrame(DIR_REP, t0, st.raw, REP_LEN, KIND_REPLY, flags);
  updateStatus(now);
}

// ------------------------------------------------------------ status machine

BusStatus Model::computeStatus(uint32_t now) const {
  if (screenStandby(now)) return BUS_STANDBY;  // off command repeated, still talking
  if (offCmd_) return BUS_OFF;  // screen-off command seen, nothing since
  bool reqRecent = haveReq_ && reqFresh_ && age_ms(now, lastReqMs_) < BUS_TIMEOUT_MS;
  if (reqRecent && lastReqKind_ == REQ_BOOT) return BUS_BOOT;
  if (valid_ && replyFresh_ && age_ms(now, lastReplyMs_) < BUS_TIMEOUT_MS && lastReqKind_ != REQ_BOOT)
    return BUS_ACTIVE;
  return BUS_SILENT;
}

void Model::updateStatus(uint32_t now) {
  if (reqFresh_ && age_ms(now, lastReqMs_) >= BUS_TIMEOUT_MS) reqFresh_ = false;
  if (replyFresh_ && age_ms(now, lastReplyMs_) >= BUS_TIMEOUT_MS) replyFresh_ = false;
  if (pollFresh_ && age_ms(now, lastPollMs_) >= BUS_TIMEOUT_MS) pollFresh_ = false;
  if (offRecent_ && age_ms(now, lastOffMs_) >= BUS_TIMEOUT_MS) {
    offRecent_ = false;
    if (standby_) standbyEnded_ = true;
    standby_ = false;
  }
  BusStatus s = computeStatus(now);
  if (s == BUS_SILENT && (status_ == BUS_ACTIVE || status_ == BUS_BOOT || status_ == BUS_STANDBY))
    addEvent(EV_BUS_LOST, now);
  status_ = s;
}

void Model::tick(uint32_t now) {
  if (!histStarted_) {
    histStarted_ = true;
    nextHistMs_ = now + HIST_INTERVAL_MS;
  }
  updateStatus(now);
  uint16_t guard = 0;
  while ((int32_t)(now - nextHistMs_) >= 0) {
    if (guard++ >= HIST_LEN) {  // clock jump: resynchronise
      nextHistMs_ = now + HIST_INTERVAL_MS;
      break;
    }
    pushHistory(nextHistMs_);
    nextHistMs_ += HIST_INTERVAL_MS;
  }
}

void Model::pushHistory(uint32_t t_ms) {
  HistPoint p;
  if (sumN_) {
    p.b1_raw = (uint8_t)((sum1_ + sumN_ / 2) / sumN_);
    p.b2_raw = (uint8_t)((sum2_ + sumN_ / 2) / sumN_);
    p.water_q = state_.water_quarters();
    p.flags = (uint8_t)((state_.grey_full() ? HF_GREY : 0) | (state_.mains() ? HF_MAINS : 0));
  } else {
    p.b1_raw = p.b2_raw = p.water_q = 0;
    p.flags = HF_NODATA;
  }
  sum1_ = sum2_ = sumN_ = 0;
  hist_[(histHead_ + histCount_) % HIST_LEN] = p;
  if (histCount_ < HIST_LEN) histCount_++;
  else histHead_ = (uint16_t)((histHead_ + 1) % HIST_LEN);
  lastHistMs_ = t_ms;
}

// ------------------------------------------------------------ events/frames

void Model::addEvent(uint8_t type, uint32_t t_ms, uint16_t a, uint16_t b, uint8_t note) {
  Event& e = ev_[nextEv_ % EVENT_RING];
  e.seq = nextEv_++;
  e.t_ms = t_ms;
  e.type = type;
  e.a = a;
  e.b = b;
  e.note = note;
}

void Model::fwBoot(uint32_t t_ms, uint16_t wake_cause) { addEvent(EV_FW_BOOT, t_ms, wake_cause); }

static const char* const NOTE_NAMES[NOTE_COUNT] = {
    "text",          "settings_saved", "settings_reboot", "reboot",        "factory_reset",
    "command",       "command_wake",   "emu_wake",        "emu_sleep",     "setup_done",
    "ota_start",     "ota_failed",     "ota_ok",          "wifi_ap_failed", "wifi_setup",
    "wifi_ap",       "wifi_up",        "wifi_down",       "relay_open",    "relay_closed"};
static const char* const NOTE_TEXTS[NOTE_COUNT] = {
    "%s",
    "Settings saved",
    "Settings saved, restart needed",
    "Restart requested",
    "Settings reset to defaults",
    "Command: %s",
    "Command: %s (wake)",
    "Emulated screen: wake requested",
    "Emulated screen: sleep requested",
    "Setup done, restarting",
    "OTA: receiving",
    "OTA failed: %s",
    "OTA done, restarting",
    "Wi-Fi: access point failed",
    "Wi-Fi: setup, open network",
    "Wi-Fi: access point %s",
    "Wi-Fi: connected %s",
    "Wi-Fi: disconnected",
    "Relay: original screen isolated",
    "Relay: original screen reconnected"};
static_assert(sizeof(NOTE_NAMES) / sizeof(NOTE_NAMES[0]) == NOTE_COUNT, "one name per note code");
static_assert(sizeof(NOTE_TEXTS) / sizeof(NOTE_TEXTS[0]) == NOTE_COUNT, "one text per note code");

const char* note_name(uint8_t code) { return code < NOTE_COUNT ? NOTE_NAMES[code] : "text"; }
const char* note_text(uint8_t code) { return code < NOTE_COUNT ? NOTE_TEXTS[code] : "%s"; }

void note_format(char* buf, size_t size, uint8_t code, const char* arg) {
  // Every text holds at most one "%s" (checked by the host tests).
  snprintf(buf, size, note_text(code), arg ? arg : "");
}

void Model::note(uint32_t t_ms, uint8_t code, const char* msg) {
  if (code >= NOTE_COUNT) code = NOTE_TEXT;
  if (!msg) msg = "";
  uint8_t slot = (uint8_t)(nextNote_++ % NOTE_SLOTS);  // reused only after NOTE_SLOTS newer notes
  size_t n = strlen(msg);
  if (n > NOTE_LEN) {
    n = NOTE_LEN;
    while (n && ((uint8_t)msg[n] & 0xC0) == 0x80) n--;  // do not cut a UTF-8 sequence
  }
  memcpy(notes_[slot], msg, n);
  notes_[slot][n] = 0;
  noteSeq_[slot] = nextEv_;
  addEvent(EV_NOTE, t_ms, code, 0, slot);
}

void Model::addFrame(uint8_t dir, uint64_t t_us, const uint8_t* bytes, uint8_t len, uint8_t kind, uint8_t flags) {
  Frame& f = fr_[nextFr_ % FRAME_RING];
  f.seq = nextFr_++;
  f.t_us = t_us;
  f.dir = dir;
  f.len = len > REP_LEN ? REP_LEN : len;
  f.kind = kind;
  f.flags = flags;
  memset(f.bytes, 0, REP_LEN);
  memcpy(f.bytes, bytes, f.len);
}

// --------------------------------------------------------------------- BLE

uint8_t Model::bleStatus() const {
  uint8_t s = 0;
  if (valid_) s |= ST_VALID;
  if (status_ == BUS_ACTIVE) s |= ST_BUS;
  if (offCmd_ || status_ == BUS_STANDBY) s |= ST_OFF_CMD;  // steady during a standby loop
  if (status_ == BUS_BOOT) s |= ST_BOOT;
  return s;
}

void Model::buildAdv(uint8_t out[ADV_LEN]) const {
  build_adv(out, valid_ ? &state_ : nullptr, bleStatus(), (uint8_t)change_);
}

int32_t Model::corrected_dv(uint8_t raw, int8_t cal) {
  int32_t v = (int32_t)State::decivolts(raw) + cal;
  return v < 0 ? 0 : v;
}

// -------------------------------------------------------------------- JSON

void Model::writeState(JsonOut& j, uint32_t now) const {
  char hex[REP_LEN * 3];
  j.beginObj();
  j.kvU("uptime_ms", now);
  j.kvB("valid", valid_);
  // Without any reply yet, the data is "as old as the uptime".
  j.kvU("age_ms", valid_ ? age_ms(now, lastReplyMs_) : now);
  j.kv("bus", bus_name(status_));
  j.kvU("water_q", valid_ ? state_.water_quarters() : 0);
  j.kvB("grey_full", valid_ && state_.grey_full());
  j.kvI("b1_dv", valid_ ? corrected_dv(state_.b1_raw(), cal1_) : 0);
  j.kvI("b2_dv", valid_ ? corrected_dv(state_.b2_raw(), cal2_) : 0);
  j.kvU("b1_raw", valid_ ? state_.b1_raw() : 0);
  j.kvU("b2_raw", valid_ ? state_.b2_raw() : 0);
  j.kvU("outputs", valid_ ? state_.outputs() : 0);
  j.kvB("mains", valid_ && state_.mains());
  j.kvU("byte4", valid_ ? state_.byte4() : 0);
  if (valid_) hex_bytes(state_.raw, REP_LEN, hex);
  else hex[0] = 0;
  j.kv("raw", hex);
  j.kvU("change", change_);
  j.kvI("rx_idle_level", rxIdle_);
  j.kvB("write_on", writeOn_);
  // Who polls the box: the real screen, this device, or nobody (SPEC section 13).
  j.kv("screen", emu_.master                                                       ? "emulated"
                : (status_ == BUS_ACTIVE || status_ == BUS_BOOT) && screenPolling(now) ? "real"
                : status_ == BUS_STANDBY                                               ? "standby"
                                                                                       : "off");
  j.key("emu");
  j.beginObj();
  j.kvB("allowed", writeOn_ && emu_.allowed);
  j.kv("state", emu_state_name(emu_.state));
  j.kv("reason", emu_reason_name(emu_.reason));
  j.kvU("sleep_s", emu_.sleep_s);
  j.kvU("left_s", emu_.left_s);
  j.kvB("iso", emu_.iso);
  j.kvB("relay_open", emu_.relay_open);
  j.kvU("scr_req", emu_.scr_req);
  j.kvU("scr_poll", emu_.scr_poll);
  j.endObj();
  const Counters& c = parser_.c;
  j.key("counters");
  j.beginObj();
  j.kvU("bytes", bytes_);
  j.kvU("requests", c.requests);
  j.kvU("replies", c.replies);
  j.kvU("dropped", c.dropped);
  j.kvU("orphan", c.orphan_replies);
  for (uint8_t k = 0; k <= REQ_OTHER; k++) j.kvU(frame_kind_name(k), c.by_kind[k]);
  j.endObj();
  j.key("seq");
  j.beginObj();
  j.kvU("events", nextEv_);
  j.kvU("frames", nextFr_);
  j.endObj();
  j.endObj();
}

// A "since" beyond the next sequence number means the client saw an earlier
// boot of the device: give it everything that is left.
static uint32_t clamp_since(uint32_t since, bool all, uint32_t oldest, uint32_t next) {
  if (all || since > next || since < oldest) return oldest;
  return since;
}

void Model::copyEvents(uint32_t since, bool all, EventsSnap& s) const {
  uint32_t from = clamp_since(since, all, oldestEvent(), nextEv_);
  s.next = nextEv_;
  s.n = 0;
  for (uint32_t q = from; q < nextEv_; q++) s.ev[s.n++] = ev_[q % EVENT_RING];
  memcpy(s.notes, notes_, sizeof(notes_));
  memcpy(s.note_seq, noteSeq_, sizeof(noteSeq_));
}

void Model::copyFrames(uint32_t since, bool all, bool polls, FramesSnap& s) const {
  uint32_t from = clamp_since(since, all, oldestFrame(), nextFr_);
  s.next = nextFr_;
  s.n = 0;
  for (uint32_t q = from; q < nextFr_; q++) {
    const Frame& f = fr_[q % FRAME_RING];
    if (!polls) {
      if (f.dir == DIR_REQ && (f.kind == REQ_POLL || f.kind == REQ_PRESENCE)) continue;
      if (f.dir == DIR_REP && (f.flags & FF_AFTER_POLL) && !(f.flags & FF_CHANGED)) continue;
    }
    s.f[s.n++] = f;
  }
}

void Model::copyHistory(uint32_t now, HistorySnap& s) const {
  s.now_ms = now;
  s.last_ms = histCount_ ? lastHistMs_ : 0;
  s.n = histCount_;
  s.cal1 = cal1_;
  s.cal2 = cal2_;
  for (uint16_t i = 0; i < histCount_; i++) s.p[i] = hist_[(histHead_ + i) % HIST_LEN];
}

void Model::writeEvents(const EventsSnap& s, JsonOut& j) {
  j.beginObj();
  j.kvU("next", s.next);
  j.key("events");
  j.beginArr();
  for (uint16_t i = 0; i < s.n; i++) {
    const Event& e = s.ev[i];
    j.beginObj();
    j.kvU("seq", e.seq);
    j.kvU("t_ms", e.t_ms);
    j.kv("type", event_name(e.type));
    j.kvU("a", e.a);
    j.kvU("b", e.b);
    if (e.type == EV_NOTE) {
      // e.note < NOTE_SLOTS always holds (uint8_t, see the static_assert).
      const char* arg = s.note_seq[e.note] == e.seq ? s.notes[e.note] : "";
      char text[NOTE_LEN + 64];
      note_format(text, sizeof text, (uint8_t)e.a, arg);
      j.kv("note", note_name((uint8_t)e.a));
      j.kv("arg", arg);
      j.kv("msg", text);
    } else {
      j.kv("msg", "");
    }
    j.endObj();
  }
  j.endArr();
  j.endObj();
}

void Model::writeFrames(const FramesSnap& s, JsonOut& j) {
  char hex[REP_LEN * 3];
  j.beginObj();
  j.kvU("next", s.next);
  j.key("frames");
  j.beginArr();
  for (uint16_t i = 0; i < s.n; i++) {
    const Frame& f = s.f[i];
    j.beginObj();
    j.kvU("seq", f.seq);
    j.kvU("t_us", f.t_us);
    j.kv("dir", dir_name(f.dir));
    j.kv("kind", frame_kind_name(f.kind));
    hex_bytes(f.bytes, f.len, hex);
    j.kv("hex", hex);
    j.endObj();
  }
  j.endArr();
  j.endObj();
}

// Same layout as outils/decode.py output, readable by firmware/test/test_proto:
// "   12.345678 [ 5] FF 00 00 C0 BF", " !" appended to discarded bytes.
void Model::writeFramesTxt(const FramesSnap& s, Sink sink, void* ctx) {
  JsonOut o(sink, ctx);  // used as a buffered writer only
  char line[96];
  char hex[REP_LEN * 3];
  for (uint16_t i = 0; i < s.n; i++) {
    const Frame& f = s.f[i];
    hex_bytes(f.bytes, f.len, hex);
    unsigned long sec = (unsigned long)(f.t_us / 1000000u);
    unsigned long us = (unsigned long)(f.t_us % 1000000u);
    int n = snprintf(line, sizeof line, "%5lu.%06lu [%2u] %s%s\n", sec, us, (unsigned)f.len, hex,
                     f.dir == DIR_BAD ? " !" : f.dir == DIR_TX ? " tx" : f.dir == DIR_SCR ? " scr" : "");
    if (n > 0) o.raw(line, (size_t)n < sizeof line ? (size_t)n : sizeof line - 1);
  }
  o.flush();
}

void Model::writeHistory(const HistorySnap& s, JsonOut& j) {
  j.beginObj();
  j.kvU("interval_s", HIST_INTERVAL_MS / 1000);
  j.kvU("now_ms", s.now_ms);
  j.kvU("last_ms", s.last_ms);
  j.kvU("n", s.n);
  j.key("b1");
  j.beginArr();
  for (uint16_t i = 0; i < s.n; i++)
    j.i64((s.p[i].flags & HF_NODATA) ? 0 : corrected_dv(s.p[i].b1_raw, s.cal1));
  j.endArr();
  j.key("b2");
  j.beginArr();
  for (uint16_t i = 0; i < s.n; i++)
    j.i64((s.p[i].flags & HF_NODATA) ? 0 : corrected_dv(s.p[i].b2_raw, s.cal2));
  j.endArr();
  j.key("water");
  j.beginArr();
  for (uint16_t i = 0; i < s.n; i++) j.u64(s.p[i].water_q);
  j.endArr();
  j.key("flags");
  j.beginArr();
  for (uint16_t i = 0; i < s.n; i++) j.u64(s.p[i].flags);
  j.endArr();
  j.endObj();
}

}  // namespace ne356
