// NE356-RA bus (JP11) frame parser. Pure C++, no Arduino dependency,
// so the same code runs on the ESP32 and in the host test (firmware/test).
// Protocol: see PROTOCOLE.md.
#pragma once
#include <stdint.h>
#include <string.h>

namespace ne356 {

static const uint8_t REQ_LEN = 5;   // FF b1 b2 b3 CK
static const uint8_t REP_LEN = 15;  // reply from the control box

enum ReqKind : uint8_t {
  REQ_POLL,      // FF 00 00 C0 BF, every ~425 ms
  REQ_BOOT,      // FF 00 00 80 7F, every ~105 ms after a cold start of the screen
  REQ_PRESENCE,  // FF 40 00 00 3F, every ~6 s
  REQ_RELEASE,   // FF 00 00 00 FF, ~10 ms after a button press
  REQ_SCREEN_OFF,// FF 00 40 00 3F
  REQ_BUTTON,    // FF <mask> 00 C0 CK
  REQ_OTHER,
};

inline uint8_t sum8(const uint8_t* p, uint8_t n) {
  uint8_t s = 0;
  for (uint8_t i = 0; i < n; i++) s += p[i];
  return s;
}

inline ReqKind classify(const uint8_t* r) {
  if (r[1] == 0x00 && r[2] == 0x00 && r[3] == 0xC0) return REQ_POLL;
  if (r[1] == 0x00 && r[2] == 0x00 && r[3] == 0x80) return REQ_BOOT;
  if (r[1] == 0x40 && r[2] == 0x00 && r[3] == 0x00) return REQ_PRESENCE;
  if (r[1] == 0x00 && r[2] == 0x00 && r[3] == 0x00) return REQ_RELEASE;
  if (r[1] == 0x00 && r[2] == 0x40 && r[3] == 0x00) return REQ_SCREEN_OFF;
  if (r[1] != 0x00 && r[2] == 0x00 && r[3] == 0xC0) return REQ_BUTTON;
  return REQ_OTHER;
}

// Decoded view of a 15-byte reply.
struct State {
  uint8_t raw[REP_LEN];
  uint8_t water_quarters() const {  // byte 0: cumulative probes 0x0/1/3/7/F
    uint8_t n = 0;
    for (uint8_t b = raw[0] & 0x0F; b; b >>= 1) n += b & 1;
    return n;  // 0..4
  }
  bool grey_full() const { return raw[2] & 0x01; }
  uint8_t b1_raw() const { return raw[7]; }
  uint8_t b2_raw() const { return raw[8]; }
  // V = 0.08 * raw + 0.2, returned in tenths of a volt, rounded.
  static uint16_t decivolts(uint8_t r) { return (uint16_t)((r * 8u + 20u + 5u) / 10u); }
  uint8_t outputs() const { return raw[10]; }  // 01 int, 02 ext, 04 pump, 08 AUX, 80 floor lamp
  bool mains() const { return raw[11] & 0x01; }
  uint8_t byte4() const { return raw[4]; }     // unknown (temperature?)
};

struct Counters {
  uint32_t requests = 0, replies = 0, dropped = 0, orphan_replies = 0;
  uint32_t by_kind[REQ_OTHER + 1] = {0};
};

// Stream parser. Feed every received byte with push(); call gap() when the
// line has been idle for > ~1.5 ms (it discards a partial frame, e.g. the
// truncated "FF 00 00 00" sent at screen off). It also resynchronises on its
// own using the checksums, so it works even if gaps are never reported.
//
// Callbacks are plain function pointers to stay allocation-free.
class Parser {
 public:
  typedef void (*OnRequest)(const uint8_t* req, ReqKind kind, void* ctx);
  typedef void (*OnReply)(const State& st, const uint8_t* last_req, void* ctx);
  // Optional: called with the bytes about to be discarded (resync drop or gap).
  typedef void (*OnDrop)(const uint8_t* bytes, uint8_t n, void* ctx);

  Parser(OnRequest onReq, OnReply onRep, void* ctx, OnDrop onDrop = nullptr)
      : onReq_(onReq), onRep_(onRep), onDrop_(onDrop), ctx_(ctx) {}

  void push(uint8_t b) {
    if (n_ == sizeof(buf_)) drop(1);
    buf_[n_++] = b;
    scan();
  }

  void gap() {
    if (n_) { if (onDrop_) onDrop_(buf_, n_, ctx_); c.dropped += n_; n_ = 0; }
  }

  Counters c;

 private:
  void drop(uint8_t k) {
    if (onDrop_) onDrop_(buf_, k, ctx_);
    memmove(buf_, buf_ + k, n_ - k);
    n_ -= k;
    c.dropped += k;
  }
  void consume(uint8_t k) {
    memmove(buf_, buf_ + k, n_ - k);
    n_ -= k;
  }

  void scan() {
    for (;;) {
      if (n_ == 0) return;
      if (buf_[0] == 0xFF) {
        // Request candidate. A reply never starts with FF (byte 0 is the
        // fresh-water nibble), so FF at the head can only be a request.
        if (n_ < REQ_LEN) return;
        if (sum8(buf_, 4) == buf_[4]) {
          memcpy(lastReq_, buf_, REQ_LEN);
          haveReq_ = true;
          ReqKind k = classify(buf_);
          c.requests++;
          c.by_kind[k]++;
          if (onReq_) onReq_(buf_, k, ctx_);
          consume(REQ_LEN);
          continue;
        }
        drop(1);
        continue;
      }
      // Reply candidate.
      if (n_ < REP_LEN) {
        // A reply always follows a request; without one, this is noise.
        if (!haveReq_) { drop(1); continue; }
        return;
      }
      if (sum8(buf_, REP_LEN - 1) == buf_[REP_LEN - 1]) {
        State st;
        memcpy(st.raw, buf_, REP_LEN);
        c.replies++;
        if (!haveReq_) c.orphan_replies++;
        if (onRep_) onRep_(st, haveReq_ ? lastReq_ : nullptr, ctx_);
        haveReq_ = false;
        consume(REP_LEN);
        continue;
      }
      drop(1);
    }
  }

  uint8_t buf_[32];
  uint8_t n_ = 0;
  uint8_t lastReq_[REQ_LEN];
  bool haveReq_ = false;
  OnRequest onReq_;
  OnReply onRep_;
  OnDrop onDrop_;
  void* ctx_;
};

// BLE manufacturer-data payload (fits a legacy 31-byte advertisement).
//   [0..1] company id 0xFFFF (test / not assigned, little endian)
//   [2]    payload version (1)
//   [3]    status: bit0 bus active, bit1 screen-off command seen,
//                  bit2 screen in boot mode, bit3 data valid
//   [4]    change counter (increments when the reply content changes)
//   [5..18] reply bytes 0..13 (checksum dropped)
static const uint8_t ADV_LEN = 19;
enum : uint8_t { ST_BUS = 1, ST_OFF_CMD = 2, ST_BOOT = 4, ST_VALID = 8 };

inline void build_adv(uint8_t* out, const State* st, uint8_t status, uint8_t counter) {
  out[0] = 0xFF; out[1] = 0xFF; out[2] = 1; out[3] = status; out[4] = counter;
  if (st) memcpy(out + 5, st->raw, REP_LEN - 1);
  else memset(out + 5, 0, REP_LEN - 1);
}

}  // namespace ne356
