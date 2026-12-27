// Minimal streaming JSON writer. Pure C++, no Arduino dependency.
// Output goes through a "sink" callback in small pieces, so large responses
// (history, frames) can be sent chunk by chunk without a big buffer.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace ne356 {

typedef void (*Sink)(const char* s, size_t n, void* ctx);

class JsonOut {
 public:
  JsonOut(Sink sink, void* ctx) : sink_(sink), ctx_(ctx) {}
  ~JsonOut() { flush(); }

  void flush() {
    if (n_) {
      sink_(buf_, n_, ctx_);
      n_ = 0;
    }
  }

  // Raw text, written as is (no comma handling).
  void raw(const char* s, size_t n) {
    while (n) {
      size_t k = sizeof(buf_) - n_;
      if (k > n) k = n;
      memcpy(buf_ + n_, s, k);
      n_ += k;
      s += k;
      n -= k;
      if (n_ == sizeof(buf_)) flush();
    }
  }
  void raw(const char* s) { raw(s, strlen(s)); }
  void ch(char c) {
    buf_[n_++] = c;
    if (n_ == sizeof(buf_)) flush();
  }

  // ---- structure (commas handled automatically) ----
  void beginObj() { pre(); ch('{'); comma_ = false; }
  void endObj() { ch('}'); comma_ = true; }
  void beginArr() { pre(); ch('['); comma_ = false; }
  void endArr() { ch(']'); comma_ = true; }
  void key(const char* k) {
    pre();
    quoted(k, strlen(k));
    ch(':');
    comma_ = false;
  }

  // ---- values ----
  void str(const char* s) { str(s, strlen(s)); }
  void str(const char* s, size_t n) { pre(); quoted(s, n); comma_ = true; }
  void u64(uint64_t v) { pre(); digits(v); comma_ = true; }
  void i64(int64_t v) {
    pre();
    if (v < 0) {
      ch('-');
      digits((uint64_t)(-(v + 1)) + 1);
    } else {
      digits((uint64_t)v);
    }
    comma_ = true;
  }
  void boolean(bool b) { pre(); raw(b ? "true" : "false"); comma_ = true; }
  void null() { pre(); raw("null"); comma_ = true; }
  // Pre-rendered value (e.g. a number formatted elsewhere).
  void rawValue(const char* s) { pre(); raw(s); comma_ = true; }

  // ---- "key":value shortcuts ----
  void kv(const char* k, const char* v) { key(k); str(v); }
  void kvU(const char* k, uint64_t v) { key(k); u64(v); }
  void kvI(const char* k, int64_t v) { key(k); i64(v); }
  void kvB(const char* k, bool v) { key(k); boolean(v); }

 private:
  void pre() {
    if (comma_) ch(',');
  }
  void digits(uint64_t v) {
    char t[21];
    int i = 20;
    do {
      t[--i] = (char)('0' + (v % 10));
      v /= 10;
    } while (v);
    raw(t + i, 20 - i);
  }
  // Escaped, quoted string. Bytes >= 0x80 pass through (UTF-8).
  void quoted(const char* s, size_t n) {
    static const char hexd[] = "0123456789abcdef";
    ch('"');
    for (size_t i = 0; i < n; i++) {
      unsigned char c = (unsigned char)s[i];
      switch (c) {
        case '"': raw("\\\"", 2); break;
        case '\\': raw("\\\\", 2); break;
        case '\n': raw("\\n", 2); break;
        case '\r': raw("\\r", 2); break;
        case '\t': raw("\\t", 2); break;
        case '\b': raw("\\b", 2); break;
        case '\f': raw("\\f", 2); break;
        default:
          if (c < 0x20 || c == 0x7F) {
            char e[6] = {'\\', 'u', '0', '0', hexd[c >> 4], hexd[c & 15]};
            raw(e, 6);
          } else {
            ch((char)c);
          }
      }
    }
    ch('"');
  }

  Sink sink_;
  void* ctx_;
  char buf_[256];
  size_t n_ = 0;
  bool comma_ = false;
};

// Hex dump "FF 00 00 C0 BF" into out (size >= 3 * n, or 1 if n == 0).
inline void hex_bytes(const uint8_t* p, uint8_t n, char* out) {
  static const char hexd[] = "0123456789ABCDEF";
  char* o = out;
  for (uint8_t i = 0; i < n; i++) {
    if (i) *o++ = ' ';
    *o++ = hexd[p[i] >> 4];
    *o++ = hexd[p[i] & 15];
  }
  *o = 0;
}

// Sink appending to a fixed buffer (always NUL-terminated, truncates).
struct BufSink {
  char* buf;
  size_t cap;
  size_t len = 0;
  bool overflow = false;
  BufSink(char* b, size_t c) : buf(b), cap(c) {
    if (cap) buf[0] = 0;
  }
  static void write(const char* s, size_t n, void* ctx) {
    BufSink* b = (BufSink*)ctx;
    size_t room = b->cap ? b->cap - 1 - b->len : 0;
    if (n > room) {
      n = room;
      b->overflow = true;
    }
    memcpy(b->buf + b->len, s, n);
    b->len += n;
    b->buf[b->len] = 0;
  }
};

}  // namespace ne356
