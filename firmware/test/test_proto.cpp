// Host test of ne356_proto.h on the logic-analyser captures.
// Input: the output of outils/decode.py on stdin ("time [len] hex hex ...").
//   python3 -I outils/decode.py captures/x.csv | firmware/test/test_proto [--nogap]
// --nogap feeds all bytes as one stream, to exercise checksum resync.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "../ne356_ble/ne356_proto.h"

using namespace ne356;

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

struct Ctx { double t = 0; bool have = false; State last; };

static void onReq(const uint8_t* r, ReqKind k, void* p) {
  Ctx* c = (Ctx*)p;
  if (k != REQ_POLL && k != REQ_PRESENCE)
    printf("%9.4f  REQ %-10s %02X %02X %02X %02X %02X\n", c->t, kindName(k), r[0], r[1], r[2], r[3], r[4]);
}

static void onRep(const State& s, const uint8_t*, void* p) {
  Ctx* c = (Ctx*)p;
  if (c->have && memcmp(c->last.raw, s.raw, REP_LEN - 1) == 0) return;
  uint16_t v1 = State::decivolts(s.b1_raw()), v2 = State::decivolts(s.b2_raw());
  printf("%9.4f  REP water %u/4  grey %s  B1 %u.%u V  B2 %u.%u V  outputs %02X  230V %s  byte4 %u\n",
         c->t, s.water_quarters(), s.grey_full() ? "PLEIN" : "ok", v1 / 10, v1 % 10, v2 / 10, v2 % 10,
         s.outputs(), s.mains() ? "oui" : "non", s.byte4());
  c->last = s;
  c->have = true;
}

int main(int argc, char** argv) {
  bool nogap = argc > 1 && strcmp(argv[1], "--nogap") == 0;
  Ctx ctx;
  Parser p(onReq, onRep, &ctx);
  char line[4096];
  size_t bytes = 0;
  while (fgets(line, sizeof line, stdin)) {
    if (line[0] == '#') continue;
    char* s = line;
    ctx.t = strtod(s, &s);
    char* br = strchr(s, ']');
    if (!br) continue;
    s = br + 1;
    if (!nogap) p.gap();
    for (;;) {
      while (*s == ' ') s++;
      if (!*s || *s == '\n') break;
      char* e;
      long v = strtol(s, &e, 16);
      if (e == s) break;
      s = e;
      if (*s == '!') s++;  // framing error marker from decode.py
      p.push((uint8_t)v);
      bytes++;
    }
  }
  p.gap();
  printf("--- %zu bytes, %u requests, %u replies, %u bytes dropped, %u orphan replies\n", bytes,
         p.c.requests, p.c.replies, p.c.dropped, p.c.orphan_replies);
  printf("    poll %u boot %u presence %u release %u screen_off %u button %u other %u\n",
         p.c.by_kind[REQ_POLL], p.c.by_kind[REQ_BOOT], p.c.by_kind[REQ_PRESENCE], p.c.by_kind[REQ_RELEASE],
         p.c.by_kind[REQ_SCREEN_OFF], p.c.by_kind[REQ_BUTTON], p.c.by_kind[REQ_OTHER]);
  return 0;
}
