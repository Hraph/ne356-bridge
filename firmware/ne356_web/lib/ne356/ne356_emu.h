// Screen emulation: this device becomes the bus MASTER while the real screen
// is off (SPEC section 13). Pure C++, no Arduino: runs in the host tests.
//
// Safety model:
// - Off unless setAllowed(true) (option write_emu, which needs write_on).
// - Never automatic: only wake() starts it (a command or "Wake" while the
//   screen is off). The real screen's off button keeps its meaning.
// - Listen before talk: the line must be quiet for LBT_US (longer than any gap
//   of a powered screen, the 730 ms of its start included), with RX idle high,
//   before the first frame. Every later frame waits for FRAME_IDLE_US of quiet.
// - Only three fixed frames, copied from the real screen: poll FF 00 00 C0 BF,
//   presence FF 40 00 00 3F (one poll in PRESENCE_EVERY, as the screen does)
//   and screen off FF 00 40 00 3F. Never the cold-start poll FF 00 00 80 7F.
// - Yield at once, without sending anything more, when another master shows
//   up (any request we did not send: the real screen was switched on).
// - Bad frames (collision?): one pause of NOISE_PAUSE_US, then stop after
//   MAX_NOISE of them within NOISE_WINDOW_US.
// - The box must answer: the first poll of a wake may stay unanswered (as for
//   the real screen), then MAX_MISSED polls in a row without reply stop it.
// - Veille: after sleep_us without user action, the screen-off frame is sent
//   (box in standby, outputs off and remembered, as with the screen's button).
// - Commands use the gap after our replies; no poll is sent while a command is
//   between its press and its last reply (EmuView::cmd_locked).
// - Isolation (option emu_isolate, SPEC section 13): a relay, closed at rest,
//   disconnects the real screen's A and B while the emulation runs
//   (relayOpen()), because a switched-off screen that hears the bus switches
//   the box off. A second receiver watches the screen side: its first poll
//   FF 00 00 C0 BF (or a button), i.e. the user switched it on, ends the
//   emulation at once without any frame (ER_HANDOVER) and the relay closes:
//   the screen gets the bus back. Its off loop (off, release, FF 00 00 80 7F)
//   is ignored.
#pragma once
#include <stdint.h>

#include "ne356_proto.h"

namespace ne356 {

enum EmuState : uint8_t {
  EMU_OFF,       // not master (real screen, or nobody)
  EMU_LISTEN,    // waiting for a quiet line before the first frame
  EMU_WAKING,    // polling, waiting for the box to answer and restore its outputs
  EMU_ON,        // master, commands allowed
  EMU_STOPPING,  // about to send the screen-off frame
};
enum EmuReason : uint8_t {
  ER_NONE,
  ER_IDLE,        // sleep delay elapsed
  ER_USER,        // "Sleep" button
  ER_SCREEN,      // the real screen spoke: back to secondary
  ER_NOISE,       // repeated bad frames
  ER_NO_REPLY,    // the box does not answer
  ER_BUSY_LINE,   // the line never became quiet
  ER_LINE_LOW,    // RX idle low (A/B swapped?)
  ER_REBOOT,      // device restart
  ER_DISABLED,    // option switched off
  ER_HANDOVER,    // isolated real screen switched on: it takes the bus back
};
const char* emu_state_name(uint8_t s);
const char* emu_reason_name(uint8_t r);

// The only frames the emulation can build: REQ_POLL, REQ_PRESENCE or
// REQ_SCREEN_OFF. Anything else returns false and leaves f untouched.
bool emu_frame(uint8_t kind, uint8_t f[REQ_LEN]);

struct EmuView {
  uint64_t last_byte_us;  // last byte received or sent
  bool rx_pending;        // bytes waiting in the UART
  bool line_high;         // RX idle level is high (1), not low (A/B swapped)
  bool cmd_locked;        // a command is between its press and its last reply
};

enum EmuAction : uint8_t { EMU_NONE, EMU_SEND };

class ScreenEmu {
 public:
  static const uint64_t LBT_US = 2500000;          // quiet line before taking the master role
  static const uint64_t LBT_MAX_US = 10000000;     // ...given up after this
  static const uint64_t POLL_US = 425000;          // screen cadence
  static const uint8_t PRESENCE_EVERY = 14;        // FF 40 00 00 3F once per 14 polls (~6 s)
  static const uint64_t WAKE_RETRY_US = 730000;    // after the unanswered first poll (off_puis_on.csv)
  static const uint64_t SETTLE_US = 2500000;       // outputs restored ~1.3 s after the first reply
  static const uint64_t FRAME_IDLE_US = 5000;      // quiet line before each frame
  static const uint64_t REPLY_WINDOW_US = 30000;   // the box answers in ~3 ms
  static const uint8_t WAKE_MAX_POLLS = 6;         // polls without any reply before giving up
  static const uint8_t MAX_MISSED = 4;             // consecutive unanswered polls once awake
  static const uint64_t NOISE_PAUSE_US = 600000;
  static const uint8_t MAX_NOISE = 3;
  static const uint64_t NOISE_WINDOW_US = 10000000;
  static const uint64_t STOP_MAX_US = 1000000;     // screen-off frame not sent in time: just stop
  static const uint64_t ISO_SETTLE_US = 50000;     // relay opening: foreign frames ignored meanwhile
  static const uint64_t RELAY_HOLD_US = 200000;    // relay kept open after a stop (box reply to the off frame)

  void setAllowed(bool on);
  bool allowed() const { return allowed_; }
  void setSleepUs(uint64_t us) { sleepUs_ = us; }  // 0 = never
  void setIsolate(bool on) { isolate_ = on; }
  bool isolated() const { return isolate_; }
  // The relay must disconnect the real screen: isolation on and running, and
  // RELAY_HOLD_US after a stop, so that the screen does not hear the box
  // answer our last frame. Handover: closed at once (the screen needs it).
  bool relayOpen(uint64_t now_us) const;
  uint64_t sleepUs() const { return sleepUs_; }

  // User side (web). wake(): starts (or keeps) the emulation; false if not
  // allowed or currently stopping. keep(): restarts the sleep delay.
  bool wake(uint64_t now_us);
  void keep(uint64_t now_us);
  void sleep(uint64_t now_us, uint8_t reason);  // screen-off frame, then off

  // Bus task. On EMU_SEND, frame holds the 5 bytes to send now; call sent().
  EmuAction poll(const EmuView& v, uint64_t now_us, uint8_t frame[REQ_LEN]);
  void sent(uint64_t now_us);
  void onReply(uint64_t now_us);
  void onForeignRequest(uint64_t now_us);  // a request we did not send
  void onBadFrame(uint64_t now_us);        // bytes the parser dropped
  // A request seen by the screen-side receiver (isolation only).
  void onScreenSide(uint8_t kind, uint64_t now_us);

  EmuState state() const { return st_; }
  uint8_t reason() const { return reason_; }
  bool master() const { return st_ == EMU_WAKING || st_ == EMU_ON || st_ == EMU_STOPPING; }
  bool ready() const { return st_ == EMU_ON; }
  uint64_t sleepLeftUs(uint64_t now_us) const;  // 0 if never / not running
  uint32_t changes() const { return changes_; }  // bumped on every state change
  uint32_t sentFrames() const { return sentFrames_; }

 private:
  void setState(EmuState s);
  void stop(uint8_t reason);

  bool allowed_ = false;
  uint64_t sleepUs_ = 0;
  EmuState st_ = EMU_OFF;
  uint8_t reason_ = ER_NONE;
  uint64_t listenUs_ = 0, keepUs_ = 0, lastPollUs_ = 0, lastTxUs_ = 0, firstReplyUs_ = 0;
  uint64_t pauseUntilUs_ = 0, stopUs_ = 0, noiseUs_ = 0;
  bool awaiting_ = false, gotReply_ = false, pausing_ = false;
  bool isolate_ = false, handover_ = false;
  uint64_t stoppedUs_ = 0;
  uint8_t pending_ = 0xFF;  // ReqKind of the frame handed out by poll()
  uint8_t pollsNoReply_ = 0, missed_ = 0, noise_ = 0, sinceP_ = 0;
  uint32_t changes_ = 0, sentFrames_ = 0;
};

}  // namespace ne356
