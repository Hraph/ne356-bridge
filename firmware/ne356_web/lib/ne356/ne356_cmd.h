// Output commands (bus WRITE). Pure C++, no Arduino: runs in the host tests.
//
// Safety model (SPEC section 11):
// - Only two kinds of frame can ever be built: a button press for ONE output
//   (FF 01|02|04|08 00 C0 CK, as captured from the screen) and the release
//   FF 00 00 00 FF. There is no API taking raw bytes; 0x40, 0x80 and multi-bit
//   masks are unreachable, and so is FF 80 00 00 7F ("all off" on related
//   boxes): a press always has byte 3 = C0. The floor lamp (0x80) is not
//   driven: tried on the van, its own button on the box keeps priority.
// - Any change of another known output (01..08) after the press ends the
//   command with CR_SIDE_EFFECT.
// - The API sets a state ({output, on}); the bus command toggles. Nothing is
//   sent when the output is already in the wanted state, and there is never an
//   automatic retry (a retry after a lost confirmation would toggle it back).
// - Frames are only sent while somebody polls the box (bus "active": the real
//   screen, or this device emulating it, SPEC section 13), in the quiet gap
//   right after a reply, exactly like the screen does for a button:
//   press, reply (old state) ~3 ms later, release ~11 ms after the press,
//   reply (new state). Measured in captures/{lum,lum_ext,water,aux}_on_off.csv.
// - One command at a time, at most one start per second, and a queued command
//   expires if no safe window comes.
#pragma once
#include <stdint.h>

#include "ne356_proto.h"

namespace ne356 {

enum CmdOutput : uint8_t { CMD_INTERIOR, CMD_EXTERIOR, CMD_PUMP, CMD_AUX, CMD_OUTPUT_COUNT };

uint8_t cmd_mask(uint8_t out);              // 0x01/0x02/0x04/0x08; 0 if out is invalid
const char* cmd_output_name(uint8_t out);   // "interior", "exterior", "pump", "aux"; "" if invalid
int cmd_output_from_name(const char* s);    // -1 if unknown
bool cmd_button_frame(uint8_t out, uint8_t frame[REQ_LEN]);  // false (frame untouched) if invalid
void cmd_release_frame(uint8_t frame[REQ_LEN]);

enum CmdResult : uint8_t {
  CR_NONE,         // nothing run yet
  CR_PENDING,      // queued or running
  CR_OK,           // the reply shows the wanted state
  CR_NO_WINDOW,    // never sent: no safe gap on the bus before expiry
  CR_NO_REPLY,     // sent, but the box never answered (wiring: DI / DE?)
  CR_NOT_APPLIED,  // the box answered but the output did not change
  CR_SIDE_EFFECT,  // another output (01..08) changed after the press
};
const char* cmd_result_name(uint8_t r);

enum CmdSubmit : uint8_t {
  SUB_QUEUED,
  SUB_NO_CHANGE,     // already in the wanted state: nothing sent
  SUB_BUSY,          // another command is running
  SUB_TOO_SOON,      // less than MIN_SPACING_US since the previous one
  SUB_BAD_OUTPUT,
  SUB_BUS_INACTIVE,  // screen off / not polling, and no screen emulation to wake the box
};

// What the bus task knows about the line, passed in on every call.
struct BusView {
  bool active;             // the box is polled and commands may go (screen polling, or emulation ready)
  bool can_wake;           // submit() only: not active, but the screen emulation is waking the box
  bool valid;              // a reply has been decoded
  uint8_t outputs;         // byte 10 of the last reply
  uint64_t last_byte_us;   // time of the last byte seen or sent
  uint64_t last_reply_us;  // time the last valid reply was decoded
  bool last_was_reply;     // the last complete frame on the line was a reply
};

enum CmdAction : uint8_t { ACT_NONE, ACT_SEND };

class CmdEngine {
 public:
  static const uint64_t MIN_IDLE_US = 15000;         // line quiet this long before a press
  static const uint64_t MAX_AFTER_REPLY_US = 250000;  // ...and within this of the last reply (polls: ~425 ms)
  static const uint64_t REPLY_TIMEOUT_US = 30000;
  static const uint64_t RELEASE_AFTER_US = 11000;     // release this long after the press (screen: 10-12 ms)
  static const uint64_t RELEASE_IDLE_US = 2000;       // ...and with the line quiet this long
  static const uint64_t CONFIRM_US = 1200000;         // wait for the new state (covers 2 polls)
  static const uint64_t QUEUE_US = 2000000;           // a queued command expires after this
  static const uint64_t WAKE_QUEUE_US = 9000000;      // ...or this when the box must be woken first
  static const uint64_t MIN_SPACING_US = 1000000;

  CmdSubmit submit(uint8_t out, bool on, const BusView& v, uint64_t now_us);
  // Called often by the bus task. On ACT_SEND, frame holds the 5 bytes to send
  // now; call sent() once they are out.
  CmdAction poll(const BusView& v, uint64_t now_us, uint8_t frame[REQ_LEN]);
  void sent(uint64_t now_us);
  void onReply(uint8_t outputs, uint64_t now_us);
  void onForeignRequest(uint64_t now_us);  // a request we did not send (the screen)

  bool busy() const { return st_ != S_IDLE; }
  // Between the press and its last reply: the screen emulation must not poll.
  bool locked() const {
    return pendingSend_ != S_IDLE || st_ == S_WAIT_REP1 || st_ == S_WAIT_REL || st_ == S_WAIT_REP2;
  }
  uint32_t id() const { return id_; }
  uint8_t result() const { return result_; }
  uint8_t output() const { return out_; }
  bool wanted() const { return on_; }
  uint8_t lastOutputs() const { return lastOut_; }
  uint8_t outputsBefore() const { return before_; }  // outputs when the press was sent (queued if never sent)
  bool waking() const { return waking_; }            // queued while the box was asleep
  uint32_t sentFrames() const { return sentFrames_; }

 private:
  enum State : uint8_t { S_IDLE, S_QUEUED, S_WAIT_REP1, S_WAIT_REL, S_WAIT_REP2, S_CONFIRM };
  void finish(uint8_t r);
  bool reached(uint8_t outputs) const { return ((outputs & cmd_mask(out_)) != 0) == on_; }

  State st_ = S_IDLE;
  uint8_t out_ = 0;
  bool on_ = false;
  uint32_t id_ = 0;
  uint8_t result_ = CR_NONE;
  uint64_t queuedUs_ = 0, pressUs_ = 0, phaseUs_ = 0, lastStartUs_ = 0;
  bool started_ = false;
  bool gotReply_ = false;      // a reply arrived in the current phase
  bool anyReply_ = false;      // any reply since the press
  bool foreign_ = false;       // the screen spoke since the press
  uint8_t lastOut_ = 0;
  uint8_t before_ = 0;
  bool waking_ = false;
  uint64_t queueLimitUs_ = QUEUE_US;
  uint32_t sentFrames_ = 0;
  State pendingSend_ = S_IDLE;  // state to enter when sent() is called
};

}  // namespace ne356
