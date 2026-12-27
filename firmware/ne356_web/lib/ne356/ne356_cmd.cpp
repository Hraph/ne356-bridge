#include "ne356_cmd.h"

#include <string.h>

namespace ne356 {

// The ONLY masks that can be put on the bus. 0x40 (unknown) and 0x80 (floor
// lamp, driven by its own button and the door contacts) are deliberately absent.
static const uint8_t MASKS[CMD_OUTPUT_COUNT] = {0x01, 0x02, 0x04, 0x08};
static const char* const NAMES[CMD_OUTPUT_COUNT] = {"interior", "exterior", "pump", "aux"};
// Outputs watched for side effects: the four commanded by the screen. 0x80
// moves on its own (door contacts), other bits are not outputs.
static const uint8_t KNOWN = 0x0F;

uint8_t cmd_mask(uint8_t out) { return out < CMD_OUTPUT_COUNT ? MASKS[out] : 0; }

const char* cmd_output_name(uint8_t out) { return out < CMD_OUTPUT_COUNT ? NAMES[out] : ""; }

int cmd_output_from_name(const char* s) {
  if (!s) return -1;
  for (uint8_t i = 0; i < CMD_OUTPUT_COUNT; i++)
    if (strcmp(s, NAMES[i]) == 0) return i;
  return -1;
}

bool cmd_button_frame(uint8_t out, uint8_t f[REQ_LEN]) {
  uint8_t m = cmd_mask(out);
  if (!m) return false;
  f[0] = 0xFF;
  f[1] = m;
  f[2] = 0x00;
  f[3] = 0xC0;
  f[4] = sum8(f, 4);
  return true;
}

void cmd_release_frame(uint8_t f[REQ_LEN]) {
  f[0] = 0xFF;
  f[1] = 0x00;
  f[2] = 0x00;
  f[3] = 0x00;
  f[4] = 0xFF;
}

const char* cmd_result_name(uint8_t r) {
  switch (r) {
    case CR_PENDING: return "pending";
    case CR_OK: return "ok";
    case CR_NO_WINDOW: return "no_window";
    case CR_NO_REPLY: return "no_reply";
    case CR_NOT_APPLIED: return "not_applied";
    case CR_SIDE_EFFECT: return "side_effect";
    default: return "none";
  }
}

CmdSubmit CmdEngine::submit(uint8_t out, bool on, const BusView& v, uint64_t now) {
  if (!cmd_mask(out)) return SUB_BAD_OUTPUT;
  if (busy()) return SUB_BUSY;
  if (started_ && now - lastStartUs_ < MIN_SPACING_US) return SUB_TOO_SOON;
  const bool asleep = !v.active || !v.valid;
  if (asleep && !v.can_wake) return SUB_BUS_INACTIVE;
  // Asleep, the last known outputs are stale (the box restores its own state
  // when it wakes up): the check is done again once the bus is active.
  if (!asleep && ((v.outputs & cmd_mask(out)) != 0) == on) return SUB_NO_CHANGE;
  out_ = out;
  on_ = on;
  id_++;
  result_ = CR_PENDING;
  st_ = S_QUEUED;
  queuedUs_ = now;
  waking_ = asleep;
  queueLimitUs_ = asleep ? WAKE_QUEUE_US : QUEUE_US;
  gotReply_ = anyReply_ = foreign_ = false;
  lastOut_ = before_ = v.outputs;
  return SUB_QUEUED;
}

void CmdEngine::finish(uint8_t r) {
  result_ = r;
  st_ = S_IDLE;
  pendingSend_ = S_IDLE;
}

CmdAction CmdEngine::poll(const BusView& v, uint64_t now, uint8_t frame[REQ_LEN]) {
  switch (st_) {
    case S_IDLE:
      return ACT_NONE;

    case S_QUEUED:
      if (now - queuedUs_ > queueLimitUs_) {
        finish(CR_NO_WINDOW);
        return ACT_NONE;
      }
      if (!v.active) return ACT_NONE;  // waiting for the box (screen, or emulation still waking)
      if (v.valid && reached(v.outputs)) {  // done meanwhile (screen button): nothing to send
        lastOut_ = v.outputs;
        finish(CR_OK);
        return ACT_NONE;
      }
      // Safe window: screen polling, last frame was a complete reply, line
      // quiet for MIN_IDLE_US, and well before the next poll.
      if (v.active && v.valid && v.last_was_reply && now - v.last_byte_us >= MIN_IDLE_US &&
          now - v.last_reply_us <= MAX_AFTER_REPLY_US) {
        cmd_button_frame(out_, frame);
        lastOut_ = before_ = v.outputs;  // side effects are judged against the state at the press
        pendingSend_ = S_WAIT_REP1;
        return ACT_SEND;
      }
      return ACT_NONE;

    case S_WAIT_REP1:
      if (gotReply_ || now - phaseUs_ > REPLY_TIMEOUT_US) {
        st_ = S_WAIT_REL;
        gotReply_ = false;
      }
      return ACT_NONE;

    case S_WAIT_REL:
      // The screen always releases; so do we, unless it started talking.
      if (foreign_ || now - pressUs_ > 100000) {
        st_ = S_CONFIRM;
        return ACT_NONE;
      }
      if (now - pressUs_ >= RELEASE_AFTER_US && now - v.last_byte_us >= RELEASE_IDLE_US) {
        cmd_release_frame(frame);
        pendingSend_ = S_WAIT_REP2;
        return ACT_SEND;
      }
      return ACT_NONE;

    case S_WAIT_REP2:
      if (now - phaseUs_ > REPLY_TIMEOUT_US) st_ = S_CONFIRM;
      return ACT_NONE;

    case S_CONFIRM:
      if (now - pressUs_ > CONFIRM_US) finish(anyReply_ ? CR_NOT_APPLIED : CR_NO_REPLY);
      return ACT_NONE;
  }
  return ACT_NONE;
}

void CmdEngine::sent(uint64_t now) {
  if (pendingSend_ == S_IDLE) return;
  st_ = pendingSend_;
  pendingSend_ = S_IDLE;
  phaseUs_ = now;
  gotReply_ = false;
  sentFrames_++;
  if (st_ == S_WAIT_REP1) {
    pressUs_ = now;
    lastStartUs_ = now;
    started_ = true;
  }
}

void CmdEngine::onReply(uint8_t outputs, uint64_t) {
  lastOut_ = outputs;
  if (st_ != S_WAIT_REP1 && st_ != S_WAIT_REL && st_ != S_WAIT_REP2 && st_ != S_CONFIRM) return;
  gotReply_ = true;
  anyReply_ = true;
  if (st_ == S_WAIT_REP2 || st_ == S_CONFIRM) {
    if ((outputs ^ before_) & KNOWN & ~cmd_mask(out_)) finish(CR_SIDE_EFFECT);
    else if (reached(outputs)) finish(CR_OK);
    else st_ = S_CONFIRM;
  }
}

void CmdEngine::onForeignRequest(uint64_t) {
  if (st_ == S_WAIT_REP1 || st_ == S_WAIT_REL || st_ == S_WAIT_REP2) foreign_ = true;
}

}  // namespace ne356
