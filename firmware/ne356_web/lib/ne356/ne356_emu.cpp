#include "ne356_emu.h"

namespace ne356 {

static uint64_t since(uint64_t now, uint64_t t) { return now > t ? now - t : 0; }

const char* emu_state_name(uint8_t s) {
  switch (s) {
    case EMU_LISTEN: return "listen";
    case EMU_WAKING: return "waking";
    case EMU_ON: return "on";
    case EMU_STOPPING: return "stopping";
    default: return "off";
  }
}

const char* emu_reason_name(uint8_t r) {
  switch (r) {
    case ER_IDLE: return "idle";
    case ER_USER: return "user";
    case ER_SCREEN: return "screen";
    case ER_NOISE: return "noise";
    case ER_NO_REPLY: return "no_reply";
    case ER_BUSY_LINE: return "busy_line";
    case ER_LINE_LOW: return "line_low";
    case ER_REBOOT: return "reboot";
    case ER_DISABLED: return "disabled";
    case ER_HANDOVER: return "handover";
    default: return "none";
  }
}

bool emu_frame(uint8_t kind, uint8_t f[REQ_LEN]) {
  uint8_t b1, b2, b3;
  switch (kind) {
    case REQ_POLL: b1 = 0x00; b2 = 0x00; b3 = 0xC0; break;
    case REQ_PRESENCE: b1 = 0x40; b2 = 0x00; b3 = 0x00; break;
    case REQ_SCREEN_OFF: b1 = 0x00; b2 = 0x40; b3 = 0x00; break;
    default: return false;
  }
  f[0] = 0xFF;
  f[1] = b1;
  f[2] = b2;
  f[3] = b3;
  f[4] = sum8(f, 4);
  return true;
}

void ScreenEmu::setAllowed(bool on) { allowed_ = on; }

void ScreenEmu::setState(EmuState s) {
  if (s == st_) return;
  st_ = s;
  changes_++;
}

void ScreenEmu::stop(uint8_t reason) {
  reason_ = reason;
  awaiting_ = false;
  pausing_ = false;
  handover_ = false;
  pending_ = 0xFF;
  if (st_ != EMU_OFF) stoppedUs_ = lastTxUs_ > stoppedUs_ ? lastTxUs_ : stoppedUs_;
  setState(EMU_OFF);
}

bool ScreenEmu::wake(uint64_t now) {
  if (!allowed_ || st_ == EMU_STOPPING) return false;
  keepUs_ = now;
  if (st_ == EMU_OFF) {
    listenUs_ = now;
    reason_ = ER_NONE;
    awaiting_ = gotReply_ = pausing_ = false;
    pending_ = 0xFF;
    pollsNoReply_ = missed_ = noise_ = sinceP_ = 0;
    setState(EMU_LISTEN);
  }
  return true;
}

void ScreenEmu::keep(uint64_t now) {
  if (st_ != EMU_OFF && st_ != EMU_STOPPING) keepUs_ = now;
}

void ScreenEmu::sleep(uint64_t now, uint8_t reason) {
  if (st_ == EMU_OFF || st_ == EMU_STOPPING) return;
  if (st_ == EMU_LISTEN) {  // nothing sent yet: nothing to switch off
    stop(reason);
    return;
  }
  reason_ = reason;
  stopUs_ = now;
  pausing_ = false;
  setState(EMU_STOPPING);
}

uint64_t ScreenEmu::sleepLeftUs(uint64_t now) const {
  if (!sleepUs_ || (st_ != EMU_ON && st_ != EMU_WAKING)) return 0;
  uint64_t e = since(now, keepUs_);
  return e >= sleepUs_ ? 0 : sleepUs_ - e;
}

EmuAction ScreenEmu::poll(const EmuView& v, uint64_t now, uint8_t f[REQ_LEN]) {
  if (st_ == EMU_OFF) return EMU_NONE;
  if (!allowed_) {
    stop(ER_DISABLED);
    return EMU_NONE;
  }
  // The isolated screen was switched on: stop polling at once, no frame
  // (not even screen-off: the screen takes over the awake box). Only waits
  // for a command between its press and its last reply.
  if (handover_) {
    if (!v.cmd_locked) stop(ER_HANDOVER);
    return EMU_NONE;
  }
  const bool quiet = !v.rx_pending && since(now, v.last_byte_us) >= FRAME_IDLE_US;

  if (st_ == EMU_LISTEN) {
    if (since(now, listenUs_) > LBT_MAX_US) {
      stop(ER_BUSY_LINE);
      return EMU_NONE;
    }
    // Listen before talk: we listened for LBT_US ourselves, and heard nothing.
    if (v.rx_pending || since(now, listenUs_) < LBT_US || since(now, v.last_byte_us) < LBT_US) return EMU_NONE;
    if (!v.line_high) {
      stop(ER_LINE_LOW);
      return EMU_NONE;
    }
    emu_frame(REQ_POLL, f);
    pending_ = REQ_POLL;
    return EMU_SEND;
  }

  // Master: reply window of the last frame.
  if (awaiting_ && since(now, lastTxUs_) > REPLY_WINDOW_US) {
    awaiting_ = false;
    if (!gotReply_) {
      if (pollsNoReply_ >= WAKE_MAX_POLLS) {
        stop(ER_NO_REPLY);
        return EMU_NONE;
      }
    } else if (++missed_ >= MAX_MISSED) {
      stop(ER_NO_REPLY);
      return EMU_NONE;
    }
  }

  if (st_ == EMU_STOPPING) {
    if (since(now, stopUs_) > STOP_MAX_US) {  // never got a quiet slot: the box watchdog will do it
      stop(reason_);
      return EMU_NONE;
    }
    if (awaiting_ || v.cmd_locked || !quiet) return EMU_NONE;
    emu_frame(REQ_SCREEN_OFF, f);
    pending_ = REQ_SCREEN_OFF;
    return EMU_SEND;
  }

  if (st_ == EMU_WAKING && gotReply_ && since(now, firstReplyUs_) >= SETTLE_US) setState(EMU_ON);
  if (st_ == EMU_ON && sleepUs_ && since(now, keepUs_) >= sleepUs_) {
    sleep(now, ER_IDLE);  // the next call sends the screen-off frame
    return EMU_NONE;
  }
  if (pausing_) {
    if (now < pauseUntilUs_) return EMU_NONE;
    pausing_ = false;
  }
  if (awaiting_ || v.cmd_locked || !quiet) return EMU_NONE;
  uint64_t every = (!gotReply_ && pollsNoReply_ == 1) ? WAKE_RETRY_US : POLL_US;
  if (since(now, lastPollUs_) < every) return EMU_NONE;
  uint8_t kind = (st_ == EMU_ON && sinceP_ + 1 >= PRESENCE_EVERY) ? REQ_PRESENCE : REQ_POLL;
  emu_frame(kind, f);
  pending_ = kind;
  return EMU_SEND;
}

void ScreenEmu::sent(uint64_t now) {
  if (pending_ == 0xFF) return;
  uint8_t k = pending_;
  pending_ = 0xFF;
  sentFrames_++;
  lastTxUs_ = now;
  awaiting_ = true;
  if (k == REQ_SCREEN_OFF) {
    stop(reason_);  // keeps the reason given to sleep()
    return;
  }
  lastPollUs_ = now;
  if (k == REQ_PRESENCE) sinceP_ = 0;
  else sinceP_++;
  if (!gotReply_) pollsNoReply_++;
  if (st_ == EMU_LISTEN) setState(EMU_WAKING);
}

void ScreenEmu::onReply(uint64_t now) {
  if (!master()) return;
  awaiting_ = false;
  missed_ = 0;
  if (!gotReply_) {
    gotReply_ = true;
    firstReplyUs_ = now;
  }
}

void ScreenEmu::onForeignRequest(uint64_t now) {
  // While the relay opens, a frame of the screen may still get through.
  if (isolate_ && st_ == EMU_LISTEN && since(now, listenUs_) < ISO_SETTLE_US) return;
  if (st_ != EMU_OFF) stop(ER_SCREEN);
}

bool ScreenEmu::relayOpen(uint64_t now) const {
  if (!isolate_) return false;
  if (st_ != EMU_OFF) return true;
  if (reason_ == ER_HANDOVER || !stoppedUs_) return false;
  return since(now, stoppedUs_) < RELAY_HOLD_US;
}

void ScreenEmu::onScreenSide(uint8_t kind, uint64_t) {
  if (!isolate_ || st_ == EMU_OFF) return;
  if (kind == REQ_POLL || kind == REQ_BUTTON) handover_ = true;  // switched on by the user
}

void ScreenEmu::onBadFrame(uint64_t now) {
  if (!master()) return;  // listening: the bytes already reset the quiet window
  if (noise_ && since(now, noiseUs_) > NOISE_WINDOW_US) noise_ = 0;
  if (!noise_) noiseUs_ = now;
  if (++noise_ >= MAX_NOISE) {
    stop(ER_NOISE);
    return;
  }
  awaiting_ = false;
  pausing_ = true;
  pauseUntilUs_ = now + NOISE_PAUSE_US;
}

}  // namespace ne356
