#!/usr/bin/env python3
"""NE356 web API simulator (SPEC.md section 8). Python stdlib only, runs in Docker:

  docker run --rm -p 8356:8356 -v <repo root>:/w -w /w python:3.12-slim \
      python -I firmware/ne356_web/mock/mock_server.py

- serves web/index.html (read from disk on every request, not gzipped);
- implements every endpoint of SPEC.md section 3 with the same JSON shapes;
- replays the real bus captures (captures/*.csv, decoded with outils/decode.py)
  in real time, looping over the files, through a Python port of the
  ne356::Parser of lib/ne356/ne356_proto.h;
- pre-fills 24 h of synthetic history (the simulated device boots with ~24 h
  of uptime so that history timestamps stay positive);
- POSTs change an in-memory settings store; reboot / factory_reset / OTA
  simulate a restart (the server drops every request for a few seconds, then
  uptime, events, frames and history start again from zero).

Environment (optional):
  NE356_MOCK_PORT=8356   listening port
  NE356_MOCK_AP=1        treat every request as coming through the AP
                         (unknown GET paths redirect instead of 404)
  NE356_MOCK_SWAP=1      simulate A/B swapped: no traffic, rx_idle_level 0

Read only, like the firmware: nothing here can produce bus traffic.
"""
import base64
import glob
import json
import os
import random
import re
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

sys.dont_write_bytecode = True  # never leave __pycache__ in the (Dropbox) repo

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)                      # firmware/ne356_web
ROOT = os.path.dirname(os.path.dirname(PROJECT))     # repo root (/w in Docker)
INDEX = os.path.join(PROJECT, "web", "index.html")
CAPTURES = os.path.join(ROOT, "captures")
sys.path.insert(0, os.path.join(ROOT, "outils"))
import decode  # noqa: E402  (outils/decode.py: load(), decode())

PORT = int(os.environ.get("NE356_MOCK_PORT", "8356"))
FORCE_AP = os.environ.get("NE356_MOCK_AP") == "1"
SWAPPED = os.environ.get("NE356_MOCK_SWAP") == "1"
# NE356_MOCK_SETUP=1: start in first-boot setup mode (open AP "<ap_ssid>-setup", SPEC section 10).
START_SETUP = os.environ.get("NE356_MOCK_SETUP") == "1"
# NE356_MOCK_SCREEN=off: start with the real screen off (no replay), to try the
# screen emulation (SPEC section 13). POST /mock/screen {"on":true|false} toggles it;
# {"on":false,"standby":true}: the real screen is off but keeps talking (off,
# release, FF 00 00 80 7F every ~440 ms, seen on the van), bus status "standby".
SCREEN_START_ON = os.environ.get("NE356_MOCK_SCREEN", "on") != "off"
EMU_STATES = ["off", "listen", "waking", "on", "stopping"]
EMU_REASONS = ["none", "idle", "user", "screen", "noise", "no_reply", "busy_line", "line_low", "reboot", "disabled", "handover"]
REP_DEFAULT = [0x03, 0x00, 0x00, 0x60, 0x0D, 0xFB, 0x00, 0x98, 0x96, 0xFF, 0x00, 0x60, 0x00, 0x00, 0x00]
SETUP_FIRST = "finish the setup first"
# Journal notes, same codes and English texts as the firmware (ne356_model.cpp).
NOTE_TEXTS = {
    "text": "{}",
    "settings_saved": "Settings saved",
    "settings_reboot": "Settings saved, restart needed",
    "reboot": "Restart requested",
    "factory_reset": "Settings reset to defaults",
    "command": "Command: {}",
    "command_wake": "Command: {} (wake)",
    "emu_wake": "Emulated screen: wake requested",
    "emu_sleep": "Emulated screen: sleep requested",
    "setup_done": "Setup done, restarting",
    "ota_start": "OTA: receiving",
    "ota_failed": "OTA failed: {}",
    "ota_ok": "OTA done, restarting",
    "wifi_ap_failed": "Wi-Fi: access point failed",
    "wifi_setup": "Wi-Fi: setup, open network",
    "wifi_ap": "Wi-Fi: access point {}",
    "wifi_up": "Wi-Fi: connected {}",
    "wifi_down": "Wi-Fi: disconnected",
    "relay_open": "Relay: original screen isolated",
    "relay_closed": "Relay: original screen reconnected",
}
NOTE_CODES = list(NOTE_TEXTS)
CMD_ERRORS = {
    "pending": "no result in time",
    "no_window": "no free slot on the bus (or the box did not wake up): nothing was sent",
    "no_reply": "the box did not answer (wiring: RX-I to 33 and RTS to 25?)",
    "not_applied": "the box answered but the output did not change",
    "side_effect": "unexpected effect: other outputs changed (no retry)",
}

FW_VERSION = "1.0.0"
BUILD = time.strftime("%b %d %Y %H:%M:%S")
MAC = "24:0A:C4:12:A1:B2"
AP_IP = "192.168.4.1"

REQ_LEN, REP_LEN = 5, 15
GAP_US = 2000                    # firmware calls parser.gap() after 2 ms idle
BUS_TIMEOUT_MS = 2000
TICK_MS = 100
HIST_INTERVAL_MS = 30_000
HIST_LEN = 2880
EVENTS_LEN = 256
FRAMES_LEN = 512
FIRST_BOOT_UPTIME_MS = 24 * 3600 * 1000 + 61_000  # so 24 h of history fits
OTA_DOWN_S = 5.0
REBOOT_DOWN_S = 3.0
OTA_FREE_KB = 1900

KIND_NAMES = ["poll", "boot", "presence", "release", "screen_off", "button", "other"]
REQ_POLL, REQ_BOOT, REQ_PRESENCE, REQ_RELEASE, REQ_SCREEN_OFF, REQ_BUTTON, REQ_OTHER = range(7)

# Replay order: tells a story (outputs, info, tanks, 230 V, screen off/on, 12 V cut/boot).
CAPTURE_ORDER = [
    "voyant_allume_tout_off.csv", "lum_on_off.csv", "lum_ext_on_off.csv", "water_on_off.csv",
    "aux_on_off.csv", "voyant_allume_seul_lum_sol_on.csv", "bouton_hors_ecran_lampe_sol.csv",
    "info_defilee.csv", "eau_grises.csv", "220v_plugged.csv", "220v_B1-12,5v_B2-14,2.csv",
    "idle_puis_off.csv", "off_puis_on.csv", "12v_unplugged.csv", "12v_replugged.csv",
]
FILE_PAD_S = 0.5  # silence added after each capture


def log(*a):
    print("[mock]", *a, flush=True)


# --------------------------------------------------------------------------- parser
def sum8(b):
    return sum(b) & 0xFF


def classify(r):
    if r[1] == 0x00 and r[2] == 0x00 and r[3] == 0xC0:
        return REQ_POLL
    if r[1] == 0x00 and r[2] == 0x00 and r[3] == 0x80:
        return REQ_BOOT
    if r[1] == 0x40 and r[2] == 0x00 and r[3] == 0x00:
        return REQ_PRESENCE
    if r[1] == 0x00 and r[2] == 0x00 and r[3] == 0x00:
        return REQ_RELEASE
    if r[1] == 0x00 and r[2] == 0x40 and r[3] == 0x00:
        return REQ_SCREEN_OFF
    if r[1] != 0x00 and r[2] == 0x00 and r[3] == 0xC0:
        return REQ_BUTTON
    return REQ_OTHER


def decivolts(r):
    # V = 0.08 * raw + 0.2, tenths of a volt, rounded (same integer formula as State::decivolts)
    return (r * 8 + 20 + 5) // 10


def water_quarters(b0):
    return bin(b0 & 0x0F).count("1")


class Parser:
    """Line-by-line port of ne356::Parser (ne356_proto.h), plus the optional
    OnDrop callback allowed by SPEC 9.3. A parallel list keeps each buffered
    byte's timestamp (not part of the parser logic, only for frame times)."""

    def __init__(self, on_req, on_rep, on_drop):
        self.on_req, self.on_rep, self.on_drop = on_req, on_rep, on_drop
        self.buf, self.ts = [], []
        self.last_req = None
        self.have_req = False
        self.requests = self.replies = self.dropped = self.orphan_replies = 0
        self.by_kind = [0] * 7

    def push(self, b, t_us):
        if len(self.buf) == 32:
            self._drop(1)
        self.buf.append(b)
        self.ts.append(t_us)
        self._scan()

    def gap(self):
        if self.buf:
            self.dropped += len(self.buf)
            self.on_drop(self.buf[:], self.ts[0])
            self.buf, self.ts = [], []

    def _drop(self, k):
        self.on_drop(self.buf[:k], self.ts[0])
        del self.buf[:k], self.ts[:k]
        self.dropped += k

    def _consume(self, k):
        del self.buf[:k], self.ts[:k]

    def _scan(self):
        while True:
            n = len(self.buf)
            if n == 0:
                return
            if self.buf[0] == 0xFF:
                if n < REQ_LEN:
                    return
                if sum8(self.buf[:4]) == self.buf[4]:
                    req = self.buf[:REQ_LEN]
                    self.last_req = req
                    self.have_req = True
                    k = classify(req)
                    self.requests += 1
                    self.by_kind[k] += 1
                    self.on_req(req, k, self.ts[0])
                    self._consume(REQ_LEN)
                    continue
                self._drop(1)
                continue
            if n < REP_LEN:
                if not self.have_req:
                    self._drop(1)
                    continue
                return
            if sum8(self.buf[:REP_LEN - 1]) == self.buf[REP_LEN - 1]:
                raw = self.buf[:REP_LEN]
                self.replies += 1
                if not self.have_req:
                    self.orphan_replies += 1
                self.on_rep(raw, self.last_req if self.have_req else None, self.ts[0])
                self.have_req = False
                self._consume(REP_LEN)
                continue
            self._drop(1)


# --------------------------------------------------------------------------- settings
def default_settings():
    return {
        "ap_ssid": "NE356-" + MAC.replace(":", "")[-4:].upper(),
        "ap_pass": "westfalia",
        "ap_mode": "always",
        "sta_ssid": "",
        "sta_pass": "",
        "hostname": "ne356",
        "admin_pass": "",
        "ble_on": True,
        "ble_name": "NE356",
        "ble_interval_ms": 500,
        "sleep_on": False,
        "sleep_idle_s": 120,
        "led_mode": "activity",
        "b1_cal_dv": 0,
        "b2_cal_dv": 0,
        "b1_chem": "agm",
        "b2_chem": "agm",
        "write_on": False,
        "write_emu": False,
        "emu_sleep_min": 10,
        "emu_isolate": False,
        "relay_low": False,
        "setup_done": False,  # internal, not a POST key (SPEC section 10)
    }


REBOOT_KEYS = {"write_on", "write_emu", "emu_isolate", "relay_low", "ap_ssid", "ap_pass", "ap_mode", "sta_ssid", "sta_pass", "hostname", "ble_on", "ble_name"}
PASS_KEYS = ("ap_pass", "sta_pass", "admin_pass")


def _blen(s):
    return len(s.encode("utf-8"))


def _is_int(v):
    return isinstance(v, int) and not isinstance(v, bool)


def _str_len(lo, hi, msg):
    def check(v):
        return msg if not isinstance(v, str) or not lo <= _blen(v) <= hi else None
    return check


def _int_range(lo, hi):
    def check(v):
        if not _is_int(v) or not lo <= v <= hi:
            return f"integer from {lo} (never) to {hi}" if (lo, hi) == (0, 1440) else f"integer from {lo} to {hi}"
        return None
    return check


def _choice(*opts):
    def check(v):
        return (", ".join(opts[:-1]) + " or " + opts[-1]) if v not in opts else None
    return check


def _bool(v):
    return "true or false" if not isinstance(v, bool) else None


def _sta_pass(v):
    if not isinstance(v, str) or not (_blen(v) == 0 or 8 <= _blen(v) <= 63):
        return "0 or 8 to 63 characters"
    return None


def _hostname(v):
    if not isinstance(v, str) or not 1 <= len(v) <= 24 or not re.fullmatch(r"[a-z0-9-]+", v):
        return "1 to 24 characters among a-z, 0-9 and -"
    return None


VALIDATORS = {
    "ap_ssid": _str_len(1, 32, "1 to 32 characters"),
    "ap_pass": _str_len(8, 63, "8 to 63 characters"),
    "ap_mode": _choice("always", "fallback"),
    "sta_ssid": _str_len(0, 32, "0 to 32 characters"),
    "sta_pass": _sta_pass,
    "hostname": _hostname,
    "admin_pass": _str_len(0, 32, "0 to 32 characters"),
    "ble_on": _bool,
    "ble_name": _str_len(1, 20, "1 to 20 characters"),
    "ble_interval_ms": _int_range(100, 10000),
    "sleep_on": _bool,
    "sleep_idle_s": _int_range(30, 3600),
    "led_mode": _choice("off", "activity", "status"),
    "b1_cal_dv": _int_range(-20, 20),
    "b2_cal_dv": _int_range(-20, 20),
    "b1_chem": _choice("lead", "agm", "lithium"),
    "b2_chem": _choice("lead", "agm", "lithium"),
    "write_on": _bool,
    "write_emu": _bool,
    "emu_isolate": _bool,
    "relay_low": _bool,
    "emu_sleep_min": _int_range(0, 1440),
}


def settings_error(code, field, hint):
    """Error body of a settings validation failure, like sendPatchError()."""
    return {"ok": False, "error": f"{field}: {hint}" if field else hint, "code": code, "field": field, "hint": hint}


def apply_settings(cur, body):
    """Validate a partial settings object, then apply it atomically.
    Returns (error body or None, new settings, reboot flag)."""
    if not isinstance(body, dict):
        return settings_error("bad_json", "", "invalid JSON"), cur, False
    new = dict(cur)
    for k, v in body.items():
        if k not in VALIDATORS:
            continue  # unknown keys (e.g. "ap_pass_set" from an export) are ignored, like the firmware
        if k in PASS_KEYS and v == "":
            continue  # empty password = unchanged
        if k in ("admin_pass", "sta_pass") and v == "-":
            new[k] = ""  # "-" clears it
            continue
        err = VALIDATORS[k](v)
        if err:
            return settings_error("bad_value", k, err), cur, False
        new[k] = v
    if new.get("write_on") and not new["admin_pass"]:
        return settings_error("need_admin_pass", "write_on", "set an admin password first"), cur, False
    if new.get("write_emu") and not new.get("write_on"):
        if body.get("write_emu") is True:
            return settings_error("need_write_on", "write_emu", "enable box control first (write_on)"), cur, False
        new["write_emu"] = False
    if new.get("emu_isolate") and not new.get("write_emu"):
        if body.get("emu_isolate") is True:
            return settings_error("need_write_emu", "emu_isolate", "enable the emulated screen first (write_emu)"), cur, False
        new["emu_isolate"] = False
    reboot = any(new[k] != cur[k] for k in REBOOT_KEYS)
    return None, new, reboot


def public_settings(s):
    # Same key order as the firmware (settings_write_json): each password is
    # replaced in place by its "<key>_set" flag.
    out = {}
    for k, v in s.items():
        if k == "setup_done":
            continue
        if k in PASS_KEYS:
            out[k + "_set"] = v != ""
        else:
            out[k] = v
    out["setup"] = not s["setup_done"]
    return out


# --------------------------------------------------------------------------- model
def hexs(b):
    return " ".join(f"{x:02X}" for x in b)


class Model:
    """Python mirror of the firmware Model described in SPEC section 2."""

    def __init__(self, uptime0_ms, reset_reason, settings_ref, synth_history=False):
        self.mono0 = time.monotonic()
        self.uptime0_ms = uptime0_ms
        self.reset_reason = reset_reason
        self.settings = settings_ref  # callable returning current settings
        s0 = settings_ref()
        # Like the firmware: fixed at boot (write_on + admin password + setup done).
        self.write_on = bool(s0.get("write_on") and s0["admin_pass"] and s0.get("setup_done", True))
        self.write_emu = self.write_on and bool(s0.get("write_emu"))
        self.iso = self.write_emu and bool(s0.get("emu_isolate"))  # isolation relay (SPEC section 13)
        self.scr_req = self.scr_poll = 0
        self.emu = "off"          # screen emulation (SPEC section 13)
        self.emu_reason = "none"
        self.emu_t = self.emu_keep = self.emu_next = 0.0
        self.emu_first = None     # monotonic time of the first reply after a wake
        self.emu_polls = 0
        self.emu_mem = 0          # raw outputs the box restores when it wakes
        self.emu_frames = 0
        self.emu_pending = None   # command queued while the box wakes up
        self._own = False         # feeding one of our own frames
        self.out_xor = 0  # simulated effect of our commands on the replayed outputs
        self.last_cmd = 0.0
        self.cmd_sent = 0
        self.cmd_result = "none"
        self.cmd_id = 0
        self.cmd_last = None  # last finished command, pushed by /api/stream
        self.state = None
        self.prev_state = None
        self.last_reply_ms = None
        self.last_req_kind = None
        self.last_req_ms = None
        self.off_cmd = False
        self.off_recent = False   # foreign screen-off within BUS_TIMEOUT_MS
        self.standby = False      # ... and the screen kept talking after it
        self.standby_ended = False
        self.last_off_ms = 0
        self.last_poll_ms = None  # foreign FF 00 00 C0 BF or button
        self.bus = "silent"
        self.bytes = 0
        self.change = 0
        self.events, self.ev_seq = [], 0
        self.frames, self.fr_seq = [], 0
        self.hist = []        # dicts: t_ms, b1_raw (float avg), b2_raw, water, flags
        self.acc = [0, 0, 0]  # n, sum b1 raw, sum b2 raw
        self.last_hist_ms = None
        self.last_byte_ms = None
        self.last_byte_us_end = 0
        self.bad_pending, self.bad_t = [], 0
        self.parser = Parser(self._on_req, self._on_rep, self._on_drop)
        self.event("fw_boot", 0, 0, t_ms=0)  # a = wake cause
        if synth_history:
            self._synth_history()
        self.last_hist_ms = self.uptime_ms()

    # --- clock
    def uptime_ms(self, mono=None):
        return self.uptime0_ms + int(((mono if mono is not None else time.monotonic()) - self.mono0) * 1000)

    def uptime_us_at(self, mono):
        return self.uptime0_ms * 1000 + int((mono - self.mono0) * 1_000_000)

    # --- rings
    def note(self, code, arg="", t_ms=None):
        """Journal note: code from NOTE_TEXTS plus an optional argument (firmware Model::note)."""
        if code not in NOTE_TEXTS:
            code, arg = "text", arg or code
        arg = arg[:40]
        self.event("note", a=NOTE_CODES.index(code), t_ms=t_ms,
                   extra={"note": code, "arg": arg, "msg": NOTE_TEXTS[code].format(arg)})

    def event(self, typ, a=0, b=0, t_ms=None, extra=None):
        e = {"seq": self.ev_seq, "t_ms": self.uptime_ms() if t_ms is None else t_ms,
             "type": typ, "a": a, "b": b}
        e.update(extra or {"msg": ""})
        self.ev_seq += 1
        self.events.append(e)
        if len(self.events) > EVENTS_LEN:
            del self.events[0]

    def frame(self, t_us, d, kind, data, hide=False):
        f = {"seq": self.fr_seq, "t_us": t_us, "dir": d, "kind": kind, "bytes": list(data), "hide": hide}
        self.fr_seq += 1
        self.frames.append(f)
        if len(self.frames) > FRAMES_LEN:
            del self.frames[0]

    def _flush_bad(self):
        if self.bad_pending:
            self.frame(self.bad_t, "bad", "bad", self.bad_pending[:15])
            self.bad_pending = []

    # --- bytes in
    def feed(self, b, t_us):
        """One received byte, with its uptime timestamp (µs)."""
        if self.last_byte_ms is not None and t_us - self.last_byte_us_end > GAP_US:
            self.parser.gap()
            self._flush_bad()
        self.bytes += 1
        self.last_byte_ms = t_us // 1000
        self.last_byte_us_end = t_us + 260  # 10 bits at 38400 Bd
        self.parser.push(b, t_us)

    def idle_check(self, now_us):
        if self.last_byte_ms is not None and self.parser.buf and now_us - self.last_byte_us_end > GAP_US:
            self.parser.gap()
        if self.bad_pending and (self.last_byte_ms is None or now_us - self.last_byte_us_end > GAP_US):
            self._flush_bad()

    def _on_drop(self, data, t_us):
        if not self.bad_pending:
            self.bad_t = t_us
        self.bad_pending.extend(data)
        if len(self.bad_pending) >= 15:
            self.frame(self.bad_t, "bad", "bad", self.bad_pending[:15])
            self.bad_pending = self.bad_pending[15:]
            self.bad_t = t_us

    def _on_req(self, req, k, t_us):
        self._flush_bad()
        now = t_us // 1000
        if self._own:  # our own frame: logged, never screen activity
            self.frame(t_us, "tx", KIND_NAMES[k], req)
            if k in (REQ_POLL, REQ_PRESENCE, REQ_SCREEN_OFF):
                self.off_cmd = k == REQ_SCREEN_OFF
                self.last_req_kind = k
                self.update_status(now)
            return
        if self.emu != "off":  # another master: the real screen is back
            self.emu_stop("screen")
        # "fresh": first request after a silence (or ever), or after a standby episode
        off_recent = self.off_recent and now - self.last_off_ms < BUS_TIMEOUT_MS
        in_standby = self.standby and off_recent
        fresh = (self.last_req_ms is None or now - self.last_req_ms >= BUS_TIMEOUT_MS or self.standby_ended
                 or (self.standby and not off_recent))
        self.standby_ended = False
        if not off_recent:
            self.off_recent = self.standby = False
        if k == REQ_SCREEN_OFF:
            if not in_standby:
                self.event("screen_off", t_ms=now)
            self.off_recent, self.last_off_ms = True, now
            self.last_poll_ms = None
        elif k in (REQ_POLL, REQ_BUTTON):  # the screen is really on
            if fresh or self.off_cmd or off_recent:
                self.event("screen_on", t_ms=now)
            self.off_recent = self.standby = False
            self.last_poll_ms = now
        elif off_recent and k != REQ_RELEASE:  # off, yet still talking: standby
            if not in_standby:
                self.event("screen_standby", t_ms=now)
            self.standby = True
        elif k == REQ_BOOT:
            if fresh or self.off_cmd or self.last_req_kind != REQ_BOOT:
                self.event("screen_boot", t_ms=now)
        elif fresh and not off_recent:
            self.event("screen_on", t_ms=now)
        if k == REQ_BUTTON:
            self.event("button", req[1], 0, t_ms=now)
        elif k == REQ_RELEASE and not off_recent:
            self.event("release", t_ms=now)
        elif k == REQ_OTHER:
            self.event("unknown_req", req[1], (req[2] << 8) | req[3], t_ms=now)
        self.off_cmd = k == REQ_SCREEN_OFF or (self.off_cmd and k == REQ_RELEASE)
        self.last_req_kind = k
        self.last_req_ms = now
        self.frame(t_us, "req", KIND_NAMES[k], req, hide=k in (REQ_POLL, REQ_PRESENCE))
        self.update_status(now)

    def _on_rep(self, raw, last_req, t_us):
        self._flush_bad()
        now = t_us // 1000
        old = self.state
        changed = old is None or old[:14] != raw[:14]
        if old is not None and changed:
            if old[10] != raw[10]:
                self.event("outputs", old[10], raw[10], t_ms=now)
            if water_quarters(old[0]) != water_quarters(raw[0]):
                self.event("water", water_quarters(old[0]), water_quarters(raw[0]), t_ms=now)
            if (old[2] & 1) != (raw[2] & 1):
                self.event("grey", old[2] & 1, raw[2] & 1, t_ms=now)
            if (old[11] & 1) != (raw[11] & 1):
                self.event("mains", old[11] & 1, raw[11] & 1, t_ms=now)
            if old[4] != raw[4]:
                self.event("byte4", old[4], raw[4], t_ms=now)
            for i in range(14):
                if i not in (0, 2, 4, 7, 8, 10, 11) and old[i] != raw[i]:
                    self.event("raw_change", i, raw[i], t_ms=now)
        if changed:
            self.change += 1
        self.state = raw
        self.last_reply_ms = now
        self.acc[0] += 1
        self.acc[1] += raw[7]
        self.acc[2] += raw[8]
        hide = last_req is not None and classify(last_req) in (REQ_POLL, REQ_PRESENCE) and not changed
        self.frame(t_us, "rep", "reply", raw, hide=hide)
        self.update_status(now)

    # --- commands (SPEC section 11) and screen emulation (SPEC section 13)
    def exec_cmd(self, name, mask, on):
        """Runs one command on the simulated box; returns the cmd_last dict."""
        outputs = self.state[10] ^ self.out_xor if self.state else 0
        before = outputs
        if bool(outputs & mask) == on:
            res, code, err = "ok", 2, ""  # already so once awake: nothing sent
        else:
            t = self.uptime_us_at(time.monotonic())
            press = [0xFF, mask, 0x00, 0xC0, (0xFF + mask + 0xC0) & 0xFF]
            self.frame(t, "tx", "button", press)
            self.frame(t + 12000, "tx", "release", [0xFF, 0x00, 0x00, 0x00, 0xFF])
            self.cmd_sent += 2
            self.out_xor ^= mask
            outputs ^= mask
            res, code, err = "ok", 2, ""
        return self.finish_cmd(name, mask, on, res, code, err, outputs, before)

    def finish_cmd(self, name, mask, on, res, code, err, outputs, before):
        self.cmd_result = res
        self.event("cmd", a=mask, b=(0x100 if on else 0) | code)
        self.cmd_id += 1
        self.cmd_last = {"id": self.cmd_id, "ok": res == "ok", "result": res, "output": name, "on": on,
                         "outputs": outputs, "before": before, "error": err}
        return dict(self.cmd_last)

    def relay_open(self):
        return self.iso and self.emu != "off"

    def screen_side(self, kind_name, req, now_s):
        """Simulator: a request of the isolated real screen (second receiver)."""
        self.scr_req += 1
        if kind_name == "poll":
            self.scr_poll += 1
        self.frame(self.uptime_us_at(now_s), "scr", kind_name, req)
        if kind_name in ("poll", "button") and self.emu != "off":
            self.emu_stop("handover")  # no frame: the screen takes the awake box over
            self.note("relay_closed")

    def emu_master(self):
        return self.emu in ("waking", "on", "stopping")

    def screen_talking(self):
        """The real screen sends requests (on, booting or in standby)."""
        return self.last_req_ms is not None and self.uptime_ms() - self.last_req_ms < BUS_TIMEOUT_MS

    def screen_polling(self):
        """The real screen polls: a request we did not send within BUS_TIMEOUT_MS."""
        return (self.last_poll_ms is not None and self.uptime_ms() - self.last_poll_ms < BUS_TIMEOUT_MS
                and not self.off_cmd and not self.screen_standby())

    def foreign_cycle(self, now):
        """Simulator: one cycle of a real screen in standby (off, release, boot poll)."""
        t = self.uptime_us_at(now)
        for req in ([0xFF, 0x00, 0x40, 0x00, 0x3F], [0xFF, 0x00, 0x00, 0x00, 0xFF], [0xFF, 0x00, 0x00, 0x80, 0x7F]):
            for b in req:
                self.feed(b, t)
                t += 260
            self.parser.gap()
            t += 3000
            self._box_reply(0x00, t)
            t += 6000

    def cmd_ready(self):
        if self.emu_master():
            return self.emu == "on" and self.bus == "active"
        return self.bus == "active" and self.state is not None and self.screen_polling()

    def _emu_set(self, st, reason=None):
        if reason is not None:
            self.emu_reason = reason
        if st != self.emu:
            self.emu = st
            self.event("emu", EMU_STATES.index(st), EMU_REASONS.index(self.emu_reason))
            log("EMU", st, self.emu_reason)

    def emu_wake(self, now):
        if not self.write_emu or self.emu == "stopping":
            return False
        self.emu_keep = now
        if self.emu == "off":
            self.emu_reason = "none"
            self.emu_t = now
            self.emu_polls = 0
            self.emu_first = None
            self._emu_set("listen")
        return True

    def emu_keep_now(self, now):
        if self.emu not in ("off", "stopping"):
            self.emu_keep = now

    def emu_sleep(self, now, reason):
        if self.emu in ("off", "stopping"):
            return
        if self.emu == "listen":
            return self.emu_stop(reason)
        self.emu_reason = reason
        self.emu_next = now
        self._emu_set("stopping")

    def emu_stop(self, reason):
        self._emu_set("off", reason)
        p = self.emu_pending
        if p and reason not in ("screen", "handover"):  # it goes as secondary once the screen polls
            self.emu_pending = None
            self.finish_cmd(p["name"], p["mask"], p["on"], "no_window", 3, CMD_ERRORS["no_window"],
                            self.state[10] ^ self.out_xor if self.state else 0, self.state[10] ^ self.out_xor if self.state else 0)

    def _own_req(self, req, t_us):
        self._own = True
        for b in req:
            self.feed(b, t_us)
            self.bytes -= 1  # not received from the bus
            t_us += 260
        self.parser.gap()
        self._own = False
        self.last_byte_us_end = t_us

    def _box_reply(self, raw10, t_us):
        r = list(self.state or REP_DEFAULT)
        r[10] = raw10
        r[14] = sum8(r[:14])
        for b in r:
            self.feed(b, t_us)
            t_us += 260
        self.parser.gap()

    def _emu_frame(self, now, kind):
        t = self.uptime_us_at(now)
        req = {REQ_POLL: [0xFF, 0x00, 0x00, 0xC0, 0xBF], REQ_PRESENCE: [0xFF, 0x40, 0x00, 0x00, 0x3F],
               REQ_SCREEN_OFF: [0xFF, 0x00, 0x40, 0x00, 0x3F]}[kind]
        self._own_req(req, t)
        self.emu_frames += 1
        return t + 1300 + 3000

    def emu_tick(self, now):
        p = self.emu_pending
        if self.emu == "off":
            if p and self.bus == "active":  # the real screen took over: run it as secondary
                self.emu_pending = None
                self.exec_cmd(p["name"], p["mask"], p["on"])
            elif p and now - p["t"] > 9.0:
                self.emu_stop(self.emu_reason)
            return
        if not self.write_emu:
            return self.emu_stop("disabled")
        if self.emu == "listen":
            now_ms = self.uptime_ms(now)
            if now - self.emu_t > 10.0:
                return self.emu_stop("busy_line")
            if now - self.emu_t >= 2.5 and (self.last_byte_ms is None or now_ms - self.last_byte_ms >= 2500):
                self.emu_polls = 1
                self._emu_frame(now, REQ_POLL)  # first poll: unanswered, as for the real screen
                self.emu_next = now + 0.73
                self._emu_set("waking")
            return
        if now < self.emu_next:
            return
        if self.emu == "stopping":
            t = self._emu_frame(now, REQ_SCREEN_OFF)
            self._box_reply(self.state[10] if self.state else 0, t)
            return self.emu_stop(self.emu_reason)
        if self.emu == "waking" and self.emu_first is not None and now - self.emu_first >= 2.5:
            self._emu_set("on")
        if self.emu == "on":
            sleep_s = self.settings()["emu_sleep_min"] * 60
            if sleep_s and now - self.emu_keep >= sleep_s:
                return self.emu_sleep(now, "idle")
            if p:
                self.emu_pending = None
                self.exec_cmd(p["name"], p["mask"], p["on"])
                self.emu_keep = now
        self.emu_polls += 1
        kind = REQ_PRESENCE if self.emu == "on" and self.emu_polls % 14 == 0 else REQ_POLL
        t = self._emu_frame(now, kind)
        if self.emu_first is None:
            self.emu_first = now
            self.emu_mem = self.state[10] if self.state else 0
        # The box wakes with every output off, then restores them (~1.3 s).
        self._box_reply(self.out_xor if now - self.emu_first < 1.3 else self.emu_mem, t)
        self.emu_next = now + 0.425

    # --- status machine (Model::computeStatus / updateStatus)
    def screen_standby(self, now=None):
        now = self.uptime_ms() if now is None else now
        return self.standby and self.off_recent and now - self.last_off_ms < BUS_TIMEOUT_MS

    def compute_status(self, now):
        if self.screen_standby(now):
            return "standby"  # off command repeated, still talking
        if self.off_cmd:
            return "off"  # screen-off command seen, nothing since
        req_recent = self.last_req_ms is not None and now - self.last_req_ms < BUS_TIMEOUT_MS
        if req_recent and self.last_req_kind == REQ_BOOT:
            return "boot"
        if (self.last_reply_ms is not None and now - self.last_reply_ms < BUS_TIMEOUT_MS
                and self.last_req_kind != REQ_BOOT):
            return "active"
        return "silent"

    def update_status(self, now):
        if self.off_recent and now - self.last_off_ms >= BUS_TIMEOUT_MS:
            self.off_recent = False
            if self.standby:
                self.standby_ended = True
            self.standby = False
        bus = self.compute_status(now)
        if bus == "silent" and self.bus in ("active", "boot", "standby"):
            self.event("bus_lost", t_ms=now)
        self.bus = bus

    # --- periodic
    def tick(self):
        now = self.uptime_ms()
        self.idle_check(now * 1000)
        self.update_status(now)
        if now - self.last_hist_ms >= HIST_INTERVAL_MS:
            self.last_hist_ms += HIST_INTERVAL_MS
            n, s1, s2 = self.acc
            st = self.state
            if n:  # rounded average of the replies, like Model::pushHistory
                pt = {"b1": (s1 + n // 2) // n, "b2": (s2 + n // 2) // n, "water": water_quarters(st[0]),
                      "flags": (st[2] & 1) | ((st[11] & 1) << 1)}
            else:
                pt = {"b1": 0, "b2": 0, "water": 0, "flags": 4}
            pt["t_ms"] = self.last_hist_ms
            self.hist.append(pt)
            if len(self.hist) > HIST_LEN:
                del self.hist[0]
            self.acc = [0, 0, 0]

    # --- synthetic 24 h of history (and matching past events)
    def _synth_history(self):
        rnd = random.Random(356)
        end = self.uptime0_ms
        n = HIST_LEN
        water = 4
        grey = 0
        prev = None
        b1 = 152.0
        b2 = 156.0
        for i in range(n):
            t = end - (n - 1 - i) * HIST_INTERVAL_MS
            h = (i * 30 / 3600.0)  # hours since start of the window
            # 230 V plugged from 18 h to 22 h into the window; screen off 3 h overnight
            mains = 1 if 18.0 <= h < 22.0 else 0
            nodata = 9.0 <= h < 12.0
            if i in (600, 1560, 1980, 2700, 2820):  # 120 points per hour; ends at 2/4 like the captures
                water = max(1, water - 1)
            if i == 2400:
                water = 4
            grey = 1 if 14.0 <= h < 15.5 else 0
            if mains:
                b2 += (175 - b2) * 0.02
                b1 += (154 - b1) * 0.01
            else:
                load = 0.25 if 7 <= (h % 24) <= 23 else 0.05
                b2 += (150 - b2) * 0.004 * (1 + load * 4)
                b1 += (151.5 - b1) * 0.001
            v1 = b1 + rnd.uniform(-0.4, 0.4)
            v2 = b2 + rnd.uniform(-0.5, 0.5) - (1.5 if (i // 40) % 5 == 0 and not mains else 0)
            flags = grey | (mains << 1) | (4 if nodata else 0)
            pt = {"t_ms": t, "b1": 0 if nodata else round(v1), "b2": 0 if nodata else round(v2),
                  "water": 0 if nodata else water, "flags": 4 if nodata else flags}
            self.hist.append(pt)
            if prev is not None:  # prev = (nodata, mains, grey, water) of the previous point
                if prev[0] != nodata:
                    if nodata:
                        self.event("screen_off", t_ms=t - 400)
                    else:
                        self.event("screen_on", t_ms=t - 1000)
                if prev[1] != mains:
                    self.event("mains", prev[1], mains, t_ms=t - 7000)
                if prev[2] != grey:
                    self.event("grey", prev[2], grey, t_ms=t - 12000)
                if prev[3] != water:
                    self.event("water", prev[3], water, t_ms=t - 3000)
            if i in (200, 1700):
                self.event("button", 0x01, 0, t_ms=t - 5000)
                self.event("release", t_ms=t - 4990)
                self.event("outputs", 0x00, 0x01, t_ms=t - 4900)
            if i in (230, 1760):
                self.event("button", 0x01, 0, t_ms=t - 5000)
                self.event("release", t_ms=t - 4990)
                self.event("outputs", 0x01, 0x00, t_ms=t - 4900)
            prev = (nodata, mains, grey, water)
        self.note("text", "Synthetic history (simulator)", t_ms=end - 10)
        self.events.sort(key=lambda e: e["t_ms"])
        for k, e in enumerate(self.events):  # fw_boot (t 0) stays first
            e["seq"] = k
        self.ev_seq = len(self.events)

    # --- JSON views
    def adv_bytes(self):
        st = 0
        if self.state is not None:
            st |= 8
        if self.bus == "active":
            st |= 1
        if self.off_cmd:
            st |= 2
        if self.bus == "boot":
            st |= 4
        payload = list(self.state[:14]) if self.state is not None else [0] * 14
        return [0xFF, 0xFF, 1, st, self.change & 0xFF] + payload

    def state_json(self):
        s = self.settings()
        now = self.uptime_ms()
        st = self.state
        valid = st is not None
        p = self.parser
        c = {"bytes": self.bytes, "requests": p.requests, "replies": p.replies, "dropped": p.dropped,
             "orphan": p.orphan_replies}
        for i, name in enumerate(KIND_NAMES):
            c[name] = p.by_kind[i]
        return {
            "uptime_ms": now,
            "valid": valid,
            "age_ms": now - self.last_reply_ms if valid else now,  # no data yet: as old as the uptime
            "bus": self.bus,
            "water_q": water_quarters(st[0]) if valid else 0,
            "grey_full": bool(st[2] & 1) if valid else False,
            "b1_dv": max(0, decivolts(st[7]) + s["b1_cal_dv"]) if valid else 0,
            "b2_dv": max(0, decivolts(st[8]) + s["b2_cal_dv"]) if valid else 0,
            "b1_raw": st[7] if valid else 0,
            "b2_raw": st[8] if valid else 0,
            "outputs": (st[10] ^ self.out_xor) if valid else 0,
            "mains": bool(st[11] & 1) if valid else False,
            "byte4": st[4] if valid else 0,
            "raw": hexs(st) if valid else "",
            "change": self.change,
            "rx_idle_level": 0 if SWAPPED else 1,
            "write_on": self.write_on,
            "screen": "emulated" if self.emu_master() else
                      ("real" if self.bus in ("active", "boot") and self.screen_polling() else
                       "standby" if self.bus == "standby" else "off"),
            "emu": {"allowed": self.write_emu, "state": self.emu, "reason": self.emu_reason,
                    "sleep_s": s["emu_sleep_min"] * 60,
                    "left_s": max(0, int(s["emu_sleep_min"] * 60 - (time.monotonic() - self.emu_keep) + 0.999))
                    if s["emu_sleep_min"] and self.emu in ("waking", "on") else 0,
                    "iso": self.iso, "relay_open": self.relay_open(), "scr_req": self.scr_req,
                    "scr_poll": self.scr_poll},
            "counters": c,
            "seq": {"events": self.ev_seq, "frames": self.fr_seq},
        }

    @staticmethod
    def _since(since, nxt):
        return None if since is None or since > nxt else since

    def events_json(self, since):
        since = self._since(since, self.ev_seq)
        evs = [e for e in self.events if since is None or e["seq"] >= since]
        return {"next": self.ev_seq, "events": [dict(e) for e in evs]}

    def frames_json(self, since, polls):
        out = []
        since = self._since(since, self.fr_seq)
        for f in self.frames:
            if since is not None and f["seq"] < since:
                continue
            if not polls and f["hide"]:
                continue
            out.append({"seq": f["seq"], "t_us": f["t_us"], "dir": f["dir"], "kind": f["kind"],
                        "hex": hexs(f["bytes"])})
        return {"next": self.fr_seq, "frames": out}

    def frames_txt(self):
        lines = []
        for f in self.frames:
            t = f["t_us"]
            line = f"{t // 1_000_000:5d}.{t % 1_000_000:06d} [{len(f['bytes']):2d}] {hexs(f['bytes'])}"
            if f["dir"] == "bad":
                line += " !"
            elif f["dir"] == "tx":
                line += " tx"
            lines.append(line)
        return "\n".join(lines) + ("\n" if lines else "")

    def history_snapshot(self):
        s = self.settings()

        def dv(raw, cal):
            return max(0, decivolts(raw) + cal)
        pts = list(self.hist)
        return {
            "interval_s": HIST_INTERVAL_MS // 1000,
            "now_ms": self.uptime_ms(),
            "last_ms": pts[-1]["t_ms"] if pts else 0,
            "n": len(pts),
            "b1": [0 if p["flags"] & 4 else dv(p["b1"], s["b1_cal_dv"]) for p in pts],
            "b2": [0 if p["flags"] & 4 else dv(p["b2"], s["b2_cal_dv"]) for p in pts],
            "water": [p["water"] for p in pts],
            "flags": [p["flags"] for p in pts],
        }


# --------------------------------------------------------------------------- simulator
class Sim:
    def __init__(self):
        self.lock = threading.RLock()
        self.settings = default_settings()
        self.settings["setup_done"] = not START_SETUP
        self.model = Model(FIRST_BOOT_UPTIME_MS, "poweron", lambda: self.settings, synth_history=True)
        self.down_until = 0.0
        self.pending_restart = None  # monotonic time at which the model restarts
        self.scan = None             # {"done_at": mono} while a Wi-Fi scan runs
        self.bytes, self.loop_len = self._load_captures()
        self.replay_t0 = time.monotonic()
        self.idx = 0
        self.loop = 0
        self.screen_on = SCREEN_START_ON
        self.screen_standby = False
        self.standby_next = 0.0
        self.model.note("text", "Simulator started")

    def _load_captures(self):
        files = sorted(glob.glob(os.path.join(CAPTURES, "*.csv")))
        names = {os.path.basename(p): p for p in files}
        order = [names[n] for n in CAPTURE_ORDER if n in names]
        order += [p for p in files if p not in order]
        timeline, off = [], 0.0
        for p in order:
            t, c0, c1 = decode.load(p)
            lv = c1 if c1[0] == 1 else c0  # idle-high channel, as decode.py's __main__
            for s, b, _ok in decode.decode(t, lv):
                timeline.append((off + s, b))
            log(f"capture {os.path.basename(p)}: {t[-1]:.2f} s")
            off += t[-1] + FILE_PAD_S
        if not order:
            return self._synthetic_loop()
        log(f"{len(order)} captures, {len(timeline)} bytes, loop {off:.1f} s")
        return timeline, off

    @staticmethod
    def _synthetic_loop():
        """No captures/ folder (it is not published): one poll + default reply every 0.745 s."""
        rep = list(REP_DEFAULT)
        rep[14] = sum8(rep[:14])
        timeline, t = [], 0.0
        for frame, pause in (([0xFF, 0x00, 0x00, 0xC0, 0xBF], 0.003), (rep, 0.0)):
            for b in frame:
                timeline.append((t, b))
                t += 0.00026  # 10 bits at 38400 Bd
            t += pause
        log(f"no capture in {CAPTURES}: synthetic bus loop (poll + default reply)")
        return timeline, 0.745

    def is_down(self):
        # Still down until the simulation thread has actually swapped in the new Model.
        return time.monotonic() < self.down_until or self.pending_restart is not None

    def restart(self, reason, factory=False, down_s=REBOOT_DOWN_S, note=None):
        """Simulate a reboot: unavailable for down_s, then a fresh Model (RAM lost)."""
        with self.lock:
            m = self.model
            if m.emu_master():  # like the firmware: screen-off frame before the restart
                m.emu_sleep(time.monotonic(), "reboot")
                m.emu_tick(time.monotonic())
            if factory:
                self.settings = default_settings()
            self.down_until = time.monotonic() + down_s
            self.pending_restart = (self.down_until, reason, note)

    def run(self):
        last_tick = 0.0
        while True:
            now = time.monotonic()
            with self.lock:
                if self.pending_restart and now >= self.pending_restart[0]:
                    _, reason, note = self.pending_restart
                    self.pending_restart = None
                    self.model = Model(0, reason, lambda: self.settings)
                    if note:
                        self.model.note(note)
                m = self.model
                if m.relay_open() and self.screen_on:
                    # Isolated screen switched on: its first poll hands the bus back.
                    m.screen_side("poll", [0xFF, 0x00, 0x00, 0xC0, 0xBF], now)
                    self.replay_t0, self.idx, self.loop = now + 0.73, 0, 0  # its next poll gets a reply
                if not SWAPPED and self.bytes and self.screen_on and not m.relay_open():
                    while True:
                        g, b = self.bytes[self.idx]
                        mono = self.replay_t0 + self.loop * self.loop_len + g
                        if mono > now:
                            break
                        if mono >= m.mono0:
                            m.feed(b, m.uptime_us_at(mono))
                        self.idx += 1
                        if self.idx == len(self.bytes):
                            self.idx = 0
                            self.loop += 1
                if self.screen_standby and not self.screen_on and now >= self.standby_next:
                    self.standby_next = now + 0.745
                    if m.relay_open():
                        m.screen_side("screen_off", [0xFF, 0x00, 0x40, 0x00, 0x3F], now)
                    else:
                        m.foreign_cycle(now)
                m.emu_tick(now)
                if now - last_tick >= TICK_MS / 1000:
                    last_tick = now
                    m.tick()
            time.sleep(0.005)


SIM = None


# --------------------------------------------------------------------------- HTTP
def parse_multipart(ctype, body):
    m = re.search(r'boundary="?([^";]+)"?', ctype or "")
    if not m:
        return None
    bnd = b"--" + m.group(1).encode()
    parts = {}
    for chunk in body.split(bnd)[1:]:
        if chunk.startswith(b"--"):
            break
        chunk = chunk[2:] if chunk.startswith(b"\r\n") else chunk
        head, sep, data = chunk.partition(b"\r\n\r\n")
        if not sep:
            continue
        if data.endswith(b"\r\n"):
            data = data[:-2]
        nm = re.search(rb'name="([^"]*)"', head)
        fn = re.search(rb'filename="([^"]*)"', head)
        if nm:
            parts[nm.group(1).decode(errors="replace")] = (fn.group(1).decode(errors="replace") if fn else None, data)
    return parts


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "NE356-mock"

    def log_message(self, fmt, *args):  # quiet: only errors and POSTs are logged
        pass

    # --- helpers
    def _send(self, code, body, ctype="application/json; charset=utf-8", extra=None):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def _json(self, code, obj, extra=None):
        self._send(code, json.dumps(obj, ensure_ascii=False, separators=(",", ":")), extra=extra)

    def _redirect(self, loc):
        self.send_response(302)
        self.send_header("Location", loc)
        self.send_header("Content-Length", "0")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()

    def _stream(self):
        """SPEC section 12: server-sent events until the client leaves or the model restarts."""
        self.close_connection = True
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()

        def msg(name, obj):
            data = json.dumps(obj, ensure_ascii=False, separators=(",", ":"))
            self.wfile.write(f"event: {name}\ndata: {data}\n\n".encode("utf-8"))

        with SIM.lock:
            m = SIM.model
            ev_next, change, cmd_id = m.ev_seq, m.change, m.cmd_id
            state = m.state_json()
        try:
            self.wfile.write(b"retry: 2000\n\n")
            msg("hello", {"events_next": ev_next, "clients": 1})
            msg("state", state)
            last_state = time.monotonic()
            while True:
                time.sleep(0.05)
                out = []
                with SIM.lock:
                    if SIM.model is not m or SIM.is_down():
                        return  # simulated reboot: the socket goes away
                    if m.cmd_id != cmd_id and m.cmd_last:
                        cmd_id = m.cmd_id
                        out.append(("cmd", dict(m.cmd_last)))
                    if m.ev_seq != ev_next:
                        out.append(("events", m.events_json(ev_next)))
                        ev_next = m.ev_seq
                    now = time.monotonic()
                    if (m.change != change and now - last_state >= 0.2) or now - last_state >= 1.0:
                        change, last_state = m.change, now
                        out.append(("state", m.state_json()))
                for name, obj in out:
                    msg(name, obj)
                if out:
                    self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def _down(self):
        """Simulated reboot: drop the connection without any answer."""
        self.close_connection = True
        try:
            self.connection.shutdown(2)
        except OSError:
            pass

    def _via_ap(self):
        if FORCE_AP:
            return True
        host = (self.headers.get("Host") or "").rsplit(":", 1)[0].strip("[]").lower()
        hn = SIM.settings["hostname"]
        own = {"", "localhost", "127.0.0.1", "::1", "0.0.0.0", AP_IP, hn, hn + ".local", "host.docker.internal"}
        # A foreign host name is what a phone's captive-portal probe sends.
        return host not in own and not re.fullmatch(r"[0-9.]+", host)

    def _authorized(self):
        pw = SIM.settings["admin_pass"]
        if not pw:
            return True
        h = self.headers.get("Authorization") or ""
        if h.startswith("Basic "):
            try:
                user, _, given = base64.b64decode(h[6:]).decode("utf-8").partition(":")
            except Exception:
                return False
            return user == "admin" and given == pw
        return False

    def _same_origin(self):
        """Like the firmware: an Origin header, when present, must name this host."""
        o = self.headers.get("Origin")
        if not o:
            return True
        return o.split("://", 1)[-1].lower() == (self.headers.get("Host") or "").lower()

    def _err(self, status, code, msg, **extra):
        """Error body like the firmware's sendError(): English text + stable code."""
        self._json(status, {"ok": False, "error": msg, "code": code, **extra})

    def _refuse(self, status, code, msg):
        self.close_connection = True
        self._err(status, code, msg)

    def _deny(self):
        self.close_connection = True
        self._json(401, {"ok": False, "error": "authentication required", "code": "auth_required"},
                   extra={"WWW-Authenticate": 'Basic realm="NE356"'})

    def _body(self, limit=4 * 1024 * 1024):
        n = int(self.headers.get("Content-Length") or 0)
        if n > limit:
            return None
        return self.rfile.read(n) if n else b""

    def _json_body(self):
        raw = self._body(64 * 1024)
        if raw is None:
            return None, "body too large"
        try:
            return json.loads(raw.decode("utf-8") or "null"), None
        except (ValueError, UnicodeDecodeError):
            return None, "invalid JSON"

    # --- GET
    def do_GET(self):
        if SIM.is_down():
            return self._down()
        u = urlsplit(self.path)
        path, q = u.path, parse_qs(u.query)

        def qint(name):
            try:
                return int(q[name][0]) if name in q else None
            except ValueError:
                return None

        if path in ("/", "/index.html"):
            try:
                with open(INDEX, "rb") as f:
                    page = f.read()
            except OSError:
                return self._send(500, "index.html not found", "text/plain; charset=utf-8")
            return self._send(200, page, "text/html; charset=utf-8")
        if path in ("/generate_204", "/gen_204", "/hotspot-detect.html", "/connecttest.txt", "/ncsi.txt"):
            return self._redirect(f"http://{AP_IP}/" if self._via_ap() else "/")
        if path == "/api/stream":
            return self._stream()
        if path == "/api/settings":
            if not self._authorized():
                return self._deny()
            with SIM.lock:
                return self._json(200, public_settings(SIM.settings))
        with SIM.lock:
            m = SIM.model
            if path == "/api/state":
                return self._json(200, m.state_json())
            if path == "/api/events":
                return self._json(200, m.events_json(qint("since")))
            if path == "/api/frames":
                return self._json(200, m.frames_json(qint("since"), qint("polls") == 1))
            if path == "/api/frames.txt":
                return self._send(200, m.frames_txt(), "text/plain; charset=utf-8",
                                  extra={"Content-Disposition": 'attachment; filename="ne356_trames.txt"'})
            if path == "/api/info":
                return self._json(200, self._info(m))
            if path == "/api/wifi/scan":
                return self._json(200, self._scan())
            if path == "/api/history":
                snap = m.history_snapshot()
        if path == "/api/history":
            return self._send_history(snap)
        if path.startswith("/api/"):
            return self._err(404, "not_found", "not found")
        if self._via_ap():
            return self._redirect(f"http://{AP_IP}/")
        return self._err(404, "not_found", "not found")

    def _send_history(self, snap):
        """Chunked transfer, like the firmware (no big buffer)."""
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Transfer-Encoding", "chunked")
        self.end_headers()

        def chunk(s):
            b = s.encode()
            if b:
                self.wfile.write(f"{len(b):X}\r\n".encode() + b + b"\r\n")
        chunk('{"interval_s":%d,"now_ms":%d,"last_ms":%d,"n":%d' %
              (snap["interval_s"], snap["now_ms"], snap["last_ms"], snap["n"]))
        for key in ("b1", "b2", "water", "flags"):
            arr = snap[key]
            chunk(',"%s":[' % key)
            for i in range(0, len(arr), 256):
                chunk(("," if i else "") + ",".join(str(v) for v in arr[i:i + 256]))
            chunk("]")
        chunk("}")
        self.wfile.write(b"0\r\n\r\n")

    def _info(self, m):
        s = SIM.settings
        setup = not s["setup_done"]
        sta = "disabled" if setup or not s["sta_ssid"] else "connected"
        ap_on = s["ap_mode"] == "always" or sta != "connected"
        adv = m.adv_bytes()
        return {
            "fw": FW_VERSION, "build": BUILD, "core": "2.0.17", "idf": "v4.4.7",
            "chip": "ESP32-D0WDQ6 rev 1", "mac": MAC, "flash_mb": 4, "sketch_kb": 1200,
            "ota_free_kb": OTA_FREE_KB,
            "heap_free": 118000 + random.randint(-3000, 3000), "heap_min": 89500,
            "reset_reason": m.reset_reason, "wake_cause": 0, "setup": setup,
            "wifi": {
                "ap_on": ap_on, "ap_ssid": (s["ap_ssid"][:26] + "-setup") if setup else s["ap_ssid"], "ap_ip": AP_IP if ap_on else "",
                "ap_clients": 1 if ap_on else 0,
                "sta_ssid": s["sta_ssid"], "sta_status": sta,
                "sta_ip": "192.168.1.42" if sta == "connected" else "",
                "rssi": -61 if sta == "connected" else 0,
                "hostname": s["hostname"],
            },
            "ble": {"on": s["ble_on"], "name": s["ble_name"], "interval_ms": s["ble_interval_ms"],
                    "adv_hex": hexs(adv)},
            "bus_task": {"stack_free": 2104, "rx_overflows": 0},
            "write": {"on": m.write_on, "setting": s["write_on"], "emu": m.write_emu,
                      "tx_pin": 33, "de_pin": 25, "frames_sent": m.cmd_sent, "last_result": m.cmd_result,
                      "emu_state": m.emu, "emu_frames": m.emu_frames, "echo_seen": 0, "tx_errors": 0},
            "auth": s["admin_pass"] != "",
        }

    def _scan(self):
        now = time.monotonic()
        if SIM.scan is None:
            SIM.scan = {"done_at": now + 2.5}
            return {"running": True}
        if now < SIM.scan["done_at"]:
            return {"running": True}
        SIM.scan = None
        return {"running": False, "networks": [
            {"ssid": "Camping-Les-Pins", "rssi": -58, "secure": False},
            {"ssid": "Phone hotspot", "rssi": -47, "secure": True},
            {"ssid": "FreeWifi_secure", "rssi": -77, "secure": True},
            {"ssid": "Westfalia-Box", "rssi": -66, "secure": True},
        ]}

    # --- POST
    def do_POST(self):
        if SIM.is_down():
            return self._down()
        path = urlsplit(self.path).path
        if path == "/mock/screen":  # simulator only: the real screen switched on/off
            body, err = self._json_body()
            on = isinstance(body, dict) and body.get("on") is True
            standby = isinstance(body, dict) and body.get("standby") is True and not on
            with SIM.lock:
                if on and not SIM.screen_on:
                    SIM.replay_t0, SIM.idx, SIM.loop = time.monotonic(), 0, 0
                SIM.screen_on = on
                SIM.screen_standby = standby
            return self._json(200, {"ok": True, "screen_on": on, "standby": standby})
        if path not in ("/api/settings", "/api/reboot", "/api/factory_reset", "/api/ota", "/api/setup", "/api/output",
                        "/api/screen"):
            self._body(64 * 1024)
            return self._err(404, "not_found", "not found")  # like the firmware: no auth check
        if not self._same_origin():
            return self._refuse(403, "bad_origin", "origin refused")
        if not self._authorized():
            return self._deny()
        ctype = (self.headers.get("Content-Type") or "").lower()
        if path != "/api/ota" and not ctype.startswith("application/json"):
            return self._refuse(415, "bad_content_type", "Content-Type: application/json required")
        log("POST", path)
        setup = not SIM.settings["setup_done"]
        if path == "/api/setup":
            if not setup:
                return self._refuse(409, "setup_done", "setup already done")
            body, err = self._json_body()
            if err or not isinstance(body, dict):
                return self._json(400, settings_error("bad_json", "", "invalid JSON"))
            for k in ("ap_pass", "admin_pass"):
                v = body.get(k)
                if not isinstance(v, str) or v in ("", "-"):
                    return self._json(400, settings_error("required", k, "required"))
            with SIM.lock:
                err, new, _reboot = apply_settings(SIM.settings, body)
                if err:
                    return self._json(400, err)
                if new["sta_ssid"] and "ap_mode" not in body:
                    new["ap_mode"] = "fallback"
                new["setup_done"] = True
                SIM.settings = new
            self._json(200, {"ok": True, "reboot": True})
            return SIM.restart("software", note="setup_done")
        if setup and path in ("/api/settings", "/api/factory_reset"):
            self._body(64 * 1024)
            return self._refuse(403, "setup_first", SETUP_FIRST)
        if path == "/api/settings":
            body, err = self._json_body()
            if err:
                return self._json(400, settings_error("bad_json", "", "invalid JSON"))
            with SIM.lock:
                err, new, reboot = apply_settings(SIM.settings, body)
                if err:
                    return self._json(400, err)
                changed = new != SIM.settings
                SIM.settings = new
                if changed:
                    SIM.model.note("settings_reboot" if reboot else "settings_saved")
            return self._json(200, {"ok": True, "reboot": reboot})
        if path == "/api/output":
            return self._output()
        if path == "/api/screen":
            return self._screen()
        if path == "/api/reboot":
            self._body()
            self._json(200, {"ok": True})
            return SIM.restart("software", note="reboot")
        if path == "/api/factory_reset":
            body, err = self._json_body()
            if err or not isinstance(body, dict) or body.get("confirm") != "RESET":
                return self._err(400, "confirm_required", 'confirmation required: {"confirm":"RESET"}')
            self._json(200, {"ok": True})
            return SIM.restart("software", factory=True, note="factory_reset")
        if path == "/api/ota":
            return self._ota()

    def _output(self):
        """Simulated SPEC section 11: toggles an XOR overlay on the replayed outputs."""
        masks = {"interior": 1, "exterior": 2, "pump": 4, "aux": 8}
        if not SIM.settings["setup_done"]:
            return self._refuse(403, "setup_first", SETUP_FIRST)
        m = SIM.model
        if not m.write_on:
            return self._refuse(403, "write_disabled", "box control is off (Settings)")
        body, err = self._json_body()
        if err or not isinstance(body, dict) or body.get("output") not in masks or not isinstance(body.get("on"), bool):
            return self._err(400, "bad_request", "expected: output (interior, exterior, pump, aux) and on (true/false)")
        mask, on = masks[body["output"]], body["on"]
        waking = False
        with SIM.lock:
            now = time.monotonic()
            if m.emu_pending:
                return self._refuse(429, "busy", "a command is already running")
            ready = m.cmd_ready()
            if not ready and not m.emu_master() and m.screen_standby() and not m.iso:
                return self._refuse(409, "screen_standby", "original screen in standby: it sends the off order back "
                                    "to the box, command refused (switch the screen on)")
            if not ready and not (m.write_emu and m.emu != "stopping"
                                  and not (m.screen_polling() if m.iso else m.screen_talking())):
                return self._refuse(409, "bus_inactive", "screen off or bus inactive: command refused")
            if ready:
                outputs = m.state[10] ^ m.out_xor
                if bool(outputs & mask) == on:
                    m.emu_keep_now(now)
                    return self._json(200, {"ok": True, "result": "no_change", "outputs": outputs})
            if now - m.last_cmd < 1.0:
                return self._refuse(429, "too_soon", "wait one second between two commands")
            m.last_cmd = now
            if ready:
                m.note("command", f"{body['output']} {'on' if on else 'off'}")
                last = m.exec_cmd(body["output"], mask, on)
                m.emu_keep_now(now)
                cid = last["id"]
            else:  # screen off: the emulation wakes the box first (SPEC section 13)
                waking = m.emu_wake(now)
                m.note("command_wake", f"{body['output']} {'on' if on else 'off'}")
                cid = m.cmd_id + 1
                m.emu_pending = {"name": body["output"], "mask": mask, "on": on, "t": now}
        if body.get("async") is True:
            return self._json(202, {"ok": True, "result": "pending", "id": cid, "waking": waking})
        deadline = time.monotonic() + (11.0 if waking else 0.3)
        while True:
            time.sleep(0.05)
            with SIM.lock:
                last = dict(m.cmd_last) if m.cmd_last and m.cmd_last["id"] == cid else None
            if last or time.monotonic() > deadline:
                break
        if not last:
            return self._json(200, {"ok": False, "result": "pending", "error": CMD_ERRORS["pending"]})
        last.pop("id")
        return self._json(200, last)

    def _screen(self):
        """SPEC section 13: POST /api/screen {"action": "wake"|"keep"|"sleep"}."""
        if not SIM.settings["setup_done"]:
            return self._refuse(403, "setup_first", SETUP_FIRST)
        m = SIM.model
        body, err = self._json_body()
        if not m.write_emu:
            return self._refuse(403, "emu_disabled", "emulated screen is off (Settings)")
        action = body.get("action") if isinstance(body, dict) else None
        if action not in ("wake", "keep", "sleep"):
            return self._err(400, "bad_request", "expected: action (wake, keep or sleep)")
        with SIM.lock:
            now = time.monotonic()
            master = m.emu_master() or m.emu == "listen"
            if action == "wake":
                if not master and m.screen_polling():
                    return self._refuse(409, "screen_on", "original screen is on: nothing to emulate")
                if not master and not m.iso and m.screen_talking():
                    if m.screen_standby():
                        return self._refuse(409, "screen_standby",
                                            "original screen in standby but talking on the bus: cannot emulate")
                    return self._refuse(409, "screen_talking", "the original screen talks on the bus: cannot emulate")
                if not m.emu_wake(now):
                    return self._refuse(409, "emu_stopping", "going to sleep, try again")
                m.note("emu_wake")
            elif not master:
                return self._refuse(409, "emu_inactive", "the emulated screen is not running")
            elif action == "keep":
                m.emu_keep_now(now)
            else:
                m.emu_sleep(now, "user")
                m.note("emu_sleep")
            return self._json(200, {"ok": True, "state": m.emu})

    def _ota(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0:
            self.close_connection = True
            return self._err(400, "ota_no_file", "no file received (field firmware)")
        if n > OTA_FREE_KB * 1024 + 64 * 1024:
            self.close_connection = True
            return self._err(400, "ota_begin", "cannot start the update", detail="Not Enough Space")
        body = self.rfile.read(n)
        parts = parse_multipart(self.headers.get("Content-Type"), body)
        if parts is None or "firmware" not in parts:
            return self._err(400, "ota_no_file", "no file received (field firmware)")
        _fn, data = parts["firmware"]
        if not SIM.settings["setup_done"]:
            return self._err(400, "setup_first", SETUP_FIRST)
        if not data:
            return self._err(400, "ota_empty", "empty file")
        if len(data) > OTA_FREE_KB * 1024:
            return self._err(400, "ota_begin", "cannot start the update", detail="Not Enough Space")
        if data[0] != 0xE9:
            with SIM.lock:
                SIM.model.note("ota_failed", "ota_bad_magic")
            return self._err(400, "ota_bad_magic", "invalid file (magic byte 0xE9 missing)", detail="")
        with SIM.lock:
            SIM.model.note("ota_start")
        self._json(200, {"ok": True})
        log(f"OTA accepted ({len(data)} bytes), simulated restart for {OTA_DOWN_S:.0f} s")
        SIM.restart("software", down_s=OTA_DOWN_S, note="ota_ok")


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        if isinstance(sys.exc_info()[1], (ConnectionError, TimeoutError)):
            return  # client went away (or simulated reboot): not worth a traceback
        super().handle_error(request, client_address)


def main():
    global SIM
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # PID 1 in Docker: stop fast
    SIM = Sim()
    threading.Thread(target=SIM.run, daemon=True).start()
    srv = Server(("0.0.0.0", PORT), Handler)
    srv.daemon_threads = True
    log(f"NE356 simulator on http://localhost:{PORT}/  (page: {INDEX})")
    if SWAPPED:
        log("NE356_MOCK_SWAP=1: no bus traffic, rx_idle_level 0")
    try:
        srv.serve_forever()
    except (KeyboardInterrupt, SystemExit):
        pass


if __name__ == "__main__":
    main()
