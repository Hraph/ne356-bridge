#!/usr/bin/env python3
"""Decode KingstVIS transition CSV (Time, CH0, CH1) as UART 8N1 on the idle-high channel."""
import csv, sys

BAUD = 38400
GAP = 0.0015  # s of idle that separates frames


def load(path):
    t, c0, c1 = [], [], []
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        for row in r:
            t.append(float(row[0])); c0.append(int(row[1])); c1.append(int(row[2]))
    return t, c0, c1


def decode(t, lv, baud=BAUD):
    bit = 1.0 / baud
    n = len(t)
    import bisect

    def level(x):
        i = bisect.bisect_right(t, x) - 1
        return lv[max(i, 0)]

    out = []  # (time, byte, framing_ok)
    i = 1
    end = t[-1]
    while i < n:
        if lv[i - 1] == 1 and lv[i] == 0:  # start bit falling edge
            s = t[i]
            if s + 10 * bit > end + bit:
                break
            if level(s + 0.5 * bit) != 0:
                i += 1; continue
            b = 0
            for k in range(8):
                b |= level(s + (1.5 + k) * bit) << k
            stop = level(s + 9.5 * bit)
            out.append((s, b, stop == 1))
            # skip to after stop bit middle
            nxt = s + 9.5 * bit
            i = bisect.bisect_right(t, nxt)
            continue
        i += 1
    return out


def frames(bytes_, gap=GAP, bit=1.0 / BAUD):
    fr, cur, last = [], [], None
    for s, b, ok in bytes_:
        if last is not None and s - last > gap:
            fr.append(cur); cur = []
        cur.append((s, b, ok)); last = s + 10 * bit
    if cur:
        fr.append(cur)
    return fr


if __name__ == "__main__":
    for path in sys.argv[1:]:
        t, c0, c1 = load(path)
        # pick the channel idle-high as non-inverted line
        lv = c1 if c1[0] == 1 else c0
        bs = decode(t, lv)
        # cross-check with inverted other channel
        other = [1 - v for v in (c0 if lv is c1 else c1)]
        bs2 = decode(t, other)
        agree = sum(1 for a, b in zip(bs, bs2) if a[1] == b[1])
        bad = sum(1 for x in bs if not x[2])
        print(f"### {path}: {len(bs)} bytes, framing errors {bad}, cross-check agree {agree}/{min(len(bs),len(bs2))}")
        for fr in frames(bs):
            hx = " ".join(f"{b:02X}" + ("" if ok else "!") for _, b, ok in fr)
            print(f"{fr[0][0]:9.4f}  [{len(fr):2d}]  {hx}")
