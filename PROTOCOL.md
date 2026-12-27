# NE356-RA screen bus protocol (JP11)

This is the bus between the control screen of a Westfalia Kepler (VW T6.1) and its Nordelettronica
NE356-RA power box. It was worked out by watching the bus and testing on a van. It is not an official
document: points marked *hypothesis* are not confirmed.

## Physical layer

- RS485, half duplex, 38400 Bd, 8N1 (26 µs per bit).
- A is high at rest. The idle bias comes from the screen and the box. A device tapped on the bus
  must not add a termination resistor: a 220 Ω termination pulls the idle voltage from about 3.4 V
  down to a few mV, and the bus becomes sensitive to noise.
- JP11 connector on the box:

  | Pin | Signal |
  |---|---|
  | 1 | +12 V, permanent (still powered when the screen is off) |
  | 2 | data (A or B) |
  | 3 | data (B or A) |
  | 4 | ground |

  Which of pins 2 and 3 is A is **not verified**. One reading suggests pin 2 = A (4.4 V at rest
  against about 0 V for pin 3). Measure: A is the wire that is high when the bus is idle. If
  nothing decodes, swap A and B.
- The screen is the only master. The box only replies, about 3 ms after each request.

## Frames

Checksum: the last byte is the sum of all previous bytes, modulo 256.

### Requests (screen → box), 5 bytes: `FF b1 b2 b3 CK`

| Request | Meaning |
|---|---|
| `FF 00 00 C0 BF` | normal poll, every ~425 ms |
| `FF 40 00 00 3F` | replaces one poll in 14 to 16 (about every 6 s); same reply as a poll. *Hypothesis:* "screen present" |
| `FF mm 00 C0 CK` | button press: toggles the outputs in mask `mm` (see below). One frame is enough |
| `FF 00 00 00 FF` | release, ~10 ms after a press; the next reply carries the new state |
| `FF 00 40 00 3F` | screen off: the box goes to standby (see below) |
| `FF 00 00 80 7F` | screen starting, every ~105 ms after power-up; also sent by a screen in standby |

*Hypothesis* on `b3`: `C0` = normal traffic, `80` = screen starting, `00` = special requests.

### Reply (box → screen), 15 bytes

Example: `03 00 00 60 0D FB 00 98 96 FF 00 60 00 00 F8`

| Byte | Content |
|---|---|
| 0 | fresh water level, cumulative probes: `0` empty, `1` = 1/4, `3` = 2/4, `7` = 3/4, `F` = full |
| 1 | `00` |
| 2 | bit 0 = grey water tank full |
| 3 | `60`, constant |
| 4 | `0C` or `0D`, moves by one. *Hypothesis:* temperature in °C. Not a voltage |
| 5 | `FB`, constant |
| 6 | `00` |
| 7 | B1, engine battery, raw voltage |
| 8 | B2, leisure battery, raw voltage (drops when a load switches on) |
| 9 | `FF` |
| 10 | outputs, bit mask |
| 11 | bit 0 = 230 V mains connected (`60` → `61`) |
| 12, 13 | `00` |
| 14 | checksum |

Voltage scale: **V = 0.08 × raw + 0.2**, rounded to 0.1 V. It matches every value shown by the screen:

| Raw | Screen | Formula |
|---|---|---|
| 150 (`96`) | 12.2 V | 12.20 |
| 152 (`98`) | 12.4 V | 12.36 |
| 154 (`9A`) | 12.5 V | 12.52 |
| 175 (`AF`) | 14.2 V | 14.20 |

The battery percentages on the screen are not on the bus: the screen computes them from the voltage.

### Outputs (byte 1 of a press = byte 10 of the reply)

| Bit | Output |
|---|---|
| `01` | interior light |
| `02` | exterior light |
| `04` | water pump |
| `08` | AUX: 12 V sockets, USB, fridge, heater |
| `80` | floor (courtesy) lamp: shown only, see below |

Bit `40` never appears in a reply.

The floor lamp has its own switch wired to the box, and the vehicle also turns it on through the door
contacts. Its bit changes with no request from the screen. It cannot be driven from the bus: a press
`FF 80 00 C0 3F` built like the other buttons turns a lit lamp off and on again, and on an unlit lamp the
relay clicks twice but the lamp stays off.

**Never send `FF 80 00 00 7F`**: on the NE334 and NE185 it means "all off".

## Behaviour

### Info screens

Scrolling the screen's info pages sends nothing: the screen shows the values of the last reply.

### Screen off and on

Off, with the screen button:
1. the screen sends `FF 00 40 00 3F`; the box replies normally;
2. the screen starts `FF 00 00 00` and stops before the checksum;
3. the bus goes silent. The outputs really switch off; the box keeps their state.

On:
1. a first `FF 00 00 C0 BF` gets no reply;
2. about 730 ms later the polls resume and the box replies, first with all outputs off;
3. about 2 s later the box restores the stored outputs by itself, with no command.

A relay clicks inside the box at every screen off and on, even with all outputs off. Its role is unknown.

### Watchdog

If the polls stop without the off request (screen 12 V cut), the outputs switch off within 2 s.
A device that replaces the screen must poll continuously.

### Box waking from standby

While the box wakes up, its first replies carry no data (zeros). The full data comes back about 1.5 s
later.

### 230 V mains plugged in

B2 rises first (the charger starts), then byte 11 bit 0 is set about 0.4 s later. B1 rises slightly
a second later: it is charged as well.

### Screen in standby: why a second master needs to isolate the screen

A screen switched off with its button but still powered keeps listening. Any request from another
device wakes it within 50 to 120 ms (noise on an unbiased bus may do the same). It then loops:

1. `FF 00 40 00 3F` (off);
2. `FF 00 00 00 FF` (release), sometimes without a reply;
3. `FF 00 00 80 7F`, or the presence request instead.

The loop repeats every ~0.75 s (a ~0.45 s variant was also seen) for about 10 s, then stops. The box
answers each request with all outputs off, so the screen keeps it in standby.

So, while the screen is off, another device can drive the box only if the screen no longer hears the
bus. The approach that works on the van: a normally closed relay on A and B between the screen and the
bus, opened only while the device stands in for the screen, plus a receive-only transceiver on the
screen side. When the screen sends a normal poll (`C0`), the device stops and closes the relay. With the
screen isolated, polling `FF 00 00 C0 BF` every 425 ms, with `FF 40 00 00 3F` once in 14, wakes the box
and the outputs can be driven.

## Comparison with the NE334 and NE185

Published protocols: <https://github.com/class142/ne-rs485> (`spec.md` for the NE334,
`spec_ne185.md` for the NE185/NE187). Nothing was published for the NE356.

Same on the NE356:
- 38400 8N1; 8-bit sum checksum (as on the NE185);
- presses `FF 01/02/04/08 00 C0 CK`;
- the box switches off a few seconds after the last request;
- a poll with `FF 40 00 00 3F` about once in 14 to 16;
- the 15-byte reply matches bytes 5 to 19 of the NE185 20-byte frame (its first 5 bytes echo the
  request).

Different on the NE356:
- normal poll `FF 00 00 C0 BF` (NE185: `FF 00 00 00 FF`);
- one press frame is enough (NE185: at least two in a row);
- reply byte order (batteries in 7 and 8, outputs in 10);
- bit `80` is the floor lamp (the NE185 spec calls it a poll heartbeat);
- voltage scale: the NE334 formula (raw − 2.7) / 12 misses three of the four points above.

## Open questions

- JP11 pins 2 and 3: which one is A.
- Role of `FF 40 00 00 3F`: does the box go to standby if it never gets it?
- Byte 4 of the reply.
- The relay that clicks at screen off and on.
