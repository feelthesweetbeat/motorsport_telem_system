# Phone link: ESP32 to phone, without the Due

The wire format between the ESP32 and the app when the phone replaces the Due:
the Venus GPS and the XBee are wired to the ESP32, and everything is computed on
the phone (`.claude/decisions.md`, 2026-12-29). **The ESP32's end is not built. Of the phone's, app 0.36 has the envelope, flags,
pit calls and logging (`PitLink.kt`, tested only on the PC); GPS, telemetry and backfill are not built.**
The ESP32's code is in its own project; this file is what the two agree on. With
the Due fitted nothing changes: the relay stays byte-transparent and carries
`telemetry-framing.md` as it is.

The ESP32 does no telemetry work. It moves bytes and says how full it is. Flags, pit calls and
backfill pass through it unread (sections 4 and 5).

## 1. The envelope

One Bluetooth SPP connection, both directions at once. Everything on it, each way, is

```
offset  size  field
0       1     sync 0xC3
1       1     sync 0x3C
2       1     type
3       2     len      bytes of payload, 0 to 1024
5       len   payload
5+len   2     crc      CRC-16/CCITT-FALSE over type, len and payload
```

Little-endian throughout; the CRC is the one in `telemetry-framing.md` section 2.
Find messages as in section 3 there: search for the sync, wait for the length, check
the CRC, and on a bad one search again from the next byte. A `len` over 1024 is a bad
sync. Skip an unknown type.

A radio frame inside an envelope keeps its own sync and CRC. The pit end sees
exactly what the Due would have sent.

## 2. ESP32 to phone

| type | name | payload |
|---|---|---|
| `01` | GPS | `u32` ms, the ESP32's clock when the line's `$` arrived; then one NMEA line, `$` to checksum, no line end |
| `02` | RADIO | bytes from the XBee as they came, in any pieces |
| `03` | STATUS | on connecting, once a second, and when asked (below) |

STATUS, 20 bytes; the counts are since power-up:

| offset | size | field |
|---|---|---|
| 0 | 1 | version of this format, 1 |
| 1 | 1 | reserved, 0 |
| 2 | 2 | free bytes in the queue to the XBee |
| 4 | 4 | ms since power-up |
| 8 | 4 | GPS lines not passed on |
| 12 | 4 | bytes from the XBee not passed on |
| 16 | 4 | RADIO messages from the phone refused |

- **Send GPS at once and ahead of RADIO**: a pit upload must not hold up the lap timing.
- Send every NMEA sentence. The app needs RMC (time, position, speed) and uses GGA
  (fix quality, satellites).
- Keep at most 1 s of GPS while the phone is away, dropping the oldest. An old
  position is worth nothing on a dash.
- Lap times use the UTC time in the sentence, which is when the fix was taken. The
  ESP32's clock only shows how late a line was. So Bluetooth's delay and jitter do
  not affect lap times, and **the GPS's 1PPS need not be wired**. It is best left
  off: on the Due that wire stopped the GPS from starting (`hardware-reference.md`).

## 3. Phone to ESP32

| type | name | payload |
|---|---|---|
| `81` | RADIO | bytes for the XBee: one or more whole frames or lines |
| `82` | HELLO | none; answered with STATUS |

- Queue a RADIO message **whole or not at all**. Refuse it if it does not fit, and
  count it. Half a frame would damage the one after it.
- The queue should hold at least 4096 bytes. The phone keeps count of what it has sent
  and of the free space last reported, and holds back backfill, never live frames.
- Obey the XBee's CTS if it is wired.

## 4. What the pit says, and who answers

The pit's commands and their answers are the text lines of `telemetry-framing.md`. They
travel inside RADIO messages, and **the ESP32 neither reads nor answers them**: an
answer tells the pit wall that the driver's dash has the call, which only the phone knows.

```
GUI -> XBee -> XBee -> ESP32 -> Bluetooth -> phone     commands: type 02
GUI <- XBee <- XBee <- ESP32 <- Bluetooth <- phone     answers and telemetry: type 81
```

A pit call, and the phone's answer:

```
C3 3C  02  07 00  50 49 54 20 34 35 0A  48 AF       "PIT 45\n"
C3 3C  81  1F 00  21 41 43 4B 2C 50 2C 66 6C 61 67 3D 47 2C 70 69 74 3D 31 2C
                  70 69 74 53 70 64 3D 34 35 0D 0A  B6 86
                                                    "!ACK,P,flag=G,pit=1,pitSpd=45\r\n"
```

**For the ESP32:**

- A RADIO message may hold part of a command, or several. Pass bytes on as they come, within
  20 ms; do not wait for a line end.
- While the phone is away, throw the pit's bytes away and count them in STATUS. Do not keep them:
  a flag or a pit call delivered minutes late is worse than one the pit wall sees unanswered.

**For the phone:**

- Join the payloads into one stream and split it at `\r` or `\n`. Drop an unfinished line when
  Bluetooth reconnects.
- **Flags and pit calls** (section 9 there): take only the exact lines, show them at once, send
  the `!ACK`, and carry the state in the frames. Keep it across a restart of the app, or a
  red flag would turn green; the Due forgets it. (The app keeps it for an hour.)
- **Logging** (`LOG 1`, `LOG 0`, `LOG`; the same section) starts and stops the phone's own log, whatever
  its switch says. Answer once the file is open or closed, and tell the pit when the driver starts or
  stops it. With the Due fitted these commands are the Due's and do not reach the phone.
- **`SCHEMA`** must be answered, or the GUI shows nothing (section 4 there).
- On connecting the GUI also sends `VENUES`, `RATE`, `TRACK`, `BEST`, `SEC` and `LAPS`.
  Which of these the phone answers is still to be decided.

## 5. Backfill without the Due

The commands are the same: `FILL <first> <last> <stride>`, `NOFILL`, `FILLBPS <n>`, answered with
`!FILLSTART`, replay frames and `!FILLEND`, or a refusal (`telemetry-framing.md` section 6,
with the details the GUI depends on). The phone does it all, and the ESP32 keeps no frames.

- **Numbering:** `seq` counts 40 a second although the phone's filter runs at 100 Hz. At 10 Hz
  the phone sends 1000, 1004, 1008 ... A tick passed while Bluetooth is down keeps its number,
  so the pit sees the hole and asks for it.
- **What is kept:** every radio frame's full sample, sent or not, for the whole session. That is
  about 3 MB an hour, so there is no 54-minute window as on the Due. Unlike the Due's card
  these include the flag and the pit call.
- **When a frame is older than the session**, refuse with the Due's words,
  `!ERR,requested frames are older than the index`.
- **Live first:** send the live frame when it is due, backfill only in between, at 7000 bytes a
  second at most, and never more than 700 bytes of it waiting in the ESP32's queue (0.1 s).
  Stop backfill while STATUS shows the queue filling, which means the XBee is holding off.
- **A refused RADIO message** (STATUS counts them) needs no repair: the pit asks again.

Two kinds of loss are mended this way: the radio's, and Bluetooth's. Live frames missed while
Bluetooth is down are not sent late as live ones.

## 6. Load

| | bytes a second |
|---|---|
| GPS, RMC and GGA at 20 Hz | about 3500, envelopes included |
| Telemetry at 10 Hz | about 500, plus 90 for envelopes |
| Backfill, while it runs | up to 7000 |
| XBee's serial port, each way | 11 500 at most (115200 baud) |

SPP carries roughly 12 000 to 85 000 bytes a second in practice (`hardware-reference.md`),
so there is room, but not to waste at the low end.

## 7. Telling the two modes apart

The ESP32 speaks first (STATUS on connecting). If the app sees a good envelope the
phone is the computer, and only then does the app send envelopes (it goes by STATUS alone). If it sees `A5 5A`
frames or `!` lines, the Due is there and everything works as today. Until it knows, the app
sends `SCHEMA` as plain text, for the Due; **the ESP32 must ignore bytes outside an envelope**.

## 8. Pins

Suggested in December 2026 for the Thing Plus, not tried: Venus TX0 to GPIO16; XBee DIN from
GPIO26, DOUT to GPIO25, CTS to GPIO27. All 3.3 V. The Venus runs at 115200.
