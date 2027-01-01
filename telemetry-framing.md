# Telemetry framing

How the car's telemetry is put on the wire, and how the ground station takes it
off again. This is the reference for anyone writing a second receiver (the
planned Android client over the ESP32 Bluetooth bridge, for example).

**Where it lives in the code:**
- Firmware, `tsl_daq_tlm_hud.ino`: `binEncode`, `binSendFrame`,
  `binSendSchemaTo`, `BIN_CHANNELS`, `RADIO_MASK`, `ringPut`, `fillService`.
- Ground station, `gui/telemetry_gui.py`: `SerialReader._consume_frames`,
  `BinaryDecoder`, `_schema_line`, `_track_seq`.

`architecture.md` has the rates and measured sizes; this file describes the
format.

---

## 1. One wire, two kinds of traffic

The car-to-pit link is a transparent serial pipe: `Serial1` at 115200 8N1,
through the XBee pair, to COM11. There is no flow control and no XBee API
framing. Two kinds of traffic share it:

| | form | carries |
|---|---|---|
| **Binary frames** | `A5 5A`, length, body, CRC | every telemetry sample |
| **ASCII lines** | 7-bit text ending in `\n` | the schema, replies to commands (`!ACK`, `!RATE`, `!FILLEND`, `!ERR` ...), status. `!GPS,0,<s>`: the GPS receiver has been silent for that many seconds, repeated every 5 s; `!GPS,1`: it is sending again |

They can interleave at any byte boundary between frames. They separate cleanly
because the sync bytes `0xA5 0x5A` both have the high bit set, which 7-bit
ASCII never does. A sync match is therefore either a real frame or corruption,
and the CRC decides which (section 3).

Commands from the pit to the car are plain ASCII lines ending in `\r` or `\n`
(for example `SCHEMA`, `RATE 10`, `FILL 1200 1600 4`). There is no binary framing
in that direction. Every command needs the terminator, including the
one-letter race-control commands (`G`, `Y`, `R` ...): the radio delivers
bytes in packets, so a bare letter cannot be told from the start of a longer
command such as `GET`. A line longer than 199 characters is thrown away.

The 2-second heartbeat and the boot banner go to the USB programming port
(`Serial`, COM10), never to the radio.

## 2. The frame

All multi-byte fields are **little-endian**.

```
offset  size  field
0       1     sync 0xA5
1       1     sync 0x5A
2       1     len      payload length: bytes from flags to the last channel value
3       1     flags
4       4     seq      u32, the car's 40 Hz tick number
8       4     uptime   u32, car millis() when the sample was taken
12      8     bitmap   u64, bit i set = channel i is present (sent as low u32, high u32)
20      ...   values   one per set bit, in ascending channel id, each at its type's width
2+1+len 2     crc      CRC-16 over [len .. last value], low byte first
```

The bytes covered by the CRC (the length byte through the last value) are
called the **body**. A frame's total size on the wire is `len + 5`, and the
fixed part is 22 bytes. Because `len` is one byte, a frame can carry at most
255 bytes of payload.

### flags

| bit | name | meaning |
|---|---|---|
| 0 | `REPLAY` | an old frame re-sent for backfill, not "now" (section 6) |
| 1 | `KEY` | keyframe: every radio channel is present, not just the changed ones |
| 2-3 | — | reserved, sent as 0 |
| 4-7 | stride − 1 | the radio rate at which this frame was sent: 0 = every tick (40 Hz), 3 = every 4th (10 Hz) |

Firmware older than the selectable rate always sent 0 in the high nibble, which
reads as stride 1. That is what it was, so old and new firmware decode the
same way.

### Channel values

Each channel has a type from the schema, which sets its width:

| type | code | width | signed |
|---|---|---|---|
| `U8` | 0 | 1 | no |
| `I16` | 1 | 2 | yes |
| `U16` | 2 | 2 | no |
| `I32` | 3 | 4 | yes |
| `U32` | 4 | 4 | no |

The value on the wire is a raw integer. The engineering value is
`raw / scale`, with the scale taken from the schema. For example
`latitude`: `I32`, scale 10 000 000, so a raw value of 366 000 000 is 36.6
degrees. Values are packed back to back with no padding or alignment.

### CRC

CRC-16/CCITT-FALSE: polynomial `0x1021`, initial value `0xFFFF`, no reflection,
no final XOR. Check value: `"123456789"` → `0x29B1`. It is the same function
used for the SD log lines and the SD download blocks (`crc16()` in both
programs). It covers the length byte, so a corrupted length cannot pass as a
shorter frame. The sync bytes are not included.

### Worked example

A live 10 Hz frame, tick 1000, 25.000 s after boot, in which only `speedMph`
(id 5, `U16`, scale 100) and `fusedSpeed` (id 41, `U16`, scale 100) changed:

```
A5 5A                      sync
15                         len = 21
30                         flags: stride 4 (high nibble 3), not KEY, not REPLAY
E8 03 00 00                seq = 1000
A8 61 00 00                uptime = 25000 ms
20 00 00 00 00 02 00 00    bitmap: bit 5 (low u32 0x20), bit 41 (high u32 0x200)
AB 11                      id 5:  4523 -> 45.23 mph
A7 11                      id 41: 4519 -> 45.19 mph
15 EB                      CRC 0xEB15 over 15 .. 11
```

That is 26 bytes on the wire, against about 245 for the same tick's ASCII log
line.

## 3. Finding frames in the stream

This is how `_consume_frames()` reads the stream:

1. Search for `A5 5A`. Bytes before it are ASCII and go to the text buffer.
2. Wait until `len` has arrived, then until all `len + 5` bytes are in.
3. Check the CRC over the body.
   - **Good:** decode the frame and continue after it.
   - **Bad:** count a CRC failure. Pass only the `A5` byte to the text buffer
     and search again from the next byte. The match may have been a stray
     `A5 5A` inside a damaged frame, and a real frame may start inside it.
4. Split the text buffer on `\n` into lines.

Keep a trailing `A5`, or a frame that has not finished arriving, for the next
read. Never discard text that falls between two frames: an early version did,
and it lost the schema, so nothing could be decoded.

A frame with a bad CRC is dropped, never plotted. A corrupted frame that still
parses is worse than a missing one.

## 4. The schema: the receiver is not compiled against the channel list

The receiver does not hard-code channel ids, types or scales. It asks for
them: send `SCHEMA`, and the car replies, to the port that asked only:

```
!SCHEMA,51
!CH,0,gpsTime,4,1000.0000,s
!CH,1,imuSampleUtc,4,1000.0000,s
!CH,2,latitude,3,10000000.0000,deg
...
...
!CH,50,accelWait,0,1.0000,%
!RADIOMASK,00007FFF807C006C
!ENDSCHEMA
```

- `!CH,<id>,<name>,<type>,<scale>,<unit>`, with the type code from the table in
  section 2. The unit may be empty.
- `!RADIOMASK,<16 hex digits>` is the 64-bit set of channels **this link**
  carries (bit i = id i); the radio and the phone get different masks (section 8). Channels outside it are still logged on the SD card;
  the GUI greys them out. A receiver that does not know this line can ignore
  it. Without it, assume every channel is on the radio (older firmware).
- Frames that arrive before the schema cannot be decoded and are skipped.

**Ids are positional and permanent.** New channels are appended at the end;
nothing is ever removed or reordered. That is why channels taken off the radio
are masked rather than deleted, and why the car-health ids 23–30 are declared
before they are wired. Today the schema has 51 channels, and the 64-bit
bitmap leaves room for 13 more. Ids are per device: the model rocket that shares
the GUI uses 47-50 for its own channels, which is harmless because names, not
ids, bind a schema to the receiver.

## 5. Live frames: on-change, keyframes, stride

**Ticks and stride.** The car samples every channel at 40 Hz, and `seq`
counts those ticks. The SD log gets every tick. The radio sends only ticks
where `seq % stride == 0`. The stride is set by `RATE 40|20|10|5` (stride
1/2/4/8, default 10 Hz = stride 4; held in RAM, so it is 10 Hz again after a
reboot). A frame keeps its tick's own `seq`. At 10 Hz the radio therefore
carries 1000, 1004, 1008 ..., which matches the log line for line.

**On-change.** A live frame carries only the radio channels whose raw integer
differs from the value last sent. Changes smaller than a channel's resolution
are not sent, because the comparison is on the scaled integer. The receiver
therefore keeps a running state: each frame updates the channels it carries,
and the complete row is the whole state, stamped with this frame's `seq` and
uptime.

**Keyframes.** About once a second (the first frame at least 1000 ms after the
last keyframe), and on the first frame after boot or after a `RATE` change, the
frame carries every radio channel and sets `KEY`. A receiver that joins
mid-session therefore has a complete state within a second, including slow
channels that may never change again. It also bounds the damage from a lost
frame: a channel that changed in the lost frame is stale until it next changes
or the next keyframe, at most about a second.

Sizes measured on the bench at 10 Hz with the 25 radio channels: about 50 B a
frame and 500 B/s. A keyframe carries 62 B of values, 84 B on the wire.

## 6. Loss detection and backfill frames

**Detecting loss.** At stride s the ground station expects every multiple of s.
The missing frames between two received seqs a and b are the multiples of s
strictly between them. It keeps each gap as `(first, last, stride)`, so a
change of rate is never mistaken for loss. If seq goes backwards by more than
100, the car has rebooted: gaps are cleared instead of requested.

**Requesting.** `FILL <first> <last> <stride>` asks the car to re-send that
range. The GUI asks for one range at a time, **newest first**: the latest 400
missing frames of the most recent gap, then the next newest. Over hours of
racing an old gap would only age out of the car's window while it waited,
and the latest data is what matters on the pit wall. It answers:

```
!FILLSTART,<first>,<last>,<stride>[,ram]
   ... replay frames ...
!FILLEND,<first>,<last>,<sent>,<why>[,ram]     why = done | eof | cancelled | restarted
```

or `!ERR,<reason>` if it cannot (for example `no log to backfill from`, or
`requested frames are older than the index`: the card's index is a moving
window of the newest ~54 min of the log). `NOFILL` cancels. `FILLBPS <n>`
sets the byte budget the replay may use (default 7000 B/s; past about
8500 the LPX link drops frames). Replay frames are written only when the UART
can take them without delaying the next live frame, so live keeps priority.

What a second sender or receiver has to match (checked against the GUI's code, 2027-01-01):

- **The ends of a range need not be frames.** Both are inclusive tick numbers. After
  1000, 1004 and 1020 at stride 4 the GUI sends `FILL 1005 1019 4` and expects 1008, 1012
  and 1016: the multiples of the stride inside. Without a stride, or with 0, the car uses
  the live one; over 16 counts as 16.
- **`!FILLEND` is what lets the GUI ask again.** Without it, it waits (frames asked for) / 15 + 5
  seconds. A card fill's `<last>` may be lower than asked: it is cut to the newest tick.
- **Refusals are matched by their first words**: `!ERR,no log to backfill`,
  `!ERR,requested frames`, `!ERR,cannot open log`. On these the GUI drops the whole gap. Any
  other `!ERR` leaves it waiting as above. A range that comes back unfilled three
  times is dropped too.
- **A new `FILL` ends the one running**, which is reported as `restarted`. `NOFILL` with
  nothing running gets no answer. The GUI does not send `NOFILL`.
- Gaps over 10 minutes are never asked for. The GUI counts 40 ticks a second for
  that, so a sender must number its frames in 40 Hz ticks.

**Replay frames** use the same frame format with `REPLAY | KEY` set and the
stride in the high nibble:

- **Self-contained.** Every radio channel the source has is present, so each
  replay frame is decoded on its own, into a fresh row, never merged into the
  live state. Merging it would leave old values in the live rows after it. One
  lost replay frame therefore costs one frame.
- **Same numbering as live.** A replay frame carries the `seq` and uptime the
  live frame for that tick had (or would have had), so it fills exactly the
  hole that was seen.
- **Two sources, chosen by the car:**
  - **RAM** (`,ram` on the notices): the car keeps every radio-stride tick of
    the last ~20 s as a ready-made replay frame. These are byte-for-byte the
    full live sample.
  - **SD log:** for older gaps, the stored CSV line is parsed and re-encoded.
    Values match live to each channel's resolution. `raceFlag`,
    `pitRequested` and `pitSpeed` are not in the log, so these frames leave
    them out.

## 7. The ASCII line (SD log, and the fallback)

The SD card stores one ASCII line per 40 Hz tick:

```
$<field>,<field>,...,<seq>,...*<CRC16 as 4 hex digits>
```

The CRC is the same CRC-16/CCITT-FALSE, computed over everything between `$`
and `*`. The sequence number is field 22, counting the date after `$` as field
0; the fused-estimator and lap-timing columns come after it. This line is the
complete, human-readable record. It is also what the radio carried before the
binary format, and it still does if the firmware is built with `TLM_BINARY 0`.
In that build a backfilled line is sent with a `#` prefix in place of the
`$`, so it is never taken for a live line.

## 8. The phone's stream

With `TLM_MIRROR3` set (it is, at 115200), the car also sends live frames to
`Serial3`, for the ESP32 Bluetooth relay. The frame format, CRC and schema are
the same as the radio's, but it is a separate stream (until 2026-12-22 it was a
byte-for-byte copy):

- **Channels:** the radio's 25 plus four that only the HUD used to show, so the
  phone can replace it. They are not on the radio, in backfill or in the log.

  | id | name | type, scale | meaning |
  |---|---|---|---|
  | 47 | `lastLap` | `U32`, 1000 | last lap time in s; 0 = none yet |
  | 48 | `deltaValid` | `U8` | 1 = `deltaBest` is worth showing (a lap is running and there is a reference for this track) |
  | 49 | `calHold` | `U8` | hold still for the gyro calibration: eighths of the 5 s window left, 8 to 1; 0 = finished or given up |
  | 50 | `accelWait` | `U8` | percent still to collect before the accelerometer is used; 0 = in use |

- **Rate:** always 10 Hz, whatever `RATE` the radio is on.
- **Never paused:** a log download or a radio `QUIET` does not stop it, because
  a driver's display must not freeze when the pit wall does something.
- **On-change and keyframes** work as in section 5, tracked separately.
- **Track name:** a text line, `!TRACK,<trackId>,<name>`, once a second between
  two frames, because the frames only carry the index. `!TRACK,255,` means no
  track is detected yet. Use the name only while its id matches the frame's
  `trackId`. (The radio's `!TRACK` is separate: sent on detection or request.)
- **Sectors and session laps:** a text line, sent when it changes and once a
  second:

  `!SECT,<running>,<ref1>,<ref2>,<ref3>,<t1>,<t2>,<t3>,<m1>,<m2>,<m3>,<refLap>,<best>,<optimal>*<CRC>`

  Times are in ms, 0 = none. `running` is the sector being driven, 0 to 2, or 255
  when no lap is being split. `t` holds this lap's finished sectors and the
  previous lap's for the rest; the receiver counts the running one up itself, as
  `lapElapsed` less the finished ones. `m` marks each `t`:
  2 = faster than the reference it was driven against (in tenths), 1 = the
  session's fastest, 0 = neither. `ref` sectors are read off the reference
  profile at the boundaries. `best` and `optimal` (the fastest of each sector,
  added up) are since power-on or `NEWSESSION` at this track, from laps
  that may be a record (`lap-counting.md`). The
  CRC is the frame's CRC-16 over everything before the `*`, as 4 hex digits.

- **Car state:** a text line, once a second and as the answer to the logging
  commands below: `!CAR,<state>,<sessions>,<log file>*<CRC>`. `state` 0 = not logging, 1 =
  logging, 2 = stopped on request and safe to switch off. `sessions` counts `NEWSESSION`s
  since power-on. The CRC is as for `!SECT`.

The phone has its own command path, `handlePhoneCommand()`, on `Serial3`. It
cannot request backfill or send flags or pit calls, and replay frames and replies
to the pit are not sent to it. Its commands, each ending in a newline:

| Command | Does |
|---|---|
| `SCHEMA` | sends the channel list |
| `LOG 0` | the same as from the pit: closes the log and waits for the card to finish. Nothing else stops. The pit is sent `!LOG,0` |
| `LOG 1` | the same as from the pit: starts a new log file, unless one is running. The session's bests stay. The pit is sent `!LOG,1,<file>` |
| `NEWSESSION` | a new log file, and the session's bests cleared; the lap in progress is not counted. Also starts logging if it was stopped. Keeps the reference lap, lap number and calibration. The pit is sent `!LOG,1,<file>`. Opening the file holds up the car's loop, so it is meant for a parked car |

The last three must match exactly, and each ends an SD download in
progress.

## 9. Race control: flags, pit calls and logging

From the pit, each a line of its own (section 1):

| Line | Does |
|---|---|
| `G`, `Y`, `R` | green, yellow or red flag |
| `PIT <mph>` | calls the driver in, with the pit lane limit: 0 = none, over 99 counts as 99. Without a number the last limit stays |
| `P` | the same as `PIT` without a number; the GUI does not send it |
| `C` | withdraws the pit call. The limit is kept |

The car answers each with its state after it:

```
!ACK,<letter>,flag=<G|Y|R>,pit=<0|1>,pitSpd=<mph>
```

`<letter>` is the command's; `PIT 45` is answered as `P`. **The answer is what sets the GUI's
buttons**: a click alone does not, so a lost command shows as a button that did not stay down. The
GUI does not repeat a command by itself. Pressing again is harmless.

The state also goes out in the frames, as `raceFlag` (the letter's ASCII code),
`pitRequested` and `pitSpeed`; that is where the phone gets it with the Due fitted. It
is held in RAM: after a reboot the car is at green with no pit call, whatever was set before.

Case does not matter. The Due goes by the first letter of any line it does not otherwise
know, so a damaged line that starts with `R` is a red flag. A new receiver should take only the
exact lines above.

Logging, from the GUI's **Start logging** and **Stop logging**:

| Line | Does | Answer |
|---|---|---|
| `LOG 1` | starts a new file, unless one is running | `!LOG,1,<file>`, or `!LOG,0,<why>` if it cannot |
| `LOG 0` | closes the file | `!LOG,0`, once the file is safe |
| `LOG` | nothing; the GUI asks on connecting | `!LOG,1,<file>` or `!LOG,0` |

The button follows the answer, as for the flags. A `!LOG` may also come unasked, when logging changes at the car.

`X` closes the log (as `LOG 0`) and is answered by an `!ACK` too; the GUI has no button for it.
