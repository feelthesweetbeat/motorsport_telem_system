# Decisions

Key decisions only: the ones that shape the design, are costly to reverse, or
would be hard to reconstruct from the code later. Each says what was decided,
why, and its status. Day-to-day work goes in [journal.md](journal.md).

Newest first. When a decision is replaced, do not delete it: set its status to
**Superseded by** the new entry. Entries before 2026-12-09 were reconstructed
from dated notes; where a date was not recorded, it says so.

---

## The phone logs its filter's output, not its raw IMU, and the ground station uses that

**2027-01-01 · Status: implemented on `dev/phoneSensors` (app 0.35); replayed, not yet driven**

The project owner asked for it. Lap Analysis and the Track Editor time a phone log's laps from the
phone's own filter and run no estimator themselves; the GPS stays beside it as its own channels.
The filter is logged at its full 100 Hz so that curb strikes show: averaged to 20 Hz, the hardest bump of
the 2026-12-29 drive falls from 0.55 to 0.35 g. Vertical acceleration was added for the same reason.
The raw 200 Hz IMU is no longer logged (45 MB an hour instead of 110). The price, accepted: nothing of the
IMU before the filter runs, and no replaying a drive through a changed filter.

## The phone's IMU is read at 200 Hz and averaged to 100 by trapezoidal integration

**2026-12-31 · Status: implemented on `dev/phoneSensors` (app 0.31); replayed, not yet driven**

The project owner asked for low-delay anti-aliasing and trapezoidal integration. They are one thing here:
the trapezoidal integral over 10 ms weighs three readings 1-2-1, which is zero at 100 Hz and adds no
delay to velocity or position. A sharper low-pass was not used: it would delay the readings, and only
what folds to near 0 Hz drifts the position. In the Pixel's log as much acceleration was above 50 Hz (0.64 m/s² rms) as below 10 (0.60);
taking every other reading would have cost 3 cm per axis over a second, 18 at worst.
Above 200 Hz needs another permission and was not tried.

## Laps on the phone are timed from the filter's position

**2026-12-30 · Status: implemented on `dev/phoneSensors` (app 0.30); replayed, not yet driven**

The project owner: the filtered position is to be used for lap timing. A lap is now final as the
car crosses the line, and makes records and references; nothing replaces it a second later.
The curve through the GPS fixes stays underneath, for when the filter is not running, and
is timed beside it to compare (Details).

In replays at racing speed the laps agree with the car's 20 Hz GPS within 2 ms typically and 13 at
most, against 1 and 4 by the fixes; less well when the line is crossed slowly. That is agreement, not
accuracy: the phone's fixes were taken from the same GPS, which favours the fixes. With noise added
to the phone's fixes only, neither was better throughout (`android/README.md`).

## The phone's filter learns each phone's sensors; nothing about them is hardcoded

**2026-12-30 · Status: implemented on `dev/phoneSensors` (app 0.28); replayed, not yet driven**

The project owner: the app may run on many different Android phones, so IMU error terms and GPS
performance numbers must be tuned actively. The numbers in the code are only the starting point.
Copies of the filter with one setting changed compete on the same fixes, and the best predictor
stays; the result is saved on that phone (`Tuning.kt`, `estimator_phone.md`).

Setting the noise from the size of the misses was rejected: it cannot tell a bad GPS from
a bad IMU. The same rule applies to a further source such as the Venus through the ESP32: it
needs its own learned settings.

## The phone runs a full inertial filter; laps show early from it and count from the fixes

**2026-12-29 · Status: the filter stands; the two layers of laps are superseded by "Laps on the phone are timed from the filter's position" (2026-12-30)**

The project owner asked for a real-time Kalman filter on the phone: position and velocity
in ENU from the IMU alone, sensor bias, scale and misalignment estimated, GPS only correcting.
It is the PC's 24-state filter's model (`fusion_full.py`) made to run live (`estimator_phone.md`).

Laps are in two layers: shown at the line from the filter, then replaced within about a second
by the curve through the fixes, which alone makes records and references. The curve is more exact
(4 ms typically against 12) and needs no calibration, so a bad filter cannot spoil a reference.

An earlier note here called the IMU unfit for this (14 ms, 687 at worst). That was wrong: the
test data had GPS and IMU up to 3 s apart in the testbed logs, because the receiver's clock
stepped by 3 s, and the parked check took a slow bend for standing still. The second also
affected the phone's g-meter and is fixed there. The car's firmware was not changed.

## The app uses the phone's sensors for whatever is not sent to it

**2026-12-29 · Status: implemented on `dev/phoneSensors` (app 0.26) for the car and the phone; the ESP32's GPS is not built**

The project owner's rule for this branch: use the phone's internal sensors unless the
ESP32's Venus GPS or the car's data is being received. So there are no source switches; the
app changes over by itself. This replaces the two switches of 0.24 and 0.25.

Laps from the phone's 1 Hz GPS come from the entry above.

## The car keeps a reference lap for each track

**2026-12-29 · Status: implemented, flashed, tested on the bench; not yet driven**

The project owner asked for it: with one `BEST.DAT`, a first lap at Laguna Seca would
have replaced the Chuckwalla reference. Now `/TRACKS/<NAME>.REF` beside each `.TRK`.
The SD library only does 8.3 names, hence the bare extension.
Loaded on the tick after a track is detected, so the card cannot delay the crossing;
the first delta may come a moment late. `BEST.DAT` remains for an "any track" upload.
Details: `estimator.md`, "A reference lap for each venue".

## A car without the Due: phone computes, ESP32 connects

**2026-12-29 · Status: in work on `dev/phoneSensors`; the Due stays the working system**

Built so far (app 0.26): track folder, reference laps and lap timing on the phone, fed from
the Due's frames or the phone's GPS until the ESP32 sends the Venus's. Agreed format for that: `phone-link.md`.
Not built: the two-way link, race control, telemetry to the pit, backfill, logging.

The project owner plans to wire the Venus GPS and the XBee to the ESP32. The phone
then does what the Due did: lap timing, sectors, delta, race control, telemetry
to the pit, backfill and logging, with its own IMU. Bluetooth has to carry GPS
and pit commands to the phone and telemetry back at the same time. The app must
hold the track files and reference laps that are on the car's SD card. The ESP32's
code is in its own project and is not changed from here.

Tracks load from a folder on the phone, the same `.TRK` files as the card; none are
bundled in the app, so the private venue stays private. Each track's reference lap
sits beside it with the suffix `_refLap` (`LAGSECCW.TRK`, `LAGSECCW_refLap.csv`),
one per track. The pit uploads one with the same `REF` commands as to the Due.

Why the Venus and not the phone's GPS: 20 Hz against a measured 1 Hz (Pixel 8 Pro).
The phone's IMU is quieter than the MPU-9150, but that was not the reason: tilt and
GPS error, not IMU noise, limit accuracy.

## The phone's own sensors may fill the g-meter and calibration

**2026-12-29 · Status: superseded by "The app uses the phone's sensors for whatever is not sent to it" (the switch; the calibration stays)**

The project owner is considering a car without the Due: the GPS read by the ESP32 and
sent to the phone, with the phone's IMU and computing. First step: the car's
calibration is ported to the app and a switch chooses the car's or the phone's
sensors for the CAL box and g-meter. Lap timing stays on the car.

A phone's GPS may give only one fix a second, so the port does not differentiate a
smoothed speed at every IMU sample as the car does. It averages the IMU over each
stretch between fixes; the model is linear, so it holds for averages. The six-state
filter is not ported: once up is solved from the motion there is no offset left for
its bias state to take out.

Rejected for now: GPS through the ESP32 (to follow, after data from the phones).

## Laps are counted generously, records are strict

**2026-12-27 · Status: implemented, flashed; replayed over every log, not yet driven**

TLM043 missed two laps because the car crossed the line at 1.5 mph, under the
3 mph gate. The gate was there for parked noise, yet did not stop it: in
December's TLM002 the car made 33.8 s and 15.083 s "laps" its reference. The project owner's
rules:

- **The pit box may be on the start/finish line.** Parked noise there must not
  make laps, and a real crossing under 3 mph must count.
- **An extra lap is better than a missed one.**
- **The driver sees the time on crossing the line.** That rules out waiting for
  the car to be some metres past it.
- **Stopping short of the line and switching off is not a lap.**

So a crossing at any speed counts once the car has been 100 m from the line both
ways round. Separately, only a full lap crossed at 5 mph or more at both ends may
become the reference or a session best. An automatic track detection can be
replaced by the opposite direction until a full lap is done. Exact logic and
tests: `lap-counting.md`.

Rejected: keeping a speed gate (loses real laps), confirming a crossing some
metres past the line (parked position wanders 3-10 m, and it delays the time),
and counting a stop just short of the line.

## The phone may stop and start logging, and start a new session

**2026-12-25 · Status: implemented, flashed; stop and start tested over the radio, not yet from a phone**

The project owner asked for both buttons on the app's start screen. This
supersedes the part of "The phone gets a mirror of the live stream, a separate
command path, and one command" that kept the phone from stopping the logger. The
separate dispatcher stays, and flags and pit calls remain the pit's alone. Stop
and new session need a confirming tap; all must match exactly on the wire, and count as done
only when the car's `!CAR` line says so. A new session is a new log file plus
cleared session bests; the reference lap, lap number and calibration carry on.

2026-12-26: first called "Shut down car"; renamed Stop / Start logging, and now the
same `LOG 0` / `LOG 1` as the pit's. Stopping only makes the SD card safe: the
project owner wants no sensor or peripheral put to sleep, so `mpuShutdown()` is
removed. It guarded against the MPU holding its bus after a power cut or reset;
`i2cBusRecover()` at boot remains for that.

## The HUD is disconnected and compiled out; the phone replaces it

**2026-12-23 · Status: implemented, flashed; not yet driven**

The project owner unplugged the HUD after its bus faults and asked for it to be
defined out. `HUD_ENABLED` is 0 at the top of `tsl_daq_tlm_hud.ino`: no HUD
code, `Wire1` or 10 Hz timer runs. The source and the patched library stay, so
setting it to 1 brings the HUD back. The conditions the phone shares with the
HUD (calibration, accelerometer wait, delta valid) stay in. `RING` still
answers, because falling through it would be read as `R`, the red flag.

## A HUD fault never blocks the loop; the HUD library is patched

**2026-12-23 · Status: implemented, flashed, bench-tested; not yet driven**

A HUD that stopped answering froze `loop()` for 1.5 s at a time, stopping the
radio, the phone and the log. The project owner asked for a permanent fix. Its
writes now give up after 1 ms, stop at the first failure, and the display is
retried every 5 s. The vendored library drives the TWI registers itself,
because `Wire`'s timeout is fixed inside a submodule. Details in
`architecture.md`, "HUD freezes".

## The phone gets its own stream, not a copy of the radio's

**2026-12-22 · Status: flashed, works on the bench (2026-12-23); not yet driven**

The project owner said the app is to replace the HUD, so it must show all the
HUD shows; that the extra data need not be backfilled; and that Bluetooth may
differ from what the GUI gets. So `Serial3` now has its own encoder state: the
radio's 25 channels plus `lastLap`, `deltaValid`, `calHold` and `accelWait`,
always at 10 Hz, and not paused by a download, `QUIET` or `RATE`. The radio
stream and backfill are unchanged. Cost: about 220 B of RAM. The HUD code
stays for now and shares the same conditions, so the two cannot disagree.

## The log is synced to the card every 10 s, one write at a time

**2026-12-22 · Status: implemented, flashed, bench-tested (2.6 h, no SD stall)**

The project owner chose 10 s over 1 s. Each sync is several card writes, and
one landing in the card's housekeeping froze the loop for about 0.25 s. The
sync now does one write per loop pass, only into an idle card. Cost: a power
cut loses up to the last 10 s of a log instead of the last second.

## MPU-9150 run-time reads are bit-banged; Wire kept for configuration and HUD

**2026-12-21 · Status: implemented, flashed, bench-tested; not yet driven**

Read through `Wire` and the SAM3X TWI controller, the MPU was left holding SDA
low 5–11 times an hour on the bench (3–10 in old Chuckwalla logs), freezing the
loop for up to 0.9 s. Faster recovery only shortened the freeze; the project owner
wanted the bus fixed. With software I2C on the same pins at the same 100 kHz
the lock-ups stopped: none in 1 h, then none in 2 h on the final code, with
39 refused transfers recovered by an immediate retry. That is a correlation:
the step in `Wire` or the controller that causes it is not traced.

The project owner chose to keep `Wire` for now: it does the MPU's setup,
recovery and shutdown through the vendored library, and `Wire1` drives the HUD,
which stays. Costs: about 1.1 ms more CPU per 10 ms tick, and the HUD can no
longer be plugged into 20/21. Dropping `Wire` altogether is open, and would
need the HUD removed or moved to software too.

## Backfill budget 7 000 B/s; replay never blocks the UART

**2026-12-21 · Status: implemented, flashed, bench-tested**

The project owner wants backfill as fast as it can go. The card stopped being
the limit once the log queue landed; the 5 000 B/s budget was, and it could
not rise because a replay frame written into a full TX ring blocked the loop
and lost GPS sentences. Replay frames are now written only when they fit the
TX ring and will have drained before the next live frame, from every loop
pass. Card backfill at 10 Hz: 92 frames/s at 7 000, 104 at 8 000, no GPS or
live loss. At 9 000 and above the LPX link drops frames, live ones included,
so the default is 7 000 for margin against retries at the track. Supersedes
the 5 000 default in the RAM-ring entry below.

**Correction, 2026-12-22:** the GPS was silent during those tests. Repeated with
a fix, the card gives about 55 frames/s at any budget from 5 000 to 9 000, with
no added GPS loss and no live loss. 7 000 stays: it still speeds up RAM replay.

## Backfill covers the newest 54 minutes, newest gap first

**2026-12-20 · Status: implemented, flashed, bench-tested**

Races run for hours, and a gap is only worth filling while it is recent (no
lap is over 10 min). The card's backfill index is a moving window over the
newest ~54 min of the log, decided by the project owner over thinning it to
cover the whole log; older requests are refused. The GUI asks for the newest
missing frames first, so a backlog never makes the latest data wait while
old gaps age out. Backfill speed matters most: 10 Hz from the card now runs
at 53.7 frames/s.

## The pit radio must boot transparent

**2026-12-20 · Status: implemented, tested on the pit radio**

The project owner wants the pit radio in live-telemetry (transparent) mode at
every boot, whatever it was left in. The Radios panel saves `AP` = 0 with any
pit write, and the live view repairs a radio it finds in API mode on connect
(`+++`, `ATAP0`, `ATWR`), one flash write, only when needed.

## SD writes never block the loop; the SD library is vendored and patched

**2026-12-20 · Status: implemented, flashed, bench-tested; log read-back verified**

The card holds busy 120–135 ms after a write about once a minute, and the SD
library waited for it inside `println()`, so `loop()` lost 200–300 ms of
ticks from the radio and the log alike, invisible to gap detection. Log lines
now go through an 8 kB RAM queue written in whole blocks only while the card
is idle, and the library has a "lazy busy" mode that returns from a write
without waiting. 300 s on the bench: no SD stall, queue peak 2.1 kB, nothing
dropped. Costs ~8 kB of RAM (free ~6.6 kB).

`third_party/SD` was a submodule; a patch there cannot be committed in this
repository, so the library is now plain source (as I2Cdev and MPU9150 are),
chosen by the project owner over a fork or a build-time patch file.

## Recent backfill is served from a RAM ring; the SD log covers older gaps

**2026-12-17 · Status: implemented, flashed, bench-tested**

Backfill from the card is bound by the SD library's read speed (~33
frames/s). The car now also keeps every radio frame of the last ~20 s as a
self-contained replay frame in a 16 kB RAM ring, and serves a `FILL` from it
when it can: ~58 frames/s (5.8 s of driving per second of link) at the
unchanged 5 000 B/s budget, values identical to live, and it works with
logging off. A dropout behind a wall or grandstand is usually inside that
window. Older gaps still come from the card.

Kept the 5 000 B/s default: 8 000 and 11 000 reached 72–77 frames/s but cost
7–8 GPS sentences per fill. (The default is **superseded by** "Backfill
budget 7 000 B/s", 2026-12-21.) The GUI now asks for backfill even when the car is
not logging, and reports the car's refusal for gaps older than the ring.
Supersedes the 2026-10-02 position that a RAM ring was not worth having
(it was sized against 40 Hz of every channel).

## SD card SPI clock is 12 MHz

**2026-12-17 · Status: implemented, flashed, bench-tested**

The SD library defaults to 4 MHz. A bench sweep of 4, 8.4, 12, 16.8 and
21 MHz (the SAM3X steps are 84 MHz / an integer) read a 75 s log back
CRC-clean at every speed, with no write errors. Backfill went from 29 to
33 frames/s at 8.4 MHz and no further above that, because the library's
byte-at-a-time SPI calls dominate. The owner chose **12 MHz**: all of the gain,
with margin below the 21 MHz that also passed. `SDCLK <hz>` overrides it in RAM
for a test.

Not done: a DMA-based SD library, which could be several times faster but
would replace the library that writes the logs.

## Radio carries 25 channels at 10 Hz; backfill is binary; the SD log keeps everything at 40 Hz

**2026-12-17 · Status: implemented, flashed, bench-tested**

The next venue is expected to have walls that block the link for stretches, so
the radio was slimmed to maximise backfill in the windows with line of sight.
The owner's rule: **only change what goes over the radio; the SD card keeps
every channel at 40 Hz.**

- Live radio rate is selectable (`RATE 40/20/10/5`, the GUI's Radio rate box),
  **default 10 Hz**, matching the plot redraw. Frames keep the tick's `seq`
  and carry the stride in the flags.
- Off the radio (`RADIO_DROP`): gpsTime, imuSampleUtc, altitude, raw
  accel/gyro/mag, encoder, analogIn, car-health 23–30. They are masked, not
  deleted from `BIN_CHANNELS`, because ids are positional. The live tab greys
  them out.
- Backfill replays the log as self-contained binary frames at the same stride
  (default 10 Hz), paced by bytes. Measured 2.8 s of driving recovered per
  second of link, against 0.25 s before.
- The phone mirror on Serial3 gets the same 10 Hz, 25-channel frames (it is
  still byte-identical to the radio), but not the replay.

Rejected: deleting channels from the schema (breaks every stored id). Also
rejected for now: raising the SD SPI clock to speed backfill further, because
it changes logging itself and depends on the wiring. (Reversed the same day
after a bench sweep: see "SD card SPI clock is 12 MHz" above.)

## Phone display will replace the HUD — direction set, code not removed

**2026-12-09 · Status: executed 2026-12-23 as a compile-time switch; see "The HUD is
disconnected and compiled out"**

The driver HUD (SparkFun Qwiic Transparent OLED on `Wire1`) is to be replaced
eventually by a phone showing the live telemetry over Bluetooth. Nothing has
been removed: the HUD code, its I2C bus and its 10 Hz refresh are all still in
the firmware and in use.

*When it happens, record here: the date, what was deleted (HUD driver, the
`Wire1` bus, the 10 Hz timer), and what replaced it.*

## Phone link: an ESP32 Bluetooth bridge on Serial3, not the Due's native USB

**By 2026-12-09 · Status: decided; firmware side done, ESP32 sketch not written**

The Due's second (native) USB port was ruled out. Its driver
(`uotghs_device.c:220`) spins with no timeout waiting for the host, and
`availableForWrite()` returns a constant, so a phone that stops reading would
wedge the 100 Hz loop. A UART cannot do that, because it drains unconditionally.
A SparkFun Thing Plus ESP32-WROOM bridges `Serial3` to Bluetooth SPP.

## The phone gets a mirror of the live stream, a separate command path, and one command

**2026-12-09 · Status: the mirror is superseded by "The phone gets its own
stream" (2026-12-22); "one command" by "The phone may stop and start
logging" (2026-12-25); the separate command path stands**

`Serial3` carries the same binary frames as the radio, byte for byte (framing
shared through `binWriteWire`). It does **not** carry the SD-backfill replay or
SD download blocks. The phone has its own dispatcher (`handlePhoneCommand`) so it
can never throw a red flag, stop the logger, or interleave with a download. Only
`SCHEMA` is accepted for now; the reply goes to the requester, not both ports.

## The LPX 900 pair is fitted: 200 kb/s, unicast, 115200

**2026-12-15 · Status: in force; range not yet measured at the track**

Both XBee LPX 900s replaced the XBee-PRO on `Serial1`. The earlier plan said
110 kb/s; that rate does not exist on this module (`BR` 0 = 10 kb/s, 1 =
200 kb/s), so `BR` is 1. Serial is 115200 (`BD` 7) on both, network `ID` 2A7C,
`PL` 4 (+19 dBm), and the pair is in **unicast** (each addressed to the other)
so packets are acknowledged and retried; broadcast was the factory state and
is a Radios-panel option. The radio hops on 25 channels (`MF`), not 50. The
firmware gained `QUIET <ms>` to mute the live stream for a noise scan, and the
Device tab gained a Radios panel that reads, scans and writes both radios (the
car over the air, through API-mode remote AT). `BD` is display-only there,
because changing it would cut the link used to change it.

## Replace the XBee-PRO 900 with the XBee LPX 900 at 110 kbps

**By 2026-11-29 · Status: Superseded by "The LPX 900 pair is fitted: 200 kb/s, unicast, 115200" (2026-12-15)**

Same transparent-serial role on `Serial1`, so no firmware restructuring. `BR` is
to be 110 kbps on both ends: the only rate that carries the 40 Hz stream and
improves link budget. The 10 kbps rate cannot carry it. Footprint pitch is still
to be confirmed.

## RaceCapture is abandoned, and its code is dead

**2026-11-13 · Status: in force**

Never use RaceCapture. Every awkward radio constraint (9600 baud, ~13 channels,
~5 Hz) existed only to satisfy that app. The radios were already back at 115200;
removing the RCP code deleted dead code and 832 bytes of SRAM, not a live limit.
It was adopted 2026-09-28 and superseded by the custom GUI two days later.

## Only the vendored toolchain may configure the firmware

**2026-11-01 incident, guard added 2026-11-13 · Status: in force**

MSYS2 put its `cmake` on the machine PATH and silently took over the build.
`CMakeLists.txt` now refuses any cmake not under `toolchain/`. See
[toolchain.md](../toolchain.md).

## One venue source: `/TRACKS/*.TRK`

**2026-11-01 (user: "only one source") · Status: in force**

No compiled-in venues, no `TRACKS.TXT`, no `TRACK.DAT`. The layers had hidden
real disagreement (an override 7.7 m and 0.889° from its own `.TRK`) with no
error. One file, or a loud failure. Design in `estimator.md` §17.

## The SD card is grouped into `/TRACKS`, `/CONFIG`, `/LOGS`

**2026-11-01 · Status: in force**

Reads fall back to the card root; writes never do. A card formatted in a hurry
trackside still boots and finds its venues and calibration, and new work lands in
the right place. Refusing to run on an old layout would turn a spare card into a
lost session.

## README.md is capped at 1000 words

**2026-11-01 (raised from 400) · Status: in force**

The README orients; `estimator.md` is the engineering record. A cap keeps the two
from converging. When an edit goes over, cut from the README, not the cap.

## Lap timing is layered: receiver first, fused second, with recovery

**2026-10-17 · Status: in force**

User: "I want layered lap timing, receiver is first, then fused is second. If
fused fails, use receiver, and ensure the fused can recover." Removing the
6-state filter after it lost a session was the wrong fix: its accuracy was never
the problem, being load-bearing was. A benefit too small to prove is not an
argument for deleting it. General rule: raw measurement underneath, refined
estimate on top, believed only while it agrees.

## The zero-speed update decides "parked" from fix displacement, not the gyro

**2026-10-20 · Status: in force**

On TLM019 the 6-state reached 4,115 m of error on a stationary car. The cause was
one gate counter shared by three measurements plus no zero-speed update. The
gyro stillness test failed in both directions, so a fix-displacement anchor
replaced it. See `estimator.md`.

## Telemetry is binary, on-change and self-describing

**2026-10-02 · Status: in force**

Sync, length, flags, sequence, uptime, a changed-channel bitmap, values, CRC-16.
4.4x less bandwidth measured (30.5 B against 132 B a frame), which leaves room for
the car-health channels still to come. It does **not** improve RF link margin.
The channel table lives only in the firmware, so the GUI and phone need no
update when a channel is added.

## Missed frames are repaired from the SD log, with no per-line ACK

**2026-10-02 · Status: in force**

An ACK per line would roughly double traffic on a half-duplex link, and the ACK
can be lost too. The ground station tracks sequence gaps and asks only for what
is missing, served from the SD log (a RAM ring covers about 20 s; the log covers
everything).

## All commands need a newline terminator

**2026-09-30 · Status: in force**

An earlier version dispatched a bare character the moment it arrived. A radio
delivers data in packets, so the `G` of `GET <file>` was executed as a green flag
and the rest parsed as garbage. Never reintroduce early single-character
dispatch.

## Custom live GUI: Python, PyQtGraph and PySide6

**2026-09-30 · Status: in force**

Built after the RaceCapture route proved too constrained. matplotlib stalls under
live updates; pyqtgraph does not. Never store samples in `deque`s and call
`np.fromiter()` per frame: measured 14.5 ms against a flat cost, and it got worse
as buffers filled.

## Never pass `-R` to bossac

**2026-09-30 · Status: in force**

A/B tested twice: with `-R` the chip is wedged, neither running the sketch nor in
ROM SAM-BA, while the log still says "Verify successful".

## Port `tsl_daq_tlm_hud.ino` to CMake, with no Arduino IDE

**2026-09-16 · Status: done**

`tsl_daq_tlm_hud.ino`, not the older 2018 `tsl_daq_tlm.ino`, is the source of
truth. The libraries are vendored under `third_party/` so a checkout plus
`toolchain/` is the whole build.

## Do not rebuild the GUI executable unless asked

**2026-10-02 · Status: in force**

The packaging setup (PyInstaller, onedir, `gui/paths.py`) stays. A full build
takes minutes and produces a 247 MB folder while the code still changes daily.
onedir, not onefile: onefile would re-extract ~65 MB of map tiles on every launch.

## One data directory, never a per-user profile

**Date not recorded · Status: in force**

Tracks, tiles, reference laps and logs live in the single directory in
`gui/paths.py` (override: `TSL_DAQ_DATA`). A per-user copy once silently shadowed
a corrected start/finish line. Files corrected here are the master.

## Never shift a displayed unit by an SI prefix

**Date not recorded · Status: in force**

Speed is mph (the MATLAB-compatibility constraint was dropped 2026-10-01).
`units.py` picks each channel's unit and `plain_axes()` stops pyqtgraph turning
mph into `kmph`.

---

## Repository and publication (all 2026-12-14)

### One repo for firmware and GUI; the rocket GUI stays a tab

The GUI and firmware share frame format, `.TRK` format and command set; the
rocket tab subclasses the car's window. Splitting would create version skew or
duplicate ~2,600 lines. Revisit if the GUI gains another maintainer.

### Vendored libraries are submodules at pinned commits

`ArduinoCore-sam`, `DueTimer` and `SD`, at the commits in
[toolchain.md](../toolchain.md). `I2Cdev`, `MPU9150` and `WiseChipHUD` stay as plain
source.

### The `testbed` venue is private

Its tracks, reference laps and tiles are near the author's home. They are
gitignored, purged from history before the first push, and examples use Laguna
Seca instead.

### GPL-3.0-or-later

The firmware statically links the GPL-3.0-or-later `SD` library, which forces
GPL-compatible terms on the whole binary. See [NOTICE.md](../NOTICE.md).
