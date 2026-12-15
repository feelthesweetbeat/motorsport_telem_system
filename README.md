# tsl_daq_tlm_hud

Telemetry, lap timing and state estimation for a track car. An Arduino Due logs
and transmits 40 Hz data over a radio link to a PyQt ground station, times laps
against a stored centreline, and drives a transparent-OLED driver HUD.

## Hardware

Arduino Due (SAM3X8E) · MPU-9150 IMU · NMEA GPS with 1PPS on D22 · SD on D4
(SPI is the ICSP header only) · SparkFun Qwiic Transparent OLED on Wire1 ·
serial radio on `Serial1`. The USB programming port is the console; `Serial1`
carries telemetry at 115200.

## Firmware — `tsl_daq_tlm_hud.ino`

- **Binary on-change telemetry**: a self-describing schema, a 64-bit
  changed-channel bitmap, per-frame sequence number and CRC. 4.4x the channels
  of the old CSV line in the same bandwidth.
- **Reliable delivery**: the ground station requests missed frames with
  `FILL a b`; the car serves them from its SD log without starving live data.
- **Lap timing on the car**: start/finish crossing with hysteresis, sector
  times, predicted lap, delta to best, `BEST.DAT` tagged by venue name.
- **A venue per file, and nothing else**: `*.TRK` in `/TRACKS` is the ONLY
  venue source — no compiled table, no text override. int16 decimetres, CRC'd,
  lazy-loaded on arrival: a card holds a season, the car holds one venue.
- **6-state fused estimate** (N/E/V/PSI/BG/BA) at 40 Hz with gated position
  updates, divergence recovery and a zero-speed update.
- **SD download** over the radio, block-acknowledged with a CRC and retries per
  block. Measured 2.4 kB/s, so a `.TRK` takes seconds and a full session log
  takes a day — the ground station quotes the time before starting one.

## SD card layout

```
/TRACKS/NAME.TRK      one venue a file: centreline, start/finish line,
                      sectors and projection window
/CONFIG/CAL.TXT       fusion calibration, written by CAL SAVE, read at boot
        BEST.DAT      the one reference lap, tagged by venue name
/LOGS/TLMnnn.CSV      one file a power-up, numbered one past the highest
```

**Reads fall back to the card root; writes never do.** A card that predates
this layout — or one formatted in a hurry trackside — still boots, still finds
its calibration and its venues, and simply files new work in the right place.
The car creates the three folders itself at boot. Refusing to run until a card
is reorganised would turn a formatted spare into a lost session.

Log numbering scans `/LOGS` and the root **together**, so a half-migrated card
cannot restart at `TLM000` and file a new session ahead of a year of old ones.

**No venues on the card means no lap times**, and the boot banner says so on
both ports. There used to be four compiled-in venues plus a `TRACKS.TXT`
override, and the layering hid real disagreement: read off a working card, the
text file was overriding its own `.TRK` by 7.7 m at one venue and 0.889° at
another, with values the GUI had superseded weeks earlier. Nothing errors when
copies disagree — the lap just gets timed from somewhere else than the screen
is drawing. One file, or a loud failure.

A venue is installed either by copying its `.TRK` with a card reader or by
uploading it from the Track Editor, which has the car **write that same file**
and read it straight back to check the CRC. Both paths produce byte-identical
bytes for the same venue, so `diff` against `gui/tracks/sd` is a real test of
whether a card is current.
Nothing on the card carries a usable timestamp — no `dateTimeCallback` is
registered — so the filename is the only ordering there is.

Moving a file *on* the card over the radio is copy-then-delete (this SD library
has no `rename()` and opens one file at a time), capped at 8 MB rather than tie
the board up for an hour. Big logs come off with a card reader.

## Ground station — `gui/`

One window, six tabs: **Live Telemetry** (40 Hz plots, uptime or
distance-into-lap axis, reference-lap overlay, offline map), **Device** (SD
browser: browse, rename, move, delete, and download after an ETA), **Lap
Analysis** (arc-length lap and sector times), **Track Editor** (trace, correct
or delete a centreline; writes the json master and the card file together),
**Estimator Setup** (a 24-state INS and the car's 6-state replayed over one log
against raw GPS) and **Rocket Telemetry** (the same plots and map for the
`tsl_daq_model_rocket` ground station, on its own serial port — no laps).

`python gui/telemetry_gui.py`, or build a Windows bundle with
`gui/build_exe.ps1`. All data lives in one directory beside the code;
`TSL_DAQ_DATA` relocates it. Nothing is written to a per-user profile.

## Build and flash

```
.\build.ps1                # configure and build
.\build.ps1 -Flash         # and flash to -Port (default COM10)
.\build.ps1 -Reconfigure   # throw the build tree away first
```

Everything needed is vendored under `toolchain/` — cmake, ninja, the ARM GNU
toolchain and bossac — so a checkout plus `toolchain/` is the whole build. The
only accepted cmake is
`toolchain\cmake-4.4.3-windows-x86_64\bin\cmake.exe`; configuring with any
other is refused, because when one substituted itself from the machine `PATH`
nothing broke and nothing warned, and the build quietly stopped being
reproducible. `-DTSL_ALLOW_ANY_CMAKE=ON` overrides deliberately.

**Never pass `-R` to bossac** — it wedges this board, and the flash log still
reports "Verify successful" while it does. After flashing, reset it once (open
the programming port, or power-cycle). A flash is confirmed by the boot banner,
never by the flash log.

## Documentation

`estimator.md` is the engineering record: frames, sign conventions, state
vectors, calibration and every measurement behind the above. Dated source
snapshots live in `backup/`.
