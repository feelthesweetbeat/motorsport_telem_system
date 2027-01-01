# tsl_daq_tlm_hud

Telemetry, lap timing and state estimation for a track car. An Arduino Due logs
and transmits 40 Hz data over a radio link to a PyQt ground station, times laps
against a stored centreline, and feeds a phone dash over Bluetooth.

## Documentation

| Document | What it is |
|---|---|
| [architecture.md](architecture.md) | What the system is made of: signal chain, rates, **measured** performance, baud rates and bandwidth, power, the RF link budget, and the gap assessment. Start here. |
| [lap-counting.md](lap-counting.md) | How laps are counted. |
| [estimator.md](estimator.md) | The engineering record (41k words). Frames, signs, calibration, lap timing and the card layout, with the measurements. Change a frame here first. |
| [estimator_car.md](estimator_car.md), [estimator_gui.md](estimator_gui.md), [estimator_phone.md](estimator_phone.md) | The Kalman filters. |
| [hardware-reference.md](hardware-reference.md) | Every physical part: fitted, on order, ruled out. Pin map, radio and antenna specs, the LPX 900 pinout, and bench gotchas. |
| [toolchain.md](toolchain.md) | The pinned build tools with versions and SHA-256s, how to restore `toolchain/` on a fresh clone, the commit each submodule is pinned to, and why a wrong `cmake` is refused. |
| [NOTICE.md](NOTICE.md) | The licence statement and a table of every third-party component's licence, plus data attribution. The licence text is in [LICENSE](LICENSE). |
| [decisions.md](.claude/decisions.md), [journal.md](.claude/journal.md) | Key decisions with their reasons; what was done each day. |
| [backup/\*/README.md](backup/) | Dated source snapshots ([2026-09-30](backup/2026-09-30_1515_pre-laptiming/README.md), [2026-10-01](backup/2026-10-01_2342_laptiming-hud-filters/README.md), [2026-10-20](backup/2026-10-20_2331_venues-trackedit-zupt/README.md)). Only the READMEs are tracked; they record what was verified at each point. |

## Hardware

Arduino Due (SAM3X8E) · MPU-9150 IMU · NMEA GPS with 1PPS on D22 · SD on D4
(SPI is the ICSP header only) · SparkFun Qwiic Transparent OLED on Wire1 ·
serial radio on `Serial1`. The USB programming port is the console; `Serial1`
carries telemetry at 115200. Full pin map in
[hardware-reference.md](hardware-reference.md).

## Firmware — `tsl_daq_tlm_hud.ino`

- **Binary on-change telemetry**: a self-describing schema, a 64-bit
  changed-channel bitmap, per-frame sequence number and CRC. 4.4x the channels
  of the old CSV line in the same bandwidth.
- **Reliable delivery**: the ground station requests missed frames with
  `FILL a b`; the car serves them from its SD log without starving live data.
- **Phone display**: `Serial3` (D14/D15) feeds an ESP32 Bluetooth relay with its
  own 10 Hz stream, including everything the HUD shows. The app is in
  [android/](android/README.md).
- **Lap timing on the car**: start/finish crossing with hysteresis, sector
  times, predicted lap, delta to best, a reference lap per venue.
- **A venue per file, and nothing else**: `*.TRK` in `/TRACKS` is the only venue
  source. int16 decimetres, CRC'd, lazy-loaded on arrival.
- **6-state fused estimate** (N/E/V/PSI/BG/BA) at 40 Hz with gated position
  updates, divergence recovery and a zero-speed update.
- **SD download** over the radio, block-acknowledged with a CRC and retries.
  Measured 2.4 kB/s, so a `.TRK` takes seconds and a full session log takes a
  day; the ground station quotes the time before starting one.

## SD card layout

```
/TRACKS/NAME.REF      its reference lap
        NAME.TRK      one venue a file: centreline, start/finish line,
                      sectors and projection window
/CONFIG/CAL.TXT       fusion calibration, written by CAL SAVE, read at boot
        BEST.DAT      for any venue
/LOGS/TLMnnn.CSV      one file a power-up, numbered one past the highest
```

**Reads fall back to the card root; writes never do**, so a card that predates
this layout still boots and simply files new work in the right place. The car
creates the folders itself. Log numbering scans `/LOGS` and the root together,
so a half-migrated card cannot restart at `TLM000`.

**No venues on the card means no lap times**, and the boot banner says so. There
used to be compiled-in venues plus a `TRACKS.TXT` override, and the layering hid
real disagreement: the text file was overriding its own `.TRK` by 7.7 m at one
venue and 0.889° at another, and nothing errored. One file, or a loud failure.

A venue is installed by copying its `.TRK` with a card reader or uploading it
from the Track Editor, which has the car write that same file and read it back
to check the CRC. Both paths give byte-identical files, so `diff` against
`gui/tracks/sd` tests whether a card is current. Moving a file on the card over
the radio is copy-then-delete, capped at 8 MB; big logs come off with a reader.
Design and rationale: [estimator.md](estimator.md) §17.

## Ground station — `gui/`

One window, six tabs: **Live Telemetry** (40 Hz plots, uptime or
distance-into-lap axis, reference-lap overlay, offline map), **Device** (SD
browser: browse, rename, move, delete, and download after an ETA), **Lap
Analysis** (arc-length lap and sector times), **Track Editor** (trace, correct
or delete a centreline; writes the json master and the card file together),
**Estimator Setup** (a 24-state INS and the car's 6-state replayed over one log
against raw GPS) and **Rocket Telemetry** (the same plots and map for the
`tsl_daq_model_rocket` ground station, on its own serial port, no laps).

`python gui/telemetry_gui.py` (packages in `gui/requirements.txt`), or build a
Windows bundle with `gui/build_exe.ps1`. All data lives in one directory beside
the code; `TSL_DAQ_DATA` relocates it. Nothing is written to a per-user profile.

## Build and flash

```
git clone --recurse-submodules <url>   # the three vendored libraries are submodules
.\build.ps1                # configure and build
.\build.ps1 -Flash         # and flash to -Port (default COM10)
.\build.ps1 -Reconfigure   # throw the build tree away first
```

`toolchain/` (cmake, ninja, ARM GNU toolchain, bossac) is **not in git**; restore
it from [toolchain.md](toolchain.md) before the first build. Only the pinned
cmake is accepted, because when a substitute once came in from the machine
`PATH` nothing broke and nothing warned. `-DTSL_ALLOW_ANY_CMAKE=ON` overrides.

**Never pass `-R` to bossac**: it wedges this board while the flash log still
says "Verify successful". Reset once after flashing. A flash is confirmed by the
boot banner on the programming port, never by the flash log.

## License

GPL-3.0-or-later; see [LICENSE](LICENSE). The firmware links the GPL-3.0 `SD`
library and the LGPL Arduino core, which is why. Third-party licences are listed
in [NOTICE.md](NOTICE.md).

By T. S. Lui, developed with the help of Claude Code.
