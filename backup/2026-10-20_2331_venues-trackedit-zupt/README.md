# Snapshot: 2026-10-20 23:31 — venues, Track Editor, zero-speed update

Supersedes `2026-10-06_2300_fused-cal-sectors-units`. Two weeks of work sit
between them: a venue per file on the card, map tiles offline, centreline
drawing and correcting, the Track Editor, the Estimator Setup tab, and a
6-state filter that no longer dead-reckons kilometres while the car is parked.

**The firmware source here is NEWER than what is on the car.** See
"Known-unverified" below before flashing anything.

## Verified working when this was taken

**Firmware** (`tsl_daq_tlm_hud.ino`, 7,666 lines)

- **Binary on-change telemetry** over Serial1: a self-describing schema
  (`!CH,...`), a 64-bit changed-channel bitmap, per-frame seq + CRC. 4.4x the
  channel count of the old CSV line in the same bandwidth.
- **Backfill**: the GUI asks `FILL <a> <b>` for frames it missed and the car
  serves them from its SD log at ~10 frames/s so live telemetry keeps
  priority.
- **SD download** over the radio: `LIST` / `GET` / `BLK`, block-acknowledged
  at ~3.5 kB/s. Streaming corrupts; the block protocol does not.
- **Lap timing on the car**: start/finish crossing with hysteresis, sector
  times, `BEST.DAT` tagged by venue NAME, predicted lap, delta to best.
- **A venue per file**: `*.TRK` on the card root, int16 decimetres, CRC'd,
  lazy-loaded on arrival. `TRACK <n>` forces one, `VENUES` lists them.
- **Race control**: single-char pit-wall commands (flags, pit, shutdown) with
  an `!ACK` reply.
- **6-state fused estimate** (N/E/V/PSI/BG/BA) at 40 Hz with `fusePosGatedRun`
  and `fuseForceReinit` for divergence recovery.
- **Driver HUD** on the SparkFun Qwiic Transparent OLED, Wire1, driven from
  `Timer4` — without that timer the display initialises and is never written.

**GUI** (`gui/`, five tabs: Live Telemetry / Device / Lap Analysis / Track
Editor / Estimator Setup)

- **Live tab**: binary-link plotting at 40 Hz, uptime or distance-into-lap X
  axis, reference-lap overplot, live delta, offline map, backfill. On a
  distance axis with a reference selected it now shows **one lap at a time** —
  two traces per plot, the reference and the lap being driven.
- **Lap Analysis**: arc-length lap and sector times, per-channel stacked rows,
  click-anywhere cursor, saved reference laps, offline satellite map.
- **Track Editor**: trace a venue from nothing, drag control points and
  tangents, delete a venue, fetch map tiles, and **one "Save track" button**
  that writes the json master and the `.TRK` card file together.
- **Estimator Setup**: the 24-state error-state INS (`fusion_full.py`) and the
  car's 6-state (`fusion.py`) run over the same log and compared against raw
  GPS, with boot orientation and bias calibration (`boot_cal.py`).
- **One data directory**, beside the code. Nothing goes to `%LOCALAPPDATA%` —
  a per-user copy shadows the shipped file, which actually happened once with
  a corrected Chuckwalla start/finish line. `TSL_DAQ_DATA` relocates the lot
  if the install directory is read-only.
- **Packaged**: `powershell -ExecutionPolicy Bypass -File gui\build_exe.ps1`
  produces `dist\tsl_daq\` and `tsl_daq_win64.zip`. Rebuilt the same day as
  this snapshot and launch-tested.

**Measured, not assumed** — the numbers behind the above are in
`estimator.md` (3,983 lines, included here). The headline one: the 6-state's
position error against raw GPS on TLM019 went from a 4,115 m worst case while
parked to 1.81 m, and its median from 9.24 m to 5.40 m, against the 24-state's
5.12 m.

## Restoring

Copy the files back over the project root and `gui/`, then:

```
cmake --build build
cmake --build build --target flash
```

`cmake` is not on PATH — it is vendored at
`toolchain\cmake-4.4.3-windows-x86_64\bin\cmake.exe`.

**Never add `-R` to bossac.** It leaves this board wedged and unreachable,
recoverable only with a 1200-baud touch. After a flash the board needs one
reset before it runs (open COM10, or power-cycle), and a flash can fail
mid-write (`SAM-BA operation failed`) — just retry it.

Or flash `tsl_daq_tlm_hud.bin` directly. **Read the next section first.**

**A build trap**: comparing two builds of the sketch requires deleting
`build/generated/tsl_daq_tlm_hud.cpp` first. The "Wrapping ... as a C++
translation unit" step does not always re-run while compile and link do, so
both builds compile the same generated file and report byte-identical
sections.

## Known-unverified

- **~~The firmware here is NOT what is on the car.~~ Flashed 2026-10-21** - the car now runs exactly this source. What follows was true when the snapshot was taken. `fuseZeroSpeed()` — the
  zero-speed update, with its anchor-circle stillness detector — was added and
  built on 2026-10-20 and deliberately **not flashed**. `tsl_daq_tlm_hud.bin`
  in this folder is built FROM this source, so it contains it. The car is
  still running the previous build. **(Flashed 2026-10-21: no longer
  true. Still unverified is the ZUPT update ever ARMING - that needs a
  GPS fix outdoors; `fuseZupt` cannot leave 0 indoors.)**
- **~~Only 4 of the 8 `.TRK` files are on the SD card root, which is why the
  car's `VENUES` reports 4.~~ Measured 2026-10-21 and both halves were
  wrong.** The card root holds **nine** `*.TRK`; `VENUES` answers with nine
  venues, every one `source=file`. The 4 in the boot banner is the line
  count of `TRACKS.TXT`, a different table - the banner prints both
  (`Venues: 4 from TRACKS.TXT, 9 in the table`). The ninth is **not** a
  venue: `ZZANCH.TRK`, a throwaway from `scratchpad/trk_anchor_test.py`,
  reached the card before that test's cleanup was fixed, and the car loaded
  it as slot 8 `zz_anchor`. **Deleted from the card root 2026-10-21**; the
  card and `gui/tracks/sd` now agree - eight venues, every one
  `source=file`.
- The firmware's `.TRK` **CRC-rejection branch has never been exercised**.
- The divergence lockout re-anchors on whatever fix is in front of it, so a
  corrupt position stream can re-initialise onto a bad fix. TLM016 has 2,100
  of 32,346 fixes implying over 134 mph of travel in position only. Screened
  in the car by the lap engine's `lapBadFix`, and nowhere else.
- `laptiming.project()` never judges a match by how far it landed from the
  centreline; `estimator_tab` picks a venue by median distance alone and
  ignores direction.
- Two test failures that predate this snapshot and are unrelated to it:
  `cl_edit_test2.py` misses its 0.40 m chord tolerance on the testbed venue by
  0.055 m, and `ref_lap_test.py` wants a fixture
  (`gui/reference_laps/testbed_round2_lap4.json`) that does not exist.

## What is included that the distributed build excludes

**Working files**: `tracks/chuckwalla.json.preedit`,
`tracks/chuckwalla_rev.json.preedit`, `tracks/sonoma_cw.json.deleted` and
`tracks/sd/SONOMACW.TRK.deleted`. A `.deleted` venue is kept beside the
original ON PURPOSE so it can be renamed back, so a backup that drops it
defeats the point of keeping it. The PyInstaller spec skips them, which is
also right — shipping a venue someone deliberately deleted into everyone
else's build is the failure that rule exists to stop.


`tsl_daq_tlm_hud.ino.bak` is here because it is in the live tree: the
pre-rewrite sketch from 2026-09-29, 27 KB against the current 332 KB. It is
history, not an alternative - restore `tsl_daq_tlm_hud.ino`.

## The three vendored libraries this does NOT copy

`CMakeLists.txt` points straight at `third_party/<lib>`; nothing fetches them,
so a restore needs them back in place. Three are upstream git checkouts and
are recorded here rather than copied - `ArduinoCore-sam` alone is 287 MB,
almost all of it CMSIS html documentation, and copying a vendor tree with its
own history into a source backup is not a backup of anything.

```
third_party/ArduinoCore-sam   https://github.com/arduino/ArduinoCore-sam        790ff2c852bf
third_party/DueTimer          https://github.com/ivanseidel/DueTimer            1ac2e5da9620
third_party/SD                https://github.com/arduino-libraries/SD           32f14bd592b4
```

Clone each into `third_party/` and check out that commit. **`SD` is used as
`third_party/SD/src`**, not the repository root.

`I2Cdev`, `MPU9150` and `WiseChipHUD` are NOT clones - hand-placed sources
with local edits - so they ARE copied here in full.

If you would rather the snapshot not depend on GitHub still having these,
say so and they can be copied in; it costs 288 MB.

## Not included

- `gui/tiles/` — 8,705 files, 152 MB of fetched map tiles. Regenerable with
  `fetch_tiles.py`, and a copy ships inside `gui/tsl_daq_win64.zip`.
- `gui/sample_logs/` — 148 MB of real session data (TLM001-TLM019 and the
  bench logs). Every measurement in `estimator.md` comes from these, so they
  are worth their own backup; they are just not source.
- `third_party/ArduinoCore-sam`, `DueTimer`, `SD` — see the section above.
- `build/`, `gui/dist/`, `gui/build/`, `toolchain/`, `__pycache__` — all
  derived or vendored. The two firmware artifacts worth keeping,
  `tsl_daq_tlm_hud.bin` and `.elf`, are copied into the root of this folder.
