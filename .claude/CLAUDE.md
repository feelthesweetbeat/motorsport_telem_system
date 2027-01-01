# Project notes for Claude Code

Arduino Due telemetry, lap timing and state estimation for a track car, with a
PyQt ground station in `gui/`. See `README.md` for the overview.

## Always loaded

@../hardware-reference.md
@../toolchain.md

## Read when the task needs it (not loaded)

- `README.md` - overview: firmware features, SD card layout, the ground
  station's tabs, build and flash. Under 1000 words by rule.
- `architecture.md` - signal chain, rates, **measured** performance, RF link
  budget, gap assessment. Read before any claim about throughput or range.
- `telemetry-framing.md` - the radio wire format: binary frame layout, CRC,
  schema handshake, on-change/keyframes/stride, backfill, flags and pit calls. Change it
  with any change to `binEncode`, the flags or the schema lines.
- `phone-link.md` - the planned message format between the ESP32 and the app for a
  car without the Due. A design; neither end is built.
- `lap-counting.md` - the exact rules for counting a lap and for letting one be
  a best. Read before touching `lapEngine` or `start_line_events`; the car, the
  GUI and the app (`LapEngine.kt`) must follow the same ones, so change all together.
- `estimator.md` - ~41k words: frames, sign conventions, state vectors,
  calibration, lap timing, the card layout. Never read it whole; search the
  heading you need. If you change a frame or a sign, change it here first.
- `estimator_car.md` (the Due, `fuse...`), `estimator_gui.md` (`fusion_full.py`),
  `estimator_phone.md` (`Ins.kt`) - each filter's states, starting uncertainties and
  equations. Under 2000 words each by rule; change them with the filter.
- `NOTICE.md` - the licence statement and every third-party component's
  licence. Read before adding a dependency or vendoring code.
- `.claude/decisions.md` - key decisions with reasons and status, newest first. Read
  before reversing or re-litigating a design choice. When the user makes a key
  decision (for example removing the HUD code), add an entry; never delete one,
  mark it superseded.
- `.claude/journal.md` - what was done each day, newest first, 100 words per entry at
  most. Add or extend today's entry when a work session ends.
- `backup/*/README.md` - dated source snapshots (2026-09-30, 2026-10-01,
  2026-10-20); each records what was verified at that point, and the
  2026-10-20 one holds the vendored libraries' pinned commits. The snapshot
  source itself is not tracked.

## Rules that are easy to get wrong

Hardware
- **Never pass `-R` to bossac.** It wedges the board while the log still says
  "Verify successful".
- **Never open the programming port at 1200 baud** except through the flash
  target; it wipes flash and clears the boot fuse.
- **Due SPI is the 6-pin ICSP header only** (74/75/76), not pins 11/12/13.
- A flash is confirmed by the boot banner on the programming port (COM10), not
  by the flash log. Telemetry (`Serial1`) is on COM11 and carries no boot text.

Build
- Configure only with the cmake under `toolchain/`; use `.\build.ps1`, never a
  bare `cmake` from PATH. Use the pinned Python 3.11 by full path, not whatever
  `python` resolves to.
- `toolchain/` may be a folder junction to tools shared with other projects:
  never delete through it recursively, that deletes the real tools.
- Do not rebuild the GUI executable (`gui/build_exe.ps1`) unless asked.

Data and privacy
- All app data lives in the ONE directory in `gui/paths.py`. Never use
  `%LOCALAPPDATA%` or any per-user directory, and never save changes to a copy
  somewhere else: files the user has corrected here are the master.
- The `testbed` venue is a private location. Its tracks, reference laps and
  tiles are gitignored; never commit them or write its coordinates into code,
  docs or examples (the examples use Laguna Seca).
- Never put machine-specific paths, account names or the NAS name in anything
  committed.

Style and scope
- Never prefix a display unit (no mg/km/ks); `units.py` chooses the unit.
- Keep `README.md` under 1000 words; mechanism belongs in `estimator.md`.
- Never use RaceCapture; it is dead. No free-text command box in the GUI.
- Patch scripts are not tests: they rewrite source and exit 0.

## Licence

GPL-3.0-or-later (`LICENSE`, `NOTICE.md`). New source files get the header the
others carry: copyright, the Claude Code credit line, and the SPDX tag.
