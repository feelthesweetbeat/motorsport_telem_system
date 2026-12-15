# Snapshot: 2026-10-01 23:42 — lap timing, HUD, filtering

Everything below was **verified on hardware or against the real logged session**,
not merely compiled. Supersedes `2026-09-30_1515_pre-laptiming`.

## Verified working when this was taken

**Firmware** (`tsl_daq_tlm_hud.ino`, flashed and confirmed)
- 40 Hz CSV telemetry, **23 fields** (22 commas) — `fixQual` and `numSats` appended.
- **Speed is mph** everywhere (CSV, HUD, RCP) via `KNOTS_TO_MPH`. This changed the
  units of CSV field 7; the old MATLAB-compatibility constraint was explicitly
  dropped by the user, so **do not revert it**.
- **NMEA checksum validation** — a corrupt sentence is dropped and
  `gpsBadChecksums` increments. It deliberately does **not** suppress the
  telemetry frame: the IMU/encoder/RPM are uncorrelated with GPS and are why the
  box runs at 40 Hz at all. Verified `nmeaBad=0` against the real receiver, i.e.
  no false rejection.
- **Driver HUD** (SparkFun Qwiic Transparent OLED, LCD-15079) on **Wire1
  (SDA1/SCL1)**, 0x30/0x31, 3.3 V. Flag steady on yellow, blinking 2 Hz on red,
  call icon steady + radar gun blinking on pit, speed and lap number on the
  segment fields. `Timer4` drives the 10 Hz HUD loop — **without it the display
  initialises fine and is never written to.**
- **On-car lap counting** from the start/finish line only (no centreline needed),
  settable over the radio with `SF <lat> <lon> <heading>`. Not yet seen counting
  a real lap.
- **SD**: write failures now stop logging loudly instead of silently recording
  nothing; log names continue from the **highest** existing number.

**GUI** (`gui/`)
- One window, three tabs: Live Telemetry / SD Card / Lap Analysis. No startup
  mode dialog.
- Lap Analysis: stacked per-channel rows, delta pinned last, click-anywhere
  cursor with per-row value boxes, offline satellite map of the selected laps,
  X axis defaulting to lap distance.
- `filters.py`: plausibility + teleport + half-fix tests, **Hampel on by
  default**, zero-phase low-pass available.
- Live tab: track selector and **distance-into-lap X axis**, reference-lap
  overplot.

## Restoring

Copy the files back over the project root and `gui/`, restore
`third_party/WiseChipHUD/`, then:

```
cmake --build build
cmake --build build --target flash
```

Or flash `tsl_daq_tlm_hud.bin` directly — it is the verified binary.

**After flashing, the board needs one reset before it runs** (open COM10, or
power-cycle). Do **not** "fix" that by adding `-R` to bossac: `-R` leaves this
board wedged and unreachable, recoverable only with a 1200-baud touch. A flash
can also fail mid-write (`SAM-BA operation failed`) — just retry it.

## Not included

`gui/tiles/` (~3500 map tiles) and `gui/map.png`, both regenerable with
`fetch_tiles.py`; `gui/sample_logs/` (the real session plus ~160 MB of bench
logs). Track centrelines and reference laps ARE included — they are small and
costly to recreate.

## Known-unverified

- Lap counting has never seen a real lap crossing.
- mph scaling unconfirmed against a moving GPS (stationary when flashed).
- `GYRO_LSB_PER_DPS = 131` looks wrong: filtered gyroZ peaks imply ~1.4 °/s
  through a street corner, which is implausibly low. Magnetometer scale is
  likewise unverified.
