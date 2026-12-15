# Snapshot: 2026-09-30 15:15 — pre lap-timing work

Known-good state of the whole system, taken before starting arc-length lap
segmentation / predictive timing. Everything here was **verified on hardware**,
not just compiled.

## What was working when this was taken

- **Telemetry**: 40 Hz legacy CSV (`USE_RCP 0`) out `Serial1` → XBee → COM11.
  Confirmed 240 lines / 6 s.
- **GPS**: real fix, signed decimal degrees, PPS-disciplined clock (`clkSync=1`).
  No spoof — `grep -i spoof` returns nothing.
- **IMU**: DMP running, `whoami=0x34`, real accel and magnetometer
  (`accel=-67,-12,4428` ≈ 1 g on Z against the measured 4421 LSB/g).
- **SD logging**: active, files `TLM0nn.CSV`.
- **Race control**: `G`/`Y`/`R` flags, `P`/`C` pit request, `X` shutdown, each
  answered with `!ACK,<cmd>,flag=<F>,pit=<0|1>`. All verified over the radio
  link; unknown characters correctly ignored.
- **GUI**: GPU rendering via OpenGL (~5 ms/frame), offline satellite map,
  Race Control panel that tracks the car's ACKed state.

## Files

| file | notes |
|------|-------|
| `tsl_daq_tlm_hud.ino` | firmware source |
| `rcp.h` | RaceCapture responder (unused while `USE_RCP 0`) |
| `CMakeLists.txt` | build + flash target. **Flash target has no `-R`** — see below |
| `tsl_daq_tlm_hud.bin` | the exact binary flashed and verified on the board |
| `tsl_daq_tlm_hud.elf` | same build, with symbols, for debugging |
| `gui/*.py`, `gui/requirements.txt` | GUI at the matching revision |

Not copied: `gui/tiles/` and `gui/map.png` (bulky, regenerable with
`fetch_tiles.py`), and `build/` intermediates.

## Restoring

Copy the files back over the project root and `gui/`, then:

```
cmake --build build
cmake --build build --target flash
```

Or flash `tsl_daq_tlm_hud.bin` directly without rebuilding — it is the verified
binary.

**After flashing, the board needs one reset before it runs**: open COM10 (any
baud except 1200) or power-cycle it. This is expected. Do **not** "fix" it by
adding `-R` to the bossac command — `-R` leaves this board wedged and
unreachable, recoverable only with a 1200-baud touch. The CMakeLists comment has
the A/B test results.
