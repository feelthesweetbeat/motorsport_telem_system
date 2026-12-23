# SD library, vendored and patched

Copied from [arduino-libraries/SD](https://github.com/arduino-libraries/SD) at
commit `32f14bd592b4af168a5bf165cccdf63b13031d96` (version 1.3.0) on
2026-12-20. It was a git submodule until then; it is plain source now because
the firmware depends on a local patch. GPL-3.0-or-later, see `LICENSE.txt`.

Kept: `src/`, `LICENSE.txt`, `library.properties`, `README.adoc`,
`keywords.txt`. Dropped: `examples/`, `docs/`, `.github/`, `.codespellrc`.

## The patch: lazy busy

An SD card held busy for 120-135 ms after a block write about once a minute
(its housekeeping). Upstream `writeBlock()` waits for that inside the write,
which blocked the firmware's `loop()` and cost telemetry frames.

- `Sd2Card::setLazyBusy(on)`: when on, `writeBlock()` returns once the card has
  accepted the block and skips the post-write busy wait and its CMD13 status
  check. The wait moves to the start of the next command (`cardCommand`, which
  then allows the full `SD_WRITE_TIMEOUT` instead of 300 ms).
- `SDClass::cardBusy()`: true while the card is still programming.
- `SDClass::lazyWrites(on)`: sets the mode; call after `begin()`.

Off by default, so the library behaves as upstream unless the mode is turned on.
The firmware turns it on in `sdBegin()` and only touches the card when
`cardBusy()` is false (the log queue in `tsl_daq_tlm_hud.ino`).

Cost: a write error the card reports only in CMD13 after programming is no
longer seen at the write that caused it.

## The patch: stepped sync and early allocation (2026-12-22)

- `File::syncStep()`: `flush()` one card write at a time. Call it only while
  `cardBusy()` is false; 1 = call again, 0 = synced, -1 = error. The FAT mirror
  is written before the main copy and the cache stays dirty between the two, so
  other card access between steps is safe.
- `File::reserveFirst()`: allocates an empty file's first cluster at once, so
  the search for free space does not happen inside the first write.

Changed code is marked `tsl_daq patch` in `src/SD.h`, `src/File.cpp`, and
`src/utility/`: `Sd2Card.h`, `Sd2Card.cpp`, `SdFat.h`, `SdFile.cpp`,
`SdVolume.cpp`.
