# Journal

What was accomplished each day, newest first. One entry per day, **100 words
or fewer**. Key decisions, with their reasons, go in
[decisions.md](decisions.md); this is only the record of the work.

Entries before 2026-12-09 were reconstructed from dated notes, snapshot
READMEs and the dated sections of `estimator.md`, so they are summaries of
the day's main result, not complete logs.

---

## 2027-01-01

Lap Analysis and the Track Editor open the phone app's logs and time laps from its filter, logged at 100 Hz in place of the raw IMU. Three Chuckwalla logs replayed give the car's 19 laps within 0.05 s.

App 0.35 on a drive: the filter never started, the GPS's speed being too noisy. App 0.36 finds north from velocities, and takes flags, pit calls and log start/stop through the ESP32 (PC-tested only). In 0.37 calibration waits for Dash. Driven: live after 72 s, good to the end, until the phone was moved while driving, which it does not notice.

## 2026-12-31

App 0.31: the phone's accelerometer and gyro are read at 200 Hz and averaged to 100 by trapezoidal integration, against aliasing. First drive log from it: sensors steady at 198.5 Hz, but the phone lost its GPS satellites after a minute (cause unknown); the filter never started.

App 0.32: satellite strength, GPS receiver gain and battery in the phone log and on Details, to tell interference from a blocked sky; battery % beside Back. Not yet tried on a phone.

The car's and ground station's filters got their own short documents. The ground station's cannot recover once lost: not fixed.

## 2026-12-30

App 0.28: the phone's filter learns how good each phone's GPS and IMU are, and how late its fixes, and keeps it for the next drive. Replayed on five car drives altered to act as six kinds of phone, and on the Pixel log: better position between fixes, lap times much the same. Found and fixed: one spoiled GPS height could ruin the filter. Not yet tried on a phone.

App 0.29: start screen split into a car panel and a phone panel.

App 0.30: laps are timed from the filter's position.

## 2026-12-29

App 0.24: new driving screen with a g-meter and grip curve; flags blink. On `dev/phoneSensors`: phone GPS and IMU log, and a g-meter from them. First phone log: GPS 1 Hz.

App 0.27: tracks, reference laps and lap timing on the phone, which uses its own sensors when the car is not sending. A 23-state inertial filter shows laps at the line; the GPS fixes confirm them. All 271 laps in 39 logs match the car's code. Not yet tried on a phone.

Firmware: a reference lap per track, `/TRACKS/<NAME>.REF`; tested on the PC and the car, not yet driven.

## 2026-12-28

Converted the project owner's 2024 Laguna Seca AiM Solo logs (8 runs, GPS only, 4 Hz) to car CSVs and replayed them: the car's lap code counts all 23 laps AiM timed on day two, plus each out lap. Moved the Laguna Seca line 21 m back to the checkered line on satellite imagery and put it on the car's card. AiM's line is 121 m earlier; with ours moved there, laps agree within 0.07 s. Fixed the Track Editor's upload, which cut names to 11 characters and so added a second venue instead of replacing; tested on the car.

## 2026-12-27

Pulled TLM043 (`testbed_rev`) over the radio: two laps were missed, crossed at 1.5 mph. Replaying all logs also showed parked noise making false laps, two of which had become the reference. New rules on the car and in the GUI: count any crossing after 100 m away both ways, but only a full lap crossed at 5 mph or more can be a best; wrong track detections correct themselves. Every real lap is counted in the replays (`lap-counting.md`). Flashed, boots cleanly; not yet driven.

## 2026-12-26

The app's shutdown became Stop / Start logging (0.12), sharing the pit's `LOG 0` / `LOG 1`. Stopping closes the log, writes any pending best lap and waits for the card; it no longer puts the IMU to sleep. Flashed; `LOG 0` / `LOG 1` checked over the radio: starting holds the loop 249 ms, filters and biases carry on. Not yet tried from a phone.

## 2026-12-25

App 0.10: **New session** and **Shut down car** on the start screen, each confirmed by a tap and by the car. Firmware: `NEWSESSION` and `SHUTDOWN` on `Serial3`, and a `!CAR` state line. A shutdown now also ends an SD download, which used to restart the logging afterwards. Tested on the PC and flashed (the first try failed to sync with the bootloader; the second verified and boots cleanly). Not yet tried from a phone.

## 2026-12-24

The car sends the detected track's name to the phone once a second (`!TRACK` on `Serial3`); the app shows it in the status line. Also a `!SECT` line with sector times, reference, session best and optimal: app 0.9 shows them in the PIT box while there is no call, and the running lap time under the last lap. Tested on the PC and flashed; boots cleanly. Not yet tried on a phone or driven.

## 2026-12-23

Android app confirmed live on Android 17 and 13; new dash approved (0.5). Telemetry then froze 1.5 s every 2 s: the HUD's bus had stopped answering. HUD writes now give up after 1 ms; the HUD was then unplugged and compiled out. Dash blanks are on the Bluetooth side, cause open; app 0.7 logs them. Two drives logged, no GPS drops. The silent GPS is a boot failure: powered with the Due it failed 13 of 16 times, powered after it 2 of 24; permanent fix to do. Lap Analysis maps the whole log, laps or not.

## 2026-12-22

Removed the SD stalls: the log syncs every 10 s, one write per loop pass; free space is found at startup. Soaked 2.6 h. The GPS had been silent since 2026-12-20; a USB replug revived it, cause unknown, and car and GUI now report it. GPS bytes are collected by interrupt. Card backfill is ~50 frames/s with a fix. Not fixed: the HUD can freeze the loop just after boot (39 s once, 1 in 140 on test). Android: toolchain, Kotlin decoder matching Python, app with all HUD data over its own `Serial3` stream; not yet tried on the car.

## 2026-12-21

Pushed the 2026-12-20 work. Backfill was bound by its 5 000 B/s budget; replay now never blocks the UART, giving 92 frames/s from the card at the new 7 000 default. The LPX link drops frames from 9 000 up. Traced the IMU stalls: read through `Wire`, the MPU held SDA low 5-11 times an hour, freezing the loop. Its run-time reads are now bit-banged; `Wire` stays for configuration and the HUD. A 2 h soak: no lock-ups or IMU stalls, 39 refused transfers recovered by a retry. Root cause inside `Wire` not traced; not yet driven.

## 2026-12-20

Traced the relay soak's once-a-minute stall to SD card housekeeping (120-135 ms busy) blocking the loop. Added an 8 kB RAM log queue and a lazy-busy SD library patch, now vendored. No SD stalls since. Read-back found and fixed three faults: downloads cut at the last synced block, a backfill index frozen after 54 min (now a moving window), and over-strict busy checks; card backfill 54 frames/s, newest gap first. Fixed the Radios panel saving the pit radio in API mode; the GUI repairs it on connect. IMU I2C wedges (~0.8 s) remain.

## 2026-12-17

Slimmed the radio for walled tracks: selectable rate (default 10 Hz), 25 of 47 channels on air (all still logged at 40 Hz), binary byte-paced backfill. Fixed backfill sending nothing (wrong seq field), unaligned SD reads, and fills overflowing the GPS ring. SD clock swept 4-21 MHz (all clean), set to 12 MHz: card backfill 33 frames/s. Added a 16 kB RAM ring of the last 20 s: 58 frames/s, 5.8 s of driving per second (0.25 before), works with logging off. GUI explains refused backfills; Device tab button renamed.

## 2026-12-15 to 2026-12-16

Fitted the LPX 900 pair (200 kb/s, unicast, 115200) and built the Device tab's Radios panel: read/configure both radios over the air and a 64-channel noise scan, with a firmware `QUIET` command. Recorded the SparkFun Venus GPS's datasheet figures and breakout pinout, corrected the antennas to RP-SMA, and removed duplicate lap channels from the live list.

## 2026-12-14

Published the project. Wrote `.gitignore` (about 4.1 GB of 4.2 GB excluded), linked three vendored libraries as submodules at pinned commits, and pushed to GitHub. Purged the private testbed venue from history and swapped home coordinates for Laguna Seca in examples. Added the GPL-3.0-or-later `LICENSE`, `NOTICE.md`, author headers on 33 source files, `toolchain.md`, `CLAUDE.md`, `decisions.md` and this journal. Added the LPX 900 pinout from Digi's user guide and a full Due pin map; moved `hardware-reference.md` to the root. Confirmed the NAS name never reached GitHub.

## 2026-12-11

Researched connecting the XBee LPX 900 to a PC. Digi's public pages had no pin table. Established that the LPX has no USB (UART and SPI only), so a PC link needs a USB-UART carrier board.

## 2026-12-10

Created the git repository and a first `.gitignore`, unstaging ten files a partial `git add` had already staged. Found three vendored libraries are nested git repositories that git would skip.

## 2026-12-09

Mirrored the binary telemetry byte for byte to `Serial3` for an ESP32 Bluetooth bridge, and added a separate phone command path accepting only `SCHEMA`. Flashed and verified Serial1 unchanged: zero CRC failures across 2,384 frames, no frames lost, keyframe still exactly 134 bytes. Confirmed the installed MSVC cannot affect the build (byte-identical binary). Corrected the docs: the boot banner appears on COM10, not COM11.

## 2026-11-29

Updated `architecture.md` and `hardware-reference.md`: the XBee LPX 900 radios and the ESP32 Bluetooth board recorded as on order, with link budget and RF range analysis.

## 2026-11-13

Declared RaceCapture dead and deleted its code (832 bytes of SRAM freed). Added the guard that refuses to configure the firmware with any cmake outside `toolchain/`, after the 2026-11-01 MSYS2 PATH incident.

## 2026-11-11

Recorded a 257-line session from the model-rocket ground station using the GUI's Rocket Telemetry tab.

## 2026-11-02

Documented the byte-transparent serial rule: every port opens through `open_port()`, because a flag that rewrites bytes corrupts binary frames in a way that looks exactly like a weak radio link.

## 2026-11-01

Made `/TRACKS/*.TRK` the only venue source, deleting the compiled table, `TRACKS.TXT` and `TRACK.DAT` and 39.8 kB of flash. Grouped the SD card into `/TRACKS`, `/CONFIG` and `/LOGS` with reads falling back to the root. Raised the README cap from 400 to 1000 words. MSYS2 installed itself onto the machine PATH and silently took over the cmake used for the build.

## 2026-10-21

Documented how dated source snapshots are taken in `backup/`: a folder copy with a README, and the pinned commits of the three vendored clones.

## 2026-10-20

Fixed the 6-state filter dead-reckoning kilometres while parked (4,115 m of error on TLM019): one gate counter was shared by three measurements and there was no zero-speed update. Ported the zero-speed update to the car using a fix-displacement stillness test. The Live tab now shows one lap against the reference. Took the venues/Track Editor/ZUPT snapshot.

## 2026-10-19

Found the Estimator tab was measuring its own frame, not the filter: the no-fix sentinel skewed the origin 5.92 m. Fixed it. Added offline satellite tiles saved per venue from the Track Editor. Found the suite guard missed 34 patch scripts.

## 2026-10-18

Built the Track Editor's centreline tools: trace a venue from nothing, drag control points and tangents, or delete a bad one.

## 2026-10-17

Changed lap timing to layers: receiver first, fused estimate second, recovering after a failure. Added four new venues from OpenStreetMap, and began a venue per file on the card.

## 2026-10-16

A patch script was wrongly added to a regression suite and ran six times, growing the sketch from 269,674 to 319,014 bytes while printing PASS. Recovered, and recorded the rule that patch scripts are not tests. Added lap distance from the line and an interpolated delta.

## 2026-10-15

Added startup orientation and bias calibration (`boot_cal.py`). Measured the mount at about 60 degrees and found the car's first motion on TLM019 was in reverse. This fixed a fused speed that had reached 24,611 mph.

## 2026-10-13

Documented the start/finish line: `headingDeg` is the direction of travel, and past 90 degrees of error it fails silently. Chuckwalla had shipped 97 degrees out. The Track Editor now seeds the line from a log and verifies it.

## 2026-10-06

Introduced one display-unit table applied at draw time, so mph, degrees and g no longer share an axis in different units. Took the fused calibration/sectors/units snapshot.

## 2026-10-02

Built binary on-change telemetry (4.4x less bandwidth measured), per-frame sequence and CRC, and SD-backed backfill of missed frames. First PyInstaller build of the GUI (247 MB); asked not to rebuild it unprompted.

## 2026-10-01

Took the snapshot after lap timing, HUD and filtering. Telemetry became 23 fields, speed went to mph everywhere, and NMEA sentences with bad checksums are now dropped.

## 2026-09-30

Custom PyQtGraph live GUI working smoothly at 40 Hz, replacing the RaceCapture route. Added the pit-wall command channel and SD download over the radio. A/B tested bossac `-R` twice: it wedges the board. Took the pre-lap-timing snapshot.

## 2026-09-28

Verified the Arduino working as a RaceCapture device on hardware. The app opened ports at 9600 baud, which forced the radios down from 115200 temporarily.

## 2026-09-16

Decided to port `tsl_daq_tlm_hud.ino` (not the older 2018 sketch) to a CMake build with the libraries vendored and no Arduino IDE.
