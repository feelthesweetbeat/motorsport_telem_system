# Android telemetry viewer

A bare-bones phone display for the car's telemetry, over the ESP32 Bluetooth
relay. [PLAN.md](PLAN.md) has the scope and phases;
[../telemetry-framing.md](../telemetry-framing.md) is the wire format.

**Status, 2026-12-22:** version 0.3 shows everything the driver HUD shows, as
text, and connects to the car through the relay. Version 0.2 (demo only) ran on
Android 17. On 2026-12-23 the project owner confirmed 0.3 connecting and working
with the new firmware on the bench, on Android 17 and on Android 13 (Samsung
Galaxy A32 5G). Not yet done: a drive, a long run,
and measured reconnect times.

Version 0.5 (2026-12-23) adds the start screen and the landscape dash; the
project owner approved its look on a phone.

App id `org.tslmotorsport.btDash` (permanent; a new id would be a separate
app), shown as "TSL BT Dash", Android 8 (API 26) and newer.

## Build and test

```powershell
.\android\build.ps1                  # decoder tests, cross-check with the GUI's decoder, lint, APK
.\android\build.ps1 <gradle task>    # anything else
.\android\build.ps1 --stop           # end Gradle's background process
```

The APK is `android/app/build/outputs/apk/debug/app-debug.apk`. Copy it to the
phone and open it, or, with USB debugging on, run
`android\toolchain\sdk\platform-tools\adb.exe install -r <apk>`.

If the phone only says "App not installed", Google Play Protect may be blocking
it: turn off **Scan apps with Play Protect** (Play Store, profile picture, Play
Protect, gear icon), install, then turn it back on. Seen with 0.3 on a Samsung
Galaxy A32 5G, Android 13 (2026-12-23).

The cross-check needs the Python that runs the GUI (`-Python <path>` if it is
not in the usual place).

| File | What it is |
|---|---|
| `decoder/src/main/.../Decoder.kt` | the decoder; no Android imports |
| `decoder/src/test/.../Vectors.kt` | fixed vectors, including the worked example in the framing doc |
| `decoder/src/main/.../DriverView.kt` | what the HUD shows, as text lines |
| `decoder/src/main/.../Dash.kt` | what the driving screen shows; `DashPainter.kt` in `app/` draws it |
| `decoder/src/main/.../PhoneCal.kt` | the car's calibration for the phone's sensors; `PhoneGMeter.kt` in `app/` feeds it |
| `decoder/src/main/.../LapEngine.kt` | the car's lap timing; `PhoneLaps.kt` in `app/` feeds it |
| `decoder/src/main/.../Ins.kt` | position from the phone's IMU, corrected by its GPS (`estimator_phone.md`) |
| `decoder/src/main/.../SensorMeans.kt` | the phone's IMU, 200 Hz averaged to 100 against aliasing |
| `decoder/src/main/.../Tuning.kt` | how good this phone's GPS and IMU are, learned while driving and kept |
| `decoder/src/main/.../PhoneTimer.kt` | laps from the car's position, else `Ins`, else `FixCurve` |
| `decoder/src/main/.../FixCurve.kt` | the path between the fixes of the phone's slow GPS |
| `decoder/src/main/.../TrackFile.kt`, `RefLap.kt` | the car's track files and the reference laps; `TrackFolder.kt` in `app/` reads and saves them |
| `decoder/src/main/.../GpsSignal.kt` | satellite strength, receiver gain and battery, for Details and the log; `PhoneSignal.kt` in `app/` feeds it |
| `decoder/src/main/.../PhoneLog.kt` | the phone log's lines; `PhoneRecorder.kt` in `app/` feeds it |
| `decoder/src/main/.../PhoneSensors.kt` | what the phone sensor screen shows; `SensorView.kt` and `SensorPainter.kt` in `app/` |
| `decoder/src/main/.../Demo.kt` | the synthetic car behind the Demo button |
| `app/` | the app: one activity, no libraries |
| `crosscheck.py`, `Crosscheck.kt` | a random stream decoded by Python and Kotlin, every value compared bit for bit |

The cross-check reads the channel table from the sketch, so it follows the
firmware. On 2026-12-22 every value matched.

The Kotlin is stricter than the Python on purpose. It refuses a schema with a
line missing (a lost `!CH` line shifts every value after it) and any frame that
does not exactly fit the schema.

## Using it

Pair the relay (`tslMotorsport_BT_Dash`) in Android's settings, then tap
**Device** and pick it; the dash opens. The app reconnects by itself after a
dropout and when it is reopened; **Disconnect** ends that. The screen stays on
while there is a source. **Back** returns to the start screen: the car stays
connected, the demo ends.

The start screen has **Dash**, **Details** and **Demo** on top, and under them one panel for the
car and one for the phone, each with its own status.

*Car* (needs firmware from 2026-12-25): **Device**, **Disconnect** and the buttons below. Under the
link status it shows whether the car is logging, and to which file. New session and
Stop ask first; all report done only once the car confirms:

| Button | Does |
|---|---|
| New session | a new log file; clears the session's best lap, best sectors and optimal. Also starts logging if it was stopped. Use it parked: the car stops recording for a few seconds |
| Stop logging / Start logging | stop closes the log, so the power can be cut without damaging it, and everything else keeps running; start opens a new file and keeps the session's bests |

*Phone*: **Tracks**, **Recalibrate**, the phone log's switch, and a **New session** that clears only the
phone's laps and grip curve. The car's New session clears the phone's too.

**Tracks** picks the folder on the phone that holds the track files: copy `TRACKS` from
the car's SD card, or the files `gui/export_trk.py` writes, into a folder on the phone and
choose it once (Android does not allow `Download` itself, only a folder inside it). The button then lists every track with its length and reference lap,
and any file it could not use, with the reason. None come with the app.

Each track's reference lap is kept beside its file: `LAGSECCW.TRK`, `LAGSECCW_refLap.csv`.
If there is none, the car's `LAGSECCW.REF` is used when it was copied along.

**Where the data comes from.** There is nothing to switch: what the car sends is used, and
the phone's own sensors fill in for what it does not.

| On the dash | Car sending | Car there, but its GPS has no fix | No car, or nothing for 1 s |
|---|---|---|---|
| Track, laps, sectors, delta, reference | car | phone | phone |
| CAL box and g-meter | car | car | phone |
| Flag, pit call | car | car | blank; from the pit directly if the ESP32 is there without the Due (`phone-link.md`) |

The status line says **PHONE LAPS** (then what its filter needs: **PARK 5 S**, **FINDING NORTH**, or **LIVE**) and **PHONE G** (or **PHONE G, NO GPS**) while they are the
phone's. It needs the precise Location permission, asked for when the dash first opens.

*Laps on the phone* follow the car's rules (`lap-counting.md`) and need **Tracks**.

- They are always timed, from the car's position while it sends one, else from the phone's GPS,
  so nothing is lost when the car goes quiet. The lap number counts from when the app was
  started and can differ from the car's.
- The first clean lap at a track without a reference becomes it, then any faster one. Sending
  one from the pit goes to the car only, so far.
- A phone's GPS gives one fix a second. In between, the phone's accelerometer and gyro carry the
  position on (`Ins.kt`), and laps are timed from that filter's position: the lap is final as the
  car crosses the line, and counts for the records and the reference. This needs 5 s parked, then a few seconds of speeding up and turning; the status line then says
  **PHONE LAPS, LIVE**.
- How far to trust the GPS and the sensors, and how late the fixes are, is learned on each phone
  while driving above 11 mph and kept for the next drive (`Tuning.kt`). Allow 15 to 20 minutes of driving on a new phone.
  The phone log's `T` lines show it. Of a simulated delay of 0.2 s it finds about half, more driving hardly helps
  (12 tries, 2027-01-01). Checked on 2026-12-30 on the PC only, with five
  car drives altered to act as six kinds of phone: on the next drive the position between fixes was
  off by 0.30 m typically, against 0.48 m with fixed settings; with a poor GPS (2 m of wander) by
  2.6 m against 2.7. Lap times changed little. Never lost.
- Until the calibration is done, or if the gyro stops, laps come from a curve through the fixes
  on both sides of the line (`FixCurve.kt`), up to a second late.
- **Details** lists the phone's laps, the car's, and those from the phone's GPS alone (*fixes*, only
  to compare) to the thousandth; the phone log has the phone's laps.
- Checked on 2026-12-29 on the PC. With the same fixes as the car's own code, 39 logs: all 271
  laps and their sectors agreed to the millisecond. With 10 fixes a second, as the car sends:
  3 ms off typically, 31 ms at most (55 laps). With one fix a second, from five drives,
  against 20 a second, checked again on 2026-12-30 (33 laps, each with three
  choices of which fixes the phone gets; none missed). This is **agreement with the car's 20 Hz
  GPS, not the error of the lap time**: the phone was given one in 20 of the same fixes, so their
  errors cancel, and the fixes alone look better than they are. Typically and at most:

  | Laps | Filter (used) | Fixes alone |
  |---|---|---|
  | Chuckwalla, line crossed above 80 mph at both ends | 2 ms, 13 ms | 1 ms, 4 ms |
  | Chuckwalla, one end at 13 to 21 mph | 27 ms, 211 ms | 7 ms, 23 ms |
  | Chuckwalla, first lap of a drive | 3 ms, 60 ms | 2 ms, 24 ms |
  | Testbed, 1 to 17 mph | 96 ms, 920 ms | 32 ms, 704 ms |

  A metre is 25 ms at 90 mph and 170 ms at 13 mph. The GPS's own error comes on top, at both
  crossings: at 90 mph about 4 ms a lap from the Venus's 0.12 m scatter, and about 35 ms if it
  drifts by 1 m (an example; the drift is not measured). With noise added to the phone's fixes
  only, Chuckwalla laps were typically 35 to 67 ms off by the filter and 49 to 97 by the
  fixes; neither was better throughout. The real error needs an independent clock, such as a
  track's transponder times.
- Those drives used the car's sensors. The phone's own have not timed a lap yet, but on its one
  log the position a second after a fix was 0.2 m from the next fix along the way typically, 0.8 m for 95 %.

*The g-meter on the phone* needs its own calibration:

- Mount the phone first, any way round. Then, as with the car: parked for 5 s
  (HOLD STILL), then about 50 s of speeding up, braking and turning above 10 mph
  ("accel n% to go"). Steady straight driving does not count.
- It starts with **Dash**, not before, and is kept if the app is left and reopened. Closing
  the app starts it over. So does finding, parked for 5 s, that the phone has been tilted
  by over 10 degrees; that also clears the grip curve. Turning the phone while keeping it
  equally upright is not noticed: press **Recalibrate**.
- Its grip curve is separate from the car's.
- The method is the car's, adapted to one GPS fix a second (`PhoneCal.kt`). Checked on
  2026-12-29 by replaying four logged drives with the car's GPS cut to 1 Hz: forward ended within
  1.6 degrees of the 20 Hz answer with up to 0.3 s of delay in the GPS speed, and
  within 6 with 0.8 s; the first answer was up to 4.3 off. Not yet tried in a car.

**Log phone GPS + IMU** (a switch under the buttons, off at first) records the
phone's own sensors and what its filter makes of them, to find out how well a phone
can time laps by itself. Recording starts when the dash opens (not the demo's) and
ends with **Back** or when the app is left or the screen is switched off; coming back
to the dash starts a new file. The status line says **REC**, or **REC, NO GPS**
without a fix in the last 3 s. It needs the precise Location permission, not the car.

- File: `Download/TSL BT Dash/phone_<date>_<time>.csv` (Android 8 and 9: the app's own folder).
- Holds every GPS fix the phone gives,
  satellite counts and strength, the GPS receiver's gain if the phone gives it, the battery and
  what it is plugged into, the filter's position, speed, angles and accelerations in the car's
  axes (100 times a second while it runs; without GPS for 5 s, all but position and speed), and every frame from the car with its lap times and position.
  The lines are described at the top of the file (`PhoneLog.kt`).
- The ground station's **Lap Analysis** and **Track Editor** open it like a car's log
  (`gui/phone_log.py`), with the usual filters and no estimator of their own. Laps are timed from the
  phone's filter where it ran; elsewhere, and in older logs, from a path filled in between the 1 Hz
  fixes (as `FixCurve.kt`; not over gaps of more than 2.5 s, nor with fixes claimed worse than 25 m).
  `phoneAccLong`, `phoneAccLat` and `phoneAccVert` (curbs) are the filter's, in the car's axes;
  `phoneAccelX` and such, in logs from before 0.34, the raw IMU in the phone's. The car's frames and the phone's own laps in the file are not read.
- Until the filter runs (5 s parked, then some speeding up, braking and turning with GPS) there is
  nothing of the IMU in it but `K` lines, once a second, that say what the filter is waiting for: app 0.34 no longer logs the raw readings, so a drive cannot be replayed
  through a changed filter either.
- Roughly 45 MB an hour while the filter runs. It holds the places you drive: do not commit one.

**Dash** is the driving screen, landscape only:

| Part | Shows |
|---|---|
| Status line | the link, then the track the car has detected (from its first crossing of a known start line; needs firmware from 2026-12-24) |
| FLAG | green, yellow or red; a new one flashes for 3 s, then stays lit |
| LAST LAP | m:ss.t, with this lap's time so far under it |
| LAP | lap number |
| CAL | HOLD STILL and its progress, then CAL OK, with the accelerometer's % to go under it. At 0 % the g-meter takes its place |
| g-meter | the dot goes where you are pushed: up = braking, down = accelerating, right = left turn, left = right turn. Red tail: the last 5 s. Rings at 0.5, 1 and 1.5 g; anything beyond stays on the rim. Lightly smoothed (0.17 s). White curve: the most g so far in each of 72 directions, i.e. the grip shown by these tires today. Where this lap has raised it, it is purple until the lap ends (from the first full lap on, or there is nothing to beat). Anything over 2 g is taken for a curb: the dot shows it, the curve ignores it. **Tap to clear it.** A new session, a restart of the car or closing the app also clears it; a dropout does not |
| PIT | the call and the limit; flashes red and says TOO FAST over the limit |
| PIT, no call | each sector's reference and live time: white while running, then purple if faster than the reference, green if the session's best, else white. The previous lap's times stay, dimmed, until driven again. Below: best lap this session (since the car was switched on or New session), reference lap, and optimal (the fastest sectors added up). Needs firmware from 2026-12-24 |
| Bar | `deltaBest`, zero in the middle, 4 s to each side: slower fills left in red, faster fills right in green. The number keeps the true value beyond 4 s |

**Swipe left** on the dash for the phone's own sensors; swipe right, or **Back**, to
return. Start the swipe away from the edge, where Android's own back gesture is. It
does not interrupt the phone log. The flag, pit call and lap times are not shown there.

| Part | Shows |
|---|---|
| PHONE GPS | fix (GPS, DGPS and so on, from the phone's NMEA; YES if it gives none), satellites used of seen, position, speed, claimed accuracy, fixes per second. Dashes without a fix in the last 3 s |
| PHONE ACCEL | the last 10 s in g, gravity included, so one axis or another shows 1 g at rest |
| PHONE GYRO | the last 10 s in deg/s, after Android's bias correction (the log holds it before) |

The axes are the phone's, whichever way it is mounted: held upright, X is right, Y up and
Z out of the screen. Each plot picks the smallest scale that fits.

The battery's % is beside **Back** on every screen but the first.

**Details** has everything the HUD shows as text, the counters and every channel.
It also shows how well the phone hears the GPS satellites, to find out why there is no fix
(app 0.32; not yet tried on a phone):

| Line | Shows |
|---|---|
| GPS sats | used for the fix, heard at all, and listed by Android (also those it only expects) |
| Signal | mean of the four strongest in each band. As a rule of thumb 35-45 dB-Hz is good, under 25 poor |
| Gain | the receiver's own gain, if the phone gives it. Weak signal with the gain lower than usual: interference. Weak signal with the usual gain: something blocks the sky |
| Battery | %, and what the phone is plugged into |

Under the counters it lists each time the screen went blank, how long for, and
whether the Bluetooth link was lost or stayed up:

| Line | Shows | On the HUD |
|---|---|---|
| CAL | HOLD STILL and eighths left, then "done" | all lit, ring counting down |
| FLAG | GREEN, YELLOW, RED (flashing) | flag icon |
| PIT | PIT NOW, the limit, TOO FAST (flashing) | phone and radar icons |
| SPEED | GPS mph; 0 under 3 mph or without a fix | speedometer |
| LAP | lap number | turn-distance digits |
| LAST LAP | m:ss.t | destination digits, without the minute |
| DELTA | seconds to best, AHEAD / BEHIND / on pace | compass ring and digits |
| ACCEL | "GPS only" and % to go, or "in use" | k, m, h letters and digits |

If nothing has arrived for 1 s everything on both screens goes blank and the status says so: a
stale flag must never look current. "not sent by this car" means the firmware
is older than 2026-12-22 (the dash only shows a dash for those). The rules are in
`Dash.kt` and `DriverView.kt`.

## Toolchain

`android/toolchain` is not in git. It is a junction to a folder holding:

| Folder | Version | Archive and checksum |
|---|---|---|
| `jdk-17.0.21.1+2` | Eclipse Temurin 17.0.21.1+2, Windows x64 | [zip](https://github.com/adoptium/temurin17-binaries/releases/download/jdk-17.0.21.1%2B2/OpenJDK17U-jdk_x64_windows_hotspot_17.0.21.1_2.zip), SHA-256 `eafba0944f777abdc74d5aad16049c9b5a1275b6ce99e2939ba9f7f3e6f08c87` |
| `gradle-9.9.4` | Gradle 9.9.4 | [zip](https://services.gradle.org/distributions/gradle-9.9.4-bin.zip), SHA-256 `b2e9488498a2495d12f499d55c9a16fc48b1961ef051d384e13276e333de9f9b` |
| `sdk/cmdline-tools/latest` | Android command-line tools 24.0 | [zip](https://dl.google.com/android/repository/commandlinetools-win-17093898_latest.zip), SHA-256 `38b020bc7228564ced7ca5657410569f2528e1a64d4987d9a3eb5ca19c2fdf4a` |
| `sdk/platform-tools` | 37.0.3 | installed by the SDK tool |
| `sdk/platforms/android-37.0` | revision 2 | installed by the SDK tool |
| `sdk/build-tools/36.0.0` | 36.0.0 | installed by the SDK tool |
| `gradle-home` | - | Gradle's download cache; fills itself |

Fetched by Gradle: Kotlin 2.2.10 and Android Gradle Plugin 9.5.3 (both in `build.gradle.kts`). The plugin needs Gradle 9.6.0 or newer and build-tools
36.0.0, supports up to API 37, and brings the same Kotlin.

To restore it: unpack the JDK and Gradle zips into the folder, and the
command-line tools so that `sdk\cmdline-tools\latest\bin` exists. Installing the
SDK packages means accepting the
[Android SDK terms](https://developer.android.com/studio/terms). In PowerShell:

```powershell
New-Item -ItemType Junction -Path android\toolchain -Target <folder>
$env:JAVA_HOME = (Resolve-Path 'android\toolchain\jdk-17.0.21.1+2').Path
$sdk = (Resolve-Path 'android\toolchain\sdk').Path
foreach ($p in 'platform-tools', 'platforms/android-37.0', 'build-tools/36.0.0') {
    & "$sdk\cmdline-tools\latest\bin\android.exe" --no-metrics "--sdk=$sdk" sdk install $p
}
```

- The Android tools also write about 260 MB, and the debug signing key, to
  `.android` in the user's profile.
- Never delete recursively through the junction: that deletes the real tools.
