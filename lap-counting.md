# How a lap is counted

The exact rules, since 2026-12-27. The code is `lapEngine()`, `lapBegin()` and
`lapComplete()` in `tsl_daq_tlm_hud.ino`, and `start_line_events()` in
`gui/laptiming.py` for Lap Analysis, the Track Editor and the Estimator tab, and
`LapEngine.kt` in `android/decoder` for the app. **Change one and change the others,
and this file.** Geometry, position sources
and track files are in `estimator.md` section 10.

The aim, set by the project owner: **an extra lap is better than a missed one,
and a doubtful lap must never become the reference or a best.** So counting is
generous and records are strict. They are separate questions.

## The numbers

| Name in the firmware | Value | Used for |
|---|---|---|
| `LAP_ARM_METRES` | 100 m | distance from the line before another lap can count |
| `LAP_MIN_SECONDS` | 15 s | a shorter lap is not counted |
| `LAP_RECORD_MPH` | 5 mph | slowest crossing that can time a record |
| `LAP_CROSS_GAP_MS` | 500 ms | longest gap between the two fixes of a record's crossing |
| `LAP_FIX_GAP_MS` | 2000 ms | longer without a fix: position lost |
| `LAP_MIN_SPEED_MPH` | 3 mph | detecting a track at once |
| half-width | per track | how far to the side still counts as crossing the line |

## 1. What a crossing is

Checked on every GPS fix. `along` is the distance past the line in the direction
of travel, `lateral` the distance to the side of its marker.

    crossed = along was < 0 at the last fix, is >= 0 now, and |lateral| < half-width

The time is interpolated between the two fixes. Crossing backwards is nothing.
A crossing is **clean** if the speed is at least 5 mph and the two fixes are at
most 500 ms apart.

On the phone's own sensors these rules get the position of its inertial filter (`Ins.kt`) every
50 ms, not the 1 Hz GPS fixes. Until that filter runs they get a curve through the fixes
(`FixCurve.kt`), up to 2.5 s apart. So there the 500 ms does not apply to the real fixes.

## 2. When a crossing counts a lap

A crossing ends the lap if it is **armed**, at any speed, even walking pace. It
counts on that fix, so the time shows at once; nothing waits for the car to get
past the line. If the lap took under 15 s it is not counted, but the clock
restarts all the same.

Any one of these arms it:

- The distance into the lap is over 100 m **and** under the lap length less
  100 m. Without a centreline: over 100 m driven.
- The car is over 100 m from the line's marker in a straight line. This is the
  backstop if the distance along the track sticks after an odd path.
- The fix was lost for more than 2 s with the car at 5 mph or more just before
  or just after.

Every crossing that is acted on disarms it. Until the car is armed again, a
position just behind the line is taken as 0 m into the new lap, not as the end
of it. That is what lets the pit box sit on the line: a parked car's position
wanders 3 to 10 m and may cross many times, and only the first one counts.

An unarmed crossing does nothing, except before the first full lap at an
automatically detected track, when it restarts the clock.

**Stopping short of the line and switching off does not count.** The line has
to be crossed.

## 3. When a lap can be a record

A record is a lap that may become the reference or the session's best. All of
these must hold; otherwise the lap is only counted.

- It **began** at a clean crossing. A lap begun by forcing the track did not.
- It **ended** at a clean crossing.
- It went **all the way round**: the car was seen 20 to 45 % into the lap and
  after that 55 to 80 % into it. Without a centreline: the fix was never lost.

Why 5 mph: 1 m of position error is 0.45 s there, and 1.5 s at 1.5 mph.

It must then also be faster than that track's reference, which must not be locked,
or be the first lap at a track that has none. Each track has its own.

Sector bests need a full lap too. Sector 1 also needs a clean start and sector 3
a clean end; sector 2 touches neither end, so it does not. After **New session**
the lap in progress still counts, but not towards the new session's bests.

## 4. Which track, and starting the clock

With no track detected, all lines are tested:

- Crossed forwards above 3 mph: detected at once, and the clock starts there.
- Crossed slower: remembered. If the car then pulls away (5 mph or more, moving
  forward, less than 50 m past, within the half-width) the track is detected and
  the clock starts at the remembered crossing. That lap cannot be a record.

Parked noise can detect the wrong direction. So until a **full** lap has been
counted, crossing the line of the same tarmac driven the other way replaces the
track and restarts the clock. After that, and for a track forced from the pit,
only that track's line is tested.

## 5. What is sent

`!LAP,<number>,<lapMs>,<s1>,<s2>,<s3>,<record>`, and `!LAPREC` the same for
`LAPS`. `record` is 1 or 0. The pit's lap table greys a 0 and leaves it out of
best and theoretical best; Lap Analysis says "slow at line".

## 6. What can still go wrong

- A lap is missed if the fix is lost **while crossing** and comes back outside
  the half-width. That lap and the next become one.
- A lap is missed if the car passes the line outside the half-width.
- Turning round 100 m or more away and crossing again counts a lap. It is not a
  record.
- The PC tabs use the logged receiver position, the car its fused one, so a
  crossing at walking pace can differ by a second or two between them.

## 7. How it was checked

The car's own code was compiled on the PC and fed the fixes from the logs in
`gui/sample_logs`. The old code reproduced what the car had recorded.

| | Old | New |
|---|---|---|
| Chuckwalla, 4 logs, 29 laps | 29 | 29, same times |
| Testbed, 10 older logs, 32 laps | 31 | 32 |
| TLM043, 11 laps with the out lap | 8 | 11 |
| December TLM002, no full laps | 8 false, reference became 15.3 s | 4 false, none a record |
| TLM043 with parked noise at the line, 108 runs | 8 to 11 laps, reference down to 17.65 s | 10 or 11, reference never under 76.49 s |
| 30 min parked on the line, 36 runs | 8 or 9 laps | 11 every time |
| Fix lost 5 to 60 s, 150 runs | 7 to 9 laps | 10 or 11 |
| Parked facing noise first, 24 runs | wrong direction kept in 10 | right in all 24 |

In the parked-noise runs the lap missed was always the first out lap. Not yet
driven on the car.
