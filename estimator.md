# Estimator: frames, signs, states and derived channels

Reference for the IMU/GPS estimator. Written down because every serious bug in
this work so far has been a sign or a frame convention, not an algorithm:
a negated lever arm, a 180-degree mount yaw, a Jacobian that was the negative of
the one the Kalman gain needed, and a gravity update that read cornering as
tilt. None of those were visible by reading the code. If you change a frame,
change it here first.

---

## 1. Body frame (car frame): X forward, Y left, Z up

Origin is a **fixed point in the middle of the car, at ground level**. It does
not move relative to the car.

| axis | direction | name | rotation about it |
|------|-----------|------|-------------------|
| **+X** | origin toward the **front** of the car | longitudinal | **roll** |
| **+Y** | origin toward the **driver's side** (left, for a USA car) | lateral | **pitch** |
| **+Z** | straight up, away from the centre of the Earth | vertical | **yaw** |

Right-handed: `X cross Y = Z` (forward cross left = up).

### 1.1 Rotation signs — READ THIS

Because **Y points LEFT** rather than right, two of the three rotation senses
are opposite to the aerospace convention most people carry in their heads. These
follow from the right-hand rule and are not negotiable, so they are stated
explicitly rather than left to be rediscovered from a confusing plot.

| rotation | positive means | aerospace habit says |
|----------|----------------|----------------------|
| **roll** (about +X) | **left side rises**, car leans to the RIGHT | right side down |
| **pitch** (about +Y) | **nose DOWN** | nose up |
| **yaw** (about +Z) | **turning LEFT** (counter-clockwise seen from above) | turning right |

Derivations, so they can be checked rather than trusted:

- `R_y(theta)` maps `+Z -> (sin, 0, cos)`, so up tilts toward +X (forward):
  the nose goes down.
- `R_x(phi)` maps `+Y -> (0, cos, sin)`, so left tilts toward +Z (up):
  the left side rises.
- `R_z(psi)` maps `+X -> (cos, sin, 0)`, so forward rotates toward +Y (left):
  the car turns left.

### 1.2 Consequence: yaw rate is NOT the GPS course rate

GPS course over ground is measured **clockwise from North**. Yaw here is
**counter-clockwise from East**. So:

```
fused_yawRate  =  -d(GPS course)/dt
```

A left-hand circuit has a **positive** mean `fused_yawRate` and a **negative**
mean course rate. The gyro scale factor in `fusion.py` is stored signed
(`Calibration.gyro_k`) precisely because this sign depends on how the box is
bolted in, and getting it wrong steers the filter the wrong way out of every
corner.

### 1.3 Accelerometer sign at rest

The accelerometer measures **specific force**, `f = a_inertial - g_vector`. At
rest and level, `a_inertial = 0` and `g_vector = (0, 0, -g)` in ENU, so

```
f_body = (0, 0, +9.80665)   # +1 g on the UP axis
```

A stationary, level car reads **+1 g on body +Z**. If it reads -1 g, the Z axis
is inverted somewhere.

---

## 2. Inertial frame: East-North-Up (ENU)

| axis | direction |
|------|-----------|
| **+E** | East |
| **+N** | North |
| **+U** | Up |

Right-handed. Gravity as a vector is `g_enu = (0, 0, -9.80665)`.

Position/velocity/acceleration in this frame carry the suffix `E`, `N`, `U`.

### 2.1 Origin

A local tangent plane, so the origin must be reasonably near the driving or the
flat-earth approximation costs accuracy. Error grows as `d^2 / (2 R_earth)`:
about 0.2 m at 1.6 km from the origin, 2.0 m at 5 km.

Chosen in this order:

1. **Track centroid**, when a track map is loaded — the mean of the centreline
   coordinates. Best option: every lap stays within a kilometre or two of it, so
   the tangent-plane error stays well under the 0.1 m GPS noise.
2. **Median of the valid fixes**, when no track map exists. Not the *first*
   valid fix: range and finiteness checks do not catch a spliced NMEA sentence
   that parses as a perfectly valid coordinate somewhere else on Earth, and the
   first such sample in TLM004 reads 24N 121E — which put the local frame
   24000 km from the car and took the whole filter with it. A median is robust
   to the ~4% corrupt samples these logs carry and sits in the middle of the
   driving, which is also where the tangent-plane error is smallest.
   `fusion_full.plausible_fix()` additionally drops fixes more than 0.5 degrees
   (~55 km) from that median before anything uses them.

The origin is **fixed for the whole session** once chosen. It does not follow the
car. A moving origin would make position non-differentiable at the re-centring
steps and break any distance accumulated across one, for no benefit at these
distances.

`fusion.ll_to_enu(lat, lon, lat0, lon0)` does the conversion, with the same
metres-per-degree expansion the firmware's `lineGeometry()` uses, so the PC and
the car agree on geometry.

---

## 3. Attitude

Body-to-ENU rotation, stored as a quaternion `q = (w, x, y, z)`, scalar first,
and normalised.

```
v_enu = R(q) @ v_body
v_body = R(q).T @ v_enu
```

Euler angles are reported as **roll, pitch, yaw** per section 1, extracted in
the Z-Y-X sense (yaw applied first, then pitch, then roll). They exist for
plotting and for human sanity checks; **the quaternion is the state**, and the
Euler angles are never used as an intermediate in the filter — that is what
avoids gimbal problems at high pitch and keeps the attitude error linearisation
valid.

The attitude error is injected as a **body-frame** small rotation:

```
q_true = q_nominal (x) q_small(delta_theta)
```

which is why the measurement Jacobian for a body vector is `+skew(pred)` on the
attitude block. Getting this as `-skew(pred)` is a silent factor of -1.

---

## 4. The IMU is not at the body-frame origin

The accelerometer sits at some fixed offset `r_imu` (body axes, metres) from the
centre of mass, so it reads rotational terms as well as the motion of the CoM:

```
a_imu = a_com + alpha x r + omega x (omega x r)
```

Expanded, with `w = (wx, wy, wz)` the angular rate and `alp` its derivative:

```
a_X = a_X_com + alp_y*r_z - alp_z*r_y - r_x(wy^2+wz^2) + r_y*wx*wy + r_z*wx*wz
a_Y = a_Y_com + alp_z*r_x - alp_x*r_z + r_x*wx*wy - r_y(wx^2+wz^2) + r_z*wy*wz
a_Z = a_Z_com + alp_x*r_y - alp_y*r_x + r_x*wx*wz + r_y*wy*wz - r_z(wx^2+wy^2)
```

The **gyro is unaffected** — angular rate is identical at every point of a rigid
body — so this is an accelerometer-only correction.

`r_z` is unobservable only under *pure planar* motion. A real car rolls and
pitches, and `r_z` then enters the longitudinal and lateral channels through
`(alp_y + wx*wz)` and `(-alp_x + wy*wz)`. Those are the **largest** regressors
in the fit, because road bumps drive bigger roll/pitch angular accelerations
than cornering drives yaw rate, so `r_z` ends up the best-determined component.

Because the mount is rigid, `r_imu` is a **constant to calibrate once per
installation**, not a state to track.

---

## 5. Derived channels: `fused_*`

Everything the estimator produces, for plotting alongside the raw channels. All
are at the **body-frame origin** (CoM for the accelerations), with bias, scale
and lever-arm effects removed — which is the point: the raw `accelX/Y/Z` and
`gyroX/Y/Z` are in IMU axes at the IMU's location, and are kept untouched so the
sensor truth is always still in the log.

| channel | unit | meaning |
|---------|------|---------|
| `fused_accelLong` | m/s^2 | longitudinal acceleration of the CoM, body +X (forward positive) |
| `fused_accelLat` | m/s^2 | lateral acceleration of the CoM, body +Y (**left** positive) |
| `fused_accelVert` | m/s^2 | vertical acceleration of the CoM, body +Z (up positive, gravity removed) |
| `fused_rollRate` | deg/s | angular rate about +X (left side rising positive) |
| `fused_pitchRate` | deg/s | angular rate about +Y (**nose-down** positive) |
| `fused_yawRate` | deg/s | angular rate about +Z (**turning left** positive) |
| `fused_roll` | deg | attitude roll from the quaternion |
| `fused_pitch` | deg | attitude pitch from the quaternion |
| `fused_yaw` | deg | attitude yaw, counter-clockwise from East |
| `fused_qw` `fused_qx` `fused_qy` `fused_qz` | - | the attitude quaternion itself |
| `fused_posE` `fused_posN` `fused_posU` | m | position in ENU from the chosen origin |
| `fused_velE` `fused_velN` `fused_velU` | m/s | velocity in ENU |
| `fused_speed` | m/s | ground speed, `hypot(velE, velN)` |
| `fused_heading` | deg | course over ground, clockwise from North, for comparison with the GPS `heading` channel |

Sign reminders that will otherwise cost an afternoon:
`fused_accelLat` is **positive when accelerating to the left**, so a left-hand
corner shows positive lateral acceleration *and* positive `fused_yawRate`.
`fused_pitchRate` is **positive nose-down**, so braking shows positive pitch
rate.

---

## 6. State vectors

### 6.1 Firmware, `tsl_daq_tlm_hud.ino` + `gui/fusion.py` — 6 states

Sized for the Due: a Cortex-M3 with **no FPU**, where every float operation is
software-emulated and state dimension is a real budget.

```
[ posN, posE, speed, heading, gyro_bias, accel_bias ]
```

Scale factors and the lever arm are **not** estimated here. They come from the
PC as constants. This is not only a compute decision: on-car, a bias and a scale
on the same channel are near-degenerate, and the PC measures scale better anyway
(section 7).

**Running on the car since 2026-10-06.** The filter lives in the
`/* ----= Sensor fusion =--- */` block, predicting at 40 Hz off the IMU sample
clock and correcting once per `$GPRMC` - the one sentence carrying position,
Doppler speed and course together, so the three are self-consistent. `.text`
grew 94,280 -> 105,928 bytes and `.bss` by 368.

It publishes nine channels, to both the SD CSV (appended after `seq`, so no
existing column moves) and the binary frames (ids 38..46):

| channel | from |
|---------|------|
| `fusedLat`, `fusedLon` | the filter's N/E, converted back through the session origin |
| `fusedSpeed` | the speed state |
| `fusedAccLong`, `fusedAccLat` | specific force at the CoM, bias and boot offset removed |
| `fusedRollRate`, `fusedPitchRate`, `fusedYawRate` | gyro on the mount triad, bias removed |
| `fusedAlt` | **GPS only** - a two-state [alt, climb] filter, no IMU |

`fusedAlt` is the honest exception: six states have no vertical channel, so it
is a *filtered* GPS altitude, not a fused one. It is worth having anyway -
vertical is the noisiest GPS channel by two or three times.

Note the naming: the car writes `fusedAccLong`, the PC writes
`fused_accelLong`. Deliberately different, so both can be plotted on the same
axes - seeing where the six-state filter on the car disagrees with the
twenty-four-state one in post is the point.

#### Lap timing runs on the fused solution (2026-10-06)

`lapEngine()` takes its position and speed from the filter, not the receiver,
with the raw channels as a fallback until the filter has a fix to start from.
The fusion update was moved AHEAD of the lap engine in the `$GPRMC` branch for
the same reason - otherwise laps would be timed against a solution that had not
yet seen the fix it was standing on.

Why it is better, measured rather than argued: the fused trace sits closer to
the centreline than the raw fixes do (1.78 m median against 1.96 m), so the
instant it crosses the line is more repeatable, and a lap time is nothing but
the difference between two crossing instants. Replaying round2 through the
engine as it now stands:

| lap | raw GPS | fused | HUD reads | delta |
|-----|---------|-------|-----------|-------|
| 1 | 1:27.550 | 1:27.550 | `27.6` | +0.000 |
| 2 | 1:19.900 | 1:19.917 | `19.9` | +0.017 |
| 3 | 1:24.028 | 1:24.034 | `24.0` | +0.006 |
| 4 | 1:16.772 | 1:16.677 | `16.7` | -0.095 |
| 5 | 1:18.428 | 1:18.400 | `18.4` | -0.028 |

Worst difference from the raw timing 0.095 s, and 0.149 s against the PC's
independent centreline projection - three different methods agreeing to within
a sixth of a second. Parked for 150 s the engine integrates 0.000 m, never
arms, and reports no lap.

It also removes a failure mode rather than guarding against one: the
spliced-NMEA spikes that `LAP_SPEED_MAX_MPH` and the slew limiter exist to catch
never reach the engine now, because the filter's innovation gate has already
rejected them. Both guards are kept anyway, as the last line of defence if the
filter itself ever runs away.

**The track is auto-detected and needs no setting.** The first line crossed in
its own direction of travel, at speed and within the track's half-width,
identifies both the venue and which way round it is being run - so `testbed`
and `testbed_rev` sort themselves out. `TRACK <n>` forces it if required;
`TRACK AUTO` hands it back.

#### Last lap time on the HUD: SS.T

In the destination-distance field, replacing the gyro percent-of-full-scale
readout. Three digits is all that field has, so the minute is dropped - it is
the one part of a lap time a driver already knows. A 1:16.9 lap reads `16.9`.

The decimal point is icon **48**. No library method drives it:
`setDestinationDistance()`'s `Mode` argument only suppresses leading zeros. It
was found in the icon table - every digit segment is three bumps, and icons 40
and 48 are SINGLE-bump icons sitting exactly between the digit groups, so 40
reads `8.88` and 48 reads `88.8`. Both are now lit by the boot self-test, which
otherwise would never have checked the one segment this readout depends on.

Two details that matter more than they look:

- **The middle digit is shown even when it is zero**, unlike `hudField3`'s
  leading-zero suppression. With a decimal point lit, blanking it turns a
  1:00.4 lap into `.4`, which reads as four tenths of nothing.
- **No lap yet shows blank, not `0.0`.** A confident zero is the kind of thing
  a driver glancing down reads as a real time.

Checked over every value from 1 ms to 600 s: always three glyphs, the point
always lit, the units digit never blank.

#### Calibration is uploaded, not compiled (2026-10-06)

The constants are no longer `#define`s. They live in a `FuseCal` struct the
ground station writes over the radio, because editing nine triad components into
the source and reflashing is a laptop-and-USB job in the paddock, and a
recalibration should not be.

Three rules shape the protocol, each paid for by something that went wrong:

1. **One direction only.** Everything on the wire is **counts -> SI**.
   `turntable.py` fits the other way round, so the PC inverts before sending.
   Converting at both ends gives one place to be wrong, not two - and getting it
   wrong produces a stable, plausible answer off by the square of the scale.
2. **Every line is acknowledged, and a bad checksum is refused.** A calibration
   corrupted in flight would otherwise be accepted silently, leaving every
   downstream channel quietly wrong. Verified by sending a deliberately broken
   line: `!ERR,CAL checksum 138C wanted 0`, and the previous value stands.
3. **It survives a power cycle.** `CAL SAVE` writes `CAL.TXT`; boot loads the
   compiled defaults FIRST and the card on top, so a missing or half-edited file
   degrades to something sane instead of to zeros. A zeroed triad would read
   every acceleration and rate as exactly nothing - which looks far too much
   like a car sitting still.

```
CAL?              dump the live set, as the same lines it accepts
CAL <key> <v..>   set one group        -> !CAL,<key>,ok
CAL SAVE | LOAD | DEFAULTS
```
Keys: `MG` 9, `TA` 9, `BG` 3, `BA` 3, `FWD` 3, `LAT` 3, `UP` 3, `R` 3, `LAG` 1,
`SIG` 3. The GUI's **Estimator Setup** tab derives the set from a log, takes
overrides, compares the two filters, and uploads.

**`BG` is the one group the car may overwrite on its own.** Its boot still window
re-measures gyro bias, which moves with temperature between the bench and the
grid, so the fresh number wins and an uploaded `BG` is a fallback for a car that
boots already moving. A read-back differing there is expected; the GUI says so
rather than reporting a mismatch, because training yourself to ignore a warning
is how the real ones get missed.

#### Four bugs this surfaced, none of them in the filter

1. **The car's command buffer was 40 bytes.** A `CAL MG` line is about 110, and
   anything over 39 characters went to the "overlong garbage, resynchronise"
   branch **silently** - the car simply never answered, which is
   indistinguishable from a radio problem. The tell was that `CAL LAT ...` at
   exactly 39 characters worked and `CAL FWD ...` at 41 did not. Now 200.
2. **`readline()` cannot be used on this wire.** Frames share it, a payload byte
   of 0x0A ends the line early, and the result is a text line chopped in half
   with binary spliced in - which looks exactly like a truncated reply. Fixed by
   stripping frames by length and CRC first (`estimator_tab.strip_frames`).
3. **A false sync inside a frame payload desynchronises a naive stripper.** The
   sync word is two high bytes ASCII cannot contain, but a payload can, so the
   CRC has to be checked before a frame is skipped. Without it, five of ten CAL
   uploads appeared to get no reply - every one of which the car had actually
   acknowledged.
4. **Flushing the port to "start clean" is what breaks framing.** It leaves the
   next read mid-frame. One reader for the whole connection, synchronised once
   before the first command.

And one at the car: the radio's 128-byte TX ring is smaller than one `MG` line,
so a dump left the writer spinning against the drain interrupt while 40 Hz
telemetry queued behind it. The first and longest line went missing about one
request in four. A per-line flush fixed it: 12 of 12 dumps complete afterwards,
0 of 12 before.

#### Distance into the lap is centreline arc length (2026-10-06)

The car projects onto a stored centreline where the venue has one, and falls
back to integrating fused ground speed where it does not. That fallback is not
vestigial - it is the reason this system could time laps at a venue nobody had
mapped, and it still can.

**Why it was worth 39 kB of flash**, measured over five laps of round2:

| distance axis | lap length spread | same value -> same place | spurious delta |
|---------------|-------------------|--------------------------|----------------|
| integrated speed | 8.2 m (1.23%) | 1.07 m median, 3.52 p95 | 0.12 s / 0.40 s p95 |
| rescale to known length | - | 1.00 m median, 2.11 p95 | 0.11 s / 0.24 s |
| **centreline arc** | **1.4 m (0.21%)** | **0.52 m median, 1.44 p95** | **0.06 s / 0.17 s** |

A predictive delta says "at 400 m you had taken 49.7 s", so a positional
disagreement at the same distance value IS delta the driver did not cause. The
two axes cannot be reconciled by better arithmetic: the driving line varied by
1.98 m median (23.9 p95) over these laps, and a wider line genuinely is further.
They measure different things.

The rescale option is nearly free - stretch a finished lap onto the known track
length - but it only applies to a COMPLETED lap, so it does nothing for the live
delta, which is the only time the driver is looking at it.

It also makes the car and the PC agree on what "400 m" means. They did not
before: the live tab plotted the car's integral while Lap Analysis projected
onto the centreline.

**Tables** are generated by `gui/gen_track_tables.py` into `track_maps.h` - run
it after fetching or editing a track. Only the forward direction of each venue
is stored; a reverse lap is the same geometry run backwards (verified: reversing
and rolling the forward points reproduces the `_rev` file to 0.0000 m), so the
firmware derives it as `length - s`. Testbed 675 points, Chuckwalla 4305,
38.9 kB total, `.text` 111 kB -> 153 kB of 512.

Three details that each cost a measurable error:

- **Refine within the adjacent segments.** Snapping to the nearest vertex
  quantises `s` to the table spacing - 1 m, the same size as the error the whole
  change exists to remove. The PC does this too.
- **Spacing is `length/n`, not the nominal 1.0 the track file declares.** The
  resampler lands points 0.99-1.01 m apart, so `index * 1.0` drifts against the
  true cumulative arc length by up to 0.40 m over a lap. `length/n` holds it to
  0.049 m; storing the exact `s` array would cost 19 kB to buy 5 cm.
- **Break the search's continuity on a dropout.** The window is only ~12 m wide
  at the testbed, so half a second without a fix at racing speed puts the car
  outside it - and a windowed search starting from a stale index does not fail
  loudly, it snaps onto whatever is nearest and reports a confident wrong
  distance. Reset on a track change or a 500 ms gap.

Verified three ways: the C transliterated and run against `laptiming.project`
over 9234 real fixes agrees to **0.017 m median, 0.049 m max** (and the reverse
direction to 0.047 m); the windowed search never stepped more than 3.60 m
between fixes against a 12 m window; and on the bench the car's own logged
`lapDist` matches the PC's projection of the car's own logged `fusedLat/Lon` to
**0.035 m median, 0.054 m max** - which is the CSV's 0.1 m logging resolution.

`BEST_MAGIC` went from "BL01" to "BL02" because the reference profile is indexed
by this axis: a file written against the old one would be misaligned by metres
rather than obviously wrong.

#### The lap channels are in the SD CSV now

`lapCount`, `lapTrack`, `lapDist`, `lapElapsed`, `lapDeltaBest`, `lapPredicted`
and `lapBest`, appended after the fused group. They were radio-only, which meant
the live tab could plot against the distance axis the car actually used while
Lap Analysis had to re-derive one. `lapTrack` is -1 for "no venue identified";
the binary channel uses 255 for the same thing because it is unsigned there.

#### Sectors, and the lap table on the pit wall (2026-10-06)

Two boundaries as distances into the lap, giving three sectors. They come from
Lap Analysis, which expresses them as a percentage of lap length; the GUI
converts to **metres** before sending, because the car knows its own lap length
and a percentage would quietly mean something different if a centreline were
ever re-fetched at a slightly different length.

They live in the reference's file, so they belong to the track the same
way it does and survive a power cycle with it. `BEST_MAGIC` went BL02 -> BL03
for the struct change.

The car emits `!LAP,<n>,<lapMs>,<s1>,<s2>,<s3>,<record>` as each lap completes
(`record` 0: counted, but cannot be a best; `lap-counting.md`), every
time in **milliseconds** - which is the thousandth of a second the pit wall
wanted and what `millis()` gives natively. The lap time is taken straight from
the clock rather than via `lapElapsedS`, which has already lost precision
through a float.

**The car keeps its own lap table**, dumped by the `LAPS` command as `!LAPREC`
lines. That is not redundant with the push: over a radio the ground station will
not have heard every line, and one lost `!LAP` is a missing row in the pit
wall's table with nothing to say it is missing. The GUI requests `LAPS` on
connect and merges by lap number, so a replayed lap cannot duplicate one it
already has. 64 laps of history, oldest discarded.

`SEC <b1> <b2>` sets the boundaries and `SEC` reports them. Checksummed and
verified like `CAL` and `REF` - and that verification matters more than it
looks, because `strtof` happens to stop at the `*` so an unverified line would
parse and appear to work. A corrupted boundary mis-splits every lap of the
session with nothing to show for it. Boundaries must increase from zero;
anything else is refused, since a boundary past the finish line would never be
crossed and the sector would read zero all session with no clue why.

A sector that was never crossed is sent as **0** and shown as a dash, not
`0:00.000` - that happens on an out-lap joined part way round, and is exactly
the case that must not be reported as a blindingly fast sector.

Checked against the round2 laps: sector times **sum to the lap time to within
1 ms** on all five. Against the GUI's own sector split, S2 - the one with both
boundaries internal to the lap - agrees to **0.069 s**, while S1 and S3 differ by
up to 0.376 s *in opposite directions*. That pairing is the signature of a
slightly different lap START instant (line crossing versus arc-length wrap), not
a mis-measured sector.

The live tab now carries a lap table to the right of the traces, with the best
lap and each best sector in bold, and the theoretical best in the header.

#### Delta to best on the compass (2026-10-06)

While a lap is running, the compass carries the predictive delta: the **ring**
is the sign and the magnitude band, the **heading digits** are the magnitude in
whole seconds.

Exactly one segment is lit and it moves away from north as the gap opens -
**clockwise when ahead, anticlockwise when behind**. South stays dark as the
divider, which is what keeps "two segments round" unambiguous. Bands: under
0.5 s is north, then 0.5-2, 2-4, and 4 or more.

The digits are whole seconds because **this field has no decimal point**. Every
icon from 0 to 31 is accounted for by the library's own tables - three digits,
eight ring segments, eight arrows and the leading "1" - so unlike the
destination field there is no spare single-bump icon to use. Tenths would have
to read as a bare "25", which looks like twenty-five seconds. The ring supplies
the resolution the digits cannot.

Checked against real laps, using lap 4 of round2 as the reference: lap 2 (+3.24 s)
walks north to CCW1 to CCW2 as the gap opens; lap 5 (+1.72 s) sits between north
and CCW1; lap 4 against itself reads north the whole way with a delta of exactly
zero.

**The ring geometry is the one unverified assumption in this feature.**
`HUD_RING_CW` assumes CC1 is north with the numbering running clockwise. Nothing
the vendor supplied establishes that: the icon table's bump numbers are wiring
order, interleaved with the arrows and the digit segments, and CC6 even precedes
D06 where the first half runs the other way. The **`RING`** command sweeps the
segments one per second so it can be read off the glass, and that table is the
only thing to change.

Two gates on showing a delta at all, both of which cost a bug to find:

- **A lap must actually be running** (`lapStartMs != 0`). `lapElapsedS` counts
  from power-on, so a car on the grid with a loaded reference otherwise shows a
  large, growing "behind" figure - true in a literal sense and useless.
- **The reference must belong to this track.** `bestTrackId` is separate from
  `trackId` on purpose. Having `bestLoad()` set `trackId` looked tidier and was
  a bug: with a track already known, the first crossing takes lapEngine's "lap
  complete" branch instead of "auto-detect, start the lap", so the first
  crossing after a reboot recorded a lap whose time was the UPTIME - and a 60 s
  uptime against a 77 s reference would be adopted as a new best.

Before there is a reference, the field falls back to the lap count with the ring
dark. The dark ring is what tells the two apart: a lit segment always means the
number is a delta.

#### The best lap lives on the card, and can be uploaded

**Since 2026-12-29 each venue has its own** ("A reference lap for each venue",
section 10.9): `/TRACKS/<NAME>.REF` holds the reference profile, its lap time and
the track it was set at. Written whenever the car sets a faster lap of its own - **immediately, and
it overwrites** - and loaded when the venue is detected, so a red flag no longer costs the session's
reference. The write is deferred to the next telemetry tick rather than done
inside `lapComplete()`: a 1.2 kB write is several milliseconds and would land
exactly as the car crosses the line at speed.

The GUI's Lap Analysis tab uploads a chosen lap with **`REF`**:

```
REF BEGIN <trackId> <lapMs> <count>    REF <start> <v..>    REF END | CLEAR
```

Checksummed and acknowledged per line, like `CAL`, and **write-only** - there is
deliberately no way to read the profile back, so the car never spends airtime
re-sending 1.2 kB the PC already has. `REF END` rejects a non-monotonic profile:
elapsed time only increases along a lap, and one that went backwards would show
a delta improving while the driver lost time.

**The PC must measure distance the way the car does**, and this is the whole
correctness argument. The reference is indexed by `lapDistM`, an integral of
ground speed, so `laptiming.reference_profile` integrates the speed channel with
the same gate, ceiling and slew limit rather than projecting onto a centreline.
Measured on round2: profiles built that way match what the car would have stored
to **0.10-0.28 s median**, while the arc-length version differs by up to
**4.11 s** - and that difference would appear to the driver as a driving error
rather than a units error.

#### "No motion please": the calibration on the glass (2026-10-06)

The whole HUD lit means HOLD STILL, and the eight segments of the compass ring
count the five seconds down. It replaced the fixed two-second segment self-test,
which it also still performs - everything is lit for at least `HUD_CAL_MIN_MS`,
so a dead segment or a half-seated ribbon still shows at boot, and the driver is
looking at the display anyway.

The ring matters more than it sounds. The window **restarts** whenever the car
moves, so without an indication a driver has no way to know the clock went back
to zero - they would get out of the car believing it had calibrated. A refilling
ring says "you moved" better than any words.

Three escapes, because a fully lit display is useless as a display:
`HUD_CAL_MIN_MS` 2 s floor, `HUD_CAL_MAX_MS` 30 s cap, and an immediate abort
once `lapDistM` passes 20 m - if the driver pulls away, they have decided not to
wait and should get their speedometer back. In all three fallbacks the bias stays
at the loaded prior.

#### Getting the no-motion test right took four attempts

Each failure looked like the previous one from the outside - "the calibration
never finishes" - and each had a different cause. Worth recording because every
one of them is a general trap.

1. **A failing sample is not evidence the car moved.** The window reset on any
   sample over threshold, and 4.8% of parked samples fail it - the torn I2C
   reads these logs always carry. It restarted twice a second: 21.8 s to close,
   19 restarts. Now a failing sample is REJECTED and the window merely pauses;
   only `FUSE_STILL_RESET_RUN` (40, a full second) consecutive failures abandon
   it, against a longest observed parked burst of 26.
2. **The GPS speed gate was below the receiver's own noise floor.** 1.0 mph,
   against a measured stationary p99 of 2.18 and max 2.87. GPS motion resets
   the window outright, so every blip destroyed the accumulation. It now uses
   `LAP_MIN_SPEED_MPH` (3.0), the figure measured for exactly this purpose - and
   that constant moved up to the globals so both the lap engine and the filter
   read the same one.
3. **Testing against the bias prior fails when the prior is zero.** Raw counts
   include the bias, so a unit with a 173-count bias spends its motion budget
   standing still; testing against `fuseCal.bg` fixes that until `CAL DEFAULTS`
   or a fresh install makes the prior zero, and then the bias fails its own test
   and the window never closes at all. Stillness is **variation**, so each
   sample is now tested against the running mean of the samples already
   accepted. Bench: p50 6, p99 14, max 105 counts.
4. **"200 samples" is not five seconds.** The IMU interrupt runs at its own rate,
   not the telemetry rate, so the window closed in 3.0 s - the five-second
   calibration was three. It is now a duration (`FUSE_STILL_MS`) with a sample
   floor, and faster sampling simply averages more. Measured after: 5.9-6.0 s
   across four runs, 0 restarts, bias repeating to about +-1 count.

And one in the escape hatch itself: the drive-away abort first used a 5 mph
speed threshold and fired on a stationary bench, because a single spliced-NMEA
sample reads anything. It uses integrated distance now - the same lesson as
item 1, in the code written to work around item 1.

A gyro threshold of 100 counts rather than 400 also closes a real hole: at 400,
a MOVING car accumulates 200 "still" samples in 6.5 s (driving deviations are
p01 53, p10 122) and would calibrate itself mid-corner. The GPS gate normally
catches that, but not without a fix - indoors, in a tunnel, or before first
lock, which is when a car is most likely to be pushed around.

#### Calibration, and what boot can and cannot measure

The mount triad is **uploaded** (`FWD`, `LAT`, `UP`), measured by
`gui/fusion.calibrate()`, with the compiled values as the fallback. `UP` could be
re-derived at boot from gravity, but `FWD` and `LAT` need MOTION - nothing at
rest reveals which way the box points in the horizontal plane - so re-deriving
one without the others would break the triad's orthonormality. Remount the box,
re-run the calibration.

Of the triad, **mount yaw is what matters** and tilt largely does not. A tilt
error tips gravity into the horizontal channels as a constant, which the `b_a`
state and the boot still-window trim absorb between them. A yaw error instead
MIXES longitudinal and lateral acceleration: 10 degrees puts 17% of cornering
load into `fusedAccLong`, it is signal-dependent, and no bias state can take it
out.

What boot *does* measure, in a five-second still window: the three gyro biases
and the two horizontal accelerometer offsets. The cross-check is reassuring -
the car measured gyro bias (-41.9, -39.9, 97.8) counts against the PC's
(-41, -40, 101) on the round2 log.

#### The 3x3 sensor model (2026-10-06)

    omega = M_g (gyro_counts - b_g)      rad/s, IMU axes
    a     = T_a (accel_counts - b_a)     m/s^2, IMU axes

A matrix rather than a scalar, because a turntable measures what a drive cannot:
per-axis scale AND cross-axis misalignment, which on this part runs to a couple
of degrees. What that is worth, measured, splits two ways:

- **For the filter's states, almost nothing.** Heading comes from the vertical
  gyro component and on a car yaw rate (p95 0.303 rad/s) dwarfs roll and pitch
  (0.054, 0.065). Injecting 3 degrees of cross-axis tilt moves the solution by
  0.001 m median, 0.024 m worst.
- **For the published `fusedRollRate` / `fusedPitchRate`, a great deal**, because
  the coupling runs the other way: 3 degrees of yaw leaking into roll is about
  0.86 deg/s against real roll rates of a few deg/s.

The rewrite moved three things at once - scalar to matrix, the gyro-bias state
from counts to rad/s, and the heading sign out of a negative scale factor into an
explicit minus - so equivalence was checked rather than assumed. With `M_g` set
to the old scalar the trajectory is identical to **2.8e-14 m** over 20,703
samples with identical gating, and the bias state's reparameterisation
(`bg_new = -|kr| bg_old`) holds to 8e-17.

It also exposed a latent bug. The old lever-arm rate vector was **negated** on
all three axes, because the negative scale factor was applied to all of them and
not just to the heading. `omega x (omega x r)` is even in omega and would not
have noticed, but `alpha x r` is odd - so the correction would have been applied
backwards the moment a non-zero lever arm was set. It never showed because `r`
defaulted to zero.

#### Two bugs the bench found that driving data never would

Both were caught by putting the filter's own state on the `[hb]` heartbeat
(`fuseV`, `fuseBA`, `fuseGate`), which is now permanent for exactly that reason:
a filter that has quietly run away looks identical from the outside to one that
has not.

1. **The boot still window and the accel-bias state measure the same quantity.**
   The filter starts at the first GPS fix, which arrives before the still window
   completes, so `b_a` has already absorbed the mount tilt by then. Applying the
   measured offset on top subtracted the same gravity leak twice: on a bench
   tilted 2.3 m/s^2 off the compiled triad, fused speed climbed to 4.4 mph on a
   stationary car and the gated count ran from 21 to 219. The hand-over has to
   keep `a_long` continuous, so `b_a -= offset` at the same instant. Measured
   after the fix: `fuseBA` steps -2.20 -> +0.13 exactly as predicted, fused
   speed settles under 0.6 m/s, and gating drops from ~15 per 2 s to ~1.
2. **A chi-square threshold cannot tell a corrupt fix from a runaway filter.**
   Both filters dropped any update past 25x the gate. Against a 0.1 m/s speed
   sigma that fires at a 1.4 m/s error - so the measurement that would pull the
   state back is the one thrown away, and nothing else can, because the lockout
   recovery re-initialises position only. Replaced on both sides by bounds in
   physical units (`FUSE_REJECT_POS` 25 m, `FUSE_REJECT_SPD` 20 m/s). Spliced
   NMEA reaches 3.4 million mph, so a physical bound still catches everything it
   must. This is the same lesson as section 7.2, found twice independently.

#### How the port was validated

There is no host C compiler in this tree, so the C was transliterated back to
Python line for line and run against `fusion.Ekf6` on the round2 log:

- the hand-unrolled sparse `F P F'` against a dense multiply: **4.4e-16**
  relative, over 200 random covariances, speeds and headings (and it is 48
  multiply-adds rather than 432, which on a part with no FPU is the difference
  that matters)
- the loop-based Joseph update against the reference: **3e-9** in the state,
  **5e-16** in the covariance
- end to end over 20,703 samples: **1e-6 m** median, 0.06 m max, with identical
  gating counts (1157) - the 0.06 m is summation order, not algebra
- **float32 against float64**: identical to **0.1 mm**, smallest covariance
  eigenvalue 2.2e-4 over the whole run, `P - P'` exactly zero. `float` is safe
  here, which is not a given for a recursive filter and is worth the check since
  doubles would double the cost of every operation in the hot path.

### 6.2 PC, `gui/fusion_full.py` — 24 error-states

Compute is effectively free when post-processing a CSV, so this estimates
everything the data supports.

```
[ dp(3), dv(3), dtheta(3), b_g(3), b_a(3), s_g(3), s_a(3), r_imu(3) ]
```

An **error-state (indirect)** formulation: the nominal trajectory propagates with
the full nonlinear equations and the filter carries only the error, so the
small-angle attitude linearisation stays valid however far the car rotates.

Body frame **is** the IMU frame here, so the attitude quaternion absorbs the
mount rotation and there is no separate mount-orientation calibration to get
wrong. The `fused_*` channels are then rotated into the car frame of section 1
using the mount rotation recovered from the converged attitude.

Measurements:

| update | from | observes |
|--------|------|----------|
| position | GPS, ENU | position, and indirectly everything |
| velocity | GPS Doppler, ENU | velocity, accel bias |
| specific force | accelerometer vs **GPS-derived** acceleration | attitude, accel bias/scale, lever arm |

The specific-force update must compare against `a_enu - g_enu` using the
vehicle's actual acceleration, obtained by differentiating GPS velocity and
smoothing it in **both** directions (free offline). Comparing against gravity
alone — the obvious thing to write — reads cornering as tilt and injects about
16 degrees of false attitude continuously.

---

### 6.3 Phone, `android/decoder/.../Ins.kt` — 23 error-states

The model of 6.2 running live on 100 Hz sensors and a 1 Hz GPS. Frames and signs are the same:
ENU, body = the phone's axes, gravity +1 g on up at rest.

```
[ dp(3), dv(3), dtheta(3), b_a(3), b_g(3), s_a(3), s_g(3), mount(2) ]
```

**States, starting values and starting uncertainty.** The filter starts at the GPS fix where north
is found, with a diagonal covariance. "Start" is one standard deviation; "growth" is the process
noise, per square root of a second.

| # | State | Unit | Starting value | Start | Growth |
|---|---|---|---|---|---|
| 0, 1 | position east, north | m | the fix | 2 | 0.2 |
| 2 | position up | m | the fix | 5 | 0.2 |
| 3, 4 | velocity east, north | m/s | the GPS's speed and direction | 0.3 | 0.15 |
| 5 | velocity up | m/s | 0 | 0.5 | 0.15 |
| 6, 7 | tilt about east, north | rad | gravity while parked, less the tilt found with north | 0.03 (1.7 deg) | 0.0003 |
| 8 | heading (about up) | rad | IMU against GPS velocity changes | 0.1 (5.7 deg) | 0.0003 |
| 9-11 | accelerometer bias, phone x y z | m/s^2 | along up: parked reading less 9.80; else 0 | 0.1 | 0.002 |
| 12-14 | gyro bias, phone x y z | rad/s | the parked mean | 0.001 (0.057 deg/s), see below | 0.00001 |
| 15-17 | accelerometer scale error, x y z | - | 0 | 0.003 | 0 |
| 18-20 | gyro scale error, x y z | - | 0 | 0.005 | 0 |
| 21 | mount yaw | rad | direction of travel at the first fix above 8 m/s | 0.1 (5.7 deg) | 0.0001 |
| 22 | mount pitch | rad | the same | 0.05 (2.9 deg) | 0.0001 |

- Gyro bias: the uncertainty of the parked mean (how far its two halves differ, 0.0002 rad/s
  at least) is added in quadrature.
- States 21 and 22 are not used until that first fix above 8 m/s, and get their start value then.
- The learned settings (below) multiply these: GRADE the start and growth of 9-20, SHAKE the
  growth of 0-5, TURN that of 6-8.
- If IMU readings are missing for more than 0.08 s, 3 m/s^2 and 0.2 rad/s times the gap are added to
  the velocity's and the attitude's uncertainty.
- After it has lost its way it starts again from a fix. States 0-8 then get at least 3, 3, 5 m,
  0.5 m/s (all three), 0.03, 0.03 and 0.1 rad; the others keep theirs.

Measurements, one standard deviation, for an unknown phone:

| Measurement | Noise |
|---|---|
| GPS position, east and north | 0.15 m |
| GPS height | 4 m |
| GPS speed, along the direction of travel (above 1 m/s) | 0.2 m/s |
| GPS direction (above 1 m/s) | 0.006 rad x speed, 0.1 m/s at least |
| Standing (GPS below 0.3 m/s): velocity is 0 | 0.1 m/s |
| No sideways motion, every 0.2 s above 5 m/s | 0.3 + 0.02 v + 0.15 x lateral acceleration, m/s |
| No up or down motion, the same | 0.4 + 0.02 v, m/s |

The GPS position noise is far below the receiver's true error on purpose: that error wanders
slowly, and what counts here is how it changes from one fix to the next.

**How fast it follows the GPS.** Simulated 2026-12-30 with this code: driven, parked, then the GPS
moved by 1 m, one fix a second. Last column: what is left of 0.5 m (one sigma) of random noise.

| Settings | Time constant | Within 5 % after | 0.5 m becomes |
|---|---|---|---|
| Unknown phone | 0.7 s | 3 fixes | 0.39 m |
| Learned, good GPS (POS -1, SHAKE +0.5) | 0.3 s | 2 fixes | 0.48 m |
| Learned, poor GPS (POS +2, SHAKE +1) | 1.5 s | 5 fixes | 0.28 m |

- On a bench, never driven, it does not start: north needs motion. It stays level-only and the
  position is the GPS's.
- So it bridges the time between fixes but averages out little GPS noise, and slow drift not at
  all. The learning rewards foretelling the next fix, which can teach it to follow drift. A state for
  the GPS's drift might help over seconds, not from lap to lap. Not built; the phone's drift
  would have to be measured first.

**Lap timing uses this filter's position** (since app 0.30, `PhoneTimer.kt`): one every 50 ms, stamped
on the GPS's clock, goes to the lap rules (`lap-counting.md`). The lap is final as the car crosses
the line, and makes records and references. The car's own position comes before it when the
car sends one. While the filter is not running, the curve through the GPS fixes (`FixCurve.kt`)
takes its place; its laps are also timed alongside, only to compare.

What differs from 6.2, and why:

- **dtheta is about east, north and up**, not the body's axes.
- **mount** is the car's forward axis in the phone's axes (yaw, pitch). It is seen because the
  car does not move sideways or up. There is no lever arm (7.1).
- **A fix is applied at the time it was taken**, and the IMU since then is run again. There is
  no lag state; how late a phone's fixes are is one of the learned settings below.
- **North** is found by matching the velocity changes of the IMU and the GPS, together with any
  tilt left from the parked calibration.
- **Scales are released, but from 0.3 % (accelerometer) and 0.5 % (gyro)**. From 1 % the gyro's ran
  to 19 %, as in section 7.
- Fixes are refused by distance (25 m), never down-weighted by the filter's own uncertainty (7.2).
  After three it starts again from the fix and keeps its attitude and sensor errors.
- A height more than 50 m off, or a velocity more than 10 m/s off, is refused too: one spoiled
  height (9720 m) in a car log ruined the filter once the settings had tightened.
- Scales are pulled back to zero over 300 s. If a sensor error becomes impossible, all of them
  go back to what the last stop showed.

**The noise settings are learned for each phone** (`Tuning.kt`), because phones differ. The
numbers in `Ins.kt` are only where an unknown phone begins (position 0.15 m, speed 0.2 m/s,
direction 0.006 rad). Nine settings: noise of the GPS's position, speed, direction and height,
accelerometer and gyro noise, how far out the sensors may be, how late the fixes are, and how far
to believe the phone's own claim of a bad position.

- While driving, copies of the filter with one setting moved up or down get the same fixes for
  60 s, two settings at a time. The one that foretold the fixes best (likelihood of each fix before it
  is used, wild ones counting less) stays if it is better by 3; otherwise the step is halved. A
  round of all nine takes about five minutes of driving.
- It is done this way, and not by setting the noise from the size of the misses, because a miss
  alone does not say whether the GPS or the IMU was at fault, and a filter that has gone astray
  would then trust the GPS less (7.2).
- Fixes below 5 m/s are not scored: a GPS holds its position still at a stop.
- The phone's claimed accuracy only counts against its own usual value. On the Pixel 8 Pro the
  position claim made things worse, so it starts at no effect.

Results are in `android/README.md`.

---

## 7. What is and is not identifiable

A bias and a scale factor on the same axis separate **only if the quantity the
scale multiplies actually varies.** Measured specific-force spread per body axis
over a real session:

| axis | mean (m/s^2) | sd (m/s^2) | scale identifiable? |
|------|--------------|------------|---------------------|
| X (longitudinal) | +0.019 | 2.252 | yes |
| Y (lateral) | -0.035 | 2.894 | yes |
| Z (vertical) | -9.791 | **0.143** | **no** |

On flat ground the vertical axis sits at 1 g with 1.5% variation, so
`s_a_Z * 9.8` and `b_a_Z` are the same number. **Freeze vertical accel scale.**
This is a property of driving on a flat surface, not of the filter.

Known-good calibration figures for this installation, measured on
`sample_logs/TLM001_testbed_round2.CSV` (raw-register IMU path, 2026-10-06):

- **Accelerometer scale is now MEASURED PER AXIS**, not the datasheet 8192:
  **8257.3 / 8236.0 / 8238.3 counts per g** on X/Y/Z, which is +0.80 / +0.54 /
  +0.57 percent. Bias **+85.2 / -63.6 / -113.5 counts**. Both are compiled in as
  `FUSE_ACCEL_*` and mirrored in `estimator_tab.FW_TA_DIAG` / `FW_BA`. From
  `sample_logs/TLM002_accel_cal.CSV` via `gui/accel_cal.py` - see section 7.3.
  The axes differ from one another by 0.26%, which a single scalar could not
  represent; `ACCEL_LSB_PER_G` survives only for the compiled-out RaceCapture
  path.
- `GYRO_LSB_PER_DPS = 65.5` — datasheet for +-500 dps. The lap-integral
  estimator independently returns **64.69, which is -1.2%**, so the raw
  registers do honour the configured range. (The pre-2026-10-02 path did not:
  there the effective figure was 3.4 against a datasheet 131, wrong by 38.5x.
  For a log from before that date, set `fusion_full.GYRO_SCALE_REF` to 3.45 by
  hand.)
- magnetometer |mag| = **46.1 uT** against a local field of ~47 (the old path
  read 15.8, which is how that bug was found)
- mount tilt **16.7 degrees** from vertical
- GPS lag `imuSampleUtc - gpsFixTime = +0.220 s` (sd 0.021)
- GPS position scatter **0.13 m** median between consecutive fixes at rest, at
  **20.0 Hz**. This receiver is far better than typical. Use that number as the
  measurement sigma: padding it to 0.30 "to be safe" was covering for the gate
  bug below, and the honest value is also the accurate one.

### 7.3 Six-position accelerometer calibration

`sample_logs/TLM002_accel_cal.CSV`: 344 s, gravity along plus and minus each
axis, hand-held - some faces could not be laid flat because a connector was in
the way. Processed by `gui/accel_cal.py`.

| axis | counts/g | vs datasheet 8192 | bias (counts) |
|------|----------|-------------------|---------------|
| X | 8257.3 | +0.80% | +85.2 |
| Y | 8236.0 | +0.54% | -63.6 |
| Z | 8238.3 | +0.57% | -113.5 |

Residual over 10,598 stationary samples: **|a| = 0.99999 g, sd 0.0026**.

**Two estimators, because they fail differently.** Pairing the +i and -i faces
is what "gravity along each axis" literally means, but it assumes the axis was
vertical and a tilt of theta reads `g*cos(theta)`. A norm fit needs only
`|a| = g` whatever the orientation, so tilt costs it nothing. Here the faces sat
2.0-4.0 degrees off vertical and the two agreed to **0.07-0.13%** - that
agreement is the evidence the tilts were small enough to ignore. Validated on
synthetic data with faces deliberately tilted 12 and 8.6 degrees and shaken: the
norm fit recovered truth to **0.006% on scale, 0.2 counts on bias**, while the
paired estimate came out low by the predicted `cos(theta)` AND got the bias
wrong by 90 counts, because a tilt corrupts both terms.

**The stationarity gate has to adapt.** A fixed gyro-variance threshold of 20
counts threw away both held faces on the synthetic set, leaving two axes with
gravity in only one direction - where bias and scale are not separable at all.
The gate now sweeps and takes the tightest threshold that still sees gravity
both ways up on all three axes. Repositioning between faces is rejected by
ACCELEROMETER variance, which is enormous while the box is moving and modest
while it is merely held, so loosening the gyro gate does not let transitions in.

**Checked, and not a problem:** the faces had wildly unequal sample counts
(8566 on +Z where it rested, 269 on -Y where it was held), and equal-weighting
them moves the scale by **0.002%**.

#### The session-to-session disagreement is bias, not scale

Across three attitudes - the calibration's own faces, round2 parked, and the
bench - the error after correction is:

| attitude | datasheet 8192, no bias | measured scale and bias |
|----------|-------------------------|-------------------------|
| TLM002's six faces | - | 0.99999 g |
| round2, parked | 0.99685 (-0.315%) | 1.00184 (+0.184%) |
| bench, a third attitude | 0.98924 (-1.076%) | 0.99713 (-0.287%) |

Mean absolute error across the two independent attitudes falls from 0.70% to
0.24%. The remaining disagreement between sessions is **15.2 counts of bias**,
which is 0.05% of the +-4 g range - as a scale error it would have to be 0.18%,
and MEMS accelerometer bias drifts with temperature far more than scale does.
So the scale is the keeper and the bias is a starting point: `fuseCollectStill`
re-measures the two HORIZONTAL offsets every power cycle, and the compiled bias
is still far better than the zero it replaces, not least because the still
window never trims the vertical one.

**Compiling a default does not change a car that has a `CAL.TXT`** - the card is
layered on top of the compiled set, by design. `CAL DEFAULTS` then `CAL SAVE`
is what actually moves a calibrated car onto a new default.

#### Still missing: the cross terms

Off-axis residuals reach **0.055 g (3.1 degrees equivalent)**, but six UNKNOWN
hand-held attitudes cannot say whether that is the box tilted or the sensor
cross-coupled. Directional coverage eigenvalues were [0.331, 0.071, 0.053] - the
directions do not span the sphere, so the full 3x3 is not recoverable from this
data whatever a fit reports. That residual is also the most likely explanation
for the +-0.2 to 0.3% scatter left between attitudes above. The turntable
separates them, because there the rotation axis is measured from gravity itself.

### 7.1 The lever arm is a bench measurement, not a state

Driving does not measure it, and the filter will confidently tell you otherwise.
On the round2 log, releasing `r` converged to **|r| = 4.53 m**; the independent
batch fit in `fusion.calibrate_lever_arm` on the same data gave **3.78 m with a
reported sigma of 0.07 m**. Both impossible for a car, and they agree because
they are fitting the same thing — model error, not geometry.

Why, in numbers: a real 20-40 cm arm contributes about **0.05-0.09 m/s^2** of
specific force, against a **0.88 m/s^2** residual floor between the
GPS-derived truth channels and the accelerometer. SNR **0.06**. Three
independent confirmations that it is noise, not signal:

| test | result |
|------|--------|
| refit over 8 equal blocks of one log | spread (0.68, 0.73, 0.39) m, ~10x the reported sigma |
| restrict to the most dynamic samples | estimate shrinks monotonically, 3.78 -> 1.91 m |
| freeze `r` at 0 vs release it | position error identical to 0.01 m |

The estimator machinery is sound — injected arms up to 2 m are recovered
exactly, on real logs as well as synthetic. The information is simply absent on
gentle driving. So: `derive_channels` no longer releases `"r"`, and
`calibrate_lever_arm` now returns an **empirical** block-jackknife sigma and
zeroes any fit beyond `LEVER_MAX_M = 1.5` rather than returning a confident
impossibility. Supply a bench-measured arm via `lever_arm=` and it is held
fixed.

### 7.2 Position process noise, and why the gate looked guilty

The 24-state filter sat **2.89 m** from its own GPS on the round2 log, growing
to **5.05 m above 20 mph**, with 25% of updates gated — while reporting
`sqrt(trace P_xy)` = **0.111 m**. Confident and wrong. Two things were wrong, and
the order matters because the first one makes the second one look like the
culprit.

**The root cause: position process noise was 1e-4 m^2/s, 400x too small.** The
6-state filter already carried **0.04** and has never had this problem, for the
reason written in its own source: nothing else bounds P from below, because the
real error sources here — sideslip, mount flex, fix latency — are not in `F` at
all. With P collapsed, every innovation looks inconsistent.

**The amplifier: a chi-square gate feeding a Huber down-weight.** `nis > 16.3`
→ multiply R by `nis/gate`. Against a collapsed P and a 0.15 m sigma, any lag
makes the innovation fail the gate, the response is to trust GPS *less*, the lag
grows, the innovation grows. A stable wrong answer.

| Q_pos | gate | error median / p95 | above 20 mph | gated |
|-------|------|--------------------|--------------|-------|
| 1e-4 | chi-square 16.3 + Huber | 2.89 / 12.06 m | 5.05 m | 25.1% |
| 1e-4 | 25 m reject radius | 0.50 / 2.19 m | 0.40 m | 0.0% |
| 0.04 | chi-square 16.3 + Huber | 0.25 / 0.77 m | 0.21 m | 0.8% |
| **0.04** | **25 m reject radius** | **0.18 / 0.53 m** | **0.18 m** | 0.0% |

So either fix alone recovers most of it, which is exactly how a bug like this
hides: patch the gate and the numbers look great, and the overconfident
covariance is still there waiting for the next thing that leans on it. Both are
now fixed. The tell for lag rather than drift, worth remembering: **the error
grew with speed.** Drift does not care how fast you are going.

The reject radius stays regardless, because the chi-square gate was not even
doing its job. With 10% of fixes displaced by 400 m it rejected **none** of them
— it inflates R and absorbs them at low weight — while the metric radius
rejected every displaced fix that reached it and held 0.68 m. **A threshold in
metres cannot be collapsed by P.** The chi-square/Huber path is kept only for the
specific-force update, where the measurement really is noisy and the model crude.

Downstream: lap times from fused position now agree with raw GPS to within
**0.08 s on all five laps** of the round2 log, and the fused trace sits *closer*
to the centreline than raw GPS does (1.78 m against 1.96 m median). Before the
fix the last lap disagreed by **1.56 s**, because the fused trace was 11 m off
line at the finish while the car crawled across it at 5 mph.

Verified on real data: the raw IMU triad **is** right-handed and the gyro scale
magnitude is right. The gravity direction in body axes must rotate as
`du/dt = -omega x u`, and regressing one on the other gives a slope of **+1.006**.
(The cosine similarity is only 0.15 because `du/dt` on a gentle drive is mostly
noise; the regression slope is the statistic that means something here.)

Still unresolved: gyro-scale estimation destabilises the 24-state filter
(attitude error 104 degrees when released, against 0.78 degrees with biases
alone). Until that is fixed, gyro scale comes from the batch lap-integral
estimator, which measures it to about +-3%.

So the default schedule releases **the two biases and nothing else.** Every
other calibration state is either unidentifiable from driving (vertical accel
scale, lever arm) or destabilising (gyro scale). They stay in the state vector
because the bench *can* measure them — see section 9 — and a measured constant
belongs in the model even when the filter must not touch it.

---

## Display units: one table, applied at draw time (2026-10-06)

`gui/units.py` decides what unit every channel is shown in, and nothing reaches
a plot, a legend, a channel list or a cursor readout without going through it.
House units: **mph, degrees, g, deg/s, metres, decimal degrees**.

This started as a bug report - "fused_speed doesn't match speedMph" - and it was
not the estimator. `fused_speed` is stored in m/s and `speedMph` in mph, so the
two sat on the same axis differing by a factor of **2.2369**. Converted, they
agree to **+0.010 mph median, 0.59 mph p95**. A unit mismatch that looks like a
broken filter is the expensive kind, which is the argument for having one table
rather than a convention.

**Conversion happens at display time only.** `self.data`, the estimator and the
firmware all keep their native units, because the filters, the lap engine and
the fusion code have thresholds and process-noise values expressed in them -
converting at the source would mean auditing every one. The cost is that every
place that draws a number has to ask `units.py` first.

What is converted, and what was already right:

| channel group | stored | shown |
|---------------|--------|-------|
| `fused_speed`, `fused_vel*` | m/s | **mph** |
| `fused_accel*`, `fusedAcc*` | m/s^2 | **g** |
| `accelX/Y/Z` | counts | **g**, per-axis measured scale |
| `gyroX/Y/Z` | counts | **deg/s** at 65.5 |
| `speedMph`, `fusedSpeed`, `pitSpeed` | mph | mph |
| `latitude`, `longitude`, `fusedLat/Lon` | decimal degrees | deg |
| positions, `lapDist`, `altitude` | m | m |
| rates, angles, headings | deg/s, deg | unchanged |

Raw count channels are shown in engineering units using the **measured** scales
(the same ones compiled into the firmware), so a raw channel and a fused one
read the same number - which is the only thing that makes showing a unit on a
raw channel honest.

Two implementation notes that matter if this is ever extended:

- The channel list's visible text carries the unit while the **channel name
  lives in the item's data role**, because everything downstream indexes
  `self.data` by it and must never see `"accelX (g)"`.
- The reference-lap ghost on the live plots is converted too. A ghost in
  different units from the trace it is being compared against is worse than no
  ghost.

Verified by plotting the two channels from the original report and asserting
they agree, by checking every list entry still resolves to a real channel, and
by pushing synthetic rows through the live ingest path and comparing the
plotted values against hand-computed conversions (8200 counts -> 0.9954 g,
131 counts -> 2.00 deg/s, -2 m/s^2 -> -0.2039 g).

---

## 8. How this gets validated

Never by tuning against real data. A 24-state filter has far too many ways to
look plausible while being wrong.

1. **Synthetic trajectory with known truth**, generated by stepping the *same*
   integrator the filter uses, so a perfect-sensor run has exactly zero error.
   Building the truth with `np.gradient` and `cumsum` instead disagrees with
   forward integration at the 0.14 m/s level — 180 m of drift on perfect
   sensors, which makes every downstream number meaningless.
2. **Finite-difference every Jacobian** (`scratchpad/check_jac.py`). This caught
   two sign errors, each showing up as an error of exactly twice the value.
3. **Differentiate `h(x)`, not the residual.** The measurement must be the RAW
   sensor reading, with everything state-dependent inside `h(x)`. Fold
   corrections into the "measurement" instead and the Jacobian you write is
   `d(residual)/dx`, the negative of the `dh/dx` the gain needs — and a
   finite-difference check written against the same wrong definition passes
   happily. Never let the checker keep its own transcription of `H`; make it
   call the filter.
4. **Inject a known answer.** Lever arms up to 2 m, including non-zero `r_z`,
   are recovered to 0.0000 m. This is how the negated lever arm was found.
5. **Add one capability at a time** from a known-good state. That isolated the
   broken specific-force update (position and velocity alone tracked to 0.02 m;
   attitude error appeared the instant it was switched on) and later isolated
   gyro scale as the one release that destabilises the filter.

---

## 9. Turntable calibration (gui/turntable.py)

A record deck is a rate table with an exactly defined speed:

```
33 1/3 RPM = 200.000 deg/s      45 RPM = 270.000      78 RPM = 468.000
```

**The trick:** the platter axis is vertical and so is gravity, so the STATIC
accelerometer reading in each orientation gives the rotation axis in body axes.
No mounting angle ever has to be measured. The gyro model then becomes linear:

```
gyro_meas = M_g @ (Omega * u_hat) + b_g
```

twelve unknowns, one least-squares solve, from six or more orientations.

**What it gives that driving cannot:**
- absolute gyro scale, with none of the mask sensitivity that has had the
  lap-integral estimate swinging between 1.70, 3.53 and 5.35
- the full 3x3 gyro scale-and-misalignment matrix, including cross-axis terms.
  A car turns about one axis, so two of the three columns are never excited and
  no quantity of lap data will constrain them
- the accelerometer CROSS terms. Per-axis scale and bias are already measured
  from six hand-held faces (section 7.3); what those six unknown attitudes could
  not do is separate a tilted box from a cross-coupled sensor
- the spindle-to-IMU radius with alpha identically zero and a large known
  Omega^2, recovered to 0.1500 m against a true 0.150 m, which is the
  end-to-end check on scale, axis and platter speed together
- real sensor data with an analytic answer - the missing middle ground between
  the synthetic test (exact but artificial) and the car log (real, no truth)

**Since section 7.3, this is a GYRO run.** The accelerometer's per-axis scale
and bias are measured and compiled in, so `calibrate_all(spinning,
accel_cal=accel_cal_known())` skips the ellipsoid fit and the session needs only
the six spinning orientations - the nine-plus static ones are now optional, and
buy only the cross terms.

**ORDER MATTERS: accelerometer, then gyro, then lever arm.** Both the gyro and
lever-arm fits take their rotation axis from the accelerometer, and an
uncalibrated one carries its bias into that direction - 63 counts of bias on a
4421-count gravity vector tilts the axis 0.8 degrees, which left the recovered
gyro bias 2.7 counts out against a measurement noise of 0.16. Use
`calibrate_all()`, which cannot be run out of order.

#### THE TRAP: the centripetal term does not average out (2026-10-07)

The trick above says the accelerometer gives the rotation axis. It does, at
REST. While the platter turns it does not, and the reason is not noise:
`omega` and `r` are both fixed in the body, so `omega x (omega x r) =
-Omega^2 r_perp` is **constant in body axes** and survives any amount of
averaging. It sits perpendicular to the axis, so it tilts the measured direction
by `atan(Omega^2 r / g)` — **10.56 degrees at 0.15 m and 33 1/3 RPM**, which is
the radius the protocol itself asks for, since a large radius is what makes the
lever arm observable.

`axis_from_spin()` took the raw spin mean and was therefore wrong by exactly
that. Against synthetic truth it cost:

| quantity | raw spin mean | centripetal removed | truth |
|----------|---------------|---------------------|-------|
| gyro scale error | **19.6%** | **0.0070%** | — |
| gyro bias error | 28 counts | 0.09 counts | — |
| cross-axis tilts | 11.4 / 12.9 / 12.6 deg | 1.55 / 2.67 / 2.50 | 1.55 / 2.67 / 2.49 |
| residual | 85.8 counts | 0.40 counts | — |
| recovered radius | 0.0066 m | 0.1500 m | 0.150 m |

**It is invisible at zero radius**, which is how it passed the original
synthetic validation: with `r = 0` there is no centripetal term to bias
anything. Only a synthetic with a realistic mount radius finds it.

The fix is simply to take the axis from the STATIC reading, where nothing is
spinning: its error is the platter tilt and nothing else.

**A correction to the first version of this section.** It claimed the
centripetal term could be projected out of the spinning mean, by subtracting
"the perpendicular part of (spin - static)". That is algebraically a no-op:

```
m - [d - u_s(u_s.d)] = s + u_s(u_s.d),    d = m - s
```

which is parallel to `u_s`, i.e. the static answer reached the long way round.
The numbers in the table above are right - the raw spin mean really does cost
19.6% of scale, and taking the axis from the static reading really does recover
it to 0.0070% - but the mechanism was mis-described, and `axis_from_spin` has
been replaced by `axis_from_static` which says what it does. With one platter
speed on a tilted platter the axis cannot be known better than the tilt.

`axis_from_two_speeds()` removes even that, because gravity does not scale with
speed and the centripetal goes as `Omega^2`:

```
G = (W2^2 m1 - W1^2 m2) / (W2^2 - W1^2)    ->  u = G / |G|
r_perp = (m1 - m2) / (W2^2 - W1^2)
```

On the same 2-degree-tilted synthetic that lands the axis to **0.011 degrees**
and returns `r_perp` to 0.150 m, so an orientation recorded at two platter
speeds needs no level platter and no static reference at all.

#### The lever arm is per-orientation, not one vector

`fit_lever_arm()` solves for a single `r` shared by every orientation, and that
is wrong for this protocol: `r` is spindle-to-IMU **in body axes**, so flipping
the box onto another face changes it. Six placements give six different `r` and
the joint fit averages them toward zero — 0.0066 m against a true 0.150 m, with
a 1.05 m/s^2 residual against a 1.83 m/s^2 signal, and it printed that confident
small number without complaint. `lever_per_orientation()` reports instead the
one thing a turntable can give exactly, `r_perp = -(spin - static)_perp /
Omega^2`, whose magnitude must match the ruler. That comparison is the only
end-to-end check in the procedure: the accelerometer scale, the axis and the
platter speed all have to be right for it to come out, and nothing inside the
gyro fit can detect a wrong platter speed.

One contaminant, which argues for the fastest platter speed: the static reading
is at one azimuth while the spin mean has gravity averaged round the cone, so a
tilt `beta` leaves an extra `g sin(beta)` perpendicular to the axis — 0.171
m/s^2 at one degree, 9% of the 1.83 m/s^2 signal at 33 1/3 RPM but only 1.7% at
78 RPM, since the signal goes as `Omega^2` and the contaminant does not.

#### Other limits

Platter speed sets the accuracy floor (quartz direct drive ~0.01%, belt ~0.5-1%;
time 100 revolutions — 180.0 s at 33 1/3, 133.3 s at 45, 76.9 s at 78 — to
confirm to 0.3%). It dominates: a 30 s hold at 40 Hz already averages the
0.041 deg/s single-sample noise down to 0.078 counts, 0.0006% of 200 deg/s, so
long holds buy nothing and the stopwatch is where the time goes.

`check_rate_stability()` catches a platter that sags under load or a belt that
slips as it warms — the spin is constant by construction, so any slope across
the hold is the measurement lying.

`fit_gyro` rejects a poorly-spread orientation set on the normal-matrix
condition number, because full rank is not sufficient (a 4-orientation set was
full rank and returned an 826 counts/(deg/s) error). Six faces give about 2.

All three platter speeds fit inside the configured +-500 deg/s — 78 RPM is 468,
or 30654 counts of 32767 — so the linearity span can be 2.34x rather than 1.35x.

See `turntable.PROTOCOL` for the recording steps.

---

### 9.1 The first real turntable run (2026-10-07)

Six logs, `sample_logs/TLM00{1..6}_33p33rpm_turntable_*.CSV`, one orientation
per file at 33 1/3 RPM, covering **all six faces** (+-X, +-Y, +-Z in sensor
axes). Segmented by `gui/turntable_log.py`, reduced to CAL lines by
`gui/turntable_result.py`.

**The filenames' axis labels are the car's, not the sensor's.** mZ/pZ came out
+Z/-Z, mX/pX came out -Y/+Y, and 1Y/2Y came out +X/-X - an X-Y swap with a Z
sign flip. It makes no difference, because the axis is taken from the data.

#### Result

| axis | counts/deg/s | jackknife SE | vs datasheet 65.5 |
|------|--------------|--------------|-------------------|
| X | 65.5489 | 0.0384 | +0.075% |
| Y | 65.1810 | 0.0090 | -0.487% |
| Z | 65.1439 | 0.0349 | -0.544% |

Bias, **measured from 13 still runs** rather than fitted: **-40.429, -36.847,
+103.648** counts, sd 0.93 / 1.39 / 1.13 between runs.

The axis-to-axis spread is **0.622% against an 0.059% uncertainty**, so it is
real and a single scalar gyro scale provably cannot represent it - the same
argument the accelerometer needed in 7.3.

#### Four things that were wrong, and how each was caught

**1. omega points DOWN, not up.** The accelerometer gives the up direction `u`,
but a record platter turns clockwise seen from above, so `omega = -Omega u`.
Assuming `+u` came back as a cleanly NEGATIVE diagonal in M_g, which would have
flipped the sign of every rate the firmware computes. Confirmed independently
on `TLM001_testbed_round2`: compass heading rate is positive for a clockwise
turn, and regressing `gyro.up` against it gives **-1767 counts/(rad/s)**.
Now in one place, `PLATTER_SENSE`, reached only through `Orientation.omega()`.

That same regression brackets the MAGNITUDE to only **30.9-71.7
counts/deg/s** - errors-in-variables attenuation on a noisy GPS heading rate,
2x wide, containing 65.5. Which is the entire argument for a turntable, stated
in one number.

**2. The sign-pair "speed problem" that was not one.** `|M_g u|` is identically
`|M_g (-u)|`, so comparing a plus and a minus run of the same axis measures the
platter speed for free. Done on raw `|mean(G)|` it showed **0.65%, 0.57% and
1.61%** disagreement - a convincing belt-drive story, and wrong: `|mean(G)|`
carries the bias, which ADDS for a +axis run and SUBTRACTS for a -axis one,
manufacturing exactly `2|b_axis|` = 0.62%, 0.56%, 1.58%. Bias removed, the
pairs agree to **0.07%, 0.01%, 0.05%**, and that is now the independent
confirmation that the speed was steady. `fit_gyro_free_speed()` was written to
model the phantom and is kept, because the diagnosis it forced is worth having:
per-orientation speeds are only identifiable up to each sign pair's geometric
mean, so separate recordings can never give the per-axis scale split.

**3. The bias must be measured, not fitted.** A still run measures b_g directly
with ~1 count of scatter; the spin rows see it only through the model, so the
0.577 degree platter tilt pushes all 18 of them the same way and least squares
pays by moving the bias **12.7 counts on Z**. Predicted pull from 18 spin rows
against 57 static rows at a ~40-count systematic: 9.6 counts. `fix_bias` holds
it at the still-run mean and M_g is unchanged to 0.001 counts/deg/s either way.

**4. The cross-axis terms are NOT measurable from one platter speed.** The
jackknife reported XZ coupling at +1.191% with t=43, which is an artefact: each
column of M_g is constrained by only the two orientations about that axis, so
dropping either of the other four barely moves it and four of six replicates
agree closely. The honest limit is the platter tilt, which the jackknife is
blind to because it is present in every orientation. A 0.577 degree tilt can
manufacture `tan(0.577) = 1.0%` of coupling on its own, so `turntable_result.py`
requires 1.5x that and **zeroes all six cross terms**. Measured values, set
aside for the record: YX +0.205, ZX -0.154, XY +0.238, ZY +0.982, XZ +1.191,
YZ +0.423 percent.

The fix is in the recording: two platter speeds in one orientation separate
gravity from the centripetal term exactly, so the tilt stops mattering
(`axis_from_two_speeds`, 0.011 degrees against a 2 degree tilt).

#### What else the logs confirmed

- **Platter speed is steady**: drift across each hold is <=0.05%, except
  TLM006 at **0.510%**, which is the 9 V battery dying mid-recording exactly as
  expected. TLM006 also lacks a ramp, so it is the one orientation using the
  weaker centripetal-corrected axis.
- **Platter tilt 0.537-0.718 degrees, essentially the same in every
  orientation** - which is what a tilted PLATTER looks like, where a tilted
  mount would differ per face. It is now the dominant error.
- **The mount radius was 0.0285-0.0959 m**, recovered from the centripetal term
  and confirmed by the operator as "no larger than 10 cm". That is the
  end-to-end check: accelerometer scale, axis and platter speed all have to be
  right for it.
- **The manual 180-degree flip is in TLM003, not TLM002.** TLM003 holds still
  runs at +Z, -Y, -Y and +Y; TLM002 is clean -Z throughout. This is why
  `turntable_log` matches still runs to holds by ATTITUDE and never by time.

#### A better axis estimator, from the ramps

`axis_from_rate_sweep()` regresses each accelerometer axis against `|gyro|^2`
over the ramp and hold together. Gravity does not depend on speed and the
centripetal goes as `Omega^2`, so the INTERCEPT is gravity alone. It needs no
static reference at all, and `|gyro|` being in raw counts does not matter
because the intercept is scale-free. Five of the six logs used it over 76-450 s
spanning 100% of the rate range. On a 2-degree-tilted synthetic it lands 0.58
degrees out against the static estimator's 2.01.

#### What was uploaded

```
CAL MG 0.000266264442 0 0 0 0.000267780263 0 0 0 0.000267940443
CAL BG -40.42913 -36.84698 103.64778
```

Diagonal only, by the reasoning in (4). `CAL BG` is close to a formality since
`fuseCollectStill()` re-measures the gyro bias in its five-second window every
power cycle; it is the fallback if that window never completes.

### 9.2 The 45 RPM session, and what two sessions settle (2026-10-07)

`sample_logs/TLM001_45rpm_turntable_all6axes.CSV`: all six orientations in ONE
file at 45 RPM, 724 s. With the 33 1/3 set that is **12 orientations across two
independent sessions at two speeds**.

#### The answer

Per-axis scale, from `scale_from_sign_pairs` over all 12 orientations:

| axis | 33 1/3 | 45 | agreement | final counts/deg/s | vs datasheet |
|------|--------|----|-----------|--------------------|--------------|
| X | 65.5661 | 65.6225 | +0.086% | **65.564** | +0.098% |
| Y | 65.1477 | 65.1749 | +0.042% | **65.158** | -0.522% |
| Z | 65.1951 | 65.2032 | +0.012% | **65.198** | -0.461% |

**Linearity across a 1.35x rate span: mean |difference| 0.047%.** The scale does
not depend on rate, which is the check the second speed was for.

```
CAL MG 0.000266204568 0 0 0 0.000267861209 0 0 0 0.000267695887
CAL BG -41.98477 -39.60214 102.72737
```

#### The scale is taken model-free, not from the twelve-parameter fit

`scale_from_sign_pairs` uses `|mean(G) - b_g| / Omega`, which involves no
rotation axis at all. That matters because the axis is the weakest part of the
measurement: on the 45 RPM log the ramps are only **0.68-0.93 revolutions**, so
the gravity cone has not averaged out and `axis_from_rate_sweep` - the best
estimator on the 33 1/3 logs, whose ramps ran for many revolutions - is
contaminated. The twelve-parameter fit put the X scale at 65.29 where the
pair-based estimator gives 65.62, and the pair-based one is right: it agrees
with the other session to 0.086%.

The operator's note that the platter "doesn't stop on a dime" raised the hope
that the tail-off was a second speed. Measured, it is **2.0-4.4 s and 0.6-0.8
revolutions** - below the two revolutions cone averaging needs, so it is not.

#### Cross-axis terms: one candidate, and a confound that blocks it

The platter-tilt error in each axis depends on the azimuth the box was parked
at, which was re-randomised when it was re-mounted. So a real cross term should
reproduce between sessions and a tilt artefact should not:

| term | 33 1/3 | 45 | spread |
|------|--------|----|--------|
| YX | +0.205% | +0.656% | 0.451% |
| ZX | -0.154% | -4.623% | 4.469% |
| XY | +0.238% | +0.050% | 0.189% |
| **ZY** | **+0.982%** | **+0.999%** | **0.017%** |
| XZ | +1.191% | +0.109% | 1.082% |
| YZ | +0.423% | +0.013% | 0.410% |

Five scatter as tilt artefacts should. ZX at -4.6% is the 45 session's bad X
axis. **ZY reproduces to 0.017% on a quantity whose per-session uncertainty is
about 1%**, which is not chance.

It is still not shipped, because of a confound that reproducing cannot
distinguish: **the gyro's rotation axis is derived from the accelerometer, and
the accelerometer's own cross terms have never been measured.** They are the
same box in both sessions, so an accelerometer cross-coupling of ~1% would
reproduce exactly like a real gyro one. Attributing it to the gyro would put it
in `CAL MG`, where it would be wrong if it belongs to `CAL TA`. Settling it
needs the accelerometer cross terms first - see 9.3.

#### A silent 35% error, now impossible

`turntable_result.py` defaulted to `rpm=RPM_33` and was handed a 45 RPM log,
which inflated every scale by exactly 1.35 and looked entirely plausible in
isolation. `turntable_log.detect_rpm()` now snaps each hold to the nearest of
33 1/3 / 45 / 78 from the measured rate, which is safe because the speeds are
35% and 73% apart while the gyro scale is in doubt by under 1%. Passing an
explicit rpm that disagrees with the data by more than 10% raises a note.

Also fixed: `orientations()` kept only the longest hold per file, which was
right when each file held one orientation and silently discarded five of six
once the protocol moved to one file for all of them.

### 9.3 Pooling every still region for the accelerometer (2026-10-07)

`gui/accel_cal_pooled.py`. The turntable logs contain a still run before and
after every spin, usually several per orientation - **26 of them, 32,533
stationary samples, 816 s** - and pooling them with TLM002's seven held faces
gives 33 attitudes for free.

| | counts/g | bias (counts) | \|a\| over all 33 attitudes |
|---|---|---|---|
| compiled (TLM002, 6 faces) | 8257.3 / 8236.0 / 8238.3 | +85.2 / -63.6 / -113.5 | 1.00011 g, sd 0.00209 |
| **pooled (33 attitudes)** | **8253.6 / 8235.9 / 8242.9** | +100.4 / -66.8 / -107.4 | **1.00000 g, sd 0.00170** |
| datasheet 8192, no bias | 8192 flat | zero | 1.00541 g, sd 0.01157 |

**The compiled scale is confirmed to 0.044 / 0.001 / 0.056 percent** by data
recorded in different sessions, in different attitudes, weeks apart. That is
the useful result: not a change, a confirmation. The bias moved 15.2 / -3.2 /
6.2 counts, which is the thermal drift already documented - and the firmware
re-measures the horizontal bias every power cycle anyway.

#### The cross terms are still not there, and pooling cannot fix it

An ellipsoid fit gets its `xy`, `xz` and `yz` terms from the PRODUCTS of the
components, and at an axis-aligned attitude like (0, 0, 1) every product is
zero. Six faces are exactly degenerate for the cross terms no matter how many
samples they hold, and so are 33 near-axis-aligned attitudes. Measured
leverage - the RMS of each component product - is **xy 0.0146, xz 0.0345, yz
0.0166**, where an oblique corner attitude would give ~0.5. The most oblique
attitude in all 33 is **3.7 degrees** off the nearest axis.

Second-moment eigenvalues are a healthy [0.301, 0.334, 0.365], which is why
this has to be checked with the product leverage and not with coverage: six
faces span the sphere isotropically in the second moment and still cannot see a
cross term.

**What it would take:** ten or so static readings with the box deliberately up
on a corner or an edge, 20-30 s each, no platter time at all. That also unlocks
the gyro's ZY term in 9.2, because the accelerometer confound is what blocks it.



## 10. The start/finish line (2026-10-13)

### 10.1 The geometry

A venue's start/finish line is four numbers in the firmware's `TRACKS[]`: a
marker point, a bearing, and a half-width. Every fix is reduced to two signed
distances in `lineGeometry()`, using the same metres-per-degree expansion as
`laptiming.metres_per_degree`, so the car and the PC agree exactly:

```
m_lat = 111132.92 - 559.82 cos2phi + 1.175 cos4phi      evaluated at the LINE's
m_lon = 111412.84 cos(phi) - 93.5 cos3phi               own latitude

E = (lon - lon0) m_lon        N = (lat - lat0) m_lat

along   =  E sin(h) + N cos(h)      distance PAST the line
lateral = -E cos(h) + N sin(h)      distance ALONG the line from the marker
```

`h` is a compass bearing, so the line's unit normal in (E, N) is `(sin h,
cos h)`. The crossing test is then

```
along_prev < 0 <= along   and   |lateral| < halfWidth
```

What a crossing then does - when it counts a lap, and when that lap may be the
reference - is in `lap-counting.md`. There was a `speed > 3 mph` gate here until
2026-12-27; it lost real laps and did not stop false ones.

### 10.2 `headingDeg` is the direction of TRAVEL, and it fails silently

This is the one value in the lap engine with no failure mode anyone can see. The
test looks only for a sign change in `along`, so a bearing more than 90 degrees
out inverts the sign: every pass reads `+` to `-`, the `-` to `+` test never
fires, the car never detects the venue, never starts a lap, and reports track
`-1` for the whole session. There is no error message, and nothing in the
telemetry distinguishes it from "the driver never crossed the line".

Chuckwalla shipped at **356.5 / 176.5** degrees. Measured over **34 real
crossings** across four sessions (TLM015, TLM016, TLM017, TLM019; both
directions, reverse passes folded by 180 since it is the same paint), cars cross
it at **101.56 degrees, circular sd 1.86, R = 0.9995**. The table was 97 degrees
out - the bearing the painted line *runs along* had been entered instead of the
direction of travel across it. `cos(error) = -0.128`, so the projection was not
merely skewed, it was backwards.

Replaying `lapEngine()` over the logs, with the speed sanitiser and both gates:

| log | shipped heading | corrected |
|---|---|---|
| TLM019 qualification | 0 laps | **10 laps** |
| TLM016 chuck rev gary | 0 laps | **11 laps** |
| TLM015 chuck rev pedro | 0 laps | **8 laps** |
| TLM001 testbed round2 | 5 laps | 5 laps (unchanged) |

This is a **second, independent** cause of the TLM019 lap failure, alongside the
stale-triad chain in section 9. Either one alone was sufficient.

The testbed's 38.5 is 24.7 degrees from its own centreline tangent and is left
alone: its line sits mid-corner in a car park, where the driven heading swings
about 30 degrees across the width of the line and no single number is right. It
fires on 6 of 6 real laps, and the wrong-direction leg that also passes within
40 m is correctly rejected.

### 10.3 Two defences against it happening again

**At build time.** `gui/gen_track_tables.py` emits `TRACK_SF_TANGENT[]`, the
bearing of travel measured on each centreline at `s = 0` over a **centred**
+/-15 m window. Centred matters: a forward difference reads the outgoing tangent
for a forward centreline and the incoming one for its reversed copy, and where
the line sits on a curve those differ by 10 degrees at Chuckwalla. Centred, a
track and its reverse come out exactly 180 apart - the property the two
`TRACKS[]` entries must satisfy. A `static_assert` refuses to compile if the
generated array and `TRACKS[]` have fallen out of step.

**At boot.** `trackHeadingCheck()` compares every entry against that tangent and
reports on both ports. The threshold is a deliberately loose 45 degrees: the
centrelines are OSM-derived and their tangent at the line can genuinely be tens
of degrees from what cars drive (24.7 at the testbed), so a tight check would
cry wolf. What matters is the sign - past 90 the test inverts and stops working
altogether - and 45 catches that whole class with wide margin either side.

### 10.4 Interpolating the crossing instant

The crossing is a sign change between two fixes, and the lap used to be
time-stamped at the later one. At the receiver's 20 Hz that quantises every
crossing by up to one fix interval - 50 ms, or 1.5 m of track at 67 mph - and
because the quantisation is independent at each end of a lap it does not cancel.

`along` is distance along the direction of travel, so between two fixes it moves
at the car's speed and linear interpolation is exact to the extent the speed is
constant over one interval:

```
f = -along_prev / (along - along_prev)        in [0, 1)
t_cross = t_prev + f (t_now - t_prev)
```

At 20 Hz, 1 g of acceleration moves the car 1.2 cm from the straight-line
prediction - 0.4 ms, two orders below what this removes. `lapComplete()` takes
the interpolated instant as the new lap's start as well as the old one's finish,
so both ends benefit, and the fix-to-`millis()` latency is common to every
crossing and cancels in the difference.

Measured against the PC's own interpolated arc-length timing, replaying at the
true fix rate (the log is written at 40 Hz but the receiver fixes at 20, so a
row-rate replay would halve the very quantisation under test):

| log | snapped | interpolated |
|---|---|---|
| TLM016, 11 laps | 0.030 s rms, 0.054 worst | **0.013 s rms, 0.029 worst** |
| TLM015, 8 laps | 0.021 s rms, 0.042 worst | **0.010 s rms, 0.018 worst** |
| testbed, 5 laps | 0.058 s rms | 0.055 s rms |

About half the lap-timing error at racing speed. The testbed barely moves,
because at car-park speed the quantisation is small and the residual there is
dominated by the 24.7 degree line skew instead.

Sector boundaries are interpolated the same way, in distance rather than in
`along`: a sector time is a difference of two boundary instants, and an optimal
lap built by summing each sector's fastest stacks three of those errors.

### 10.5 Uploading a track (`TRK`)

A venue used to mean editing the sketch, regenerating `track_maps.h` and
reflashing - not something anyone does in a paddock, and exactly how a wrong
heading survived four sessions. Two extra slots (`TRACK_UP_FWD`,
`TRACK_UP_REV`) now take a track off the wire, and the card keeps it:

```
TRK NEW <name> <lat0> <lon0> <spacing> <n> <length> <halfWindow>
        <sfLat> <sfLon> <sfHdg> <sfHalfWidth>
TRK PT <idx> <x> <y> <x> <y> ...        up to 8 pairs
TRK END <crc16 over all the PT bodies>
```

Three decisions worth recording:

- **`mLat`/`mLon` are not on the wire.** They are derived on the car from `lat0`
  with the same expansion `lineGeometry()` uses, which is the same one the GUI
  uses to produce `x` and `y` - so deriving them cannot disagree with the
  sender, whereas transmitting them could.
- **Two CRCs.** Each line carries the project's usual `*XXXX`; a second CRC
  accumulated over every `PT` body is checked at `TRK END`. A per-line check
  cannot notice a line that never arrived or two that arrived out of order, and
  over 150 lines of radio that is the failure that matters. Verified against a
  transcription of the firmware's parser: a corrupted line, a dropped line, two
  swapped lines, and one altered point re-stamped with a *valid* per-line
  checksum are all refused - and only the last of those needs the payload CRC.
- **The payload CRC covers the TEXT, not the parsed floats.** Text is exactly
  what was sent; expecting two machines to derive identical float bits from the
  same decimal string is a bet with no upside.

1200 points is 9.6 kB of SRAM and covers Chuckwalla's 4305 m at 3.59 m. The
projection refines along the segment between points, so what the coarser spacing
leaves is the chord-versus-arc sagitta: `3.59^2/(8 x 20) = 8 cm` in a 20 m
hairpin. Measured on the round trip, the decimated curve differs from the 1 m
centreline by **0.005 m median, 0.065 m worst** at Chuckwalla and 0.001 / 0.012
at the testbed, with the closed-loop length preserved to 0.000 m.

### 10.6 The Track Editor tab (`gui/track_edit.py`)

Ingests any log and draws the trace whether a track is selected or not; shows
the line, the centreline and the sector boundaries on the satellite image; and
lets each be dragged. The handles are deliberately single-purpose - the marker
moves the point, the arrow sets the bearing, the square sets the half-width, and
the diamonds slide the sector boundaries along the centreline, snapping to it.

The width handle only reads the component **across** the direction of travel,
because the firmware gates `|lateral|`: dragging it up the straight must not
widen the line, and without that it would.

`Seed line from log` measures the bearing instead of asking for it - a circular
mean over every pass, with passes on a different nearby leg dropped by
consistency with the majority direction. On TLM019 it reads 102.42 degrees
against the 101.56 pooled over all four sessions.

`Verify` is the part that would have caught Chuckwalla. It reports the
centreline's rotation sense and self-approach, where `s = 0` sits **along** the
line (lateral offset does not matter - the marker is on the paint while the
centreline is where cars drive, always a metre or two to one side), the measured
bearing of travel from the log, `cos(error)`, the `|lateral|` margin at each
crossing, and the laps the firmware's own test would produce. Fed the shipped
Chuckwalla line it reports `FAIL: more than 90 deg - along runs backwards across
the line and no crossing can ever fire` and `0 crossings, 0 timed laps`.

`Build centreline from laps` averages the driven laps rather than picking one:
every lap cuts different corners, and the mean of several is closer to the
middle of the road than any one of them. Each lap is normalised to its own arc
length first, so laps of slightly different length still line up corner for
corner. On TLM001_testbed_round2 the result sits 2.22 m from the OSM centreline
(median, 6.71 m worst), runs the same way round, and puts `s = 0` within 0.31 m
along the line.

Rotation sense is reported for whatever is loaded, from the shoelace area in
(East, North): positive is counterclockwise seen from above. Confirmed three
ways for the question it was built to answer - **`chuckwalla_rev` runs
counterclockwise** (centreline +474,445 m^2; TLM016 +5,695,093 m^2 over 68,783
on-track fixes; TLM015 and TLM017 likewise), and forward `chuckwalla` runs
clockwise.

### 10.7 Optimal lap

`LapAnalysis._optimal_lap()` sums each sector's fastest and reports which lap
each came from. Only **complete** laps contribute: the car sends `0` for a
sector it never crossed, and a zero would win every comparison and make the
"optimal" lap faster than anything that could be driven. If any sector has no
valid time at all the result is `None` rather than a partial sum, and the row is
not shown.

On TLM016 (11 laps at Chuckwalla reverse): best 2:12.900, optimal **2:12.596**,
sectors 1 and 2 from lap 10 and sector 3 from lap 9 - 0.304 s that was already
driven, in pieces. On TLM001_testbed_round2 the two coincide exactly, because
lap 4 was fastest in all three sectors; that is the right answer, and the
invariant `optimal <= best` is asserted. The row sits in the lap table rather
than a label so it lines up under the sector columns it is made of, and it is
not selectable - selecting it would ask the plots for a lap nobody drove in one
piece.

### 10.8 Comparing a log against a saved reference lap (2026-10-14)

Saving a reference existed for the live tab's ghost; **reading one back on the
tab that wrote it did not**. So a session could be measured against its own best
lap and against nothing else - the comparison a driver actually wants, "am I
quicker than the day I was quick", was the one Lap Analysis could not make.

`LapAnalysis` now loads one. The picker ("Compare to") lists
`gui/reference_laps/` and re-reads it every time it is opened, so a lap just
saved is already in the list; `...` loads one from anywhere on disk, and a lap
loaded that way survives a rescan. Saving a lap now also **loads** it, because
save-then-compare is one gesture in practice.

**Everything is on the distance axis**, because that is the only axis on which
two laps line up. On session time the ghost is not drawn at all and the status
bar says why, rather than leaving an absence to be interpreted.

What appears when a reference is loaded:

- a **dashed pale ghost** (`REF_COLOUR`, never a palette colour - the palette
  means "a lap out of this log") on every channel row, in the same display
  units as the trace beside it, and in the cursor's value box
- the **delta row** able to measure against it. The baseline is an explicit
  choice, not inferred from whether a reference happens to be loaded, and the
  row's label names it: `delta to lap 4` or `delta to ref <name>`. With the
  log's own best as the baseline the reference's own delta is drawn too - that
  is where the saved lap was quicker than anything today
- a **`ref` row in the lap table**, beside the optimal row, carrying the
  reference's lap and sector times and its gap to this log's best. Not
  selectable, for the same reason the optimal row is not: it is not an entry in
  `self.laps`, which `_replot` indexes. Only shown when there are laps to
  compare it against
- the reference's **racing line on the map**, dashed, plus a square marker at
  the cursor's distance - a tenth lost in a corner is usually a different line
  through it. Deliberately excluded from the map's framing, or a reference from
  another venue would zoom the map out to contain two circuits

**The measurement that proves the alignment.** (**2026-10-21:** the three
files named in this section and the next - `testbed_round2_lap4.json`,
`testbed_best.json`, `testbed_lap2.json` - no longer exist. Re-anchoring
the testbed track invalidated them, as 11.8 below describes, and the set on
disk is now `chuckwalla_lap9.json`, `testbed_lap5.json` and
`testbed_rev_lap1.json`. The measurements below stand as taken; it is the
FILENAMES that are history. `scratchpad/ref_lap_test.py` still asks for
`testbed_round2_lap4.json` and so still fails.)
`gui/reference_laps/testbed_round2_lap4.json` was saved from lap 4 of
`TLM001_testbed_round2.CSV`. Replaying that log and loading that reference, lap
4's delta against it must be zero all the way round - and is: **0.0004 s rms,
0.0024 s worst over 500 points**. Any error in the grid, the units or the
interpolation would surface there and nowhere else. The other laps end at the
difference in lap times to within 0.03 s (the 500-point resampling), and at
Chuckwalla over 11 laps of TLM016 the worst disagreement between the delta at
the line and `lap_time - reference` is **0.025 s**.

**Comparability is checked and stated, not assumed.** A reference from another
venue - or the other way round the same one - overlays perfectly happily and is
nonsense: the same numbers on the X axis, different tarmac. So the description
line turns orange and says so, quantifying the lap-length difference (testbed's
675.4 m against Chuckwalla's 4305.3 m reads as "84.3% apart"), and the reverse
direction is caught by the venue name. Nothing is blocked - the user may have a
reason - but nothing is silent either.

`load_reference()` refuses a file with no distance grid, with distance and time
of different lengths, with fewer than three points, or a track centreline
handed to it by mistake. An older file with no `lap_time_s` is accepted and
timed from the end of its own `elapsed_s`.

One formatting detail worth keeping: the delta column uses `signed_delta()`,
which prints `0.000` rather than `-0.000`. The saved lap time is rounded to a
millisecond on its way to the file, so comparing a reference against the very
lap it came from lands a few microseconds below zero - and a minus sign in
front of a delta means *faster*.

### 10.9 Uploading a reference: which lap, and which venue (2026-10-14)

"Upload reference to car..." now **asks which lap**: the one selected in the
table, or the one loaded in "Compare to", which may be from another session
entirely. With only one candidate it does not ask. Cancelling sends nothing.

A loaded reference has no raw samples - it was resampled onto a distance grid
on the way to the file - so `laptiming.profile_from_curve()` builds the car's
array by interpolating that curve instead of binning fixes.

**The binning convention is not a detail.** `lapStoreSample()` writes
`refCur[lapDistM / REF_STEP_M] = elapsed` once per fix, so the last fix to land
in a bin wins and the stored value is the time at the bin's **far edge**;
`reference_profile()` has always reproduced that by binning. Sampling the saved
curve at the bin's *start* - the obvious reading of "the time at 100 m" - shifts
the whole profile by one bin: measured over 16 laps at two venues, **up to 3.95 s
at the testbed and 0.8 s at Chuckwalla**. So `profile_from_curve` samples at the
far edge too.

Measured (`scratchpad/ref_axis_check.py`, 16 laps, 5057 bins): against an
independent transcription of `lapStoreSample()`, the raw-fix path is **exact**
(0 cs everywhere a fix landed and the car's own array is monotonic) and the
saved-curve path is **2 cs median, 7 cs p99**, with 4 bins over 0.3 s - all of
them single bins on the two laps carrying a dropped fix or an off-track
excursion, where the curve interpolates across the gap and the raw binning
cannot. Uploading the same lap both ways agrees to **0.13 s worst, 0.027 s mean**
(`scratchpad/ref_upload_test.py`).

#### A reference lap for each venue (2026-12-29)

`/TRACKS/LAGSECCW.REF` sits beside `LAGSECCW.TRK`. The SD library only does 8.3
names, so the extension is the whole difference. RAM still holds one: `refService()`
loads the detected or forced venue's on the next telemetry tick, never at the
crossing itself, because the card can hold up the loop for 0.1 s there.

- A faster lap, or the first at a venue without one, is saved to that venue's file.
  `BEST LOCK` protects a reference; it does not stop a venue getting its first.
- An upload tagged for a venue the car is not at goes straight to that file. The one
  in use stays, and so do the sectors: a `SEC` within 10 s of such an upload is
  filed with it.
- `REF CLEAR` and `BEST CLEAR` delete the file of the venue the car is at (or of
  the one held, if at none). Before this, `BEST CLEAR` only emptied RAM.
- `BEST <n>` reports what the card holds for slot n. `BEST` reports the one in use,
  and the same line is sent when a venue's reference has been loaded.
- The name inside must match the venue, so a file copied from the other direction is
  refused. The points carry a CRC.
- `/CONFIG/BEST.DAT` is only for an upload tagged "any venue", used where a venue
  has none of its own. One from older firmware is copied to its venue's file at
  boot unless that exists; the original stays until that venue is cleared.
- A changed centreline or line does not invalidate its reference, as before. Clear
  it by hand if the lap distance moved.

What follows is how it was before, with one reference for the whole car.

#### One reference, for one venue (superseded)

The car has room for exactly one: `refBest[]` in RAM, `BEST.DAT` on the card,
tagged `bestTrackId`, and it is applied only where that tag matches the detected
venue. Every upload and every faster lap replaces it. Three things were wrong
with that, all found while making the choice above safe:

1. **`REF BEGIN` bounded the venue id with `TRACK_COUNT`**, which counts only
   the slots from TRACKS.TXT and **excludes the two an uploaded TRK track
   occupies**. Tagging a reference with an uploaded venue fell through to
   `TRACK_NONE` - "use this at EVERY venue". Now bounded by `trackSlots()`, with
   255 still explicitly legal for a deliberately untagged reference and an
   out-of-range id refused (`!ERR,REF BEGIN no such track`) instead of silently
   becoming "any".
2. **`lapComplete()` adopted a new best on time alone.** With a 76.8 s testbed
   reference loaded and the car at Chuckwalla, every 132 s lap lost that
   comparison, so nothing was ever adopted - the car ran the whole session with
   a reference it refuses to apply there AND never learned the venue's own best.
   A lap at a venue the stored reference does not belong to now replaces it
   whatever the times say; `BEST LOCK` is still the way to carry one to a track
   you have not driven yet.
3. **`!BEST` did not say what the time was FOR.** It now reads
   `!BEST,<s>,<locked|auto>,<venue|any|none>,<points>` - appended, so anything
   parsing field 1 is unaffected - and the GUI queries it right after an upload
   so the log shows what the car ended up holding. The live tab's status line
   reads it too: a reference for somewhere else now says
   "best 76.823 s (for testbed - NOT this venue, so no delta)" instead of a
   bare time that produces nothing.

The GUI side tags the venue rather than leaving it to 255: the venue is known
(a loaded reference names its track; an analysed log has one), and the picker is
now rebuilt from the car's own `!TRACKDEF` table, which the Estimator tab reads
on connect. A venue only TRACKS.TXT knows about is therefore selectable with the
slot number the car itself uses. Where the picker disagrees with the lap's own
venue, the upload asks first. The `SEC` boundaries sent with the reference come
from the venue being tagged, not from whatever track the tab has on screen.

**Still open, found by this work:** `lapUpdatePrediction()` reads
`refBest[lapDistM / REF_STEP_M]` - the reference's time at the far edge of the
current bin - and subtracts it from the car's instantaneous elapsed time. The
displayed delta therefore sawtooths by one bin's travel time, reading optimistic
at the start of each bin: about 0.45 s at Chuckwalla speeds and up to ~3.9 s in
the slowest testbed corner. Interpolating between `refBest[i-1]` and
`refBest[i]` would remove it. Not changed here - it alters what the driver sees.

### 10.10 Two display bugs: a staircased reference line, and "kmph" (2026-10-14)

Both reported by eye, both real, and neither visible in any number the GUI
printed.

**The reference lap drew as a staircase on the map.** `save_reference_lap()`
rounded every channel to 4 decimal places. That is right for mph, g and
seconds and badly wrong for degrees: 0.0001 deg is **11.1 m** of latitude and
9.3 m of longitude at Chuckwalla, so a saved racing line was quantised onto an
11 m grid. Measured on the files that were on disk:

| file | points | distinct latitudes | point-to-chord wobble |
|---|---|---|---|
| `chuckwalla_lap9.json` | 500 | **88** | 4.27 m median, 11.13 m max |
| `testbed_best.json` | 500 | **22** | 0 m median, 7.09 m max |

The testbed case is the worse one even though the numbers look smaller: at
1.35 m grid spacing most consecutive points round to the *same* coordinate, so
the line is flat runs joined by 11 m steps. The driven laps beside it come
straight from the log at NMEA `ddmm.mmmm` resolution — 0.0001 min = **0.19 m**
— which is why only the reference looked wrong.

Precision is now per channel (`REF_DECIMALS` in `gui/analysis.py`): anything
units.py calls `deg` gets 7 decimals (1.1 cm, finer than the receiver),
everything else keeps 4. After rebuilding, the Chuckwalla reference holds 496
distinct latitudes and its wobble is **0.21 m median / 1.04 m max**, a 20x
improvement in the worst case.

The quantisation is not recoverable from the JSON, so the four saved
references were rebuilt from their source logs. None of them recorded which
log that was, so each lap was *identified* — track, lap number, lap time and
all three sector times had to match — and the rebuilt curve checked against
the stored one before anything was written: all four agreed to **0.0000 s** of
elapsed time and 0.005 m of distance, which is the stored rounding. A
`source_log` field now records it, so this cannot need guesswork again.

Two things surfaced during the rebuild:

- `testbed_lap2.json` was saved on 2026-10-01, before `motorRPM` was removed
  from `FIELDS` on 2026-10-02. Its columns were shifted one place from
  `encoder` onwards, so what it stored as `analogIn` was really `fixQual`. The
  rebuild corrects that; `motorRPM` is gone.
- `testbed_round2_lap4.json` carried 21 `fused_*` channels from a PC estimator
  run, which a headless replay cannot reproduce. They were spliced back
  **verbatim** from the old file rather than regenerated: the estimator has
  changed since, and fixing the coordinate precision has no business altering
  the saved lap's fused traces.

**"kmph" on an axis.** pyqtgraph re-scales any axis that carries a unit
string: it picks an SI prefix from the axis range and divides the tick values
to match. Over real logs that produced, measured:

| channel | unit | axis showed |
|---|---|---|
| `accelX` | g | **mg** |
| `altitude` | m | km, and **Mm** on TLM016 |
| `uptime`, `lapElapsed` | s | **ks** |
| `lapDist` | m | **km** |
| `heading` | deg | **kdeg** |
| `gpsTime` | hhmmss | **khhmmss** |
| `fusedSpeed` | mph | **kmph** |

The last three are not units. An angle, a clock time and an imperial speed do
not take decimal prefixes, and "kmph" reads as km/h — a *different* unit from
the one on the axis, on a project whose house units are deliberately fixed in
`gui/units.py`. `units.plain_axes()` turns the behaviour off, and every plot
in the GUI is now created through it: the stacked rows in Lap Analysis, the
delta row and both modes of the Live tab, the Estimator plot and the map.

`scratchpad/no_prefix_check.py` drives all of them with a real Chuckwalla log
and asserts no unit-bearing axis is prefixed — 21 axes — then renders a
controlled axis at a range that triggers it, asserting the unpatched
behaviour still *is* `('kmph', 'km')`. That last assertion exists so the check
fails loudly rather than passing vacuously if pyqtgraph ever changes.

**A test was overwriting the master references.** Rebuilding the four files
turned this up: `scratchpad/test_all8.py` wrote
`gui/reference_laps/testbed_best.json` *for real*, with its own inlined copy of
the save logic - including a hardcoded `round(q, 4)`. So every suite run
overwrote the user's master data, and because the copy never saw the precision
fix it quietly restored the 11 m staircase. It was caught only because a file
rebuilt at 21:09 reverted to its old byte count at 21:17, mid-suite.

The harness now runs in a `TSL_DAQ_DATA` sandbox, calls the widget's own
`save_reference_lap()` rather than duplicating it, asserts the saved
coordinates are not quantised, and asserts `gui/reference_laps` is byte-for-byte
untouched at exit. The general rule it breaks is worth stating: **a test must
never write into the project's data directories** - `gui/reference_laps` and
`gui/tracks` hold corrections the user made by hand and treats as master.

## 11. Startup orientation and bias calibration (2026-10-15)

`gui/boot_cal.py`. The complaint was that TLM019's fused channels were wrong on
the best lap, with fused speed reading about 13,000 mph. It reads worse than
that: over the 47-minute session the car's logged `fusedSpeed` has a **median of
7469 mph and a maximum of 24,611**, against a real 45.5 median and 96.3 max.

### 11.1 What was actually wrong

`fusedAccLong` sits at a **median of +5.119 m/s^2** for the whole session. That
is 0.52 g of gravity leaking into the longitudinal axis, which is what an
attitude error does, and integrating it for 2836 s gives exactly the observed
runaway. The cause is in the first line of the calibration: **the unit is
mounted at about 60 degrees.** Measured over the 59 s stationary window at boot,
gravity in body axes is

    up = [-0.8641, -0.0283, +0.5025]

so body Z is **59.9 degrees** off vertical and body X is 149.8 degrees from it.
The gyro bias is not small either - `[-0.672, -0.534, +1.542] deg/s`, and the
yaw-axis component alone is 92 degrees per minute of open-loop drift.

### 11.2 The first motion is in reverse, and it matters

The car **backed out of its spot for 11.6 s and about 3 m** before driving off.
The evidence is not subtle once the right two things are compared: the GPS
course swings **185 degrees in one second at 3.5 mph** while the gyro sees
**5.4 degrees** of actual turn, and the fixes show the car going 2.4 m
south-south-east and then returning north-east.

This matters because the fix for 11.1 is to start the filter in the stationary
window instead of at the first sample over 8 mph - and the yaw to start it with
comes from the GPS course, which is the direction of **travel**. Starting
earlier without handling reverse starts the filter 180 degrees out.

`derive_channels` got away with it only by accident: its 8 mph gate happens to
fall at t=128.4 s, two seconds after the reverse ended.

### 11.3 How the direction is decided

Not by the acceleration vote. The reverse creep never exceeds 1.8 mph and
carries about 0.2 m/s^2 of signal against a 2 m/s^2 residual, so the vote
decides nothing there - and the GPS **course channel** is unusable below about
2 mph, so the first draft of this dropped every sample of the reverse and had
the segment inherit its neighbour's answer.

The direction the car went is in the **fixes**: 2.3 m of displacement over 3 s
is easy to measure at 0.19 m resolution. Comparing that bearing against the
gyro-propagated heading collapses the whole problem to one constant,

    nose(t) = psi(t) + K

with `K` calibrated on the stretch carrying the most acceleration signal, where
the sign is not in doubt. On TLM019 the forward branch sits at **K = -45.4
deg**, and the separation is absolute:

| segments | median offset from the forward branch |
|---|---|
| forward (9 of them) | **2 to 16 degrees** |
| reverse (6 of them) | **156 to 169 degrees** |

Six segments, four episodes: backing out of the paddock (two segments either
side of a pause), one mid-session shuffle, a 1.2 s creep that moved too little
to measure and inherits its neighbour's answer, and reversing into the final
parking spot (two) - which is what a qualifying session looks like.

Decided once per motion **segment**, not per sample, because a car can only
change between forward and reverse while stationary. That is the physics and it
is also a large gain in signal.

`psi` is trustworthy because the gyro bias is **re-measured at every stop**
(`gyro_bias_track`). It is not constant: across 17 stops the yaw-axis bias walks
from **+1.365 deg/s at boot to +1.133 deg/s** 47 minutes later, as the unit
warms. With that correction, `course - psi` holds to about +-12 degrees over the
whole session.

### 11.4 What a parked car cannot tell you

Two identifiability facts worth stating, because the obvious code computes a
guaranteed zero for the first:

* **Accelerometer bias perpendicular to gravity is not observable at rest.**
  `up` is the measured vector normalised, so the bias perpendicular to `up` is
  zero *by construction* in the frame `up` just defined - it has been absorbed
  into the direction, as a tilt. That is not a loss: the filter is initialised
  from the same `up`, so tilt and bias start mutually consistent, and driving
  separates them because a bias is fixed in the body while gravity is not.
* **Bias along gravity and scale error are also inseparable at rest.** All a
  parked car shows is the magnitude: 9.5994 m/s^2 here, 2.11% from standard.

### 11.5 Results on TLM019

Scored against the Doppler ground speed and the GPS track, over the whole
47-minute session:

| | fused speed rms | position rms | fixes gated |
|---|---|---|---|
| the car's own 6-state, as logged | **5426 m/s** | - | - |
| PC 24-state, before | 24.98 m/s | 7424 m | 17.9% |
| + boot calibration | 19.50 m/s | 4491 m | 17.7% |
| + zero-velocity updates | **0.160 m/s** | **0.693 m** | **0.1%** |

On lap 9, the session's best at 133.629 s:

| channel | the car | PC before | PC after |
|---|---|---|---|
| speed vs Doppler | rms 6306 m/s, **r = -0.004** | rms 31.19, r 0.390 | **rms 0.233, r 0.999** |
| lateral accel vs `v*omega` | rms 4.38, bias +0.78 | rms 3.00, bias -0.87 | **rms 1.45, bias -0.006, r 0.979** |

A per-stop gyro-bias **track** (`gyro_bias_track=True`) makes no difference -
0.161 against 0.160 m/s - because the filter's `b_g` state already absorbs the
drift. That is worth knowing for the firmware: a boot bias plus the filter
state is enough, and no retro-correction at stops is needed.

### 11.6 The zero-velocity update was not optional

The boot calibration alone moved speed rms from 24.98 to 19.50 - real, but not
the fix. The fix is that `derive_channels` applies GPS updates only when the fix
**moves** (`newfix`), which is never while the car is parked. From the moment it
stops, the filter runs open-loop on the accelerometer with nothing to correct
it. TLM019's last 440 s are parked with the Doppler reading 0.0 mph throughout,
and by the end the filter's speed had reached **101 mph** - 0.0117 m/s^2 of
residual bias integrated with no observation to stop it. After t=2300 s the fix
stops changing entirely and **0%** of samples carry an update.

A stationary car is the one moment velocity is known exactly and for free.

### 11.7 What this did NOT fix

`fused_accelLong` still carries **+1.13 m/s^2 while moving** against a true mean
of -0.13, and the boot calibration did not change it (+1.665 before, +1.683
after). It is not the triad: the same quantity computed from the triad and a
constant gravity comes out **+0.059 m/s^2**. It is not the specific-force
update - disabling that entirely leaves it at +1.130. It is not accelerometer
scale - forcing |g| to standard leaves it at +1.130. And it is **zero at rest**
(-0.016 m/s^2), so the attitude is right when the car is still.

What remains is a tilt/bias degeneracy in the EKF while driving: the filter
absorbs a discrepancy into the attitude that the velocity states then hide,
which is why speed comes out at 0.16 m/s rms while the gravity-removed
longitudinal channel is still 1.1 m/s^2 out. Lateral is unaffected (bias
-0.006). This is the next thing to chase and it is independent of the
orientation work.

### 11.8 Re-anchoring a track invalidates every reference lap for it

Found by the reference tests failing after the testbed track's s=0 was moved. A
reference lap is time-versus-**distance** measured from s=0, so moving the
anchor makes the stored curve describe a different part of the track. The lap it
was saved from went from **0.0004 s rms to 4.71 s rms, worst 7.26 s**, and
nothing said a word.

The shift is not a constant - time moves between adjacent laps. On testbed,
lap 1 moved by -0.09 s, lap 4 by +0.08 s and **lap 2 by +3.09 s**.

`length_m` was already stored and did not catch it, because re-anchoring changes
where the centreline **starts**, not how long it is: 675.44 -> 675.39 m. So the
anchor itself is now stored (`anchor_lat`/`anchor_lon`) and checked on load,
with a warning naming the source log to re-save from. A reference with no anchor
recorded returns `None`, not 0 - an unknown distance is not a small one.

Repairing those references needs the log and lap **number** each one records,
not a search by lap time: a 5 s tolerance re-cut `testbed_best` from lap 1 of
the wrong log. `scratchpad/ref_reanchor.py` does it pinned.

### 11.9 Offscreen screenshots had no font

Unrelated but it had been making every rendered check unreadable: under
`QT_QPA_PLATFORM=offscreen` Qt registers **zero** font families, so every label
drew as boxes. `QFontDatabase.addApplicationFont("C:/Windows/Fonts/arial.ttf")`
followed by `app.setFont(...)` fixes it.

### 11.10 When the calibration refuses

Two gates, both of which turn a silently wrong answer into a fallback.

**No stationary window.** A log that starts with the car already rolling has no
boot window, so there is nothing to measure gravity or gyro bias against. The
Lap Analysis Fuse button catches the `ValueError` and fuses the old way,
reporting which path it took rather than implying a calibration that never ran.

**The accelerometer is at a different full-scale range.** `TLM004` predates the
range change: its stationary magnitude is **4432 counts per g** against
TLM019's 8066. Nothing downstream notices, because the gravity direction still
normalises to a unit vector - it is simply the wrong one. Before the gate it
produced a confident |g| of **5.291 m/s^2 and a 20 degree mount tilt**, neither
of which exists. `fusion.calibrate_static` has always bounded this (it accepts
0.7-1.3 g in counts and quietly returns None); `boot_cal.calibrate` now refuses
outside 0.85-1.15 g and says why.

The range is NOT inferred from the magnitude. One number is not enough to tell
a half-scale accelerometer from a car parked on a 60 degree slope, and the rest
of `fusion.py` assumes 8192 counts/g anyway - so guessing here would move the
error rather than remove it.

## 12. A patch script in a regression suite (2026-10-16)

Recorded because the failure mode is invisible and the recovery is not obvious.

`scratchpad/fw_triad.py` is a ONE-SHOT PATCH, not a test. It was added to a
regression suite on the assumption that the name meant "firmware triad check",
and a suite that treats exit 0 as PASS reported **PASS** on every run while the
script inserted another copy of its two blocks into `tsl_daq_tlm_hud.ino`.

Six runs took the firmware source from **269,674 to 319,014 bytes** - six
copies each of a 3964-char and a 5904-char block. It survived three suite runs
unnoticed and only surfaced when a later read showed the same `#define` six
times.

**Why the script could not catch itself.** Its `sub()` helper asserts the
anchor appears exactly once before rewriting it - but the anchor SURVIVES its
own rewrite (`new` contains `old`), so on every re-run the assert passes and
another copy goes in. An idempotence check has to look for the INSERTED text,
not the anchor.

**Why the repair is exact.** The original insertion was made by an earlier
revision of fw_triad.py, whose comment text has since been edited - so the
original copy in the firmware is NOT byte-identical to what the script inserts
today. Every byte-exact occurrence is therefore a stray, and deleting all of
them leaves precisely the original:

    5 x 3964 + 5 x 5904 = 49,340 bytes
    319,014 - 49,340    = 269,674  <- the source that built the flashed binary

Two earlier attempts got this wrong and were right to refuse to write. The
first assumed the copies were contiguous - they are not, because the two
insertion points are adjacent and the runs interleave. The second kept "the
copy next to its anchor", which keeps a stray and deletes the original. Both
stopped on the byte-count check rather than writing something plausible.

**The proof is the binary, not the diff.** After the repair the rebuilt image
is byte-identical to the one flashed to the car, md5 `4b31f53e...`, 172,460
bytes. Nothing less would have settled it - the file is 7,254 lines and the
duplicated blocks are real code that compiles either way.

**The guard.** `scratchpad/suite_guard.py` refuses a suite list containing any
script that writes a project source file: `python suite_guard.py <names...>`
exits 1 and names them, `--list` shows all of them. **55 scripts in that
directory rewrite project source**, and the names do not separate them -
`trk_anchor.py` patches while `trk_anchor_test.py` tests, `fw_triad.py` patches
while `check_triad.py` tests. `fw_triad.py` also carries an idempotence guard
now, which exits 0 without writing so that a stray run inside a harness is a
no-op rather than a failure someone deletes the guard to "fix".

Unrelated, found while looking: the firmware source contains one literal NUL
byte, in `upTrkPendName[...] = '<NUL>';` where `'\0'` was meant. It compiles
to the same thing and is in the source that built the flashed binary, so it was
left alone - but it is why `grep` treats the .ino as binary and needs `-a`.

## 13. Which filter produced a channel, and what the firmware still lacks (2026-10-16)

### 13.1 Every fused channel now names its filter

`fusedSpeed` and `fused_speed` sat next to each other in the channel list and
differed by one underscore. One is the car's six-state filter running on the
Due and logged in the CSV; the other is the PC's twenty-four-state filter
computed afterwards. On TLM019 they differ by a median of **7400 mph**, so
which one is on screen is not a detail.

`units.py` already decides how every channel is presented, so `source()` lives
there and `label()` folds it in - which covers the channel list, the live tab's
checkboxes, plot legends and the value boxes in one change. `axis_label()` does
the same for plot axes, where the unit is passed to pyqtgraph separately and
must not be folded in twice.

    fusedSpeed      (mph, car 6-state)          fused_speed     (mph, PC 24-state)
    fusedAccLong    (g, car 6-state)            fused_accelLong (g, PC 24-state)

The split is mechanical - the car's channels are `fusedXxx`, the PC's are
`fused_xxx` - so a PC channel added later is covered without touching a table.
One exception is spelled out rather than fudged: **`fusedAlt` is not a fused
channel at all.** A six-state filter has no inertial vertical, so it is a
two-state filter on GPS altitude alone, and it is labelled
`car, GPS alt filter`.

### 13.2 The firmware already has the triad startup sequence

The request was to put the startup sequence and triad calculations into the
firmware. They are already there, and have been since 2026-10-12 - TLM019 was
recorded before that and is why the logged channels look the way they do.

What the firmware runs today: a five-second still window gated on **variation
rather than absolute value** (FUSE_STILL_MS plus a 120-sample floor, because
the IMU interrupt runs at its own rate and a pure sample count closed the
"five second" window in 3.0 s); gyro bias from it; UP from the gravity it
averaged, with a plausibility gate that keeps CAL UP if |g| is outside
0.5-1.5 g; the **joint triad** from the driving that follows, so a sloped
parking spot cannot poison UP; and the accelerometer offsets handed over from
the filter's bias state rather than stacked on top of it.

Replayed through the firmware's own arithmetic (`scratchpad/sim_fw_triad.py`,
which exists because the firmware uses a single-pole IIR for d(speed)/dt where
the prototype uses a boxcar):

| | TLM019 |
|---|---|
| firmware fwd | `[+0.5085 +0.0405 +0.8601]` |
| batch fit | `[+0.5085 +0.0381 +0.8602]` |
| disagreement | **0.139 deg** |
| longitudinal gravity leak | **-0.161 m/s^2** |

against the **+5.119 m/s^2** in TLM019's logged `fusedAccLong`. That is the
failure, fixed - a factor of 32 - and the PC's independent figure on the same
log is +0.059.

Worth knowing about the timing: the triad needs about 3000 accumulated samples,
which was **343 s of driving** on TLM019. Until then `fuseTriadReady` is false
and the firmware deliberately does not use the accelerometer at all
(`aLong = 0`), running on Doppler alone. That is the guard that stops an
unknown "forward" being integrated, and it is why the first few minutes of a
session are GPS-only.

### 13.3 Forward/reverse: built, measured, and NOT merged

The one piece of the PC work the firmware lacks is the direction of travel, and
the firmware's own comment says so. In a six-state filter it matters in exactly
one place, which is worth stating precisely because most of the obvious answers
are wrong:

* `psi` is the direction of **travel**, not the nose - position propagates
  along it and the course update pins it to the GPS course. Correct in reverse.
* `psi_dot = -omega_up` holds in reverse too: a car reversing along its own
  axis turns its course at exactly the rate its nose turns. Correct in reverse.
* **`aLong` is wrong.** `af` is specific force along the NOSE while `v` is speed
  along the direction of TRAVEL, so during reverse the speed state integrates
  the wrong sign.

A streaming detector was written and validated (`scratchpad/sim_fw_rev2.py`).
The design matters more than the code: an absolute gyro heading **cannot** be
used, because a single boot bias drifts - TLM019's walks 0.23 deg/s as the unit
warms, which is **391 degrees** over the session, and the first attempt scored
73% and called the last 450 s of on-track driving "reverse". A car can only
change direction while stopped, so the question is never "which way am I
pointing" but "did the direction flip across that stop", and the gyro then only
integrates for seconds. Above 10 mph a car is going forwards, which supplies
the one absolute anchor needed and re-anchors the chain continuously.

Then it was measured, and the measurement is why it is not merged:

| | |
|---|---|
| time spent reversing, TLM019 | **18.4 s of 2836 = 0.65%** |
| worst-case speed error per manoeuvre | 0.10 - 1.51 m/s |
| how long it survives | the Doppler update runs on **every** GPS epoch (20 Hz here, sigma 0.3 m/s) |

So the error is corrected within a fix or two and never accumulates, while a
**false positive would negate `aLong` at 90 mph** - which is the failure this
whole section of the code exists to prevent. The detector also cannot see the
manoeuvres that move under a metre net, and cannot classify the first one at
all before any fast driving has happened, because a streaming detector has no
future to look at.

The offline PC pass has the future, gets all six segments right, and is what
the GUI's fused channels use. The firmware is left alone. The design and its
validation are in the scratchpad if the balance ever changes - a car that
reverses a lot, or a six-state that stops being Doppler-dominated.

## 14. lapDist from the line, an interpolated delta, and a warning that lied (2026-10-16)

Three firmware changes, all flashed and verified on the car, plus one bug found
on the way that had been misreporting for days.

### 14.1 The predictive delta is interpolated, not snapped

`lapUpdatePrediction()` read `refBest[i]` directly. That is the elapsed time at
the **far edge** of bin i, because `lapStoreSample()` writes
`refCur[dist / REF_STEP_M]` once per fix and the last fix in a bin wins. So
early in a bin the car is compared against a point up to 10 m ahead: the delta
reads optimistic and snaps back at each boundary, a sawtooth of one bin's
travel time.

Measured against a densely sampled truth on real laps:

| | today (far edge) | interpolated | 1 m bins, no interpolation |
|---|---|---|---|
| Chuckwalla lap 9 | p95 0.315 s, worst 0.593 | **p95 0.034, worst 0.194** | p95 0.043, worst 0.227 |
| testbed lap 4 | p95 1.363 s, worst **4.101** | **p95 0.129, worst 0.795** | p95 0.147, worst 0.622 |

So interpolating the 10 m grid beats shrinking the grid to 1 m, at no cost.
Shrinking it would also have **broken** the grid: fix spacing at racing speed
is p95 2.09 m, so only **59% of Chuckwalla's 1 m bins ever receive a fix**
against 100% at 10 m, and the rest would be stored as holes. 1 m also costs
16.8 kB of RAM and needs `REF_MAX_POINTS` x10.

The interpolation falls back to the edge value when the previous bin is zero,
because a zero anywhere but the first bin is a hole, and interpolating out of a
hole would invent a delta.

### 14.2 lapDist is measured from the START/FINISH

`lapDistM` was the arc length from wherever the centreline **table** begins.
`gen_track_tables.py` rotates the tables so index 0 sits on the line, so the
two coincided - until a line is corrected on the card, which does not move the
table with it.

That is not hypothetical. Moving the testbed start/finish in the editor rolled
the GUI's centreline to follow (`np.roll`, a lossless permutation - the
geometry is identical to **0.013 m** over 675 points) and left the car
reporting a distance axis **558.3 m** out of step, with nothing to show for it:
both numbers stayed perfectly well formed.

`trackLineS()` now projects the line onto the centreline once per venue, and
`lapDistM` is measured from there. Replaying a testbed log, the car's new
`lapDist` against the GUI's distance axis:

    median |diff| 0.267 m, p95 0.477 m, max 0.547 m over 24,565 fixes

which is the +-0.50 m vertex quantisation at 1 m spacing - the two axes agree
to the limit of the projection. The table's own rotation no longer matters.

**BEST.DAT's magic went BL03 -> BL04.** A reference stored under the old origin
is still perfectly readable and completely misindexed, which is the precise
failure this change exists to end. The car now reports "BEST.DAT unreadable or
not a reference - ignored" once and re-learns.

### 14.3 The heading warning was measuring the wrong place

`trackMapTangent()` took the tangent across **index 0 of the table**,
hard-wired - the same stale assumption. Once a line moves on the card, that is
some unrelated piece of track.

The symptom said the opposite of the truth. After the testbed line was
corrected to its measured value the car answered

    !WARN,track,testbed,305.8,63.2,-117.3

while the GUI measures that same line at **1.0 degree** from its own centreline
tangent. And the two Chuckwalla warnings that had been printing at every boot
for days - "heading 37.5 is -56.3 deg from its centreline's 93.8" - were the
same false alarm: in the GUI's data that line sits at index 0 with the tangent
matching to **0.1 degrees**.

A heading check that cries wolf is worse than none, because this is the one
warning that catches a genuinely reversed line - the failure that shipped
Chuckwalla 97 degrees out and cost a session of lap timing. The tangent is now
taken at the point nearest the line, same +-15 m baseline. All four boot
warnings are gone and the check is worth reading again.

### 14.4 The car's venue table, corrected

The car was carrying a testbed line **107.5 m and 92.7 degrees** from the
master, plus an uploaded TRK pair that left two venues both called
`testbed_rev` and the forward testbed masquerading as `testbed_rev_rev`.
Corrected over the radio with `TRACKS SET` (which matches by name and updates
in place) and `TRK CLEAR`, verified by reading the table back.

Still outstanding from this round: **the full centreline in TRACKS.TXT**, so a
geometry change needs no rebuild. Scoped - int16 decimetres at 1 m spacing is
17.6 kB against the 48,028 B free, where float x/y would be 35.2 kB and leave
too little stack - but not built.

### 14.5 The HUD says when the filter is on Doppler alone (2026-10-16)

Until the mounting triad is solved, `fusePredict()` holds `aLong` at zero and
the accelerometer contributes nothing - correct, deliberate, and until now
invisible. It lasts a while: measured 272 s of driving on the slow testbed loop
and 343 s at Chuckwalla, and it only accumulates ABOVE 10 mph while the car is
accelerating or turning, so a driver pottering round the paddock can wait
indefinitely without knowing why.

The destination field's three digits now carry a percentage counting down to
the sample target, and its unit letters - k, m and h, icons 56-58, the only
three it has - are lit together while it does.

**"KMH" is not a unit of anything here.** It is the one annunciator on the
glass that is otherwise permanently dark, which is exactly what makes it free
to mean something else: lit = running on Doppler, dark = the accelerometer is
in.

**The digits belong to the lap time, and the countdown only borrows them.**
The first version of this let the countdown hold the field for as long as the
triad was warming up, which could cover a real lap time - and read as though
lap TIMING waited for the triad. It does not, and the distinction is worth
being exact about:

  * the crossing test runs on `useLat`/`useLon` from `fuseFix()`, which needs
    only `fuseReady` - set at the FIRST GPS fix - with the raw receiver as the
    fallback below even that;
  * the crossing INSTANT is interpolated between the two fixes either side of
    the line by `lapCrossTime()`;
  * a lap time is the difference of two such instants.

None of that touches the triad, which only decides whether `aLong` reaches the
speed state. Measured on the logs: **lap 1 at Chuckwalla (2:18.090) and laps 1
and 2 at the testbed (1:25.339, 1:19.115) are all timed while still on
Doppler.** So the countdown borrows the field only before lap 1, and the
LETTERS carry the status independently - a driver reads their lap time and
still knows the accelerometer has not arrived.

The number floors at 1 rather than reaching 0, because readiness needs the
confidence gain (TRIAD_MIN_GAIN) as well as the sample count. A 0 that lingered
would read as a stuck display; a 1 that vanishes reads as finished. A number
that sits still is telling the driver to go faster than 10 mph.

## 15. Lap timing in two layers (2026-10-17)

The session that produced TLM002 timed **no laps at all** while the PC found
three in the same file. The firmware's lap engine took position from the
six-state filter; the filter settled **124 m** from the receiver within seconds
of a cold-boot start, stayed 118-148 m out for all 491 s, and the lap engine
inherited that completely and silently - `lapTrack` read -1 for the whole log.

### 15.1 Why the filter was lost, and why it stayed lost

Two separate faults, and the second is what made the first permanent.

**The divergence lockout never fired.** `fuseConsecGated` counts consecutive
rejected updates and, past `FUSE_GATE_LOCKOUT`, takes the fix as truth and
restarts from it. But `fuseUpdate()` clears that counter on ANY accepted
update, and the speed and course updates go through the same function. Speed
was healthy throughout, so every rejected position was followed immediately by
an accepted speed that reset the count. The counter never got past 1.

The position gate now has **its own counter**, `fusePosGatedRun`, cleared only
by a position fix that was actually used.

**And the lockout could not have fired anyway**, because the filter was still
*accepting* fixes while 125 m out: the gate compares the fix against the state
over a 25 m radius, and a filter that is wrong but confident stays inside it.
Nothing in the filter could see this. The lap engine can - it has the receiver.

### 15.2 The layering

Lap timing is the most basic thing this system does, so it is built as two
layers with the measurement underneath:

| | source | role |
|---|---|---|
| Layer 1 | the receiver | evaluated on every fix; decides whether there is a usable position at all |
| Layer 2 | the six-state filter | laid on top, believed only while it agrees with layer 1 |

Layer 1 requires `gpsFixQual > 0` - the engine used to refuse only (0,0), so it
processed the receiver's pre-lock `2400.0000N / 12100.0000E` placeholder as a
position off the coast of Taiwan - and rejects a fix further from the last good
one than the car could physically have travelled, which is a torn NMEA sentence
rather than a movement. That test used to happen as a side effect of the
filter's innovation gate; now it is explicit and counted (`lapBad=` on the
heartbeat).

Layer 2 is judged on position and speed **separately**, at the filter's own
`FUSE_REJECT_POS` (25 m) and `FUSE_REJECT_SPD` (20 m/s, 44.7 mph). A filter can
hold position while its speed state is off - TLM002 read 22.3 mph against a
true 39.2 - and the crossing test uses speed only through a 3 mph threshold, so
there is no reason to discard a good position over a bad speed.

**The floor this buys:** lap timing can never be worse than plain GPS, whatever
the filter does.

### 15.3 The handover is a discontinuity

The crossing test is a sign change in `lineAlongPrev[]`, so switching source -
up to 25 m in one step - reads exactly like a crossing. Naively it would mint a
lap time that never happened, or swallow a real one.

Both sources' previous positions are therefore kept, and on a handover the
stored along-distance is **recomputed from the previous position expressed in
the new source's frame**. A handover then costs nothing. Where that previous
position is not available (the first fix after a re-anchor), the sample is
dropped instead, which costs one fix.

The boundary also has hysteresis - give the fused position up at 25 m, take it
back only under 15 m - because a single radius sampled at 10 Hz means a
position sitting on it hands over every fix. Neither log does this (TLM000
hands over once, TLM002 twice); it is a precaution, taken because this path has
to be dull.

### 15.4 Making the filter recover

The lap engine holds the one measurement that settles the argument, so after
`LAP_FUSE_BAD_RUN` (25 fixes, ~2.5 s) of disagreement it **asks the filter to
restart from the fix** rather than waiting for the filter to notice:
`fuseForceReinit`, honoured in the position update where the fix is already in
the tangent plane - the lockout path that was already proved.

Measured closed-loop, `fusion.Ekf6` over TLM002's raw IMU and GPS so the
recovery feeds back (`scratchpad/lap_recovery_closed.py`):

| | layer 2 usable | restarts | &#124;fused - gps&#124; med / p95 / worst |
|---|---|---|---|
| no recovery (what the car ran) | **1.4%** | 0 | 131.9 / 145.1 / 150.3 m |
| restart from the fix | **99.4%** | 2 | 1.7 / 2.6 / 80.7 m |
| restart + re-seed psi from course | 99.4% | 2 | 1.7 / 2.6 / 80.7 m |

**Two** restarts for the whole 491 s, not the 314 the open-loop replay
predicted - those were an artifact of replaying a filter that could not
respond. And re-seeding the heading measured **identically**, so it was taken
back out: reopening `P[FX_PSI]` to (45 deg)^2 already lets the course updates
pull psi back within a second. The restart stays exactly the path the lockout
already used.

### 15.5 What it does to the lap times

Replayed through the layered engine (`scratchpad/lap_layered_replay.py`, which
drives both layers from the logged columns):

| log | layer 1 only | layered |
|---|---|---|
| TLM000 forward | 7 laps: 95.093, 86.676, 151.129, 87.472, 82.226, 85.265, 90.525 | 7 laps: 95.027, 86.706, 151.167, 87.428, 82.266, 85.240, 90.570 |
| TLM002 reverse | 3 laps: 91.710, 94.760, 94.955 | 3 laps: 91.710, 94.760, 94.955 |

Same laps either way, which is the point. On TLM000 the two differ by at most
0.07 s and there is no ground truth to say which is nearer; the fused trace
does sit closer to the centreline (1.78 m against 1.96 m), which is why layer 2
is kept. On TLM002 the layered engine refuses the filter from 71.95 s onward
and the times are IDENTICAL to layer 1 - the session that was lost.

**Keeping the better estimate is not the same as betting the session on it.**
An earlier revision of this deleted the filter from the lap path outright on
the grounds that 0.05 s of unproven refinement was not worth a lost session.
That was the wrong trade to make unilaterally: the refinement is real and
wanted, and what was actually unacceptable was the filter being able to take
lap timing down with it. Layering gets both.

### 15.6 Reading it on the bench

The heartbeat now carries `lapFall=` (fixes where layer 2 was refused) and
`lapBad=` (fixes layer 1 threw out as impossible), beside `fuseGate=` and
`fuseDiv=`. A session that quietly timed laps on plain GPS all afternoon says
so, rather than being inferred afterwards from lap times that never appeared.
`LAP: timing on the <source>` prints on each handover.

## 16. Four new venues, and what OSM actually gives you (2026-10-17)

Added `big_willow_cw`, `buttonwillow_13cw`, `laguna_seca_ccw` and `sonoma_cw`
to `gui/tracks/`. Only one of the four could be fetched the way Chuckwalla was.

| venue | assembled | published | error | direction |
|---|---|---|---|---|
| Big Willow | 3944.3 m | 4023 m (2.500 mi) | **-1.96%** | CW |
| Buttonwillow 13 | 4718.6 m | 4828 m (3.000 mi) | **-2.27%** | CW |
| Laguna Seca | 3595.8 m | 3602 m (2.238 mi) | **-0.17%** | CCW |
| Sonoma (Carousel) | 4015.6 m | 4055 m (2.520 mi) | **-0.97%** | CW |

### 16.1 A circuit is usually not one closed way

`--raceway` takes the longest closed `highway=raceway` way. Chuckwalla and Big
Willow have one; Laguna Seca is **8 open segments**, Sonoma **19**, Buttonwillow
**24**. So `--raceway-loop` assembles a lap: contract the raceway graph to
junction-to-junction edges, enumerate simple cycles, and keep the one nearest
`--target-km`.

**The published lap distance is what selects the configuration.** Sonoma has
both the Carousel and the Chute mapped, so its segments describe two different
laps at once (2.52 mi and 1.99 mi); 4055 m picks the Carousel and 3202 m would
pick the Chute. That is better than hand-listing OSM way ids, which rot.

**Why not reuse `fetch_road_loop`'s cycle finder**, which does the same
contraction: it takes the *shortest* cycle through each edge, and Sonoma's full
course is never the shortest through any of its own edges. With A = turn 4 and
B = turn 7 there are three cycles - Carousel+Chute, Chute+rest, Carousel+rest -
and the full lap is the last one, which is longer than Carousel+Chute. It
cannot be found that way at all.

### 16.2 Three things went wrong, each caught by a measurement

**Buttonwillow has two unrelated raceway mappings in OSM**, 1.2 km apart: the
real road course as 24 connected segments carrying its corner names (Cotton
Corners, Riverside, Esses, Sunrise, Sunset, Bus Stop, Star Mazda, Lost Hill,
Sweeper, Grapevine), and a separate closed way to the north-west. A closed way
is trivially a cycle, so the finder took it and produced a 4202 m
"Buttonwillow" lap with **every named corner of the circuit 144 to 1212 m off
it**. The length check could not catch that - 4202 m looks plausible for a 3.0
mile venue mapped short. What caught it was asking which named segments lie ON
the assembled lap (`scratchpad/coverage.py`).

The fix is `_component_at()`: the search is confined to the connected component
containing the node nearest the coordinates given. The coordinates are for
exactly this, and continuity is a stronger criterion than any length check.

**At Buttonwillow the DRAG STRIP is the front straight.** The name filter that
keeps a lap off the pit lane was dropping it, which took the best lap from
4822 m (-0.1%) to 2840 m (-41%). A name is a guess about a venue, and at Sonoma
the same guess is right - "Dragstrip" there is separate tarmac 9.7 m from the
straight. So `RACEWAY_DROP` is no longer a verdict: if the strict filter leaves
no lap within `RACEWAY_TOL` (2%) of the published distance, the fetch retries
with `RACEWAY_DROP_MIN` (pit lane only) and says it did.

**An assembled lap can reverse on itself at a junction.** Sonoma's came out with
one vertex turning exactly 180 degrees - 10.9 m out to a node and 23.6 m back
past where it started, where two short parallel stubs meet. Valid as a graph
walk, nonsense as a racing line, and it breaks projection: `project()` tracks
the previous match within a window from the track's self-approach (9.5 m at
Sonoma), and a step that reverses walks the tracker off the back of its own
window. Measured over six noise draws, 2 of 6 put 23-25 points tens of metres
out, all at that one spot; narrowing the window to 4 m made it 1591 points,
because once lock is lost a narrow window cannot re-acquire.

`_despike()` now deletes any vertex whose turn exceeds 150 degrees and repeats
until none is left - the tightest hairpin at these venues turns about 7 degrees
per metre, so nothing real is near the threshold. It removed 2 vertices at
Sonoma (-22 m) and 2 at Buttonwillow (-94 m), and Buttonwillow's minimum
self-approach went from 13.7 m to 30.1 m: those spurs were what made the track
nearly touch itself.

### 16.3 What each one is verified to do

Through `laptiming.py` itself, not by inspection
(`scratchpad/verify_venues.py`, three independent noise draws each):

* **projection is single-valued** - drive the centreline with 1 m of noise and
  every one of 3944 / 4719 / 3596 / 4016 points lands back where it came from.
  **Zero** points snapped to another part of the lap at any venue;
* **laps are found** - three synthetic laps at 30 m/s come out as 2 complete
  laps at every venue, within 0.12 s of the exact figure;
* **s = 0 is on a straight** at Big Willow and Buttonwillow and on a 951 m /
  344 m radius at Laguna Seca and Sonoma. This matters because the firmware
  derives the start/finish bearing from the centreline tangent there, and a
  line sitting mid-corner is how Chuckwalla shipped 97 degrees out.

### 16.4 What is provisional

**s = 0, deliberately.** The user corrects start/finish lines in the Track
Editor; these are placed at the pit lane's midpoint projected onto the
centreline (Laguna Seca until 2026-12-28, when it moved 21 m back to the
checkered line on satellite imagery; Sonoma), or the midpoint of the longest straight (Big
Willow, which has no pit lane in OSM, and Buttonwillow, whose "Pit / Fire Road"
midpoint projects onto a 26 m hairpin - the longest straight there is the 834 m
front straight, which is where the line actually is).

**Sectors are even thirds**, flagged as placeholders in each file's `source`.

**Buttonwillow is the one to distrust.** Before de-spiking it matched 4828 m to
6 m; after, it is 2.27% short, which means the real configuration goes round
something this route cuts across. It is also the only venue whose published
length sources disagree (2.68 to 3.10 miles). The Track Editor's "Build
centreline from laps" is the way to settle it - one driven session beats any
amount of OSM.

**No firmware tables.** `gen_track_tables.py` emits float x/y, 8 bytes a point,
so these four would add ~126 kB of flash to the 183 kB the sketch uses now
(`.text` 181,096 + `.relocate` 1,940 = the 183,044-byte `.bin`; it was
173 kB when this was written).
That is affordable but pointless now that the per-venue SD loader
(int16, lazy-loaded, 17.2 kB a venue) carries them - these centrelines are
exactly what it is for. (It was half built when this was written; section
17 is it finished, and on 2026-10-21 the car read **nine** `*.TRK` off the
card and published all nine.)

## 17. A venue per file on the card (2026-10-17)

Four new centrelines arrived with nowhere to put them. Compiled in, Big Willow,
Buttonwillow, Laguna Seca and Sonoma are 126 kB of flash as float metres, and
every one of them would need a reflash to correct its start/finish line - the
one value in the lap engine that fails silently, and the one Chuckwalla shipped
97 degrees out through four sessions and 34 real crossings. So a venue is now
one text file on the card: `<NAME>.TRK`, carrying its centreline, its line, its
sectors, its lap length and its projection window.

### What the car reads, and when

Two halves, and separating them is the whole design.

**Discovery, at boot**, reads only each file's header - a few hundred bytes -
and registers the venue. Every venue on the card is then in the table and can
be auto-detected, forced, listed and reported. Nothing waits on the points.

**The load** happens once, when the car turns out to be at that venue:
`ctrkConsider()` runs on every fix, compares the fix against each venue file's
start/finish, and reads the one that wins. Measured on the bench:

| venue | points | read |
|---|---|---|
| testbed | 675 | 56 ms |
| chuckwalla | 4305 | 322 ms |
| chuckwalla_rev | 4305 | 311 ms |

320 ms is a stall, so where it lands matters. It lands in the paddock on the
first fix of the day, standing still, because that is the first moment the car
knows where it is. A venue the ground station FORCES loads immediately too -
`TRACK <n>` is a statement about where the car is, and it is the only way to
load one in a pit lane with no sky.

The only case that can stall mid-lap is a direction change at a venue with two
files, because both directions share one start/finish and only a crossing can
say which is being run. It costs about three fixes, once.

### Why int16 decimetres

4 bytes a point against 8 for float metres. Buttonwillow's 4719 points are
19 kB instead of 38, and `CTRK_MAX_POINTS 5200` costs 20.8 kB of SRAM for
whichever venue is resident - against 25.7 kB still free afterwards, so float
would not have fitted at all.

The step costs nothing measurable. Projecting the same noisy fixes onto the
decimetre centreline and onto the float one:

| venue | s differs, p50 | p95 | max |
|---|---|---|---|
| big_willow_cw | 0.029 m | 0.099 m | 0.24 m |
| buttonwillow_13cw | 0.069 m | 0.163 m | 0.37 m |
| laguna_seca_ccw | 0.033 m | 0.101 m | 0.30 m |
| sonoma_cw | 0.062 m | 0.473 m | 0.61 m |
| chuckwalla | 0.027 m | 0.098 m | 0.29 m |

Against the 1.07 m of inter-lap scatter that projecting onto a centreline
exists to remove in the first place (and the 8.2 m a speed integral gives), the
largest of those is noise. +-3276.7 m from the origin is the hard limit; the
exporter checks it and would refuse a circuit over about 6.5 km across.

### Text, with a CRC

Same reasoning as TRACKS.TXT and CAL.TXT: the one time this data was wrong,
being able to read it with the card in a laptop was what would have helped
most. A 4719-point venue is 51 kB of text, which a card does not notice.

What text does not give you is a check, so the header carries one:
CRC-16/CCITT-FALSE over the PARSED points as little-endian int16, x then y. It
catches a truncated file, a dropped line and a mis-scaled export - none of
which a per-line checksum can see - and a file that fails it is refused once
and not retried for the rest of the session.

### Sectors move out of BEST.DAT

They used to reach the car only inside BEST.DAT, which holds ONE reference lap
for the whole car - so the boundaries in it belonged to whichever venue was
driven last, and a Buttonwillow sector 1 applied at Laguna Seca splits the lap
at a number that means nothing. They are a property of the venue, so they now
travel in the venue's file and are applied when its centreline loads. `SEC`
still moves them and still wins until the next load.

Verified on the bench: force the venue, set 176.12/441.26, write the file,
scramble the live pair to 50/100, re-scan, force the venue again - and the
file's pair comes back.

### Two writers, one format

`gui/export_trk.py` writes these from `gui/tracks/*.json`, and the Track
Editor's "Write card file" button calls the same function - so the CLI and the
button cannot drift, and neither can drift from the json, which the button
refuses to export around if there are unsaved edits on screen.

The car writes them too: `TRACKS FILE <venue>`, from a centreline it already
holds. That exists mostly because the parser could not otherwise be run at all
before a weekend - the command set has GET, DEL, REN and MKDIR but no way to
write a file to the card - and it seeds a card from the car as a side effect.

The two implementations were then checked against each other, which is the
part worth keeping: the car wrote `TESTBED.TRK` from its compiled float table,
it was pulled back over the radio, and compared against what the exporter
writes from the json. Every header field identical; 60 of 1350 coordinates
differed by one decimetre. The cause was rounding - `np.rint` is half-to-even
and C's `lroundf` is half-away-from-zero - and after matching the exporter to
the firmware the two files are **point-for-point identical with the same CRC**,
from two independent sources of the same geometry.

Exports are also reproducible: the header carries the TRACK's own `fetched` and
`edited` dates rather than the clock, so two exports of an unchanged venue are
byte-identical and a card can be diffed against `gui/tracks/sd` to see whether
it is current.

### A latent out-of-bounds read, found on the way

`trackMapFor()` looked a slot's centreline up in `TRACK_MAP_OF[]`, a GENERATED
table with one row per compiled default, and indexed it with a SLOT number -
but slots have been dynamic since TRACKS.TXT could add venues, and a fifth
venue read off the end of it. `trackSlot[].map` holds the same answer, derived
by name when the venue is set, and is correct for every slot however the table
was assembled. The generator no longer emits the table at all.

Three more hazards closed in the same pass, all of the same shape - state
cached against a slot id that is no longer a stable identity:

- the windowed projection's continuity (`trkLastIdx`) was invalidated when
  `trackId` changed, but a slot's centreline can now change under it; keyed on
  the map pointer as well. A windowed search from a stale index does not fail
  loudly, it snaps onto whatever is nearest and reports a confident wrong
  distance.
- `lineSVal`, where the start/finish sits along the centreline, was cached the
  same way.
- `TRACKS LOAD` rebuilds the table, which moves indices, so it now drops the
  resident centreline and re-scans.

### BEST.DAT tags its lap by name, not by position (BL05)

BEST.DAT used to tag its reference lap with a slot NUMBER, and "not worth
breaking the format for today" lasted about an hour. The table those numbers
index is assembled at boot from TRACKS.TXT and whatever `*.TRK` files the card
holds; the file outlives every edit to either, with a card swap and a file copy
entirely possible in between. Add a venue, delete one from the middle, rename
one, and the same number is now a different circuit.

The failure is the quiet kind. The reference is indexed by distance into the
lap, so applying Chuckwalla's 132 s profile at the testbed does not error - it
hands the driver a confident delta against a lap that never happened here.
Stopping exactly that is the tag's only job, and a tag that can go stale cannot
do it.

So the header carries `char track[20]`, the venue's own name, and the resident
`bestTrackId` index became `bestTrackName`. The two places that asked "is this
reference for where we are?" by comparing indices now call one function:

```c
static bool bestHere(void) {
  if (!bestTrackName[0]) return true;             // "any venue", as uploaded
  if (trackId >= trackSlots()) return false;      // we don't know where we are
  return strcasecmp(bestTrackName, trackName(trackId)) == 0;
}
```

Three things fall out of it:

- **A reference for a venue the card no longer carries now matches nothing.**
  Under the index version it held a number that might well match some other
  venue's slot. Under this one `lapComplete()`'s `foreign` test is true
  everywhere, so the first lap of the day replaces it rather than the car
  carrying an unusable reference all weekend. Boot says so out loud - *"no such
  venue on this card - it will not be used"* - because that state used to be
  indistinguishable from a usable reference until a lap was timed and no delta
  appeared.
- **The wire protocol keeps its numeric `REF BEGIN <trackId>`.** That index is
  resolved against the live table within the same command sequence, seconds
  after the GUI read the table, and never stored. What gets stored is the
  resolved slot's name.
- **`REF CLEAR` drops the tag with the reference**, which it did not before.

BL04 -> BL05 because 20 bytes of name moved into the header: an old file read as
a new one would take its name out of what used to be `lapMs`, `count` and the
sector boundaries. Nothing about the profile itself changed, and the magic still
had to.

Proven on the bench, over four boots: the BL04 file already on the card was
rejected and re-learned; a reference uploaded for slot 0 came back after a power
cycle as *"best lap from BEST.DAT: 80.000 s, 8 points, for testbed"* and
reported `!BEST,80.000,auto,testbed,8`; one uploaded for slot 3 stored
*chuckwalla_rev* and said what it replaced - *"for chuckwalla_rev - replaces
80.000 s for testbed"*; `REF CLEAR` left the card with no reference at all.

### What is not tested

The CRC-rejection branch. The accept path is proven - the car read back three
files it had written and published all three - but there is no way to put a
corrupted file on the card from here: the command set can read, rename and
delete, not write. It is five lines sharing the `crc16()` that the accept path
exercises.

### Overriding the detected venue: "VENUES" (2026-10-17)

The Lap Timing dropdown is the one control that can tell the car where it is,
and it earns that twice over. The car names a venue itself, but only on a
start/finish CROSSING - so for the whole of an out-lap, and the whole of a
session that has not started, "auto-detect" means no lap clock, no sector
split and no distance axis. And two configurations sharing one line can only
be told apart by someone saying which one they are on.

So the dropdown has to list every venue the car has, the `*.TRK` ones off the
card included. It was filled from the `TRACKS` burst, which is the wrong source
for it. `!TRACKDEF` carries name, lat, lon, heading, half width, map flag, lap
length and source - right for the Track Editor, ~75 bytes a venue, and a card
with a season on it is eight to sixteen venues. That is a 600-1200 byte burst
down a radio shared with 40 Hz telemetry, at the one moment the ground station
has also just asked for six other things. One line lost is one venue silently
missing from the list, and it was observed: slot 0 did not arrive.

`VENUES` answers the narrower question in the spare airtime, borrowing
`fillService()`'s trick for the same reason that exists - the present must
never be dropped to describe the table:

```
VENUES      -> !VENUE,<i>,<n>,<name>,<source>  one per 4 ticks, then !ENDVENUES,<n>
VENUES <n>  -> that one line, at once
```

Ten names a second, ~25 bytes each, nothing displaced. The index AND the total
ride on every line, so the ground station can tell a lost name from a short
table, and recover it for one line instead of the whole listing again - which
`_end_venues()` does, bounded at three rounds, and says so in the status bar
rather than quietly showing a list one venue short.

`<source>` is where the centreline came from - `card`, `file`, `flash`,
`upload`, `none` - and the dropdown shows it, because "which of these came off
the SD card" is exactly the question being asked of the list: a card venue is
corrected with a file copy, a compiled one needs a reflash, and one with no
centreline times laps by integrating ground speed. `card` and `file` differ
only in whether that venue's points are the ones in SRAM, which is no use to
someone picking a venue, so the GUI shows both as "SD card". The word was
duplicated inline in the `!TRACKDEF` loop and is now one `trackSource()`
shared by both listings, so they cannot come to disagree about a slot.

On the bench: `VENUES` returned four lines at 0.65/0.75/0.84/0.94 s and
`!ENDVENUES,4` - exactly the ten a second intended; `VENUES 2` repaired one
line on its own; `VENUES 99` gave `!ERR,no such venue`; `TRACK 2` replied
`!TRACK,2,chuckwalla,forced`; and the listing taken after that forcing showed
chuckwalla as `card` where it had been `file`, the source word tracking which
venue is resident. Offscreen, the dropdown fills from eight venues, sends
`TRACK 2` on picking the third, notices two dropped lines and repairs them, and
still fills from `!TRACKDEF` alone for a car running older firmware.

### Correcting a centreline by hand (2026-10-18)

The geometry was the one part of a venue the Track Editor could create but not
correct. The line, its bearing, its width and both sector boundaries are
draggable; the centreline could only be re-fetched from OSM or rebuilt from
laps, so where the map has a circuit slightly wrong - or mapped down the wrong
side of a kerb - the only repair was 4300 numbers in a json file.

**What is dragged is not the 1 m points.** There are thousands, and moving them
one at a time leaves kinks between them that the projection reads as curvature
spikes. `gui/centreline_edit.py` derives a sparse CONTROL POLYGON from the
curve already on disk, the user drags that, and the 1 m points are regenerated
from the spline through it. Three things had to be true for that to be worth
having, and two of them were not true on the first attempt:

**1. Turning edit mode on must not move the line.** Ramer-Douglas-Peucker at a
0.5 m chord tolerance left Chuckwalla **10.2 m out** in the corners: a
tolerance on the chord says nothing about the spline through it. Two fixes.
Seed each control point's tangent from the ORIGINAL 1 m curve rather than from
its neighbouring control points - that alone halved it, to 4.0 m. Then refine:
renormalise, find every stretch still further than the target from the
original, insert a control point at the worst spot in each, repeat. Whole
stretches per pass, so it converges in two or three rather than fifty. Result
across all eight venues, 0.25 m target: **0.17-0.39 m worst, ~0.06 m rms, for
25-202 handles** (one per 19-27 m). The panel prints the figure; nobody has to
take it on trust.

**2. A drag must move the curve one metre per metre.** The first rule handed
the dragged point's tangent back to the automatic neighbour estimate, which
reads well - "keeping the old angle holds the curve in a direction that
belonged to where the point used to be" - and measured badly: gain up to
**2.6** (the curve moved 12 m for a 4.7 m drag), because the three-point
estimate swings a long way when one neighbour is much nearer than the other.
Carrying the tangent with the point gives **1.00 on every venue and every
handle**. Turning the curve is the tangent handle's job, deliberately a
separate gesture. `scratchpad/cl_drag_gain.py` is the measurement.

That second finding also exposed the cause: `derive()` was placing handles 1.9
m apart, and a close pair is what makes a drag ill-conditioned - the span
between them is short, so the tangent estimate across it is meaningless. No two
handles are now left within `MIN_HANDLE_GAP_M` (4 m) along the lap. The cost is
visible and accepted: Sonoma can then only be fitted to 0.39 m rather than
0.25, and the editor says which limit bound it.

**3. The result must be an ordinary centreline.** Renormalising is arc-length
resampling through `fetch_track.resample_closed()`, the same function that
spaced every other track here, so a hand-corrected venue is the same kind of
object as a fetched one and nothing downstream knows the difference. Checked:
uniform spacing to the same 0.0246 m spread Chuckwalla already ships with (it
is the 0.01 m coordinate rounding, not the resampler), `s` consistent with the
geometry, `project()` valid over every point, and the whole chain through
`export_trk` to a `.TRK` the car reads - a 2.0 m correction survives the
decimetre quantisation at 0.068 m.

**The UI.** A `*.TRK`-sized lap carries 25-202 control points and an
interactive item each would make panning stutter, so handles are pooled and
only the control points IN VIEW get one, rebuilt on pan and zoom. That also
matches how the job is done: zoom into the corner that is wrong, fix it, move
on. Shift+click the curve adds a handle - placed ON the curve with the curve's
own tangent, so adding one moves nothing - and Ctrl+click removes one. Handle 0
is refused: it is s = 0.

**What it costs downstream** is the part worth being loud about. `s` is
measured along the centreline, so every reference lap and both sector
boundaries are indexed against the OLD curve, and `anchor_moved_m()` will NOT
catch a centreline edit - it measures where s = 0 went, and s = 0 can sit
exactly where it always did while the curve beneath it moves metres. So Apply
counts the reference laps on disk for the venue and names them. Changing venue
leaves edit mode, because control points are positions in one curve's frame
and carrying them across would apply one venue's corrections to another's
geometry, plausibly.

### Tracing a venue from nothing (2026-10-18)

Asked whether creating a centreline for an unknown venue was already possible,
the honest answer was "two thirds of it". Both creation paths needed something
to exist already:

| path | needs |
|---|---|
| Centreline from map | the circuit mapped in OpenStreetMap |
| Build centreline from laps | a log that drove it, AND a line good enough to find the laps with |
| Edit centreline | a centreline to derive control points from |

A venue in neither - not mapped, never driven - had no path at all. That is not
a corner case: it is every new circuit before its first test day, and most club
venues, which OSM maps as a car park.

**"Draw centreline"** closes it. Shift+click round the loop over the imagery and
the control-point machinery already built does the rest: the spline through the
clicks, arc-length resampling to 1 m, and a track dict of the same shape
fetch_track produces for a circuit it found in OSM. It then drops straight into
"Edit centreline" with handles derived from what was just traced, because a
traced loop is a first pass.

Two things the drawing has to get right because nothing downstream can recover
them, and one the test caught:

- **Direction.** A `.TRK` file has no reverse flag - the order of a card
  venue's points IS its direction - so a loop drawn backwards times laps
  perfectly and runs distance the wrong way round the circuit. The panel names
  the rotation sense as it is drawn and there is a Reverse, which rolls by one
  so the first point stays first (the same reason `reverse_track()` does).
- **Provenance.** `build_track()` credits OpenStreetMap, because until now
  everything that called it came from OpenStreetMap. A traced curve did not, so
  `drawn_track_data()` overwrites the attribution and adds a `geometry_note`
  saying it is traced over aerial imagery, not surveyed and not from a driven
  lap. Which is fine, and for the reason laptiming.py's own header gives: lap
  deltas project both laps onto the SAME curve, so its error is common to both
  and cancels. It has to be stable, not correct.
- **A click has to land where it was clicked, not at the end of the list.**
  Appending works only while points are laid down in order. Remove one from the
  middle, click a better one in, and an appending editor crosses the loop over
  itself - measured on a 16-point oval, 1453 m became **1901 m** and the
  closest self-approach, which is the hard ceiling on the projection window,
  fell from 59 m to **0.7 m**. `ce.nearest_span()` inserts into the span whose
  segment the click is nearest, which also appends correctly while tracing: a
  click past the end of a partial chain is nearest the long closing chord.
  Finish now warns when the self-approach is under 15 m, because on a traced
  loop that is almost always a stray point rather than a real hairpin.

One inconsistency fixed on the way: `build_track()` reports the length of the
dense curve handed to it rather than of the 1 m points it produced, so
`length_m` and `s[-1] + spacing` disagree slightly in every track this project
has fetched. Harmless there and not worth changing under fetch_track.py, but
`drawn_track_data()` recomputes both from the resampled points so a traced
venue is at least self-consistent - as `reanchor()` and `track_data()` are.

Checked offscreen with no network, no log and no existing track: a 16-point
oval traced in becomes 1453 points at 1.00 m and 1452.63 m round against the
1453 m the preview showed, `project()` accepts all 1453, the derived handles
reproduce it to 0.140 m, and nothing is written to disk until "Save track".

### Two lap detectors, and the four reasons they disagreed (2026-10-18)

*Since 2026-12-27 both detectors take their rules from
`laptiming.start_line_events()`, so the arming and speed-gate details below are
history. The current rules are in `lap-counting.md`.*

TLM002 showed **2 laps in Lap Analysis and 3 in the Track Editor** - 1:31,
1:34, 1:34. Reproduced on the first try, and it was not one bug but four.

The two tabs do not and should not run the same detector:

| | boundary | gates |
|---|---|---|
| Lap Analysis | `s` crossing 0, the centreline's own seam | arming, lap floor |
| Track Editor | `along` crossing the start/finish LINE within its half-width | the firmware's, because it exists to predict the car |

Different detectors on one lap is fine - the two agree to 0.06 s on every log
in `sample_logs` - as long as they agree on *how many laps there were*. They
did not:

1. **The windowed projection has no way out of a local-minimum trap.** A tight
   corner taken wide puts a ridge in the distance-against-`s` profile, and a
   window narrow enough to survive the self-approach test (0.4 x 32 m = 13 m on
   the testbed) cannot climb over it. On TLM002 the match sat at s = 441 for
   **43 s** while the car actually ran 420 -> 670 -> 130, with `|lateral|`
   reaching **110 m** against a true 1.4 m - and because the leg it was stuck
   on runs the other way, `s` travelled *backwards* through the start/finish and
   the 1:31 lap simply never happened. `project()` now re-seeds from a strided
   global scan when its own answer is further away than any track is wide
   (`lost_m`) AND the global look is decisively closer - which a neighbouring
   leg cannot be, because that is nearer than the self-approach. One re-seed
   fixes TLM002; the other nine logs trigger none.
2. **The arming rule threw away the first crossing of nearly every session.**
   `crossings()` demanded a quarter of a LAP of `d` before a crossing counted.
   That looks like the car's 100 m latch and is not: a session beginning within
   a quarter lap *before* the line starts unarmed, and the line is where you
   park. It is now the firmware's `lapArmed`, state for state: 100 m of
   along-lap progress since the last crossing, the venue-identifying crossing
   armed outright (the car's `trackId == TRACK_NONE` branch), and the crossing
   after it needs no travel at all because that branch leaves `lapArmed` set.
   That last quirk is not academic - TLM004 crosses the line twice 8 s apart.
3. **A lap under the floor must still restart the clock.** `lapComplete()` sets
   `lapStartMs = nowMs` whether or not it reported the lap, so the car measures
   the next lap from the rejected crossing. `find_laps()` kept the older one and
   called TLM004's first lap 1:29.11 where the car says 1:21.12. The floor is
   also 15 s now (`LAP_MIN_SECONDS`), not 10.
4. **The Track Editor was reading the trace raw.** One spliced NMEA sentence -
   TLM004 has exactly one, at t = 150.68, speed 44800 mph, the line geometry
   reading 8.9 million metres - sends `along` hugely negative and back, which
   looks exactly like a pass over the line. It invented a crossing and started
   lap 1 from the phantom. The editor now conditions the trace through
   `filters.apply_filters` like Lap Analysis does, which is rejection only: the
   low-pass is off by default and excludes lat/lon even when on, because
   smoothing a position moves the lap time.

The speed gate (`LAP_MIN_SPEED_MPH`) is now plumbed from both tabs and the
Estimator Setup comparison into `find_laps(moving=...)`; without it the first
crossing has to arm itself like any other, which is the conservative fallback
for a caller that has no speed.

Measured after, on ten logs across three venues - the same venue and the same
line in both tabs, picked by median distance and then by which way `s` runs:

    log                      laps  before   worst difference
    TLM000 testbed            7     7       0.030 s
    TLM001                    1     0       0.036 s
    TLM001 testbed round2     5     4       0.052 s
    TLM002 testbed_rev        3     2       0.037 s
    TLM003                    2     1       0.014 s
    TLM004 testbed track      3     4       0.014 s
    SYNTH_LAPS                4     3       0.154 s
    TLM017 chuck rev          1     0       0.022 s
    TLM019 qualification     11    10       0.061 s
    TLM021                    0     0       -

Lap for lap, every log, and the NUMBERING agrees too, which it did not before:
four of those logs had every lap one out between the two tabs, so "lap 3" in
one was "lap 4" in the other and on the car. The residual 0.01-0.06 s is the
one thing that cannot be removed - the arc-length seam and the geometric line
are not the same locus, and each interpolates its own crossing instant.

`scratchpad/lap_agree_test.py` drives both real tabs through their own
`open_log()` and asserts the counts, the numbering and a 0.25 s tolerance on
four logs. Two things worth knowing about the older diagnostics: `sim_lapeng.py`
still carries the pre-track-file line table (`MARK`/`NEW` hard-coded), so its
lap counts are not comparable to anything the GUI now does, and `suite_guard.py`
was silently passing a suite list written with full paths - it compared
`C:/.../lt_moving` against `lt_moving` and found no match, so every patch script
in such a list read as clean.

One more thing this turned up, in the venue pick rather than the detector: the
Track Editor's `_auto_pick_track()` scored candidates by median distance to the
centreline, and **a venue and its reverse are the same curve** - testbed and
testbed_rev come in at 2.51 m each, to the centimetre, on TLM002. Geometry
cannot tell them apart; the data can, because `s` runs forward along one and
backwards along the other (+3184 m of net progress against -3184 m). Picking the
other one gives a trace that looks perfect on the map and times no laps at all,
which is how TLM002 presented in the first place. Candidates now within 1 m of
the best are settled by net progress, and the panel says so.
`scratchpad/dir_pick_test.py` checks three logs, two of them reverse sessions.
`estimator_tab.py` still picks by median alone; its three estimator rows share
one track so they stay comparable, but a reverse session reads as no laps there.

And finally, left alone deliberately: `project()` returns `valid` from whether
the fix was finite, never from how far the match ended up. A session recorded at
the wrong venue projects "successfully" onto every centreline on the card -
TLM017 sits 18.7 m off chuckwalla_rev's with 17,545 samples past 60 m - so a
plausibility check on `|lateral|` would be the next thing worth having.

### Deleting a venue (2026-10-18)

Three ways to create a venue - fetch it from OSM, build it from laps, trace it
over the imagery - and no way to remove one. `gui/tracks/` is the single source
every venue list in the app is built from, so a centreline traced in the wrong
place, fetched for the wrong junction, or saved twice under two names followed
you into Lap Analysis, the Live tab, the estimator's venue search and
`gen_track_tables.py` for ever. Worse than clutter: **two plausible candidates
for one circuit is precisely the condition that makes an auto-pick pick wrong**
(the testbed and its reverse scored 2.51 m each, to the centimetre).

"Delete track..." in the Track Editor, beside "Save track". Four decisions
worth recording:

**Renamed, not unlinked.** `<name>.json` becomes `<name>.json.deleted` beside
itself, numbered `-2`, `-3` if that is taken, and the report pane prints the
path. Both `Track.available()` and `paths.list_names()` select on the `.json`
extension, so the renamed file leaves every list in the app at once while
staying in the directory the person who deleted it will look in. `os.replace`
within one directory is atomic: there is no window in which a venue is
half-gone. The reason to keep it at all is that *what makes a centreline bad is
a judgement made in front of a map*, and that same file carries the
hand-measured start/finish line - a session's work of its own, and not what
anybody means to throw away along with a bad trace.

**The card file goes with it**, found by the `VENUE` line in the `.TRK` header
rather than by rebuilding the 8.3 name - `short_name()` mangles words to fit
the budget and numbers collisions, so `testbed_rev` is `TESTBREV.TRK` and could
have been `TESTBRE2.TRK`. The header is what the *car* reads to decide which
venue a file holds, so it is what decides here. The move is **all or nothing**:
if the card file cannot be moved the json is put back, because a `.TRK` in
`gui/tracks/sd` for a venue nothing on the PC describes is exactly the
disagreement "Write card file" refuses to create, and the next person to sync
that directory would copy it onto a card.

**Reference laps are listed, never deleted**, both in the confirmation and in
the report. And **nothing is sent to the car** - a copy on its card, or its row
in `TRACKS.TXT`, stays until it is removed there. Both are stated rather than
silently assumed, because both are things the person deleting a venue is
entitled to think they just dealt with.

**The other tabs now hear about it.** Lap Analysis and the Live tab build their
venue combos once, at construction, so a delete would have left them listing a
file that is gone - and a RENAME has had the same hole in it since "Save track"
learned to rename, offering the old name and raising `FileNotFoundError` from
inside a signal handler when it was chosen. `TrackEditor.tracks_changed` is a
callback the window sets, exactly like `conn_changed` and `port_guard`;
`reload_tracks()` on each tab keeps the selection **by name**, since the index
moves when a venue earlier in the alphabet goes, and returns the name it lost.
That return value is the point: a combo that silently reads `big_willow_cw`
while the laps on screen were timed at the testbed is the quiet mislabelling
this project keeps finding, so the window says so in the status bar - and that
message deliberately overwrites the Track Editor's own "deleted X", which went
out first for that reason. The Estimator tab needs nothing: it enumerates
`Track.available()` afresh every time it searches a log for a venue.

`scratchpad/track_delete_test.py` drives the real `AnalysisWindow` offscreen
against a throwaway venue in an isolated `TSL_DAQ_DATA` - so a test can never
delete one of the nine real ones, which it then asserts - and checks eight
things: the venue is in all three one-shot lists, No changes nothing on disk,
Yes moves both files aside with their contents intact, the reference lap
survives and is named, the venue leaves every combo, the Live tab drops its
projector and falls back to "(no track)", renaming the file back restores it
everywhere, and a second delete numbers its backup instead of overwriting the
first.

### Offline map tiles for a venue (2026-10-18)

`fetch_tiles.py` could already pre-download an area from the command line, with
a centre, a radius and a zoom range. That is the wrong three numbers to ask a
person for standing in front of a map: the radius has nothing to do with the
shape of a circuit, and the zoom range has to be guessed against a service
whose depth varies by venue. "Save map tiles..." in the Track Editor asks for
none of them - it reads the view and the centreline.

**Two layers, because detail is only worth having where anyone looks.** A
viewport at the deepest zoom is thousands of tiles of desert:

  * the whole **current view**, at the **current zoom**, once - the context you
    pan around in;
  * the tiles the **centreline** runs through and the ones **inside the loop**
    it makes, at **every zoom from the current one to the deepest the service
    has here** - that is where a person actually zooms in, to put a
    start/finish line on a kerb or see which side of an apex a trace went.

Measured on the testbed fitted to a 1200 px window: the gate is **110 tiles at
z21 against 378 for the whole view, 29%**, and the saving grows with the square
of the zoom.

**The view is an input, not a detail.** The overview layer is literally "every
tile in the current view", so a track hanging off the edge has no overview tile
on that side - and that is discovered at the circuit, the one place it cannot
be fixed. So the button measures it (`517 of this track's 675 centreline points
are outside the current view, 77% of the lap`) and offers to fit the view
rather than guessing. The zoom comes from `mapview.zoom_for_resolution()`, the
same expression the map uses to choose what to draw, so "the current zoom
level" means the level on screen rather than one this code invented.

**The depth is probed, never assumed.** Above its last real level this service
answers HTTP 200 with a flat grey square, and caching those is worse than the
gap: the map prefers the finest level ON DISK, so a grey z21 tile hides real
z20 imagery underneath it - 1056 of them were once found at z20 over
Chuckwalla. `probe_max_zoom()` walks up one tile at a time from three points
along the lap and takes the **shallowest** answer, so the level in the plan is
one the whole circuit has. Real answers, asked this session, in under 1.5 s a
venue:

```
venue                 z_fit  z_deep   tiles   missing      MB
big_willow_cw            17      19     249       117     1.6
buttonwillow_13cw        17      19     214         7     0.1
chuckwalla               17      19     243         0     0.0
laguna_seca_ccw          17      19     212        85     1.2
sonoma_esses_cw          17      21    1522      1301    17.8
testbed                  19      20      59         0     0.0
```

Chuckwalla stops at z19 and the testbed at z20, which is what the old PRESETS
table hard-coded for exactly those two venues - and Sonoma goes to **z21**,
which nothing knew, because nobody had asked.

**The gate's geometry.** Everything is computed in *fractional tile
coordinates* (`tile_frac`), which is Web Mercator scaled so one unit is one
tile: tile (x, y) is the unit square, a centre is (x+0.5, y+0.5), and every
test is planar with no metres and no trigonometry. The ribbon densifies the
centreline to a tenth of a tile before binning - 1 m points against an 8 m tile
nearly always land in the same tile or the next, but a segment that **clips a
corner** can have both ends outside the tile it crosses, and that tile would
come out blank with a sliver of track over it. The interior is a **scanline**,
one row of tiles at a time, crossings sorted and filled in pairs: the even-odd
rule, so a figure-of-eight behaves sensibly instead of needing a winding
convention, and the cost is rows x segments rather than tiles x segments, which
is what makes it cheap enough to run per zoom level. Checked against a
brute-force point-in-polygon on a figure-of-eight: **identical, both lobes**,
and against pi r^2 on a circle: **+0.1% at z21**.

**"Encloses an area" is two questions, not one.** A point-to-point course fails
the first (its ends are 797 m apart); an out-and-back traced up and back 8 m
apart passes that and fails the second. `4 pi A / L^2` is 1 for a circle, and
measured: **0.15 (the Sonoma esses) to 0.56 (the testbed)** for real venues
against **0.025** for that out-and-back. `MIN_COMPACTNESS` is 0.05, and the
rule is self-correcting at the boundary - a loop narrow enough to fail it has
almost no interior beyond the ribbon, so dropping the interior costs nothing
exactly where the test is least sure.

**Size, before anything is downloaded**: the per-zoom table, how many are
already on disk, the megabytes and a time estimate, and `TILE_KB` is now
**14.0** rather than 25 - measured over the 6933 tiles in `gui/tiles` (mean
13.0 kB, median 13.8, p90 17.3). An estimate that overstates by two gets
ignored. Below a megabyte it says kB, because "about 0 MB" is not an estimate.
Stopping is free: cached tiles are skipped, so a second run costs only what is
missing, and the progress dialog carries a live rate and ETA.

`scratchpad/tile_plan_test.py` checks the geometry with no network at all;
`tile_button_test.py` drives the real widget offscreen with the service faked
at z20 - the refusal and the refit, that nothing deeper than the probe is ever
requested above the imagery, that the current zoom is the only level carrying
tiles outside the gate, the open-course path, Stop halfway, and a fully cached
second run. `tile_button_real.py` then ran the button once for real on the
smallest outstanding plan: **7 tiles, 6938 -> 6945 on disk, nothing missing
from a z17-19 plan afterwards.**

### Opening a log: a progress bar, and why it stopped needing one (2026-10-18)

Three tabs each had their own copy of the same read loop, and on a big log the
window simply froze: **TLM019 (26.9 MB, 112,010 rows) took 16.5 s** with
nothing on screen to say so, and `TLM000.CSV` is 33 MB.

**One reader.** `telemetry_gui.read_log(path, progress=None, fields=None)` is
now the only one, and `load_log()` wraps it in a `QProgressDialog` with a
**400 ms minimum duration** - so a small log opens with no flicker at all and
only a long one puts anything on screen, which is the difference between a
progress bar and an interruption. Cancel returns `None`, distinct from `[]` for
a file with no telemetry in it, and the tab keeps the state it had.

**Progress is by BYTES.** How many records a file holds is not known until it
has been read, which is the very thing being waited for; a bar that cannot say
how far through it is may as well be a spinner. The file is read as binary and
decoded line by line, which makes the byte count exact rather than an estimate
from a text stream's opaque `tell()`.

**`fields=` exists because the Track Editor wants four channels out of forty.**
The row dicts for a 33 MB log are hundreds of megabytes, and the only good
reason to keep them is to display them, which Lap Analysis does and the Track
Editor does not.

**And then the measurement moved the work.** Profiling the parse put **87% of
it in `crc16()`** - 2.661 s of 3.071 s - because the bit loop ran eight Python
iterations per character of a ~240-character line, 1920 per row. It is
byte-wise off a 256-entry table now, generated from that same bit loop at
import so there are not two expressions of the polynomial to keep in step:

```
CRC over 20000 lines:   2.59 s -> 0.32 s   (8.0x)
TLM019_chuck_qualification.CSV, 26.9 MB, 112,010 rows:  16.5 s -> 2.95 s
TLM001_testbed_round2.CSV,        3.1 MB,  24,565 rows:   1.97 s -> 0.49 s
```

A CRC is the last thing to rewrite casually - it is what rejects a corrupted
frame that would otherwise be plotted - so the two implementations were checked
against each other on all 256 single bytes, 4000 random strings and the
**646,432 real telemetry lines** in sample_logs before the old one was
replaced, and `scratchpad/log_progress_test.py` re-proves it on every run along
with `read_log` returning exactly what the three inline loops returned.

So the progress bar now appears for the logs that still need it, and the ones
that used to need it most do not.


### The Estimator tab was measuring its own frame (2026-10-19)

On TLM019 - the 47.3-minute Chuckwalla qualification session - the tab's
comparison plot showed the 24-state carrying "significant position error"
against raw GPS while the 6-state looked fine. The 24-state is the better
filter. The tab was calling it three different wrong ways at once, and none of
the three is an estimator property.

**A 5.92 m constant pedestal, on one filter and not the other.** `_compare`
built the reference ENU frame itself with `ff.choose_origin(lat, lon, valid)`,
using the tab's own validity mask. That mask asks for finite, non-zero
coordinates - and this log carries **1200 spliced no-fix sentinels reading
exactly 24.00000 N, 121.00000 E**, which satisfy it because they ARE finite and
non-zero (1128 of them also survive the Hampel outlier masks). `choose_origin`
takes the MEDIAN fix, so they shifted the median latitude by 5.33e-5 degrees,
while `derive_channels` ran `plausible_fix()` on its own input first and chose
an origin 5.92 m north. The 24-state solved in one frame and was scored in the
other:

```
tab    origin (valid,     105887 samples)   33.7542117  -115.3190367
filter origin (plausible, 104759 samples)   33.7542650  -115.3190367
offset                                      0.00 m east, 5.92 m north
```

The tell was that the error was **flat across every speed bin** - 5.89, 6.05,
6.23, 6.20 m from 2 m/s to 43 m/s - and isotropic between along- and
cross-track. No estimator error behaves like that; a constant frame offset
does. 6.73 m median in the tab's frame against 1.24 m in the filter's own. The
6-state was immune only because `_run_six` is HANDED the origin and so lands in
the same frame as the reference. The origin is now chosen once, after
`plausible_fix`, and passed in as `origin=`, so the two cannot disagree.

**The filter free-ran its IMU through every pit stop.** The tab passed no
`boot=`, and in `derive_channels` `zupt = boot is not None`, so the
zero-velocity update was off. That matters here far more than as an accuracy
nicety, because GPS updates are gated on `newfix` - and **the fix stops
changing precisely when the car stops**:

```
new fix reaches the filter on   0.30% of parked samples
                               49.65% of moving samples
gaps between new fixes:         median 0.050 s, max 135.6 s
```

So for minutes at a time the filter had no position update, no velocity update
and no ZUPT: a free-running INS, with 15.1 of the session's 47.3 minutes
parked. A free-running INS turns a sub-degree attitude error into kilometres,
because gravity leaks into horizontal acceleration and is integrated twice:

```
tilt    false accel      after 60 s    after 300 s
0.2     0.034 m/s^2           62 m         1 540 m
0.5     0.086 m/s^2          154 m         3 851 m
1.0     0.171 m/s^2          308 m         7 702 m
```

Measured error over the 27.1-31.6 min stretch: **7 656 m median.** That is one
degree and five minutes, and the arithmetic lands on it.

**And the recovery could not fire.** `update_position`'s 25 m reject radius
re-initialises from the fix after `GATE_LOCKOUT = 40` consecutive REJECTIONS -
but parked, no fixes arrive to be rejected, so the counter never advances. Three
recoveries in 47 minutes, each only once the car drove off and fixes resumed.
Worth stating generally: **a recovery mechanism driven by rejected measurements
cannot recover from a measurement outage.** The gate was designed against
outliers, which arrive; starvation does not.

**The two filters were scored on different definitions of "position".**
`fusion.Ekf6` has always compensated the GPS lag (`cal.gps_lag`, measured here
at 0.231 s with sd 0.021 from `imuSampleUtc - gpsFixTime`), so its state leads
the fix by v*lag - 6.9 m at 30 m/s - which is *correct*: it reports where the
car is, not where it was. `derive_channels` called
`update_position(gps_p[i], sigma=0.15)` with `lag` defaulting to 0, so the
24-state sat on the fix: along-track +0.27 m, implied lag 0.010 s. **The metric
was rewarding the filter that reported stale position.** `derive_channels` now
takes `gps_lag` and the tab passes the measured value to both.

`gps_lag` **defaults to zero and stays there.** Every saved reference lap and
every recorded lap time was produced without it, and sliding every fused
position 7 m forward at speed would invalidate them silently. Lap Analysis is
bit-for-bit unchanged, which `scratchpad/est_frame_test.py` asserts directly.

With all three fixed, the same log, same parameters:

```
                                      before          after      6-state
position vs GPS, median               6.73 m         5.12 m       9.24 m
position vs GPS, p95              19 844.31 m         9.29 m    2 748.49 m
  cross-track median                       -         0.01 m       0.04 m
  cross-track p95                          -         1.40 m    1 375.95 m
parked (<1 mph), median            5 487.65 m         0.43 m     471.68 m
speed vs GPS, median              +0.314 mph     +0.001 mph   +0.160 mph
speed vs GPS, p95 |err|          102.120 mph      0.778 mph   24.560 mph
updates gated                           17.9%           0.1%        20.9%
laps found (raw GPS finds 11)                9             11           11
best lap                            2:15.460       2:13.623     2:13.314
worst lap-time diff from raw         56.108 s        0.045 s     14.249 s
```

**The 24-state was losing two of eleven laps and 56 s on another**, because the
pit-stop excursions wrecked the position trace that lap timing reads. It now
reproduces raw GPS lap times to **0.045 s**.

**Both filters now lead the fix on purpose, so the magnitude row is mostly
that.** The table splits the residual into along-track (the lag lead, with
`v x 0.231 s` named in the reference column), cross-track median and
cross-track p95. Along-track is deliberate; cross-track is the number that says
whether a filter is on the road. The 6-state's 1 375.95 m cross-track p95 is
its own parked drift - bounded by one scalar bias and the `max(0.0, ...)` speed
clamp rather than by double-integrated tilt, which is the whole reason a 2D
model looked better here while being the weaker filter.

**And the sentinels were out of the frame but still in the population.**
Fixing the origin stopped them from moving the FRAME; it did not take them out
of the comparison. They were still in both error arrays, 1000+ km from the
fused position - and at 1.1% of the log they sit under p95, so the table read
clean while the max was 21,367,125 m. They were also handed to `_run_six` as
real fixes, where the 25 m radius gates them, which means the "updates gated"
figure was partly measuring the receiver rather than the filter; and
`params_from_log` measured its position sigma from scatter that included them.
`derive_channels` had always applied `plausible_fix` to its OWN input, which is
precisely why the asymmetry was invisible - the 24-state never saw a sentinel,
and was then scored against one. `_run_estimation` now folds `plausible_fix`
into `valid`, which is the mask everything downstream shares. The 24-state's
worst plotted error went from **21,367,125 m to 19.62 m.**

The 6-state's worst is still **4,115 m** - and that one is real. It is at
0.0 mph, which is the test that distinguishes it from a bad reference: it is
the 2D filter's own parked drift, bounded by one scalar bias and the
`max(0.0, v + a*dt)` speed clamp rather than by double-integrated tilt. Three
orders of magnitude separate "sentinel" from "drift" here, so the check does
not have to be a judgement call.

**A metric that moved when the other column improved.** The lap-difference row
used one shared `k = min(len(raw), len(l24), len(l6))`. With the 24-state
finding 9 laps of 11, the 6-state's comparison was truncated to those same 9
and read 3.663 s; fixing the 24-state to 11 laps moved the 6-state to 14.249 s
with nothing about the 6-state having changed, because laps 10 and 11 were
finally included. Each column now covers its own overlap with raw and the table
says how many laps that was. Any two-column comparison with a shared
denominator has this bug available to it.

**What this cost to find, and the general lesson.** Nothing in the plot
distinguished "the estimator is wrong" from "the comparison is wrong", and the
24-state is exactly the kind of model that is easy to believe guilty. Three
things pointed the other way before any code was read: the error was flat
against speed (a constant, not a dynamic fault), its huge excursions coincided
with speed median 0.0 m/s (an outage, not divergence), and the same filter on
the same log through Lap Analysis - which passes `boot="auto"` - was fine. **A
filter that is accurate in one tab and kilometres out in another is being
called differently, not computing differently.**


### The venue override, when the car has not said what it has (2026-10-19)

Reported as "the Lap Timing box only shows auto-detect" - and in that instance
the car was simply disconnected, which is the point: **four different
situations produced an identical bare "auto-detect", and none of them said
which.**

The dropdown is built only from the car's own table, which is correct - "TRACK"
takes a NUMBER (`strtoul`, validated against `trackSlots()`), so a venue the
car has never enumerated has no id to force and cannot be offered. But that
makes the control useless exactly when the car is quiet, and silent about why:

1. **Not connected.** `_request_track_table` is gated on `reader.isRunning()`,
   so it never runs and the combo keeps its construction-time contents.
2. **Connected, listing lost.** `_end_venues` repairs individual missing lines,
   but it only runs on `!ENDVENUES`. Lose the listing *whole*, terminator
   included, and nothing retries. **Same shape as the `GATE_LOCKOUT` bug in
   `fusion_full`: a recovery path driven by the very message that went
   missing.** It is worth noticing that this is a recurring class here, not a
   coincidence - both were written against the case of one lost item.
3. **Telemetry not flowing.** `venueService()` emits one line per four
   telemetry ticks, so with no frames the listing never advances. That is every
   bench session with the engine off.
4. **The car genuinely has no venues.** `!ENDVENUES,0` arrives, and the hint's
   `have < total` test is `0 < 0`, so it says nothing.

And the single most visible defect: **`_fill_track_combo()` was never called at
construction**, so a fresh launch with no car showed one item and no
explanation. That is what was actually on screen.

**What it does now.**

- **A reason line under the combo**, naming which of the four it is. The
  difference between them is the difference between "wait", "reconnect",
  "drive" and "put the files on the card", and the user cannot act without it.
- **A retry that does not need the terminator.** Second attempt re-asks;
  third **probes each slot with `VENUES <i>`**. Those are answered directly
  from the command handler, *outside* `venueService()`'s pacing - so they
  arrive with no telemetry flowing at all, which is the case the paced listing
  cannot serve. Bounded at three attempts.
- **"Force venue number..."**, always present. A number is the one override
  that needs nothing to have arrived first, and it is safe because the car
  refuses an index it does not have (`!ERR,no such track`) and changes nothing.
  Its `!TRACK,<id>,<name>,forced` reply then **teaches the dropdown that
  venue's name**, so the list fills itself from use.
- **Venues this PC has that the car does not**, shown disabled with "upload it
  first" - because an absent row is indistinguishable from a listing that lost
  a line, and the useful answer is "write it to the card from the Track
  Editor".

**The constraint that kept this honest.** The not-on-the-car list is only shown
when the car's table is believed COMPLETE - a terminator seen *and* every line
in hand (`venue_total is not None and len(venue_defs) >= venue_total`). First
cut gated on "we have any venue at all", and with no connection it duly listed
all eight local venues as "upload it first" - asserting something not in
evidence, which is the same mistake as the bare "auto-detect", pointed the
other way. One venue learned from a forced `!TRACK` reply is likewise not the
car's table, and claims nothing about the rest.

**`_car_track_pick` reads the ACTIVATED index, not `currentData()`.** The two
agree under Qt's `activated(int)` - but this combo now rebuilds itself from the
car's replies, and a rebuild between the click and the handler would send the
wrong venue. Caught by a test that picked a stale index and watched
`TRACK AUTO` go down the wire.

Covered by `scratchpad/venue_override_test.py`: all four empty states, the
whole-listing loss and its slot-probe recovery, forcing by number with an empty
list and the name it teaches back, a disabled label row sending nothing, and
cancelling the dialog sending nothing.

**Still true, and deliberate:** the GUI cannot force a venue by name. The id is
the car's enumeration order - compiled-in venues first, then whatever `.TRK`
files are on the card - so only the car can supply it. Accepting a name in the
firmware's `TRACK` command would remove the need for all of the above, and is
the better fix if this is ever touched again.


### Why the 6-state went crazy when the car stopped (2026-10-20)

Reported from the Estimator tab as the 6-state column "going crazy" on TLM019,
with a hypothesis attached: *is the covariance of the GPS measurements so far
gone that it only propagates erroneous leaked accel?* Half right, and backwards
in an instructive way. Three mechanisms, measured rather than reasoned about.

**1. For ~96% of the standstill it is STARVATION, not rejection.** The receiver
repeats its last coordinate when stationary, so `newfix` goes false at the
exact moment the car stops - position, speed and course updates all stop
together. Measured: 0.39% of parked samples carry a new coordinate against
~49% moving; 126 position updates in 13.6 minutes of standstill. In the worst
stretch (t=2227-2838 s, 10.2 min, peak error 4,115 m) **24 fixes arrive in the
first 22 s and then nothing at all for 589 s.**

**2. The few fixes that do arrive are hard-rejected - and P is the OPPOSITE of
collapsed.** All 27 offered in that stretch failed the 25 m metric reject
radius; the chi-square gate rejected none, because parked `sqrt(trace P_pos)`
has a median of **700.065 m** and a maximum of **18,889.91 m**. A chi-square
gate would have accepted almost anything. That is by design: `update_position`
documents why deriving R from P is a positive feedback loop (lag -> large
innovation -> inflate R -> apply less -> larger lag), which took a median
residual from 2.89 m to 182 m while `sqrt(trace P)` read 0.111 m. **So the
property that makes the radius outlier-proof - that P cannot collapse it - is
exactly the property that means P cannot OPEN it either.** Under starvation a
threshold in metres cannot tell "bad fix" from "I have drifted", because those
are the same innovation.

**3. The lockout written for exactly this could never fire: one counter, three
measurements.** `n_consec_gated` was incremented by the position rejection and
then cleared by the speed update on the same sample:

```
pos 0->1 REJ | spd 1->0 ok | crs 0->0 REJ
pos 0->1 REJ | spd 1->0 ok | crs 0->0 REJ
```

Highest value reached in 47 minutes: **20**, against `GATE_LOCKOUT = 25`. So
`n_diverged` stayed 0 - the re-initialisation existed and had never run, not
once. 9,413 of the resets came from the speed update and 5,746 from course.

**And the magnitude is not instability.** Parked `a_long` median is **+0.019
m/s^2** - 2 mg, and that is what is LEFT after the boot still-window trim
removed 0.0987. Double-integrated over the 589 s with no fixes: v = 0.019*589 =
11.2 m/s against 12.18 observed, s = 0.5*0.019*589^2 = 3,296 m against 4,112
observed. Pure dead-reckoning arithmetic, nothing diverging.

**The decisive finding: the car already had the fix and `fusion.py` never got
it.** `tsl_daq_tlm_hud.ino:1519` carries `fusePosGatedRun` with the bug named on
the log that produced it:

> *"`fuseConsecGated` is cleared by `fuseUpdate()` on ANY accepted update, and
> the speed update goes through the same function - so on TLM002 a healthy
> speed cleared the count after every rejected position and the divergence
> lockout below never fired, leaving the filter 125 m out for 491 s and lap
> timing dead with it."*

Plus `fuseForceReinit` (:1526, set by the lap engine at :5009) for the case
`fusePosGatedRun` still cannot see - a filter sitting 125 m out while every fix
lands INSIDE the reject radius, so its own counter never climbs. **The
Estimator tab's "6-state (car)" column was therefore modelling the car as it
was before two firmware fixes: it was slandering the car.**

**What changed.** Both in `fusion.Ekf6`, which the module docstring calls the
reference implementation the firmware port gets checked against - so this is
the direction the flow is supposed to go.

- **`n_pos_gated`** - position-only, incremented on a radius rejection and
  cleared only when a position fix is actually used. `update_position`'s
  lockout now tests it, with `force_reinit` alongside, mirroring the firmware
  line for line. `n_consec_gated` keeps its own job inside `_update`, exactly
  as `fuseConsecGated` does.
- **`update_zero_speed()`** - the zero-velocity update the 24-state has had
  since `boot_cal` landed, in the form the 6-state can take it: one DOF on `v`.
  Deliberately with **no reject bound**, because the measurement is exactly
  zero by assertion, so the innovation IS the state error and refusing a large
  one throws away the only thing that can correct it - the mistake
  `update_speed`'s docstring already records. And because `F[I_V, I_BA] = -dt`
  couples v to the bias, repeated zero-speed updates make that bias
  **observable** rather than merely suppressing its effect, which is why this
  removes the drift instead of pausing it. Verified in isolation: a +0.019
  m/s^2 injected bias is recovered as +0.01900 in the state.
- **`estimator_tab._run_six`** decides stillness with
  `boot_cal.stationary_mask(t, spd*MPH_TO_MS, A)` - the SAME call `boot_cal`
  makes for the 24-state, on raw counts and the same arguments, so the
  comparison is not decided by the two filters holding different ideas of
  "stopped". Zero Doppler alone would not do: a torn I2C read reads as a large
  specific-force excursion while the Doppler still says zero, so the magnitude
  must also be steady over a window.

**Measured, 6-state against raw GPS, every log with a real drive in it.** Same
script both sides, with the pre-patch `fusion.py` shadowed in from the backup
so nothing else differs.

```
                                        med m      p95 m   park med   park max   spd p95  div
TLM001_testbed_round2      before        2.00       2.86       0.13       0.95      0.83    0
                            after        2.00       2.86       0.10       0.48      0.85    0
TLM002_testbed_rev         before      180.05     273.09     246.99     277.30      0.83   11
                            after        1.92      18.30       0.27       1.67      0.95   19
TLM004_testbed_track       before        1.21       4.05       0.45       2.41      0.73    4
                            after        1.21       4.05       0.22       2.43      0.75    4
TLM015_chuck_rev_pedro     before        7.32      10.15       0.38       0.55      7.69   14
                            after        7.32      10.15       0.25       0.48      7.69   14
TLM016_chuck_rev_gary      before     9086.13   39203.94   60991.03   70910.78   3129.60   34
                            after        7.62      35.94       1.09       4.58     57.86   93
TLM017_chuck_rev_tim       before       13.55     751.37     167.84    1185.88     22.23    0
                            after        2.86       8.98       2.86       3.20      0.65    0
TLM019_chuck_qualification before        9.24    2746.36     522.64    4115.19     24.56    0
                            after        5.40       9.14       1.12       1.81      1.43    0
```

Nothing regressed, and the logs with no long stop barely moved - which is the
right shape for a change that only acts where the fix stops updating.
**TLM002 is the log the firmware comment names**, and it goes from a 180.05 m
median to 1.92 m: the GUI now reproduces the fix on the data that motivated it.

In the Estimator tab's own table on TLM019 the 6-state column has essentially
caught the 24-state, which it has never done before:

```
                            24-state   6-state     raw GPS
position vs GPS, median       5.12 m    5.40 m   0 (reference)
position vs GPS, p95          9.29 m    9.14 m
  cross-track p95 |err|       1.40 m    1.82 m
speed vs GPS, p95 |err|    0.778 mph  1.433 mph
laps                        11, best   11, best   11, best
                            2:13.623   2:13.623   2:13.629
worst lap-time difference     0.045 s    0.058 s  0 (reference)
```

**Which change did what.** With the zero-speed update withheld, the counter
alone takes the moving p95 from 198.91 m to 9.44 m - the kilometres a parked
stretch used to carry into the next lap - and `n_pos_gated` reaches 26 with
`n_diverged = 1`, so the lockout demonstrably fires. With both in place
`n_pos_gated` never leaves 0, because the filter no longer drifts past 25 m at
all. **The zero-speed update prevents; the counter repairs.** That ordering is
worth keeping straight: the counter is not decoration, it is the safety net
that catches the case stillness detection misses, and on TLM002 and TLM016 it
is still firing 19 and 93 times.

**Two honest limits.**

- **The lockout re-anchors on whatever fix is in front of it**, and on a log
  with a corrupt position stream that can be a bad one. TLM016 has **2,100 of
  32,346 fixes implying over 134 mph of travel between consecutive fixes, up to
  3,255 mph**, while the Doppler stays smooth (max step 4.6 mph) - spliced
  sentences in position only. Its 93 re-inits are the lockout doing its job
  against garbage, and its residual 57.86 mph speed p95 is that garbage, not
  the filter. The firmware has the identical exposure, mitigated only by the
  lap engine's `lapBadFix` screen.
- **The firmware now LAGS the reference on the zero-speed update.** It has
  `fusePosGatedRun` and no ZUPT, so `update_zero_speed` is the next thing to
  port across, and the one part that does not transfer as written is the
  stillness test: `stationary_mask` convolves non-causally over a whole log, so
  the car needs a causal running variance instead.


### One "Save track" button (2026-10-20)

"Save track" wrote `gui/tracks/<name>.json`; "Write card file" wrote
`gui/tracks/sd/<NAME>.TRK` from that json. Two buttons for one intention, and
**the order mattered while only one of them said so.** Pressing the card button
first refused - correctly, since it exports the saved json and there was not
one yet. Pressing only the save button succeeded and left the card carrying the
previous venue, which is invisible until a lap is timed against the wrong line:
the same class of silent failure as Chuckwalla's start/finish bearing being 97
degrees out.

`save_track` now ends by calling `write_card_file(after_save=True)`. The json is
still written first and is still the master; nothing about the export changed
except who calls it.

**The guards stay exactly as they were, and change meaning.** `write_card_file`
refuses when the line, the sectors or the centreline on screen differ from the
json (to a tolerance - 0.2 m of sector, 0.01 degrees of bearing, 0.1 m of
centreline deviation, because the editor rounds for display and exact equality
refused every time). Called straight after a save, every one of those is
unreachable in the ordinary case - which is the point of chaining them. So when
`after_save` is set and one IS reached, it is no longer the user's cue to press
something else; the save did not round-trip, and the message says that:

> **The save did not round-trip.** *the start/finish line* on screen still
> differs from `<name>.json`, which was just written from them. The json is
> saved; the card file was NOT written, because it would have carried a
> different venue from every other tab. This is a bug in the save, not
> something to retry.

Same for the two failure paths underneath: a card file that cannot be written
(a read-only `tracks/sd`, an over-size venue) now says **"the track's json IS
saved"**, so a failure in the second half can never read as the first half
having failed. `write_card_file` returns the card path or `None`, and the
status line says `saved <name>.json and <NAME>.TRK` - or
`(card file NOT written)`, never silence.

**What it cost elsewhere, which is the part worth recording.** Every caller of
`save_track` now produces a second file, and `scratchpad/trk_anchor_test.py`
creates a throwaway venue and cleaned up only the json - so it left
`ZZANCH.TRK` in `gui/tracks/sd` with no master beside it. That is precisely
what `delete_track` refuses to leave behind ("a .TRK left in gui/tracks/sd for
a venue with no master... would be copied onto a card by the next person who
syncs"), and it appeared within one suite run. Its cleanup takes both files
now. Nothing else in the suite calls `save_track` on a temporary venue.

**2026-10-21: the prediction in that quote came true, and the car is
carrying it.** The cleanup was fixed in the test, but the copy that had
already leaked was synced to the SD card before it was. `VENUES` over the
radio now answers with **nine** venues, and slot 8 is `zz_anchor`,
`source=file`. It was harmless - a throwaway centreline the car would never
detect - but it occupied a real slot and it is exactly the failure the
quoted rule exists to stop. **Deleted the same day** with `DEL ZZANCH.TRK`
over the radio (45,897 bytes; `!OK,DEL`), so the card never had to be
pulled. Confirmed by re-listing the root (19 entries to 18, eight `*.TRK`),
resetting the board (`Venue files: 8 *.TRK on the card`) and re-reading
`VENUES`, which now answers eight, every one `source=file` - matching
`gui/tracks/sd` exactly.

Covered by `scratchpad/te_onesave_test.py`, which works on a throwaway venue
copied into `gui/tracks/` and removed again: the bar carries one "Save track"
and no "Write card file"; one press writes both files and the report names
both; the card file is byte-identical to `export_trk.export` for the same venue
(the button must stay the same function, not a reimplementation); **a line
moved 30 degrees on screen reaches the json AND the card**, which is the trap
being closed; the standalone guard still refuses unsaved edits; and the
`after_save` path reports a failed round-trip without naming a button that no
longer exists.

**Still manual, and said in the tooltip:** `gen_track_tables.py` and a reflash,
for the car's compiled table, and copying the `.TRK` to the ROOT of the card.


### The zero-speed update on the car (2026-10-20)

`fusion.Ekf6` got `update_zero_speed` earlier the same day, and that left the
firmware one fix behind in the other direction - it had `fusePosGatedRun`
before the PC did, and now the PC had the ZUPT and it did not. This closes it.

**The update ports unchanged.** One DOF on `FX_V`, residual `-fuseX[FX_V]`,
`FUSE_SIG_ZUPT 0.02f`, straight through `fuseUpdate` like every other
correction. **No reject bound**, which is the same deliberate decision as on
the PC: the measurement is exactly zero by assertion, so its innovation IS the
state error, and refusing a large one throws away the only thing that can
correct it - the mistake `FUSE_REJECT_SPD`'s own comment exists to record.

**What does NOT port is the stillness test**, and that is the whole of the
work. `boot_cal.stationary_mask` convolves the specific force over a CENTRED
window; the car has no future. Two causal witnesses replace it, and both are
required.

**First attempt, and why it failed.** The firmware already has a tuned,
causal stillness test - `fuseCollectStill`'s gyro deviation from the running
mean of accepted samples, threshold 100 counts, measured on this hardware
(parked p50 15, p90 293, p99 990; driving p01 53, p10 122). Reusing it as the
second witness looked obviously right and was measured instead:

```
                                armed   of park  armed+MOVING  worst
gyro-deviation witness           9938     13.6%           234  5.32 m/s
```

**Wrong in both directions at once.** 13.6% of genuine standstill covered, and
it still armed on a sample travelling 5.32 m/s - because **a gyro sees nothing
at all in a car rolling straight**, which is exactly the case that matters. A
witness that cannot distinguish parked from coasting is not a witness.

**What works: the displacement of the fix.** It is free - the firmware already
converts every fix to the tangent plane - and it is the premise of the whole
exercise read the other way round. The receiver REPEATS its coordinate when
parked, so displacement there is exactly zero, while a Doppler dropout on a
moving car still moves the coordinate.

Per-epoch displacement will not do: at 20 Hz a car at 1.5 m/s moves 0.075 m,
**below this receiver's own 0.12 m fix scatter**. So it is an ANCHOR - *has not
left a circle of R metres for T milliseconds* - which is what parked MEANS and
costs two floats and a timestamp. Swept:

```
  R m   T ms     armed   of park  armed+MOVING  worst
  0.5   1000     73822     96.8%           574  5.75 m/s
  1.0   1000     74377     97.3%           578  5.75
  1.0   1500     73282     95.9%           576  5.75
  1.0   2000     72253     94.7%           561  5.75
  2.0   1500     73819     96.3%           669  5.75
```

**The Doppler gate was measured too, not assumed.** `fuseCollectStill`'s
comment records parked ground speed as "mean 0.66, p99 2.18, max 2.87 mph" and
concludes a 1.0 mph gate "sits inside the noise"; `update_zero_speed`'s
evidence says the Doppler "reads 0.0 mph throughout" TLM019's parked stretches.
Both cannot be the number to build on. Over seven logs, on 70,652 samples of
standstill confirmed by **displacement alone** so the test is not circular:

```
  parked Doppler:  p50 0.00   p90 0.00   p99 1.00   p99.9 2.00   max 4.40 mph
                   exactly 0.00 for 96.8% of parked samples
  gate mph   parked kept   admitted   of those MOVING
      0.10         97.0%      70457     960 (1.363%)
      1.00         99.0%      73172    1169 (1.598%)
      3.00        100.0%      77150    2213 (2.868%)
```

So a tight gate costs almost nothing in coverage. `FUSE_ZUPT_MAX_MPH 1.0f`,
`FUSE_ZUPT_R_M 1.0f`, `FUSE_ZUPT_HOLD_MS 1500`.

**The 576 armed-while-moving samples are a pull-away latency, and that is
measured too, not assumed.** Across the seven logs they fall into **17 runs,
every one about a second long** (longest 42 samples, median 38) - all of them
the moment the car pulls away, where the anchor and the Doppler lag the first
metre of travel by construction and the 1 s "truth" window straddles the
transition. Both witnesses are re-read every fix epoch, so the real exposure is
one epoch: **at 5.75 m/s and 50 ms, 0.29 m**, which the position update in that
same epoch removes.

**The decisive check, which beats any further argument about thresholds:**
drive `fusion.Ekf6.update_zero_speed` from this detector instead of from
`stationary_mask` and compare the filters.

```
                             stationary_mask      anchor detector
                             med m   park max     med m   park max
TLM001_testbed_round2         2.00      0.48       2.00      0.66
TLM002_testbed_rev            1.92      1.67       1.92      1.67
TLM004_testbed_track          1.21      2.43       1.21      2.43
TLM015_chuck_rev_pedro        7.32      0.48       7.32      0.45
TLM016_chuck_rev_gary         7.62      4.58       7.62      6.35
TLM017_chuck_rev_tim          2.86      3.20       2.78      3.20
TLM019_chuck_qualification    5.40      1.81       5.40      1.96
```

Identical medians to two decimals on six of seven (TLM017 is slightly better),
and parked peaks within tenths - the outlier being TLM016, the log with 6.5% of
its fixes spliced. **The portable detector is the non-portable one.**

**Three structural points worth keeping.**

- **Per IMU SAMPLE, not per fix.** `fuseZeroSpeed()` is called straight after
  `fusePredict`, at 40 Hz. The drift it exists to stop accumulates at the
  sample rate, and while parked the fix is the thing that has stopped
  arriving - calling it from `fuseUpdateGps` would miss the entire case.
- **Nothing runs on a stale fix.** Both witnesses come from a fix, so without
  a recent one neither is weak evidence, it is none: past
  `FUSE_ZUPT_FIX_MS 2000` the update returns and clears `fuseStopped`, which
  has to be re-earned.
- **It cannot weaken the divergence recovery.** It goes through `fuseUpdate`,
  so it clears `fuseConsecGated` on success - but that counter is already too
  weak to carry the position lockout, which is precisely why
  `fusePosGatedRun` was split out after TLM002. `fuseZeroSpeed` never touches
  `fusePosGatedRun`, so adding a third caller changes nothing there.

**Cost.** `.text` 180,664 -> 181,096 (**+432 bytes of flash**), `.bss`
70,720 -> 70,744 (**+24 bytes of SRAM**), leaving 23,852 bytes of SRAM free.
Builds clean. A `dof == 1` pass through `fuseUpdate` is about 500 float
multiply-accumulates, dominated by the Joseph form's two 6x6x6 products, and it
now runs at 40 Hz **only while the car is parked** - which is when nothing else
is competing for the CPU. Not measured on hardware yet.

**A trap in the build, found while measuring the size.** `cmake --build build`
reported byte-identical `.text` for the patched and unpatched sketch, because
**the "Wrapping ... as a C++ translation unit" step did not re-run** while the
compile and link steps did - so both builds compiled the same generated
`build/generated/tsl_daq_tlm_hud.cpp`. Deleting that file forces the wrap and
gives the real figures. Anything comparing two builds of the sketch has to
delete the generated cpp first, or it is comparing one build with itself.

Covered by `scratchpad/fw_zupt_check.py` (nine sections, structural - the car
cannot be run from here, so what is checked is that the two implementations ARE
the same thing: the sigma read back from `fusion.Ekf6.update_zero_speed`'s own
signature, the four constants against the values the sweep measured, the
absence of any reject bound, the call site and its absence from
`fuseUpdateGps`, that `fusePosGatedRun` is untouched, that the Doppler branch
drops the anchor outright and re-anchoring restarts the hold, that `fuseReset`
clears the evidence, the stale-fix guard, and the new symbols in the linked
elf). Plus `scratchpad/zupt_gate.py`, `zupt_arm.py`, `zupt_arm2.py` and
`zupt_arm3.py` for every table above.

**Flashed 2026-10-21** (716 pages, verify successful). The proof the board
took this build and not the previous one is the heartbeat: `fuseZupt=` is a
new field. **It reads 0 on the bench and that is correct** - the stillness
anchor is maintained inside `fuseGps`, so with no fix indoors `fuseReady`
is false and the update can never arm. **The update ARMING is therefore
still unverified on hardware**: it needs a fix outdoors, where the check is
`fuseZupt` climbing while `fuseV` stays at 0.00.


### One lap at a time on the Live tab (2026-10-20)

Select "Distance into lap" on the Live tab with a reference lap chosen and
every lap of the session is drawn on top of every other one, at the same X,
plus a long diagonal across each plot where the trace jumps from the last
metre of one lap back to the first metre of the next. Four laps of a six-plot
stack is a scribble, and the dashed reference ghost - the one thing on screen
worth comparing against - is somewhere underneath it.

**Each plot now carries exactly two traces: the reference, and the lap being
driven.** Both halves of the condition are the user's own selection, so there
is no new control: a DISTANCE axis is what puts every lap at the same X, and a
REFERENCE is what there is to compare a single lap against. On the uptime
axis, or with no reference, nothing changes.

**Nothing is deleted.** The lap is a WINDOW into the same buffer - the
redraw starts at the lap boundary instead of at sample zero - so the map still
draws the whole session, the backfill still has every gap to fill, and
switching back to Uptime still shows all of it. "Clear the history" taken
literally would have thrown away the GPS trace and the link statistics to
tidy up a plot.

**The boundary is read back out of the buffer on every redraw**, not
remembered as the rows arrive. An index held across the buffer being trimmed
when it fills, re-sorted after a backfill, or emptied by the Clear button
would point at the wrong lap in all three cases. Measured at a full 20,000
sample buffer: **0.056 ms per frame** against a 100 ms redraw interval (the
whole data half of `_refresh_plot` is 0.386 ms offscreen), so the version that
cannot go stale is also the one that costs nothing.

**Which signal marks the boundary, and why it is not one rule.**

- Where the car is counting laps, its `lapCount` decides **alone**. The reason
  `_delta_now` gives for preferring the counter to a `lapDist` wrap - a GPS
  glitch near the start/finish line fires the wrap - matters more here, where
  a false boundary throws a lap of history off the screen rather than spoiling
  one delta sample. The first version took the LATER of the counter and a
  wrap, and the test caught it immediately: a replayed frame carrying a stale
  `lapDist` of 1234.5 m, mid-lap, read as a wrap and cut the window.
- The PC-projection branch (`lapDistOsm`) exists precisely BECAUSE the car has
  not identified the venue, so its counter is frozen at whatever it was.
  There the projection wrapping is the only boundary there is: a step
  backwards of more than half a lap. A step across a dropout is NaN and
  compares false, which is the safe way round - a missed boundary shows one
  lap too many for one lap, an invented one deletes the trace being watched.

**Two things had to be fixed for the window to be worth having.**

- **The X range on a distance axis.** It was only ever set when a local
  centreline was loaded, so on the car's own `lapDist` branch the view stayed
  wherever the uptime window left it - e.g. 1180-1380 s over data spanning
  0-675 m, which draws a blank plot. It now uses the track's length, or the
  reference lap's own length, or failing both the data's extent. This matters
  far more with a lap window: auto-ranging to the 40 m driven so far would
  rescale on every frame and push the ghost off the right-hand edge.
- **A backfill restored DISTANCE order, not time order.** `_sort_by_x` sorted
  the whole buffer by the selected X channel. On a distance axis that
  interleaves the laps sample by sample, which drew an acceptable picture only
  because each lap sat on top of the others anyway - with one lap on screen it
  would mix four laps into the window and scramble the lap counter the
  boundary is read from. A replayed frame is OLD, so time order is what was
  disturbed and what fixes it, and it fixes the distance axis too, since
  distance within one lap rises with time.

The axis label says `distance into lap - this lap only` while the window is
active, because a trace vanishing at every start/finish line otherwise reads
as a dropped link.

Covered by `scratchpad/live_lapwin_test.py` (nine sections, offscreen: the
arming condition in all four combinations, two traces per channel plot with
the ghost dashed and the live curve identified by identity rather than by
colour, the window across a lap boundary and mid-lap, the buffer still holding
every lap afterwards, the X range covering a whole lap while a third of one
has been driven, the window surviving the trim at 40,000 samples, a backfilled
frame leaving both the time order and the window intact, the unchanged
behaviour with no reference selected, and the frozen-counter branch).
`scratchpad/live_lapwin_shot.py` renders the before and after.

One thing the test cannot check is the delta row, which is the one plot with
no ghost: its reference IS its zero line. It is asserted to hold one trace and
an `InfiniteLine`, and that is as close as a headless check gets.

### Clearing the lap table on the Live tab (2026-11-01)

A "Clear laps" button beside the Laps panel on the Live tab. It empties the
rows, their sector times, and the best / theoretical-best line computed from
them.

**It clears the VIEW, and sends nothing to the car.** That is not a shortcut -
it is the only thing the command set can do. The car's lap log is served by
`LAPS` (`!LAPREC` per lap) and there is **no command to clear it**; the only
clear in that area is `BEST CLEAR`, which discards the reference lap, a
different and destructive thing that already has its own button. So a local
clear is both all that is available and the better default: it is
**recoverable**, because asking the car for `LAPS` replays the whole log back
into the table.

**The sector BOUNDARIES survive the press, deliberately.** `car_sectors` is
configuration the car reported with `!SEC` - "sectors at 1400 / 2900 m" - not a
lap time. Dropping it would only hide where the splits are until the car next
happened to mention them, and the thing being cleared is the S1/S2/S3 *times*,
which live in `lap_rows` with the lap times.

**The button is disabled when there is nothing to clear**, set in
`_fill_lap_table()` rather than at each call site, because that function is the
single funnel for `!LAP`, `!LAPREC` and `!SEC` alike.

**Naming mattered more than usual here.** The Live tab already had two buttons
labelled "Clear" - the plot history in the Controls column, and the reference
lap in Lap Timing - so this one is "Clear laps" and sits beside the table it
empties. Three buttons called "Clear" on one tab, told apart only by what they
are next to, is the failure that was available.

Verified by `scratchpad/clearlaps_test.py`, eight sections: the three Clear
buttons are distinct widgets; disabled with no rows and enabled once laps
arrive; laps and sector times reach the table with best and theoretical best
(and a zero sector showing as `-`, not `0:00.000`); one press empties rows,
sector times and the derived header; the boundaries survive; **nothing is sent
to the car**, checked against a fake reader that records every write; a `LAPS`
replay refills the table; and the plot-history Clear and this one leave each
other's data alone in both directions. Rendered to
`scratchpad/clearlaps_before.png` / `_after.png`.

### Downloading a log over the radio, re-enabled (2026-11-01)

Withheld since 2026-09-30 - not because it failed, but because a full session
log takes most of a day. It is back, with the cost stated before anything
starts: a confirm dialog naming the size and the ETA, whose default button
flips from OK to **Cancel** once the estimate passes 120 s. A `.TRK` or a short
log stays two keystrokes away; a 281 MB log becomes something you have to mean.

Three decisions worth recording:

**It ends with `DONE`, always, in a `finally`.** The old `scratchpad/sd_get.py`
sent `ABORT` - a command the firmware does not implement - so every transfer
fell through to the 20 s idle watchdog and the car stayed mute in between. This
matters on the cancel and failure paths more than the happy one.

**It writes `<dest>.part` and renames only on success.** A cancelled or failed
transfer must not leave a truncated file that reads like a whole log. `.part`
is already in the packaging skip list.

**The default save location is `sample_logs/`**, which is where the Analysis
tab's "Open log" already starts.

**Verified against the real car**, not only a fake. `TESTBED.TRK`, 7,130 bytes,
came back byte-exact - sha256 `b844551e…`, identical to the local master it was
exported from, which is a real check precisely because the two writers are
independent. Telemetry resumed at 2,123 B/s immediately after `DONE`, so the
car is not left muted. Offline, `scratchpad/sd_download_test.py` holds seven
sections against a fake speaking the true `!BEGIN` / `!BLK,<n>,<len>,<crc16>`
framing: a clean transfer is byte-exact; a corrupted block is caught by the
CRC and retried; a block that never arrives aborts after four tries and writes
**no** destination file; Cancel likewise; and all of those still send `DONE`.

**The quoted rate was wrong and is now measured.** `XFER_RATE_BPS` was 3500,
inherited from a 2026-09-30 block-size sweep. Measured today against the
current firmware with TLM001.CSV - 107,774 bytes, 106 blocks, 45.9 s, 0
retries - the link sustained **2,347 B/s overall and 2,374 B/s across blocks
10..106**. Steady state matching the overall figure rules out the GET
handshake as the cost. At 115200 baud the UART could carry 11.5 kB/s, so the
ceiling is the radio's air rate. Why it dropped from 3,508 B/s is **not
established** - air rate depends on conditions this test did not control, and
the firmware has gained work since September. The constant is now **2400**, the
pessimistic reading: an ETA that runs long is far cheaper than one that lures
you into a transfer three times what was quoted. The headline number it
produces for the 281 MB log moved from "about 22 hours" to **"about 32 hours
34 min"** - the earlier figure was not merely imprecise, it was wrong by ten
hours in the one direction that matters.

### The build stopped being self-contained, silently (2026-11-01)

MSYS2 was installed and put `C:\msys64\ucrt64\bin` on the **machine** PATH.
Windows composes a process PATH as machine-then-user, so a machine entry
outranks every user entry regardless of order within each list - which is why
`python` became MSYS2's 3.14.7 (no PySide6, so the GUI would not start from a
shell) even though `Python311\` sits second in the user PATH. Nothing the user
PATH can say will outrank it; the entry has to move.

The same substitution hit `cmake`, and there it did real damage without a word
of complaint. MSYS2's cmake reconfigured `build/`: `CMAKE_ROOT` moved to
`C:/msys64/ucrt64/share/cmake`, and `C:/msys64/ucrt64/bin/cmake.exe` was baked
into `build.ninja` as the `.ino` wrapping step - `add_custom_command(... COMMAND
${CMAKE_COMMAND} ... wrap_ino.cmake)` - which runs on **every** build. Both
cmakes were 4.4.3, so nothing broke and nothing warned. The build had simply
stopped being reproducible from the checkout, which is the entire purpose of
`toolchain/`.

**Documentation was already in place and did not help**, so the fix is a hard
failure instead. `CMakeLists.txt` now refuses, before `project()`, any cmake
whose realpath is not under `toolchain/`. It matches the directory rather than
one exact path, so a deliberate version bump needs no edit, while the error
names the exact path to use. `-DTSL_ALLOW_ANY_CMAKE=ON` overrides. Both
directions tested: MSYS2's cmake exits 1 with the message, and exits 0 with
the override.

`build.ps1` supplies the pinned cmake, ninja, toolchain file and `SERIAL_PORT`,
so the guard never fires in normal use. It re-configures when `-Port` differs
from the cache, because `SERIAL_PORT` is fixed when the flash target is
generated and a changed port would otherwise quietly flash the old one.

**The swap was inert, and that was checked rather than assumed.** `build/` was
deleted and rebuilt from scratch with the pinned cmake: `tsl_daq_tlm_hud.bin`
came out **byte-identical** to the MSYS2-built binary, 183,044 bytes, sha256
`1a4f277e…`. `build.ninja` went from 4 `msys64` references to **0**, and
`CMakeCache.txt` to 0 as well - the last holdout there being `CMAKE_DLLTOOL`,
which arm-none-eabi does not ship, so CMake's binutils search fell through to
PATH and cached MSYS2's. Unused on a bare-metal link and absent from
`build.ninja`, but a host path in the cache is the leak `toolchain/` exists to
prevent, so it is forced to `NOTFOUND`. Only `CMakeConfigureLog.yaml` still
mentions `msys64`, and that is a dump of the environment, not a dependency.

### The card grouped into /TRACKS, /CONFIG and /LOGS (2026-11-01)

The card root held 23 files: eight centrelines, three files that decide how the
car behaves, and twelve session logs, four of them over a hundred megabytes.
Reading that at a glance is not possible, and `DEL` on the wrong one of those
three config files costs a calibration.

```
/TRACKS/NAME.TRK      one venue a file (and NAME.REF since 2026-12-29)
/CONFIG/CAL.TXT       fusion calibration
        TRACKS.TXT    venue table
        BEST.DAT      the one reference lap
        TRACK.DAT     a centreline uploaded over the radio
/LOGS/TLMnnn.CSV      one file a power-up
```

**READS fall back to the card root; WRITES never do.** This is the whole design
and it is what made the migration safe to do a few files at a time: at every
moment during it the car could still boot, still find its venues and still
read its calibration, whether a given file had moved yet or not. The
alternative - require the layout - would turn a spare card formatted trackside
into a lost session, which is the same reasoning that makes logging autostart
without being asked.

Four helpers carry it: `sdIn(dir, name)` builds a path; `sdFound(dir, name)`
returns the grouped path when it exists and the bare root name otherwise;
`sdCreate(dir, name)` replaces a file and falls back to the root if the
directory will not be made; `sdForget(dir, name)` deletes **both** copies,
because a `BEST CLEAR` that left the root copy behind would be silently undone
by the next boot's fallback read. `sdMakeDirs()` creates the three at boot.

**Log numbering scans `/LOGS` and the root together.** Scanning only `/LOGS`
would restart at `TLM000` on a half-migrated card and file a brand-new session
ahead of a year of old ones in every listing - the exact confusion the
highest-plus-one rule was introduced to stop, and the card carries no usable
timestamps to settle it another way, since no `dateTimeCallback` is registered.
Verified: with `TLM000..TLM010` still at the root, the new firmware opened
`/LOGS/TLM011.CSV`.

**A `.TRK` name in both places is ONE venue, and `/TRACKS` wins.** `ctrkScan`
skips a root file whose name already exists in `/TRACKS`; registering both
would put a single track in the table twice and leave `TRACK <n>` with two
different answers. A stale root copy is **shadowed, not deleted** - an 8.3
name collision with something hand-made would otherwise destroy a file the car
never wrote, and the shadowed copy is inert anyway.

`sdLogFileName` is now `char[24]` because it holds a path. It goes out on the
wire as `!LOG,1,/LOGS/TLMnnn.CSV`; the GUI only displays that field, so the
longer value needed no change there.

**What moved, and what could not.** Seventeen files crossed the radio: all
eight `.TRK` into `/TRACKS`, `CAL.TXT` / `TRACKS.TXT` / `BEST.DAT` into
`/CONFIG`, and six logs into `/LOGS`. Five logs could not - `MV` on the car is
copy-then-delete, capped at 8 MB, and TLM000 alone is 425 MB - so they stay at
the root until a card reader is to hand, where the fallback keeps them listed
and readable. `SONOMA~1.DEL` was left alone as junk of unknown provenance.

**Verified on hardware**, three ways. The directories hold what they should
(`/TRACKS` 8 files / 279,905 B, `/CONFIG` 3 / 1,401 B, `/LOGS` 7 / 19.7 MB).
`GET /TRACKS/TESTBED.TRK` came back **byte-identical** to the local master,
sha256 `b844551e...`, which also proves the download path was never tied to the
root. And the car was **rebooted**: `Venue files: 8 *.TRK on the card`,
`Venues: 4 from TRACKS.TXT, 8 in the table`, `best lap from BEST.DAT: 80.631 s`,
`Fusion calibration: 10 groups from CAL.TXT`, `venue testbed_rev from
TESTBREV.TRK: 667 points`, and a fresh `/LOGS/TLM012.CSV`. That last check is
the one that mattered: the first two could both pass while the car came up
blind.

**A reading error worth recording, because it nearly caused a wrong fix.** The
migration script reported `0 moved, 17 failed` when all seventeen had in fact
succeeded. The car streams binary on-change telemetry on the same wire as
command replies, so `!OK,MV` arrives glued to the tail of a binary frame -
`<binary bytes>!OK,MV` - and a parser keyed on `line.startswith("!")` never
sees it. Listing worked only because `!ENDFILES` happened to land at a line
start often enough. **Match a reply anywhere in the buffer, never at a line
start**, on any wire that also carries binary. The card was checked before the
report was believed, which is the only reason nothing was "repaired".

### Two raw NUL bytes in the sketch (2026-11-01)

`tsl_daq_tlm_hud.ino` carried two literal `0x00` bytes inside character
literals - `'<NUL>'` where the source should read `'\0'` - at what are now
lines 4846 and 5518. A past patch script wrote `\0` through a layer that
interpreted the escape. GCC accepts it, and every binary built from this source
was correct, so nothing ever failed.

It is still worth fixing, because **grep treats the file as binary from that
byte on and stops printing matches without saying it has**. A survey of SD call
sites came back missing everything past line 4846 and looked complete; the
missing region held `TRACK.DAT` and `BEST.DAT`, both of which needed the same
treatment as `CAL.TXT`. Replaced with the two-character escape; the rebuilt
binary was byte-identical, sha256 `1a4f277e...`, which is what makes the change
provably inert.

### Nothing between the wire and the CRC may rewrite a byte (2026-11-01)

The telemetry is binary - sync `0xA5 0x5A`, a length byte, the body, a CRC16 -
so a port that "helpfully" rewrites a byte destroys a frame, and the failure
mode is the expensive one: nothing errors, the frame just fails its CRC, and a
stream of CRC rejects reads exactly like a weak RF link. You go looking at
antennas.

The classic cause is a tty left in canonical mode. On Linux - a Pi being the
case that prompted this - a terminal device opened without being configured
carries `ICRNL`, which rewrites every incoming `0x0D` as `0x0A`, plus
`OPOST`/`ONLCR` outbound and `ICANON` line buffering. Windows has no such
translation but has its own ways to eat a byte: `fNull` discards NULs,
`fErrorChar` substitutes on a parity error.

**pyserial already prevents all of it, and that was read rather than assumed.**
In the installed source, `serialposix.py` clears `INLCR | IGNCR | ICRNL` (:412)
and `OPOST | ONLCR | OCRNL` (:411), drops `ICANON` (:404), clears
`INPCK | ISTRIP` (:465) and `PARMRK` (:416); `serialwin32.py` sets
`fBinary = 1` (:174), `fNull = 0` (:215) and `fErrorChar = 0` (:216). The Pi
failure is what an unconfigured tty does, not what pyserial does.

**So the real hazard is `xonxoff`, because it is the one a caller controls.**
With it on, a `0x11` or `0x13` inside a frame body is consumed as XON/XOFF and
never reaches the application: silent, data-dependent corruption that appears
only on frames whose payload happens to contain those values, which is to say
intermittently and worse under load. Nothing in the code had ever stated it
must stay off; all four ports were opened with bare
`serial.Serial(port, baud, timeout=...)` and inherited the default.

`gui/serialport.py` now owns every port open. `open_port()` states 8N1,
`xonxoff=False`, `rtscts=False`, `dsrdtr=False` explicitly - all at pyserial's
own defaults, passed anyway so the requirement lives in the code - and then
calls `tty_hazards()`, which reads the termios flags back and raises
`SerialNotTransparent` (a `SerialException`, so existing error paths report it)
if any translating flag is set. That is deliberately redundant with pyserial:
it is a guard against a future pyserial, a hand-configured port, or a platform
nobody has tried, and it costs one `tcgetattr` per open. **`dsrdtr` stays
False for a second reason** - asserting DTR on the Due's own programming port
resets the board.

**Measured on the live link**, 30 s through the real reader's own frame
extractor: 1197 frames, **0 CRC rejects**. Not a vacuous result - 55 of those
frame bodies contained a `0x0D`, 90 contained `0x0A`, 119 contained `0x11` or
`0x13`, and every one contained a NUL and bytes above `0x7F`. The hazardous
values genuinely occur in this traffic.

`scratchpad/serial_transparent_test.py` holds six sections, including the
Raspberry Pi case exercised from Windows by injecting a **fake termios** -
`ICRNL | OPOST | ONLCR | ICANON | ECHO` is correctly reported - and a frame
whose body carries CR, LF, XON, XOFF, NUL, SUB and the sync word, which
survives intact; then the exact `ICRNL` substitution applied to that frame,
which is **rejected by the CRC** rather than believed. The damage is always
visible as a CRC reject, never as wrong data.

The firmware needed no change. It emits frames with raw `Serial1.write(buf, n)`
and its command reader accepts `\r` or `\n` as a terminator with an
`if (cmdLen)` guard, so a client sending CRLF cannot leave a stray CR inside a
filename argument.

### The SD browser was reading replies a line at a time (2026-11-01)

Found while auditing the above, and a live defect rather than a theoretical
one. `SdWorker._run_one` - the path behind every LIST, MV, DEL, MKDIR and REN
in the Device tab - read replies with `ser.readline()`. Binary telemetry shares
that wire and is **not** paused for these commands (only `GET` pauses it), so a
frame payload containing `0x0A` ends a "line" in the middle of a frame and
splices binary onto the front of whatever reply follows. A reply can also
arrive glued to the tail of a frame, where no `startswith("!")` test will ever
match it.

This is not rare. The live capture above measured **90 of 1197 frames carrying
a `0x0A`** - about 7% - so a listing came back a row short, intermittently,
with nothing to point at. `estimator_tab.strip_frames` already carried the
warning from an earlier round of the same bug ("a CAL MG line that stops after
two values, complete at all 116 bytes on the wire"), and the same misreading
reported seventeen successful card moves as failures earlier the same day.
`_read_until()`, in the same class, had always done it correctly for the
download path.

`_run_one` now accumulates the buffer and matches `RE_REPLY` - `![A-Z]+[^\r\n]*`
plus a terminator - **anywhere** in it. The required terminator is
load-bearing: a reply still arriving at the end of a read is not matched until
it is complete, instead of being parsed with its last field truncated. A binary
frame can hold bytes that look like a reply start; such a false match is
harmless because it fails the field parse, where `readline()` would instead
have destroyed the real reply.

Verified by `scratchpad/sd_reply_test.py`, which serves the same eight replies
five ways - alone, with a newline-filled frame between each, with a reply glued
to a frame's tail, with a frame whose payload contains the sync word, and one
byte per read - and expects eight rows every time. All five return 8/8. The
final section splits the second fixture the way `readline()` would and counts
what survives: **0 of 8**. Then ten consecutive `LIST /TRACKS` against the real
car, all ten identical at 8 files / 279,905 bytes - repeated because the defect
was intermittent, so one clean listing would have proved nothing.

### A venue lives in one place (2026-11-01)

A venue is four numbers for the start/finish line plus a centreline, and until
today the car could get them from four places at once:

1. `TRACK_DEFAULTS[]`, four venues compiled into the sketch
2. `track_maps.h`, two full centrelines compiled into flash (39.8 kB)
3. `/CONFIG/TRACKS.TXT`, a text table read at boot **after** everything else,
   so it won every disagreement
4. `/TRACKS/*.TRK`, one file a venue, each carrying its own `LINE` record

plus `/CONFIG/TRACK.DAT`, a fifth format holding whatever the radio had
uploaded, in its own pair of table slots.

The layering was deliberate and it was wrong. Each layer existed so the one
under it could be corrected without a reflash, which is a good instinct; the
cost is that nothing ever tells you the layers disagree. A start/finish line
that is wrong does not report an error. It either never fires - more than 90
degrees of heading error inverts the sign of `along` and the crossing test can
never trigger - or it fires in the wrong place and every lap time in the
session is measured from somewhere the screen is not drawing.

**Read off the working card before anything was changed**, `TRACKS.TXT` was
overriding two of its own `.TRK` files:

    testbed_rev   7.7 m from TESTBREV.TRK
    chuckwalla    1.1 m and 0.889 deg from CHUCKWAL.TRK

Both with values the GUI's json masters had superseded weeks earlier. And the
compiled defaults underneath, which a card with no `/TRACKS` would have fallen
back on, had the testbed line **107.5 m and 92.7 degrees** out - the error
recorded in section 14.4, fixed over the radio onto the card and never into
the sketch. Nothing was broken enough to notice.

Separately, `BIGWILCW.TRK` on the card was **123 m** from its own json master:
a stale export, which is the same failure one layer further out.

#### What it is now

`/TRACKS/*.TRK` is the only venue source. `ctrkScan()` at boot is the whole of
the table; there is no `trackDefaults()`, no `trackLoad()`, no `TRACKS.TXT`,
and `TRACKS SAVE`, `TRACKS DEFAULTS`, `TRACKS SET` and `TRACKS FILE` are gone
with it. `TRACKS LOAD` survives as a re-scan.

An empty `/TRACKS` therefore means no venues and no lap timing, which the boot
banner states on both ports in as many words. That is the right failure. The
alternative was the one just described: a compiled default quietly timing laps
against geometry nothing else agreed with, which is worse than nothing because
it looks like something.

**The radio upload became a writer of that one source rather than a second
source beside it.** `TRK NEW/PT/END` used to stage into a 9.6 kB float buffer,
publish into two extra table slots and persist to `TRACK.DAT`. It now stages
into `ctrkXi/ctrkYi` - the arrays a resident venue already uses, so the
receive buffer costs nothing - writes `/TRACKS/<name>.TRK`, re-scans, and
**reads the file back** to check the CRC it just wrote. The read-back is the
point: a bad card is caught at the pit wall with the sender still listening,
not at the first lap. The reply ends `verified` or
`WROTE BUT COULD NOT READ BACK`.

Dropping the float buffer also dropped its 1200-point cap. That cap had been
producing a second kind of disagreement: a venue uploaded over the radio was
3.6 m coarse where the same venue copied over with a card reader was 1 m. The
limit is now `CTRK_MAX_POINTS`, 5200, which covers every venue in `gui/tracks`
at native spacing - Buttonwillow, the longest, is 4438 points.

#### Two writers, one file

With one source on the card, "does the card match `gui/tracks/sd`" becomes the
only way to tell a current card from a stale one - so the two programs that
write this format have to agree exactly. `export_trk.py` had claimed they did.
Measured over all eight venues, they did not:

    venue               points   points differing   max
    big_willow_cw         3944        115           1 dm
    buttonwillow_13cw     4438        146           1 dm
    chuckwalla            4305        110           1 dm
    chuckwalla_rev        4305        148           1 dm
    laguna_seca_ccw       3596        769           1 dm
    sonoma_esses_cw       4034         52           1 dm
    testbed                666         93           1 dm
    testbed_rev            667         51           1 dm

Every header field matched except `CRC`, and every differing point was off by
exactly one decimetre. The cause was **double rounding**: the wire carried
`"%.2f"` metres and the car then did `lroundf(v * 10)`, while the exporter
rounded the full-precision value straight to decimetres. A true value near a
.x5 decimetre boundary lands on either side depending on which rounding
happened first.

`TRK PT` now carries the decimetre integers the exporter itself computes, read
with `strtol`. Nothing rounds on arrival. Two smaller divergences went with
it: `upload_lines` had been resampling a venue that already fitted (sending a
different set of points from the exporter's), and the two derived `WINDOW`
differently - `max(4, int(w/spacing))` against
`max(2, min(n/2-1, round(w/spacing)))`, floor against round. One derivation
now, `export_trk.half_window()`.

All eight venues are byte-identical between the two writers, CRC included.
`scratchpad/one_source_test.py` holds six sections and asserts it venue by
venue, replaying the actual command stream through the car's parser including
every per-line CRC and the accumulated payload CRC.

#### Two things a Python simulation could not see

`one_source_test.py` replays the real command stream through a transcription
of the car's parser, which proved the points and the CRC matched - those are
integers. It could not prove anything about the header, because it formatted
the header in Python. Reading `ArduinoCore-sam/cores/arduino/Print.cpp` found
two reasons the car's file could not have matched:

**`Print::println()` writes `"\r\n"`.** Every line the car wrote ended CRLF
where `export_trk.py` writes LF, so the two files differed on every single
line of a 4305-point venue. The `.TRK` writer now ends its lines with an
explicit `f.write('\n')`.

**`Print::printFloat()` is not correctly rounded.** It adds `0.5/10^digits`
and then extracts digits with a repeated `remainder *= 10.0`. Each of those
multiplies carries about 1e-16 of relative error, so after eight of them the
accumulated error is roughly the size of the eighth digit - which is exactly
the digit `ORIGIN %.8f` is printing. It can disagree with Python's correctly
rounded output, and disagree differently on another value.

That one is not fixable by printing more carefully, so the numbers are not
printed at all. `TRK NEW` already carries them as text, so the car keeps that
text (`upTrkPendRaw`, tokenised into `upTrkPendTok[]`) and writes it back
verbatim. They are still parsed - to validate them and to use them - the text
is kept alongside, not instead. The consequence is that `TRK NEW` has to send
the precision the FILE uses rather than whatever is convenient: `%.8f` for the
origin, `%.6f` for the spacing, `%.7f` for the line, `%.3f` and `%.1f` for the
heading and half-width. It had been sending the line at `%.8f`, which would
have put eight decimals in a record the exporter writes with seven.

Both are asserted against the firmware source in section 3b of the suite, so
a `println` or a `f.print(x, 8)` creeping back into that writer fails the
test rather than quietly costing byte-identity again.

Sectors moved onto `TRK END` for the same reason. They used to arrive as a
separate `SEC` command after the upload, and the file is written at `END` - so
a boundary sent afterwards lived in the car's live globals and not in the one
source.

#### Measured

Flash **183,612 -> 140,284 bytes** (-43,328, mostly the two compiled
centrelines) and static SRAM **70,784 -> 61,160** (-9,624, the float staging
buffer less the 180-byte header-text copy). `track_maps.h` is deleted; `gen_track_tables.py`, which generated it,
is retired, with its start/finish geometry helpers moved to
`gui/sf_geometry.py` where `export_trk.py` still needs them.

The card now holds eight `.TRK` files in `/TRACKS`, all eight byte-identical
to `gui/tracks/sd`, and `/CONFIG` holds `CAL.TXT` and `BEST.DAT` and nothing
else. Twelve existing suites still pass.

**Not yet verified on hardware.** The card is in the PC and the car is
unpowered, so nothing has been flashed: the boot banner, the no-venues
warning, and an upload round trip over the radio are all still to do.
