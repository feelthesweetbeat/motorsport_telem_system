# DAQ / telemetry architecture

What the system is made of, how fast each part runs, how well each part is
actually measured to perform, how it is wired, and where the real gaps are.

Part numbers and purchasing detail are in `hardware-reference.md`.
Estimator mechanism, frame conventions and sign definitions are in
`estimator.md` — this file does not duplicate them.

Every performance figure here is **measured on this hardware**, not a datasheet
value, unless marked otherwise. Where a datasheet and a measurement disagree,
the measurement is recorded and the datasheet value is noted as wrong.

Last updated 2026-12-24.

---

## 1. Signal chain

```
                      ┌──────────── Arduino Due (SAM3X8E, 84 MHz, 3.3 V) ───────────┐
                      │                                                             │
  MPU-9150 ──I2C──────┤ soft I2C (20 SDA / 21 SCL) 0x68 + 0x0C     INT → D5         │
  (gyro/accel/mag)    │                                                             │
                      │                                                             │
  GPS rx ────NMEA─────┤ Serial2  @115200                           1PPS → D22       │
                      │                                                             │
  microSD ───SPI──────┤ ICSP header (74 MISO / 75 MOSI / 76 SCK)   CS → D4          │
                      │                                                             │
  OLED HUD ──I2C──────┤ Wire1 (70 SDA1 / 71 SCL1)  0x30                             │
                      │                                                             │
  quad encoder ───────┤ QDEC: D2 CHA, D13 CHB, D3 index                             │
                      │                                                             │
  motor ──────────────┤ D7 PWM, D6 DIR, A0 command sense                            │
                      │                                                             │
                      │ Serial  @115200 ──► USB programming port ──► COM10 (diag)   │
                      │ Serial1 @115200 ──► XBee LPX 900 ──RF──► pit XBee ──► COM11 │
                      │ Serial3          ──► ESP32 Bluetooth relay                  │
                      └─────────────────────────────────────────────────────────────┘
                                                                        │
                                          ┌─────────────────────────────▼───────────┐
                                          │ Pit PC — gui/telemetry_gui.py           │
                                          │ binary frame parse, live plots @10 fps  │
                                          │ gap detect → SD backfill (FILL)         │
                                          └─────────────────────────────────────────┘
```

Both radio ends use an **L-com RE905U-TM, 5 dBi omni, vertical** — car roof
(magnetic mount) and pit.

### Algorithms: how they connect

Read from the code on 2026-12-24. Solid arrows carry data on every sample or
fix; dotted arrows carry calibration, maps, references or requests, now and
then. The labels C1, P1 and so on match the lists below. The mechanism of each
one is in `estimator.md`.

**On the car** (`tsl_daq_tlm_hud.ino`)

```mermaid
flowchart TD
  GPS([GPS receiver]) --> C1[C1 GPS parsing]
  IMU([MPU-9150]) --> C2[C2 IMU reading]

  C2 --> C4[C4 Still-window calibration]
  C2 --> C5[C5 Mount direction]
  C2 --> C6[C6 Position and speed filter, 6 states]
  C1 --> C4
  C1 --> C5
  C1 --> C6
  C1 --> C7[C7 Stop detector]
  C1 --> C3[C3 GPS-disciplined clock]
  C2 -- "sample time" --> C3
  C1 --> C8[C8 Altitude filter]

  C4 -. "gyro bias, up" .-> C5
  C4 -. "gyro bias, accel offset" .-> C6
  C5 -. "forward, left, up" .-> C6
  C7 -- "speed is zero" --> C6

  C6 --> C9[C9 Fused channels]
  C8 --> C9
  C2 --> C9

  C1 --> C10[C10 Venue selection]
  C10 <-. "map out, venue back" .-> C11[C11 Lap engine]
  C10 -. "sector boundaries" .-> C12[C12 Sectors]
  C1 --> C11
  C6 -- "position, speed" --> C11
  C11 -.-> C6
  C11 -- "lap distance, time" --> C12
  C11 -- "lap distance, time" --> C13[C13 Predictive delta and best lap]

  C3 --> C14[C14 Telemetry, logging and backfill]
  C9 --> C14
  C11 --> C14
  C13 --> C14
  C14 --> OUT([Radio to the pit, Bluetooth to the phone, SD log])
```

**Off the car** (`gui/` and the Android app)

```mermaid
flowchart TD
  RADIO([Radio]) --> P1[P1 Decoding and gap detection]
  BT([Bluetooth]) --> A1[A1 Phone dash]
  LOG([SD log]) --> P3[P3 Outlier filters]
  LOG --> P4[P4 Startup calibration]
  LOG --> P5[P5 Drive calibration]
  LOG --> P6[P6 24-state estimator]
  LOG --> P7[P7 Copy of the car's filter]
  MAPS([OpenStreetMap or a driven lap]) --> P9[P9 Track building]
  TT([Turntable logs]) --> P10[P10 Turntable calibration]

  P1 -. "FILL request" .-> CAR([Car])
  P1 --> P2[P2 Live lap distance and delta]
  P3 --> P8[P8 Lap finding and comparison]
  P4 -. "bias, up, forward, stops" .-> P6
  P5 -. "gyro scale, mount" .-> P6
  P5 -. "filter parameters" .-> P7
  P6 -- "scored side by side" --- P7
  P9 -. "centreline" .-> P2
  P9 -. "centreline" .-> P8
  P8 -. "reference lap" .-> P2

  P5 -. "CAL upload" .-> CAR
  P10 -. "CAL upload" .-> CAR
  P9 -. "track file or TRK upload" .-> CAR
  P8 -. "REF and SEC upload" .-> CAR
```

### Algorithms: inputs and outputs

**On the car**

**C1 GPS parsing** (`readGpsSerial`, `gpsChecksumValid`): every sentence, 20 Hz
- Inputs: NMEA bytes on `Serial2`
- Outputs: latitude, longitude, Doppler speed, course, date and time (RMC);
  altitude, fix quality, satellites (GGA); a count of bad checksums

**C2 IMU reading** (`imuReadRegs`): 100 Hz
- Inputs: MPU-9150 registers over software I2C; the data-ready interrupt's time
- Outputs: accelerometer, gyro and magnetometer counts; the sample's
  `micros()` time

**C3 GPS-disciplined clock** (`gpsSyncClock`, `gpsDisciplinedUtc`)
- Inputs: the 1PPS edge time, UTC from C1, the sample time from C2
- Outputs: `imuSampleUtc`. Only logged; no other algorithm on the car uses it.
  With no 1PPS since boot it stays invalid (-1 in the log)

**C4 Still-window calibration** (`fuseCollectStill`): once, over 5 s parked
- Inputs: gyro and accelerometer counts (C2), Doppler speed (C1), scale
  matrices from `CAL`
- Outputs: gyro bias, the up direction, measured gravity, accelerometer offsets

**C5 Mount direction** (`fuseTriadAccumulate`, `fuseTriadPublish`): while moving
above 10 mph
- Inputs: gyro and accelerometer counts (C2), Doppler speed (C1), up, gravity
  and gyro bias (C4)
- Outputs: forward, left and up in IMU axes; "ready", before which C6 ignores
  the accelerometer

**C6 Position and speed filter** (`fusePredict`, `fuseUpdateGps`): predicts on
each IMU sample, corrects on each RMC sentence
- Inputs: gyro and accelerometer counts and sample time (C2); position, Doppler
  speed and course (C1); bias and offsets (C4); mount direction (C5); stopped
  (C7); restart request (C11); scale, lever arm, GPS lag and sigmas from `CAL`
- Outputs: north, east, speed, heading, gyro bias, accelerometer bias

**C7 Stop detector** (`fuseUpdateGps`, `fuseZeroSpeed`)
- Inputs: position and Doppler speed (C1)
- Outputs: stopped or not (under 1 mph and inside a 1 m circle for 1.5 s); while
  stopped, a zero-speed correction to C6 on each IMU sample

**C8 Altitude filter** (in `fuseUpdateGps`): 2 states, GPS only
- Inputs: GPS altitude (C1)
- Outputs: filtered altitude, climb rate

**C9 Fused channels** (`fuseOutputs`): 40 Hz
- Inputs: the filter state (C6), altitude (C8), raw counts (C2), calibration
  (C4, C5, `CAL`)
- Outputs: `fusedLat`, `fusedLon`, `fusedAlt`, `fusedSpeed`, `fusedAccLong`,
  `fusedAccLat`, `fusedRollRate`, `fusedPitchRate`, `fusedYawRate`

**C10 Venue selection** (`ctrkConsider`, `ctrkLoad`)
- Inputs: position (C1), the `/TRACKS/*.TRK` files, the venue C11 or the pit
  has committed to
- Outputs: the loaded centreline, start/finish line and sector boundaries

**C11 Lap engine** (`lapEngine`, `trackProject`, `lapCrossTime`): each GPS
sentence
- Inputs: position and speed (C6), or C1's when C6 has no fix or is too far
  from the receiver; centreline and line (C10)
- Outputs: `trackId`, `lapDist`, `lapElapsed`, `lapCount`, last lap time, the
  interpolated crossing time; a restart request to C6 when its position stays
  more than 25 m from the receiver's

**C12 Sectors** (`sectorUpdate`)
- Inputs: lap distance and elapsed time (C11); boundaries (C10 or `SEC`)
- Outputs: sector times, in the lap table and the `!LAP` message

**C13 Predictive delta and best lap** (`lapStoreSample`,
`lapUpdatePrediction`, `lapComplete`)
- Inputs: lap distance, elapsed time and crossings (C11); a reference from
  the track's `.REF` file or `REF`
- Outputs: `deltaBest`, `predictedLap`, `bestLap`; a new reference, saved to
  that file, when a lap is faster

**C14 Telemetry, logging and backfill** (`binSendFrame`, `logPump`, `fillPump`)
- Inputs: every channel above; race flag, pit call and pit speed from the pit;
  `FILL` requests
- Outputs: on-change frames at 10 Hz to the radio and, separately, to the
  phone; the 40 Hz SD log; replayed frames from RAM or the card

The motor speed and PWM code runs beside these and feeds none of them. The
magnetometer is logged but has no consumer.

**Pit PC**

**P1 Decoding and gap detection** (`BinaryDecoder`, `SerialReader`)
- Inputs: bytes from the pit radio
- Outputs: CRC-checked rows of channels; missing sequence numbers, sent back as
  `FILL` requests; replayed rows

**P2 Live lap distance and delta** (`LiveProjector`, `_delta_now`)
- Inputs: receiver position, `lapCount` and uptime (P1); centreline (P9); a
  saved reference lap (P8)
- Outputs: `lapDistOsm`, `deltaBestOsm`, drawn beside the car's own

**P3 Outlier filters** (`filters.py`)
- Inputs: raw log channels, the filter settings
- Outputs: cleaned channels, with rejected samples blanked; counts of what was
  rejected. P4 to P7 read the raw log instead, behind their own checks

**P4 Startup calibration** (`boot_cal.py`, `triad_boot.py`)
- Inputs: raw IMU counts, speed, position
- Outputs: gyro bias, up, forward and left; when the car was still; which moves
  were in reverse; the filter's starting attitude

**P5 Drive calibration** (`fusion.calibrate`, `params_from_log`)
- Inputs: raw IMU counts, speed, course; `imuSampleUtc` and `gpsTime` for the
  GPS lag
- Outputs: gyro and accelerometer scale, gyro bias, mount direction, GPS lag,
  position sigma

**P6 24-state estimator** (`fusion_full.derive_channels`): Lap Analysis and
Estimator tabs
- Inputs: raw IMU counts, position, speed, course; calibration (P4, P5)
- Outputs: `fused_*` channels, including full attitude; fixes rejected; warnings

**P7 Copy of the car's filter** (`fusion.Ekf6`): Estimator tab
- Inputs: the raw log, and the parameters the car would be sent (P5, or typed)
- Outputs: position and speed, scored against GPS beside P6

**P8 Lap finding and comparison** (`laptiming.py`)
- Inputs: cleaned position and speed (P3); centreline and sector boundaries (P9)
- Outputs: laps, sector times, the optimal lap, time against distance, delta to
  another lap; reference laps for P2 and the car

**P9 Track building** (`fetch_track.py`, `track_edit.py`, `export_trk.py`)
- Inputs: OpenStreetMap ways, driven laps, or points drawn by hand; the
  start/finish position and direction
- Outputs: a smoothed, evenly spaced centreline; the `.TRK` file or `TRK` upload

**P10 Turntable calibration** (`turntable.py`)
- Inputs: IMU logs at known spin rates and orientations
- Outputs: gyro and accelerometer 3x3 matrices, biases

**Phone**

**A1 Phone dash** (`Decoder.kt`, `Dash.kt`)
- Inputs: the phone's own frame stream through the ESP32 relay
- Outputs: flag, pit call and speed warning, lap, last lap, delta, calibration
  progress; blank after 1 s without a frame

---

## 2. Rates

### On the car

| loop / source | period | rate | what happens |
|---|---|---|---|
| MPU-9150 internal | — | **200 Hz** | `setRate(4)`; DLPF mode 3 = 44 Hz accel / 42 Hz gyro bandwidth |
| GPS fixes | 50 ms | **20 Hz** | `$GPRMC` on `Serial2` |
| `MAIN_LOOP_PERIOD` | 10 000 µs | **100 Hz** | IMU read, fusion/estimator step (Timer3) |
| `TLM_LOOP_PERIOD` | 25 000 µs | **40 Hz** | the SD log line, every channel (Timer2) |
| radio frame | every 4th tick | **10 Hz** default | `RATE 40/20/10/5` from the GUI; RAM only, 10 after a reboot. Only the 25 radio channels |
| `HUD_LOOP_PERIOD` | 100 000 µs | **10 Hz** | driver OLED (Timer4) |
| keyframe | 1 000 ms | **1 Hz** | every radio channel, so a late-joining ground station learns slow channels |
| backfill, last ~20 s | — | **~78 frames/s** | from a 16 kB RAM ring of replay frames; bound by the 7 000 B/s budget; works with logging off |
| backfill, older | — | **~55 frames/s** with the GPS live | SD log replayed as binary frames at the radio stride (54 before the non-blocking fill pump, 33 before the log queue); the last ~54 min only, a moving index window; the GUI asks for the newest gap first |
| SD sync | 10 000 ms | 0.1 Hz | one card write per loop pass, only into an idle card (log queue, below) |

### On the pit PC

| | value | note |
|---|---|---|
| `PLOT_INTERVAL_MS` | 100 ms | **10 fps redraw cap, regardless of sample rate** |
| `MAX_POINTS` | 20 000 | ~8 min of history at 40 Hz |
| GPU render path | 5.2 ms/frame | OpenGL + antialiasing, 6 stacked plots x 6000 samples |
| CPU raster, AA off | 65 ms/frame | 15 fps — cannot meet the 10 fps timer |
| CPU raster, AA on | 427 ms/frame | 2.3 fps — the pathological path |

**Note the rate asymmetry.** The IMU is filtered to 42 Hz and read at 100 Hz,
but recorded at 40 Hz. See gap 2.

---

## 3. Measured performance

### Gyroscope (MPU-9150, DMP path)

| quantity | measured | note |
|---|---|---|
| Scale factor | **3.4 LSB/(deg/s)** | datasheet says 131 — **wrong by 38.5x** on the DMP path |
| Scale repeatability | 3.40, **sd 0.10** over 4 laps / 89 s | lap-integral method (a closed lap totals 360°) |
| Cross-check | 3.32 | lateral-accel method; slope 1.023 at 3.40 |
| Single-sample noise | **0.041 deg/s** | a 30 s hold at 40 Hz averages this to 0.078 counts (0.0006% of 200 deg/s) |
| Bias, bench | ~(−1, −3, 7) counts | car is naturally still ~36 s at log start, enough to measure |
| Bias, in car | (−41.9, −39.9, 97.8) counts | disagrees with the PC's figure — unresolved |
| Bias handling | **re-measured at every stop** (ZUPT) | the filter's `b_g` state also absorbs drift; a per-stop track adds nothing (0.161 vs 0.160 m/s) |

Turntable calibration accuracy, once the centripetal term is removed:

| quantity | raw spin mean | **centripetal removed** | truth |
|---|---|---|---|
| scale error | 19.6% | **0.0070%** | — |
| bias error | 28 counts | **0.09 counts** | — |
| cross-axis tilts | 11.4 / 12.9 / 12.6° | **1.55 / 2.67 / 2.50°** | 1.55 / 2.67 / 2.49° |
| residual | 85.8 counts | **0.40 counts** | — |

The centripetal error is **invisible at zero radius**, which is how it passed
the original synthetic validation. Platter speed sets the floor (quartz direct
drive ~0.01%, belt ~0.5–1%).

### Accelerometer

| quantity | measured |
|---|---|
| Scale | **4421 LSB/g** — correct, validated twice |
| Static check | gravity reads **1.005 g** at rest |
| Lateral-accel vs `v·ω` slope | 0.827 (a ~17% systematic, too coarse to drive a filter state) |
| Peak load seen | **0.39 g** lateral, **47 deg/s** yaw (testbed loop) |

### Mount orientation

Gravity at rest = (−215, −1502, 4177) counts → the unit sits **20° off
vertical**, mount yaw ~5°, so yaw couples into more than one gyro axis.
Determined at boot from the fixes (forward vs reverse), not from the
magnetometer.

### GPS

The receiver is a SparkFun Venus GPS (SMA connector variant) carrying a
SkyTraq **Venus638FLPx-L**; see `hardware-reference.md` for the pinout and
datasheet figures. Datasheet against what this car measures:

| quantity | datasheet | measured here |
|---|---|---|
| Update rate | 1/2/4/5/8/10/20 Hz, default 1 Hz | **20 Hz**, so the module is configured, not factory |
| Position accuracy | 2.5 m CEP (open sky) | 0.12 m median scatter about its own track: *precision*, not absolute accuracy |
| Velocity accuracy | 0.1 m/s | 0.05 m/s Doppler noise |
| Timing (1PPS) | 60 ns | not measured |
| Cold start / hot start | 29 s / 1 s (3.5 s with AGPS) | not measured |
| Dynamics limit | 4 g, 515 m/s, 18 000 m | far inside the limit |
| Serial | 9600 default, adjustable to 115200 | 115200 on `Serial2` |
| Tracking power | 29 mA @ 3.3 V | not measured |

The datasheet's 2.5 m is an absolute-position figure; the decimetre scatter
above is repeatability between consecutive fixes, which is what lap timing and
the filter use. Do not read one as contradicting the other.

| quantity | measured | note |
|---|---|---|
| Fix rate | **20 Hz** | |
| Position scatter | **0.12 m median**, p95 0.24 m | about its own smoothed track |
| Per-fix noise | **~0.1 m 1σ** | |
| Doppler speed noise | **0.05 m/s** | |
| Fix latency | **+0.220 s, sd 0.021** | real NMEA transmit+parse time, not a bug |
| Parked Doppler | p50 0.00, p90 0.00, p99 **1.00**, p99.9 2.00, **max 4.40 mph** | |

**This is a precision receiver, and loose sigmas are not the safe choice.**
Setting the EKF position sigma to 5 "to be conservative" told the filter to
trust its own propagation over a decimetre-accurate fix, and it tracked **10 m
out**. At 0.3 it tracks to **1.3 m median**. GPS *course* is the noisy channel,
not position.

Latency is compensated: `FUSE_GPS_LAG 0.220f` in firmware, `gps_lag = 0.22` in
`gui/fusion.py`. (`fusion_full.py` defaults it to 0.0 deliberately, for
scoring comparability.) At 15 mph, 0.220 s is 1.5 m. Lap *durations* are immune
because a constant lag cancels between consecutive crossings.

### Data quality

Both GPS and IMU carry **~4% non-Gaussian outliers** from spliced NMEA —
heading has reached 45 345°, gyro 27 373 counts against a p99 of ~150. A Hampel
filter at window 11 / 4σ cleans it (`gui/filters.py`).

### Fusion output (lap 9, session best 133.629 s)

| channel | the car | PC before | **PC after** |
|---|---|---|---|
| speed vs Doppler | rms 6306 m/s, r = −0.004 | rms 31.19, r 0.390 | **rms 0.233, r 0.999** |
| lateral accel vs `v·ω` | rms 4.38, bias +0.78 | rms 3.00, bias −0.87 | **rms 1.45, bias −0.006, r 0.979** |

ZUPT gate constants: `FUSE_ZUPT_MAX_MPH 1.0`, `FUSE_ZUPT_R_M 1.0`,
`FUSE_ZUPT_HOLD_MS 1500`.

**Scale factors are not estimated in flight, deliberately.** Three state sets
were tried and cut, each announcing itself by sitting exactly on its clamp:
pitch vs accel bias (both constants in the longitudinal channel), gyro bias vs
gyro scale (near-degenerate while yaw rate is small), roll vs accel scale (both
in the lateral channel). Calibration measures them; the filter does not.

---

## 4. Baud rates and bandwidth

| port | baud | carries |
|---|---|---|
| `Serial` (USB → COM10) | 115200 | diagnostics only |
| `Serial1` (radio → COM11) | **115200** = `TLM_BAUD` | telemetry + commands + SD download |
| `Serial2` (GPS) | 115200 | NMEA in |
| `Serial3` | 115200 | ESP32 Bluetooth relay to the phone: its own 10 Hz stream (`telemetry-framing.md` section 8) |

### What is actually on the wire

`TLM_BINARY 1`, so **the radio carries binary on-change frames only**. The ASCII
`$...*CRC` line goes to the SD card, which remains the complete human-readable
record that every existing tool reads.

Frame structure: `0xA5 0x5A` sync, then length, flags, `seq` (u32),
`uptimeMs` (u32), a **64-bit change bitmap**, then only the channels whose raw
value changed, then CRC16. The byte-level format, the schema handshake and the
backfill messages are in `telemetry-framing.md`.

| | bytes |
|---|---|
| Fixed overhead per frame | **22** (2 sync + 1 len + 1 flags + 4 seq + 4 uptime + 8 bitmap + 2 CRC) |
| Schema | **47 channels**, 112 B of payload if all present (51 since 2026-12-22: four more, sent to the phone only) |
| **Keyframe** (1 Hz, all channels) | **134 B on the wire** |
| **Typical on-change frame** | **65 B measured** |
| Live load | **2 606 B/s = ~21 kb/s** at 40 Hz |

For comparison, the ASCII line measures 132 B/frame on the radio and 244–245 B
in the SD log (`TLM_MSG_LEN` caps it at 360 B — ample).

### Radio rate and radio channels (since 2026-12-17)

The table above is the full 47-channel stream at 40 Hz, which is what the
radio carried until 2026-12-17. Now, so that a track with walls can recover
its gaps in the windows when the car is in sight:

- **The radio sends every 4th tick (10 Hz) by default.** `RATE <hz>` picks 40,
  20, 10 or 5. Frames keep the tick's own `seq`, and the stride rides in the
  flags' high nibble (stride − 1), so the GUI does not read a step of 4 as
  three lost frames. The SD log is untouched: every tick, every channel.
- **25 of the channels go on the radio** (`RADIO_MASK`, announced in the
  schema as `!RADIOMASK,<hex>`). Off the radio, still logged: `gpsTime`,
  `imuSampleUtc`, `altitude`, raw accel/gyro/mag counts, `encoder`,
  `analogIn` and the car-health ids 23–30. The live tab greys them out.
- **Backfill is binary.** Each stored CSV line is re-encoded as a
  self-contained radio frame (~81 B, `REPLAY|KEY`), every stride'th line only,
  paced by a byte budget (`FILLBPS`, default 7 000 B/s since 2026-12-21,
  5 000 before) and sent only as the UART has room (below, "Non-blocking fill
  pump"); card reads yield to the GPS.

Measured on the bench, 2026-12-17 (LPX pair, arm's length):

| | before | now |
|---|---|---|
| Live, 10 Hz | — | **~50 B/frame, ~500 B/s** |
| Live, 40 Hz, radio channels only | 65 B/frame, 2 606 B/s | 42 B/frame, 1 671 B/s |
| Backfill | 10 lines/s of 245 B = **0.25 s of driving per s** | **~28 frames/s = 2.8 s of driving per s** (SD SPI 4 MHz); ~33 = 3.3 s at 12 MHz, below |
| Backfill fidelity | — | 300/300 frames at budgets 5 000, 8 000 and 11 000 B/s; every replayed frame equals the live one with the same `seq` to the channel's resolution |

**Backfill is bound by reading the card, not by the radio**: about 1.4 ms per
245-byte line with the SD library at its default 4 MHz SPI clock
(`SPI_HALF_SPEED`), so raising `FILLBPS` changes nothing.

**SD SPI clock sweep** (2026-12-17, `SDCLK`, the same card and wiring; a 75 s
log written at each speed, then read back by a 10 Hz backfill):

| SD clock | lines read back CRC-clean | backfill | card read per line |
|---|---|---|---|
| 4 MHz (library default) | 2857 / 2857 | 29.1 frames/s | 1.46 ms |
| 8.4 MHz | 2869 / 2869 | 33.3 frames/s | 1.15 ms |
| **12 MHz (default since)** | 2877 / 2877 | 33.0 frames/s | 1.09 ms |
| 16.8 MHz | 2881 / 2881 | 32.8 frames/s | 1.06 ms |
| 21 MHz | 2885 / 2885 | 31.7 frames/s | 1.01 ms |

Every speed was clean. The gain stops at 8.4 MHz because the SD library moves
one byte per `SPI.transfer()` call, and that software overhead does not shrink
with the clock; only a DMA-based library would move it much further. The
firmware now starts the card at 12 MHz (`SD_SPI_HZ_DEFAULT`), so backfill
recovers about 3.3 s of driving per second of link. `nmeaBad` during the 10 s
fills was +3 to +18 at 8.4 MHz and up, and +118 in one 4 MHz run (an earlier
4 MHz run gave +1); not yet explained, and worth a longer test with a real fix.

**Recent gaps come from RAM** (since 2026-12-17). Every radio-stride tick is
also encoded as a self-contained replay frame into a 16 kB ring
(`RING_BYTES`), sent or not, so it holds the last ~20 s of driving (`ringS` on
the heartbeat). A `FILL` whose first frame is still in the ring, at the same
stride, is served from it (`!FILLSTART/FILLEND ...,ram`); anything older falls
back to the card. A frame is written only if it would stall the loop for at
most 48 B of UART drain (4 ms). Measured (bench, LPX at arm's length, 15 s of
driving per request):

| | frames/s | driving per s | `nmeaBad` per fill | fidelity |
|---|---|---|---|---|
| RAM, `FILLBPS` 5 000 (default) | 57.6 | 5.8 s | +0 | 150/150, values identical to live |
| RAM, 8 000 | 71.5 | 7.1 s | +8 | 150/150 |
| RAM, 11 000 | 76.5 | 7.7 s | +7 | 150/150 |
| SD (older than the ring) | 31.6 | 3.2 s | +3 | 101/101, to the log's resolution |
| RAM after a 10 s `QUIET` outage | 56.7 | 5.7 s | +0 | 99/99 of the hole |
| RAM with logging off | 54.0 | 5.4 s | +0 | 75/75; an older gap is refused |

The default budget stayed at 5 000 B/s because the higher ones cost GPS
sentences (superseded 2026-12-21: the fill no longer blocks on the UART, and
the default is 7 000). Lowest free RAM since boot (`ramFree`, a stack-paint low-water
mark) was 14.4 kB with the ring in place.

Three things were found getting there:

1. `fillLineSeq()` read the **last** field before `*CRC` as the sequence. That
   stopped being `seq` when the fused and lap columns were appended after it,
   so backfill had been silently sending nothing since; it now reads field 22.
2. Unaligned `File::read()` goes through the SD library's one shared block
   cache and evicts the log's half-written block (3.5 ms per line). Reads now
   start on a 512-byte boundary, which the library serves without the cache.
3. A 4 ms fill tick overflowed the GPS's 128-byte serial ring: `nmeaBad` +38
   in 11 s of backfill against +1 without. The fill loop now drains the GPS
   between lines and stops when the ring is half full; afterwards +1 in 10 s,
   the same as the baseline.

The old ASCII replay also numbered frames one too low (the CSV is written
before `tlmSeq++`, the live frame after); replayed frames now use the live
numbering.

> The in-code comment at `tsl_daq_tlm_hud.ino:972` still quotes 38 B/frame and
> 1.5 kB/s. **Those figures predate the fused estimator (ch. 38–46) and lap
> timing (ch. 31–37) channels**, which all change every frame at 40 Hz. Current
> reality is 65 B and 2.6 kB/s, and the keyframe went 65 → 134 B.

### SD write stalls and the log queue (2026-12-20)

A long soak through the Bluetooth relay on `Serial3` showed telemetry stalling
about **once a minute**, 200–300 ms each. The sequence numbers stayed
continuous and only the uptime jumped, so neither gap detection nor backfill
saw it: the DueTimer ticks are flags, not counters, so a `loop()` blocked for
more than 25 ms simply loses ticks, from the radio **and** the SD log.

A per-section timer in `loop()` (the `[stall]` lines and the heartbeat's
`worst=`) found the cause: the card held busy **119–135 ms** after one block
write about every 60 s (about every 450 kB, its internal housekeeping; the SD
spec allows up to 250 ms), and the SD library waited for it inside
`println()`. Everything else in the loop stayed under 8 ms.

Fix, in two parts:

- **SD library patch, "lazy busy"** (`third_party/SD/VENDORED.md`): a block
  write returns once the card has taken the data; the busy wait moves to the
  next command, and `SD.cardBusy()` reports it.
- **8 kB RAM log queue**: each line is queued (never blocks; a full queue drops
  the line and counts it in `logDrop`). `loop()` writes whole 512-byte blocks,
  only while the card is idle, within 2 ms. The periodic sync and SD backfill
  reads also wait for an idle card. The queue is drained before close, download and
  backfill.

| 300 s on the bench | before | after |
|---|---|---|
| card waits > 50 ms | 4 in 200 s, 119–135 ms | **none** |
| slowest SD step | 135 ms | < 3 ms |
| log queue peak | — | 2 101 of 8 192 B (normal ~600) |
| lines dropped | — | 0 |
| frames, CRC failures | | 2 992, 0 |

Lowest free RAM (`ramFree`) is now **~6.6 kB** (14.4 kB before the queue).

Two stalls were left, and were fixed on 2026-12-22:

- **The sync, 194-267 ms, three times in about 6 h of soaks.** `flush()` is up
  to four card commands. The card was checked for idle before the first only, so
  housekeeping that started after it was waited out in the loop (from reading
  the code; not caught in the act). `logSync()` now makes one card write per
  pass, each only into an idle card, and runs every **10 s** instead of every
  second. A power cut therefore loses up to the last 10 s of a log; STOP and
  closing the log still save everything.
- **The first log write after boot, 1.7-1.9 s.** The library searched the FAT
  for free space past everything on the card. The file's first cluster is now
  reserved in `setup()`: with the same 63 logs on the card the stall was gone,
  and opening the log took 2.2 s of startup instead. With the logs deleted it
  took 0.1 s.

Soak after both fixes (bench, 2026-12-22): recorded for 2 h 37 min, with no SD
stall, no dropped line and `nmeaBad` 0; it was planned for 6 h and cut short.
At the old rate of about one stall in 2 h that is encouraging, not proof. The
74 MB log was sampled in 25 places: 788 lines, none damaged.

Read back through the queue (2026-12-20): 6 381 lines (160 s) replayed at
stride 1, every line CRC-checked on the car, none missing; a 70 s log
downloaded whole, 2 804 lines, none bad, seq continuous. Three faults were
found and fixed getting there:

1. A download of the live log stopped mid-line at the last synced block: the
   file was opened (taking its size) before the queue was drained.
2. The backfill index stopped recording when full, so it covered the FIRST
   54 min of a log. On a 4.5 h log every FILL scanned forward from minute 54
   and sent nothing. It is now a moving window over the newest 54 min; older
   requests are refused. Tested with a 64-entry window (~102 s): inside it
   served, across the wrap every line, beyond it refused.
3. Backfill reads skipped their tick whenever the card was busy, even for the
   millisecond after a log block: 7 frames/s. They now wait up to 2 ms and skip
   only a long busy. **10 Hz backfill from the card: 53.7 frames/s**, up from 33
   (probably because the old blocking `println()` no longer eats the loop's
   time; not separately measured).

**Non-blocking fill pump** (2026-12-21). The card was no longer the limit: a
5.7 s fill spent about 1 s of CPU. The 5 000 B/s budget was, and raising it
cost GPS sentences because a replay frame written into the full 128-byte
Serial1 TX ring blocked `loop()` while the GPS ring overflowed. Now a frame
is written only if it fits the TX ring whole and the ring will have drained
before the next live frame is due (`fillTxOk`), and the fill runs on every
loop pass rather than once a tick, topping the ring up as it drains. The card
side reads the next frame ahead while the UART drains. Measured (bench, LPX at
arm's length, 10 Hz, 600 frames = 60 s of driving from the card, 100 from RAM):

| `FILLBPS` | card | RAM | `nmeaBad` | live frames lost |
|---|---|---|---|---|
| 5 000 | 65 frames/s (300/300) | 55 | +0 | 0 |
| **7 000 (default)** | **91–92** (600/600, twice) | 78 | +0 | 0 |
| 8 000 | 104 (600/600, twice) | 76 | +0 | 0 |
| 9 000 | 540/600, `!FILLEND` lost | — | +0 | 1 |
| 10 000 | 455/600 | — | +0 | 4 |
| 11 000 | 267/300 | 90 | +0 | 0 |

**The `nmeaBad` column is void** (found 2026-12-22): the GPS was sending no
sentences during these runs, so none could be lost, and the car had less work
to do. The same goes for every `nmeaBad` 0 in the 2026-12-21 and 2026-12-22
soaks. Repeated with a fix (9-10 satellites, 9 min, 2026-12-22):

| `FILLBPS` | card (600/600 each) | RAM (100/100 each) | live frames lost |
|---|---|---|---|
| 5 000 | 56 frames/s | 52 | 0 |
| **7 000 (default)**, twice | **55, 56** | 67, 66 | 0 |
| 8 000 | 55 | 75 | 0 |
| 9 000 | 57 | 81 | 0 |

- **From the card, about 55 frames/s is the real figure, not 91-92**, whatever
  the budget: with the GPS live something other than the budget is the limit
  (not traced). 7 000 still helps the RAM replay.
- **Backfill costs no extra GPS sentences.** `nmeaBad` rose 0.47/s before the
  fills, about 0.2/s during them and 0.2/s after.
- That background loss is fixed (2026-12-22). The core's serial rings hold
  128 bytes, 11 ms at 115200, and the ~560-character heartbeat held the loop
  for about 40 ms every 2 s. `sysTickHook()` (1 ms interrupt) now moves GPS
  bytes into a 1 kB ring and sends USB text from another. Same test, 5 min:
  `nmeaBad` +0 after boot (+102 in the same 5 min before), including five
  rounds of backfill; the card gave 49-53 frames/s. A loop held for much longer
  than 0.3 s still loses sentences (`gpsDrop` counts the bytes).
- Starting a fill from the card held the loop for 314 ms once: it drained the
  queue and synced the log in one blocking go. `fillOpenStep()` now waits for
  both in small steps. Fill starts that stalled: 1 of 43 before (138 ms), 0 of
  123 after; no frame missing, including fills up to the newest line. A start
  takes about 150 ms to answer instead of 110.
- SD and IMU in the same 9 min: no SD stall, `logDrop` 0, `imuErr` 0,
  `imuRetry` 1.

**The radio link, not the UART, is the ceiling: between 8 000 and 9 000 B/s**
of replay plus ~500 B/s live, well under the 11.5 kB/s of 115200 baud. Past it
the car still sends every frame and the LPX, with no flow control, drops them,
live frames included. The default is 7 000 for margin, because MAC retries on
a weak link at the track will lower that ceiling; this is a bench figure only.
At 55 frames/s a second of link recovers 5.5 s of driving. Reading the 3 of 4
lines the stride skips costs ~2.4 ms per frame sent, about 22% of the time at
this rate, so it is not the limit yet.

The same probe caught the other loop stall: an IMU I2C wedge at 72 s held
`loop()` for ~0.8 s before the recovery freed the bus (`imuRecov` +1; 9 in an
earlier 2 h run, about one every 13 min). Fixed below.

### IMU bus lock-ups and the software I2C reads (2026-12-21)

Bench soaks (an hour each, the last one two), logged on the programming port,
with the pins and the MPU's registers read at every lock-up:

| run-time reads | lock-ups | longest `loop()` freeze |
|---|---|---|
| `Wire`, 100 kHz, original recovery (after 500 ms) | 8 | 0.9 s |
| `Wire`, 100 kHz, bus freed at the first failure | 11 | 0.17 s (0.68 s for one at boot) |
| `Wire`, 400 kHz, bus freed at the first failure | 5 | 0.18 s |
| **software I2C, 100 kHz** | **0** | **no IMU stall** |
| **software I2C, 100 kHz, with the retry (final), 2 h** | **0** | **no IMU stall** |

Every lock-up was the MPU holding SDA low until it was clocked free. Where its
registers could be read before re-initialising, it had not reset. A failed
`Wire` read costs about 113 ms in timeouts, which is what froze the loop. Old
Chuckwalla logs show the same lock-ups at 3–10 an hour, so this is not new.

The reads (`imuReadRegs()`) now drive the pins directly; `Wire` is kept for
configuration, and `Wire1` for the HUD. **What is shown is only that the
lock-ups stop when `Wire` and the TWI controller are out of the read path.**
Which step in them causes it is not traced, and neither is why the MPU still
refuses some transfers. The first software hour had 7 refused accel/gyro reads
(address or register byte NACKed), each clean by the next sample. Refusals are
now retried at once: in the final 2 h run the retry recovered 39 (about 20 an
hour, over every IMU read, magnetometer included) and no accel/gyro read failed:
`imuErr`, `imuRecov`, `imuJump` and `nmeaBad` were all 0. A magnetometer read
that fails twice is not counted anywhere. The bench had no GPS
fix and no vibration; it has not been driven.

The only `loop()` stall after boot in those 2 h was one 247 ms `sdFlush`, and
the first software hour had one of 194 ms: the SD side is not entirely free of
stalls. Both fixed on 2026-12-22 ("SD write stalls").

The cost is CPU: the IMU step takes about 4.0 ms (4.3 worst) of each 10 ms tick,
against 2.9 ms through `Wire`. Both wait for the transfer to finish.

A lock-up is still handled if one happens: the bus is freed on the first failed
read, the MPU re-initialised only if it lost its configuration, and a failed
recovery retried after 1, 2, 4 ... 30 s. A failed read no longer feeds the
previous sample to the filter as if it were new. Heartbeat fields: `imuRecov`
(lock-ups and other recoveries), `imuLight` (those needing only the bus freed),
`imuErr` (accel/gyro reads that failed even after the retry), `imuRetry`
(refusals the retry recovered), `imuGlitch` (failure runs that cleared alone),
`imuJump` (impossible gyro steps).

### HUD freezes (fixed 2026-12-23)

When the HUD's bus (`Wire1`) stopped responding, `Wire` waited about 0.1 s per
write and the HUD library ignored the error. Seen on 2026-12-22 as `loop()`
frozen for 26 s and 39 s just after a reset, and on 2026-12-23 as a 1.52 s
freeze about every 2 s, long after boot, with holes in the radio, the phone and
the log.

`third_party/WiseChipHUD` is now patched: a write gives up after 1 ms without
progress, a refused write is retried once, and after a failure all writes are
skipped. Every 5 s the firmware clocks the bus free and restarts the display,
then clears and redraws it over several ticks. A HUD that does not answer at
boot is looked for in the same way. The boot log gives the state of SDA1 and
SCL1; the heartbeat has `hud` (answering), `hudFault` and `hudRefuse`.

Bench, with the HUD dead at boot (both lines low): no gap over 0.16 s on the
radio, and the HUD came back by itself about 5 s later. Not tested: pulling a
wire while it runs. Why the bus stops is not established; suspect the wiring.

### SD download (block protocol, not a stream)

Streaming loses data — the XBee has no flow control on this wiring, so its
buffer overruns and bytes vanish mid-line. Measured: two downloads of the same
49 kB file came back byte-different. So the receiver pulls one block and checks
a CRC, which makes the transfer self-pacing.

| `XFER_BLOCK` | result |
|---|---|
| 512 | 0 retries, 1 207 B/s |
| **1024** | **0 retries, 3 508 B/s** (same MD5 as the 512 run) |
| 2048 | **fails every time** — buffer overruns, CRC rejects every block, transfer never completes |

**The transfer is latency-bound, not bandwidth-bound.** 3 508 B/s at 1024 B
blocks is a 292 ms cycle, of which only ~52 ms is airtime at 156.25 kbps. This
is why no radio upgrade will speed it up much — the win would be in the
round-trip, not the RF rate.

> A regression from **3 508 → 2 374 B/s** was observed and has never been
> explained. Open.

---

## 5. Power

> **This is the least documented part of the system.** The firmware contains no
> voltage, current or brownout monitoring of any kind — the only analog input in
> use is `A0`, and that is motor-command sense, not supply. There is no record
> anywhere in the tree of how the Due is fed in the car, what regulates it, or
> what the battery is.

Known current draws:

| | |
|---|---|
| XBee-PRO 900 | 17 dBm class; see Digi sheet |
| XBee LPX 900 (fitted) | 110 mA TX / 28 mA RX / 1.2 µA sleep, 2.1–3.6 V |
| Due + peripherals | not measured |

**To fill in:** supply topology, regulator, battery capacity, measured total
draw, and expected run time. See gap 1 — this is the top-priority gap.

---

## 6. RF link and link budget

### Current link

The XBee LPX 900 (`XB-LPX-DMST-001`) pair is integrated, replacing the
XBee-PRO 900 on `Serial1` in place. It was configured on 2026-12-15 and
measured on the bench the same day: telemetry runs at the full 40 Hz with
the radios in unicast, and the Radios panel (Device tab) reads, scans and
writes both modules over the air.

| | value |
|---|---|
| Radio | XBee LPX 900, DigiMesh, transparent serial at **115200** (`BD` 7) |
| RF data rate | **200 kb/s** (`BR` 1; `BR` 0 = 10 kb/s) |
| Hop set | **25 channels** (`MF` 25), from the mask in `CM` |
| TX power | +19 dBm (`PL` 4, the maximum) |
| Addressing | unicast between the pair (`DH`/`DL` = the other's `SH`/`SL`) |
| Network ID | `ID` 2A7C on both |
| Antennas | 5 dBi omni, RP-SMA, both ends |
| **System gain** | **not re-measured; see the note below** |

The earlier XBee-PRO link's 127 dB figure used the XBP09's 156.25 kb/s rate and
its −100 dBm sensitivity; neither applies to this pair. The LPX's sensitivity
at 200 kb/s is not yet mapped from the guide's table to `BR` 1. Until it is,
do not quote a system gain or margin for the current link.

### LPX 900 rate options

`BR` has two settings (LPX guide, BR command): **0 = 10 kb/s, 1 = 200 kb/s**.
Digi's spec table in the same guide still lists the old 10/110/250 kb/s rates
with −113/−108/−104 dBm, so the sensitivity at 200 kb/s is **presumed** to be
near the old 250 kb/s figure (−104 dBm) and has not been confirmed. Treat the
`BR` 1 row as indicative.

| `BR` | TX | sens | **system gain** | net capacity (~46% eff.) | carries 40 Hz? |
|---|---|---|---|---|---|
| 1 = 200 kb/s (in use) | 19 | −104 (presumed) | **133 dB** | **11.5 kB/s** | **yes (23% used)** |
| 0 = 10 kb/s | 19 | −113 | 142 dB | 575 B/s | **no, 4.5x over** |

System gain = TX 19 + two 5 dBi antennas 10 + sensitivity. The old XBee-PRO
link was 127 dB, so `BR` 1 is about +6 dB on paper. The 46% RF efficiency
factor comes from the XBee-PRO measurement below and is **not re-measured on
the LPX**; the measured part is that 40 Hz telemetry (about 2.6 kB/s) runs
with no loss on the bench.

The 46% factor is derived from this system's own measurements on the old link:
2 606 B/s of payload on a link that sustains about 9 kB/s out of 156.25 kbps raw.

### Path loss and margin

Free-space path loss at 915 MHz = **91.7 dB + 20·log₁₀(d in km)**.

| distance | path loss | margin, old XBee-PRO | margin, LPX `BR` 1 (presumed) |
|---|---|---|---|
| 500 m | 85.7 dB | 41 dB | 47 dB |
| 1 km | 91.7 dB | 35 dB | 41 dB |
| 2 km | 97.7 dB | 29 dB | 35 dB |

**Sitting inside the circuit the car is never more than ~1 km away, so there is
already ~35 dB of spare margin (about 41 dB with the LPX, on the presumed sensitivity).** This is the single most important fact about
the RF design: **the link is not range-limited.** Any dropouts observed are
obstruction, antenna geometry or multipath, and neither a stronger radio nor a
bigger pit antenna addresses those.

### Why 10 kbps is unreachable at 40, 20 or even 10 Hz

At 10 kbps the 134 B keyframe needs **107 ms of airtime** — longer than the
100 ms window between frames at 10 Hz, and 2.1 windows at 20 Hz. It overruns
before any telemetry is sent. Reaching 10 kbps would mean ~5 Hz telemetry
*plus* schema surgery (drop mag, car-health, predicted/best lap; shrink the
bitmap to 4 B once under 32 channels; drop `uptimeMs`; `seq` to 2 B → header
22 → 12 B). Not worth 5 dB when backfill already recovers gaps.

### Antenna geometry

A magnetic mount radiates **above** the plane it sits on; below the roof plane
there is a deep null formed by the car's own bodywork. **If the pit antenna is
lower than the car's roof, the link is working into that null** — and then also
through other cars, Armco, and catch fencing, which at λ/2 ≈ 16 cm mesh spacing
is an effective screen. Raising the pit antenna to 4–6 m is free and worth more
than any gain upgrade.

Elevation angles with a 4 m pit mast: 0.4° at 600 m, 2.3° at 100 m, 7.6° at
30 m. A 5 dBi omni (~40° vertical beamwidth) covers all of it easily; a 9 dBd
collinear (~9°) would not.

Across one lap, near/far distance alone swings received power by **~24 dB**
(50 m to 800 m), so the link must close at the far point.

---

## 7. Gap assessment

Ordered by what I would fix first. Items 1–3 are the ones I think are
genuinely load-bearing.

### 1. No supply monitoring at all — highest value, lowest cost

There is no battery voltage, current, or brownout channel anywhere in the
firmware. A sagging battery, a failing regulator or a loose terminal is
**invisible until the log simply stops**, and then it is indistinguishable from
a crash, a card failure or an RF dropout.

`gui/rocket_tab.py` already parses a `vbat` channel for the rocket. The car has
nothing. One analog input and a divider, into one of the eight already-reserved
schema slots (23–30), closes this permanently. Cheapest high-value change
available.

### 2. The recorded stream is aliased relative to the IMU's filter bandwidth

DLPF mode 3 passes **42 Hz**. The log and telemetry run at **40 Hz**, so Nyquist
is **20 Hz** — content from 20–42 Hz folds back into the recorded data. The
in-car filter is fine (it reads at 100 Hz, Nyquist 50 Hz); it is the *recorded*
stream that is undersampled, and a car has real vibration energy in that band
from engine and suspension.

This matters beyond data hygiene: **PC-side re-analysis works from the aliased
40 Hz log while the car's own filter worked from clean 100 Hz samples.** That is
a plausible contributor to the known car-vs-PC estimator disagreement, and it is
testable — decimate a 100 Hz capture to 40 Hz both with and without averaging
and compare the fusion output.

Fixes, cheapest first: `setDLPFMode(4)` (21 Hz accel / 20 Hz gyro) to match the
log's Nyquist, or average the 100 Hz reads into each 40 Hz output. The first is
a one-line change but costs the 100 Hz filter some bandwidth; the second is
strictly better and slightly more work.

**Stated as a hypothesis, not a proven cause.** It needs the test above.

### 3. No link-quality telemetry, so dropouts cannot be diagnosed

With ~35 dB of margin, any dropout is almost certainly shadowing or multipath —
but nothing in the system records RSSI, so "the link dropped" cannot be told
apart from "the radio was fine and the car was shadowed." `rocket_tab.py:804`
already defines the format to copy: `!LINK,<seq>,<rssi>,<snr>,<good>,<badcrc>,<age ms>`.

**Interim measure that costs nothing:** every frame carries `seq` and `lapDist`
(ch. 32), and gap detection already knows which sequences never arrived. Plot
lost-frame rate against `lapDist` to get a dropout map of the circuit. Clustered
at fixed positions → obstruction. Scattered → multipath or margin. Do this
before spending anything on RF.

### 4. Single logging path, and backfill depends on it

The SD card is both the complete record and the backfill source. If the card
fails or is absent, the radio carries on-change frames only and there is **no
recovery path at all** — FILL has nothing to read from. A RAM ring buffer was
considered and cut (only ~20 s at 40 Hz using all free memory, and a car behind
a hill is out for longer). Card-absent is handled gracefully (`sdReady` with
retry), so this is a resilience gap, not a bug.

### 5. No hardware watchdog or reset-cause reporting

There is an application-level stall watchdog for IMU `DATA_RDY`
(`IMU_STALL_MS`), but the SAM3X WDT is unused and `RSTC`/`RSTTYP` is
never read. A firmware hang is unrecoverable without a power cycle, and after
any reset there is no record of *why*. A WDT would not help the known I2C
wedge at boot (SDA held low after a soft reset; `i2cBusRecover()` clocks it
free, though some have needed a power cycle) — but it would recover a hang, and
reset-cause reporting would end the guessing.

### 6. The magnetometer is logged and transmitted but has no consumer

Channels 13–15 are read, scaled and logged at 40 Hz, and nothing uses them.
Heading comes from the GPS fixes via `boot_cal`'s forward-vs-reverse
determination, not from the mag. **Off the radio since 2026-12-17** (they cost
6 B/frame there); still in the SD log, so wiring them into the attitude
solution later loses no data.

### 7. Eight car-health channels declared but not wired

Channels 23–30 (throttle position, brake pressure, engine RPM, oil temp, water
temp, oil pressure, fuel level, fuel flow) carry zeros. Declaring them early so
channel ids never shift is the right call. They are off the radio since
2026-12-17 (they cost 16 B of every keyframe); **when one is wired, take its
bit out of `RADIO_DROP`** or it will be logged but never seen live. Slot 23–30
is where supply voltage (gap 1) should go.

### 8. MPU-9150 is EOL with no second source

Single IMU, no redundancy, and the scale factors are hand-calibrated **per
unit** (3.4 LSB/deg/s is this chip's number, not the part's). A replacement
means redoing the turntable calibration, and the part is no longer
manufactured. Worth buying a spare now and calibrating it while the rig exists.

Related: because scale factors are not estimated in flight (correctly — they
are not separable), **a mechanical change to the mount silently invalidates
calibration with no in-flight detection.**

### 9. Known-open verification items

- **ZUPT arming unverified on hardware.** `fuseZupt = 0` observed for 20 s with
  `fuseV` reading 0.62–2.02 mph parked. Given parked Doppler p99 is 1.00 mph and
  max 4.40, the `FUSE_ZUPT_MAX_MPH 1.0` gate sits right at the noise floor —
  suspect it never arms. This is load-bearing: ZUPT is what re-measures gyro
  bias at every stop.
- **`.TRK` CRC-rejection branch never exercised.** A corrupt venue file's
  handling is untested.
- **SD download regression 3 508 → 2 374 B/s** never explained.
- **Car vs PC gyro bias disagreement**: (−41.9, −39.9, 97.8) counts vs the
  bench's ~(−1, −3, 7). Possibly related to gap 2.

### 10. Ground-station performance defects

- `gui/analysis.py` **never downsamples**. `setDownsampling`/`setClipToView`
  appear only at `telemetry_gui.py:2109`, so the Lap Analysis tab draws every
  sample of every selected channel.
- `_enable_gpu()` returns `True` whenever `useOpenGL(True)` does not raise. The
  bundled `opengl32sw.dll` (Mesa llvmpipe) never raises, so on software GL the
  app believes it has a GPU and **switches antialiasing on — the 427 ms/frame
  path**. There is no `GL_RENDERER` check anywhere in `gui/`.
- Six stacked channels need 900 px of plot area (`analysis.py:2378` sets a
  150 px per-row minimum), which is the binding constraint on any trackside
  laptop choice.

---

## What is *not* a gap

Worth recording, so these are not re-litigated:

- **Link budget.** ~41 dB of margin at 1 km with the LPX (presumed sensitivity; ~35 dB on the old XBee-PRO). Range is not the problem.
- **Bandwidth.** ~0.5 kB/s live at 10 Hz (1.7 kB/s at 40 Hz) plus ~2.4 kB/s
  while backfilling, on a link that sustained ~9 kB/s on the old radio.
  Nothing is tight; backfill is bound by the card, not the link.
- **Flow control on the download path.** Absent in hardware, but the block
  protocol makes the transfer self-pacing by construction.
- **GPS latency.** Measured at 0.220 s and compensated in both firmware and
  `fusion.py`.
- **In-flight scale estimation.** Correctly omitted — the states are not
  separable, and each failure announced itself by sitting on its clamp.
- **`TLM_MSG_LEN` at 360 B.** SD-only, and real lines measure 244–245 B.
