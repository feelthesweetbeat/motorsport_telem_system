# The ground station's filter

The error-state Kalman filter in `gui/fusion_full.py` (`EkfFull`). It runs on the PC **after** the drive, over a log:
from **Lap Analysis** (the `fused_...` channels) and from the **Estimator** tab. The live plots show the car's own
filter (`estimator_car.md`). The phone's is in `estimator_phone.md`; frames, signs and measurements are in
`estimator.md`.

## 1. States

Frames: $n$ is east-north-up, $b$ is the IMU's own axes. A tilde marks a raw reading.

**Nominal state**, carried with the full nonlinear equations: position $p$, velocity $v$ (both in $n$), attitude $C$
(turns $b$ into $n$; stored as a quaternion), biases $b_a, b_g$, scale errors $s_a, s_g$, and $r$, the IMU's place from
the centre of mass.

**Error state**, what the filter estimates (24, three each):

$$\delta x = [\ \delta p\ \ \delta v\ \ \delta\theta\ \ \delta b_g\ \ \delta b_a\ \ \delta s_g\ \ \delta s_a\ \ \delta r\ ]^T$$

$\delta\theta$ is about the IMU's axes: $C_{true} = C\thinspace\mathrm{Exp}(\delta\theta)$. (The phone's is about
east, north and up, so it stands on the other side.)

"Start" is one standard deviation of the diagonal $P_0$, "growth" is $q$ in section 3.

| States | Unit | Starting value | Start | Growth $q$, per $\sqrt{s}$ |
|---|---|---|---|---|
| position | m | the fix, height 0 | 0.3 | 0.2 |
| velocity | m/s | 0, parked | 0.05 | 0.2 |
| attitude | rad | section 6 | 0.035 (2°) | 0.00035 (0.02°) |
| gyro bias | rad/s | 0, after the parked mean is taken off | 0.035 (2°/s) | 0.000035 |
| accelerometer bias | m/s² | 0 | 0.5 | 0.0032 |
| gyro scale, accelerometer scale | – | 0 | **frozen** | 0.00001 |
| IMU position $r$ | m | 0, or measured with a tape | **frozen** | 0 |

**Frozen** means start 0: only 15 of the 24 are really estimated. Driving does not show the other nine: set free, the gyro
scale ruined the attitude and $r$ went to 4.5 m (`estimator.md` 7).

## 2. State transition

For every log line, $\Delta t$ after the last ($\circ$ is element by element):

$$\omega = (\tilde\omega - b_g)\circ(1 + s_g) \qquad a^b = (\tilde a^b - b_a)\circ(1 + s_a) - \ell$$

$$\ell = \dot\omega\times r + \omega\times(\omega\times r) \qquad \dot v = C_k\thinspace a^b - [0\ \ 0\ \ g]^T, \quad g = 9.80665$$

$$p_{k+1} = p_k + v_k\Delta t + \tfrac12\dot v\thinspace\Delta t^2 \qquad v_{k+1} = v_k + \dot v\thinspace\Delta t \qquad C_{k+1} = C_k\thinspace\mathrm{Exp}(\omega\Delta t)$$

$\tilde a^b$ and $\tilde\omega$ are in SI units here, by the datasheet scales. $a^b$ still has gravity in it; $\dot v$ is the
car's acceleration. $\ell$ is what an IMU away from the centre of mass feels (from smoothed rates); 0 while $r$ is 0.

## 3. Covariance propagation

With $[\phi]_\times$ the cross-product matrix, the errors move by

$$\delta\dot p = \delta v$$

$$\delta\dot v = -C[a^b]_\times\thinspace\delta\theta - C\thinspace\mathrm{diag}(1 + s_a)\thinspace\delta b_a + C\thinspace\mathrm{diag}(\tilde a^b - b_a)\thinspace\delta s_a - C\thinspace([\dot\omega]_\times + [\omega]_\times^2)\thinspace\delta r$$

$$\delta\dot\theta = -[\omega]_\times\thinspace\delta\theta - \mathrm{diag}(1 + s_g)\thinspace\delta b_g + \mathrm{diag}(\tilde\omega - b_g)\thinspace\delta s_g$$

The rest have zero derivative. As a matrix $\delta\dot x = A\thinspace\delta x$, and

$$F = I + A\thinspace\Delta t \qquad P^- = F P F^T + Q \qquad Q = \mathrm{diag}(q_i^2)\thinspace\Delta t$$

The code also keeps the $\tfrac12\Delta t^2$ terms of position. The $\delta\theta$ column is why GPS velocity corrects
tilt and heading.

## 4. Measurement update

Three axes at a time, with noise $R = \sigma^2 I$:

| Step | Equation |
|---|---|
| Innovation | $\nu = z - \hat z$ |
| Its expected variance | $S = H P^- H^T + R$ |
| Kalman gain (24 × 3) | $K = P^- H^T S^{-1}$ |
| Error estimate | $\delta x = K\thinspace\nu$ |
| Covariance | $P^+ = (I - K H)\thinspace P^- (I - K H)^T + K R K^T$ |

$\delta x$ then goes into the nominal state and is zero again: $C \leftarrow C\thinspace\mathrm{Exp}(\delta\theta)$, all
others are added.

| Measurement | Innovation $\nu$ | $H$ | $\sigma$ | When | Refused if |
|---|---|---|---|---|---|
| Position | $z_p - (p - v\tau)$ | $I$ at $\delta p$ | 0.15 m | new fix | more than 25 m off |
| Velocity | $z_v - v$ | $I$ at $\delta v$ | 0.10 m/s | new fix | more than 10 m/s off |
| Parked | $0 - v$ | $I$ at $\delta v$ | 0.02 m/s | every line while parked | never |
| Accelerometer | $\tilde a^b - h$ | below | 2.5 m/s² | every 20th line | wildly unlikely |

- The GPS's height and climb are not used: both are given as 0, so the road is taken as flat.
- $\tau$ is the age of a fix. Lap Analysis uses **0**, so its positions trail the car as the GPS does and stay
  comparable with saved reference laps. The Estimator tab uses the measured lag, about 0.22 s.
- "Parked" is GPS speed at most 0.1 m/s with a steady accelerometer for about a second.

**Accelerometer against the GPS.** The car's acceleration $a_{gps}$ is the GPS velocity, differentiated and averaged over 2 s,
half of it from the future. With the attitude it foretells the reading:

$$h = (u + \ell)\oslash(1 + s_a) + b_a, \qquad u = C^T(a_{gps} + [0\ \ 0\ \ g]^T)$$

$\oslash$ divides element by element. With $D = \mathrm{diag}(1 + s_a)^{-1}$, its rows are

$$H_{\theta} = D\thinspace[u]_\times \qquad H_{b_a} = I \qquad H_{s_a} = -D^2\thinspace\mathrm{diag}(u + \ell) \qquad H_r = D\thinspace([\dot\omega]_\times + [\omega]_\times^2)$$

This is what holds roll and pitch. Comparing with gravity alone would take cornering for tilt. If $n = \nu^T S^{-1}\nu$ is over
16.3, $R$ is multiplied by $n/16.3$; over 1630 the reading is dropped.

## 5. Recovery

After more than 40 refusals in a row, the position is taken from the fix and every state's uncertainty is opened to at least
10 m, 5 m/s, 30°, 2°/s, 0.5 m/s², 0.2, 0.2 and 1 m.

**Two known faults** (found 2026-12-31, not fixed):

- **It does not get that far.** Every accepted accelerometer update sets the count back to 0, twice a second. Simulated: started
  100 m off, the filter was still 100 m off after two minutes, with 9 refusals in a row at most.
- **It would free the frozen states**, because it opens all 24.

## 6. Starting

The whole log is known, so the calibration (`boot_cal.py`) may look ahead:

1. **Up and gyro bias:** averages over the first 5 s or more parked with a fix. An acceleration more than 15 % off $g$ stops it.
2. **Forward and left:** the least squares of `estimator_car.md` section 6, over the whole drive.
3. **Forwards or backwards:** for each stretch of driving, the direction moved is compared with the heading from the gyro.
   Reversing out of a parking spot is recognised.
4. **Heading at the start:** carried back by the gyro from the driving to the parked start.

Without a parked stretch it starts at the first fix above 8 mph: level from one accelerometer reading, heading from
the GPS course, and with larger uncertainty (5 m, 2 m/s, 5° of tilt, 30° of heading). There is then no "parked" update, so the
position can run away at stops. The label under the button says so.

## 7. What it puts out

`fused_...` channels, in the car's axes: acceleration without gravity, rotation rates, roll, pitch and yaw, position, velocity, speed
and heading. The raw channels are not changed.

A backward pass (`smooth()`) exists but nothing calls it: apart from the calibration and $a_{gps}$, the filter uses only
the past.

## 8. How fast it follows the GPS

Simulated 2026-12-31 with this code: straight at 30 m/s, log at 40 Hz, fixes at 20 Hz, then the GPS position moved by 0.1 m
while its velocity stayed. What is left of the offset, in any direction:

| 0.25 s | 0.5 s | 1 s | Within 5 % after |
|---|---|---|---|
| 22 % | 5 % | 0 % | 0.5 s |

Random GPS noise of 0.13 m becomes 0.05 m. Slow GPS drift goes straight through. It follows faster than the car's filter
because it trusts the position more (0.15 m against 0.30).
