# The car's filter

The Kalman filter on the Due (`fuse...` in `tsl_daq_tlm_hud.ino`): forward acceleration and turn rate carry
position, speed and heading on, and each GPS fix (20 Hz) corrects them. Small on purpose: the
Due has no floating-point hardware. `gui/fusion.py` (`Ekf6`) is its copy on the PC, for checking. The other filters
are in `estimator_gui.md` and `estimator_phone.md`; frames, signs and measurements in `estimator.md`.

## 1. States

Frames: $b$ is the IMU's own axes; $\hat x_c, \hat y_c, \hat z_c$ are the car's forward, left and up in them. A tilde
marks a raw reading, in counts. Position is metres north and east of the first fix.

$$x = [\ N\ \ E\ \ v\ \ \psi\ \ b_g\ \ b_a\ ]^T$$

$P_0$ is diagonal. "Start" is one standard deviation, "growth" is $q$ in section 3.

| State | Unit | Starting value | Start | Growth $q$, per $\sqrt{s}$ |
|---|---|---|---|---|
| $N, E$ position | m | the first fix (0) | 5 | 0.2 |
| $v$ speed, never below 0 | m/s | GPS speed | 2 | 0.15 |
| $\psi$ direction of travel, clockwise from north | rad | GPS course | 0.52 (30°) | 0.0175 (1°) |
| $b_g$ bias of the heading rate | rad/s | 0 | 0.00053 (0.03°/s) | 0.0000053 |
| $b_a$ bias of the forward acceleration | m/s² | 0 | 0.5 | 0.01 |

There is no roll, pitch, height or scale error: those come from calibration (section 6) or are left out. A hill
or body pitch therefore looks like forward acceleration, and $b_a$ takes up the steady part.

## 2. State transition

At every IMU reading (100 Hz), counts first become SI units with the bench calibration:

$$a^b = T_a\thinspace(\tilde a^b - \beta_a) \qquad \omega^b = M_g\thinspace(\tilde\omega^b - \beta_g)$$

Then only two numbers are used, the forward acceleration and the turn rate about up:

$$a_x = \hat x_c\cdot a^b - a_0 - b_a \qquad \dot\psi = -\hat z_c\cdot\omega^b - b_g$$

The minus: a left turn is positive about up, and heading runs clockwise. $a_0$ is the offset
measured while parked. Before forward is known (section 6), $a_x = 0$ and the GPS alone carries the speed.

$$N_{k+1} = N_k + v_k\cos\psi_k\thinspace\Delta t \qquad E_{k+1} = E_k + v_k\sin\psi_k\thinspace\Delta t$$

$$v_{k+1} = \max(0,\ v_k + a_x\Delta t) \qquad \psi_{k+1} = \psi_k + \dot\psi\thinspace\Delta t$$

The biases stay as they are. An IMU away from the centre of mass can be allowed for (`CAL R`); it is 0.

## 3. Covariance propagation

The same equations, differentiated:

$$F = \begin{bmatrix} 1 & 0 & \cos\psi\thinspace\Delta t & -v\sin\psi\thinspace\Delta t & 0 & 0 \cr 0 & 1 & \sin\psi\thinspace\Delta t & v\cos\psi\thinspace\Delta t & 0 & 0 \cr 0 & 0 & 1 & 0 & 0 & -\Delta t \cr 0 & 0 & 0 & 1 & -\Delta t & 0 \cr 0 & 0 & 0 & 0 & 1 & 0 \cr 0 & 0 & 0 & 0 & 0 & 1 \end{bmatrix}$$

$$P^- = F P F^T + Q \qquad Q = \mathrm{diag}(q_i^2)\thinspace \Delta t$$

- The two $-\Delta t$ terms are why GPS speed corrects $b_a$ and GPS course corrects $b_g$.
- The position's $q$ must not be 0: the filter would grow too sure of itself and refuse good fixes.

## 4. Measurement update

For a measurement $z$ with noise $R$, the prediction $\hat z$ and rows $H$:

| Step | Equation |
|---|---|
| Innovation | $\nu = z - \hat z$ |
| Its expected variance | $S = H P^- H^T + R$ |
| Kalman gain | $K = P^- H^T S^{-1}$ |
| State | $x^+ = x^- + K\thinspace\nu$ |
| Covariance | $P^+ = (I - K H)\thinspace P^- (I - K H)^T + K R K^T$ |

The long form of the last line keeps $P$ symmetric in 32-bit arithmetic.

| Measurement | Innovation $\nu$ | $H$ | Noise (1 σ) | Refused if |
|---|---|---|---|---|
| Position, both axes together | $z_N - (N - v\tau\cos\psi)$, $z_E - (E - v\tau\sin\psi)$ | 1 at $N$; 1 at $E$ | 0.30 m | 25 m off or more |
| GPS speed | $z_v - v$ | 1 at $v$ | 0.10 m/s | 20 m/s off or more |
| GPS course, above 3 mph | $z_\psi - \psi$, within ±180° | 1 at $\psi$ | 5° | – |
| Parked | $0 - v$ | 1 at $v$ | 0.02 m/s | never |

$\tau$ = 0.22 s is how old a fix is when it arrives. It is taken as exact and left out of $H$: putting it in
let ordinary position noise swing heading and speed. So the filter's position is the car's now, ahead of the fix.

**Unlikely measurements are weakened, not dropped.** With $n = \nu^T S^{-1}\nu$ and the 99 % limit $n_{99}$ (6.6
for one number, 9.2 for two):

$$n \gt n_{99}: \qquad R \leftarrow R\thinspace\frac{n}{n_{99}}, \quad \mathrm{then}\ S\ \mathrm{and}\ K\ \mathrm{again}$$

**Parked** means: GPS speed at most 1 mph, and no fix more than 1 m from the first of them for 1.5 s, and a fix in the
last 2 s. It then runs at every IMU reading. Without it a 2 mg bias grew to 4 km in ten minutes, because the GPS
stops giving new positions when the car stops.

## 5. Order, and recovery

1. Every IMU reading: calibration sums, sections 2 and 3, then "parked" if it applies.
2. Every fix (`$GPRMC`): position, speed, course, in that order; then the lap rules run.

**Lost:** after more than 25 positions in a row refused, or when the lap timing asks for it, $N$ and $E$ are
taken from the fix, and the covariance is replaced: 10 m, 10 m, 3 m/s, 45°, and the starting values for the biases.

**Lap timing** uses this position while it is close to the fix: taken up within 15 m, dropped beyond 25 m, with the
plain GPS position in its place. After 25 fixes in a row beyond 25 m it asks for the restart above.

## 6. Calibration

**From the bench** (`CAL.TXT` on the card, or compiled in): $T_a$, $M_g$, $\beta_a$, and the noise and lag
numbers above.

**Parked for 5 s at boot:** the mean gyro reading is $\beta_g$; the mean acceleration, as a unit vector, is $\hat z_c$,
and its length is $g$. What remains forward and left is the offset $a_0$.

**Driving,** above 10 mph and while speeding up, braking or turning: the accelerometer should read

$$a^b = \dot v\thinspace\hat x_c + v\omega_{up}\thinspace\hat y_c + g\thinspace\hat z_c = X c, \qquad c = [\ \dot v\ \ v\omega_{up}\ \ g\ ]^T$$

with $\dot v$ from the smoothed GPS speed. Least squares over all samples gives the three directions at once:

$$X = \Big(\sum a^b c^T\Big)\Big(\sum c\thinspace c^T\Big)^{-1}$$

- Used after 3000 samples, if its up column has length 0.85 to 1.15 and the samples agree on which way is forward.
  It is made square starting from up, and refined every 400 samples.
- This takes the slope the car was parked on out of $\hat z_c$. After the first solution the sums start again.
- A car mostly driven backwards would get forward wrong: GPS speed has no sign.

## 7. Height

Not part of the six states. GPS altitude goes through its own two-state filter (height $h$, climb $c$), 20 Hz:

$$h^- = h + c\thinspace\Delta t \qquad \nu = z_h - h^- \qquad h = h^- + K_1\nu \qquad c = c^- + K_2\nu$$

with 2.5 m of measurement noise and $q^2$ of 0.05 and 0.25 per second. There is no IMU in it.

## 8. What it puts out

| Channel | From |
|---|---|
| `fusedLat`, `fusedLon`, `fusedSpeed` | $N, E$ through the origin; $v$ |
| `fusedAccLong`, `fusedAccLat` | $a_x$; the same to the left, without $b_a$ |
| `fusedRollRate`, `fusedPitchRate`, `fusedYawRate` | $\omega^b$ on the car's axes |
| `fusedAlt` | section 7 |

## 9. How fast it follows the GPS

Simulated 2026-12-31 with `gui/fusion.py`: straight at 30 m/s, IMU at 100 Hz, then the GPS position moved by 0.1 m while its
speed and course stayed. What is left of the offset:

| | 0.25 s | 0.5 s | 1 s | 2 s | Within 5 % after |
|---|---|---|---|---|---|
| Along the road | 47 % | 22 % | 5 % | 0 % | 1.0 s |
| Across the road | 16 % | −25 % | −27 % | 3 % | 1.5 s |

Across, it overshoots by about a quarter: a sideways miss also turns the heading. Random GPS noise of 0.13 m
becomes 0.04 m along and 0.06 m across. Slow GPS drift goes straight through.
