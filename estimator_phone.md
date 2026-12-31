# The phone's filter

The error-state Kalman filter in `android/decoder/src/main/kotlin/telemetry/Ins.kt`: the phone's
accelerometer and gyro carry position, velocity and attitude on, and each GPS fix (1 Hz) corrects them
and the sensors' errors. Lap timing uses its position. The car's and the PC's filters are in
`estimator.md`; results are in `android/README.md`.

## 1. States

Frames: $n$ is east-north-up, $b$ is the phone's own axes. A tilde marks a raw reading.

**Nominal state**, carried with the full nonlinear equations: position $p$, velocity $v$ (both in $n$),
attitude $C$ (turns $b$ into $n$), biases $b_a, b_g$, scale errors $s_a, s_g$, and the car's
forward, left and up directions in the phone's axes, $\hat x_c, \hat y_c, \hat z_c$.

**Error state**, what the filter estimates (23):

$$\delta x = [\ \delta p\ \ \delta v\ \ \delta\theta\ \ \delta b_a\ \ \delta b_g\ \ \delta s_a\ \ \delta s_g\ \ \delta\psi\ \ \delta\vartheta\ ]^T$$

It is truth less nominal. $\delta\theta$ is about east, north and up: $C_{true} = \mathrm{Exp}(\delta\theta)\thinspace C$.
$\delta\psi, \delta\vartheta$ are the yaw and pitch of the car's forward direction in the phone.

**Starting values.** $P_0$ is diagonal. "Start" is one standard deviation, "growth" is $q$ in section 3.

| # | State | Unit | Starting value | Start | Growth $q$, per $\sqrt{s}$ |
|---|---|---|---|---|---|
| 0, 1 | position east, north | m | the fix | 2 | 0.2 |
| 2 | position up | m | the fix | 5 | 0.2 |
| 3, 4 | velocity east, north | m/s | GPS speed and direction | 0.3 | 0.15 |
| 5 | velocity up | m/s | 0 | 0.5 | 0.15 |
| 6, 7 | tilt about east, north | rad | gravity while parked | 0.03 (1.7°) | 0.0003 |
| 8 | heading | rad | found by driving (section 6) | 0.1 (5.7°) | 0.0003 |
| 9–11 | accelerometer bias | m/s² | along up: parked reading less 9.80; else 0 | 0.1 | 0.002 |
| 12–14 | gyro bias | rad/s | the parked mean | 0.001 (0.057°/s) * | 0.00001 |
| 15–17 | accelerometer scale error | – | 0 | 0.003 | 0 |
| 18–20 | gyro scale error | – | 0 | 0.005 | 0 |
| 21 | mount yaw | rad | direction of travel, first fix above 8 m/s | 0.1 (5.7°) | 0.0001 |
| 22 | mount pitch | rad | the same | 0.05 (2.9°) | 0.0001 |

\* plus the uncertainty of the parked mean, in quadrature (at least 0.0002 rad/s).

## 2. State transition

**First, against aliasing** (`SensorMeans.kt`): the sensors are read at 200 Hz and integrated by the
trapezoidal rule over steps of 10 ms. The filter gets the integral over the step, i.e. the mean:

$$\tilde a^b = \frac{1}{\Delta t}\sum_i \tfrac12 (a_{i-1} + a_i)(t_i - t_{i-1}) \qquad \mathrm{at\ 200\ Hz:}\ \ \tfrac14 (a_0 + 2a_1 + a_2)$$

and $\tilde\omega$ likewise. The gain is $\cos^2(\pi f/200)$ at frequency $f$ in Hz:

| 10 Hz | 20 Hz | 50 Hz | 75 Hz | 90 Hz | 100 Hz |
|---|---|---|---|---|---|
| 0.98 | 0.90 | 0.50 | 0.15 | 0.02 | 0 |

What would fold to a steady push (near 100 Hz) is gone. Velocity and position get no delay, because the
integral is complete up to its stamp. What the sensor itself folds down, from above 100 Hz, stays in.

Then, every step $\Delta t$ ($\circ$ is element by element):

$$a^b = (\tilde a^b - b_a)\circ(1 - s_a) \qquad \omega = (\tilde\omega - b_g)\circ(1 - s_g)$$

$$C_{1/2} = C_k\thinspace \mathrm{Exp}(\tfrac12\omega\Delta t) \qquad \dot v = C_{1/2}\thinspace a^b - [0\ \ 0\ \ g]^T, \quad g = 9.80$$

$$p_{k+1} = p_k + v_k\Delta t + \tfrac12 \dot v\thinspace \Delta t^2 \qquad v_{k+1} = v_k + \dot v\thinspace \Delta t \qquad C_{k+1} = C_{1/2}\thinspace \mathrm{Exp}(\tfrac12\omega\Delta t)$$

$a^b$ is the accelerometer's reading put right, in the phone's axes. It is not the car's acceleration: an
accelerometer also feels gravity, and reads 9.8 m/s² upward when parked (specific force, often written
$f$). $\dot v$ is the car's acceleration, with gravity taken out.

Biases, scales and mount stay as they are. With $\alpha = |\phi|$ and $[\phi]_\times$ the cross-product matrix:

$$\mathrm{Exp}(\phi) = I + \frac{\sin\alpha}{\alpha}[\phi]_\times + \frac{1-\cos\alpha}{\alpha^2}[\phi]_\times^2$$

## 3. Covariance propagation

The errors move by the linearised equations, with $a^n = C_{1/2}\thinspace a^b$ (gravity still in it):

$$\delta\dot p = \delta v$$

$$\delta\dot v = -[a^n]_\times\thinspace \delta\theta - C\thinspace \delta b_a - C\thinspace \mathrm{diag}(a^b)\thinspace \delta s_a$$

$$\delta\dot\theta = -C\thinspace \delta b_g - C\thinspace \mathrm{diag}(\omega)\thinspace \delta s_g$$

The rest have zero derivative. As a matrix $\delta\dot x = A\thinspace \delta x$, and

$$F = I + A\thinspace \Delta t \qquad P^- = F P F^T + Q \qquad Q = \mathrm{diag}(q_i^2)\thinspace \Delta t$$

- $F$'s attitude column is why GPS velocity corrects tilt and heading, and its bias
  columns why it corrects the biases: propagation builds their covariance with $\delta v$.
- If readings are missing ($\Delta t \gt 0.08$ s), $(3\Delta t)^2$ is added to the velocity's variances
  and $(0.2\Delta t)^2$ to the attitude's.

## 4. Measurement update

Measurements are used one at a time, each a single number, so no matrix is inverted. For
a measurement $z$ with noise $\sigma$, the model's prediction $\hat z$ and a row $h$ (1 × 23):

| Step | Equation |
|---|---|
| Innovation: what was measured less what was foretold | $\nu = z - \hat z$ |
| Its expected variance | $S = h P^- h^T + \sigma^2$ |
| Kalman gain (23 × 1) | $K = P^- h^T / S$ |
| Error estimate | $\delta x = K\thinspace \nu$ |
| Covariance | $P^+ = P^- - K\thinspace h P^- = (I - K h)\thinspace P^-$ |

$\delta x$ then goes into the nominal state at once and is zero again:

$$p \leftarrow p + \delta p \quad v \leftarrow v + \delta v \quad C \leftarrow \mathrm{Exp}(\delta\theta)\thinspace C \quad b \leftarrow b + \delta b \quad s \leftarrow s + \delta s$$

$$\hat x_c \leftarrow \mathrm{unit}(\hat x_c + \delta\psi\thinspace \hat y_c - \delta\vartheta\thinspace \hat z_c) \quad \hat y_c \leftarrow \mathrm{unit}(\hat z_c\times\hat x_c) \quad \hat z_c \leftarrow \hat x_c\times\hat y_c$$

$C$ is made orthogonal again. The next measurement uses the corrected state and $P^+$.

**In words:** $K$ is the state's covariance with the prediction over the innovation's variance. For
one position axis, $K_p = P_{pp}/(P_{pp} + \sigma^2)$: near 1 the GPS is taken, near 0 the IMU. The same
innovation corrects every other state $i$ by $P_{ip}/S$, which is how a position miss ends up in the biases.

### The measurements

$\chi$ is the GPS's direction of travel, $V$ its speed. $h$ is zero where not listed.

| Measurement | Innovation $\nu$ | $h$ | $\sigma$, unknown phone |
|---|---|---|---|
| Position east, north | $z_i - p_i$ | 1 at $\delta p_i$ | 0.15 m |
| Height | $z_u - p_u$ | 1 at $\delta p_u$ | 4 m |
| Speed (V > 1 m/s) | $V - (v_e\sin\chi + v_n\cos\chi)$ | $[\sin\chi,\ \cos\chi]$ at $\delta v_e, \delta v_n$ | 0.2 m/s |
| Direction (V > 1 m/s) | $-(v_e\cos\chi - v_n\sin\chi)$ | $[\cos\chi,\ -\sin\chi]$ at $\delta v_e, \delta v_n$ | max(0.1, 0.006 V) m/s |
| Standing (V < 0.3 m/s), each axis | $-v_i$ | 1 at $\delta v_i$ | 0.1 m/s |
| No sideways motion | $-\hat y_c\cdot v^b$ | $n = C\hat y_c$ at $\delta v$; $n\times v$ at $\delta\theta$; $-\hat x_c\cdot v^b$ at $\delta\psi$ | 0.3 + 0.02 v + 0.15 v·(turn rate) m/s |
| No up or down motion | $-\hat z_c\cdot v^b$ | $n = C\hat z_c$ at $\delta v$; $n\times v$ at $\delta\theta$; $+\hat x_c\cdot v^b$ at $\delta\vartheta$ | 0.4 + 0.02 v m/s |
| Scale held near 0, each axis | $-s_i$ | 1 at $\delta s_i$ | start value × $\sqrt{300/\Delta t_{fix}}$ |
| Parked again: gyro bias | parked mean $- b_{g,i}$ | 1 at $\delta b_{g,i}$ | that mean's uncertainty |

$v^b = C^T v$. The two "no motion" rows run every 0.2 s of driving above 5 m/s, once the mount is known.
The position's $\sigma$ is below the GPS's true error on purpose: that error drifts slowly, and what
counts here is its change from fix to fix.

## 5. What happens at a fix

A fix arrives late, so the filter waits at the last fix and a copy runs ahead:

1. Propagate state and $P$ through the kept IMU readings, from the last fix to the time of this one
   (less the learned lag), with the "no motion" rows on the way.
2. Hold the scales. Then refuse the fix if it is more than 25 m or 10 m/s off (a height: 50 m).
3. Update: east, north, up, then speed and direction, or standing.
4. Run the state alone, without $P$, through the readings since the fix, up to now.

Between fixes only step 4 goes on, reading by reading. Every 50 ms its position goes to the lap timing.

**Lost:** after three refusals in a row, or 5 s without a fix, position and velocity are taken from
the fix. States 0–8 then get at least 3, 3, 5 m, 0.5 m/s (all three), 0.03, 0.03, 0.1 rad, and their
covariances with the others are cleared. If a sensor error becomes impossible (bias over 1.5 m/s² or 0.2 rad/s, scale over 15 %),
the sensor errors go back to what the last stop showed.

## 6. Starting: up, then north

Parked for 5 s: the mean accelerometer reading gives up, the mean gyro reading its bias. Then
the velocity changes per second of the IMU, $(i_e, i_n)$ in level axes with unknown
north, are compared with the GPS's, $(g_e, g_n)$, over the seconds driven, each less its mean:

$$\mathrm{yaw} = \mathrm{atan2}\left(\sum i_e g_n - i_n g_e,\ \sum i_e g_e + i_n g_n\right)$$

A steady difference between the two is tilt left from parking, and is taken out. The filter starts
once there was enough speeding up, braking and turning and the two agree. **On a bench it never
starts**: without motion there is no north, and the position is the GPS's.

## 7. Settings learned for each phone

The $\sigma$ and $q$ above are only where an unknown phone begins (`Tuning.kt`). Nine settings are learned:

| Setting | Changes |
|---|---|
| POS, ALT, SPEED, COURSE | $\sigma$ of the GPS's position, height, speed, direction |
| SHAKE, TURN | $q$ of states 0–5, and of 6–8 |
| GRADE | start and $q$ of the sensor errors, 9–20 |
| LAG | how much earlier than its stamp a fix was true |
| CLAIM | how far to believe the phone's own claim of a worse position than usual |

While driving above 5 m/s, copies of the filter with one setting moved up or down get the same fixes for
60 s. Each scores how well it foretold them, summed over the GPS measurements:

$$\mathrm{score} = -\sum\left[\tfrac12\ln S + 4.5\thinspace \ln\left(1 + \frac{\nu^2}{8S}\right)\right]$$

A copy that beats the present settings by 3 replaces them; otherwise the step is halved. All nine take
about five minutes. The noise is not set from the size of $\nu$ alone, because that does not say
whether the GPS or the IMU was wrong.

## 8. How fast it follows the GPS

Simulated 2026-12-30 with this code: driven, parked, then the GPS moved by 1 m, one fix a second.
With gain $K_p$, a part $1 - K_p$ of the offset is left after each fix, so $\tau = -1/\ln(1 - K_p)$ seconds.

| Settings | $K_p$ | $\tau$ | Within 5 % after | 0.5 m of random noise becomes |
|---|---|---|---|---|
| Unknown phone | 0.75 | 0.7 s | 3 fixes | 0.39 m |
| Learned, good GPS (POS −1, SHAKE +0.5) | 0.95 | 0.3 s | 2 fixes | 0.48 m |
| Learned, poor GPS (POS +2, SHAKE +1) | 0.50 | 1.5 s | 5 fixes | 0.28 m |

So it bridges the time between fixes but averages out little GPS noise, and slow drift not at all.
The learning rewards foretelling the next fix, which can teach it to follow drift. A state for the
GPS's drift might help over seconds, not from lap to lap. Not built; the drift must be measured first.
