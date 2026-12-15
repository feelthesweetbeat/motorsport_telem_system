# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Full-size IMU/GPS estimator for POST-PROCESSING on the PC.

`fusion.py` holds the skinny 6-state filter sized for the Due: a Cortex-M3 with
no FPU, where state dimension is a real budget. None of that applies here.
Post-processing a CSV has effectively unlimited compute, so this module runs the
largest model the data will support, and hands the firmware a frozen calibration
for the quantities that turn out to be constant.

    PC  : estimate everything, offline, with future data available.
    Due : track only what drifts, using constants measured here.

WHAT THIS DOES THAT THE SKINNY FILTER CANNOT

1. Full 3D attitude, propagated by the whole gyro vector and corrected by the
   gravity direction in the accelerometer. This matters beyond accuracy: in the
   2D model, pitch was a static offset with no dynamics and no independent
   measurement, so it was genuinely degenerate with longitudinal accel bias and
   both ran to their clamps. Here pitch has its own dynamics (omega_y) and its
   own observation (gravity), and the degeneracy dissolves. The same argument
   applies to roll versus accelerometer scale.

2. Body frame IS the IMU frame, so the attitude quaternion absorbs the mount
   rotation. There is no separate mount-orientation calibration to get wrong -
   which is worth something, because the 1-degree mount-yaw search in the 2D
   version shipped a 180-degree sign error that took a slope measurement of
   0.000 to expose.

3. Per-axis biases and scale factors, 3 each, rather than one scalar per
   channel. In 2D only two projected scalars entered the dynamics so the other
   axes were structurally unobservable; with 3D attitude every axis affects the
   gravity projection and therefore the solution.

4. An RTS backward smoother. A causal filter has to decide what a bias is using
   only the past; a smoother sees the whole session. This is what sharpens the
   slow constants, and it is only possible offline.

5. Iteration. Calibration feeds the filter and the filter re-estimates
   calibration, so it is run to convergence rather than once.

STATE (24)

    delta_p (3)   position error, ENU metres
    delta_v (3)   velocity error, ENU m/s
    delta_th (3)  attitude error, rad (small-angle, applied to the nominal q)
    b_g (3)       gyro bias, rad/s
    b_a (3)       accel bias, m/s^2
    s_g (3)       gyro scale error, dimensionless (0 = nominal)
    s_a (3)       accel scale error, dimensionless
    r_imu (3)     lever arm from CoM to IMU, body axes, metres

An error-state (indirect) formulation: the nominal trajectory propagates with
the full nonlinear equations and the filter carries only the error, which keeps
the small-angle attitude linearisation valid no matter how far the vehicle
rotates.

VALIDATION

Against a synthetic trajectory with known truth, not by tuning against real
data. A 24-state filter has far too many ways to look plausible while being
wrong - the 2D work produced a negated lever arm, a 180-degree mount yaw and a
covariance feedback loop, and every one of those was caught by an injected
known answer rather than by inspection.
"""

import math

import numpy as np

G0 = 9.80665
# Gravity as a VECTOR in ENU. Down is -Z here, unlike NED where it is +Z. Every
# frame bug in this project has come from mixing the two, so it is named once
# and never written inline.
G_ENU = np.array([0.0, 0.0, -G0])
MPH_TO_MS = 0.44704
DEG = math.pi / 180.0

# Physical bounds on the calibration states; see `_inject`.
SCALE_LIMIT = 0.5          # +-50% scale error
R_LIMIT = 3.0              # m from the CoM
BG_LIMIT = 0.5             # rad/s of gyro bias
BA_LIMIT = 2.0             # m/s^2 of accel bias

# Consecutive rejections after which the filter stops blaming the sensor and
# re-initialises from the measurement instead. An innovation gate must never be
# able to lock a diverged filter out of recovery.
GATE_LOCKOUT = 40

# Specific-force attitude update: how often, and how much to trust it.
SF_EVERY = 20              # samples at 40 Hz, i.e. every 0.5 s
SF_SIGMA = 2.5             # m/s^2, from the measured a_ref noise

# Absolute covariance floor to reopen to on recovery - NOT a multiple of the
# current P, which has no fixed point and runs away once it starts.
P_REOPEN = np.concatenate([np.full(3, 100.0), np.full(3, 25.0),
                           np.full(3, (30 * DEG) ** 2), np.full(3, (2 * DEG) ** 2),
                           np.full(3, 0.25), np.full(3, 0.04),
                           np.full(3, 0.04), np.full(3, 1.0)])

# Error-state layout.
I_P, I_V, I_TH, I_BG, I_BA, I_SG, I_SA, I_R = 0, 3, 6, 9, 12, 15, 18, 21
NX = 24

_BLOCKS = (("pos", I_P, "m"), ("vel", I_V, "m/s"), ("att", I_TH, "rad"),
           ("gyro_bias", I_BG, "rad/s"), ("accel_bias", I_BA, "m/s^2"),
           ("gyro_scale", I_SG, "-"), ("accel_scale", I_SA, "-"),
           ("lever_arm", I_R, "m"))


# ----------------------------------------------------------------- quaternions
def q_mult(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def q_norm(q):
    n = np.linalg.norm(q)
    return q / n if n > 0 else np.array([1.0, 0.0, 0.0, 0.0])


def q_to_R(q):
    """Body -> ENU rotation matrix. See estimator.md section 2-3."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def q_from_small(dth):
    """Small rotation vector -> quaternion."""
    h = 0.5 * np.asarray(dth, float)
    return q_norm(np.array([1.0, h[0], h[1], h[2]]))


def q_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return q_norm(np.array([cr * cp * cy + sr * sp * sy,
                            sr * cp * cy - cr * sp * sy,
                            cr * sp * cy + sr * cp * sy,
                            cr * cp * sy - sr * sp * cy]))


def q_to_euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    s = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(s)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def skew(v):
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


# ----------------------------------------------------------------- the filter
class EkfFull:
    """24-state error-state INS/GNSS filter with an optional RTS smoother."""

    def __init__(self, keep_history=False):
        # Nominal trajectory.
        self.p = np.zeros(3)                 # ENU position, m
        self.v = np.zeros(3)                 # ENU velocity, m/s
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.b_g = np.zeros(3)
        self.b_a = np.zeros(3)
        self.s_g = np.zeros(3)
        self.s_a = np.zeros(3)
        self.r = np.zeros(3)

        self.P = np.diag(np.concatenate([
            np.full(3, 25.0),                 # position
            np.full(3, 4.0),                  # velocity
            np.array([(5 * DEG) ** 2] * 2 + [(30 * DEG) ** 2]),   # roll,pitch,yaw
            np.full(3, (2.0 * DEG) ** 2),     # gyro bias
            np.full(3, 0.25),                 # accel bias
            np.full(3, 0.04),                 # gyro scale
            np.full(3, 0.04),                 # accel scale
            np.full(3, 1.0)]))                # lever arm

        # Continuous process noise. The constants get very small values - they
        # must be able to move with temperature, but not fast enough to absorb
        # ordinary measurement noise, which is what makes a "constant" estimate
        # meaningless. The lever arm is rigid, so its process noise is zero: it
        # is a parameter being solved for, not a signal being tracked.
        #
        # POSITION gets 0.04, the same as the 6-state filter, and it is the most
        # consequential number here. It was 1e-4, four hundred times smaller,
        # and that single value cost a factor of eleven in accuracy: 20 Hz fixes
        # drove sqrt(trace P_xy) to 0.111 m while the filter sat 2.89 m out, and
        # an overconfident filter rejects the fixes that would pull it back.
        # Nothing else bounds P from below, because the real error sources here
        # - sideslip, mount flex, fix latency - are not in F at all. Raising it
        # took the round2 log to 0.18 m median, 0.53 p95. See estimator.md 7.2.
        self.Q = np.diag(np.concatenate([
            np.full(3, 4e-2),                 # position: unmodelled error
            np.full(3, 4e-2),                 # velocity random walk (accel noise)
            np.full(3, (0.02 * DEG) ** 2),    # attitude (gyro noise)
            np.full(3, (0.002 * DEG) ** 2),   # gyro bias walk
            np.full(3, 1e-5),                 # accel bias walk
            np.full(3, 1e-10),                # gyro scale walk
            np.full(3, 1e-10),                # accel scale walk
            np.full(3, 0.0)]))                # lever arm: rigid

        self.initialised = False
        self.calibrated = False
        self.n_updates = 0
        self.n_gated = 0
        self.n_consec_gated = 0
        self.n_recovered = 0
        self._w_lp = np.zeros(3)
        self._alpha_lp = np.zeros(3)
        self.lever_lp = 0.09

        self.keep = keep_history
        self.hist = []          # for the smoother

    # -- helpers ---------------------------------------------------------
    def corrected_imu(self, gyro, accel, dt):
        """Apply bias, scale and lever arm. Returns (omega, accel) in body axes."""
        w = (np.asarray(gyro, float) - self.b_g) * (1.0 + self.s_g)
        a = (np.asarray(accel, float) - self.b_a) * (1.0 + self.s_a)

        # Lever arm needs alpha, so smooth omega and difference it. The w^2
        # terms need no derivative; alpha does, and raw differencing of the gyro
        # is noisier than the term it corrects.
        w_prev = self._w_lp.copy()
        self._w_lp += self.lever_lp * (w - self._w_lp)
        if dt > 0:
            self._alpha_lp += self.lever_lp * ((self._w_lp - w_prev) / dt
                                               - self._alpha_lp)
        wl, al = self._w_lp, self._alpha_lp
        # a_imu = a_com + alpha x r + w x (w x r); solve for a_com.
        a = a - (np.cross(al, self.r) + np.cross(wl, np.cross(wl, self.r)))
        return w, a

    # -- prediction ------------------------------------------------------
    def predict(self, dt, gyro, accel):
        if dt <= 0.0 or dt > 1.0:
            return
        w, a = self.corrected_imu(gyro, accel, dt)
        R = q_to_R(self.q)
        # ENU: the gravity VECTOR points down, so g = (0, 0, -g0). The
        # accelerometer reports specific force f = a_inertial - g, hence
        # a_inertial = R f_body + g. A stationary level car therefore reads
        # +1 g on body +Z - see estimator.md section 1.3.
        a_enu = R @ a + G_ENU
        self.p = self.p + self.v * dt + 0.5 * a_enu * dt * dt
        self.v = self.v + a_enu * dt
        self.q = q_norm(q_mult(self.q, q_from_small(w * dt)))

        # Error-state Jacobian. Only the non-identity blocks are written.
        F = np.eye(NX)
        F[I_P:I_P + 3, I_V:I_V + 3] = np.eye(3) * dt
        half = 0.5 * dt * dt
        F[I_V:I_V + 3, I_TH:I_TH + 3] = -R @ skew(a) * dt
        F[I_V:I_V + 3, I_BA:I_BA + 3] = -R * (1.0 + self.s_a) * dt
        # d(a_body)/d(s_a) is (accel - b_a), the value BEFORE the scale and
        # before the lever-arm removal - not a/(1+s_a), which differs by the
        # lever term and showed up as a 1.4% Jacobian error.
        F[I_V:I_V + 3, I_SA:I_SA + 3] = R @ np.diag(
            np.asarray(accel, float) - self.b_a) * dt
        # Position picks up the same acceleration dependencies as velocity, at
        # O(dt^2), because the step is p += v*dt + 0.5*a*dt^2.
        F[I_P:I_P + 3, I_TH:I_TH + 3] = F[I_V:I_V + 3, I_TH:I_TH + 3] * (half / dt)
        F[I_P:I_P + 3, I_BA:I_BA + 3] = F[I_V:I_V + 3, I_BA:I_BA + 3] * (half / dt)
        F[I_P:I_P + 3, I_SA:I_SA + 3] = F[I_V:I_V + 3, I_SA:I_SA + 3] * (half / dt)
        F[I_TH:I_TH + 3, I_TH:I_TH + 3] = np.eye(3) - skew(w) * dt
        F[I_TH:I_TH + 3, I_BG:I_BG + 3] = -np.eye(3) * (1.0 + self.s_g) * dt
        F[I_TH:I_TH + 3, I_SG:I_SG + 3] = np.diag(w / np.where(
            np.abs(1.0 + self.s_g) < 1e-9, 1e-9, 1.0 + self.s_g)) * dt
        # Lever arm, through the acceleration it removes. The correction is
        # a_com = a_raw - (alpha x r + w x (w x r)), so d(a_com)/dr is MINUS
        # that bracket - the sign a finite-difference check caught, where the
        # analytic value came out exactly negated and drove the filter apart.
        dadr = -(skew(self._alpha_lp) + skew(self._w_lp) @ skew(self._w_lp))
        F[I_V:I_V + 3, I_R:I_R + 3] = R @ dadr * dt
        self._dadr = dadr

        # Deliberately neglected: d(vel)/d(b_g) and d(vel)/d(s_g), which exist
        # because the lever-arm correction uses a SMOOTHED omega that depends on
        # the gyro bias and scale through an IIR. Finite differencing puts them
        # at 0.0055 and 0.0017 against velocity terms of order 1, and modelling
        # the smoother's dynamics exactly would cost more than it is worth.
        # Every other block in F and in all three H matrices is verified against
        # finite differences - see scratchpad/check_jac.py.
        self.P = F @ self.P @ F.T + self.Q * dt
        if self.keep:
            self.hist.append((dt, F.copy(), self.P.copy(),
                              self.p.copy(), self.v.copy(), self.q.copy()))

    # -- correction ------------------------------------------------------
    def _update(self, H, r, R_meas, gate=None):
        S = H @ self.P @ H.T + R_meas
        try:
            Si = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return False
        if gate is not None:
            nis = float(r @ Si @ r)
            if nis > gate:
                self.n_gated += 1
                self.n_consec_gated += 1
                if nis > 100.0 * gate:
                    return False
                R_meas = R_meas * (nis / gate)
                S = H @ self.P @ H.T + R_meas
                Si = np.linalg.inv(S)
            else:
                self.n_consec_gated = 0
        K = self.P @ H.T @ Si
        dx = K @ r
        A = np.eye(NX) - K @ H
        self.P = A @ self.P @ A.T + K @ R_meas @ K.T
        self._inject(dx)
        self.n_updates += 1
        return True

    def _inject(self, dx):
        """Fold the error estimate into the nominal state and reset the error.

        This is what an error-state filter does instead of adding a correction
        to a state vector: position and velocity add, attitude composes as a
        rotation, and the error is then zero by construction.
        """
        self.p += dx[I_P:I_P + 3]
        self.v += dx[I_V:I_V + 3]
        self.q = q_norm(q_mult(self.q, q_from_small(dx[I_TH:I_TH + 3])))
        self.b_g += dx[I_BG:I_BG + 3]
        self.b_a += dx[I_BA:I_BA + 3]
        self.s_g += dx[I_SG:I_SG + 3]
        self.s_a += dx[I_SA:I_SA + 3]
        self.r += dx[I_R:I_R + 3]
        # Physical backstops. A scale factor of -1 is the singular point where
        # (1 + s) = 0 and the correction divides by zero; releasing all fifteen
        # calibration states at once drove s_a to exactly -1.0 and took the
        # lever arm to 42 m with it. Staged estimation (see `stage`) is the real
        # fix - these bounds only keep a bad pass from going non-finite, and a
        # state resting on one still means something upstream is wrong.
        np.clip(self.s_g, -SCALE_LIMIT, SCALE_LIMIT, out=self.s_g)
        np.clip(self.s_a, -SCALE_LIMIT, SCALE_LIMIT, out=self.s_a)
        np.clip(self.r, -R_LIMIT, R_LIMIT, out=self.r)
        np.clip(self.b_g, -BG_LIMIT, BG_LIMIT, out=self.b_g)
        np.clip(self.b_a, -BA_LIMIT, BA_LIMIT, out=self.b_a)

    def update_position(self, p_enu, sigma=0.15, lag=0.0, reject_m=25.0):
        """Position fix, with a hard re-initialisation if the gate locks out.

        The gate is a REJECT RADIUS IN METRES, not a chi-square on the
        normalised innovation, and that is not a stylistic choice. A chi-square
        gate feeding a Huber down-weight is a positive feedback loop here: any
        lag makes the innovation large against a 0.15 m sigma, the response is
        to inflate R and apply less of the correction, which makes the lag
        larger. On TLM001_testbed_round2 it settled into exactly that, rejecting
        25% of updates and holding a median 2.89 m position error that grew to
        5.05 m above 20 mph - while sqrt(trace P) read 0.111 m, so the filter was
        confident and wrong. Switching to a 25 m radius took the same log to
        0.50 m median, 0.40 m above 20 mph.

        It is also the better outlier rejector, which is the gate's actual job.
        With 10% of fixes displaced 400 m, the chi-square gate rejected none of
        them (it inflates R and absorbs them at low weight instead); the radius
        rejected every displaced fix that reached it, and position stayed at
        0.68 m. A threshold in metres cannot be collapsed by P.

        A filter this far gone cannot be argued back by a gated correction: once
        the innovation is huge every fix fails the gate and it stays lost for the
        rest of the session. On the real testbed log that showed as 71% of
        updates rejected and a 26 km position error, while the SAME filter was
        exact on synthetic data - the difference being that the synthetic run
        started from the true attitude and so never entered the trap.

        Position is the one measurement where taking the fix as truth is safe,
        because it is absolute. Velocity and attitude re-converge from it.
        """
        if self.n_consec_gated > GATE_LOCKOUT:
            self.p = np.asarray(p_enu, float).copy()
            self.P[np.diag_indices(NX)] = np.maximum(np.diag(self.P), P_REOPEN)
            self.n_consec_gated = 0
            self.n_recovered += 1
            return True
        H = np.zeros((3, NX))
        H[:, I_P:I_P + 3] = np.eye(3)
        pred = self.p - self.v * lag       # fix describes `lag` seconds ago
        resid = np.asarray(p_enu, float) - pred
        if reject_m is not None and np.linalg.norm(resid[:2]) > reject_m:
            self.n_gated += 1
            self.n_consec_gated += 1
            return False
        self.n_consec_gated = 0
        return self._update(H, resid, np.eye(3) * sigma ** 2, None)

    def update_velocity(self, v_ned, sigma=0.10, reject_ms=10.0):
        """GPS velocity, rejected on a speed difference in m/s.

        Same reasoning as `update_position`: a threshold in physical units,
        because the normalised one chases its own tail.
        """
        H = np.zeros((3, NX))
        H[:, I_V:I_V + 3] = np.eye(3)
        resid = np.asarray(v_ned, float) - self.v
        if reject_ms is not None and np.linalg.norm(resid[:2]) > reject_ms:
            self.n_gated += 1
            return False
        return self._update(H, resid, np.eye(3) * sigma ** 2, None)

    def update_specific_force(self, accel, a_enu, sigma=0.5, gate=16.3):
        """Attitude from the accelerometer, against a KNOWN specific force.

        The accelerometer measures a_inertial - g, so the direction it reports
        pins the attitude - but only if the comparison accounts for the
        vehicle's own acceleration. Comparing against gravity alone, which is
        the obvious thing to write, fed this filter a median residual of
        2.8 m/s^2 (p95 4.3) during manoeuvres and read every bit of it as tilt:
        roughly 16 degrees of false attitude, continuously. Restricting it to
        samples where |a| is near 1 g does not save it, because lateral
        acceleration plus gravity has a magnitude near g too.

        `a_enu` is the vehicle acceleration in ENU, which post-processing can
        obtain properly: differentiate the GPS velocity and smooth it in both
        directions. That is the advantage of running offline, and it turns this
        from a rest-only levelling crutch into an attitude measurement that
        works for the whole session.
        """
        _h, H, resid = self.sf_model(accel, a_enu)
        return self._update(H, resid, np.eye(3) * sigma ** 2, gate)

    def sf_model(self, accel, a_enu):
        """(h, H, residual) for the specific-force update.

        The measurement is the RAW accelerometer reading, which is genuinely
        state-independent. Everything the state affects goes into the model:

            h(x) = [ R^T (a_enu - g) + alpha x r + w x (w x r) ] / (1 + s_a)
                   + b_a

        Writing it the other way round - correcting the reading for bias, scale
        and lever arm and calling THAT the measurement - is how this went wrong.
        It is not a clean z - h(x) form, because then both sides depend on the
        state, and the Jacobian that gets written is d(residual)/dx rather than
        the dh/dx the Kalman gain needs. The two differ by a sign, and a
        finite-difference check comparing against the same wrong definition
        confirms it happily. The filter tracked position to 0.02 m with position
        and velocity updates alone, and 30 degrees of attitude error appeared
        the moment this update was switched on, even with a perfect calibration
        and the true acceleration - that is what pointed here.
        """
        accel = np.asarray(accel, float)
        R = q_to_R(self.q)
        sf = R.T @ (np.asarray(a_enu, float) - G_ENU)
        lever = (np.cross(self._alpha_lp, self.r)
                 + np.cross(self._w_lp, np.cross(self._w_lp, self.r)))
        scale = 1.0 + self.s_a
        scale = np.where(np.abs(scale) < 1e-9, 1e-9, scale)
        h = (sf + lever) / scale + self.b_a

        H = np.zeros((3, NX))
        H[:, I_TH:I_TH + 3] = np.diag(1.0 / scale) @ skew(sf)
        H[:, I_BA:I_BA + 3] = np.eye(3)
        H[:, I_SA:I_SA + 3] = -np.diag((sf + lever) / (scale * scale))
        H[:, I_R:I_R + 3] = np.diag(1.0 / scale) @ (
            skew(self._alpha_lp) + skew(self._w_lp) @ skew(self._w_lp))
        return h, H, accel - h

    # -- bootstrap -------------------------------------------------------
    def init(self, p_enu, v_enu, accel, yaw):
        """Level from gravity, yaw from GPS course.

        At rest the accelerometer reads +1 g on body +Z, so the measured vector
        IS the up direction in body axes. Roll and pitch follow from it, with
        the signs of estimator.md section 1.1 - note pitch is positive nose-DOWN
        because +Y points left.
        """
        a = np.asarray(accel, float)
        n = np.linalg.norm(a)
        if n > 0:
            u = a / n                      # body-axis direction of "up"
            # For roll phi the body-axis up vector is (0, sin phi, cos phi), and
            # for pitch theta it is (-sin theta, 0, cos theta) - hence the plus
            # on roll and the minus on pitch. Both were inverted at first, which
            # a direct round-trip (build q from known angles, read back what the
            # accelerometer would report, re-estimate) showed as every non-zero
            # case coming back negated.
            roll = math.atan2(u[1], u[2])
            pitch = -math.asin(max(-1.0, min(1.0, u[0])))
        else:
            roll = pitch = 0.0
        self.p = np.asarray(p_enu, float).copy()
        self.v = np.asarray(v_enu, float).copy()
        self.q = q_from_euler(roll, pitch, yaw)
        self.initialised = True

    def init_known(self, p_enu, v_enu, R_body_to_enu, p_sigma=0.3,
                   v_sigma=0.05, att_sigma_deg=2.0):
        """Start from an attitude that was MEASURED rather than inferred here.

        `init()` has to guess: it reads gravity off one sample and takes yaw
        from the GPS course. When a boot calibration has already measured the
        mounting triad, the gravity direction over a long stationary window and
        which way the car drove away, all three are known better than this
        class can work out for itself - so it takes them, and says how well it
        knows them through P rather than leaving the defaults to imply a 30
        degree yaw uncertainty that no longer exists.
        """
        self.p = np.asarray(p_enu, float).copy()
        self.v = np.asarray(v_enu, float).copy()
        self.q = R_to_q(np.asarray(R_body_to_enu, float))
        for k in range(3):
            self.P[I_P + k, I_P + k] = p_sigma ** 2
            self.P[I_V + k, I_V + k] = v_sigma ** 2
            self.P[I_TH + k, I_TH + k] = (att_sigma_deg * DEG) ** 2
        self.initialised = True

    def update_zero_velocity(self, sigma=0.02):
        """The car is stationary, so its velocity is zero. Say so.

        This is not a refinement, it is the difference between working and not.
        `derive_channels` applies GPS updates only when the fix MOVES, which is
        never while parked - so from the moment the car stops, the filter runs
        open-loop on the accelerometer with nothing to correct it. On TLM019
        the last 440 s are parked, the Doppler reads 0.0 mph throughout, and
        the filter's speed had reached 101 mph by the end of them: 0.0117
        m/s^2 of residual bias, integrated with no observation to stop it.

        A stationary car is the one moment the velocity is known exactly and
        for free, which also makes the accelerometer bias observable - the
        whole of it, not just the part perpendicular to gravity that a parked
        car can show directly.
        """
        H = np.zeros((3, NX))
        H[:, I_V:I_V + 3] = np.eye(3)
        return self._update(H, -self.v, np.eye(3) * sigma ** 2, None)

    def seed_from_calibration(self, b_g=None, b_a=None, sigma=None, drift=None):
        """Seed the calibration states and tighten P to the bench uncertainty.

        This is the right way to use a turntable calibration, and it changes the
        answer to "should scale be estimated in flight?". Scale and bias on one
        axis ARE near-degenerate - but that only matters if the state is given
        room to wander. The default P here says sigma = 0.2 on scale, i.e. 20%,
        which is "you know nothing"; released from there, gyro scale ran to its
        0.5 limit and took attitude with it (104 deg). A turntable measures
        scale to 0.02%, so the prior becomes sigma = 2e-4 and the filter cannot
        run away even where the observability is poor.

        The split that matters:
          * **P** comes from the CALIBRATION uncertainty - how well the bench
            measured it.
          * **Q** comes from the PHYSICAL DRIFT RATE - how fast it actually
            moves in service, which for MEMS bias is mostly temperature and is
            far larger than the calibration uncertainty. Small P with sensible Q
            says "known now, free to drift slowly", which is the truth.

        `sigma` and `drift` are dicts over the keys "b_g", "b_a", "s_g", "s_a",
        "r". Scale states are seeded at ZERO, not at the measured scale: the
        measured M_g and T_a belong applied as a fixed pre-correction to the raw
        counts, so these states carry only the residual drift away from
        calibration.

        NOTE the lever arm is deliberately NOT seedable from a turntable
        calibration. There `r` runs from the spindle to the IMU (~0.1 m); in the
        car it runs from the centre of mass to the IMU (~1 m). Different
        quantities - seed it from a tape measure or the in-car fit instead.
        """
        if b_g is not None:
            self.b_g = np.asarray(b_g, float).copy()
        if b_a is not None:
            self.b_a = np.asarray(b_a, float).copy()
        self.s_g[:] = 0.0
        self.s_a[:] = 0.0

        sig = dict(b_g=2.0e-4, b_a=1.0e-3, s_g=2.0e-4, s_a=1.0e-4)
        if sigma:
            sig.update(sigma)
        # Drift per sqrt(second). Gyro bias moves with temperature at roughly
        # 0.01-0.05 deg/s per degC, so over a session it travels far further
        # than the bench uncertainty - hence Q >> P for the biases, and Q = 0
        # for the rigid lever arm.
        dft = dict(b_g=(0.002 * DEG) ** 2, b_a=1e-5, s_g=1e-12, s_a=1e-12,
                   r=0.0)
        if drift:
            dft.update(drift)

        for key, idx in (("b_g", I_BG), ("b_a", I_BA),
                         ("s_g", I_SG), ("s_a", I_SA)):
            self.P[idx:idx + 3, :] = 0.0
            self.P[:, idx:idx + 3] = 0.0
            self.P[np.diag_indices(NX)][idx:idx + 3] = 0.0
            for k in range(3):
                self.P[idx + k, idx + k] = sig[key] ** 2
                self.Q[idx + k, idx + k] = dft[key]
        if "r" in sig:
            for k in range(3):
                self.P[I_R + k, I_R + k] = sig["r"] ** 2
                self.Q[I_R + k, I_R + k] = dft["r"]
        self.calibrated = True

    # -- staged estimation -----------------------------------------------
    GROUPS = {"bg": I_BG, "ba": I_BA, "sg": I_SG, "sa": I_SA, "r": I_R}

    def stage(self, release):
        """Freeze every calibration group except those named in `release`.

        Calibration states are frozen by zeroing their covariance rows and
        columns, which makes their Kalman gain identically zero while leaving
        the value in place. That is what allows the staged schedule the data
        actually needs:

            1. attitude and biases, with scales and lever arm held at zero
            2. release the scale factors
            3. release the lever arm

        Running all of them from the first sample does not work. Before the
        attitude has levelled there is nothing to distinguish a scale error from
        a tilt error, so the filter spends its freedom explaining attitude with
        scale, and s_a walks to its singular point. Each stage starts from the
        previous stage's converged values.
        """
        for name, i in self.GROUPS.items():
            if name in release:
                continue
            self.P[i:i + 3, :] = 0.0
            self.P[:, i:i + 3] = 0.0

    def seed_from(self, other):
        """Carry converged calibration into the next pass or stage."""
        self.b_g = other.b_g.copy()
        self.b_a = other.b_a.copy()
        self.s_g = other.s_g.copy()
        self.s_a = other.s_a.copy()
        self.r = other.r.copy()

    # -- smoother --------------------------------------------------------
    def smooth(self):
        """Rauch-Tung-Striebel backward pass over the stored history.

        Returns the smoothed position and velocity arrays. Offline only, and the
        point of running on a PC: the forward filter must decide what a bias is
        from the past alone, while this sees the whole session.
        """
        if not self.keep or not self.hist:
            return None
        n = len(self.hist)
        ps = np.zeros((n, 3))
        vs = np.zeros((n, 3))
        for i, (_, _, _, p, v, _) in enumerate(self.hist):
            ps[i] = p
            vs[i] = v
        # Backward recursion on the position/velocity block only: the full
        # 24x24 RTS over every stored P is possible but 100x the memory for
        # information the trajectory already carries.
        for i in range(n - 2, -1, -1):
            dt, F, P, p, v, _ = self.hist[i]
            Pp = F @ P @ F.T + self.Q * dt
            idx = slice(I_P, I_V + 3)
            try:
                C = (P[idx, idx] @ F[idx, idx].T
                     @ np.linalg.inv(Pp[idx, idx]))
            except np.linalg.LinAlgError:
                continue
            cur = np.concatenate([ps[i], vs[i]])
            nxt = np.concatenate([ps[i + 1], vs[i + 1]])
            pred = F[idx, idx] @ cur
            upd = cur + C @ (nxt - pred)
            ps[i], vs[i] = upd[:3], upd[3:]
        return ps, vs

    # -- reporting -------------------------------------------------------
    def report(self):
        out = []
        sd = np.sqrt(np.clip(np.diag(self.P), 0, None))
        for name, i, unit in _BLOCKS:
            if name in ("pos", "vel", "att"):
                continue
            val = {"gyro_bias": self.b_g, "accel_bias": self.b_a,
                   "gyro_scale": self.s_g, "accel_scale": self.s_a,
                   "lever_arm": self.r}[name]
            out.append("  %-11s [%+8.4f %+8.4f %+8.4f] +-[%.4f %.4f %.4f] %s"
                       % (name, *val, *sd[i:i + 3], unit))
        r, p, y = q_to_euler(self.q)
        out.append("  attitude    roll %+7.2f  pitch %+7.2f  yaw %+7.2f deg"
                   % (r / DEG, p / DEG, y / DEG))
        return "\n".join(out)


# ------------------------------------------------------------------ geometry
def ll_to_enu(lat, lon, lat0, lon0):
    """Geodetic -> local tangent-plane East/North metres (Up left to the caller).

    Same metres-per-degree expansion the firmware's `lineGeometry()` uses, so
    the PC and the car agree on geometry. Returns (east, north).

    Tangent-plane error grows as d^2/(2 R_earth): ~0.2 m at 1.6 km from the
    origin, ~2.0 m at 5 km. Pick the origin near the driving - see
    estimator.md section 2.1.
    """
    phi = math.radians(lat0)
    m_lat = 111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi)
    m_lon = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi)
    return ((np.asarray(lon) - lon0) * m_lon,
            (np.asarray(lat) - lat0) * m_lat)


def choose_origin(lat, lon, valid, track_lat=None, track_lon=None):
    """Session origin, by the rule in estimator.md section 2.1.

    Track centroid when a map is available, otherwise the MEDIAN of the valid
    fixes - not the first one. "First valid fix" is what this did originally and
    it picked a spliced-NMEA sample reading 24N 121E, which put the local frame
    24000 km from the car and took the whole filter with it. A median is robust
    to the ~4% of corrupt samples these logs carry and sits in the middle of the
    driving, which is also where the tangent-plane error is smallest.

    Fixed for the whole session either way: a moving origin would make position
    non-differentiable at each re-centring and break any distance accumulated
    across one, for no benefit at these distances.
    """
    if track_lat is not None and len(np.atleast_1d(track_lat)):
        return float(np.mean(track_lat)), float(np.mean(track_lon))
    k = np.where(valid)[0]
    if not len(k):
        return 0.0, 0.0
    return float(np.median(lat[k])), float(np.median(lon[k]))


def plausible_fix(lat, lon, valid, max_deg=0.5):
    """Drop fixes implausibly far from the bulk of the session.

    Range and finiteness checks do not catch a spliced NMEA sentence that
    happens to parse as a valid coordinate somewhere in Taiwan. 0.5 degrees is
    about 55 km - far larger than any circuit, small enough to reject nonsense.
    """
    k = np.where(valid)[0]
    if not len(k):
        return valid
    la0, lo0 = np.median(lat[k]), np.median(lon[k])
    return valid & (np.abs(lat - la0) < max_deg) & (np.abs(lon - lo0) < max_deg)


def R_to_q(R):
    """Rotation matrix -> quaternion (w, x, y, z), via the largest-trace branch."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2.0
        return q_norm(np.array([0.25 * S,
                                (R[2, 1] - R[1, 2]) / S,
                                (R[0, 2] - R[2, 0]) / S,
                                (R[1, 0] - R[0, 1]) / S]))
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    if i == 0:
        S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        return q_norm(np.array([(R[2, 1] - R[1, 2]) / S, 0.25 * S,
                                (R[0, 1] + R[1, 0]) / S, (R[0, 2] + R[2, 0]) / S]))
    if i == 1:
        S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        return q_norm(np.array([(R[0, 2] - R[2, 0]) / S, (R[0, 1] + R[1, 0]) / S,
                                0.25 * S, (R[1, 2] + R[2, 1]) / S]))
    S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
    return q_norm(np.array([(R[1, 0] - R[0, 1]) / S, (R[0, 2] + R[2, 0]) / S,
                            (R[1, 2] + R[2, 1]) / S, 0.25 * S]))



# ------------------------------------------------- derived "fused_*" channels
# Order matters only for display; the names are the contract with the GUI and
# with estimator.md section 5.
FUSED_CHANNELS = [
    ("fused_accelLong", "m/s^2"),   # body +X, forward positive
    ("fused_accelLat", "m/s^2"),    # body +Y, LEFT positive
    ("fused_accelVert", "m/s^2"),   # body +Z, up positive, gravity removed
    ("fused_rollRate", "deg/s"),    # about +X, left-side-rising positive
    ("fused_pitchRate", "deg/s"),   # about +Y, NOSE-DOWN positive
    ("fused_yawRate", "deg/s"),     # about +Z, TURNING-LEFT positive
    ("fused_roll", "deg"),
    ("fused_pitch", "deg"),
    ("fused_yaw", "deg"),           # counter-clockwise from East
    ("fused_qw", ""),
    ("fused_qx", ""),
    ("fused_qy", ""),
    ("fused_qz", ""),
    ("fused_posE", "m"),
    ("fused_posN", "m"),
    ("fused_posU", "m"),
    ("fused_velE", "m/s"),
    ("fused_velN", "m/s"),
    ("fused_velU", "m/s"),
    ("fused_speed", "m/s"),
    ("fused_heading", "deg"),       # clockwise from North, to compare with GPS
]
FUSED_NAMES = [n for n, _u in FUSED_CHANNELS]


# Gyro scale, counts per deg/s. The DATASHEET value for the raw-register path
# (+-500 dps), not a figure wrung out of driving data: since 2026-10-02 the
# firmware reads the sensor registers and those do follow the configured range.
# Hardware confirms the companion accel scale to 0.05%, and a turntable now
# measures the full 3x3 - see turntable.py.
#
# A log recorded BEFORE 2026-10-02 came off a path whose effective scale was
# 3.45, cross-validated two ways that agreed to 2.3% (whole-lap turning
# integrals 3.40 sd 0.10; lateral acceleration equals speed times yaw rate
# 3.32). Set GYRO_SCALE_REF to 3.45 by hand for one of those.
GYRO_SCALE_REF = 65.5
GYRO_SCALE_TOL = 0.25          # fractional disagreement worth complaining about


def derive_channels(t, accel, gyro, lat, lon, speed_mph, heading_deg, valid,
                    cal=None, origin=None, track_lat=None, track_lon=None,
                    refit_gyro_scale=False, lever_arm=None,
                    schedule=(("bg", "ba"),), boot=None, zupt=None,
                    gyro_bias_track=False, gps_lag=0.0):
    """Run the estimator over a log and return a dict of `fused_*` arrays.

    `accel` and `gyro` are raw counts in IMU axes, exactly as logged - the raw
    channels are never modified, so sensor truth stays in the log and the fused
    channels sit alongside for comparison.

    The default schedule estimates the two biases and NOTHING else.

    The lever arm used to be in it. It is not any more, because driving does not
    measure it: on TLM001_testbed_round2 the released state converged to |r| =
    4.54 m, and the independent batch fit on the same log agreed at 3.78 m. Both
    are impossible for a car, and they agree because they are fitting the same
    thing - model error, not geometry. A real 20-40 cm arm puts about 0.05 m/s^2
    into the specific force against a 0.88 m/s^2 residual floor, so the signal
    sits a factor of 20 under the noise. Pass a bench-measured `lever_arm`
    (metres, vehicle axes, centre of mass to IMU) to apply it as a fixed
    constant; leave it None and the arm is zero, which costs far less than a
    wrong one. Release "r" only on a log with real roll and pitch dynamics, and
    then check the empirical sigma from `fusion.calibrate_lever_arm`.

    Gyro scale is likewise NOT released: it destabilises the filter (104 degrees
    of attitude error against 0.78 with biases alone) and the batch lap-integral
    estimator in `fusion.calibrate_gyro_scale` measures it better anyway.
    Vertical accel scale is never identifiable on flat ground - see
    estimator.md section 7.

    `gps_lag` is how old a fix is when it arrives, in seconds - measured per
    log as `imuSampleUtc - gpsFixTime` (0.231 s on TLM019, sd 0.021). It
    defaults to ZERO, which is not an endorsement: it means the fused position
    is anchored to where the car WAS, and at 30 m/s that is 6.9 m behind where
    it is. The default stays at zero because every saved reference lap and
    recorded lap time was produced without it, and silently sliding every fused
    position forward by 7 m would invalidate them. Pass the measured value when
    the comparison needs both filters on one convention - `fusion.Ekf6` has
    always applied `cal.gps_lag`, so scoring them together without this was
    comparing two different definitions of "position".

    Returns (channels, ekf, cal, warnings). `warnings` is a list of strings
    about calibration that looked wrong but was not fatal - surface it, do not
    swallow it.
    """
    import fusion as fz                      # scale/mount calibration lives there

    t = np.asarray(t, float)
    n = len(t)
    accel = np.asarray(accel, float)
    gyro = np.asarray(gyro, float)

    # Reject coordinates far from the bulk of the session before anything uses
    # them, including the origin choice.
    valid = plausible_fix(np.asarray(lat, float), np.asarray(lon, float), valid)

    warnings = []

    # A measured startup calibration, if one was asked for. "auto" computes it
    # here; a BootCal can also be passed in so the caller can inspect it, or
    # reuse one across a staged schedule.
    if boot == "auto":
        import boot_cal as bcal
        boot = bcal.calibrate(t, accel, gyro, speed_mph, lat, lon, valid,
                              origin=origin)
    if zupt is None:
        zupt = boot is not None
    if boot is not None:
        for note in boot.notes:
            warnings.append("boot: %s" % note)

    if cal is None:
        cal = fz.calibrate(t, accel, gyro, speed_mph, heading_deg, valid)
        fitted = abs(1.0 / cal.gyro_k)
        off = abs(fitted - GYRO_SCALE_REF) / GYRO_SCALE_REF
        # The lap-integral gyro-scale fit is strongly mask-sensitive: the same
        # log has produced 1.70, 3.53 and 5.35 counts/(deg/s) depending on which
        # samples were included, because excluding slow samples throws away the
        # corners where all the turning is. So it is NOT trusted blindly per
        # log. Unless a refit is explicitly asked for, the cross-validated
        # constant wins, and any disagreement is reported rather than buried.
        if off > GYRO_SCALE_TOL:
            warnings.append(
                "gyro scale fit %.2f disagrees with the validated %.2f "
                "counts/(deg/s) by %.0f%%" % (fitted, GYRO_SCALE_REF, 100 * off))
        if not refit_gyro_scale:
            cal.gyro_k = math.copysign(1.0 / GYRO_SCALE_REF, cal.gyro_k)

    if boot is not None:
        # The boot calibration measured these from THIS session, over a
        # stationary window and the driving that followed. fz.calibrate's
        # mount yaw is a least-squares fit that has come out 147 degrees wrong
        # on a short log, and its "up" is a median over a window chosen by
        # elapsed time rather than by the car actually being still.
        cal.up, cal.fwd, cal.lat = boot.up, boot.fwd, boot.left
        cal.gyro_bias = boot.gyro_bias

    # Counts -> engineering units, still in IMU axes.
    acc_si = accel / fz.ACCEL_LSB_PER_G * G0
    if boot is not None and gyro_bias_track:
        # Per-stop bias rather than the boot value held for the session. MEMS
        # bias is mostly temperature: on TLM019 the yaw-axis bias walks from
        # +1.365 deg/s at boot to +1.133 deg/s 47 minutes later. The filter has
        # a b_g state for exactly this, so the track is an option rather than
        # the default - it is not something the firmware could do in real time
        # without the stops having happened yet.
        gyr_si = (gyro - boot.gyro_bias_track) * abs(cal.gyro_k) * DEG
    else:
        gyr_si = (gyro - cal.gyro_bias) * abs(cal.gyro_k) * DEG

    if origin is None:
        origin = choose_origin(lat, lon, valid, track_lat, track_lon)
    lat0, lon0 = origin
    east, north = ll_to_enu(lat, lon, lat0, lon0)

    v = fz._interp_invalid(np.asarray(speed_mph, float) * MPH_TO_MS, valid, t)
    hdg = fz._interp_invalid(np.asarray(heading_deg, float), valid, t)
    # GPS velocity in ENU. Course is clockwise from North, so East = sin, North
    # = cos - not the other way round.
    vel_e = v * np.sin(np.radians(hdg))
    vel_n = v * np.cos(np.radians(hdg))
    gps_v = np.c_[vel_e, vel_n, np.zeros(n)]
    gps_p = np.c_[fz._interp_invalid(east, valid, t),
                  fz._interp_invalid(north, valid, t), np.zeros(n)]

    # Vehicle acceleration in ENU, differentiated and smoothed BOTH ways. Only
    # possible offline, and what makes the specific-force attitude update work
    # away from rest.
    # 2 s smoother, not 0.5 s. Measured noise on this quantity is median 1.08
    # and p95 7.81 m/s^2 at 0.5 s, against real accelerations of ~2 m/s^2 - it
    # is mostly noise, because it comes from differentiating a heading-derived
    # velocity and heading carries a couple of degrees of scatter.
    kern = np.ones(81) / 81.0
    a_ref = np.c_[[np.convolve(np.gradient(gps_v[:, j], t), kern, "same")
                   for j in range(3)]].T

    newfix = np.r_[True, (np.diff(lat) != 0) | (np.diff(lon) != 0)]

    ekf = None
    for release in schedule:
        prev = ekf
        ekf = EkfFull()
        if prev is not None:
            ekf.seed_from(prev)
        if lever_arm is not None:
            # A bench-measured arm is a constant, not a state. Setting it after
            # seed_from and before stage means it survives a staged schedule and
            # is still frozen unless "r" is explicitly released.
            ekf.r = np.asarray(lever_arm, float).copy()
        ekf.stage(release)
        out = {k: np.full(n, np.nan) for k in FUSED_NAMES}
        last = None
        for i in range(n):
            if not ekf.initialised:
                if boot is not None:
                    # Start inside the stationary window: velocity is exactly
                    # zero there, which is a far better thing to start from
                    # than a guess taken at 8 mph.
                    if i >= boot.init_i and valid[i]:
                        import boot_cal as bcal
                        ekf.init_known(gps_p[i], np.zeros(3),
                                       bcal.init_quaternion(boot))
                        last = t[i]
                elif valid[i] and speed_mph[i] > 8.0:
                    ekf.init(gps_p[i], gps_v[i], acc_si[i], math.radians(
                        90.0 - hdg[i]))     # course (cw from N) -> yaw (ccw from E)
                    last = t[i]
                continue
            ekf.predict(t[i] - last, gyr_si[i - 1], acc_si[i - 1])
            last = t[i]
            # A stationary car is the only free, exact velocity measurement
            # there is, and `newfix` guarantees it would otherwise get no
            # update at all - the fix stops moving precisely when the car does.
            if zupt and boot is not None and boot.still[i]:
                ekf.update_zero_velocity()
            if valid[i] and newfix[i]:
                # Sigmas are the scatter MEASURED on these logs (0.13 m between
                # consecutive fixes at rest), not a padded guess. Padding them
                # was covering for the old gate; with a metric reject radius the
                # honest value is also the accurate one.
                ekf.update_position(gps_p[i], sigma=0.15, lag=gps_lag)
                ekf.update_velocity(gps_v[i], sigma=0.10)
            # Decimated and with an honest sigma. This noise is correlated over
            # ~0.5 s, so applying it at 40 Hz stacks ~20 near-duplicate updates
            # and over-weights it by that factor on top of the sigma being 4-15x
            # too tight. Both errors together wrecked the attitude.
            if valid[i] and i % SF_EVERY == 0:
                ekf.update_specific_force(acc_si[i - 1], a_ref[i],
                                          sigma=SF_SIGMA)
            _fill(out, i, ekf, acc_si[i], gyr_si[i], cal)
    cal.boot = boot
    return out, ekf, cal, warnings


def _fill(out, i, ekf, acc_si, gyr_si, cal):
    """Write one sample of the fused channels, in the CAR frame."""
    # Body frame inside the filter is the IMU frame; the car frame is the IMU
    # frame rotated by the mount. `cal` carries the mount triad, so project.
    # M has the CAR axes as columns expressed in IMU axes, so M = R_car->imu.
    M = np.c_[cal.fwd, cal.lat, cal.up]
    w_car = M.T @ gyr_si
    # Accelerations at the CoM, lever arm and bias/scale removed by the filter.
    a_imu = (acc_si - ekf.b_a) * (1.0 + ekf.s_a)
    a_imu = a_imu - (np.cross(ekf._alpha_lp, ekf.r)
                     + np.cross(ekf._w_lp, np.cross(ekf._w_lp, ekf.r)))
    R = q_to_R(ekf.q)
    # Remove gravity: specific force minus the gravity part leaves the real
    # acceleration of the CoM, expressed back in body axes.
    a_dyn_body = a_imu - R.T @ (-G_ENU)
    a_car = M.T @ a_dyn_body

    # Attitude of the CAR, not of the IMU. The filter's body frame IS the IMU
    # frame, so the mount rotation has to be composed back out:
    #   R_car->ENU = R_imu->ENU @ R_car->imu
    # Reporting ekf.q directly gives the mount's attitude, which showed up as a
    # median "roll" of -16.6 degrees - suspiciously close to the 20 degree mount
    # tilt, because that is exactly what it was measuring.
    q_car = R_to_q(R @ M)
    roll, pitch, yaw = q_to_euler(q_car)
    out["fused_accelLong"][i] = a_car[0]
    out["fused_accelLat"][i] = a_car[1]
    out["fused_accelVert"][i] = a_car[2]
    out["fused_rollRate"][i] = w_car[0] / DEG
    out["fused_pitchRate"][i] = w_car[1] / DEG
    out["fused_yawRate"][i] = w_car[2] / DEG
    out["fused_roll"][i] = roll / DEG
    out["fused_pitch"][i] = pitch / DEG
    out["fused_yaw"][i] = yaw / DEG
    out["fused_qw"][i], out["fused_qx"][i] = q_car[0], q_car[1]
    out["fused_qy"][i], out["fused_qz"][i] = q_car[2], q_car[3]
    out["fused_posE"][i], out["fused_posN"][i], out["fused_posU"][i] = ekf.p
    out["fused_velE"][i], out["fused_velN"][i], out["fused_velU"][i] = ekf.v
    out["fused_speed"][i] = math.hypot(ekf.v[0], ekf.v[1])
    # Course over ground, clockwise from North, so it lines up with the GPS
    # `heading` channel rather than with the yaw convention.
    out["fused_heading"][i] = math.degrees(
        math.atan2(ekf.v[0], ekf.v[1])) % 360.0
