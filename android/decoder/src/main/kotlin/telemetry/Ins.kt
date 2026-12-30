// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Inertial navigation with the phone's own sensors: position, velocity and
 * attitude in east-north-up come from the accelerometer and gyro alone, and each
 * GPS fix corrects them and what is wrong with the sensors (an error-state Kalman
 * filter).
 *
 * 23 errors are estimated: position, velocity, attitude, accelerometer and gyro
 * bias, accelerometer and gyro scale (three each), and how the phone sits in the
 * car (yaw and pitch), which is seen because a car does not move sideways or up.
 *
 * It starts from [PhoneCal]'s parked calibration: gyro bias and which way is up.
 * Which way is north then follows from the first few seconds of speeding up, braking
 * and turning, by comparing the velocity changes of the sensors and the GPS.
 *
 * A fix is applied at the time it was taken; the sensors since then are run again.
 * [out] gets a position every 50 ms, made for [LapEngine.fix]. Times are the
 * sensors' clock in ns. Not thread safe.
 */
class Ins(private val out: (Long, Fix) -> Unit) {
    private class Imu(val t: Double, val f: DoubleArray, val w: DoubleArray)
    private class GpsFix(val t: Double, val e: Double, val n: Double, val u: Double?, val v: Double, val course: Double?, val error: Double)

    private class State(val p: DoubleArray, val v: DoubleArray, val c: DoubleArray) {
        fun copy() = State(p.copyOf(), v.copyOf(), c.copyOf())
    }

    // The filter, true at [at]; and the same carried on to now.
    private var s = State(DoubleArray(3), DoubleArray(3), DoubleArray(9))
    private var at = 0.0
    private var now = s
    private var nowT = 0.0
    private val pp = Array(N) { DoubleArray(N) }
    private val bias = DoubleArray(12)           // accelerometer, gyro, then their scales
    private var fwd = DoubleArray(3); private var left = DoubleArray(3); private var up = DoubleArray(3)
    private var mounted = false

    private val kept = ArrayDeque<Imu>()
    private val accSum = DoubleArray(3)
    private var accs = 0
    private var rest: PhoneCal.Rest? = null

    // Finding north.
    /** Fading sums over the seconds so far: count, IMU east and north, GPS east and north, their squares, dot and cross. */
    private val sums = DoubleArray(9)
    private var lastFix: GpsFix? = null
    private var velAtFix: DoubleArray? = null

    private var lat0 = 0.0; private var lon0 = 0.0; private var alt0 = 0.0
    private var mLat = 1.0; private var mLon = 1.0
    private var sent = -1e18
    private var refused = 0
    /** Times it was lost and began again from a fix. */
    var reopened = 0; private set

    enum class Phase { WAITING, LEVEL, RUNNING }
    /** LEVEL: up is known, north is not. */
    var phase = Phase.WAITING; private set

    /** How far the last fix was from where the sensors had put the car, in m: along its path and across it. */
    var miss: Pair<Double, Double>? = null; private set

    /** Standard deviation of each error, in the order of the class comment. */
    val sigma get() = DoubleArray(N) { sqrt(max(0.0, pp[it][it])) }
    /** Accelerometer bias (m/s²), gyro bias (rad/s), their scale errors. */
    val sensorErrors get() = bias.copyOf()

    fun accel(ns: Long, x: Double, y: Double, z: Double) { accSum[0] += x; accSum[1] += y; accSum[2] += z; accs++ }

    /** Each gyro reading moves the position on, with the mean of the accelerometer's since the last one. */
    fun gyro(ns: Long, x: Double, y: Double, z: Double) {
        val t = ns / 1e9
        val before = kept.lastOrNull()
        if (before != null && (t < before.t || t - before.t > GAP_S)) reset()
        if (before != null && t == before.t) return
        if (accs == 0) return
        val i = Imu(t, DoubleArray(3) { accSum[it] / accs }, doubleArrayOf(x, y, z))
        accSum.fill(0.0); accs = 0
        kept.addLast(i)
        while (kept.size > 2 && kept[1].t < min(at, t) - KEEP_S || t - kept.first().t > 8) kept.removeFirst()
        if (phase == Phase.WAITING) return
        step(now, i, t - nowT, null)
        nowT = t
        if (phase != Phase.RUNNING) return
        if (t - at > ALONE_S) return                // until the next fix
        if (t >= sent + STEP_S || t < sent - 5) {
            sent = t
            out(Math.round(t * 1000), Fix(lat0 + now.p[1] / mLat, lon0 + now.p[0] / mLon, hypot(now.v[0], now.v[1]) / 0.44704))
        }
    }

    private fun reset() {
        phase = Phase.WAITING
        kept.clear()
        lastFix = null; velAtFix = null
    }

    /** [r] is [PhoneCal.rest]; anything new in it is used. */
    fun rest(r: PhoneCal.Rest?) {
        if (r == null || r === rest) return
        rest = r
        if (phase == Phase.RUNNING) {
            for (k in 0..2) measure(DoubleArray(N).also { it[GB + k] = 1.0; it[GS + k] = 0.0 }, r.gyro[k] - bias[3 + k], 0.0003)
            return
        }
        bias.fill(0.0)
        for (k in 0..2) bias[3 + k] = r.gyro[k]
        val size = len(r.accel)
        val u = DoubleArray(3) { r.accel[it] / size }
        // Its length is off gravity by the bias along up.
        for (k in 0..2) bias[k] = u[k] * (size - G)
        val seed = if (abs(u[0]) > 0.9) doubleArrayOf(0.0, 1.0, 0.0) else doubleArrayOf(1.0, 0.0, 0.0)
        val d = dot(seed, u)
        val e = unit(DoubleArray(3) { seed[it] - d * u[it] })
        val n = cross(u, e)
        s = State(DoubleArray(3), DoubleArray(3), DoubleArray(9) { when (it / 3) { 0 -> e[it % 3]; 1 -> n[it % 3]; else -> u[it % 3] } })
        now = s.copy()
        nowT = r.ns / 1e9
        phase = Phase.LEVEL
        mounted = false
        sums.fill(0.0)
        lastFix = null; velAtFix = null
        for (i in kept) if (i.t > nowT) { step(now, i, i.t - nowT, null); nowT = i.t }
    }

    /** [course] in degrees, null if the phone gives none; [ns] is when the fix was taken. */
    fun fix(ns: Long, lat: Double, lon: Double, altM: Double?, speedMps: Double?, course: Double?, accuracyM: Double?) {
        val err = accuracyM ?: 5.0
        if (speedMps == null || err > MAX_ERROR_M) return
        if (lastFix == null && phase != Phase.RUNNING) {
            lat0 = lat; lon0 = lon; alt0 = altM ?: 0.0
            metresPerDegree(lat).let { mLat = it.first; mLon = it.second }
        }
        val g = GpsFix(ns / 1e9, (lon - lon0) * mLon, (lat - lat0) * mLat, altM?.let { it - alt0 }, speedMps, course?.let { it * PI / 180 }, err)
        if (phase == Phase.LEVEL) findNorth(g)
        else if (phase == Phase.RUNNING) correct(g)
        lastFix = g
    }

    /** The state at a time not far back, by running the kept readings again from a state before it. */
    private fun velocityAt(t: Double): DoubleArray? {
        // Backwards from now: the steps are small and only the velocity is wanted.
        val v = now.v.copyOf()
        val c = now.c.copyOf()
        var end = nowT
        for (k in kept.indices.reversed()) {
            if (end <= t) break
            val i = kept[k]
            val from = max(t, if (k > 0) kept[k - 1].t else t)
            val dt = end - from
            turn(c, DoubleArray(3) { -(i.w[it] - bias[3 + it]) * dt / 2 })
            val a = rotate(c, DoubleArray(3) { i.f[it] - bias[it] })
            for (j in 0..2) v[j] -= (a[j] - if (j == 2) G else 0.0) * dt
            turn(c, DoubleArray(3) { -(i.w[it] - bias[3 + it]) * dt / 2 })
            end = from
        }
        return if (end <= t + 1e-6) v else null
    }

    private fun findNorth(g: GpsFix) {
        val v = velocityAt(g.t) ?: return
        val a = lastFix; val va = velAtFix
        velAtFix = v
        if (a == null || va == null || g.t - a.t > 2.5 || g.t <= a.t) return
        if ((a.course == null && a.v > 1) || (g.course == null && g.v > 1)) return
        fun ve(f: GpsFix) = f.v * sin(f.course ?: 0.0)
        fun vn(f: GpsFix) = f.v * cos(f.course ?: 0.0)
        val dt = g.t - a.t
        val ge = (ve(g) - ve(a)) / dt; val gn = (vn(g) - vn(a)) / dt
        val ie = (v[0] - va[0]) / dt; val inn = (v[1] - va[1]) / dt
        for ((k, x) in doubleArrayOf(1.0, ie, inn, ge, gn, ie * ie + inn * inn, ge * ge + gn * gn, ie * ge + inn * gn, ie * gn - inn * ge).withIndex())
            sums[k] = sums[k] * FADE + x
        // Up may be some degrees out, which pushes the IMU steadily one way: compare what is left without the means.
        val n = sums[0]
        val mie = sums[1] / n; val min = sums[2] / n; val mge = sums[3] / n; val mgn = sums[4] / n
        val imu = sums[5] - n * (mie * mie + min * min)
        val gps = sums[6] - n * (mge * mge + mgn * mgn)
        val dot = sums[7] - n * (mie * mge + min * mgn)
        val cross = sums[8] - n * (mie * mgn - min * mge)
        if (n < 8 || gps < NORTH_ENERGY || g.v < 5 || g.course == null || hypot(dot, cross) < 0.85 * (imu + gps) / 2) return

        val yaw = atan2(cross, dot)
        // The steady push that is not the car's, in the IMU's level axes: the tilt that explains it.
        val pe = mie - (cos(yaw) * mge + sin(yaw) * mgn); val pn = min - (cos(yaw) * mgn - sin(yaw) * mge)
        tilt(now.c, pn / G, -pe / G, 0.0)
        val c = now.c.copyOf()
        // Back to the time of the fix, then round to north.
        var end = nowT
        for (k in kept.indices.reversed()) {
            if (end <= g.t) break
            val from = max(g.t, if (k > 0) kept[k - 1].t else g.t)
            turn(c, DoubleArray(3) { -(kept[k].w[it] - bias[3 + it]) * (end - from) })
            end = from
        }
        val r = DoubleArray(9)
        for (j in 0..2) {
            r[j] = cos(yaw) * c[j] - sin(yaw) * c[3 + j]
            r[3 + j] = sin(yaw) * c[j] + cos(yaw) * c[3 + j]
            r[6 + j] = c[6 + j]
        }
        s = State(doubleArrayOf(g.e, g.n, g.u ?: 0.0), doubleArrayOf(ve(g), vn(g), 0.0), r)
        at = g.t
        for (i in 0 until N) { pp[i].fill(0.0); pp[i][i] = START[i] * START[i] }
        phase = Phase.RUNNING
        catchUp()
    }

    /** Runs the readings after the last fix again. */
    private fun catchUp() {
        now = s.copy()
        var t = at
        for (i in kept) if (i.t > at) { step(now, i, i.t - t, null); t = i.t }
        nowT = t
    }

    private fun correct(g: GpsFix) {
        if (g.t <= at) return
        if (g.t > nowT + 0.2) return
        if (g.t - at > ALONE_S) { reopen(g); return }
        // The filter itself, with its uncertainty, up to the fix.
        var t = at
        var since = 0.0
        for (i in kept) {
            if (i.t <= at) continue
            val dt = min(i.t, g.t) - t
            if (dt <= 0) break
            step(s, i, dt, pp)
            t += dt; since += dt
            if (since >= NHC_S) { since = 0.0; noSlip(i) }
        }
        at = g.t
        val h = g.course
        val oe = g.e - s.p[0]; val on = g.n - s.p[1]
        val sp = hypot(s.v[0], s.v[1])
        miss = if (sp > 3) (oe * s.v[0] + on * s.v[1]) / sp to (on * s.v[0] - oe * s.v[1]) / sp else null
        // In metres: a limit in standard deviations trusts the GPS less the further out the filter is.
        if (hypot(oe, on) > LOST_M) {
            if (++refused >= REFUSALS) reopen(g) else catchUp()
            return
        }
        refused = 0

        val pos = POS_M * max(1.0, g.error / GOOD_M).let { it * it }
        measure(axis(0), oe, pos); measure(axis(1), g.n - s.p[1], pos)
        if (g.u != null) measure(axis(2), g.u - s.p[2], ALT_M)
        if (h != null && g.v > 1) {
            // The speed and the direction are measured apart, and are not equally good.
            val a = DoubleArray(N).also { it[3] = sin(h); it[4] = cos(h) }
            measure(a, g.v - s.v[0] * sin(h) - s.v[1] * cos(h), SPEED_MPS)
            val b = DoubleArray(N).also { it[3] = cos(h); it[4] = -sin(h) }
            measure(b, -(s.v[0] * cos(h) - s.v[1] * sin(h)), max(0.1, COURSE_RAD * g.v))
            mount(g)
        } else if (g.v < 0.3) for (k in 3..5) measure(axis(k), -s.v[k - 3], 0.1)
        catchUp()
    }

    /** Lost: position and velocity from the fix. The attitude and the sensors' errors are kept, but less sure. */
    private fun reopen(g: GpsFix) {
        for (i in kept) if (i.t > at && i.t <= g.t) { step(s, i, i.t - at, null); at = i.t }
        s.p[0] = g.e; s.p[1] = g.n; if (g.u != null) s.p[2] = g.u
        if (g.course != null || g.v < 1) { s.v[0] = g.v * sin(g.course ?: 0.0); s.v[1] = g.v * cos(g.course ?: 0.0); s.v[2] = 0.0 }
        at = g.t
        refused = 0; reopened++
        for (i in 0..8) {
            val v = max(pp[i][i], REOPEN[i] * REOPEN[i])
            for (j in 0 until N) { pp[i][j] = 0.0; pp[j][i] = 0.0 }
            pp[i][i] = v
        }
        catchUp()
    }

    /** First idea of which way the car points in the phone's axes; [noSlip] improves it. */
    private fun mount(g: GpsFix) {
        if (mounted || g.v < 8) return
        val b = back(s.c, s.v)
        fwd = unit(b)
        val u = back(s.c, doubleArrayOf(0.0, 0.0, 1.0))
        left = unit(cross(u, fwd))
        up = cross(fwd, left)
        for (i in 0 until N) for (k in MT..MT + 1) { pp[i][k] = 0.0; pp[k][i] = 0.0 }
        pp[MT][MT] = 0.1 * 0.1; pp[MT + 1][MT + 1] = 0.05 * 0.05
        mounted = true
    }

    /** The car moves the way it points. Less so in a hard corner, where the tires slip. */
    private fun noSlip(i: Imu) {
        val sp = len(s.v)
        if (!mounted || sp < 5) return
        val w = DoubleArray(3) { i.w[it] - bias[3 + it] }
        val side = abs(dot(w, up)) * sp
        val vb = back(s.c, s.v)
        val ahead = dot(fwd, vb)
        for ((k, a) in listOf(left, up).withIndex()) {
            val n = rotate(s.c, a)
            val h = DoubleArray(N)
            // n . (v x) in the attitude's errors is n x v.
            val m = cross(n, s.v)
            for (j in 0..2) { h[3 + j] = n[j]; h[6 + j] = m[j] }
            h[MT + k] = if (k == 0) -ahead else ahead
            measure(h, -dot(a, vb), if (k == 0) 0.3 + 0.02 * sp + 0.15 * side else 0.4 + 0.02 * sp)
        }
    }

    private fun axis(k: Int) = DoubleArray(N).also { it[k] = 1.0 }

    /** One measurement: [h] times the errors should be [off], give or take [error]. */
    private fun measure(h: DoubleArray, off: Double, error: Double) {
        val ph = DoubleArray(N) { i -> var x = 0.0; for (j in 0 until N) if (h[j] != 0.0) x += pp[i][j] * h[j]; x }
        var hph = 0.0
        for (j in 0 until N) hph += h[j] * ph[j]
        val q = hph + error * error
        val x = DoubleArray(N) { ph[it] / q * off }
        for (i in 0 until N) for (j in 0 until N) pp[i][j] -= ph[i] * ph[j] / q
        for (k in 0..2) { s.p[k] += x[k]; s.v[k] += x[3 + k] }
        tilt(s.c, x[6], x[7], x[8])
        for (k in 0 until 12) bias[k] += x[9 + k]
        if (mounted && (x[MT] != 0.0 || x[MT + 1] != 0.0)) {
            val f = DoubleArray(3) { fwd[it] + x[MT] * left[it] - x[MT + 1] * up[it] }
            fwd = unit(f)
            left = unit(cross(up, fwd))
            up = cross(fwd, left)
        }
    }

    /** One reading later. With [c], its uncertainty too. */
    private fun step(st: State, i: Imu, dt: Double, c: Array<DoubleArray>?) {
        if (dt <= 0) return
        val f = DoubleArray(3) { (i.f[it] - bias[it]) * (1 - bias[6 + it]) }
        val w = DoubleArray(3) { (i.w[it] - bias[3 + it]) * (1 - bias[9 + it]) }
        val half = DoubleArray(3) { w[it] * dt / 2 }
        turn(st.c, half)
        val a = rotate(st.c, f)
        if (c != null) grow(c, st.c, a, f, w, dt)
        for (k in 0..2) {
            val g = a[k] - if (k == 2) G else 0.0
            st.p[k] += (st.v[k] + g * dt / 2) * dt
            st.v[k] += g * dt
        }
        turn(st.c, half)
    }

    private val f1 = Array(9) { DoubleArray(N) }

    /** F P F' + Q, with F = I + dt A, exactly: leaving out dt A P A' dt makes the filter too sure of itself. */
    private fun grow(c: Array<DoubleArray>, r: DoubleArray, a: DoubleArray, f: DoubleArray, w: DoubleArray, dt: Double) {
        for (rows in 0..1) {
            // The first pass works on the rows, the second on the columns.
            fun at(i: Int, j: Int) = if (rows == 0) c[i][j] else c[j][i]
            for (i in 0..8) for (j in 0 until N) {
                var x = 0.0
                val k = i % 3
                when (i / 3) {
                    0 -> x = at(i + 3, j)
                    1 -> {
                        // the attitude's error crossed with the acceleration
                        val k1 = (k + 1) % 3; val k2 = (k + 2) % 3
                        x = at(6 + k1, j) * a[k2] - at(6 + k2, j) * a[k1]
                        for (m in 0..2) x -= r[3 * k + m] * (at(AB + m, j) + f[m] * at(AS + m, j))
                    }
                    else -> for (m in 0..2) x -= r[3 * k + m] * (at(GB + m, j) + w[m] * at(GS + m, j))
                }
                f1[i][j] = x * dt
            }
            for (i in 0..8) for (j in 0 until N) if (rows == 0) c[i][j] += f1[i][j] else c[j][i] += f1[i][j]
        }
        for (i in 0 until N) c[i][i] += GROW[i] * GROW[i] * dt
    }

    // ---- 3 x 3 matrices by rows; c turns the phone's axes to east-north-up ----

    private fun rotate(c: DoubleArray, v: DoubleArray) = DoubleArray(3) { c[3 * it] * v[0] + c[3 * it + 1] * v[1] + c[3 * it + 2] * v[2] }
    private fun back(c: DoubleArray, v: DoubleArray) = DoubleArray(3) { c[it] * v[0] + c[3 + it] * v[1] + c[6 + it] * v[2] }

    /** Turned by a small angle about the phone's own axes. */
    private fun turn(c: DoubleArray, a: DoubleArray) {
        val r = spin(a[0], a[1], a[2])
        val b = c.copyOf()
        for (i in 0..2) for (j in 0..2) c[3 * i + j] = b[3 * i] * r[j] + b[3 * i + 1] * r[3 + j] + b[3 * i + 2] * r[6 + j]
    }

    /** Turned by a small angle about east, north and up. */
    private fun tilt(c: DoubleArray, x: Double, y: Double, z: Double) {
        val r = spin(x, y, z)
        val b = c.copyOf()
        for (i in 0..2) for (j in 0..2) c[3 * i + j] = r[3 * i] * b[j] + r[3 * i + 1] * b[3 + j] + r[3 * i + 2] * b[6 + j]
        // Rounding would slowly bend it out of square.
        val e = unit(doubleArrayOf(c[0], c[1], c[2]))
        val d = e[0] * c[3] + e[1] * c[4] + e[2] * c[5]
        val n = unit(doubleArrayOf(c[3] - d * e[0], c[4] - d * e[1], c[5] - d * e[2]))
        val u = cross(e, n)
        for (j in 0..2) { c[j] = e[j]; c[3 + j] = n[j]; c[6 + j] = u[j] }
    }

    private fun spin(x: Double, y: Double, z: Double): DoubleArray {
        val a = sqrt(x * x + y * y + z * z)
        val p = if (a < 1e-6) 1.0 else sin(a) / a
        val q = if (a < 1e-6) 0.5 else (1 - cos(a)) / (a * a)
        return doubleArrayOf(1 - q * (y * y + z * z), q * x * y - p * z, q * x * z + p * y,
            q * x * y + p * z, 1 - q * (x * x + z * z), q * y * z - p * x,
            q * x * z - p * y, q * y * z + p * x, 1 - q * (x * x + y * y))
    }

    private fun dot(a: DoubleArray, b: DoubleArray) = a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    private fun len(a: DoubleArray) = sqrt(dot(a, a))
    private fun unit(a: DoubleArray) = len(a).let { l -> DoubleArray(3) { a[it] / l } }
    private fun cross(a: DoubleArray, b: DoubleArray) =
        doubleArrayOf(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    companion object {
        private const val N = 23
        private const val AB = 9; private const val GB = 12; private const val AS = 15; private const val GS = 18; private const val MT = 21
        private const val G = 9.80
        /** Readings missing for up to this are bridged with the next one; the fixes put right what that gets wrong. */
        private const val GAP_S = 2.0
        private const val KEEP_S = 0.5
        private const val STEP_S = 0.05
        /** This long without a fix and it stops guessing. */
        private const val ALONE_S = 5.0
        private const val LOST_M = 25.0
        private const val REFUSALS = 3
        private val REOPEN = doubleArrayOf(3.0, 3.0, 5.0, 0.5, 0.5, 0.5, 0.03, 0.03, 0.1)
        private const val MAX_ERROR_M = 25.0
        /** What a phone claims under an open sky. Its next fix is off by much the same, so that is not the noise. */
        private const val GOOD_M = 6.0
        private const val NORTH_ENERGY = 20.0
        private const val FADE = 0.97
        private const val NHC_S = 0.2
        var POS_M = 0.15; var ALT_M = 4.0; var SPEED_MPS = 0.2; var COURSE_RAD = 0.006
        var START = doubleArrayOf(2.0, 2.0, 5.0, 0.3, 0.3, 0.5, 0.03, 0.03, 0.1, 0.1, 0.1, 0.1, 0.001, 0.001, 0.001,
            0.003, 0.003, 0.003, 0.005, 0.005, 0.005, 0.1, 0.05)
        /** Growth in the square root of a second. */
        var GROW = doubleArrayOf(0.2, 0.2, 0.2, 0.15, 0.15, 0.15, 3e-4, 3e-4, 3e-4, 2e-3, 2e-3, 2e-3, 1e-5, 1e-5, 1e-5,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1e-4, 1e-4)
    }
}
