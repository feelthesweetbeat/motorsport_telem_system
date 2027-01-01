// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sqrt

/**
 * The car's calibration (`fuseCollectStill` and `fuseTriadAccumulate` in the
 * sketch) for the phone's own sensors: which way is up, from [STILL_S] seconds
 * parked, then which way is forward, from [NEED_S] seconds of speeding up,
 * braking and turning. After that [take] gives the g forward and to the left.
 *
 * The model is the car's: in the phone's axes the accelerometer reads
 *     f = (dv/dt) forward + (v * yaw rate) left + g up
 * which is linear in the three directions, so sums over the drive solve it.
 *
 * What is different, because a phone's GPS may give one fix a second and not 20:
 * the car takes dv/dt at every IMU sample from a smoothed speed. Here each
 * stretch between two fixes is one sample, with the IMU averaged over exactly
 * that stretch. The model is linear, so it holds for averages just as well. The
 * weights are seconds, not sample counts.
 *
 * Also new: parked again for [STILL_S], up is checked. If the phone has been
 * tilted in its mount since, the calibration starts over ([restarts]).
 *
 * All times are the sensors' clock in ns. Not thread safe.
 */
class PhoneCal {
    private class Imu(val ns: Long, val v: DoubleArray)
    private class Fix(val ns: Long, val v: Double)

    // ---- parked: gyro bias and up ----
    private var stillFrom = -1L
    private val stillGyro = DoubleArray(3)
    private val stillAccel = DoubleArray(3)
    private var stillGyros = 0
    private var stillAccels = 0
    /** The gyro's and accelerometer's means of the first half. */
    private var firstHalf: Pair<DoubleArray, DoubleArray>? = null
    private var badFrom = -1L
    private var firstNs = -1L
    private var lastNs = 0L
    private var holdOver = false                 // the time to hold still has passed, done or not

    private val bias = DoubleArray(3)
    private var g = G0
    private var up: DoubleArray? = null
    private var fwd = DoubleArray(3)
    private var left = DoubleArray(3)

    // ---- driving: forward, and up again without the slope it was parked on ----
    private val accels = ArrayDeque<Imu>()
    private val gyros = ArrayDeque<Imu>()
    private var fix: Fix? = null                 // the last one, for "is it moving"
    private var waiting: Fix? = null             // until the IMU has caught up with it
    private var from: Fix? = null                // where the stretch being collected began
    private var e1 = DoubleArray(3)
    private var e2 = DoubleArray(3)
    private var re = 0.0
    private var im = 0.0
    private var zz = 0.0
    private val m = Array(3) { DoubleArray(3) }  // sum f c'
    private val n = Array(3) { DoubleArray(3) }  // sum c c'
    private var seconds = 0.0
    private var nextSolve = NEED_S
    private var refined = false

    private val sum = DoubleArray(3)             // since the last take()
    private var sums = 0

    /** What [STILL_S] seconds parked have shown: the gyro's bias (rad/s) and the accelerometer's mean (m/s²), in the phone's axes. */
    class Rest(val ns: Long, val gyro: DoubleArray, val accel: DoubleArray,
        /** How far out [gyro] may be, from how much its two halves differ. */
        val gyroError: Double = 0.0003)

    /** The latest; a new one every [STILL_S] while parked. */
    var rest: Rest? = null; private set

    /** Forward is known and the accelerometer is in use. */
    var ready = false; private set
    /** How often the phone was found tilted, and everything started over. */
    var restarts = 0; private set
    /** 0 to 1: how well the samples agree which way is forward. */
    var gain = 0.0; private set
    /** Forward, left and up in the phone's axes; null until solved. */
    val axes: List<DoubleArray>? get() = up.takeIf { ready }?.let { listOf(fwd, left, it) }

    /** Seconds held still so far, of the [STILL_S] it takes. */
    val stillS: Double get() = if (stillFrom < 0) 0.0 else (lastNs - stillFrom) / 1e9

    /** The car's `calHold`: eighths of the hold-still time left, 0 = done or given up. */
    val calHold: Int get() {
        if (up != null || holdOver) return 0
        if (stillFrom < 0) return 8
        val time = 1 - (lastNs - stillFrom) / 1e9 / STILL_S
        val count = 1 - stillGyros.toDouble() / STILL_SAMPLES
        return kotlin.math.ceil(max(time, count) * 8).toInt().coerceIn(1, 8)
    }

    /** The car's `accelWait`: percent of the driving still to do, 0 = in use. */
    val accelWait: Int get() = if (ready) 0 else (100 - (seconds / NEED_S * 100).toInt()).coerceIn(1, 100)

    /** rad/s. */
    fun gyro(ns: Long, x: Double, y: Double, z: Double) {
        // Also after a pause, as when the app was left: what it did meanwhile is not known.
        if (ns < lastNs - 1_000_000_000L || ns > lastNs + 1_000_000_000L) dropStretch()
        if (firstNs < 0) firstNs = ns
        lastNs = ns
        if (ns - firstNs > HOLD_MAX_S * 1e9) holdOver = true
        val w = doubleArrayOf(x, y, z)
        keep(gyros, Imu(ns, w))
        waiting?.let { if (ns >= it.ns) { waiting = null; use(it) } }
        still(ns, w)
    }

    /** m/s², gravity included. */
    fun accel(ns: Long, x: Double, y: Double, z: Double) {
        val f = doubleArrayOf(x, y, z)
        keep(accels, Imu(ns, f))
        if (stillFrom >= 0 && badFrom < 0) { addTo(stillAccel, f); stillAccels++ }
        addTo(sum, f); sums++
    }

    /** A GPS fix; [ns] is when it was true, not when it arrived. */
    fun fix(ns: Long, speedMps: Double?) {
        val now = Fix(ns, speedMps ?: return)
        fix = now
        if (now.v > MIN_SPEED) holdOver = true   // driving off; the next stop will do
        if (ns <= lastNs) use(now) else waiting = now
    }

    private fun use(now: Fix) {
        val ns = now.ns
        val start = from
        val dt = if (start == null) 0.0 else (ns - start.ns) / 1e9
        if (start == null || dt < 0 || dt > MAX_STRETCH_S) { from = now; return }
        if (dt < MIN_STRETCH_S) return           // a fast GPS: the speed's noise over so short a time is too much
        from = now
        stretch(start, now, dt)
    }

    /** Mean g forward and to the left since the last call; null until [ready] or without samples. */
    fun take(): Pair<Double, Double>? {
        val k = 1.0 / max(sums, 1) / G0
        val got = if (ready && sums > 0) dot(sum, fwd) * k to dot(sum, left) * k else null
        sum.fill(0.0); sums = 0
        return got
    }

    private fun keep(q: ArrayDeque<Imu>, s: Imu) {
        if (q.isNotEmpty() && s.ns < q.last().ns) q.clear()
        q.addLast(s)
        while (s.ns - q.first().ns > KEEP_S * 1e9) q.removeFirst()
    }

    private fun dropStretch() { from = null; waiting = null; clearStill() }

    // ---- parked ----

    private fun clearStill() {
        stillFrom = -1; badFrom = -1
        stillGyro.fill(0.0); stillAccel.fill(0.0)
        stillGyros = 0; stillAccels = 0
        firstHalf = null
    }

    /** As the car does: against the running mean, and one bad reading only pauses it. */
    private fun still(ns: Long, w: DoubleArray) {
        val f = fix
        if (f != null && ns - f.ns < FIX_OLD_S * 1e9 && f.v > PARKED_MPS) { clearStill(); return }
        val off = if (stillGyros == 0) 0.0 else (0..2).sumOf { abs(w[it] - stillGyro[it] / stillGyros) }
        if (off > STILL_GYRO) {
            if (badFrom < 0) badFrom = ns
            if (ns - badFrom > 1e9) clearStill()
            return
        }
        badFrom = -1
        if (stillFrom < 0) stillFrom = ns
        addTo(stillGyro, w); stillGyros++
        if (firstHalf == null && stillAccels > 0 && ns - stillFrom >= STILL_S * 5e8)
            firstHalf = DoubleArray(3) { stillGyro[it] / stillGyros } to DoubleArray(3) { stillAccel[it] / stillAccels }
        if (ns - stillFrom < STILL_S * 1e9 || stillGyros < STILL_SAMPLES || stillAccels < STILL_SAMPLES) return

        val w1 = DoubleArray(3) { stillGyro[it] / stillGyros }
        val a = DoubleArray(3) { stillAccel[it] / stillAccels }
        val half = firstHalf
        clearStill()
        // Creeping round a slow bend looks still to the test above, and its turning would be taken for bias.
        // The whole's mean is half as far from the first half's as the second half's is.
        if (half == null || (0..2).any { abs(w1[it] - half.first[it]) * 2 > HALVES_GYRO || abs(a[it] - half.second[it]) * 2 > HALVES_ACCEL }) return
        w1.copyInto(bias)
        val size = sqrt(dot(a, a))
        if (size < 0.5 * G0 || size > 1.5 * G0) return
        rest = Rest(ns, bias.copyOf(), a.copyOf(), max(0.0002, sqrt((0..2).sumOf { (w1[it] - half.first[it]).let { d -> d * d } } / 3)))
        for (i in 0..2) a[i] /= size
        val before = up
        if (before != null) {
            if (acos(dot(a, before).coerceIn(-1.0, 1.0)) < MOVED_RAD) return
            restarts++                           // no road is this steep: the phone was moved
        }
        g = size
        up = a
        ready = false; refined = false; gain = 0.0
        from = null
        basis(a); clearSums()
    }

    // ---- driving ----

    /** Two directions square to up to measure the angle in. */
    private fun basis(u: DoubleArray) {
        val seed = if (abs(u[0]) > 0.9) doubleArrayOf(0.0, 1.0, 0.0) else doubleArrayOf(1.0, 0.0, 0.0)
        e1 = flat(seed, u)!!
        e2 = cross(u, e1)
    }

    private fun clearSums() {
        re = 0.0; im = 0.0; zz = 0.0; seconds = 0.0; nextSolve = NEED_S
        for (i in 0..2) { m[i].fill(0.0); n[i].fill(0.0) }
    }

    private fun stretch(a: Fix, b: Fix, dt: Double) {
        val u = up ?: return
        if ((a.v + b.v) / 2 < MIN_SPEED) return
        val f = DoubleArray(3)
        var count = 0
        for (s in accels) if (s.ns > a.ns && s.ns <= b.ns) { addTo(f, s.v); count++ }
        val vw = DoubleArray(3)
        var turns = 0
        for (s in gyros) if (s.ns > a.ns && s.ns <= b.ns) {
            val v = a.v + (b.v - a.v) * (s.ns - a.ns) / (b.ns - a.ns)
            for (i in 0..2) vw[i] += v * (s.v[i] - bias[i])
            turns++
        }
        if (count < dt * MIN_RATE || turns < dt * MIN_RATE) return         // the sensors were held up
        for (i in 0..2) { f[i] /= count; vw[i] /= turns }

        val along = (b.v - a.v) / dt
        val across = dot(vw, u)
        if (abs(along) > MAX_DV) return
        val z2 = along * along + across * across
        if (z2 < MIN_SIGNAL * MIN_SIGNAL) return                           // steady and straight says nothing

        val c = doubleArrayOf(along, across, g)
        for (i in 0..2) for (j in 0..2) {
            m[i][j] += dt * f[i] * c[j]
            n[i][j] += dt * c[i] * c[j]
        }
        val w1 = dot(f, e1)                      // square to up, so gravity is out already
        val w2 = dot(f, e2)
        re += dt * (along * w1 + across * w2)
        im += dt * (along * w2 - across * w1)
        zz += dt * z2
        seconds += dt
        if (seconds < nextSolve) return
        nextSolve = seconds + AGAIN_S
        gain = hypot(re, im) / zz
        if (gain < MIN_GAIN || !solve()) return
        basis(up!!)
        if (!refined) {
            // The yaw rate so far was about the parked up, which on a slope is not the
            // car's. Collect again about the one just solved.
            refined = true
            clearSums()
        }
        ready = true
    }

    /** X = M / N, then squared up from up, the best known of the three. */
    private fun solve(): Boolean {
        val r0 = cross(n[1], n[2]); val r1 = cross(n[2], n[0]); val r2 = cross(n[0], n[1])
        val det = dot(n[0], r0)
        if (abs(det) < 1e-9) return false
        // N is symmetric, so the cross products are the columns of its inverse and its rows.
        val x = Array(3) { i -> doubleArrayOf(dot(m[i], r0) / det, dot(m[i], r1) / det, dot(m[i], r2) / det) }
        val u = DoubleArray(3) { x[it][2] }
        val size = sqrt(dot(u, u))
        if (size < 0.85 || size > 1.15) return false                       // it must be a unit vector; it was not solved
        for (i in 0..2) u[i] /= size
        val ahead = flat(DoubleArray(3) { x[it][0] }, u) ?: return false
        up = u
        fwd = ahead
        left = cross(u, ahead)
        return true
    }

    private fun addTo(s: DoubleArray, v: DoubleArray) { for (i in 0..2) s[i] += v[i] }
    private fun dot(a: DoubleArray, b: DoubleArray) = a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    private fun cross(a: DoubleArray, b: DoubleArray) =
        doubleArrayOf(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    /** The part of [a] square to [u], at length 1. */
    private fun flat(a: DoubleArray, u: DoubleArray): DoubleArray? {
        val d = dot(a, u)
        val r = DoubleArray(3) { a[it] - d * u[it] }
        val size = sqrt(dot(r, r))
        return if (size < 1e-3) null else r.also { for (i in 0..2) it[i] /= size }
    }

    companion object {
        const val G0 = 9.80665
        const val STILL_S = 5
        private const val STILL_SAMPLES = 120
        /** Summed over the axes. The car allows 29 deg/s, for its torn readings; a phone has none. */
        private const val STILL_GYRO = 6 * PI / 180
        private const val HOLD_MAX_S = 30
        /** The car's is 3 mph, but at that a slow bend passes for parked. */
        private const val PARKED_MPS = 0.5
        private const val HALVES_GYRO = 0.3 * PI / 180
        private const val HALVES_ACCEL = 0.15
        private const val FIX_OLD_S = 3
        private const val MOVED_RAD = 10 * PI / 180

        /** What the car's 3000 samples are at Chuckwalla. */
        const val NEED_S = 50.0
        private const val AGAIN_S = 7.0
        private const val MIN_SPEED = 4.5
        private const val MAX_DV = 8.0
        private const val MIN_SIGNAL = 0.5
        private const val MIN_GAIN = 0.30
        private const val MIN_STRETCH_S = 0.45
        private const val MAX_STRETCH_S = 2.5
        private const val MIN_RATE = 20.0
        private const val KEEP_S = 6
    }
}
