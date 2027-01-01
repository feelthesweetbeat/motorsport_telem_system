// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.ln
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * What [Ins] makes of one moment of the sensors' clock. Signs as in estimator.md: [course] and
 * [heading] clockwise from north; [roll] + = left side up, [pitch] + = nose down, [yawRate] and
 * [accLeft] + = to the left. Degrees, m and s; accelerations without gravity, and like the rates
 * the mean since the last one. The place, speed, course and climb are null after 5 s without
 * GPS; what needs the way the phone sits in the car is null until that is known. [lagS] is how
 * much later than this clock the GPS stamps its fixes.
 */
class Motion(val ns: Long, val lat: Double?, val lon: Double?, val altM: Double?, val speedMps: Double?, val course: Double?,
             val heading: Double?, val roll: Double?, val pitch: Double?, val accForward: Double?, val accLeft: Double?,
             val yawRate: Double?, val lagS: Double, val accUp: Double?, val rollRate: Double?, val pitchRate: Double?,
             val climbMps: Double?)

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
 * and turning, by comparing the velocities of the sensors and the GPS.
 *
 * Phones differ, so how much the GPS and the sensors are trusted is not fixed: while
 * driving, copies of the filter with one setting changed get the same fixes, and the
 * setting that foretells the next fix best is kept ([Tuning]).
 *
 * A reading is taken as the mean over the time since the one before, which is what
 * [SensorMeans] gives; a reading of the moment would put it half a step out.
 *
 * A fix is applied at the time it was taken; the sensors since then are run again.
 * [out] gets a position every 50 ms, made for [LapEngine.fix]. Times are the
 * sensors' clock in ns. Not thread safe.
 */
class Ins(val tuning: Tuning = Tuning(), private val out: (Long, Fix) -> Unit) {
    /** Told of all it knows at each gyro reading, for the log. */
    var onMotion: ((Motion) -> Unit)? = null

    private class Imu(val t: Double, val f: DoubleArray, val w: DoubleArray)
    private class GpsFix(val t: Double, val e: Double, val n: Double, val u: Double?, val v: Double, val course: Double?,
        /** How much worse than usual, from 1: position, speed, direction. */
        val worse: DoubleArray)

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

    private var kept = ArrayDeque<Imu>()         // a copy on trial reads the original's
    private val accSum = DoubleArray(3)
    private var accs = 0
    private var rest: PhoneCal.Rest? = null

    // Finding north.
    /** At each fix of the last [NORTH_S] seconds: time, velocity east and north by the IMU (its own "north"), and by the GPS. */
    private val seen = ArrayDeque<DoubleArray>()
    private var lastFix: GpsFix? = null
    /** LEVEL: how well north is known by now, one standard deviation in degrees; null before there is anything to go by. */
    var northError: Double? = null; private set

    private var lat0 = 0.0; private var lon0 = 0.0; private var alt0 = 0.0
    private var mLat = 1.0; private var mLon = 1.0
    private var sent = -1e18
    private var refused = 0
    private var trial = false                    // a copy: has no use for the present
    private var badHeights = 0
    private var outLag = tuning.lag

    private class Trial(val knob: Tuning.Knob, val ins: Ins)
    private var trials = emptyList<Trial>()
    private var trialFrom = 0.0
    private var trialFixes = 0
    /** Log likelihood of the fixes since [trialFrom], and whether to add to it. */
    private var score = 0.0
    private var scoring = false
    /** Times it was lost and began again from a fix. */
    var reopened = 0; private set
    /** Times its estimates of the sensors became impossible, and began again. */
    var startedAgain = 0; private set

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
        onMotion?.invoke(motion(ns, i, t - at <= ALONE_S))
        if (t - at > ALONE_S) return                // until the next fix
        if (t >= sent + STEP_S || t < sent - 5) {
            sent = t
            // On the GPS's clock, as the laps from the fixes are; never backwards.
            outLag += (tuning.lag - outLag).coerceIn(-LAG_STEP_S, LAG_STEP_S)
            out(Math.round((t + outLag) * 1000), Fix(lat0 + now.p[1] / mLat, lon0 + now.p[0] / mLon, hypot(now.v[0], now.v[1]) / 0.44704))
        }
    }

    private fun motion(ns: Long, i: Imu, placed: Boolean): Motion {
        fun deg(x: Double) = x * 180 / PI
        fun car(x: Double) = x.takeIf { mounted }
        fun place(x: Double) = x.takeIf { placed }
        val speed = hypot(now.v[0], now.v[1])
        val f = rotate(now.c, fwd); val l = rotate(now.c, left); val u = rotate(now.c, up)
        // Without gravity, which the attitude knows.
        val a = DoubleArray(3) { (i.f[it] - bias[it]) * (1 - bias[6 + it]) - G * now.c[6 + it] }
        val w = DoubleArray(3) { (i.w[it] - bias[3 + it]) * (1 - bias[9 + it]) }
        return Motion(ns, place(lat0 + now.p[1] / mLat), place(lon0 + now.p[0] / mLon), place(alt0 + now.p[2]), place(speed),
            if (placed && speed > 1) deg(atan2(now.v[0], now.v[1])).mod(360.0) else null, car(deg(atan2(f[0], f[1])).mod(360.0)),
            car(deg(atan2(l[2], u[2]))), car(-deg(atan2(f[2], hypot(f[0], f[1])))), car(dot(a, fwd)), car(dot(a, left)),
            car(deg(dot(w, up))), outLag, car(dot(a, up)), car(deg(dot(w, fwd))), car(deg(dot(w, left))), place(now.v[2]))
    }

    private fun reset() {
        phase = Phase.WAITING
        kept.clear()
        lastFix = null; seen.clear(); northError = null
        trials = emptyList()
    }

    /** [r] is [PhoneCal.rest]; anything new in it is used. */
    fun rest(r: PhoneCal.Rest?) {
        if (r == null || r === rest) return
        rest = r
        if (phase == Phase.RUNNING) {
            for (k in 0..2) measure(DoubleArray(N).also { it[GB + k] = 1.0; it[GS + k] = 0.0 }, r.gyro[k] - bias[3 + k], r.gyroError)
            trials = emptyList()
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
        lastFix = null; seen.clear(); northError = null
        for (i in kept) if (i.t > nowT) { step(now, i, i.t - nowT, null); nowT = i.t }
    }

    /** [course] in degrees, null if the phone gives none; [ns] is when the fix was taken, as the phone has it. The errors are the phone's own claims. */
    fun fix(ns: Long, lat: Double, lon: Double, altM: Double?, speedMps: Double?, course: Double?, accuracyM: Double?,
            speedErrorMps: Double? = null, courseErrorDeg: Double? = null) {
        if (speedMps == null || (accuracyM ?: 0.0) > MAX_ERROR_M) return
        if (lastFix == null && phase != Phase.RUNNING) {
            lat0 = lat; lon0 = lon; alt0 = altM ?: 0.0
            metresPerDegree(lat).let { mLat = it.first; mLon = it.second }
        }
        // At a crawl the claims for speed and direction are another matter.
        val worse = doubleArrayOf(tuning.worse(0, accuracyM), if (speedMps > SCORED_MPS) tuning.worse(1, speedErrorMps) else 1.0,
            if (speedMps > SCORED_MPS) tuning.worse(2, courseErrorDeg) else 1.0)
        val g = GpsFix(ns / 1e9, (lon - lon0) * mLon, (lat - lat0) * mLat, altM?.let { it - alt0 }, speedMps, course?.let { it * PI / 180 }, worse)
        if (phase == Phase.LEVEL) findNorth(g.late(tuning.lag))
        else if (phase == Phase.RUNNING) tune(g)
        lastFix = g.late(tuning.lag)
    }

    private fun GpsFix.late(s: Double) = GpsFix(t - s, e, n, u, v, course, worse)

    /** [correct], and the same for the copies on trial. At the end of a trial the best setting stays. */
    private fun tune(g: GpsFix) {
        val before = reopened
        val gap = lastFix == null || g.t - tuning.lag - lastFix!!.t > ALONE_S
        scoring = trials.isNotEmpty() && g.v > SCORED_MPS && g.t - trialFrom > SETTLE_S
        correct(g.late(tuning.lag))
        if (!plausible()) { startAgain(); return }
        if (reopened != before || gap) { trials = emptyList(); return }
        for (t in trials) t.ins.run { nowT = this@Ins.nowT; scoring = this@Ins.scoring; correct(g.late(tuning.lag)) }
        if (scoring) trialFixes++
        scoring = false
        if (trials.isEmpty()) {
            if (mounted && g.v > SCORED_MPS) begin(g.t)
            return
        }
        if (trialFixes < TRIAL_FIXES || g.t - trialFrom < TRIAL_S) return
        for ((knob, both) in trials.groupBy { it.knob }) {
            val best = both.maxBy { it.ins.score }
            val better = best.ins.score > score + BETTER
            tuning.settle(knob, best.ins.tuning.takeIf { better })
            if (better && knob == Tuning.Knob.GRADE) regrade(best.ins.gradeBy)
        }
        tuning.turn++
        trials = emptyList()
    }

    /** No sensor is this far out: the filter has gone wrong, not the phone. */
    private fun plausible() = (0..2).all { abs(bias[it]) < 1.5 && abs(bias[3 + it]) < 0.2 && abs(bias[6 + it]) < 0.15 && abs(bias[9 + it]) < 0.15 }

    /** The sensors' errors from the last stop again; position, speed and attitude are kept, but less sure. */
    private fun startAgain() {
        startedAgain++
        trials = emptyList()
        bias.fill(0.0)
        rest?.let { for (k in 0..2) bias[3 + k] = it.gyro[k] }
        for (i in 0 until MT) {
            val v = if (i < 9) max(pp[i][i], REOPEN[i] * REOPEN[i]) else START[i] * START[i]
            for (j in 0 until N) { pp[i][j] = 0.0; pp[j][i] = 0.0 }
            pp[i][i] = v
        }
        regrade(tuning.times(Tuning.Knob.GRADE))
        catchUp()
    }

    private var gradeBy = 1.0

    private fun begin(t: Double) {
        trials = PAIRS[tuning.turn % PAIRS.size].flatMap { k -> listOf(-1, 1).mapNotNull { way -> tuning.moved(k, way)?.let { Trial(k, copy(it)) } } }
        trialFrom = t; trialFixes = 0; score = 0.0
    }

    private fun copy(with: Tuning) = Ins(with) { _, _ -> }.also { c ->
        c.s = s.copy(); c.now = c.s; c.at = at; c.nowT = nowT; c.kept = kept; c.trial = true
        for (i in 0 until N) pp[i].copyInto(c.pp[i])
        bias.copyInto(c.bias)
        c.fwd = fwd.copyOf(); c.left = left.copyOf(); c.up = up.copyOf(); c.mounted = mounted
        c.phase = phase
        c.gradeBy = with.times(Tuning.Knob.GRADE) / tuning.times(Tuning.Knob.GRADE)
        c.regrade(c.gradeBy)
    }

    /** The sensors' errors may be [by] times as large as thought. */
    private fun regrade(by: Double) {
        if (by == 1.0) return
        for (i in GRADED) for (j in 0 until N) { pp[i][j] *= by; pp[j][i] *= by }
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
        if (g.course == null && g.v > 1) return
        val last = seen.lastOrNull()
        if (last != null && g.t - last[0] < NORTH_APART_S) return
        val v = velocityAt(g.t) ?: return
        seen.addLast(doubleArrayOf(g.t, v[0], v[1], g.v * sin(g.course ?: 0.0), g.v * cos(g.course ?: 0.0)))
        while (g.t - seen.first()[0] > NORTH_S) seen.removeFirst()
        val n = seen.size
        if (n < 8) return
        // Velocities and not their changes, which would multiply a poor GPS's noise. Up may be some degrees
        // out, which pushes the IMU steadily one way: a straight line in time is taken out of each.
        val mean = DoubleArray(5) { k -> seen.sumOf { it[k] } / n }
        val tt = seen.sumOf { (it[0] - mean[0]) * (it[0] - mean[0]) }
        val slope = DoubleArray(5) { k -> seen.sumOf { (it[0] - mean[0]) * (it[k] - mean[k]) } / tt }
        var imu = 0.0; var gps = 0.0; var dot = 0.0; var cross = 0.0
        for (x in seen) {
            val d = DoubleArray(5) { x[it] - mean[it] - slope[it] * (x[0] - mean[0]) }
            imu += d[1] * d[1] + d[2] * d[2]; gps += d[3] * d[3] + d[4] * d[4]
            dot += d[1] * d[3] + d[2] * d[4]; cross += d[1] * d[4] - d[2] * d[3]
        }
        if (imu < 1) return
        // What is left after turning the one onto the other is the noise, and that says how good the angle is.
        val fit = hypot(dot, cross)
        val noise = max(NORTH_MPS * NORTH_MPS, (imu + gps - 2 * fit) / (2 * n - 5))
        val error = sqrt(noise / imu)
        northError = error * 180 / PI
        if (error > NORTH_RAD || fit / imu !in 0.8..1.25 || g.v < 5 || g.course == null) return

        val yaw = atan2(cross, dot)
        // The steady push that is not the car's, in the IMU's level axes: the tilt that explains it.
        val pe = slope[1] - (cos(yaw) * slope[3] + sin(yaw) * slope[4]); val pn = slope[2] - (cos(yaw) * slope[4] - sin(yaw) * slope[3])
        tilt(now.c, pn / G, -pe / G, 0.0)
        val d1 = v[0] - mean[1] - slope[1] * (g.t - mean[0]); val d2 = v[1] - mean[2] - slope[2] * (g.t - mean[0])
        val ve = mean[3] + slope[3] * (g.t - mean[0]) + cos(yaw) * d1 - sin(yaw) * d2
        val vn = mean[4] + slope[4] * (g.t - mean[0]) + sin(yaw) * d1 + cos(yaw) * d2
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
        s = State(doubleArrayOf(g.e, g.n, g.u ?: 0.0), doubleArrayOf(ve, vn, 0.0), r)
        at = g.t
        for (i in 0 until N) { pp[i].fill(0.0); pp[i][i] = START[i] * START[i] }
        pp[8][8] = max(pp[8][8], 4 * error * error)
        for (k in GB..GB + 2) pp[k][k] += rest!!.gyroError * rest!!.gyroError
        regrade(tuning.times(Tuning.Knob.GRADE))
        phase = Phase.RUNNING
        catchUp()
    }

    /** Runs the readings after the last fix again. */
    private fun catchUp() {
        if (trial) return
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
        // A scale is hard to see and would wander off in time; it is the sensor's own, so its range holds it.
        val hold = sqrt(HOLD_S / max(0.05, g.t - at)) * tuning.times(Tuning.Knob.GRADE)
        for (k in AS..GS + 2) measure(axis(k), -bias[k - AB], START[k] * hold)
        at = g.t
        val h = g.course
        val oe = g.e - s.p[0]; val on = g.n - s.p[1]
        val sp = hypot(s.v[0], s.v[1])
        miss = if (sp > 3) (oe * s.v[0] + on * s.v[1]) / sp to (on * s.v[0] - oe * s.v[1]) / sp else null
        // In metres: a limit in standard deviations trusts the GPS less the further out the filter is.
        // So is a wild speed: one spoiled fix would otherwise bend everything.
        val wild = g.v > 1 && h != null && hypot(g.v * sin(h) - s.v[0], g.v * cos(h) - s.v[1]) > LOST_MPS
        if (wild || hypot(oe, on) > max(LOST_M, 4 * tuning.usualError)) {
            if (scoring) score -= LOST_SCORE
            if (++refused >= REFUSALS) reopen(g) else catchUp()
            return
        }
        refused = 0

        val pos = POS_M * tuning.times(Tuning.Knob.POS) * g.worse[0].pow(tuning.claim)
        gps(axis(0), oe, pos); gps(axis(1), g.n - s.p[1], pos)
        if (g.u != null) {
            // A height can be spoiled on its own. If it stays there, it is the filter's that was wrong.
            if (abs(g.u - s.p[2]) < LOST_ALT_M) { badHeights = 0; gps(axis(2), g.u - s.p[2], ALT_M * tuning.times(Tuning.Knob.ALT) * g.worse[0].pow(tuning.claim)) }
            else if (++badHeights >= REFUSALS) {
                badHeights = 0
                s.p[2] = g.u
                val v = pp[2][2]
                for (j in 0 until N) { pp[2][j] = 0.0; pp[j][2] = 0.0 }
                pp[2][2] = max(v, REOPEN[2] * REOPEN[2])
            }
        }
        if (h != null && g.v > 1) {
            // The speed and the direction are measured apart, and are not equally good.
            val a = DoubleArray(N).also { it[3] = sin(h); it[4] = cos(h) }
            gps(a, g.v - s.v[0] * sin(h) - s.v[1] * cos(h), SPEED_MPS * tuning.times(Tuning.Knob.SPEED) * g.worse[1])
            val b = DoubleArray(N).also { it[3] = cos(h); it[4] = -sin(h) }
            gps(b, -(s.v[0] * cos(h) - s.v[1] * sin(h)), max(0.1, COURSE_RAD * g.v) * tuning.times(Tuning.Knob.COURSE) * g.worse[2])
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

    /** [measure], keeping count of how well it was foretold; a wild one counts for less. */
    private fun gps(h: DoubleArray, off: Double, error: Double) {
        val q = measure(h, off, error)
        if (scoring) score -= ln(q) / 2 + 4.5 * ln(1 + off * off / (8 * q))
    }

    /** One measurement: [h] times the errors should be [off], give or take [error]. Returns the variance [off] was expected to have. */
    private fun measure(h: DoubleArray, off: Double, error: Double): Double {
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
        return q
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

    private val shake get() = square(Tuning.Knob.SHAKE)
    private val turning get() = square(Tuning.Knob.TURN)
    private val grade get() = square(Tuning.Knob.GRADE)
    private fun square(k: Tuning.Knob) = tuning.times(k).let { it * it }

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
        for (i in 0 until N) c[i][i] += GROW[i] * GROW[i] * dt * when (i) {
            in 0..5 -> shake
            in 6..8 -> turning
            in GRADED -> grade
            else -> 1.0
        }
        if (dt > 0.08) for (k in 0..2) {
            c[3 + k][3 + k] += (UNSEEN_ACCEL * dt).let { it * it }
            c[6 + k][6 + k] += (UNSEEN_TURN * dt).let { it * it }
        }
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
        private const val HOLD_S = 300.0
        private const val LOST_MPS = 10.0
        private const val LOST_ALT_M = 50.0
        /** Without readings the car may do this, in m/s² and rad/s. */
        private const val UNSEEN_ACCEL = 3.0
        private const val UNSEEN_TURN = 0.2
        private const val REFUSALS = 3
        private val REOPEN = doubleArrayOf(3.0, 3.0, 5.0, 0.5, 0.5, 0.5, 0.03, 0.03, 0.1)
        private const val MAX_ERROR_M = 25.0
        /** A trial: this many fixes over at least this long, after a while for the copies to differ. */
        private const val TRIAL_FIXES = 40
        private const val TRIAL_S = 60.0
        private const val SETTLE_S = 5.0
        /** Slower than this a GPS holds its position still, which says nothing of its noise. */
        private const val SCORED_MPS = 5.0
        /** How much better a setting must do (log likelihood); less is chance. */
        private const val BETTER = 3.0
        private const val LOST_SCORE = 50.0
        private const val LAG_STEP_S = 0.001
        private val GRADED = AB..GS + 2
        private val PAIRS = listOf(listOf(Tuning.Knob.LAG, Tuning.Knob.POS), listOf(Tuning.Knob.SPEED, Tuning.Knob.COURSE),
            listOf(Tuning.Knob.SHAKE, Tuning.Knob.ALT), listOf(Tuning.Knob.GRADE, Tuning.Knob.TURN), listOf(Tuning.Knob.CLAIM))
        private const val NORTH_S = 60.0
        private const val NORTH_APART_S = 0.45
        /** A GPS's speed is taken to be no better than this, and north must be this well known (twice that is what the filter starts with). */
        private const val NORTH_MPS = 0.3
        private const val NORTH_RAD = 0.05
        private const val NHC_S = 0.2
        // Where a new phone begins; Tuning takes it from there.
        var POS_M = 0.15; var ALT_M = 4.0; var SPEED_MPS = 0.2; var COURSE_RAD = 0.006
        var START = doubleArrayOf(2.0, 2.0, 5.0, 0.3, 0.3, 0.5, 0.03, 0.03, 0.1, 0.1, 0.1, 0.1, 0.001, 0.001, 0.001,
            0.003, 0.003, 0.003, 0.005, 0.005, 0.005, 0.1, 0.05)
        /** Growth in the square root of a second. */
        var GROW = doubleArrayOf(0.2, 0.2, 0.2, 0.15, 0.15, 0.15, 3e-4, 3e-4, 3e-4, 2e-3, 2e-3, 2e-3, 1e-5, 1e-5, 1e-5,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1e-4, 1e-4)
    }
}
