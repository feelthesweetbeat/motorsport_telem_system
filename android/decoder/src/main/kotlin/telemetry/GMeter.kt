// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.ceil
import kotlin.math.exp
import kotlin.math.hypot
import kotlin.math.roundToInt

/**
 * One place the g-meter's dot has been, in g, [age] seconds ago. The dot goes
 * where the driver is pushed: [up] is braking, [right] is a left turn.
 */
data class GPoint(val right: Double, val up: Double, val age: Double)

/** The most [g] in one direction, 0 = never been there; [raised] during the lap being driven. */
data class GLimit(val g: Double, val raised: Boolean)

/**
 * The most g seen in each direction: what the tires have shown they can do.
 * [BINS] directions, counted from "right" (a pure left turn) towards "up"
 * (braking), each centred on its angle. Kept for the car's session, like its
 * best lap: a new session or a restart of the car clears it, a dropout does not.
 *
 * A direction is marked while it is above what it was when the lap began. Until
 * the first lap ends there is nothing to beat, so nothing is marked.
 */
class GLimits {
    private val most = DoubleArray(BINS)
    private var before: DoubleArray? = null        // when this lap began
    private var lap: Double? = null
    private var uptime = -1L
    private var bootAt = 0L
    private var sessions: Int? = null

    /** By direction. */
    @get:Synchronized var all: List<GLimit> = publish(); private set

    private fun publish() = most.mapIndexed { i, g -> GLimit(g, before.let { it != null && g > it[i] }) }

    @Synchronized fun clear() {
        most.fill(0.0)
        before = null
        all = publish()
    }

    /** [count] is the car's lap number: when it changes, a lap has ended. */
    @Synchronized fun lap(count: Double?) {
        if (count == null || count == lap) return
        if (lap != null && most.any { it > 0 }) {
            before = most.copyOf()
            all = publish()
        }
        lap = count
    }

    /** Clears if the car has restarted or begun a new session. [now] is this device's clock, in ms. */
    @Synchronized fun check(uptimeMs: Long, now: Long, carSessions: Int?) {
        val boot = now - uptimeMs
        val restarted = uptime >= 0 && (uptimeMs < uptime || abs(boot - bootAt) > BOOT_SHIFT_MS)
        uptime = uptimeMs
        bootAt = boot
        if (restarted) sessions = null
        val before = sessions
        if (carSessions != null) sessions = carSessions
        if (restarted || (before != null && carSessions != null && before != carSessions)) clear()
    }

    /** The dot went from one place to the other: every direction it passed counts, not just the ends. */
    @Synchronized fun add(r0: Double, u0: Double, r1: Double, u1: Double) {
        val n = ceil(hypot(r1 - r0, u1 - u0) / STEP_G).toInt().coerceAtLeast(1)
        for (i in 0..n) {
            val r = r0 + (r1 - r0) * i / n
            val u = u0 + (u1 - u0) * i / n
            val bin = (atan2(u, r) / (2 * PI) * BINS).roundToInt().mod(BINS)
            most[bin] = maxOf(most[bin], hypot(r, u))
        }
        all = publish()
    }

    companion object {
        const val BINS = 72
        private const val STEP_G = 0.01
        /** Data held up on the way can shift the car's apparent start by some seconds. */
        private const val BOOT_SHIFT_MS = 30_000L
    }
}

/**
 * The g-meter's last [TAIL_S] seconds, by the car's clock. Empty until the car
 * is calibrated and uses its accelerometer: before that the values are offset
 * by gravity.
 */
class GMeter(val limits: GLimits = GLimits()) {
    private class At(val ms: Long, val right: Double, val up: Double)
    private val past = ArrayDeque<At>()
    private var grip: At? = null                  // the last one that counted for the limits

    /** Oldest first; the last is the dot. */
    var trail: List<GPoint> = emptyList(); private set

    /** [now] is this device's clock in ms, [carSessions] the car's session count if it is known. */
    fun add(f: Frame, now: Long = f.uptimeMs, carSessions: Int? = null) {
        if (f.replay) return
        val inUse = f.values["calHold"] == 0.0 && f.values["accelWait"] == 0.0
        add(f.uptimeMs, now, carSessions, f.values["fusedAccLong"]?.takeIf { inUse }?.div(G),
            f.values["fusedAccLat"]?.takeIf { inUse }?.div(G), f.values["lapCount"])
    }

    /** [long] is forward and [lat] left, in g; null while not calibrated. [ms] is the clock of whatever measured them. */
    fun add(ms: Long, at: Long, carSessions: Int?, long: Double?, lat: Double?, lapCount: Double?) {
        limits.check(ms, at, carSessions)
        if (long == null || lat == null) {
            past.clear(); grip = null; trail = emptyList()
            return
        }
        limits.lap(lapCount)
        val now = At(ms, lat, -long)
        val dt = past.lastOrNull()?.let { now.ms - it.ms } ?: 0L
        if (dt < 0 || dt > GAP_MS) { past.clear(); grip = null }       // the car restarted, or a dropout
        past.addLast(smooth(past.lastOrNull(), now))
        // The dot shows a curb strike, but it is not grip. The limits have their own
        // smoothing without it, or its tail would still raise them.
        if (hypot(now.right, now.up) <= CURB_G) {
            val from = grip
            val to = smooth(from, now)
            limits.add(from?.right ?: to.right, from?.up ?: to.up, to.right, to.up)
            grip = to
        }
        while (ms - past.first().ms > TAIL_S * 1000) past.removeFirst()
        trail = past.map { GPoint(it.right, it.up, (ms - it.ms) / 1000.0) }
    }

    private fun smooth(from: At?, to: At): At {
        if (from == null) return to
        val a = 1 - exp(-(to.ms - from.ms) / SMOOTH_MS)
        return At(to.ms, from.right + a * (to.right - from.right), from.up + a * (to.up - from.up))
    }

    companion object {
        const val TAIL_S = 5.0
        private const val G = 9.80665
        const val CURB_G = 2.0
        private const val GAP_MS = 1000L
        /** More than halves the jitter between 10 Hz frames, measured on drives; lags about this much. */
        private const val SMOOTH_MS = 170.0
    }
}
