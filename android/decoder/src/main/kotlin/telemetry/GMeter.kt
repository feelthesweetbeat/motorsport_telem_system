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

/**
 * The most g seen in each direction: what the tires have shown they can do.
 * [BINS] directions, counted from "right" (a pure left turn) towards "up"
 * (braking), each centred on its angle. Kept for the car's session, like its
 * best lap: a new session or a restart of the car clears it, a dropout does not.
 */
class GLimits {
    private val most = DoubleArray(BINS)
    private var uptime = -1L
    private var bootAt = 0L
    private var sessions: Int? = null

    /** By direction; 0 = never been there. */
    @get:Synchronized var g: List<Double> = most.toList(); private set

    @Synchronized fun clear() {
        most.fill(0.0)
        g = most.toList()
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
        g = most.toList()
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

    /** Oldest first; the last is the dot. */
    var trail: List<GPoint> = emptyList(); private set

    /** [now] is this device's clock in ms, [carSessions] the car's session count if it is known. */
    fun add(f: Frame, now: Long = f.uptimeMs, carSessions: Int? = null) {
        if (f.replay) return
        limits.check(f.uptimeMs, now, carSessions)
        val long = f.values["fusedAccLong"]           // forward +
        val lat = f.values["fusedAccLat"]             // left +
        if (long == null || lat == null || f.values["calHold"] != 0.0 || f.values["accelWait"] != 0.0) {
            past.clear(); trail = emptyList()
            return
        }
        val last = past.lastOrNull()
        val dt = if (last == null) 0L else f.uptimeMs - last.ms
        if (dt < 0 || dt > GAP_MS) past.clear()       // the car restarted, or a dropout
        val from = past.lastOrNull()
        val a = if (from == null) 1.0 else 1 - exp(-dt / SMOOTH_MS)
        val right = lat / G
        val up = -long / G
        past.addLast(At(f.uptimeMs, (from?.right ?: right).let { it + a * (right - it) },
            (from?.up ?: up).let { it + a * (up - it) }))
        val to = past.last()
        limits.add(from?.right ?: to.right, from?.up ?: to.up, to.right, to.up)
        while (f.uptimeMs - past.first().ms > TAIL_S * 1000) past.removeFirst()
        trail = past.map { GPoint(it.right, it.up, (f.uptimeMs - it.ms) / 1000.0) }
    }

    companion object {
        const val TAIL_S = 5.0
        private const val G = 9.80665
        private const val GAP_MS = 1000L
        /** More than halves the jitter between 10 Hz frames, measured on drives; lags about this much. */
        private const val SMOOTH_MS = 170.0
    }
}
