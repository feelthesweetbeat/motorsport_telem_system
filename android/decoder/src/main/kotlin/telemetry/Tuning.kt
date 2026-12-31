// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.util.Locale
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.pow

/**
 * How good this phone's GPS and sensors are, as [Ins] has found out by driving. What is
 * written in [Ins] is only where a phone never seen before begins. Kept from one drive to
 * the next as [text], for this phone alone.
 */
class Tuning {
    /**
     * LAG is in seconds and CLAIM a power; the others are powers of two on the numbers in [Ins].
     * [step] is what is tried first, [fine] the least.
     */
    enum class Knob(val low: Double, val high: Double, val step: Double, val fine: Double) {
        /** Noise of the GPS's position, speed, direction and height. */
        POS(-3.0, 5.0, 1.0, 0.5), SPEED(-3.0, 5.0, 1.0, 0.5), COURSE(-3.0, 5.0, 1.0, 0.5), ALT(-3.0, 4.0, 1.0, 0.5),
        /** Noise of the accelerometer, the car's shaking included, and of the gyro. */
        SHAKE(-2.0, 4.0, 1.0, 0.5), TURN(-2.0, 5.0, 1.0, 0.5),
        /** How far out the sensors' biases and scales may be, and how fast they wander. */
        GRADE(-2.0, 2.0, 1.0, 0.5),
        /** How much earlier than it says a fix was true. */
        LAG(-0.2, 0.5, 0.08, 0.02),
        /** How far to believe the phone when it says a position is worse than usual ([worse] to this power): on a Pixel 8 Pro that says nothing. */
        CLAIM(0.0, 2.0, 0.5, 0.25),
    }

    private val level = DoubleArray(Knob.entries.size)
    private val steps = DoubleArray(level.size) { Knob.entries[it].step }
    /** What the GPS says of its own error under a good sky, for position, speed and direction; 0 = not known. */
    private val typical = DoubleArray(3)
    /** Which pair of knobs is tried next. */
    var turn = 0
    /** Trials finished. */
    var trials = 0; private set

    fun level(k: Knob) = level[k.ordinal]
    /** What to multiply by. */
    fun times(k: Knob) = 2.0.pow(level[k.ordinal])
    val claim get() = level[Knob.CLAIM.ordinal]
    val lag get() = level[Knob.LAG.ordinal]

    fun copy() = Tuning().also { level.copyInto(it.level); steps.copyInto(it.steps); typical.copyInto(it.typical); it.turn = turn; it.trials = trials }

    /** One step of [k] up (1) or down (-1); null if it is at its end. */
    fun moved(k: Knob, way: Int): Tuning? {
        val x = (level(k) + way * steps[k.ordinal]).coerceIn(k.low, k.high)
        return if (x == level(k)) null else copy().also { it.level[k.ordinal] = x }
    }

    /** The outcome of a trial: [to] was better, or null if staying was. */
    fun settle(k: Knob, to: Tuning?) {
        trials++
        if (to != null) level[k.ordinal] = to.level(k) else steps[k.ordinal] = max(k.fine, steps[k.ordinal] / 2)
    }

    /**
     * How much worse than usual the GPS says this fix is, at least 1. What it claims in
     * metres means something else on every phone, so only the comparison is used.
     */
    fun worse(what: Int, claim: Double?): Double {
        if (claim == null || claim <= 0) return 1.0
        if (typical[what] == 0.0) typical[what] = claim
        // Settles where one fix in five is better.
        typical[what] *= exp(if (claim < typical[what]) -0.02 else if (claim > typical[what]) 0.005 else 0.0)
        return max(1.0, claim / typical[what])
    }
    val usualError get() = typical[0]

    val text get() = (listOf("1", turn, trials) + (level + steps + typical).map { String.format(Locale.US, "%.4f", it) }).joinToString(" ")

    companion object {
        /** A fresh one if [text] is not from [Tuning.text]. */
        fun parse(text: String?): Tuning {
            val t = Tuning()
            val w = text?.split(' ') ?: return t
            val x = w.map { it.toDoubleOrNull()?.takeIf { d -> d.isFinite() } ?: return t }
            val n = t.level.size
            if (w[0] != "1" || x.size != 6 + 2 * n) return t
            t.turn = x[1].toInt().coerceAtLeast(0); t.trials = x[2].toInt()
            for (k in Knob.entries) {
                t.level[k.ordinal] = x[3 + k.ordinal].coerceIn(k.low, k.high)
                t.steps[k.ordinal] = x[3 + n + k.ordinal].coerceIn(k.fine, k.step)
            }
            for (i in 0..2) t.typical[i] = max(0.0, x[3 + 2 * n + i])
            return t
        }
    }
}
