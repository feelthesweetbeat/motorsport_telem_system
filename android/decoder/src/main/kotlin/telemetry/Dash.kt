// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.util.Locale
import kotlin.math.abs

/** The calibration and g-meter from the phone's own sensors, to show in place of the car's; null = not known. */
class PhoneMotion(val calHold: Int?, val accelWait: Int?, val g: List<GPoint>, val gLimits: List<GLimit>)

/**
 * What the driving screen shows, with no drawing in it. A null means "not
 * known": no fresh data, or this car does not send it. It must be drawn as
 * blank, never as the last value.
 */
class Dash(
    /** Eighths of the hold-still calibration left; 0 = done. */
    val calLeft: Int?,
    /** Percent left before the accelerometer is used; 0 = in use. */
    val accelWait: Int?,
    /** 'G', 'Y' or 'R'. */
    val flag: Char?,
    val pitCalled: Boolean?,
    /** Pit lane limit in mph; 0 = none given. */
    val pitLimit: Int,
    val tooFast: Boolean,
    val lap: Int?,
    val lastLap: String?,
    /** Seconds against the best lap, + is slower. Null until it means something. */
    val delta: Double?,
    /** The detected track; null until the car has crossed a start line it knows. */
    val track: String?,
    /** Time into this lap; null until one has been started. */
    val lapNow: String?,
    /** Always three. */
    val sectors: List<Sector>,
    val refLap: String?,
    /** Best and optimal (fastest sectors added up) since the car was switched on. */
    val bestLap: String?,
    val optimal: String?,
    /** The g-meter, oldest first, the last being now. Empty: show the calibration instead. */
    val g: List<GPoint>,
    /** [GLimits.all]. */
    val gLimits: List<GLimit>,
) {
    enum class Mark { NONE, SESSION_BEST, BEAT_REF }

    /** [old]: left over from the previous lap. */
    class Sector(val ref: String?, val time: String?, val mark: Mark, val old: Boolean)

    /** Where the bar ends: -1 = far left (slower), 0 = middle, +1 = far right (faster). */
    val bar: Double get() = (-(delta ?: 0.0) / DELTA_SPAN_S).coerceIn(-1.0, 1.0)

    val deltaText: String? get() = delta?.let {
        if (abs(it) < 0.05) "0.0" else String.format(Locale.US, "%+.1f", it)
    }

    companion object {
        const val DELTA_SPAN_S = 4.0

        /**
         * [track] is [TelemetryStream.track]; it is used only while it matches the frame's `trackId`.
         * [laps], if given, replaces everything about laps that comes from the car.
         */
        fun of(schema: Schema?, values: Map<String, Double>, stale: Boolean, track: Pair<Int, String>? = null,
               sectors: Sectors? = null, g: List<GPoint> = emptyList(),
               gLimits: List<GLimit> = emptyList(), phone: PhoneMotion? = null,
               laps: LapView? = null,
               /** From the pit straight to this phone, without the Due; [mph] is then the phone's own speed. */
               call: PitCall? = null, mph: Double? = null): Dash {
            fun get(name: String): Double? =
                if (stale || schema == null || schema.channels.none { it.name == name && schema.onRadio(it) }) null
                else values[name]
            val pit = if (call != null) call.called else get("pitRequested")?.let { it != 0.0 }
            val limit = if (pit != true) 0.0 else call?.limit?.toDouble() ?: get("pitSpeed") ?: 0.0
            val on = if (laps != null) laps.sectors else sectors.takeIf { !stale }
            // Track 255 is none, and then lapElapsed only counts from power-on.
            val elapsed = if (laps != null) laps.elapsed else get("lapElapsed")?.takeIf { (get("trackId") ?: 255.0) != 255.0 }
            val calHold = if (phone != null) phone.calHold else get("calHold")?.toInt()
            val accelWait = if (phone != null) phone.accelWait else get("accelWait")?.toInt()
            return Dash(
                calLeft = calHold,
                accelWait = accelWait,
                flag = if (call != null) call.flag else get("raceFlag")?.toInt()?.toChar()?.takeIf { it in "GYR" },
                pitCalled = pit,
                pitLimit = limit.toInt(),
                tooFast = limit > 0 && (if (call != null) mph ?: 0.0 else DriverView.shownMph(values)) > limit,
                lap = if (laps != null) laps.lap else get("lapCount")?.toInt(),
                lastLap = (if (laps != null) laps.lastLap else get("lastLap"))?.takeIf { it > 0 }?.let { DriverView.lapTime(it) },
                delta = if (laps != null) laps.delta else get("deltaBest")?.takeIf { (get("deltaValid") ?: 0.0) != 0.0 },
                track = if (laps != null) laps.track else track?.takeIf { it.first == get("trackId")?.toInt() }?.second?.ifEmpty { null },
                lapNow = elapsed?.let { DriverView.lapTime(it) },
                sectors = List(3) { sector(on, it, elapsed) },
                refLap = on?.refLap?.let { DriverView.lapTime(it) },
                bestLap = on?.best?.let { DriverView.lapTime(it) },
                optimal = on?.optimal?.let { DriverView.lapTime(it) },
                g = if (calHold == 0 && accelWait == 0) phone?.g ?: g else emptyList(),
                gLimits = phone?.gLimits ?: gLimits,
            )
        }

        private fun sector(s: Sectors?, i: Int, elapsed: Double?): Sector {
            val ref = s?.refs?.get(i)
            val time = s?.times?.get(i)
            val running = s?.running
            if (running == i && elapsed != null) {
                val before = s.times.take(i)
                val now = elapsed - before.sumOf { it ?: 0.0 }
                // Negative for a moment at the line: the new lap's clock is here before the new sectors.
                if (null !in before && now >= 0) return Sector(ref?.let(::secs), secs(now), Mark.NONE, false)
            }
            val mark = Mark.entries.getOrElse(s?.marks?.get(i) ?: 0) { Mark.NONE }
            return Sector(ref?.let(::secs), time?.let(::secs), mark, running == null || i >= running)
        }

        /** Sector time: seconds, with minutes only when there are some. */
        private fun secs(s: Double): String =
            if (s < 59.95) String.format(Locale.US, "%.1f", s) else DriverView.lapTime(s)
    }
}
