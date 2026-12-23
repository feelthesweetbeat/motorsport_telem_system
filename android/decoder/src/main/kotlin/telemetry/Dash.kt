// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.util.Locale
import kotlin.math.abs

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
) {
    /** Where the bar ends: -1 = far left (slower), 0 = middle, +1 = far right (faster). */
    val bar: Double get() = (-(delta ?: 0.0) / DELTA_SPAN_S).coerceIn(-1.0, 1.0)

    val deltaText: String? get() = delta?.let {
        if (abs(it) < 0.05) "0.0" else String.format(Locale.US, "%+.1f", it)
    }

    companion object {
        const val DELTA_SPAN_S = 4.0

        fun of(schema: Schema?, values: Map<String, Double>, stale: Boolean): Dash {
            fun get(name: String): Double? =
                if (stale || schema == null || schema.channels.none { it.name == name && schema.onRadio(it) }) null
                else values[name]
            val pit = get("pitRequested")?.let { it != 0.0 }
            val limit = if (pit == true) get("pitSpeed") ?: 0.0 else 0.0
            return Dash(
                calLeft = get("calHold")?.toInt(),
                accelWait = get("accelWait")?.toInt(),
                flag = get("raceFlag")?.toInt()?.toChar()?.takeIf { it in "GYR" },
                pitCalled = pit,
                pitLimit = limit.toInt(),
                tooFast = limit > 0 && DriverView.shownMph(values) > limit,
                lap = get("lapCount")?.toInt(),
                lastLap = get("lastLap")?.takeIf { it > 0 }?.let { DriverView.lapTime(it) },
                delta = get("deltaBest")?.takeIf { (get("deltaValid") ?: 0.0) != 0.0 },
            )
        }
    }
}
