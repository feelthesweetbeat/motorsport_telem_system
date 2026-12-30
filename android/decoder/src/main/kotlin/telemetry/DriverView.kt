// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.util.Locale
import kotlin.math.abs

/**
 * What the HUD shows the driver, as lines of text. The rules (speed floor,
 * when a delta counts, what flashes) are updateHud()'s in the firmware.
 *
 * With no fresh data every line is blank: the HUD is wired to the car and
 * cannot go stale, but this can, and an old flag must not look current.
 */
object DriverView {
    const val SPEED_FLOOR_MPH = 3.0
    const val ON_PACE_S = 0.5

    /** (label, text) pairs. [blinkOn] alternates at 2 Hz. */
    fun lines(schema: Schema?, values: Map<String, Double>, stale: Boolean, blinkOn: Boolean): List<Pair<String, String>> {
        fun line(label: String, vararg needs: String, text: (List<Double>) -> String): Pair<String, String> {
            val v = needs.map { values[it] }
            return label to when {
                stale || schema == null -> "-"
                needs.any { n -> schema.channels.none { it.name == n && schema.onRadio(it) } } -> "not sent by this car"
                v.any { it == null } -> "-"
                else -> text(v.map { it!! })
            }
        }
        fun flash(s: String) = if (blinkOn) "*** $s ***" else s

        val fix = (values["fixQual"] ?: 0.0) > 0
        val mph = shownMph(values)

        return listOf(
            line("CAL", "calHold") { (n) -> if (n > 0) "HOLD STILL  ${n.toInt()}/8 to go" else "done" },
            line("FLAG", "raceFlag") { (f) ->
                when (f.toInt().toChar()) {
                    'G' -> "GREEN"
                    'Y' -> "YELLOW"
                    'R' -> flash("RED")
                    else -> "?"
                }
            },
            line("PIT", "pitRequested", "pitSpeed", "speedMph", "fixQual") { (pit, limit) ->
                when {
                    pit == 0.0 -> "-"
                    limit == 0.0 -> flash("PIT NOW")
                    mph > limit -> "PIT NOW  ${limit.toInt()} mph  ${if (blinkOn) "TOO FAST" else ""}".trimEnd()
                    else -> "PIT NOW  ${limit.toInt()} mph"
                }
            },
            line("SPEED", "speedMph", "fixQual") { "${mph.toInt()} mph" + if (fix) "" else "  (no GPS fix)" },
            line("LAP", "lapCount") { (n) -> "${n.toInt()}" },
            line("LAST LAP", "lastLap") { (s) -> if (s > 0) lapTime(s) else "-" },
            line("DELTA", "deltaBest", "deltaValid") { (d, valid) ->
                when {
                    valid == 0.0 -> "-"
                    abs(d) < ON_PACE_S -> signed(d) + "  on pace"
                    d < 0 -> signed(d) + "  AHEAD"
                    else -> signed(d) + "  BEHIND"
                }
            },
            line("ACCEL", "accelWait") { (p) -> if (p > 0) "GPS only, ${p.toInt()}% to go" else "in use" },
        )
    }

    /** Speed as the HUD shows it: 0 under the floor or without a fix. */
    fun shownMph(values: Map<String, Double>): Double {
        val raw = values["speedMph"] ?: 0.0
        return if ((values["fixQual"] ?: 0.0) > 0 && raw >= SPEED_FLOOR_MPH) raw else 0.0
    }

    private fun signed(s: Double) = String.format(Locale.US, "%+.1f s", s)

    /** m:ss.t, rounded to the nearest tenth as the HUD does. */
    fun lapTime(s: Double): String {
        val tenths = (Math.round(s * 1000) + 50) / 100
        return String.format(Locale.US, "%d:%02d.%d", tenths / 600, tenths / 10 % 60, tenths % 10)
    }

    /** m:ss.ttt, to compare two clocks. */
    fun lapTimeMs(s: Double): String {
        val ms = Math.round(s * 1000)
        return String.format(Locale.US, "%d:%02d.%03d", ms / 60000, ms / 1000 % 60, ms % 1000)
    }
}
