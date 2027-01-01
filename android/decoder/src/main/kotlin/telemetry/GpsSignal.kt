// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.util.Locale

/**
 * How well the phone hears the satellites, to tell a blocked sky from interference.
 * Android lists a satellite once for each frequency it is heard on. [l1] and [l5] are the
 * mean strength of the four strongest in each band, in dB-Hz; null if none is heard.
 */
class GpsSignal(val seen: Int, val heard: Int, val used: Int, val usedL5: Int, val l1: Double?, val l5: Double?) {
    class Sat(val used: Boolean, val onL5: Boolean, val dbHz: Double)

    companion object {
        fun of(sats: List<Sat>): GpsSignal {
            val heard = sats.filter { it.dbHz > 0 }
            fun best(onL5: Boolean) = heard.filter { it.onL5 == onL5 }.map { it.dbHz }.sortedDescending().take(4).ifEmpty { null }?.average()
            return GpsSignal(sats.size, heard.size, sats.count { it.used }, sats.count { it.used && it.onL5 }, best(false), best(true))
        }
    }
}

/** [plugged] is Android's number: 0 no, 1 charger, 2 USB, 4 wireless, 8 dock. */
data class Battery(val percent: Int, val plugged: Int, val charging: Boolean) {
    val text get() = "$percent %, " + when (plugged) {
        0 -> "not plugged in"
        1 -> "charger"
        2 -> "USB"
        4 -> "wireless charger"
        else -> "plugged in"
    } + if (plugged != 0 && !charging) ", not charging" else ""
}

/** The phone's part of the Details screen; [gain] is the receiver's, in dB for each frequency in MHz. */
fun phoneDetails(s: GpsSignal?, gain: Map<Int, Double>, b: Battery?): String {
    fun f(v: Double?, unit: String) = v?.let { String.format(Locale.US, "%.0f %s", it, unit) } ?: "-"
    return listOf(
        "GPS sats" to (s?.let { "${it.used} used, ${it.heard} heard, ${it.seen} listed" } ?: "-"),
        "Signal" to "L1 ${f(s?.l1, "dB-Hz")}   L5 ${f(s?.l5, "dB-Hz")}",
        "Gain" to gain.entries.joinToString("   ") { String.format(Locale.US, "%d MHz %.1f dB", it.key, it.value) }.ifEmpty { "-" },
        "Battery" to (b?.text ?: "-"),
    ).joinToString("\n") { (name, text) -> name.padEnd(9) + text }
}
