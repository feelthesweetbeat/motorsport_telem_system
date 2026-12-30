// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.util.Locale

/**
 * A track's reference lap: hundredths of a second into the lap at every
 * [STEP_M] metres, 0 where no fix fell. The same values as the car's `.REF`
 * file and the pit's `REF` upload.
 */
class RefLap(val track: String, val lapMs: Long, val points: IntArray, val sectors: Pair<Double, Double>?) {

    /** Ms into the lap at a distance; null if it does not say. Between the nearest points that hold a time. */
    fun msAt(dist: Double): Long? {
        var aD = 0.0; var aT = 0.0
        for ((i, p) in points.withIndex()) {
            if (p == 0) continue
            val d = (i + 1) * STEP_M; val t = p * 10.0
            if (d >= dist) return (aT + (t - aT) * (dist - aD) / (d - aD) + 0.5).toLong()
            aD = d; aT = t
        }
        return null
    }

    /** The lap's three sectors in ms, split at [bounds]; null if they do not fit it. */
    fun split(bounds: Pair<Double, Double>?): LongArray? {
        val r1 = msAt(bounds?.first ?: return null) ?: return null
        val r2 = msAt(bounds.second) ?: return null
        return if (r1 <= 0 || r2 <= r1 || lapMs <= r2) null else longArrayOf(r1, r2 - r1, lapMs - r2)
    }

    /** The file kept beside the track's. */
    fun toCsv() = buildString {
        append("# Reference lap for the TSL BT Dash: seconds into the lap at each distance from the line. Empty = not known.\n")
        append("TRACK,$track\nLAP_MS,$lapMs\n")
        sectors?.let { append(String.format(Locale.US, "SECTORS_M,%.2f,%.2f\n", it.first, it.second)) }
        append(String.format(Locale.US, "POINTS,%d\nCRC,%04X\ndistance_m,elapsed_s\n", points.size, crc(points)))
        for ((i, p) in points.withIndex())
            append(String.format(Locale.US, "%d,%s\n", (i + 1) * STEP_M.toInt(), if (p == 0) "" else String.format(Locale.US, "%.2f", p / 100.0)))
    }

    companion object {
        /** The car's own file from its SD card (`BestHeader` in the sketch). Null if damaged or for any track. */
        fun parseCar(b: ByteArray): RefLap? {
            fun u(at: Int, n: Int) = (0 until n).sumOf { (b[at + it].toLong() and 0xFF) shl (8 * it) }
            if (b.size < 40 || u(0, 4) != 0x424C3035L) return null
            val n = u(28, 2).toInt()
            val crc = u(30, 2).toInt()
            val name = String(b, 4, 20, Charsets.US_ASCII).substringBefore('\u0000')
            if (n !in 1..MAX_POINTS || b.size < 40 + 2 * n || name.isEmpty() || u(24, 4) < MIN_LAP_MS) return null
            if (crc != 0 && crc16(b, 40, 40 + 2 * n) != crc) return null
            val s1 = Float.fromBits(u(32, 4).toInt()).toDouble(); val s2 = Float.fromBits(u(36, 4).toInt()).toDouble()
            return RefLap(name, u(24, 4), IntArray(n) { u(40 + 2 * it, 2).toInt() }, (s1 to s2).takeIf { s1 > 0 && s2 > s1 && s2.isFinite() })
        }

        const val STEP_M = 10.0
        /** 6 km, as on the car. */
        const val MAX_POINTS = 600
        const val MIN_LAP_MS = 15_000L

        /** LAGSECCW.TRK -> LAGSECCW_refLap.csv */
        fun fileFor(trackFile: String) = trackFile.substringBeforeLast('.') + "_refLap.csv"

        private fun crc(points: IntArray) = crc16(ByteArray(points.size * 2) { (points[it / 2] shr (8 * (it % 2))).toByte() })

        /** Null if the file is damaged or not one of these. */
        fun parse(text: String): RefLap? {
            val head = HashMap<String, List<String>>()
            val at = ArrayList<Int>()
            var points = false
            for (raw in text.lineSequence()) {
                val line = raw.trim()
                if (line.isEmpty() || line[0] == '#') continue
                val f = line.split(',')
                if (!points) {
                    if (f[0] == "distance_m") points = true else head[f[0]] = f.drop(1)
                    continue
                }
                if (f.size != 2 || f[0].toIntOrNull() != (at.size + 1) * STEP_M.toInt()) return null
                at += if (f[1].isEmpty()) 0 else Math.round((f[1].toDoubleOrNull() ?: return null) * 100).toInt()
            }
            val lapMs = head["LAP_MS"]?.firstOrNull()?.toLongOrNull() ?: return null
            val all = at.toIntArray()
            if (lapMs < MIN_LAP_MS || all.size !in 1..MAX_POINTS || head["POINTS"]?.firstOrNull()?.toIntOrNull() != all.size) return null
            if (head["CRC"]?.firstOrNull()?.toIntOrNull(16) != crc(all)) return null
            val s = head["SECTORS_M"]?.map { it.toDoubleOrNull() ?: return null }
            return RefLap(head["TRACK"]?.firstOrNull() ?: return null, lapMs, all,
                if (s != null && s.size == 2 && s[0] > 0 && s[1] > s[0]) s[0] to s[1] else null)
        }
    }
}
