// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.sin

/** Metres in a degree of latitude and of longitude, at a latitude. */
internal fun metresPerDegree(lat: Double): Pair<Double, Double> {
    val phi = Math.toRadians(lat)
    return 111132.92 - 559.82 * cos(2 * phi) + 1.175 * cos(4 * phi) to 111412.84 * cos(phi) - 93.5 * cos(3 * phi)
}

/**
 * One `.TRK` file, the same as on the car's SD card: a track in one direction.
 * The format is described above `ctrkHeader` in the sketch.
 */
class TrackFile private constructor(
    /** As the file has it, e.g. LAGSECCW.TRK. */
    val file: String,
    val name: String,
    /** The start/finish line; [heading] is the direction cars cross it. */
    val lat: Double, val lon: Double, val heading: Double, val halfWidth: Double,
    private val lat0: Double, private val lon0: Double,
    val spacing: Double, val length: Double, private val window: Int,
    /** Metres into the lap where sectors 2 and 3 start; null if the file does not say. */
    val sectors: Pair<Double, Double>?,
    private val x: DoubleArray, private val y: DoubleArray,
) {
    private val scale0 = metresPerDegree(lat0)
    private val scale = metresPerDegree(lat)

    /** Distance past the line in the direction of travel, and to the side of its marker. */
    fun fromLine(la: Double, lo: Double): Pair<Double, Double> {
        val east = (lo - lon) * scale.second
        val north = (la - lat) * scale.first
        val h = heading * PI / 180
        return east * sin(h) + north * cos(h) to -east * cos(h) + north * sin(h)
    }

    /** Where the nearest point of the centreline is: its index, metres along, metres to the side. */
    class Place(val index: Int, val s: Double, val aside: Double)

    /** Searches only around [near] if given, or a track that doubles back would be mistaken for its other leg. */
    fun project(la: Double, lo: Double, near: Int?): Place {
        val px = (lo - lon0) * scale0.second
        val py = (la - lat0) * scale0.first
        val n = x.size
        var best = 0
        var bestD = Double.MAX_VALUE
        for (k in if (near == null) 0 until n else near - window..near + window) {
            val i = Math.floorMod(k, n)
            val d = hypot(x[i] - px, y[i] - py)
            if (d < bestD) { bestD = d; best = i }
        }
        var s = best * spacing
        var aside = Double.MAX_VALUE
        for (a in listOf(Math.floorMod(best - 1, n), best)) {
            val b = (a + 1) % n
            val vx = x[b] - x[a]; val vy = y[b] - y[a]
            val vv = vx * vx + vy * vy
            if (vv <= 0) continue
            val t = (((px - x[a]) * vx + (py - y[a]) * vy) / vv).coerceIn(0.0, 1.0)
            val d = hypot(px - x[a] - t * vx, py - y[a] - t * vy)
            if (d < aside) { aside = d; s = (a + t) * spacing }
        }
        return Place(best, s, aside)
    }

    /** Metres along the centreline where the line is. */
    private val lineAt = project(lat, lon, null).s

    /** Metres into the lap, from [Place.s]. */
    fun intoLap(s: Double) = (s - lineAt).let { it - length * floor(it / length) }.let { if (it >= length) 0.0 else it }

    companion object {
        class Bad(why: String) : Exception(why)

        /** Throws [Bad], with a reason to show, if the file cannot be used. */
        fun parse(file: String, text: String): TrackFile {
            val head = HashMap<String, List<String>>()
            val xs = ArrayList<Int>(); val ys = ArrayList<Int>()
            var points = false
            for (raw in text.lineSequence()) {
                val line = raw.trim()
                if (line.isEmpty() || line[0] == '#') continue
                val f = line.split(' ', '\t').filter { it.isNotEmpty() }
                if (points) {
                    val px = f[0].toIntOrNull(); val py = f.getOrNull(1)?.toIntOrNull()
                    if (px == null || py == null || abs(px) > 32767 || abs(py) > 32767) throw Bad("bad point ${xs.size + 1}")
                    xs += px; ys += py
                } else if (f[0].uppercase() == "XY") points = true
                else head[f[0].uppercase()] = f.drop(1)
            }
            fun num(key: String, i: Int = 0) = head[key]?.getOrNull(i)?.toDoubleOrNull()?.takeIf { it.isFinite() }
            fun need(key: String, i: Int = 0) = num(key, i) ?: throw Bad("no usable $key")
            val name = head["VENUE"]?.firstOrNull()?.take(19) ?: throw Bad("no VENUE")
            val lat = need("LINE", 0); val lon = need("LINE", 1)
            val half = num("LINE", 3) ?: 25.0
            if (abs(lat) > 90 || abs(lon) > 180 || half !in 2.0..200.0) throw Bad("no usable LINE")
            val n = need("POINTS").toInt()
            if (n < 8 || xs.size != n) throw Bad("${xs.size} points, not $n")
            val spacing = need("SPACING"); val length = need("LENGTH")
            if (spacing <= 0.1 || length <= 50) throw Bad("no usable SPACING or LENGTH")
            val crc = head["CRC"]?.firstOrNull()?.toIntOrNull(16) ?: 0
            if (crc != 0) {
                val all = xs + ys
                val b = ByteArray(all.size * 2) { (all[it / 2] shr (8 * (it % 2))).toByte() }
                if (crc16(b) != crc) throw Bad("damaged: its CRC does not match")
            }
            val s1 = num("SECTORS", 0) ?: 0.0; val s2 = num("SECTORS", 1) ?: 0.0
            return TrackFile(file, name, lat, lon, need("LINE", 2), half, need("ORIGIN", 0), need("ORIGIN", 1),
                spacing, length, (num("WINDOW") ?: 0.0).toInt().coerceIn(4, maxOf(4, n / 4)),
                (s1 to s2).takeIf { s1 > 0 && s2 > s1 },
                DoubleArray(n) { xs[it] * 0.1 }, DoubleArray(n) { ys[it] * 0.1 })
        }
    }
}
