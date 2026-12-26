// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.io.ByteArrayOutputStream
import kotlin.math.cos
import kotlin.math.roundToLong
import kotlin.math.sin

/**
 * A made-up car, as the bytes a real one would send at 10 Hz, so the display
 * can be checked with no link. Its channel list is its own, not the car's.
 * Some frames are damaged or left out on purpose, so the counters move.
 */
class DemoStream {
    private class Ch(val name: String, val type: Int, val scale: Int, val unit: String,
                     val radio: Boolean = true, val at: (Double) -> Double)

    // t is seconds. The position is Laguna Seca's.
    private val channels = listOf(
        Ch("gpsTime", 4, 1000, "s") { 43200 + it },
        Ch("latitude", 3, 10_000_000, "deg") { 36.5841 + 0.003 * sin(it / 14) },
        Ch("longitude", 3, 10_000_000, "deg") { -121.7534 + 0.003 * cos(it / 14) },
        Ch("speedMph", 2, 100, "mph") { 70 + 45 * sin(it / 5) },
        Ch("heading", 2, 10, "deg") { (it * 360 / 88) % 360 },
        Ch("accelX", 1, 1, "counts", radio = false) { 0.0 },
        Ch("fixQual", 0, 1, "") { 1.0 },
        Ch("numSats", 0, 1, "") { 9.0 },
        Ch("lapCount", 2, 1, "") { (it / 88).toInt().toDouble() },
        Ch("trackId", 0, 1, "") { if (it >= 5) 0.0 else 255.0 },
        Ch("lapElapsed", 4, 1000, "s") { it % 88 },
        Ch("fusedAccLong", 1, 500, "m/s2") { 5 * cos(it / 5) },
        Ch("fusedAccLat", 1, 500, "m/s2") { 9 * sin(it / 3) },
        Ch("fusedYawRate", 1, 50, "deg/s") { 25 * sin(it / 3) },
        // Everything on the driver readout, each state for a few seconds.
        Ch("raceFlag", 0, 1, "") { "GGYR"[(it / 8).toInt() % 4].code.toDouble() },
        Ch("pitRequested", 0, 1, "") { if (it % 40 >= 20) 1.0 else 0.0 },
        Ch("pitSpeed", 0, 1, "mph") { if (it % 40 >= 25) 45.0 else 0.0 },
        Ch("deltaBest", 3, 1000, "s") { 5 * sin(it / 9) },       // past the bar's 4 s at each end
        Ch("lastLap", 4, 1000, "s") { if (it >= 15) 79.917 else 0.0 },
        Ch("deltaValid", 0, 1, "") { if (it >= 15) 1.0 else 0.0 },
        Ch("calHold", 0, 1, "") { (8 - it * 8 / 5).coerceAtLeast(0.0) },
        Ch("accelWait", 0, 1, "%") { (100 - it * 4).coerceAtLeast(0.0) },
    )
    private val sent = arrayOfNulls<Long>(channels.size)

    val schema: ByteArray = buildString {
        append("!SCHEMA,${channels.size}\n")
        channels.forEachIndexed { i, c -> append("!CH,$i,${c.name},${c.type},${c.scale}.0000,${c.unit}\n") }
        val mask = channels.indices.filter { channels[it].radio }.fold(0L) { m, i -> m or (1L shl i) }
        append("!RADIOMASK,${mask.toString(16).padStart(16, '0')}\n!ENDSCHEMA\n")
    }.toByteArray(Charsets.US_ASCII)

    /** The bytes for 10 Hz frame number [k], counting from 0. */
    fun tick(k: Int): ByteArray {
        val key = k % 10 == 0
        val t = k / 10.0
        var bitmap = 0L
        val values = ByteArrayOutputStream()
        channels.forEachIndexed { i, c ->
            val raw = (c.at(t) * c.scale).roundToLong()
            if (c.radio && (key || raw != sent[i])) {
                sent[i] = raw
                bitmap = bitmap or (1L shl i)
                values.le(raw, Channel(i, c.name, c.type, 1.0, "").width)
            }
        }
        val payload = ByteArrayOutputStream().apply {
            write(0x30 or (if (key) 2 else 0))              // stride 4 = 10 Hz
            le(k * 4L, 4); le(k * 100L, 4); le(bitmap, 8)
            write(values.toByteArray())
        }.toByteArray()
        val body = byteArrayOf(payload.size.toByte()) + payload
        val frame = ByteArrayOutputStream().apply {
            write(0xA5); write(0x5A); write(body); le(crc16(body).toLong(), 2)
        }.toByteArray()

        if (k % 70 == 50) return ByteArray(0)                // lost
        if (k % 50 == 37) frame[22] = (frame[22].toInt() xor 0x10).toByte()   // damaged
        return when {
            k % 100 == 5 -> "!DEMO,$k\n".toByteArray() + frame
            k % 10 == 3 || k % 10 == 8 -> frame + sectors(t)
            k % 10 == 1 -> frame + (if (t >= 5) "!TRACK,0,Laguna Seca\n" else "!TRACK,255,\n").toByteArray()
            else -> frame
        }
    }

    /** Laps of 88 s, split at 30 and 62 s; from the second lap on there is a previous one. */
    private fun sectors(t: Double): ByteArray {
        val lap = t % 88
        val running = if (lap < 30) 0 else if (lap < 62) 1 else 2
        val again = t >= 88
        val times = listOf(30000, 32000, 26000).mapIndexed { i, ms -> if (again || i < running) ms else 0 }
        val marks = listOf(2, 0, 1).mapIndexed { i, m -> if (times[i] > 0) m else 0 }
        val body = "!SECT,$running,30400,31700,26000,${times.joinToString(",")},${marks.joinToString(",")},88100," +
            if (again) "88000,88000" else "0,0"
        return "$body*${"%04X".format(crc16(body.toByteArray()))}\n".toByteArray()
    }

    private fun ByteArrayOutputStream.le(v: Long, n: Int) = repeat(n) { write((v ushr (8 * it)).toInt() and 0xFF) }
    private fun ByteArrayOutputStream.write(b: ByteArray) = write(b, 0, b.size)
}
