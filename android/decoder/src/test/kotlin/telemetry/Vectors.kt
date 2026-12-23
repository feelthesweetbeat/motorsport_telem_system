// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import kotlin.system.exitProcess

// Fixed vectors: the worked example in telemetry-framing.md, and the ways a
// stream goes wrong. Exits 1 if any fails.

private var failed = 0
private fun check(what: String, got: Any?, want: Any?) {
    val ok = got == want
    if (!ok) failed++
    println((if (ok) "ok    " else "FAIL  ") + what + (if (ok) "" else ": got $got, want $want"))
}

private fun hex(s: String) = s.split(" ").map { it.toInt(16).toByte() }.toByteArray()
private fun le(v: Long, n: Int) = ByteArray(n) { (v ushr (8 * it)).toByte() }

private fun frame(flags: Int, seq: Long, bitmap: Long, vararg values: ByteArray): ByteArray {
    var p = byteArrayOf(flags.toByte()) + le(seq, 4) + le(seq * 25, 4) + le(bitmap, 8)
    for (v in values) p += v
    val body = byteArrayOf(p.size.toByte()) + p
    return hex("A5 5A") + body + le(crc16(body).toLong(), 2)
}

private class Rig {
    val frames = ArrayList<Frame>()
    val text = ArrayList<String>()
    val s = TelemetryStream({ frames += it }, { text += it })
    fun feed(vararg parts: ByteArray) = apply { parts.forEach { s.feed(it) } }
}

// 42 channels; 5 and 41 are the two in the worked example, 3 is signed.
private fun schemaText(skip: Int = -1) = buildString {
    append("!SCHEMA,42\n")
    for (i in 0 until 42) if (i != skip) append(when (i) {
        3 -> "!CH,3,longitude,3,10000000.0000,deg\n"
        5 -> "!CH,5,speedMph,2,100.0000,mph\n"
        41 -> "!CH,41,fusedSpeed,2,100.0000,mph\n"
        else -> "!CH,$i,c$i,0,1.0000,\n"
    })
    append("!RADIOMASK,0000020000000028\n!ENDSCHEMA\n")
}.toByteArray()

private val EXAMPLE = hex("A5 5A 15 30 E8 03 00 00 A8 61 00 00 20 00 00 00 00 02 00 00 AB 11 A7 11 15 EB")

fun main() {
    check("crc check value", crc16("123456789".toByteArray()), 0x29B1)

    Rig().feed(schemaText(), EXAMPLE).run {
        check("schema channels", s.schema?.channels?.size, 42)
        check("schema on radio", s.schema?.radioCount, 3)
        val f = frames.single()
        check("example seq, uptime", f.seq to f.uptimeMs, 1000L to 25000L)
        check("example flags", Triple(f.stride, f.key, f.replay), Triple(4, false, false))
        check("example values", f.values, mapOf("speedMph" to 45.23, "fusedSpeed" to 45.19))
    }
    Rig().feed(schemaText() + EXAMPLE).run {
        check("frame right behind schema in one read", frames.size, 1)
    }
    Rig().feed(EXAMPLE, schemaText()).run {
        check("frame before schema is skipped", frames.size to s.undecoded, 0 to 1L)
    }

    val wrong = EXAMPLE.copyOf().also { it[20] = 0 }
    Rig().feed(schemaText(), wrong, EXAMPLE).run {
        check("bad CRC rejected, next frame kept", frames.size to s.crcRejects, 1 to 1L)
    }
    Rig().feed(schemaText(), hex("A5 5A 18"), EXAMPLE).run {
        check("false sync just before a frame", frames.size to s.crcRejects, 1 to 1L)
    }
    for (cut in 1 until EXAMPLE.size) {
        val r = Rig().feed(schemaText(), EXAMPLE.copyOfRange(0, cut), EXAMPLE.copyOfRange(cut, EXAMPLE.size))
        if (r.frames.size != 1 || r.s.crcRejects != 0L) check("split at byte $cut", r.frames.size, 1)
    }
    check("split at every byte", failed, 0)

    Rig().feed("!GPS,1\n!AC".toByteArray(), EXAMPLE, "K,G\r\n".toByteArray()).run {
        check("text around and across a frame", text, listOf("!GPS,1", "!ACK,G"))
    }
    Rig().feed(schemaText(skip = 7), EXAMPLE).run {
        check("schema with a lost line refused", Triple(s.schema, s.badSchemas, frames.size), Triple(null, 1L, 0))
    }

    val speed = 1L shl 5; val lon = 1L shl 3
    Rig().feed(schemaText(),
        frame(0x32, 1000, lon or speed, le(-1183000000, 4), le(100, 2)),
        frame(0x30, 1004, speed, le(200, 2)),
        frame(0x33, 996, speed, le(9900, 2)),
        frame(0x30, 1012, 0)).run {
        check("signed value", frames[0].values["longitude"], -118.3)
        check("keyframe flag", frames[0].key, true)
        check("on-change merge", frames[1].values, mapOf("longitude" to -118.3, "speedMph" to 2.0))
        check("replay stands alone", frames[2].replay to frames[2].values, true to mapOf("speedMph" to 99.0))
        check("replay not merged into live", frames[3].values["speedMph"], 2.0)
        check("missed: 1008 only", s.missed, 1L)
    }
    Rig().feed(schemaText(), frame(0x00, 101, 0), frame(0x30, 104, 0)).run {
        check("rate change is no gap", s.missed, 0L)
    }
    Rig().feed(schemaText(), frame(0x30, 50000, 0), frame(0x30, 4, 0), frame(0x30, 8, 0)).run {
        check("car restart is no gap", s.missed, 0L)
    }
    Rig().feed(schemaText(), frame(0x30, 4, speed, le(100, 2)),
        frame(0x30, 8, speed or (1L shl 41), le(700, 2)),          // too short
        frame(0x30, 8, speed, le(700, 2), le(1, 1)),               // too long
        frame(0x30, 8, 1L shl 60, le(1, 1)),                       // unknown id
        frame(0x30, 12, 0)).run {
        check("frames that do not fit the schema", s.schemaRejects to frames.size, 3L to 2)
        check("and leave the state alone", frames[1].values["speedMph"], 1.0)
    }

    val demo = DemoStream()
    Rig().feed(demo.schema).run {
        for (k in 0 until 700) s.feed(demo.tick(k))
        // 14 damaged and 10 left out, so 24 missed.
        check("demo: frames, damaged, missed", Triple(frames.size, s.crcRejects, s.missed), Triple(676, 14L, 24L))
        check("demo: fits its schema", s.schemaRejects, 0L)
        check("demo: channels shown", frames.last().values.size, s.schema?.radioCount)
    }

    println(if (failed == 0) "vectors: all passed" else "vectors: $failed FAILED")
    if (failed > 0) exitProcess(1)
}
