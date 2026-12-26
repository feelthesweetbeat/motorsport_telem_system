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

    Rig().feed(EXAMPLE.copyOfRange(9, EXAMPLE.size), schemaText(), EXAMPLE).run {
        check("joined mid-frame: schema still read", Triple(s.schema?.channels?.size, frames.size, text.size), Triple(42, 1, 0))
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
    Rig().feed("!TRACK,2,Laguna Seca\r\n".toByteArray()).run {
        check("track name", s.track to text.size, (2 to "Laguna Seca") to 0)
        feed("!TRACK,255,\r\n".toByteArray())
        check("no track yet", s.track, 255 to "")
        s.linkReset()
        check("track forgotten with the link", s.track, null)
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

    // The driver readout, against what updateHud() would show.
    val names = listOf("calHold", "raceFlag", "pitRequested", "pitSpeed", "speedMph", "fixQual",
        "lapCount", "lastLap", "deltaBest", "deltaValid", "accelWait")
    val sch = Schema(names.mapIndexed { i, n -> Channel(i, n, 4, 1.0, "") }, null)
    val base = mapOf("calHold" to 0.0, "raceFlag" to 71.0, "pitRequested" to 0.0, "pitSpeed" to 45.0,
        "speedMph" to 88.9, "fixQual" to 1.0, "lapCount" to 3.0, "lastLap" to 79.917,
        "deltaBest" to 0.4, "deltaValid" to 1.0, "accelWait" to 0.0)
    fun show(label: String, vararg change: Pair<String, Double>, blink: Boolean = false, stale: Boolean = false) =
        DriverView.lines(sch, base + change, stale, blink).toMap()[label]
    check("dash cal", show("CAL", "calHold" to 5.0) to show("CAL"), "HOLD STILL  5/8 to go" to "done")
    check("dash green, yellow", show("FLAG") to show("FLAG", "raceFlag" to 89.0, blink = true), "GREEN" to "YELLOW")
    check("dash red flashes", show("FLAG", "raceFlag" to 82.0) to show("FLAG", "raceFlag" to 82.0, blink = true), "RED" to "*** RED ***")
    check("dash speed", show("SPEED"), "88 mph")
    check("dash speed floor", show("SPEED", "speedMph" to 2.87), "0 mph")
    check("dash speed without a fix", show("SPEED", "fixQual" to 0.0), "0 mph  (no GPS fix)")
    check("dash no pit call, limit hidden", show("PIT"), "-")
    check("dash pit under limit", show("PIT", "pitRequested" to 1.0, "speedMph" to 45.0, blink = true), "PIT NOW  45 mph")
    check("dash pit over limit", show("PIT", "pitRequested" to 1.0, "speedMph" to 45.1, blink = true), "PIT NOW  45 mph  TOO FAST")
    check("dash limit steady while over", show("PIT", "pitRequested" to 1.0), "PIT NOW  45 mph")
    check("dash pit, no limit", show("PIT", "pitRequested" to 1.0, "pitSpeed" to 0.0, blink = true), "*** PIT NOW ***")
    check("dash last lap", show("LAST LAP") to show("LAST LAP", "lastLap" to 0.0), "1:19.9" to "-")
    check("dash lap time rounds up a minute", DriverView.lapTime(59.96), "1:00.0")
    check("dash delta", listOf(0.4, -0.5, 3.24).map { show("DELTA", "deltaBest" to it) },
        listOf("+0.4 s  on pace", "-0.5 s  AHEAD", "+3.2 s  BEHIND"))
    check("dash delta not valid", show("DELTA", "deltaValid" to 0.0), "-")
    check("dash accel", show("ACCEL") to show("ACCEL", "accelWait" to 37.0), "in use" to "GPS only, 37% to go")
    check("dash stale shows nothing", DriverView.lines(sch, base, true, true).map { it.second }.toSet(), setOf("-"))
    check("dash old firmware says so",
        DriverView.lines(Schema(sch.channels.filter { it.name != "lastLap" }, null), base, false, false).toMap()["LAST LAP"],
        "not sent by this car")

    // The driving screen.
    fun dash(vararg change: Pair<String, Double>, stale: Boolean = false) = Dash.of(sch, base + change, stale)
    check("bar: slower goes left, faster right, clamped at 4 s",
        listOf(2.0, -1.0, 0.0, 4.0, 9.0, -9.0).map { dash("deltaBest" to it).bar + 0.0 }, listOf(-0.5, 0.25, 0.0, -1.0, -1.0, 1.0))
    check("bar text keeps the true value", listOf(9.04, -1.26, -0.04).map { dash("deltaBest" to it).deltaText },
        listOf("+9.0", "-1.3", "0.0"))
    check("bar empty until delta is valid", dash("deltaValid" to 0.0).run { deltaText to delta }, null to null)
    check("screen flags", listOf(71.0, 89.0, 82.0, 0.0).map { dash("raceFlag" to it).flag }, listOf('G', 'Y', 'R', null))
    check("screen pit: no call", dash().run { Triple(pitCalled, pitLimit, tooFast) }, Triple(false, 0, false))
    check("screen pit: at the limit", dash("pitRequested" to 1.0, "speedMph" to 45.0).run { Triple(pitCalled, pitLimit, tooFast) },
        Triple(true, 45, false))
    check("screen pit: over it", dash("pitRequested" to 1.0, "speedMph" to 45.1).tooFast, true)
    check("screen pit: no limit given", dash("pitRequested" to 1.0, "pitSpeed" to 0.0).run { pitLimit to tooFast }, 0 to false)
    check("screen lap number", dash().lap to dash("lapCount" to 0.0).lap, 3 to 0)
    check("screen last lap", dash().lastLap to dash("lastLap" to 0.0).lastLap, "1:19.9" to null)
    check("screen cal", dash("calHold" to 5.0).calLeft to dash().calLeft, 5 to 0)
    check("screen stale is all blank",
        dash("pitRequested" to 1.0, stale = true).run { listOf(calLeft, accelWait, flag, pitCalled, lap, lastLap, delta, deltaText) }.toSet(),
        setOf(null))
    check("screen stale: no pit warning", dash("pitRequested" to 1.0, stale = true).tooFast, false)

    val tsch = Schema(listOf(Channel(0, "trackId", 0, 1.0, "")), null)
    fun track(id: Double, t: Pair<Int, String>?, stale: Boolean = false) = Dash.of(tsch, mapOf("trackId" to id), stale, t).track
    check("screen track", track(2.0, 2 to "Laguna Seca"), "Laguna Seca")
    check("screen track: none yet, name of another, no name, stale",
        listOf(track(255.0, 255 to ""), track(1.0, 2 to "Laguna Seca"), track(2.0, null), track(2.0, 2 to "Laguna Seca", true)).toSet(),
        setOf(null))

    // Sector table. Lap so far 40 s: S1 done in 30.0 (ref 30.4), S2 running, S3 from the lap before.
    fun sect(body: String) = "$body*${"%04X".format(crc16(body.toByteArray()))}\r\n".toByteArray()
    val good = "!SECT,1,30400,31700,26000,30000,33000,25500,2,0,1,88100,87900,87000"
    val sec = Rig().feed(sect(good)).run { check("sectors not shown as text", text.size, 0); s.sectors }
    check("sectors decoded", sec, Sectors(1, listOf(30.4, 31.7, 26.0), listOf(30.0, 33.0, 25.5), listOf(2, 0, 1), 88.1, 87.9, 87.0))
    Rig().feed(sect(good).also { it[9] = '9'.code.toByte() }, sect("!SECT,1,2,3"), "$good\n".toByteArray()).run {
        check("damaged, short or unchecked sectors refused", s.sectors to text.size, null to 0)
    }
    // The car's own state: what the start screen's buttons go by.
    fun car(vararg b: ByteArray) = Rig().feed(*b).run { s.car to text.size }
    check("car logging", car(sect("!CAR,1,2,/LOGS/TLM045.CSV")), CarState(true, false, 2, "TLM045.CSV") to 0)
    check("car logging stopped", car(sect("!CAR,1,2,/LOGS/TLM045.CSV"), sect("!CAR,2,2,")), CarState(false, true, 2, "") to 0)
    check("car not logging", car(sect("!CAR,0,0,")), CarState(false, false, 0, "") to 0)
    check("damaged, short, unknown or unchecked car state refused",
        car(sect("!CAR,1,2,A.CSV").also { it[5] = '2'.code.toByte() }, sect("!CAR,2"), sect("!CAR,3,0,"), "!CAR,2,0,\n".toByteArray()),
        null to 0)
    check("car state forgotten on reconnect", Rig().feed(sect("!CAR,2,0,")).run { s.linkReset(); s.car }, null)
    val lsch = Schema(listOf(Channel(0, "trackId", 0, 1.0, ""), Channel(1, "lapElapsed", 4, 1.0, "")), null)
    fun lap(elapsed: Double, s: Sectors?, track: Double = 2.0, stale: Boolean = false) =
        Dash.of(lsch, mapOf("trackId" to track, "lapElapsed" to elapsed), stale, null, s)
    fun cells(d: Dash) = d.sectors.map { Triple(it.time, it.mark, it.old) }
    check("sector table", cells(lap(40.0, sec)),
        listOf(Triple("30.0", Dash.Mark.BEAT_REF, false), Triple("10.0", Dash.Mark.NONE, false), Triple("25.5", Dash.Mark.SESSION_BEST, true)))
    check("sector refs", lap(40.0, sec).sectors.map { it.ref }, listOf("30.4", "31.7", "26.0"))
    check("sector neither", cells(lap(70.0, sec?.copy(running = 2)))[1], Triple("33.0", Dash.Mark.NONE, false))
    check("clock ahead of the sectors at the line", cells(lap(0.05, sec?.copy(running = 2)))[2], Triple("25.5", Dash.Mark.SESSION_BEST, true))
    check("sector before it missed", cells(lap(40.0, sec?.copy(times = listOf(null, 33.0, 25.5), marks = listOf(0, 0, 1)))),
        listOf(Triple(null, Dash.Mark.NONE, false), Triple("33.0", Dash.Mark.NONE, true), Triple("25.5", Dash.Mark.SESSION_BEST, true)))
    check("session laps", lap(40.0, sec).run { listOf(bestLap, refLap, optimal, lapNow) }, listOf("1:27.9", "1:28.1", "1:27.0", "0:40.0"))
    check("no lap clock before a track is known", lap(40.0, null, track = 255.0).lapNow, null)
    check("sector table stale is blank", lap(40.0, sec, stale = true).run {
        (sectors.flatMap { listOf(it.ref, it.time) } + listOf(bestLap, refLap, optimal, lapNow)).toSet() }, setOf(null))
    check("demo sectors", Rig().apply { for (k in 0 until 1000) s.feed(demo.tick(k)) }.s.sectors?.optimal, 88.0)

    println(if (failed == 0) "vectors: all passed" else "vectors: $failed FAILED")
    if (failed > 0) exitProcess(1)
}
