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

/** A 2000 m square lap near Laguna Seca, driven round at a steady speed with 20 fixes a second. */
private class LapDrive {
    val mLat = metresPerDegree(36.58).first; val mLon = metresPerDegree(36.58).second
    fun xy(s: Double): Pair<Double, Double> {
        val d = ((s % 2000) + 2000) % 2000
        return when { d < 500 -> 0.0 to d; d < 1000 -> d - 500 to 500.0; d < 1500 -> 500.0 to 1500 - d; else -> 2000 - d to 0.0 }
    }
    fun trk(name: String, back: Boolean = false, crc: Int? = null): String {
        val p = List(400) { xy(if (back) -it * 5.0 else it * 5.0) }.let { l -> l.map { (it.first * 10).toInt() } to l.map { (it.second * 10).toInt() } }
        val all = p.first + p.second
        val c = crc ?: crc16(ByteArray(all.size * 2) { (all[it / 2] shr (8 * (it % 2))).toByte() })
        // The line is 100 m along the first side.
        return "# test\nVENUE $name\nORIGIN 36.58 -121.75\nSPACING 5\nLENGTH 2000\nPOINTS 400\nWINDOW 8\n" +
            "LINE ${36.58 + 100 / mLat} -121.75 ${if (back) 180 else 0} 20\nSECTORS 600 1300\nCRC ${c.toString(16)}\nXY\n" +
            p.first.zip(p.second).joinToString("\n") { "${it.first} ${it.second}" } + "\n"
    }
    val tracks = listOf(TrackFile.parse("SQUARE.TRK", trk("square")), TrackFile.parse("SQUAREV.TRK", trk("square_rev", true)))
    val done = ArrayList<LapDone>()
    val refs = ArrayList<RefLap>()
    fun engine(r: Map<String, RefLap> = emptyMap()) = LapEngine(tracks, r, { refs += it }, { done += it })
    var e = engine()
    var ms = 1000L
    var s = 0.0

    fun fix(mps: Double, aside: Double = 0.0) {
        val (x, y) = xy(s)
        e.fix(ms, Fix(36.58 + y / mLat, -121.75 + (x + aside) / mLon, mps / 0.44704))
        ms += 50
    }
    /** Drives [metres] at [mps] m/s; backwards if negative. */
    fun go(metres: Double, mps: Double) { val end = s + metres; while (if (metres > 0) s < end - 1e-6 else s > end + 1e-6) { s += mps * 0.05; fix(kotlin.math.abs(mps)) } }
}

private fun lapEngine() {
    fun bad(text: String) = try { TrackFile.parse("X.TRK", text); "read" } catch (e: TrackFile.Companion.Bad) { e.message }
    LapDrive().run {
        check("track file: read", tracks[0].run { listOf(name, length, sectors) }, listOf("square", 2000.0, 600.0 to 1300.0))
        check("track file: CRC", bad(trk("x", crc = 0x1234)), "damaged: its CRC does not match")
        check("track file: cut short", bad(trk("x").trim().substringBeforeLast("\n")), "399 points, not 400")
        check("track file: no line", bad(trk("x").replace("LINE", "LIME")), "no usable LINE")

        check("laps: nothing yet", e.view().run { listOf(track, lap, elapsed, delta) }, listOf(null, 0, null, null))
        go(200.0, 40.0)
        check("laps: track found at the line", e.view().run { listOf(track, elapsed, sectors.run { this!!.running }) }, listOf("square", 2.5, 0))
        go(2000.0, 40.0)
        check("laps: one lap", done.map { listOf(it.number, it.ms, it.sectors.toList(), it.record) }, listOf(listOf(1, 50000L, listOf(15000L, 17500L, 17500L), true)))
        check("laps: it became the reference", refs.map { it.track to it.lapMs }, listOf("square" to 50000L))
        val csv = refs[0].toCsv()
        check("reference: read back", RefLap.parse(csv)?.run { listOf(track, lapMs, sectors, points.contentEquals(refs[0].points)) }, listOf("square", 50000L, 600.0 to 1300.0, true))
        check("reference: a changed digit", RefLap.parse(csv.replace("\n1000,2", "\n1000,1")), null)
        check("reference: that digit was there", "\n1000,2" in csv, true)
        check("reference: cut short", RefLap.parse(csv.dropLast(30)), null)
        check("reference: file name", RefLap.fileFor("LAGSECCW.TRK"), "LAGSECCW_refLap.csv")
        go(1000.0, 50.0)
        val v = e.view()
        check("laps: faster than the reference", Math.round(v.delta!! * 10) / 10.0, -5.0)
        check("laps: sector 1 beat it", v.sectors!!.run { listOf(running, times[0], marks[0], refLap) }, listOf(1, 12.5, 2, 50.0))
        go(1000.0, 50.0)
        check("laps: new reference", refs.size to done.size, 2 to 2)
        go(1850.0, 40.0); go(44.0, 4.0)
        for (i in 0 until 2000) { s = 6100 - 5 * kotlin.math.cos(i / 7.0); fix(0.2) }      // parked on the line, position wandering
        check("laps: parked on the line counts once, and is no record", done.size to done.last().record, 3 to false)
        e.newSession()
        check("laps: new session clears the bests", e.view().sectors!!.run { listOf(best, optimal, running, refLap) }, listOf(null, null, null, 40.5))
        go(4000.0, 40.0)
        check("laps: the next lap counts towards it", e.view().sectors!!.best, 50.0)
        ms -= 1_000_000
        go(2000.0, 40.0)
        check("laps: clock gone back starts over", done.size, 5)
    }
    LapDrive().run {
        s = 600.0
        go(-1000.0, -40.0)
        check("laps: the other way round is the other track", e.view().track, "square_rev")
    }
    LapDrive().run {
        e = engine(mapOf("square" to RefLap("square", 30000, IntArray(200) { (it + 1) * 15 }, null)))
        go(2200.0, 40.0)
        check("laps: a slower lap leaves the reference", listOf(done.size, refs.size, e.view().sectors!!.refLap), listOf(1, 0, 30.0))
        val b = java.nio.ByteBuffer.allocate(44).order(java.nio.ByteOrder.LITTLE_ENDIAN)
        b.putInt(0x424C3035).put("square".toByteArray().copyOf(20)).putInt(77076).putShort(2).putShort(0).putFloat(5f).putFloat(9f).putShort(100).putShort(200)
        check("reference: the car's file", RefLap.parseCar(b.array())?.run { listOf(track, lapMs, points.toList(), sectors) }, listOf("square", 77076L, listOf(100, 200), 5.0 to 9.0))
    }
    ArrayList<Pair<Long, Fix>>().let { got ->
        // Round a 100 m circle at 20 m/s with a fix a second.
        val c = FixCurve { ms, f -> got += ms to f }
        val (mLat, mLon) = metresPerDegree(36.58)
        fun at(s: Double) = 36.58 + 100 * kotlin.math.sin(s / 5) / mLat to -121.75 + 100 * kotlin.math.cos(s / 5) / mLon
        for (i in 0..5) at(i.toDouble()).let { (la, lo) -> c.fix(i * 1000L, la, lo, 20.0, -Math.toDegrees(i / 5.0), 5.0) }
        val worst = got.maxOf { (ms, f) -> at(ms / 1000.0).let { (la, lo) -> Math.hypot((f.lat - la) * mLat, (f.lon - lo) * mLon) } }
        check("slow gps: 20 points a second between fixes", got.map { it.first }, (0..100).map { it * 50L })
        check("slow gps: on the circle within 1 cm", worst < 0.01, true)
        check("slow gps: speed", got.all { kotlin.math.abs(it.second.mph * 0.44704 - 20) < 1e-9 }, true)
        c.fix(5100, 40.0, -121.75, 20.0, 0.0, 60.0)
        c.fix(9000, 36.58, -121.75, 1.0, null, 5.0)
        check("slow gps: a poor fix is left out, a gap is not filled", got.drop(101).map { it.first }, listOf(9000L))
        c.fix(10000, 36.58 + 1 / mLat, -121.75, 1.0, 90.0, 5.0)
        check("slow gps: straight at a crawl", got.last().second.lon to got.size, -121.75 to 122)
    }
    val laps = LapView("square", 4, 50.0, 12.0, 1.0, -0.4, null)
    val d = Dash.of(null, emptyMap(), true, laps = laps)
    check("dash: laps from the phone", listOf(d.track, d.lap, d.lastLap, d.lapNow, d.deltaText), listOf("square", 4, "0:50.0", "0:12.0", "-0.4"))
    check("dash: phone laps unknown are blank", Dash.of(null, emptyMap(), true, laps = LapView.NONE).run { listOf(track, lap, lastLap, lapNow, delta) }, List(5) { null })
}

/**
 * Laps of a circle, 2000 m round, with everything wrong that [Ins] is to find: biases, scales, an odd
 * mounting, and a parking place on a slope. One exact fix a second, which arrives 0.2 s late.
 */
private fun ins() {
    val r = 1000 / kotlin.math.PI
    val (mLat, mLon) = metresPerDegree(36.58)
    fun xy(s: Double) = r * kotlin.math.cos(s / r) to r * kotlin.math.sin(s / r)
    val p = List(400) { xy(it * 5.0) }.let { l -> l.map { Math.round(it.first * 10).toInt() } + l.map { Math.round(it.second * 10).toInt() } }
    val crc = crc16(ByteArray(p.size * 2) { (p[it / 2] shr (8 * (it % 2))).toByte() })
    // The line is a quarter of the way round, where the car heads west.
    val trk = "# test\nVENUE circle\nORIGIN 36.58 -121.75\nSPACING 5\nLENGTH 2000\nPOINTS 400\nWINDOW 8\n" +
        "LINE ${36.58 + r / mLat} -121.75 270 20\nSECTORS 600 1300\nCRC ${crc.toString(16)}\nXY\n" + (0 until 400).joinToString("\n") { "${p[it]} ${p[it + 400]}" } + "\n"
    val track = TrackFile.parse("CIRCLE.TRK", trk)

    val m = PhoneDrive()
    val cal = PhoneCal()
    val laps = ArrayList<Pair<Double, LapDone>>(); val byFixes = ArrayList<Pair<Double, LapDone>>()
    var t = 0.0; var best = 0L
    var motions = 0; var offPlace = 0.0; var offTurn = 0.0; var offAcc = 0.0
    var s = 0.0; var v = 0.0
    val timer = PhoneTimer(listOf(track), onRef = { best = it.lapMs }, onLap = { laps += t to it }, onCheck = { byFixes += t to it }, onMotion = { q ->
        if (t > 120) {
            val (x, y) = xy(s); fun turn(a: Double, b: Double) = kotlin.math.abs((a - b + 540).mod(360.0) - 180)
            val course = Math.toDegrees(-s / r).mod(360.0)
            motions++
            offPlace = maxOf(offPlace, Math.hypot((q.lat!! - 36.58) * mLat - y, (q.lon!! + 121.75) * mLon - x), kotlin.math.abs(q.speedMps!! - v), kotlin.math.abs(q.climbMps!!))
            offTurn = maxOf(offTurn, turn(q.course!!, course), turn(q.heading!!, course), maxOf(kotlin.math.abs(q.roll!!), kotlin.math.abs(q.pitch!!), kotlin.math.abs(q.yawRate!! - Math.toDegrees(v / r)), kotlin.math.abs(q.rollRate!!), kotlin.math.abs(q.pitchRate!!)))
            offAcc = maxOf(offAcc, kotlin.math.abs(q.accForward!! - 2.5 * kotlin.math.cos(t / 3)), kotlin.math.abs(q.accLeft!! - v * v / r), kotlin.math.abs(q.accUp!!))
        }
    })
    // The same drive without a gyro, and with one that stops half way.
    val without = ArrayList<LapDone>(); val fixesOnly = PhoneTimer(listOf(track), onLap = { without += it })
    val stopped = ArrayList<LapDone>(); val stops = PhoneTimer(listOf(track), onLap = { stopped += it })
    var worst = 0.0
    val past = ArrayDeque<DoubleArray>()
    val ins = Ins { ms, f ->
        val (x, y) = xy(s)
        if (t > 120) worst = maxOf(worst, Math.hypot((f.lat - 36.58) * mLat - y, (f.lon + 121.75) * mLon - x))
        check(kotlin.math.abs(ms / 1000.0 - t) < 0.02)
    }
    val aBias = doubleArrayOf(0.10, -0.08, 0.12); val gBias = doubleArrayOf(0.020, -0.010, 0.015)
    val aScale = doubleArrayOf(1.004, 0.997, 1.003); val gScale = doubleArrayOf(0.995, 1.004, 1.005)
    val crossings = ArrayList<Double>()
    var shownAt: Double? = null
    var slope = 0.05
    while (t < 330) {
        t += 0.01
        val a = if (t < 8) 0.0 else if (v < 25 && t < 20) 3.0 else 2.5 * kotlin.math.cos(t / 3)
        if (t > 8 && slope > 0) slope = maxOf(0.0, slope - 0.0002)        // the slope runs out as it drives off
        val s0 = s
        s += v * 0.01 + a * 0.00005; v += a * 0.01
        if ((s0 - 500).mod(2000.0) > 1900 && (s - 500).mod(2000.0) < 100) crossings += t
        // Nose up by the slope: the car's axes against gravity, and the turning that takes.
        val g = 9.80
        val pitch = if (t > 8 && slope > 0) 0.02 else 0.0                 // rad/s, nose coming down
        val f = DoubleArray(3) { a * m.fwd[it] + v * v / r * m.left[it] + g * (kotlin.math.cos(slope) * m.up[it] + kotlin.math.sin(slope) * m.fwd[it]) }
        val w = DoubleArray(3) { v / r * m.up[it] + pitch * m.left[it] }
        val ns = Math.round(t * 1e9)
        val fx = DoubleArray(3) { f[it] * aScale[it] + aBias[it] }; val wx = DoubleArray(3) { w[it] * gScale[it] + gBias[it] }
        cal.accel(ns, fx[0], fx[1], fx[2]); cal.gyro(ns, wx[0], wx[1], wx[2])
        ins.rest(cal.rest); ins.accel(ns, fx[0], fx[1], fx[2]); ins.gyro(ns, wx[0], wx[1], wx[2])
        timer.accel(ns, fx[0], fx[1], fx[2]); timer.gyro(ns, wx[0], wx[1], wx[2], cal.rest)
        if (t < 170) { stops.accel(ns, fx[0], fx[1], fx[2]); stops.gyro(ns, wx[0], wx[1], wx[2], cal.rest) }
        if (Math.round(t * 100) % 100 == 0L) past.addLast(doubleArrayOf(t, s, v))
        if (past.isNotEmpty() && t - past.first()[0] > 0.195) {
            val (at, sf, vf) = past.removeFirst()
            val (x, y) = xy(sf)
            val course = Math.toDegrees(-sf / r).mod(360.0)
            cal.fix(Math.round(at * 1e9), vf)
            ins.fix(Math.round(at * 1e9), 36.58 + y / mLat, -121.75 + x / mLon, 100.0, vf, course.takeIf { vf > 1 }, 4.0)
            for (x3 in listOf(timer, fixesOnly, stops)) x3.fix(Math.round(at * 1e9), 36.58 + y / mLat, -121.75 + x / mLon, 100.0, vf, course.takeIf { vf > 1 }, 4.0)
        }
        if (shownAt == null && crossings.size == 3 && timer.view(ns / 1_000_000).lap == 2) shownAt = t
    }
    println("    ins: off by %.2f m at most, gyro bias off by %.5f rad/s".format(worst, (0..2).maxOf { kotlin.math.abs(ins.sensorErrors[3 + it] - gBias[it]) }) +
        ", laps off by ${laps.zip(crossings.zipWithNext { a, b -> b - a }).map { (l, tr) -> Math.round(l.second.ms - tr * 1000) }} ms")
    check("ins: running, never lost", ins.phase to ins.reopened, Ins.Phase.RUNNING to 0)
    check("ins: within 1 m between fixes", worst < 1.0, true)
    // Always turning left at much the same rate, a scale error and a bias look alike.
    check("ins: gyro bias within 0.06 deg/s", (0..2).all { kotlin.math.abs(ins.sensorErrors[3 + it] - gBias[it]) < 0.001 }, true)
    println("    motion: off by %.2f m or m/s, %.2f deg, %.3f m/s2 at most in %d".format(offPlace, offTurn, offAcc, motions))
    check("motion: place, angles and accelerations in the car's axes", listOf(motions in 20_990..21_010, offPlace < 1, offTurn < 1.5, offAcc < 0.3), List(4) { true })
    val truth = crossings.zipWithNext { a, b -> (b - a) * 1000 }
    fun off(l: List<LapDone>) = l.zip(truth).maxOf { (a, b) -> kotlin.math.abs(a.ms - b) }
    check("timer: every lap counted, by the filter, the fixes, without a gyro and when it stops",
        listOf(laps.size, byFixes.size, without.size, stopped.size), List(4) { truth.size })
    check("timer: laps within 40 ms", off(laps.map { it.second }) < 40, true)
    check("timer: laps by the fixes within 15 ms", off(byFixes.map { it.second }) < 15, true)
    check("timer: a lap is there at the line, the one by the fixes within 1.3 s",
        laps.zip(byFixes).zip(crossings.drop(1)).all { (l, c) -> l.first.first - c < 0.12 && l.second.first - c < 1.3 }, true)
    check("timer: the dash has the lap at once", shownAt!! - crossings[2] < 0.12, true)
    val e = timer.view(Math.round(t * 1000))
    check("timer: the filter's lap stays, and is the reference", listOf(e.lastLap, best), listOf(laps.last().second.ms / 1000.0, laps.filter { it.second.record }.minOf { it.second.ms }))
    check("timer: without a gyro, the laps by the fixes", without.map { it.ms }, byFixes.map { it.second.ms })
    check("timer: the gyro stops, the laps go on", off(stopped) < 40, true)
    // The car sends positions: they count, and the phone's do not show.
    timer.carFix(Math.round(t * 1000) + 10, Fix(36.58, -121.75, 50.0), null)
    check("timer: the car's positions come first", timer.view(Math.round(t * 1000) + 10).lap, laps.size)
    timer.forget()
    check("timer: a moved phone finds itself again", timer.live, false)
    // Without GPS the accelerations go on, a hit from below with them; the place does not.
    val blind = ArrayList<Motion>(); ins.onMotion = { blind += it }
    for (i in 1..700) {
        t += 0.01
        val ns = Math.round(t * 1e9); val hit = if (i == 690) 20.0 else 0.0
        val f = DoubleArray(3) { ((9.80 + hit) * m.up[it]) * aScale[it] + aBias[it] }
        ins.accel(ns, f[0], f[1], f[2]); ins.gyro(ns, gBias[0], gBias[1], gBias[2])
    }
    check("motion: a curb after 5 s without GPS", listOf(blind.size, blind.count { (it.accUp ?: 0.0) in 19.5..20.5 }, blind[100].lat != null, blind.last().lat), listOf(700, 1, true, null))
}

/** [SensorMeans]: vibration is kept out, the integral is right up to the stamp, whatever the phone's timing. */
private fun means() {
    /** Both sensors read [wave]; the accelerometer [late] ns after the gyro. Stamps and what came out. */
    fun run(hz: Double, late: Long = 0, seconds: Double = 4.0, skip: (Double) -> Boolean = { false }, wave: (Double) -> Double): List<Triple<Long, Double, Double>> {
        val got = ArrayList<Triple<Long, Double, Double>>()
        val m = SensorMeans { ns, a, w -> got += Triple(ns, a[0], w[0]) }
        val step = (1e9 / hz).toLong()
        val all = (0L until (seconds * hz).toLong()).flatMap { listOf(Triple(it * step, 1, 'W'), Triple(it * step + late, 0, 'A')) }
        for ((ns, _, k) in all.sortedWith(compareBy({ it.first }, { it.second }))) {
            if (skip(ns / 1e9)) continue
            val x = wave(ns / 1e9)
            if (k == 'A') m.accel(ns, x, 0.0, 0.0) else m.gyro(ns, x, 0.0, 0.0)
        }
        return got
    }
    fun tone(f: Double) = { t: Double -> kotlin.math.sin(2 * kotlin.math.PI * f * t + 0.7) }
    fun size(l: List<Triple<Long, Double, Double>>) = l.maxOf { maxOf(kotlin.math.abs(it.second), kotlin.math.abs(it.third)) }
    println("    means: at 200 Hz lets through " + listOf(5, 10, 20, 50, 75, 90, 97).joinToString { f -> "%d Hz %.3f".format(f, size(run(200.0, wave = tone(f.toDouble())))) })
    check("means: 90 Hz and up is a fortieth or less", listOf(90.0, 95.0, 99.0).all { size(run(200.0, wave = tone(it))) <= 0.025 }, true)
    check("means: 10 Hz passes", size(run(200.0, wave = tone(10.0))) > 0.96, true)
    check("means: about 100 a second from 100, 198.5, 200, 400 and 500 Hz",
        listOf(100.0, 198.5, 200.0, 400.0, 500.0).map { hz -> run(hz) { 1.0 }.let { Math.round((it.size - 1) / ((it.last().first - it.first().first) / 1e9)) } }.all { it in 98..101 }, true)
    // A ramp's mean over a stretch is its value half way: no delay, also when the sensors take turns.
    for ((late, hz) in listOf(0L to 200.0, 1_700_000L to 200.0, 4_900_000L to 198.5, 3_000_000L to 100.0)) {
        val l = run(hz, late) { 3 * it }
        check("means: no delay, accelerometer $late ns later at $hz Hz", l.size > 380 && l.zipWithNext().all { (a, b) ->
            val mid = 3 * (a.first + b.first) / 2e9
            kotlin.math.abs(b.second - mid) < 1e-6 && kotlin.math.abs(b.third - mid) < 1e-6
        }, true)
    }
    // Half a second missing is bridged; three seconds are not, and it goes on after them.
    val short = run(200.0, skip = { it in 1.0..1.5 }) { 2.0 }; val long = run(200.0, seconds = 8.0, skip = { it in 1.0..4.0 }) { 2.0 }
    check("means: after a gap", listOf(short, long).all { l -> l.all { kotlin.math.abs(it.second - 2) < 1e-9 && kotlin.math.abs(it.third - 2) < 1e-9 } } &&
        long.last().first > 7_900_000_000 && long.zipWithNext { a, b -> b.first - a.first }.max() > 3_000_000_000, true)
}

/** A phone whose fixes are 0.2 s later than it says and whose sensors shake: [Ins] has to find that out. */
private fun tuning() {
    val r = 1000 / kotlin.math.PI
    val (mLat, mLon) = metresPerDegree(36.58)
    /** One drive; how far out the position was between fixes, on average, after the first two minutes. */
    fun drive(tune: Tuning, minutes: Int, badHeight: Boolean = false, seed: Long = 1): Pair<Ins, Double> {
        val dice = java.util.Random(seed)
        val m = PhoneDrive(); val cal = PhoneCal()
        var t = 0.0; var s = 0.0; var v = 0.0; var sum = 0.0; var n = 0
        val places = ArrayDeque<DoubleArray>()
        val ins = Ins(tune) { ms, f ->
            // It speaks of the time [ms] on the GPS's clock, which is 0.2 s ahead.
            val at = s + v * (ms / 1000.0 - 0.2 - t)
            if (t > 120) { sum += Math.hypot((f.lat - 36.58) * mLat - r * kotlin.math.sin(at / r), (f.lon + 121.75) * mLon - r * kotlin.math.cos(at / r)); n++ }
        }
        while (t < minutes * 60) {
            t += 0.01
            val a = if (t < 8) 0.0 else if (v < 25 && t < 20) 3.0 else 2.5 * kotlin.math.cos(t / 3)
            s += v * 0.01 + a * 0.00005; v += a * 0.01
            // Where it was 0.2 s ago is what this phone's clock says of now.
            places.addLast(doubleArrayOf(r * kotlin.math.cos(s / r), r * kotlin.math.sin(s / r), v, s))
            if (places.size > 21) places.removeFirst()
            val ns = Math.round(t * 1e9)
            val shake = if (v > 0) 1.0 else 0.0
            val f = DoubleArray(3) { a * m.fwd[it] + v * v / r * m.left[it] + 9.80 * m.up[it] + shake * dice.nextGaussian() }
            val w = DoubleArray(3) { v / r * m.up[it] + 0.01 + 0.01 * shake * dice.nextGaussian() }
            cal.accel(ns, f[0], f[1], f[2]); cal.gyro(ns, w[0], w[1], w[2])
            ins.rest(cal.rest); ins.accel(ns, f[0], f[1], f[2]); ins.gyro(ns, w[0], w[1], w[2])
            if (Math.round(t * 100) % 100 == 0L) {
                val (x, y, vf, sf) = places.first()
                val high = if (badHeight && Math.round(t) == 200L) 9720.0 else 100.0
                ins.fix(ns, 36.58 + (y + 0.2 * dice.nextGaussian()) / mLat, -121.75 + (x + 0.2 * dice.nextGaussian()) / mLon, high, maxOf(0.0, vf + 0.05 * dice.nextGaussian()).takeIf { vf > 0 } ?: 0.0,
                    Math.toDegrees(-sf / r).mod(360.0).takeIf { vf > 1 }, 4.0)
            }
        }
        return ins to sum / n
    }
    val learned = Tuning()
    val (ins, _) = drive(learned, 14)
    // One drive says little: by chance it ends anywhere from 0.02 to 0.24, and more driving hardly helps (2027-01-01).
    val lags = (1L..8L).toList().parallelStream().map { k -> Tuning().also { drive(it, 14, seed = k) }.lag }.toList().sorted()
    println("    tuning: fixes 0.2 s late are taken to be " + lags.joinToString(" ") { "%.2f".format(it) })
    check("tuning: fixes 0.2 s late are found to be late", lags.first() > 0 && lags.last() < 0.3 && (lags[3] + lags[4]) / 2 >= 0.06, true)
    check("tuning: never lost while learning", ins.reopened to ins.startedAgain, 0 to 0)
    val kept = Tuning.parse(learned.text)
    check("tuning: kept as text", kept.text, learned.text)
    check("tuning: nonsense is a new phone", listOf(null, "", "2 1 1", learned.text + " 1", learned.text.replaceFirst("1 ", "NaN ")).map { Tuning.parse(it).trials }.toSet(), setOf(0))
    val fresh = drive(Tuning(), 5).second; val again = drive(kept, 5).second
    println("    tuning: lag %.2f s after ${learned.trials} trials; off by %.2f m on a phone not known, %.2f m on a known one".format(learned.lag, fresh, again))
    check("tuning: the next drive begins better", again < fresh, true)
    val spoiled = drive(Tuning(), 5, badHeight = true)
    check("tuning: one spoiled height does no harm", listOf(spoiled.first.reopened, spoiled.first.startedAgain, if (spoiled.second < fresh * 1.2) 0 else 1), listOf(0, 0, 0))
}

/** A drive with the phone mounted any old way, parked on a slope, with one GPS fix a second. */
private class PhoneDrive(val cal: PhoneCal = PhoneCal()) {
    // Forward, left and up in the phone's axes.
    var up = unit(0.3, 0.9, 0.35)
    var fwd = unit(1.0, 0.0, -0.3 / 0.35)           // square to it
    val left get() = cross(up, fwd)
    var ms = 1000L
    var v = 0.0
    fun unit(x: Double, y: Double, z: Double) = kotlin.math.sqrt(x * x + y * y + z * z).let { doubleArrayOf(x / it, y / it, z / it) }
    fun cross(a: DoubleArray, b: DoubleArray) =
        doubleArrayOf(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    /** Calls [at] every 0.1 s. [slope] is gravity's part along forward, from a slope. */
    fun go(seconds: Double, long: (Double) -> Double, yaw: (Double) -> Double, slope: Double = 0.0, at: () -> Unit = {}) {
        for (i in 0 until (seconds * 100).toInt()) {
            val t = i / 100.0
            val a = long(t); val w = yaw(t)
            v = maxOf(0.0, v + a * 0.01)
            ms += 10
            val l = left
            val f = DoubleArray(3) { a * fwd[it] + v * w * l[it] + 9.8 * (up[it] + slope * fwd[it]) }
            cal.accel(ms * 1_000_000, f[0], f[1], f[2])
            cal.gyro(ms * 1_000_000, 0.02 + w * up[0], -0.01 + w * up[1], 0.03 + w * up[2])
            if (ms % 1000 == 0L) cal.fix(ms * 1_000_000 - 200_000_000, v - a * 0.2)
            if (i % 10 == 9) at()
        }
    }
    fun park(s: Double = 6.0, slope: Double = 0.0) = go(s, { 0.0 }, { 0.0 }, slope)
    fun drive(s: Double, at: () -> Unit = {}) =
        go(s, { 3.0 * kotlin.math.sin(it / 3 + 0.5) + (if (it < 5) 3.0 else 0.0) }, { 0.3 * kotlin.math.sin(it / 5) }, at = at)
    fun brake() { while (v > 0) go(0.1, { -5.0 }, { 0.0 }) }
    fun off(a: DoubleArray, b: DoubleArray) = Math.toDegrees(kotlin.math.acos((0..2).sumOf { a[it] * b[it] }.coerceIn(-1.0, 1.0)))
}

private fun phoneCal() {
    PhoneDrive().run {
        go(60.0, { if (it < 1) 1.0 else 0.0 }, { 0.03 })
        check("phone cal: creeping round a bend is not parked", cal.rest, null)
    }
    PhoneDrive().run {
        check("phone cal: to do at first", cal.calHold to cal.accelWait, 8 to 100)
        park(2.6, slope = 0.07)
        check("phone cal: counts down", cal.calHold, 4)
        park(3.0, slope = 0.07)
        check("phone cal: parked for 5 s is enough", cal.calHold to cal.accelWait, 0 to 100)
        drive(30.0)
        check("phone cal: part way", cal.ready to (cal.accelWait in 30..70), false to true)
        drive(150.0)
        val a = cal.axes
        check("phone cal: forward, left, up within 2 deg", a != null && off(a[0], fwd) < 2 && off(a[1], left) < 2 && off(a[2], up) < 2, true)
        cal.take(); v = 20.0; go(0.1, { 4.9 }, { 0.0 })
        check("phone cal: speeding up is forward", cal.take()!!.let { it.first in 0.45..0.55 && it.second in -0.05..0.05 }, true)
        v = 20.0; go(0.1, { 0.0 }, { 0.245 })
        check("phone cal: a left turn is left", cal.take()!!.let { it.first in -0.05..0.05 && it.second in 0.45..0.55 }, true)
        brake(); park()
        check("phone cal: kept at a stop", cal.ready to cal.restarts, true to 0)
        up = unit(-0.8, 0.5, 0.3); fwd = unit(0.5, 0.8, 0.0)
        park(11.0)
        check("phone cal: a remounted phone starts over", listOf(cal.ready, cal.restarts, cal.calHold), listOf(false, 1, 0))
        drive(180.0)
        check("phone cal: and finds forward again", cal.axes?.let { off(it[0], fwd) < 2 && off(it[2], up) < 2 }, true)
    }
    PhoneDrive().run {
        v = 30.0; go(40.0, { 0.0 }, { 0.0 })
        check("phone cal: driving steadily is not parked", listOf(cal.calHold, cal.accelWait, cal.ready), listOf(0, 100, false))
    }
}

fun main() {
    means()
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

    // The g-meter: braking up, a left turn right, 5 s of tail, nothing until calibrated.
    fun gf(ms: Long, long: Double, lat: Double, cal: Double = 0.0, wait: Double? = 0.0, replay: Boolean = false) =
        Frame(ms / 25, ms, replay, false, 4, mapOf("fusedAccLong" to long, "fusedAccLat" to lat, "calHold" to cal) +
            (wait?.let { mapOf("accelWait" to it) } ?: emptyMap()))
    fun meter(vararg f: Frame) = GMeter().apply { f.forEach { add(it) } }.trail
    fun tenths(p: GPoint) = Math.round(p.right * 10) to Math.round(p.up * 10)
    check("g-meter: braking is up", tenths(meter(gf(100, -9.80665, 0.0)).last()), 0L to 10L)
    check("g-meter: a left turn is right", tenths(meter(gf(100, 0.0, 9.80665)).last()), 10L to 0L)
    check("g-meter: not while calibrating, before the accel is used, or on an old car",
        listOf(gf(100, 1.0, 1.0, cal = 3.0), gf(100, 1.0, 1.0, wait = 40.0), gf(100, 1.0, 1.0, wait = null)).map { meter(it).size }, listOf(0, 0, 0))
    check("g-meter: cleared if calibration comes back", meter(gf(100, 1.0, 1.0), gf(200, 1.0, 1.0, wait = 9.0)).size, 0)
    val long = Array(100) { gf(it * 100L, -9.80665, 0.0) }
    check("g-meter: 5 s of tail", meter(*long).run { Triple(size, first().age, last().age) }, Triple(51, 5.0, 0.0))
    check("g-meter: a step is followed in half a second", meter(gf(0, 0.0, 0.0), *Array(5) { gf(100L + it * 100, -9.80665, 0.0) }).last().up > 0.94, true)
    check("g-meter: new tail after a dropout, a restart", listOf(5000L, 50L).map { meter(gf(1000, 1.0, 1.0), gf(1100, 1.0, 1.0), gf(it, 1.0, 1.0)).size }, listOf(1, 1))
    check("g-meter: replay ignored", meter(gf(100, 1.0, 1.0), gf(200, 1.0, 1.0, replay = true)).size, 1)
    // The limits: 72 directions from a pure left turn, towards braking.
    fun limits(vararg p: Pair<Double, Double>) = GLimits().apply { p.forEach { (r, u) -> add(r, u, r, u) } }
    fun GLimits.bins() = all.withIndex().filter { it.value.g > 0 }.associate { it.index to Math.round(it.value.g * 100) }
    fun GLimits.raised() = all.indices.filter { all[it].raised }
    check("limits: left turn, braking, right turn, accelerating",
        limits(1.0 to 0.0, 0.0 to 1.1, -0.9 to 0.0, 0.0 to -0.5).bins(), mapOf(0 to 100L, 18 to 110L, 36 to 90L, 54 to 50L))
    check("limits: 5 degrees each, centred", limits(1.0 to 0.04, 1.0 to -0.04, 1.0 to 0.05, 1.0 to -0.05).bins().keys, setOf(0, 1, 71))
    check("limits: only the most is kept", limits(1.0 to 0.0, 0.4 to 0.0).bins(), mapOf(0 to 100L))
    check("limits: directions passed between frames count",
        GLimits().apply { add(1.0, 0.0, 0.0, 1.0) }.bins().run { keys to get(9) }, (0..18).toSet() to 71L)
    val car = GLimits()
    fun drive(ms: Long, now: Long, sessions: Int?) = GMeter(car).add(gf(ms, 0.0, 9.80665), now, sessions)
    fun kept(what: String, want: Boolean, then: () -> Unit) { car.clear(); car.add(0.0, 1.0, 0.0, 1.0); then(); check("limits: $what", 18 in car.bins(), want) }
    drive(100_000, 500_000, null)
    kept("kept when the session count is first heard", true) { drive(100_100, 500_100, 2) }
    kept("kept over a reconnect and 5 s of delay", true) { drive(160_000, 565_000, null); drive(160_100, 565_100, 2) }
    kept("cleared by a new session", false) { drive(160_200, 560_200, 3) }
    kept("cleared by a restart", false) { drive(3_000, 570_000, 0) }
    kept("cleared by a restart while away", false) { drive(900_000, 9_000_000, 0) }
    check("limits: untouched while calibrating", GMeter().apply { add(gf(100, 9.0, 9.0, wait = 50.0)) }.limits.bins().size, 0)
    GLimits().run {
        lap(3.0); add(1.0, 0.0, 1.0, 0.0)
        check("limits: nothing to beat on the first lap", raised(), emptyList<Int>())
        lap(4.0); add(0.9, 0.0, 0.9, 0.0); add(0.0, 0.5, 0.0, 0.5)
        check("limits: marked if above the session, or new", raised(), listOf(18))
        add(1.1, 0.0, 1.1, 0.0); lap(4.0); lap(null)
        check("limits: marked until the lap ends", raised(), listOf(0, 18))
        lap(5.0)
        check("limits: then kept, unmarked", raised() to bins(), emptyList<Int>() to mapOf(0 to 110L, 18 to 50L))
        clear(); add(1.0, 0.0, 1.0, 0.0)
        check("limits: nothing to beat after a reset", raised(), emptyList<Int>())
    }
    GMeter().run {
        add(gf(0, -9.80665, 0.0)); add(gf(100, 0.0, 29.0))
        check("g-meter: the dot shows a curb strike", trail.last().right > 1.2, true)
        add(gf(200, -9.80665, 0.0))
        check("limits: over 2 g is a curb, and leaves no trace in them", limits.bins() to trail.size, mapOf(18 to 100L) to 3)
        add(gf(5000, 0.0, 19.0))
        check("limits: just under 2 g counts", 0 in limits.bins(), true)
    }
    val pts = meter(gf(100, 1.0, 1.0))
    check("screen g-meter: shown, calibrating, stale", listOf(
        Dash.of(sch, base, false, g = pts), Dash.of(sch, base + ("accelWait" to 5.0), false, g = pts), Dash.of(sch, base, true, g = pts)
    ).map { it.g.size }, listOf(1, 0, 0))

    FlagBlink().run {
        lit('G', 0)
        check("flag: blinks for 3 s, then stays lit",
            listOf(1000L, 1249L, 1250L, 1499L, 1500L, 3750L, 3999L, 4000L, 4250L, 60_250L).map { lit('Y', it) },
            listOf(true, true, false, false, true, false, false, true, true, true))
        lit(null, 61_000)
        check("flag: a dropout does not start it again", lit('Y', 62_250), true)
        lit('G', 63_000)
        check("flag: every change blinks", listOf('Y' to 70_000L, 'R' to 80_000L, 'G' to 90_000L)
            .map { (f, t) -> listOf(t, t + 250, t + 3250).map { lit(f, it) } }.toSet(), setOf(listOf(true, false, true)))
    }

    buildString {
        val log = PhoneLog(this)
        val s = Schema(listOf(Channel(0, "a", 0, 1.0, ""), Channel(1, "logOnly", 0, 1.0, ""), Channel(2, "b", 0, 1.0, "")), 0b101)
        fun f(ms: Long, vararg v: Pair<String, Double>) = Frame(1, ms, false, false, 4, mapOf(*v))
        log.fix(6, 1000, 36.5864568, -121.7566466, 200.0, null, 40.25)
        fun sat(used: Boolean, onL5: Boolean, dbHz: Double) = GpsSignal.Sat(used, onL5, dbHz)
        val heard = GpsSignal.of(listOf(sat(true, false, 40.0), sat(true, false, 30.0), sat(false, false, 20.0), sat(false, false, 38.0),
            sat(true, false, 36.0), sat(true, true, 33.5), sat(false, true, 0.0)))
        log.satellites(7, heard)
        log.satellites(7, GpsSignal.of(listOf(sat(false, false, 0.0))))
        log.gain(7, sortedMapOf(1575 to 41.256, 1176 to -3.0))
        log.battery(7, Battery(87, 2, true))
        check("phone details: signal and battery", phoneDetails(heard, mapOf(1575 to 41.256), Battery(87, 2, false)),
            "GPS sats 4 used, 6 heard, 7 listed\nSignal   L1 36 dB-Hz   L5 34 dB-Hz\nGain     1575 MHz 41.3 dB\nBattery  87 %, USB, not charging")
        check("phone details: nothing known", phoneDetails(null, emptyMap(), null), "GPS sats -\nSignal   L1 -   L5 -\nGain     -\nBattery  -")
        log.car(8, f(900, "a" to 1.0), s)
        log.car(9, f(1000, "a" to 1.0, "b" to -2.5), s)
        log.tuning(10, "1 0 2")
        log.motion(Motion(11, 36.5, -121.75, 200.0, 25.0, 90.25, null, -0.001, null, 1.5, -2.056, null, 0.16, 20.0, -0.5, 0.07, -1.25))
        log.starting(12, Ins.Phase.LEVEL, 2.04, 4.96, 60)
        check("phone log: every kind of line", toString(), "G,6,1000,36.58645680,-121.75664660,200.000,,40.250\nS,7,7,4,1,6,36.0,33.5\nS,7,1,0,0,0,,\nR,7,1176,-3.00,1575,41.26\nB,7,87,2,1\n" +
            "H,8,uptimeMs,a,b\nC,8,900,1.0,\nC,9,1000,1.0,-2.5\nT,10,1,0,2\nF,11,36.50000000,-121.75000000,200.00,25.000,90.25,,0.00,,1.50,-2.06,,0.160,20.00,-0.50,0.07,-1.250\nK,12,1,2.0,5.0,60\n")
    }

    AxisTrace(listOf(1.0, 2.0, 4.0)).run {
        check("sensor plot: empty", scale to last, 1.0 to null)
        for (i in 0..600) add(i * 20_000_000L, if (i == 50) -3.0 else 0.5, 0.0, 1.5)
        check("sensor plot: keeps 10 s and fits what is left", listOf(points.size, scale), listOf(501, 2.0))
        add(601 * 20_000_000L, 0.0, -9.0, 0.0)
        check("sensor plot: never past the last scale", scale, 4.0)
        add(601 * 20_000_000L + 5_000_000L, 0.0, 0.0, 0.0)
        check("sensor plot: samples closer than the screen shows are left out", last?.v?.get(1), -9.0)
    }
    PhoneGps().run {
        fun row(now: Long) = rows(now).map { it.second }
        check("phone gps: nothing yet", row(0), listOf("NO FIX", "-", "-", "-", "-", "-", "-"))
        satellites(12, 30); nmea("\$GNGGA,170834,3635.18,N,12145.39,W,2,12,0.9,200.0,M,,M,,*47"); nmea("\$GPRMC,1,A,3,4,5,6,7")
        for (i in 0..5) fix(i * 1000L, 36.5864568, -121.7566466, 20.0, 3.14)
        check("phone gps: a fix", row(7000), listOf("DGPS", "12 of 30", "36.586457", "-121.756647", "44.7 mph", "3.1 m", "1.0 Hz"))
        check("phone gps: old after 3 s", row(8001).take(3), listOf("NO FIX", "12 of 30", "-"))
        trouble = PhoneGps.Trouble.OFF
        check("phone gps: location off", row(5000).take(2), listOf("LOCATION OFF", "-"))
    }

    lapEngine()

    phoneCal()
    ins()
    tuning()
    val fromPhone = Dash.of(null, emptyMap(), true, phone = PhoneMotion(0, 0, listOf(GPoint(0.5, 0.0, 0.0)), GLimits().all))
    check("phone g-meter: shown without the car", listOf(fromPhone.g.size, fromPhone.calLeft, fromPhone.lap), listOf(1, 0, null))
    val waiting = Dash.of(sch, base, false, g = pts, phone = PhoneMotion(0, 40, pts, GLimits().all))
    check("phone g-meter: its calibration, not the car's", listOf(waiting.accelWait, waiting.g.size), listOf(40, 0))
    check("phone g-meter: quiet sensors", Dash.of(sch, base, false, g = pts, phone = PhoneMotion(null, null, pts, GLimits().all)).run { calLeft to g.size }, null to 0)

    val paused = PhoneCal()
    fun still(from: Double, to: Double) { var k = Math.round(from * 100); while (k < to * 100) { paused.accel(k * 10_000_000, 0.0, 0.0, 9.8); paused.gyro(k * 10_000_000, 0.01, 0.0, 0.0); k++ } }
    still(1.0, 4.0); still(20.0, 24.5); val early = paused.rest; still(24.5, 25.5)
    check("calibration: 5 s in one piece, not across a pause", listOf(early, paused.rest != null), listOf(null, true))

    // ---- the pit, by way of the ESP32 (the messages are phone-link.md's) ----
    fun hex(s: String) = s.split(' ').map { it.toInt(16).toByte() }.toByteArray()
    val said = ArrayList<String>(); val logs = ArrayList<Boolean?>()
    val pit = PitCommands(PitCall(), { said += it }, { logs += it })
    val relay = RelayLink { pit.feed(it) }
    val pit45 = hex("C3 3C 02 07 00 50 49 54 20 34 35 0A 48 AF")
    val status = RelayLink.message(3, ByteArray(20).also { it[0] = 1 })
    relay.feed(pit45)
    check("relay: nothing from the pit before the ESP32 has said it is there", listOf(relay.on, said.size), listOf(false, 0))
    relay.feed(byteArrayOf(1, 0xC3.toByte()) + status)
    for (b in pit45) relay.feed(byteArrayOf(b))
    check("relay: a pit call in single bytes", listOf(relay.on, said.toList(), pit.state), listOf(true, listOf("!ACK,P,flag=G,pit=1,pitSpd=45"), PitCall('G', true, 45)))
    check("relay: the phone's answer", RelayLink.message(RelayLink.RADIO_OUT, (said[0] + "\r\n").toByteArray()).joinToString(" ") { "%02X".format(it) },
        "C3 3C 81 1F 00 21 41 43 4B 2C 50 2C 66 6C 61 67 3D 47 2C 70 69 74 3D 31 2C 70 69 74 53 70 64 3D 34 35 0D 0A B6 86")
    val bad = pit45.copyOf().also { it[10] = 0x36 }
    relay.feed(bad + RelayLink.message(2, "R".toByteArray()) + RelayLink.message(2, "\nPI".toByteArray()) + RelayLink.message(2, "T 120\r\nC\n".toByteArray()))
    check("relay: damaged, split and joined", said.drop(1), listOf("!ACK,R,flag=R,pit=1,pitSpd=45", "!ACK,P,flag=R,pit=1,pitSpd=99", "!ACK,C,flag=R,pit=0,pitSpd=99"))
    pit.feed("RATE\nREF 1\nr\nGET A\nPIT 4x\nYY\nLOG 1\nLOG\nLOG 0\n${"G".repeat(300)}\n".toByteArray())
    check("pit: other lines are not flags", listOf(said.size, pit.state, logs.toList()), listOf(4, PitCall('R', false, 99), listOf(true, null, false)))
    check("pit: the log's answers", listOf(PitCommands.logLine("a.csv"), PitCommands.logLine(null), PitCommands.logLine(null, "no")), listOf("!LOG,1,a.csv", "!LOG,0", "!LOG,0,no"))
    val called = Dash.of(null, emptyMap(), true, call = PitCall('Y', true, 45), mph = 46.0)
    check("dash: flag and pit call without the Due", listOf(called.flag, called.pitCalled, called.pitLimit, called.tooFast), listOf('Y', true, 45, true))

    println(if (failed == 0) "vectors: all passed" else "vectors: $failed FAILED")
    if (failed > 0) exitProcess(1)
}
