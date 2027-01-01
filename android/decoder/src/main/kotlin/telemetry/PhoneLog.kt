// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.util.Locale

/**
 * The phone's own GPS and what its filter makes of GPS and IMU as text lines, with the car's frames beside them
 * to compare against. The first field says what a line is ([HEAD] lists them);
 * the second is always the phone's clock in ns since it booted.
 */
class PhoneLog(private val out: Appendable) {
    private var schema: Schema? = null
    private var names: List<String> = emptyList()

    fun head(about: String) { out.append("# $about\n").append(HEAD) }

    /** A GPS fix; null is written as nothing. */
    fun fix(ns: Long, utcMs: Long, lat: Double, lon: Double, vararg rest: Double?) {
        out.append(String.format(Locale.US, "G,%d,%d,%.8f,%.8f", ns, utcMs, lat, lon))
        for (x in rest) out.append(',').append(x?.let { String.format(Locale.US, "%.3f", it) } ?: "")
        out.append('\n')
    }

    fun satellites(ns: Long, s: GpsSignal) {
        fun f(v: Double?) = v?.let { String.format(Locale.US, "%.1f", it) } ?: ""
        out.append("S,$ns,${s.seen},${s.used},${s.usedL5},${s.heard},${f(s.l1)},${f(s.l5)}\n")
    }

    /** The GPS receiver's gain in dB for each frequency in MHz. */
    fun gain(ns: Long, g: Map<Int, Double>) {
        out.append("R,$ns")
        for ((mhz, db) in g) out.append(String.format(Locale.US, ",%d,%.2f", mhz, db))
        out.append('\n')
    }

    fun battery(ns: Long, b: Battery) { out.append("B,$ns,${b.percent},${b.plugged},${if (b.charging) 1 else 0}\n") }

    /** A frame from the car; a new channel list is written before the first frame that uses it. */
    fun car(ns: Long, f: Frame, s: Schema) {
        if (s !== schema) {
            schema = s
            names = s.channels.filter { s.onRadio(it) }.map { it.name }
            out.append("H,$ns,uptimeMs,${names.joinToString(",")}\n")
        }
        out.append("C,").append(ns.toString()).append(',').append(f.uptimeMs.toString())
        for (n in names) out.append(',').append(f.values[n]?.toString() ?: "")
        out.append('\n')
    }

    /** What the phone's filter makes of it, on the sensors' clock: a hundred lines a second. */
    fun motion(m: Motion) {
        out.append("F,").append(m.ns.toString())
        put(m.lat, 8); put(m.lon, 8); put(m.altM, 2); put(m.speedMps, 3)
        put(m.course, 2); put(m.heading, 2); put(m.roll, 2); put(m.pitch, 2)
        put(m.accForward, 2); put(m.accLeft, 2); put(m.yawRate, 2); put(m.lagS, 3)
        put(m.accUp, 2); put(m.rollRate, 2); put(m.pitchRate, 2); put(m.climbMps, 3)
        out.append('\n')
    }

    /** A comma and [x], nothing for null. String.format is too slow for this many. */
    private fun put(x: Double?, decimals: Int) {
        out.append(',')
        if (x == null || !x.isFinite()) return
        var one = 1L
        repeat(decimals) { one *= 10 }
        val n = Math.round(Math.abs(x) * one)
        if (x < 0 && n != 0L) out.append('-')
        out.append((n / one).toString()).append('.').append((n % one).toString().padStart(decimals, '0'))
    }

    /** A lap timed by the phone; the car's own are in its frames. */
    fun lap(ns: Long, l: LapDone) {
        out.append("L,$ns,${l.number},${l.ms},${l.sectors.joinToString(",")},${if (l.record) 1 else 0}\n")
    }

    /** How much the phone's sensors are trusted ([Tuning.text]): at the start and each time that is looked at again. */
    fun tuning(ns: Long, text: String) { out.append("T,$ns,${text.replace(' ', ',')}\n") }

    /** How far the filter is with starting: what a log without F lines needs to be explained. */
    fun starting(ns: Long, phase: Ins.Phase, stillS: Double, northError: Double?, accelWait: Int) {
        out.append(String.format(Locale.US, "K,%d,%d,%.1f,%s,%d\n", ns, phase.ordinal, stillS, northError?.let { String.format(Locale.US, "%.1f", it) } ?: "", accelWait))
    }

    companion object {
        const val HEAD =
            "# G,ns,utcMs,lat,lon,alt_m,acc_m,speed_mps,speedAcc_mps,course_deg,courseAcc_deg   phone GPS\n" +
            "# S,ns,listed,used,usedL5,heard,L1,L5   satellites, and the mean of the four strongest in dB-Hz\n" +
            "# R,ns,MHz,dB,...             GPS receiver gain; lower with weak satellites means interference\n" +
            "# B,ns,percent,plugged,charging   battery when it changes; plugged: 0 no, 1 charger, 2 USB, 4 wireless\n" +
            "# F,ns,lat,lon,alt_m,speed_mps,course_deg,heading_deg,roll_deg,pitch_deg,accForward_mps2,accLeft_mps2,yawRate_degps,gpsLag_s,accUp_mps2,rollRate_degps,pitchRate_degps,climb_mps   the phone's filter (Ins.kt); roll + left side up, pitch + nose down, yaw + left\n" +
            "# K,ns,phase,still_s,north_deg,accelWait   the filter starting: 0 needs 5 s parked, 1 finding north (starts when known to 3 deg), 2 running\n" +
            "# H,ns,uptimeMs,names         the car's channels\n" +
            "# C,ns,uptimeMs,values        a frame from the car; ns is when it arrived\n" +
            "# L,ns,lap,ms,s1,s2,s3,record a lap timed by the phone, sectors in ms\n" +
            "# T,ns,1,turn,trials,levels(9),steps(9),usual(3)   what the filter has learned of this phone (Tuning.kt)\n"
    }
}
