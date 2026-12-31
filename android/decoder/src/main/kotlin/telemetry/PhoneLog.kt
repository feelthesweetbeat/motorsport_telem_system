// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.util.Locale

/**
 * The phone's own GPS and IMU as text lines, with the car's frames beside them
 * to compare against. The first field says what a line is ([HEAD] lists them);
 * the second is always the phone's clock in ns since it booted.
 */
class PhoneLog(private val out: Appendable) {
    private var schema: Schema? = null
    private var names: List<String> = emptyList()

    fun head(about: String) { out.append("# $about\n").append(HEAD) }

    /** A sensor's reading as it came: 'A' accelerometer, 'W' gyro. */
    fun sensor(kind: Char, ns: Long, v: FloatArray) {
        out.append(kind).append(',').append(ns.toString())
        for (x in v) out.append(',').append(x.toString())
        out.append('\n')
    }

    /** A GPS fix; null is written as nothing. */
    fun fix(ns: Long, utcMs: Long, lat: Double, lon: Double, vararg rest: Double?) {
        out.append(String.format(Locale.US, "G,%d,%d,%.8f,%.8f", ns, utcMs, lat, lon))
        for (x in rest) out.append(',').append(x?.let { String.format(Locale.US, "%.3f", it) } ?: "")
        out.append('\n')
    }

    fun satellites(ns: Long, seen: Int, used: Int, usedL5: Int) { out.append("S,$ns,$seen,$used,$usedL5\n") }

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

    /** A lap timed by the phone; the car's own are in its frames. */
    fun lap(ns: Long, l: LapDone) {
        out.append("L,$ns,${l.number},${l.ms},${l.sectors.joinToString(",")},${if (l.record) 1 else 0}\n")
    }

    /** How much the phone's sensors are trusted ([Tuning.text]): at the start and each time that is looked at again. */
    fun tuning(ns: Long, text: String) { out.append("T,$ns,${text.replace(' ', ',')}\n") }

    companion object {
        const val HEAD =
            "# A,ns,x,y,z                  accelerometer, m/s2, gravity included, phone axes\n" +
            "# W,ns,x,y,z,bx,by,bz         gyro, rad/s, uncorrected, then Android's bias estimate (absent if not offered)\n" +
            "# G,ns,utcMs,lat,lon,alt_m,acc_m,speed_mps,speedAcc_mps,course_deg,courseAcc_deg   phone GPS\n" +
            "# S,ns,seen,used,usedL5       satellites\n" +
            "# H,ns,uptimeMs,names         the car's channels\n" +
            "# C,ns,uptimeMs,values        a frame from the car; ns is when it arrived\n" +
            "# L,ns,lap,ms,s1,s2,s3,record a lap timed by the phone, sectors in ms\n" +
            "# T,ns,1,turn,trials,levels(9),steps(9),usual(3)   what the filter has learned of this phone (Tuning.kt)\n"
    }
}
