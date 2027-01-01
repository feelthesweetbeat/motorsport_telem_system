// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.content.Context
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import telemetry.CarState
import telemetry.DriverView
import telemetry.Fix
import telemetry.Frame
import telemetry.Ins
import telemetry.LapDone
import telemetry.LapView
import telemetry.Motion
import telemetry.PhoneCal
import telemetry.PhoneTimer
import telemetry.RefLap
import telemetry.Tuning
import java.util.Locale
import java.util.concurrent.Executors
import kotlin.math.abs

/**
 * Lap timing on the phone, by the car's rules ([PhoneTimer]). The position is the
 * car's while it sends one, else from the phone's own GPS and IMU, and it goes over
 * from one to the other by itself. It always runs, so it has the laps if the car goes quiet.
 * One for the whole app: it outlives the screen and the link.
 */
object PhoneLaps {
    private val disk = Executors.newSingleThreadExecutor()
    private val main = Handler(Looper.getMainLooper())
    private var timer: PhoneTimer? = null
    private var folder: TrackFolder? = null
    private var carSessions: Int? = null
    @Volatile private var carFixAt = 0L
    private var carClock: Long? = null          // this phone's clock less the car's

    /** Sessions begun since the app was started, by whichever way. */
    @Volatile var sessions = 0; private set
    /** The car is sending positions; without that, laps come from the phone's GPS. */
    val carHasFix get() = carFixAt != 0L && SystemClock.elapsedRealtime() - carFixAt < Session.STALE_MS
    private var carLap: Double? = null

    /** What was loaded; null until something is. */
    @Volatile var tracks: Tracks? = null; private set
    /** The lap clock runs on between fixes; it stops if they do. */
    val view: LapView @Synchronized get() = timer.takeIf { !tracks?.tracks.isNullOrEmpty() }?.view(SystemClock.elapsedRealtime()) ?: LapView.NONE
    /** The phone's sensors know where it is between the fixes. */
    val live: Boolean @Synchronized get() = timer?.live ?: false
    val phase: Ins.Phase @Synchronized get() = timer?.phase ?: Ins.Phase.WAITING
    val northError: Double? @Synchronized get() = timer?.northError
    @Volatile private var speed = 0.0
    @Volatile private var speedAt = 0L
    /** By the phone's own sensors; null without GPS. */
    val mph: Double? get() = (speed / 0.44704).takeIf { speedAt != 0L && SystemClock.elapsedRealtime() - speedAt < 3000 }
    /** Laps by the phone and by the car, newest first, to compare. */
    @Volatile var log: List<String> = emptyList(); private set
    /** Told of every lap the phone counts, on the decoder's thread. */
    @Volatile var onLap: ((LapDone) -> Unit)? = null
    /** Told what the filter has learned of this phone, as text, each time that is looked at again. */
    @Volatile var onTuned: ((String) -> Unit)? = null
    /** Told what the filter makes of the sensors, 100 times a second. */
    var onMotion: ((Motion) -> Unit)? = null
    val tuning: String? @Synchronized get() = timer?.tuning?.text
    /** Told on the UI thread when a reference could not be saved. */
    var onSaveFailed: ((String) -> Unit)? = null

    /** Reads the folder and starts the timing again with what is in it; [done] runs on the UI thread. */
    fun load(context: Context, from: TrackFolder, done: () -> Unit) {
        disk.execute {
            val t = from.load()
            synchronized(this) {
                folder = from
                tracks = t
                carSessions = null
                carLap = null
                timer = newTimer(context, t)
            }
            main.post(done)
        }
    }

    /** Before there are any tracks: the filter runs for the log, and no laps are timed. */
    @Synchronized
    fun begin(context: Context) { if (timer == null) timer = newTimer(context, Tracks(emptyList(), emptyMap(), emptyList())) }

    private fun newTimer(context: Context, t: Tracks): PhoneTimer {
        val kept = context.applicationContext.getSharedPreferences("tuning", Context.MODE_PRIVATE)
        return PhoneTimer(t.tracks, t.refs, ::save, ::counted, { note("fixes", it.number, it.ms / 1000.0) },
            // The phone's name too: a backup put on another phone must not bring these along.
            timer?.tuning ?: Tuning.parse(kept.getString(PHONE, null)),
            { it.text.let { text -> kept.edit().putString(PHONE, text).apply(); onTuned?.invoke(text) } },
            { m -> m.speedMps?.let(::speed); onMotion?.invoke(m) })
    }

    private fun speed(mps: Double) { speed = mps; speedAt = SystemClock.elapsedRealtime() }

    private fun counted(l: LapDone) {
        note("phone", l.number, l.ms / 1000.0, if (l.record) "" else "  counted only")
        onLap?.invoke(l)
    }

    private fun note(who: String, number: Int, s: Double, more: String = "") {
        log = (listOf(String.format(Locale.US, "%-5s lap %d  %s%s", who, number, DriverView.lapTimeMs(s), more)) + log).take(40)
    }

    private fun save(ref: RefLap) {
        val to = folder ?: return
        val t = tracks ?: return
        val file = t.tracks.first { it.name == ref.track }.file
        tracks = Tracks(t.tracks, t.refs + (ref.track to ref), t.problems)
        disk.execute {
            try { to.save(file, ref) } catch (e: Exception) { main.post { onSaveFailed?.invoke(RefLap.fileFor(file)) } }
        }
    }

    @Synchronized
    fun newSession() {
        timer?.newSession()
        sessions++
    }

    /** A fix from the phone's GPS; [ns] is when it was taken, on [SystemClock.elapsedRealtimeNanos], as for the sensors. */
    @Synchronized
    fun phoneFix(ns: Long, lat: Double, lon: Double, altM: Double?, speedMps: Double?, course: Double?, accuracyM: Double?,
                 speedErrorMps: Double?, courseErrorDeg: Double?) {
        if (!live) speedMps?.let(::speed)
        timer?.fix(ns, lat, lon, altM, speedMps, course, accuracyM, speedErrorMps, courseErrorDeg)
    }

    @Synchronized
    fun accel(ns: Long, x: Double, y: Double, z: Double) { timer?.accel(ns, x, y, z) }

    @Synchronized
    fun gyro(ns: Long, x: Double, y: Double, z: Double, rest: PhoneCal.Rest?) { timer?.gyro(ns, x, y, z, rest) }

    /** The phone has been moved in its mount. */
    @Synchronized
    fun forget() { timer?.forget() }

    /** A live frame from the car, on the decoder's thread. */
    @Synchronized
    fun frame(f: Frame, car: CarState?) {
        if (f.replay) return
        val count = car?.sessions
        if (count != null) {
            if (carSessions != null && count != carSessions) newSession()
            carSessions = count
        }
        fun at(la: String, lo: String, v: String): Fix? {
            val a = f.values[la] ?: return null; val o = f.values[lo] ?: return null
            return if (a == 0.0 && o == 0.0) null else Fix(a, o, f.values[v] ?: return null)
        }
        val n = f.values["lapCount"]
        if (n != null) {
            if (carLap != null && n == carLap!! + 1) f.values["lastLap"]?.let { note("car", n.toInt(), it) }
            carLap = n
        }
        val gps = at("latitude", "longitude", "speedMph")
        if (gps == null || (f.values["fixQual"] ?: 0.0) <= 0) return
        // The car's clock on this phone's, kept the same so that Bluetooth's delays do not get into the lap times.
        val now = SystemClock.elapsedRealtime()
        val clock = carClock.takeIf { it != null && abs(now - f.uptimeMs - it) < CLOCK_OFF_MS } ?: (now - f.uptimeMs).also { carClock = it }
        carFixAt = now
        timer?.carFix(f.uptimeMs + clock, gps, at("fusedLat", "fusedLon", "fusedSpeed"))
    }

    private val PHONE = "${Build.MANUFACTURER} ${Build.MODEL}"
    private const val CLOCK_OFF_MS = 3000L
}
