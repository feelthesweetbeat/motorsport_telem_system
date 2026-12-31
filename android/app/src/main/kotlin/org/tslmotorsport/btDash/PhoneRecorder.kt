// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.Manifest
import android.annotation.SuppressLint
import android.content.ContentValues
import android.content.Context
import android.content.pm.PackageManager
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.GnssStatus
import android.location.Location
import android.location.LocationManager
import android.os.Build
import android.os.Environment
import android.os.Handler
import android.os.HandlerThread
import android.os.Looper
import android.os.SystemClock
import android.provider.MediaStore
import telemetry.Frame
import telemetry.LapDone
import telemetry.PhoneLog
import telemetry.Schema
import java.io.BufferedWriter
import java.io.File
import java.io.IOException
import java.io.OutputStream
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * Writes the phone's own GPS and IMU, and the car's frames, to one file until
 * [stop]. For finding out how well a phone could time laps; the dash uses none of it.
 * All writing is on its own thread. [done] runs on the UI thread with a line to show.
 */
class PhoneRecorder(context: Context, version: String, private val done: (String) -> Unit) {
    private val app = context.applicationContext
    private val sensors = app.getSystemService(SensorManager::class.java)
    private val gps = app.getSystemService(LocationManager::class.java)
    private val thread = HandlerThread("phone log").apply { start() }
    private val handler = Handler(thread.looper)

    private val name = "phone_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date()) + ".csv"
    private val about = "TSL BT Dash $version, ${Build.MANUFACTURER} ${Build.MODEL}, Android ${Build.VERSION.RELEASE}"

    // Only touched on the thread.
    private var out: BufferedWriter? = null
    private var log: PhoneLog? = null
    private var fixes = 0
    private var firstFix = 0L
    private var lastFix = 0L
    private var bytes = 0L

    @Volatile private var fixAt = 0L
    @Volatile var failed = false; private set
    val hasGps get() = fixAt != 0L && SystemClock.elapsedRealtime() - fixAt < 3000

    private val sensorListener = object : SensorEventListener {
        override fun onSensorChanged(e: SensorEvent) =
            write { sensor(if (e.sensor.type == Sensor.TYPE_ACCELEROMETER) 'A' else 'W', e.timestamp, e.values) }
        override fun onAccuracyChanged(s: Sensor, accuracy: Int) {}
    }

    private val fixListener = object : FixListener() {
        override fun onLocationChanged(l: Location) {
            val ns = l.elapsedRealtimeNanos
            fixAt = SystemClock.elapsedRealtime()
            if (fixes++ == 0) firstFix = ns
            lastFix = ns
            write {
                fix(ns, l.time, l.latitude, l.longitude,
                    l.altitude.takeIf { l.hasAltitude() },
                    l.accuracy.toDouble().takeIf { l.hasAccuracy() },
                    l.speed.toDouble().takeIf { l.hasSpeed() },
                    l.speedAccuracyMetersPerSecond.toDouble().takeIf { l.hasSpeedAccuracy() },
                    l.bearing.toDouble().takeIf { l.hasBearing() },
                    l.bearingAccuracyDegrees.toDouble().takeIf { l.hasBearingAccuracy() })
            }
        }
    }

    private val satellites = object : GnssStatus.Callback() {
        override fun onSatelliteStatusChanged(s: GnssStatus) {
            val used = (0 until s.satelliteCount).filter { s.usedInFix(it) }
            val l5 = used.count { s.hasCarrierFrequencyHz(it) && s.getCarrierFrequencyHz(it) < 1.3e9f }
            write { satellites(SystemClock.elapsedRealtimeNanos(), s.satelliteCount, used.size, l5) }
        }
    }

    private val flush = object : Runnable {
        override fun run() {
            guard { out?.flush() }                  // a crash or flat battery loses this much
            if (!failed) handler.postDelayed(this, FLUSH_MS)
        }
    }

    init {
        handler.post {
            guard {
                val o = open()
                out = object : OutputStream() {
                    override fun write(b: Int) { o.write(b); bytes++ }
                    override fun write(b: ByteArray, off: Int, len: Int) { o.write(b, off, len); bytes += len }
                    override fun flush() = o.flush()
                    override fun close() = o.close()
                }.bufferedWriter()
                log = PhoneLog(out!!).also { it.head(about) }
                listen()
            }
        }
        handler.postDelayed(flush, FLUSH_MS)
    }

    @SuppressLint("MissingPermission")              // allowed() is checked by MainActivity
    private fun listen() {
        // 200 Hz, the most Android gives without another permission.
        for (s in listOf(sensors.getDefaultSensor(Sensor.TYPE_ACCELEROMETER),
            sensors.getDefaultSensor(Sensor.TYPE_GYROSCOPE_UNCALIBRATED) ?: sensors.getDefaultSensor(Sensor.TYPE_GYROSCOPE)))
            if (s != null) sensors.registerListener(sensorListener, s, 5000, handler)
        try {
            // 0 ms: as often as this phone's GPS can.
            gps.requestLocationUpdates(LocationManager.GPS_PROVIDER, 0L, 0f, fixListener, thread.looper)
            gps.registerGnssStatusCallback(satellites, handler)
        } catch (_: SecurityException) {            // withdrawn just now: the dash says there is no GPS
        } catch (_: IllegalArgumentException) { }   // no GPS in this device
    }

    private fun open(): OutputStream {
        if (Build.VERSION.SDK_INT >= 29) {
            val uri = app.contentResolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, ContentValues().apply {
                put(MediaStore.MediaColumns.DISPLAY_NAME, name)
                put(MediaStore.MediaColumns.MIME_TYPE, "text/csv")
                put(MediaStore.MediaColumns.RELATIVE_PATH, "${Environment.DIRECTORY_DOWNLOADS}/$FOLDER")
            }) ?: throw IOException("no file")
            return app.contentResolver.openOutputStream(uri) ?: throw IOException("no file")
        }
        // Older Android would need a storage permission for Downloads.
        return File(app.getExternalFilesDir(null) ?: app.filesDir, name).outputStream()
    }

    /** A frame from the car, on whatever thread it was decoded. */
    fun car(f: Frame, s: Schema?) {
        val ns = SystemClock.elapsedRealtimeNanos()
        if (s != null) handler.post { write { car(ns, f, s) } }
    }

    /** A lap timed by the phone, from any thread. */
    fun lap(l: LapDone) {
        val ns = SystemClock.elapsedRealtimeNanos()
        handler.post { write { lap(ns, l) } }
    }

    /** What the filter has learned of this phone. */
    fun tuning(text: String) {
        val ns = SystemClock.elapsedRealtimeNanos()
        handler.post { write { tuning(ns, text) } }
    }

    private fun write(line: PhoneLog.() -> Unit) {
        val l = log ?: return
        if (!failed) guard { l.line() }
    }

    /** Storage full or gone: say so instead of taking the dash down. */
    private fun guard(what: () -> Unit) {
        try { what() } catch (_: Exception) {
            if (!failed) { failed = true; tell(app.getString(R.string.phone_log_failed)) }
        }
    }

    private fun tell(text: String) { Handler(Looper.getMainLooper()).post { done(text) } }

    fun stop() {
        handler.post {
            sensors.unregisterListener(sensorListener)
            gps.removeUpdates(fixListener)
            gps.unregisterGnssStatusCallback(satellites)
            log = null                              // a car frame may still be queued behind this
            guard { out?.close() }
            if (!failed) {
                val hz = if (fixes > 1) (fixes - 1) * 1e9 / (lastFix - firstFix).coerceAtLeast(1) else 0.0
                tell(app.getString(R.string.phone_log_saved, name, bytes / 1e6, fixes, hz))
            }
            handler.removeCallbacks(flush)
        }
        thread.quitSafely()
    }

    companion object {
        private const val FLUSH_MS = 2000L
        private const val FOLDER = "TSL BT Dash"

        fun allowed(c: Context) =
            c.checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED

        fun gpsOn(c: Context) =
            c.getSystemService(LocationManager::class.java).let { LocationManager.GPS_PROVIDER in it.allProviders && it.isProviderEnabled(LocationManager.GPS_PROVIDER) }
    }
}
