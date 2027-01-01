// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.annotation.SuppressLint
import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import telemetry.GLimits
import telemetry.GMeter
import telemetry.PhoneCal
import telemetry.PhoneMotion
import telemetry.SensorMeans
import kotlin.math.abs

/** Every method is here because Android 10 and older has no defaults for them. */
abstract class FixListener : LocationListener {
    override fun onProviderEnabled(p: String) {}
    override fun onProviderDisabled(p: String) {}
    @Deprecated("Android 9 and older") override fun onStatusChanged(p: String?, status: Int, extras: Bundle?) {}
}

/** Outlives the screen being closed and opened, so the phone need not calibrate again. Gone when the app is closed. */
private var phoneCal = PhoneCal()
private val phoneLimits = GLimits()

/**
 * The g-meter and calibration from the phone's own sensors. Runs between [start]
 * and [stop], on the UI thread throughout. Its fixes also go to [PhoneLaps], which
 * says when a lap or a session ends.
 */
class PhoneGMeter(private val context: Context) {
    private val sensors = context.getSystemService(SensorManager::class.java)
    private val location = context.getSystemService(LocationManager::class.java)
    private var meter = GMeter(phoneLimits)
    private var restarts = phoneCal.restarts
    private var drawnNs = 0L
    private var heardAt = 0L
    private var fixAt = 0L
    var running = false; private set
    /** Started with the permission to use the GPS. */
    var located = false; private set
    val hasGps get() = fixAt != 0L && SystemClock.elapsedRealtime() - fixAt < 3000

    private val sensorListener = object : SensorEventListener {
        override fun onSensorChanged(e: SensorEvent) {
            // Fixes are on this clock; so are sensors, except on a few old phones.
            val now = SystemClock.elapsedRealtimeNanos()
            val ns = if (abs(now - e.timestamp) < 1_000_000_000L) e.timestamp else now
            heardAt = now / 1_000_000
            val x = e.values[0].toDouble(); val y = e.values[1].toDouble(); val z = e.values[2].toDouble()
            if (e.sensor.type == Sensor.TYPE_ACCELEROMETER) means.accel(ns, x, y, z) else means.gyro(ns, x, y, z)
        }
        override fun onAccuracyChanged(s: Sensor, accuracy: Int) {}
    }

    /** Everything here works on these, not on the readings themselves. */
    private val means = SensorMeans { ns, a, w ->
        phoneCal.accel(ns, a[0], a[1], a[2])
        PhoneLaps.accel(ns, a[0], a[1], a[2])
        phoneCal.gyro(ns, w[0], w[1], w[2])
        PhoneLaps.gyro(ns, w[0], w[1], w[2], phoneCal.rest)
        if (ns - drawnNs !in 0 until STEP_NS) draw(ns)
    }

    private fun draw(ns: Long) {
        drawnNs = ns
        if (phoneCal.restarts != restarts) {            // measured while the phone was being moved
            restarts = phoneCal.restarts
            phoneLimits.clear()
            PhoneLaps.forget()
        }
        val g = phoneCal.take()
        meter.add(ns / 1_000_000, ns / 1_000_000, PhoneLaps.sessions, g?.first, g?.second, PhoneLaps.view.lap?.toDouble())
    }

    private val fixListener = object : FixListener() {
        override fun onLocationChanged(l: Location) {
            fixAt = SystemClock.elapsedRealtime()
            val speed = l.speed.toDouble().takeIf { l.hasSpeed() }
            phoneCal.fix(l.elapsedRealtimeNanos, speed)
            PhoneLaps.phoneFix(l.elapsedRealtimeNanos, l.latitude, l.longitude, l.altitude.takeIf { l.hasAltitude() }, speed,
                l.bearing.toDouble().takeIf { l.hasBearing() }, l.accuracy.toDouble().takeIf { l.hasAccuracy() },
                l.speedAccuracyMetersPerSecond.toDouble().takeIf { l.hasSpeedAccuracy() }, l.bearingAccuracyDegrees.toDouble().takeIf { l.hasBearingAccuracy() })
        }
    }

    /** What the dash shows; null values if the sensors have gone quiet. */
    fun view(): PhoneMotion {
        val heard = running && SystemClock.elapsedRealtime() - heardAt < Session.STALE_MS
        return PhoneMotion(if (heard) phoneCal.calHold else null, if (heard) phoneCal.accelWait else null, meter.trail, phoneLimits.all)
    }

    fun clearLimits() = phoneLimits.clear()

    val stillS get() = phoneCal.stillS
    val accelWait get() = phoneCal.accelWait

    /** Starts the calibration from nothing: for a phone that has been turned in its mount. */
    fun forget() {
        phoneCal = PhoneCal()
        PhoneLaps.forget()
        restarts = 0
        meter = GMeter(phoneLimits)
    }

    @SuppressLint("MissingPermission")              // allowed()
    fun start() {
        stop()
        running = true
        val main = Handler(Looper.getMainLooper())
        // Uncorrected: it measures the gyro's bias itself, and Android's correction can step.
        for (s in listOf(sensors.getDefaultSensor(Sensor.TYPE_ACCELEROMETER),
            sensors.getDefaultSensor(Sensor.TYPE_GYROSCOPE_UNCALIBRATED) ?: sensors.getDefaultSensor(Sensor.TYPE_GYROSCOPE)))
            if (s != null) sensors.registerListener(sensorListener, s, SAMPLE_US, main)
        located = PhoneRecorder.allowed(context)
        if (located) try {
            location.requestLocationUpdates(LocationManager.GPS_PROVIDER, 0L, 0f, fixListener, Looper.getMainLooper())
        } catch (_: SecurityException) {            // withdrawn just now: the status line says there is no GPS
        } catch (_: IllegalArgumentException) { }   // no GPS in this device
    }

    fun stop() {
        if (!running) return
        running = false
        fixAt = 0
        sensors.unregisterListener(sensorListener)
        location.removeUpdates(fixListener)
    }

    private companion object {
        const val SAMPLE_US = 5_000                 // 200 Hz, the most without a permission; [SensorMeans] makes 100 of it
        const val STEP_NS = 95_000_000L             // 10 dots a second, as the car sends
    }
}
