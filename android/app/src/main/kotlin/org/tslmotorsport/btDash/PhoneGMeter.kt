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
 * and [stop], on the UI thread throughout. [car] is asked for the car's lap and
 * session numbers, which it has no other way to know.
 */
class PhoneGMeter(private val context: Context, private val car: () -> Pair<Double?, Int?>) {
    private val sensors = context.getSystemService(SensorManager::class.java)
    private val location = context.getSystemService(LocationManager::class.java)
    private var meter = GMeter(phoneLimits)
    private var restarts = phoneCal.restarts
    private var drawnNs = 0L
    private var heardAt = 0L
    private var fixAt = 0L
    var running = false; private set
    val hasGps get() = fixAt != 0L && SystemClock.elapsedRealtime() - fixAt < 3000

    private val sensorListener = object : SensorEventListener {
        override fun onSensorChanged(e: SensorEvent) {
            // Fixes are on this clock; so are sensors, except on a few old phones.
            val now = SystemClock.elapsedRealtimeNanos()
            val ns = if (abs(now - e.timestamp) < 1_000_000_000L) e.timestamp else now
            heardAt = now / 1_000_000
            val x = e.values[0].toDouble(); val y = e.values[1].toDouble(); val z = e.values[2].toDouble()
            if (e.sensor.type != Sensor.TYPE_ACCELEROMETER) { phoneCal.gyro(ns, x, y, z); return }
            phoneCal.accel(ns, x, y, z)
            if (ns - drawnNs in 0 until STEP_NS) return
            drawnNs = ns
            if (phoneCal.restarts != restarts) {        // measured while the phone was being moved
                restarts = phoneCal.restarts
                phoneLimits.clear()
            }
            val g = phoneCal.take()
            val (lap, sessions) = car()
            meter.add(ns / 1_000_000, ns / 1_000_000, sessions, g?.first, g?.second, lap)
        }
        override fun onAccuracyChanged(s: Sensor, accuracy: Int) {}
    }

    private val fixListener = object : FixListener() {
        override fun onLocationChanged(l: Location) {
            fixAt = SystemClock.elapsedRealtime()
            phoneCal.fix(l.elapsedRealtimeNanos, l.speed.toDouble().takeIf { l.hasSpeed() })
        }
    }

    /** What the dash shows; null values if the sensors have gone quiet. */
    fun view(): PhoneMotion {
        val heard = running && SystemClock.elapsedRealtime() - heardAt < Session.STALE_MS
        return PhoneMotion(if (heard) phoneCal.calHold else null, if (heard) phoneCal.accelWait else null, meter.trail, phoneLimits.all)
    }

    fun clearLimits() = phoneLimits.clear()

    /** Starts the calibration from nothing. */
    fun forget() {
        phoneCal = PhoneCal()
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
        if (PhoneRecorder.allowed(context)) try {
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
        const val SAMPLE_US = 10_000                // 100 Hz, as the car's IMU
        const val STEP_NS = 95_000_000L             // 10 dots a second, as the car sends
    }
}
