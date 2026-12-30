// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.Canvas
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.GnssStatus
import android.location.Location
import android.location.LocationManager
import android.location.OnNmeaMessageListener
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.view.MotionEvent
import android.view.View
import android.widget.FrameLayout
import telemetry.AxisTrace
import telemetry.PhoneGps
import kotlin.math.abs

/**
 * The phone's own sensors, live. Listens only between [start] and [stop], for
 * itself: the phone log has its own listeners and neither disturbs the other.
 */
@SuppressLint("ViewConstructor")                // only ever made in code
class SensorView(context: Context, private val strip: Float) : View(context) {
    private val painter = SensorPainter()
    private val sensors = context.getSystemService(SensorManager::class.java)
    private val location = context.getSystemService(LocationManager::class.java)
    private val main = Handler(Looper.getMainLooper())
    private var accel = AxisTrace(ACCEL_STEPS)
    private var gyro = AxisTrace(GYRO_STEPS)
    private var gps = PhoneGps()
    private var status = ""
    private var live = false
    private var cutLeft = 0f
    private var cutRight = 0f
    var running = false; private set

    private val sensorListener = object : SensorEventListener {
        override fun onSensorChanged(e: SensorEvent) {
            val (to, unit) = if (e.sensor.type == Sensor.TYPE_ACCELEROMETER) accel to 1 / 9.80665 else gyro to 180 / Math.PI
            to.add(e.timestamp, e.values[0] * unit, e.values[1] * unit, e.values[2] * unit)
        }
        override fun onAccuracyChanged(s: Sensor, accuracy: Int) {}
    }

    private val fixListener = object : FixListener() {
        override fun onLocationChanged(l: Location) = gps.fix(SystemClock.elapsedRealtime(), l.latitude, l.longitude,
            l.speed.toDouble().takeIf { l.hasSpeed() }, l.accuracy.toDouble().takeIf { l.hasAccuracy() })
        override fun onProviderEnabled(p: String) { gps.trouble = null }
        override fun onProviderDisabled(p: String) { gps.trouble = PhoneGps.Trouble.OFF }
    }

    private val satellites = object : GnssStatus.Callback() {
        override fun onSatelliteStatusChanged(s: GnssStatus) =
            gps.satellites((0 until s.satelliteCount).count { s.usedInFix(it) }, s.satelliteCount)
    }

    private val nmea = OnNmeaMessageListener { line, _ -> gps.nmea(line) }

    @SuppressLint("MissingPermission")          // allowed()
    fun start() {
        stop()
        running = true
        accel = AxisTrace(ACCEL_STEPS); gyro = AxisTrace(GYRO_STEPS); gps = PhoneGps()
        for (type in listOf(Sensor.TYPE_ACCELEROMETER, Sensor.TYPE_GYROSCOPE))
            sensors.getDefaultSensor(type)?.let { sensors.registerListener(sensorListener, it, SAMPLE_US, main) }
        if (!PhoneRecorder.allowed(context)) gps.trouble = PhoneGps.Trouble.NO_PERMISSION
        else try {
            if (!PhoneRecorder.gpsOn(context)) gps.trouble = PhoneGps.Trouble.OFF
            location.requestLocationUpdates(LocationManager.GPS_PROVIDER, 0L, 0f, fixListener, Looper.getMainLooper())
            location.registerGnssStatusCallback(satellites, main)
            location.addNmeaListener(nmea, main)
        } catch (_: SecurityException) { gps.trouble = PhoneGps.Trouble.NO_PERMISSION
        } catch (_: IllegalArgumentException) { }   // no GPS in this device
        invalidate()
    }

    fun stop() {
        if (!running) return
        running = false
        sensors.unregisterListener(sensorListener)
        location.removeUpdates(fixListener)
        location.unregisterGnssStatusCallback(satellites)
        location.removeNmeaListener(nmea)
    }

    fun show(status: String, live: Boolean) { this.status = status; this.live = live }

    fun keepClear(left: Int, right: Int) {
        cutLeft = left.toFloat(); cutRight = right.toFloat()
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        painter.draw(canvas, width.toFloat(), height.toFloat(), strip, cutLeft, cutRight, status, live,
            gps.rows(SystemClock.elapsedRealtime()), accel, gyro)
        if (running) postInvalidateDelayed(FRAME_MS)
    }

    private companion object {
        const val SAMPLE_US = 20_000            // 50 Hz; more only while the phone log asks for it
        const val FRAME_MS = 33L
        val ACCEL_STEPS = listOf(1.0, 2.0, 4.0, 8.0, 16.0)                      // g
        val GYRO_STEPS = listOf(10.0, 50.0, 100.0, 250.0, 500.0, 1000.0, 2500.0) // deg/s
    }
}

/** Calls [onSwipe] once per sideways swipe, and takes that touch away from whatever is under it. */
@SuppressLint("ViewConstructor")
class SwipeLayout(context: Context, private val onSwipe: (left: Boolean) -> Unit) : FrameLayout(context) {
    /** Off where a swipe means something else, or nothing. */
    var swipes = false
    private val far = 60 * resources.displayMetrics.density
    private var x0 = 0f
    private var y0 = 0f
    private var watching = false
    private var taken = false

    override fun dispatchTouchEvent(e: MotionEvent): Boolean {
        when (e.actionMasked) {
            MotionEvent.ACTION_DOWN -> { x0 = e.x; y0 = e.y; watching = swipes; taken = false }
            MotionEvent.ACTION_POINTER_DOWN -> watching = false
            MotionEvent.ACTION_MOVE -> {
                val dx = e.x - x0
                if (watching && abs(dx) > far && abs(dx) > 2 * abs(e.y - y0)) {
                    watching = false
                    taken = true
                    val cancel = MotionEvent.obtain(e).apply { action = MotionEvent.ACTION_CANCEL }
                    super.dispatchTouchEvent(cancel)
                    cancel.recycle()
                    onSwipe(dx < 0)
                }
            }
        }
        if (!taken) super.dispatchTouchEvent(e)
        return true                             // or the rest of the touch would not come
    }
}
