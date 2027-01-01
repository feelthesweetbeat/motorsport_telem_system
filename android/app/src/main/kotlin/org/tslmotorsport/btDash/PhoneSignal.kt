// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.annotation.SuppressLint
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.location.GnssMeasurementsEvent
import android.location.GnssStatus
import android.location.LocationManager
import android.os.BatteryManager
import android.os.Build
import android.os.Handler
import telemetry.Battery
import telemetry.GpsSignal
import java.util.TreeMap
import kotlin.math.roundToInt

/**
 * How strongly the satellites come in, and the receiver's gain, about once a second on
 * [handler] while something has asked for GPS fixes. Many phones do not give the gain.
 */
class PhoneSignal(context: Context, private val handler: Handler,
                  private val onSatellites: (GpsSignal) -> Unit, private val onGain: (Map<Int, Double>) -> Unit) {
    private val gps = context.getSystemService(LocationManager::class.java)

    private val satellites = object : GnssStatus.Callback() {
        override fun onSatelliteStatusChanged(s: GnssStatus) = onSatellites(GpsSignal.of((0 until s.satelliteCount).map {
            GpsSignal.Sat(s.usedInFix(it), s.hasCarrierFrequencyHz(it) && s.getCarrierFrequencyHz(it) < 1.3e9f, s.getCn0DbHz(it).toDouble())
        }))
    }

    private val measurements = object : GnssMeasurementsEvent.Callback() {
        override fun onGnssMeasurementsReceived(e: GnssMeasurementsEvent) {
            var all = if (Build.VERSION.SDK_INT >= 33) e.gnssAutomaticGainControls.map { it.carrierFrequencyHz / 1e6 to it.levelDb } else emptyList()
            @Suppress("DEPRECATION")                // the only way before Android 13
            if (all.isEmpty()) all = e.measurements.filter { it.hasAutomaticGainControlLevelDb() && it.hasCarrierFrequencyHz() }
                .map { it.carrierFrequencyHz / 1e6 to it.automaticGainControlLevelDb }
            if (all.isNotEmpty()) onGain(all.groupBy({ it.first.roundToInt() }, { it.second }).mapValuesTo(TreeMap()) { it.value.average() })
        }
    }

    @SuppressLint("MissingPermission")              // the caller has checked, or gets nothing
    fun start() {
        try {
            gps.registerGnssStatusCallback(satellites, handler)
            gps.registerGnssMeasurementsCallback(measurements, handler)
        } catch (_: SecurityException) { }
    }

    fun stop() {
        gps.unregisterGnssStatusCallback(satellites)
        gps.unregisterGnssMeasurementsCallback(measurements)
    }

    companion object {
        /** Null if Android does not say. */
        fun battery(c: Context): Battery? {
            val i = c.registerReceiver(null, IntentFilter(Intent.ACTION_BATTERY_CHANGED)) ?: return null
            val level = i.getIntExtra(BatteryManager.EXTRA_LEVEL, -1)
            val full = i.getIntExtra(BatteryManager.EXTRA_SCALE, 100)
            if (level < 0 || full <= 0) return null
            val status = i.getIntExtra(BatteryManager.EXTRA_STATUS, -1)
            return Battery(level * 100 / full, i.getIntExtra(BatteryManager.EXTRA_PLUGGED, 0),
                status == BatteryManager.BATTERY_STATUS_CHARGING || status == BatteryManager.BATTERY_STATUS_FULL)
        }
    }
}
