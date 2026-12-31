// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

/**
 * The anti-aliasing filter between the phone's sensors (200 Hz asked for) and
 * everything that works at 100 Hz ([PhoneCal], [Ins]).
 *
 * Both sensors are integrated by the trapezoidal rule from one [STEP_NS] to the
 * next, and what comes out is the integral over the time: the mean acceleration
 * and turn rate over exactly that stretch, stamped with its end. At 200 Hz this
 * weighs the readings 1-2-1, which is nothing at 100 Hz, where vibration would
 * otherwise fold down to a steady push, and a fortieth or less from 90 Hz up.
 *
 * It costs no delay in velocity or position: [Ins] takes a reading as the mean
 * since the one before, so the sums are complete up to the stamp.
 *
 * A stretch begins and ends on a gyro reading. The accelerometer is read between
 * its own readings there, as many phones do not take the two together; if it is the
 * later one, the stretch waits for it, one reading. Times are the sensors' clock in
 * ns. What the sensor itself has folded down (from above 100 Hz) stays in.
 */
class SensorMeans(private val out: (ns: Long, accel: DoubleArray, gyro: DoubleArray) -> Unit) {
    private class Reading(val ns: Long, val v: DoubleArray)

    private val accels = ArrayDeque<Reading>()   // from the last one before [done] on
    private val ends = ArrayDeque<Reading>()     // stretches with the gyro's mean, until the accelerometer is there
    private var done = 0L                        // the end of the last stretch dealt with
    private var from = 0L                        // the start of the one being collected
    private var last: Reading? = null            // gyro
    private val turned = DoubleArray(3)

    fun accel(ns: Long, x: Double, y: Double, z: Double) {
        val l = accels.lastOrNull()
        if (l != null && ns == l.ns) return
        if (l != null && (ns < l.ns || ns - l.ns > GAP_NS)) accels.clear()
        accels.addLast(Reading(ns, doubleArrayOf(x, y, z)))
        while (ns - accels.first().ns > 2 * GAP_NS) accels.removeFirst()
        flush()
    }

    fun gyro(ns: Long, x: Double, y: Double, z: Double) {
        val r = Reading(ns, doubleArrayOf(x, y, z))
        val l = last
        if (l != null && ns == l.ns) return
        last = r
        if (l == null || ns < l.ns || ns - l.ns > GAP_NS) {
            ends.clear(); turned.fill(0.0)
            from = ns; done = ns
            return
        }
        addArea(turned, l.v, r.v, ns - l.ns)
        // The nearest reading to a full step: a phone gives the rate it likes.
        if (ns - from < STEP_NS - (ns - l.ns) / 2) return
        ends.addLast(Reading(ns, DoubleArray(3) { turned[it] / (ns - from) }))
        turned.fill(0.0)
        from = ns
        if (ns - done > GAP_NS) done = ends.removeFirst().ns       // no accelerometer
        flush()
    }

    private fun flush() {
        while (ends.isNotEmpty() && accels.isNotEmpty() && accels.last().ns >= ends.first().ns) {
            val end = ends.removeFirst()
            val start = done
            done = end.ns
            // It began, or began again, during the stretch: the next one is the first whole one.
            if (accels.first().ns > start) continue
            val sum = DoubleArray(3)
            for (k in 1 until accels.size) {
                val a = accels[k - 1]; val b = accels[k]
                val t0 = maxOf(a.ns, start); val t1 = minOf(b.ns, end.ns)
                if (t1 > t0) addArea(sum, between(a, b, t0), between(a, b, t1), t1 - t0)
            }
            while (accels.size > 1 && accels[1].ns <= end.ns) accels.removeFirst()
            out(end.ns, DoubleArray(3) { sum[it] / (end.ns - start) }, end.v)
        }
    }

    private fun between(a: Reading, b: Reading, ns: Long): DoubleArray {
        val k = (ns - a.ns).toDouble() / (b.ns - a.ns)
        return DoubleArray(3) { a.v[it] + k * (b.v[it] - a.v[it]) }
    }

    private fun addArea(sum: DoubleArray, a: DoubleArray, b: DoubleArray, ns: Long) {
        for (i in 0..2) sum[i] += (a[i] + b[i]) / 2 * ns
    }

    companion object {
        const val STEP_NS = 10_000_000L
        /** Readings missing for longer are not bridged. */
        private const val GAP_NS = 2_000_000_000L
    }
}
