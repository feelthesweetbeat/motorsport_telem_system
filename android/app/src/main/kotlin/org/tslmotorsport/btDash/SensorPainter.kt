// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RectF
import android.graphics.Typeface
import telemetry.AxisTrace
import java.util.Locale

/** Draws the phone's own sensors: GPS as text on the left, accelerometer and gyro as plots. */
class SensorPainter {
    private val paint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val box = RectF()
    private val path = Path()
    private val bold = Typeface.create(Typeface.SANS_SERIF, Typeface.BOLD)

    /** [strip], [left] and [right] are kept clear, as on the driving screen. */
    fun draw(c: Canvas, w: Float, h: Float, strip: Float, left: Float, right: Float,
             status: String, live: Boolean, gps: List<Pair<String, String>>, accel: AxisTrace, gyro: AxisTrace) {
        c.drawColor(BLACK)
        val gap = h * 0.025f
        val x0 = left + gap
        val x1 = w - right - gap
        val bottom = h - gap
        paint.color = if (live) GREEN else RED
        c.drawCircle(x0 + strip * 0.25f, strip / 2, strip * 0.13f, paint)
        text(c, status, x0 + strip * 0.55f, strip / 2, (x1 - x0) * 0.7f, strip * 0.4f, WHITE, Paint.Align.LEFT)

        val split = x0 + (x1 - x0) * 0.33f
        gps(c, gps, x0, strip, split, bottom)
        val mid = (strip + bottom) / 2
        plot(c, "PHONE ACCEL, g", "%.2f", accel, split + gap, strip, x1, mid - gap / 2)
        plot(c, "PHONE GYRO, deg/s", "%.1f", gyro, split + gap, mid + gap / 2, x1, bottom)
    }

    private fun gps(c: Canvas, rows: List<Pair<String, String>>, l: Float, t: Float, r: Float, b: Float) {
        tile(c, l, t, r, b)
        val pad = (r - l) * 0.05f
        val row = (b - t) / (rows.size + 1)
        text(c, "PHONE GPS", l + pad, t + row * 0.5f, r - l - 2 * pad, row * 0.42f, GREY, Paint.Align.LEFT)
        rows.forEachIndexed { i, (name, value) ->
            val y = t + row * (i + 1.45f)
            text(c, name, l + pad, y, (r - l) * 0.32f, row * 0.36f, GREY, Paint.Align.LEFT)
            text(c, value, r - pad, y, (r - l) * 0.56f, row * 0.52f, WHITE, Paint.Align.RIGHT)
        }
    }

    private fun plot(c: Canvas, title: String, format: String, a: AxisTrace, l: Float, t: Float, r: Float, b: Float) {
        tile(c, l, t, r, b)
        val size = (b - t) * 0.105f
        val pad = size * 0.6f
        val top = t + size * 1.9f
        val low = b - size * 1.6f
        val x0 = l + size * 3.4f
        val x1 = r - pad
        text(c, title, l + pad, t + size, (r - l) * 0.4f, size, GREY, Paint.Align.LEFT)
        val column = (r - l) * 0.17f
        for (k in 0..2) text(c, "XYZ".substring(k, k + 1) + " " + (a.last?.let { String.format(Locale.US, format, it.v[k]) } ?: "-"),
            x1 - column * (2 - k), t + size, column * 0.95f, size * 1.15f, AXES[k], Paint.Align.RIGHT)

        val scale = a.scale
        fun y(v: Double) = (low + top) / 2 - (v.coerceIn(-scale, scale) / scale).toFloat() * (low - top) / 2
        paint.style = Paint.Style.STROKE
        paint.strokeWidth = size * 0.05f
        for (q in listOf(-1.0, -0.5, 0.0, 0.5, 1.0)) {
            paint.color = if (q == 0.0) GREY else GRID
            c.drawLine(x0, y(q * scale), x1, y(q * scale), paint)
        }
        paint.style = Paint.Style.FILL
        for (q in listOf(-1.0, -0.5, 0.0, 0.5, 1.0)) {
            val v = q * scale
            text(c, if (v % 1.0 == 0.0) "%d".format(Locale.US, v.toInt()) else "%.1f".format(Locale.US, v),
                x0 - pad * 0.6f, y(v), size * 2.6f, size * 0.85f, GREY, Paint.Align.RIGHT)
        }
        val under = b - size * 0.75f
        text(c, "-${AxisTrace.SPAN_S} s", x0, under, size * 4, size * 0.85f, GREY, Paint.Align.LEFT)
        text(c, "now", x1, under, size * 4, size * 0.85f, GREY, Paint.Align.RIGHT)

        val end = a.last?.ns ?: return
        paint.style = Paint.Style.STROKE
        paint.strokeWidth = size * 0.13f
        for (k in 0..2) {
            path.reset()
            a.points.forEachIndexed { i, p ->
                val x = x1 - ((end - p.ns) / 1e9 / AxisTrace.SPAN_S).toFloat() * (x1 - x0)
                if (i == 0) path.moveTo(x, y(p.v[k])) else path.lineTo(x, y(p.v[k]))
            }
            paint.color = AXES[k]
            c.drawPath(path, paint)
        }
        paint.style = Paint.Style.FILL
    }

    private fun tile(c: Canvas, l: Float, t: Float, r: Float, b: Float) {
        paint.color = TILE
        box.set(l, t, r, b)
        c.drawRoundRect(box, 14f, 14f, paint)
    }

    private fun text(c: Canvas, s: String, x: Float, y: Float, maxWidth: Float, size: Float, ink: Int, align: Paint.Align) {
        paint.typeface = bold
        paint.textAlign = align
        paint.color = ink
        paint.textSize = size
        val wide = paint.measureText(s)
        if (wide > maxWidth) paint.textSize = size * maxWidth / wide
        c.drawText(s, x, y + paint.textSize * 0.36f, paint)
    }

    private companion object {
        const val BLACK = 0xFF000000.toInt()
        const val WHITE = 0xFFFFFFFF.toInt()
        const val GREY = 0xFF9AA0A6.toInt()
        const val GRID = 0xFF3A3F44.toInt()
        const val TILE = 0xFF1E2124.toInt()
        const val GREEN = 0xFF00C853.toInt()
        const val RED = 0xFFE53935.toInt()
        /** X, Y, Z. */
        val AXES = intArrayOf(0xFFFF6E6E.toInt(), 0xFF5BE37D.toInt(), 0xFF64B5FF.toInt())
    }
}
