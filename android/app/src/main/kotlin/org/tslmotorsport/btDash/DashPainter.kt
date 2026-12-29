// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.RectF
import android.graphics.Typeface
import telemetry.Dash
import telemetry.GMeter
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/** Draws the driving screen. What to show is decided in [Dash]; this only places and colours it. */
class DashPainter {
    private val paint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val box = RectF()
    /** Where the g-meter was last drawn; empty while it is not showing. */
    val gBox = RectF()
    private val bold = Typeface.create(Typeface.SANS_SERIF, Typeface.BOLD)

    /**
     * [strip] is the height kept for the status line and the menu button;
     * [left] and [right] keep the tiles clear of a camera cutout. The delta bar
     * ignores those: it spans the whole screen, with zero at its centre.
     */
    fun draw(c: Canvas, w: Float, h: Float, strip: Float, left: Float, right: Float,
             d: Dash, status: String, live: Boolean, blinkOn: Boolean, flagOn: Boolean) {
        c.drawColor(BLACK)
        val gap = h * 0.025f
        val x0 = left + gap
        val x1 = w - right - gap
        val tileBottom = h * 0.63f

        paint.color = if (live) GREEN else RED
        c.drawCircle(x0 + strip * 0.25f, strip / 2, strip * 0.13f, paint)
        text(c, status, x0 + strip * 0.55f, strip / 2, (x1 - x0) * 0.7f, strip * 0.4f, WHITE, Paint.Align.LEFT)

        val side = (x1 - x0 - 2 * gap) * 0.31f
        gBox.setEmpty()
        if (d.g.isEmpty()) cal(c, d, x0, strip, x0 + side, tileBottom)
        else gMeter(c, d, x0, strip, x0 + side, tileBottom)
        pit(c, d, x1 - side, strip, x1, tileBottom, blinkOn)
        val m0 = x0 + side + gap
        val m1 = x1 - side - gap
        val split = strip + (tileBottom - strip) * 0.58f
        val lapStart = m1 - (m1 - m0) * 0.25f
        lastLap(c, d, m0, strip, lapStart - gap, split - gap / 2)
        lap(c, d, lapStart, strip, m1, split - gap / 2)
        flag(c, d, m0, split + gap / 2, m1, tileBottom, flagOn)
        delta(c, d, w, tileBottom + gap, h)
    }

    private fun flag(c: Canvas, d: Dash, l: Float, t: Float, r: Float, b: Float, flagOn: Boolean) {
        val (fill, ink) = when (d.flag) {
            'G' -> if (flagOn) GREEN to BLACK else UNLIT_GREEN to WHITE
            'Y' -> if (flagOn) YELLOW to BLACK else DARK_YELLOW to WHITE
            'R' -> (if (flagOn) RED else DARK_RED) to WHITE
            else -> TILE to GREY
        }
        tile(c, l, t, r, b, fill)
        label(c, "FLAG", l, t, r, b, ink)
        if (d.flag == null) text(c, "-", (l + r) / 2, (t + b) / 2, (r - l) * 0.86f, (b - t) * 0.36f, ink)
    }

    private fun pit(c: Canvas, d: Dash, l: Float, t: Float, r: Float, b: Float, blinkOn: Boolean) {
        val x = (l + r) / 2
        val wide = (r - l) * 0.86f
        val tall = b - t
        if (d.pitCalled != true) {
            times(c, d, l, t, r, b)
            return
        }
        // Too fast flashes red; a call with no limit flashes, as on the HUD.
        val fill = when {
            d.tooFast -> if (blinkOn) RED else DARK_RED
            d.pitLimit == 0 && !blinkOn -> DARK_AMBER
            else -> AMBER
        }
        val ink = if (fill == AMBER) BLACK else WHITE
        tile(c, l, t, r, b, fill)
        if (d.pitLimit == 0) {
            text(c, "PIT NOW", x, (t + b) / 2, wide, tall * 0.36f, ink)
            return
        }
        text(c, "PIT NOW", x, t + tall * 0.16f, wide, tall * 0.17f, ink)
        text(c, "${d.pitLimit}", x, t + tall * 0.49f, wide, tall * 0.46f, ink)
        text(c, if (d.tooFast) "TOO FAST" else "mph limit", x, t + tall * 0.84f, wide, tall * 0.17f, ink)
    }

    /** In the PIT tile while there is no call: the sectors, then the session's laps. */
    private fun times(c: Canvas, d: Dash, l: Float, t: Float, r: Float, b: Float) {
        tile(c, l, t, r, b, TILE)
        val wide = r - l
        val row = (b - t) / 7.4f
        val left = l + wide * 0.05f
        val right = r - wide * 0.05f
        val refX = l + wide * 0.56f
        fun y(i: Int) = t + row * (i + 0.6f)
        text(c, "REF", refX, y(0), wide * 0.3f, row * 0.55f, GREY, Paint.Align.RIGHT)
        text(c, "LIVE", right, y(0), wide * 0.3f, row * 0.55f, GREY, Paint.Align.RIGHT)
        d.sectors.forEachIndexed { i, s ->
            val ink = when (s.mark) {
                Dash.Mark.BEAT_REF -> if (s.old) DARK_PURPLE else PURPLE
                Dash.Mark.SESSION_BEST -> if (s.old) DARK_GREEN else GREEN
                Dash.Mark.NONE -> if (s.old || s.time == null) GREY else WHITE
            }
            text(c, "S${i + 1}", left, y(i + 1), wide * 0.15f, row * 0.7f, GREY, Paint.Align.LEFT)
            text(c, s.ref ?: "-", refX, y(i + 1), wide * 0.36f, row * 0.85f, if (s.ref == null) GREY else WHITE, Paint.Align.RIGHT)
            text(c, s.time ?: "-", right, y(i + 1), wide * 0.36f, row * 0.85f, ink, Paint.Align.RIGHT)
        }
        paint.color = GREY
        c.drawRect(left, t + row * 4.18f, right, t + row * 4.22f, paint)
        listOf("BEST" to d.bestLap, "REF LAP" to d.refLap, "OPTIMAL" to d.optimal).forEachIndexed { i, (name, v) ->
            val at = y(i + 4) + row * 0.25f
            text(c, name, left, at, wide * 0.42f, row * 0.55f, GREY, Paint.Align.LEFT)
            text(c, v ?: "-", right, at, wide * 0.48f, row * 0.85f, if (v == null) GREY else WHITE, Paint.Align.RIGHT)
        }
    }

    private fun lastLap(c: Canvas, d: Dash, l: Float, t: Float, r: Float, b: Float) {
        tile(c, l, t, r, b, TILE)
        label(c, "LAST LAP", l, t, r, b, GREY)
        text(c, d.lastLap ?: "-", (l + r) / 2, t + (b - t) * 0.43f, (r - l) * 0.9f, (b - t) * 0.42f,
            if (d.lastLap == null) GREY else WHITE)
        text(c, d.lapNow ?: "-", (l + r) / 2, t + (b - t) * 0.82f, (r - l) * 0.9f, (b - t) * 0.3f,
            if (d.lapNow == null) GREY else WHITE)
    }

    private fun lap(c: Canvas, d: Dash, l: Float, t: Float, r: Float, b: Float) {
        tile(c, l, t, r, b, TILE)
        val ink = if (d.lap == null) GREY else WHITE
        val tall = b - t
        text(c, "LAP", (l + r) / 2, t + tall * 0.13f, (r - l) * 0.86f, tall * 0.13f, GREY)
        text(c, d.lap?.toString() ?: "-", (l + r) / 2, t + tall * 0.54f, (r - l) * 0.86f, tall * 0.5f, ink)
    }

    private fun cal(c: Canvas, d: Dash, l: Float, t: Float, r: Float, b: Float) {
        val x = (l + r) / 2
        val y = (t + b) / 2
        val wide = (r - l) * 0.9f
        val tall = b - t
        val left = d.calLeft
        val wait = d.accelWait ?: 0
        if (left == null || left == 0) {
            tile(c, l, t, r, b, TILE)
            when {
                left == null -> text(c, "CAL  -", x, y, wide, tall * 0.34f, GREY)
                wait > 0 -> {
                    text(c, "CAL OK", x, t + tall * 0.33f, wide, tall * 0.34f, GREEN)
                    text(c, "accel $wait% to go", x, t + tall * 0.74f, wide, tall * 0.22f, GREY)
                }
                else -> text(c, "CAL OK", x, y, wide, tall * 0.4f, GREEN)
            }
            return
        }
        tile(c, l, t, r, b, AMBER)
        text(c, "HOLD STILL", x, t + tall * 0.33f, wide, tall * 0.36f, BLACK)
        // Eight blocks, filling as the calibration completes.
        val step = wide / 8
        for (i in 0 until 8) {
            paint.color = if (i < 8 - left) BLACK else DARK_AMBER
            val bx = x - wide / 2 + i * step
            c.drawRect(bx + step * 0.06f, t + tall * 0.64f, bx + step * 0.94f, t + tall * 0.84f, paint)
        }
    }

    /**
     * Takes the CAL tile once the calibration is over: rings at 0.5, 1 and
     * [G_SPAN] g, the dot with its fading tail, and the most g seen in each
     * direction as a closed curve, purple where this lap raised it.
     */
    private fun gMeter(c: Canvas, d: Dash, l: Float, t: Float, r: Float, b: Float) {
        tile(c, l, t, r, b, TILE)
        gBox.set(l, t, r, b)
        val x = (l + r) / 2
        val y = (t + b) / 2
        val radius = minOf(b - t, r - l) * 0.485f
        paint.color = BLACK
        c.drawCircle(x, y, radius, paint)

        paint.style = Paint.Style.STROKE
        paint.color = DIM
        paint.strokeWidth = radius * 0.01f
        c.drawLine(x - radius, y, x + radius, y, paint)
        c.drawLine(x, y - radius, x, y + radius, paint)
        c.drawCircle(x, y, radius * 0.5f / G_SPAN, paint)
        c.drawCircle(x, y, radius / G_SPAN, paint)
        paint.color = GREY
        paint.strokeWidth = radius * 0.02f
        c.drawCircle(x, y, radius, paint)

        // Beyond the scale everything stays on the rim.
        fun place(right: Double, up: Double): Pair<Float, Float> {
            val g = hypot(right, up).toFloat()
            val k = radius / maxOf(g, G_SPAN)
            return x + right.toFloat() * k to y - up.toFloat() * k
        }
        paint.strokeCap = Paint.Cap.ROUND
        // Directions not driven yet are bridged, not drawn as zero.
        val edge = d.gLimits.withIndex().filter { it.value.g > 0 }.map { (i, most) ->
            val a = 2 * PI * i / d.gLimits.size
            place(most.g * cos(a), most.g * sin(a)) to most.raised
        }
        // Each direction colours the curve half way to its neighbours; the raised ones go on top.
        for (raised in listOf(false, true)) {
            paint.color = if (raised) PURPLE else WHITE
            paint.strokeWidth = radius * if (raised) 0.03f else 0.018f
            edge.forEachIndexed { i, (at, up) ->
                if (up == raised) for (next in listOf(edge[(i + 1) % edge.size], edge[(i + edge.size - 1) % edge.size])) {
                    val (ax, ay) = at
                    val (bx, by) = next.first
                    c.drawLine(ax, ay, (ax + bx) / 2, (ay + by) / 2, paint)
                }
            }
        }
        d.g.zipWithNext { from, to ->
            val fresh = (1 - to.age / GMeter.TAIL_S).toFloat().coerceIn(0f, 1f)
            val (ax, ay) = place(from.right, from.up)
            val (bx, by) = place(to.right, to.up)
            paint.color = ((fresh * 255).toInt() shl 24) or (RED and 0xFFFFFF)
            paint.strokeWidth = radius * (0.02f + 0.045f * fresh)
            c.drawLine(ax, ay, bx, by, paint)
        }
        paint.style = Paint.Style.FILL
        val (dx, dy) = d.g.last().let { place(it.right, it.up) }
        paint.color = WHITE
        c.drawCircle(dx, dy, radius * 0.08f, paint)
        paint.color = RED
        c.drawCircle(dx, dy, radius * 0.06f, paint)
    }

    /** Zero in the middle; slower fills left in red, faster fills right in green. */
    private fun delta(c: Canvas, d: Dash, w: Float, t: Float, b: Float) {
        val tall = b - t
        val mid = w / 2
        val barTop = t + tall * 0.42f
        val barBottom = t + tall * 0.82f
        val v = d.deltaText
        val ink = when { v == null -> GREY; v == "0.0" -> WHITE; d.bar < 0 -> RED; else -> GREEN }
        text(c, v ?: "no delta", mid, t + tall * 0.19f, w * 0.3f, tall * if (v == null) 0.2f else 0.42f, ink)
        val edge = w * 0.04f
        text(c, "SLOWER", edge, t + tall * 0.24f, w * 0.25f, tall * 0.17f, GREY, Paint.Align.LEFT)
        text(c, "FASTER", w - edge, t + tall * 0.24f, w * 0.25f, tall * 0.17f, GREY, Paint.Align.RIGHT)

        paint.color = TILE
        c.drawRect(0f, barTop, w, barBottom, paint)
        val end = mid + (d.bar * mid).toFloat()
        paint.color = ink
        if (v != null) c.drawRect(minOf(mid, end), barTop, maxOf(mid, end), barBottom, paint)

        val span = Dash.DELTA_SPAN_S.toInt()
        for (s in -span..span) {
            val x = mid + mid * s / span
            if (abs(s) < span) {
                val half = if (s == 0) w * 0.003f else w * 0.001f
                paint.color = if (s == 0) WHITE else GREY
                c.drawRect(x - half, barTop - (if (s == 0) tall * 0.03f else 0f), x + half, barBottom, paint)
                text(c, "${abs(s)}", x, t + tall * 0.91f, w * 0.1f, tall * 0.13f, GREY)
            } else {
                text(c, "$span s", if (s < 0) edge else w - edge, t + tall * 0.91f, w * 0.1f, tall * 0.13f, GREY,
                    if (s < 0) Paint.Align.LEFT else Paint.Align.RIGHT)
            }
        }
    }

    private fun tile(c: Canvas, l: Float, t: Float, r: Float, b: Float, fill: Int) {
        paint.color = fill
        box.set(l, t, r, b)
        val round = maxOf((r - l) * 0.04f, (b - t) * 0.06f)
        c.drawRoundRect(box, round, round, paint)
    }

    private fun label(c: Canvas, s: String, l: Float, t: Float, r: Float, b: Float, ink: Int) {
        val size = minOf((b - t) * 0.17f, (r - l) * 0.09f)
        text(c, s, l + size * 0.7f, t + size * 0.95f, r - l, size, ink, Paint.Align.LEFT)
    }

    /** One line, centred on [y] by its capitals, shrunk if it would be wider than [maxWidth]. */
    private fun text(c: Canvas, s: String, x: Float, y: Float, maxWidth: Float, size: Float, ink: Int,
                     align: Paint.Align = Paint.Align.CENTER) {
        paint.typeface = bold
        paint.textAlign = align
        paint.color = ink
        paint.textSize = size
        val wide = paint.measureText(s)
        if (wide > maxWidth) paint.textSize = size * maxWidth / wide
        c.drawText(s, x, y + paint.textSize * 0.36f, paint)
    }

    private companion object {
        /** The g-meter's rim. */
        const val G_SPAN = 1.5f
        const val BLACK = 0xFF000000.toInt()
        const val WHITE = 0xFFFFFFFF.toInt()
        const val GREY = 0xFF9AA0A6.toInt()
        const val DIM = 0xFF50555A.toInt()
        const val TILE = 0xFF1E2124.toInt()
        const val GREEN = 0xFF00C853.toInt()
        const val DARK_GREEN = 0xFF1B8A48.toInt()
        const val PURPLE = 0xFFD070FF.toInt()
        const val DARK_PURPLE = 0xFF9250B4.toInt()
        const val YELLOW = 0xFFFFD600.toInt()
        const val UNLIT_GREEN = 0xFF00401A.toInt()
        const val DARK_YELLOW = 0xFF4A3F00.toInt()
        const val RED = 0xFFFF1F1F.toInt()
        const val DARK_RED = 0xFF5A0000.toInt()
        const val AMBER = 0xFFFF9100.toInt()
        const val DARK_AMBER = 0xFF7A4500.toInt()
    }
}
