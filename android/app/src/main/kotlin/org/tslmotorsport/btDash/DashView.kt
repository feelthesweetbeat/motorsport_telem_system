// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.Canvas
import android.os.SystemClock
import android.view.MotionEvent
import android.view.View
import telemetry.Dash
import telemetry.FlagBlink

/**
 * The driving screen. [strip] is the height left at the top for the menu button;
 * [onGMeter] is called when the g-meter is tapped.
 */
@SuppressLint("ViewConstructor")                // only ever made in code
class DashView(context: Context, private val strip: Float, private val onGMeter: () -> Unit) : View(context) {
    private val painter = DashPainter()
    private var dash = Dash.of(null, emptyMap(), true)
    private var status = ""
    private var live = false
    private var blinkOn = false
    private val flagBlink = FlagBlink()
    private var flagOn = true
    private var cutLeft = 0f
    private var cutRight = 0f

    fun show(d: Dash, status: String, live: Boolean, blinkOn: Boolean) {
        dash = d; this.status = status; this.live = live; this.blinkOn = blinkOn
        flagOn = flagBlink.lit(d.flag, SystemClock.elapsedRealtime())
        invalidate()
    }

    fun keepClear(left: Int, right: Int) {
        cutLeft = left.toFloat(); cutRight = right.toFloat()
        invalidate()
    }

    override fun onTouchEvent(e: MotionEvent): Boolean {
        val inside = painter.gBox.contains(e.x, e.y)
        if (e.actionMasked == MotionEvent.ACTION_UP && inside) performClick()
        return inside || super.onTouchEvent(e)
    }

    /** The g-meter is the only thing here to press. */
    override fun performClick(): Boolean {
        super.performClick()
        onGMeter()
        return true
    }

    override fun onDraw(canvas: Canvas) =
        painter.draw(canvas, width.toFloat(), height.toFloat(), strip, cutLeft, cutRight, dash, status, live, blinkOn,
            flagOn)
}
