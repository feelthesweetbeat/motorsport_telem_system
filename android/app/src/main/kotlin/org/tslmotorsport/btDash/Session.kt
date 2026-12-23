// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.os.SystemClock
import telemetry.DemoStream
import telemetry.Frame
import telemetry.Schema
import telemetry.TelemetryStream

/** What the screen needs, copied so the UI never touches the decoder's thread. */
class Snapshot(
    val schema: Schema?, val frame: Frame?, val frameAt: Long,
    val frames: Long, val crcRejects: Long, val missed: Long, val lastText: String,
)

/** Runs the demo stream through the decoder on its own thread until [stop]. */
class DemoSession {
    @Volatile var latest = Snapshot(null, null, 0, 0, 0, 0, ""); private set

    private var frame: Frame? = null
    private var frameAt = 0L
    private var lastText = ""
    private val stream = TelemetryStream(
        onFrame = { frame = it; frameAt = SystemClock.elapsedRealtime() },
        onText = { lastText = it },
    )

    private val thread = Thread({
        val demo = DemoStream()
        feed(demo.schema)
        val start = SystemClock.elapsedRealtime()
        var k = 0
        try {
            while (true) {
                feed(demo.tick(k++))
                val wait = start + k * 100L - SystemClock.elapsedRealtime()
                if (wait > 0) Thread.sleep(wait) else if (Thread.interrupted()) break
            }
        } catch (_: InterruptedException) {
            // stop() was called
        }
    }, "demo")

    fun start() = thread.start()
    fun stop() = thread.interrupt()

    private fun feed(bytes: ByteArray) {
        stream.feed(bytes)
        latest = Snapshot(stream.schema, frame, frameAt, stream.frames,
            stream.crcRejects, stream.missed, lastText)
    }
}
