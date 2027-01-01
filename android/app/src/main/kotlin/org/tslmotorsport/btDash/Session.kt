// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.annotation.SuppressLint
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothSocket
import android.os.SystemClock
import telemetry.CarState
import telemetry.DemoStream
import telemetry.Frame
import telemetry.GLimit
import telemetry.GLimits
import telemetry.GMeter
import telemetry.GPoint
import telemetry.PitCall
import telemetry.PitCommands
import telemetry.RelayLink
import telemetry.Schema
import telemetry.Sectors
import telemetry.TelemetryStream
import java.io.IOException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.UUID
import java.util.concurrent.Executors

enum class Link { DEMO, CONNECTING, CONNECTED, RETRYING }

/** What the screen needs, copied so the UI never touches the decoder's thread. */
class Snapshot(
    val link: Link, val schema: Schema?, val frame: Frame?, val frameAt: Long,
    val frames: Long, val crcRejects: Long, val missed: Long, val lastText: String,
    val track: Pair<Int, String>?, val sectors: Sectors?, val car: CarState?,
    val g: List<GPoint>, val gLimits: List<GLimit>,
    /** From the pit by way of the ESP32 alone; null with the Due, which has it in its frames. */
    val call: PitCall? = null, val heardAt: Long = 0,
)

/** Every time the screen went blank and came back, newest first. Kept until the app is closed. */
object Dropouts {
    @Volatile var log: List<String> = emptyList(); private set

    fun add(line: String) {
        val at = SimpleDateFormat("HH:mm:ss", Locale.US).format(Date())
        log = (listOf("$at $line") + log).take(50)
    }
}

/** A source of telemetry, decoded on its own thread until [stop]. */
abstract class Session(name: String, private var link: Link, private val gLimits: GLimits) {
    @Volatile var latest = Snapshot(link, null, null, 0, 0, 0, 0, "", null, null, null, emptyList(), emptyList()); private set
    @Volatile protected var stopped = false; private set

    /** Sees every frame, on the decoder's thread. */
    @Volatile var tap: ((Frame, Schema?) -> Unit)? = null

    private var frame: Frame? = null
    private var frameAt = 0L
    private val gMeter = GMeter(gLimits)
    private var lastText = ""
    private var schema: Schema? = null         // kept over a dropout, for the greyed-out table
    protected val stream = TelemetryStream(
        onFrame = ::onFrame,
        onText = { lastText = it },
        onSchema = { schema = it },
    )
    /** Why the link was lost, until frames are back. */
    protected var lostBecause: String? = null
    private var bytesSinceFrame = 0L

    private fun onFrame(f: Frame) {
        val now = SystemClock.elapsedRealtime()
        val before = frame
        if (before != null && now - frameAt > STALE_MS) {
            // A small step of the car's clock over a long gap means the data was
            // held up on the way; an equal one means it was never sent or was lost.
            Dropouts.add(String.format(Locale.US, "%.1f s, %s; car clock %+.1f s, %d bytes",
                (now - frameAt) / 1000.0, lostBecause?.let { "link lost: $it" } ?: "link stayed up",
                (f.uptimeMs - before.uptimeMs) / 1000.0, bytesSinceFrame))
        }
        lostBecause = null
        bytesSinceFrame = 0
        frame = f
        frameAt = now
        gMeter.add(f, now, stream.car?.sessions)
        tap?.invoke(f, schema)
    }

    private val thread = Thread({
        try { run() } catch (_: InterruptedException) { /* stop() */ }
    }, name)

    protected abstract fun run()

    /** Sends the car a command. Its effect shows in [Snapshot.car], or not at all. */
    open fun command(line: String) {}

    /** Starts the g-meter's limits again from here. */
    fun clearLimits() = gLimits.clear()

    /** The pit wants the phone's log started (true) or stopped, or asks about it (null). Not on the UI thread. */
    @Volatile var onLog: ((Boolean?) -> Unit)? = null
    /** A line for the pit, if this phone is what speaks to it. */
    open fun toPit(line: String) {}
    protected open val call: PitCall? get() = null

    fun start() = thread.start()

    open fun stop() {
        stopped = true
        thread.interrupt()
    }

    protected fun feed(bytes: ByteArray, n: Int = bytes.size) {
        bytesSinceFrame += n
        stream.feed(bytes, n)
        publish()
    }

    protected fun setLink(l: Link) {
        link = l
        publish()
    }

    protected fun publish() {
        latest = Snapshot(link, schema, frame, frameAt, stream.frames,
            stream.crcRejects, stream.missed, lastText, stream.track, stream.sectors, stream.car,
            gMeter.trail, gLimits.all, call, SystemClock.elapsedRealtime())
    }

    companion object {
        /** No frame for this long and the display goes blank. */
        const val STALE_MS = 1000L
    }
}

/** The synthetic car. */
class DemoSession : Session("demo", Link.DEMO, GLimits()) {
    override fun run() {
        val demo = DemoStream()
        feed(demo.schema)
        val start = SystemClock.elapsedRealtime()
        var k = 0
        while (!stopped) {
            feed(demo.tick(k++))
            val wait = start + k * 100L - SystemClock.elapsedRealtime()
            if (wait > 0) Thread.sleep(wait)
        }
    }
}

/** Outlives the connection, which ends whenever the app is left. Gone when the app is closed. */
private val carLimits = GLimits()

/**
 * The real car, through the paired Bluetooth relay. Reconnects until stopped. With
 * the Due the relay passes its stream on; without, the ESP32 says so and the phone
 * answers the pit itself. [start] is what the pit last said, [onCall] is told of changes.
 */
@SuppressLint("MissingPermission")              // MainActivity checks before creating one
class BluetoothSession(private val device: BluetoothDevice, start: PitCall, private val onCall: (PitCall) -> Unit) : Session("bluetooth", Link.CONNECTING, carLimits) {
    @Volatile private var socket: BluetoothSocket? = null
    private val answers = Executors.newSingleThreadExecutor()
    private val pit = PitCommands(start, { toPit(it) }) { onLog?.invoke(it) }
    private val relay = RelayLink { bytes ->
        val before = pit.state
        pit.feed(bytes)
        if (pit.state != before) onCall(pit.state)
    }
    @Volatile private var relayOn = false
    override val call get() = if (relayOn) pit.state else null

    override fun toPit(line: String) {
        val s = socket
        if (!relayOn || s == null || stopped) return
        answers.execute { try { send(s, RelayLink.message(RelayLink.RADIO_OUT, "$line\r\n".toByteArray(Charsets.US_ASCII))) } catch (_: IOException) { /* the pit sees no answer */ } }
    }

    override fun run() {
        while (!stopped) {
            try {
                device.createRfcommSocketToServiceRecord(SERIAL_PORT).use { s ->
                    socket = s
                    if (stopped) return
                    s.connect()
                    stream.linkReset(); relay.linkReset(); pit.linkReset(); relayOn = false
                    setLink(Link.CONNECTED)
                    receive(s)
                }
            } catch (e: IOException) {
                if (lostBecause == null) lostBecause = e.message ?: "closed"
                // out of range, relay off, or stop() closed the socket
            } catch (_: SecurityException) {
                // permission withdrawn while running
            }
            if (stopped) return
            setLink(Link.RETRYING)
            Thread.sleep(RETRY_MS)
        }
    }

    override fun stop() {
        super.stop()
        answers.shutdown()
        try { socket?.close() } catch (_: IOException) { }     // unblocks connect() and read()
    }

    private fun receive(s: BluetoothSocket) {
        val buf = ByteArray(2048)
        var askedAt = ask(s)
        var misfits = stream.schemaRejects
        while (!stopped) {
            val n = s.inputStream.read(buf)
            if (n < 0) { lostBecause = "closed by the relay"; return }
            relay.feed(buf, n)
            relayOn = relay.on
            if (relayOn) { publish(); continue }
            feed(buf, n)
            // Sending the list stalls the car's loop for about 0.2 s, so ask again
            // only while it is missing, or if frames stop fitting it.
            val need = stream.schema == null || stream.schemaRejects > misfits
            if (need && SystemClock.elapsedRealtime() - askedAt > ASK_AGAIN_MS) {
                askedAt = ask(s)
                misfits = stream.schemaRejects
            }
        }
    }

    private fun ask(s: BluetoothSocket): Long {
        send(s, "SCHEMA\n".toByteArray(Charsets.US_ASCII))
        return SystemClock.elapsedRealtime()
    }

    /** One command at a time, or two could run into each other. */
    @Synchronized
    private fun send(s: BluetoothSocket, bytes: ByteArray) = s.outputStream.write(bytes)

    /** On its own thread, since a write can block. The first newline ends any junk before it. */
    override fun command(line: String) {
        val s = socket ?: return
        Thread {
            try { send(s, "\n$line\n".toByteArray(Charsets.US_ASCII)) } catch (_: IOException) { /* the screen says there was no answer */ }
        }.start()
    }

    private companion object {
        val SERIAL_PORT: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")
        const val RETRY_MS = 2000L
        const val ASK_AGAIN_MS = 4000L
    }
}
