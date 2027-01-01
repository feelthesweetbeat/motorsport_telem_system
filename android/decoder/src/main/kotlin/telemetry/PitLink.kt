// Copyright (C) 2027 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

// The link to the ESP32 when it is there without the Due (phone-link.md), and
// what the pit says over it.

/** What the pit has told the driver. */
data class PitCall(val flag: Char = 'G', val called: Boolean = false, /** mph, 0 = none */ val limit: Int = 0)

/**
 * Takes the ESP32's messages out of the bytes it sends, in any sized pieces.
 * [on] once it has said so itself (STATUS); until then the Due may be at the
 * other end, and the bytes are its. Not thread safe.
 */
class RelayLink(private val onPit: (ByteArray) -> Unit) {
    var on = false; private set
    private var buf = ByteArray(0)

    fun linkReset() { on = false; buf = ByteArray(0) }

    fun feed(data: ByteArray, len: Int = data.size) {
        buf += data.copyOf(len)
        var i = 0
        fun u8(k: Int) = buf[k].toInt() and 0xFF
        while (i < buf.size) {
            if (u8(i) != 0xC3) { i++; continue }
            if (i + 1 >= buf.size) break
            if (u8(i + 1) != 0x3C) { i++; continue }
            if (i + 5 > buf.size) break
            val n = u8(i + 3) or (u8(i + 4) shl 8)
            if (n > MAX) { i++; continue }
            val end = i + 5 + n + 2
            if (end > buf.size) break
            if (crc16(buf, i + 2, end - 2) != (u8(end - 2) or (u8(end - 1) shl 8))) { i++; continue }
            val type = u8(i + 2)
            if (type == STATUS && n >= 20 && u8(i + 5) == VERSION) on = true
            else if (type == RADIO_IN && on) onPit(buf.copyOfRange(i + 5, end - 2))
            i = end
        }
        buf = buf.copyOfRange(i, buf.size)
    }

    companion object {
        private const val VERSION = 1
        private const val MAX = 1024
        private const val RADIO_IN = 0x02
        private const val STATUS = 0x03
        const val RADIO_OUT = 0x81

        fun message(type: Int, payload: ByteArray): ByteArray {
            val m = byteArrayOf(0xC3.toByte(), 0x3C, type.toByte(), payload.size.toByte(), (payload.size shr 8).toByte()) + payload
            val crc = crc16(m, 2)
            return m + byteArrayOf(crc.toByte(), (crc shr 8).toByte())
        }
    }
}

/**
 * The pit's commands for the driver and the log (telemetry-framing.md, section 9).
 * Only whole lines exactly as the ground station sends them: a damaged one must
 * not become a flag. [reply] gets the answer, without its line end.
 */
class PitCommands(start: PitCall, private val reply: (String) -> Unit,
                  /** LOG 1, LOG 0, or null for a bare LOG: what is it doing? It is answered with [logLine]. */
                  private val onLog: (Boolean?) -> Unit) {
    @Volatile var state = start; private set
    private val line = StringBuilder()
    private var tooLong = false

    /** What came before a reconnection is not the start of what comes after. */
    fun linkReset() { line.clear(); tooLong = false }

    fun feed(data: ByteArray) {
        for (b in data) {
            val c = (b.toInt() and 0xFF).toChar()
            if (c == '\r' || c == '\n') {
                if (!tooLong && line.isNotEmpty()) take(line.toString())
                linkReset()
            } else if (line.length < 199) line.append(c) else tooLong = true
        }
    }

    private fun take(text: String) {
        when (text) {
            "G", "Y", "R" -> set(text[0], state.copy(flag = text[0]))
            "P", "PIT" -> set('P', state.copy(called = true))
            "C" -> set('C', state.copy(called = false))
            "LOG" -> onLog(null)
            "LOG 1" -> onLog(true)
            "LOG 0" -> onLog(false)
            else -> PIT.matchEntire(text)?.let { set('P', state.copy(called = true, limit = minOf(99, it.groupValues[1].toInt()))) }
        }
    }

    private fun set(letter: Char, to: PitCall) {
        state = to
        reply("!ACK,$letter,flag=${to.flag},pit=${if (to.called) 1 else 0},pitSpd=${to.limit}")
    }

    companion object {
        private val PIT = Regex("PIT (\\d{1,4})")
        /** [file] null: not logging, and [why] if it should be. */
        fun logLine(file: String?, why: String? = null) = if (file != null) "!LOG,1,$file" else "!LOG,0" + (why?.let { ",$it" } ?: "")
    }
}
