// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

// The car's radio stream, decoded. The format is specified in
// telemetry-framing.md; this is a port of _consume_frames, _schema_line and
// BinaryDecoder in gui/telemetry_gui.py. No Android imports, so it can be
// tested on a desktop JVM.
//
// Stricter than the Python in three places, because a frame that decodes to
// wrong numbers is worse than a missing one:
//  - a schema missing a line is refused (a lost !CH shifts every later value);
//  - a frame whose values do not exactly fill its payload is refused;
//  - a refused frame leaves the running state untouched.

data class Channel(val id: Int, val name: String, val type: Int, val scale: Double, val unit: String) {
    val width: Int get() = when (type) { 0 -> 1; 1, 2 -> 2; else -> 4 }
    val signed: Boolean get() = type == 1 || type == 3
}

/** [radioMask] is null when the car did not say, meaning every channel is sent. */
data class Schema(val channels: List<Channel>, val radioMask: Long?) {
    private val byId = channels.associateBy { it.id }
    fun channel(id: Int): Channel? = byId[id]
    fun onRadio(c: Channel) = radioMask == null || (radioMask ushr c.id) and 1L != 0L
    val radioCount: Int get() = channels.count { onRadio(it) }
}

/** One complete row: [values] holds every channel known so far, by name. */
class Frame(
    val seq: Long, val uptimeMs: Long,
    val replay: Boolean, val key: Boolean, val stride: Int,
    val values: Map<String, Double>,
)

/**
 * The car's `!SECT` line, in seconds; null = none. [times] are this lap's
 * finished sectors, and the previous lap's for the rest.
 */
data class Sectors(
    /** The sector being driven, 0..2; null when no lap is being split. */
    val running: Int?,
    val refs: List<Double?>, val times: List<Double?>,
    /** For each time: 2 = faster than the reference, 1 = the session's fastest, 0 = neither. */
    val marks: List<Int>,
    val refLap: Double?, val best: Double?, val optimal: Double?,
)

/** The car's `!CAR` line. [stopped] = logging stopped on request, safe to switch off. [sessions] counts NEWSESSIONs since power-on. */
data class CarState(val logging: Boolean, val stopped: Boolean, val sessions: Int, val logFile: String)

private val CRC_TABLE = IntArray(256) { b ->
    var crc = b shl 8
    repeat(8) { crc = (if (crc and 0x8000 != 0) (crc shl 1) xor 0x1021 else crc shl 1) and 0xFFFF }
    crc
}

/** CRC-16/CCITT-FALSE over data[from until to]. */
fun crc16(data: ByteArray, from: Int = 0, to: Int = data.size): Int {
    var crc = 0xFFFF
    for (i in from until to)
        crc = ((crc shl 8) and 0xFFFF) xor CRC_TABLE[(crc ushr 8) xor (data[i].toInt() and 0xFF)]
    return crc
}

/**
 * Feed it bytes in any sized pieces; it calls back in stream order.
 * Not thread-safe: use it from the one thread that reads the link.
 */
class TelemetryStream(
    private val onFrame: (Frame) -> Unit,
    private val onText: (String) -> Unit = {},
    private val onSchema: (Schema) -> Unit = {},
) {
    var schema: Schema? = null; private set
    var frames = 0L; private set
    var crcRejects = 0L; private set
    /** CRC was good but the frame does not fit the schema. */
    var schemaRejects = 0L; private set
    /** Good frames that came before a schema, so could not be decoded. */
    var undecoded = 0L; private set
    /** Schema replies refused because a line was missing; ask again. */
    var badSchemas = 0L; private set
    var missed = 0L; private set
    /** The car's last `!TRACK` line: the `trackId` it is for, and the name. */
    var track: Pair<Int, String>? = null; private set
    /** The car's last undamaged `!SECT` line. */
    var sectors: Sectors? = null; private set
    /** The car's last undamaged `!CAR` line; null from firmware that has none. */
    var car: CarState? = null; private set

    private var buf = ByteArray(4096)
    private var n = 0
    private val text = ByteArray(MAX_LINE)
    private var textLen = 0
    private val state = LinkedHashMap<String, Double>()
    private var lastSeq = -1L

    private var pending: ArrayList<Channel>? = null
    private var pendingCount: Int? = null
    private var pendingMask: Long? = null

    /** Call when the link (re)connects: forgets everything but the counters. */
    fun linkReset() {
        n = 0; textLen = 0; pending = null; lastSeq = -1L
        schema = null                       // it may not be the same car firmware
        track = null
        sectors = null
        car = null
        state.clear()
    }

    fun feed(data: ByteArray, len: Int = data.size) {
        if (n + len > buf.size) buf = buf.copyOf(maxOf(buf.size * 2, n + len))
        System.arraycopy(data, 0, buf, n, len)
        n += len
        val used = consume()
        System.arraycopy(buf, used, buf, 0, n - used)
        n -= used
    }

    private fun u8(i: Int) = buf[i].toInt() and 0xFF

    /** Returns how many bytes are finished with. */
    private fun consume(): Int {
        var i = 0
        while (i < n) {
            if (u8(i) != 0xA5) { textByte(buf[i++]); continue }
            if (i + 1 >= n) return i                    // may be half a sync
            if (u8(i + 1) != 0x5A) { textByte(buf[i++]); continue }
            if (i + 2 >= n) return i
            val end = i + 3 + u8(i + 2) + 2
            if (end > n) return i                       // rest still to come
            if (crc16(buf, i + 2, end - 2) != (u8(end - 2) or (u8(end - 1) shl 8))) {
                // Possibly a stray sync: a real frame may start inside it.
                crcRejects++
                textByte(buf[i++])
                continue
            }
            decode(i + 2, end - 2)
            i = end
        }
        return i
    }

    private fun le(at: Int, width: Int): Long {
        var v = 0L
        for (k in 0 until width) v = v or (u8(at + k).toLong() shl (8 * k))
        return v
    }

    /** buf[from until to] = length byte .. last value, CRC already checked. */
    private fun decode(from: Int, to: Int) {
        val s = schema ?: run { undecoded++; return }
        if (to - from < 18) { schemaRejects++; return }
        val flags = u8(from + 1)
        val seq = le(from + 2, 4)
        var bits = le(from + 10, 8)
        val fresh = LinkedHashMap<String, Double>()
        var off = from + 18
        while (bits != 0L) {
            val c = s.channel(java.lang.Long.numberOfTrailingZeros(bits))
            if (c == null || off + c.width > to) { schemaRejects++; return }
            var raw = le(off, c.width)
            if (c.signed) { val sh = 64 - 8 * c.width; raw = (raw shl sh) shr sh }
            fresh[c.name] = raw / c.scale
            off += c.width
            bits = bits and (bits - 1)
        }
        if (off != to) { schemaRejects++; return }

        val replay = flags and 1 != 0
        val stride = (flags ushr 4) + 1
        // A replayed frame is old and complete in itself: never merge it.
        val values = if (replay) fresh else {
            state.putAll(fresh)
            trackSeq(seq, stride)
            LinkedHashMap(state)
        }
        frames++
        onFrame(Frame(seq, le(from + 6, 4), replay, flags and 2 != 0, stride, values))
    }

    /** At stride s only multiples of s are sent, so only those can be missing. */
    private fun trackSeq(seq: Long, stride: Int) {
        val prev = lastSeq
        if (prev >= 0 && seq < prev - REBOOT_SLACK) { lastSeq = seq; return }   // car restarted
        if (prev >= 0 && seq > prev + 1) missed += (seq - 1) / stride - prev / stride
        if (seq > prev) lastSeq = seq
    }

    private fun textByte(b: Byte) {
        if (b == '\n'.code.toByte()) {
            val line = String(text, 0, textLen, Charsets.US_ASCII).trim()
            textLen = 0
            if (line.isNotEmpty() && !schemaLine(line) && !trackLine(line) && !sectorLine(line) &&
                !carLine(line)) onText(line)
        } else {
            if (textLen == MAX_LINE) textLen = 0        // no line is this long: junk
            text[textLen++] = b
        }
    }

    private fun trackLine(line: String): Boolean {
        if (!line.startsWith("!TRACK,")) return false
        val f = line.split(",", limit = 3)
        val id = f[1].toIntOrNull() ?: return false
        track = id to f.getOrElse(2) { "" }
        return true
    }

    /** The line without its "*CRC", or null if that does not match. */
    private fun checked(line: String): String? {
        val body = line.substringBefore('*')
        val crc = line.substringAfter('*', "").toIntOrNull(16)
        return body.takeIf { crc == crc16(it.toByteArray(Charsets.US_ASCII)) }
    }

    private fun carLine(line: String): Boolean {
        if (!line.startsWith("!CAR,")) return false
        val f = (checked(line) ?: return true).split(",", limit = 4)
        val state = f[1].toIntOrNull()
        val sessions = f.getOrNull(2)?.toIntOrNull()
        if (state !in 0..2 || sessions == null || f.size != 4) return true
        car = CarState(state == 1, state == 2, sessions, f[3].substringAfterLast('/'))
        return true
    }

    private fun sectorLine(line: String): Boolean {
        if (!line.startsWith("!SECT,")) return false
        val body = checked(line) ?: return true
        val v = body.split(",").drop(1).map { it.toLongOrNull() ?: return true }
        if (v.size != 13) return true
        val s = v.map { if (it > 0) it / 1000.0 else null }
        sectors = Sectors(v[0].toInt().takeIf { it in 0..2 }, s.subList(1, 4), s.subList(4, 7),
            v.subList(7, 10).map { it.toInt() }, s[10], s[11], s[12])
        return true
    }

    private fun schemaLine(line: String): Boolean {
        // Joining mid-frame leaves the frame's tail in front of the first line.
        if (line.contains("!SCHEMA,")) {
            pending = ArrayList()
            pendingCount = line.substringAfter(',', "").toIntOrNull()
            pendingMask = null
            return true
        }
        val list = pending ?: return false
        if (line.startsWith("!ENDSCHEMA")) {
            pending = null
            // Ids are positional, so a complete list is exactly 0, 1, 2 ...
            val whole = list.isNotEmpty() && list.size == pendingCount &&
                list.withIndex().all { (i, c) -> c.id == i }
            if (!whole) { badSchemas++; return true }
            val s = Schema(list, pendingMask)
            if (s.channels != schema?.channels) state.clear()
            schema = s
            onSchema(s)
            return true
        }
        if (line.startsWith("!RADIOMASK,")) {
            pendingMask = line.substringAfter(',').toULongOrNull(16)?.toLong()
            return true
        }
        if (!line.startsWith("!CH,")) return false
        val f = line.split(",")
        val id = f.getOrNull(1)?.toIntOrNull()
        val type = f.getOrNull(3)?.toIntOrNull()
        val scale = f.getOrNull(4)?.toDoubleOrNull()
        if (id == null || id !in 0..63 || type == null || type !in 0..4 ||
            scale == null || !(scale > 0.0)) return false
        list.add(Channel(id, f[2], type, scale, f.getOrElse(5) { "" }))
        return true
    }

    private companion object {
        const val MAX_LINE = 4096
        const val REBOOT_SLACK = 100
    }
}
