// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

import java.io.File
import kotlin.random.Random
import kotlin.system.exitProcess

// Decodes the stream crosscheck.py wrote and compares every value, bit for
// bit, with what the Python decoder made of it. Exits 1 on any difference.

private fun decode(stream: ByteArray, seed: Int): List<String> {
    val out = ArrayList<String>()
    val s = TelemetryStream(onFrame = { f ->
        val v = f.values.toSortedMap().entries.joinToString(" ") {
            it.key + "=" + it.value.toRawBits().toULong().toString(16).padStart(16, '0')
        }
        out += "F ${f.seq} ${f.uptimeMs} ${if (f.replay) 1 else 0} $v"
    })
    val rnd = Random(seed)
    var i = 0
    while (i < stream.size) {                       // reads of random size
        val n = minOf(rnd.nextInt(1, 400), stream.size - i)
        s.feed(stream.copyOfRange(i, i + n))
        i += n
    }
    out += "END crc=${s.crcRejects} missed=${s.missed}"
    return out
}

fun main(args: Array<String>) {
    val stream = File(args[0]).readBytes()
    val want = File(args[1]).readLines()
    for (seed in 1..5) {
        val got = decode(stream, seed)
        for (i in 0 until maxOf(got.size, want.size)) {
            if (got.getOrNull(i) != want.getOrNull(i)) {
                println("crosscheck: FAILED at line ${i + 1}, seed $seed")
                println("  python: ${want.getOrNull(i)}\n  kotlin: ${got.getOrNull(i)}")
                exitProcess(1)
            }
        }
    }
    println("crosscheck: ${want.size - 1} frames identical in 5 runs; ${want.last()}")
}
