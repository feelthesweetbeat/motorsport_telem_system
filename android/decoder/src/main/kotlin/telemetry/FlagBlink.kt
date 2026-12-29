// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package telemetry

/** A new flag of any color blinks for [BLINK_MS], then stays lit. */
class FlagBlink {
    private var flag: Char? = null
    private var since = 0L

    /** Whether the flag is lit at [now], in ms. A null flag is a dropout: the same color before and after it is no change. */
    fun lit(flag: Char?, now: Long): Boolean {
        if (flag != null && flag != this.flag) {
            this.flag = flag
            since = now
        }
        val t = now - since
        return t >= BLINK_MS || t / HALF_MS % 2 == 0L
    }

    companion object {
        const val BLINK_MS = 3000L
        private const val HALF_MS = 250L            // 2 Hz, as the pit call
    }
}
