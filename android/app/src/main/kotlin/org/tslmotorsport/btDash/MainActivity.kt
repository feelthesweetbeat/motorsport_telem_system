// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.Manifest
import android.annotation.SuppressLint
import android.app.Activity
import android.app.AlertDialog
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothManager
import android.content.pm.PackageManager
import android.graphics.Typeface
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.view.WindowInsets
import android.view.WindowManager
import android.widget.BaseAdapter
import android.widget.Button
import android.widget.LinearLayout
import android.widget.ListView
import android.widget.TextView
import telemetry.Channel
import telemetry.DriverView
import java.util.Locale
import kotlin.math.ceil
import kotlin.math.log10

/** One screen: what the HUD shows, then counters, every channel, and the car's last text line. */
class MainActivity : Activity() {
    private lateinit var status: TextView
    private lateinit var driver: TextView
    private lateinit var counters: TextView
    private lateinit var message: TextView
    private lateinit var list: ListView
    private val rows = Rows()

    private var session: Session? = null
    private var deviceName = ""
    private var shown: Snapshot? = null
    private var stale = true
    private val rate = ArrayDeque<Pair<Long, Long>>()      // (time, frames so far)

    private val handler = Handler(Looper.getMainLooper())
    private val refresh = object : Runnable {
        override fun run() {
            session?.let { show(it.latest) } ?: showDriver(null)
            handler.postDelayed(this, REFRESH_MS)
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val pad = dp(12)
        status = TextView(this).apply { textSize = 20f; setText(R.string.idle) }
        driver = TextView(this).apply { textSize = 18f; typeface = Typeface.MONOSPACE; setPadding(0, dp(6), 0, dp(6)) }
        counters = TextView(this).apply { textSize = 14f; typeface = Typeface.MONOSPACE; setLines(2) }
        message = TextView(this).apply { textSize = 14f; setPadding(0, dp(6), 0, 0) }
        fun button(text: Int, action: () -> Unit) = Button(this).apply { setText(text); setOnClickListener { action() } }
        val buttons = listOf(
            button(R.string.devices) { askThenListDevices() },
            button(R.string.demo) { begin(DemoSession()) },
            button(R.string.stop) { stopByHand() },
        )
        list = ListView(this).apply { adapter = rows; selector = getDrawable(android.R.color.transparent)!! }

        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(pad, pad, pad, pad)
            addView(status)
            addView(driver)
            addView(counters)
            addView(LinearLayout(context).apply {
                buttons.forEach { addView(it, LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f)) }
            })
            addView(list, LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, 0, 1f))
            addView(message)
        }
        // From Android 15 the app is drawn under the system bars; keep clear of them.
        root.setOnApplyWindowInsetsListener { v, insets ->
            if (Build.VERSION.SDK_INT >= 30) {
                val i = insets.getInsets(WindowInsets.Type.systemBars() or WindowInsets.Type.displayCutout())
                v.setPadding(pad + i.left, pad + i.top, pad + i.right, pad + i.bottom)
            }
            insets
        }
        setContentView(root)
    }

    override fun onStart() {
        super.onStart()
        resumeLastDevice()
        handler.post(refresh)
    }

    override fun onStop() {
        super.onStop()
        handler.removeCallbacks(refresh)
        end()
    }

    private fun begin(s: Session) {
        end()
        rate.clear()
        shown = null
        session = s.also { it.start() }
        // The HUD never sleeps, so neither does this while it has a source.
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
    }

    private fun end() {
        session?.stop()
        session = null
        stale = true
        window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        status.setText(R.string.idle)
        rows.notifyDataSetChanged()
    }

    /** Stop pressed: also do not reconnect to the car next time the app opens. */
    private fun stopByHand() {
        if (session is BluetoothSession) prefs().edit().remove(LAST_DEVICE).apply()
        end()
    }

    private fun prefs() = getPreferences(MODE_PRIVATE)

    private fun showDriver(s: Snapshot?) {
        val blinkOn = SystemClock.elapsedRealtime() / 250 % 2 == 0L        // 2 Hz, as the HUD
        driver.text = DriverView.lines(s?.schema, s?.frame?.values ?: emptyMap(), stale, blinkOn)
            .joinToString("\n") { (label, text) -> label.padEnd(9) + text }
    }

    private fun show(s: Snapshot) {
        val now = SystemClock.elapsedRealtime()
        rate.addLast(now to s.frames)
        while (now - rate.first().first > 3000) rate.removeFirst()
        val (t0, n0) = rate.first()
        val hz = if (now > t0) (s.frames - n0) * 1000.0 / (now - t0) else 0.0
        val age = if (s.frame == null) null else (now - s.frameAt) / 1000.0

        shown = s
        stale = age == null || age > 1.0
        val schema = s.schema?.let { "${it.channels.size} channels, ${it.radioCount} on the radio" } ?: "no channel list yet"
        status.text = when {
            s.link == Link.DEMO -> getString(R.string.demo_running)
            s.link == Link.CONNECTING -> getString(R.string.connecting, deviceName)
            s.link == Link.RETRYING -> getString(R.string.retrying, deviceName)
            stale -> getString(R.string.no_data, deviceName)
            else -> getString(R.string.connected, deviceName)
        }
        showDriver(s)
        counters.text = String.format(Locale.US, "%s\n%.1f Hz  age %s  crc %d  missed %d",
            schema, hz, age?.let { String.format(Locale.US, "%.1f s", it) } ?: "-", s.crcRejects, s.missed)
        message.text = s.lastText
        rows.notifyDataSetChanged()
    }

    // ---- paired devices ----

    private fun askThenListDevices() {
        if (Build.VERSION.SDK_INT >= 31 && !mayConnect()) {
            requestPermissions(arrayOf(Manifest.permission.BLUETOOTH_CONNECT), 1)
        } else listDevices()
    }

    override fun onRequestPermissionsResult(code: Int, permissions: Array<out String>, results: IntArray) {
        if (results.firstOrNull() == PackageManager.PERMISSION_GRANTED) listDevices()
        else if (results.isNotEmpty()) message.setText(R.string.no_permission)
    }

    private fun mayConnect() = Build.VERSION.SDK_INT < 31 ||
        checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED

    @SuppressLint("MissingPermission")          // mayConnect()
    private fun connect(d: BluetoothDevice) {
        deviceName = d.name ?: d.address
        message.text = ""
        prefs().edit().putString(LAST_DEVICE, d.address).apply()
        begin(BluetoothSession(d))
    }

    /** Back to the car without a tap, unless it was stopped by hand. */
    @SuppressLint("MissingPermission")          // mayConnect()
    private fun resumeLastDevice() {
        val last = prefs().getString(LAST_DEVICE, null) ?: return
        if (session != null || !mayConnect()) return
        val adapter = getSystemService(BluetoothManager::class.java)?.adapter ?: return
        adapter.bondedDevices.firstOrNull { it.address == last }?.let { connect(it) }
    }

    @SuppressLint("MissingPermission")          // askThenListDevices() has checked
    private fun listDevices() {
        val adapter = getSystemService(BluetoothManager::class.java)?.adapter
        if (adapter == null) { message.setText(R.string.no_bluetooth); return }
        if (!adapter.isEnabled) { message.setText(R.string.bluetooth_off); return }
        val devices = adapter.bondedDevices.sortedBy { it.name ?: it.address }
        if (devices.isEmpty()) { message.setText(R.string.none_paired); return }
        AlertDialog.Builder(this)
            .setTitle(R.string.paired_title)
            .setItems(devices.map { it.name ?: it.address }.toTypedArray()) { _, i -> connect(devices[i]) }
            .setNegativeButton(R.string.close, null)
            .show()
    }

    // ---- the channel table ----

    private inner class Rows : BaseAdapter() {
        private val channels: List<Channel> get() = shown?.schema?.channels ?: emptyList()
        override fun getCount() = channels.size
        override fun getItem(i: Int) = channels[i]
        override fun getItemId(i: Int) = i.toLong()
        override fun areAllItemsEnabled() = false
        override fun isEnabled(i: Int) = false

        override fun getView(i: Int, old: View?, parent: ViewGroup): View {
            val row = old as? LinearLayout ?: LinearLayout(this@MainActivity).apply {
                setPadding(0, dp(5), 0, dp(5))
                addView(cell(Gravity.START), LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 5f))
                addView(cell(Gravity.END), LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 5f))
                addView(cell(Gravity.START).apply { setPadding(dp(8), 0, 0, 0) },
                    LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 3f))
            }
            val c = channels[i]
            val v = if (shown?.schema?.onRadio(c) == true) shown?.frame?.values?.get(c.name) else null
            (row.getChildAt(0) as TextView).text = c.name
            (row.getChildAt(1) as TextView).text = v?.let { String.format(Locale.US, "%.${decimals(c)}f", it) } ?: "-"
            (row.getChildAt(2) as TextView).text = c.unit
            row.alpha = if (stale || v == null) 0.45f else 1f
            return row
        }

        private fun cell(side: Int) = TextView(this@MainActivity).apply {
            textSize = 16f; typeface = Typeface.MONOSPACE; gravity = side; maxLines = 1
        }

        /** Enough digits to show the channel's resolution, and no more. */
        private fun decimals(c: Channel) = ceil(log10(c.scale) - 1e-9).toInt().coerceIn(0, 9)
    }

    private fun dp(v: Int) = (v * resources.displayMetrics.density).toInt()

    private companion object {
        const val REFRESH_MS = 100L
        const val LAST_DEVICE = "lastDevice"
    }
}
