// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.Manifest
import android.annotation.SuppressLint
import android.app.Activity
import android.app.AlertDialog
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
import android.widget.BaseAdapter
import android.widget.Button
import android.widget.LinearLayout
import android.widget.ListView
import android.widget.TextView
import telemetry.Channel
import java.util.Locale
import kotlin.math.ceil
import kotlin.math.log10

/** One screen: status, counters, a line per channel, and the car's last text line. */
class MainActivity : Activity() {
    private lateinit var status: TextView
    private lateinit var counters: TextView
    private lateinit var message: TextView
    private lateinit var demoButton: Button
    private lateinit var list: ListView
    private val rows = Rows()

    private var session: DemoSession? = null
    private var shown: Snapshot? = null
    private var stale = true
    private val rate = ArrayDeque<Pair<Long, Long>>()      // (time, frames so far)

    private val handler = Handler(Looper.getMainLooper())
    private val refresh = object : Runnable {
        override fun run() {
            session?.let { show(it.latest) }
            handler.postDelayed(this, REFRESH_MS)
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val pad = dp(12)
        status = TextView(this).apply { textSize = 20f; setText(R.string.idle) }
        counters = TextView(this).apply { textSize = 14f; typeface = Typeface.MONOSPACE; setLines(2) }
        message = TextView(this).apply { textSize = 14f; setPadding(0, dp(6), 0, 0) }
        demoButton = Button(this).apply { setText(R.string.demo_start); setOnClickListener { toggleDemo() } }
        val devices = Button(this).apply { setText(R.string.devices); setOnClickListener { askThenListDevices() } }
        list = ListView(this).apply { adapter = rows; selector = getDrawable(android.R.color.transparent)!! }

        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(pad, pad, pad, pad)
            addView(status)
            addView(counters)
            addView(LinearLayout(context).apply {
                addView(devices, LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f))
                addView(demoButton, LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f))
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

    override fun onStart() { super.onStart(); handler.post(refresh) }

    override fun onStop() {
        super.onStop()
        handler.removeCallbacks(refresh)
        if (session != null) toggleDemo()
    }

    private fun toggleDemo() {
        val running = session
        if (running != null) {
            running.stop()
            session = null
            stale = true
            status.setText(R.string.demo_stopped)
            demoButton.setText(R.string.demo_start)
            rows.notifyDataSetChanged()
        } else {
            rate.clear()
            session = DemoSession().also { it.start() }
            status.setText(R.string.demo_running)
            demoButton.setText(R.string.demo_stop)
        }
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
        counters.text = String.format(Locale.US, "%s\n%.1f Hz  age %s  crc %d  missed %d",
            schema, hz, age?.let { String.format(Locale.US, "%.1f s", it) } ?: "-", s.crcRejects, s.missed)
        message.text = s.lastText
        rows.notifyDataSetChanged()
    }

    // ---- paired devices ----

    private fun askThenListDevices() {
        if (Build.VERSION.SDK_INT >= 31 &&
            checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(arrayOf(Manifest.permission.BLUETOOTH_CONNECT), 1)
        } else listDevices()
    }

    override fun onRequestPermissionsResult(code: Int, permissions: Array<out String>, results: IntArray) {
        if (results.firstOrNull() == PackageManager.PERMISSION_GRANTED) listDevices()
        else if (results.isNotEmpty()) message.setText(R.string.no_permission)
    }

    @SuppressLint("MissingPermission")          // askThenListDevices() has checked
    private fun listDevices() {
        val adapter = getSystemService(BluetoothManager::class.java)?.adapter
        if (adapter == null) { message.setText(R.string.no_bluetooth); return }
        if (!adapter.isEnabled) { message.setText(R.string.bluetooth_off); return }
        val names = adapter.bondedDevices.map { it.name ?: it.address }.sorted()
        if (names.isEmpty()) { message.setText(R.string.none_paired); return }
        AlertDialog.Builder(this)
            .setTitle(R.string.paired_title)
            .setItems(names.toTypedArray()) { _, i -> message.text = getString(R.string.link_not_built, names[i]) }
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

    private companion object { const val REFRESH_MS = 100L }
}
