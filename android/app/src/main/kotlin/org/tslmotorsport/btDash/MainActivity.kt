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
import android.content.Intent
import android.content.pm.PackageManager
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.view.WindowInsets
import android.view.WindowInsetsController
import android.view.WindowManager
import android.widget.BaseAdapter
import android.widget.Button
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ListView
import android.widget.ScrollView
import android.widget.Switch
import android.widget.TextView
import android.widget.Toast
import android.window.OnBackInvokedCallback
import android.window.OnBackInvokedDispatcher
import telemetry.CarState
import telemetry.Channel
import telemetry.Dash
import telemetry.DriverView
import telemetry.GpsSignal
import telemetry.phoneDetails
import telemetry.PitCommands
import telemetry.PitCall
import telemetry.Ins
import java.util.Locale
import kotlin.math.ceil
import kotlin.math.log10

/** A start screen, the driving screen (swipe left for the phone's own sensors), and a details screen: the same as text, counters and every channel. */
class MainActivity : Activity() {
    private lateinit var root: SwipeLayout
    private lateinit var dash: DashView
    private lateinit var sensors: SensorView
    private lateinit var details: LinearLayout
    private lateinit var home: LinearLayout
    private lateinit var carStatus: TextView
    private lateinit var phoneStatus: TextView
    private lateinit var disconnect: Button
    private lateinit var newSession: Button
    private lateinit var logging: Button
    private lateinit var phoneLog: Switch
    private lateinit var phoneLogText: TextView
    private val phoneG by lazy { PhoneGMeter(this) }
    @Volatile private var recorder: PhoneRecorder? = null
    private var asked: Asked? = null
    private lateinit var back: Button
    private lateinit var battery: TextView
    /** The battery and Back, on every screen but the first. */
    private lateinit var corner: LinearLayout
    private lateinit var phoneText: TextView
    private var gpsSignal: GpsSignal? = null
    private var gpsGain = emptyMap<Int, Double>()
    private val signal by lazy { PhoneSignal(this, handler, { gpsSignal = it }, { gpsGain = it }) }
    private var signalOn = false
    private var backCallback: Any? = null                  // OnBackInvokedCallback, Android 13+
    private lateinit var status: TextView
    private lateinit var driver: TextView
    private lateinit var counters: TextView
    private lateinit var message: TextView
    private lateinit var list: ListView
    private val rows = Rows()
    private val version by lazy { packageManager.getPackageInfo(packageName, 0).versionName ?: "?" }

    private var session: Session? = null
    private var deviceName = ""
    private var shown: Snapshot? = null
    private var stale = true
    private val rate = ArrayDeque<Pair<Long, Long>>()      // (time, frames so far)

    private enum class Command(val line: String) { STOP("LOG 0"), START("LOG 1"), NEW("NEWSESSION") }

    /** A command the car has not confirmed yet; [sessions] is its count when asked. */
    private class Asked(val what: Command, val sessions: Int, val at: Long)

    private val handler = Handler(Looper.getMainLooper())
    private val refresh = object : Runnable {
        override fun run() {
            session?.let { show(it.latest) } ?: showIdle()
            showPhone()
            logStarting()
            handler.postDelayed(this, REFRESH_MS)
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val strip = dp(48)
        dash = DashView(this, strip.toFloat()) { if (phoneShown()) phoneG.clearLimits() else session?.clearLimits() }
        sensors = SensorView(this, strip.toFloat())
        status = TextView(this).apply { textSize = 18f }
        driver = TextView(this).apply { textSize = 15f; typeface = Typeface.MONOSPACE; setPadding(0, dp(6), 0, dp(6)) }
        counters = TextView(this).apply { textSize = 13f; typeface = Typeface.MONOSPACE; setLines(2) }
        message = TextView(this).apply { textSize = 13f; setPadding(0, dp(6), 0, 0) }
        list = ListView(this).apply { adapter = rows; selector = getDrawable(android.R.color.transparent)!! }
        fun button(text: Int, size: Float, action: () -> Unit) =
            Button(this).apply { setText(text); textSize = size; setOnClickListener { action() } }
        back = button(R.string.back, 14f) { goBack() }
        battery = TextView(this).apply { textSize = 16f; setTextColor(Color.WHITE); setPadding(0, 0, dp(6), 0) }
        phoneText = TextView(this).apply { textSize = 13f; typeface = Typeface.MONOSPACE; setPadding(0, dp(6), 0, 0) }

        val match = ViewGroup.LayoutParams.MATCH_PARENT
        val wrap = ViewGroup.LayoutParams.WRAP_CONTENT
        fun row(height: Int, vararg buttons: Button) = LinearLayout(this).apply {
            buttons.forEach {
                addView(it, LinearLayout.LayoutParams(0, height, 1f).apply { setMargins(dp(6), dp(6), dp(6), dp(6)) })
            }
        }
        fun state() = TextView(this).apply { textSize = 14f; gravity = Gravity.CENTER; setLines(2) }
        carStatus = state(); phoneStatus = state()
        disconnect = button(R.string.disconnect, 14f) { disconnectByHand() }
        newSession = button(R.string.new_session, 14f) {
            confirm(R.string.new_session, R.string.new_session_ask) { command(Command.NEW) }
        }
        logging = button(R.string.stop_logging, 14f) {
            if (session?.latest?.car?.logging == true) confirm(R.string.stop_logging, R.string.stop_logging_ask) { command(Command.STOP) }
            else command(Command.START)
        }
        phoneLog = Switch(this).apply {
            setText(R.string.phone_log); textSize = 16f
            isChecked = prefs().getBoolean(PHONE_LOG, false)
            setOnCheckedChangeListener { _, on ->
                prefs().edit().putBoolean(PHONE_LOG, on).apply()
                if (on) mayLocate()
            }
        }
        PhoneLaps.onSaveFailed = { Toast.makeText(this, getString(R.string.ref_not_saved, it), Toast.LENGTH_LONG).show() }
        PhoneLaps.onLap = { recorder?.lap(it) }
        PhoneLaps.onTuned = { recorder?.tuning(it) }
        PhoneLaps.onMotion = { recorder?.motion(it) }
        PhoneLaps.begin(this)
        if (PhoneLaps.tracks == null) loadTracks {}
        phoneLogText = TextView(this).apply { setText(R.string.phone_log_hint); textSize = 12f; alpha = 0.7f; maxLines = 2 }
        /** One side of the start screen: a heading, how it is doing, then its buttons. */
        fun side(title: Int, state: TextView, vararg parts: View) = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            background = GradientDrawable().apply { setColor(PANEL); cornerRadius = dp(10).toFloat() }
            setPadding(dp(6), dp(6), dp(6), dp(6))
            addView(TextView(context).apply { setText(title); textSize = 18f; typeface = Typeface.DEFAULT_BOLD; gravity = Gravity.CENTER })
            addView(state)
            parts.forEach { addView(it) }
        }
        val car = side(R.string.car, carStatus,
            row(dp(48), button(R.string.device, 14f) { askThenListDevices() }, disconnect),
            row(dp(48), newSession, logging))
        val phone = side(R.string.phone, phoneStatus,
            row(dp(48), button(R.string.tracks, 14f) { showTracks() },
                button(R.string.recalibrate, 14f) { confirm(R.string.recalibrate, R.string.recalibrate_ask) { phoneG.stop(); phoneG.forget() } },
                button(R.string.new_session, 14f) {
                    confirm(R.string.new_session, R.string.new_session_ask_phone) { PhoneLaps.newSession(); tell(R.string.new_session_done) }
                }),
            LinearLayout(this).apply {
                gravity = Gravity.CENTER_VERTICAL
                setPadding(dp(8), 0, dp(8), 0)
                addView(phoneLog, LinearLayout.LayoutParams(wrap, dp(60)).apply { rightMargin = dp(12) })
                addView(phoneLogText, LinearLayout.LayoutParams(0, wrap, 1f))
            })
        val start = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            addView(TextView(context).apply {
                text = getString(R.string.title, getString(R.string.app_name), version); textSize = 20f; gravity = Gravity.CENTER
            })
            addView(row(dp(68), button(R.string.dash, 24f) { resumeLastDevice(); open(dash); startPhoneLog() },
                button(R.string.details, 20f) { resumeLastDevice(); open(details) },
                button(R.string.demo, 20f) { begin(DemoSession()); open(dash) }))
            addView(LinearLayout(context).apply {
                for (v in listOf(car, phone)) addView(v, LinearLayout.LayoutParams(0, match, 1f).apply { setMargins(dp(6), dp(4), dp(6), 0) })
            })
        }
        home = LinearLayout(this).apply {
            gravity = Gravity.CENTER
            // Scrolls only on a screen too low for it.
            addView(ScrollView(context).apply { addView(start) }, LinearLayout.LayoutParams(match, wrap))
        }
        val left = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            listOf(status, counters, phoneText, message, driver).forEach { addView(it) }
        }
        details = LinearLayout(this).apply {
            addView(ScrollView(context).apply { addView(left) }, LinearLayout.LayoutParams(0, match, 1f))
            addView(list, LinearLayout.LayoutParams(0, match, 1f))
        }
        corner = LinearLayout(this).apply {
            gravity = Gravity.CENTER_VERTICAL
            addView(battery)
            addView(back, LinearLayout.LayoutParams(wrap, match))
        }
        root = SwipeLayout(this) { left ->
            if (left && dash.visibility == View.VISIBLE) open(sensors)
            else if (!left && sensors.visibility == View.VISIBLE) open(dash)
        }.apply {
            setBackgroundColor(Color.BLACK)
            addView(dash)
            addView(sensors)
            addView(details)
            addView(home)
            addView(corner, FrameLayout.LayoutParams(wrap, strip, Gravity.TOP or Gravity.END))
        }
        // The dash fills the screen, but nothing except its bar goes under a camera cutout.
        root.setOnApplyWindowInsetsListener { _, insets ->
            val cut = if (Build.VERSION.SDK_INT >= 28) insets.displayCutout else null
            val l = if (Build.VERSION.SDK_INT >= 28) cut?.safeInsetLeft ?: 0 else 0
            val r = if (Build.VERSION.SDK_INT >= 28) cut?.safeInsetRight ?: 0 else 0
            dash.keepClear(l, r)
            sensors.keepClear(l, r)
            details.setPadding(l + dp(12), strip, r + dp(12), dp(8))
            home.setPadding(l + dp(24), dp(8), r + dp(24), dp(8))
            (corner.layoutParams as FrameLayout.LayoutParams).rightMargin = r + dp(8)
            corner.requestLayout()
            insets
        }
        if (Build.VERSION.SDK_INT in 30..34) {              // from 15 this is always so
            @Suppress("DEPRECATION")
            window.setDecorFitsSystemWindows(false)
        }
        if (Build.VERSION.SDK_INT >= 28) {
            window.attributes = window.attributes.apply {
                layoutInDisplayCutoutMode = WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES
            }
        }
        setContentView(root)
        open(home)
    }

    private fun open(screen: View) {
        for (v in listOf(home, dash, sensors, details)) v.visibility = if (v === screen) View.VISIBLE else View.GONE
        corner.visibility = if (screen === home) View.GONE else View.VISIBLE
        root.swipes = driving()
        if (screen === dash && session !is DemoSession) startPhone()
        if (screen === sensors) {
            mayLocate()
            sensors.start()
        } else sensors.stop()
        listenSignal(screen === details)
        showPhone()
        keepAwake()
        // Android's back gesture means the same as the button; on the start screen it leaves the app.
        if (Build.VERSION.SDK_INT >= 33) {
            (backCallback as? OnBackInvokedCallback)?.let { onBackInvokedDispatcher.unregisterOnBackInvokedCallback(it) }
            backCallback = if (screen === home) null else OnBackInvokedCallback { goBack() }.also {
                onBackInvokedDispatcher.registerOnBackInvokedCallback(OnBackInvokedDispatcher.PRIORITY_DEFAULT, it)
            }
        }
    }

    /** The dash or the page beside it. */
    private fun driving() = dash.visibility == View.VISIBLE || sensors.visibility == View.VISIBLE

    private fun goBack() = if (sensors.visibility == View.VISIBLE) open(dash) else goHome()

    /** The car stays connected behind the start screen; the demo ends. */
    private fun goHome() {
        stopPhoneLog()
        if (session is DemoSession) {
            end()
            resumeLastDevice()
        }
        open(home)
    }

    @Deprecated("Android 12 and older; newer ones use the callback in open()")
    @SuppressLint("GestureBackNavigation")      // newer ones are handled
    @Suppress("DEPRECATION")
    override fun onBackPressed() = if (home.visibility == View.VISIBLE) super.onBackPressed() else goBack()

    /** Dialogs bring the system bars back, so hide them each time focus returns. */
    override fun onWindowFocusChanged(hasFocus: Boolean) {
        super.onWindowFocusChanged(hasFocus)
        if (hasFocus) hideBars()
    }

    private fun hideBars() {
        if (Build.VERSION.SDK_INT >= 30) {
            window.insetsController?.run {
                systemBarsBehavior = WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
                hide(WindowInsets.Type.systemBars())
            }
        } else {
            @Suppress("DEPRECATION")
            window.decorView.systemUiVisibility = View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY or
                View.SYSTEM_UI_FLAG_FULLSCREEN or View.SYSTEM_UI_FLAG_HIDE_NAVIGATION or
                View.SYSTEM_UI_FLAG_LAYOUT_STABLE or View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN or
                View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION
        }
    }

    /** Something the user has to act on, visible on any screen. */
    private fun tell(text: Int) = Toast.makeText(this, text, Toast.LENGTH_LONG).show()

    override fun onStart() {
        super.onStart()
        resumeLastDevice()
        if (driving() && session !is DemoSession) startPhone()
        if (driving()) startPhoneLog()
        if (sensors.visibility == View.VISIBLE) { sensors.start(); keepAwake() }
        listenSignal(details.visibility == View.VISIBLE)
        handler.post(refresh)
    }

    override fun onStop() {
        super.onStop()
        handler.removeCallbacks(refresh)
        sensors.stop()
        listenSignal(false)
        phoneG.stop()
        stopPhoneLog()              // Android gives an app in the background no sensors
        end()
    }

    private fun begin(s: Session) {
        end()
        rate.clear()
        shown = null
        if (s !is DemoSession) s.tap = { f, schema ->
            recorder?.car(f, schema)
            PhoneLaps.frame(f, s.latest.car)
        }
        s.onLog = { on -> handler.post { if (session === s) pitLog(on) } }
        session = s.also { it.start() }
        keepAwake()
    }

    private fun end() {
        session?.stop()
        session = null
        asked = null
        stale = true
        keepAwake()
        showIdle()
        rows.notifyDataSetChanged()
    }

    /** The HUD never sleeps, so neither does this while it has a source, is recording or shows the phone's sensors. */
    private fun keepAwake() {
        val flag = WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON
        if (session != null || recorder != null || sensors.running || (phoneG.running && driving())) window.addFlags(flag) else window.clearFlags(flag)
    }

    // ---- the phone's own GPS and IMU ----

    private fun startPhoneLog(byPit: Boolean = false) {
        if (!(phoneLog.isChecked || byPit) || recorder != null || session is DemoSession || !mayLocate()) return
        if (!PhoneRecorder.gpsOn(this)) tell(R.string.phone_log_gps_off)
        recorder = PhoneRecorder(this, version, ::tellPitLog) { phoneLogText.text = it; tellPitLog() }.also { r -> PhoneLaps.tuning?.let(r::tuning) }
        keepAwake()
    }

    private fun tellPitLog(why: String? = null) {
        session?.toPit(PitCommands.logLine(recorder?.takeIf { !it.failed }?.name, why))
    }
    private fun tellPitLog() = tellPitLog(null)

    /** The pit's LOG commands, when this phone is what logs. The pit is answered once the file is open or closed. */
    private fun pitLog(on: Boolean?) {
        when {
            on == true && recorder == null -> {
                startPhoneLog(byPit = true)
                if (recorder == null) tellPitLog("the phone may not use its GPS")
            }
            on == false && recorder != null -> stopPhoneLog()
            else -> tellPitLog()
        }
    }

    private var startingPhase: Ins.Phase? = null
    private var startingAt = 0L

    /** Once a second until the filter runs, and as it gets further. */
    private fun logStarting() {
        val r = recorder
        if (r == null) { startingPhase = null; return }
        val phase = PhoneLaps.phase
        val now = SystemClock.elapsedRealtime()
        if (phase == startingPhase && (phase == Ins.Phase.RUNNING || now - startingAt < 1000)) return
        startingPhase = phase; startingAt = now
        r.starting(phase, phoneG.stillS, PhoneLaps.northError, phoneG.accelWait)
    }

    /**
     * The phone's own sensors, for whatever the car does not send. Dash starts them, and
     * with them the calibration's 5 s parked: before that the phone may not be in its mount.
     * Back leaves them running, or the filter would have to start again.
     */
    private fun startPhone() {
        if (phoneG.running && phoneG.located) return
        mayLocate()                                 // without it there is no GPS, and the status line says so
        phoneG.start()
        keepAwake()
    }

    /** The car's own while it sends anything. The demo shows its own. */
    private fun phoneShown() = stale && session !is DemoSession

    /** Only for the Details screen; the phone log listens for itself. */
    private fun listenSignal(on: Boolean) {
        if (on == signalOn || on && !PhoneRecorder.allowed(this)) return
        signalOn = on
        gpsSignal = null; gpsGain = emptyMap()
        if (on) signal.start() else signal.stop()
    }

    private fun showPhone() {
        if (corner.visibility != View.VISIBLE) return
        val b = PhoneSignal.battery(this)
        battery.text = b?.let { getString(R.string.battery, it.percent) } ?: ""
        if (details.visibility == View.VISIBLE) phoneText.text = phoneDetails(gpsSignal, gpsGain, b)
    }

    private fun stopPhoneLog() {
        recorder?.stop()
        recorder = null
        keepAwake()
    }

    /** Asks if not; the answer comes to [onRequestPermissionsResult]. */
    private fun mayLocate(): Boolean {
        if (PhoneRecorder.allowed(this)) return true
        requestPermissions(arrayOf(Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.ACCESS_COARSE_LOCATION), ASK_LOCATION)
        return false
    }

    /** Disconnect pressed: also do not reconnect to the car next time the app opens. */
    private fun disconnectByHand() {
        if (session is BluetoothSession) prefs().edit().remove(LAST_DEVICE).apply()
        end()
    }

    private fun prefs() = getPreferences(MODE_PRIVATE)

    // ---- the tracks and the phone's own lap timing ----

    private fun loadTracks(done: () -> Unit) {
        val folder = prefs().getString(TRACK_FOLDER, null) ?: return
        PhoneLaps.load(this, TrackFolder(this, Uri.parse(folder)), done)
    }

    private fun showTracks() {
        if (isFinishing) return
        val t = PhoneLaps.tracks
        val text = if (t == null) getString(R.string.tracks_none) else (t.tracks.map { k ->
            String.format(Locale.US, "%s   %.0f m   %s", k.name, k.length,
                t.refs[k.name]?.let { getString(R.string.track_ref, DriverView.lapTimeMs(it.lapMs / 1000.0)) } ?: getString(R.string.track_no_ref))
        }.ifEmpty { listOf(getString(R.string.tracks_empty)) } + t.problems).joinToString("\n")
        AlertDialog.Builder(this)
            .setTitle(R.string.tracks)
            .setMessage(text)
            .setPositiveButton(R.string.close, null)
            .setNeutralButton(R.string.tracks_choose) { _, _ ->
                try {
                    @Suppress("DEPRECATION")
                    startActivityForResult(Intent(Intent.ACTION_OPEN_DOCUMENT_TREE), PICK_TRACKS)
                } catch (_: android.content.ActivityNotFoundException) { tell(R.string.tracks_no_picker) }
            }
            .apply { if (t != null) setNegativeButton(R.string.tracks_reload) { _, _ -> loadTracks(::showTracks) } }
            .show()
    }

    @Deprecated("The replacement needs a library")
    override fun onActivityResult(code: Int, result: Int, data: Intent?) {
        @Suppress("DEPRECATION")
        super.onActivityResult(code, result, data)
        val folder = data?.data
        if (code != PICK_TRACKS || result != RESULT_OK || folder == null) return
        contentResolver.takePersistableUriPermission(folder, Intent.FLAG_GRANT_READ_URI_PERMISSION or Intent.FLAG_GRANT_WRITE_URI_PERMISSION)
        prefs().edit().putString(TRACK_FOLDER, folder.toString()).apply()
        loadTracks(::showTracks)
    }

    /** Also if the car is there but its GPS is not. The demo shows its own. */
    private fun lapsShown() = session !is DemoSession && (stale || !PhoneLaps.carHasFix)

    private fun showIdle() {
        status.setText(R.string.idle)
        showDriver(null)
    }

    private fun showDriver(s: Snapshot?) {
        val blinkOn = SystemClock.elapsedRealtime() / 250 % 2 == 0L        // 2 Hz, as the HUD
        val values = s?.frame?.values ?: emptyMap()
        val d = Dash.of(s?.schema, values, stale, s?.track, s?.sectors, s?.g ?: emptyList(), s?.gLimits ?: emptyList(),
            if (phoneShown()) phoneG.view() else null,
            if (lapsShown()) PhoneLaps.view else null,
            s?.call.takeIf { s != null && s.link == Link.CONNECTED && SystemClock.elapsedRealtime() - s.heardAt < RELAY_QUIET_MS }, PhoneLaps.mph)
        val link = status.text.toString()
        d.track?.let { status.append("  \u00B7  $it") }
        val phone = ArrayList<String>()
        if (lapsShown()) phone += getString(if (PhoneLaps.tracks?.tracks.isNullOrEmpty()) R.string.phone_laps_no_tracks else R.string.phone_laps_on) + ", " +
            getString(when (PhoneLaps.phase) { Ins.Phase.WAITING -> R.string.filter_park; Ins.Phase.LEVEL -> R.string.filter_north; Ins.Phase.RUNNING -> R.string.filter_live })
        if (phoneShown()) phone += getString(if (phoneG.hasGps) R.string.phone_g_on else R.string.phone_g_no_gps)
        recorder?.let {
            phone += getString(when {
                it.failed -> R.string.phone_log_failed_short
                it.hasGps -> R.string.phone_log_on
                else -> R.string.phone_log_no_gps
            })
        }
        phone.forEach { status.append("  \u00B7  $it") }
        val car = s?.car.takeIf { !stale }
        // The track with whichever of the two is timing the laps.
        carStatus.text = listOfNotNull(link, d.track.takeIf { !lapsShown() }).joinToString("  \u00B7  ") + "\n" + carText(s, car)
        phoneStatus.text = when {
            session is DemoSession -> ""
            !phoneG.running && recorder == null -> getString(R.string.phone_waits)
            phone.isEmpty() -> getString(R.string.phone_standby)
            else -> (phone + listOfNotNull(d.track.takeIf { lapsShown() })).joinToString("  \u00B7  ")
        }
        disconnect.isEnabled = session != null
        newSession.isEnabled = car != null && asked == null
        logging.isEnabled = car != null && asked == null
        logging.setText(if (car != null && !car.logging) R.string.start_logging else R.string.stop_logging)
        dash.show(d, status.text.toString(), !stale, blinkOn)
        sensors.show(status.text.toString(), !stale)
        driver.text = DriverView.lines(s?.schema, values, stale, blinkOn)
            .joinToString("\n") { (label, text) -> label.padEnd(9) + text }
    }

    private fun carText(s: Snapshot?, car: CarState?) = when {
        asked != null -> getString(R.string.car_waiting)
        car == null -> if (!stale && (s?.frames ?: 0) > 30) getString(R.string.car_old) else ""
        car.stopped -> getString(R.string.car_stopped)
        car.logging -> getString(R.string.car_logging, car.logFile)
        else -> getString(R.string.car_not_logging)
    }

    private fun confirm(title: Int, message: Int, action: () -> Unit) {
        AlertDialog.Builder(this)
            .setTitle(title)
            .setMessage(message)
            .setPositiveButton(title) { _, _ -> action() }
            .setNegativeButton(R.string.cancel, null)
            .show()
    }

    private fun command(what: Command) {
        val car = session?.latest?.car
        if (car == null) { tell(R.string.car_silent); return }
        asked = Asked(what, car.sessions, SystemClock.elapsedRealtime())
        session?.command(what.line)
    }

    /** Says what came of the last command: only the car's own word counts as done. */
    private fun checkAsked(car: CarState?) {
        val a = asked ?: return
        val done = car != null && when (a.what) {
            Command.STOP -> car.stopped
            Command.START -> car.logging
            Command.NEW -> car.sessions != a.sessions
        }
        if (!done && SystemClock.elapsedRealtime() - a.at < ANSWER_MS) return
        asked = null
        tell(when {
            !done -> if (a.what == Command.START && car != null) R.string.start_failed else R.string.car_silent
            a.what == Command.STOP -> R.string.car_stopped
            a.what == Command.START -> R.string.started
            car?.logging == true -> R.string.new_session_done
            else -> R.string.new_session_no_log
        })
    }

    private fun show(s: Snapshot) {
        val now = SystemClock.elapsedRealtime()
        rate.addLast(now to s.frames)
        while (now - rate.first().first > 3000) rate.removeFirst()
        val (t0, n0) = rate.first()
        val hz = if (now > t0) (s.frames - n0) * 1000.0 / (now - t0) else 0.0
        val age = if (s.frame == null) null else (now - s.frameAt) / 1000.0

        shown = s
        stale = age == null || age > Session.STALE_MS / 1000.0
        val schema = s.schema?.let { "${it.channels.size} channels, ${it.radioCount} on the radio" } ?: "no channel list yet"
        status.text = when {
            s.link == Link.DEMO -> getString(R.string.demo_running)
            s.link == Link.CONNECTING -> getString(R.string.connecting, deviceName)
            s.link == Link.RETRYING -> getString(R.string.retrying, deviceName)
            s.call != null -> getString(if (now - s.heardAt < RELAY_QUIET_MS) R.string.relay_on else R.string.no_data, deviceName)
            stale -> getString(R.string.no_data, deviceName)
            else -> getString(R.string.connected, deviceName)
        }
        checkAsked(s.car)
        showDriver(s)
        counters.text = String.format(Locale.US, "%s\n%.1f Hz  age %s  crc %d  missed %d",
            schema, hz, age?.let { String.format(Locale.US, "%.1f s", it) } ?: "-", s.crcRejects, s.missed)
        val drops = Dropouts.log
        message.text = (listOf(getString(R.string.dropouts, version, drops.size)) + drops.take(8) +
            (if (PhoneLaps.log.isEmpty()) emptyList() else listOf("", getString(R.string.phone_laps_log)) + PhoneLaps.log.take(16))).joinToString("\n")
        rows.notifyDataSetChanged()
    }

    // ---- paired devices ----

    private fun askThenListDevices() {
        if (Build.VERSION.SDK_INT >= 31 && !mayConnect()) {
            requestPermissions(arrayOf(Manifest.permission.BLUETOOTH_CONNECT), 1)
        } else listDevices()
    }

    override fun onRequestPermissionsResult(code: Int, permissions: Array<out String>, results: IntArray) {
        if (code == ASK_LOCATION) {
            if (results.isEmpty()) return               // interrupted, not answered
            if (PhoneRecorder.allowed(this)) {
                if (driving() && session !is DemoSession) startPhone()
                if (driving()) startPhoneLog()
                if (sensors.visibility == View.VISIBLE) sensors.start()
            } else {
                phoneLog.isChecked = false
                tell(R.string.phone_log_permission)
            }
            return
        }
        if (results.firstOrNull() == PackageManager.PERMISSION_GRANTED) listDevices()
        else if (results.isNotEmpty()) tell(R.string.no_permission)
    }

    private fun mayConnect() = Build.VERSION.SDK_INT < 31 ||
        checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED

    @SuppressLint("MissingPermission")          // mayConnect()
    private fun connect(d: BluetoothDevice) {
        deviceName = d.name ?: d.address
        message.text = ""
        prefs().edit().putString(LAST_DEVICE, d.address).apply()
        val p = prefs()
        // The pit's last word outlives the app being closed for a moment, but not until the next day.
        val kept = System.currentTimeMillis() - p.getLong(CALL_AT, 0) in 0..CALL_KEPT_MS
        val call = if (kept) PitCall(p.getString(CALL_FLAG, null)?.firstOrNull() ?: 'G', p.getBoolean(CALL_PIT, false), p.getInt(CALL_LIMIT, 0)) else PitCall()
        begin(BluetoothSession(d, call) {
            p.edit().putLong(CALL_AT, System.currentTimeMillis()).putString(CALL_FLAG, it.flag.toString())
                .putBoolean(CALL_PIT, it.called).putInt(CALL_LIMIT, it.limit).apply()
        })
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
        if (adapter == null) { tell(R.string.no_bluetooth); return }
        if (!adapter.isEnabled) { tell(R.string.bluetooth_off); return }
        val devices = adapter.bondedDevices.sortedBy { it.name ?: it.address }
        if (devices.isEmpty()) { tell(R.string.none_paired); return }
        AlertDialog.Builder(this)
            .setTitle(R.string.paired_title)
            .setItems(devices.map { it.name ?: it.address }.toTypedArray()) { _, i -> connect(devices[i]); open(dash); startPhoneLog() }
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
        private val PANEL = Color.rgb(28, 28, 32)
        const val REFRESH_MS = 100L
        const val ANSWER_MS = 10_000L           // opening a log can hold the car up for seconds
        const val LAST_DEVICE = "lastDevice"
        const val PHONE_LOG = "phoneLog"
        const val TRACK_FOLDER = "trackFolder"
        const val ASK_LOCATION = 2
        const val RELAY_QUIET_MS = 3000L        // it says something every second
        const val CALL_AT = "callAt"; const val CALL_FLAG = "callFlag"; const val CALL_PIT = "callPit"; const val CALL_LIMIT = "callLimit"
        const val CALL_KEPT_MS = 3_600_000L
        const val PICK_TRACKS = 3
    }
}
