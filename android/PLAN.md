# Plan: bare-bones Android telemetry viewer

**Status 2026-12-22:** phases 1 and 2 done, phase 3 working on the
bench; not yet driven. The phone now gets its own stream, not a mirror; see
[README.md](README.md). The relay passed a one-hour soak on 2026-12-20. The
rest of this file is the plan as first written.

Written 2026-12-20. Nothing here is built yet. This is a plan only: no Bluetooth
test has been run for it, and none should be until the ESP32 relay's longevity
test is finished.

## Goal

An app you can install on an Android phone that connects to the ESP32
Bluetooth relay (Due `Serial3` -> ESP32 -> Bluetooth serial), decodes the car's
binary telemetry frames the same way `gui/telemetry_gui.py` does, and shows the
latest value of every channel as text. No plots, no map, no logging: it exists
to prove the whole chain car -> ESP32 -> phone works and to be the base for
anything richer later.

## What the phone will and will not get

From `telemetry-framing.md` and the firmware's phone path:

- Every **live** frame is mirrored to the phone byte for byte (10 Hz by
  default, 25 radio channels). Replay (backfill) frames are not mirrored.
- The phone can send **`SCHEMA`** and gets the channel list back on the same
  link. That is the only command the car's phone path answers today: no
  backfill, no `RATE`, no race control. So the app shows gaps; it cannot fill
  them.
- Frames that arrive before the schema cannot be decoded. A phone that joins
  mid-session gets a complete picture within about a second, because a
  keyframe (every radio channel) goes out once a second.
- The schema is about 1.9 kB of text and stalls the car's main loop for about
  165 ms while it is sent. Ask once per connection (retry only if nothing
  arrives), never in a loop.

## Scope

In:
- Pick a paired Bluetooth device, connect, show connection state.
- Send `SCHEMA`, parse it, show "47 channels, 25 on the radio".
- Decode frames (sync, length, CRC-16, bitmap, values), merge on-change frames
  into a running state, show one line per channel: name, value, unit.
  Channels the schema says are not on the radio show a dash.
- Counters: frames received, CRC rejects, missed frames (from `seq` and the
  stride in the flags), frame rate, age of the last frame.
- Show non-frame text lines (the `!` replies) in a small line at the bottom.
- A "demo" button that feeds a built-in synthetic stream through the same
  decoder, so the display can be checked on the phone with no link at all.

Out (not in this version): plots, map, lap view, logging to a file, backfill,
race-control commands, BLE, iOS, a Play Store release.

## Decisions to make now (proposed defaults)

- **Folder:** `android/` in this repo, with its own `README.md` for how to build
  and install. No firmware or GUI file changes.
- **Language:** Kotlin, one `Activity`, no AndroidX or other libraries if it can
  be avoided: fewer things to pin, fewer downloads. Plain `android.bluetooth`
  classic RFCOMM, serial profile UUID `00001101-0000-1000-8000-00805F9B34FB`.
- **Decoder is plain Kotlin with no Android imports**, in its own file, so it can
  be tested on a desktop JVM against known frames before any phone is involved.
  It is a port of `BinaryDecoder`, `_consume_frames` and `_schema_line`, and
  the spec is `telemetry-framing.md`.
- **Pairing is done in Android's Bluetooth settings, not in the app.** The app
  lists already-paired devices. That keeps it from needing a location
  permission, which scanning for new devices would require.
- **Permissions:** `BLUETOOTH_CONNECT` (asked at run time) on Android 12 and
  later; the older `BLUETOOTH` permission on earlier versions. Choose the
  minimum Android version from the phone you will install it on (open
  question below).
- **Build tool: Gradle with pinned versions** (Gradle, Android Gradle Plugin,
  Kotlin, compile and target SDK, build tools), recorded in
  `android/README.md`. The alternative, calling the Android command-line tools
  directly with no Gradle, needs fewer downloads but is more fiddly to
  maintain; revisit only if Gradle proves a problem.
- **Install:** a debug APK, signed with the debug key, copied to the phone or
  installed with `adb`. No Play Store, no release signing.

## Toolchain: nothing is installed yet

Checked on this machine today: **no Java (JDK), no Android SDK, no Gradle, no
`adb`**, and none of the usual install folders exist. All of it would be new.

- **Install location matters.** The system drive has only about 22 GB free,
  which is tight for an Android SDK plus Gradle's download cache (several GB;
  that is an estimate, not a measurement). The `Z:` network share is slow for
  the many small files Gradle writes, which this project's notes already warn
  about. Put the JDK, the SDK and Gradle's cache on a **local data drive**
  with plenty of room, and point to them with environment variables
  (`ANDROID_HOME`, `GRADLE_USER_HOME`, `JAVA_HOME`) rather than writing paths
  into any file in this repo.
- **Pin and record** every version in `android/README.md`, with the download
  source and a SHA-256 for each archive, in the style of `toolchain.md`. Keep
  the archives out of git.
- Needs the phone's USB debugging if installing with `adb`; otherwise copy the
  APK across and allow installs from that source.
- All of this needs your go-ahead first: it is several GB of downloads and
  changes to the machine.

## Phases

### 1. Decoder, with no phone and no Bluetooth

1. Write the decoder and a small JVM test program.
2. Test vectors, all from things already in the repo or computed from them:
   the worked 26-byte example in `telemetry-framing.md` (it decodes to
   `speedMph` 45.23 and `fusedSpeed` 45.19, seq 1000, uptime 25.000 s, stride
   4); the CRC check value (`"123456789"` -> `0x29B1`); a frame with a
   deliberately wrong CRC (must be rejected); a false `A5 5A` inside text; a
   frame split across two reads; text interleaved between frames; a schema
   block with `!RADIOMASK`.
3. Cross-check against the Python decoder: generate a few hundred random
   frames in Python, decode them there and in Kotlin, compare every value.
   Test data are synthetic. **Do not commit a recording of the car's real
   stream:** it carries coordinates, and the private test venue must never
   appear in the repo.

**Done when:** every vector passes and the Kotlin and Python decoders agree on
all generated frames.

### 2. App shell with the demo stream

Device list, connect/disconnect button, the channel table, the counters, and the
demo stream. No Bluetooth code yet beyond listing paired devices.

**Done when:** the app builds, installs, and the demo shows the channels
changing, the counters moving, and a deliberately corrupted demo frame counted
as a CRC reject.

### 3. Real link (only after the relay's longevity test finishes)

1. Connect, send `SCHEMA` once, retry once after a few seconds if no answer.
2. Run the reader on a background thread and hand parsed rows to the screen
   at about 10 Hz, never drawing on every byte.
3. Handle the link dropping (car off, phone out of range): show it, keep the
   last values greyed out, and reconnect on its own with a delay between
   tries.

**Done when:** with the car powered and the relay up, the app shows live values
that match the Python GUI's for the same moment; CRC rejects stay near zero;
the missed-frame counter agrees with the GUI's over a few minutes; and it
survives walking out of range and back without a restart. Measured numbers
(rate, rejects, reconnect time) go in `android/README.md` with the date.

### 4. Hardening, if wanted

Screen kept on while connected; a foreground service so it keeps running with
the screen off; battery use; a longer soak. Not needed to prove the chain.

## Open questions

- **Which phone and Android version?** It sets the minimum version and which
  Bluetooth permissions apply.
- **App name and package id.** Needs a generic id that contains no personal name
  or account.
- **Local drive and folder** for the toolchain. (Not recorded in the repo.)
- **Does the relay pair with a PIN?** The app does not care, but the first
  connection will ask for it.
- Is the next richer step plots on the phone, or logging to a file? That decides
  whether the decoder stays inside the app or becomes a small library.

## Rules for this folder

- `telemetry-framing.md` is the spec. A change to the frame format changes the
  firmware, the Python decoder, this decoder and that file together.
- No machine-specific paths, account names or the NAS name in anything
  committed.
- New source files get the GPL-3.0-or-later header the rest of the repo uses.
- Never commit toolchain downloads, keystores, `local.properties` or build
  output; add them to `.gitignore` when the folder gets its first code.
