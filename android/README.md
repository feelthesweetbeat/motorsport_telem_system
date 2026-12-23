# Android telemetry viewer

A bare-bones phone display for the car's telemetry, over the ESP32 Bluetooth
relay. [PLAN.md](PLAN.md) has the scope and phases;
[../telemetry-framing.md](../telemetry-framing.md) is the wire format.

**Status, 2026-12-22:** phase 1 (the decoder) is done and tested on a PC. The
phase 2 app (channel table, counters, demo stream, list of paired devices)
builds and passes lint, but **has not been run on a phone yet**. It cannot
connect to the car: that is phase 3.

App id `org.tslmotorsport.btDash` (permanent; a new id would be a separate
app), shown as "TSL BT Dash", Android 8 (API 26) and newer.

## Build and test

```powershell
.\android\build.ps1                  # decoder tests, cross-check with the GUI's decoder, lint, APK
.\android\build.ps1 <gradle task>    # anything else
.\android\build.ps1 --stop           # end Gradle's background process
```

The APK is `android/app/build/outputs/apk/debug/app-debug.apk`. Copy it to the
phone and open it, or, with USB debugging on, run
`android\toolchain\sdk\platform-tools\adb.exe install -r <apk>`.

The cross-check needs the Python that runs the GUI (`-Python <path>` if it is
not in the usual place).

| File | What it is |
|---|---|
| `decoder/src/main/.../Decoder.kt` | the decoder; no Android imports |
| `decoder/src/test/.../Vectors.kt` | fixed vectors, including the worked example in the framing doc |
| `decoder/src/main/.../Demo.kt` | the synthetic car behind "Start demo" |
| `app/` | the app: one activity, no libraries |
| `crosscheck.py`, `Crosscheck.kt` | a random stream decoded by Python and Kotlin, every value compared bit for bit |

Result on 2026-12-22: all vectors pass; 1,952 frames identical, with 143 CRC
rejects and 975 missed frames counted the same by both.

The Kotlin is stricter than the Python on purpose. It refuses a schema with a
line missing (a lost `!CH` line shifts every value after it) and any frame that
does not exactly fit the schema.

## Toolchain

`android/toolchain` is not in git. It is a junction to a folder holding:

| Folder | Version | Archive and checksum |
|---|---|---|
| `jdk-17.0.21.1+2` | Eclipse Temurin 17.0.21.1+2, Windows x64 | [zip](https://github.com/adoptium/temurin17-binaries/releases/download/jdk-17.0.21.1%2B2/OpenJDK17U-jdk_x64_windows_hotspot_17.0.21.1_2.zip), SHA-256 `eafba0944f777abdc74d5aad16049c9b5a1275b6ce99e2939ba9f7f3e6f08c87` |
| `gradle-9.9.4` | Gradle 9.9.4 | [zip](https://services.gradle.org/distributions/gradle-9.9.4-bin.zip), SHA-256 `b2e9488498a2495d12f499d55c9a16fc48b1961ef051d384e13276e333de9f9b` |
| `sdk/cmdline-tools/latest` | Android command-line tools 24.0 | [zip](https://dl.google.com/android/repository/commandlinetools-win-17093898_latest.zip), SHA-256 `38b020bc7228564ced7ca5657410569f2528e1a64d4987d9a3eb5ca19c2fdf4a` |
| `sdk/platform-tools` | 37.0.3 | installed by the SDK tool |
| `sdk/platforms/android-37.0` | revision 2 | installed by the SDK tool |
| `sdk/build-tools/36.0.0` | 36.0.0 | installed by the SDK tool |
| `gradle-home` | - | Gradle's download cache; fills itself |

Fetched by Gradle: Kotlin 2.2.10 and Android Gradle Plugin 9.5.3 (both in `build.gradle.kts`). The plugin needs Gradle 9.6.0 or newer and build-tools
36.0.0, supports up to API 37, and brings the same Kotlin.

To restore it: unpack the JDK and Gradle zips into the folder, and the
command-line tools so that `sdk\cmdline-tools\latest\bin` exists. Installing the
SDK packages means accepting the
[Android SDK terms](https://developer.android.com/studio/terms). In PowerShell:

```powershell
New-Item -ItemType Junction -Path android\toolchain -Target <folder>
$env:JAVA_HOME = (Resolve-Path 'android\toolchain\jdk-17.0.21.1+2').Path
$sdk = (Resolve-Path 'android\toolchain\sdk').Path
foreach ($p in 'platform-tools', 'platforms/android-37.0', 'build-tools/36.0.0') {
    & "$sdk\cmdline-tools\latest\bin\android.exe" --no-metrics "--sdk=$sdk" sdk install $p
}
```

- The Android tools also write about 260 MB, and the debug signing key, to
  `.android` in the user's profile.
- Never delete recursively through the junction: that deletes the real tools.
