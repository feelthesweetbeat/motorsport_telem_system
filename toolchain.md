# Toolchain

Everything needed to build and flash the Due firmware, pinned. A checkout plus
`toolchain/` is the whole build; nothing is taken from the host. `toolchain/` is
**not in git** (2.4 GB; the ARM archive alone is 364 MB against GitHub's 100 MB
per-file limit), and nothing in the tree downloads it, so a fresh clone must
restore it using this file.

## Pinned versions

| Tool | Version | Lives at | Archive (SHA-256) |
|---|---|---|---|
| ARM GNU Toolchain | 13.2.Rel1 (`arm-none-eabi-gcc` 13.2.1 20231009, build arm-13.7), mingw-w64-i686 host | `toolchain/arm-gnu-toolchain-13.2.Rel1-mingw-w64-i686-arm-none-eabi/` | `arm-gnu-toolchain.zip` 364,076,945 B `51d933f00578aa28016c5e3c84f94403274ea7915539f8e56c13e2196437d18f` |
| CMake | 4.4.3 windows-x86_64 | `toolchain/cmake-4.4.3-windows-x86_64/` | `cmake.zip` 54,408,599 B `4d52ebab7193a698651639ed80d8d04fd903358843572cf44c7fd234cb7c26ab` |
| Ninja | 1.13.2 | `toolchain/ninja/ninja.exe` | `ninja.zip` 291,570 B `07fc8261b42b20e71d1720b39068c2e14ffcee6396b76fb7a795fb460b78dc65` |
| BOSSA (`bossac`) | 1.9.1-17-g89f3556 | `toolchain/bossac/bossac.exe` | `bossac.tar.gz` 1,260,628 B `5c994d04354f0db8e4bea136f49866d2ba537f0af74b2e78026f2d4fc75e3e39` |

Extracted binaries, for checking an existing install:
`bossac.exe` `a510b5a37b7110d6fd2baa527e7087880c63611ee8defdad3631b6794b1cb873`,
`ninja.exe` `e52a7ad9538d9618c67a0bd777964e2eec8a30f68b810a2f6adce1f2daf847b8`.

**Download sources are not recorded anywhere in this tree.** The archives came
from the tools' own release pages (Arm Developer, Kitware, ninja-build, shumatech
BOSSA); the SHA-256 values above are the authoritative check, not a URL. Verify
a download against them before extracting. If a hash differs you have a
different build, not necessarily a wrong one - see "Changing a pin".

Also required, not vendored:

| Tool | Version | Used for |
|---|---|---|
| Python | 3.11.9 (`C:\Users\LuiFam\AppData\Local\Programs\Python\Python311\python.exe`) | the GUI and the bench scripts |
| GUI packages | `gui/requirements.txt`: pyserial>=3.5, pyqtgraph>=0.13, PySide6>=6.5, numpy>=1.24 | `gui/` |

## Restoring `toolchain/` on a fresh clone

PowerShell, from the repo root, with the four archives in `toolchain\`:

```powershell
cd toolchain
Expand-Archive cmake.zip .                         # -> cmake-4.4.3-windows-x86_64\
Expand-Archive arm-gnu-toolchain.zip .             # -> arm-gnu-toolchain-13.2.Rel1-...\
Expand-Archive ninja.zip ninja                     # -> ninja\ninja.exe
mkdir bossac; tar -xzf bossac.tar.gz -C bossac --strip-components=1   # -> bossac\bossac.exe
```

The archives unpack to exactly these paths (checked against their contents);
`build.ps1` and `cmake/arduino-due-toolchain.cmake` hard-code them. After
extracting, `cmake.exe --version` should print 4.4.3 and
`arm-none-eabi-gcc.exe --version` should print 13.2.1. The `.zip`/`.tar.gz`
files may be deleted after extraction; the empty `toolchain/arm-gnu-toolchain/`
directory is an unused leftover.

The tools may also live outside the project, linked in as `toolchain\` (the
build only accepts a cmake under that path). From the repo root:

```powershell
New-Item -ItemType Junction -Path toolchain -Target <folder holding the four tools>
```

Checked 2026-12-22: a build through a junction is byte-identical.

The vendored libraries are separate: clone with `git clone --recurse-submodules`
(or `git submodule update --init`). Pinned commits, as recorded in `.gitmodules`
and the tree:

| Library | Commit | Upstream |
|---|---|---|
| `third_party/ArduinoCore-sam` | `790ff2c852bf159787a9966bddee4d9f55352d15` | arduino/ArduinoCore-sam |
| `third_party/DueTimer` | `1ac2e5da962029fbe12b8faad3808b03694b0c9f` | ivanseidel/DueTimer |

`I2Cdev`, `MPU9150`, `WiseChipHUD` and `SD` are committed as plain source.
`WiseChipHUD` is patched to give up on a dead bus (marked "Local change"). `SD`
is upstream arduino-libraries/SD at `32f14bd592b4af168a5bf165cccdf63b13031d96`, patched
for non-blocking card writes; `third_party/SD/VENDORED.md` records the patch.

## Building and flashing

```powershell
.\build.ps1                       # configure if needed, then build
.\build.ps1 -Flash -Port COM10    # build and flash
.\build.ps1 -Reconfigure          # delete build\ and start clean
```

`build.ps1` never consults PATH: it passes the pinned cmake, ninja and
`-G Ninja` explicitly. Use it rather than calling `cmake` yourself.

Flashing rules that are easy to get wrong (details in `hardware-reference.md`):

- **Never pass `-R` to bossac.** It leaves the chip wedged, neither running the
  sketch nor in ROM SAM-BA. The `flash` target omits it on purpose.
- **Never open the programming port at 1200 baud** except as the deliberate
  erase touch the flash target performs; it wipes flash and clears the boot
  fuse, which bossac then re-sets with `--boot=1`.
- A flash is confirmed by the boot banner on COM10, not by the flash log.

## Why the toolchain is guarded

On 2026-11-01 installing MSYS2 put `C:\msys64\ucrt64\bin` on the **machine**
PATH, which outranks every user PATH entry, so bare `cmake` silently became
MSYS2's and reconfigured the build tree into it. Both were 4.4.3, so nothing
broke and nothing complained; the build just stopped being self-contained.

`CMakeLists.txt` therefore **refuses to configure with any cmake whose real path
is not under `toolchain/`**, with a `FATAL_ERROR` naming the right one. Override
deliberately with `-DTSL_ALLOW_ANY_CMAKE=ON`. `build.ps1` supplies the correct
cmake so the refusal does not fire in normal use. (A refused run can still leave
a stray `build/CMakeCache.txt` stamped by the wrong cmake; `.\build.ps1
-Reconfigure` clears it.)

Other host compilers are inert here: Visual Studio 2022 Build Tools are
installed on the development machine but cannot be selected, because
`-G Ninja` is explicit, the toolchain file sets `CMAKE_SYSTEM_NAME Generic`, and
the compilers are absolute paths. Verified 2026-12-09 by a clean build to a
scratch tree producing a byte-identical `.bin` (139,836 B, md5
`5df989292a7ec0ad19fef731f5dff4b1`) to the existing one. `CMAKE_DLLTOOL` is
forced to `NOTFOUND` so no host binutils leaks into the cache.

## Changing a pin

1. Put the new tool under `toolchain/` (the guard accepts anything under that
   directory, so a new cmake needs no CMake edit).
2. Update the path in `build.ps1`, `CMakeLists.txt` (`TSL_PINNED_CMAKE`) and, for
   the compiler, `cmake/arduino-due-toolchain.cmake`.
3. Rebuild and **compare the `.bin`** against the previous one. A byte-identical
   binary is the strongest evidence a swap was inert; a different one means the
   compiler or libraries changed behaviour and the result needs re-validating on
   the car before it is trusted.
4. Update the versions and hashes in this file.

## Not covered

The GUI executable is built separately by `gui/build_exe.ps1` (PyInstaller) and
is not part of the firmware toolchain. An ESP32 toolchain for the Bluetooth
bridge does not exist yet.
