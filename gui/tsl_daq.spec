# -*- mode: python ; coding: utf-8 -*-
# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""PyInstaller build for the tsl_daq telemetry GUI.

onedir, not onefile. onefile would re-extract the whole payload - including
~4200 map tiles, 65 MB - into a temp folder on every launch, which costs several
seconds of startup and gains nothing: the app is distributed as a folder or an
installer either way.

Tiles, tracks and reference laps are bundled AND written in place - there is
one data directory and it sits beside the executable, which onedir makes
writable. Nothing goes to %LOCALAPPDATA%: a per-user copy shadows the shipped
file, so a saved correction silently became the authoritative one in a place
nobody could see. See paths.py. If the install directory ever has to be
read-only, TSL_DAQ_DATA points the whole lot somewhere writable.
"""

import os

block_cipher = None
HERE = os.path.abspath(SPECPATH)


# Working files that live in the data directories and must not be distributed.
# `.deleted` is a venue someone took out with "Delete track..." - it is kept
# beside the original ON PURPOSE so it can be renamed back, and shipping it
# would put a venue the user deliberately removed into everyone else's build.
# `.preedit` is a hand-made backup, `.part` a half-written tile or track that
# only exists between a write and its rename.
SKIP_SUFFIX = (".deleted", ".preedit", ".part", ".bak", ".tmp")


def tree(folder, prefix):
    """Collect a data folder, preserving its layout."""
    out = []
    root = os.path.join(HERE, folder)
    for dirpath, _dirs, files in os.walk(root):
        for f in files:
            if f.endswith(SKIP_SUFFIX) or ".deleted-" in f:
                continue
            full = os.path.join(dirpath, f)
            rel = os.path.relpath(dirpath, root)
            dest = prefix if rel == "." else os.path.join(prefix, rel)
            out.append((full, dest))
    return out


# reference_laps too, which the docstring above always claimed and the code
# did not do: a saved reference is the thing the Lap Analysis tab compares
# against, and a build without them silently offers an empty picker.
datas = (tree("tiles", "tiles") + tree("tracks", "tracks")
         + tree("reference_laps", "reference_laps"))
# Frame and sign conventions travel with the build: anyone reading a fused_*
# channel needs them, and getting them wrong is the single most expensive
# mistake available here.
_doc = os.path.join(HERE, os.pardir, "estimator.md")
if os.path.exists(_doc):
    datas.append((os.path.abspath(_doc), "."))
for extra in ("map.png", "map.json"):
    if os.path.exists(os.path.join(HERE, extra)):
        datas.append((os.path.join(HERE, extra), "."))

a = Analysis(
    ["telemetry_gui.py"],
    pathex=[HERE],
    binaries=[],
    datas=datas,
    # Named explicitly rather than left to static analysis. `fusion` in
    # particular is imported INSIDE fusion_full.derive_channels() - a
    # function-level import, which is exactly the kind modulegraph can miss -
    # and a missing estimator module would only show up as a crash when
    # somebody pressed "Compute fused channels" in a deployed build.
    # `turntable` is reached from no GUI code path at all yet; it ships so the
    # calibration workflow is available in the frozen build too.
    hiddenimports=[
        "analysis", "laptiming", "filters", "phone_log", "mapview", "paths",
        "fusion", "fusion_full", "turntable", "estimator_tab", "units",
        # boot_cal is imported INSIDE fusion_full.derive_channels(), the same
        # function-level trap described above for `fusion` - and it is on the
        # default path now, so missing it breaks the estimator outright rather
        # than some corner of it. triad_boot is named explicitly rather than
        # relied on arriving transitively through boot_cal.
        "boot_cal", "triad_boot",
        # The Track Editor and everything it reaches. `track_edit` itself is a
        # function-level import in AnalysisWindow.__init__, so the whole chain
        # below it is at risk of being dropped together - and `export_trk` and
        # `fetch_tiles` are function-level imports INSIDE it ("Write card
        # file" and "Save map tiles..."), which is the same trap again one
        # level down. Each would have failed only when a button was pressed in
        # a deployed build.
        "track_edit", "centreline_edit", "fetch_track", "export_trk",
        "fetch_tiles",
        # sf_geometry holds the start/finish tangent maths that used to live in
        # the retired gen_track_tables.py. export_trk imports it at module
        # scope, so it would arrive transitively - named anyway, because the
        # module it arrives through is itself a hiddenimport and one more link
        # in that chain is one more thing to notice.
        "sf_geometry",
        # The Rocket Telemetry tab, from tsl_daq_model_rocket. Another
        # FUNCTION-LEVEL import, in AnalysisWindow.__init__ beside track_edit,
        # so the same trap: without this the tab is simply absent from a
        # deployed build. It subclasses TelemetryWindow and adds no
        # third-party dependency of its own.
        "rocket_tab",
    ],
    hookspath=[],
    runtime_hooks=[],
    # Qt ships a lot this app never touches; excluding it roughly halves the
    # build. WebEngine alone is >100 MB.
    excludes=[
        "tkinter", "matplotlib", "scipy", "PIL", "pandas", "IPython",
        "PySide6.QtWebEngineCore", "PySide6.QtWebEngineWidgets",
        "PySide6.QtQuick", "PySide6.QtQml", "PySide6.Qt3DCore",
        "PySide6.QtMultimedia", "PySide6.QtBluetooth", "PySide6.QtCharts",
        "PySide6.QtDataVisualization", "PySide6.QtPdf", "PySide6.QtDesigner",
        "PySide6.QtTest", "PySide6.QtSql", "PySide6.QtHelp",
    ],
    noarchive=False,
)

# ------------------------------------------------------------- Qt trimming --
# `excludes` above drops Python MODULES. It does NOT drop Qt's shared
# libraries, and the difference is worth 17 MB: QtQml, QtQuick and QtPdf are
# all excluded up there, their .pyd bindings are correctly absent from the
# build - and Qt6Qml.dll (5.1 MB), Qt6Quick.dll (6.3 MB) and Qt6Pdf.dll
# (4.4 MB) shipped anyway.
#
# They arrive as the DEPENDENCIES OF TWO PLUGINS that PyInstaller's PySide6
# hook collects wholesale. Measured from the import tables of all 94 binaries
# in a built dist:
#
#   plugins/platforminputcontexts/qtvirtualkeyboardplugin.dll    33 KB
#       -> Qt6VirtualKeyboard -> Qt6Quick -> Qt6Qml
#          + Qt6QmlModels, Qt6QmlMeta, Qt6QmlWorkerScript      13.0 MB
#   plugins/imageformats/qpdf.dll                               41 KB
#       -> Qt6Pdf                                               4.4 MB
#
# 74 KB of plugin pulling 17.4 MB of library. An on-screen touch keyboard and
# a PDF image reader are both things this app has no use for, and nothing else
# in the bundle imports either chain - so no Python code can reach them even
# by accident. Checked by renaming all nine aside in a built dist: the GUI
# launches and runs identically.
#
# Qt6Qml is also the one binary here that registers x64 unwind tables at
# runtime (RtlAddFunctionTable, which its JavaScript engine needs). That is
# legitimate, but it is the API a shellcode loader uses for the same purpose,
# so behavioural AV watches it - dropping a JIT this app never calls removes
# the most flaggable construct in the build as well as the weight.
#
# NOT dropped, deliberately:
#   opengl32sw.dll (19.7 MB) is the biggest single file in PySide6 and NOTHING
#   imports it - Qt LoadLibrary's it at runtime as Mesa's software GL fallback,
#   when a machine has no usable desktop OpenGL. It is dead weight on any
#   machine with a working driver, which is exactly why removing it cannot be
#   tested on one: the build still ran here with it hidden, but here is the
#   case where it was never going to load. The plots run on
#   GraphicsView.useOpenGL(True), so on a bare VM or an RDP session this file
#   is the difference between working and not; `--no-gpu` is the manual
#   fallback. Add it to _QT_DROP if the build is only ever for known hardware.
#
#   Qt6Network.dll (1.7 MB) stays because QtNetwork.pyd and the TLS backend
#   plugins still import it. Nothing in gui/ uses it - tiles are fetched with
#   urllib - but unpicking the plugin set to save 2.7 MB risks breaking HTTPS
#   in a way that would only show up in the field.
_QT_DROP = (
    "pyside6/plugins/platforminputcontexts/qtvirtualkeyboardplugin.dll",
    "pyside6/qt6virtualkeyboard.dll",
    "pyside6/qt6quick.dll",
    "pyside6/qt6qml.dll",
    "pyside6/qt6qmlmodels.dll",
    "pyside6/qt6qmlmeta.dll",
    "pyside6/qt6qmlworkerscript.dll",
    "pyside6/plugins/imageformats/qpdf.dll",
    "pyside6/qt6pdf.dll",
)


def _qt_dropped(dest):
    """True when this TOC destination is one of the libraries above."""
    d = dest.replace("\\", "/").lower()
    return any(d == p or d.endswith("/" + p) for p in _QT_DROP)


# Matched per pattern rather than by a total count, so a PySide6 layout change
# says WHICH library it stopped finding instead of silently putting QML back in
# the build. A pattern that matches nothing is reported and tolerated - Qt
# retiring a plugin is not a reason to fail a build - but it is never silent.
_kept = [b for b in a.binaries if not _qt_dropped(b[0])]
_hit = {p: 0 for p in _QT_DROP}
_freed = 0
for _b in a.binaries:
    if _qt_dropped(_b[0]):
        _d = _b[0].replace("\\", "/").lower()
        for _p in _QT_DROP:
            if _d == _p or _d.endswith("/" + _p):
                _hit[_p] += 1
        if _b[1] and os.path.exists(_b[1]):
            _freed += os.path.getsize(_b[1])
_missed = [p for p, n in _hit.items() if n == 0]
if len(_missed) == len(_QT_DROP):
    raise SystemExit(
        "Qt trim matched NOTHING - the PySide6 bundle layout has changed and "
        "this filter is now dead. Fix _QT_DROP in tsl_daq.spec rather than "
        "shipping 17 MB of QML nobody calls.")
print("Qt trim: dropped %d binaries, %.1f MB"
      % (len(a.binaries) - len(_kept), _freed / 1048576.0))
for _p in _missed:
    print("Qt trim: WARNING - no match for %s (Qt may have retired it; "
          "check it is really gone before trusting this)" % _p)
a.binaries = _kept

pyz = PYZ(a.pure, a.zipped_data, cipher=block_cipher)

exe = EXE(
    pyz, a.scripts, [],
    exclude_binaries=True,
    name="tsl_daq",
    debug=False,
    strip=False,
    upx=False,
    console=False,          # no console window; diagnostics go to the status bar
)
coll = COLLECT(
    exe, a.binaries, a.datas,
    strip=False, upx=False, name="tsl_daq",
)
