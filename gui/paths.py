# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Where the app's data lives. ONE directory, beside the code.

Tracks, map tiles, reference laps and sample logs all sit under this directory,
and both reads and writes go there. There is deliberately no per-user copy of
anything.

WHY NOT %LOCALAPPDATA%. The earlier version searched a per-user directory first
and fell back to what shipped with the app, with writes always going to the
per-user side. That is the conventional layout and it was wrong for this
project, for one concrete reason: a per-user file SHADOWS the shipped one, so
the moment anything was saved, every reader switched to a copy the user could
not see and had not meant to make authoritative. It happened - a corrected
Chuckwalla start/finish line went to %LOCALAPPDATA%, and from then on every tab
and the .TRK exporter quietly read that instead of gui/tracks/chuckwalla.json,
reporting a bearing nobody could find the source of.

These files are not caches and not preferences. A track definition is a
hand-corrected description of a venue; a reference lap is a session's work. They
are project data: they want to be beside the code, diffable and committable, in
one place that is also the place they are read from.

For a packaged install whose program directory is read-only, set TSL_DAQ_DATA to
a writable directory - explicit, visible, and the user's choice, rather than
somewhere under AppData that nothing in the UI ever mentions.
"""

import os
import sys

APP_NAME = "tsl_daq"


def is_frozen():
    return getattr(sys, "frozen", False)


def bundle_dir():
    """Resources shipped with the app."""
    if is_frozen():
        # onefile extracts to _MEIPASS; onedir keeps them beside the exe
        return getattr(sys, "_MEIPASS", os.path.dirname(sys.executable))
    return os.path.dirname(os.path.abspath(__file__))


def data_dir():
    """The single root for everything read and written.

    TSL_DAQ_DATA overrides it, which is how a read-only install gets a writable
    home and how a test gets an isolated one. Nothing here ever reaches for
    %LOCALAPPDATA%.
    """
    override = os.environ.get("TSL_DAQ_DATA")
    return override if override else bundle_dir()


def read_roots(sub):
    """Directories to search for a resource.

    A list of one. It stays a list because callers iterate it, and because an
    override plus the bundle is the one case where two roots are legitimate:
    with TSL_DAQ_DATA set, a writable override is searched first and whatever
    shipped with the app is still readable behind it.
    """
    roots = [os.path.join(data_dir(), sub)]
    bundled = os.path.join(bundle_dir(), sub)
    if bundled not in roots:
        roots.append(bundled)
    return roots


def find(sub, name):
    """Full path of an existing resource, or None."""
    for root in read_roots(sub):
        p = os.path.join(root, name)
        if os.path.exists(p):
            return p
    return None


def list_names(sub, suffix=""):
    """Every resource name across the roots, the writable one taking priority."""
    seen = {}
    for root in reversed(read_roots(sub)):     # bundled first, override wins
        if not os.path.isdir(root):
            continue
        for f in os.listdir(root):
            if f.endswith(suffix):
                seen[f] = os.path.join(root, f)
    return seen


def write_dir(sub):
    """Writable directory for `sub`, created on demand.

    The same directory reads come from, so nothing can be written to a place it
    will not be found - or be found in a place nobody expects.
    """
    d = os.path.join(data_dir(), sub)
    os.makedirs(d, exist_ok=True)
    return d


# master_dir() existed for the brief period when authored data and caches went
# to different places. They do not any more, so it is write_dir() - kept as a
# name because calling it says "this is authored data, not a cache", which is
# worth saying at the call site.
master_dir = write_dir
