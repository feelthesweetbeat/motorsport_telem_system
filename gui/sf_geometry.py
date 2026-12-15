# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Start/finish line geometry, shared by the .TRK exporter and the editor.

This is what is left of gen_track_tables.py. That script generated
track_maps.h - the firmware's compiled-in centreline tables - and those are
gone: a venue now lives in exactly one place, /TRACKS/<name>.TRK on the car's
SD card, written either by gui/export_trk.py or by the Track Editor's upload.

The compiled tables were deleted because a second copy of a venue's geometry
is a second answer to "where is 400 m into the lap". Measured on the card the
day they went: the testbed line in the firmware's table sat 107.5 m and
92.7 degrees from the one in TESTBED.TRK, and BIGWILCW.TRK was 123 m from its
own json master. Nothing errors when those disagree. The lap simply gets timed
from somewhere else than the GUI is drawing.

What the car still needs centrelines FOR, measured on
TLM001_testbed_round2 over five laps: integrating ground speed makes a lap
come out 8.2 m (1.23%) longer or shorter depending on the line driven, so the
SAME distance value lands 1.07 m apart between laps (p95 3.52 m). Projecting
onto a centreline lands 0.52 m apart (p95 1.44 m). Since a predictive delta is
"at 400 m you had taken 49.7 s", that positional disagreement is spurious
delta - 0.12 s median and 0.40 s p95 at testbed speeds, which is the sort of
number a driver is chasing.
"""

import math

import numpy as np


def metres_per_degree(lat_deg):
    """The same expansion lineGeometry() and ll_to_enu() use."""
    phi = np.radians(lat_deg)
    return (111132.92 - 559.82 * np.cos(2 * phi) + 1.175 * np.cos(4 * phi),
            111412.84 * np.cos(phi) - 93.5 * np.cos(3 * phi))


def sf_tangent(trk, reverse, half_m=15.0):
    """Compass bearing of travel across the start/finish line.

    A bearing SAVED IN THE TRACK FILE wins, because that one was measured - the
    Track Editor's "Seed line from log" takes a circular mean over every pass in
    a real log. The centreline tangent below is only the fallback for a venue
    nobody has measured yet, and it can be tens of degrees off what cars
    actually drive (24.7 at the testbed, where the line sits mid-corner).
    """
    sf = getattr(trk, "start_finish", None)
    if sf:
        h = float(sf["heading_deg"])
        return (h + 180.0) % 360.0 if reverse else h % 360.0
    return _sf_tangent_from_map(trk, reverse, half_m)


def _sf_tangent_from_map(trk, reverse, half_m=15.0):
    """The centreline's own tangent at s = 0, for a venue with nothing saved.

    CENTRED on s = 0 rather than stepping forward from it. A forward difference
    reads the outgoing tangent for the forward centreline and the incoming one
    for the reversed copy, and where the line sits on a curve those differ - 10
    degrees at Chuckwalla. Centred, the two come out exactly 180 apart, which is
    the property a venue's two files have to satisfy between them.

    This is a cross-check on a hand-typed heading, not a replacement for it:
    the centreline is OSM-derived and its tangent at the line can be tens of
    degrees off what cars actually drive (24.7 at the testbed, where the line
    sits mid-corner). It is reliable to well within the 90 degrees that matter,
    and 90 degrees is where the crossing test inverts and no lap is ever
    detected.
    """
    n = len(trk.x)
    k = max(1, int(round(half_m / trk.spacing)))
    a, b = (-k) % n, k % n
    brg = math.degrees(math.atan2(trk.x[b] - trk.x[a], trk.y[b] - trk.y[a]))
    if reverse:
        brg += 180.0
    return brg % 360.0
