# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Write a venue's own file for the car's SD card: gui/tracks/*.json -> *.TRK

    python gui/export_trk.py                     # every track, to gui/tracks/sd
    python gui/export_trk.py laguna_seca_ccw     # just one
    python gui/export_trk.py --to E:/            # straight onto the card
    python gui/export_trk.py --check             # read them back and compare

WHY THE CAR READS THESE INSTEAD OF CARRYING THEM.

A centreline is the expensive part of a venue: Buttonwillow's 4719 points are
19 kB as int16 decimetres and 38 kB as float metres. Compiled in, the four
venues added for this season would be 126 kB of flash, and every one of them
would need a REFLASH to correct its start/finish line - which is the one value
in the lap engine that fails silently when it is wrong, and the one Chuckwalla
shipped 97 degrees out through four sessions and 34 real crossings.

So each venue is one file on the card. The card holds a season; SRAM holds
exactly one, read when the car turns out to be at that venue - which is in the
paddock on the first fix, standing still. There is no compiled table for the two
venues the car is tested against, as the thing that still works with no card.

WHAT GOES IN THE FILE, AND WHAT DOES NOT.

Everything about the venue: the centreline, the start/finish line, the sector
boundaries, the lap length, the projection search window. Nothing about the
session - a reference lap is not a property of a venue and stays in its .REF file.

Sectors in particular MOVE here. They used to reach the car only inside
BEST.DAT, which held one reference lap for the whole car, so the boundaries in
it belonged to whichever venue was driven last.

Points are int16 DECIMETRES east/north of the venue's own origin: 4 bytes a
point against 8, which is what makes the longest venue fit. The 0.1 m step is
well under the +-0.5 m nearest-vertex quantisation the projection already
carries at 1 m spacing. +-3276.7 m from the origin is the hard limit and this
checks it - a street circuit longer than about 13 km across would need a
different unit, and would be told so rather than wrapping silently.
"""

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import laptiming as lt                                       # noqa: E402
import paths                                                 # noqa: E402
from sf_geometry import sf_tangent                           # noqa: E402

# The firmware's CTRK_MAX_POINTS. A venue over this is rejected here, where the
# message can say what to do about it, rather than at boot on the car.
MAX_POINTS = 5200
# int16 decimetres.
LIMIT_DM = 32767
# The default output directory, INSIDE the project. Not a per-user directory:
# see paths.py - a copy of a track somewhere the user cannot see is how a
# corrected Chuckwalla line went missing once already.
DEFAULT_OUT = "sd"

DIR_SUFFIX = ("CCW", "CW", "REV")


def _round_half_up(v):
    """C's lroundf(): ties go away from zero, not to even."""
    return (np.sign(v) * np.floor(np.abs(v) + 0.5)).astype(np.int16)


def crc16(data):
    """CRC-16/CCITT-FALSE, the same one the firmware computes over its arrays."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 \
                else (crc << 1) & 0xFFFF
    return crc


def short_name(name, taken):
    """An 8.3 file name. The SD library reports nothing else.

    Readable in a directory listing on purpose - "BW13CW.TRK" beside
    "LAGSECCW.TRK" is how you check at a glance that the right venues are on
    the card. The budget is split across the name's words, keeping whatever
    direction it ends with, because the direction is the part that distinguishes
    two files for the same circuit.
    """
    tokens = [t for t in name.upper().replace("-", "_").split("_") if t]
    suffix = ""
    if tokens and tokens[-1].rstrip("0123456789") == "" :
        pass                                   # a bare number is not a suffix
    if tokens:
        last = tokens[-1]
        stem = last.lstrip("0123456789")
        if stem in DIR_SUFFIX:
            suffix = last
            tokens = tokens[:-1]
    budget = max(1, 8 - len(suffix))
    if not tokens:
        base = "VENUE"[:budget]
    else:
        # Proportional, at least two characters a word, longest words first so
        # the remainder lands where it reads best.
        share = [max(2, budget // len(tokens))] * len(tokens)
        while sum(share) > budget:
            share[share.index(max(share))] -= 1
        for i in range(len(tokens)):
            if sum(share) < budget:
                share[i] += budget - sum(share)
        base = "".join(t[:k] for t, k in zip(tokens, share))
    stem = (base + suffix)[:8]
    out = stem + ".TRK"
    n = 1
    while out in taken:
        tail = str(n)
        out = (stem[:8 - len(tail)] + tail) + ".TRK"
        n += 1
    return out


def half_window(trk):
    """Half the projection search, in points - the firmware's own derivation.

    The window has to stay comfortably inside half the track's closest
    self-approach, or a noisy fix snaps onto the wrong leg where the circuit
    doubles back and s jumps by hundreds of metres.
    """
    approach = trk.min_self_approach()
    window_m = max(8.0, min(40.0, 0.4 * approach))
    return max(4, int(window_m / trk.spacing)), approach


def venue_line(trk):
    """lat, lon, direction of travel, half width - what the car crosses.

    A line SAVED IN THE TRACK FILE wins; it was measured. With none, the
    centreline's own point 0 and its tangent there are the fallback, which is
    reliable to well within the 90 degrees at which the crossing test inverts
    but can be tens of degrees off what cars drive. Those venues say so.
    """
    sf = trk.start_finish
    if sf:
        return (sf["lat"], sf["lon"], sf["heading_deg"],
                sf["half_width_m"], True)
    return (float(trk.lat[0]), float(trk.lon[0]),
            sf_tangent(trk, False), 25.0, False)


def export(trk, out_dir, taken):
    n = len(trk.x)
    if n > MAX_POINTS:
        raise ValueError(
            "%s has %d points; the car holds %d. Re-fetch it at a wider "
            "spacing (--spacing 1.5 gives %d) - the projection refines along "
            "the segment between points, so the cost is the chord sagitta, "
            "about %.2f m in a 20 m hairpin."
            % (trk.name, n, MAX_POINTS, int(trk.length / 1.5),
               1.5 ** 2 / (8 * 20)))

    reach = float(max(np.abs(trk.x).max(), np.abs(trk.y).max()))
    if round(reach * 10.0) > LIMIT_DM:
        raise ValueError(
            "%s reaches %.0f m from its origin and int16 decimetres stop at "
            "%.1f m. This venue needs a different unit in the file format, "
            "not a different export." % (trk.name, reach, LIMIT_DM / 10.0))

    # HALF AWAY FROM ZERO, not numpy's half-to-even, because that is what C's
    # lroundf() does and the car writes these files too (a radio upload). With
    # np.rint the two writers disagreed on 60 of 1350 testbed coordinates by
    # one decimetre - harmless in itself, and it meant the same venue written
    # from the two sides could not be diffed or checked against one CRC.
    xi = _round_half_up(np.asarray(trk.x) * 10.0)
    yi = _round_half_up(np.asarray(trk.y) * 10.0)
    crc = crc16(xi.astype("<i2").tobytes() + yi.astype("<i2").tobytes())

    lat, lon, hdg, half, measured = venue_line(trk)
    win, approach = half_window(trk)
    # length / n, NOT the nominal spacing the track file declares: the
    # resampler lands points 0.99-1.01 m apart, so index * 1.0 drifts against
    # the real cumulative arc length by up to 0.40 m over a lap - the same size
    # as the error projecting onto a centreline exists to remove.
    spacing = trk.length / n
    bounds = [v for v in trk.sectors if v > 0.0]

    fname = short_name(trk.name, taken)
    taken.add(fname)
    out = [
        "# %s - one venue for the car's SD card, written by "
        "gui/export_trk.py" % trk.name,
        # The TRACK's own dates, not the clock. Two exports of an unchanged
        # venue then produce identical bytes, so comparing a card against
        # gui/tracks/sd says whether the card is current - which is the only
        # check there is, now that the card is the only place a venue lives.
        #
        # A venue uploaded over the radio is byte-identical to this except
        # for these two comment lines, which the car cannot know: it writes
        # the same points, the same header fields and the same CRC. That
        # holds because the wire carries the decimetre integers computed
        # here, so the number is rounded once rather than once on each side -
        # which used to put 51 to 769 points a venue one decimetre apart.
        "# from %s.json, fetched %s%s" % (
            trk.name, trk.data.get("fetched", "(unrecorded)"),
            ", edited " + trk.data["edited"] if trk.data.get("edited") else ""),
        "# Text on purpose: the one time this data was wrong, reading it with",
        "# the card in a laptop was what would have helped most.",
        "#",
        "# LINE is lat lon TRAVELDEG HALFWIDTH, and TRAVELDEG is the direction",
        "# CARS GO ACROSS the line, not the bearing the paint runs along. Those",
        "# differ by 90, and more than 90 degrees of error times no laps at all",
        "# - the crossing test inverts and the venue is never detected.",
        "VENUE %s" % trk.name,
        "ORIGIN %.8f %.8f" % (trk.lat0, trk.lon0),
        "SPACING %.6f" % spacing,
        "LENGTH %.2f" % trk.length,
        "POINTS %d" % n,
        "WINDOW %d" % win,
        "LINE %.7f %.7f %.3f %.1f" % (lat, lon, hdg % 360.0, half),
    ]
    if len(bounds) >= 2:
        out.append("SECTORS %.2f %.2f" % (bounds[0], bounds[1]))
    out.append("CRC %04X" % crc)
    out.append("# %s" % (trk.data.get("source", "") or "no source recorded"))
    if not measured:
        out.append("# LINE IS PROVISIONAL: no start/finish was saved for this")
        out.append("# venue, so the above is the centreline's own tangent at")
        out.append("# point 0. Correct it in the Track Editor and re-export.")
    out.append("# decimetres east/north of ORIGIN, in the direction of travel")
    out.append("XY")
    out.extend("%d %d" % (a, b) for a, b in zip(xi.tolist(), yi.tolist()))

    path = os.path.join(out_dir, fname)
    tmp = path + ".part"
    with open(tmp, "w", newline="\n") as fh:
        fh.write("\n".join(out) + "\n")
    os.replace(tmp, path)

    # Where the line falls along the centreline. Reported, not corrected: the
    # car finds it at run time (trackLineS) and measures lapDist from there, so
    # it need not be at point 0 - but a line hundreds of metres from any point
    # of the centreline means the two do not describe the same venue.
    x, y = trk.enu([lat], [lon])
    off = float(np.hypot(trk.x - x[0], trk.y - y[0]).min())
    return {
        "file": fname, "path": path, "points": n, "length": trk.length,
        "spacing": spacing, "window": win, "approach": approach,
        "crc": crc, "sectors": bounds, "measured": measured,
        "heading": hdg % 360.0, "line_off": off,
        "bytes": os.path.getsize(path), "xi": xi, "yi": yi,
    }


def read_back(path):
    """Parse a .TRK the way the firmware does, and return what it would hold.

    Not a formality. This is the only test of the format that runs on a machine
    with a keyboard: the car's parser is the same rules in C, and if the two
    disagree the disagreement is here, in the file.
    """
    hdr, pts, at_xy = {}, [], False
    with open(path) as fh:
        for raw in fh:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            if not at_xy:
                if line.upper().startswith("XY"):
                    at_xy = True
                    continue
                key, _, rest = line.partition(" ")
                hdr[key.upper()] = rest.strip()
            else:
                a, b = line.split()[:2]
                pts.append((int(a), int(b)))
    xi = np.array([p[0] for p in pts], dtype=np.int16)
    yi = np.array([p[1] for p in pts], dtype=np.int16)
    hdr["_crc"] = crc16(xi.astype("<i2").tobytes() + yi.astype("<i2").tobytes())
    return hdr, xi, yi


def check(res, trk):
    """Read the file back and prove it still describes the venue.

    Three properties, in the order they would bite:
      - the CRC the file declares matches the points it carries, so the car
        will accept it;
      - the decimetre points are the centreline to within the quantisation,
        not something rescaled or transposed;
      - laptiming.project() over the ROUND-TRIPPED centreline still lands every
        fix where it came from, which is the property the whole lap engine
        stands on and the one Sonoma's reversal vertex broke.
    """
    hdr, xi, yi = read_back(res["path"])
    out = []
    ok = True
    want = int(hdr.get("CRC", "0"), 16)
    if want != hdr["_crc"] or want != res["crc"]:
        ok = False
        out.append("CRC MISMATCH: file says %04X, its points give %04X"
                   % (want, hdr["_crc"]))
    if len(xi) != res["points"]:
        ok = False
        out.append("%d points read back, header promises %s"
                   % (len(xi), hdr.get("POINTS")))
    else:
        err = np.hypot(xi / 10.0 - trk.x, yi / 10.0 - trk.y)
        out.append("point error vs the centreline: max %.3f m (quantisation "
                   "ceiling %.3f)" % (err.max(), math.hypot(0.05, 0.05)))
        if err.max() > 0.08:
            ok = False
            out.append("  that is more than decimetre rounding can explain")

        # The same projection the car runs, over the file's own points - and
        # the SAME noisy fixes projected onto the float centreline beside it,
        # so what is reported is the cost of the decimetre step rather than
        # the noise that was injected to exercise it.
        rt = lt.Track({
            "name": trk.name + "_roundtrip",
            "origin": {"lat": float(hdr["ORIGIN"].split()[0]),
                       "lon": float(hdr["ORIGIN"].split()[1])},
            "x": (xi / 10.0).tolist(), "y": (yi / 10.0).tolist(),
            "s": (np.arange(len(xi)) * float(hdr["SPACING"])).tolist(),
            "length_m": float(hdr["LENGTH"]),
            "lat": trk.lat.tolist(), "lon": trk.lon.tolist(),
            "spacing_m": float(hdr["SPACING"]),
        })
        rng = np.random.default_rng(abs(hash(trk.name)) % (2 ** 32))
        jit = rng.normal(0.0, 1.0, size=(2, len(xi)))
        px, py = rt.x + jit[0], rt.y + jit[1]
        s_dm, _lo, acc = lt.project(rt, px, py)
        s_fl, _lo2, acc2 = lt.project(trk, px, py)
        aim = np.arange(len(xi)) * rt.spacing
        d = np.abs(((s_dm - aim + rt.length / 2) % rt.length) - rt.length / 2)
        jumped = int((d[acc] > 25.0).sum())
        both = acc & acc2
        q = np.abs(((s_dm - s_fl + rt.length / 2) % rt.length)
                   - rt.length / 2)[both]
        out.append("projection over the file's own points: %d/%d accepted, "
                   "%d jumped to another part of the lap" % (acc.sum(),
                                                             len(xi), jumped))
        out.append("decimetres vs float, same fixes: s differs by %.3f m p50, "
                   "%.3f m p95, %.2f m max" % (np.median(q),
                                               np.percentile(q, 95), q.max()))
        if jumped:
            ok = False
        if q.max() > 1.0:
            ok = False
            out.append("  the decimetre step is costing more than it should")
    return ok, out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("tracks", nargs="*",
                    help="venue names; default every track in gui/tracks")
    ap.add_argument("--to", default=None,
                    help="output directory (default gui/tracks/sd)")
    ap.add_argument("--check", action="store_true",
                    help="read each file back and verify it")
    args = ap.parse_args()

    out_dir = args.to or os.path.join(paths.master_dir("tracks"), DEFAULT_OUT)
    os.makedirs(out_dir, exist_ok=True)
    names = args.tracks or lt.Track.available()

    print("writing to %s" % os.path.normpath(out_dir))
    taken = set(f.upper() for f in os.listdir(out_dir) if f.upper().endswith(".TRK"))
    results, bad = [], 0
    for name in names:
        trk = lt.Track.load(name)
        try:
            # A re-export of the same venue replaces its own file rather than
            # landing beside it as a second one.
            taken.discard(short_name(trk.name, set()))
            res = export(trk, out_dir, taken)
        except ValueError as exc:
            print("  %-18s SKIPPED: %s" % (name, exc))
            bad += 1
            continue
        results.append((trk, res))
        print("  %-18s %-12s %4d points  %7.1f m  window %2d pts "
              "(self-approach %4.1f m)  %5.1f kB"
              % (name, res["file"], res["points"], res["length"],
                 res["window"], res["approach"], res["bytes"] / 1024.0))
        print("  %-18s line %s%7.2f deg, %.1f m from the nearest centreline "
              "point%s"
              % ("", "" if res["measured"] else "(provisional) ",
                 res["heading"], res["line_off"],
                 "" if res["sectors"] else ", NO SECTORS"))

    if args.check:
        print("\nreading them back:")
        for trk, res in results:
            ok, lines = check(res, trk)
            print("  %-18s %s" % (trk.name, "OK" if ok else "*** FAILED ***"))
            for line in lines:
                print("    %s" % line)
            if not ok:
                bad += 1

    total = sum(r["bytes"] for _t, r in results)
    print("\n%d venue file(s), %.1f kB on the card; the car holds one at a "
          "time, %.1f kB of SRAM for the longest here."
          % (len(results), total / 1024.0,
             max([r["points"] for _t, r in results] or [0]) * 4 / 1024.0))
    print("Copy them into /TRACKS on the card - the car makes that folder "
          "itself at boot, and still reads the root as a fallback. It reads "
          "every *.TRK header at boot and the points when it arrives.")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
