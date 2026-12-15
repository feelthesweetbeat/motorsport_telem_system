# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Build a track centreline from OpenStreetMap, for arc-length lap timing.

Produces a resampled, smoothed, arc-length-indexed closed curve and caches it to
tracks/<name>.json so the timing code never needs the network. Run this at home
with internet, once per venue.

  # a real circuit: OSM tags it highway=raceway
  python fetch_track.py --raceway --name chuckwalla --lat 33.75360 --lon -115.31860

  # a made-up circuit around public roads, for bench testing
  python fetch_track.py --roads --name testbed --lat 36.58630 --lon -121.75678 --target-km 1.6

Why a reference curve rather than measured truth: lap deltas compare
time-at-distance between two laps projected onto the SAME curve, so any error in
the curve affects both identically and cancels. The curve has to be stable and
smooth, not geodetically correct. OSM is comfortably good enough - its Chuckwalla
ring measures 4316 m against an official 4313 m.

Data (c) OpenStreetMap contributors, ODbL.
"""

import argparse
import datetime
import heapq
import json
import math
import os
import re
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

import numpy as np

import paths

# Downloads always land in the user data directory; the bundled
# set that ships with the app is read-only.
# Beside the source, not per-user: a fetched centreline is master data in the
# same way an edited one is, and the .TRK exporter has to be able to find it.
TRACK_DIR = paths.master_dir("tracks")
USER_AGENT = "tsl_daq/1.0 (offline race track centreline builder)"
MIRRORS = [
    "https://overpass-api.de/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://overpass.osm.ch/api/interpreter",
]
ROAD_TYPES = "residential|tertiary|secondary|unclassified|living_street|service"
# Ways at a circuit that are NOT the circuit. Dropped before routing, so a lap
# can never be assembled through the pit lane or across the drag strip. Matched
# against the way's name only - unnamed ways are kept, because at Sonoma and
# Buttonwillow most of the real track segments are unnamed.
RACEWAY_DROP = re.compile(
    r"pit|paddock|drag|kart|skid|fire|runoff|access|autocross|"
    r"streets of|speedway|oval|infield|balcony|school", re.I)
# The fallback, used only when the strict filter above leaves no lap near the
# published distance. A name is a guess about a venue and at Buttonwillow the
# guess is wrong: its front straight is mapped as "Drag Strip", and dropping it
# takes the best lap from 4822 m (0.1% off config 13 CW) to 2840 m. The pit
# lane is the one thing that must never be routed through, so it stays.
RACEWAY_DROP_MIN = re.compile(r"\bpit\b|pit lane|pit road|paddock|kart", re.I)
# How far off the target a lap may be before the strict filter is suspected of
# having removed part of the circuit. Laguna Seca and Sonoma both land inside
# 0.5% of their published distance; Buttonwillow strict is 41% out.
RACEWAY_TOL = 0.02


# ---------------------------------------------------------------- geodesy ---
def metres_per_degree(lat_deg):
    """Local metres per degree of latitude and longitude (WGS84 series).

    Good to well under a metre over a few km, which is all a track spans. Used
    instead of Web Mercator because Mercator's scale is off by 1/cos(lat) - 20%
    at Chuckwalla - which would corrupt every distance we compute.
    """
    phi = math.radians(lat_deg)
    m_lat = 111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi)
    m_lon = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi)
    return m_lat, m_lon


def to_enu(lats, lons, lat0, lon0):
    """Geodetic -> local east/north metres about (lat0, lon0)."""
    m_lat, m_lon = metres_per_degree(lat0)
    x = (np.asarray(lons, float) - lon0) * m_lon
    y = (np.asarray(lats, float) - lat0) * m_lat
    return x, y


def to_geodetic(x, y, lat0, lon0):
    m_lat, m_lon = metres_per_degree(lat0)
    return lat0 + np.asarray(y, float) / m_lat, lon0 + np.asarray(x, float) / m_lon


# --------------------------------------------------------------- overpass ---
def overpass(query, retries=3):
    """POST an Overpass QL query, trying mirrors. Returns parsed JSON."""
    last = None
    for attempt in range(retries):
        for mirror in MIRRORS:
            try:
                req = urllib.request.Request(
                    mirror,
                    data=urllib.parse.urlencode({"data": query}).encode(),
                    headers={"User-Agent": USER_AGENT})
                with urllib.request.urlopen(req, timeout=120) as fh:
                    return json.load(fh)
            except urllib.error.HTTPError as exc:
                # 429/504 are Overpass saying "busy" - a different mirror or a
                # short wait usually fixes it.
                last = f"HTTP {exc.code} from {mirror}"
            except Exception as exc:
                last = f"{type(exc).__name__} from {mirror}"
        if attempt < retries - 1:
            time.sleep(3 * (attempt + 1))
    raise RuntimeError(f"Overpass unavailable ({last})")


def fetch_raceway(lat, lon, radius):
    """Longest closed highway=raceway ring near a point."""
    q = (f'[out:json][timeout:90];'
         f'way(around:{radius},{lat},{lon})["highway"="raceway"];'
         f'out geom tags;')
    els = overpass(q).get("elements", [])
    rings = []
    for e in els:
        g = e.get("geometry") or []
        if len(g) < 20:
            continue
        closed = (abs(g[0]["lat"] - g[-1]["lat"]) < 1e-9 and
                  abs(g[0]["lon"] - g[-1]["lon"]) < 1e-9)
        if not closed:
            continue
        lats = [p["lat"] for p in g]
        lons = [p["lon"] for p in g]
        rings.append((ring_length(lats, lons), e, lats, lons))
    if not rings:
        raise RuntimeError("no closed highway=raceway way found near that point; "
                           "try a bigger --radius, or use --roads")
    rings.sort(key=lambda r: -r[0])
    length, e, lats, lons = rings[0]
    name = (e.get("tags", {}).get("name") or "").strip()
    src = f"OSM way {e['id']}" + (f" ({name})" if name else "")
    print(f"  raceway: {src}, {len(lats)} nodes, {length:.0f} m")
    return lats, lons, src


def ring_length(lats, lons):
    x, y = to_enu(lats, lons, lats[0], lons[0])
    return float(np.hypot(np.diff(x), np.diff(y)).sum())


# --------------------------------------------- building a loop from roads ---
def fetch_road_loop(lat, lon, radius, target_m):
    """Find a closed circuit in the road network, nearest in length to target.

    OSM does not mark "a lap around these blocks", so we build one: contract the
    road graph to its junctions, then for every junction-to-junction edge find
    the shortest cycle through it (remove the edge, shortest path between its
    ends). That enumerates the small faces of the network - city blocks - and we
    take whichever comes closest to the requested length.
    """
    q = (f'[out:json][timeout:90];'
         f'way(around:{radius},{lat},{lon})["highway"~"{ROAD_TYPES}"];'
         f'(._;>;);out body;')
    data = overpass(q)

    nodes, ways = {}, []
    for e in data.get("elements", []):
        if e["type"] == "node":
            nodes[e["id"]] = (e["lat"], e["lon"])
        elif e["type"] == "way" and e.get("nodes"):
            ways.append(e)
    print(f"  road network: {len(ways)} ways, {len(nodes)} nodes")

    # Adjacency over raw OSM nodes
    adj = {}
    use_count = {}
    for w in ways:
        nd = [n for n in w["nodes"] if n in nodes]
        for a, b in zip(nd, nd[1:]):
            if a == b:
                continue
            adj.setdefault(a, set()).add(b)
            adj.setdefault(b, set()).add(a)
            use_count[a] = use_count.get(a, 0) + 1
            use_count[b] = use_count.get(b, 0) + 1

    def seg_len(a, b):
        (la, lo), (lb, lob) = nodes[a], nodes[b]
        x, y = to_enu([la, lb], [lo, lob], la, lo)
        return float(math.hypot(x[1] - x[0], y[1] - y[0]))

    junctions = {n for n, nb in adj.items() if len(nb) != 2}
    if not junctions:
        raise RuntimeError("road network has no junctions in that radius")

    # Contract chains of degree-2 nodes into single edges, keeping geometry
    cedges = []          # (u, v, length, [node ids along the chain])
    seen = set()
    for j in junctions:
        for nb in adj[j]:
            if (j, nb) in seen:
                continue
            chain = [j, nb]
            seen.add((j, nb))
            prev, cur = j, nb
            while cur not in junctions:
                nxt = [n for n in adj[cur] if n != prev]
                if not nxt:
                    break
                prev, cur = cur, nxt[0]
                chain.append(cur)
            seen.add((chain[-1], chain[-2]))
            length = sum(seg_len(a, b) for a, b in zip(chain, chain[1:]))
            if chain[0] != chain[-1] and length > 1.0:
                cedges.append((chain[0], chain[-1], length, chain))
    print(f"  contracted to {len(cedges)} junction-to-junction edges")

    cadj = {}
    for i, (u, v, L, _ch) in enumerate(cedges):
        cadj.setdefault(u, []).append((v, L, i))
        cadj.setdefault(v, []).append((u, L, i))

    def dijkstra(src, dst, banned):
        dist = {src: 0.0}
        prev = {}
        pq = [(0.0, src)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == dst:
                break
            if d > dist.get(u, float("inf")):
                continue
            for v, L, idx in cadj.get(u, []):
                if idx == banned:
                    continue
                nd = d + L
                if nd < dist.get(v, float("inf")):
                    dist[v] = nd
                    prev[v] = (u, idx)
                    heapq.heappush(pq, (nd, v))
        if dst not in dist:
            return None, None
        path, cur = [], dst
        while cur != src:
            u, idx = prev[cur]
            path.append(idx)
            cur = u
        return dist[dst], path[::-1]

    # Shortest cycle through each edge
    best = None
    cycles = {}
    for i, (u, v, L, _ch) in enumerate(cedges):
        d, path = dijkstra(u, v, banned=i)
        if d is None:
            continue
        total = d + L
        key = frozenset(path + [i])
        if key in cycles:
            continue
        cycles[key] = True
        score = abs(total - target_m)
        if best is None or score < best[0]:
            best = (score, total, path + [i], u)
    if best is None:
        raise RuntimeError("no closed circuit found; try a larger --radius")

    _score, total, edge_idx, start = best
    print(f"  best circuit: {len(edge_idx)} edges, {total:.0f} m "
          f"(target {target_m:.0f} m), from {len(cycles)} candidates")

    # Walk the cycle in order and concatenate the node chains
    ring = [start]
    remaining = list(edge_idx)
    cur = start
    while remaining:
        for k, idx in enumerate(remaining):
            u, v, _L, chain = cedges[idx]
            if u == cur:
                ring.extend(chain[1:]); cur = v
            elif v == cur:
                ring.extend(chain[::-1][1:]); cur = u
            else:
                continue
            remaining.pop(k)
            break
        else:
            raise RuntimeError("cycle reconstruction failed (disjoint edges)")
    lats = [nodes[n][0] for n in ring]
    lons = [nodes[n][1] for n in ring]
    return lats, lons, f"OSM road circuit, {len(edge_idx)} segments"


# ----------------------------------- a lap assembled from raceway segments ---
def _component_at(nodes, ways, lat, lon):
    """The ways continuous with the point given, and nothing else.

    A radius search can pull in more than one circuit - at Buttonwillow it
    returns the road course AND a separate closed way 1.2 km away, and routing
    across both produced a lap that missed every named corner of the venue.
    The coordinates say which track is meant; this keeps only the component
    they land in.
    """
    adj = {}
    for i, w in enumerate(ways):
        nd = [n for n in w["nodes"] if n in nodes]
        for a, b in zip(nd, nd[1:]):
            adj.setdefault(a, set()).add(b)
            adj.setdefault(b, set()).add(a)
    if not adj:
        return ways, 1
    seed = min(adj, key=lambda n: (nodes[n][0] - lat) ** 2
               + (nodes[n][1] - lon) ** 2)
    seen, stack = {seed}, [seed]
    while stack:
        u = stack.pop()
        for v in adj[u]:
            if v not in seen:
                seen.add(v)
                stack.append(v)
    keep = [w for w in ways
            if any(n in seen for n in w["nodes"] if n in nodes)]
    # How many components were there in total, so the caller can say so.
    rest = set(adj) - seen
    comps = 1
    while rest:
        st = [rest.pop()]
        grp = set(st)
        while st:
            u = st.pop()
            for v in adj[u]:
                if v in rest:
                    rest.discard(v)
                    grp.add(v)
                    st.append(v)
        comps += 1
    return keep, comps


def _contract(nodes, ways):
    """Junction-to-junction edges over an OSM node graph, geometry kept.

    Same contraction fetch_road_loop() does inline. Not shared with it: that
    function is what produced the testbed centreline and there is nothing to
    regression-test a refactor of it against.
    """
    adj = {}
    for w in ways:
        nd = [n for n in w["nodes"] if n in nodes]
        for a, b in zip(nd, nd[1:]):
            if a == b:
                continue
            adj.setdefault(a, set()).add(b)
            adj.setdefault(b, set()).add(a)

    def seg_len(a, b):
        (la, lo), (lb, lob) = nodes[a], nodes[b]
        x, y = to_enu([la, lb], [lo, lob], la, lo)
        return float(math.hypot(x[1] - x[0], y[1] - y[0]))

    junctions = {n for n, nb in adj.items() if len(nb) != 2}
    if not junctions:                       # a single closed ring: cut it once
        junctions = {next(iter(adj))}
    edges, seen = [], set()
    for j in junctions:
        for nb in adj[j]:
            if (j, nb) in seen:
                continue
            chain = [j, nb]
            seen.add((j, nb))
            prev, cur = j, nb
            while cur not in junctions:
                nxt = [n for n in adj[cur] if n != prev]
                if not nxt:
                    break
                prev, cur = cur, nxt[0]
                chain.append(cur)
            seen.add((chain[-1], chain[-2]))
            length = sum(seg_len(a, b) for a, b in zip(chain, chain[1:]))
            if length > 1.0:
                edges.append((chain[0], chain[-1], length, chain))
    return edges


def _cycles_near(edges, target_m, cap=400000):
    """Simple cycles within a length bound, best |length - target| first.

    Depth-first over the contracted graph, pruned at 1.6x the target - which is
    what makes this tractable on Buttonwillow's 11.6 km of segments. `cap`
    bounds the search so a badly mapped venue cannot hang the fetch; it is
    reported if hit, rather than silently truncating the answer.
    """
    adj = {}
    for i, (u, v, L, _c) in enumerate(edges):
        adj.setdefault(u, []).append((v, L, i))
        adj.setdefault(v, []).append((u, L, i))

    lo, hi = 0.35 * target_m, 1.6 * target_m
    found = {}
    steps = [0]
    truncated = [False]

    def walk(start, cur, length, used, path):
        if steps[0] > cap:
            truncated[0] = True
            return
        steps[0] += 1
        for v, L, idx in adj.get(cur, []):
            if idx in used:
                continue
            nl = length + L
            if nl > hi:
                continue
            if v == start:
                if nl >= lo:
                    key = frozenset(used | {idx})
                    if key not in found or nl < found[key][0]:
                        found[key] = (nl, list(path) + [idx], start)
                continue
            if v in path_nodes:
                continue                    # simple cycles only
            path_nodes.add(v)
            walk(start, v, nl, used | {idx}, path + [idx])
            path_nodes.discard(v)

    for start in sorted(adj):
        path_nodes = {start}
        walk(start, start, 0.0, frozenset(), [])
        if steps[0] > cap:
            break
    out = sorted(found.values(), key=lambda c: abs(c[0] - target_m))
    return out, truncated[0]


def _despike(lats, lons, max_turn_deg=150.0, max_pass=8):
    """Delete vertices where the ring reverses on itself. See the module docs.

    A turn that sharp is not a corner - the tightest hairpin at these venues
    turns about 7 degrees per metre - it is the lap entering and leaving a
    junction along two pieces of tarmac that lie almost on top of each other.
    """
    lats = list(lats)
    lons = list(lons)
    removed = 0
    for _ in range(max_pass):
        n = len(lats)
        if n < 8:
            break
        m_lat, m_lon = metres_per_degree(lats[0])
        drop = set()
        for i in range(n):
            a, b, c = (i - 1) % n, i, (i + 1) % n
            if a in drop or c in drop:
                continue
            ax = (lons[b] - lons[a]) * m_lon
            ay = (lats[b] - lats[a]) * m_lat
            bx = (lons[c] - lons[b]) * m_lon
            by = (lats[c] - lats[b]) * m_lat
            if math.hypot(ax, ay) < 1e-6 or math.hypot(bx, by) < 1e-6:
                drop.add(b)
                continue
            turn = abs(math.degrees(math.atan2(by, bx) - math.atan2(ay, ax)))
            if turn > 180.0:
                turn = 360.0 - turn
            if turn > max_turn_deg:
                drop.add(b)
        if not drop:
            break
        removed += len(drop)
        lats = [v for i, v in enumerate(lats) if i not in drop]
        lons = [v for i, v in enumerate(lons) if i not in drop]
    return lats, lons, removed


def _walk_cycle(edges, edge_idx, start):
    ring = [start]
    remaining = list(edge_idx)
    cur = start
    while remaining:
        for k, idx in enumerate(remaining):
            u, v, _L, chain = edges[idx]
            if u == cur:
                ring.extend(chain[1:]); cur = v
            elif v == cur:
                ring.extend(chain[::-1][1:]); cur = u
            else:
                continue
            remaining.pop(k)
            break
        else:
            raise RuntimeError("cycle reconstruction failed (disjoint edges)")
    return ring


def fetch_raceway_loop(lat, lon, radius, target_m):
    """Try the strict name filter, then a minimal one if that found no lap.

    See RACEWAY_DROP_MIN: dropping ways by name is a guess, and the published
    lap distance is the measurement that says whether the guess was right.
    """
    try:
        out = _raceway_loop(lat, lon, radius, target_m, RACEWAY_DROP)
        if abs(out[3] - target_m) <= RACEWAY_TOL * target_m:
            return out[:3]
        print(f"  best lap under the strict name filter is {out[3]:.0f} m, "
              f"{100.0 * (out[3] - target_m) / target_m:+.1f}% off the target - "
              f"retrying with only the pit lane excluded")
    except RuntimeError as exc:
        print(f"  strict name filter found no lap ({exc}) - retrying with only "
              f"the pit lane excluded")
        out = None
    relaxed = _raceway_loop(lat, lon, radius, target_m, RACEWAY_DROP_MIN)
    if out is not None and abs(out[3] - target_m) <= abs(relaxed[3] - target_m):
        print("  the strict filter was still the better match; keeping it")
        return out[:3]
    print("  NOTE: this lap uses tarmac the strict filter would have dropped - "
          "check the assembled length against the venue's own map")
    return relaxed[:3]


def _raceway_loop(lat, lon, radius, target_m, drop_re):
    """A lap assembled from highway=raceway segments, nearest to target_m.

    Most circuits are mapped as open segments rather than one closed way, and
    where a venue has configuration bypasses (Sonoma's Chute, Buttonwillow's
    numbered routes) the segments describe SEVERAL laps at once. The published
    lap distance is what picks one.
    """
    q = (f'[out:json][timeout:120];'
         f'way(around:{radius},{lat},{lon})["highway"="raceway"];'
         f'(._;>;);out body;')
    data = overpass(q)
    nodes, ways, dropped = {}, [], []
    for e in data.get("elements", []):
        if e["type"] == "node":
            nodes[e["id"]] = (e["lat"], e["lon"])
        elif e["type"] == "way" and e.get("nodes"):
            name = (e.get("tags", {}) or {}).get("name", "")
            if drop_re.search(name) or \
                    (e.get("tags", {}) or {}).get("raceway") == "pitlane":
                dropped.append(name or e["id"])
                continue
            ways.append(e)
    if not ways:
        raise RuntimeError("no highway=raceway ways near that point")
    print(f"  raceway: {len(ways)} segment(s) kept, {len(nodes)} nodes"
          + (f", dropped {len(dropped)} ({', '.join(str(d) for d in dropped[:6])})"
             if dropped else ""))

    ways, comps = _component_at(nodes, ways, lat, lon)
    if comps > 1:
        print(f"  {comps} disconnected raceway networks here; keeping the "
              f"{len(ways)} segment(s) continuous with the coordinates given")

    edges = _contract(nodes, ways)
    print(f"  contracted to {len(edges)} junction-to-junction edges")
    cycles, truncated = _cycles_near(edges, target_m)
    if not cycles:
        raise RuntimeError("no closed lap found in the raceway segments; "
                           "try a bigger --radius or a different --target-km")
    if truncated:
        print("  WARNING: cycle search hit its step cap - the best lap found "
              "may not be the closest to the target")
    length, edge_idx, start = cycles[0]
    print(f"  best lap: {len(edge_idx)} segments, {length:.0f} m "
          f"(target {target_m:.0f} m, {length - target_m:+.0f} m) "
          f"from {len(cycles)} candidate lap(s)")
    for alt in cycles[1:4]:
        print(f"    next candidate: {alt[0]:.0f} m ({alt[0] - target_m:+.0f} m)")
    ring = _walk_cycle(edges, edge_idx, start)
    lats = [nodes[n][0] for n in ring]
    lons = [nodes[n][1] for n in ring]
    before = ring_length(lats + lats[:1], lons + lons[:1])
    lats, lons, nspike = _despike(lats, lons)
    if nspike:
        after = ring_length(lats + lats[:1], lons + lons[:1])
        print(f"  de-spiked {nspike} vertex/vertices where the lap reversed on "
              f"itself at a junction: {before:.0f} -> {after:.0f} m")
        length = after
    return lats, lons, (f"OSM raceway lap, {len(edge_idx)} segments, "
                        f"{length:.0f} m assembled"), length


def signed_area(lats, lons):
    """>0 for a counter-clockwise ring on the ground."""
    x, y = to_enu(lats, lons, lats[0], lons[0])
    return float(0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def set_direction(lats, lons, want):
    """Order the ring so it runs the way the cars do.

    The point order IS the direction of travel: lapDist increases along it,
    the firmware's start/finish bearing comes from its tangent, and the
    reversed copy of a venue is just this list backwards. OSM node order says
    nothing about which way a circuit is raced, so it has to be set here.
    """
    a = signed_area(lats, lons)
    is_ccw = a > 0
    if (want == "ccw") == is_ccw:
        return lats, lons, False
    return list(reversed(lats)), list(reversed(lons)), True


# ------------------------------------- a loop along named streets, in order ---
def fetch_street_loop(lat, lon, radius, names):
    """Build a circuit by following named streets in the given order.

    Each street is routed between the junction with the previous street and the
    junction with the next one, wrapping around, so the result starts and ends at
    the first junction. Unlike --roads this is fully determined by the caller -
    use it when you know the route you want to drive.

    Routing is restricted to each street's OWN ways, so a route cannot leak onto
    a cross street that happens to be a shorter path.
    """
    clause = "".join(
        f'way(around:{radius},{lat},{lon})["highway"]["name"="{n}"];' for n in names)
    data = overpass(f'[out:json][timeout:90];({clause});(._;>;);out body;')

    nodes, byname = {}, {n: [] for n in names}
    for e in data.get("elements", []):
        if e["type"] == "node":
            nodes[e["id"]] = (e["lat"], e["lon"])
        elif e["type"] == "way":
            nm = e.get("tags", {}).get("name")
            if nm in byname and e.get("nodes"):
                byname[nm].append(e["nodes"])
    for n in names:
        if not byname[n]:
            raise RuntimeError(f'no OSM ways named "{n}" within {radius} m')

    def seg_len(a, b):
        (la, lo), (lb, lob) = nodes[a], nodes[b]
        x, y = to_enu([la, lb], [lo, lob], la, lo)
        return float(math.hypot(x[1] - x[0], y[1] - y[0]))

    # Per-street adjacency and node set
    adj, nodeset = {}, {}
    for n in names:
        a = {}
        for nd in byname[n]:
            nd = [i for i in nd if i in nodes]
            for p, q in zip(nd, nd[1:]):
                a.setdefault(p, set()).add(q)
                a.setdefault(q, set()).add(p)
        adj[n] = a
        nodeset[n] = set(a)
        print(f'  "{n}": {len(byname[n])} ways, {len(a)} nodes')

    def route(street, src, dst):
        """Shortest path along one street only."""
        a = adj[street]
        dist, prev, pq = {src: 0.0}, {}, [(0.0, src)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == dst:
                break
            if d > dist.get(u, float("inf")):
                continue
            for v in a.get(u, ()):
                nd = d + seg_len(u, v)
                if nd < dist.get(v, float("inf")):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        if dst not in dist:
            return None, None
        path, cur = [dst], dst
        while cur != src:
            cur = prev[cur]
            path.append(cur)
        return dist[dst], path[::-1]

    # Junction candidates between consecutive streets (wrapping)
    k = len(names)
    junc = []
    for i in range(k):
        a, b = names[i], names[(i + 1) % k]
        shared = sorted(nodeset[a] & nodeset[b])
        if not shared:
            raise RuntimeError(f'"{a}" and "{b}" do not meet within {radius} m')
        junc.append(shared)
        print(f'  junction {a} x {b}: {len(shared)} candidate node(s)')

    # Usually one candidate each; if a street meets another twice, try the
    # combinations and keep the shortest valid loop.
    combos = 1
    for c in junc:
        combos *= len(c)
    if combos > 256:
        junc = [[c[0]] for c in junc]
        combos = 1

    best = None
    def walk(i, chosen):
        nonlocal best
        if i == k:
            total, ring = 0.0, []
            for j, street in enumerate(names):
                src, dst = chosen[j - 1], chosen[j]
                d, path = route(street, src, dst)
                if d is None:
                    return
                total += d
                ring.extend(path[:-1])        # drop shared endpoint
            if best is None or total < best[0]:
                best = (total, ring, list(chosen))
            return
        for cand in junc[i]:
            walk(i + 1, chosen + [cand])
    walk(0, [])

    if best is None:
        raise RuntimeError("could not route the requested street sequence")
    total, ring, chosen = best
    lats = [nodes[n][0] for n in ring]
    lons = [nodes[n][1] for n in ring]
    start = nodes[chosen[-1]]                 # junction of last street x first
    print(f"  routed {' -> '.join(names)} -> {total:.0f} m, {len(ring)} nodes")
    print(f"  start/finish at {names[-1]} x {names[0]}: "
          f"{start[0]:.6f}, {start[1]:.6f}")
    return lats, lons, "OSM streets: " + " -> ".join(names), start


# ------------------------------------------------------- curve processing ---
def resample_closed(x, y, spacing):
    """Uniformly re-space a closed polyline by arc length."""
    x = np.append(x, x[0])
    y = np.append(y, y[0])
    seg = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = s[-1]
    n = max(8, int(round(total / spacing)))
    si = np.linspace(0.0, total, n, endpoint=False)
    return np.interp(si, s, x), np.interp(si, s, y), total


def smooth_closed(x, y, sigma_m, spacing):
    """Periodic Gaussian smoothing of a closed curve.

    Raw OSM vertices are placed where the mapper clicked, so the polyline has
    kinks that would show up as curvature spikes and make projection jitter.
    Wrap-around convolution keeps the loop closed with no seam at index 0.
    Smoothing does cut corners slightly, which shortens the loop - the caller
    reports the before/after length so the effect is visible.
    """
    if sigma_m <= 0:
        return x, y
    sigma = max(1e-6, sigma_m / spacing)
    half = max(1, int(round(3 * sigma)))
    k = np.exp(-0.5 * (np.arange(-half, half + 1) / sigma) ** 2)
    k /= k.sum()
    xp = np.concatenate([x[-half:], x, x[:half]])
    yp = np.concatenate([y[-half:], y, y[:half]])
    return np.convolve(xp, k, "valid"), np.convolve(yp, k, "valid")


def build_track(name, lats, lons, source, spacing, sigma, sf_lat=None, sf_lon=None):
    lat0 = float(np.mean(lats))
    lon0 = float(np.mean(lons))
    x, y = to_enu(lats, lons, lat0, lon0)

    x, y, raw_len = resample_closed(x, y, spacing)
    x, y = smooth_closed(x, y, sigma, spacing)
    x, y, length = resample_closed(x, y, spacing)   # re-space after smoothing

    # Rotate so index 0 is the start/finish, if one was given
    if sf_lat is not None and sf_lon is not None:
        sx, sy = to_enu([sf_lat], [sf_lon], lat0, lon0)
        i0 = int(np.argmin(np.hypot(x - sx[0], y - sy[0])))
        x, y = np.roll(x, -i0), np.roll(y, -i0)

    seg = np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0])))
    s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    lat, lon = to_geodetic(x, y, lat0, lon0)

    track = {
        "name": name,
        "source": source,
        "attribution": "Data (c) OpenStreetMap contributors, ODbL",
        "fetched": datetime.datetime.now().isoformat(timespec="seconds"),
        "origin": {"lat": lat0, "lon": lon0},
        "length_m": round(float(length), 2),
        "raw_length_m": round(float(raw_len), 2),
        "spacing_m": spacing,
        "smoothing_sigma_m": sigma,
        "closed": True,
        "count": int(len(x)),
        "lat": [round(float(v), 7) for v in lat],
        "lon": [round(float(v), 7) for v in lon],
        "x": [round(float(v), 2) for v in x],
        "y": [round(float(v), 2) for v in y],
        "s": [round(float(v), 2) for v in s],
    }
    return track


def reverse_track(name, out_name):
    """Produce the opposite-direction version of an existing track.

    Needs no network: it is a reordering of a curve already on disk.

    Two details matter. First, `s = 0` must stay on the SAME physical point -
    the start/finish line is the same painted line whichever way the cars run -
    so after reversing the array we roll by one to bring the original first
    point back to index 0. Second, `s` has to be recomputed from the reversed
    geometry rather than mirrored arithmetically, so it stays exactly consistent
    with the point spacing.

    The curve is NOT re-smoothed: it was smoothed when it was built, and running
    the filter again would cut the corners a second time and shorten the lap.
    """
    src = os.path.join(TRACK_DIR, f"{name}.json")
    with open(src) as fh:
        t = json.load(fh)

    def flip(key):
        return np.roll(np.asarray(t[key], float)[::-1], 1)

    x, y = flip("x"), flip("y")
    lat, lon = flip("lat"), flip("lon")

    seg = np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0])))
    s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    length = float(seg.sum())

    out = dict(t)
    out.update({
        "name": out_name,
        "source": f"{t.get('source', name)} (reversed direction)",
        "reversed_from": name,
        "fetched": datetime.datetime.now().isoformat(timespec="seconds"),
        "length_m": round(length, 2),
        "count": int(len(x)),
        "lat": [round(float(v), 7) for v in lat],
        "lon": [round(float(v), 7) for v in lon],
        "x": [round(float(v), 2) for v in x],
        "y": [round(float(v), 2) for v in y],
        "s": [round(float(v), 2) for v in s],
    })
    print(f"  reversed {name}: {len(x)} points, {length:.1f} m "
          f"(source {t['length_m']:.1f} m)")
    print(f"  start/finish unchanged at {lat[0]:.6f}, {lon[0]:.6f}")
    return out


def save(track):
    os.makedirs(TRACK_DIR, exist_ok=True)
    path = os.path.join(TRACK_DIR, f"{track['name']}.json")
    with open(path, "w") as fh:
        json.dump(track, fh)
    return path


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--raceway", action="store_true",
                      help="use a closed highway=raceway way (a real circuit)")
    mode.add_argument("--roads", action="store_true",
                      help="build a circuit from public roads (bench testing)")
    mode.add_argument("--raceway-loop", action="store_true",
                      help="assemble a lap from highway=raceway SEGMENTS, "
                           "picking the route nearest --target-km; use this "
                           "where the circuit is not one closed way, or where "
                           "configuration bypasses mean the segments describe "
                           "more than one lap")
    mode.add_argument("--streets", metavar="A,B,C,D",
                      help="follow these named streets in order, wrapping back "
                           "to the first; s=0 lands on the last x first junction")
    mode.add_argument("--reverse", metavar="TRACK",
                      help="write the opposite-direction version of an existing "
                           "tracks/<TRACK>.json (no network needed)")
    ap.add_argument("--name", help="output tracks/<name>.json "
                                   "(default for --reverse: <TRACK>_rev)")
    ap.add_argument("--lat", type=float)
    ap.add_argument("--lon", type=float)
    ap.add_argument("--radius", type=int, default=2500,
                    help="search radius in metres (default 2500)")
    ap.add_argument("--target-km", type=float, default=1.5,
                    help="--roads: desired lap length (default 1.5 km)")
    ap.add_argument("--spacing", type=float, default=1.0,
                    help="centreline point spacing in metres (default 1.0)")
    ap.add_argument("--smooth", type=float, default=None,
                    help="Gaussian sigma in metres; default 3 raceway / 8 roads")
    ap.add_argument("--start-lat", type=float, help="rotate s=0 to this point")
    ap.add_argument("--start-lon", type=float)
    ap.add_argument("--direction", choices=("cw", "ccw"),
                    help="which way the circuit is RACED. The point order is "
                         "the direction of travel and OSM node order says "
                         "nothing about it, so set this per venue.")
    args = ap.parse_args()

    if args.reverse:
        out_name = args.name or f"{args.reverse}_rev"
        print(f"{out_name}: reversing tracks/{args.reverse}.json")
        path = save(reverse_track(args.reverse, out_name))
        print(f"  wrote {path}")
        return

    if not args.name:
        ap.error("--name is required")
    if args.lat is None or args.lon is None:
        ap.error("--lat and --lon are required for this mode")

    on_roads = bool(args.roads or args.streets)
    sigma = args.smooth if args.smooth is not None else (8.0 if on_roads else 3.0)
    print(f"{args.name}: {args.lat:.5f}, {args.lon:.5f}  radius {args.radius} m")

    sf_lat, sf_lon = args.start_lat, args.start_lon
    if args.raceway:
        lats, lons, src = fetch_raceway(args.lat, args.lon, args.radius)
    elif args.raceway_loop:
        lats, lons, src = fetch_raceway_loop(args.lat, args.lon, args.radius,
                                             args.target_km * 1000.0)
    elif args.streets:
        names = [n.strip() for n in args.streets.split(",") if n.strip()]
        if len(names) < 3:
            ap.error("--streets needs at least 3 street names to close a loop")
        lats, lons, src, start = fetch_street_loop(
            args.lat, args.lon, args.radius, names)
        if sf_lat is None:                 # default s=0 to the first junction
            sf_lat, sf_lon = start
    else:
        lats, lons, src = fetch_road_loop(args.lat, args.lon, args.radius,
                                          args.target_km * 1000.0)

    if args.direction:
        lats, lons, flipped = set_direction(lats, lons, args.direction)
        print(f"  direction: raced {args.direction.upper()}"
              + (" - OSM order reversed" if flipped
                 else " - OSM order already runs that way"))
        src += f", {args.direction.upper()}"

    track = build_track(args.name, lats, lons, src, args.spacing, sigma,
                        sf_lat, sf_lon)
    path = save(track)
    print(f"  centreline: {track['count']} points @ {args.spacing} m, "
          f"{track['length_m']:.0f} m "
          f"(raw {track['raw_length_m']:.0f} m, smoothing sigma {sigma} m)")
    print(f"  wrote {path}")


if __name__ == "__main__":
    sys.exit(main())
