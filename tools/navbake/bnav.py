"""Write a bake's reached ground as botnav's BNAV v2 UNBOUND floor (nodes 0, no links).

The format is B's tools/plugin/botnav_core.hpp at 31b533888 (memory handoffs/
nav-runtime-integration-2026-11-04.md):
- a 128-byte FileHeader, Cell[ncells] of 64 bytes each, a 64-byte stamp (all
  zero for an unbound floor), and no links;
- each Cell is ix, iy, z, to[8], code[8], walld[8], node;
- directions run E NE N NW W SW S SE (counter-clockwise from +x);
- codes are 0 untraced, 1 walked (to = the joined cell), 2 wall, 3 edge;
- a walked step is one-way knowledge.
Nav::load adopts the file's cell pitch, so the bake's 8 u lattice loads as it is.
Typed moves (drops past 48, jumps, mantles, ladders, running moves) cannot be
links in an unbound floor; they go to the mixed program registry instead, which
is not written here.
"""
from pathlib import Path
import struct
import sys

FNV0, FNVP = 2166136261, 16777619
DIRS = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
UNTRACED, WALKED, WALL, EDGE, FALL = 0, 1, 2, 3, 4   # FALL: optimization/fall-joins-v1 34383aa3a (botnav c97103a1)
GLASS = 5            # walk through one breakable pane: optimization/glass-steps-v1 (11-05); walld = piece index
GLASS_DROP = 6       # break one pane, walk through and off the edge, land with no damage: to = the landing (like FALL),
                     # walld = piece index, orthogonal d only (optimization 11-05)
GLASS_REACH = 64.0   # the loader's bound on a GLASS step's target, centre to centre, on the ray along d
# the exit speeds a FALL's landing must hold for: 0 (a step off from standing) to a sprint (physics: 190 run,
# about 1.5 x for sprint), sampled so the strip between the foot of the edge and the farthest landing is floor
EXIT_SPEEDS = (0.0, 30.0, 60.0, 95.0, 130.0, 160.0, 190.0, 240.0, 285.0)
UP, DOWN = 18.0, 48.0


def fnv1a(data):
    h = FNV0
    for b in data:
        h ^= b
        h = (h * FNVP) & 0xFFFFFFFF
    return h


def pack_cell(ix, iy, z, to, code, walld):
    return struct.pack("<iif8i8B8Bi", ix, iy, z, *to, *code, *walld, -1)


def header(mapname, cell, ncells, cells_fnv, tol=1.0, reach=512.0, version=2, npieces=0):
    m = mapname.encode("ascii")
    if len(m) >= 64:
        raise ValueError("map name too long")
    h = struct.pack("<4sII5fiIIII64sII4s", b"BNAV", version, 1, cell, UP, DOWN, tol, reach, 0, ncells, 0, 0, cells_fnv,
                    m.ljust(64, b"\0"), 0, FNV0, struct.pack("<I", npieces))
    assert len(h) == 128
    return h


PIECE_STEPS = (5, 6)   # GLASS and GLASS_DROP (below): the steps whose walld names a pane


def pack_floor(mapname, cell, rows, v3=False):
    """The whole file: header, cells, the empty 64-byte stamp, and for BNAV v3 the pane table (optimization 11-05:
    a cell is pinned at 64 bytes, so the v2 walld byte cannot hold a pane over 255, and 11 maps have more).

    v3 = v2 plus, after the stamp, one u16 0..65534 per code-5/6 step, its full piece index, in cell order and then
    direction 0..7, and a u32 FNV-1a over those bytes; the header's last 4 bytes hold the count, and each such step's
    walld keeps the low byte, so old tools still see it. v3 is written only when asked AND a code-5/6 step exists: a
    floor without one keeps its v2 bytes. Without v3 a piece over 255 is refused, never wrapped."""
    pieces = []
    packed = []
    for i, j, h, to, code, walld in rows:
        low = list(walld)
        for d in range(8):
            if code[d] in PIECE_STEPS:
                p = int(walld[d])
                if not 0 <= p <= 65534:
                    raise ValueError(f"cell ({i}, {j}) d {d}: pane piece {p} is outside 0..65534")
                if p > 255 and not v3:
                    raise ValueError(f"cell ({i}, {j}) d {d}: pane piece {p} is over 255, which BNAV v2 keeps in one "
                                     "byte; write v3 (bnav.py --v3) for a loader that reads its pane table")
                pieces.append(p)
                low[d] = p & 0xFF
        packed.append((i, j, h, to, code, low))
    v3 = v3 and bool(pieces)
    body = b"".join(pack_cell(i, j, float(h), to, code, walld) for i, j, h, to, code, walld in packed)
    data = header(mapname, cell, len(packed), fnv1a(body), version=3 if v3 else 2,
                  npieces=len(pieces) if v3 else 0) + body + b"\0" * 64
    if v3:
        table = struct.pack(f"<{len(pieces)}H", *pieces)
        data += table + struct.pack("<I", fnv1a(table))
    return data


def step_kind(bake, i, j, h, s, di, dj, k=None):
    """(neighbour config index or None, code) for one orthogonal step from config (i, j, k) at h. The walked target is
    the closest in height of the bake's own walk joins (Bake.walk_links: the flood's, B's with tables). Until 11-12 23:10
    this re-tested the walk itself with the PINNED half step (fits_mid at the higher height) after d3d592590 moved the
    flood to the resting one, so a floor written then walled off the places its own flood crossed."""
    p, q = i + di, j + dj
    other = bake.configs(p, q)
    if k is None:
        k = next(k_ for k_, c in enumerate(bake.configs(i, j)) if c[0] == h)
    best = None
    for (p_, q_, m), _kind, dz in bake.walk_links((i, j, k), dirs=((di, dj),)):
        if (p_, q_) == (p, q) and abs(dz) <= UP and (best is None or abs(dz) < abs(best[1])):
            best = (m, dz)
    if best is not None:
        return best[0], WALKED
    below = [(m, h2) for m, (h2, *_r) in enumerate(other) if UP < h - h2 <= DOWN]
    if below and not any(abs(h2 - h) <= UP for h2, *_r in other):
        m, h2 = below[0]
        if bake.fits(p, q, h, s) and bake.fits_mid(i, j, di, dj, h, s) and bake.clear_span(p, q, h2, h, s):
            return m, WALKED
    if any(abs(h2 - h) <= UP for h2, *_r in other) or not bake.fits(p, q, h, s):
        return None, WALL
    return None, EDGE


def zone_entry(zones, zone_of, n, t, d, c, adjacent, drop=False):
    """v6 (optimization 11-05): the step n -> t of code c in direction d, on a floor baked without breakable glass.
    A step that brings the body into a pane's zone it was not already in is where the pane breaks:
      - a walked step to the neighbour, along the pane's thin axis (heading at its face), into ONE new pane:
        (GLASS, piece) -- code 5, to = the neighbour; (GLASS_DROP, piece), code 6, when that neighbour lies more
        than a step (UP) below (drop): a walked step includes the bake's walk-downs and its damage-free drops
        (Estate v7: 392 code-5 steps went down 18 to 151 u, spec; SAFE_DROP keeps them damage-free);
      - any other step into a new zone (along the plane, a drop, a fall, two panes at once): (WALL, 0).
    Steps inside a zone or leaving it stay as they are (None): they are reached past an entry, the pane broken."""
    new = [k for k in zone_of(t) if k not in zone_of(n)]
    if not new:
        return None
    if c == WALKED and adjacent and len(new) == 1 and zones.thin[new[0]] == (0 if d in (0, 4) else 1):
        return (GLASS_DROP if drop else GLASS), zones.piece[new[0]]
    return WALL, 0


def zone_entry16(zones, zone_of, n, b, c, d, drop=False):
    """zone_entry for a 16 u step n -> c through the 8 u place b halfway: the zones of b and c together are what
    the step enters. Code 5 only for ONE new pane, along its thin axis (code 6 when c lies more than UP below n:
    drop); anything else into a new zone is a WALL."""
    seen = set(zone_of(n))
    new = sorted({k for k in list(zone_of(b)) + list(zone_of(c)) if k not in seen})
    if not new:
        return None
    if len(new) == 1 and zones.thin[new[0]] == (0 if d in (0, 4) else 1):
        return (GLASS_DROP if drop else GLASS), zones.piece[new[0]]
    return WALL, 0


def _box_zone_guard(zones):
    """11-08 (optimization; tracker stage1-rule-land): the floors' zones are stage 1's (zonefix GlassFloorZones), and the
    stock glasssteps.Zones here is the BOX rule stage 1 replaced: an export with it rebuilds a floor on that rule and
    undoes stage 1. Refused until the stage-1 rule lands here, unless BNAV_BOX_ZONES_OK=1 marks an analysis-only export.
    optimization's exporters patch glasssteps.Zones with their own class, which is not the captured BOX_ZONES and passes."""
    import os
    if zones is None or os.environ.get("BNAV_BOX_ZONES_OK") == "1":
        return
    import glasssteps
    if type(zones) is glasssteps.BOX_ZONES:
        raise SystemExit("bnav export refused: its zones are the stock BOX rule (glasssteps.Zones), which stage 1 replaced, so "
                         "this export would rebuild the floor on the old rule and undo stage 1. Land the stage-1 rule here "
                         "first (tracker stage1-rule-land), or set BNAV_BOX_ZONES_OK=1 for an analysis-only export.")


def export(bake, reached, mapname, path, drop=(), forbid=(), falls_on=False, glass_on=False, zones=None, v3=False,
           diag_sym=False, stance=False):
    """drop: lattice configurations left out; forbid: (node, node) walk steps written as walls.
    Both come from the engine's verdicts (engine_check.verdicts). glass_on: walks through one breakable
    pane as GLASS steps (glasssteps.py; the glass-steps DLL only). zones (glasssteps.Zones of the REAL world,
    with `bake` baked without breakable glass): v6 floors, a step into a pane's zone is code 5 (zone_entry)."""
    _box_zone_guard(zones)
    drop, forbid = set(drop), set(forbid)
    cells = sorted(n for n in reached if n[0] != "f" and n not in drop)
    index = {n: k for k, n in enumerate(cells)}
    rows = []
    orth = {}
    import collections
    from links_run import ArcChecker
    arcs = ArcChecker(bake.index)
    falls = collections.Counter()
    glass = None
    if glass_on:
        from glasssteps import GlassSteps
        glass = GlassSteps(bake)
    zcache = {}

    def zone_of(m):
        z = zcache.get(m)
        if z is None:
            z = zcache[m] = zones.at(m[0] * bake.step, m[1] * bake.step, bake.configs(m[0], m[1])[m[2]][0])
        return z
    for n in cells:
        i, j, k = n
        h, s = bake.configs(i, j)[k][:2]
        to, code, walld = [-1] * 8, [UNTRACED] * 8, [0] * 8
        for d in (0, 2, 4, 6):
            di, dj = DIRS[d]
            m, c = step_kind(bake, i, j, h, s, di, dj, k=k)
            code[d] = c
            if c == WALKED and (n, (i + di, j + dj, m)) in forbid:
                code[d] = c = WALL          # the engine refused this step
            if c == WALKED:
                t = index.get((i + di, j + dj, m))
                if t is None:
                    code[d] = EDGE          # walkable, but not in the reached set
                else:
                    to[d] = t
            if code[d] == EDGE:
                # off this edge: the bake's own drop (bake.links), which DOWN 48 above never wrote. A drop that
                # does no damage at the shipping stepping is a walked join; one that does 1..99 health is a
                # FALL to where a run-speed walk-off lands, its damage in walld (every jump or
                # drop under 100 health is valid, with its cost known to navigation)
                got = drop_step(bake, n, i, j, h, di, dj, index, arcs)
                if got is not None and got[0] == FALL and not falls_on:
                    got = None                  # FALL loads only in botnav c97103a1 and later (--falls)
                if got is not None:
                    c_, t_, dmg = got
                    code[d], to[d], walld[d] = c_, t_, dmg
                    falls[c_] += 1
            if glass is not None and to[d] < 0:
                got = glass.find(n, di, dj, index)
                if got is not None:
                    c_ = GLASS if got[2] == "walk" else GLASS_DROP
                    code[d], to[d], walld[d] = c_, index[got[0]], got[1]
                    falls[c_] += 1
            if zones is not None and to[d] >= 0:
                m_ = cells[to[d]]
                c_ = zone_entry(zones, zone_of, n, m_, d, code[d], adjacent=(m_[:2] == (i + di, j + dj)),
                                drop=bake.configs(m_[0], m_[1])[m_[2]][0] < h - UP)
                if c_ is not None:
                    code[d], walld[d] = c_
                    if code[d] == WALL:
                        to[d] = -1
                    falls["zone_" + {GLASS: "entry", GLASS_DROP: "drop"}.get(code[d], "wall")] += 1
        orth[n] = (to, code)
        rows.append([i, j, h, to, code, walld])
    diagonals(rows, cells, {n: o[0] for n, o in orth.items()}, {n: o[1] for n, o in orth.items()})
    sym = diag_sym_rows(rows, cells, zone_of if zones is not None else None) if diag_sym else {}
    if stance:
        sym.update(stance_rows(rows, cells, lambda m: bake.configs(m[0], m[1])[m[2]][1]))
    data = pack_floor(mapname, float(bake.step), rows, v3=v3)
    validate(data)
    with open(path, "xb") as f:
        f.write(data)
    out = dict(cells=len(rows), walked=sum(c.count(WALKED) for *_r, c, _w in rows), bytes=len(data),
               drop_joins=falls[WALKED], falls=falls[FALL], bnav_version=struct.unpack_from("<I", data, 4)[0], **sym)
    if glass is not None:
        out.update(glass=falls[GLASS], glass_drops=falls[GLASS_DROP], glass_search=dict(glass.why), breakable_brushes=len(glass.rows))
    if zones is not None:
        out.update(zone_entries=falls["zone_entry"], zone_drops=falls["zone_drop"], zone_walls=falls["zone_wall"],
                   breakable_panes=len(zones.rows),
                   cells_in_zones=sum(1 for n in cells if zone_of(n)))
    return out


def _f32(v):
    """A height as the float32 the file stores."""
    return struct.unpack("<f", struct.pack("<f", float(v)))[0]


def diagonals(rows, cells, orth_to, orth_code):
    """A diagonal is walked when both L-shaped paths through the orthogonal neighbours are WALKED steps to the
    same cell, and its own drop (the file's float32 heights) is at most SAFE_DROP; else it is an EDGE (spec,
    11-13: each leg may itself be a walked drop of up to SAFE_DROP, so two stacked made a 184 u 'free' diagonal off
    Highrise's sloped roof, 14 health at G 680). Only walked steps count: a FALL or GLASS step's to is a cell
    further out, not a neighbour."""
    for r, n in zip(rows, cells):
        to, code = r[3], r[4]
        for d in (1, 3, 5, 7):
            da, db = (d - 1) % 8, (d + 1) % 8
            a = to[da] if code[da] == WALKED else -1
            b = to[db] if code[db] == WALKED else -1
            if a >= 0 and b >= 0:
                ta = orth_to[cells[a]][db] if orth_code[cells[a]][db] == WALKED else -1
                tb = orth_to[cells[b]][da] if orth_code[cells[b]][da] == WALKED else -1
                if ta >= 0 and ta == tb:
                    if _f32(r[2]) - _f32(rows[ta][2]) <= SAFE_DROP and _f32(rows[ta][2]) - _f32(r[2]) <= UP:
                        to[d], code[d] = ta, WALKED
                    else:
                        code[d] = EDGE      # both legs walk, the corner itself drops or rises too far: take the legs
                    continue
            code[d] = WALL if (code[da] == WALL or code[db] == WALL) else EDGE


def corner_up_reverses(ix, iy, z, to, code, skip=None):
    """Tier 1 of tracker bake-oneway-flat (spec; tools/navbake/diagsym.py has the reading and the selftest):
    the uphill twin of a WALKED diagonal a -> b that diagonals() refused only because a corner stands more than UP
    above the lower end b. From the upper end that leg is a short step up and the bake's walk-down off it (both
    WALKED); from b it is a step over UP, a WALL. Both directions sweep the same volume, and the uphill body passes the
    corner at an intermediate height. Returns (changes, dropped, skipped): changes = [(b, dp, a, rise)] to write
    b.to[dp] = a, b.code[dp] = WALKED, for every one-way WALKED diagonal a -> b with
      - rise |z(a) - z(b)| <= UP (a real step above it stays one-way),
      - b's step toward a not WALKED elsewhere (another level keeps its join: no_meet, not tier 1),
      - one of b's two legs (dp - 1, dp + 1) a WALL whose corner column's floor cell nearest b stands > UP above b,
      - and skip(a, b) false (export passes: the reverse b -> a would enter a pane zone b is not in).
    One join per direction: of several a for one (b, dp), the smallest rise wins, then the lowest index (dropped)."""
    n = len(z)
    col = {}
    for k in range(n):
        col.setdefault((ix[k], iy[k]), []).append(k)
    best, skipped = {}, []
    for a in range(n):
        for d in (1, 3, 5, 7):
            if code[a][d] != WALKED:
                continue
            b = to[a][d]
            if b < 0 or (ix[b] - ix[a], iy[b] - iy[a]) != DIRS[d]:
                continue
            dp = (d + 4) % 8
            if to[b][dp] == a or code[b][dp] == WALKED:
                continue
            rise = abs(z[a] - z[b])
            if rise > UP:
                continue
            up = False
            for dl in ((dp - 1) % 8, (dp + 1) % 8):
                if code[b][dl] != WALL:
                    continue
                cells = col.get((ix[b] + DIRS[dl][0], iy[b] + DIRS[dl][1]), [])
                if cells:
                    near = min(cells, key=lambda k: (abs(z[k] - z[b]), k))
                    if z[near] - z[b] > UP:
                        up = True
            if not up:
                continue
            if skip is not None and skip(a, b):
                skipped.append((b, dp, a, rise))
                continue
            best.setdefault((b, dp), []).append((rise, a))
    changes, dropped = [], []
    for (b, dp), cands in sorted(best.items()):
        cands.sort()
        rise, a = cands[0]
        changes.append((b, dp, a, rise))
        dropped += [(b, dp, a2, r2) for r2, a2 in cands[1:]]
    return changes, dropped, skipped


def diag_sym_rows(rows, cells, zone_of=None):
    """corner_up_reverses on export's rows, in place, after diagonals(). Heights are taken as the float32 the file
    stores, so the bake and a reader of the written floor decide the same pairs. With zones (v6), a reverse that would
    enter a pane zone its source is not in is skipped. Returns the counts for the export's info."""
    f32 = lambda v: struct.unpack("<f", struct.pack("<f", float(v)))[0]
    ix = [r[0] for r in rows]
    iy = [r[1] for r in rows]
    z = [f32(r[2]) for r in rows]
    skip = None
    if zone_of is not None:
        skip = lambda a, b: any(k not in zone_of(cells[b]) for k in zone_of(cells[a]))
    changes, dropped, skipped = corner_up_reverses(ix, iy, z, [r[3] for r in rows], [r[4] for r in rows], skip)
    for b, dp, a, _ in changes:
        assert rows[b][3][dp] == -1 and rows[b][4][dp] != WALKED
        rows[b][3][dp], rows[b][4][dp] = a, WALKED
    return dict(diag_sym=len(changes), diag_sym_dropped=len(dropped), diag_sym_zone_skipped=len(skipped))


STANCE_UNRECORDED, STANCE_STAND, STANCE_CROUCH, STANCE_PRONE = 0, 1, 2, 3


def stance_class(fit):
    """The stance class of a body height that fits: 70 stand (1), 50 crouch (2), 30 prone (3)."""
    return STANCE_STAND if fit >= 70 else (STANCE_CROUCH if fit >= 50 else STANCE_PRONE)


def stance_rows(rows, cells, fit_of, mids=None):
    """Stage 3 (spec, the owner's crouch/prone ruling; tracker prone-crawl-passages): write each WALKED step's
    stance class into its walld byte: 1 stand, 2 crouch, 3 prone; 0 stays 'not recorded', every floor before this.
    The class is that of the smallest body the step's places allow, the H = min(s, s2) step_kind already proved fits:
      orthogonal  min of the fit (bake config's tallest stance) at the source and the target, and for export16's
                  16 u step also at the 8 u place halfway (mids[(cell, d)]);
      diagonal    the smaller of its two L legs, each leg the smaller of its two orthogonal steps; a diagonal with no
                  full L from its own side (a diag_sym reverse) takes its forward twin's class.
    Only code-1 steps move; FALL and pane steps keep their walld (damage, piece). b647 ignores walld on code 1 (its
    loader checks it on falls and panes only, pricing reads it as fall damage only, pane_piece is code-guarded, the
    seed scan copies it and reads it on wall and edge steps only: optimization 11-07). Returns the counts."""
    orth, diag = {}, {}
    for k, r in enumerate(rows):
        for d in (0, 2, 4, 6):
            if r[4][d] == WALKED:
                t = r[3][d]
                fit = min(fit_of(cells[k]), fit_of(cells[t]))
                if mids is not None and (k, d) in mids:
                    fit = min(fit, fit_of(mids[(k, d)]))
                orth[(k, d)] = fit
    for k, r in enumerate(rows):
        for d in (1, 3, 5, 7):
            if r[4][d] != WALKED:
                continue
            t = r[3][d]
            legs = []
            for da, db in (((d - 1) % 8, (d + 1) % 8), ((d + 1) % 8, (d - 1) % 8)):
                if (k, da) in orth:
                    c = r[3][da]
                    if (c, db) in orth and rows[c][3][db] == t:
                        legs.append(min(orth[(k, da)], orth[(c, db)]))
            if legs:
                diag[(k, d)] = min(legs)
    for k, r in enumerate(rows):
        for d in (1, 3, 5, 7):
            if r[4][d] == WALKED and (k, d) not in diag:
                t = r[3][d]
                twin = diag.get((t, (d + 4) % 8))
                diag[(k, d)] = twin if twin is not None else min(fit_of(cells[k]), fit_of(cells[t]))
    counts = {STANCE_STAND: 0, STANCE_CROUCH: 0, STANCE_PRONE: 0}
    for k, r in enumerate(rows):
        for d in range(8):
            if r[4][d] != WALKED:
                continue
            assert r[5][d] == 0, f"cell {k} d {d}: a walked step's walld is already {r[5][d]}"
            fit = orth[(k, d)] if d % 2 == 0 else diag[(k, d)]
            r[5][d] = stance_class(fit)
            counts[r[5][d]] += 1
    return dict(stance_stand=counts[STANCE_STAND], stance_crouch=counts[STANCE_CROUCH], stance_prone=counts[STANCE_PRONE])


def walkoff_landing(bake, arcs, x, y, h, d, v=190.0, max_t=1.6):
    """Where a body walking off the floor at (x, y, h) along d at v u/s first comes down: the lattice node,
    or None. The fall starts EDGE_GRACE past the floor's real edge and drops under the shipping gravity
    (physics.G); the first lattice top it passes from above, below the edge, is the landing."""
    import math
    import numpy as np
    from links_run import floor_edge, EDGE_GRACE
    from physics import G
    e = floor_edge(bake, x, y, h, d, reach=12.0)
    if e is None:
        return None
    bx, by = x + d[0] * (e + EDGE_GRACE), y + d[1] * (e + EDGE_GRACE)
    ts = np.arange(0.025, max_t, 0.025)
    xs, ys, zs = bx + d[0] * v * ts, by + d[1] * v * ts, h - 0.5 * G * ts * ts
    free = arcs.clear(np.stack([xs, ys, zs], axis=1))
    prev = h
    for k in range(len(ts)):
        i, j = int(round(xs[k] / bake.step)), int(round(ys[k] / bake.step))
        tops = [(m, c[0]) for m, c in enumerate(bake.configs(i, j)) if zs[k] - 0.01 <= c[0] <= prev + 0.01 and c[0] < h - UP]
        if tops:
            m, _ = max(tops, key=lambda t: t[1])
            return (i, j, m)
        if not free[k]:
            return None
        prev = zs[k]
    return None


def drop_step(bake, n, i, j, h, di, dj, index, arcs):
    """(code, to, damage) for the drop off cell n along (di, dj), or None: the bake's own drop links whose
    landing lies 1..3 steps out along that direction, the shortest fall kept."""
    from physics import fall_damage, LETHAL_FALL
    best = None
    for m, kind, dz in bake.links(n):
        if kind != "drop" or m[0] == "f" or m not in index:
            continue
        oi, oj = m[0] - i, m[1] - j
        if not any((oi, oj) == (k * di, k * dj) for k in (1, 2, 3)):
            continue
        if best is None or -dz < best[1]:
            best = (m, -dz)
    if best is None:
        return None
    m, fall = best
    if _f32(h) - _f32(bake.configs(m[0], m[1])[m[2]][0]) <= SAFE_DROP:   # the heights the file stores (spec)
        return (WALKED, index[m], 0)
    if fall >= LETHAL_FALL:
        return None
    # A FALL must land on the floor at EVERY speed the walker can leave the edge at, from 0 to a sprint
    # (optimization 11-05: the exit speed follows the weapon's move scale, sprint, crouch, ADS and the
    # walker's slowing at a leg's end; fall1b left at 63 u/s where this model had assumed 190). The step
    # is recorded at the zero-speed landing, the foot of the edge (the walker re-localises after landing),
    # and priced at the worst damage over the band. A drop that needs a speed is a flight, not a FALL.
    lands = [walkoff_landing(bake, arcs, i * bake.step, j * bake.step, h, (di, dj), v=v) for v in EXIT_SPEEDS]
    if any(l is None or l not in index for l in lands):
        return None
    hs = [bake.configs(l[0], l[1])[l[2]][0] for l in lands]
    if any(h2 >= h for h2 in hs):
        return None
    dmg = max(fall_damage(h - h2) for h2 in hs)
    m = lands[0]
    got = fall_class(h, hs[0], dmg)
    return None if got is None else (got[0], index[m], got[1])


def fall_class(h_from, h_to, dmg):
    """(code, walld) for a drop step landing at h_to whose worst damage over the exit speeds is dmg, or None when
    it kills. WALKED only when nothing is lost AND the step's own drop, in the file's float32 heights, is at most
    SAFE_DROP; past it the step is a FALL priced at least 1 health, also where fall_damage rounds to 0 (up to
    155.66 u at G 666.67; the live stepping, 675.8, takes 1 there). spec, 11-13: 21 such drops on Highrise
    r1 and 8 on Rust r2 were written as free walks."""
    if dmg <= 0 and _f32(h_from) - _f32(h_to) <= SAFE_DROP:
        return (WALKED, 0)
    if dmg > 99:
        return None
    return (FALL, max(1, dmg))


def validate(data):
    """The loader's own checks for an unbound floor (botnav_core.cpp Nav::load), in Python."""
    h = struct.unpack_from("<4sII5fiIIII64sII4s", data, 0)
    magic, ver, rule, cell, up, down, tol, reach, nodes, ncells, nseeds, capped, fnv, mapb, nlinks, link_fnv, pad = h
    assert magic == b"BNAV" and ver in (2, 3) and rule == 1 and nodes == 0 and nlinks == 0 and ncells > 0
    assert cell > 0 and up >= 0 and down >= 0 and tol >= 0 and reach > 0
    body = data[128:128 + 64 * ncells]
    assert len(body) == 64 * ncells and fnv1a(body) == fnv, "cell checksum"
    end = 128 + 64 * ncells + 64
    assert data[128 + 64 * ncells:end] == b"\0" * 64, "an unbound floor has an empty stamp"
    npieces = struct.unpack("<I", pad)[0]
    if ver == 2:
        assert npieces == 0 and len(data) == end, "a v2 floor ends at its stamp"
        table = None
    else:
        # the v3 loader's rules (optimization 11-05): the count, the table's FNV, no 0xFFFF, nothing after
        assert 0 < npieces <= 8 * ncells, "pane-piece count is not credible"
        assert len(data) == end + 2 * npieces + 4, "a v3 floor is its stamp, its pane table and one FNV"
        raw = data[end:end + 2 * npieces]
        assert fnv1a(raw) == struct.unpack_from("<I", data, end + 2 * npieces)[0], "pane table checksum"
        table = struct.unpack(f"<{npieces}H", raw)
        assert 0xFFFF not in table, "a pane table entry is 0xFFFF"
    steps = []                                                     # each code-5/6 step's walld, in table order
    for k in range(ncells):
        ix, iy, z, *rest = struct.unpack_from("<iif8i8B8Bi", body, 64 * k)
        to, code, walld, node = rest[:8], rest[8:16], rest[16:24], rest[24]
        assert node == -1 and z == z
        for d, (t, c, w) in enumerate(zip(to, code, walld)):
            assert c <= GLASS_DROP and -1 <= t < ncells and ((c in (WALKED, FALL, GLASS, GLASS_DROP)) == (t >= 0))
            if c == GLASS_DROP:
                # the loader's GLASS-DROP rules (optimization 11-05): orthogonal, a landing strictly lower and not
                # itself, walld the piece; damage-free is the bake's to keep (SAFE_DROP), the loader cannot check it
                assert d % 2 == 0 and t != k and 0 <= w <= 255, "GLASS-DROP shape"
                assert struct.unpack_from("<f", body, 64 * t + 8)[0] < z, "GLASS-DROP does not land lower"
            if c == GLASS:
                assert d % 2 == 0, "a pane is crossed orthogonally only"
            if c == FALL:
                # the loader's FALL rules (optimization 34383aa3a): damage 1..99, a landing not itself, lower
                assert 1 <= w <= 99 and t != k
                assert struct.unpack_from("<f", body, 64 * t + 8)[0] < z
            if c == GLASS:
                # the loader's GLASS rules (optimization 11-05): a target on the ray along d, past this cell,
                # at most GLASS_REACH centre to centre; walld the piece index
                tx, ty = struct.unpack_from("<ii", body, 64 * t)
                s = max(abs(tx - ix), abs(ty - iy))
                assert t != k and s >= 1 and (tx - ix, ty - iy) == (s * DIRS[d][0], s * DIRS[d][1]), "GLASS off its ray"
                assert s * cell * (2 ** 0.5 if d % 2 else 1.0) <= GLASS_REACH + 1e-6, "GLASS past its reach"
                assert 0 <= w <= 255
            if c in PIECE_STEPS:
                steps.append(w)
    if table is not None:
        assert len(steps) == npieces, f"{len(steps)} code-5/6 steps and {npieces} pane table entries"
        assert all(p & 0xFF == w for p, w in zip(table, steps)), "a pane table entry's low byte is not its step's walld"


from physics import DAMAGE_FROM, ENGINE_G, G as _G  # noqa: E402
# the longest fall that does NO damage at the shipping stepping: 128 under the engine's 800, so
# 153.6 u under the tick fix's effective 666.67 (physics.py; NOTES "A landing's damage is taken from its speed")
SAFE_DROP = DAMAGE_FROM * ENGINE_G / _G
WALK2_NAV_BYTES = 80 * 1024 * 1024   # the floor reads' cap, max_ground_bytes, in the lab DLL: 16 MiB, then 32 (dll-limits-v1
                                     # 21c3deabc), then 80 (ground-cap-v1 33a4b1376, 11-05: streamed pin, one copy; an 8 u
                                     # mp_interchange, 67.6 MiB, left a 2,046 MiB largest free block). Catalogs and assets keep 16


def graph8(bake, reached, drop=(), forbid=()):
    """The 8 u orthogonal steps a bot can take: the bake's walk links and its one-step drops of at
    most SAFE_DROP, between reached places the engine did not refuse."""
    from bake import NB4
    held = set(n for n in reached if n[0] != "f") - set(drop)
    forbid = set(forbid)
    out = {}
    for n in held:
        steps = {}
        for m, kind, dz in bake.links(n):
            if m[0] == "f" or m not in held or (m[0] - n[0], m[1] - n[1]) not in NB4 or (n, m) in forbid:
                continue
            if kind == "walk" or (kind == "drop" and -dz <= SAFE_DROP):
                steps.setdefault((m[0] - n[0], m[1] - n[1]), []).append((m, dz))
        out[n] = steps
    return out


def snap_even(bake, m, index):
    """The 16 u cell for an 8 u landing m: m itself when it lies on an even point, else the nearest even
    point around it holding a place within 2 u of m's height. None when there is none."""
    li, lj, lk = m
    if m in index:
        return m
    h2 = bake.configs(li, lj)[lk][0]
    best = None
    for a in (-1, 0, 1):
        for b in (-1, 0, 1):
            p, q = li + a, lj + b
            if p % 2 or q % 2:
                continue
            for k2, c in enumerate(bake.configs(p, q)):
                if abs(c[0] - h2) <= 2.0 and (p, q, k2) in index and (best is None or a * a + b * b < best[0]):
                    best = (a * a + b * b, (p, q, k2))
    return None if best is None else best[1]


def export16(bake, reached, mapname, path, drop=(), forbid=(), glass_on=False, falls_on=False, zones=None, v3=False,
             diag_sym=False, stance=False):
    """A floor at TWICE the bake's pitch (16 u for an 8 u bake), to fit bots_nav_walk 2's 16 MiB
    read of the .nav (262,141 cells). Cells are the reached places on even lattice points; a
    16 u step joins A to C when the bake steps A -> B -> C through the place B halfway, by walks
    or drops of at most SAFE_DROP (the subagent's reading of Nav::load: any height difference
    loads, the search prices a join by its 3D length, the ground walker walks off an edge).
    Diagonals as in export: both L-shaped paths must reach the same cell.
    falls_on: a direction with no walk gets export's FALL (drop_step: 1..99 health, landing where a
    run-speed walk-off comes down), its landing moved to the nearest 16 u cell at its height."""
    _box_zone_guard(zones)
    g = graph8(bake, reached, drop, forbid)
    cells = sorted(n for n in g if n[0] % 2 == 0 and n[1] % 2 == 0)
    index = {n: k for k, n in enumerate(cells)}
    rows, orth, ocode = [], {}, {}
    mids = {}   # (row index, d) -> the 8 u place a 16 u walked step passes halfway (stance, stage 3)
    glass, nglass, ngdrop = None, 0, 0
    if glass_on:
        from glasssteps import GlassSteps
        glass = GlassSteps(bake)
    nfalls, arcs, held = 0, None, None
    import collections as _c
    nzone, zcache16 = _c.Counter(), {}

    def zone_of16(m):
        z = zcache16.get(m)
        if z is None:
            z = zcache16[m] = zones.at(m[0] * bake.step, m[1] * bake.step, bake.configs(m[0], m[1])[m[2]][0])
        return z
    if falls_on:
        from links_run import ArcChecker
        from physics import fall_damage
        arcs = ArcChecker(bake.index)
        held = {m: m for m in g}            # drop_step's index: membership in the 8 u held set, the node itself
    for n in cells:
        i, j, k = n
        h = bake.configs(i, j)[k][0]
        to, code, walld = [-1] * 8, [UNTRACED] * 8, [0] * 8
        for d in (0, 2, 4, 6):
            di, dj = DIRS[d]
            best = None
            for b, dz1 in g[n].get((di, dj), ()):
                for c, dz2 in g.get(b, {}).get((di, dj), ()):
                    if c in index and (best is None or abs(dz1 + dz2) < abs(best[1])):
                        best = (c, dz1 + dz2, b)
            if best is not None:
                to[d], code[d] = index[best[0]], WALKED
                mids[(len(rows), d)] = best[2]
                if zones is not None:
                    # the 16 u step passes the 8 u place halfway: a zone it enters there counts as entered
                    c_ = zone_entry16(zones, zone_of16, n, best[2], best[0], d,
                                      drop=bake.configs(best[0][0], best[0][1])[best[0][2]][0] < h - UP)
                    if c_ is not None:
                        code[d], walld[d] = c_
                        if code[d] == WALL:
                            to[d] = -1
                        nzone[{GLASS: "entry", GLASS_DROP: "drop"}.get(code[d], "wall")] += 1
            else:
                code[d] = WALL if not g[n].get((di, dj)) else EDGE
                if falls_on:
                    got = drop_step(bake, n, i, j, h, di, dj, held, arcs)
                    if got is not None and got[0] == FALL:
                        land = snap_even(bake, got[1], index)
                        if land is not None:
                            h2 = bake.configs(land[0], land[1])[land[2]][0]
                            dmg = fall_damage(h - h2)
                            if 1 <= dmg <= 99 and h2 < h and land != n and not (
                                    zones is not None and any(k not in zone_of16(n) for k in zone_of16(land))):
                                code[d], to[d], walld[d] = FALL, index[land], int(dmg)
                                nfalls += 1
                if glass is not None and to[d] < 0:
                    got = glass.find(n, di, dj, index, even=True, held=g)
                    if got is not None and got[2] == "walk":
                        code[d], to[d], walld[d] = GLASS, index[got[0]], got[1]
                        nglass += 1
                    elif got is not None:
                        land = snap_even(bake, got[0], index)        # the 8 u landing on its 16 u cell
                        if land is not None and land != n and bake.configs(land[0], land[1])[land[2]][0] < h - 1.0:
                            code[d], to[d], walld[d] = GLASS_DROP, index[land], got[1]
                            ngdrop += 1
        orth[n] = to
        ocode[n] = code
        rows.append([i // 2, j // 2, h, to, code, walld])
    diagonals(rows, cells, orth, ocode)
    sym = diag_sym_rows(rows, cells, zone_of16 if zones is not None else None) if diag_sym else {}
    if stance:
        sym.update(stance_rows(rows, cells, lambda m: bake.configs(m[0], m[1])[m[2]][1], mids))
    data = pack_floor(mapname, float(bake.step) * 2.0, rows, v3=v3)
    validate(data)
    assert len(data) <= WALK2_NAV_BYTES, f"{len(data)} bytes: over bots_nav_walk 2's 16 MiB read"
    with open(path, "xb") as f:
        f.write(data)
    drops = sum(1 for n in cells for d in (0, 2, 4, 6) if ocode[n][d] == WALKED and
                bake.configs(*cells[orth[n][d]][:2])[cells[orth[n][d]][2]][0] < bake.configs(n[0], n[1])[n[2]][0] - UP)
    out = dict(cells=len(rows), walked=sum(c.count(WALKED) for *_r, c, _w in rows), drop_joins=drops, bytes=len(data),
               bnav_version=struct.unpack_from("<I", data, 4)[0])
    if falls_on:
        out["falls"] = nfalls
    if glass is not None:
        out.update(glass=nglass, glass_drops=ngdrop, glass_search=dict(glass.why), breakable_brushes=len(glass.rows))
    if zones is not None:
        out.update(zone_entries=nzone["entry"], zone_drops=nzone["drop"], zone_walls=nzone["wall"],
                   breakable_panes=len(zones.rows),
                   cells_in_zones=sum(1 for n in cells if zone_of16(n)))
    return out


def selftest():
    """BNAV v2/v3 packing against validate(), both ways: what must pass passes, what must fail fails."""
    bad = []

    def floor(pieces=(45,), drop_piece=None):
        # cell 0 at (0,0) steps through a pane to cell 1 at (1,0) (d 0); with drop_piece, also breaks one and
        # drops to cell 2 at (0,1), 40 u lower (d 2); the rest untraced
        def cell(i, j, z):
            return [i, j, z, [-1] * 8, [UNTRACED] * 8, [0] * 8]
        rows = [cell(0, 0, 0.0), cell(1, 0, 0.0), cell(0, 1, -40.0)]
        if pieces:
            rows[0][3][0], rows[0][4][0], rows[0][5][0] = 1, GLASS, pieces[0]
        if drop_piece is not None:
            rows[0][3][2], rows[0][4][2], rows[0][5][2] = 2, GLASS_DROP, drop_piece
        return rows

    def check(what, fn, ok):
        try:
            got = fn()
            passed = True
        except (AssertionError, ValueError, struct.error) as exc:
            got, passed = exc, False
        if passed != ok:
            bad.append(f"{what}: {'passed' if passed else 'failed'} ({got!r}), expected to {'pass' if ok else 'fail'}")
        return got if passed else None

    v2 = check("piece 45, v2", lambda: pack_floor("mp_test", 8.0, floor((45,))), True)
    check("piece 45, v2 validates", lambda: validate(v2), True)
    end = 128 + 3 * 64 + 64
    if v2 is not None and (len(v2) != end or struct.unpack_from("<I", v2, 4)[0] != 2):
        bad.append(f"piece 45, v2: {len(v2)} bytes, version {struct.unpack_from('<I', v2, 4)[0]}")
    check("piece 300 without v3 is refused, never wrapped", lambda: pack_floor("mp_test", 8.0, floor((300,))), False)
    v3 = check("piece 300 and a drop through piece 600, v3", lambda: pack_floor("mp_test", 8.0, floor((300,), 600), v3=True), True)
    check("the v3 floor validates", lambda: validate(v3), True)
    if v3 is not None:
        cells = v3[128:128 + 3 * 64]
        lows = struct.unpack_from("<8B", cells, 52)            # cell 0's walld: after ix iy z (12), to (32), code (8)
        table = struct.unpack_from("<2H", v3, end)
        if (struct.unpack_from("<I", v3, 4)[0], struct.unpack_from("<I", v3, 124)[0], table, lows[0], lows[2], len(v3)) != \
                (3, 2, (300, 600), 300 & 0xFF, 600 & 0xFF, end + 4 + 4):
            bad.append(f"v3 layout: version {struct.unpack_from('<I', v3, 4)[0]}, count {struct.unpack_from('<I', v3, 124)[0]}, "
                       f"table {table}, low bytes {lows[0]} {lows[2]}, {len(v3)} bytes")

        def retable(entries):
            raw = struct.pack(f"<{len(entries)}H", *entries)
            return v3[:end] + raw + struct.pack("<I", fnv1a(raw))
        flipped = bytearray(v3); flipped[end] ^= 1
        check("v3 with a table byte flipped", lambda: validate(bytes(flipped)), False)
        check("v3 with a low byte that is not its step's", lambda: validate(retable([301, 600])), False)
        check("v3 with a 0xFFFF entry", lambda: validate(retable([300, 0xFFFF])), False)
        miscount = bytearray(v3); struct.pack_into("<I", miscount, 124, 3)
        check("v3 whose count is not its table", lambda: validate(bytes(miscount)), False)
        check("v3 with a byte after its FNV", lambda: validate(v3 + bytes(1)), False)
    if v2 is not None:
        check("v2 with a byte after its stamp", lambda: validate(v2 + bytes(1)), False)
        counted = bytearray(v2); struct.pack_into("<I", counted, 124, 1)
        check("v2 with a pane count", lambda: validate(bytes(counted)), False)
    # zone_entry both ways (spec): a walk into one pane along its thin axis is code 5, the same step down
    # past UP is code 6, and a fall, a step along the pane's plane or a non-adjacent one is a WALL
    class _Z:
        thin, piece = {0: 0}, {0: 77}
    zof = lambda m: [0] if m == "in" else []
    for what, got, want in (
            ("a level walk into a pane", zone_entry(_Z, zof, "out", "in", 0, WALKED, True), (GLASS, 77)),
            ("a walk down past UP into a pane", zone_entry(_Z, zof, "out", "in", 0, WALKED, True, drop=True), (GLASS_DROP, 77)),
            ("a fall into a pane", zone_entry(_Z, zof, "out", "in", 0, FALL, True, drop=True), (WALL, 0)),
            ("a walk along the pane's plane", zone_entry(_Z, zof, "out", "in", 2, WALKED, True), (WALL, 0)),
            ("a drop landing past the neighbour", zone_entry(_Z, zof, "out", "in", 0, WALKED, False, drop=True), (WALL, 0)),
            ("a step inside the zone", zone_entry(_Z, zof, "in", "in", 0, WALKED, True, drop=True), None),
            ("16 u: a level walk into a pane", zone_entry16(_Z, zof, "out", "b", "in", 0), (GLASS, 77)),
            ("16 u: a walk down past UP into a pane", zone_entry16(_Z, zof, "out", "b", "in", 0, drop=True), (GLASS_DROP, 77))):
        if got != want:
            bad.append(f"zone_entry, {what}: {got}, expected {want}")
    plain = check("no pane step, v3 asked", lambda: pack_floor("mp_test", 8.0, floor(()), v3=True), True)
    same = check("no pane step, v2", lambda: pack_floor("mp_test", 8.0, floor(())), True)
    if plain is not None and plain != same:
        bad.append("a floor with no pane step is not written as its v2 bytes when v3 is asked")
    bad += stance_selftest()
    for line in bad:
        print("  BROKEN:", line)
    print("bnav selftest:", "OK" if not bad else f"BROKEN, {len(bad)} case(s)")
    return 1 if bad else 0


def stance_selftest():
    """stance_rows on built rows (2 x 2 block plus a fifth cell): a (0,0) and b (1,1) stand (70), c1 (0,1) crouch-only
    (50), c2 (1,0) stand; e (2,0) prone-only (30) beside c2, with a FALL step a -> e that must keep its walld.
    Expected: a -> c2 stand (1), a -> c1 crouch (2), c2 -> e prone (3), diagonal a -> b the SMALLER L leg (via c1:
    crouch, 2); a diagonal with no full L from its side takes its twin's class; export16's halfway place lowers an
    orthogonal step; the FALL keeps damage 40; every walked step is written, nothing else."""
    bad = []
    fits = {(0, 0, 0): 70, (1, 1, 0): 70, (0, 1, 0): 50, (1, 0, 0): 70, (2, 0, 0): 30, (9, 9, 0): 30}
    cells = [(0, 0, 0), (1, 1, 0), (0, 1, 0), (1, 0, 0), (2, 0, 0)]
    idx = {c: k for k, c in enumerate(cells)}

    def rows_():
        rows = []
        for c in cells:
            to, code, walld = [-1] * 8, [EDGE] * 8, [0] * 8
            for d in (0, 2, 4, 6):
                o = (c[0] + DIRS[d][0], c[1] + DIRS[d][1], 0)
                if o in idx:
                    to[d], code[d] = idx[o], WALKED
            rows.append([c[0], c[1], 0.0, to, code, walld])
        # a's d1 diagonal to b, and b's d5 back; e's diagonal to b's column is not a cell
        rows[0][3][1], rows[0][4][1] = 1, WALKED
        rows[1][3][5], rows[1][4][5] = 0, WALKED
        rows[0][3][6], rows[0][4][6], rows[0][5][6] = 4, FALL, 40   # a FALL a -> e (d6 has no cell): damage stays
        return rows
    rows = rows_()
    got = stance_rows(rows, cells, lambda m: fits[m])
    want = {(0, 0): 1, (0, 2): 2, (3, 0): 3, (0, 1): 2, (1, 5): 2, (4, 4): 3}
    for (k, d), v in want.items():
        if rows[k][5][d] != v:
            bad.append(f"stance: cell {cells[k]} d{d} reads {rows[k][5][d]}, expected {v}")
    if rows[0][5][6] != 40 or rows[0][4][6] != FALL:
        bad.append(f"stance: the FALL step's walld moved to {rows[0][5][6]}")
    walked = sum(1 for r in rows for d in range(8) if r[4][d] == WALKED)
    if sum(got.values()) != walked or any(r[5][d] == 0 for r in rows for d in range(8) if r[4][d] == WALKED):
        bad.append(f"stance: counts {got} for {walked} walked steps, or one left unrecorded")
    # a diagonal with no full L from its own side takes its forward twin's class
    rows = rows_()
    rows[1][4][4], rows[1][3][4] = WALL, -1          # b's leg toward c1 walled: b -> a has one L only, via c2
    rows[1][4][6], rows[1][3][6] = WALL, -1          # and toward c2: no full L from b's side at all
    stance_rows(rows, cells, lambda m: fits[m])
    if rows[1][5][5] != rows[0][5][1]:
        bad.append(f"stance: a diag_sym-style reverse reads {rows[1][5][5]}, its twin {rows[0][5][1]}")
    # export16: the 8 u place halfway lowers the step
    rows = rows_()
    stance_rows(rows, cells, lambda m: fits[m], mids={(0, 0): (9, 9, 0)})
    if rows[0][5][0] != 3:
        bad.append(f"stance: a 16 u step through a prone-only halfway place reads {rows[0][5][0]}, expected 3")
    # spec (11-13): no WALKED step drops past SAFE_DROP. A diagonal whose two legs each walk down 145 u and
    # 39 u (a corner 184 u down) is an EDGE; a flat one and one 153.5 u down stay WALKED; 153.7 u is an EDGE.
    def square(hb, hd):
        cs = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)]
        rs = [[i, j, z, [-1] * 8, [UNTRACED] * 8, [0] * 8] for (i, j, _), z in zip(cs, (300.0, hb, hb, hd))]
        for k, d, t in ((0, 0, 1), (0, 2, 2), (1, 2, 3), (2, 0, 3)):
            rs[k][3][d], rs[k][4][d] = t, WALKED
        diagonals(rs, cs, {c: r[3] for c, r in zip(cs, rs)}, {c: r[4] for c, r in zip(cs, rs)})
        return rs[0][4][1], rs[0][3][1]
    for what, hb, hd, want in (("stacked drops, the corner 184 u down", 155.0, 116.0, (EDGE, -1)),
                               ("flat", 300.0, 300.0, (WALKED, 3)), ("the corner 153.5 u down", 300.0, 146.5, (WALKED, 3)),
                               ("the corner 153.7 u down", 300.0, 146.3, (EDGE, -1)),
                               ("the corner 18.0 u up", 309.0, 318.0, (WALKED, 3)),
                               ("stacked rises, the corner 19.0 u up", 310.0, 319.0, (EDGE, -1))):
        if square(hb, hd) != want:
            bad.append(f"diagonals: {what} gives {square(hb, hd)}, expected {want}")
    for what, args, want in (("a 147 u drop, no damage", (300.0, 153.0, 0), (WALKED, 0)),
                             ("a 154.5 u drop rounded to 0 damage", (300.0, 145.5, 0), (FALL, 1)),
                             ("a 39-damage fall", (300.0, 100.0, 39), (FALL, 39)), ("a lethal fall", (300.0, 0.0, 100), None)):
        if fall_class(*args) != want:
            bad.append(f"fall_class: {what} gives {fall_class(*args)}, expected {want}")
    # the stage-1 guard (11-08): the stock BOX zones are refused, a patched subclass and no zones pass, and the
    # analysis-only override admits the stock class
    import os
    import glasssteps
    box = glasssteps.BOX_ZONES
    sub = type("PatchedZones", (box,), {})
    for what, obj, refused in (("stock box zones", object.__new__(box), True), ("a patched subclass", object.__new__(sub), False),
                               ("no zones", None, False)):
        try:
            _box_zone_guard(obj)
            got = False
        except SystemExit:
            got = True
        if got != refused:
            bad.append(f"stage-1 guard: {what} {'refused' if got else 'admitted'}")
    os.environ["BNAV_BOX_ZONES_OK"] = "1"
    try:
        _box_zone_guard(object.__new__(box))
    except SystemExit:
        bad.append("stage-1 guard: BNAV_BOX_ZONES_OK=1 did not admit the stock zones")
    finally:
        del os.environ["BNAV_BOX_ZONES_OK"]
    return bad


def main():
    import argparse
    if "--selftest" in sys.argv:
        raise SystemExit(selftest())
    import numpy as np
    from bake import Bake, world_for
    from engine_check import reached_nodes, verdicts
    p = argparse.ArgumentParser(description="Write a saved bake's reached ground as a BNAV v2 unbound floor.")
    p.add_argument("--map", required=True); p.add_argument("--reach", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--pitch2", action="store_true", help="write at twice the bake's pitch (export16), for bots_nav_walk 2")
    p.add_argument("--falls", action="store_true", help="write damaging drops as FALL steps (code 4): botnav c97103a1 and later only")
    p.add_argument("--glass", action="store_true", help="write walks through one breakable pane as GLASS steps (code 5): the glass-steps DLL only")
    p.add_argument("--v3", action="store_true", help="BNAV v3 (optimization 11-05): a pane table after the stamp carries each "
                   "code-5/6 step's full piece index, for maps with panes over 255; a floor with no such step stays v2. "
                   "Only for a DLL whose loader reads v3")
    p.add_argument("--v6", action="store_true", help="the reach was baked without breakable glass (reach.py --glassfree): "
                   "export in that world, a step into a pane's zone being code 5 (optimization 11-05)")
    p.add_argument("--diag-sym", action="store_true", help="tier 1 of bake-oneway-flat (spec): write the uphill "
                   "twin of a diagonal refused only for a corner standing over UP above its lower end (corner_up_reverses)")
    p.add_argument("--stance", action="store_true", help="stage 3 (spec): each WALKED step's stance class "
                   "in its walld byte, 1 stand / 2 crouch / 3 prone (stance_rows); 0 stays 'not recorded'")
    p.add_argument("--engine", nargs=2, action="append", default=[], metavar=("CASE", "RESULTS"),
                   help="an engine_check case and its collected navmeasure folder; repeat for parts")
    p.add_argument("--mode", help="the reach's mode (reach.py --mode): the export judges the same world, and refuses a reach "
                   "baked in another")
    a = p.parse_args()
    import json as _json
    rmode = _json.loads(a.reach.read_text()).get("mode")
    if rmode != a.mode:
        sys.exit(f"REFUSED: the reach was baked in mode {rmode!r} and this export asks {a.mode!r}: one world for both")
    world = world_for(a.map, mode=a.mode)
    zones = None
    if a.v6:
        from glasssteps import Zones, breakable_rows, without_glass
        zones = Zones(world)
        world = without_glass(world, breakable_rows(world)[0])
    bake = Bake(world)
    nodes, free = reached_nodes(bake, a.reach)
    drop, forbid, rows = set(), set(), 0
    for case, results in a.engine:
        d, f, n = verdicts(case, results)
        drop |= d; forbid |= f; rows += n
    write = export16 if a.pitch2 else export
    info = write(bake, set(nodes), a.map, a.out, drop=drop, forbid=forbid, glass_on=a.glass, falls_on=a.falls, zones=zones,
                 v3=a.v3, diag_sym=a.diag_sym, stance=a.stance)
    print(dict(info, reached=len(nodes), free_skipped=free, engine_rows=rows, engine_dropped=len(drop), engine_walls=len(forbid)))


if __name__ == "__main__":
    main()
