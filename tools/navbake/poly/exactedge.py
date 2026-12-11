"""N1d: area borders on the exact floor edges (docs/plans/navmesh-n1d-design.md; spec, stage S2).

B (tools/navbake/n1b_edges.py) writes, for every refused 4-neighbour step of a floor configuration, where the walk is
refused: t along the 8 u step from the cell's centre, bisected to 1/128 u. This module turns those crossings into what
the shared-border builder (polyborders) needs on WALL chains (chains with no area across):

  load_crossings(edges, F)   {(cell, di, dj): t} for the floor's cells (the edges file's level matched within 0.01 u)
  side_offset(t, mode)       how far from its cell's centre a side lies: 8 t, never under TMIN_U (a body that cannot
                             move toward a side at all still holds its centre inside its area: the DLL's rep-centre
                             rule), and in mode "B" never past the cell's square (cell / 2)
  boundaries(F, comps, cross, mode)
                             each component's EXACT BOUNDARY: its cells' squares with every refused side moved to its
                             crossing (S1, measured 11-13: every crossing within 1/64 u of it, every centre inside but
                             the t = 0 cells, which TMIN_U now holds)
  wall_chain(chain, cells_at, cross, cell, mode)
                             a wall chain through its sides' crossings: each full cell side of the chain is replaced by
                             its crossing point; the chain's two ends stay (they meet a shared border or a seam, whose
                             line both sides keep); a slit side (not a full side) keeps its vertices; where two
                             perpendicular sides of ONE cell meet between two straight runs (a room's corner, not a
                             staircase step) the corner of the two exact lines is put back, with its box returned for the
                             room.
Mode "A": the border on the exact edge (up to half a cell past the squares where the engine says a body centre still
reaches). Mode "B": the same, clipped to the squares (the owner's 11-08 letter). The owner chooses by looking (spec); both are built behind the switch."""
import json
import math
from collections import defaultdict

import numpy as np
import shapely
import shapely.geometry as sg

TMIN_U = 0.5
MATCH = 0.01


class Crossings(dict):
    """Selected first observed leaves, retaining source records and pre-fallback wall-chain uses for audit."""

    def __init__(self):
        super().__init__()
        self.records = {}
        self.groups = {}
        self.wall_uses = set()
        self.audit = {}


def _first_leave(rows, key):
    """Validate one complete producer segment. Never skip an invalid first leave to choose a later one."""
    def need(ok, why):
        if not ok:
            raise ValueError(f"exact side {key}: {why}")
    need(bool(rows) and all(all(f in r for f in ("segment", "flip", "of", "floor_returns", "converged")) for r in rows),
         "B-v2 records require complete flip provenance")
    need(all(type(r["segment"]) is int and r["segment"] >= 0 and type(r["flip"]) is int and
             type(r["of"]) is int for r in rows), "invalid segment/flip/count type")
    source = {tuple(float(v) for v in r["level"]) for r in rows}
    need(len(source) == 1, "ambiguous source height/stance")
    segments = {r.get("segment") for r in rows}
    need(len(segments) == 1 and (len(rows) == 1 or None not in segments), "ambiguous source segment")
    if len(rows) > 1:
        need(all("flip" in r and "of" in r for r in rows), "duplicate legacy sides lack flip provenance")
    ordered = sorted(rows, key=lambda r: r.get("flip", 1))
    n = len(ordered)
    need(all(r.get("flip", 1) == k + 1 and r.get("of", 1) == n for k, r in enumerate(ordered)),
         "incomplete or repeated flip numbering")
    previous = -1.0
    for k, r in enumerate(ordered):
        t = float(r["t"])
        need(math.isfinite(t) and 0.0 <= t <= 1.0 and t > previous, "nonfinite/unordered/out-of-range transition")
        need(isinstance(r.get("floor_returns", False), bool) and r.get("floor_returns", False) == bool(k % 2),
             "flips must alternate leave/return starting with leave")
        previous = t
    need(not ordered[-1].get("floor_returns", False), "refused endpoint must end with a leave")
    need(ordered[0].get("converged", False) is True, "first observed leave is not converged")
    return ordered[0], ordered


def load_crossings(edges, F, stance=None, expected_map=None, floor_sha256=None, configs_sha256=()):
    """({(cell, di, dj): first observed connected-leave t}, unmatched records). B samples its predicate and assumes
    P(0); this does not prove all intermediate points pass. Refuse ambiguous source groups rather than keep last flip.
    Optional stance/map/config bindings are supplied by the area writer's verified floor sidecar."""
    ix, iy, z = F["ix"], F["iy"], F["z"]
    at = defaultdict(list)
    for c in range(F["n"]):
        at[(int(ix[c]), int(iy[c]))].append(c)
    cross, off = Crossings(), 0
    with open(edges, encoding="utf-8") as f:
        header = json.loads(f.readline())
        if header.get("schema") != "n1b-edges-v2":
            raise ValueError("exact borders require B-v2 flip provenance")
        if expected_map is not None and header.get("map") != expected_map:
            raise ValueError("exact edges are for a different map")
        if floor_sha256 is not None and header.get("floor_sha256") not in (None, floor_sha256):
            raise ValueError("exact edges name a different floor")
        if configs_sha256 and header.get("b1_check", {}).get("tsv_sha256") not in configs_sha256:
            raise ValueError("exact edges and stance sidecar name different B1 configurations")
        if tuple(header.get("origin", (0.0, 0.0))) != (0.0, 0.0):
            raise ValueError("exact area borders require a zero-origin floor")
        for ln in f:
            r = json.loads(ln)
            (i, j, h, s), (i2, j2) = r["level"], r["neighbour"]
            m = [c for c in at.get((i, j), ()) if abs(float(z[c]) - h) <= MATCH]
            if len(m) != 1:
                off += 1
                continue
            di, dj = i2 - i, j2 - j
            if (di, dj) not in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                raise ValueError("exact edge direction is not one cardinal cell step")
            if stance is not None and {70.0: 1, 50.0: 2, 30.0: 3}.get(float(s)) != int(stance[m[0]]):
                raise ValueError(f"exact side {(m[0], di, dj)}: source stance differs from this floor cell")
            cross.groups.setdefault((m[0], di, dj), []).append(r)
    for key, rows in cross.groups.items():
        first, ordered = _first_leave(rows, key)
        cross[key] = float(first["t"])
        cross.records[key] = first
        cross.groups[key] = ordered
    cross.audit = dict(policy="first-observed-connected-leave", matched_sides=len(cross), unmatched_records=off,
                       duplicate_sides=sum(len(r) > 1 for r in cross.groups.values()),
                       later_records_retained_for_audit=sum(len(r) - 1 for r in cross.groups.values()),
                       stance_bound=stance is not None, map=header.get("map"),
                       configs_sha256=header.get("b1_check", {}).get("tsv_sha256"))
    return cross, off


def side_offset(t, cell, mode):
    d = max(float(t) * cell, TMIN_U)
    return min(d, cell / 2.0) if mode == "B" else d


def wall_side(cross, key):
    """A recorded solid-fit refusal, not a floor-loss/step/slope boundary. 'fit' includes a body-blocking ceiling;
    it is not a claim about a physical vertical wall. Synthetic plain dictionaries already name wall crossings."""
    if key not in cross:
        return False
    if not isinstance(cross, Crossings):
        return True
    r = cross.records[key]
    # fits_mid alone loses the distinction between no support and a blocked body in walk_many: never infer solid
    # from it. wallfit (ii): the engine's own reason does (the record's mid_why, else the side table's)
    if r["cause"] != "fit":
        return False
    if r.get("question") in ("fits at A", "fits at X", "no stance at X", "start solid at X"):
        return True
    if MID_WALLS and r.get("question") == "fits_mid":
        why = r.get("mid_why")
        if why is None and "level" in r:
            why = MID_WHY.get(_mid_key(r))
        if why in MID_BLOCKED:
            MID_USED.add(key)
            return True
    return False


def boundaries(F, comps, cross, mode, cell=None):
    """{component: geometry}: per cell a core box (its square, each refused side pulled to the centre line), then each
    refused side filled out to its exact edge: to the next row's crossing of the same direction in the same component
    (half the quad on each side), or, at a chain's open end, the plain strip over its half row."""
    cell = float(F["cell"] if cell is None else cell)
    half = cell / 2.0
    ix, iy = F["ix"], F["iy"]
    out = {}
    for _rid, cid, cells, _sq in comps:
        cs = [int(c) for c in cells]
        at = {(int(ix[c]), int(iy[c])): c for c in cs}
        parts = []
        for c in cs:
            x, y = float(ix[c]) * cell, float(iy[c]) * cell
            e = 0.0 if wall_side(cross, (c, 1, 0)) else half
            w = 0.0 if wall_side(cross, (c, -1, 0)) else half
            n_ = 0.0 if wall_side(cross, (c, 0, 1)) else half
            s_ = 0.0 if wall_side(cross, (c, 0, -1)) else half
            parts.append(sg.box(x - w, y - s_, x + e, y + n_))
            for di, dj in ((1, 0), (0, 1), (-1, 0), (0, -1)):
                t = cross.get((c, di, dj)) if wall_side(cross, (c, di, dj)) else None
                if t is None:
                    continue
                d = side_offset(t, cell, mode)
                p = (x + di * d, y + dj * d)
                pi, pj = -dj, di
                for sgn in (1, -1):
                    nb = None
                    for ddi in (-1, 0, 1):
                        c2 = at.get((int(ix[c]) + sgn * pi + ddi * di, int(iy[c]) + sgn * pj + ddi * dj))
                        if c2 is not None and wall_side(cross, (c2, di, dj)):
                            x2, y2 = float(ix[c2]) * cell, float(iy[c2]) * cell
                            d2 = side_offset(cross[(c2, di, dj)], cell, mode)
                            q = (x2 + di * d2, y2 + dj * d2)
                            if abs((q[0] - p[0]) * di + (q[1] - p[1]) * dj) <= cell:
                                nb = (x2, y2, q)
                    if nb is not None:
                        x2, y2, q = nb
                        pg = sg.Polygon([(x, y), p, ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2), ((x + x2) / 2, (y + y2) / 2)])
                    else:
                        ox, oy = sgn * pi * half, sgn * pj * half
                        pg = sg.Polygon([(x, y), p, (p[0] + ox, p[1] + oy), (x + ox, y + oy)])
                    if pg.area > 1e-9:
                        parts.append(pg.buffer(0))
        out[cid] = shapely.unary_union(parts).buffer(1e-7).buffer(-1e-7)
    return out


SLIT_FACES = False         # wallfit (spec): a slit face maps to its cell; areafile's wallfit turns it on
SLIT_U = 1.0               # polyconvex.SLIT: how far a slit side is pulled in
CROSSED_SLITS = []         # wallfit (a): slit faces kept at the cell side because the faces would cross
FIT_RUNS = False           # wallfit (d): straight runs fitted to the crossings; areafile's wallfit turns it on
FIT_TOL = 1.0 / 64         # every crossing of a fitted run within this of its line (edge_border's TOL)
FIT_MIN = 3                # crossings in a fitted run
FIT_STATS = {"runs": 0, "sides_dropped": 0}
SHORT_SIDES = False        # fix (ii), spec: in wall_chain, a side SLIT_U short where a slit face meets it maps
                           # to its cell like a full side; areafile's wallfit turns it on
FIT_RINGS = False          # fix (i), spec: a WHOLE-RING wall chain is fitted too, from a break; areafile's wallfit
                           # turns it on
MID_WALLS = False          # wallfit (ii), spec: a 'fits_mid' refusal is a wall when the engine's own mid reason
                           # is a BLOCKED half step (the repo port defaults it off); 'no floor within STEP' stays a ledge
MID_BLOCKED = ("the half step is solid from top + STEP and top + 0.25", "the stance does not fit resting there")
MID_WHY = {}               # (i, j, h, s, i2, j2, segment, flip) -> reason: polygon's side table, for files before mid_why
MID_USED = set()           # the sides a 'fits_mid' record made walls
POOL_ENDS = False          # wallfit (C): a chain end with 1-2 measured crossings lists them for wallends' pooling


def load_mid_why(path):
    """polygon's side table (mid_sidetable.py) into MID_WHY; returns its size."""
    with open(path, encoding="utf-8") as f:
        f.readline()
        for ln in f:
            x = ln.rstrip("\n").split("\t")
            MID_WHY[(int(x[0]), int(x[1]), float(x[2]), float(x[3]), int(x[4]), int(x[5]), int(x[6]), int(x[7]))] = x[9]
    return len(MID_WHY)


def _mid_key(r):
    (i, j, h, s), (i2, j2) = r["level"], r["neighbour"]
    return (int(i), int(j), float(h), float(s), int(i2), int(j2), int(r.get("segment", -1)), int(r.get("flip", -1)))


def _fit_line(pts):
    """(point on line, unit direction, max residual) of the total-least-squares line through pts."""
    a = np.asarray(pts, float)
    c = a.mean(axis=0)
    u, s_, vt = np.linalg.svd(a - c)
    d = vt[0]
    r = np.abs((a - c) @ np.array([-d[1], d[0]]))
    return c, d, float(r.max())


def _fit_stretches(sides, barrier=frozenset()):
    """[(k0, k1, p0, p1)]: maximal stretches of side indices k0..k1 (inclusive) whose crossing sides (3+) fit one line
    within FIT_TOL, with the projections p0, p1 of the first and last crossing onto it. A stretch never holds a side in
    `barrier` (slit faces, moved or kept: a fitted line across a slit cuts its opposite face, Rust (-261.6, -67))."""
    ks = [k for k, s in enumerate(sides) if s is not None]
    out, i = [], 0
    while i < len(ks):
        best = None
        j = i + FIT_MIN - 1
        while j < len(ks):
            if any(b in barrier for b in range(ks[i], ks[j] + 1)):
                break
            c, d, r = _fit_line([sides[k][3] for k in ks[i:j + 1]])
            if r > FIT_TOL:
                break
            # the crossings must advance along the line in chain order: a stretch whose chain turns back (round a
            # 2-cell island's far side, Highrise run 237, 11-16) would drop the component's body
            t = np.array([(np.asarray(sides[k][3]) - c) @ d for k in ks[i:j + 1]])
            if not (np.all(np.diff(t) >= -FIT_TOL) or np.all(np.diff(t) <= FIT_TOL)):
                break
            best = (j, c, d)
            j += 1
        if best is None:
            i += 1
            continue
        j, c, d = best
        p0, p1 = (np.asarray(sides[ks[i]][3]) - c) @ d, (np.asarray(sides[ks[j]][3]) - c) @ d
        out.append((ks[i], ks[j], tuple(c + p0 * d), tuple(c + p1 * d)))
        i = j + 1
    return out


def _side_kind(a, b, cells_at, cell):
    """(side, kind): side as _side returns it, kind 'full' (the square's full side) or 'slit' (a face SLIT_U inside a
    cell side, polyconvex's slit along an unjoined same-component side), or (None, None)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = (dx * dx + dy * dy) ** 0.5
    if L < 1e-9 or (dx != 0 and dy != 0):
        return None, None
    nx, ny = -dy / L, dx / L                         # inward (left of travel)
    mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    if abs(L - cell) <= 1e-6:
        cx, cy = mx + nx * cell / 2, my + ny * cell / 2
        i, j = cx / cell, cy / cell
        if abs(i - round(i)) <= 1e-6 and abs(j - round(j)) <= 1e-6:
            c = cells_at.get((int(round(i)), int(round(j))))
            if c is not None:
                return (c, (cx, cy), (int(round(-nx)), int(round(-ny)))), "full"
    if not SLIT_FACES or not (cell - 2 * SLIT_U - 1e-6 <= L <= cell + 1e-6):
        return None, None
    px, py = mx + nx * (cell / 2 - SLIT_U), my + ny * (cell / 2 - SLIT_U)   # the centre's perpendicular coordinate
    if nx == 0:                                      # a horizontal face: the cell column from the face's midpoint
        i, j = round(mx / cell), py / cell
    else:
        i, j = px / cell, round(my / cell)
    if abs(i - round(i)) > 1e-6 or abs(j - round(j)) > 1e-6:
        return None, None
    i, j = int(round(i)), int(round(j))
    cx, cy = i * cell, j * cell
    lo = min(a[0], b[0]) if nx == 0 else min(a[1], b[1])
    hi = max(a[0], b[0]) if nx == 0 else max(a[1], b[1])
    cc = cx if nx == 0 else cy
    if lo < cc - cell / 2 - 1e-6 or hi > cc + cell / 2 + 1e-6:
        return None, None                            # the face must lie within its cell's side
    c = cells_at.get((i, j))
    return ((c, (cx, cy), (int(round(-nx)), int(round(-ny)))), "slit") if c is not None else (None, None)


def _short_side(a, b, cells_at, cell):
    """fix (ii): the cell whose edge line holds the side a -> b (area on the left) when the side is SLIT_U short of the
    full side at one end (a slit face meets it there: Highrise runs 205, 229) and reaches the cell's corner at the other:
    (cell, its centre, the outward step), as _side gives a full side; else None."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = (dx * dx + dy * dy) ** 0.5
    if (dx != 0 and dy != 0) or abs(L - (cell - SLIT_U)) > 1e-6:
        return None
    nx, ny = -dy / L, dx / L                         # inward (left of travel)
    cx, cy = a[0] + nx * cell / 2, a[1] + ny * cell / 2
    along = (a[0], b[0]) if nx == 0 else (a[1], b[1])
    lo, hi = min(along), max(along)
    k = round((lo + hi) / 2 / cell)
    half = cell / 2
    if not ((abs(lo - (k * cell - half)) <= 1e-6 and abs(hi - (k * cell + half - SLIT_U)) <= 1e-6) or
            (abs(lo - (k * cell - half + SLIT_U)) <= 1e-6 and abs(hi - (k * cell + half)) <= 1e-6)):
        return None
    i, j = (k, cy / cell) if nx == 0 else (cx / cell, k)
    if abs(i - round(i)) > 1e-6 or abs(j - round(j)) > 1e-6:
        return None
    i, j = int(round(i)), int(round(j))
    c = cells_at.get((i, j))
    return (c, (i * cell, j * cell), (int(round(-nx)), int(round(-ny)))) if c is not None else None


def _side(a, b, cells_at, cell):
    """The component cell whose square has the edge a -> b as a FULL side, the area on the left: (cell, its centre,
    the outward step (di, dj)), or None (no cell of the component there). With SLIT_FACES (wallfit 11-16) a slit
    face, SLIT_U inside a cell side, maps to that cell too (_side_kind says which)."""
    return _side_kind(a, b, cells_at, cell)[0]


def wall_chain(chain, cells_at, cross, cell, mode, room=None, end_runs=None, fixed_spans=None, limit=None):
    """(the chain through its sides' crossings, [corner boxes]): see the module docstring. A CLOSED chain (a ring that is
    all wall) runs through its crossings only, closed on the first. Between two perpendicular sides of one cell the
    corner of their two exact lines is put back when it lies in `room` (the exact boundary: a lone cell's rectangle, a
    room's corner), or when both runs go on straight (its box is returned for the room); on a diagonal staircase the
    corner lies outside the exact boundary and the line stays straight."""
    n = len(chain)
    if n < 2:
        return list(chain), []
    closed = n > 3 and chain[0] == chain[-1]
    sides, slit_k = [], set()
    for k in range(n - 1):
        s, kind_ = _side_kind(chain[k], chain[k + 1], cells_at, cell)
        if s is None and SHORT_SIDES:
            s = _short_side(chain[k], chain[k + 1], cells_at, cell)
            kind_ = "short" if s is not None else kind_
        if kind_ == "slit":
            slit_k.add(k)
        if s is not None and kind_ == "slit" and wall_side(cross, (s[0], s[2][0], s[2][1])):
            c_, (cx_, cy_), (di_, dj_) = s
            d_c = side_offset(cross[(c_, di_, dj_)], cell, mode)
            v_ = cells_at.get((int(round(cx_ / cell)) + di_, int(round(cy_ / cell)) + dj_))
            d_v = (side_offset(cross[(v_, -di_, -dj_)], cell, mode) if v_ is not None and wall_side(cross, (v_, -di_, -dj_))
                   else cell / 2 - SLIT_U)
            width_ = cell - d_c - d_v
            if width_ < 2 * SLIT_U - 1e-9:
                CROSSED_SLITS.append(((cx_, cy_), (di_, dj_), round(width_, 3), (cx_ + di_ * d_c, cy_ + dj_ * d_c)))
                s = None
        if s is not None and wall_side(cross, (s[0], s[2][0], s[2][1])):
            if isinstance(cross, Crossings):
                cross.wall_uses.add((s[0], s[2][0], s[2][1]))
            c, (cx, cy), (di, dj) = s
            d = side_offset(cross[(c, di, dj)], cell, mode)
            measured = abs(d - float(cross[(c, di, dj)]) * cell) <= 1e-9
            sides.append((c, (cx, cy), (di, dj), (cx + di * d, cy + dj * d), measured))
        else:
            sides.append(None)
    if closed and any(x is None for x in sides):
        closed = False                   # a closed chain with a side of no crossing keeps its cell vertices
    ring_fit = FIT_RUNS and FIT_RINGS and n > 3 and chain[0] == chain[-1]
    if ring_fit:
        # fix (i), spec: a whole ring (an island or hole the walls close; Highrise's split rings) starts at a
        # break, never at polyborders' smallest vertex, which cut a straight run of crossings (run 237's 2-cell islands
        # kept that raw corner past the wall; runs 7, 201, 241's walled-in rings were never fitted): at the first side
        # with no crossing, else between the two crossings whose spanning triples both fit worst
        m_ = n - 1
        if not closed:
            r_ = next(k for k in range(m_) if sides[k] is None)
        else:
            def _res(k):
                return _fit_line([sides[(k + d) % m_][3] for d in (0, 1, 2)])[2]
            r_ = max(range(m_), key=lambda k: min(_res(k - 2), _res(k - 1)))
        if r_:
            chain = list(chain[r_:]) + list(chain[1:r_ + 1])
            sides = sides[r_:] + sides[:r_]
            slit_k = {(k - r_) % m_ for k in slit_k}
    if end_runs is not None and not closed:
        for end, seq in ((0, sides), (-1, list(reversed(sides)))):
            if len(seq) >= 3 and all(s is not None and s[4] for s in seq[:3]):
                end_runs[end] = [s[3] for s in seq[:3]]
            if POOL_ENDS:
                pre = []
                for s in seq[:3]:
                    if s is None or not s[4]:
                        break
                    pre.append(s[3])
                if 1 <= len(pre) < 3:
                    end_runs[("pool", end)] = pre
    stretch, in_stretch = {}, set()
    if FIT_RUNS and (not closed or ring_fit):
        for k0, k1, p0, p1 in _fit_stretches(sides, barrier=slit_k):
            stretch[k0] = (k1, p0, p1)
            in_stretch.update(range(k0, k1 + 1))
            FIT_STATS["runs"] += 1
            FIT_STATS["sides_dropped"] += (k1 - k0 - 1)
    if fixed_spans is not None:
        # a non-fit side inside a fitted run is replaced by the run's line on purpose: not an immutable span
        fixed_spans.extend((tuple(chain[k]), tuple(chain[k + 1])) for k, s in enumerate(sides)
                           if s is None and k not in in_stretch)
    inroom = None if room is None else room.buffer(1.0 / 64)
    out, boxes = ([] if closed else [chain[0]]), []

    def add(p):
        if not out or out[-1] != p:
            out.append(p)
    m = n - 1
    skip_to = -1
    for k in range(m):
        if k <= skip_to:
            continue
        if k in stretch:
            k1, p0, p1 = stretch[k]
            add(p0)
            add(p1)
            skip_to = k1
            continue
        s = sides[k]
        if s is None:
            add(chain[k])
            add(chain[k + 1])
            continue
        add(s[3])
        kn = (k + 1) % m if closed else k + 1
        nxt = sides[kn] if kn < m else None
        if nxt is not None and nxt[0] == s[0] and s[2][0] * nxt[2][0] + s[2][1] * nxt[2][1] == 0:
            q = (s[3][0], nxt[3][1]) if s[2][0] != 0 else (nxt[3][0], s[3][1])
            prev = sides[(k - 1) % m] if (closed or k >= 1) else None
            after = sides[(k + 2) % m] if (closed or k + 2 < m) else None
            straight_in = (not closed and k == 0) or (prev is not None and prev[2] == s[2])
            straight_out = (not closed and k + 2 >= m) or (after is not None and after[2] == nxt[2])
            if straight_in and straight_out and (limit is None or limit.covers(sg.Point(q))):
                add(q)
                cx, cy = s[1]
                boxes.append(sg.box(min(cx, q[0]), min(cy, q[1]), max(cx, q[0]), max(cy, q[1])))
            elif inroom is not None and inroom.covers(sg.Point(q)):
                add(q)
    if closed:
        out.append(out[0])
    else:
        add(chain[-1])
    return out, boxes


def selftest():
    """A made floor: a 6 x 6 block of cells, its east side refused at t = 0.75 on every row (a straight wall 2 u past
    the squares), its north side at t = 0.25 (2 u inside), one cell refused at t = 0: the boundary holds every centre
    (the t = 0 one by TMIN_U), every crossing lies on it in mode A; in mode B the east wall sits on the squares; the
    wall chain of the east side runs through its crossings and keeps its ends. The wallfit cases switch their own
    switches on and restore them."""
    global FIT_RUNS, MID_WALLS
    cell = 8.0
    cells = [(i, j) for i in range(6) for j in range(6)]
    F = dict(cell=cell, n=len(cells), ix=np.array([c[0] for c in cells]), iy=np.array([c[1] for c in cells]))
    idx = {c: k for k, c in enumerate(cells)}
    cross = {}
    for j in range(6):
        cross[(idx[(5, j)], 1, 0)] = 0.75
    for i in range(6):
        cross[(idx[(i, 5)], 0, 1)] = 0.25
    cross[(idx[(0, 0)], -1, 0)] = 0.0
    comps = [(0, "c", list(range(len(cells))), None)]
    ok = True
    for mode, east in (("A", 5 * cell + 6.0), ("B", 5 * cell + 4.0)):
        R = boundaries(F, comps, cross, mode)["c"]
        inside = all(R.buffer(1e-6).covers(sg.Point(i * cell, j * cell)) for i, j in cells)
        on = all(R.boundary.distance(sg.Point(5 * cell + side_offset(0.75, cell, mode), j * cell)) <= 1 / 64
                 for j in range(6))
        xmax = R.bounds[2]
        ok &= inside and on and abs(xmax - east) < 1e-6
        print(f"exactedge selftest mode {mode}: centres inside {inside}; east crossings on the boundary {on}; east "
              f"edge at x {xmax:.3f} (want {east:.3f})")
    cells_at = {c: idx[c] for c in cells}
    chain = [(5 * cell + 4.0, -4.0 + cell * j) for j in range(7)]          # the east side, going north (area left)
    got, _b = wall_chain(chain, cells_at, cross, cell, "A")
    want = [chain[0]] + [(5 * cell + 6.0, cell * j) for j in range(6)] + [chain[-1]]
    if FIT_RUNS:     # wallfit (d): the six collinear crossings are one fitted segment, the same line without its
        same = sg.LineString(got).hausdorff_distance(sg.LineString(want)) <= 1e-9   # interior vertices
        want = [want[0], want[1], want[-2], want[-1]]
        ok &= same
        got = [p if len(got) != len(want) or max(abs(p[0] - w[0]), abs(p[1] - w[1])) > 1e-9 else w
               for p, w in zip(got, want)] if len(got) == len(want) else got   # the fit's SVD float noise
    ok &= got == want
    print(f"exactedge selftest wall_chain: {got == want} ({len(got)} points): {'PASS' if ok else 'FAIL'}")
    if not FIT_RUNS:                    # the same case with the fitted runs on: one segment, the same line
        FIT_RUNS = True
        try:
            gf, _b = wall_chain(chain, cells_at, cross, cell, "A")
        finally:
            FIT_RUNS = False
        line_eq = sg.LineString(gf).hausdorff_distance(sg.LineString(want)) <= 1e-9
        ends = len(gf) == 4 and all(max(abs(p[0] - w[0]), abs(p[1] - w[1])) <= 1e-9
                                    for p, w in zip(gf, [want[0], want[1], want[-2], want[-1]]))
        ok &= line_eq and ends
        print(f"exactedge selftest wall_chain, fitted runs on: {len(gf)} points, the same line {line_eq}: "
              f"{'PASS' if line_eq and ends else 'FAIL'}")
    # A gap followed by a return must not move the connected boundary to the final leave. A bad FIRST leave
    # cannot be repaired by filtering it out, and incomplete/ambiguous groups must not become valid geometry.
    rows = [dict(level=[0, 0, 0, 70], neighbour=[1, 0], segment=0, flip=k + 1, of=3,
                 t=t, floor_returns=bool(k % 2), converged=True) for k, t in enumerate((0.1, 0.3, 0.8))]
    first, _all = _first_leave(rows, (0, 1, 0))
    assert first["t"] == 0.1 and len(_all) == 3
    from copy import deepcopy
    bad = []
    b = deepcopy(rows); b[0]["converged"] = False; bad.append(b)
    bad.append(deepcopy(rows[1:]))
    b = deepcopy(rows); b[1]["segment"] = 1; bad.append(b)
    b = deepcopy(rows); b[1]["level"][3] = 50; bad.append(b)
    b = deepcopy(rows); b[1]["t"] = 0.05; bad.append(b)
    b = deepcopy(rows); b[1]["floor_returns"] = False; bad.append(b)
    b = deepcopy(rows[:1]); b[0]["of"] = 1; del b[0]["segment"]; bad.append(b)
    for b in bad:
        try:
            _first_leave(b, (0, 1, 0))
        except ValueError:
            continue
        raise AssertionError(f"bad flip group accepted: {b}")
    print(f"exactedge selection: first leave 0.1 retained over later 0.8; {len(bad)} invalid groups refused")
    import tempfile
    from pathlib import Path
    with tempfile.TemporaryDirectory(prefix="n1d-first-leave-") as td:
        p = Path(td) / "edges.jsonl"
        header = dict(schema="n1b-edges-v2", map="test", b1_check=dict(tsv_sha256="cfg"))
        p.write_text("\n".join(json.dumps(r) for r in [header] + rows) + "\n", encoding="utf8")
        one = dict(cell=8.0, n=1, ix=np.array([0]), iy=np.array([0]), z=np.array([0.0]))
        selected, off = load_crossings(p, one, stance=[1], expected_map="test", configs_sha256=("cfg",))
        assert selected[(0, 1, 0)] == 0.1 and off == 0 and len(selected.groups[(0, 1, 0)]) == 3
        for kw in (dict(stance=[2], expected_map="test", configs_sha256=("cfg",)),
                   dict(stance=[1], expected_map="other", configs_sha256=("cfg",)),
                   dict(stance=[1], expected_map="test", configs_sha256=("other",))):
            try:
                load_crossings(p, one, **kw)
            except ValueError:
                continue
            raise AssertionError(f"wrong provenance accepted: {kw}")
    print("exactedge file binding: first leave loaded; wrong stance, map and config provenance refused")
    # A floor-loss edge is kept at its cell side, even when the builder has no neighbouring component.
    ledge = Crossings()
    ledge[(0, 1, 0)] = 0.75
    ledge.records[(0, 1, 0)] = dict(cause="edge")
    plain_chain = [(4.0, -4.0), (4.0, 4.0)]
    kept, _boxes = wall_chain(plain_chain, {(0, 0): 0}, ledge, 8.0, "A")
    assert kept == plain_chain and not ledge.wall_uses
    ledge.records[(0, 1, 0)]["cause"] = "fit"
    ledge.records[(0, 1, 0)]["question"] = "fits_mid"
    held, _boxes = wall_chain(plain_chain, {(0, 0): 0}, ledge, 8.0, "A")
    assert held == plain_chain and not ledge.wall_uses
    # wallfit (ii), both ways: the engine's mid reason decides; no floor stays a ledge, a blocked half step is a wall
    _mw, MID_WALLS = MID_WALLS, True
    ledge.records[(0, 1, 0)]["mid_why"] = "no floor within STEP of both ends"
    held2, _boxes = wall_chain(plain_chain, {(0, 0): 0}, ledge, 8.0, "A")
    assert held2 == plain_chain and not ledge.wall_uses
    ledge.records[(0, 1, 0)]["mid_why"] = "the half step is solid from top + STEP and top + 0.25"
    moved2, _boxes = wall_chain(plain_chain, {(0, 0): 0}, ledge, 8.0, "A")
    assert moved2 == [(4.0, -4.0), (6.0, 0.0), (4.0, 4.0)] and ledge.wall_uses == {(0, 1, 0)}
    MID_WALLS, ledge.wall_uses = False, set()
    off2, _boxes = wall_chain(plain_chain, {(0, 0): 0}, ledge, 8.0, "A")
    assert off2 == plain_chain and not ledge.wall_uses
    MID_WALLS = _mw
    del ledge.records[(0, 1, 0)]["mid_why"]
    print("exactedge mid reason: no floor held, blocked moved, switch off held")
    # spec: a fitted stretch's crossings advance along its line in chain order. Both ways: three collinear
    # crossings in order fit as one stretch; the same three met in a wrap-around order (Highrise's 2-cell island: two
    # south sides, then the west side after the east and north sides) do not
    mk = lambda p: (0, (0.0, 0.0), (0, 0), p, True)  # noqa: E731
    line = [(-2392.0, 8892.63), (-2384.0, 8888.87), (-2376.0, 8885.11)]
    assert _fit_stretches([mk(p) for p in line]) == [(0, 2, *(_fit_stretches([mk(p) for p in line])[0][2:]))]
    island = [mk((-2392.0, 8892.6328)), mk((-2384.0, 8888.8728)), None, None, None, mk((-2399.19, 8896.0))]
    assert _fit_stretches(island) == [], _fit_stretches(island)
    print("exactedge fitted runs: crossings in order fit; a wrap-around (2-cell island) is refused")
    # fix (i), spec, both ways: a 2-cell island (cells (0,0), (1,0)) whose diagonal wall y = -x/2 - 3 crosses
    # its west side at (-6, 0) and its two south sides at (0, -3), (8, -7): three collinear crossings across the ring's
    # start (its smallest vertex (-4, -4), past that wall). ON: one stretch, the corner gone; OFF: the corner kept. The
    # same island with its east and north sides crossed too (a closed ring): ON fits the three, OFF does not.
    global FIT_RINGS
    _fr, _fi = FIT_RUNS, FIT_RINGS
    isl_cells = {(0, 0): 0, (1, 0): 1}
    isl = [(-4.0, -4.0), (4.0, -4.0), (12.0, -4.0), (12.0, 4.0), (4.0, 4.0), (-4.0, 4.0), (-4.0, -4.0)]
    isl_x = {(0, -1, 0): 0.75, (0, 0, -1): 0.375, (1, 0, -1): 0.875}
    isl_all = {**isl_x, (1, 1, 0): 0.5, (1, 0, 1): 0.5, (0, 0, 1): 0.5}
    res = {}
    try:
        for on in (True, False):
            FIT_RUNS, FIT_RINGS = True, on
            res[("demoted", on)] = wall_chain(isl, isl_cells, isl_x, 8.0, "A")[0]
            res[("closed", on)] = wall_chain(isl, isl_cells, isl_all, 8.0, "A")[0]
    finally:
        FIT_RUNS, FIT_RINGS = _fr, _fi

    def _has(pts, q):
        return any(math.dist(p, q) <= 1e-6 for p in pts)
    don, doff, con, coff = (res[("demoted", True)], res[("demoted", False)], res[("closed", True)],
                            res[("closed", False)])
    d_ok = (not _has(don, (-4.0, -4.0)) and not _has(don, (0.0, -3.0)) and _has(don, (-6.0, 0.0)) and
            _has(don, (8.0, -7.0)) and don[0] == don[-1] and len(don) == 7 and _has(doff, (-4.0, -4.0)) and
            _has(doff, (0.0, -3.0)) and len(doff) == 9)
    c_ok = (not _has(con, (0.0, -3.0)) and _has(con, (-6.0, 0.0)) and _has(con, (8.0, -7.0)) and con[0] == con[-1] and
            _has(coff, (0.0, -3.0)) and coff[0] == coff[-1])
    ok &= d_ok and c_ok
    print(f"exactedge whole-ring fit (fix (i)): demoted island (its start (-4, -4), a lone raw vertex between two "
          f"crossings, is NOT a start: the ring starts at its first side with no crossing) ON {len(don)} points, corner "
          f"gone; OFF {len(doff)} points, corner kept: {'PASS' if d_ok else 'FAIL'}; closed island ON fits the run "
          f"across its start, OFF keeps its crossing: {'PASS' if c_ok else 'FAIL'}")
    ledge.records[(0, 1, 0)]["question"] = "fits at X"
    moved, _boxes = wall_chain(plain_chain, {(0, 0): 0}, ledge, 8.0, "A")
    assert moved == [(4.0, -4.0), (6.0, 0.0), (4.0, 4.0)] and ledge.wall_uses == {(0, 1, 0)}
    print("exactedge boundary kinds: floor-loss keeps cell border; solid-fit crossing moves wall")
    # fix (ii), spec, both ways: cell (0, 0)'s east side from the slit row y -3 (-4 + SLIT_U) to its corner
    # (4, 4), 7 u long, its crossing at t 0.25 (x 2): ON the side maps to the cell and its crossing replaces it; OFF it
    # keeps its raw vertices. A 7 u side off the cell's edge line, and one centred on the side (short at both ends), are
    # not short sides either way.
    global SHORT_SIDES
    _ss = SHORT_SIDES
    sh_chain = [(4.0, -3.0), (4.0, 4.0)]
    sh_x = {(0, 1, 0): 0.25}
    try:
        SHORT_SIDES = True
        sh_on = wall_chain(sh_chain, {(0, 0): 0}, sh_x, 8.0, "A")[0]
        sh_off_line = wall_chain([(3.0, -3.0), (3.0, 4.0)], {(0, 0): 0}, sh_x, 8.0, "A")[0]
        sh_centred = wall_chain([(4.0, -3.5), (4.0, 3.5)], {(0, 0): 0}, sh_x, 8.0, "A")[0]
        SHORT_SIDES = False
        sh_off = wall_chain(sh_chain, {(0, 0): 0}, sh_x, 8.0, "A")[0]
    finally:
        SHORT_SIDES = _ss
    sh_ok = (sh_on == [(4.0, -3.0), (2.0, 0.0), (4.0, 4.0)] and sh_off == sh_chain and
             sh_off_line == [(3.0, -3.0), (3.0, 4.0)] and sh_centred == [(4.0, -3.5), (4.0, 3.5)])
    ok &= sh_ok
    print(f"exactedge slit-shortened side (fix (ii)): ON {sh_on}, OFF {sh_off}; off its edge line and centred kept: "
          f"{'PASS' if sh_ok else 'FAIL'}")
    # Format-protection and mode-B clipping are output offsets, not observed wall-line samples.
    three_cells = {(0, j): j for j in range(3)}
    three_chain = [(4.0, -4.0 + j * 8) for j in range(4)]
    for t, mode in ((0.0, "A"), (0.75, "B")):
        er = {}
        wall_chain(three_chain, three_cells, {(j, 1, 0): t for j in range(3)}, 8.0, mode, end_runs=er)
        assert not er, (t, mode, er)
    er = {}
    wall_chain(three_chain, three_cells, {(j, 1, 0): 0.75 for j in range(3)}, 8.0, "A", end_runs=er)
    assert set(er) == {0, -1}
    print("exactedge endpoint runs: observed points accepted; protected/clipped offsets refused")
    return ok


if __name__ == "__main__":
    import sys
    sys.exit(0 if selftest() else 1)
