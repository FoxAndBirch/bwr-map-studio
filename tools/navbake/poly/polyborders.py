"""Shared-border simplification for the convex walking areas (Recast style; spec, the owner's sawtooth: "wouldnt
it make much more sense to have a straight line here than model the squares perfectly?").

polyconvex.build_convex(borders="own") simplifies each component's outline on its own within 2 u: on 8 u cells a
diagonal wall keeps its whole-cell stair steps, and two touching components each keep their own version of the border
between them. borders="shared" uses this module, which simplifies every border ONCE and gives both sides the same line:

  1. the outlines: each component's union of cell squares (with polyconvex's slits along unjoined edges), its rings
     densified at every cell corner, so a border two components share is the same run of unit edges in both rings;
  2. borders: each ring cut into chains where what lies across it changes: another component of the same region, or one
     of another region that a walked join crosses to (seam_edges: regions overlap in plan, so a seam between two is
     walked across), or nothing (a wall, an edge, a slit, another level). A chain two components share is simplified
     once, in one orientation, and the other side takes it reversed: no gap, no overlap, by construction;
  3. the simplification: from each kept vertex, the farthest later vertex whose shortcut is allowed (_reach), where a
     shortcut is allowed only if (the owner's rule, memory owner-convex-borders-stay-inside-cells-2026-11-08, and his
     ruling 11-10, ALLOW HALF A CELL)
       - it stays INSIDE the floor: inside the component's own outline for a wall, inside the two components' outlines
         for a shared border (never outward past the cells), and
       - for a WALL (area against no floor): every cell centre it cuts off lies within half a cell (cell/2, 4 u) of the
         new line. On a k:1 staircase (k >= 2) staying inside forces the line through the inner corners, and that line
         cuts the centre of the first cell of every step (3/4 of it at 2:1), so the 11-08 reading (no centre cut at
         all) left every non-45-degree wall stepped at any width. A cut-off cell stays in its area by the cell table
         (Q1 unchanged); its centre lies at most half a cell outside the polygon.
       - for a SHARED border: no centre cut at all (11-08): a centre cut there would land inside the neighbour's area.
       - for a wall, it touches no other line of its component: the other chains' final lines (shared and seam chains
         are simplified FIRST) and its own chain's edges outside the span it replaces. Every ring stays valid by
         construction; before 11-10 a crossing dropped the whole component back to raw cells.
     A 45-degree wall of cells becomes ONE edge through its inner corners; the outer cells' centres sit on it. A ring
     that collapses (under half its raw area, or fewer than three points) reverts its wall chains one at a time,
     largest cut first, and keeps its whole raw outline only when that is not enough.

Measured 11-08/09 on Rust's and Highrise's final floors (staircases(): corners of cell staircases along diagonal walls on
the walkable border): raw cells 750 / 1,945, own borders 503 / 1,079, shared borders 2 / 23; 0 cells in no area, 0 join
breaks, 0 area corners outside the floor; reach and route length as the own build.

simplify_outlines(outlines, centres, region_of, cell, joined) -> ({component: geometry}, report); seam_edges(F, comps);
staircases(geoms) -> (stair corners, staircase corners). Pure geometry. Navmesh venv (numpy, shapely).
Usage: polyborders.py selftest"""
from collections import defaultdict

import numpy as np
import shapely
from shapely.geometry import LineString, Point, Polygon
from shapely.strtree import STRtree

EPS = 1e-6
FALLBACKS = []                     # wallfit gate: (component, validity reason) of every whole-component fallback
SPLIT_OTHER_LEVEL_WALLS = False    # wallfit 11-16 (1): a wall face on a seam to another level; areafile's wallfit
SPLIT_REACH_MAX = 4.0              # maximum reach bound: half a cell over the other level's floor
SPLIT_SAME_REGION_WALLS = False    # wallfit (B), spec: a same-region shared edge with a wall side on BOTH sides is
                                   # a wall with two faces, not a seam (no walk crosses it) (the repo port: off)
SAME_SPLIT_MIN = 1.0 / 64          # its faces at their crossings only this far apart or more; nearer or crossing, the
                                   # shared cell-side line stays (the obstacle rule)
SAME_SPLIT, SAME_KEPT = {}, {}     # (comp, a, b) -> (component across, face gap): split / kept shared
LAST_SLIDE = []                    # wallends.slide's accepted transactions of the last build (pooled ones printed)
ONE_SIDED_WALLS = False            # wallfit (B'), spec: a one-sided wall on a same-region edge takes its crossing
ONE_SIDED_GAP_MAX = 4.0            # ... when the gap it leaves is at most this (and at least SAME_SPLIT_MIN): no overlap
JOIN_GUARD = True                  # wallfit r9: a same-region edge a walk crosses stays shared ((B) and (B'))
ONE_SIDED, JOIN_KEPT = {}, {}      # (comp, a, b) -> (other, gap or None): split one-sided / kept for a walked join


def _wallfit_on():
    """Any wall-fit switch on (areafile's wallfit sets them all): the wallfit checks and prints run only then."""
    import exactedge as _e
    import wallends as _w
    return bool(SPLIT_OTHER_LEVEL_WALLS or SPLIT_SAME_REGION_WALLS or ONE_SIDED_WALLS or _e.SLIT_FACES or _e.FIT_RUNS
                or _e.MID_WALLS or _w.POOL_JUNCTIONS)
EXACT_TOL = 0.5                    # approved N1d exact-wall simplification, inside test (2)'s 1 u


def _rings(geom):
    """(polygon index, ring index, closed coordinate list) of every ring of a Polygon / MultiPolygon."""
    # every outer ring counter-clockwise and every hole clockwise, so a border two components share is the same
    # unit edge, once in each direction
    polys = [shapely.geometry.polygon.orient(g, 1.0) for g in getattr(geom, "geoms", [geom]) if g.geom_type == "Polygon"]
    out = []
    for pi, pg in enumerate(polys):
        if pg.geom_type != "Polygon" or pg.is_empty:
            continue
        out.append((pi, 0, [tuple(map(float, c)) for c in pg.exterior.coords]))
        for ri, hole in enumerate(pg.interiors, 1):
            out.append((pi, ri, [tuple(map(float, c)) for c in hole.coords]))
    return out


def _densify(ring, step):
    """Insert a vertex at every multiple of `step` (offset step/2, the cell corners) along each axis-parallel edge, so
    two rings sharing a border share every vertex on it."""
    pts = ring[:-1]
    out = []
    for k, a in enumerate(pts):
        b = pts[(k + 1) % len(pts)]
        out.append(a)
        if a[0] == b[0] and a[1] != b[1]:
            lo, hi = sorted((a[1], b[1]))
            cuts = [y for y in _lattice(lo, hi, step) if lo < y < hi]
            out += [(a[0], y) for y in (cuts if b[1] > a[1] else cuts[::-1])]
        elif a[1] == b[1] and a[0] != b[0]:
            lo, hi = sorted((a[0], b[0]))
            cuts = [x for x in _lattice(lo, hi, step) if lo < x < hi]
            out += [(x, a[1]) for x in (cuts if b[0] > a[0] else cuts[::-1])]
    return out


def _lattice(lo, hi, step):
    import math
    k = math.ceil((lo - step / 2) / step)
    v = k * step + step / 2
    while v < hi:
        yield v
        v += step


def _perp(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = (ax * ax + ay * ay) ** 0.5
    if L < EPS:
        return ((p[0] - a[0]) ** 2 + (p[1] - a[1]) ** 2) ** 0.5
    return abs((p[0] - a[0]) * ay - (p[1] - a[1]) * ax) / L


class _Checker:
    """Is the shortcut a -> b of chain[i..j] allowed? Inside `room`; a protected centre cut to the other side only
    within `half` of the shortcut (0: never, the 11-08 rule; cell/2 for a wall, the owner's half a cell, 11-10); and,
    with `block` = (STRtree, lines, tags), touching no line whose tag is not ("self", m) for an edge m inside i..j-1;
    and, with `depth` (a seam, the owner 11-11), every point of the shortcut within `depth` of chain[i..j]: an area
    reaches at most that far over the other level's squares. `chain_depth` (exact walls only) instead analytically
    bounds every old vertex's distance to the finite shortcut, retaining a narrow spur between reverse samples."""

    def __init__(self, room, centres, half=0.0, block=None, protect=None, depth=None, chain_depth=None, fixed_edges=(),
                 _prepared_room=None, _centre_arrays=None):
        if _prepared_room is not None:
            self.room = _prepared_room
        else:
            self.room = room.buffer(EPS)
            shapely.prepare(self.room)
        self.centres = centres
        self.half = float(half)
        self.block = block
        self.protect = protect or set()
        if _centre_arrays is not None:
            self._cx, self._cy, self._prot = _centre_arrays
        elif centres:
            xy = shapely.get_coordinates(centres)
            self._cx = np.ascontiguousarray(xy[:, 0], dtype=np.float64)
            self._cy = np.ascontiguousarray(xy[:, 1], dtype=np.float64)
            self._prot = (np.fromiter(((float(x), float(y)) in self.protect for x, y in zip(self._cx, self._cy)),
                                      dtype=bool, count=len(centres)) if self.protect else None)
        else:
            self._cx = self._cy = self._prot = None
        self.depth = None if depth is None else float(depth)
        self.chain_depth = None if chain_depth is None else float(chain_depth)
        self.fixed_edges = frozenset(fixed_edges)

    def _chain_near(self, seg, chain, i, j):
        """Every old vertex within chain_depth of the finite shortcut. Distance to a convex segment is convex along
        each old edge, so its vertices bound the whole replaced polyline; a narrow spur cannot hide between samples.
        This is exact-wall-only; the existing seam depth rule is unchanged."""
        (x0, y0), (x1, y1) = seg.coords
        dx, dy = x1 - x0, y1 - y0
        d2 = dx * dx + dy * dy
        limit2 = (self.chain_depth + 1e-9) ** 2
        for x, y in chain[i + 1:j]:
            t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / d2)) if d2 else 0.0
            if (x - x0 - t * dx) ** 2 + (y - y0 - t * dy) ** 2 > limit2:
                return False
        return True

    def _deep(self, seg, chain, i, j):
        """The farthest the shortcut lies from the chain it replaces (sampled every 0.5 u; both ends lie on it)."""
        (x0, y0), (x1, y1) = seg.coords
        k = max(2, int(seg.length / 0.5) + 1)
        pts = shapely.points([(x0 + (x1 - x0) * t / k, y0 + (y1 - y0) * t / k) for t in range(k + 1)])
        return float(shapely.distance(LineString(chain[i:j + 1]), pts).max())

    def _clear(self, seg, i, j):
        (x0, y0), (x1, y1) = seg.coords
        L = seg.length
        if L < 1e-4:
            return True
        t = 1e-5 / L
        s2 = LineString([(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t), (x1 - (x1 - x0) * t, y1 - (y1 - y0) * t)])
        tree, lines, tags = self.block
        for k in tree.query(s2):
            tag = tags[int(k)]
            if tag[0] == "self" and i <= tag[1] < j:
                continue
            if lines[int(k)].intersects(s2):
                return False
        return True

    def ok(self, chain, i, j):
        a, b = chain[i], chain[j]
        seg = LineString([a, b])
        if not self.room.covers(seg):
            return False
        if self.block is not None and not self._clear(seg, i, j):
            return False
        # Non-fit spans stay at their cell geometry even when an adjacent fitted wall allows 0.5 u simplification.
        # Collinear redundant vertices may disappear; the finite raw segment itself may not move.
        for k in range(i, j):
            if k in self.fixed_edges and (seg.distance(Point(chain[k])) > 1e-9 or
                                         seg.distance(Point(chain[k + 1])) > 1e-9):
                return False
        if self.chain_depth is not None and j - i >= 2 and not self._chain_near(seg, chain, i, j):
            return False
        if self.depth is not None and j - i >= 2 and self._deep(seg, chain, i, j) > self.depth + 1e-9:
            return False
        if j - i < 2 or self._cx is None:
            return True
        # Fast vectorized bbox + half-allowance prefilter: avoids constructing Polygon/make_valid/buffer on >90% of calls
        sub = chain[i:j + 1]
        xs = [p[0] for p in sub]
        ys = [p[1] for p in sub]
        xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)
        if xmax - xmin < 1e-6 or ymax - ymin < 1e-6:
            return True
        mask = (self._cx > xmin) & (self._cx < xmax) & (self._cy > ymin) & (self._cy < ymax)
        if not mask.any():
            return True
        idx = np.flatnonzero(mask)
        if self.half > 0.0:
            px, py = self._cx[idx], self._cy[idx]
            dx, dy = b[0] - a[0], b[1] - a[1]
            d2_seg = dx * dx + dy * dy
            if d2_seg > 0.0:
                t = np.clip(((px - a[0]) * dx + (py - a[1]) * dy) / d2_seg, 0.0, 1.0)
                dist2 = (px - (a[0] + t * dx)) ** 2 + (py - (a[1] + t * dy)) ** 2
            else:
                dist2 = (px - a[0]) ** 2 + (py - a[1]) ** 2
            within = dist2 <= (self.half + 1e-9) ** 2
            if self._prot is not None:
                within &= ~self._prot[idx]
            idx = idx[~within]
            if idx.size == 0:
                return True
        cut = shapely.make_valid(Polygon(sub + [a]))
        if cut.is_empty or cut.area < EPS:
            return True
        if cut.geom_type == "GeometryCollection":
            p2d = [g for g in cut.geoms if g.geom_type in ("Polygon", "MultiPolygon") and g.area >= EPS]
            if not p2d:
                return True
            cut = shapely.unary_union(p2d)
        shapely.prepare(cut)
        bnd = cut.boundary
        for k in idx:
            p = self.centres[int(k)]
            if cut.contains(p) and bnd.distance(p) > 1e-4:
                return False
        return True


def _corners(chain):
    """The chain's own corners: both ends and every vertex where it turns, so its cell edges stay exactly where they
    are and only collinear points go (a seam between two levels, below)."""
    if len(chain) <= 2:
        return list(chain)
    out = [chain[0]]
    for m in range(1, len(chain) - 1):
        a, b, c = chain[m - 1], chain[m], chain[m + 1]
        if (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) != 0:
            out.append(b)
    out.append(chain[-1])
    return out


def _reach(chain, check, window=12):
    """Greedy farthest reach: from each kept vertex, the farthest later vertex whose shortcut is allowed (giving up
    after `window` refusals in a row). On a staircase the allowed shortcuts run through its inner corners, so this
    keeps far fewer vertices than splitting at the farthest point, which tends to pick the outer corners. A closed
    ring is first split at its farthest vertex, so no shortcut ever joins a vertex to itself."""
    n = len(chain)
    if n <= 2:
        return list(range(n))
    spans = [(0, n - 1)]
    if chain[0] == chain[-1] and n > 3:
        far = max(range(1, n - 1), key=lambda m: ((chain[m][0] - chain[0][0]) ** 2 + (chain[m][1] - chain[0][1]) ** 2, -m))
        spans = [(0, far), (far, n - 1)]
    keep = [0]
    for lo, hi in spans:
        i = lo
        while i < hi:
            best, misses, j = i + 1, 0, i + 2
            while j <= hi:
                if check.ok(chain, i, j):
                    best, misses = j, 0
                else:
                    misses += 1
                    if misses > window:
                        break
                j += 1
            keep.append(best)
            i = best
    return keep


def _wallfit_checks(chains, final, outlines, exact_walls, split_edges, cell, report):
    """wallfit (2) the 4 u check per split chain and (3) the slit check per wall chain with slit faces; printed."""
    import numpy as np
    import exactedge as _ee
    breaches, reach_max, n_split = [], 0.0, 0
    for key, cl in chains.items():
        comp = key[0]
        for ci, (pts, other) in enumerate(cl):
            if other is not None or (key, ci) not in final:
                continue
            sp = [split_edges[(comp, pts[k], pts[k + 1])] for k in range(len(pts) - 1)
                  if (comp, pts[k], pts[k + 1]) in split_edges]
            if sp:
                n_split += 1
                line = LineString(final[(key, ci)])
                own = outlines[comp]
                floor = shapely.union_all([outlines[o] for o in set(sp)])
                worst, at = 0.0, None
                for t in np.arange(0.0, line.length + 0.25, 0.5):
                    q = line.interpolate(min(t, line.length))
                    if own.covers(q) or not floor.covers(q):
                        continue
                    r = own.distance(q)
                    if r > worst:
                        worst, at = r, (round(q.x, 3), round(q.y, 3))
                    if r > SPLIT_REACH_MAX + 1e-6:
                        breaches.append((comp, sorted(set(sp), key=str)[:3], round(r, 3), (round(q.x, 3), round(q.y, 3))))
                reach_max = max(reach_max, worst)
                print(f"wallfit split chain {key} #{ci}: {len(sp)} split edges over {sorted(set(sp), key=str)[:3]}; max reach "
                      f"{worst:.3f} u{' at ' + str(at) if at else ''}")
            ex = exact_walls.get(comp)
            if ex is None:
                continue
            faces = []
            for k in range(len(pts) - 1):
                side, kind = _ee._side_kind(pts[k], pts[k + 1], ex["cells_at"], cell)
                if kind == "slit" and _ee.wall_side(ex["cross"], (side[0], side[2][0], side[2][1])):
                    faces.append(side)
            if not faces:
                continue
            fl = LineString(final[(key, ci)])
            widths, off = [], 0.0
            for c, (cx, cy), (di, dj) in faces:
                d_c = _ee.side_offset(ex["cross"][(c, di, dj)], cell, ex["mode"])
                p_c = (cx + di * d_c, cy + dj * d_c)
                off = max(off, fl.distance(Point(p_c)))
                v = ex["cells_at"].get((int(round(cx / cell)) + di, int(round(cy / cell)) + dj))
                if v is not None and _ee.wall_side(ex["cross"], (v, -di, -dj)):
                    d_v = _ee.side_offset(ex["cross"][(v, -di, -dj)], cell, ex["mode"])
                else:
                    d_v = cell / 2 - _ee.SLIT_U
                widths.append(cell - d_c - d_v)
            report["wallfit_slit_chains"] += 1
            report["wallfit_slit_faces"] += len(faces)
            print(f"wallfit slit chain {key} #{ci}: {len(faces)} slit faces; width min {min(widths):.3f} max "
                  f"{max(widths):.3f} u{' (FACES CROSS)' if min(widths) < 0 else ''}; final line within "
                  f"{off:.3f} u of its face crossings")
    report["wallfit_split_chains"] = n_split
    report["wallfit_split_edges"] = len(split_edges)
    report["wallfit_reach_max_milli_u"] = int(round(reach_max * 1000))
    report["wallfit_breaches"] = len(breaches)
    print(f"wallfit: {len(split_edges)} split edges in {n_split} chains; max reach over the other level {reach_max:.3f} u "
          f"(bound {SPLIT_REACH_MAX}); BREACHES {len(breaches)}")
    for b in breaches[:50]:
        print(f"wallfit BREACH: component {b[0]} over {b[1]}: {b[2]} u at {b[3]}")


def simplify_outlines(outlines, centres, region_of, cell=8.0, joined=None, half=None, protect=None, twoway=None,
                      exact_walls=None, _slide_blocked=frozenset(), _slide_round=0,
                      drop_half=0.0, cliff_dz=None, z_acc=None):
    """outlines: {component: Polygon|MultiPolygon} (unions of cell squares, slits cut); centres: {component: [Point]};
    region_of: {component: region}; joined: {frozenset of a unit edge's two ends: [(component, component), ...]}, the
    unit edges a walked join crosses between two components; half: the most a cell centre a WALL shortcut cuts off may
    lie from it (default cell/2, the owner's ruling 11-10; 0 is the 11-08 rule); protect: (x, y) centres no wall shortcut
    may cut off at all (polyconvex's second pass, where a piece would hold only trimmed-off cells). Returns
    ({component: geometry}, report).
    A border is shared with the component across it when that component is in the same region, or when a walked join
    crosses it (regions overlap in plan, so a seam between two regions is walked across: simplified as two walls, each
    side cut inward on its own and the funnel crossed a gap between the areas, 11-08).
    exact_walls (N1d, spec): {component: dict(room, cells_at, cross, mode)} from exactedge: each WALL chain of such a
    component runs through its sides' crossings (exactedge.wall_chain) and its shortcuts stay inside the component's
    exact boundary (room, with the corner boxes, 1/64 u of slack) instead of its cell outline. Shared borders and seams
    are unchanged."""
    comps = list(outlines)
    rings = {}                      # (comp, poly index, ring index) -> densified open vertex list
    for k in comps:
        for pi, ri, r in _rings(outlines[k]):
            rings[(k, pi, ri)] = _densify(r, cell)
    # which components' rings hold each directed unit edge (regions overlap in plan, so there can be several)
    owner = defaultdict(list)
    for key, pts in rings.items():
        for m, a in enumerate(pts):
            owner[(a, pts[(m + 1) % len(pts)])].append(key[0])

    split_edges = {}                # wallfit (1): (comp, a, b) -> the other-level component across
    SAME_SPLIT.clear()
    SAME_KEPT.clear()
    ONE_SIDED.clear()
    JOIN_KEPT.clear()

    def _wall_here(comp, a, b):
        ex = exact_walls.get(comp) if exact_walls else None
        if ex is None:
            return False
        import exactedge as _ee
        s_ = _ee._side(a, b, ex["cells_at"], cell)
        return s_ is not None and _ee.wall_side(ex["cross"], (s_[0], s_[2][0], s_[2][1]))

    def _wall_width(comp, o, a, b):
        """wallfit (B): the gap between the two faces on unit edge (a, b) of comp (o's (b, a)) when BOTH sides are
        wall sides, each face at its own crossing; else None."""
        exa = exact_walls.get(comp) if exact_walls else None
        exo = exact_walls.get(o) if exact_walls else None
        if exa is None or exo is None:
            return None
        import exactedge as _ee
        sa, so = _ee._side(a, b, exa["cells_at"], cell), _ee._side(b, a, exo["cells_at"], cell)
        if sa is None or so is None or (so[2][0], so[2][1]) != (-sa[2][0], -sa[2][1]):
            return None
        ka, ko = (sa[0], sa[2][0], sa[2][1]), (so[0], so[2][0], so[2][1])
        if not (_ee.wall_side(exa["cross"], ka) and _ee.wall_side(exo["cross"], ko)):
            return None
        return (cell - _ee.side_offset(exa["cross"][ka], cell, exa["mode"])
                - _ee.side_offset(exo["cross"][ko], cell, exo["mode"]))

    def _one_sided(comp, o, a, b):
        """wallfit (B'): the wall side's face offset d from its cell centre when exactly ONE side of unit edge (a, b)
        is a wall side; else None."""
        exa = exact_walls.get(comp) if exact_walls else None
        exo = exact_walls.get(o) if exact_walls else None
        if exa is None or exo is None:
            return None
        import exactedge as _ee
        sa, so = _ee._side(a, b, exa["cells_at"], cell), _ee._side(b, a, exo["cells_at"], cell)
        if sa is None or so is None or (so[2][0], so[2][1]) != (-sa[2][0], -sa[2][1]):
            return None
        ka, ko = (sa[0], sa[2][0], sa[2][1]), (so[0], so[2][0], so[2][1])
        wa, wo = _ee.wall_side(exa["cross"], ka), _ee.wall_side(exo["cross"], ko)
        if wa == wo:
            return None
        ex_, k_ = (exa, ka) if wa else (exo, ko)
        return _ee.side_offset(ex_["cross"][k_], cell, ex_["mode"])

    def _edge_z(comp, o, e):
        if z_acc is None:
            return None, 0.0
        lo, hi = (comp, o) if str(comp) < str(o) else (o, comp)
        zlo = z_acc.get((lo, hi, e, lo))
        zhi = z_acc.get((lo, hi, e, hi))
        if zlo and zhi:
            mlo, mhi = sum(zlo) / len(zlo), sum(zhi) / len(zhi)
            return (lo if mlo >= mhi else hi), abs(mlo - mhi)
        return None, 0.0

    def _is_cliff(comp, o, e):
        if cliff_dz is None or z_acc is None:
            return False
        if twoway is not None and e in twoway:
            return False
        _u, dz = _edge_z(comp, o, e)
        return dz > cliff_dz

    def across(comp, a, b):
        cands = [o for o in owner.get((b, a), ()) if o != comp]
        e_key = frozenset((a, b))
        for o in cands:
            if region_of.get(o) == region_of.get(comp):
                if _is_cliff(comp, o, e_key):
                    report["cliff_edges_decoupled"] += 1
                    continue
                if not (SPLIT_SAME_REGION_WALLS or ONE_SIDED_WALLS):
                    return o
                # a walk crossing the edge keeps it shared: splitting it would lose its portal (r9)
                if JOIN_GUARD and any(set(pr) == {comp, o} for pr in (joined or {}).get(e_key, ())):
                    if _wall_width(comp, o, a, b) is not None or _one_sided(comp, o, a, b) is not None:
                        JOIN_KEPT[(comp, a, b)] = (o, None)
                    return o
                if SPLIT_SAME_REGION_WALLS:
                    w_ = _wall_width(comp, o, a, b)
                    if w_ is not None:
                        if w_ >= SAME_SPLIT_MIN:
                            SAME_SPLIT[(comp, a, b)] = (o, w_)
                            return None
                        SAME_KEPT[(comp, a, b)] = (o, w_)
                        return o
                if ONE_SIDED_WALLS:
                    d_ = _one_sided(comp, o, a, b)
                    if d_ is not None:
                        gap_ = cell / 2.0 - d_
                        if SAME_SPLIT_MIN <= gap_ <= ONE_SIDED_GAP_MAX:
                            ONE_SIDED[(comp, a, b)] = (o, gap_)
                            return None
                return o
        for pair in (joined or {}).get(e_key, ()):
            if comp in pair:
                o = pair[0] if pair[1] == comp else pair[1]
                if o in cands:
                    if _is_cliff(comp, o, e_key):
                        report["cliff_edges_decoupled"] += 1
                        continue
                    if SPLIT_OTHER_LEVEL_WALLS and _wall_here(comp, a, b):
                        split_edges[(comp, a, b)] = o
                        return None
                    return o
        return None
    half = cell / 2.0 if half is None else float(half)
    shared_out, report = {}, defaultdict(int)
    # pass 1: label each edge by what lies across (the component owning the reverse edge, same region only, or a
    # walked join's component; else None, a wall) and cut every ring into chains where the label changes; a ring of
    # one label is one closed chain from its smallest vertex
    chains = {}                     # ring key -> [(chain points, other)]
    for key, pts in rings.items():
        comp = key[0]
        n = len(pts)
        lab = [across(comp, pts[m], pts[(m + 1) % n]) for m in range(n)]
        starts = [m for m in range(n) if lab[m] != lab[m - 1]]
        closed_single = not starts
        if closed_single:
            starts = [min(range(n), key=lambda m: pts[m])]
        cl = []
        for s_i, s in enumerate(starts):
            e = starts[(s_i + 1) % len(starts)] if not closed_single else s + n
            idx = [(s + t) % n for t in range(((e - s) % n) or n)] + [e % n]
            cl.append(([pts[t] for t in idx], lab[s]))
        chains[key] = cl
    # pass 2: shared and seam chains, each once per pair, both sides the same line
    final = {}                      # (ring key, chain index) -> its simplified points
    seam_exact = {}                 # canon -> a bounded seam's exact cell edges, where it moved (its fallback)
    canon_of = {}                   # (ring key, chain index) -> canon, for every chain with something across
    ring_keys = defaultdict(list)   # component -> its ring keys (a seam's block reads both components' lines)
    for key in chains:
        ring_keys[key[0]].append(key)

    def _canon(comp, other, chain):
        lo, hi = (comp, other) if str(comp) < str(other) else (other, comp)
        return (lo, hi, tuple(chain) if comp == lo else tuple(reversed(chain)))

    def _pick_upper(lo, hi, c):
        if z_acc is None:
            return lo, 0.0
        zlo, zhi = [], []
        for m in range(len(c) - 1):
            e = frozenset((c[m], c[m + 1]))
            zlo.extend(z_acc.get((lo, hi, e, lo), ()))
            zhi.extend(z_acc.get((lo, hi, e, hi), ()))
        if zlo and zhi:
            mlo, mhi = sum(zlo) / len(zlo), sum(zhi) / len(zhi)
            return (lo if mlo >= mhi else hi), abs(mlo - mhi)
        return lo, 0.0

    # Precompute prepared outlines, centre arrays, and chain LineStrings once per build
    protect_set = protect or set()
    prep_outlines = {}
    centre_arrays = {}
    for k_ in comps:
        rb = outlines[k_].buffer(EPS)
        shapely.prepare(rb)
        prep_outlines[k_] = rb
        cs_ = centres.get(k_, [])
        if cs_:
            xy_ = shapely.get_coordinates(cs_)
            cx_ = np.ascontiguousarray(xy_[:, 0], dtype=np.float64)
            cy_ = np.ascontiguousarray(xy_[:, 1], dtype=np.float64)
            pr_ = (np.fromiter(((float(x), float(y)) in protect_set for x, y in zip(cx_, cy_)),
                               dtype=bool, count=len(cs_)) if protect_set else None)
            centre_arrays[k_] = (cx_, cy_, pr_)
        else:
            centre_arrays[k_] = (None, None, None)

    pair_centre_cache = {}

    def _pair_centres(lo, hi):
        key_p = (lo, hi)
        got_p = pair_centre_cache.get(key_p)
        if got_p is not None:
            return got_p
        c_list = list(centres.get(lo, [])) + list(centres.get(hi, []))
        ax, ay, ap = centre_arrays[lo]
        bx, by, bp = centre_arrays[hi]
        if ax is None:
            arr = (bx, by, bp)
        elif bx is None:
            arr = (ax, ay, ap)
        else:
            arr = (np.concatenate([ax, bx]), np.concatenate([ay, by]),
                   None if (ap is None and bp is None) else np.concatenate([
                       ap if ap is not None else np.zeros(len(ax), dtype=bool),
                       bp if bp is not None else np.zeros(len(bx), dtype=bool)]))
        pair_centre_cache[key_p] = (c_list, arr)
        return c_list, arr

    raw_lines = {}
    for k2, cl2 in chains.items():
        for cj, (ch2, _o2) in enumerate(cl2):
            if len(ch2) >= 2:
                raw_lines[(k2, cj)] = LineString(ch2)
    fin_lines = {}

    def _build_seam_block(lo, hi, c, canon):
        lines, tags = [], []
        for m in range(len(c) - 1):
            lines.append(LineString([c[m], c[m + 1]]))
            tags.append(("self", m))
        for k2 in ring_keys[lo] + ring_keys[hi]:
            for cj, (ch2, o2) in enumerate(chains[k2]):
                if o2 is not None and _canon(k2[0], o2, ch2) == canon:
                    continue
                ln = fin_lines.get((k2, cj), raw_lines.get((k2, cj)))
                if ln is not None:
                    lines.append(ln)
                    tags.append(("other", cj))
        return (STRtree(lines), lines, tags)

    for key, cl in chains.items():
        comp = key[0]
        for ci, (chain, other) in enumerate(cl):
            if other is None:
                continue
            lo, hi = (comp, other) if str(comp) < str(other) else (other, comp)
            # keyed by the pair too: regions overlap in plan, so two pairs can hold the same coordinates
            canon = (lo, hi, tuple(chain) if comp == lo else tuple(reversed(chain)))
            canon_of[(key, ci)] = canon
            if region_of.get(other) != region_of.get(comp):
                report["seam_edges"] += len(chain) - 1
            if canon not in shared_out and region_of.get(lo) != region_of.get(hi):
                # a SEAM between two levels (a walked join across two regions): either side's squares are the
                # wrong level for the other, so a shortcut into the upper squares puts the lower area under an
                # object, and into the lower ones puts the upper area out over air. BOUNDED (half a
                # cell as for walls): simplified once for both sides, every point of the line within `half` of the
                # cell edges and every centre it cuts, of either side, within `half` of it; touching no other line
                # of either component. half 0: it keeps its cell edges (11-09).
                c = list(canon[2])
                exact = _corners(c)
                # only a STEP seam (crossed both ways) is bounded; a walk-off drop (one way) keeps its cell edges
                # unless v1 upper-cell-bounded drop smoothing (drop_half > 0) is enabled
                step = twoway is None or all(frozenset((c[m], c[m + 1])) in twoway for m in range(len(c) - 1))
                if half > 0.0 and step:
                    room = shapely.union(outlines[lo], outlines[hi])
                    pc_list, pc_arr = _pair_centres(lo, hi)
                    check = _Checker(room, pc_list, half=half,
                                     block=_build_seam_block(lo, hi, c, canon), protect=protect, depth=half,
                                     _centre_arrays=pc_arr)
                    kept = _reach(c, check)
                    shared_out[canon] = [c[t] for t in kept]
                    if shared_out[canon] != exact:
                        seam_exact[canon] = exact
                    report["seam_chains_bounded"] += 1
                elif drop_half > 0.0 and not step:
                    upper, dz_drop = _pick_upper(lo, hi, c)
                    if cliff_dz is None or dz_drop <= cliff_dz:
                        pc_list, pc_arr = _pair_centres(lo, hi)
                        check = _Checker(outlines[upper], pc_list,
                                         half=drop_half, block=_build_seam_block(lo, hi, c, canon),
                                         protect=protect, depth=drop_half, _prepared_room=prep_outlines[upper],
                                         _centre_arrays=pc_arr)
                        kept = _reach(c, check)
                        shared_out[canon] = [c[t] for t in kept]
                        if shared_out[canon] != exact:
                            seam_exact[canon] = exact
                        report["seam_chains_drop_smoothed"] += 1
                    else:
                        shared_out[canon] = exact
                        report["seam_chains_cliff_exact"] += 1
                else:
                    if not step:
                        report["seam_chains_drop_exact"] += 1
                    shared_out[canon] = exact
                    report["seam_chains_exact"] += 1
            elif canon not in shared_out:
                c = list(canon[2])
                exact = _corners(c)
                is_joined_edge = joined is not None and any(frozenset((c[m], c[m + 1])) in joined for m in range(len(c) - 1))
                step = twoway is None or not is_joined_edge or all(frozenset((c[m], c[m + 1])) in twoway for m in range(len(c) - 1))
                if drop_half > 0.0 and not step and exact_walls is None:
                    upper, dz_drop = _pick_upper(lo, hi, c)
                    if cliff_dz is None or dz_drop <= cliff_dz:
                        pc_list, pc_arr = _pair_centres(lo, hi)
                        check = _Checker(outlines[upper], pc_list,
                                         half=drop_half, block=_build_seam_block(lo, hi, c, canon),
                                         protect=protect, depth=drop_half, _prepared_room=prep_outlines[upper],
                                         _centre_arrays=pc_arr)
                        kept = _reach(c, check)
                        shared_out[canon] = [c[t] for t in kept]
                        if shared_out[canon] != exact:
                            seam_exact[canon] = exact
                        report["same_region_drop_smoothed"] += 1
                    else:
                        shared_out[canon] = exact
                        report["same_region_cliff_exact"] += 1
                else:
                    room = shapely.union(outlines[lo], outlines[hi])
                    if exact_walls and lo in exact_walls and hi in exact_walls:
                        # N1d: a shared border stays inside both sides' EXACT boundaries too, or it cuts a one-cell piece
                        # diagonally through its centre while the exact wall opposite pulls in (54 one-cell rings on r2)
                        room = shapely.intersection(room, shapely.union(exact_walls[lo]["room"],
                                                                        exact_walls[hi]["room"]).buffer(1.0 / 64))
                        report["shared_chains_exact_room"] += 1
                    pc_list, pc_arr = _pair_centres(lo, hi)
                    check = _Checker(room, pc_list, _centre_arrays=pc_arr)
                    kept = _reach(c, check)
                    shared_out[canon] = [c[t] for t in kept]
                    report["shared_chains"] += 1
            pts_f = shared_out[canon] if comp == lo else list(reversed(shared_out[canon]))
            final[(key, ci)] = pts_f
            if len(pts_f) >= 2:
                fin_lines[(key, ci)] = LineString(pts_f)
    # pass 3: wall chains, each refused any shortcut that touches another line of its own component
    strict = {}                     # (ring key, chain index) -> the same wall chain under the 11-08 reading
    by_comp = defaultdict(list)
    for key in chains:
        by_comp[key[0]].append(key)
    # the exact wall chains first (N1d), so each wall's shortcuts are checked against the other walls' exact lines
    ex_chain, ex_room, ex_runs, ex_fixed = {}, {}, {}, {}
    if exact_walls:
        import exactedge
        for comp, keys in by_comp.items():
            ex = exact_walls.get(comp)
            if ex is None:
                continue
            for key in keys:
                for ci, (chain, other) in enumerate(chains[key]):
                    if other is None:
                        end_runs = {}
                        fixed_spans = []
                        lim_ = (outlines[comp].buffer(SPLIT_REACH_MAX) if any(
                            (comp, chain[m_], chain[m_ + 1]) in split_edges for m_ in range(len(chain) - 1)) else None)
                        ec, boxes = exactedge.wall_chain(chain, ex["cells_at"], ex["cross"], cell, ex["mode"], limit=lim_,
                                                         room=ex["room"], end_runs=end_runs, fixed_spans=fixed_spans)
                        ex_chain[(key, ci)] = ec
                        ex_runs[(key, ci)] = end_runs
                        ex_fixed[(key, ci)] = fixed_spans
                        ex_room[(key, ci)] = shapely.union_all([ex["room"]] + boxes).buffer(EXACT_TOL)
                        report["exact_wall_chains"] += 1
    transactions = []
    if exact_walls and _slide_round < 8:
        import wallends
        transactions, moved = wallends.slide(chains, final, canon_of, shared_out, ex_chain, ex_room, ex_runs, centres,
                                            region_of, cell, _slide_blocked)
        LAST_SLIDE[:] = transactions
        report.update(moved)
    elif exact_walls:
        report["endpoint_refused_fallback_round_limit"] += 1
    strict_spec = {}                # (ring key, chain index) -> lazy inputs for half=0.0 pass 4 fallback
    for comp, keys in by_comp.items():
        cen_c = centres.get(comp, [])
        c_arr = centre_arrays[comp]
        for key in keys:
            for ci, (chain, other) in enumerate(chains[key]):
                if other is not None:
                    continue
                is_ex = (key, ci) in ex_chain
                chain = ex_chain.get((key, ci), chain)
                edge_at = {(tuple(a), tuple(b)): m for m, (a, b) in enumerate(zip(chain, chain[1:]))}
                spans = ex_fixed.get((key, ci), ())
                if any(s not in edge_at for s in spans):
                    raise ValueError("endpoint transaction changed an immutable non-fit span")
                fixed = {edge_at[s] for s in spans}
                has_split = any((comp, chain_orig[m_], chain_orig[m_ + 1]) in split_edges for chain_orig in [chains[key][ci][0]]
                                for m_ in range(len(chain_orig) - 1))
                room_p = None
                if is_ex:
                    room = ex_room[(key, ci)]
                else:
                    room = outlines[comp]
                    if not has_split:
                        room_p = prep_outlines[comp]
                if has_split:
                    # wallfit (c): enforce the same half-cell bound (no shortcut past 4 u over the other level)
                    room = shapely.intersection(room, outlines[comp].buffer(SPLIT_REACH_MAX))
                    report["wallfit_split_rooms_clipped"] += 1
                lines, tags = [], []
                for k2 in keys:
                    for cj, (ch2, _o) in enumerate(chains[k2]):
                        if (k2, cj) == (key, ci):
                            for m in range(len(chain) - 1):
                                lines.append(LineString([chain[m], chain[m + 1]]))
                                tags.append(("self", m))
                        else:
                            ln = fin_lines.get((k2, cj))
                            if ln is None:
                                line = ex_chain.get((k2, cj), ch2)
                                ln = LineString(line) if len(line) >= 2 else None
                            if ln is not None:
                                lines.append(ln)
                                tags.append(("other", cj))
                block = (STRtree(lines), lines, tags)
                # an EXACT wall chain cuts no centre at all: it already lies on the floor's edge, so the half cell (a
                # staircase's allowance) would only cut a one-cell piece's own centre (2 such on Rust r2, 11-13)
                hh = 0.0 if is_ex else half
                chk = _Checker(room, cen_c, half=hh, block=block, protect=protect,
                               chain_depth=EXACT_TOL if is_ex else None, fixed_edges=fixed,
                               _prepared_room=room_p, _centre_arrays=c_arr)
                kept = _reach(chain, chk)
                pts_f = [chain[t] for t in kept]
                final[(key, ci)] = pts_f
                if len(pts_f) >= 2:
                    fin_lines[(key, ci)] = LineString(pts_f)
                if half > 0.0:
                    # Lazy pass-4 fallback: computed only if this ring actually collapses in assemble()
                    strict_spec[(key, ci)] = (chain, room, chk.room, cen_c, c_arr, block, is_ex, fixed)
                report["wall_chains"] += 1

    def _get_strict(k_ci):
        if k_ci in strict:
            return strict[k_ci]
        spec = strict_spec.get(k_ci)
        if spec is None:
            return None
        ch_, rm_, rmp_, cc_, ca_, blk_, is_ex_, fix_ = spec
        kept0 = _reach(ch_, _Checker(rm_, cc_, half=0.0, block=blk_, protect=protect,
                                     chain_depth=EXACT_TOL if is_ex_ else None, fixed_edges=fix_,
                                     _prepared_room=rmp_, _centre_arrays=ca_))
        res = [ch_[t] for t in kept0]
        strict[k_ci] = res
        return res
    if exact_walls and _wallfit_on():
        _wallfit_checks(chains, final, outlines, exact_walls, split_edges, cell, report)

    def assemble():
        """Pass 4 and the rebuild, with the seams as they stand: (result, the round's counts, components that fell
        back to raw cells)."""
        cnt4 = defaultdict(int)
        fell = set()
        # pass 4: each ring from its chains. A ring that collapsed (fewer than three distinct points, or under half its raw
        # area: a one-cell piece whose single centre sits on its square's diagonal could be cut down to that diagonal)
        # steps its wall chains back one at a time, the largest cut first: to the 11-08 reading (no centre cut), then to
        # their cell edges; it keeps its whole raw outline only when none of that is enough
        simplified = {}
        for key, pts in rings.items():
            cl = chains[key]
            outs = [final[(key, ci)] for ci in range(len(cl))]
            # N1d: a ring with exact wall chains is measured against, and steps back to, those chains unsimplified (the
            # exact ring), not its cell outline: an exact wall may lie up to 3.5 u inside the squares, and against the
            # cell area a narrow piece read as collapsed and fell back to its cell staircase (158 rings on Rust r2)
            base = [ex_chain.get((key, ci), cl[ci][0]) for ci in range(len(cl))]
            ex_ring = None
            if any((key, ci) in ex_chain for ci in range(len(cl))):
                er = []
                for seg in base:
                    er += seg[:-1]
                er = list(dict.fromkeys(er))
                if len(er) >= 3 and Polygon(er).is_valid:
                    ex_ring = er
                else:
                    cnt4["exact_ring_invalid"] += 1
                    if len(er) >= 3 and _wallfit_on():
                        print(f"wallfit EXACT RING INVALID {key}: {shapely.is_valid_reason(Polygon(er))}", flush=True)
            ref_area = Polygon(ex_ring).area if ex_ring is not None else Polygon(pts).area

            def collapsed(o):
                ring = []
                for seg in o:
                    ring += seg[:-1]
                distinct = list(dict.fromkeys(ring))
                return ring, len(distinct) < 3 or Polygon(distinct).area < 0.5 * ref_area
            out, bad = collapsed(outs)
            for stage, label in ((strict, "chains_strict"), (None, "chains_reverted")):
                if not bad:
                    break
                walls = [ci for ci, (_c, o) in enumerate(cl) if o is None and len(outs[ci]) < len(base[ci])]
                cut = {ci: abs(Polygon(base[ci] + list(reversed(outs[ci]))).area) for ci in walls}
                for ci in sorted(walls, key=lambda c: -cut[c]):
                    back = base[ci] if stage is None else _get_strict((key, ci))
                    if back is None or back == outs[ci]:
                        continue
                    outs[ci] = back
                    cnt4[label] += 1
                    out, bad = collapsed(outs)
                    if not bad:
                        break
            if bad:
                cnt4["ring_kept"] += 1
                if ex_ring is not None:
                    cnt4["ring_kept_exact"] += 1
                fell.add(key[0])
                out = pts
            simplified[key] = out
        # rebuild each component's geometry from its simplified rings
        result = {}
        for k in comps:
            polys = defaultdict(dict)
            for (c, pi, ri), pts in simplified.items():
                if c == k:
                    polys[pi][ri] = pts
            geoms = []
            for pi, rr in sorted(polys.items()):
                ext = rr.get(0)
                if not ext or len(ext) < 3:
                    continue
                holes = [rr[r] for r in sorted(rr) if r != 0 and len(rr[r]) >= 3]
                geoms.append(Polygon(ext, holes))
            g = shapely.union_all(geoms) if len(geoms) > 1 else (geoms[0] if geoms else Polygon())
            if not g.is_valid or g.is_empty:
                cnt4["fallback_invalid"] += 1
                fell.add(k)
                why = shapely.is_valid_reason(g).split("[")[0].strip() if not g.is_empty else "empty"
                FALLBACKS.append((k, shapely.is_valid_reason(g) if not g.is_empty else "empty"))
                if _wallfit_on():
                    print(f"wallfit COMPONENT FALLBACK {k}: {shapely.is_valid_reason(g) if not g.is_empty else 'empty'}; "
                          f"its outline area {outlines[k].area:.0f} u2", flush=True)
                cnt4["why: " + why] += 1
                g = outlines[k]
            result[k] = g
        return result, cnt4, fell

    # a component that falls back to raw cells keeps every border at its cell edges, so its bounded seams go back to
    # theirs on BOTH sides (the other level's ring then meets it exactly), and the rings are assembled again
    for _round in range(4):
        result, cnt4, fell = assemble()
        back = {cn for cn in seam_exact if shared_out[cn] != seam_exact[cn] and (cn[0] in fell or cn[1] in fell)}
        if not back:
            break
        for cn in back:
            shared_out[cn] = seam_exact[cn]
            report["seam_reverted"] += 1
        for kc, cn in canon_of.items():
            if cn in back:
                final[kc] = shared_out[cn] if kc[0][0] == cn[0] else list(reversed(shared_out[cn]))
    for k, v in cnt4.items():
        report[k] += v
    if transactions:
        # Simplification and fallback depended on moved endpoints. Reject a whole bilateral junction and rebuild
        # from raw outlines, rather than restore coordinates in polygons already simplified using the move.
        rejected = wallends.rejected_after_fallback(transactions, fell)
        if rejected:
            rebuilt, rr = simplify_outlines(outlines, centres, region_of, cell=cell, joined=joined, half=half,
                                            protect=protect, twoway=twoway, exact_walls=exact_walls,
                                            _slide_blocked=_slide_blocked | rejected, _slide_round=_slide_round + 1,
                                            drop_half=drop_half, cliff_dz=cliff_dz, z_acc=z_acc)
            rr["endpoint_fallback_rollbacks"] = rr.get("endpoint_fallback_rollbacks", 0) + len(rejected)
            return rebuilt, rr
    report["seam_chains_moved"] = sum(1 for cn in seam_exact if shared_out[cn] != seam_exact[cn])
    if _wallfit_on():
        _wallfit_print(report, chains, result)
    return result, dict(report)


def _wallfit_print(report, chains, result):
    """The wall-fit build's printed checks (spec): its gate, the fallbacks, the slits kept at the cell side,
    the same-region and one-sided walls with their gaps, the walked-join keeps and the pooled junctions."""
    print("wallfit REPORT", {k: v for k, v in sorted(dict(report).items()) if not k.startswith("wallfit")}, flush=True)
    import exactedge as _ee2
    print(f"wallfit GATE: fallback_invalid {report.get('fallback_invalid', 0)}, seam_reverted "
          f"{report.get('seam_reverted', 0)}; crossed slits kept at the cell side {len(_ee2.CROSSED_SLITS)}; "
          f"fitted runs {_ee2.FIT_STATS}; fits_mid sides made walls {len(_ee2.MID_USED)}",
          flush=True)
    for k_, why_ in FALLBACKS:
        print(f"wallfit GATE FALLBACK: component {k_}: {why_}", flush=True)
    for (cxy, dd, w_, p_) in _ee2.CROSSED_SLITS:
        print(f"wallfit CROSSED SLIT (an obstacle, not a wall): cell centre {cxy} toward {dd}, width {w_} u, "
              f"crossing {tuple(round(v, 2) for v in p_)}", flush=True)
    # wallfit (B): the same-region walls split into two faces, and every same-region pair's overlap (gate: none)
    ws = [w_ for _o, w_ in SAME_SPLIT.values()]
    n_ch = sum(1 for key, cl in chains.items() for (pts, other) in cl if other is None and any(
        (key[0], pts[m], pts[m + 1]) in SAME_SPLIT for m in range(len(pts) - 1)))
    pairs = {tuple(sorted((c_, o_), key=str)) for (c_, _a, _b), (o_, _w) in SAME_SPLIT.items()}
    ov = sorted(((result[c_].intersection(result[o_]).area, c_, o_) for c_, o_ in pairs if c_ in result and o_ in result),
                key=lambda x: -x[0])
    print(f"wallfit SAME-REGION WALLS: {len(SAME_SPLIT)} directed unit edges split (each side counted) in {n_ch} chains; "
          f"face gap min {min(ws) if ws else 0:.3f} max {max(ws) if ws else 0:.3f} u; kept shared (faces under "
          f"{SAME_SPLIT_MIN:g} u apart or crossing) {len(SAME_KEPT)}; component pairs {len(pairs)}, OVERLAPS "
          f"{sum(1 for x in ov if x[0] > 1e-6)} (largest {ov[0][0] if ov else 0:.6f} u2 {ov[0][1:] if ov else ''})",
          flush=True)
    for (c_, a_, b_), (o_, w_) in sorted(SAME_KEPT.items(), key=str):
        print(f"wallfit SAME-REGION KEPT (faces cross: an obstacle): {c_} | {o_} edge {a_}->{b_} gap {w_:.3f} u", flush=True)
    import wallends as _we2
    pooled = [t for t in LAST_SLIDE if t.get("pooled")]
    print(f"wallfit POOLED JUNCTIONS: {len(pooled)} accepted of {len(LAST_SLIDE)} slides; pool refusals "
          f"{dict(_we2.POOL_REFUSED)}", flush=True)
    for t in pooled:
        pl = t["pooled"]
        print(f"wallfit POOLED: at {tuple(round(v, 3) for v in t['p'])} -> {tuple(round(v, 3) for v in t['q'])} "
              f"(moved {pl['moved']:.3f} u); components {pl['sides'][0][0]} ({pl['sides'][0][1]} crossings) | "
              f"{pl['sides'][1][0]} ({pl['sides'][1][1]} crossings); line residual max {pl['residual']:.5f} u", flush=True)
    gs = sorted(g_ for _o, g_ in ONE_SIDED.values())
    print(f"wallfit ONE-SIDED WALLS (B'): {len(ONE_SIDED)} directed unit edges split; gap min {gs[0] if gs else 0:.3f} "
          f"max {gs[-1] if gs else 0:.3f} u; kept shared for a walked join: {len(JOIN_KEPT)}", flush=True)
    for (c_, a_, b_), (o_, g_) in sorted(ONE_SIDED.items(), key=str):
        print(f"wallfit ONE-SIDED GAP: {c_} | {o_} edge {a_}->{b_} gap {g_:.3f} u", flush=True)
    report["wallfit_same_split_edges"] = len(SAME_SPLIT)
    report["wallfit_one_sided_edges"] = len(ONE_SIDED)
    report["wallfit_pooled"] = len(pooled)


def sawtooth(geoms):
    """Outline vertices per 100 u of outline: the owner's sawtooth, as a number (fewer is smoother)."""
    v = length = 0.0
    for g in geoms:
        for pg in getattr(g, "geoms", [g]):
            if pg.geom_type != "Polygon":
                continue
            for r in [pg.exterior, *pg.interiors]:
                c = list(shapely.simplify(LineString(r.coords), 1e-6).coords)
                v += len(c) - 1
                length += r.length
    return 100.0 * v / length if length else 0.0


def seam_edges(F, comps, walked=1):
    """{frozenset of a unit edge's two ends: [(component, component)]}: the cell sides a walked join crosses between two
    4-neighbour cells of different components (either direction), whatever their regions. comps: [(region, component,
    cells, squares)] as polyconvex builds them."""
    ix, iy, to, code, cell = F["ix"], F["iy"], F["to"], F["code"], F["cell"]
    comp_of = {}
    for _r, cid, cells, _s in comps:
        for c in cells:
            comp_of[int(c)] = cid
    out = defaultdict(set)
    h = cell / 2.0
    for c, a in comp_of.items():
        x, y = float(ix[c]) * cell, float(iy[c]) * cell
        for d in range(8):
            v = int(to[c, d])
            if v < 0 or code[c, d] != walked:
                continue
            dx, dy = int(ix[v]) - int(ix[c]), int(iy[v]) - int(iy[c])
            if abs(dx) + abs(dy) != 1:
                continue
            b = comp_of.get(v)
            if b is None or b == a:
                continue
            if dx:
                e = frozenset(((x + dx * h, y - h), (x + dx * h, y + h)))
            else:
                e = frozenset(((x - h, y + dy * h), (x + h, y + dy * h)))
            out[e].add((a, b) if str(a) < str(b) else (b, a))
    return {e: sorted(p) for e, p in out.items()}


def seam_twoway(F, comps, walked=1):
    """The unit edges (frozensets of their two ends, as seam_edges keys them) that walked joins cross BOTH ways between
    two 4-neighbour cells of different components: a step seam. One way only is a walk-off drop."""
    ix, iy, to, code, cell = F["ix"], F["iy"], F["to"], F["code"], F["cell"]
    comp_of = {}
    for _r, cid, cells, _s in comps:
        for c in cells:
            comp_of[int(c)] = cid
    dirs = defaultdict(set)
    h = cell / 2.0
    for c, a in comp_of.items():
        x, y = float(ix[c]) * cell, float(iy[c]) * cell
        for d in range(8):
            v = int(to[c, d])
            if v < 0 or code[c, d] != walked:
                continue
            dx, dy = int(ix[v]) - int(ix[c]), int(iy[v]) - int(iy[c])
            if abs(dx) + abs(dy) != 1:
                continue
            b = comp_of.get(v)
            if b is None or b == a:
                continue
            e = (frozenset(((x + dx * h, y - h), (x + dx * h, y + h))) if dx else
                 frozenset(((x - h, y + dy * h), (x + h, y + dy * h))))
            dirs[e].add((a, b))
    return {e for e, ds in dirs.items() if any((b, a) in ds for a, b in ds)}


def seam_z_info(F, comps, walked=1):
    """For each unit seam edge between two components (lo, hi), collect per-side cell Z values from walked 4-neighbour
    joins (and same-region adjacent cells) so v1 drop/cliff smoothing knows which side is UPPER and the exact |dz|."""
    ix, iy, z, to, code, cell = F["ix"], F["iy"], F["z"], F["to"], F["code"], float(F["cell"])
    comp_of = {}
    region_cells = defaultdict(dict)
    for rid, cid, cells, _s in comps:
        for c in cells:
            c = int(c)
            comp_of[c] = cid
            region_cells[rid][(int(ix[c]), int(iy[c]))] = c
    z_acc = defaultdict(list)
    h = cell / 2.0
    for c, a in comp_of.items():
        x, y = float(ix[c]) * cell, float(iy[c]) * cell
        for d in range(8):
            v = int(to[c, d])
            if v < 0 or code[c, d] != walked:
                continue
            dx, dy = int(ix[v]) - int(ix[c]), int(iy[v]) - int(iy[c])
            if abs(dx) + abs(dy) != 1:
                continue
            b = comp_of.get(v)
            if b is None or b == a:
                continue
            e = (frozenset(((x + dx * h, y - h), (x + dx * h, y + h))) if dx else
                 frozenset(((x - h, y + dy * h), (x + h, y + dy * h))))
            lo, hi = (a, b) if str(a) < str(b) else (b, a)
            z_acc[(lo, hi, e, a)].append(float(z[c]))
            z_acc[(lo, hi, e, b)].append(float(z[v]))
    # Also record adjacent same-region unwalked vertical cliffs so they never merge across > cliff_dz
    for rid, at in region_cells.items():
        for (gx, gy), c in at.items():
            a = comp_of[c]
            x, y = float(gx) * cell, float(gy) * cell
            for dx, dy in ((1, 0), (0, 1)):
                v = at.get((gx + dx, gy + dy))
                if v is None:
                    continue
                b = comp_of[v]
                if b == a:
                    continue
                e = (frozenset(((x + dx * h, y - h), (x + dx * h, y + h))) if dx else
                     frozenset(((x - h, y + dy * h), (x + h, y + dy * h))))
                lo, hi = (a, b) if str(a) < str(b) else (b, a)
                if (lo, hi, e, a) not in z_acc:
                    z_acc[(lo, hi, e, a)].append(float(z[c]))
                    z_acc[(lo, hi, e, b)].append(float(z[v]))
    return z_acc


def staircases(geoms):
    """(stair corners, staircase corners) on the rings of the given geometries (collinear points dropped first). A stair
    corner joins two axis-parallel edges each 3-8.5 u long (slit edges under 3 u left out); a one-cell notch or bump
    has these too, and the owner's rule keeps those. A STAIRCASE corner is a stair corner beside another that turns the
    other way: a cell staircase along a diagonal wall, the owner's sawtooth. Count it on the walkable border (each
    region's union of areas), not on the area pieces, whose own small corners follow the piece count."""
    corners = diagonal = 0
    for g in geoms:
        for pgn in getattr(g, "geoms", [g]):
            if pgn.geom_type != "Polygon":
                continue
            for r in [pgn.exterior, *pgn.interiors]:
                c = list(shapely.simplify(LineString(r.coords), 1e-6).coords)[:-1]
                m = len(c)
                if m < 4:
                    continue
                edges = [(c[(k + 1) % m][0] - c[k][0], c[(k + 1) % m][1] - c[k][1]) for k in range(m)]
                short = [(e[0] == 0 or e[1] == 0) and 3.0 <= abs(e[0]) + abs(e[1]) <= 8.5 for e in edges]
                turn = [1 if (edges[k - 1][0] * edges[k][1] - edges[k - 1][1] * edges[k][0]) > 0 else -1 for k in range(m)]
                stair = [short[k - 1] and short[k] for k in range(m)]
                corners += sum(stair)
                for k in range(m):
                    if stair[k] and ((stair[k - 1] and turn[k - 1] != turn[k]) or
                                     (stair[(k + 1) % m] and turn[(k + 1) % m] != turn[k])):
                        diagonal += 1
    return corners, diagonal


def selftest():
    """Synthetic, no floor: (1) a 45-degree staircase wall of 8 u cells becomes straight (its staircase corners go to
    0) with every cell centre within half a cell of its outline (inside or on it under the 11-08 reading, half 0) and the
    outline inside the cells; (5) a 2:1 staircase wall, which has no straight line under the 11-08 reading (the control),
    becomes one edge under half a cell; (6) a narrow 2:1 strip, which half a cell would cut under half its area, steps
    back to the 11-08 reading and never to raw cells; (2) two components
    sharing a stepped border get the SAME simplified line, so their union has no gap and they do not overlap; (3) the
    control: staircases() counts the unsimplified staircase, so the count can fail; (4) two LEVELS meeting at a stepped
    seam (two regions, a walked join across every cell side between them) each stay inside their own squares, with no
    gap and no overlap, and the control: the same pair as one region is cut straight, out of its own squares."""
    from shapely.geometry import box
    cell = 8.0
    # (1) a triangle of cells under the diagonal y = x: cell (i, j) for j <= i, i in 0..7
    cells = [(i, j) for i in range(8) for j in range(8) if j <= i]
    sq = [box(i * cell - 4, j * cell - 4, i * cell + 4, j * cell + 4) for i, j in cells]
    raw = shapely.unary_union(sq)
    pts = [Point(i * cell, j * cell) for i, j in cells]
    simple, rep = simplify_outlines({"t": raw}, {"t": pts}, {"t": 0}, cell=cell)
    s = simple["t"]
    _c0, stair0 = staircases([raw])
    _c1, stair1 = staircases([s])
    near = max(s.distance(p) for p in pts)
    within = raw.buffer(1e-6).covers(s)
    assert stair0 >= 10, f"control: the raw staircase reads {stair0} staircase corners"
    assert stair1 == 0 and near <= cell / 2 + 1e-6 and within, (stair1, near, within, rep)
    s0 = simplify_outlines({"t": raw}, {"t": pts}, {"t": 0}, cell=cell, half=0)[0]["t"]
    assert staircases([s0])[1] == 0 and all(s0.buffer(1e-6).covers(p) for p in pts) and raw.buffer(1e-6).covers(s0)

    def nv(g):
        return len(g.exterior.coords) - 1

    def squares(cs):
        return (shapely.unary_union([box(i * cell - 4, j * cell - 4, i * cell + 4, j * cell + 4) for i, j in cs]),
                [Point(i * cell, j * cell) for i, j in cs])
    # (5) a 2:1 staircase wall: the floor at i >= 2j
    wsq, wpts = squares([(i, j) for i in range(16) for j in range(8) if i >= 2 * j])
    w1 = simplify_outlines({"w": wsq}, {"w": wpts}, {"w": 0}, cell=cell)[0]["w"]
    w0 = simplify_outlines({"w": wsq}, {"w": wpts}, {"w": 0}, cell=cell, half=0)[0]["w"]
    far5 = max(w1.distance(p) for p in wpts)
    assert w1.is_valid and nv(w1) == 3 and far5 <= cell / 2 + 1e-6 and wsq.buffer(1e-6).covers(w1), (nv(w1), far5)
    assert nv(w0) >= 10, f"control: the 11-08 reading should keep the 2:1 steps, has {nv(w0)} vertices"
    # (6) a narrow 2:1 strip, four cells a row (about 1.8 cells across)
    ssq, spts = squares([(i, j) for j in range(10) for i in range(2 * j, 2 * j + 4)])
    st, srep = simplify_outlines({"s": ssq}, {"s": spts}, {"s": 0}, cell=cell)
    s6 = simplify_outlines({"s": ssq}, {"s": spts}, {"s": 0}, cell=cell, half=0)[0]["s"]
    assert (srep.get("chains_strict", 0) >= 1 and not srep.get("ring_kept") and st["s"].is_valid and
            nv(st["s"]) == nv(s6) < nv(ssq)), (srep, nv(st["s"]), nv(s6), nv(ssq))
    # (2) the same triangle split at x = 28 into two components sharing a stepped border
    left = [(i, j) for i, j in cells if i <= 3]
    right = [(i, j) for i, j in cells if i >= 4]
    sqs = {k: shapely.unary_union([box(i * cell - 4, j * cell - 4, i * cell + 4, j * cell + 4) for i, j in v])
           for k, v in (("L", left), ("R", right))}
    cen = {k: [Point(i * cell, j * cell) for i, j in v] for k, v in (("L", left), ("R", right))}
    two, rep2 = simplify_outlines(sqs, cen, {"L": 0, "R": 0}, cell=cell)
    gap = shapely.unary_union([two["L"], two["R"]]).area - (two["L"].area + two["R"].area)
    overlap = two["L"].intersection(two["R"]).area
    assert rep2.get("shared_chains", 0) >= 1 and abs(gap) < 1e-6 and overlap < 1e-6, (rep2, gap, overlap)
    # (4) two levels across the diagonal: low = j <= i (region 0), high = j > i (region 1), every side between them walked
    low = [(i, j) for i in range(8) for j in range(8) if j <= i]
    high = [(i, j) for i in range(8) for j in range(8) if j > i]
    lv = {"lo": low, "hi": high}
    sq4 = {k: shapely.unary_union([box(i * cell - 4, j * cell - 4, i * cell + 4, j * cell + 4) for i, j in v])
           for k, v in lv.items()}
    cen4 = {k: [Point(i * cell, j * cell) for i, j in v] for k, v in lv.items()}
    hs = set(high)
    seams = {}
    for i, j in low:
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            if (i + dx, j + dy) in hs:
                x, y, h = i * cell, j * cell, cell / 2
                e = (frozenset(((x + dx * h, y - h), (x + dx * h, y + h))) if dx else
                     frozenset(((x - h, y + dy * h), (x + h, y + dy * h))))
                seams[e] = [("hi", "lo")]

    def own(res, reach=0.0):
        return all(sq4[k].buffer(reach + 1e-6).covers(res[k]) for k in lv)
    both4 = shapely.unary_union(list(sq4.values()))
    # bounded seam: one straight line, inside the two levels' squares, each side reaching at
    # most half a cell over the other's, every centre within half a cell of its side, no gap, no overlap
    lev, rep4 = simplify_outlines(sq4, cen4, {"lo": 0, "hi": 1}, cell=cell, joined=seams, twoway=set(seams))
    gap4 = shapely.unary_union([lev["lo"], lev["hi"]]).area - (lev["lo"].area + lev["hi"].area)
    over4 = lev["lo"].intersection(lev["hi"]).area
    far4 = max(lev[k].distance(p) for k in lv for p in cen4[k])
    assert (rep4.get("seam_chains_bounded", 0) >= 1 and rep4.get("seam_chains_moved", 0) >= 1 and not own(lev) and
            own(lev, cell / 2) and both4.buffer(1e-6).covers(lev["lo"]) and both4.buffer(1e-6).covers(lev["hi"]) and
            far4 <= cell / 2 + 1e-6 and abs(gap4) < 1e-6 and over4 < 1e-6 and staircases([lev["lo"]])[1] == 0 and
            not rep4.get("seam_reverted")), (rep4, gap4, over4, far4)
    # a walk-off drop: the same seam crossed one way only keeps its cell edges, each side inside its own squares
    levd, rep4d = simplify_outlines(sq4, cen4, {"lo": 0, "hi": 1}, cell=cell, joined=seams, twoway=set())
    assert (rep4d.get("seam_chains_drop_exact", 0) >= 1 and not rep4d.get("seam_chains_moved") and own(levd) and
            staircases([levd["lo"]])[1] >= 10), rep4d
    # v1 upper-bounded drop smoothing (|dz| = 16 u <= 28 u): upper NEVER leaves its own squares (zero air overhang!),
    # lower reaches at most half a cell (<= 4 u) under upper, staircase straightens cleanly!
    z16 = {}
    for e in seams:
        z16[("hi", "lo", e, "hi")] = [16.0]
        z16[("hi", "lo", e, "lo")] = [0.0]
    lev_v1, rep_v1 = simplify_outlines(sq4, cen4, {"lo": 0, "hi": 1}, cell=cell, joined=seams, twoway=set(),
                                       drop_half=cell / 2.0, cliff_dz=28.0, z_acc=z16)
    assert (rep_v1.get("seam_chains_drop_smoothed", 0) >= 1 and sq4["hi"].buffer(1e-6).covers(lev_v1["hi"]) and
            sq4["lo"].buffer(cell / 2.0 + 1e-6).covers(lev_v1["lo"]) and staircases([lev_v1["hi"]])[1] == 0 and
            lev_v1["hi"].intersection(lev_v1["lo"]).area < 1e-6), rep_v1
    # v1 cliff decoupling (|dz| = 128 u > 28 u): BOTH upper and lower decouple and smooth strictly inside their OWN
    # squares (zero overhang, zero under-cliff overlap, zero staircases on BOTH sides!)
    z128 = {}
    for e in seams:
        z128[("hi", "lo", e, "hi")] = [128.0]
        z128[("hi", "lo", e, "lo")] = [0.0]
    lev_cl, rep_cl = simplify_outlines(sq4, cen4, {"lo": 0, "hi": 1}, cell=cell, joined=seams, twoway=set(),
                                       drop_half=cell / 2.0, cliff_dz=28.0, z_acc=z128)
    assert (rep_cl.get("cliff_edges_decoupled", 0) >= 10 and own(lev_cl) and
            lev_cl["hi"].intersection(lev_cl["lo"]).area < 1e-6 and
            staircases([lev_cl["hi"]])[1] == 0 and staircases([lev_cl["lo"]])[1] == 0), rep_cl
    # Regression guard: _Checker.ok must handle degenerate GeometryCollection from make_valid (spike + polygon)
    gc_room = box(-10, -10, 40, 40)
    gc_chain = [(0, 0), (20, 0), (20, 20), (10, 20), (10, 30), (10, 20), (0, 20)]
    assert not _Checker(gc_room, [Point(10, 10)], half=0.0).ok(gc_chain, 0, len(gc_chain) - 1)
    # the control, the 11-09 rule (half 0): the seam keeps its cell edges, each side inside its own squares
    lev0, rep40 = simplify_outlines(sq4, cen4, {"lo": 0, "hi": 1}, cell=cell, joined=seams, half=0)
    assert (rep40.get("seam_chains_exact", 0) >= 1 and own(lev0) and staircases([lev0["lo"]])[1] >= 10), rep40
    one, _r = simplify_outlines(sq4, cen4, {"lo": 0, "hi": 0}, cell=cell)
    assert own(one, cell / 2), "the same pair as one region: its shared border stays within half a cell"
    # (7) the depth cap: a seam chain that runs round a notch 5 cells deep in a room whose squares hold no centre of
    # either side (nav's 11-09 case, a raised object's footprint with no cell of its own there). With no cap the
    # shortcut straight across the notch is allowed (no centre lies in it); with the cap every shortcut stays within
    # half a cell of the chain, so the notch is kept
    room7 = shapely.unary_union([box(i * cell - 4, j * cell - 4, i * cell + 4, j * cell + 4)
                                 for i in range(12) for j in range(10)])
    ch7 = [(2 * cell + 4, 4 * cell + 4), (2 * cell + 4, 9 * cell + 4), (8 * cell + 4, 9 * cell + 4),
           (8 * cell + 4, 4 * cell + 4)]
    deep = _Checker(room7, [], half=cell / 2)
    capped = _Checker(room7, [], half=cell / 2, depth=cell / 2)
    k_deep, k_cap = _reach(ch7, deep), _reach(ch7, capped)
    cut_deep = LineString([ch7[k_deep[0]], ch7[k_deep[1]]]) if len(k_deep) == 2 else None
    assert cut_deep is not None and LineString(ch7).hausdorff_distance(cut_deep) > cell / 2 and len(k_cap) == len(ch7), \
        (k_deep, k_cap)
    # A tall but narrow spur is close to the shortcut in the sampled reverse direction. The exact-wall bound must
    # still retain it; a 0.25 u deviation is the accepting control under the approved 0.5 u tolerance.
    spur_room = box(0, -1, 100, 11)
    spur = [(0, 0), (49.9, 0), (50, 10), (50.1, 0), (100, 0)]
    assert _Checker(spur_room, [], depth=0.5).ok(spur, 0, len(spur) - 1)
    assert not _Checker(spur_room, [], chain_depth=0.5).ok(spur, 0, len(spur) - 1)
    small = [(0, 0), (50, 0.25), (100, 0)]
    assert _Checker(spur_room, [], chain_depth=0.5).ok(small, 0, 2)
    print("polyborders exact-wall tolerance: 10 u narrow spur retained; 0.25 u deviation accepted")
    # Integration: real raw-side lookup -> junction movement -> shortcut checks -> assembled output. Holding
    # non-fit spans only in wall_chain is insufficient: a mixed chain's tolerance could move them afterward.
    import numpy as np
    import exactedge

    def exact_pair(lower_js, upper_js, wall_x, solid_upper=None):
        cells = [(i, j) for j in list(lower_js) + list(upper_js) for i in range(6)]
        at = {p: k for k, p in enumerate(cells)}
        F = dict(cell=8.0, n=len(cells), ix=np.array([p[0] for p in cells]),
                 iy=np.array([p[1] for p in cells]), z=np.zeros(len(cells)))
        cross = exactedge.Crossings()
        for j in list(lower_js) + list(upper_js):
            key = (at[(5, j)], 1, 0)
            solid = solid_upper is None or j in lower_js or j <= solid_upper
            cross[key] = (wall_x - 40.0) / 8.0 if solid else 0.75
            cross.records[key] = dict(cause="fit" if solid else "edge",
                                      question="fits at X" if solid else "no config at X")
        comps, outs, cen = [], {}, {}
        for name, js in (("L", lower_js), ("U", upper_js)):
            cs = [at[(i, j)] for j in js for i in range(6)]
            comps.append((0, name, cs, None))
            outs[name] = shapely.union_all([box(8 * i - 4, 8 * j - 4, 8 * i + 4, 8 * j + 4)
                                           for j in js for i in range(6)])
            cen[name] = [Point(8 * cells[c][0], 8 * cells[c][1]) for c in cs]
        rooms = exactedge.boundaries(F, comps, cross, "A")
        ex = {name: dict(room=rooms[name], cells_at={cells[c]: c for c in cs}, cross=cross, mode="A")
              for _r, name, cs, _sq in comps}
        return outs, cen, {"L": 0, "U": 0}, ex

    pair, pc, pr, pe = exact_pair(range(-2, 1), range(1, 6), 44.1, solid_upper=3)
    mixed, mr = simplify_outlines(pair, pc, pr, exact_walls=pe)
    assert mr.get("endpoint_slides", 0) >= 1, mr
    assert all(mixed["U"].boundary.distance(Point(44, y)) <= 1e-9 for y in (28, 32, 36, 40, 44)), mr
    print("polyborders integration: mixed fitted wall moves its junction; adjacent non-fit span stays on cell edge")
    # Force the later assembler (not just the transaction helper) to reject either moved component. Its recursive
    # rebuild must block the whole junction, then produce matching OLD shared endpoints on BOTH sides.
    for failed in ("L", "U"):
        pair, pc, pr, pe = exact_pair(range(6), range(6, 12), 46.0)
        real_polygon = globals()["Polygon"]
        forced = [0]

        def fail_moved(shell=None, holes=None):
            pts = [] if shell is None else [tuple(map(float, p)) for p in shell]
            if pts and (46.0, 44.0) in pts and ((failed == "L" and min(p[1] for p in pts) < 43) or
                                              (failed == "U" and min(p[1] for p in pts) >= 43)):
                forced[0] += 1
                return real_polygon()
            return real_polygon(shell, holes) if holes is not None else real_polygon(shell)

        globals()["Polygon"] = fail_moved
        try:
            rolled, rr = simplify_outlines(pair, pc, pr, exact_walls=pe)
        finally:
            globals()["Polygon"] = real_polygon
        seam = rolled["L"].boundary.intersection(rolled["U"].boundary)
        assert forced[0] and rr.get("endpoint_fallback_rollbacks", 0) >= 1, (failed, forced, rr)
        assert seam.distance(Point(44, 44)) <= 1e-9 and seam.distance(Point(46, 44)) > 1.9, (failed, seam.wkt)
    print("polyborders integration: either-component assembler fallback rebuilds both endpoints from raw baseline")
    print(f"polyborders selftest: a 45-degree staircase ({stair0} staircase corners raw) becomes {stair1}, every centre "
          f"within {near:.2f} u, the outline inside the cells; a 2:1 wall becomes one edge ({nv(w1)} vertices, cut centres "
          f"within {far5:.2f} u; {nv(w0)} under the 11-08 reading, the control); a narrow 2:1 strip steps back to the 11-08 "
          f"reading ({nv(st['s'])} vertices, raw {nv(ssq)}); two components share one simplified border ({rep2.get('shared_chains')} "
          f"shared chain(s), gap {gap:.1e}, overlap {overlap:.1e}); two levels share one seam line, "
          f"bounded ({rep4.get('seam_chains_moved')} moved, centres within {far4:.2f} u, gap {gap4:.1e}, overlap {over4:.1e}; "
          f"half 0 keeps the cell edges, the control); a notch with no centre is cut {LineString(ch7).hausdorff_distance(cut_deep):.0f} u "
          f"deep with no cap and kept with it (7)")


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == "selftest":
        selftest()
    else:
        print(__doc__)
