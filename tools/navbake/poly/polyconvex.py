"""Convex walking areas, Recast-style (spec, the owner looking at Rust's strips: "are we sure we should use
rectangles instead of triangles?"). The rectangle builder (polyareas.build) grows along x first and down only while the
whole next row is joined, so one missing cell ends a rectangle at one row; the convex merge then cannot join strips of
different widths (their union is an L). Measured on Rust's final floor: 914 of 2,176 areas one cell thick.
This builder keeps the same rules (whole cells: every cell in exactly one area; a real cell point in every area; join-
aware: no area across a join that is not walked BOTH ways) and changes only the shape:
  1. regions: BFS over walked joins (as polyareas.build)
  2. components: inside a region, the cells joined to a 4-neighbour both ways (a one-way walk-down or a wall splits)
  3. outline: the union of the component's cell squares, simplified within 3 u and snapped to 1 u, so every cell centre
     (4 u inside the staircase) stays inside its outline; or, with borders="shared", every border simplified ONCE for
     both its sides, straight through the steps' inner corners and never outside the cells (polyborders.py)
  4. triangulate (GEOS constrained Delaunay), then merge triangles greedily, longest shared edge first, while the union
     stays convex with at most `corners` corners (Hertel-Mehlhorn style)
  5. cells: each cell goes to the piece containing its centre, else the nearest piece of its own component; a piece no
     cell lands in is folded into a convex neighbour, else dropped (Q1 reads cells, so no cell is ever lost)
build_convex(nav, corners=8, borders="own") returns polyareas.build's dict shape (areas = [(region, polygon, cells)], cell_area).
Usage: polyconvex.py compare <floor.nav> <links.json> [pairs=300] [seed=1] [corners=8]. Navmesh venv."""
import heapq
import math
import sys
import time
from collections import defaultdict, deque
from pathlib import Path

import numpy as np
import shapely
from shapely.geometry import LineString, Point, Polygon, box

sys.path.insert(0, str(Path(__file__).parent))
import polyareas  # noqa: E402

WALKED = 1
RESPLIT = True                      # merge-notch (11-11): re-cut a sliver and its one-notch neighbour; False: the old merge
SIMPLIFY, SNAP = 2.0, 1.0
SLIT = 1.0          # each side of an unjoined edge is pulled in this far: a 2 u slit


def _regions(F):
    ix, iy, z, to, code, n = F["ix"], F["iy"], F["z"], F["to"], F["code"], F["n"]
    region = np.full(n, -1, dtype=np.int64)
    regions = []
    gone = F.get("clear")           # .bna v3 (nav 11-10): cleared cells are in no region (polyareas.apply_clear)
    for s in np.lexsort((ix, iy, z)):
        if region[s] >= 0 or (gone is not None and gone[s]):
            continue
        rid = len(regions); held = {(int(ix[s]), int(iy[s]))}; region[s] = rid; members = [int(s)]; q = deque([int(s)])
        while q:
            c = q.popleft()
            for d in range(8):
                v = int(to[c, d])
                if v < 0 or code[c, d] != WALKED or region[v] >= 0:
                    continue
                if abs(int(ix[v]) - int(ix[c])) > 1 or abs(int(iy[v]) - int(iy[c])) > 1:
                    continue        # a walk-off landing cells away: another level (a drop link), not this region
                key = (int(ix[v]), int(iy[v]))
                if key in held:
                    continue
                held.add(key); region[v] = rid; members.append(v); q.append(v)
        regions.append(members)
    return regions


def _snap(poly, q=4.0):
    def s(ring):
        return [(round(x / q) * q, round(y / q) * q) for x, y in ring]
    p = Polygon(s(poly.exterior.coords), [s(r.coords) for r in poly.interiors])
    return shapely.make_valid(p)


def _convex_ok(geom, corners):
    if geom.geom_type != "Polygon":
        return False
    hull = geom.convex_hull
    if abs(hull.area - geom.area) > 1e-6 * max(geom.area, 1.0):
        return False
    return len(shapely.simplify(hull, 1e-6).exterior.coords) - 1 <= corners


def _merge(tris, corners, strict=False):
    pieces = list(tris)
    alive = [True] * len(pieces)
    while True:
        tree = shapely.STRtree(pieces)
        cand = []
        for i, p in enumerate(pieces):
            if not alive[i]:
                continue
            for j in tree.query(p, predicate="touches"):
                j = int(j)
                if j <= i or not alive[j]:
                    continue
                shared = p.intersection(pieces[j]).length
                if shared > 1e-6:
                    cand.append((shared, i, j))
        cand.sort(reverse=True)
        done = set(); changed = False
        for shared, i, j in cand:
            if i in done or j in done or not alive[i] or not alive[j]:
                continue
            u = shapely.union(pieces[i], pieces[j])
            u = shapely.simplify(u, 1e-6)
            # Exact wall crossings are not on the old integer grid. A tiny inward turn can pass the hull-area
            # allowance but fail after float32 serialization. Preserve the old merge on non-exact builds.
            if _convex_ok(u, corners) and (not strict or _strict_convex(u, corners)):
                pieces[i] = u; alive[j] = False; done.update((i, j)); changed = True
        pieces = [p for p, a in zip(pieces, alive) if a]
        alive = [True] * len(pieces)
        if not changed:
            return pieces


def _clean_collinear(ring):
    """Drop redundant collinear vertices (cross ~ 0, dot > 0) from a CCW ring."""
    n = len(ring)
    if n <= 3:
        return list(ring)
    out = []
    for k in range(n):
        a, b, c = ring[k - 1], ring[k], ring[(k + 1) % n]
        e0x, e0y = b[0] - a[0], b[1] - a[1]
        e1x, e1y = c[0] - b[0], c[1] - b[1]
        l0, l1 = math.hypot(e0x, e0y), math.hypot(e1x, e1y)
        if l0 < 1e-9 or l1 < 1e-9:
            continue
        cross = e0x * e1y - e0y * e1x
        dot = e0x * e1x + e0y * e1y
        if abs(cross) <= 1e-7 * l0 * l1 and dot > 0:
            continue
        out.append(b)
    return out if len(out) >= 3 else list(ring)


def _strict_convex_ring(ring, corners):
    """Exact mirror of _strict_convex on a CCW vertex list (after dropping collinear vertices)."""
    clean = _clean_collinear(ring)
    if len(clean) < 3 or len(clean) > corners:
        return False
    arr = np.array(clean, dtype=np.float32).astype(float)
    if len({(float(x), float(y)) for x, y in arr}) != len(arr):
        return False
    e1 = np.roll(arr, -1, axis=0) - arr
    e0 = arr - np.roll(arr, 1, axis=0)
    cross = e0[:, 0] * e1[:, 1] - e0[:, 1] * e1[:, 0]
    scale = np.linalg.norm(e0, axis=1) * np.linalg.norm(e1, axis=1)
    dot = e0[:, 0] * e1[:, 0] + e0[:, 1] * e1[:, 1]
    if bool(np.any((np.abs(cross) <= 1e-6 * np.maximum(scale, 1e-12)) & (dot < 0))):
        return False
    return bool(np.all(cross >= -1e-6 * np.maximum(scale, 1e-12)))


def _fast_merge(tris, corners):
    """O(E log E) edge-indexed Hertel-Mehlhorn convex merger (~100x faster than GEOS union loop).
    Keeps T-junction vertices intact during heap merging (counting only true non-collinear corners <= corners),
    then drops collinear vertices once at the end and enforces float32 _strict_convex."""
    if len(tris) <= 1:
        return list(tris)
    rings = []
    for t in tris:
        r = [(round(float(x), 6), round(float(y), 6))
             for x, y in shapely.geometry.polygon.orient(t, 1.0).exterior.coords[:-1]]
        rings.append(r)
    n_p = len(rings)
    alive = [True] * n_p
    owner = {}  # directed edge (u, v) -> piece index

    def reg(pid):
        r = rings[pid]
        m = len(r)
        for k in range(m):
            owner[(r[k], r[(k + 1) % m])] = pid

    def unreg(pid):
        r = rings[pid]
        m = len(r)
        for k in range(m):
            e = (r[k], r[(k + 1) % m])
            if owner.get(e) == pid:
                del owner[e]

    for pid in range(n_p):
        reg(pid)

    heap = []
    for (u, v), pid in list(owner.items()):
        opp = owner.get((v, u))
        if opp is not None and pid < opp:
            L = math.hypot(v[0] - u[0], v[1] - u[1])
            if L > 1e-6:
                heapq.heappush(heap, (-L, u, v))

    while heap:
        _neg_L, u, v = heapq.heappop(heap)
        i = owner.get((u, v))
        j = owner.get((v, u))
        if i is None or j is None or i == j or not alive[i] or not alive[j]:
            continue
        ri, rj = rings[i], rings[j]
        mi, mj = len(ri), len(rj)
        try:
            iu = ri.index(u)
            jv = rj.index(v)
        except ValueError:
            continue
        if ri[(iu + 1) % mi] != v or rj[(jv + 1) % mj] != u:
            continue
        merged = []
        k = (iu + 1) % mi
        while True:
            merged.append(ri[k])
            if k == iu:
                break
            k = (k + 1) % mi
        k = (jv + 2) % mj
        while k != jv:
            merged.append(rj[k])
            k = (k + 1) % mj
        if len(set(merged)) != len(merged):
            continue
        if not _strict_convex_ring(merged, corners):
            continue
        unreg(i)
        unreg(j)
        alive[j] = False
        rings[i] = merged
        reg(i)
        mm = len(merged)
        for k in range(mm):
            a_, b_ = merged[k], merged[(k + 1) % mm]
            opp = owner.get((b_, a_))
            if opp is not None and opp != i and alive[opp]:
                L2 = math.hypot(b_[0] - a_[0], b_[1] - a_[1])
                if L2 > 1e-6:
                    heapq.heappush(heap, (-L2, a_, b_))

    out = []
    for pid in range(n_p):
        if alive[pid]:
            clean = _clean_collinear(rings[pid])
            pg = Polygon(clean)
            if pg.is_valid and pg.area > 1e-6 and _strict_convex(pg, corners):
                out.append(pg)
                continue
            pg_raw = shapely.simplify(Polygon(rings[pid]), 1e-6)
            if pg_raw.is_valid and pg_raw.area > 1e-6 and _strict_convex(pg_raw, corners):
                out.append(pg_raw)
                continue
            sub_tris = [t for t in shapely.constrained_delaunay_triangles(shapely.make_valid(Polygon(rings[pid]))).geoms
                        if t.area > 1e-6]
            out.extend(_merge(sub_tris, corners, strict=True))
    return out


def _width(g):
    """A piece's thickness: the short side of its minimum rotated rectangle."""
    r = shapely.minimum_rotated_rectangle(g)
    if r.geom_type != "Polygon":
        return 0.0
    c = list(r.exterior.coords)
    return min(math.dist(c[0], c[1]), math.dist(c[1], c[2]))


def _reflex(u):
    """The exterior's reflex corners (counter-clockwise ring, a clockwise turn)."""
    ring = shapely.geometry.polygon.orient(u, 1.0).exterior.coords[:-1]
    n = len(ring)
    out = []
    for k in range(n):
        a, b, c = ring[k - 1], ring[k], ring[(k + 1) % n]
        if (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) < -1e-9:
            out.append((k, ring))
    return out


def _cuts(u, k, ring):
    """Every split of u into two pieces by a diagonal from reflex corner k to another vertex it sees inside u. Vertex to
    vertex only: a cut ending mid-edge makes a new vertex that float32 rounding can leave a hair reflex, which the
    writer refuses (areafile: no reflex corner at a relative 1e-6)."""
    from shapely.ops import split
    v = ring[k]
    n = len(ring)
    for m in range(n):
        if m in (k, (k - 1) % n, (k + 1) % n):
            continue
        e = ring[m]
        seg = LineString([v, e])
        if not u.buffer(1e-7).covers(seg):
            continue
        dx, dy = e[0] - v[0], e[1] - v[1]
        L = math.hypot(dx, dy)
        if L < 1e-6:
            continue
        cut = LineString([(v[0] - dx / L * 1e-4, v[1] - dy / L * 1e-4), (e[0] + dx / L * 1e-4, e[1] + dy / L * 1e-4)])
        parts = [g for g in split(u, cut).geoms if g.area > 1e-6]
        if len(parts) == 2:
            yield parts


def _strict_convex(g, corners):
    """The writer's own test on the file's float32 vertices: no reflex corner at a relative 1e-6 (areafile.read)."""
    if g.geom_type != "Polygon" or len(g.interiors):
        return False
    ring = np.array(shapely.geometry.polygon.orient(g, 1.0).exterior.coords[:-1], dtype=np.float32).astype(float)
    if len(ring) < 3 or len(ring) > corners:
        return False
    e1 = np.roll(ring, -1, axis=0) - ring
    e0 = ring - np.roll(ring, 1, axis=0)
    cross = e0[:, 0] * e1[:, 1] - e0[:, 1] * e1[:, 0]
    scale = np.linalg.norm(e0, axis=1) * np.linalg.norm(e1, axis=1)
    dot = e0[:, 0] * e1[:, 0] + e0[:, 1] * e1[:, 1]
    # any repeated vertex, or a corner turning back on itself, passes the cross test as collinear: merge-notch wrote 12
    # such rings on Highrise (11-11), one of which the DLL refused
    if len({(float(x), float(y)) for x, y in ring}) != len(ring):
        return False
    if bool(np.any((np.abs(cross) <= 1e-6 * np.maximum(scale, 1e-12)) & (dot < 0))):
        return False
    return bool(np.all(cross >= -1e-6 * np.maximum(scale, 1e-12)))


def _width_if_thin(g, limit):
    """Fast lower-bound check before minimum_rotated_rectangle: for any convex polygon area <= width * diameter,
    so area / (1.5 * max_bbox_span) >= limit proves width >= limit without calling GEOS MRR."""
    x0, y0, x1, y1 = g.bounds
    span = max(x1 - x0, y1 - y0)
    if span > 0.0 and g.area >= limit * span * 1.45:
        return limit + 1.0
    return _width(g)


def _resplit(pieces, corners, cell, rounds=3):
    """MERGE-NOTCH: a sliver beside a neighbour whose union misses convexity by one notch is cut again, from the notch,
    into the two convex pieces whose thinner one is widest (kept when it beats the sliver by over half a unit)."""
    pieces = list(pieces)
    if len(pieces) < 2:
        return pieces
    for _round in range(rounds):
        widths = [_width_if_thin(g, cell) for g in pieces]
        thin = [m for m in range(len(pieces)) if widths[m] < cell]
        if not thin:
            break
        thin.sort(key=lambda m: widths[m])
        tree = shapely.STRtree(pieces)
        used, changed = set(), False
        for i in thin:
            if i in used:
                continue
            best = None
            for j in (int(x) for x in tree.query(pieces[i], predicate="touches")):
                if j == i or j in used or pieces[i].intersection(pieces[j]).length < 1e-6:
                    continue
                u = shapely.simplify(shapely.union(pieces[i], pieces[j]), 1e-6)
                if u.geom_type != "Polygon" or len(u.interiors):
                    continue
                refl = _reflex(u)
                if len(refl) != 1:
                    continue
                for a, b in _cuts(u, *refl[0]):
                    a, b = shapely.simplify(a, 1e-6), shapely.simplify(b, 1e-6)
                    if not (_strict_convex(a, corners) and _strict_convex(b, corners)):
                        continue
                    w = min(_width(a), _width(b))
                    if best is None or w > best[0]:
                        best = (w, j, a, b)
            if best is not None and best[0] > widths[i] + 0.5:
                pieces[i], pieces[best[1]] = best[2], best[3]
                used |= {i, best[1]}
                changed = True
        if not changed:
            break
    return pieces


def _components(F, regions, part=None, riser_dz=None):
    """[(region, component, cells, squares)] in build order: inside a region, the cells joined to a 4-neighbour both ways
    (a one-way walk-down or a wall splits), each cell's square pulled in by SLIT on a side facing a 4-neighbour of the
    same component that is NOT joined both ways (2,152 such pairs sat inside 214 convex areas on Rust, 11-08).
    part (polyareas.flat_parts, nav 11-09): a flatness border splits a component too.
    riser_dz (navmesh v1 reset): split two-way joins only above |dz| > riser_dz (default 8.2 u keeps smooth 38-45 deg
    slopes intact while splitting true vertical risers)."""
    ix, iy, z, to, code, cell = F["ix"], F["iy"], F["z"], F["to"], F["code"], F["cell"]
    X, Y = ix * cell, iy * cell
    # Vectorized directed walked-edge set for O(1) joined() lookups
    src_e, d_e = np.nonzero((code == WALKED) & (to >= 0))
    dst_e = to[src_e, d_e]
    walked_dir = set(zip(src_e.tolist(), dst_e.tolist()))

    def joined(a, b):
        if (a, b) not in walked_dir or (b, a) not in walked_dir:
            return False
        if riser_dz is not None and abs(float(z[a]) - float(z[b])) > riser_dz:
            return False
        return part is None or part[a] == part[b]

    out = []
    for rid, members in enumerate(regions):
        at = {(int(ix[c]), int(iy[c])): c for c in members}
        comp = {}
        for c0 in members:
            if c0 in comp:
                continue
            cid = (rid, len(set(comp.values())))
            comp[c0] = cid; q = deque([c0])
            while q:
                c = q.popleft()
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    v = at.get((int(ix[c]) + dx, int(iy[c]) + dy))
                    if v is not None and v not in comp and joined(c, v):
                        comp[v] = cid; q.append(v)
        groups = defaultdict(list)
        for c, cid in comp.items():
            groups[cid].append(c)
        for cid, cells in groups.items():
            inc = set(cells)
            m_c = len(cells)
            c_arr = np.asarray(cells, dtype=np.int64)
            cx_a = X[c_arr].astype(np.float64)
            cy_a = Y[c_arr].astype(np.float64)
            half_c = float(cell) * 0.5
            x0_a = cx_a - half_c
            x1_a = cx_a + half_c
            y0_a = cy_a - half_c
            y1_a = cy_a + half_c
            for idx_m, c in enumerate(cells):
                x, y = int(ix[c]), int(iy[c])
                v = at.get((x - 1, y))
                if v is not None and v in inc and not joined(c, v):
                    x0_a[idx_m] += SLIT
                v = at.get((x + 1, y))
                if v is not None and v in inc and not joined(c, v):
                    x1_a[idx_m] -= SLIT
                v = at.get((x, y - 1))
                if v is not None and v in inc and not joined(c, v):
                    y0_a[idx_m] += SLIT
                v = at.get((x, y + 1))
                if v is not None and v in inc and not joined(c, v):
                    y1_a[idx_m] -= SLIT
            sq = shapely.box(x0_a, y0_a, x1_a, y1_a).tolist()
            out.append((rid, cid, cells, sq))
    return out


def build_convex(nav, corners=8, borders="own", dev_cap=None, clear=None, split=None, exact=None,
                 riser_dz=None, drop_half=0.0, cliff_dz=None, fast_merge=False, F=None):
    """borders "own": each component's outline simplified on its own within SIMPLIFY u and snapped to SNAP u (the cell
    staircase along a diagonal wall stays). "shared": every border simplified ONCE, both sides the same line, straight
    through the steps' inner corners and never outside the cells (polyborders.py; the owner's sawtooth, 11-08). clear and
    split: as polyareas.build's (.bna v3; v4's no-stand areas). exact (N1d): (crossings, mode) from
    exactedge.load_crossings: with borders "shared", every wall chain runs on the exact floor edge (mode "A") or on it
    clipped to the squares ("B"), inside each component's exact boundary (exactedge.boundaries).
    v1 options: riser_dz (split two-way joins only when |dz| > riser_dz, e.g. 8.2 u), drop_half (upper-cell-bounded
    walk-off drop smoothing <= 4 u), cliff_dz (decouple > cliff_dz one-way cliffs so each side smooths inside its own
    cells), fast_merge (O(E log E) edge-indexed Hertel-Mehlhorn with strict float32 convexity)."""
    assert borders in ("own", "shared"), borders
    F = polyareas.apply_clear(polyareas.load(nav) if F is None else F, clear)
    ix, iy, to, code, cell, n = F["ix"], F["iy"], F["to"], F["code"], F["cell"], F["n"]
    X, Y = ix * cell, iy * cell
    regions = _regions(F)
    part = polyareas.flat_parts(F, regions, dev_cap) if dev_cap is not None else None
    # a no-stand split (v4) splits components as a flatness border does: the key joins the two
    key = part if split is None else (np.asarray(split, dtype=np.int64) if part is None else
                                      np.asarray(part, dtype=np.int64) * 2 + np.asarray(split, dtype=np.int64))
    comps = _components(F, regions, key, riser_dz=riser_dz)
    report = None
    z_acc = None
    if borders == "shared":
        import polyborders
        outlines = {cid: shapely.unary_union(sq) for _r, cid, _c, sq in comps}
        centres = {}
        for _r, cid, cells, _s in comps:
            c_arr = np.asarray(cells, dtype=np.int64)
            centres[cid] = shapely.points(X[c_arr].astype(np.float64), Y[c_arr].astype(np.float64)).tolist()
        region_of = {cid: rid for rid, cid, _c, _s in comps}
        joined = polyborders.seam_edges(F, comps, WALKED)
        twoway = polyborders.seam_twoway(F, comps, WALKED)  # only a step seam is bounded (11-11)
        if drop_half > 0.0 or cliff_dz is not None:
            z_acc = polyborders.seam_z_info(F, comps, WALKED)
        ex = None
        if exact is not None:
            import exactedge
            cross, mode = exact
            rooms = exactedge.boundaries(F, comps, cross, mode)
            ex = {cid: dict(room=rooms[cid], cells_at={(int(ix[c]), int(iy[c])): int(c) for c in cells}, cross=cross,
                            mode=mode) for _r, cid, cells, _s in comps}
    elif exact is not None:
        raise ValueError("exact floor edges need borders='shared'")
    # (half a cell, 11-10) a piece left holding only trimmed-off cells would be dropped, its cells then farther than
    # half a cell from any area: their centres are protected (no wall shortcut cuts them off) and the pass runs again
    protect = set()
    prev_simple = {}
    comp_cache = {}
    for attempt in range(4):
        if borders == "shared":
            simple, report = polyborders.simplify_outlines(outlines, centres, region_of, cell=float(cell), joined=joined,
                                                           twoway=twoway, protect=protect, exact_walls=ex,
                                                           drop_half=drop_half, cliff_dz=cliff_dz, z_acc=z_acc)
        areas = []
        no_inside = defaultdict(int)
        lonely = []
        for rid, cid, cells, sq in comps:
            if borders == "shared":
                outline = simple[cid]
                if cid in comp_cache and prev_simple.get(cid) is not None and outline.equals_exact(prev_simple[cid], 0.0):
                    cached_areas, cached_ni, cached_lonely = comp_cache[cid]
                    areas.extend(cached_areas)
                    for k_ni, v_ni in cached_ni.items():
                        no_inside[k_ni] += v_ni
                    lonely.extend(cached_lonely)
                    continue
            else:
                outline = shapely.unary_union(sq)
                # simplify within SIMPLIFY u and snap to SNAP u: a boundary cell's centre sits cell/2 (4 u) inside the
                # staircase, so SIMPLIFY + SNAP/2 under 4 keeps every centre inside its outline (half a cell + a 4 u snap
                # cut boundary cells out: 28 of 49 steer routes left their areas on Rust, 11-08)
                outline = shapely.simplify(outline, SIMPLIFY, preserve_topology=True)
                outline = _snap(outline, SNAP) if outline.geom_type == "Polygon" else shapely.make_valid(outline)
            cid_ni = defaultdict(int)
            cid_lonely = []
            polys = [g for g in getattr(outline, "geoms", [outline]) if g.geom_type == "Polygon" and g.area > 1e-6]
            pieces = []
            for pg in polys:
                tris = [t for t in shapely.constrained_delaunay_triangles(pg).geoms if t.area > 1e-6]
                merged = _fast_merge(tris, corners) if fast_merge else _merge(tris, corners, strict=exact is not None)
                pieces += _resplit(merged, corners, float(cell)) if RESPLIT else merged
            if not pieces:
                pieces = [shapely.unary_union(sq).convex_hull]
            got = defaultdict(list)
            if len(pieces) == 1:
                got[0] = list(cells)
            else:
                cset = set(cells)
                dir_walked = set()
                for c_ in cells:
                    for d_ in range(8):
                        v_ = int(to[c_, d_])
                        if v_ >= 0 and code[c_, d_] == WALKED and v_ in cset:
                            dir_walked.add((c_, v_))
                # Only two-way WALKED edges belong inside one polygon piece: never bridge one-way cliff drops!
                c_nbrs = {}
                for c_ in cells:
                    nb_ = []
                    for d_ in range(8):
                        v_ = int(to[c_, d_])
                        if v_ >= 0 and (c_, v_) in dir_walked and (v_, c_) in dir_walked:
                            nb_.append(v_)
                    c_nbrs[c_] = nb_

                def _bfs_assign(assigned, allowed):
                    unassigned = [c_ for c_ in cells if c_ not in assigned]
                    if not unassigned:
                        return assigned
                    rem = set(unassigned)
                    while rem:
                        wave = {}
                        for u_ in list(rem):
                            counts = {}
                            for v_ in c_nbrs[u_]:
                                k_ = assigned.get(v_)
                                if k_ is not None and k_ in allowed:
                                    counts[k_] = counts.get(k_, 0) + 1
                            if counts:
                                max_cnt = max(counts.values())
                                cands = [k_ for k_, cnt in counts.items() if cnt == max_cnt]
                                if len(cands) == 1:
                                    wave[u_] = cands[0]
                                else:
                                    pt_ = Point(float(X[u_]), float(Y[u_]))
                                    wave[u_] = min(cands, key=lambda k_: (pieces[k_].distance(pt_), k_))
                        if not wave:
                            break
                        assigned.update(wave)
                        rem.difference_update(wave)
                    if rem:
                        # Fallback only if an isolated sub-component had zero covered cells in allowed.
                        allow_sorted = sorted(allowed)
                        rem_list = sorted(rem)
                        rem_arr = np.asarray(rem_list, dtype=np.int64)
                        rem_pts = shapely.points(X[rem_arr].astype(float), Y[rem_arr].astype(float))
                        sub_tree = shapely.STRtree([pieces[k_] for k_ in allow_sorted])
                        near_idx = sub_tree.nearest(rem_pts)
                        for u_, ni_ in zip(rem_list, near_idx.tolist()):
                            assigned[u_] = allow_sorted[int(ni_)]
                    return assigned

                assigned = _seed_covered_cells(pieces, X, Y, cells)
                if len(assigned) < len(cells):
                    _bfs_assign(assigned, set(range(len(pieces))))
                for c_ in cells:
                    got[assigned[c_]].append(c_)
            # a piece no cell landed in: fold into a convex neighbour that has cells, else drop it
            for j, p in enumerate(pieces):
                if j in got:
                    continue
                for k2 in sorted(got, key=lambda k: -pieces[k].intersection(p).length):
                    if pieces[k2].intersection(p).length > 1e-6:
                        u = shapely.simplify(shapely.union(pieces[k2], p), 1e-6)
                        if _strict_convex(u, corners):
                            pieces[k2] = u
                            break
            # a piece holding cells by nearness alone (every centre trimmed off its border, half a cell, 11-10): no cell can
            # represent it, so it folds into a convex neighbour as an empty piece does, or else gives its cells to the
            # nearest piece that covers a centre of its own and is dropped
            def covers_own(k):
                g = pieces[k].buffer(1e-3)
                shapely.prepare(g)
                cs_k = np.asarray(got[k], dtype=np.int64)
                return bool(np.any(shapely.covers(g, shapely.points(X[cs_k].astype(float), Y[cs_k].astype(float)))))
            for j in [k for k in sorted(got) if not covers_own(k)]:
                if j not in got:
                    continue
                folded = False
                for k2 in sorted((k for k in got if k != j), key=lambda k: -pieces[k].intersection(pieces[j]).length):
                    if pieces[k2].intersection(pieces[j]).length > 1e-6:
                        u = shapely.simplify(shapely.union(pieces[k2], pieces[j]), 1e-6)
                        if _strict_convex(u, corners):
                            pieces[k2] = u
                            got[k2] += got.pop(j)
                            cid_ni["folded"] += 1
                            folded = True
                            break
                if folded:
                    continue
                keep = [k for k in got if k != j and covers_own(k)]
                if not keep:
                    continue                    # the component's only piece: left as it is (the reader will say so)
                cid_lonely.extend(got[j])
                got.pop(j)
                if len(pieces) > 1:
                    assigned_k = {c_: k_ for k_, cs_ in got.items() for c_ in cs_}
                    _bfs_assign(assigned_k, set(keep))
                    got = defaultdict(list)
                    for c_ in cells:
                        got[assigned_k[c_]].append(c_)
                cid_ni["dropped"] += 1
            # Post-assignment contiguity sweep (, Guard P1): eliminate any
            # secondary walked-disconnected sub-component inside a piece (e.g. diagonal border slice tips),
            # always keeping the largest sub-component that contains at least one cell strictly covered by pieces[k].
            if len(got) > 1:
                cov_cache = {}
                for k_ in list(got):
                    g_ = pieces[k_].buffer(1e-3)
                    shapely.prepare(g_)
                    cov_cache[k_] = g_
                for _sweep in range(16):
                    split_any = False
                    assigned_s = {}
                    for k_, cs_ in got.items():
                        if len(cs_) <= 1:
                            for c_ in cs_:
                                assigned_s[c_] = k_
                            continue
                        kset = set(cs_)
                        vis_ = set()
                        kcomps = []
                        for c0_ in cs_:
                            if c0_ in vis_:
                                continue
                            kc = []
                            q_ = deque([c0_])
                            vis_.add(c0_)
                            while q_:
                                u_ = q_.popleft()
                                kc.append(u_)
                                for v_ in c_nbrs[u_]:
                                    if v_ in kset and v_ not in vis_:
                                        vis_.add(v_)
                                        q_.append(v_)
                            kcomps.append(kc)
                        if len(kcomps) == 1:
                            for c_ in cs_:
                                assigned_s[c_] = k_
                            continue
                        split_any = True
                        g_ = cov_cache[k_]
                        kcomps.sort(key=len, reverse=True)
                        main_c = None
                        for kc in kcomps:
                            kc_arr = np.asarray(kc, dtype=np.int64)
                            if bool(np.any(shapely.covers(g_, shapely.points(X[kc_arr].astype(float), Y[kc_arr].astype(float))))):
                                main_c = kc
                                break
                        if main_c is None:
                            main_c = kcomps[0]
                        for c_ in main_c:
                            assigned_s[c_] = k_
                    if not split_any:
                        break
                    _bfs_assign(assigned_s, set(got.keys()))
                    got = defaultdict(list)
                    for c_ in cells:
                        got[assigned_s[c_]].append(c_)
            cid_areas = [(rid, shapely.simplify(pieces[j], 1e-6), cs) for j, cs in got.items()]
            if borders == "shared":
                prev_simple[cid] = outline
                comp_cache[cid] = (cid_areas, dict(cid_ni), list(cid_lonely))
            areas.extend(cid_areas)
            for k_ni, v_ni in cid_ni.items():
                no_inside[k_ni] += v_ni
            lonely.extend(cid_lonely)
        if not lonely or borders != "shared" or attempt == 3:
            break
        protect |= {(float(X[c]), float(Y[c])) for c in lonely}
    no_inside["passes"] = attempt + 1
    no_inside["protected"] = len(protect)
    cell_area = np.full(n, -1, dtype=np.int64)
    for k, (_r, _p, pc) in enumerate(areas):
        cell_area[pc] = k
    # When riser_dz split components without dev_cap, expose component IDs in B["part"] so areafile._Crossings
    # honours the riser split and never promotes a vertical drop across a riser to a two-way portal.
    if part is None and riser_dz is not None:
        part = np.full(n, -1, dtype=np.int64)
        for idx_c, (_r, _cid, c_cells, _sq) in enumerate(comps):
            part[c_cells] = idx_c
    out = dict(F, regions=regions, areas=areas, cell_area=cell_area, part=part)
    if report is not None:
        out["borders_report"] = report
    out["pieces_no_inside"] = dict(no_inside)
    return out


def _seed_covered_cells(pieces, X, Y, cells):
    """Direct STRtree seeding for cell centres covered by a convex piece.

    Shapely 2.x STRtree(pieces).query(pts, predicate=P) tests `pts[i] P pieces[j]`,
    so `predicate="covered_by"` (NOT `"covers"`) is required for Point-in-Polygon.
    """
    tree = shapely.STRtree(pieces)
    c_arr = np.asarray(cells, dtype=np.int64)
    pts = shapely.points(X[c_arr].astype(float), Y[c_arr].astype(float))
    ci_hit, pi_hit = tree.query(pts, predicate="covered_by")
    best_p = np.full(len(cells), -1, dtype=np.int64)
    for ci_, pi_ in zip(ci_hit.tolist(), pi_hit.tolist()):
        if best_p[ci_] < 0 or pi_ < best_p[ci_]:
            best_p[ci_] = pi_
    return {cells[ci_]: int(pi_) for ci_, pi_ in enumerate(best_p.tolist()) if pi_ >= 0}


def disconnected_cells(B):
    """Count (areas_with_disconnected_cells, extra_disconnected_cells) over 8-neighbour walked joins inside each area."""
    to, code = B["to"], B["code"]
    bad_areas, bad_cells = 0, 0
    for _rid, _poly, cells in B["areas"]:
        if len(cells) <= 1:
            continue
        cset = set(cells)
        vis = set()
        comps = []
        for c0 in cells:
            if c0 in vis:
                continue
            comp = []
            q = deque([c0])
            vis.add(c0)
            while q:
                u = q.popleft()
                comp.append(u)
                for d in range(8):
                    v = int(to[u, d])
                    if v >= 0 and code[u, d] == WALKED and v in cset and v not in vis:
                        vis.add(v)
                        q.append(v)
            comps.append(comp)
        if len(comps) > 1:
            comps.sort(key=len, reverse=True)
            bad_areas += 1
            bad_cells += sum(len(x) for x in comps[1:])
    return bad_areas, bad_cells


def join_breaks(B):
    """4-neighbour cell pairs inside one area that are NOT walked both ways (the join-aware rule says 0)"""
    ix, iy, to, code, ca = B["ix"], B["iy"], B["to"], B["code"], B["cell_area"]
    pos = {}
    for c in range(B["n"]):
        pos.setdefault((int(ix[c]), int(iy[c]), int(ca[c])), c)
    bad = 0
    for c in range(B["n"]):
        for dx, dy in ((1, 0), (0, 1)):
            v = pos.get((int(ix[c]) + dx, int(iy[c]) + dy, int(ca[c])))
            if v is not None and not (any(int(to[c, d]) == v and code[c, d] == WALKED for d in range(8)) and
                                      any(int(to[v, d]) == c and code[v, d] == WALKED for d in range(8))):
                bad += 1
    return bad


def selftest():
    """MERGE-NOTCH, synthetic: a 32 u square with a 4 u notch out of one corner, cut badly into a 4 u strip (a
    sliver) and a 28 x 32 rectangle; the union has one reflex corner (4, 28), and _resplit re-cuts it from there into two
    convex pieces, both at least 4 u thicker than the strip, covering the same union. The control: a fat pair is left
    alone."""
    sq = box(4, 0, 32, 32)
    strip = box(0, 0, 4, 28)
    out = _resplit([sq, strip], 8, 8.0)
    u0, u1 = shapely.union(sq, strip), shapely.union_all(out)
    w = min(_width(g) for g in out)
    assert (len(out) == 2 and abs(u0.area - u1.area) < 1e-6 and u0.symmetric_difference(u1).area < 1e-6 and
            all(_strict_convex(g, 8) for g in out) and w >= _width(strip) + 4.0), ([g.wkt for g in out], w)
    fat = [box(0, 0, 32, 32), box(32, 0, 64, 32)]
    same = _resplit(fat, 8, 8.0)
    assert all(a.equals(b) for a, b in zip(fat, same)), "control: a fat pair must be left as it is"
    print(f"polyconvex selftest: a 4 u sliver beside a square re-cut into two convex pieces at least {w:.1f} u thick "
          f"(the same union); a fat pair left alone (the control)")
    # The saved exact-wall tolerance failed on a ring whose missing hull area was tiny, but whose turn the loader
    # refused. The old path remains a failing control; exact merges keep the same union as valid convex pieces.
    notch = Polygon([(0, 0), (100, 0), (100, 100), (50, 99.9999), (0, 100)])
    tris = list(shapely.constrained_delaunay_triangles(notch).geoms)
    loose, tight = _merge(tris, 8), _merge(tris, 8, strict=True)
    assert len(loose) == 1 and not _strict_convex(loose[0], 8), [g.wkt for g in loose]
    assert len(tight) > 1 and all(_strict_convex(g, 8) for g in tight), [g.wkt for g in tight]
    assert shapely.union_all(tight).symmetric_difference(notch).area < 1e-6
    good = _merge([box(0, 0, 50, 100), box(50, 0, 100, 100)], 8, strict=True)
    assert len(good) == 1 and _strict_convex(good[0], 8) and good[0].area == 10000
    print(f"polyconvex exact-merge selftest: tiny reflex rejected (old path keeps it); "
          f"{len(tight)} valid pieces preserve its union; convex rectangle still merges")
    # v1 _fast_merge + riser_dz selftest (both ways):
    # (a) _fast_merge rejects tiny float32 reflex notch and merges a clean quad/pipe strip into 1 convex piece
    ftight = _fast_merge(tris, 12)
    assert len(ftight) > 1 and all(_strict_convex(g, 12) for g in ftight), [g.wkt for g in ftight]
    assert shapely.union_all(ftight).symmetric_difference(notch).area < 1e-6
    pipe_quad = Polygon([(0, 0), (120, 0), (120, 32), (0, 32)])
    pipe_tris = list(shapely.constrained_delaunay_triangles(pipe_quad).geoms)
    fpipe = _fast_merge(pipe_tris, 12)
    assert len(fpipe) == 1 and _strict_convex(fpipe[0], 12) and abs(fpipe[0].area - 3840.0) < 1e-6
    # Guard: a strip of 20 collinear triangles (> 16 kMaxCorners raw vertices) merges with <= corners vertices
    many_tris = []
    for k_ in range(20):
        x0_, x1_ = float(k_ * 8), float((k_ + 1) * 8)
        many_tris.append(Polygon([(x0_, 0.0), (x1_, 0.0), (x1_, 8.0)]))
        many_tris.append(Polygon([(x0_, 0.0), (x1_, 8.0), (x0_, 8.0)]))
    fmany = _fast_merge(many_tris, 12)
    assert len(fmany) == 1 and len(fmany[0].exterior.coords) - 1 == 4 and _strict_convex(fmany[0], 12)
    # (b) riser_dz = 8.2 u keeps a smooth 42-deg slope (7.2 u/cell) as ONE component, while splitting a 14 u riser
    n_s = 6
    ix_s = np.arange(n_s, dtype=np.int32)
    iy_s = np.zeros(n_s, dtype=np.int32)
    to_s = np.full((n_s, 8), -1, dtype=np.int32)
    code_s = np.zeros((n_s, 8), dtype=np.uint8)
    for k_ in range(n_s - 1):
        to_s[k_, 0] = k_ + 1; code_s[k_, 0] = WALKED
        to_s[k_ + 1, 4] = k_; code_s[k_ + 1, 4] = WALKED
    z_smooth = np.array([k_ * 7.2 for k_ in range(n_s)], dtype=np.float32)
    F_sm = dict(cell=8.0, n=n_s, ix=ix_s, iy=iy_s, z=z_smooth, to=to_s, code=code_s)
    c_sm = _components(F_sm, _regions(F_sm), riser_dz=8.2)
    assert len(c_sm) == 1, f"smooth 7.2 u/cell slope must stay 1 component, got {len(c_sm)}"
    z_riser = np.array([0.0, 0.0, 0.0, 14.0, 14.0, 14.0], dtype=np.float32)
    F_rs = dict(cell=8.0, n=n_s, ix=ix_s, iy=iy_s, z=z_riser, to=to_s, code=code_s)
    c_rs = _components(F_rs, _regions(F_rs), riser_dz=8.2)
    assert len(c_rs) == 2, f"14 u vertical riser must split into 2 components, got {len(c_rs)}"
    # (c) stacked floors > 18 u apart at the same (ix, iy) stay in separate regions
    F_stk = dict(cell=8.0, n=2, ix=np.array([0, 0], np.int32), iy=np.array([0, 0], np.int32),
                 z=np.array([0.0, 128.0], np.float32), to=np.array([[1] + [-1] * 7, [-1] * 8], np.int32),
                 code=np.array([[WALKED] + [0] * 7, [0] * 8], np.uint8))
    assert len(_regions(F_stk)) == 2, "stacked floors at same (ix, iy) must stay in separate regions"
    # (d) walled 1-cell alcove & contiguity test (Highrise Case #14 repro):
    # A 1-cell alcove (0,0) only walked North to (0,1) must stay in the contiguous piece owning (0,1), NEVER jump
    # across a solid wall to a closer Euclidean piece, and every resulting area must have 0 disconnected cells.
    import tempfile
    if str(Path(__file__).resolve().parents[1]) not in sys.path:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import bnav as _bnav
    # U-shaped hallway around a solid wall at (1,0): left arm x=0..1,y=1..2; alcove (0,0) only joined N to (0,1);
    # right arm x=2..3,y=0..2 joined along y=1..2.
    coords_c = [(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 0), (2, 1), (2, 2), (3, 0), (3, 1), (3, 2)]
    idx_c = {xy: i for i, xy in enumerate(coords_c)}
    rows_c = []
    for xy in coords_c:
        x_, y_ = xy
        to_c = [-1] * 8
        cd_c = [2] * 8
        wd_c = [0] * 8
        for d_, (dx_, dy_) in enumerate(_bnav.DIRS):
            nx_, ny_ = x_ + dx_, y_ + dy_
            # Keep solid wall between (0,0) and anything except (0,1)
            if xy == (0, 0) and (nx_, ny_) != (0, 1):
                continue
            if (nx_, ny_) == (0, 0) and xy != (0, 1):
                continue
            if (nx_, ny_) in idx_c:
                to_c[d_] = idx_c[(nx_, ny_)]
                cd_c[d_] = WALKED
                wd_c[d_] = 1
        rows_c.append((x_, y_, 0.0, to_c, cd_c, wd_c))
    with tempfile.TemporaryDirectory() as _td:
        p_nav = Path(_td) / "contig.nav"
        p_nav.write_bytes(_bnav.pack_floor("contig_test", 8.0, rows_c))
        Bc = build_convex(str(p_nav), corners=8, borders="shared", fast_merge=True)
        ba, bc = disconnected_cells(Bc)
        assert (ba, bc) == (0, 0), f"contig selftest: expected (0,0) disconnected cells, got {(ba, bc)}"
        ca_c = Bc["cell_area"]
        assert ca_c[idx_c[(0, 0)]] != ca_c[idx_c[(2, 0)]], (
            f"alcove (0,0) assigned across wall to right arm (2,0): area={ca_c[idx_c[(0,0)]]}")
        assert len(Bc["areas"][int(ca_c[idx_c[(0, 0)]])][2]) == 1 or ca_c[idx_c[(0, 0)]] == ca_c[idx_c[(0, 1)]], (
            f"alcove (0,0) must be its own area or share (0,1)'s area: area={ca_c[idx_c[(0,0)]]} vs N area={ca_c[idx_c[(0,1)]]}")
    # Direct covered_by seeding guard (Shapely 2.x STRtree.query tests pts[i] P pieces[j]):
    # interior points must seed directly (never 0 hits), exterior point must remain unseeded for BFS.
    seed_pieces = [Polygon([(0, 0), (16, 0), (16, 16), (0, 16)]), Polygon([(24, 0), (40, 0), (40, 16), (24, 16)])]
    sx_ = np.array([8.0, 32.0, 20.0], dtype=float)
    sy_ = np.array([8.0, 8.0, 8.0], dtype=float)
    seeded = _seed_covered_cells(seed_pieces, sx_, sy_, [0, 1, 2])
    assert seeded == {0: 0, 1: 1}, f"direct covered_by seeding failed: got {seeded}, want {{0: 0, 1: 1}}"
    print("polyconvex v1 selftest: _fast_merge rejects reflex & merges pipe quad; riser_dz=8.2 keeps 7.2 u slope "
          "& splits 14 u riser; stacked floors stay split; walled-alcove contiguity (0 disconnected); "
          "STRtree covered_by direct seeding: PASS")


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "selftest":
    selftest()

if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "compare":
    import random
    import tempfile
    import areafile as af
    import planner as pl
    nav, links = sys.argv[2], sys.argv[3]
    pairs = int(sys.argv[4]) if len(sys.argv) > 4 else 300
    seed = int(sys.argv[5]) if len(sys.argv) > 5 else 1
    out = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name in ("shared", "convex"):
            t0 = time.time()
            data = af.build(nav, links, builder=name)
            tb = time.time() - t0
            bna = Path(tmp) / f"{name}.bna"; bna.write_bytes(data)
            info = af.read(data, nav)
            B = build_convex(nav, borders="shared" if name == "shared" else "own")
            P = pl.Planner(bna, nav)
            ncell = np.bincount(P.cells, minlength=len(P.areas))
            F = P.F
            Xc, Yc, Zc = F["ix"] * F["cell"], F["iy"] * F["cell"], F["z"]
            rng = random.Random(seed)
            res, tq = [], 0.0
            for _ in range(pairs):
                s_, t_ = rng.sample(range(F["n"]), 2)
                q0 = time.perf_counter()
                path, cost = P.route(np.array([Xc[s_], Yc[s_], Zc[s_]], dtype=float), np.array([Xc[t_], Yc[t_], Zc[t_]], dtype=float))
                tq += time.perf_counter() - q0
                res.append((path is not None, cost if path is not None else None))
            routed, off, ratios = pl.steer_check(P, pairs, seed)
            big = float(ncell[ncell >= 100].sum()) / float(ncell.sum())
            sizes = np.array([Polygon(P.poly[k]).area for k in range(len(P.areas))])
            out[name] = dict(areas=info["counts"]["areas"], portals=info["counts"]["portals"], bytes=len(data), build_s=round(tb, 1),
                             cells_median=float(np.median(ncell)), cells_p90=float(np.percentile(ncell, 90)),
                             area_u2_median=float(np.median(sizes)), area_u2_p90=float(np.percentile(sizes, 90)),
                             floor_in_100plus=round(big, 3), one_cell_thin=None, join_breaks=join_breaks(B),
                             no_area_cells=int(np.sum(B["cell_area"] < 0)), route_ms=round(1000 * tq / pairs, 2), res=res,
                             steer_routed=routed, steer_leave=off, len_median=round(float(np.median(ratios)), 3),
                             len_worst=round(float(max(ratios)), 3))
    a, b = out["shared"], out["convex"]
    reach = sum(1 for x, y in zip(a["res"], b["res"]) if x[0] == y[0])
    for name in ("shared", "convex"):
        o = out[name]
        print(f"{name}: areas {o['areas']}, portals {o['portals']}, file {o['bytes']} B, build {o['build_s']} s; cells/area median "
              f"{o['cells_median']:.0f} p90 {o['cells_p90']:.0f}; area u2 median {o['area_u2_median']:.0f} p90 {o['area_u2_p90']:.0f}; "
              f"floor in areas of 100+ cells {o['floor_in_100plus']}; join breaks {o['join_breaks']}; cells in no area "
              f"{o['no_area_cells']}; route {o['route_ms']} ms; steer over {o['steer_routed']} routed: leave areas {o['steer_leave']}, "
              f"length / grid shortest walk median {o['len_median']} worst {o['len_worst']}")
    print(f"reachability equal shared vs convex: {reach} of {pairs}")
