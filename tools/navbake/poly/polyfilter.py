"""Navmesh v1 Reset cell pre-filter & link re-attachment (docs/plans/navmesh-v1-reset.md, Phase 1).

Map-agnostic pre-filter applied before polygonization:
  1. Drop stance == 3 (prone-only) cells (bots still go prone tactically on normal floor).
  2. Protect any live cell that holds a spawn/waypoint anchor or a live link endpoint (floor or typed).
  3. Drop non-connecting 1-cell stance == 2 (crouch) wall/prop fringes; keep crouch components that
     connect >= 2 distinct standing components, have >= 2-cell interior thickness, or hold a protected anchor.
  4. Drop unprotected < min_island_cells (default 8) isolated islands; protect islands with any anchor.
  5. Clear any remaining non-protected cell left with zero walked joins out.

Also provides reattach_floor_links() to strip cleared link members and remap from_region/to_region
after _regions(F) runs on the filtered floor (so botnav_poly.hpp never sees a kNoArea link member).

Usage: python tools/navbake/poly/polyfilter.py selftest"""
import json
import sys
from collections import defaultdict, deque
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import polyareas  # noqa: E402

WALKED = 1
GLASS = 5


def prune_directed_sinks(F, clear, *, links_data=None, typed_data=None, protect_points=None, max_sink_cells=256):
    """Prune non-spawn < max_sink_cells downhill-only rock pockets with zero directed exit to the main spawn SCC.

    Runs iterative Tarjan/Kosaraju SCC over the directed WALKED + GLASS (+ live link) graph on ~clear cells,
    then reverse-BFS from the main spawn SCC. Any non-spawn SCC of size < max_sink_cells that cannot reach
    the main SCC via any directed path is marked cleared (removing all incoming downhill joins into it).
    """
    n = int(F["n"])
    if n == 0 or not max_sink_cells or max_sink_cells <= 0:
        return clear, dict(pruned_sink_sccs=0, pruned_sink_cells=0)

    ix, iy, z, to, code, cell = F["ix"], F["iy"], F["z"], F["to"], F["code"], float(F["cell"])
    X, Y = ix.astype(float) * cell, iy.astype(float) * cell
    live_ids = np.flatnonzero(~clear)
    if len(live_ids) == 0:
        return clear, dict(pruned_sink_sccs=0, pruned_sink_cells=0)

    live_set = set(int(c) for c in live_ids.tolist())
    adj = defaultdict(list)
    rev = defaultdict(list)

    for c in live_ids.tolist():
        c = int(c)
        cix, ciy = int(ix[c]), int(iy[c])
        for d in range(8):
            cd = int(code[c, d])
            if cd != WALKED and cd != GLASS:
                continue
            v = int(to[c, d])
            if v in live_set and abs(int(ix[v]) - cix) <= 1 and abs(int(iy[v]) - ciy) <= 1:
                adj[c].append(v)
                rev[v].append(c)

    by_xy = None
    if links_data is not None:
        for L in links_data.get("links", ()):
            for c, d in L.get("members", ()):
                c, d = int(c), int(d)
                if c in live_set:
                    v = int(to[c, d])
                    if v in live_set and v != c:
                        adj[c].append(v)
                        rev[v].append(c)

    if typed_data is not None or protect_points:
        by_xy = defaultdict(list)
        for c in live_ids.tolist():
            by_xy[(int(ix[c]), int(iy[c]))].append(int(c))

    if typed_data is not None:
        for T in typed_data.get("links", ()):
            src = T.get("src")
            ld = (T.get("landing") or (None,))[0]
            if src is None or ld is None or len(src) < 3 or len(ld) < 3:
                continue
            sgx, sgy = int(round(float(src[0]) / cell)), int(round(float(src[1]) / cell))
            shits = [c for c in by_xy.get((sgx, sgy), ()) if abs(float(z[c]) - float(src[2])) <= 18.0]
            lgx, lgy = int(round(float(ld[0]) / cell)), int(round(float(ld[1]) / cell))
            lhits = [c for c in by_xy.get((lgx, lgy), ()) if abs(float(z[c]) - float(ld[2])) <= 18.0]
            if shits and lhits:
                u = min(shits, key=lambda c: abs(float(z[c]) - float(src[2])))
                v = min(lhits, key=lambda c: abs(float(z[c]) - float(ld[2])))
                if u != v:
                    adj[u].append(v)
                    rev[v].append(u)

    spawn_cells = set()
    if protect_points and by_xy is not None:
        for px, py, pz in protect_points:
            gx, gy = int(round(float(px) / cell)), int(round(float(py) / cell))
            best = None
            for dx in (-2, -1, 0, 1, 2):
                for dy in (-2, -1, 0, 1, 2):
                    for c in by_xy.get((gx + dx, gy + dy), ()):
                        if abs(float(z[c]) - float(pz)) <= 18.0:
                            d2 = (X[c] - float(px)) ** 2 + (Y[c] - float(py)) ** 2
                            if best is None or d2 < best[0]:
                                best = (d2, c)
            if best is not None:
                spawn_cells.add(best[1])

    # Iterative Kosaraju SCC on live_ids
    vis = set()
    order = []
    for s in live_ids.tolist():
        s = int(s)
        if s in vis:
            continue
        vis.add(s)
        stk = [(s, 0)]
        while stk:
            u, idx = stk[-1]
            nbrs = adj.get(u, ())
            if idx < len(nbrs):
                stk[-1] = (u, idx + 1)
                v = nbrs[idx]
                if v not in vis:
                    vis.add(v)
                    stk.append((v, 0))
            else:
                stk.pop()
                order.append(u)

    comp_of = {}
    sccs = []
    for s in reversed(order):
        if s in comp_of:
            continue
        cid = len(sccs)
        comp_of[s] = cid
        cur = []
        q = deque([s])
        while q:
            u = q.popleft()
            cur.append(u)
            for v in rev.get(u, ()):
                if v not in comp_of:
                    comp_of[v] = cid
                    q.append(v)
        sccs.append(cur)

    if not sccs:
        return clear, dict(pruned_sink_sccs=0, pruned_sink_cells=0)

    # Identify main spawn SCC (highest spawn count, tie-broken by largest cell count)
    if spawn_cells:
        main_cid = max(
            range(len(sccs)),
            key=lambda cid: (sum(1 for c in sccs[cid] if c in spawn_cells), len(sccs[cid])),
        )
    else:
        main_cid = max(range(len(sccs)), key=lambda cid: len(sccs[cid]))

    # Reverse BFS from main_cid to find every cell with a directed path back to the main SCC
    can_reach_main = set(sccs[main_cid])
    rq = deque(sccs[main_cid])
    while rq:
        u = rq.popleft()
        for p in rev.get(u, ()):
            if p not in can_reach_main:
                can_reach_main.add(p)
                rq.append(p)

    main_size = len(sccs[main_cid])
    pruned_sccs = 0
    pruned_cells = 0
    for cid, sc in enumerate(sccs):
        if cid == main_cid or len(sc) >= max_sink_cells or len(sc) >= main_size:
            continue
        if sc[0] in can_reach_main:
            continue
        if any(c in spawn_cells for c in sc):
            continue
        for c in sc:
            clear[c] = True
        pruned_sccs += 1
        pruned_cells += len(sc)

    return clear, dict(pruned_sink_sccs=pruned_sccs, pruned_sink_cells=pruned_cells)


def load_anchor_points(path):
    """Load (x, y, z) anchor/spawn/waypoint coordinates from a JSON file (dict or list of dicts/coords)."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    items = data.values() if isinstance(data, dict) else data
    pts = []
    for item in items:
        if isinstance(item, dict):
            pos = item.get("origin") or item.get("pos") or item.get("point")
            if pos and len(pos) >= 3:
                pts.append((float(pos[0]), float(pos[1]), float(pos[2])))
        elif isinstance(item, (list, tuple)) and len(item) >= 3:
            pts.append((float(item[0]), float(item[1]), float(item[2])))
    return pts


def filter_cells(F, stance_cls=None, base_clear=None, links_data=None, typed_data=None,
                 protect_points=None, min_island_cells=8, drop_prone=True, drop_crouch_fringe=True,
                 prune_sinks=True, max_sink_cells=256):
    """Apply the v1 stance & island filter to floor dict F (polyareas.load).

    Returns (clear_mask: np.ndarray[bool], stats: dict). Completely map-agnostic.
    """
    n = int(F["n"])
    ix, iy, z, to, code, cell = F["ix"], F["iy"], F["z"], F["to"], F["code"], float(F["cell"])
    X, Y = ix.astype(float) * cell, iy.astype(float) * cell

    base = polyareas.cleared(F) if base_clear is None else np.asarray(base_clear, dtype=bool).copy()
    clear = base.copy()
    scls = None if stance_cls is None else np.asarray(stance_cls, dtype=np.int64)

    # 1. Drop prone-only (stance == 3)
    dropped_prone = 0
    if drop_prone and scls is not None:
        mask_p = (~clear) & (scls == 3)
        dropped_prone = int(mask_p.sum())
        clear[mask_p] = True

    # 2. Collect protected cells (live link endpoints + external spawn/waypoint anchor points)
    protected = set()
    if links_data is not None:
        for L in links_data.get("links", ()):
            for c, d in L.get("members", ()):
                c, d = int(c), int(d)
                if 0 <= c < n and not clear[c]:
                    t = int(to[c, d])
                    if 0 <= t < n and not clear[t]:
                        protected.add(c)
                        protected.add(t)

    by_xy = None
    if typed_data is not None or protect_points:
        by_xy = defaultdict(list)
        for c in np.flatnonzero(~clear):
            by_xy[(int(ix[c]), int(iy[c]))].append(int(c))

    if typed_data is not None:
        for T in typed_data.get("links", ()):
            src = T.get("src")
            if src is not None and len(src) >= 3:
                gx, gy = int(round(float(src[0]) / cell)), int(round(float(src[1]) / cell))
                hits = [c for c in by_xy.get((gx, gy), ())
                        if abs(X[c] - float(src[0])) <= 0.01 and abs(Y[c] - float(src[1])) <= 0.01
                        and abs(float(z[c]) - float(src[2])) <= 0.01]
                if len(hits) == 1:
                    protected.add(hits[0])
            ld = (T.get("landing") or (None,))[0]
            if ld is not None and len(ld) >= 3:
                gx, gy = int(round(float(ld[0]) / cell)), int(round(float(ld[1]) / cell))
                hits = [c for c in by_xy.get((gx, gy), ()) if abs(float(z[c]) - float(ld[2])) <= 18.0]
                if hits:
                    protected.add(min(hits, key=lambda c: abs(float(z[c]) - float(ld[2]))))

    if protect_points:
        for px, py, pz in protect_points:
            gx, gy = int(round(float(px) / cell)), int(round(float(py) / cell))
            best = None
            for dx in (-2, -1, 0, 1, 2):
                for dy in (-2, -1, 0, 1, 2):
                    for c in by_xy.get((gx + dx, gy + dy), ()):
                        if abs(float(z[c]) - float(pz)) <= 18.0:
                            d2 = (X[c] - float(px)) ** 2 + (Y[c] - float(py)) ** 2
                            if best is None or d2 < best[0]:
                                best = (d2, c)
            if best is not None:
                protected.add(best[1])

    # 3. Crouch (stance == 2) fringe filter
    dropped_crouch = kept_crouch = dropped_crouch_comps = kept_crouch_comps = 0
    if drop_crouch_fringe and scls is not None:
        def two_way_4(a, b):
            if clear[a] or clear[b]:
                return False
            if abs(int(ix[a]) - int(ix[b])) + abs(int(iy[a]) - int(iy[b])) != 1:
                return False
            ab = any(int(to[a, d]) == b and code[a, d] == WALKED for d in range(8))
            ba = any(int(to[b, d]) == a and code[b, d] == WALKED for d in range(8))
            return ab and ba

        def adj_walked(a):
            out = []
            for d in range(8):
                v = int(to[a, d])
                if v >= 0 and code[a, d] == WALKED and not clear[v]:
                    if abs(int(ix[v]) - int(ix[a])) <= 1 and abs(int(iy[v]) - int(iy[a])) <= 1:
                        out.append(v)
            return out

        stand_comp = np.full(n, -1, dtype=np.int64)
        sc_id = 0
        for s in np.flatnonzero((~clear) & (scls == 1)):
            s = int(s)
            if stand_comp[s] >= 0:
                continue
            stand_comp[s] = sc_id
            q = deque([s])
            while q:
                c = q.popleft()
                for v in adj_walked(c):
                    if scls[v] == 1 and stand_comp[v] < 0 and two_way_4(c, v):
                        stand_comp[v] = sc_id
                        q.append(v)
            sc_id += 1

        crouch_vis = np.zeros(n, dtype=bool)
        for s in np.flatnonzero((~clear) & (scls == 2)):
            s = int(s)
            if crouch_vis[s]:
                continue
            comp = []
            crouch_vis[s] = True
            q = deque([s])
            while q:
                c = q.popleft()
                comp.append(c)
                for v in adj_walked(c):
                    if scls[v] == 2 and not crouch_vis[v]:
                        crouch_vis[v] = True
                        q.append(v)
            has_prot = any(c in protected for c in comp)
            touched_sc = set()
            for c in comp:
                for v in adj_walked(c):
                    if scls[v] == 1 and stand_comp[v] >= 0:
                        touched_sc.add(int(stand_comp[v]))
            at_c = {(int(ix[c]), int(iy[c])) for c in comp}
            has_interior = any(
                all((int(ix[c]) + dx, int(iy[c]) + dy) in at_c for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)))
                for c in comp
            )
            if has_prot or len(touched_sc) >= 2 or has_interior:
                kept_crouch += len(comp)
                kept_crouch_comps += 1
            else:
                for c in comp:
                    clear[c] = True
                dropped_crouch += len(comp)
                dropped_crouch_comps += 1

    # 4. Small island filter (< min_island_cells), protecting any island holding a spawn/link anchor
    dropped_islands = dropped_island_cells = protected_islands = 0
    if min_island_cells and min_island_cells > 1:
        F_tmp = polyareas.apply_clear(F, clear)
        to_t, code_t = F_tmp["to"], F_tmp["code"]
        undir = defaultdict(list)
        for c in np.flatnonzero(~clear):
            c = int(c)
            for d in range(8):
                v = int(to_t[c, d])
                if v >= 0 and code_t[c, d] == WALKED and not clear[v]:
                    if abs(int(ix[v]) - int(ix[c])) <= 1 and abs(int(iy[v]) - int(iy[c])) <= 1:
                        undir[c].append(v)
                        undir[v].append(c)
        vis = np.zeros(n, dtype=bool)
        for s in np.flatnonzero(~clear):
            s = int(s)
            if vis[s]:
                continue
            comp = []
            vis[s] = True
            q = deque([s])
            while q:
                c = q.popleft()
                comp.append(c)
                for v in undir.get(c, ()):
                    if not vis[v]:
                        vis[v] = True
                        q.append(v)
            if len(comp) < min_island_cells:
                if any(c in protected for c in comp):
                    protected_islands += 1
                else:
                    for c in comp:
                        clear[c] = True
                    dropped_islands += 1
                    dropped_island_cells += len(comp)

    # 4b. Directed Tarjan/Kosaraju SCC sink pruning (clear < max_sink_cells downhill-only dead-end pockets)
    pruned_sink_sccs = pruned_sink_cells = 0
    if prune_sinks and max_sink_cells and max_sink_cells > 0:
        clear, s_stats = prune_directed_sinks(
            F, clear, links_data=links_data, typed_data=typed_data,
            protect_points=protect_points, max_sink_cells=max_sink_cells,
        )
        pruned_sink_sccs = int(s_stats["pruned_sink_sccs"])
        pruned_sink_cells = int(s_stats["pruned_sink_cells"])

    # 5. Clear non-protected cells left with zero walked joins out after pruning
    F_fin = polyareas.apply_clear(F, clear)
    no_out = (~np.any((F_fin["code"] == WALKED) & (F_fin["to"] >= 0), axis=1)) & (~clear)
    extra_isolated = 0
    for c in np.flatnonzero(no_out):
        c = int(c)
        if c not in protected:
            clear[c] = True
            extra_isolated += 1

    stats = dict(
        total_cells=n,
        base_live=int((~base).sum()),
        final_live=int((~clear).sum()),
        dropped_prone=dropped_prone,
        dropped_crouch=dropped_crouch,
        dropped_crouch_comps=dropped_crouch_comps,
        kept_crouch=kept_crouch,
        kept_crouch_comps=kept_crouch_comps,
        dropped_islands=dropped_islands,
        dropped_island_cells=dropped_island_cells,
        protected_islands=protected_islands,
        pruned_sink_sccs=pruned_sink_sccs,
        pruned_sink_cells=pruned_sink_cells,
        extra_isolated=extra_isolated,
        protected_cells=len(protected),
    )
    return clear, stats


def reattach_floor_links(links_data, F, cell_area, region_of_cell):
    """Filter cleared link members and remap (from_region, to_region) to current regions after filtering.

    Returns (reattached_links: list[dict], stats: dict).
    """
    to = F["to"]
    out = []
    links_kept = links_dropped = members_dropped = 0
    for L in links_data.get("links", ()):
        live_m = []
        for c, d in L.get("members", ()):
            c, d = int(c), int(d)
            t = int(to[c, d])
            if cell_area[c] >= 0 and t >= 0 and cell_area[t] >= 0:
                live_m.append((c, t, d))
            else:
                members_dropped += 1
        if not live_m:
            links_dropped += 1
            continue
        by_rr = defaultdict(list)
        for c, t, d in live_m:
            fr, tr = int(region_of_cell[c]), int(region_of_cell[t])
            if fr >= 0 and tr >= 0:
                by_rr[(fr, tr)].append([c, d])
        for (fr, tr), ms in by_rr.items():
            L2 = dict(L)
            L2["from_region"] = fr
            L2["to_region"] = tr
            L2["members"] = ms
            out.append(L2)
            links_kept += 1
    return out, dict(links_kept=links_kept, links_dropped=links_dropped, members_dropped=members_dropped)


def _make_synth_floor(specs, cell=8.0):
    """Build a synthetic floor dict F from [(ix, iy, z, stance), ...] with automatic 4-neighbour two-way walked joins
    between adjacent cells whose |dz| <= 18 u."""
    n = len(specs)
    ix = np.array([s[0] for s in specs], dtype=np.int32)
    iy = np.array([s[1] for s in specs], dtype=np.int32)
    z = np.array([s[2] for s in specs], dtype=np.float32)
    sc = np.array([s[3] for s in specs], dtype=np.int64)
    to = np.full((n, 8), -1, dtype=np.int32)
    code = np.zeros((n, 8), dtype=np.uint8)
    at = {(int(ix[c]), int(iy[c])): c for c in range(n)}
    dirs = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
    for c in range(n):
        for d, (dx, dy) in enumerate(dirs):
            if abs(dx) + abs(dy) != 1:
                continue
            v = at.get((int(ix[c]) + dx, int(iy[c]) + dy))
            if v is not None and abs(float(z[c]) - float(z[v])) <= 18.0:
                to[c, d] = v
                code[c, d] = WALKED
    return dict(cell=cell, n=n, ix=ix, iy=iy, z=z, to=to, code=code), sc, at


def selftest():
    """Both-way synthetic tests (zero .nav files needed):
    (1) Prone cells dropped; 1-cell crouch wall fringe dropped; crouch bridge connecting 2 standing comps KEPT;
        3x3 crouch interior KEPT.
    (2) Unprotected <8-cell island dropped; <8-cell island holding a link endpoint OR spawn anchor PROTECTED.
    (3) reattach_floor_links drops cleared members and remaps from_region/to_region cleanly."""
    specs = []
    # Main standing slab A: x=0..3, y=0..3 (16 cells)
    for x in range(4):
        for y in range(4):
            specs.append((x, y, 0.0, 1))
    # Prone-only strip attached on y=-1: x=0..3 (4 cells, must drop)
    for x in range(4):
        specs.append((x, -1, 0.0, 3))
    # 1-cell crouch wall fringe on x=-1: y=0..2 (3 cells, touches only slab A -> must drop)
    for y in range(3):
        specs.append((-1, y, 0.0, 2))
    # Crouch bridge on x=4, y=1 connecting slab A to standing slab B (x=5..8, y=0..3) -> must KEEP
    specs.append((4, 1, 0.0, 2))
    for x in range(5, 9):
        for y in range(4):
            specs.append((x, y, 0.0, 1))
    # 3x3 crouch room attached to slab B on y=4..6, x=5..7 (has interior cell (6,5) -> must KEEP)
    for x in range(5, 8):
        for y in range(4, 7):
            specs.append((x, y, 0.0, 2))
    # Unprotected 4-cell standing island at x=20..21, y=0..1 -> must DROP
    for x in (20, 21):
        for y in (0, 1):
            specs.append((x, y, 0.0, 1))
    # Protected 4-cell standing island at x=30..31, y=0..1 (spawn anchor) -> must KEEP
    for x in (30, 31):
        for y in (0, 1):
            specs.append((x, y, 0.0, 1))
    # Protected 3-cell standing island at x=40..42, y=0 (link endpoint) -> must KEEP
    for x in (40, 41, 42):
        specs.append((x, 0, 0.0, 1))

    F, sc, at = _make_synth_floor(specs)
    # Add a long-jump link from slab B (8, 0) east (d=0) to island (40, 0), and a return link (42, 0) -> (8, 0)
    # so (40..42, 0) is an escapable link-protected island (not a dead-end sink), plus a dead link from prone (0, -1)
    src_l, dst_l = at[(8, 0)], at[(40, 0)]
    F["to"][src_l, 0] = dst_l
    F["code"][src_l, 0] = WALKED
    ret_l = at[(42, 0)]
    F["to"][ret_l, 4] = src_l
    F["code"][ret_l, 4] = WALKED
    prone_c = at[(0, -1)]
    links = {"links": [
        {"kind": "drop", "d": 0, "from_region": 99, "to_region": 88, "members": [[src_l, 0]]},
        {"kind": "drop", "d": 4, "from_region": 88, "to_region": 99, "members": [[ret_l, 4]]},
        {"kind": "drop", "d": 2, "from_region": 77, "to_region": 66, "members": [[prone_c, 2]]},
    ]}
    spawn_pts = [(30.0 * 8.0, 0.0, 0.0), (1.0 * 8.0, 1.0 * 8.0, 0.0)]

    clear, st = filter_cells(F, stance_cls=sc, links_data=links, protect_points=spawn_pts, min_island_cells=8)
    assert st["dropped_prone"] == 4, st
    assert all(clear[at[(x, -1)]] for x in range(4)), "prone cells must be cleared"
    assert all(clear[at[(-1, y)]] for y in range(3)), "1-cell crouch wall fringe must be cleared"
    assert not clear[at[(4, 1)]], "crouch bridge connecting 2 standing comps must be kept"
    assert all(not clear[at[(x, y)]] for x in range(5, 8) for y in range(4, 7)), "3x3 crouch room must be kept"
    assert all(clear[at[(x, y)]] for x in (20, 21) for y in (0, 1)), "unprotected <8-cell island must be dropped"
    assert all(not clear[at[(x, y)]] for x in (30, 31) for y in (0, 1)), "spawn-protected <8-cell island must be kept"
    assert all(not clear[at[(x, 0)]] for x in (40, 41, 42)), "link-protected <8-cell island must be kept"
    assert st["protected_islands"] == 2 and st["dropped_islands"] == 1, st

    # Re-attach links after clearing
    F2 = polyareas.apply_clear(F, clear)
    ca = np.where(~clear, 0, -1)
    reg = np.where(~clear, 1, -1)
    reg[dst_l] = 2
    reg[ret_l] = 2
    rl, rst = reattach_floor_links(links, F2, ca, reg)
    assert len(rl) == 2 and rst["links_kept"] == 2 and rst["links_dropped"] == 1, (rl, rst)

    # Test 4 (Directed Tarjan/Kosaraju SCC sink pruning KG+KB):
    # Main 6x6 slab at z=16, downhill-only 4-cell rock crevice pocket at z=0 (NO exit back -> MUST prune),
    # downhill 4-cell escapable pocket at z=0 WITH typed mantle link back to main (-> MUST keep),
    # elevated 4-cell spawn perch at z=32 with one-way drop INTO main (-> MUST keep).
    s_specs = []
    for x in range(6):
        for y in range(6):
            s_specs.append((x, y, 16.0, 1))
    for x in (6, 7):
        for y in (0, 1):
            s_specs.append((x, y, 0.0, 1))  # dead-end roach-motel sink (4 cells)
    for x in (6, 7):
        for y in (4, 5):
            s_specs.append((x, y, 0.0, 1))  # escapable pocket with typed mantle back (4 cells)
    for x in (-2, -1):
        for y in (0, 1):
            s_specs.append((x, y, 32.0, 1))  # elevated perch dropping into main (4 cells)
    Fs, scs, ats = _make_synth_floor(s_specs)
    # Remove uphill edges from both z=0 pockets back to x=5 (z=16), keeping downhill x=5 -> x=6!
    for y in (0, 1, 4, 5):
        c_lo = ats[(6, y)]
        for d in range(8):
            if int(Fs["to"][c_lo, d]) == ats[(5, y)]:
                Fs["to"][c_lo, d] = -1
                Fs["code"][c_lo, d] = 2
    # Remove uphill edges from x=0 (z=16) up to perch x=-1 (z=32), keeping downhill x=-1 -> x=0!
    for y in (0, 1):
        c_main = ats[(0, y)]
        for d in range(8):
            if int(Fs["to"][c_main, d]) == ats[(-1, y)]:
                Fs["to"][c_main, d] = -1
                Fs["code"][c_main, d] = 2
    typed_esc = {"links": [{"src": [6.0 * 8.0, 4.0 * 8.0, 0.0], "landing": [[5.0 * 8.0, 4.0 * 8.0, 16.0]]}]}
    clr_s, st_s = filter_cells(
        Fs, stance_cls=scs, typed_data=typed_esc, protect_points=[(2.0 * 8.0, 2.0 * 8.0, 16.0)],
        min_island_cells=8, prune_sinks=True, max_sink_cells=32,
    )
    assert st_s["pruned_sink_sccs"] == 1 and st_s["pruned_sink_cells"] == 4, st_s
    assert all(clr_s[ats[(x, y)]] for x in (6, 7) for y in (0, 1)), "KB dead-end rock sink must be pruned"
    assert all(not clr_s[ats[(x, y)]] for x in (6, 7) for y in (4, 5)), "KG link-escapable pocket must be kept"
    assert all(not clr_s[ats[(x, y)]] for x in (-2, -1) for y in (0, 1)), "KG elevated drop-in perch must be kept"

    print(f"polyfilter selftest PASS: dropped_prone={st['dropped_prone']}, dropped_crouch={st['dropped_crouch']}, "
          f"kept_crouch={st['kept_crouch']}, dropped_islands={st['dropped_islands']}, "
          f"protected_islands={st['protected_islands']}, pruned_sinks={st_s['pruned_sink_sccs']}({st_s['pruned_sink_cells']}c), "
          f"reattached={rst}")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "selftest":
        selftest()
    else:
        print(__doc__)
