"""N1d exact-wall junctions: bounded, bilateral moves of a same-region shared border's endpoint.

Raw cell-side lookup has already run. Canonical identities stay raw; computed and baseline geometry move together.
No seams or multi-border junctions. A caller must recompute from raw geometry with a rejected junction blocked if
either component later falls back. Limits are fixed before the build: three contiguous crossing points spanning at
least one cell, within 1/64 u of a line; move and extrapolation at most one cell; paired intersections within 1/64 u.
"""
from collections import defaultdict
import math

import shapely
from shapely.geometry import LineString, Point, Polygon

RESOLUTION = 1.0 / 64
POOL_JUNCTIONS = False    # wallfit (C), spec: both sides short of 3 crossings, together one line; areafile's wallfit
POOL_REFUSED = defaultdict(int)


def _pool(near_a, near_b, p, inner, cell):
    """wallfit (C): ((q, residual), None) or (None, why). near_a, near_b: each side's measured crossings at the
    junction, nearest first (1-2 each). Together >= 3, spanning >= one cell, all within RESOLUTION of the line through
    the two outermost; q is that line's intersection with the shared line's last segment (p -> inner), between the two
    sides' nearest crossings (within RESOLUTION), within one cell of p and never past the next shared vertex."""
    pts = list(reversed(near_a)) + list(near_b)
    if len(pts) < 3:
        return None, "pool_count"
    a, b = pts[0], pts[-1]
    if math.dist(a, b) < cell - 1e-6:
        return None, "pool_span"
    res = max(LineString([a, b]).distance(Point(x)) for x in pts)
    if res > RESOLUTION:
        return None, "pool_line"
    v, w = (b[0] - a[0], b[1] - a[1]), (inner[0] - p[0], inner[1] - p[1])
    lv, lw = math.hypot(*v), math.hypot(*w)
    den = _cross(v, w)
    if not lv or not lw or abs(den) <= 1e-8 * lv * lw:
        return None, "pool_parallel"
    t = _cross((p[0] - a[0], p[1] - a[1]), w) / den
    q = (a[0] + t * v[0], a[1] + t * v[1])
    along = ((q[0] - p[0]) * w[0] + (q[1] - p[1]) * w[1]) / lw
    if math.dist(q, p) > cell + 1e-9 or along >= lw - 1e-6:
        return None, "pool_local"
    ta = ((near_a[0][0] - a[0]) * v[0] + (near_a[0][1] - a[1]) * v[1]) / lv
    tb = ((near_b[0][0] - a[0]) * v[0] + (near_b[0][1] - a[1]) * v[1]) / lv
    if not (min(ta, tb) - RESOLUTION <= t * lv <= max(ta, tb) + RESOLUTION):
        return None, "pool_between"
    return (q, res), None


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _run(points, cell):
    if points is None or len(points) < 3:
        return None
    # These are actual contiguous solid-fit crossings from raw-side lookup, not inserted corner-box vertices.
    a, b = points[0], points[-1]
    if math.dist(a, b) < cell - 1e-6 or max(LineString([a, b]).distance(Point(p)) for p in points) > RESOLUTION:
        return None
    return a, b


def _intersection(a, b, p, inner, cell):
    v, w = (b[0] - a[0], b[1] - a[1]), (inner[0] - p[0], inner[1] - p[1])
    lv, lw = math.hypot(*v), math.hypot(*w)
    den = _cross(v, w)
    if not lv or not lw or abs(den) <= 1e-8 * lv * lw:
        return None
    t = _cross((p[0] - a[0], p[1] - a[1]), w) / den
    q = (a[0] + t * v[0], a[1] + t * v[1])
    # Before the first observed wall point, locally; never past the next shared vertex or beyond a cell's reach.
    along = ((q[0] - p[0]) * w[0] + (q[1] - p[1]) * w[1]) / lw
    if math.dist(q, p) > cell + 1e-9 or t * lv < -cell - 1e-9 or t * lv > RESOLUTION or along >= lw - 1e-6:
        return None
    return q


def _component_geometry(comp, chains, final, exact):
    polygons = defaultdict(dict)
    for key, cl in chains.items():
        if key[0] != comp:
            continue
        parts = [exact.get((key, ci), final.get((key, ci), raw)) for ci, (raw, _other) in enumerate(cl)]
        if any(a[-1] != b[0] for a, b in zip(parts, parts[1:] + parts[:1])):
            return None
        ring = [p for segment in parts for p in segment[:-1]]
        if len(set(ring)) < 3:
            return None
        polygons[key[1]][key[2]] = ring
    pieces = []
    for rr in polygons.values():
        if 0 not in rr:
            return None
        pieces.append(Polygon(rr[0], [rr[k] for k in sorted(rr) if k]))
    g = shapely.union_all(pieces)
    return g if not g.is_empty and g.is_valid else None


def slide(chains, final, canon_of, shared, exact, rooms, runs, centres, regions, cell, blocked=frozenset(), _round=0):
    """Mutate geometry copies together, returning (accepted transactions, counts). Invalid component geometry or
    a cut centre rejects all its incident moves and recomputes from the untouched snapshot, never partial rollback."""
    counts = defaultdict(int)
    if _round == 0:
        POOL_REFUSED.clear()
    if _round >= 8:
        return [], {"endpoint_refused_validation_round_limit": 1}
    members = defaultdict(list)
    for kc, cn in canon_of.items():
        members[cn].append(kc)
    proposals = []
    for cn, uses in members.items():
        lo, hi = cn[:2]
        if len(uses) != 2 or {k[0][0] for k in uses} != {lo, hi}:
            counts["endpoint_refused_counterpart"] += 1
            continue
        if regions[lo] != regions[hi]:
            counts["endpoint_refused_seam"] += 1
            continue
        for end in (0, -1):
            gid = (cn, end)
            if gid in blocked:
                counts["endpoint_blocked"] += 1
                continue
            line = shared[cn]
            p, inner = line[end], line[1 if end == 0 else -2]
            refs, candidates, why = [], [], None
            for key, ci in uses:
                ce = end if key[0] == lo else (-1 if end == 0 else 0)
                cl = chains[key]
                wi = (ci - 1) % len(cl) if ce == 0 else (ci + 1) % len(cl)
                we = -1 if ce == 0 else 0
                wk = (key, wi)
                if (cl[wi][1] is not None or wk not in exact or cl[ci][0][ce] != p or
                        cl[wi][0][we] != p):
                    why = "incidence"
                    break
                run = _run(runs.get(wk, {}).get(we), cell)
                if run is None:
                    why = "straight_run"
                    break
                q = _intersection(*run, p, inner, cell)
                if q is None:
                    why = "local_intersection"
                    break
                refs.append(((key, ci), ce, wk, we, run[0]))
                candidates.append(q)
            pooled = None
            if why == "straight_run" and POOL_JUNCTIONS:
                sides_ = []
                for key, ci in uses:
                    ce = end if key[0] == lo else (-1 if end == 0 else 0)
                    cl = chains[key]
                    wi = (ci - 1) % len(cl) if ce == 0 else (ci + 1) % len(cl)
                    we = -1 if ce == 0 else 0
                    wk = (key, wi)
                    if (cl[wi][1] is not None or wk not in exact or cl[ci][0][ce] != p or
                            cl[wi][0][we] != p):
                        sides_ = None
                        break
                    sides_.append(((key, ci), ce, wk, we, runs.get(wk, {}).get(we), runs.get(wk, {}).get(("pool", we))))
                if sides_ is None or len(sides_) != 2:
                    POOL_REFUSED["pool_incidence"] += 1
                elif any(s_[4] is not None for s_ in sides_):
                    POOL_REFUSED["pool_one_side_has_3"] += 1
                elif any(not s_[5] for s_ in sides_):
                    POOL_REFUSED["pool_side_without_crossing"] += 1
                else:
                    got, why_p = _pool(sides_[0][5], sides_[1][5], p, inner, cell)
                    if got is None:
                        POOL_REFUSED[why_p] += 1
                    else:
                        qp, res_p = got
                        refs = [(kc, ce, wk, we, near[0]) for kc, ce, wk, we, _full, near in sides_]
                        candidates = [qp, qp]
                        why = None
                        pooled = dict(residual=res_p, moved=math.dist(qp, p),
                                      sides=[(kc[0][0], len(near)) for kc, _ce, _wk, _we, _full, near in sides_])
            if why is None and math.dist(*candidates) > RESOLUTION:
                why = "incompatible_walls"
            if why is None:
                expected = {(kc, ce) for kc, ce, _wk, _we, _first in refs}
                expected.update((wk, we) for _kc, _ce, wk, we, _first in refs)
                incidences = [( (key, ci), e) for key, cl in chains.items() if key[0] in (lo, hi)
                              for ci, (raw, _o) in enumerate(cl) for e in (0, -1) if raw[e] == p]
                if len(incidences) != len(expected) or set(incidences) != expected:
                    why = "additional_incidence"
            if why is not None:
                counts["endpoint_refused_" + why] += 1
                continue
            q = tuple((a + b) / 2 for a, b in zip(*candidates))
            if math.dist(q, p) <= 1e-8:
                counts["endpoint_already_aligned"] += 1
                continue
            if any(not rooms[wk].covers(LineString([q, first])) or
                   not rooms[wk].covers(LineString([q, inner])) for _kc, _ce, wk, _we, first in refs):
                counts["endpoint_refused_room"] += 1
                continue
            proposals.append(dict(id=gid, canonical=cn, end=end, refs=refs, p=p, q=q, components=frozenset((lo, hi)),
                                  pooled=pooled))
    # Moving both ends of a short shared line must not reverse it even if each move respected the OLD next vertex.
    by_line = defaultdict(list)
    for t in proposals:
        by_line[t["canonical"]].append(t)
    reverse = set()
    for cn, moves in by_line.items():
        if len(shared[cn]) != 2 or len(moves) != 2:
            continue
        q = list(shared[cn])
        for t in moves:
            q[t["end"]] = t["q"]
        a, b = shared[cn]
        if (q[1][0] - q[0][0]) * (b[0] - a[0]) + (q[1][1] - q[0][1]) * (b[1] - a[1]) <= 1e-6:
            reverse.update(t["id"] for t in moves)
    proposals = [t for t in proposals if t["id"] not in reverse]
    counts["endpoint_refused_reversal"] += len(reverse)
    old_chains = {k: [(list(ch), o) for ch, o in cl] for k, cl in chains.items()}
    old_final = {k: list(v) for k, v in final.items()}
    old_shared = {k: list(v) for k, v in shared.items()}
    old_exact = {k: list(v) for k, v in exact.items()}
    for t in proposals:
        cn, end, q = t["canonical"], t["end"], t["q"]
        shared[cn] = list(shared[cn]); shared[cn][end] = q
        for kc, ce, wk, we, _first in t["refs"]:
            key, ci = kc
            ch, other = chains[key][ci]
            ch = list(ch); ch[ce] = q; chains[key][ci] = (ch, other)
            wkey, wi = wk
            ch, other = chains[wkey][wi]
            ch = list(ch); ch[we] = q; chains[wkey][wi] = (ch, other)
            exact[wk] = list(exact[wk]); exact[wk][we] = q
    for cn, uses in members.items():
        for key, ci in uses:
            final[(key, ci)] = list(shared[cn]) if key[0] == cn[0] else list(reversed(shared[cn]))
    affected = set().union(*(t["components"] for t in proposals)) if proposals else set()
    bad = set()
    for comp in affected:
        g = _component_geometry(comp, chains, final, exact)
        if g is None or not bool(shapely.covers(g.buffer(1e-6), centres.get(comp, [])).all()):
            bad.add(comp)
    if bad:
        rejected = {t["id"] for t in proposals if t["components"] & bad}
        chains.clear(); chains.update(old_chains)
        final.clear(); final.update(old_final)
        shared.clear(); shared.update(old_shared)
        exact.clear(); exact.update(old_exact)
        kept, report = slide(chains, final, canon_of, shared, exact, rooms, runs, centres, regions, cell,
                             blocked | rejected, _round + 1)
        report["endpoint_refused_component_geometry"] = report.get("endpoint_refused_component_geometry", 0) + len(rejected)
        return kept, report
    counts["endpoint_slides"] = len(proposals)
    return proposals, dict(counts)


def rejected_after_fallback(transactions, fallen):
    return {t["id"] for t in transactions if t["components"] & fallen}


def selftest():
    from copy import deepcopy
    from shapely.geometry import box

    def fixture(x=46.0, upper_x=None):
        ux = x if upper_x is None else upper_x
        lk, uk = ("L", 0, 0), ("U", 0, 0)
        sl = [(44.0, 44.0), (0.0, 44.0)]
        cn = ("L", "U", tuple(sl))
        chains = {lk: [([(0, 44), (0, 0), (44, 0), (44, 44)], None), (list(sl), "U")],
                  uk: [(list(reversed(sl)), "L"), ([(44, 44), (44, 88), (0, 88), (0, 44)], None)]}
        final = {(lk, 1): list(sl), (uk, 0): list(reversed(sl))}
        canonical = {(lk, 1): cn, (uk, 0): cn}
        shared = {cn: list(sl)}
        exact = {(lk, 0): [(0, 44), (0, 36), (0, 28), (0, 20), (0, 0), (44, 0),
                           (x, 4), (x, 12), (x, 20), (x, 28), (x, 36), (44, 44)],
                 (uk, 1): [(44, 44), (ux, 52), (ux, 60), (ux, 68), (ux, 76), (44, 88), (0, 88),
                           (0, 68), (0, 60), (0, 52), (0, 44)]}
        rooms = {(lk, 0): box(-0.01, -0.01, max(x, 44) + 0.01, 44.01),
                 (uk, 1): box(-0.01, 43.99, max(ux, 44) + 0.01, 88.01)}
        runs = {(lk, 0): {0: [(0, 36), (0, 28), (0, 20)], -1: [(x, 36), (x, 28), (x, 20)]},
                (uk, 1): {0: [(ux, 52), (ux, 60), (ux, 68)], -1: [(0, 52), (0, 60), (0, 68)]}}
        centres = {"L": [Point(40, 40)], "U": [Point(40, 48)]}
        return [chains, final, canonical, shared, exact, rooms, runs, centres, {"L": 0, "U": 0}, 8.0], cn, lk, uk

    args, cn, lk, uk = fixture()
    tx, report = slide(*args)
    assert len(tx) == 1 and report["endpoint_slides"] == 1, report
    q = (46.0, 44.0)
    assert args[1][(lk, 1)][0] == args[1][(uk, 0)][-1] == q
    assert args[4][(lk, 0)][-1] == args[4][(uk, 1)][0] == q
    assert args[0][lk][1][0][0] == args[0][uk][0][0][-1] == q  # baseline copies too
    assert rejected_after_fallback(tx, {"L"}) == rejected_after_fallback(tx, {"U"}) == {tx[0]["id"]}
    assert not rejected_after_fallback(tx, {"unrelated"})
    raw, _cn, _lk, _uk = fixture()
    _none, blocked_report = slide(*raw, blocked={tx[0]["id"]})
    assert raw[1][(lk, 1)][0] == raw[1][(uk, 0)][-1] == (44, 44) and not _none, blocked_report
    # Incompatible measured walls cannot leave opposite endpoints or a wedge.
    bad, _cn, _lk, _uk = fixture(upper_x=47)
    before = deepcopy(bad[1])
    bt, br = slide(*bad)
    assert not bt and bad[1] == before and br.get("endpoint_refused_incompatible_walls"), br
    # A move cutting off an existing centre is rejected bilaterally and reconstructed from untouched geometry.
    cut, _cn, _lk, _uk = fixture(x=38)
    before = deepcopy(cut[1])
    ct, cr = slide(*cut)
    assert not ct and cut[1] == before and cr.get("endpoint_refused_component_geometry"), cr
    seam, _cn, _lk, _uk = fixture()
    seam[8]["U"] = 1
    st, sr = slide(*seam)
    assert not st and seam[1][(lk, 1)][0] == (44, 44) and sr.get("endpoint_refused_seam"), sr
    assert _intersection((0, 2), (100, 2.1), (0, 0), (100, 0), 8.0) is None
    multi, _cn, _lk, _uk = fixture()
    multi[0][("L", 1, 0)] = [([(44, 44), (48, 44), (48, 48), (44, 44)], None)]
    mt, mr = slide(*multi)
    assert not mt and mr.get("endpoint_refused_additional_incidence"), mr
    separate, _cn, _lk, _uk = fixture()
    separate[0][("Z", 0, 0)] = [([(44, 44), (48, 44), (48, 48), (44, 44)], None)]
    separate[8]["Z"] = 2
    zt, zr = slide(*separate)
    assert len(zt) == 1 and separate[1][(lk, 1)][0] == q, zr
    # wallfit (C), spec, both ways: 2+2 crossings on one wall pool and the junction lands on it; a real corner
    # (the upper wall turned 20 degrees, 2+2) and 2+1 spanning under one cell do not; switched off, nothing moves
    global POOL_JUNCTIONS
    _pj, POOL_JUNCTIONS = POOL_JUNCTIONS, True

    def pooled_fixture(lower, upper):
        args_, cn_, lk_, uk_ = fixture()
        args_[6] = {(lk_, 0): {("pool", -1): lower}, (uk_, 1): {("pool", 0): upper}}
        return args_, lk_, uk_
    pa, plk, puk = pooled_fixture([(46.0, 36.0), (46.0, 28.0)], [(46.0, 52.0), (46.0, 60.0)])
    pt, pr = slide(*pa)
    assert len(pt) == 1 and pt[0]["pooled"] and pa[1][(plk, 1)][0] == pa[1][(puk, 0)][-1] == (46.0, 44.0), pr
    assert pt[0]["pooled"]["sides"] == [("L", 2), ("U", 2)] and pt[0]["pooled"]["residual"] == 0.0
    tan20 = math.tan(math.radians(20.0))
    ca, _l, _u = pooled_fixture([(46.0, 36.0), (46.0, 28.0)], [(46.0 + 8 * tan20, 52.0), (46.0 + 16 * tan20, 60.0)])
    before = deepcopy(ca[1])
    ct2, cr2 = slide(*ca)
    assert not ct2 and ca[1] == before and POOL_REFUSED["pool_line"] == 1, (cr2, dict(POOL_REFUSED))
    sa, _l, _u = pooled_fixture([(46.0, 40.0), (46.0, 38.0)], [(46.0, 45.0)])
    st2, sr2 = slide(*sa)
    assert not st2 and POOL_REFUSED["pool_span"] == 1, (sr2, dict(POOL_REFUSED))
    POOL_JUNCTIONS = False
    oa, _l, _u = pooled_fixture([(46.0, 36.0), (46.0, 28.0)], [(46.0, 52.0), (46.0, 60.0)])
    ot, orr = slide(*oa)
    assert not ot and orr.get("endpoint_refused_straight_run"), orr
    POOL_JUNCTIONS = _pj
    print("wallends selftest: both shared/wall/baseline copies move to (46,44); either-side fallback blocks whole move; "
          "incompatible wall, centre cut, seam and remote intersection refused; POOLED: 2+2 on one wall lands on it, "
          "a 20 degree corner and 2+1 under one cell refused, switch off refused")


if __name__ == "__main__":
    selftest()
