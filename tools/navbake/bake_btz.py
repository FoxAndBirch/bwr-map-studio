#!/usr/bin/env python3
"""Stage 2 Offline Baker: Coarse Tactical Zone Graph (<map>-v2.btz, BTZ1 v1).

Plan: docs/plans/post-navmesh-tactical-zone-layer.md Section 2.
Schema: tools/navbake/btz.py (BTZ1 v1, MAX_ZONES=255, NO_ZONE=0xFF, fail-closed pad==0).

Pipeline (Companion Spec B Section 2.1 - 2.4):
  0. Fail-closed movement-worlds world load via tracesvc.world_movement(mapname)
     (NO fallback to bare tracesvc.world()) + BNA1 v4 parse + BVO1 OBB fold.
  1. Step A: Absorb small prop/crate/vehicle micro-islands into their parent floor
     component (keeping elevated decks/balconies/rooftops/ladders distinct).
  2. Step B: Partition ONLY by real structural cuts:
       - Off-mesh links (ladders, drops, mantles, jumps, panes)
       - Smoothed has_roof indoor/outdoor transitions (batched upward SightTrace
         + 2-pass area-weighted majority despeckle)
       - Wall-pinched aggregate chokes (contiguous portal chains <= 130 u whose
         BOTH outer endpoints touch true impassable walls & local detour >= 350 u)
  3. Step C: Adaptive geodesic Voronoi (k-medoids along .bna walk distance)
     + Self-visibility falsifier (auto-split any Zone with internal clear_frac < 0.60
     using tracesvc.vis_rays() + folded BVO1 OBBs).
  4. Build directed Zone exits, all-pairs walk_time[Z][Z] (0.1 s), dual directed
     visibility matrices threat_vis[Z][Z] (stand || crouch) & clear_frac[Z][Z]
     (crouch-only Clear, <= threat_vis by construction), objective attributes
     (walkable_area, sky_exposure, chokiness, elevation_advantage, openness),
     2-4 anchors (center, overlook, cover0..1), and pack fail-closed BTZ1 v1.

Usage (run with python for live bakes):
  python tools/navbake/bake_btz.py --selftest
  python tools/navbake/bake_btz.py mp_rust mp_highrise mp_favela mp_derail --out-dir out/btz
"""
from __future__ import annotations

import argparse
import heapq
import json
import math
import os
import struct
import sys
import time
from collections import defaultdict, deque
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

REPO = Path(__file__).resolve().parents[2]
NAVBAKE_DIR = Path(__file__).resolve().parent
POLY_DIR = NAVBAKE_DIR / "poly"
ENGINEHOST_DIR = REPO / "tools" / "enginehost"
for _p in (NAVBAKE_DIR, POLY_DIR, ENGINEHOST_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import btz  # noqa: E402
from bnav import fnv1a  # noqa: E402

# BNA1 v4 exact structs (tools/navbake/poly/areafile.py)
BNA_HEADER4 = struct.Struct("<4sI64s32s32s32sf6I6I")
BNA_AREA4 = struct.Struct("<IIHBBIffffI")
BNA_VERT = struct.Struct("<ff")
BNA_PORTAL = struct.Struct("<II3f3fB3x")
BNA_LINK4 = struct.Struct("<BBHII3f3f3f3fffffBBBxfIIfB3xIff")
BNA_MEMBER = struct.Struct("<IIB3x3f3f")
BNA_NO_AREA = 0xFFFFFFFF

DEFAULT_BNA_DIR = Path(".")
DEFAULT_BVO1_DIR = Path(".")
DEFAULT_SPIKE_DIR = Path(".")
DEFAULT_MOVEMENT_MANIFEST = Path("movement_worlds_manifest.json")

GATE_4_MAPS = ("mp_rust", "mp_highrise", "mp_favela", "mp_derail")

# Engine ray quality enum from tracesvc.vis_rays (dll-d6b2)
VIS_BLOCKED = 0
VIS_DEGRADED = 1
VIS_CLEAR = 2

# Clustering & baking constants (Companion Spec B Section 2.2 - 2.4)
RUN_SPEED_UPS = 190.0
EYE_Z_STAND = 60.0
TARGET_Z_STAND = 50.0
TARGET_Z_CROUCH = 36.0
ROOF_TRACE_Z = 2500.0
ROOF_MASK = 0x1          # CONTENTS_SOLID only (excludes foliage 0x2 pine canopies & transparent clips)
VIS_MAX_DIST_U = 4000.0
CHOKE_MAX_WIDTH_U = 130.0
CHOKE_MIN_DETOUR_U = 350.0
SELF_VIS_MIN_CLEAR = 0.60
Z_TARGET_MIN = 35
Z_TARGET_MAX = 200


# ------------------------------------------------------------------ Geometry helpers
def _dist2d(a: Sequence[float], b: Sequence[float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _dist3d(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def _point_seg_dist2d(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    vx, vy = bx - ax, by - ay
    l2 = vx * vx + vy * vy
    if l2 < 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / l2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def _aabb_min_dist3d(
    amin: Tuple[float, float, float],
    amax: Tuple[float, float, float],
    bmin: Tuple[float, float, float],
    bmax: Tuple[float, float, float],
) -> float:
    dx = max(0.0, max(amin[0] - bmax[0], bmin[0] - amax[0]))
    dy = max(0.0, max(amin[1] - bmax[1], bmin[1] - amax[1]))
    dz = max(0.0, max(amin[2] - bmax[2], bmin[2] - amax[2]))
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _obb_to_vis_quality(btz_q: int) -> int:
    if btz_q == btz.RAY_CLEAR:
        return VIS_CLEAR
    if btz_q == btz.RAY_DEGRADED:
        return VIS_DEGRADED
    return VIS_BLOCKED


# ------------------------------------------------------------------ BNA1 v4 full parser
def parse_bna_v4_full(bna_path: Path) -> Dict[str, Any]:
    """Read and FNV-verify a durable -v2.bna v4 file into compact geometry & graph arrays."""
    raw = bna_path.read_bytes()
    binding = btz.parse_bna_v4_binding(raw)

    h = BNA_HEADER4.unpack_from(raw, 0)
    pitch = float(h[6])
    na, nv, np_, nl, nm, nc = (int(h[7]), int(h[8]), int(h[9]), int(h[10]), int(h[11]), int(h[12]))

    pos = BNA_HEADER4.size + 4
    areas = [BNA_AREA4.unpack_from(raw, pos + i * BNA_AREA4.size) for i in range(na)]
    pos += na * BNA_AREA4.size
    verts = [BNA_VERT.unpack_from(raw, pos + i * BNA_VERT.size) for i in range(nv)]
    pos += nv * BNA_VERT.size
    portals = [BNA_PORTAL.unpack_from(raw, pos + i * BNA_PORTAL.size) for i in range(np_)]
    pos += np_ * BNA_PORTAL.size
    links = [BNA_LINK4.unpack_from(raw, pos + i * BNA_LINK4.size) for i in range(nl)]
    pos += nl * BNA_LINK4.size
    members = [BNA_MEMBER.unpack_from(raw, pos + i * BNA_MEMBER.size) for i in range(nm)]
    pos += nm * BNA_MEMBER.size
    cell_areas = np.frombuffer(raw, dtype="<u4", count=nc * 4, offset=pos)[3::4].copy()

    poly_verts: List[List[Tuple[float, float]]] = []
    centroids: List[Tuple[float, float, float]] = []
    poly_sq: List[float] = []
    planes: List[Tuple[float, float, float]] = []
    area_bmin: List[Tuple[float, float, float]] = []
    area_bmax: List[Tuple[float, float, float]] = []

    for a in areas:
        _reg, fv, vc, _stance, _flags, _rep, pa, pb, pc, _mdev, ccnt = a
        pts = [(float(x), float(y)) for x, y in verts[fv : fv + vc]]
        poly_verts.append(pts)
        planes.append((float(pa), float(pb), float(pc)))
        s2 = 0.0
        cx = cy = 0.0
        for i in range(vc):
            x0, y0 = pts[i]
            x1, y1 = pts[(i + 1) % vc]
            cr = x0 * y1 - x1 * y0
            s2 += cr
            cx += (x0 + x1) * cr
            cy += (y0 + y1) * cr
        if abs(s2) > 1e-6:
            cx /= 3.0 * s2
            cy /= 3.0 * s2
            sq = 0.5 * abs(s2)
        else:
            cx = sum(p[0] for p in pts) / max(1, vc)
            cy = sum(p[1] for p in pts) / max(1, vc)
            sq = float(ccnt) * pitch * pitch
        cz = float(pa) * cx + float(pb) * cy + float(pc)
        centroids.append((cx, cy, cz))
        poly_sq.append(max(1.0, float(sq)))

        zs = [float(pa) * x + float(pb) * y + float(pc) for x, y in pts]
        area_bmin.append((min(p[0] for p in pts), min(p[1] for p in pts), min(zs)))
        area_bmax.append((max(p[0] for p in pts), max(p[1] for p in pts), max(zs)))

    # Walk portals: directed & undirected edge records
    dir_portals: List[Tuple[int, int, Tuple[float, float, float], Tuple[float, float, float], int]] = []
    walk_adj_map: Dict[int, Dict[int, float]] = defaultdict(dict)
    undir_portals: Dict[Tuple[int, int], Tuple[Tuple[float, float, float], Tuple[float, float, float], int]] = {}
    for fr, to, px, py, pz, qx, qy, qz, ow in portals:
        fr_i, to_i, ow_i = int(fr), int(to), int(ow)
        p = (float(px), float(py), float(pz))
        q = (float(qx), float(qy), float(qz))
        dir_portals.append((fr_i, to_i, p, q, ow_i))
        d = max(4.0, _dist2d(centroids[fr_i], centroids[to_i]))
        walk_adj_map[fr_i][to_i] = d
        walk_adj_map[to_i][fr_i] = d
        key = (fr_i, to_i) if fr_i < to_i else (to_i, fr_i)
        if key not in undir_portals:
            undir_portals[key] = (p, q, ow_i)
        else:
            # Bidirectional if we see both directions with ow==0
            op, oq, oow = undir_portals[key]
            undir_portals[key] = (op, oq, oow & ow_i)

    walk_adj = {u: list(nbrs.items()) for u, nbrs in walk_adj_map.items()}

    # Member-mapped off-mesh links: exact (from_area, to_area, kind, takeoff, landing, time_s)
    area_links: List[Dict[str, Any]] = []
    for L in links:
        kind = int(L[0])
        first, cnt = int(L[25]), int(L[26])
        time_s = max(0.1, float(L[27]))
        t_seg0 = (float(L[5]), float(L[6]), float(L[7]))
        t_seg1 = (float(L[8]), float(L[9]), float(L[10]))
        span_w = max(24.0, _dist2d(t_seg0, t_seg1))
        # Group members by (from_area, to_area)
        grouped: Dict[Tuple[int, int], List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]] = defaultdict(list)
        for mi in range(first, first + cnt):
            m = members[mi]
            fc, tc = int(m[0]), int(m[1])
            fa = int(cell_areas[fc]) if fc < nc else BNA_NO_AREA
            ta = int(cell_areas[tc]) if tc < nc else BNA_NO_AREA
            if fa >= na or ta >= na or fa == ta:
                continue
            grouped[(fa, ta)].append(((float(m[3]), float(m[4]), float(m[5])), (float(m[6]), float(m[7]), float(m[8]))))
        for (fa, ta), pts_list in grouped.items():
            n_m = float(len(pts_list))
            tk = (
                sum(x[0][0] for x in pts_list) / n_m,
                sum(x[0][1] for x in pts_list) / n_m,
                sum(x[0][2] for x in pts_list) / n_m,
            )
            ld = (
                sum(x[1][0] for x in pts_list) / n_m,
                sum(x[1][1] for x in pts_list) / n_m,
                sum(x[1][2] for x in pts_list) / n_m,
            )
            area_links.append({
                "from_area": fa,
                "to_area": ta,
                "kind": kind,
                "takeoff": tk,
                "landing": ld,
                "width_u": span_w,
                "time_s": time_s,
            })

    return {
        "binding": binding,
        "map": binding["map"],
        "na": na,
        "pitch": pitch,
        "poly_verts": poly_verts,
        "planes": planes,
        "centroids": centroids,
        "poly_sq": poly_sq,
        "area_bmin": area_bmin,
        "area_bmax": area_bmax,
        "dir_portals": dir_portals,
        "undir_portals": undir_portals,
        "walk_adj": walk_adj,
        "area_links": area_links,
    }


# ------------------------------------------------------------------ Step A: Micro-island absorption
def step_a_absorb_micro_islands(bna: Dict[str, Any]) -> Dict[str, Any]:
    """Absorb small prop/crate/vehicle islands into their parent floor component."""
    na = bna["na"]
    walk_adj = bna["walk_adj"]
    centroids = bna["centroids"]
    poly_sq = bna["poly_sq"]

    comp_of = [-1] * na
    comps: List[List[int]] = []
    for i in range(na):
        if comp_of[i] != -1:
            continue
        cid = len(comps)
        q = deque([i])
        comp_of[i] = cid
        nodes: List[int] = []
        while q:
            u = q.popleft()
            nodes.append(u)
            for v, _d in walk_adj.get(u, ()):
                if comp_of[v] == -1:
                    comp_of[v] = cid
                    q.append(v)
        comps.append(nodes)

    comp_links: Dict[int, List[Tuple[int, int, float, int, int]]] = defaultdict(list)
    for lk in bna["area_links"]:
        fa, ta, kind = lk["from_area"], lk["to_area"], lk["kind"]
        cf, ct = comp_of[fa], comp_of[ta]
        if cf != ct:
            dz = abs(centroids[ta][2] - centroids[fa][2])
            comp_links[cf].append((ct, kind, dz, fa, ta))
            comp_links[ct].append((cf, kind, dz, ta, fa))

    comp_sq = [sum(poly_sq[a] for a in nodes) for nodes in comps]
    main_c = max(range(len(comps)), key=lambda c: comp_sq[c])

    absorbed_into: Dict[int, Tuple[int, int]] = {}  # cid -> (root_cid, anchor_area_in_root)
    for cid in sorted(range(len(comps)), key=lambda c: comp_sq[c]):
        if cid == main_c:
            continue
        nodes = comps[cid]
        sq = comp_sq[cid]
        xs = [centroids[a][0] for a in nodes]
        ys = [centroids[a][1] for a in nodes]
        diam = math.hypot(max(xs) - min(xs), max(ys) - min(ys)) + math.sqrt(max(poly_sq[a] for a in nodes))
        has_ladder = any(k in (btz.LINK_LADDER, btz.LINK_CATCH) for _o, k, _dz, _fa, _ta in comp_links[cid])

        best = None
        for other, _k, dz, _fa, ta in comp_links[cid]:
            root = other
            anchor = ta
            seen = {cid}
            while root in absorbed_into:
                if root in seen:
                    break
                seen.add(root)
                root, anchor = absorbed_into[root]
            if root == cid or comp_sq[root] <= sq:
                continue
            cand = (dz, -comp_sq[root], root, anchor)
            if best is None or cand < best:
                best = cand
        if best is not None:
            min_dz, _, root, anchor = best
            if (
                (diam < 60.0 and min_dz <= 36.0)
                or (not has_ladder and sq < 20000.0 and min_dz <= 56.0)
                or (not has_ladder and sq < 5000.0 and min_dz <= 160.0)
            ):
                absorbed_into[cid] = (root, anchor)

    # Identify true elevated decks among surviving structural components
    surviving_cids = [c for c in range(len(comps)) if c not in absorbed_into]
    comp_mean_z = {
        c: sum(centroids[a][2] * poly_sq[a] for a in comps[c]) / max(1.0, comp_sq[c])
        for c in surviving_cids
    }
    elevated_cids = set()
    for c in surviving_cids:
        if c == main_c:
            continue
        nbr_zs = []
        for other, _k, _dz, _fa, _ta in comp_links[c]:
            root = other
            while root in absorbed_into:
                root, _ = absorbed_into[root]
            if root != c and root in comp_mean_z:
                nbr_zs.append(comp_mean_z[root])
        if nbr_zs and (comp_mean_z[c] - min(nbr_zs)) >= 48.0:
            elevated_cids.add(c)

    # Map every absorbed area transitively to its anchor area in a surviving component
    absorbed_area_anchor: Dict[int, int] = {}
    for cid, (_root, anchor) in absorbed_into.items():
        cur_cid = cid
        cur_anchor = anchor
        seen_c = {cur_cid}
        while comp_of[cur_anchor] in absorbed_into:
            nxt_cid = comp_of[cur_anchor]
            if nxt_cid in seen_c:
                break
            seen_c.add(nxt_cid)
            _r2, cur_anchor = absorbed_into[nxt_cid]
        for a in comps[cid]:
            absorbed_area_anchor[a] = cur_anchor

    return {
        "comps": comps,
        "comp_of": comp_of,
        "surviving_cids": surviving_cids,
        "elevated_cids": elevated_cids,
        "absorbed_into": absorbed_into,
        "absorbed_area_anchor": absorbed_area_anchor,
    }


# ------------------------------------------------------------------ Step B: Roof + Wall-pinched chokes
def _find_true_walls(
    bna: Dict[str, Any], min_uncov: float = 24.0, match_tol: float = 18.0
) -> Tuple[List[Tuple[float, float, float, float, float, int]], Dict[Tuple[int, int], List[int]]]:
    """Extract true impassable wall/ledge boundary edges (>= 24 u uncovered by walk portals)."""
    na = bna["na"]
    portals_by_area: Dict[int, List[Tuple[float, float, float, float]]] = defaultdict(list)
    for fr, to, p, q, _ow in bna["dir_portals"]:
        portals_by_area[fr].append((p[0], p[1], q[0], q[1]))
        portals_by_area[to].append((p[0], p[1], q[0], q[1]))

    wall_segs: List[Tuple[float, float, float, float, float, int]] = []
    grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
    CELL = 64.0

    for u in range(na):
        pts = bna["poly_verts"][u]
        uz = bna["centroids"][u][2]
        n = len(pts)
        ps = portals_by_area[u]
        for i in range(n):
            ax, ay = pts[i]
            bx, by = pts[(i + 1) % n]
            el = math.hypot(bx - ax, by - ay)
            if el < min_uncov:
                continue
            dx, dy = (bx - ax) / el, (by - ay) / el
            cov: List[Tuple[float, float]] = []
            for px, py, qx, qy in ps:
                d0 = abs((px - ax) * dy - (py - ay) * dx)
                d1 = abs((qx - ax) * dy - (qy - ay) * dx)
                if d0 <= match_tol and d1 <= match_tol:
                    t0 = (px - ax) * dx + (py - ay) * dy
                    t1 = (qx - ax) * dx + (qy - ay) * dy
                    if t0 > t1:
                        t0, t1 = t1, t0
                    t0 = max(0.0, t0 - match_tol)
                    t1 = min(el, t1 + match_tol)
                    if t1 > t0:
                        cov.append((t0, t1))
            cov.sort()
            merged: List[Tuple[float, float]] = []
            for s, e in cov:
                if merged and s <= merged[-1][1] + 4.0:
                    merged[-1] = (merged[-1][0], max(merged[-1][1], e))
                else:
                    merged.append((s, e))
            cur = 0.0
            spans: List[Tuple[float, float]] = []
            for s, e in merged:
                if s - cur >= min_uncov:
                    spans.append((cur, s))
                cur = max(cur, e)
            if el - cur >= min_uncov:
                spans.append((cur, el))
            for s, e in spans:
                x0, y0 = ax + dx * s, ay + dy * s
                x1, y1 = ax + dx * e, ay + dy * e
                idx = len(wall_segs)
                wall_segs.append((x0, y0, x1, y1, uz, u))
                gx0 = int(math.floor(min(x0, x1) / CELL)) - 1
                gx1 = int(math.floor(max(x0, x1) / CELL)) + 1
                gy0 = int(math.floor(min(y0, y1) / CELL)) - 1
                gy1 = int(math.floor(max(y0, y1) / CELL)) + 1
                for gx in range(gx0, gx1 + 1):
                    for gy in range(gy0, gy1 + 1):
                        grid[(gx, gy)].append(idx)
    return wall_segs, grid


def _touches_wall_3d(
    x: float,
    y: float,
    z: float,
    wall_segs: Sequence[Tuple[float, float, float, float, float, int]],
    grid: Dict[Tuple[int, int], List[int]],
    tol_xy: float = 18.0,
    tol_z: float = 36.0,
) -> bool:
    gx = int(math.floor(x / 64.0))
    gy = int(math.floor(y / 64.0))
    for idx in grid.get((gx, gy), ()):
        ax, ay, bx, by, wz, _u = wall_segs[idx]
        if abs(wz - z) <= tol_z and _point_seg_dist2d(x, y, ax, ay, bx, by) <= tol_xy:
            return True
    return False


def _smooth_roof_flags(
    bna: Dict[str, Any], raw_roof: Sequence[bool], active_nodes: Sequence[int]
) -> Dict[int, bool]:
    """2-pass area-weighted majority despeckle so 1-poly skylights/railing slivers don't split Zones."""
    active_set = set(active_nodes)
    poly_sq = bna["poly_sq"]
    walk_adj = bna["walk_adj"]
    smooth = {a: bool(raw_roof[a]) for a in active_nodes}

    for _ in range(2):
        nxt = dict(smooth)
        for a in active_nodes:
            if poly_sq[a] >= 8000.0:
                continue
            nbrs = [v for v, _d in walk_adj.get(a, ()) if v in active_set]
            if not nbrs:
                continue
            same_w = poly_sq[a]
            opp_w = 0.0
            for v in nbrs:
                if smooth[v] == smooth[a]:
                    same_w += poly_sq[v]
                else:
                    opp_w += poly_sq[v]
            if opp_w > 1.85 * same_w:
                nxt[a] = not smooth[a]
        smooth = nxt

    # Absorb residual overhang/awning/skylight islands (< 15,000 sq u) surrounded by opposite roof state
    # (note: sky_exposure still uses exact unsmoothed raw_roof[a] for killstreak shelter accuracy!)
    visited = set()
    for a in active_nodes:
        if a in visited:
            continue
        r = smooth[a]
        q = deque([a])
        visited.add(a)
        island = []
        touches_opp = False
        while q:
            u = q.popleft()
            island.append(u)
            for v, _d in walk_adj.get(u, ()):
                if v not in active_set:
                    continue
                if smooth[v] == r:
                    if v not in visited:
                        visited.add(v)
                        q.append(v)
                else:
                    touches_opp = True
        if touches_opp and sum(poly_sq[u] for u in island) < 15000.0:
            for u in island:
                smooth[u] = not r
    return smooth


def _local_detour(
    u: int,
    v: int,
    walk_adj: Dict[int, List[Tuple[int, float]]],
    allowed_nodes: set,
    blocked_edges: set,
    limit: float = CHOKE_MIN_DETOUR_U,
) -> float:
    dist = {u: 0.0}
    pq = [(0.0, u)]
    while pq:
        d, cur = heapq.heappop(pq)
        if cur == v:
            return d
        if d > limit or d > dist[cur]:
            continue
        for nxt, w in walk_adj.get(cur, ()):
            if nxt not in allowed_nodes:
                continue
            e = (cur, nxt) if cur < nxt else (nxt, cur)
            if e in blocked_edges:
                continue
            nd = d + w
            if nd <= limit and nd < dist.get(nxt, 1e18):
                dist[nxt] = nd
                heapq.heappush(pq, (nd, nxt))
    return float("inf")


def step_b_structural_partition(
    bna: Dict[str, Any],
    step_a: Dict[str, Any],
    raw_roof: Sequence[bool],
    wall_segs: Sequence[Tuple[float, float, float, float, float, int]],
    wall_grid: Dict[Tuple[int, int], List[int]],
) -> Tuple[List[Dict[str, Any]], Dict[Tuple[int, int], int]]:
    """Partition surviving structural components by smoothed roof cuts + wall-pinched chokes."""
    walk_adj = bna["walk_adj"]
    undir_portals = bna["undir_portals"]
    poly_sq = bna["poly_sq"]
    comps = step_a["comps"]
    elevated_cids = step_a["elevated_cids"]

    cut_edge_flags: Dict[Tuple[int, int], int] = {}
    sub_components: List[Dict[str, Any]] = []

    # Scale tiny-lobe absorption threshold gently on giant maps (e.g., Derail 38M sq u vs Rust 3.8M sq u)
    total_sq = sum(poly_sq)
    map_scale = max(1.0, min(2.5, math.sqrt(total_sq / 6_000_000.0)))

    for cid in step_a["surviving_cids"]:
        nodes = comps[cid]
        is_elev = cid in elevated_cids
        nset = set(nodes)
        smooth_roof = _smooth_roof_flags(bna, raw_roof, nodes)

        # 1. Roof cut edges
        roof_cuts = set()
        for u in nodes:
            ru = smooth_roof[u]
            for v, _d in walk_adj.get(u, ()):
                if v in nset and u < v and smooth_roof[v] != ru:
                    roof_cuts.add((u, v))
                    cut_edge_flags[(u, v)] = cut_edge_flags.get((u, v), 0) | btz.EXIT_FLAG_ROOF_CUT

        # Split by roof cuts first into roof-homogeneous regions
        roof_regions: List[Tuple[List[int], bool]] = []
        seen = set()
        for a in nodes:
            if a in seen:
                continue
            r = smooth_roof[a]
            q = deque([a])
            seen.add(a)
            reg = []
            while q:
                u = q.popleft()
                reg.append(u)
                for v, _d in walk_adj.get(u, ()):
                    if v in nset and v not in seen:
                        e = (u, v) if u < v else (v, u)
                        if e not in roof_cuts:
                            seen.add(v)
                            q.append(v)
            roof_regions.append((reg, r))

        # 2. Wall-pinched aggregate chokes inside each roof-homogeneous region
        for reg_nodes, is_roof in roof_regions:
            rset = set(reg_nodes)
            reg_sq = sum(poly_sq[a] for a in reg_nodes)
            min_lobe_sq = (6000.0 if is_roof else 14000.0) * map_scale
            if len(reg_nodes) < 4 or reg_sq < 2.0 * min_lobe_sq:
                sub_components.append({
                    "nodes": reg_nodes,
                    "has_roof": is_roof,
                    "is_elevated": is_elev,
                    "source_cid": cid,
                })
                continue

            # Collect single & 2-hop collinear wall-pinned portal chains <= 130 u
            ep_touch_cache: Dict[Tuple[int, int], Tuple[bool, bool, float, Tuple[float, float, float], Tuple[float, float, float]]] = {}
            reg_edges: List[Tuple[int, int]] = []
            for u in reg_nodes:
                for v, _d in walk_adj.get(u, ()):
                    if v in rset and u < v:
                        e = (u, v)
                        reg_edges.append(e)
                        p, q, _ow = undir_portals[e]
                        w = _dist2d(p, q)
                        if w <= CHOKE_MAX_WIDTH_U:
                            tp = _touches_wall_3d(p[0], p[1], p[2], wall_segs, wall_grid)
                            tq = _touches_wall_3d(q[0], q[1], q[2], wall_segs, wall_grid)
                            ep_touch_cache[e] = (tp, tq, w, p, q)

            # Single wall-pinned portals + 2-portal chains (doorway split into 2 collinear portals)
            cand_chokes: List[Tuple[float, Tuple[float, float, float], List[Tuple[int, int]]]] = []
            half_pinned: List[Tuple[Tuple[int, int], Tuple[float, float, float], Tuple[float, float, float]]] = []
            for e, (tp, tq, w, p, q) in ep_touch_cache.items():
                if tp and tq:
                    mid = (0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1]), 0.5 * (p[2] + q[2]))
                    cand_chokes.append((w, mid, [e]))
                elif tp != tq:
                    # Store (wall_pt, free_pt)
                    half_pinned.append((e, p if tp else q, q if tp else p))

            # Pair half-pinned portals whose free endpoints meet within 18 u & collinear <= 130 u
            if len(half_pinned) >= 2:
                hp_grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
                for idx, (_e, _wp, fp) in enumerate(half_pinned):
                    hp_grid[(int(math.floor(fp[0] / 32.0)), int(math.floor(fp[1] / 32.0)))].append(idx)
                for i, (e1, wp1, fp1) in enumerate(half_pinned):
                    gx, gy = int(math.floor(fp1[0] / 32.0)), int(math.floor(fp1[1] / 32.0))
                    for dx in (-1, 0, 1):
                        for dy in (-1, 0, 1):
                            for j in hp_grid.get((gx + dx, gy + dy), ()):
                                if j <= i:
                                    continue
                                e2, wp2, fp2 = half_pinned[j]
                                if abs(fp1[2] - fp2[2]) > 24.0:
                                    continue
                                if _dist2d(fp1, fp2) <= 18.0:
                                    span = _dist2d(wp1, wp2)
                                    if 24.0 <= span <= CHOKE_MAX_WIDTH_U:
                                        mid = (
                                            0.5 * (wp1[0] + wp2[0]),
                                            0.5 * (wp1[1] + wp2[1]),
                                            0.5 * (wp1[2] + wp2[2]),
                                        )
                                        cand_chokes.append((span, mid, [e1, e2]))

            # Filter candidates by local detour >= 350 u & deduplicate within 200 u
            cand_chokes.sort(key=lambda x: x[0])
            choke_edges = set()
            kept_mids: List[Tuple[float, float, float]] = []
            for w, mid, elist in cand_chokes:
                if any(_dist2d(mid, km) < 200.0 and abs(mid[2] - km[2]) < 60.0 for km in kept_mids):
                    continue
                blocked = set(elist)
                u0, v0 = elist[0]
                det = _local_detour(u0, v0, walk_adj, rset, blocked, limit=CHOKE_MIN_DETOUR_U)
                if det >= CHOKE_MIN_DETOUR_U:
                    kept_mids.append(mid)
                    for e in elist:
                        choke_edges.add(e)

            # Split region by accepted choke_edges
            lobes: List[List[int]] = []
            seen2 = set()
            for a in reg_nodes:
                if a in seen2:
                    continue
                q = deque([a])
                seen2.add(a)
                lb = []
                while q:
                    u = q.popleft()
                    lb.append(u)
                    for v, _d in walk_adj.get(u, ()):
                        if v in rset and v not in seen2:
                            e = (u, v) if u < v else (v, u)
                            if e not in choke_edges:
                                seen2.add(v)
                                q.append(v)
                lobes.append(lb)

            # Re-absorb tiny alcove/sliver lobes (< min_lobe_sq) back into widest walk-neighbor lobe
            if len(lobes) > 1:
                lobe_of = {}
                for li, lb in enumerate(lobes):
                    for a in lb:
                        lobe_of[a] = li
                lobe_sets = [set(lb) for lb in lobes]
                lobe_sq = [sum(poly_sq[a] for a in lb) for lb in lobes]
                changed = True
                while changed:
                    changed = False
                    order = sorted(
                        (li for li in range(len(lobe_sets)) if lobe_sets[li]),
                        key=lambda li: lobe_sq[li],
                    )
                    for li in order:
                        if not lobe_sets[li] or lobe_sq[li] >= min_lobe_sq:
                            continue
                        # Find adjacent surviving lobe with widest shared portal span
                        nbr_w: Dict[int, float] = defaultdict(float)
                        for u in lobe_sets[li]:
                            for v, _d in walk_adj.get(u, ()):
                                if v not in rset:
                                    continue
                                lj = lobe_of[v]
                                if lj != li and lobe_sets[lj]:
                                    e = (u, v) if u < v else (v, u)
                                    p, q, _ow = undir_portals[e]
                                    nbr_w[lj] += _dist2d(p, q)
                        if not nbr_w:
                            continue
                        best_j = max(nbr_w, key=lambda j: (nbr_w[j], lobe_sq[j]))
                        for u in lobe_sets[li]:
                            lobe_of[u] = best_j
                            lobe_sets[best_j].add(u)
                        lobe_sq[best_j] += lobe_sq[li]
                        lobe_sets[li].clear()
                        lobe_sq[li] = 0.0
                        changed = True
                lobes = [sorted(s) for s in lobe_sets if s]
                # Tag surviving choke cut edges between distinct final lobes
                for u, v in choke_edges:
                    if lobe_of[u] != lobe_of[v]:
                        cut_edge_flags[(u, v)] = cut_edge_flags.get((u, v), 0) | btz.EXIT_FLAG_CHOKE

            for lb in lobes:
                sub_components.append({
                    "nodes": lb,
                    "has_roof": is_roof,
                    "is_elevated": is_elev,
                    "source_cid": cid,
                })

    return sub_components, cut_edge_flags


# ------------------------------------------------------------------ Step C: Geodesic Voronoi + Self-Vis
def _dijkstra_subset(
    nset: set, walk_adj: Dict[int, List[Tuple[int, float]]], seeds: Sequence[int]
) -> Tuple[Dict[int, float], Dict[int, int]]:
    dist: Dict[int, float] = {}
    owner: Dict[int, int] = {}
    pq: List[Tuple[float, int, int]] = []
    for s in seeds:
        dist[s] = 0.0
        owner[s] = s
        heapq.heappush(pq, (0.0, s, s))
    while pq:
        d, u, o = heapq.heappop(pq)
        if d > dist.get(u, 1e18):
            continue
        for v, w in walk_adj.get(u, ()):
            if v not in nset:
                continue
            nd = d + w
            if nd < dist.get(v, 1e18):
                dist[v] = nd
                owner[v] = o
                heapq.heappush(pq, (nd, v, o))
    return dist, owner


def _ensure_connected_clusters(
    buckets: List[List[int]], walk_adj: Dict[int, List[Tuple[int, float]]]
) -> List[List[int]]:
    """Split any disconnected cluster into its connected pieces; reattach tiny pieces."""
    out: List[List[int]] = []
    for b in buckets:
        bset = set(b)
        seen = set()
        for a in b:
            if a in seen:
                continue
            q = deque([a])
            seen.add(a)
            piece = []
            while q:
                u = q.popleft()
                piece.append(u)
                for v, _d in walk_adj.get(u, ()):
                    if v in bset and v not in seen:
                        seen.add(v)
                        q.append(v)
            out.append(piece)
    return out


def _geodesic_voronoi_split(
    nodes: List[int],
    k: int,
    bna: Dict[str, Any],
) -> List[List[int]]:
    walk_adj = bna["walk_adj"]
    centroids = bna["centroids"]
    poly_sq = bna["poly_sq"]
    nset = set(nodes)
    k = max(2, min(k, len(nodes)))

    # 2-sweep farthest seed
    d0, _ = _dijkstra_subset(nset, walk_adj, [nodes[0]])
    far1 = max(d0, key=d0.get)
    seeds = [far1]
    cur_d, _ = _dijkstra_subset(nset, walk_adj, seeds)
    for _ in range(1, k):
        nxt = max(cur_d, key=cur_d.get)
        if nxt in seeds:
            break
        seeds.append(nxt)
        cur_d, _ = _dijkstra_subset(nset, walk_adj, seeds)

    # 2 Lloyd medoid iterations
    for _ in range(2):
        _, owner = _dijkstra_subset(nset, walk_adj, seeds)
        bmap: Dict[int, List[int]] = defaultdict(list)
        for a, s in owner.items():
            bmap[s].append(a)
        new_seeds = []
        for s in seeds:
            b = bmap.get(s)
            if not b:
                continue
            bsq = sum(poly_sq[a] for a in b)
            mx = sum(centroids[a][0] * poly_sq[a] for a in b) / bsq
            my = sum(centroids[a][1] * poly_sq[a] for a in b) / bsq
            med = min(b, key=lambda a: (centroids[a][0] - mx) ** 2 + (centroids[a][1] - my) ** 2)
            if med not in new_seeds:
                new_seeds.append(med)
        if not new_seeds:
            break
        seeds = new_seeds

    _, owner = _dijkstra_subset(nset, walk_adj, seeds)
    bmap = defaultdict(list)
    for a, s in owner.items():
        bmap[s].append(a)
    return _ensure_connected_clusters(list(bmap.values()), walk_adj)


def step_c_adaptive_voronoi(
    bna: Dict[str, Any],
    sub_components: List[Dict[str, Any]],
    cut_edge_flags: Dict[Tuple[int, int], int],
) -> List[Dict[str, Any]]:
    """Subdivide large structural components via adaptive farthest-point geodesic Voronoi."""
    poly_sq = bna["poly_sq"]
    walk_adj = bna["walk_adj"]
    total_sq = sum(poly_sq)

    # Adaptive outdoor diameter cap: ~500 u on Rust (3.8M), ~720 u on Highrise/Favela (9.2M), ~1350 u on Derail (38M)
    # Leaves generous headroom below Z=200 for Step C visibility-aligned splits so self-vis reaches 0 failures.
    d_cap_outdoor = max(500.0, min(1350.0, 200.0 + 0.19 * math.sqrt(total_sq)))
    d_cap_indoor = min(d_cap_outdoor, max(460.0, min(650.0, 340.0 + 0.05 * math.sqrt(total_sq))))

    zones: List[Dict[str, Any]] = []
    for sc in sub_components:
        nodes = sc["nodes"]
        is_roof = sc["has_roof"]
        sq = sum(poly_sq[a] for a in nodes)
        d_cap = d_cap_indoor if is_roof else d_cap_outdoor
        a_cap = d_cap * d_cap * 0.72

        if len(nodes) <= 2 or sq < 32000.0:
            zones.append(dict(sc))
            continue

        nset = set(nodes)
        d0, _ = _dijkstra_subset(nset, walk_adj, [nodes[0]])
        far1 = max(d0, key=d0.get)
        d1, _ = _dijkstra_subset(nset, walk_adj, [far1])
        far2 = max(d1, key=d1.get)
        g_diam = d1[far2]

        k_diam = math.ceil(g_diam / d_cap)
        k_area = math.ceil(sq / a_cap)
        k = max(1, max(k_diam, int(round(0.65 * k_area + 0.35 * k_diam))))
        k = min(k, len(nodes))
        if k <= 1:
            zones.append(dict(sc))
            continue

        parts = _geodesic_voronoi_split(nodes, k, bna)
        part_of = {}
        for pi, pnodes in enumerate(parts):
            for a in pnodes:
                part_of[a] = pi
        for u in nodes:
            for v, _d in walk_adj.get(u, ()):
                if v in nset and u < v and part_of[u] != part_of[v]:
                    cut_edge_flags[(u, v)] = cut_edge_flags.get((u, v), 0) | btz.EXIT_FLAG_VORONOI_CUT
        for pnodes in parts:
            zones.append({
                "nodes": pnodes,
                "has_roof": is_roof,
                "is_elevated": sc["is_elevated"],
                "source_cid": sc["source_cid"],
            })

    # Ensure compact maps still reach Z_TARGET_MIN (35) before self-vis splits if geometry permits
    while len(zones) < Z_TARGET_MIN:
        # Pick largest walkable-area zone with >= 4 polygons
        cands = [zi for zi, z in enumerate(zones) if len(z["nodes"]) >= 4]
        if not cands:
            break
        best_zi = max(cands, key=lambda zi: sum(poly_sq[a] for a in zones[zi]["nodes"]))
        z = zones[best_zi]
        parts = _geodesic_voronoi_split(z["nodes"], 2, bna)
        if len(parts) < 2:
            break
        p0_set = set(parts[0])
        for u in z["nodes"]:
            for v, _d in walk_adj.get(u, ()):
                if ((v in p0_set) != (u in p0_set)) and u < v:
                    cut_edge_flags[(u, v)] = cut_edge_flags.get((u, v), 0) | btz.EXIT_FLAG_VORONOI_CUT
        zones[best_zi] = {
            "nodes": parts[0],
            "has_roof": z["has_roof"],
            "is_elevated": z["is_elevated"],
            "source_cid": z["source_cid"],
        }
        for pn in parts[1:]:
            zones.append({
                "nodes": pn,
                "has_roof": z["has_roof"],
                "is_elevated": z["is_elevated"],
                "source_cid": z["source_cid"],
            })

    return zones


# ------------------------------------------------------------------ Sample points & Visibility
def pick_zone_sample_points(
    z_nodes: Sequence[int],
    bna: Dict[str, Any],
    max_samples: int = 4,
    avoid_low_solid: Optional[Sequence[bool]] = None,
) -> List[Tuple[float, float, float]]:
    """Pick deterministic, well-spread floor points inside a Zone's convex polygons.

    When `avoid_low_solid` is provided, avoids ONLY low SOLID (0x1) crouch beams/pipes
    (<= z+68 u, where standing eye z+60 would be startsolid) and NEVER excludes 0x2 foliage
    so wooded zones keep unbiased threat_vis, clear_frac, and openness.
    """
    centroids = bna["centroids"]
    poly_sq = bna["poly_sq"]

    # A single convex .bna polygon is atomic (cannot be split further) -> its centroid is exact.
    if len(z_nodes) == 1:
        return [centroids[z_nodes[0]]]

    # Avoid only solid crouch-height overhead beams where standing eye z+60 would startsolid
    cand_nodes = list(z_nodes)
    if avoid_low_solid is not None:
        clear_nodes = [a for a in z_nodes if not avoid_low_solid[a]]
        if clear_nodes:
            cand_nodes = clear_nodes

    if len(cand_nodes) == 1:
        return [centroids[cand_nodes[0]]]

    # Area-weighted centroid first (closest real area centroid)
    tot = sum(poly_sq[a] for a in z_nodes)
    xs = [centroids[a][0] for a in cand_nodes]
    ys = [centroids[a][1] for a in cand_nodes]
    span_xy = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
    # Tiny micro-ledges (< 10,000 sq u and < 120 u across, i.e., ~1-2 player widths) are atomic
    if tot < 10000.0 and span_xy < 120.0:
        eff_max = 1
    elif tot < 28000.0 and span_xy < 200.0:
        eff_max = min(max_samples, 2)
    else:
        eff_max = max_samples

    c_tot = sum(poly_sq[a] for a in cand_nodes)
    mx = sum(centroids[a][0] * poly_sq[a] for a in cand_nodes) / c_tot
    my = sum(centroids[a][1] * poly_sq[a] for a in cand_nodes) / c_tot
    first_a = min(cand_nodes, key=lambda a: (centroids[a][0] - mx) ** 2 + (centroids[a][1] - my) ** 2)
    chosen = [first_a]
    # Farthest-point selection across the Zone's polygons
    while len(chosen) < min(eff_max, len(cand_nodes)):
        best_a = None
        best_d = -1.0
        for a in cand_nodes:
            if a in chosen:
                continue
            ca = centroids[a]
            md = min(_dist3d(ca, centroids[c]) for c in chosen)
            if md > best_d:
                best_d = md
                best_a = a
        if best_a is None or best_d < 28.0:
            break
        chosen.append(best_a)
    return [centroids[a] for a in chosen]


def _eval_combined_rays(
    starts: np.ndarray,
    ends: np.ndarray,
    vis_fn: Callable[[np.ndarray, np.ndarray], np.ndarray],
    obbs: Sequence[Dict[str, Any]],
) -> np.ndarray:
    """Run engine visibility rays + fold exact BVO1 OBB slab test (matching botnav_eyes.hpp)."""
    n = len(starts)
    if n == 0:
        return np.zeros((0,), dtype=np.uint8)
    qual = np.asarray(vis_fn(starts, ends), dtype=np.uint8).copy()
    if not obbs:
        return qual
    alive_idx = np.nonzero(qual > VIS_BLOCKED)[0]
    if len(alive_idx) == 0:
        return qual
    # Vectorized bounding-sphere prefilter against all OBBs so exact slab test only runs on candidates
    s_al = starts[alive_idx]
    e_al = ends[alive_idx]
    mid = 0.5 * (s_al + e_al)
    hl = 0.5 * np.linalg.norm(e_al - s_al, axis=1)
    obb_c = np.asarray([o["center"] for o in obbs], dtype=np.float32)       # (O, 3)
    obb_r = np.asarray([o["bound_radius"] for o in obbs], dtype=np.float32) # (O,)
    # Check in chunks to keep RAM tiny even for 100k rays
    CHUNK = 8192
    for c0 in range(0, len(alive_idx), CHUNK):
        c1 = min(len(alive_idx), c0 + CHUNK)
        dm = mid[c0:c1, None, :] - obb_c[None, :, :]          # (C, O, 3)
        d2 = np.einsum("ijk,ijk->ij", dm, dm)                 # (C, O)
        reach = hl[c0:c1, None] + obb_r[None, :]              # (C, O)
        hit_any = np.any(d2 <= reach * reach, axis=1)
        for local_k in np.nonzero(hit_any)[0]:
            idx = int(alive_idx[c0 + int(local_k)])
            a = (float(starts[idx, 0]), float(starts[idx, 1]), float(starts[idx, 2]))
            b = (float(ends[idx, 0]), float(ends[idx, 1]), float(ends[idx, 2]))
            oq = _obb_to_vis_quality(btz.test_obb_segment(a, b, obbs))
            if oq < qual[idx]:
                qual[idx] = oq
    return qual


def _partition_samples_by_vis_cliques(
    n_s: int,
    pts: Sequence[Tuple[float, float, float]],
    pc: Dict[Tuple[int, int], bool],
    max_groups: int = 4,
) -> List[int]:
    """Greedily partition sample indices 0..n_s-1 into mutually visible cliques; return one seed index per clique."""
    # Start with the two most mutually-blocked, farthest-apart samples as initial seeds
    best_pair = None
    for i in range(n_s):
        for j in range(i + 1, n_s):
            vis_score = (1 if pc.get((i, j), False) else 0) + (1 if pc.get((j, i), False) else 0)
            d = _dist3d(pts[i], pts[j])
            cand = (vis_score, -d, i, j)
            if best_pair is None or cand < best_pair:
                best_pair = cand
    if best_pair is None:
        return [0]
    seeds = [best_pair[2], best_pair[3]]
    # Add additional seeds for any remaining sample that cannot clearly see ANY existing seed
    while len(seeds) < max_groups:
        worst = None
        for i in range(n_s):
            if i in seeds:
                continue
            can_see_any = any(pc.get((i, s), False) and pc.get((s, i), False) for s in seeds)
            if can_see_any:
                continue
            min_d = min(_dist3d(pts[i], pts[s]) for s in seeds)
            cand = (-min_d, i)
            if worst is None or cand < worst:
                worst = cand
        if worst is None:
            break
        seeds.append(worst[1])
    return seeds


def step_c_self_vis_falsifier(
    zones: List[Dict[str, Any]],
    bna: Dict[str, Any],
    cut_edge_flags: Dict[Tuple[int, int], int],
    vis_fn: Callable[[np.ndarray, np.ndarray], np.ndarray],
    obbs: Sequence[Dict[str, Any]],
    avoid_low_solid: Optional[Sequence[bool]] = None,
    max_rounds: int = 16,
) -> Tuple[List[Dict[str, Any]], List[List[Tuple[float, float, float]]], List[float]]:
    """Auto-split any Zone with structural (solid + opaque-OBB) internal clear_frac < 0.60."""
    walk_adj = bna["walk_adj"]
    centroids = bna["centroids"]
    poly_sq = bna["poly_sq"]

    samples: List[List[Tuple[float, float, float]]] = [
        pick_zone_sample_points(z["nodes"], bna, max_samples=4, avoid_low_solid=avoid_low_solid) for z in zones
    ]
    dirty = set(range(len(zones)))
    self_clear = [1.0] * len(zones)

    for _round in range(max_rounds):
        if not dirty:
            break
        # Batch ALL internal crouch-clear rays for dirty zones in ONE call
        starts_l: List[Tuple[float, float, float]] = []
        ends_l: List[Tuple[float, float, float]] = []
        ray_owner: List[Tuple[int, int, int]] = []  # (zi, si, sj)
        for zi in sorted(dirty):
            pts = samples[zi]
            if len(pts) < 2:
                self_clear[zi] = 1.0
                continue
            for si in range(len(pts)):
                p = pts[si]
                eye = (p[0], p[1], p[2] + EYE_Z_STAND)
                for sj in range(len(pts)):
                    if si == sj:
                        continue
                    q = pts[sj]
                    tgt = (q[0], q[1], q[2] + TARGET_Z_CROUCH)
                    starts_l.append(eye)
                    ends_l.append(tgt)
                    ray_owner.append((zi, si, sj))

        if not starts_l:
            break

        starts_arr = np.asarray(starts_l, dtype=np.float32)
        ends_arr = np.asarray(ends_l, dtype=np.float32)
        qual = _eval_combined_rays(starts_arr, ends_arr, vis_fn, obbs)

        pair_clear: Dict[int, Dict[Tuple[int, int], bool]] = defaultdict(dict)
        clear_cnt: Dict[int, int] = defaultdict(int)
        tot_cnt: Dict[int, int] = defaultdict(int)
        for k, (zi, si, sj) in enumerate(ray_owner):
            ok = bool(qual[k] == VIS_CLEAR)
            pair_clear[zi][(si, sj)] = ok
            tot_cnt[zi] += 1
            if ok:
                clear_cnt[zi] += 1

        failing = []
        for zi in sorted(dirty):
            if tot_cnt[zi] > 0:
                self_clear[zi] = clear_cnt[zi] / float(tot_cnt[zi])
            else:
                self_clear[zi] = 1.0
            if self_clear[zi] < SELF_VIS_MIN_CLEAR and len(zones[zi]["nodes"]) >= 2:
                failing.append(zi)

        if not failing or len(zones) >= btz.MAX_ZONES - 2:
            break

        # Prioritize largest failing zones first if close to budget
        failing.sort(key=lambda zi: sum(poly_sq[a] for a in zones[zi]["nodes"]), reverse=True)

        # If approaching MAX_ZONES with many failing zones still left (e.g., giant mp_derail),
        # reclaim budget first by merging tiny mutually-visible passing Zones (preserving self_clear >= 0.60!)
        if len(zones) + len(failing) > btz.MAX_ZONES - 8:
            prev_z = len(zones)
            fail_anchor_areas = {zones[zi]["nodes"][0] for zi in failing}
            zones, samples, self_clear = _cap_zones_to_budget(
                zones, samples, self_clear, bna, vis_fn, obbs, avoid_low_solid=avoid_low_solid,
                max_zones=min(168, Z_TARGET_MAX - 32),
            )
            if len(zones) < prev_z:
                # Only re-evaluate zones containing previously failing anchors (merged pairs already passed >=0.60)
                dirty = {zi for zi, z in enumerate(zones) if any(a in fail_anchor_areas for a in z["nodes"])}
                continue

        next_dirty = set()
        for zi in failing:
            headroom = (btz.MAX_ZONES - 1) - len(zones)
            if headroom <= 0:
                break
            z = zones[zi]
            pts = samples[zi]
            nodes = z["nodes"]
            # Binary split keeps Zone count tight (avoids double reclaim passes on mp_derail)
            max_g = min(2, len(nodes), headroom + 1)
            if max_g < 2:
                continue
            seed_sidxs = _partition_samples_by_vis_cliques(len(pts), pts, pair_clear[zi], max_groups=max_g)
            seed_areas: List[int] = []
            for sidx in seed_sidxs:
                sa = min(nodes, key=lambda a: _dist3d(centroids[a], pts[sidx]))
                if sa not in seed_areas:
                    seed_areas.append(sa)
            if len(seed_areas) < 2:
                nset = set(nodes)
                d0, _ = _dijkstra_subset(nset, walk_adj, [nodes[0]])
                s0 = max(d0, key=d0.get)
                d1, _ = _dijkstra_subset(nset, walk_adj, [s0])
                s1 = max(d1, key=d1.get)
                seed_areas = [s0, s1] if s0 != s1 else [s0]
            if len(seed_areas) < 2:
                continue

            nset = set(nodes)
            _, owner = _dijkstra_subset(nset, walk_adj, seed_areas)
            bmap: Dict[int, List[int]] = defaultdict(list)
            for a in nodes:
                bmap[owner.get(a, seed_areas[0])].append(a)
            parts = _ensure_connected_clusters([b for b in bmap.values() if b], walk_adj)
            if len(parts) < 2:
                continue

            # Cap to headroom + 1 pieces by reattaching smallest extra pieces to a touching neighbor piece
            max_parts = min(len(seed_areas), headroom + 1)
            parts.sort(key=lambda p: sum(poly_sq[a] for a in p), reverse=True)
            if len(parts) > max_parts:
                psets = [set(p) for p in parts[:max_parts]]
                for extra in parts[max_parts:]:
                    e_set = set(extra)
                    attached = False
                    for ps in psets:
                        if any(v in ps for u in e_set for v, _d in walk_adj.get(u, ())):
                            ps.update(e_set)
                            attached = True
                            break
                    if not attached:
                        psets[0].update(e_set)
                parts = [sorted(ps) for ps in psets]

            part_of = {}
            for pi, pnodes in enumerate(parts):
                for a in pnodes:
                    part_of[a] = pi
            for u in nodes:
                for v, _d in walk_adj.get(u, ()):
                    if v in nset and u < v and part_of[u] != part_of[v]:
                        cut_edge_flags[(u, v)] = cut_edge_flags.get((u, v), 0) | btz.EXIT_FLAG_VIS_CUT

            zones[zi] = {
                "nodes": parts[0],
                "has_roof": z["has_roof"],
                "is_elevated": z["is_elevated"],
                "source_cid": z["source_cid"],
            }
            samples[zi] = pick_zone_sample_points(parts[0], bna, max_samples=4, avoid_low_solid=avoid_low_solid)
            self_clear[zi] = 0.0
            next_dirty.add(zi)

            for pnodes in parts[1:]:
                new_zi = len(zones)
                zones.append({
                    "nodes": pnodes,
                    "has_roof": z["has_roof"],
                    "is_elevated": z["is_elevated"],
                    "source_cid": z["source_cid"],
                })
                samples.append(pick_zone_sample_points(pnodes, bna, max_samples=4, avoid_low_solid=avoid_low_solid))
                self_clear.append(0.0)
                next_dirty.add(new_zi)

        dirty = next_dirty

    return zones, samples, self_clear


def _cap_zones_to_budget(
    zones: List[Dict[str, Any]],
    samples: List[List[Tuple[float, float, float]]],
    self_clear: List[float],
    bna: Dict[str, Any],
    vis_fn: Callable[[np.ndarray, np.ndarray], np.ndarray],
    obbs: Sequence[Dict[str, Any]],
    avoid_low_solid: Optional[Sequence[bool]] = None,
    max_zones: int = Z_TARGET_MAX,
) -> Tuple[List[Dict[str, Any]], List[List[Tuple[float, float, float]]], List[float]]:
    """If Z > max_zones, batch-evaluate candidate merges in ONE vis_fn call per round."""
    if len(zones) <= max_zones:
        return zones, samples, self_clear
    walk_adj = bna["walk_adj"]
    poly_sq = bna["poly_sq"]

    rejected_pairs = set()
    for _round in range(6):
        need = len(zones) - max_zones
        if need <= 0:
            break
        zone_of = {}
        for zi, z in enumerate(zones):
            for a in z["nodes"]:
                zone_of[a] = zi
        z_sq = [sum(poly_sq[a] for a in z["nodes"]) for z in zones]
        cands = []
        seen_p = set()
        for zi, z in enumerate(zones):
            for u in z["nodes"]:
                for v, _d in walk_adj.get(u, ()):
                    zj = zone_of.get(v)
                    if zj is None or zj <= zi or (zi, zj) in seen_p:
                        continue
                    seen_p.add((zi, zj))
                    key = (min(z["nodes"][0], zones[zj]["nodes"][0]), max(z["nodes"][0], zones[zj]["nodes"][0]))
                    if key in rejected_pairs:
                        continue
                    if z["has_roof"] != zones[zj]["has_roof"] or z["is_elevated"] != zones[zj]["is_elevated"]:
                        continue
                    cands.append((z_sq[zi] + z_sq[zj], zi, zj, key))
        if not cands:
            break
        cands.sort(key=lambda x: x[0])
        batch_cands = cands[: max(80, need * 6)]

        # Batch ALL candidate merge rays in a SINGLE vis_fn call (never 1 nhost spawn per pair!)
        s_l, e_l, owners = [], [], []
        cand_samples = []
        for ci, (_tot, zi, zj, _key) in enumerate(batch_cands):
            merged_nodes = zones[zi]["nodes"] + zones[zj]["nodes"]
            ns = pick_zone_sample_points(merged_nodes, bna, max_samples=4, avoid_low_solid=avoid_low_solid)
            cand_samples.append(ns)
            for i in range(len(ns)):
                eye = (ns[i][0], ns[i][1], ns[i][2] + EYE_Z_STAND)
                for j in range(len(ns)):
                    if i != j:
                        s_l.append(eye)
                        e_l.append((ns[j][0], ns[j][1], ns[j][2] + TARGET_Z_CROUCH))
                        owners.append(ci)

        clr_cnt = [0] * len(batch_cands)
        tot_cnt = [0] * len(batch_cands)
        if s_l:
            q = _eval_combined_rays(np.asarray(s_l, np.float32), np.asarray(e_l, np.float32), vis_fn, obbs)
            for k, ci in enumerate(owners):
                tot_cnt[ci] += 1
                if q[k] == VIS_CLEAR:
                    clr_cnt[ci] += 1

        # Greedily apply vertex-disjoint passing merges (preserving self_clear >= 0.60!)
        used = set()
        merges_to_apply = []
        for ci, (_tot, zi, zj, key) in enumerate(batch_cands):
            if len(merges_to_apply) >= need:
                break
            sc = (clr_cnt[ci] / float(tot_cnt[ci])) if tot_cnt[ci] > 0 else 1.0
            if sc < SELF_VIS_MIN_CLEAR:
                rejected_pairs.add(key)
                continue
            if zi in used or zj in used:
                continue
            used.add(zi)
            used.add(zj)
            merges_to_apply.append((zi, zj, cand_samples[ci], sc))

        if not merges_to_apply:
            break
        to_remove = set()
        for zi, zj, ns, sc in merges_to_apply:
            zones[zi]["nodes"] = zones[zi]["nodes"] + zones[zj]["nodes"]
            samples[zi] = ns
            self_clear[zi] = sc
            to_remove.add(zj)
        zones = [z for idx, z in enumerate(zones) if idx not in to_remove]
        samples = [s for idx, s in enumerate(samples) if idx not in to_remove]
        self_clear = [sc for idx, sc in enumerate(self_clear) if idx not in to_remove]
    return zones, samples, self_clear


# ------------------------------------------------------------------ Exits, Walk-Time, Vis, Attrs
def _cluster_points_spatial(
    items: Sequence[Dict[str, Any]], max_gap: float = 180.0
) -> List[List[Dict[str, Any]]]:
    """Group spatially close portal/link crossings between the same Zone pair into distinct openings."""
    clusters: List[List[Dict[str, Any]]] = []
    for it in items:
        c = it["center"]
        placed = False
        for cl in clusters:
            if any(_dist3d(c, o["center"]) <= max_gap for o in cl):
                cl.append(it)
                placed = True
                break
        if not placed:
            clusters.append([it])
    return clusters


def _build_exits_and_walk_time(
    zones: List[Dict[str, Any]],
    area_to_zone: Sequence[int],
    zone_centers: Sequence[Tuple[float, float, float]],
    bna: Dict[str, Any],
    cut_edge_flags: Dict[Tuple[int, int], int],
    wall_segs: Sequence[Tuple[float, float, float, float, float, int]],
    wall_grid: Dict[Tuple[int, int], List[int]],
) -> Tuple[List[Dict[str, Any]], List[int]]:
    Z = len(zones)
    dir_portals = bna["dir_portals"]

    # 1. Walk exits grouped by (zA, zB) -> spatially clustered openings
    walk_cross: Dict[Tuple[int, int], List[Dict[str, Any]]] = defaultdict(list)
    for fr, to, p, q, ow in dir_portals:
        zf, zt = area_to_zone[fr], area_to_zone[to]
        if zf == btz.NO_ZONE or zt == btz.NO_ZONE or zf == zt:
            continue
        mid = (0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1]), 0.5 * (p[2] + q[2]))
        e = (fr, to) if fr < to else (to, fr)
        walk_cross[(zf, zt)].append({
            "p": p,
            "q": q,
            "center": mid,
            "width": _dist2d(p, q),
            "ow": ow,
            "flags": cut_edge_flags.get(e, 0),
        })

    exits: List[Dict[str, Any]] = []
    for (zf, zt), items in walk_cross.items():
        has_rev = (zt, zf) in walk_cross
        for cl in _cluster_points_spatial(items, max_gap=180.0):
            # Aggregate outer endpoints p0, p1 maximizing span along opening
            pts = []
            for it in cl:
                pts.append(it["p"])
                pts.append(it["q"])
            best_pair = (pts[0], pts[1], _dist2d(pts[0], pts[1]))
            for i in range(len(pts)):
                for j in range(i + 1, len(pts)):
                    d = _dist2d(pts[i], pts[j])
                    if d > best_pair[2]:
                        best_pair = (pts[i], pts[j], d)
            p0, p1, span_w = best_pair
            # Orient p0=LEFT, p1=RIGHT of travel from_zone -> to_zone matching BNA1 PORTAL winding
            # (areafile.py:16): right-hand normal (-dy, +dx) points into to_zone.
            tx = sum(it["q"][0] - it["p"][0] for it in cl)
            ty = sum(it["q"][1] - it["p"][1] for it in cl)
            dot_t = (p1[0] - p0[0]) * tx + (p1[1] - p0[1]) * ty
            if dot_t < -1e-6 or (
                abs(dot_t) <= 1e-6
                and (-(p1[1] - p0[1])) * (zone_centers[zt][0] - zone_centers[zf][0])
                + (p1[0] - p0[0]) * (zone_centers[zt][1] - zone_centers[zf][1]) < 0.0
            ):
                p0, p1 = p1, p0
            cx = sum(it["center"][0] for it in cl) / len(cl)
            cy = sum(it["center"][1] for it in cl) / len(cl)
            cz = sum(it["center"][2] for it in cl) / len(cl)
            ef = 0
            for it in cl:
                ef |= it["flags"]
            # Stamp EXIT_FLAG_CHOKE strictly on wall-pinched openings <= 130 u
            is_wall_choke = (
                span_w <= CHOKE_MAX_WIDTH_U
                and _touches_wall_3d(p0[0], p0[1], p0[2], wall_segs, wall_grid)
                and _touches_wall_3d(p1[0], p1[1], p1[2], wall_segs, wall_grid)
            )
            if is_wall_choke:
                ef |= btz.EXIT_FLAG_CHOKE
            else:
                ef &= ~btz.EXIT_FLAG_CHOKE
            if (not has_rev) or all(it["ow"] != 0 for it in cl):
                ef |= btz.EXIT_FLAG_ONE_WAY
            d_walk = _dist3d(zone_centers[zf], (cx, cy, cz)) + _dist3d((cx, cy, cz), zone_centers[zt])
            tds = max(1, min(btz.WALK_UNREACHABLE - 1, int(round((d_walk / RUN_SPEED_UPS) * 10.0))))
            exits.append({
                "from_zone": zf,
                "to_zone": zt,
                "link_kind": btz.LINK_WALK,
                "flags": ef,
                "center": (cx, cy, cz),
                "p0": p0,
                "p1": p1,
                "width_u": float(span_w),
                "travel_ds": tds,
            })

    # 2. Off-mesh exits grouped by (zA, zB, link_kind) -> spatially clustered
    link_cross: Dict[Tuple[int, int, int], List[Dict[str, Any]]] = defaultdict(list)
    any_link_pair = set()
    for lk in bna["area_links"]:
        zf, zt = area_to_zone[lk["from_area"]], area_to_zone[lk["to_area"]]
        if zf == btz.NO_ZONE or zt == btz.NO_ZONE or zf == zt:
            continue
        tk, ld = lk["takeoff"], lk["landing"]
        mid = (0.5 * (tk[0] + ld[0]), 0.5 * (tk[1] + ld[1]), 0.5 * (tk[2] + ld[2]))
        any_link_pair.add((zf, zt))
        link_cross[(zf, zt, lk["kind"])].append({
            "takeoff": tk,
            "landing": ld,
            "center": mid,
            "width": lk["width_u"],
            "time_s": lk["time_s"],
        })

    for (zf, zt, kind), items in link_cross.items():
        has_rev = ((zt, zf) in any_link_pair) or ((zt, zf) in walk_cross)
        for cl in _cluster_points_spatial(items, max_gap=160.0):
            n_c = float(len(cl))
            p0 = (
                sum(it["takeoff"][0] for it in cl) / n_c,
                sum(it["takeoff"][1] for it in cl) / n_c,
                sum(it["takeoff"][2] for it in cl) / n_c,
            )
            p1 = (
                sum(it["landing"][0] for it in cl) / n_c,
                sum(it["landing"][1] for it in cl) / n_c,
                sum(it["landing"][2] for it in cl) / n_c,
            )
            ctr = (0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2]))
            width_u = max(it["width"] for it in cl)
            t_move = min(it["time_s"] for it in cl)
            t_total = (_dist3d(zone_centers[zf], p0) + _dist3d(p1, zone_centers[zt])) / RUN_SPEED_UPS + t_move
            tds = max(1, min(btz.WALK_UNREACHABLE - 1, int(round(t_total * 10.0))))
            ef = btz.EXIT_FLAG_ONE_WAY if (not has_rev or kind in (btz.LINK_DROP, btz.LINK_RUNOFF)) else 0
            exits.append({
                "from_zone": zf,
                "to_zone": zt,
                "link_kind": kind,
                "flags": ef,
                "center": ctr,
                "p0": p0,
                "p1": p1,
                "width_u": float(width_u),
                "travel_ds": tds,
            })

    # Sort deterministically by ascending from_zone
    exits.sort(key=lambda e: (e["from_zone"], e["to_zone"], e["link_kind"], round(e["center"][0], 1), round(e["center"][1], 1)))

    # All-pairs Dijkstra for walk_time[Z*Z]
    z_adj: List[List[Tuple[int, int]]] = [[] for _ in range(Z)]
    for ex in exits:
        z_adj[ex["from_zone"]].append((ex["to_zone"], ex["travel_ds"]))

    walk_time = [btz.WALK_UNREACHABLE] * (Z * Z)
    for src in range(Z):
        dist = [btz.WALK_UNREACHABLE] * Z
        dist[src] = 0
        pq = [(0, src)]
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist[u]:
                continue
            for v, w in z_adj[u]:
                nd = d + w
                if nd < dist[v] and nd < btz.WALK_UNREACHABLE:
                    dist[v] = nd
                    heapq.heappush(pq, (nd, v))
        base = src * Z
        for dst in range(Z):
            walk_time[base + dst] = dist[dst]

    return exits, walk_time


def _brandes_chokiness(Z: int, exits: Sequence[Dict[str, Any]]) -> List[float]:
    """Normalized Brandes betweenness centrality on the Zone exit graph ([0, 1])."""
    adj: List[Dict[int, int]] = [{} for _ in range(Z)]
    for ex in exits:
        u, v, w = ex["from_zone"], ex["to_zone"], ex["travel_ds"]
        if v not in adj[u] or w < adj[u][v]:
            adj[u][v] = w

    cb = [0.0] * Z
    for s in range(Z):
        stack: List[int] = []
        pred: List[List[int]] = [[] for _ in range(Z)]
        sigma = [0.0] * Z
        sigma[s] = 1.0
        dist = [1e18] * Z
        dist[s] = 0.0
        pq = [(0.0, s)]
        while pq:
            d, v = heapq.heappop(pq)
            if d > dist[v]:
                continue
            stack.append(v)
            for w_node, weight in adj[v].items():
                nd = d + weight
                if nd < dist[w_node] - 1e-6:
                    dist[w_node] = nd
                    heapq.heappush(pq, (nd, w_node))
                    sigma[w_node] = sigma[v]
                    pred[w_node] = [v]
                elif abs(nd - dist[w_node]) <= 1e-6:
                    sigma[w_node] += sigma[v]
                    pred[w_node].append(v)
        delta = [0.0] * Z
        while stack:
            w_node = stack.pop()
            for v in pred[w_node]:
                if sigma[w_node] > 0.0:
                    delta[v] += (sigma[v] / sigma[w_node]) * (1.0 + delta[w_node])
            if w_node != s:
                cb[w_node] += delta[w_node]

    mx = max(cb) if cb else 0.0
    if mx <= 1e-9:
        return [0.0] * Z
    return [min(1.0, max(0.0, v / mx)) for v in cb]


def _compute_dual_visibility(
    Z: int,
    samples: Sequence[Sequence[Tuple[float, float, float]]],
    z_bmin: Sequence[Tuple[float, float, float]],
    z_bmax: Sequence[Tuple[float, float, float]],
    vis_fn: Callable[[np.ndarray, np.ndarray], np.ndarray],
    obbs: Sequence[Dict[str, Any]],
) -> Tuple[List[int], List[int], int]:
    """Compute threat_vis[Z*Z] (stand || crouch) & clear_frac[Z*Z] (crouch Clear <= threat_vis)."""
    # Build all ray-pairs (stand + crouch) in one contiguous numpy batch
    stand_s: List[Tuple[float, float, float]] = []
    stand_e: List[Tuple[float, float, float]] = []
    crouch_e: List[Tuple[float, float, float]] = []
    pair_meta: List[Tuple[int, int]] = []  # (a, b)

    for a in range(Z):
        pa = samples[a]
        for b in range(Z):
            pb = samples[b]
            if a == b:
                if len(pa) < 2:
                    continue
                for i in range(len(pa)):
                    eye = (pa[i][0], pa[i][1], pa[i][2] + EYE_Z_STAND)
                    for j in range(len(pa)):
                        if i == j:
                            continue
                        stand_s.append(eye)
                        stand_e.append((pa[j][0], pa[j][1], pa[j][2] + TARGET_Z_STAND))
                        crouch_e.append((pa[j][0], pa[j][1], pa[j][2] + TARGET_Z_CROUCH))
                        pair_meta.append((a, b))
                continue

            d_box = _aabb_min_dist3d(z_bmin[a], z_bmax[a], z_bmin[b], z_bmax[b])
            if d_box > VIS_MAX_DIST_U:
                continue
            # Adaptive sample density by distance: 3x3 adjacent (<420u), 2x2 near (<1100u),
            # 2 cross-pairs (<2000u), 1 center pair (2000..4000u) -> <5s/map median, full 4x4 diagonal
            if d_box < 420.0:
                pairs_ab = [(p, q) for p in pa[:3] for q in pb[:3]]
            elif d_box < 1100.0:
                pairs_ab = [(p, q) for p in pa[:2] for q in pb[:2]]
            elif d_box < 2000.0:
                k2 = min(2, len(pa), len(pb))
                pairs_ab = [(pa[i], pb[i]) for i in range(k2)]
            else:
                pairs_ab = [(pa[0], pb[0])]
            for p, q in pairs_ab:
                if _dist3d(p, q) > VIS_MAX_DIST_U:
                    continue
                eye = (p[0], p[1], p[2] + EYE_Z_STAND)
                stand_s.append(eye)
                stand_e.append((q[0], q[1], q[2] + TARGET_Z_STAND))
                crouch_e.append((q[0], q[1], q[2] + TARGET_Z_CROUCH))
                pair_meta.append((a, b))

    n_pairs = len(pair_meta)
    threat_vis = [0] * (Z * Z)
    clear_frac = [0] * (Z * Z)
    for z in range(Z):
        if len(samples[z]) < 2:
            threat_vis[z * Z + z] = 255
            clear_frac[z * Z + z] = 255

    if n_pairs == 0:
        return threat_vis, clear_frac, 0

    s_arr = np.asarray(stand_s, dtype=np.float32)
    e_stand = np.asarray(stand_e, dtype=np.float32)
    e_crouch = np.asarray(crouch_e, dtype=np.float32)

    all_s = np.concatenate([s_arr, s_arr], axis=0)
    all_e = np.concatenate([e_stand, e_crouch], axis=0)
    all_q = _eval_combined_rays(all_s, all_e, vis_fn, obbs)
    q_stand = all_q[:n_pairs]
    q_crouch = all_q[n_pairs:]

    tot = [0] * (Z * Z)
    hit_t = [0] * (Z * Z)
    hit_c = [0] * (Z * Z)

    for k, (a, b) in enumerate(pair_meta):
        idx = a * Z + b
        tot[idx] += 1
        qs = int(q_stand[k])
        qc = int(q_crouch[k])
        # Locked by spec: threat_vis = (stand || crouch), clear_frac = crouch Clear
        if qc == VIS_CLEAR:
            hit_c[idx] += 1
        if qs >= VIS_DEGRADED or qc >= VIS_DEGRADED:
            hit_t[idx] += 1

    for idx in range(Z * Z):
        if tot[idx] > 0:
            tv = int(round(255.0 * hit_t[idx] / tot[idx]))
            cf = int(round(255.0 * hit_c[idx] / tot[idx]))
            tv = max(0, min(255, tv))
            cf = max(0, min(tv, cf))
            threat_vis[idx] = tv
            clear_frac[idx] = cf

    return threat_vis, clear_frac, n_pairs * 2


def _pick_cover_anchors(
    z_areas: Sequence[int],
    zone_center: Tuple[float, float, float],
    bna: Dict[str, Any],
    wall_segs: Sequence[Tuple[float, float, float, float, float, int]],
    wall_grid: Dict[Tuple[int, int], List[int]],
) -> Tuple[int, Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
    """Select up to 2 wall-backed floor cover anchors inside a Zone, spaced >= 96 u apart."""
    centroids = bna["centroids"]
    poly_verts = bna["poly_verts"]
    planes = bna["planes"]
    cands: List[Tuple[float, Tuple[float, float, float]]] = []

    for a in z_areas:
        cx, cy, cz = centroids[a]
        # Candidate points: centroid + 0.72-toward-each-vertex inside convex polygon
        pts = [(cx, cy, cz)]
        pa, pb, pc = planes[a]
        for vx, vy in poly_verts[a]:
            px = cx + 0.72 * (vx - cx)
            py = cy + 0.72 * (vy - cy)
            pts.append((px, py, pa * px + pb * py + pc))
        for px, py, pz in pts:
            gx, gy = int(math.floor(px / 64.0)), int(math.floor(py / 64.0))
            best_d = 999.0
            for idx in wall_grid.get((gx, gy), ()):
                ax, ay, bx, by, wz, _u = wall_segs[idx]
                if abs(wz - pz) <= 36.0:
                    d = _point_seg_dist2d(px, py, ax, ay, bx, by)
                    if d < best_d:
                        best_d = d
            if 18.0 <= best_d <= 56.0:
                # Prefer points close to ideal 28 u wall-backing and away from dead center
                score = abs(best_d - 28.0) - 0.08 * min(200.0, _dist2d((px, py), zone_center))
                cands.append((score, (px, py, pz)))

    cands.sort(key=lambda x: x[0])
    chosen: List[Tuple[float, float, float]] = []
    for _sc, pt in cands:
        if all(_dist3d(pt, o) >= 96.0 for o in chosen):
            chosen.append(pt)
            if len(chosen) >= 2:
                break

    if len(chosen) == 0:
        return 0, ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    if len(chosen) == 1:
        return 1, (chosen[0], (0.0, 0.0, 0.0))
    return 2, (chosen[0], chosen[1])


# ------------------------------------------------------------------ Full Bake Pipeline
def bake_btz_core(
    bna: Dict[str, Any],
    *,
    roof_fn: Callable[[np.ndarray, np.ndarray], np.ndarray],
    vis_fn: Callable[[np.ndarray, np.ndarray], np.ndarray],
    self_vis_fn: Optional[Callable[[np.ndarray, np.ndarray], np.ndarray]] = None,
    roof_lowbeam_fn: Optional[Callable[[np.ndarray, np.ndarray], Tuple[np.ndarray, np.ndarray]]] = None,
    obbs: Sequence[Dict[str, Any]] = (),
    has_bvo1_folded: bool = False,
    hazard_aabbs: Optional[Sequence[Dict[str, Any]]] = None,
) -> Tuple[bytes, Dict[str, Any]]:
    """Core deterministic BTZ1 baker (decoupled from tracesvc so --selftest runs offline)."""
    t0 = time.perf_counter()
    sv_fn = self_vis_fn if self_vis_fn is not None else vis_fn
    na = bna["na"]
    centroids = bna["centroids"]
    poly_sq = bna["poly_sq"]
    area_bmin = bna["area_bmin"]
    area_bmax = bna["area_bmax"]

    # Step A: absorb prop/crate micro-islands
    step_a = step_a_absorb_micro_islands(bna)

    # Step B1: batched upward SOLID (0x1) trace for roofs (and optional low solid <=z+68u beam mask)
    c_arr = np.asarray(centroids, dtype=np.float32)
    r_starts = c_arr.copy()
    r_starts[:, 2] += np.float32(EYE_Z_STAND)
    r_ends = c_arr.copy()
    r_ends[:, 2] += np.float32(ROOF_TRACE_Z)
    if roof_lowbeam_fn is not None:
        raw_roof_hits, low_solid_arr = roof_lowbeam_fn(c_arr, r_ends)
        raw_roof = [bool(h != 0) for h in raw_roof_hits]
        avoid_low_solid: Optional[List[bool]] = [bool(f != 0) for f in low_solid_arr]
    else:
        raw_roof_hits = np.asarray(roof_fn(r_starts, r_ends))
        raw_roof = [bool(h != 0) for h in raw_roof_hits]
        avoid_low_solid = None

    # Step B2: true wall edges + structural partition
    wall_segs, wall_grid = _find_true_walls(bna)
    sub_components, cut_edge_flags = step_b_structural_partition(
        bna, step_a, raw_roof, wall_segs, wall_grid
    )

    # Step C1: adaptive geodesic Voronoi
    zones = step_c_adaptive_voronoi(bna, sub_components, cut_edge_flags)

    # Step C2: structural self-visibility falsifier (solid walls/props + opaque blinds/dense hedges ONLY;
    # never shatters wooded zones on semi-opaque foliage while final matrices keep unbiased foliage!)
    solid_obbs = [o for o in obbs if o["kind"] in (btz.OBB_KIND_OPAQUE_BLINDS, btz.OBB_KIND_DENSE_HEDGE)]
    zones, samples, solid_self_clear = step_c_self_vis_falsifier(
        zones, bna, cut_edge_flags, sv_fn, solid_obbs, avoid_low_solid=avoid_low_solid
    )

    # Enforce hard Z <= Z_TARGET_MAX (200) budget cleanly without breaking solid self_clear >= 0.60
    zones, samples, solid_self_clear = _cap_zones_to_budget(
        zones, samples, solid_self_clear, bna, sv_fn, solid_obbs,
        avoid_low_solid=avoid_low_solid, max_zones=Z_TARGET_MAX,
    )
    Z = len(zones)

    # Assign every area (including Step A absorbed micro-islands!) to its final Zone ID
    area_to_zone = [btz.NO_ZONE] * na
    for zi, z in enumerate(zones):
        for a in z["nodes"]:
            area_to_zone[a] = zi
    for abs_a, anchor_a in step_a["absorbed_area_anchor"].items():
        az = area_to_zone[anchor_a]
        if az != btz.NO_ZONE:
            area_to_zone[abs_a] = az

    # Group all areas (structural + absorbed) per Zone
    zone_all_areas: List[List[int]] = [[] for _ in range(Z)]
    for a, zi in enumerate(area_to_zone):
        if zi != btz.NO_ZONE:
            zone_all_areas[zi].append(a)

    # Compute Zone centers & AABBs
    zone_centers: List[Tuple[float, float, float]] = []
    z_bmin: List[Tuple[float, float, float]] = []
    z_bmax: List[Tuple[float, float, float]] = []
    for zi in range(Z):
        all_a = zone_all_areas[zi]
        # Prefer structural floor areas for center anchor so center isn't on top of a crate
        core_a = zones[zi]["nodes"]
        tot = sum(poly_sq[a] for a in core_a)
        mx = sum(centroids[a][0] * poly_sq[a] for a in core_a) / tot
        my = sum(centroids[a][1] * poly_sq[a] for a in core_a) / tot
        best_a = min(core_a, key=lambda a: (centroids[a][0] - mx) ** 2 + (centroids[a][1] - my) ** 2)
        zone_centers.append(centroids[best_a])
        z_bmin.append((
            min(area_bmin[a][0] for a in all_a),
            min(area_bmin[a][1] for a in all_a),
            min(area_bmin[a][2] for a in all_a),
        ))
        z_bmax.append((
            max(area_bmax[a][0] for a in all_a),
            max(area_bmax[a][1] for a in all_a),
            max(area_bmax[a][2] for a in all_a),
        ))

    # Build directed exits & all-pairs walk_time
    exits, walk_time = _build_exits_and_walk_time(
        zones, area_to_zone, zone_centers, bna, cut_edge_flags, wall_segs, wall_grid
    )
    chokiness = _brandes_chokiness(Z, exits)

    # Dual directed visibility matrices (using exact same samples[z]!)
    threat_vis, clear_frac, total_vis_rays = _compute_dual_visibility(
        Z, samples, z_bmin, z_bmax, vis_fn, obbs
    )

    # Per-zone exit spans
    exit_start = [0] * Z
    exit_count = [0] * Z
    for ex in exits:
        exit_count[ex["from_zone"]] += 1
    cur = 0
    for zi in range(Z):
        exit_start[zi] = cur
        cur += exit_count[zi]

    # Assemble BtzZoneDisk dicts
    zone_dicts: List[Dict[str, Any]] = []
    for zi in range(Z):
        all_a = zone_all_areas[zi]
        wa = sum(poly_sq[a] for a in all_a)
        sky = sum(poly_sq[a] for a in all_a if not raw_roof[a]) / max(1.0, wa)
        sky = min(1.0, max(0.0, sky))

        # Elevation advantage over visible neighbor Zones (threat_vis >= 20%)
        vis_dzs = []
        vis_other_cnt = 0
        for oj in range(Z):
            if oj == zi:
                continue
            if threat_vis[zi * Z + oj] >= 51:
                vis_dzs.append(zone_centers[zi][2] - zone_centers[oj][2])
                vis_other_cnt += 1
        elev_adv = (sum(vis_dzs) / len(vis_dzs)) if vis_dzs else 0.0

        # Openness = mean incoming threat_vis from nearby Zones within 2,500 u
        in_vals = []
        for oj in range(Z):
            if oj == zi:
                continue
            if _dist3d(zone_centers[oj], zone_centers[zi]) <= 2500.0:
                in_vals.append(threat_vis[oj * Z + zi] / 255.0)
        openness = (sum(in_vals) / len(in_vals)) if in_vals else 0.0
        openness = min(1.0, max(0.0, openness))

        # Overlook anchor: highest-Z sample/area in core_a (preferring elevated overlook edge)
        core_a = zones[zi]["nodes"]
        ovl_a = max(core_a, key=lambda a: (centroids[a][2], poly_sq[a]))
        overlook = centroids[ovl_a]
        has_overlook = bool(zones[zi]["is_elevated"] or (elev_adv >= 36.0 and vis_other_cnt >= 2))

        cover_cnt, cover_pos = _pick_cover_anchors(core_a, zone_centers[zi], bna, wall_segs, wall_grid)

        zf = 0
        if zones[zi]["has_roof"]:
            zf |= btz.ZONE_FLAG_HAS_ROOF
        if zones[zi]["is_elevated"]:
            zf |= btz.ZONE_FLAG_ELEVATED_DECK
        if has_overlook:
            zf |= btz.ZONE_FLAG_HAS_OVERLOOK

        zone_dicts.append({
            "area_count": len(all_a),
            "exit_start": exit_start[zi],
            "exit_count": exit_count[zi],
            "flags": zf,
            "cover_count": cover_cnt,
            "walkable_area": float(wa),
            "sky_exposure": float(sky),
            "chokiness": float(chokiness[zi]),
            "elevation_advantage": float(elev_adv),
            "openness": float(openness),
            "center": zone_centers[zi],
            "overlook": overlook,
            "cover_pos": cover_pos,
            "bounds_min": z_bmin[zi],
            "bounds_max": z_bmax[zi],
        })

    hdr_flags = btz.HEADER_FLAG_HAS_BVO1_FOLDED if has_bvo1_folded else 0
    raw_btz = btz.pack_btz(
        mapname=bna["map"],
        bna_bake_sha256=bna["binding"]["bna_bake_sha256"],
        bna_area_count=bna["binding"]["bna_area_count"],
        bna_areas_fnv=bna["binding"]["bna_areas_fnv"],
        area_to_zone=area_to_zone,
        zones=zone_dicts,
        exits=exits,
        walk_time=walk_time,
        threat_vis=threat_vis,
        clear_frac=clear_frac,
        visual_obbs=obbs,
        flags=hdr_flags,
        hazard_aabbs=hazard_aabbs,
    )

    # Fail-closed read-back verification against paired BNA binding
    verified = btz.read_btz(raw_btz, expected_map=bna["map"], bna_binding=bna["binding"])

    dt = time.perf_counter() - t0
    assigned = sum(1 for x in area_to_zone if x != btz.NO_ZONE)
    self_clears = [clear_frac[z * Z + z] / 255.0 for z in range(Z)]
    vis_fail_cnt = sum(1 for sc in self_clears if sc < SELF_VIS_MIN_CLEAR)
    solid_vis_fail_cnt = sum(1 for sc in solid_self_clear if sc < SELF_VIS_MIN_CLEAR)
    min_solid_sc = min(solid_self_clear) if solid_self_clear else 1.0
    choke_exit_cnt = sum(1 for ex in exits if (ex["flags"] & btz.EXIT_FLAG_CHOKE) != 0)
    roof_exit_cnt = sum(1 for ex in exits if (ex["flags"] & btz.EXIT_FLAG_ROOF_CUT) != 0)
    vis_exit_cnt = sum(1 for ex in exits if (ex["flags"] & btz.EXIT_FLAG_VIS_CUT) != 0)
    offmesh_exit_cnt = sum(1 for ex in exits if ex["link_kind"] != btz.LINK_WALK)

    stats = {
        "map": bna["map"],
        "zones": Z,
        "exits": len(exits),
        "choke_exits": choke_exit_cnt,
        "roof_exits": roof_exit_cnt,
        "vis_exits": vis_exit_cnt,
        "offmesh_exits": offmesh_exit_cnt,
        "obbs": len(obbs),
        "hazards": verified["hazard_count"],
        "assigned_areas": assigned,
        "total_areas": na,
        "min_solid_self_clear": min_solid_sc,
        "solid_vis_fail_count": solid_vis_fail_cnt,
        "min_self_clear": min(self_clears),
        "vis_fail_count": vis_fail_cnt,
        "vis_rays": total_vis_rays,
        "bytes": len(raw_btz),
        "elapsed_s": dt,
        "payload_fnv": verified["payload_fnv"],
    }
    return raw_btz, stats


# ------------------------------------------------------------------ Live tracesvc runner
def _load_bvo1_for_map(mapname: str, bvo1_dir: Path) -> Tuple[List[Dict[str, Any]], bool]:
    """Load verified BVO1 OBBs for mapname if present in bvo1_dir (fail-closed on corrupt)."""
    manifest_p = bvo1_dir / "bvo1_manifest.json"
    bvo_p = bvo1_dir / f"{mapname}.bvo1"
    if bvo_p.exists():
        parsed = btz.read_bvo1_bytes(bvo_p.read_bytes(), expected_map=mapname)
        return parsed["obbs"], True
    if manifest_p.exists():
        # Verified 0-OBB map in clean 52-map manifest
        m = json.loads(manifest_p.read_text(encoding="utf-8"))
        maps_tbl = m.get("maps", {})
        if mapname in maps_tbl and int(maps_tbl[mapname].get("obb_count", -1)) == 0:
            return [], True
    return [], False


def bake_map_live(
    mapname: str,
    *,
    bna_dir: Path = DEFAULT_BNA_DIR,
    bvo1_dir: Path = DEFAULT_BVO1_DIR,
    manifest: Path = DEFAULT_MOVEMENT_MANIFEST,
    out_path: Optional[Path] = None,
) -> Dict[str, Any]:
    """Bake one real map using fail-closed tracesvc.world_movement + sight_trace + vis_rays."""
    import tracesvc  # engine-host venv

    t_all = time.perf_counter()
    bna_path = bna_dir / f"{mapname}-v2.bna"
    if not bna_path.exists():
        raise FileNotFoundError(f"missing BNA v4 file: {bna_path}")
    if not manifest.exists():
        raise FileNotFoundError(f"missing movement_worlds_manifest.json: {manifest}")

    bna = parse_bna_v4_full(bna_path)
    obbs, has_bvo1 = _load_bvo1_for_map(mapname, bvo1_dir)
    hazard_aabbs = btz.extract_hazard_aabbs_for_map(mapname)

    # Strict fail-closed movement-worlds load (NEVER fallback to bare tracesvc.world())
    t_w0 = time.perf_counter()
    w = tracesvc.world_movement(mapname, manifest=manifest, unlink_clients=True)
    t_world = time.perf_counter() - t_w0

    def roof_fn(starts: np.ndarray, ends: np.ndarray) -> np.ndarray:
        st, hit = tracesvc.sight_trace(w, starts, ends, mask=ROOF_MASK)
        if np.any(st != 0):
            bad = int(np.nonzero(st != 0)[0][0])
            raise RuntimeError(f"{mapname}: roof sight_trace failed at idx {bad} (status={int(st[bad])})")
        return hit

    def roof_and_lowbeam_fn(c_arr: np.ndarray, r_ends: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        # Single batched SOLID-only (0x1) BulletTrace (z+24 -> z+2500):
        # detects BOTH solid roofs (never masked by foliage below!) AND low solid crouch beams/pipes
        # (hit_dist <= 44 u, i.e., <= z+68 u where standing eye z+60 would be startsolid).
        # NEVER excludes 0x2 foliage so wooded zones keep unbiased visibility & openness!
        s = c_arr.copy()
        s[:, 2] += np.float32(24.0)
        st, raw = tracesvc.bullet_trace(w, s, r_ends, mask=ROOF_MASK, batch=50_000, workers=1)
        if np.any(st != 0):
            bad = int(np.nonzero(st != 0)[0][0])
            raise RuntimeError(f"{mapname}: roof/beam bullet_trace failed at idx {bad} (status={int(st[bad])})")
        frac = raw[:, 0:4].copy().view("<f4")[:, 0]
        solid_start = (raw[:, 0x28] != 0) | (raw[:, 0x29] != 0)
        hit = solid_start | (frac < 1.0)
        hit_dist = np.where(solid_start, 0.0, frac * (ROOF_TRACE_Z - 24.0))
        low_solid = hit & (hit_dist <= 44.0)
        return hit.astype(np.int32), low_solid.astype(np.int32)

    # Structural self-vis mask: SOLID walls/props/opaque WITHOUT 0x2 foliage so Step C splits rooms,
    # train cars, & hill crests without shattering pine forests around individual branches.
    SELF_VIS_SOLID_MASK = (tracesvc.BULLET_MASK | tracesvc.SIGHT_MASK) & ~tracesvc.CONTENTS_FOLIAGE  # 0x807831
    SIGHT_SOLID_MASK = tracesvc.SIGHT_MASK & ~tracesvc.CONTENTS_FOLIAGE  # 0x801801

    def self_vis_fn(starts: np.ndarray, ends: np.ndarray) -> np.ndarray:
        n_r = len(starts)
        if n_r == 0:
            return np.zeros((0,), dtype=np.uint8)
        st, raw = tracesvc.bullet_trace(
            w, starts, ends, mask=SELF_VIS_SOLID_MASK, batch=50_000, workers=1
        )
        if np.any(st != 0):
            bad = int(np.nonzero(st != 0)[0][0])
            raise RuntimeError(f"{mapname}: self_vis bullet_trace stopped at idx {bad} (status={int(st[bad])})")
        frac = raw[:, 0:4].copy().view("<f4")[:, 0]
        cont = raw[:, 0x14:0x18].copy().view("<u4")[:, 0]
        sflags = raw[:, 0x10:0x14].copy().view("<u4")[:, 0]
        surf_type = (sflags >> np.uint32(20)) & np.uint32(0x1F)
        solid_st = (raw[:, 0x28] != 0) | (raw[:, 0x29] != 0)
        # Step through glass (surf_type==9) / skip_contents (0x30000) ONLY when SIGHT_SOLID_MASK
        # bits are NOT set (e.g. solid train-car props 0x8031640 have 0x801000 and are hard-blocked).
        skip_need = (
            (~solid_st)
            & (frac < 1.0)
            & ((cont & np.uint32(SIGHT_SOLID_MASK)) == 0)
            & (
                ((cont & np.uint32(tracesvc.SKIP_CONTENTS)) != 0)
                | (surf_type == np.uint32(tracesvc.GLASS_SURFACE_TYPE))
            )
        )
        if np.any(skip_need):
            ni = np.flatnonzero(skip_need)
            a_sub = starts[ni].astype(np.float64)
            delta = ends[ni].astype(np.float64) - a_sub
            rlen = np.sqrt(np.sum(delta * delta, axis=1))
            done = rlen * frac[ni].astype(np.float64) + 1.0
            go_mask = (rlen > 1.0) & (done < rlen)
            past_i = ni[~go_mask]
            if len(past_i):
                frac[past_i] = 1.0
            go_i = ni[go_mask]
            if len(go_i):
                u = (done[go_mask] / rlen[go_mask])[:, None]
                frm = (a_sub[go_mask] + delta[go_mask] * u).astype(np.float32)
                st2, raw2 = tracesvc.bullet_trace(
                    w, frm, ends[go_i], mask=SELF_VIS_SOLID_MASK, batch=50_000, workers=1
                )
                if np.any(st2 != 0):
                    bad = int(np.nonzero(st2 != 0)[0][0])
                    raise RuntimeError(f"{mapname}: self_vis skip bullet_trace stopped at {bad}")
                raw[go_i] = raw2
                frac[go_i] = raw2[:, 0:4].copy().view("<f4")[:, 0]
                solid_st[go_i] = (raw2[:, 0x28] != 0) | (raw2[:, 0x29] != 0)
        is_clear = (~solid_st) & (~(frac < 1.0))
        return np.where(is_clear, VIS_CLEAR, VIS_BLOCKED).astype(np.uint8)

    def vis_fn(starts: np.ndarray, ends: np.ndarray) -> np.ndarray:
        n_r = len(starts)
        w_cnt = 4 if n_r >= 30_000 else (2 if n_r >= 8_000 else 1)
        b_sz = max(4_000, min(30_000, (n_r + w_cnt - 1) // w_cnt)) if w_cnt > 1 else 50_000
        res = tracesvc.vis_rays(w, starts, ends, max_skips=3, batch=b_sz, workers=w_cnt)
        return res["quality"]

    raw_btz, stats = bake_btz_core(
        bna,
        roof_fn=roof_fn,
        vis_fn=vis_fn,
        self_vis_fn=self_vis_fn,
        roof_lowbeam_fn=roof_and_lowbeam_fn,
        obbs=obbs,
        has_bvo1_folded=has_bvo1,
        hazard_aabbs=hazard_aabbs,
    )
    stats["world_load_s"] = t_world
    stats["total_s"] = time.perf_counter() - t_all

    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_bytes(raw_btz)
        stats["out_path"] = str(out_path)
    return stats


# ------------------------------------------------------------------ Offline Selftest
def run_selftest() -> None:
    """Offline end-to-end selftest (no nhost needed): verifies Step A/B/C, vis falsifier, & BTZ1 pack."""
    # Construct a synthetic 2-room + courtyard + crate micro-island + elevated balcony map (42 polygons)
    # Room 0 (x in 0..400, roof=True) -- 80u doorway --> Room 1 (x in 400..800, roof=True)
    # Room 1 -- outdoor step --> Courtyard (x in 800..1600, roof=False, split by opaque partition wall at x=1200)
    # Crate micro-island (diam 40u, z=+28u) on Room 0 -> MUST be absorbed by Step A!
    # Elevated balcony (x in 800..1100, z=+120u, area 30k) via ladder -> MUST stay distinct ELEVATED_DECK!
    polys = []
    centroids = []
    poly_sq = []
    planes = []
    bmin = []
    bmax = []

    def add_rect(x0, y0, x1, y1, z):
        idx = len(polys)
        polys.append([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
        centroids.append((0.5 * (x0 + x1), 0.5 * (y0 + y1), z))
        poly_sq.append((x1 - x0) * (y1 - y0))
        planes.append((0.0, 0.0, z))
        bmin.append((x0, y0, z))
        bmax.append((x1, y1, z))
        return idx

    # Build a 4x10 grid of 100x100 polygons (40 areas: x in 0..1000, y in 0..400, z=0)
    grid_id = {}
    for gx in range(10):
        for gy in range(4):
            grid_id[(gx, gy)] = add_rect(gx * 100.0, gy * 100.0, (gx + 1) * 100.0, (gy + 1) * 100.0, 0.0)

    # Crate micro-island (40x40, z=28) above cell (1, 1) + stacked crate2 (24x24, z=54) above crate1
    # Tests transitive multi-hop micro-island absorption!
    crate_id = add_rect(130.0, 130.0, 170.0, 170.0, 28.0)
    crate2_id = add_rect(138.0, 138.0, 162.0, 162.0, 54.0)
    # Elevated balcony (200x150, z=120) above courtyard
    balc_id = add_rect(700.0, 50.0, 900.0, 200.0, 120.0)
    na = len(polys)

    # Portals: full grid EXCEPT a wall between gx=3 and gx=4 with only 1 doorway at gy=1 (width 100u <= 130u)
    dir_portals = []
    undir_portals = {}
    walk_adj = defaultdict(list)

    def add_portal(u, v, p, q):
        dir_portals.append((u, v, p, q, 0))
        dir_portals.append((v, u, q, p, 0))
        d = _dist2d(centroids[u], centroids[v])
        walk_adj[u].append((v, d))
        walk_adj[v].append((u, d))
        key = (u, v) if u < v else (v, u)
        undir_portals[key] = (p, q, 0)

    for gx in range(10):
        for gy in range(4):
            u = grid_id[(gx, gy)]
            if gx + 1 < 10:
                # Wall at x=400 except doorway at gy=1; eastbound +X has LEFT=(x, y+100), RIGHT=(x, y)
                if not (gx == 3 and gy != 1):
                    v = grid_id[(gx + 1, gy)]
                    x = (gx + 1) * 100.0
                    add_portal(u, v, (x, (gy + 1) * 100.0, 0.0), (x, gy * 100.0, 0.0))
            if gy + 1 < 4:
                # Northbound +Y has LEFT=(x, y), RIGHT=(x+100, y)
                v = grid_id[(gx, gy + 1)]
                y = (gy + 1) * 100.0
                add_portal(u, v, (gx * 100.0, y, 0.0), ((gx + 1) * 100.0, y, 0.0))

    area_links = [
        {
            "from_area": grid_id[(1, 1)], "to_area": crate_id, "kind": btz.LINK_MANTLE,
            "takeoff": (125.0, 150.0, 0.0), "landing": (150.0, 150.0, 28.0), "width_u": 40.0, "time_s": 0.5,
        },
        {
            "from_area": crate_id, "to_area": grid_id[(1, 1)], "kind": btz.LINK_DROP,
            "takeoff": (150.0, 150.0, 28.0), "landing": (125.0, 150.0, 0.0), "width_u": 40.0, "time_s": 0.3,
        },
        {
            "from_area": crate_id, "to_area": crate2_id, "kind": btz.LINK_MANTLE,
            "takeoff": (140.0, 150.0, 28.0), "landing": (150.0, 150.0, 54.0), "width_u": 24.0, "time_s": 0.4,
        },
        {
            "from_area": crate2_id, "to_area": crate_id, "kind": btz.LINK_DROP,
            "takeoff": (150.0, 150.0, 54.0), "landing": (140.0, 150.0, 28.0), "width_u": 24.0, "time_s": 0.2,
        },
        {
            "from_area": grid_id[(7, 0)], "to_area": balc_id, "kind": btz.LINK_LADDER,
            "takeoff": (750.0, 45.0, 0.0), "landing": (750.0, 70.0, 120.0), "width_u": 32.0, "time_s": 2.1,
        },
        {
            "from_area": balc_id, "to_area": grid_id[(7, 0)], "kind": btz.LINK_DROP,
            "takeoff": (750.0, 70.0, 120.0), "landing": (750.0, 45.0, 0.0), "width_u": 64.0, "time_s": 0.6,
        },
    ]

    bna = {
        "binding": {
            "map": "mp_bake_selftest",
            "bna_bake_sha256": b"\x22" * 32,
            "bna_area_count": na,
            "bna_areas_fnv": 0xCAFEBABE,
        },
        "map": "mp_bake_selftest",
        "na": na,
        "pitch": 16.0,
        "poly_verts": polys,
        "planes": planes,
        "centroids": centroids,
        "poly_sq": poly_sq,
        "area_bmin": bmin,
        "area_bmax": bmax,
        "dir_portals": dir_portals,
        "undir_portals": undir_portals,
        "walk_adj": dict(walk_adj),
        "area_links": area_links,
    }

    # Mock roof: x < 600 is indoor (roof=1), x >= 600 is outdoor (roof=0)
    def mock_roof(starts: np.ndarray, _ends: np.ndarray) -> np.ndarray:
        return (starts[:, 0] < 600.0).astype(np.int32)

    # Mock visibility: wall at x=400 blocks except y in [100,200]; low waist-high divider at x=800
    # blocks crouch (end.z < 45) while stand (end.z >= 45) sees OVER it! Tests clear_frac < threat_vis & vis_falsifier!
    def mock_vis(starts: np.ndarray, ends: np.ndarray) -> np.ndarray:
        out = np.full((len(starts),), VIS_CLEAR, dtype=np.uint8)
        for i in range(len(starts)):
            x0, y0, z0 = float(starts[i, 0]), float(starts[i, 1]), float(starts[i, 2])
            x1, y1, z1 = float(ends[i, 0]), float(ends[i, 1]), float(ends[i, 2])
            if (x0 < 400.0) != (x1 < 400.0):
                t = (400.0 - x0) / (x1 - x0)
                ym = y0 + t * (y1 - y0)
                if not (100.0 <= ym <= 200.0):
                    out[i] = VIS_BLOCKED
                    continue
            if (x0 < 800.0) != (x1 < 800.0) and z0 < 100.0 and z1 < 45.0:
                # Waist-high cover: blocks crouch target, visible to standing chest!
                out[i] = VIS_BLOCKED
        return out

    # Add 1 visual-only opaque blind OBB across x=200 (y in 0..400)
    blind_obb = btz._validate_obb_tuple(
        (200.0, 200.0, 50.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 200.0, 40.0, btz.OBB_KIND_OPAQUE_BLINDS),
        0,
    )

    raw_btz, stats = bake_btz_core(
        bna, roof_fn=mock_roof, vis_fn=mock_vis, obbs=[blind_obb], has_bvo1_folded=True
    )
    parsed = btz.read_btz(raw_btz, expected_map="mp_bake_selftest", bna_binding=bna["binding"])

    # Assertions:
    # 1. 100% areas assigned
    assert stats["assigned_areas"] == na
    # 2. Crate & stacked crate2 micro-islands transitively absorbed into parent floor area (1, 1)
    assert parsed["area_to_zone"][crate_id] == parsed["area_to_zone"][grid_id[(1, 1)]]
    assert parsed["area_to_zone"][crate2_id] == parsed["area_to_zone"][grid_id[(1, 1)]]
    # 3. Elevated balcony stayed distinct & flagged ELEVATED_DECK
    bz = parsed["area_to_zone"][balc_id]
    assert bz != parsed["area_to_zone"][grid_id[(7, 0)]]
    assert (parsed["zones"][bz]["flags"] & btz.ZONE_FLAG_ELEVATED_DECK) != 0
    # 4. Zero structural solid self-visibility failures (< 0.60) — even across blind OBB & waist-high divider!
    assert stats["solid_vis_fail_count"] == 0, f"expected 0 solid self-vis failures, got {stats['solid_vis_fail_count']}"
    assert stats["min_solid_self_clear"] >= SELF_VIS_MIN_CLEAR
    assert stats["vis_fail_count"] == 0, f"expected 0 self-vis failures, got {stats['vis_fail_count']}"
    assert stats["min_self_clear"] >= SELF_VIS_MIN_CLEAR
    # 5. Waist-high divider produced at least one pair with threat_vis > clear_frac
    Z = parsed["zone_count"]
    assert any(parsed["threat_vis"][i] > parsed["clear_frac"][i] for i in range(Z * Z))
    # 6. Every walk exit has correct p0=LEFT/p1=RIGHT winding & wall-pinched CHOKE only
    ws_test, wg_test = _find_true_walls(bna)
    for ex in parsed["exits"]:
        if ex["link_kind"] != btz.LINK_WALK:
            continue
        p0, p1 = ex["p0"], ex["p1"]
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        cf = parsed["zones"][ex["from_zone"]]["center"]
        ct = parsed["zones"][ex["to_zone"]]["center"]
        # Right-hand normal (-dy, +dx) must point into to_zone
        assert (-dy) * (ct[0] - cf[0]) + dx * (ct[1] - cf[1]) > 0.0, f"inverted walk exit: {ex}"
        if ex["flags"] & btz.EXIT_FLAG_CHOKE:
            assert ex["width_u"] <= CHOKE_MAX_WIDTH_U + 1e-3
            assert _touches_wall_3d(p0[0], p0[1], p0[2], ws_test, wg_test)
            assert _touches_wall_3d(p1[0], p1[1], p1[2], ws_test, wg_test)
    print(
        f"bake_btz.py --selftest PASS: Z={Z} E={stats['exits']} "
        f"(choke={stats['choke_exits']}, roof={stats['roof_exits']}, vis={stats['vis_exits']}, offmesh={stats['offmesh_exits']}) "
        f"min_self_clear={stats['min_self_clear']:.3f} bytes={stats['bytes']} ({stats['elapsed_s']:.2f}s)"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="Bake Stage 2 BTZ1 v1 tactical zone graphs")
    ap.add_argument("maps", nargs="*", help="Map names to bake (or --gate4)")
    ap.add_argument("--gate4", action="store_true", help="Bake mandatory 4-map Viewer gate")
    ap.add_argument("--out-dir", type=Path, default=DEFAULT_SPIKE_DIR, help="Output directory")
    ap.add_argument("--bna-dir", type=Path, default=DEFAULT_BNA_DIR, help="Input -v2.bna directory")
    ap.add_argument("--bvo1-dir", type=Path, default=DEFAULT_BVO1_DIR, help="Input .bvo1 directory")
    ap.add_argument("--manifest", type=Path, default=DEFAULT_MOVEMENT_MANIFEST, help="movement_worlds_manifest.json")
    ap.add_argument("--patch-hazards", action="store_true", help="Fast-patch Section 8 trigger_hurt AABBs onto existing -v2.btz files in --out-dir without tracesvc")
    ap.add_argument("--selftest", action="store_true", help="Run offline end-to-end selftest")
    args = ap.parse_args()

    if args.selftest:
        run_selftest()
        return 0

    if args.patch_hazards:
        targets = list(GATE_4_MAPS) if args.gate4 else list(args.maps)
        if not targets:
            targets = sorted(p.name[:-7] for p in args.out_dir.glob("*-v2.btz"))
        patched = 0
        for m in targets:
            btz_p = args.out_dir / f"{m}-v2.btz"
            if not btz_p.is_file():
                print(f"[skip] {m}: missing {btz_p}")
                continue
            hz = btz.extract_hazard_aabbs_for_map(m)
            if hz is None:
                print(f"[skip] {m}: no navmeasure trigger dump")
                continue
            raw_in = btz_p.read_bytes()
            raw_out = btz.patch_btz_hazards(raw_in, hz, expected_map=m)
            btz_p.write_bytes(raw_out)
            patched += 1
            print(f"[patch-hazards] {m:16s} H={len(hz):2d} bytes {len(raw_in)} -> {len(raw_out)} (+{len(raw_out) - len(raw_in)} B)")
        print(f"[patch-hazards] DONE ({patched} maps patched)")
        return 0

    maps = list(GATE_4_MAPS) if args.gate4 else list(args.maps)
    if not maps:
        ap.print_help()
        return 2

    # Run at below-normal priority per machine hygiene rules
    if os.name == "nt":
        try:
            import ctypes
            ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x00004000)
        except Exception:
            pass

    results = []
    for m in maps:
        out_p = args.out_dir / f"{m}-v2.btz"
        st = bake_map_live(
            m,
            bna_dir=args.bna_dir,
            bvo1_dir=args.bvo1_dir,
            manifest=args.manifest,
            out_path=out_p,
        )
        results.append(st)
        print(
            f"{m:14s} Z={st['zones']:3d} E={st['exits']:4d} (chk={st['choke_exits']:3d} rf={st['roof_exits']:3d} "
            f"vis={st['vis_exits']:3d} off={st['offmesh_exits']:3d}) O={st['obbs']:3d} "
            f"areas={st['assigned_areas']}/{st['total_areas']} "
            f"solid_self={st['min_solid_self_clear']:.3f}(sfail={st['solid_vis_fail_count']}) "
            f"fol_self={st['min_self_clear']:.3f}(ffail={st['vis_fail_count']}) rays={st['vis_rays']:6d} "
            f"sz={st['bytes']//1024:3d}KB bake={st['elapsed_s']:.2f}s world={st['world_load_s']:.2f}s tot={st['total_s']:.2f}s"
        )

    if len(results) > 1:
        med_bake = float(np.median([r["elapsed_s"] for r in results]))
        med_tot = float(np.median([r["total_s"] for r in results]))
        print(f"SUMMARY ({len(results)} maps): median bake={med_bake:.2f}s median total={med_tot:.2f}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
