#!/usr/bin/env python3
"""Offline Tier 2 Visual-Only OBB Extractor (.ff -> .bvo1) for Stage 1 Native Eyes.

Reads canonical IW5 .ff fastfiles on disk via tools/iw5ff.py (zero server captures) and emits
compact BVO1 binary sidecars (botnav/<mapname>.bvo1, locked spec dll-3c5e / spec):
  - 64-byte header ("BVO1", version=1, flags=0, obb_count<=1536, payload_fnv1a, source_ff_tag, mapname[40])
  - obb_count x 64-byte VisualObbDisk (center[3], axis0[3], axis1[3], axis2[3], half[3], kind_flags)

Extracts TWO visual-only (zero-collision) occluder sources directly from IW5 binary zone layouts
verified against iw5mp.exe (Load_clipMap_t 0x4c54a0, Load_ClipInfo 0x4c1ae0, Load_ClipMaterialArray
0x4bc6b0, Load_GfxWorld 0x4c4600, Load_GfxWorldDraw 0x4c4350, Load_GfxWorldDpvsStatic 0x4c3f00,
Load_GfxSurfaceArray 0x4c02a0, Load_GfxStaticModelDrawInstArray 0x4c3d10):
  1. GfxWorld BSP draw surfaces whose clipMap material has contentFlags == 0 and matches visual
     opaque blockers (e.g. mp_highrise wc/usa_venetian_blinds -> kind=0 opaque_blinds, NO inside-skip)
     or dense visual foliage -> grouped by coplanar plane, split per connected component, filtered
     to playable mapEnts spawn bounds, and fit to razor-tight yaw OBBs.
  2. GfxStaticModelDrawInst placements whose XModel has contents == 0 (visual-only hedges/foliage/blinds,
     e.g. foliage_hedge_wallmodularmid_1 / foliage_hedge_wallmodulartall_1 -> kind=1 dense_hedge or
     kind=2 semi_opaque_foliage, flag 0x100 = is_smodel), supporting both retail inline XModels and
     Plutonium OAT top-level XAssetList XModels, verified with vegzone.py's >=98% upright height pairing.

Usage:
    python tools/navbake/extract_bvo1.py --selftest
    python tools/navbake/extract_bvo1.py mp_highrise --inspect --out runs/bvo1/mp_highrise.bvo1
"""
from __future__ import annotations

import argparse
import math
import re
import struct
import sys
import zlib
from collections import Counter
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tools/enginehost"))

# ------------------------------------------------------------------ BVO1 Spec (dll-3c5e)
BVO1_MAGIC = b"BVO1"
BVO1_VERSION = 1
BVO1_HEADER_FMT = "<4sIIIII40s"
BVO1_RECORD_FMT = "<15fI"
BVO1_HEADER_SIZE = struct.calcsize(BVO1_HEADER_FMT)   # 64
BVO1_RECORD_SIZE = struct.calcsize(BVO1_RECORD_FMT)   # 64
BVO1_MAX_OBBS = 1536

assert BVO1_HEADER_SIZE == 64
assert BVO1_RECORD_SIZE == 64

KIND_OPAQUE_BLINDS = 0       # hard block, NO inside-skip
KIND_DENSE_HEDGE = 1         # hard block unless observer eye is inside box
KIND_SEMI_OPAQUE_FOLIAGE = 2 # degraded sight unless observer eye is inside box
FLAG_IS_SMODEL = 0x100       # provenance bit: 0 = GfxWorld drawsurf, 1 = GfxStaticModelDrawInst

# Visual-only BSP surface classification (must have clipMap contentFlags == 0)
_BSP_EXCLUDE_RE = re.compile(
    r"(decal|_dec($|_)|shadow|glass|wire|chainlink|fence|grate|grille|mesh|grid|alpha_fence|rail|"
    r"poster|paper|stain|grime|blood|crack|graffiti|sign|sky|caulk|clip|trigger|nodraw|"
    r"water|puddle|carpet|rug|mat_|leaf_ground|leaves_ground|trash|litter|cable|rope|"
    r"(^|_)bg_|mountainside|terrain|cliff|dirt|soil|vista)",
    re.IGNORECASE,
)
_BSP_OPAQUE_BLIND_RE = re.compile(
    r"(venetian_blind|blinds|curtain|drape|shutter|awning|tarp|banner)",
    re.IGNORECASE,
)
_BSP_FOLIAGE_RE = re.compile(
    r"(^|[_/])(hedge|bush|shrub|foliage_hedge|foliage_bush|ivy_thick)",
    re.IGNORECASE,
)

# Visual-only XModel classification (must have XModel contents == 0)
_SMODEL_EXCLUDE_RE = re.compile(
    r"(flower|grass|weed|fern|clover|moss|ground|litter|leaf|leaves|twig|branch|stump|"
    r"pot|planter|decal|rope|wire|cable|vine_flat|vista|_set_|tarps?_|_distant)",
    re.IGNORECASE,
)
_SMODEL_OPAQUE_BLIND_RE = re.compile(
    r"(venetian_blind|blinds|curtain|drape)",
    re.IGNORECASE,
)
_SMODEL_DENSE_HEDGE_RE = re.compile(
    r"(foliage_hedge_wallmodular|hedge_wall|prk_hedge|hedge_box|hedge_trimmed|hedge_square)",
    re.IGNORECASE,
)
_SMODEL_FOLIAGE_RE = re.compile(
    r"(foliage_hedge|foliage_bush|foliage_shrub|hedge|bush|shrub)",
    re.IGNORECASE,
)

# Strict geometric envelope invariants:
# - kind=0 (NO inside-skip) MUST be a thin flat panel (min_dim <= 24 u, max_dim <= 260 u)
#   so a bot can NEVER walk inside a thick composite/canopy kind=0 cube and go permanently blind.
# - smodel hedgerows & shrub clusters MUST be real playable props (max_dim <= 520 u, min_dim <= 230 u,
#   z_dim <= 230 u, scale <= 2.5) so real Wasteland/Estate/Liberation hedgerows (e.g. foliage_hedge_wall_1/_2
#   at 443x180x189 u) and playable shrub clusters (jeepride_shrubgroup_02, foliage_shrub_group01) are captured
#   while giant hollow multi-prop backdrops (foliage_hedge_wall_group_1 at 643..1377 u, 4x scaled vista props)
#   are strictly refused.
MAX_K0_MIN_DIM = 24.0
MAX_K0_SMODEL_MAX_DIM = 260.0
MAX_SMODEL_FOLIAGE_MAX_DIM = 520.0
MAX_SMODEL_FOLIAGE_MIN_DIM = 230.0
MAX_SMODEL_FOLIAGE_Z_DIM = 230.0
MAX_SMODEL_FOLIAGE_SCALE = 2.5

# Geometric tightening for multi-shrub splitting and dense-hedge walkable inset:
# - Multi-shrub clusters (kind=2 with horizontal span > 180 u) split into tight per-shrub OBBs.
# - DenseHedge (kind=1) OBBs overlapping walkable .bna polygon interiors are inset by 18 u away
#   from walkable floor to eliminate walkable edge grazes and one-way hedge mirrors.
SHRUB_CLUSTER_SPLIT_SPAN = 180.0
DENSE_HEDGE_WALKABLE_INSET_U = 18.0
DENSE_HEDGE_MIN_CORE_HALF_U = 3.0
_SHRUB_CLUSTER_NAME_RE = re.compile(r"(shrub_?group|bush_?group|cluster|hedge_?group|shrubs_?row|multi)", re.IGNORECASE)

FF4 = b"\xff\xff\xff\xff"
XMODEL_REC = 308
MAT_REC = 104

_SPAWN_RE = re.compile(rb'\{[^{}]*(?:"classname"|\b1668)\s+"mp_[^"]*spawn[^"]*"[^{}]*\}')
_ORIGIN_RE = re.compile(rb'(?:"origin"|\b1669)\s+"(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)"')


def fnv1a_32(data: bytes) -> int:
    h = 2166136261
    for b in data:
        h ^= b
        h = (h * 16777619) & 0xFFFFFFFF
    return h


def _dot3(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross3(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm3(a: Sequence[float]) -> Tuple[float, float, float]:
    n = math.sqrt(_dot3(a, a))
    if n < 1e-9:
        raise ValueError(f"zero-length axis: {a}")
    return (a[0] / n, a[1] / n, a[2] / n)


def make_obb_record(
    center: Sequence[float],
    axis0: Sequence[float],
    axis1: Sequence[float],
    axis2: Sequence[float],
    half: Sequence[float],
    kind: int,
    is_smodel: bool = False,
    label: str = "",
) -> dict:
    """Normalize and validate an orthonormal OBB record matching BVO1 VisualObbDisk."""
    a0 = _norm3(axis0)
    d01 = _dot3(axis1, a0)
    a1 = _norm3((axis1[0] - d01 * a0[0], axis1[1] - d01 * a0[1], axis1[2] - d01 * a0[2]))
    a2 = _cross3(a0, a1)
    if _dot3(a2, axis2) < 0.0:
        a2 = (-a2[0], -a2[1], -a2[2])
    a2 = _norm3(a2)
    hx = max(float(half[0]), 1.5)
    hy = max(float(half[1]), 1.5)
    hz = max(float(half[2]), 1.5)
    c = (float(center[0]), float(center[1]), float(center[2]))
    kf = (int(kind) & 0xFF) | (FLAG_IS_SMODEL if is_smodel else 0)
    return {
        "center": c,
        "axis": (a0, a1, a2),
        "half": (hx, hy, hz),
        "kind_flags": kf,
        "label": label,
    }


def validate_obb(rec: dict) -> None:
    c = rec["center"]
    a0, a1, a2 = rec["axis"]
    h = rec["half"]
    for vec in (c, a0, a1, a2, h):
        if len(vec) != 3 or not all(math.isfinite(x) for x in vec):
            raise ValueError(f"non-finite OBB vector: {vec}")
    if min(h) < 0.5:
        raise ValueError(f"OBB half-extent < 0.5: {h}")
    for ax in (a0, a1, a2):
        lsq = _dot3(ax, ax)
        if abs(lsq - 1.0) > 1e-3:
            raise ValueError(f"non-unit OBB axis: {ax} (len^2={lsq})")
    if abs(_dot3(a0, a1)) > 1e-3 or abs(_dot3(a0, a2)) > 1e-3 or abs(_dot3(a1, a2)) > 1e-3:
        raise ValueError(f"non-orthogonal OBB axes: {a0}, {a1}, {a2}")
    kind = rec["kind_flags"] & 0xFF
    if kind not in (KIND_OPAQUE_BLINDS, KIND_DENSE_HEDGE, KIND_SEMI_OPAQUE_FOLIAGE):
        raise ValueError(f"invalid OBB kind: {kind}")


def pack_bvo1(mapname: str, obbs: Sequence[dict], source_ff_tag: int = 0) -> bytes:
    """Serialize validated OBB records into exact locked BVO1 bytes (dll-3c5e)."""
    name_b = mapname.encode("ascii")
    if not name_b or len(name_b) >= 40:
        raise ValueError(f"invalid mapname for BVO1: {mapname!r}")
    if len(obbs) > BVO1_MAX_OBBS:
        raise ValueError(f"too many OBBs ({len(obbs)} > {BVO1_MAX_OBBS})")
    chunks = []
    for rec in obbs:
        validate_obb(rec)
        c = rec["center"]
        a0, a1, a2 = rec["axis"]
        h = rec["half"]
        chunks.append(struct.pack(
            BVO1_RECORD_FMT,
            c[0], c[1], c[2],
            a0[0], a0[1], a0[2],
            a1[0], a1[1], a1[2],
            a2[0], a2[1], a2[2],
            h[0], h[1], h[2],
            rec["kind_flags"],
        ))
    payload = b"".join(chunks)
    fnv = fnv1a_32(payload)
    hdr = struct.pack(
        BVO1_HEADER_FMT,
        BVO1_MAGIC,
        BVO1_VERSION,
        0,
        len(obbs),
        fnv,
        source_ff_tag & 0xFFFFFFFF,
        name_b,
    )
    return hdr + payload


def unpack_bvo1(data: bytes, expected_map: Optional[str] = None) -> Tuple[dict, List[dict]]:
    """Fail-closed BVO1 parser mirroring tools/plugin/botnav_eyes.hpp."""
    if len(data) < BVO1_HEADER_SIZE:
        raise ValueError("BVO1 too small for header")
    magic, ver, flags, count, fnv, tag, raw_map = struct.unpack_from(BVO1_HEADER_FMT, data, 0)
    if magic != BVO1_MAGIC:
        raise ValueError(f"bad BVO1 magic {magic!r}")
    if ver != BVO1_VERSION:
        raise ValueError(f"bad BVO1 version {ver}")
    if count > BVO1_MAX_OBBS:
        raise ValueError(f"BVO1 count {count} > {BVO1_MAX_OBBS}")
    want_sz = BVO1_HEADER_SIZE + count * BVO1_RECORD_SIZE
    if len(data) != want_sz:
        raise ValueError(f"BVO1 size mismatch: got {len(data)}, expected {want_sz}")
    mapname = raw_map.split(b"\x00", 1)[0].decode("ascii")
    if expected_map is not None and mapname != expected_map:
        raise ValueError(f"BVO1 mapname {mapname!r} != expected {expected_map!r}")
    payload = data[BVO1_HEADER_SIZE:]
    if fnv1a_32(payload) != fnv:
        raise ValueError("BVO1 FNV-1a checksum mismatch")
    obbs = []
    for i in range(count):
        vals = struct.unpack_from(BVO1_RECORD_FMT, payload, i * BVO1_RECORD_SIZE)
        rec = {
            "center": vals[0:3],
            "axis": (vals[3:6], vals[6:9], vals[9:12]),
            "half": vals[12:15],
            "kind_flags": vals[15],
        }
        validate_obb(rec)
        obbs.append(rec)
    header = {
        "version": ver,
        "flags": flags,
        "count": count,
        "payload_fnv1a": fnv,
        "source_ff_tag": tag,
        "mapname": mapname,
    }
    return header, obbs


# ------------------------------------------------------------------ Geometry Helpers
def _convex_hull_2d(pts: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
    uniq = sorted(set((round(x, 3), round(y, 3)) for x, y in pts))
    if len(uniq) <= 2:
        return uniq

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: List[Tuple[float, float]] = []
    for p in uniq:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: List[Tuple[float, float]] = []
    for p in reversed(uniq):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def fit_yaw_obb(
    points: Sequence[Tuple[float, float, float]],
    min_half: float = 1.5,
) -> Tuple[Tuple[float, float, float], Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]], Tuple[float, float, float]]:
    """Fit minimum-area yaw-oriented OBB (vertical Z axis) tightly enclosing 3D points."""
    if not points:
        raise ValueError("cannot fit OBB to empty point list")
    zs = [p[2] for p in points]
    zmin, zmax = min(zs), max(zs)
    cz = 0.5 * (zmin + zmax)
    hz = max(0.5 * (zmax - zmin), min_half)

    hull = _convex_hull_2d([(p[0], p[1]) for p in points])
    angles = [0.0]
    if len(hull) >= 2:
        for i in range(len(hull)):
            x0, y0 = hull[i]
            x1, y1 = hull[(i + 1) % len(hull)]
            dx, dy = x1 - x0, y1 - y0
            if dx * dx + dy * dy > 1e-6:
                ang = math.atan2(dy, dx) % (0.5 * math.pi)
                angles.append(ang)

    best_area = float("inf")
    best_res = None
    for ang in angles:
        ca, sa = math.cos(ang), math.sin(ang)
        u_lo = v_lo = float("inf")
        u_hi = v_hi = -float("inf")
        for x, y, _ in points:
            u = x * ca + y * sa
            v = -x * sa + y * ca
            if u < u_lo:
                u_lo = u
            if u > u_hi:
                u_hi = u
            if v < v_lo:
                v_lo = v
            if v > v_hi:
                v_hi = v
        du = max(u_hi - u_lo, 2.0 * min_half)
        dv = max(v_hi - v_lo, 2.0 * min_half)
        area = du * dv
        if area < best_area - 1e-6:
            best_area = area
            cu = 0.5 * (u_lo + u_hi)
            cv = 0.5 * (v_lo + v_hi)
            cx = cu * ca - cv * sa
            cy = cu * sa + cv * ca
            best_res = (
                (cx, cy, cz),
                ((ca, sa, 0.0), (-sa, ca, 0.0), (0.0, 0.0, 1.0)),
                (max(0.5 * (u_hi - u_lo), min_half), max(0.5 * (v_hi - v_lo), min_half), hz),
            )
    assert best_res is not None
    return best_res


def split_triangles_into_components(
    verts: Sequence[Tuple[float, float, float]],
    tris: Sequence[Tuple[int, int, int]],
    merge_gap: float = 16.0,
) -> List[List[Tuple[float, float, float]]]:
    """Split triangles into spatially separate connected panels (merging gaps <= merge_gap)."""
    if not tris:
        return [list(verts)] if verts else []
    n = len(tris)
    parent = list(range(n))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    vmap: Dict[Tuple[int, int, int], int] = {}
    for ti, (i0, i1, i2) in enumerate(tris):
        for vi in (i0, i1, i2):
            x, y, z = verts[vi]
            key = (int(round(x * 4.0)), int(round(y * 4.0)), int(round(z * 4.0)))
            prev = vmap.get(key)
            if prev is None:
                vmap[key] = ti
            else:
                union(ti, prev)

    groups: Dict[int, List[Tuple[float, float, float]]] = {}
    for ti, (i0, i1, i2) in enumerate(tris):
        r = find(ti)
        g = groups.setdefault(r, [])
        g.append(verts[i0])
        g.append(verts[i1])
        g.append(verts[i2])

    comps = list(groups.values())
    if len(comps) <= 1 or merge_gap <= 0.0:
        return comps

    def bbox(pts):
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        zs = [p[2] for p in pts]
        return (min(xs), min(ys), min(zs), max(xs), max(ys), max(zs))

    def boxes_near(a, b, g):
        return (
            a[0] - g <= b[3] and b[0] - g <= a[3]
            and a[1] - g <= b[4] and b[1] - g <= a[4]
            and a[2] - g <= b[5] and b[2] - g <= a[5]
        )

    m = len(comps)
    boxes = [bbox(c) for c in comps]
    cp = list(range(m))

    def cfind(x: int) -> int:
        while cp[x] != x:
            cp[x] = cp[cp[x]]
            x = cp[x]
        return x

    for i in range(m):
        for j in range(i + 1, m):
            if boxes_near(boxes[i], boxes[j], merge_gap):
                ri, rj = cfind(i), cfind(j)
                if ri != rj:
                    cp[ri] = rj

    merged: Dict[int, List[Tuple[float, float, float]]] = {}
    for i, pts in enumerate(comps):
        merged.setdefault(cfind(i), []).extend(pts)
    return list(merged.values())


def split_coplanar_components(
    tri_world_list: Sequence[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]],
    plane_tol: float = 4.0,
    merge_gap: float = 16.0,
) -> List[List[Tuple[float, float, float]]]:
    """Group triangles by canonical plane (normal + distance) before connected-component splitting.

    Prevents L-shaped or U-shaped corner windows (two perpendicular blind panes meeting at a corner)
    from merging into a room-blocking box; every flat window pane becomes its own razor-thin OBB.
    """
    planes: Dict[Tuple[float, float, float, int], List[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]]] = {}
    for v0, v1, v2 in tri_world_list:
        e1 = (v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2])
        e2 = (v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2])
        nx, ny, nz = _cross3(e1, e2)
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        if ln < 1e-4:
            continue
        nx, ny, nz = nx / ln, ny / ln, nz / ln
        # Canonicalize sign so front & back faces of double-sided blinds share one plane key
        if (
            nx < -1e-4
            or (abs(nx) <= 1e-4 and ny < -1e-4)
            or (abs(nx) <= 1e-4 and abs(ny) <= 1e-4 and nz < 0.0)
        ):
            nx, ny, nz = -nx, -ny, -nz
        d = nx * v0[0] + ny * v0[1] + nz * v0[2]
        key = (round(nx, 2), round(ny, 2), round(nz, 2), int(round(d / plane_tol)))
        planes.setdefault(key, []).append((v0, v1, v2))

    out: List[List[Tuple[float, float, float]]] = []
    for key in sorted(planes):
        tlist = planes[key]
        verts: List[Tuple[float, float, float]] = []
        tris: List[Tuple[int, int, int]] = []
        for v0, v1, v2 in tlist:
            b = len(verts)
            verts.extend((v0, v1, v2))
            tris.append((b, b + 1, b + 2))
        out.extend(split_triangles_into_components(verts, tris, merge_gap=merge_gap))
    return out


# ------------------------------------------------------------------ IW5 Zone Readers
def playable_bounds_from_zone(zone: bytes, xy_pad: float = 768.0, z_lo_pad: float = 256.0, z_hi_pad: float = 768.0) -> Optional[Tuple[float, float, float, float, float, float]]:
    """Compute playable AABB from mapEnts mp_*spawn* origins (filters skybox skyscrapers cleanly)."""
    pts = []
    for m in _SPAWN_RE.finditer(zone):
        o = _ORIGIN_RE.search(m.group(0))
        if o:
            pts.append((float(o.group(1)), float(o.group(2)), float(o.group(3))))
    if not pts:
        return None
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    zs = [p[2] for p in pts]
    return (
        min(xs) - xy_pad,
        min(ys) - xy_pad,
        min(zs) - z_lo_pad,
        max(xs) + xy_pad,
        max(ys) + xy_pad,
        max(zs) + z_hi_pad,
    )


def _point_in_bounds(pt: Sequence[float], bounds: Optional[Tuple[float, float, float, float, float, float]]) -> bool:
    if bounds is None:
        return True
    return (
        bounds[0] <= pt[0] <= bounds[3]
        and bounds[1] <= pt[1] <= bounds[4]
        and bounds[2] <= pt[2] <= bounds[5]
    )


def parse_clipmap_materials(zone: bytes, mapname: str) -> List[Tuple[str, int, int]]:
    """Read clipMap_t.info.materials[] (name, surfaceFlags, contentFlags) via 0x4c54a0 / 0x4c1ae0 / 0x4bc6b0."""
    needle = f"maps/mp/{mapname}.d3dbsp\x00".encode("ascii")
    bname = f"{mapname}\x00".encode("ascii")
    matches = []
    pos = 0
    while True:
        idx = zone.find(needle, pos)
        if idx < 0:
            break
        after = idx + len(needle)
        if zone[after:after + len(bname)] != bname and zone[after:after + len(needle)] != needle and idx >= 0x100:
            hdr_off = idx - 0x100
            name_ptr = struct.unpack_from("<I", zone, hdr_off)[0]
            plane_cnt, plane_ptr, mat_cnt, mat_ptr = struct.unpack_from("<4I", zone, hdr_off + 0x08)
            if name_ptr == 0xFFFFFFFF and 0 < mat_cnt < 4096 and plane_ptr in (0, 0xFFFFFFFF) and mat_ptr == 0xFFFFFFFF:
                matches.append((hdr_off, after, plane_cnt, plane_ptr, mat_cnt))
        pos = idx + 1
    if len(matches) == 1:
        _hdr_off, after, plane_cnt, plane_ptr, mat_cnt = matches[0]
        p = after
        if plane_ptr == 0xFFFFFFFF and plane_cnt > 0:
            for pad in range(4):
                q = p + pad + plane_cnt * 20
                for pad2 in range(4):
                    m0 = q + pad2
                    if m0 + mat_cnt * 12 >= len(zone):
                        continue
                    recs = [struct.unpack_from("<3I", zone, m0 + i * 12) for i in range(mat_cnt)]
                    if not all(r[0] in (0, 0xFFFFFFFF) for r in recs):
                        continue
                    s_pos = m0 + mat_cnt * 12
                    ok = True
                    out = []
                    for nptr, sflags, cflags in recs:
                        if nptr == 0xFFFFFFFF:
                            end = zone.find(b"\x00", s_pos, s_pos + 128)
                            if end < 0 or end == s_pos:
                                ok = False
                                break
                            nm = zone[s_pos:end]
                            if not all(32 <= b < 127 for b in nm):
                                ok = False
                                break
                            out.append((nm.decode("ascii"), sflags, cflags))
                            s_pos = end + 1
                        else:
                            out.append(("", sflags, cflags))
                    if ok and len(out) == mat_cnt:
                        return out
        raise ValueError(f"{mapname}: failed to parse inline clipMap materials ({mat_cnt} mats)")

    # Retail IW5 fallback: clipMap.name is deduplicated (0x30xxxxxx); locate ClipMaterial string block
    # right after the 12-byte ClipMaterial array via `\0sky_<mapname>\0` or `\0caulk\0` anchor!
    def _try_clip_table_at(end_off: int) -> Optional[List[Tuple[str, int, int]]]:
        n_mat = 0
        while end_off - (n_mat + 1) * 12 >= 0:
            nptr, _sf, _cf = struct.unpack_from("<3I", zone, end_off - (n_mat + 1) * 12)
            if nptr == 0xFFFFFFFF or ((nptr - 1) >> 28) == 3:
                n_mat += 1
            else:
                break
        if n_mat < 16:
            return None
        m0 = end_off - n_mat * 12
        recs = [struct.unpack_from("<3I", zone, m0 + i * 12) for i in range(n_mat)]
        s_pos = end_off
        out: List[Tuple[str, int, int]] = []
        for nptr, sflags, cflags in recs:
            if nptr == 0xFFFFFFFF:
                end = zone.find(b"\x00", s_pos, s_pos + 128)
                if end <= s_pos:
                    return None
                nm = zone[s_pos:end]
                if not all(32 <= b < 127 for b in nm):
                    return None
                out.append((nm.decode("ascii"), sflags, cflags))
                s_pos = end + 1
            else:
                out.append(("", sflags, cflags))
        return out if len(out) == n_mat else None

    for anchor_str in (f"\x00sky_{mapname}\x00", "\x00clip_nosight\x00", "\x00caulk\x00"):
        anc = anchor_str.encode("ascii")
        ap = zone.find(anc)
        while ap != -1:
            # Walk back over printable NUL-terminated material names to the start of the string block.
            s0 = ap + 1
            while s0 > 12:
                prev_nul = zone.rfind(b"\x00", max(0, s0 - 128), s0 - 1)
                if prev_nul < 0:
                    break
                cand_s = zone[prev_nul + 1:s0 - 1]
                if len(cand_s) >= 2 and all(32 <= b < 127 for b in cand_s) and not any(c in cand_s for c in b" \t\r\n"):
                    s0 = prev_nul + 1
                else:
                    break
            # Fast path: preceding ClipMaterial's last byte was 0x00, so s0 is exact start of string block.
            res = _try_clip_table_at(s0)
            if res is not None:
                return res
            # Non-NUL boundary path: last ClipMaterial's high contentFlags byte was non-zero (e.g. 0x08 on
            # mp_carbon), so the first string sits immediately before s0 without a leading 0x00 separator.
            q = s0 - 2
            lo_q = max(12, s0 - 128)
            while q >= lo_q and 33 <= zone[q] < 127:
                if s0 - 1 - q >= 2:
                    res = _try_clip_table_at(q)
                    if res is not None:
                        return res
                q -= 1
            ap = zone.find(anc, ap + 1)
    raise ValueError(f"{mapname}: failed to locate clipMap materials table")


def parse_gfxworld_header(zone: bytes, mapname: str) -> dict:
    """Locate 0x280-byte GfxWorld header (0x4c4600) for Plutonium OAT, retail IW5, and plaintext-table MW2 ports."""
    needle = f"maps/mp/{mapname}.d3dbsp\x00".encode("ascii")
    bname = f"{mapname}\x00".encode("ascii")
    hits = []

    def check_hdr(hdr: int, after_end: int) -> None:
        if hdr < 0 or hdr + 0x280 > len(zone):
            return
        name_ptr, base_ptr = struct.unpack_from("<2I", zone, hdr)
        sc = struct.unpack_from("<I", zone, hdr + 0x10)[0]
        vc = struct.unpack_from("<I", zone, hdr + 0x84)[0]
        ic = struct.unpack_from("<I", zone, hdr + 0x9c)[0]
        sm_ptr = struct.unpack_from("<I", zone, hdr + 0x230)[0]
        if (
            name_ptr != 0 and base_ptr == 0xFFFFFFFF
            and 0 < sc < 200000 and 0 < vc < 10000000 and 0 < ic < 20000000
            and sm_ptr in (0, 0xFFFFFFFF)
        ):
            hits.append((hdr, after_end))

    # Path A: inline name + baseName (Plutonium OAT)
    double_hits = []
    pos = 0
    while True:
        idx = zone.find(needle, pos)
        if idx < 0:
            break
        after = idx + len(needle)
        if zone[after:after + len(bname)] == bname:
            check_hdr(idx - 0x280, after + len(bname))
        elif zone[after:after + len(needle)] == needle:
            double_hits.append((idx - 0x280, after + len(needle)))
            check_hdr(idx - 0x280, after + len(needle))
        pos = idx + 1

    # Path B: deduplicated name (0x30xxxxxx) + inline baseName `<mapname>\0` (retail IW5)
    if not hits:
        pos = 0
        while True:
            idx = zone.find(bname, pos)
            if idx < 0:
                break
            if idx >= 0x280:
                check_hdr(idx - 0x280, idx + len(bname))
            pos = idx + 1

    if len(hits) == 1:
        hdr, after_end = hits[0]
        return {
            "hdr_off": hdr,
            "after_names": after_end,
            "header_derived": False,
            "surfaceCount": struct.unpack_from("<I", zone, hdr + 0x10)[0],
            "vertexCount": struct.unpack_from("<I", zone, hdr + 0x84)[0],
            "vertexDataPtr": struct.unpack_from("<I", zone, hdr + 0x88)[0],
            "vertexLayerDataSize": struct.unpack_from("<I", zone, hdr + 0x90)[0],
            "vertexLayerDataPtr": struct.unpack_from("<I", zone, hdr + 0x94)[0],
            "indexCount": struct.unpack_from("<I", zone, hdr + 0x9c)[0],
            "indicesPtr": struct.unpack_from("<I", zone, hdr + 0xa0)[0],
            "materialMemoryCount": struct.unpack_from("<I", zone, hdr + 0x100)[0],
            "smodelCount": struct.unpack_from("<I", zone, hdr + 0x1d4)[0],
            "staticSurfaceCount": struct.unpack_from("<I", zone, hdr + 0x1d8)[0],
            "staticSurfaceCountNoDecal": struct.unpack_from("<I", zone, hdr + 0x1dc)[0],
            "smodelInstsPtr": struct.unpack_from("<I", zone, hdr + 0x224)[0],
            "surfacesPtr": struct.unpack_from("<I", zone, hdr + 0x228)[0],
            "surfacesBoundsPtr": struct.unpack_from("<I", zone, hdr + 0x22c)[0],
            "smodelDrawInstsPtr": struct.unpack_from("<I", zone, hdr + 0x230)[0],
        }

    # Path C: Plutonium MW2/CoD4 port where GfxWorld header fields are non-standard, but all DPVS/geometry
    # tables (T0, surfacesBounds, surfaces, BT, vertices, indices) following `name\0name\0` are plaintext.
    if not hits and len(double_hits) == 1 and double_hits[0][0] >= 0:
        hdr, after_end = double_hits[0]
        return {
            "hdr_off": hdr,
            "after_names": after_end,
            "header_derived": True,
            "surfaceCount": 0,
            "vertexCount": 0,
            "vertexDataPtr": 0xFFFFFFFF,
            "vertexLayerDataSize": -1,
            "vertexLayerDataPtr": 0xFFFFFFFF,
            "indexCount": 0,
            "indicesPtr": 0xFFFFFFFF,
            "materialMemoryCount": 0,
            "smodelCount": 0,
            "staticSurfaceCount": 0,
            "staticSurfaceCountNoDecal": 0,
            "smodelInstsPtr": 0xFFFFFFFF,
            "surfacesPtr": 0xFFFFFFFF,
            "surfacesBoundsPtr": 0xFFFFFFFF,
            "smodelDrawInstsPtr": 0xFFFFFFFF,
        }

    raise ValueError(f"{mapname}: expected 1 GfxWorld header, found {len(hits)}")


def _is_valid_smodel_row(zone: bytes, off: int) -> bool:
    if off < 0 or off + 76 > len(zone):
        return False
    f = struct.unpack_from("<13f", zone, off)
    if not all(math.isfinite(x) for x in f):
        return False
    if max(abs(f[0]), abs(f[1]), abs(f[2])) > 500000.0:
        return False
    if not (0.01 <= f[12] <= 200.0):
        return False
    r0, r1, r2 = f[3:6], f[6:9], f[9:12]
    for r in (r0, r1, r2):
        lsq = _dot3(r, r)
        if not (0.94 <= lsq <= 1.06):
            return False
    if abs(_dot3(r0, r1)) > 0.05 or abs(_dot3(r0, r2)) > 0.05 or abs(_dot3(r1, r2)) > 0.05:
        return False
    ptr = struct.unpack_from("<I", zone, off + 52)[0]
    return ptr != 0


def _is_valid_surface_bounds_block(zone: bytes, off: int, count: int) -> bool:
    if off < 0 or off + count * 24 > len(zone):
        return False
    step = max(1, count // 64)
    for i in range(0, count, step):
        b = struct.unpack_from("<6f", zone, off + i * 24)
        if not all(math.isfinite(x) for x in b):
            return False
        if max(abs(b[0]), abs(b[1]), abs(b[2])) > 500000.0:
            return False
        if min(b[3], b[4], b[5]) < -1e-4 or max(b[3], b[4], b[5]) > 500000.0:
            return False
    return True


def _is_valid_surfaces_block(zone: bytes, off: int, surf_cnt: int, v_cnt: int, idx_cnt: int) -> bool:
    if off < 0 or off + surf_cnt * 24 > len(zone):
        return False
    for i in range(surf_cnt):
        _vld, first_v, v_n, tri_n, base_i, mat_ptr = struct.unpack_from("<IIHHII", zone, off + i * 24)
        if first_v + v_n > v_cnt:
            return False
        if base_i + tri_n * 3 > idx_cnt:
            return False
        if mat_ptr == 0:
            return False
    return True


def locate_dpvs_tables(zone: bytes, gfx: dict) -> dict:
    """Locate T0, surfacesBounds, surfaces, and BT directly from Load_GfxWorldDpvsStatic (0x4c3f00)."""
    start = gfx["after_names"]

    # Path C: header_derived (MW2/CoD4 ports where GfxWorld header counts are not directly readable,
    # while T0, surfacesBounds, surfaces, and BT are completely plaintext right after `after_names`).
    if gfx.get("header_derived"):
        one_f = b"\x00\x00\x80\x3f"
        best_t0 = (0, 0)
        seen = set()
        p = zone.find(one_f, start)
        while p != -1:
            row_off = p - 48
            if row_off >= start and _is_valid_smodel_row(zone, row_off):
                cur = row_off
                while cur - 76 >= start and _is_valid_smodel_row(zone, cur - 76):
                    cur -= 76
                if cur not in seen:
                    seen.add(cur)
                    cnt = 0
                    while _is_valid_smodel_row(zone, cur + cnt * 76):
                        cnt += 1
                    if cnt > best_t0[1]:
                        best_t0 = (cur, cnt)
                    p = zone.find(one_f, cur + max(1, cnt) * 76)
                    continue
            p = zone.find(one_f, p + 1)
        t0, n_sm = best_t0
        if n_sm < 10:
            raise ValueError(f"derived DPVS: failed to locate T0 run (best={n_sm})")
        step_sm = max(1, n_sm // 64)
        sample_js = list(range(0, n_sm, step_sm))
        if (n_sm - 1) not in sample_js:
            sample_js.append(n_sm - 1)
        t0_samples = [(j, struct.unpack_from("<3f", zone, t0 + j * 76)) for j in sample_js]
        max_nsf = (t0 - start - n_sm * 36) // 48
        cand_hits = []
        for n_sf in range(64, max_nsf + 1):
            sb_off = t0 - n_sf * 24
            surf_off = sb_off - n_sf * 24
            bt_off = surf_off - n_sm * 36
            _vld0, fv0, vn0, tn0, bi0, mp0 = struct.unpack_from("<IIHHII", zone, surf_off)
            if not (fv0 == 0 and 3 <= vn0 <= 65535 and 1 <= tn0 <= 32768 and ((mp0 - 1) >> 28) == 3):
                continue
            bt_ok = True
            for j, (ox, oy, oz) in t0_samples:
                mx, my, mz, hx, hy, hz = struct.unpack_from("<6f", zone, bt_off + j * 36)
                if not all(math.isfinite(x) for x in (mx, my, mz, hx, hy, hz)):
                    bt_ok = False
                    break
                if min(hx, hy, hz) < -1e-4 or max(hx, hy, hz) > 65536.0:
                    bt_ok = False
                    break
                if abs(mx - ox) > hx + 512.0 or abs(my - oy) > hy + 512.0 or abs(mz - oz) > hz + 512.0:
                    bt_ok = False
                    break
            if not bt_ok:
                continue
            if not _is_valid_surface_bounds_block(zone, sb_off, n_sf):
                continue
            # Full check over all n_sf surfaces: valid mat_ptr & reasonable vertex/index bounds
            max_v = 0
            max_i = 0
            sf_ok = True
            for si in range(n_sf):
                _vld, fv, vn, tn, bi, mp = struct.unpack_from("<IIHHII", zone, surf_off + si * 24)
                if not (3 <= vn <= 65535 and 1 <= tn <= 32768 and fv < 10000000 and bi < 20000000 and ((mp - 1) >> 28) == 3):
                    sf_ok = False
                    break
                if fv + vn > max_v:
                    max_v = fv + vn
                if bi + tn * 3 > max_i:
                    max_i = bi + tn * 3
            if sf_ok and max_v > 0 and max_i > 0:
                cand_hits.append((n_sf, bt_off, surf_off, sb_off, max_v, max_i))
        if len(cand_hits) != 1:
            raise ValueError(f"derived DPVS: expected 1 (n_sf, BT, surfaces) solution, found {len(cand_hits)}: {[c[0] for c in cand_hits[:8]]}")
        n_sf, bt_off, surf_off, sb_off, max_v, max_i = cand_hits[0]
        gfx["smodelCount"] = n_sm
        gfx["surfaceCount"] = n_sf
        gfx["vertexCount"] = max_v
        gfx["indexCount"] = max_i
        return {
            "bt_off": bt_off,
            "surf_off": surf_off,
            "inline_mat_lo": surf_off + n_sf * 24,
            "inline_mat_hi": sb_off,
            "sb_off": sb_off,
            "t0_off": t0,
        }

    n_sm = gfx["smodelCount"]
    n_sf = gfx["surfaceCount"]
    v_cnt = gfx["vertexCount"]
    idx_cnt = gfx["indexCount"]

    t0_hits: List[int] = []
    if n_sm > 0:
        one_f = b"\x00\x00\x80\x3f"
        search_pos = start + n_sf * 24
        seen_t0 = set()
        p = zone.find(one_f, search_pos)
        end_limit = len(zone) - n_sm * 76
        while p != -1 and p < end_limit + 76 * 32:
            row_off = p - 48
            if row_off >= search_pos and _is_valid_smodel_row(zone, row_off):
                cur = row_off
                while cur - 76 >= search_pos and _is_valid_smodel_row(zone, cur - 76):
                    cur -= 76
                if cur not in seen_t0 and cur + n_sm * 76 <= len(zone):
                    seen_t0.add(cur)
                    tail_ok = all(
                        _is_valid_smodel_row(zone, cur + k * 76)
                        for k in (0, 1, n_sm // 2, n_sm - 2, n_sm - 1)
                        if 0 <= k < n_sm
                    )
                    if tail_ok and _is_valid_surface_bounds_block(zone, cur - n_sf * 24, n_sf):
                        t0_hits.append(cur)
                        p = zone.find(one_f, cur + n_sm * 76)
                        continue
            p = zone.find(one_f, p + 1)
    if len(t0_hits) != 1:
        raise ValueError(f"expected 1 smodelDrawInsts (T0) table, found {len(t0_hits)}: {[hex(x) for x in t0_hits]}")
    t0 = t0_hits[0]
    sb_off = t0 - n_sf * 24

    s_hits: List[int] = []
    min_surf_off = start + n_sm * 36
    t0_origins = [struct.unpack_from("<3f", zone, t0 + k * 76) for k in range(min(8, n_sm))]
    if _is_valid_surfaces_block(zone, sb_off - n_sf * 24, n_sf, v_cnt, idx_cnt):
        s_hits.append(sb_off - n_sf * 24)
    if not s_hits:
        z4 = b"\x00\x00\x00\x00"
        p = zone.rfind(z4, min_surf_off, sb_off - n_sf * 24 + 8)
        while p != -1 and p >= min_surf_off:
            cand = p - 4
            if cand >= min_surf_off and cand + n_sf * 24 <= sb_off:
                _vld0, fv0, vn0, tn0, bi0, mp0 = struct.unpack_from("<IIHHII", zone, cand)
                if fv0 == 0 and 3 <= vn0 <= 65535 and 1 <= tn0 <= 32768 and bi0 < idx_cnt and mp0 != 0:
                    _vld1, fv1, vn1, tn1, bi1, mp1 = struct.unpack_from("<IIHHII", zone, cand + 24)
                    if fv1 + vn1 <= v_cnt and 3 <= vn1 <= 65535 and 1 <= tn1 <= 32768 and bi1 + tn1 * 3 <= idx_cnt and mp1 != 0:
                        if _is_valid_surfaces_block(zone, cand, n_sf, v_cnt, idx_cnt):
                            bt = cand - n_sm * 36
                            bt_ok = True
                            for k, (ox, oy, oz) in enumerate(t0_origins):
                                mx, my, mz, hx, hy, hz = struct.unpack_from("<6f", zone, bt + k * 36)
                                if not all(math.isfinite(x) for x in (mx, my, mz, hx, hy, hz)):
                                    bt_ok = False
                                    break
                                if min(hx, hy, hz) < 0.0 or max(hx, hy, hz) > 65536.0:
                                    bt_ok = False
                                    break
                                if abs(mx - ox) > hx + 512.0 or abs(my - oy) > hy + 512.0 or abs(mz - oz) > hz + 512.0:
                                    bt_ok = False
                                    break
                            if bt_ok:
                                s_hits.append(cand)
                                break
            p = zone.rfind(z4, min_surf_off, p)
    if len(s_hits) != 1:
        raise ValueError(f"expected 1 surfaces table before sb_off={sb_off:#x}, found {len(s_hits)}")
    surf_off = s_hits[0]
    bt_off = surf_off - n_sm * 36
    return {
        "bt_off": bt_off,
        "surf_off": surf_off,
        "inline_mat_lo": surf_off + n_sf * 24,
        "inline_mat_hi": sb_off,
        "sb_off": sb_off,
        "t0_off": t0,
    }


def locate_world_geometry(zone: bytes, gfx: dict, dpvs: dict) -> Tuple[int, int]:
    """Locate GfxWorldDraw.vd.vertices (vertexCount * 44 B) and indices (indexCount * 2 B).

    Note: GfxSurface.vertexCount is the vertex-chunk span (often ~60k shared across surfaces);
    each surface's actual vertices are indexed by `verts[firstVertex + indices[baseIndex + k]]`.
    We locate `vd.vertices` by anchoring on exact 3D corners of flat axis-aligned sample surfaces
    (where 1+ coordinate has half < 1e-4) and verifying indexed triangles match surfacesBounds to < 0.5 u!
    """
    v_cnt = gfx["vertexCount"]
    vld_unknown = gfx["vertexLayerDataSize"] < 0
    vld_sz = 0 if vld_unknown else (gfx["vertexLayerDataSize"] if gfx["vertexLayerDataPtr"] != 0 else 0)
    idx_cnt = gfx["indexCount"]
    v_bytes = v_cnt * 44
    idx_bytes = idx_cnt * 2
    surf_off = dpvs["surf_off"]
    sb_off = dpvs["sb_off"]
    n_sf = gfx["surfaceCount"]

    # Gather 12 sample surfaces for verification, AND up to 16 flat axis-aligned surfaces (min(half) < 1e-4)
    # whose AABB corners (mid +/- half) are guaranteed exact float32 vertex positions!
    samples = []
    flat_anchors = []
    for i in range(n_sf):
        _vld, fv, vn, tn, bi, _mp = struct.unpack_from("<IIHHII", zone, surf_off + i * 24)
        if tn >= 1 and bi + tn * 3 <= idx_cnt:
            sb = struct.unpack_from("<6f", zone, sb_off + i * 24)
            if len(samples) < 12:
                samples.append((i, fv, vn, tn, bi, sb))
            if min(sb[3], sb[4], sb[5]) < 1e-4 and max(sb[3], sb[4], sb[5]) > 1.0 and tn <= 32:
                is_int = all(abs(x - round(x)) < 1e-5 for x in sb)
                flat_anchors.append((0 if (tn == 2 and is_int) else (1 if tn == 2 else 2), fv, bi, tn, vn, sb))
    if not samples:
        raise ValueError("no valid sample surfaces for geometry verification")

    # Prefer exact-integer 2-triangle flat wall quads (zero float32 ULP rounding drift on mid +/- half),
    # then general tn == 2 flat quads, ordered by smallest (fv, bi, tn)!
    flat_anchors.sort(key=lambda t: (t[0], t[1], t[2], t[3]))
    anchor_list = [(fv, bi, tn, vn, sb) for _pri, fv, bi, tn, vn, sb in flat_anchors[:16]] if flat_anchors else [
        (fv, bi, tn, vn, sb) for _i, fv, vn, tn, bi, sb in samples[:4]
    ]

    search_lo = gfx["after_names"]
    corner_pats = []
    for fv, bi, tn, vn, sb in anchor_list:
        mx, my, mz, hx, hy, hz = sb
        xs = [mx] if hx < 1e-4 else [mx - hx, mx + hx]
        ys = [my] if hy < 1e-4 else [my - hy, my + hy]
        zs = [mz] if hz < 1e-4 else [mz - hz, mz + hz]
        for x in xs:
            for y in ys:
                for z in zs:
                    corner_pats.append((fv, bi, tn, vn, sb, struct.pack("<3f", x, y, z)))
        if len(corner_pats) >= 64:
            break

    def verify_v_i(v_off: int, i_off: int) -> bool:
        if i_off < v_off + v_bytes or i_off + idx_bytes > dpvs["bt_off"] + 16:
            return False
        for _si, fv, vn, tn, bi, sb in samples:
            inds = struct.unpack_from(f"<{tn * 3}H", zone, i_off + bi * 2)
            if max(inds) >= vn:
                return False
            xs, ys, zs = [], [], []
            for vi in set(inds):
                vx, vy, vz = struct.unpack_from("<3f", zone, v_off + (fv + vi) * 44)
                if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vz)):
                    return False
                xs.append(vx)
                ys.append(vy)
                zs.append(vz)
            mx = 0.5 * (min(xs) + max(xs))
            my = 0.5 * (min(ys) + max(ys))
            mz = 0.5 * (min(zs) + max(zs))
            hx = 0.5 * (max(xs) - min(xs))
            hy = 0.5 * (max(ys) - min(ys))
            hz = 0.5 * (max(zs) - min(zs))
            if (
                abs(mx - sb[0]) > 0.5 or abs(my - sb[1]) > 0.5 or abs(mz - sb[2]) > 0.5
                or abs(hx - sb[3]) > 0.5 or abs(hy - sb[4]) > 0.5 or abs(hz - sb[5]) > 0.5
            ):
                return False
        return True

    def verify_v_off(v_off: int) -> Optional[int]:
        if v_off < search_lo or v_off + v_bytes + idx_bytes > dpvs["bt_off"] + 16:
            return None
        if not vld_unknown:
            if v_off + v_bytes + vld_sz + idx_bytes > dpvs["bt_off"] + 16:
                return None
            for pad in range(4):
                i_off = v_off + v_bytes + vld_sz + pad
                if verify_v_i(v_off, i_off):
                    return i_off
            return None
        # Derived-header mode (unknown vertexLayerDataSize): try vld_sz in (0, 4) first, then anchor
        # i_off directly via a pair of vertex indices belonging to samples[0] (takes < 2 ms).
        for cand_vld in (0, 4, 8):
            for pad in range(4):
                i_off = v_off + v_bytes + cand_vld + pad
                if verify_v_i(v_off, i_off):
                    return i_off
        _si, fv0, vn0, tn0, bi0, sb0 = samples[0]
        # Find vertex indices in [0, min(vn0, 4096)) whose vertex lies within sb0 (+0.5 u)
        in_box = []
        mx, my, mz, hx, hy, hz = sb0
        lim_v = min(vn0, v_cnt - fv0, 4096)
        for vi in range(lim_v):
            vx, vy, vz = struct.unpack_from("<3f", zone, v_off + (fv0 + vi) * 44)
            if abs(vx - mx) <= hx + 0.5 and abs(vy - my) <= hy + 0.5 and abs(vz - mz) <= hz + 0.5:
                in_box.append(vi)
                if len(in_box) >= 16:
                    break
        if len(in_box) >= 2:
            i_lo = v_off + v_bytes
            i_hi = dpvs["bt_off"] - idx_bytes + 64
            pairs = []
            for a in in_box[:6]:
                for b in in_box[:6]:
                    if a != b:
                        pairs.append(struct.pack("<2H", a, b))
            checked_i = set()
            for pat4 in pairs:
                q = zone.find(pat4, i_lo, min(len(zone), i_hi + bi0 * 2 + tn0 * 6))
                while q != -1:
                    for k in range(tn0 * 3):
                        i_off = q - (bi0 + k) * 2
                        if i_off not in checked_i and i_lo <= i_off <= dpvs["bt_off"] - idx_bytes:
                            checked_i.add(i_off)
                            if verify_v_i(v_off, i_off):
                                return i_off
                    q = zone.find(pat4, q + 2, min(len(zone), i_hi + bi0 * 2 + tn0 * 6))
        return None

    # Fast O(v_cnt) vertex-buffer anchor: every GfxWorldVertex (44 B) has binormalSign == +1.0 or -1.0
    # at byte offset +12 (0x3f800000 / 0xbf800000). Walking backwards by 44 B from ANY matched corner
    # lands directly on v_off in < 2 ms without guessing vi in [0..65535]!
    pm1 = (b"\x00\x00\x80\x3f", b"\x00\x00\x80\xbf")

    def _is_vtx(off: int) -> bool:
        return off >= search_lo and off + 44 <= dpvs["bt_off"] and zone[off + 12:off + 16] in pm1

    def _walk_to_voff(p: int) -> int:
        cur = p
        while cur - 44 >= search_lo:
            if _is_vtx(cur - 44):
                cur -= 44
            elif _is_vtx(cur - 88) and _is_vtx(cur - 132):
                # Bridge a single vertex whose binormalSign is 0.0 (degenerate UV/tangent)
                cur -= 88
            else:
                break
        return cur

    seen_v = set()
    for _fv, _bi, _tn, _vn, _sb, pat in corner_pats:
        p = zone.find(pat, search_lo, dpvs["bt_off"])
        hits_for_pat = 0
        while p != -1 and hits_for_pat < 32:
            if _is_vtx(p) and (_is_vtx(p + 44) or _is_vtx(p - 44)):
                hits_for_pat += 1
                base = _walk_to_voff(p)
                for delta in (0, 44, -44, 88, -88):
                    v_off = base + delta
                    if v_off in seen_v or v_off < search_lo:
                        continue
                    seen_v.add(v_off)
                    i_off = verify_v_off(v_off)
                    if i_off is not None:
                        return v_off, i_off
            p = zone.find(pat, p + 1, dpvs["bt_off"])

    # Fallback: if a map had non-±1 binormalSign, scan small vi in [0, 256) on non-derived headers only
    if not vld_unknown:
        for fv, _bi, _tn, vn, _sb, pat in corner_pats[:16]:
            p = zone.find(pat, search_lo, dpvs["bt_off"])
            hits_for_pat = 0
            while p != -1 and hits_for_pat < 16:
                hits_for_pat += 1
                for vi in range(0, min(256, vn)):
                    v_off = p - (fv + vi) * 44
                    if v_off < search_lo:
                        break
                    if v_off in seen_v:
                        continue
                    seen_v.add(v_off)
                    i_off = verify_v_off(v_off)
                    if i_off is not None:
                        return v_off, i_off
                p = zone.find(pat, p + 1, dpvs["bt_off"])

    raise ValueError("failed to locate verified GfxWorldVertex + indices buffers")


def _scan_materials(zone: bytes, lo: int, hi: int) -> List[Tuple[int, str]]:
    """Find Material records (0x68 B struct with +0x00==0xFFFFFFFF followed by NUL-terminated ASCII name)."""
    mats: List[Tuple[int, str]] = []
    name_re = re.compile(rb"^[$A-Za-z0-9_./:-]{3,96}$")
    p = zone.find(FF4, lo, hi)
    while p != -1 and p + MAT_REC + 4 < hi:
        tex_c = zone[p + 0x4e]
        con_c = zone[p + 0x4f]
        sb_c = zone[p + 0x50]
        tech_ptr = struct.unpack_from("<I", zone, p + 0x54)[0]
        if tex_c <= 32 and con_c <= 32 and sb_c <= 32 and tech_ptr != 0:
            z = zone.find(b"\x00", p + MAT_REC, min(hi, p + MAT_REC + 100))
            if z > p + MAT_REC + 2:
                nm = zone[p + MAT_REC:z]
                if name_re.match(nm):
                    mats.append((p, nm.decode("ascii")))
                    p = zone.find(FF4, z + 1, hi)
                    continue
        p = zone.find(FF4, p + 1, hi)
    return mats


def resolve_surface_materials(zone: bytes, pa: dict, gfx: dict, dpvs: dict, idx_end: int = 0) -> Dict[int, str]:
    """Map surface index -> material name for retail inline, retail MaterialMemory, and Plutonium XAssetList."""
    n_sf = gfx["surfaceCount"]
    surf_off = dpvs["surf_off"]
    ptrs = [struct.unpack_from("<I", zone, surf_off + i * 24 + 0x10)[0] for i in range(n_sf)]
    surf_name: Dict[int, str] = {}

    # Path A: Inline Materials inside [inline_mat_lo, inline_mat_hi) (rare retail zones)
    inl_idx = [i for i, p in enumerate(ptrs) if p in (0xFFFFFFFF, 0xFFFFFFFE)]
    if inl_idx:
        inl_mats = _scan_materials(zone, dpvs["inline_mat_lo"], dpvs["inline_mat_hi"])
        if len(inl_mats) != len(inl_idx):
            wc_only = [(off, nm) for off, nm in inl_mats if nm.startswith(("wc/", "mc/"))]
            if len(wc_only) == len(inl_idx):
                inl_mats = wc_only
        if len(inl_mats) == len(inl_idx):
            for k, si in enumerate(inl_idx):
                surf_name[si] = inl_mats[k][1]
            # Intra-surfaces[] back-references (stride 24 B)
            first_seen: Dict[int, int] = {}
            for i, p in enumerate(ptrs):
                if p not in (0, 0xFFFFFFFF, 0xFFFFFFFE) and p not in first_seen:
                    first_seen[p] = i
            inl_set = set(inl_idx)
            base_votes = Counter(tok - 24 * (fr - 1) for tok, fr in first_seen.items() if (fr - 1) in inl_set)
            if base_votes:
                base, _ = base_votes.most_common(1)[0]
                for i, p in enumerate(ptrs):
                    if i in surf_name:
                        continue
                    if base <= p <= base + 24 * (n_sf - 1):
                        q, rem = divmod(p - base, 24)
                        if rem == 0 and q in surf_name and q < i:
                            surf_name[i] = surf_name[q]

    # Path B: Top-level XAssetList materials (type == 5, Plutonium OAT zones & MW2 ports)
    unresolved_ptrs = sorted({p for i, p in enumerate(ptrs) if i not in surf_name and ((p - 1) >> 28) == 3})
    if unresolved_ptrs:
        ats = pa["asset_types"]
        xasset_start = pa["data_offset"] - len(ats) * 8
        # XFile header = 44 B, XAssetList struct = 16 B (in TEMP); XAsset[] starts in VIRTUAL aligned to 4
        v_xasset0 = ((xasset_start - 60) + 3) & ~3
        ks = []
        valid_all = True
        for p in unresolved_ptrs:
            rel = ((p - 1) & 0x0FFFFFFF) - v_xasset0 - 4
            if rel >= 0 and rel % 8 == 0:
                k = rel // 8
                if 0 <= k < len(ats) and ats[k] == 5:
                    ks.append((p, k))
                    continue
            valid_all = False
            break
        if valid_all and ks:
            all_mats = _scan_materials(zone, pa["data_offset"], gfx["hdr_off"])
            wc_mats = [(off, nm) for off, nm in all_mats if nm.startswith("wc/")]
            wc_def = [(off, nm) for off, nm in all_mats if nm.startswith("wc/") or nm == "$default3d"]
            if len(wc_mats) == len(ks):
                ptr_map = {ks[idx][0]: wc_mats[idx][1] for idx in range(len(ks))}
                for i, p in enumerate(ptrs):
                    if i not in surf_name and p in ptr_map:
                        surf_name[i] = ptr_map[p]
            elif len(wc_def) == len(ks):
                ptr_map = {ks[idx][0]: wc_def[idx][1] for idx in range(len(ks))}
                for i, p in enumerate(ptrs):
                    if i not in surf_name and p in ptr_map:
                        surf_name[i] = ptr_map[p]
            else:
                k_lo, k_hi = min(k for _, k in ks), max(k for _, k in ks)
                span_ks = [k for k in range(k_lo, k_hi + 1) if ats[k] == 5]
                cand_list = wc_mats if len(wc_mats) == len(span_ks) else (wc_def if len(wc_def) == len(span_ks) else [])
                if not cand_list and len(wc_mats) > len(span_ks):
                    # Plutonium OAT zones load 1..N `wc/gfx_*` impact-FX decals with FX assets before
                    # the alphabetically-sorted BSP world material span `[k_lo..k_hi]`.
                    excess = len(wc_mats) - len(span_ks)
                    if all(nm.startswith("wc/gfx_") for _off, nm in wc_mats[:excess]):
                        tail = wc_mats[excess:]
                        if all(tail[j][1] <= tail[j + 1][1] for j in range(len(tail) - 1)):
                            cand_list = tail
                if cand_list:
                    k_to_nm = {span_ks[idx]: cand_list[idx][1] for idx in range(len(span_ks))}
                    ptr_map = {p: k_to_nm[k] for p, k in ks if k in k_to_nm}
                    for i, p in enumerate(ptrs):
                        if i not in surf_name and p in ptr_map:
                            surf_name[i] = ptr_map[p]

    # Path C: Retail IW5 GfxWorld.materialMemory[] (Load_MaterialMemoryArray 0x4c3ea0: stride 8 B,
    # inline wc/mc/$default3d Materials loaded between GfxWorldDraw indices and GfxWorldDpvsStatic BT!)
    unresolved_ptrs = sorted({p for i, p in enumerate(ptrs) if i not in surf_name and ((p - 1) >> 28) == 3})
    mm_cnt = gfx.get("materialMemoryCount", 0)
    if unresolved_ptrs and mm_cnt > 0 and idx_end > 0 and idx_end < dpvs["bt_off"]:
        p_min = unresolved_ptrs[0]
        if all((p - p_min) % 8 == 0 for p in unresolved_ptrs):
            span = (unresolved_ptrs[-1] - p_min) // 8 + 1
            if span <= mm_cnt:
                mm_all = _scan_materials(zone, idx_end, dpvs["bt_off"])
                mm_wc = [(off, nm) for off, nm in mm_all if nm.startswith(("wc/", "mc/", "$default"))]
                if len(mm_wc) == mm_cnt:
                    ptr_map = {p: mm_wc[(p - p_min) // 8][1] for p in unresolved_ptrs}
                    for i, p in enumerate(ptrs):
                        if i not in surf_name and p in ptr_map:
                            surf_name[i] = ptr_map[p]
                elif mm_wc and len(mm_wc) < mm_cnt:
                    first_off = mm_wc[0][0]
                    for end_off in range(first_off, max(idx_end + mm_cnt * 8, first_off - 65536), -1):
                        mp, mem = struct.unpack_from("<2I", zone, end_off - 8)
                        if not ((mp in (0xFFFFFFFF, 0xFFFFFFFE) or ((mp - 1) >> 28) == 3) and mem < 64 * 1024 * 1024):
                            continue
                        st = end_off - mm_cnt * 8
                        recs = [struct.unpack_from("<2I", zone, st + k * 8) for k in range(mm_cnt)]
                        if all((a in (0xFFFFFFFF, 0xFFFFFFFE) or ((a - 1) >> 28) == 3) and b < 64 * 1024 * 1024 for a, b in recs):
                            ff_ks = [k for k, (a, _b) in enumerate(recs) if a in (0xFFFFFFFF, 0xFFFFFFFE)]
                            if len(ff_ks) == len(mm_wc):
                                k_to_nm = {ff_ks[idx]: mm_wc[idx][1] for idx in range(len(ff_ks))}
                                ptr_map = {p: k_to_nm[(p - p_min) // 8] for p in unresolved_ptrs if ((p - p_min) // 8) in k_to_nm}
                                for i, p in enumerate(ptrs):
                                    if i not in surf_name and p in ptr_map:
                                        surf_name[i] = ptr_map[p]
                            break

    return surf_name


def _scan_xmodels(zone: bytes, lo: int, hi: int) -> List[Tuple[int, str]]:
    """Find valid XModel records (308 B struct: -1 at +0/+60/+256, 1.0/0.0 at +304, valid bones/surfs/bounds)."""
    xms: List[Tuple[int, str]] = []
    name_re = re.compile(rb"[A-Za-z0-9_][A-Za-z0-9_./-]{2,79}")
    q = zone.find(FF4, lo, hi)
    while q != -1 and q + XMODEL_REC + 4 < hi:
        if (
            zone[q + 60:q + 64] == FF4
            and zone[q + 256:q + 260] == FF4
            and zone[q + 304:q + 308] in (b"\x00\x00\x80\x3f", b"\x00\x00\x00\x00")
        ):
            nb = zone[q + 4]
            ns = zone[q + 6]
            if 1 <= nb <= 128 and 1 <= ns <= 128:
                dr = struct.unpack_from("<6f", zone, q + 264)
                if all(math.isfinite(x) for x in dr) and min(dr[3:6]) >= -1e-4 and max(dr[3:6]) < 65536.0:
                    end = zone.find(b"\x00", q + XMODEL_REC, min(hi, q + XMODEL_REC + 128))
                    nm = zone[q + XMODEL_REC:end] if end != -1 else b""
                    if name_re.fullmatch(nm):
                        xms.append((q, nm.decode("ascii")))
                        q = zone.find(FF4, end + 1, hi)
                        continue
        q = zone.find(FF4, q + 1, hi)
    return xms


def _align_retail_inl_to_xms(
    zone: bytes,
    raw: Sequence[Tuple[Tuple[float, ...], int]],
    bt: int,
    inl: Sequence[int],
    xms: Sequence[Tuple[int, str]],
) -> Dict[int, Tuple[int, str]]:
    """Monotonic DP alignment of retail inline smodel rows against inline XModels using BT upright heights.

    Handles retail IW5 zones where 1..N inline smodel rows reference an already-loaded XModel (emitting
    no inline XModel record after T1, shifting subsequent k -> xms[k] indices — the vegzone.py gap).
    """
    m = len(inl)
    n = len(xms)
    # Build intra-T0 back-reference map (row -> source inl row) so even when an inline row itself is tilted,
    # we still recover its exact upright BT height from any upright back-referenced placement of that model!
    inl_set = set(inl)
    first_ptr: Dict[int, int] = {}
    for idx_r, (_f, ptr) in enumerate(raw):
        if ptr not in (0xFFFFFFFF, 0xFFFFFFFE) and ptr not in first_ptr:
            first_ptr[ptr] = idx_r
    base_votes = Counter(a - 76 * (fr - 1) for a, fr in first_ptr.items() if (fr - 1) in inl_set)
    inl_upright_h: Dict[int, float] = {}
    if base_votes:
        base_tok = base_votes.most_common(1)[0][0]
        n_raw = len(raw)
        for idx_r, (f, ptr) in enumerate(raw):
            if not (abs(f[9]) < 1e-3 and abs(f[10]) < 1e-3 and abs(f[11] - 1.0) < 1e-3 and f[12] > 0):
                continue
            if ptr in (0xFFFFFFFF, 0xFFFFFFFE):
                src = idx_r
            elif base_tok <= ptr <= base_tok + 76 * (n_raw - 1):
                q_idx, rem = divmod(ptr - base_tok, 76)
                src = q_idx if (rem == 0 and q_idx in inl_set and q_idx < idx_r) else -1
            else:
                src = -1
            if src >= 0 and src not in inl_upright_h:
                inl_upright_h[src] = 2.0 * struct.unpack_from("<6f", zone, bt + 36 * idx_r)[5] / f[12]

    bt_h: List[Optional[float]] = []
    for r in inl:
        if r in inl_upright_h:
            bt_h.append(inl_upright_h[r])
        else:
            f = raw[r][0]
            if abs(f[9]) < 1e-3 and abs(f[10]) < 1e-3 and abs(f[11] - 1.0) < 1e-3 and f[12] > 0:
                bt_h.append(2.0 * struct.unpack_from("<6f", zone, bt + 36 * r)[5] / f[12])
            else:
                bt_h.append(None)
    xm_h = [2.0 * struct.unpack_from("<6f", zone, q_xm + 264)[5] for q_xm, _ in xms]

    INF = 10**9
    # dp[i][j] = min cost aligning inl[:i] with xms[:j]; op: 0=match, 1=skip_inl, 2=skip_xm
    dp = [[INF] * (n + 1) for _ in range(m + 1)]
    op = [[0] * (n + 1) for _ in range(m + 1)]
    for j in range(n + 1):
        dp[0][j] = j  # skipping leading extra xms costs 1 each
        op[0][j] = 2
    for i in range(1, m + 1):
        dp[i][0] = i * 2
        op[i][0] = 1
    for i in range(1, m + 1):
        hi = bt_h[i - 1]
        row_prev = dp[i - 1]
        row_cur = dp[i]
        op_cur = op[i]
        for j in range(1, n + 1):
            # Option 0: match inl[i-1] with xms[j-1]
            if hi is None:
                mc = 0
            else:
                want = xm_h[j - 1]
                mc = 0 if abs(hi - want) <= 0.02 * max(want, 1.0) + 0.5 else 500
            best = row_prev[j - 1] + mc
            best_op = 0
            # Option 1: skip inl[i-1] (gap: already-loaded model, no inline XModel after T1)
            c1 = row_prev[j] + 2
            if c1 < best:
                best = c1
                best_op = 1
            # Option 2: skip xms[j-1] (extra inline XModel not belonging to inl)
            c2 = row_cur[j - 1] + 1
            if c2 < best:
                best = c2
                best_op = 2
            row_cur[j] = best
            op_cur[j] = best_op

    # Free trailing skips of extra xms after all m inline rows are aligned
    best_j = min(range(n + 1), key=lambda j: dp[m][j])
    rec: Dict[int, Tuple[int, str]] = {}
    i, j = m, best_j
    while i > 0:
        a = op[i][j]
        if a == 0:
            hi = bt_h[i - 1]
            want = xm_h[j - 1]
            if hi is None or abs(hi - want) <= 0.02 * max(want, 1.0) + 0.5:
                rec[inl[i - 1]] = xms[j - 1]
            i -= 1
            j -= 1
        elif a == 1:
            i -= 1
        else:
            j -= 1
    return rec


def extract_smodels_from_zone(zone: bytes, pa: dict, gfx: dict, dpvs: dict) -> Tuple[List[dict], Dict[str, dict], Tuple[int, int]]:
    """Extract GfxStaticModelDrawInst placements & XModel metadata (supports both retail inline & Plutonium XAssetList)."""
    t0 = dpvs["t0_off"]
    bt = dpvs["bt_off"]
    n_sm = gfx["smodelCount"]
    t1 = t0 + n_sm * 76
    raw = []
    for i in range(n_sm):
        f = struct.unpack_from("<13f", zone, t0 + i * 76)
        ptr = struct.unpack_from("<I", zone, t0 + i * 76 + 52)[0]
        raw.append((f, ptr))

    def _expand_retail_rec(rec: Dict[int, Tuple[int, str]]) -> Dict[int, Tuple[int, str]]:
        out_map: Dict[int, Tuple[int, str]] = {}
        first: Dict[int, int] = {}
        for i, (_f, ptr) in enumerate(raw):
            if ptr not in (0xFFFFFFFF, 0xFFFFFFFE) and ptr not in first:
                first[ptr] = i
        target: Dict[int, int] = {}
        base_votes = Counter(a - 76 * (fr - 1) for a, fr in first.items() if (fr - 1) in rec)
        if base_votes:
            base = base_votes.most_common(1)[0][0]
            for a in first:
                if base <= a <= base + 76 * (n_sm - 1):
                    q_idx, rem = divmod(a - base, 76)
                    if rem == 0 and q_idx in rec and q_idx < first[a]:
                        target[a] = q_idx
        for i, (_f, ptr) in enumerate(raw):
            src = i if ptr in (0xFFFFFFFF, 0xFFFFFFFE) else target.get(ptr)
            if src is not None and src in rec:
                out_map[i] = rec[src]
        return out_map

    def _score_pairing(rmap: Dict[int, Tuple[int, str]]) -> Tuple[int, int]:
        asked = agree = 0
        for i, (f, _ptr) in enumerate(raw):
            if i not in rmap:
                continue
            q_xm, _nm = rmap[i]
            if abs(f[9]) < 1e-3 and abs(f[10]) < 1e-3 and abs(f[11] - 1.0) < 1e-3 and f[12] > 0:
                asked += 1
                h = 2.0 * struct.unpack_from("<6f", zone, bt + 36 * i)[5] / f[12]
                want = 2.0 * struct.unpack_from("<6f", zone, q_xm + 264)[5]
                if abs(h - want) <= 0.02 * max(want, 1.0) + 0.5:
                    agree += 1
        return agree, asked

    row_xmodel: Dict[int, Tuple[int, str]] = {}
    inl = [i for i, (_f, ptr) in enumerate(raw) if ptr in (0xFFFFFFFF, 0xFFFFFFFE)]

    if inl:
        # Retail IW5 path: inline XModels follow T1 (vegzone.py pattern)
        xms = _scan_xmodels(zone, t1, len(zone))
        if len(xms) >= len(inl):
            rec = {r: xms[k] for k, r in enumerate(inl)}
            row_xmodel = _expand_retail_rec(rec)
            agree, asked = _score_pairing(row_xmodel)
        else:
            agree, asked = 0, 0
        if asked == 0 or agree < 0.98 * asked:
            # Fallback: monotonic DP height alignment handling inline gaps
            rec_dp = _align_retail_inl_to_xms(zone, raw, bt, inl, xms)
            row_xmodel = _expand_retail_rec(rec_dp)
    else:
        # Plutonium OAT path: all smodel XModels are top-level XAssetList type==4 assets loaded before GfxWorld
        ats = pa["asset_types"]
        gfx_k = ats.index(21)
        xasset_start = pa["data_offset"] - len(ats) * 8
        v_xasset0 = ((xasset_start - 60) + 3) & ~3
        before_xm_ks = [k for k in range(gfx_k) if ats[k] == 4]
        xms = _scan_xmodels(zone, pa["data_offset"], gfx["hdr_off"])
        if len(xms) != len(before_xm_ks):
            raise ValueError(f"top-level XModel count mismatch before GfxWorld: scanned {len(xms)} vs XAsset {len(before_xm_ks)}")
        k_to_xm = {before_xm_ks[idx]: xms[idx] for idx in range(len(before_xm_ks))}
        for i, (_f, ptr) in enumerate(raw):
            if ((ptr - 1) >> 28) != 3:
                continue
            rel = ((ptr - 1) & 0x0FFFFFFF) - v_xasset0 - 4
            if rel >= 0 and rel % 8 == 0:
                k = rel // 8
                if k in k_to_xm:
                    row_xmodel[i] = k_to_xm[k]

    # Mandatory vegzone.py upright-height pairing check against BT (smodelInsts)
    agree, asked = _score_pairing(row_xmodel)
    if asked == 0 or agree < 0.98 * asked:
        raise ValueError(f"smodel BT upright-height pairing check FAILED: {agree}/{asked}")

    rows = []
    cnt = Counter()
    seen_models: Dict[str, int] = {}
    for i, (f, _ptr) in enumerate(raw):
        xm = row_xmodel.get(i)
        nm = xm[1] if xm is not None else None
        if xm is not None:
            seen_models[nm] = xm[0]
        cnt[nm] += 1
        rows.append({
            "row": i,
            "origin": f[0:3],
            "axis": (f[3:6], f[6:9], f[9:12]),
            "scale": f[12],
            "model": nm,
        })

    models: Dict[str, dict] = {}
    for nm, q_xm in sorted(seen_models.items()):
        _cptr, cc, ct = struct.unpack_from("<3I", zone, q_xm + 244)
        drawn = struct.unpack_from("<6f", zone, q_xm + 264)
        models[nm] = {
            "placements": cnt[nm],
            "count": cc,
            "contents": ct,
            "drawn": drawn,
            "zone_off": q_xm,
        }
    return rows, models, (agree, asked)


# ------------------------------------------------------------------ XModelSurfs Multi-Shrub Cluster Splitter
def _percentile_sorted(vals: Sequence[float], pct: float) -> float:
    if not vals:
        return 0.0
    n = len(vals)
    if n == 1:
        return float(vals[0])
    pos = (pct / 100.0) * (n - 1)
    lo = int(math.floor(pos))
    hi = min(n - 1, lo + 1)
    frac = pos - lo
    return float(vals[lo]) * (1.0 - frac) + float(vals[hi]) * frac


def _scan_xmodelsurfs(zone: bytes, lo: int, hi: int) -> List[Tuple[int, int, str, int]]:
    """Locate valid XModelSurfs records (36 B header with -1,-1,numsurfs + ASCII name + XSurface[numsurfs])."""
    out: List[Tuple[int, int, str, int]] = []
    pat = b"\xff\xff\xff\xff\xff\xff\xff\xff"
    p = zone.find(pat, lo, hi)
    while p != -1 and p + 40 < hi:
        ns = struct.unpack_from("<H", zone, p + 8)[0]
        if 1 <= ns <= 64 and zone[p + 10:p + 12] == b"\x00\x00":
            end = zone.find(b"\x00", p + 36, min(hi, p + 36 + 128))
            if end > p + 38:
                nm = zone[p + 36:end]
                if all(33 <= b < 127 for b in nm):
                    s0 = end + 1
                    if s0 + ns * 68 < hi:
                        ok = True
                        for si in range(ns):
                            _tm, _df, vc, tc = struct.unpack_from("<BBHH", zone, s0 + si * 68)
                            if not (3 <= vc <= 32768 and 1 <= tc <= 32768):
                                ok = False
                                break
                        if ok:
                            out.append((p, ns, nm.decode("ascii"), s0))
                            p = zone.find(pat, s0 + ns * 68, hi)
                            continue
        p = zone.find(pat, p + 4, hi)
    return out


def _parse_xmodelsurfs_mesh(
    zone: bytes,
    s0: int,
    ns: int,
    expected_drawn: Optional[Sequence[float]] = None,
) -> Optional[Tuple[List[Tuple[float, float, float]], List[Tuple[int, int, int]]]]:
    """Parse plaintext IW5 XSurface[ns] GfxPackedVertex (32 B) + uint16 triIndices, fail-closed vs XModel.drawn."""
    surfs = []
    for si in range(ns):
        o = s0 + si * 68
        if o + 68 > len(zone):
            return None
        _tm, _df, vc, tc = struct.unpack_from("<BBHH", zone, o)
        vlc = struct.unpack_from("<I", zone, o + 36)[0]
        if not (3 <= vc <= 32768 and 1 <= tc <= 32768 and vlc <= 64):
            return None
        surfs.append((vc, tc, vlc))

    p = s0 + ns * 68
    all_v: List[Tuple[float, float, float]] = []
    all_t: List[Tuple[int, int, int]] = []
    for vc, tc, vlc in surfs:
        t_off = p + vc * 32 + vlc * 12
        end_off = t_off + tc * 6
        if end_off > len(zone):
            return None
        sv = []
        for k in range(vc):
            vx, vy, vz, bs = struct.unpack_from("<4f", zone, p + k * 32)
            if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vz)):
                return None
            if abs(abs(bs) - 1.0) > 0.05 and abs(bs) > 1e-4:
                return None
            sv.append((vx, vy, vz))
        inds = struct.unpack_from(f"<{tc * 3}H", zone, t_off)
        if not inds or max(inds) >= vc:
            return None
        base = len(all_v)
        all_v.extend(sv)
        for k in range(0, len(inds), 3):
            all_t.append((base + inds[k], base + inds[k + 1], base + inds[k + 2]))
        p = end_off

    if not all_v or not all_t:
        return None
    if expected_drawn is not None:
        xs = [v[0] for v in all_v]
        ys = [v[1] for v in all_v]
        zs = [v[2] for v in all_v]
        mx, my, mz, hx, hy, hz = expected_drawn
        # Fail-closed sanity: parsed mesh AABB must lie within expected_drawn (+2 u tolerance)
        if (
            abs(0.5 * (min(xs) + max(xs)) - mx) > max(4.0, 0.10 * hx)
            or abs(0.5 * (min(ys) + max(ys)) - my) > max(4.0, 0.10 * hy)
            or abs(0.5 * (max(xs) - min(xs)) - hx) > max(4.0, 0.10 * hx)
            or abs(0.5 * (max(ys) - min(ys)) - hy) > max(4.0, 0.10 * hy)
        ):
            return None
    return all_v, all_t


def cluster_shrub_mesh_subboxes(
    verts: Sequence[Tuple[float, float, float]],
    tris: Sequence[Tuple[int, int, int]],
    min_core_tris: int = 24,
    min_core_sep_xy: float = 50.0,
) -> List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
    """Cluster a multi-shrub XModel mesh around its discrete shrub cores into tight local (mid, half) boxes.

    Returns [] when the mesh is a single monolithic bush (<2 separated shrub cores).
    """
    if not verts or not tris:
        return []
    raw_pieces = split_triangles_into_components(verts, tris, merge_gap=0.0)
    cand_cores: List[Tuple[int, Tuple[float, float, float]]] = []
    for piece in raw_pieces:
        n_tris = len(piece) // 3
        if n_tris < min_core_tris:
            continue
        inv = 1.0 / len(piece)
        cx = sum(p[0] for p in piece) * inv
        cy = sum(p[1] for p in piece) * inv
        cz = sum(p[2] for p in piece) * inv
        cand_cores.append((n_tris, (cx, cy, cz)))
    if len(cand_cores) < 2:
        return []

    # Greedily select well-separated shrub cores (largest first)
    cand_cores.sort(key=lambda item: -item[0])
    cores: List[Tuple[float, float, float]] = []
    sep2 = min_core_sep_xy * min_core_sep_xy
    for _nt, ctr in cand_cores:
        if all((ctr[0] - ex[0]) ** 2 + (ctr[1] - ex[1]) ** 2 >= sep2 for ex in cores):
            cores.append(ctr)
            if len(cores) >= 8:
                break
    if len(cores) < 2:
        return []

    # Assign every triangle centroid to its nearest shrub core in XY
    buckets: List[List[Tuple[float, float, float]]] = [[] for _ in range(len(cores))]
    for i0, i1, i2 in tris:
        v0, v1, v2 = verts[i0], verts[i1], verts[i2]
        tx = (v0[0] + v1[0] + v2[0]) / 3.0
        ty = (v0[1] + v1[1] + v2[1]) / 3.0
        tz = (v0[2] + v1[2] + v2[2]) / 3.0
        bi = min(range(len(cores)), key=lambda k: (tx - cores[k][0]) ** 2 + (ty - cores[k][1]) ** 2)
        buckets[bi].append((tx, ty, tz))

    # Fit tight local OBBs using p05..p95 XY and p02..p95 Z so stray outlier leaf cards do not bloat into empty air
    subboxes: List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = []
    for pts in buckets:
        if len(pts) < 12:
            continue
        xs = sorted(p[0] for p in pts)
        ys = sorted(p[1] for p in pts)
        zs = sorted(p[2] for p in pts)
        x0, x1 = _percentile_sorted(xs, 5.0), _percentile_sorted(xs, 95.0)
        y0, y1 = _percentile_sorted(ys, 5.0), _percentile_sorted(ys, 95.0)
        z0, z1 = _percentile_sorted(zs, 2.0), _percentile_sorted(zs, 95.0)
        hx = max(0.5 * (x1 - x0), 12.0)
        hy = max(0.5 * (y1 - y0), 12.0)
        hz = max(0.5 * (z1 - z0), 14.0)
        subboxes.append(((0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)), (hx, hy, hz)))
    return subboxes if len(subboxes) >= 2 else []


def _extract_xmodel_shrub_subboxes(
    zone: bytes,
    pa: dict,
    models: Dict[str, dict],
    target_names: Sequence[str],
) -> Dict[str, List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]]:
    """Resolve LOD0 XModelSurfs meshes for candidate multi-shrub XModels and return tight per-shrub local boxes."""
    if not target_names:
        return {}
    ats = pa["asset_types"]
    xasset_start = pa["data_offset"] - len(ats) * 8
    v_xasset0 = ((xasset_start - 60) + 3) & ~3

    # Build XAsset index -> XModelSurfs lookup lazily for OAT zones (type == 3)
    type3_ks = [k for k, t in enumerate(ats) if t == 3]
    k_to_ms: Dict[int, Tuple[int, int, str, int]] = {}
    if type3_ks:
        scanned = _scan_xmodelsurfs(zone, pa["data_offset"], len(zone))
        if len(scanned) == len(type3_ks):
            k_to_ms = {type3_ks[idx]: scanned[idx] for idx in range(len(type3_ks))}

    out: Dict[str, List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]] = {}
    for nm in target_names:
        info = models.get(nm)
        if not info or "zone_off" not in info:
            continue
        q_xm = info["zone_off"]
        l0_ns, _l0_si = struct.unpack_from("<HH", zone, q_xm + 68)
        ms_ptr = struct.unpack_from("<I", zone, q_xm + 72)[0]
        if l0_ns < 1 or l0_ns > 64:
            continue

        ms_entry = None
        if ((ms_ptr - 1) >> 28) == 3 and k_to_ms:
            rel = ((ms_ptr - 1) & 0x0FFFFFFF) - v_xasset0 - 4
            if rel >= 0 and rel % 8 == 0:
                ms_entry = k_to_ms.get(rel // 8)
        elif ms_ptr in (0xFFFFFFFF, 0xFFFFFFFE):
            # Retail inline XModelSurfs immediately follows the XModel record block
            near = _scan_xmodelsurfs(zone, q_xm + XMODEL_REC, min(len(zone), q_xm + 262144))
            for cand in near:
                if cand[1] == l0_ns:
                    ms_entry = cand
                    break

        if ms_entry is None:
            continue
        _p, ns, _ms_nm, s0 = ms_entry
        if ns != l0_ns:
            continue
        parsed = _parse_xmodelsurfs_mesh(zone, s0, ns, expected_drawn=info["drawn"])
        if parsed is None:
            continue
        subboxes = cluster_shrub_mesh_subboxes(parsed[0], parsed[1])
        if subboxes:
            out[nm] = subboxes
    return out


def split_shrub_cluster_obb(
    rec: dict,
    max_span: float = SHRUB_CLUSTER_SPLIT_SPAN,
) -> List[dict]:
    """Fallback geometric splitter for >max_span multi-shrub clusters when mesh sub-clusters are unavailable.

    Splits along any horizontal local axis exceeding max_span into per-segment OBBs <= max_span.
    """
    kind = rec["kind_flags"] & 0xFF
    if kind != KIND_SEMI_OPAQUE_FOLIAGE:
        return [rec]
    hx, hy, hz = rec["half"]
    sx, sy = hx * 2.0, hy * 2.0
    if max(sx, sy) <= max_span:
        return [rec]

    nx = max(1, int(math.ceil(sx / max_span)))
    ny = max(1, int(math.ceil(sy / max_span)))
    if nx == 1 and ny == 1:
        return [rec]

    cx, cy, cz = rec["center"]
    a0, a1, a2 = rec["axis"]
    is_sm = bool(rec["kind_flags"] & FLAG_IS_SMODEL)
    lbl = rec.get("label", "")
    sub_hx = max(hx / nx, 1.5)
    sub_hy = max(hy / ny, 1.5)
    out: List[dict] = []
    idx = 0
    for ix in range(nx):
        du = -hx + (2 * ix + 1) * sub_hx
        for iy in range(ny):
            dv = -hy + (2 * iy + 1) * sub_hy
            sc = (
                cx + du * a0[0] + dv * a1[0],
                cy + du * a0[1] + dv * a1[1],
                cz + du * a0[2] + dv * a1[2],
            )
            out.append(make_obb_record(
                sc, a0, a1, a2, (sub_hx, sub_hy, hz),
                kind=kind, is_smodel=is_sm, label=f"{lbl}:s{idx}",
            ))
            idx += 1
    return out


# ------------------------------------------------------------------ Walkable .bna DenseHedge 18 u Inset
def load_bna_walkable_polys(
    bna_path: Path,
) -> List[Tuple[Tuple[float, float, float, float], float, List[Tuple[float, float]]]]:
    """Pure-stdlib BNA1 v2..v5 walkable polygon reader -> [(bbox_xy, z_floor, [(x, y), ...])]."""
    raw = Path(bna_path).read_bytes()
    if len(raw) < 224 or raw[:4] != b"BNA1":
        raise ValueError(f"not a BNA1 file: {bna_path}")
    ver = struct.unpack_from("<I", raw, 4)[0]
    if ver == 5:
        hdr_fmt = "<4sI64s32s32s32sf8I8I"
        area_sz = 40
    else:
        hdr_fmt = "<4sI64s32s32s32sf6I6I"
        area_sz = 36
    hdr_sz = struct.calcsize(hdr_fmt)
    h = struct.unpack_from(hdr_fmt, raw, 0)
    n_areas, n_verts = int(h[7]), int(h[8])
    area_off = hdr_sz + 4
    vert_off = area_off + n_areas * area_sz
    vert_sz = 8   # <ff
    if vert_off + n_verts * vert_sz > len(raw):
        raise ValueError(f"truncated BNA1 tables: {bna_path}")

    verts = [struct.unpack_from("<ff", raw, vert_off + i * vert_sz) for i in range(n_verts)]
    polys: List[Tuple[Tuple[float, float, float, float], float, List[Tuple[float, float]]]] = []
    for i in range(n_areas):
        _reg, fv, vc, _st, _fl, _rep, pa, pb, pc = struct.unpack_from("<IIHBBIfff", raw, area_off + i * area_sz)
        if vc < 3 or fv + vc > n_verts:
            continue
        pts = verts[fv:fv + vc]
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        mx = sum(xs) / len(xs)
        my = sum(ys) / len(ys)
        az = float(pa * mx + pb * my + pc)
        polys.append(((min(xs), min(ys), max(xs), max(ys)), az, pts))
    return polys


def _clip_poly_rect_2d(
    poly: Sequence[Tuple[float, float]],
    u_lo: float,
    u_hi: float,
    v_lo: float,
    v_hi: float,
) -> List[Tuple[float, float]]:
    """Exact 2D Sutherland-Hodgman polygon clipping against axis-aligned rectangle [u_lo, u_hi] x [v_lo, v_hi]."""
    pts = list(poly)
    for plane in range(4):
        if not pts:
            return []
        nxt: List[Tuple[float, float]] = []
        n = len(pts)
        for i in range(n):
            a = pts[i]
            b = pts[(i + 1) % n]
            if plane == 0:
                da, db = a[0] - u_lo, b[0] - u_lo
            elif plane == 1:
                da, db = u_hi - a[0], u_hi - b[0]
            elif plane == 2:
                da, db = a[1] - v_lo, b[1] - v_lo
            else:
                da, db = v_hi - a[1], v_hi - b[1]
            in_a = da >= -1e-6
            in_b = db >= -1e-6
            if in_a and in_b:
                nxt.append(b)
            elif in_a and not in_b:
                t = da / (da - db) if abs(da - db) > 1e-9 else 0.0
                nxt.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
            elif (not in_a) and in_b:
                t = da / (da - db) if abs(da - db) > 1e-9 else 0.0
                nxt.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
                nxt.append(b)
        pts = nxt
    return pts


def inset_dense_hedge_from_walkable(
    rec: dict,
    walkable_polys: Sequence[Tuple[Tuple[float, float, float, float], float, List[Tuple[float, float]]]],
    inset_u: float = DENSE_HEDGE_WALKABLE_INSET_U,
    min_core_half: float = DENSE_HEDGE_MIN_CORE_HALF_U,
) -> Tuple[dict, str]:
    """Inset a KIND_DENSE_HEDGE OBB by `inset_u` away from overlapping walkable .bna polygon interiors.

    Returns (updated_rec, status) where status is 'untouched', 'inset', or 'downgraded_k2'.
    """
    kind = rec["kind_flags"] & 0xFF
    if kind != KIND_DENSE_HEDGE or not walkable_polys:
        return rec, "untouched"

    cx, cy, cz = rec["center"]
    a0, a1, a2 = rec["axis"]
    hx, hy, hz = rec["half"]

    # Identify thin vs long horizontal local axis so side-trims act along the hedge thickness
    if hx <= hy:
        a_thin, a_long = a0, a1
        h_thin, h_long = hx, hy
        thin_is_0 = True
    else:
        a_thin, a_long = a1, a0
        h_thin, h_long = hy, hx
        thin_is_0 = False

    rad = math.hypot(h_thin, h_long) + 2.0
    z_lo = cz - hz
    z_hi = cz + hz

    # Gather walkable polygons overlapping this hedge's XY envelope & player body Z band [az, az + 60]
    local_polys: List[List[Tuple[float, float]]] = []
    for bb, az, pts in walkable_polys:
        if az + 60.0 < z_lo or az > z_hi:
            continue
        if bb[2] < cx - rad or bb[0] > cx + rad or bb[3] < cy - rad or bb[1] > cy + rad:
            continue
        uv = [
            ((px - cx) * a_thin[0] + (py - cy) * a_thin[1], (px - cx) * a_long[0] + (py - cy) * a_long[1])
            for px, py in pts
        ]
        clipped = _clip_poly_rect_2d(uv, -h_thin, h_thin, -h_long, h_long)
        if len(clipped) >= 3:
            local_polys.append(uv)

    if not local_polys:
        return rec, "untouched"

    # Phase A: End-trim along long axis (v) ONLY when walkable floor crosses across u=0 centerline near an end
    v_lo = -h_long
    v_hi = h_long
    pos_end_vs: List[float] = []
    neg_end_vs: List[float] = []
    mid_core_blocked = False
    for uv in local_polys:
        cl = _clip_poly_rect_2d(uv, -h_thin, h_thin, -h_long, h_long)
        if len(cl) < 3:
            continue
        us_c = [p[0] for p in cl]
        if not (min(us_c) <= -1.0 and max(us_c) >= 1.0):
            continue
        # Clip tightly around centerline strip u in [-2, +2] to locate where floor crosses u=0
        cl_mid = _clip_poly_rect_2d(uv, -2.0, 2.0, -h_long, h_long)
        if len(cl_mid) < 3:
            continue
        vs = [p[1] for p in cl_mid]
        vmin_c, vmax_c = min(vs), max(vs)
        if vmax_c >= h_long - 2.0 and vmin_c >= 0.25 * h_long:
            pos_end_vs.append(vmin_c)
        elif vmin_c <= -h_long + 2.0 and vmax_c <= -0.25 * h_long:
            neg_end_vs.append(vmax_c)
        elif vmin_c <= -0.25 * h_long and vmax_c >= 0.25 * h_long:
            mid_core_blocked = True

    if pos_end_vs:
        v_hi = min(v_hi, min(pos_end_vs) - inset_u)
    if neg_end_vs:
        v_lo = max(v_lo, max(neg_end_vs) + inset_u)

    if mid_core_blocked or (v_hi - v_lo) < 12.0:
        # Walkable floor runs straight through the hedge's centerline: downgrade to kind=2 so never a hard mirror
        downgraded = make_obb_record(
            rec["center"], a0, a1, a2, rec["half"],
            kind=KIND_SEMI_OPAQUE_FOLIAGE,
            is_smodel=bool(rec["kind_flags"] & FLAG_IS_SMODEL),
            label=rec.get("label", ""),
        )
        return downgraded, "downgraded_k2"

    # Phase B: Side-trim along thin axis (u) over remaining [v_lo, v_hi]
    u_hi_raw = h_thin
    u_lo_raw = -h_thin
    hit_pos = False
    hit_neg = False
    full_span_hit = False
    for uv in local_polys:
        cl = _clip_poly_rect_2d(uv, -h_thin, h_thin, v_lo, v_hi)
        if len(cl) < 3:
            continue
        us = [p[0] for p in cl]
        umin_c, umax_c = min(us), max(us)
        from_pos = umax_c >= h_thin - 2.0
        from_neg = umin_c <= -h_thin + 2.0
        if from_pos and from_neg:
            full_span_hit = True
        elif from_pos:
            hit_pos = True
            u_hi_raw = min(u_hi_raw, umin_c)
        elif from_neg:
            hit_neg = True
            u_lo_raw = max(u_lo_raw, umax_c)
        else:
            # Interior island: trim the closer face
            if (h_thin - umax_c) <= (umin_c + h_thin):
                hit_pos = True
                u_hi_raw = min(u_hi_raw, umin_c)
            else:
                hit_neg = True
                u_lo_raw = max(u_lo_raw, umax_c)

    if full_span_hit or (u_hi_raw - u_lo_raw) < 2.0 * min_core_half:
        downgraded = make_obb_record(
            rec["center"], a0, a1, a2, rec["half"],
            kind=KIND_SEMI_OPAQUE_FOLIAGE,
            is_smodel=bool(rec["kind_flags"] & FLAG_IS_SMODEL),
            label=rec.get("label", ""),
        )
        return downgraded, "downgraded_k2"

    u_hi = (u_hi_raw - inset_u) if hit_pos else h_thin
    u_lo = (u_lo_raw + inset_u) if hit_neg else -h_thin

    if (u_hi - u_lo) < 2.0 * min_core_half:
        # Thin non-walkable hedge core between two parallel paths: keep a razor-clean core strictly
        # inside [u_lo_raw, u_hi_raw] (zero walkable overlap) without collapsing the solid divider
        raw_gap = u_hi_raw - u_lo_raw
        u_mid = 0.5 * (u_lo_raw + u_hi_raw)
        core_h = min(0.5 * raw_gap, max(min_core_half, 0.5 * raw_gap - 0.5 * inset_u))
        u_lo = u_mid - core_h
        u_hi = u_mid + core_h

    du_mid = 0.5 * (u_lo + u_hi)
    dv_mid = 0.5 * (v_lo + v_hi)
    h_thin_new = max(0.5 * (u_hi - u_lo), min_core_half)
    h_long_new = max(0.5 * (v_hi - v_lo), 6.0)
    new_c = (
        cx + du_mid * a_thin[0] + dv_mid * a_long[0],
        cy + du_mid * a_thin[1] + dv_mid * a_long[1],
        cz + du_mid * a_thin[2] + dv_mid * a_long[2],
    )
    new_half = (h_thin_new, h_long_new, hz) if thin_is_0 else (h_long_new, h_thin_new, hz)
    updated = make_obb_record(
        new_c, a0, a1, a2, new_half,
        kind=KIND_DENSE_HEDGE,
        is_smodel=bool(rec["kind_flags"] & FLAG_IS_SMODEL),
        label=rec.get("label", ""),
    )
    return updated, "inset"


def classify_bsp_material(mat_name: str, clip_zero_names: set) -> Optional[int]:
    """Return BVO1 kind (0 or 2) if mat_name is a contentFlags==0 visual-only sight blocker, else None."""
    base = mat_name.split("/", 1)[-1] if "/" in mat_name else mat_name
    if base not in clip_zero_names and mat_name not in clip_zero_names:
        return None
    if _BSP_EXCLUDE_RE.search(base):
        return None
    if _BSP_OPAQUE_BLIND_RE.search(base):
        return KIND_OPAQUE_BLINDS
    if _BSP_FOLIAGE_RE.search(base):
        return KIND_SEMI_OPAQUE_FOLIAGE
    return None


def classify_smodel(model_name: str, info: dict, scale: float = 1.0) -> Optional[int]:
    """Return BVO1 kind (0, 1, or 2) if XModel has contents==0 and satisfies strict visual-blocker & envelope invariants."""
    if info["contents"] != 0 or scale <= 0.0:
        return None
    if _SMODEL_EXCLUDE_RE.search(model_name):
        return None
    hx, hy, hz = info["drawn"][3:6]
    sx = max(hx * scale, 1.5) * 2.0
    sy = max(hy * scale, 1.5) * 2.0
    sz = max(hz * scale, 1.5) * 2.0
    dims = sorted([sx, sy, sz])
    if max(sx, sy) < 32.0 or sz < 28.0:
        return None
    if _SMODEL_OPAQUE_BLIND_RE.search(model_name):
        # kind=0 has NO inside-skip: MUST be a thin flat panel (min_dim <= 24 u, max_dim <= 260 u)
        if dims[0] > MAX_K0_MIN_DIM or dims[2] > MAX_K0_SMODEL_MAX_DIM:
            return None
        return KIND_OPAQUE_BLINDS
    if _SMODEL_DENSE_HEDGE_RE.search(model_name):
        if sz < 36.0 or scale > MAX_SMODEL_FOLIAGE_SCALE:
            return None
        if dims[2] > MAX_SMODEL_FOLIAGE_MAX_DIM or dims[0] > MAX_SMODEL_FOLIAGE_MIN_DIM or sz > MAX_SMODEL_FOLIAGE_Z_DIM:
            return None
        return KIND_DENSE_HEDGE
    if _SMODEL_FOLIAGE_RE.search(model_name):
        # Chest/eye-level bushes & playable shrub clusters only (>= 48 u tall) within envelope caps
        if sz < 48.0 or scale > MAX_SMODEL_FOLIAGE_SCALE:
            return None
        if dims[2] > MAX_SMODEL_FOLIAGE_MAX_DIM or dims[0] > MAX_SMODEL_FOLIAGE_MIN_DIM or sz > MAX_SMODEL_FOLIAGE_Z_DIM:
            return None
        return KIND_SEMI_OPAQUE_FOLIAGE
    return None


def assert_emitted_invariants(obbs: Sequence[dict]) -> dict:
    """Fail-closed invariant check across all emitted OBBs before packing."""
    max_k0_min = 0.0
    max_sm_max = 0.0
    max_sm_min = 0.0
    max_sm_z = 0.0
    for rec in obbs:
        kind = rec["kind_flags"] & 0xFF
        is_sm = bool(rec["kind_flags"] & FLAG_IS_SMODEL)
        sx, sy, sz = rec["half"][0] * 2.0, rec["half"][1] * 2.0, rec["half"][2] * 2.0
        dims = sorted([sx, sy, sz])
        if kind == KIND_OPAQUE_BLINDS:
            if dims[0] > max_k0_min:
                max_k0_min = dims[0]
            if dims[0] > MAX_K0_MIN_DIM + 1e-3:
                raise ValueError(f"INVARIANT VIOLATION: thick kind=0 OBB {rec.get('label')} dims={dims}")
        if is_sm:
            if dims[2] > max_sm_max:
                max_sm_max = dims[2]
            if dims[0] > max_sm_min:
                max_sm_min = dims[0]
            if sz > max_sm_z:
                max_sm_z = sz
            if kind == KIND_OPAQUE_BLINDS:
                if dims[2] > MAX_K0_SMODEL_MAX_DIM + 1e-3:
                    raise ValueError(f"INVARIANT VIOLATION: oversized kind=0 smodel {rec.get('label')} dims={dims}")
            else:
                if (
                    dims[2] > MAX_SMODEL_FOLIAGE_MAX_DIM + 1e-3
                    or dims[0] > MAX_SMODEL_FOLIAGE_MIN_DIM + 1e-3
                    or sz > MAX_SMODEL_FOLIAGE_Z_DIM + 1e-3
                ):
                    raise ValueError(f"INVARIANT VIOLATION: oversized smodel {rec.get('label')} dims={dims} sz={sz}")
    return {
        "max_k0_min_dim": round(max_k0_min, 2),
        "max_smodel_max_dim": round(max_sm_max, 2),
        "max_smodel_min_dim": round(max_sm_min, 2),
        "max_smodel_z_dim": round(max_sm_z, 2),
    }


def _cap_obbs_priority(
    obbs: List[dict],
    cap: int = BVO1_MAX_OBBS,
    playable_z_band: Optional[Tuple[float, float]] = None,
) -> Tuple[List[dict], int]:
    """Deterministically prioritize up to `cap` OBBs: kind=0 blinds -> kind=1 dense hedges -> largest kind=2 bushes.
    Within each kind tier, playable-height OBBs (overlapping playable_z_band) always rank ahead of unreachable
    upper-story/under-map decorative facade props."""
    if len(obbs) <= cap:
        return obbs, 0
    dropped = len(obbs) - cap
    def _rank(rec: dict) -> Tuple[int, int, float, float, float, float]:
        kind = rec["kind_flags"] & 0xFF
        h = rec["half"]
        c = rec["center"]
        z_tier = 0
        if playable_z_band is not None:
            z_lo, z_hi = playable_z_band
            ax = rec["axis"]
            zh = abs(h[0] * ax[0][2]) + abs(h[1] * ax[1][2]) + abs(h[2] * ax[2][2])
            if (c[2] + zh) < z_lo or (c[2] - zh) > z_hi:
                z_tier = 1
        # Larger cross-section / volume ranks first within each (kind, z_tier) tier
        dims = sorted([h[0] * 2.0, h[1] * 2.0, h[2] * 2.0])
        score = dims[1] * dims[2] * (dims[0] if kind != KIND_OPAQUE_BLINDS else 1.0)
        return (kind, z_tier, -score, round(c[0], 2), round(c[1], 2), round(c[2], 2))
    ranked = sorted(obbs, key=_rank)
    return ranked[:cap], dropped


def extract_map_bvo1(
    mapname: str,
    ff_path: Optional[Path] = None,
    inspect: bool = False,
    bna_path: Optional[Path] = None,
) -> Tuple[List[dict], dict]:
    """Extract all playable Tier 2 visual-only OBBs for `mapname` from its canonical .ff fastfile."""
    import iw5ff
    import zoneinputs

    if ff_path is None:
        ff_path = zoneinputs.find_zone(mapname)
        if ff_path is None:
            raise FileNotFoundError(f"no .ff fastfile found for {mapname}")

    info, zone = iw5ff.inflate(str(ff_path), verify=False)
    source_tag = zlib.crc32(f"{mapname}:{info['timestamp']}:{len(zone)}".encode("ascii")) & 0xFFFFFFFF
    pa = iw5ff.parse_assets(zone)
    pbounds = playable_bounds_from_zone(zone)

    clip_mats = parse_clipmap_materials(zone, mapname)
    clip_zero = {nm for nm, _sf, cf in clip_mats if cf == 0 and nm}

    gfx = parse_gfxworld_header(zone, mapname)
    dpvs = locate_dpvs_tables(zone, gfx)
    v_off, idx_off = locate_world_geometry(zone, gfx, dpvs)
    surf_mats = resolve_surface_materials(zone, pa, gfx, dpvs, idx_end=idx_off + gfx["indexCount"] * 2)
    rows, models, pairing = extract_smodels_from_zone(zone, pa, gfx, dpvs)

    # Pre-scan multi-shrub cluster XModels (kind=2 with any placed horizontal span > SHRUB_CLUSTER_SPLIT_SPAN)
    cluster_model_candidates = sorted({
        row["model"]
        for row in rows
        if row["model"] and row["model"] in models
        and classify_smodel(row["model"], models[row["model"]], scale=row["scale"]) == KIND_SEMI_OPAQUE_FOLIAGE
        and max(models[row["model"]]["drawn"][3] * row["scale"] * 2.0,
                models[row["model"]]["drawn"][4] * row["scale"] * 2.0) > SHRUB_CLUSTER_SPLIT_SPAN
    })
    xmodel_subboxes = _extract_xmodel_shrub_subboxes(zone, pa, models, cluster_model_candidates)

    walkable_polys = load_bna_walkable_polys(bna_path) if (bna_path is not None and Path(bna_path).is_file()) else []

    obbs: List[dict] = []
    bsp_summary: Counter = Counter()
    smodel_summary: Counter = Counter()
    skipped_skybox = 0
    clusters_split_mesh = 0
    clusters_split_geom = 0
    hedges_inset = 0
    hedges_downgraded_k2 = 0

    # 1. GfxWorld BSP draw surfaces with contentFlags == 0 (grouped by material & coplanar plane!)
    n_sf = gfx["surfaceCount"]
    surf_off = dpvs["surf_off"]
    tris_by_mat: Dict[Tuple[str, int], List[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]]] = {}
    for si in range(n_sf):
        mname = surf_mats.get(si)
        if not mname:
            continue
        kind = classify_bsp_material(mname, clip_zero)
        if kind is None:
            continue
        _vld, fv, _vn, tn, bi, _mp = struct.unpack_from("<IIHHII", zone, surf_off + si * 24)
        inds = struct.unpack_from(f"<{tn * 3}H", zone, idx_off + bi * 2)
        bucket = tris_by_mat.setdefault((mname, kind), [])
        for k in range(0, len(inds), 3):
            v0 = struct.unpack_from("<3f", zone, v_off + (fv + inds[k]) * 44)
            v1 = struct.unpack_from("<3f", zone, v_off + (fv + inds[k + 1]) * 44)
            v2 = struct.unpack_from("<3f", zone, v_off + (fv + inds[k + 2]) * 44)
            mid = ((v0[0] + v1[0] + v2[0]) / 3.0, (v0[1] + v1[1] + v2[1]) / 3.0, (v0[2] + v1[2] + v2[2]) / 3.0)
            if not _point_in_bounds(mid, pbounds):
                skipped_skybox += 1
                continue
            bucket.append((v0, v1, v2))

    for (mname, kind), tri_list in sorted(tris_by_mat.items()):
        comps = split_coplanar_components(tri_list, plane_tol=4.0, merge_gap=16.0)
        for ci, cpts in enumerate(comps):
            center, (a0, a1, a2), half = fit_yaw_obb(cpts, min_half=1.5)
            dims = sorted([half[0] * 2.0, half[1] * 2.0, half[2] * 2.0])
            if dims[1] < 24.0 or dims[2] < 24.0:
                continue
            if kind == KIND_OPAQUE_BLINDS and dims[0] > MAX_K0_MIN_DIM:
                continue
            obbs.append(make_obb_record(
                center, a0, a1, a2, half, kind=kind, is_smodel=False,
                label=f"bsp:{mname}:p{ci}",
            ))
            bsp_summary[mname] += 1

    # 2. GfxStaticModelDrawInst placements with contents == 0
    for row in rows:
        nm = row["model"]
        if nm is None or nm not in models:
            continue
        minfo = models[nm]
        s = row["scale"]
        kind = classify_smodel(nm, minfo, scale=s)
        if kind is None:
            continue
        ox, oy, oz = row["origin"]
        a0, a1, a2 = row["axis"]
        mx, my, mz, hx, hy, hz = minfo["drawn"]
        cx = ox + s * (mx * a0[0] + my * a1[0] + mz * a2[0])
        cy = oy + s * (mx * a0[1] + my * a1[1] + mz * a2[1])
        cz = oz + s * (mx * a0[2] + my * a1[2] + mz * a2[2])
        if not _point_in_bounds((cx, cy, cz), pbounds):
            skipped_skybox += 1
            continue

        # Multi-shrub cluster splitting (> 180 u span) for kind=2 foliage
        placed_span_xy = max(hx * s * 2.0, hy * s * 2.0)
        if kind == KIND_SEMI_OPAQUE_FOLIAGE and placed_span_xy > SHRUB_CLUSTER_SPLIT_SPAN:
            subboxes = xmodel_subboxes.get(nm)
            if subboxes:
                clusters_split_mesh += 1
                for si, ((smx, smy, smz), (shx, shy, shz)) in enumerate(subboxes):
                    scx = ox + s * (smx * a0[0] + smy * a1[0] + smz * a2[0])
                    scy = oy + s * (smx * a0[1] + smy * a1[1] + smz * a2[1])
                    scz = oz + s * (smx * a0[2] + smy * a1[2] + smz * a2[2])
                    sub_rec = make_obb_record(
                        (scx, scy, scz), a0, a1, a2, (shx * s, shy * s, shz * s),
                        kind=kind, is_smodel=True, label=f"smodel:{nm}:r{row['row']}:c{si}",
                    )
                    obbs.append(sub_rec)
                    smodel_summary[nm] += 1
                continue
            elif _SHRUB_CLUSTER_NAME_RE.search(nm):
                base_rec = make_obb_record(
                    (cx, cy, cz), a0, a1, a2, (hx * s, hy * s, hz * s),
                    kind=kind, is_smodel=True, label=f"smodel:{nm}:r{row['row']}",
                )
                parts = split_shrub_cluster_obb(base_rec, max_span=SHRUB_CLUSTER_SPLIT_SPAN)
                clusters_split_geom += 1
                for pr in parts:
                    obbs.append(pr)
                    smodel_summary[nm] += 1
                continue

        rec = make_obb_record(
            (cx, cy, cz), a0, a1, a2, (hx * s, hy * s, hz * s),
            kind=kind, is_smodel=True, label=f"smodel:{nm}:r{row['row']}",
        )
        if kind == KIND_DENSE_HEDGE and walkable_polys:
            rec, st = inset_dense_hedge_from_walkable(rec, walkable_polys, inset_u=DENSE_HEDGE_WALKABLE_INSET_U)
            if st == "inset":
                hedges_inset += 1
            elif st == "downgraded_k2":
                hedges_downgraded_k2 += 1
        obbs.append(rec)
        smodel_summary[nm] += 1

    playable_z_band: Optional[Tuple[float, float]] = None
    if pbounds is not None:
        # playable_bounds_from_zone uses z_lo_pad=256.0, z_hi_pad=768.0 around spawn Zs
        spawn_z_lo = pbounds[2] + 256.0
        spawn_z_hi = pbounds[5] - 768.0
        playable_z_band = (spawn_z_lo - 64.0, spawn_z_hi + 160.0)
    obbs, capped_dropped = _cap_obbs_priority(obbs, BVO1_MAX_OBBS, playable_z_band=playable_z_band)
    obbs.sort(key=lambda r: (r["kind_flags"], round(r["center"][0], 2), round(r["center"][1], 2), round(r["center"][2], 2)))
    inv_stats = assert_emitted_invariants(obbs)

    # Recount final emitted summaries after priority capping so bsp_summary + smodel_summary == len(obbs)
    bsp_summary = Counter()
    smodel_summary = Counter()
    for r in obbs:
        lbl = r.get("label", "")
        if lbl.startswith("bsp:"):
            bsp_summary[lbl.split(":", 2)[1]] += 1
        elif lbl.startswith("smodel:"):
            smodel_summary[lbl.split(":", 2)[1]] += 1

    meta = {
        "mapname": mapname,
        "ff_path": str(ff_path),
        "source_ff_tag": source_tag,
        "playable_bounds": pbounds,
        "skipped_skybox": skipped_skybox,
        "capped_dropped": capped_dropped,
        "clusters_split_mesh": clusters_split_mesh,
        "clusters_split_geom": clusters_split_geom,
        "hedges_inset": hedges_inset,
        "hedges_downgraded_k2": hedges_downgraded_k2,
        "invariants": inv_stats,
        "clip_materials_total": len(clip_mats),
        "clip_materials_zero_contents": sorted(clip_zero),
        "gfx": gfx,
        "dpvs": dpvs,
        "v_off": v_off,
        "idx_off": idx_off,
        "resolved_surfaces": len(surf_mats),
        "smodel_pairing": pairing,
        "bsp_summary": dict(bsp_summary),
        "smodel_summary": dict(smodel_summary),
        "all_zero_content_smodels": {
            nm: {"placements": m["placements"], "drawn": [round(x, 1) for x in m["drawn"]]}
            for nm, m in sorted(models.items())
            if m["contents"] == 0
        },
        "all_zero_content_bsp_mats": sorted({
            m for m in surf_mats.values()
            if (m.split("/", 1)[-1] in clip_zero or m in clip_zero)
        }),
    }
    return obbs, meta


# ------------------------------------------------------------------ Selftest
def run_selftest() -> int:
    """Pure offline known-good + known-bad selftest (zero .ff inflation)."""
    r0 = make_obb_record((100.0, 200.0, 50.0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (48.0, 2.0, 36.0), KIND_OPAQUE_BLINDS, False, "blinds")
    ang = math.radians(37.0)
    ca, sa = math.cos(ang), math.sin(ang)
    r1 = make_obb_record((-50.0, 10.0, 24.0), (ca, sa, 0), (-sa, ca, 0), (0, 0, 1), (64.0, 16.0, 48.0), KIND_DENSE_HEDGE, True, "hedge")
    blob = pack_bvo1("mp_highrise", [r0, r1], source_ff_tag=0x12345678)
    assert len(blob) == 64 + 2 * 64, len(blob)
    hdr, out = unpack_bvo1(blob, expected_map="mp_highrise")
    assert hdr["count"] == 2 and hdr["source_ff_tag"] == 0x12345678
    assert out[0]["kind_flags"] == 0 and out[1]["kind_flags"] == (KIND_DENSE_HEDGE | FLAG_IS_SMODEL)

    for label, fn in [
        ("wrong_map", lambda: unpack_bvo1(blob, expected_map="mp_rust")),
        ("bad_magic", lambda: unpack_bvo1(b"XXXX" + blob[4:])),
        ("bad_fnv", lambda: unpack_bvo1(blob[:-1] + bytes([blob[-1] ^ 0xFF]))),
        ("truncated", lambda: unpack_bvo1(blob[:-4])),
        ("non_ortho", lambda: validate_obb({"center": (0, 0, 0), "axis": ((1, 0, 0), (1, 0, 0), (0, 0, 1)), "half": (10, 10, 10), "kind_flags": 0})),
        ("tiny_half", lambda: validate_obb({"center": (0, 0, 0), "axis": ((1, 0, 0), (0, 1, 0), (0, 0, 1)), "half": (0.1, 10, 10), "kind_flags": 0})),
    ]:
        try:
            fn()
        except ValueError:
            pass
        else:
            raise AssertionError(f"selftest failed: {label} did not refuse")

    # L-shaped corner window test: 2 perpendicular panels sharing corner vertices MUST split into 2 razor-thin 3u OBBs!
    l_tris = [
        # Panel A along X at y=0, x in [0, 100], z in [0, 80]
        ((0.0, 0.0, 0.0), (100.0, 0.0, 0.0), (100.0, 0.0, 80.0)),
        ((0.0, 0.0, 0.0), (100.0, 0.0, 80.0), (0.0, 0.0, 80.0)),
        # Panel B along Y at x=100, y in [0, 120], z in [0, 80] (shares corner (100,0,0)-(100,0,80)!)
        ((100.0, 0.0, 0.0), (100.0, 120.0, 0.0), (100.0, 120.0, 80.0)),
        ((100.0, 0.0, 0.0), (100.0, 120.0, 80.0), (100.0, 0.0, 80.0)),
    ]
    l_comps = split_coplanar_components(l_tris, plane_tol=4.0, merge_gap=16.0)
    assert len(l_comps) == 2, f"expected L-corner to split into 2 panels, got {len(l_comps)}"
    for cpts in l_comps:
        _c, _ax, h = fit_yaw_obb(cpts, min_half=1.5)
        dims = sorted([h[0] * 2.0, h[1] * 2.0, h[2] * 2.0])
        assert abs(dims[0] - 3.0) < 0.05, f"L-corner pane bloated: {dims}"

    # 45-deg rotated merged windows test
    c45 = math.sqrt(0.5)
    def make_quad_tris(cx, cy, z0, z1, width):
        hw = 0.5 * width
        p0 = (cx - hw * c45, cy - hw * c45, z0)
        p1 = (cx + hw * c45, cy + hw * c45, z0)
        p2 = (cx + hw * c45, cy + hw * c45, z1)
        p3 = (cx - hw * c45, cy - hw * c45, z1)
        return [(p0, p1, p2), (p0, p2, p3)]
    r_comps = split_coplanar_components(
        make_quad_tris(0.0, 0.0, 0.0, 80.0, 100.0) + make_quad_tris(300.0, 0.0, 0.0, 80.0, 100.0),
        plane_tol=4.0, merge_gap=16.0,
    )
    assert len(r_comps) == 2, f"expected 2 split 45-deg panels, got {len(r_comps)}"
    for cpts in r_comps:
        _c, _ax, h = fit_yaw_obb(cpts, min_half=1.5)
        dims = sorted([h[0] * 2.0, h[1] * 2.0, h[2] * 2.0])
        assert abs(dims[0] - 3.0) < 0.05 and abs(dims[1] - 80.0) < 0.05 and abs(dims[2] - 100.0) < 0.05, dims

    zero_set = {"usa_venetian_blinds", "decal_poster_01", "glass_window_01"}
    assert classify_bsp_material("wc/usa_venetian_blinds", zero_set) == KIND_OPAQUE_BLINDS
    assert classify_bsp_material("wc/decal_poster_01", zero_set) is None
    assert classify_bsp_material("wc/glass_window_01", zero_set) is None
    # Known-good compact smodels, single-prop hedgerows & playable shrub clusters
    assert classify_smodel("foliage_hedge_wallmodularmid_1", {"contents": 0, "drawn": (0, 0, 34, 71.5, 27.5, 34.5)}) == KIND_DENSE_HEDGE
    assert classify_smodel("foliage_hedge_wallmodulartall_1", {"contents": 0, "drawn": (0, 0, 48, 64, 16, 48)}) == KIND_DENSE_HEDGE
    assert classify_smodel("foliage_hedge_wall_1", {"contents": 0, "drawn": (0, 0, 94.6, 89.8, 221.6, 94.6)}) == KIND_DENSE_HEDGE
    assert classify_smodel("foliage_hedge_wall_2", {"contents": 0, "drawn": (0, 0, 94.6, 89.8, 221.6, 94.6)}) == KIND_DENSE_HEDGE
    assert classify_smodel("foliage_prk_hedge_green", {"contents": 0, "drawn": (0, 0, 94.8, 89.8, 221.6, 94.8)}) == KIND_DENSE_HEDGE
    assert classify_smodel("venetian_blind_white_64x96", {"contents": 0, "drawn": (0, 0, 52, 3, 33, 52)}) == KIND_OPAQUE_BLINDS
    assert classify_smodel("foliage_bush_big", {"contents": 0, "drawn": (0, 0, 40, 51, 51, 40)}) == KIND_SEMI_OPAQUE_FOLIAGE
    assert classify_smodel("jeepride_shrubgroup_02", {"contents": 0, "drawn": (0, 0, 65.5, 107.0, 137.2, 65.5)}) == KIND_SEMI_OPAQUE_FOLIAGE
    assert classify_smodel("foliage_shrub_group01", {"contents": 0, "drawn": (0, 0, 22.8, 40.9, 26.6, 22.8)}, scale=1.2) == KIND_SEMI_OPAQUE_FOLIAGE
    # Known-bad rejections (composite tarps, giant multi-prop backdrops >520u, vista props, short shrubs <48u, thick k0, 4x scaled bushes)
    assert classify_smodel("foliage_gardenflowers_red", {"contents": 0, "drawn": (0, 0, 8, 12, 12, 8)}) is None
    assert classify_smodel("foliage_shrub_group01", {"contents": 0, "drawn": (0, 0, 22.8, 40.9, 26.6, 22.8)}, scale=0.8) is None  # z=36.5 < 48
    assert classify_smodel("foliage_hedge_rounded_2_yellowtint", {"contents": 2, "drawn": (0, 0, 40, 40, 40, 40)}) is None
    assert classify_smodel("sb_shanty_tarps_01", {"contents": 0, "drawn": (0, 0, 120, 620, 1111, 120)}) is None
    assert classify_smodel("fence_tarp_rooftop_set_01", {"contents": 0, "drawn": (0, 0, 81, 435, 426, 81)}) is None
    assert classify_smodel("rst_outpost_tarp_top", {"contents": 0, "drawn": (0, 0, 54, 142, 180, 54)}) is None
    assert classify_smodel("ch_curtain01", {"contents": 0, "drawn": (0, 0, 50, 20, 50, 50)}) is None  # min_dim 40 > 24 u
    assert classify_smodel("foliage_hedge_wall_group_1", {"contents": 0, "drawn": (0, 0, 133, 85, 459, 133)}) is None  # max 918 > 520 u
    assert classify_smodel("foliage_hedge_wall_1", {"contents": 0, "drawn": (0, 0, 94.6, 89.8, 221.6, 94.6)}, scale=1.3) is None  # max 576 > 520 u
    assert classify_smodel("vista_foliage_prk_hedge_green", {"contents": 0, "drawn": (0, 0, 60, 40, 220, 60)}) is None
    assert classify_smodel("foliage_bush_big", {"contents": 0, "drawn": (0, 0, 40, 51, 51, 40)}, scale=4.0) is None
    assert classify_smodel("nol_foliage_hedge_gumdrop_1_nospc", {"contents": 0, "drawn": (0, 0, 26.4, 23.7, 24.0, 26.4)}, scale=4.0) is None
    # Fail-closed assert_emitted_invariants traps thick k0 and oversized smodel (>520 u)
    for bad_rec in (
        make_obb_record((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (20, 50, 50), KIND_OPAQUE_BLINDS, False, "thick_k0"),
        make_obb_record((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (280, 40, 40), KIND_DENSE_HEDGE, True, "wide_hedge"),
    ):
        try:
            assert_emitted_invariants([bad_rec])
        except ValueError:
            pass
        else:
            raise AssertionError(f"selftest failed: invariant did not catch {bad_rec['label']}")

    # Playable-Z priority + 1536-cap roundtrip: >768 (1160) OBBs fit uncapped; 1537 capped to 1536 keeping playable-Z first
    assert BVO1_MAX_OBBS == 1536
    mid_obbs = [
        make_obb_record((float(i * 10), 0.0, 60.0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (30.0, 30.0, 40.0), KIND_SEMI_OPAQUE_FOLIAGE, True, f"bush_{i}")
        for i in range(1160)
    ]
    blob_1160 = pack_bvo1("mp_brecourt", mid_obbs, source_ff_tag=0xABCDEF01)
    hdr_1160, out_1160 = unpack_bvo1(blob_1160, expected_map="mp_brecourt")
    assert hdr_1160["count"] == 1160 and len(out_1160) == 1160
    high_curtains = [
        make_obb_record((float(i * 10), 0.0, 520.0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (60.0, 1.5, 60.0), KIND_OPAQUE_BLINDS, False, f"high_{i}")
        for i in range(BVO1_MAX_OBBS)
    ]
    ground_blind = make_obb_record((0.0, 0.0, 60.0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (12.0, 1.5, 40.0), KIND_OPAQUE_BLINDS, False, "ground_blind")
    capped, n_drop = _cap_obbs_priority(high_curtains + [ground_blind], cap=BVO1_MAX_OBBS, playable_z_band=(-64.0, 320.0))
    assert len(capped) == BVO1_MAX_OBBS and n_drop == 1
    assert any(r["label"] == "ground_blind" for r in capped), "playable-Z priority failed to keep ground_blind over upper-story curtains"

    # Test 1: Multi-shrub cluster mesh splitting (3 separated 30-tri shrub cores with empty air between them)
    syn_v: List[Tuple[float, float, float]] = []
    syn_t: List[Tuple[int, int, int]] = []
    for cx0, cy0 in ((-80.0, -80.0), (90.0, 10.0), (-40.0, 95.0)):
        base = len(syn_v)
        # Connected 30-tri star/ring core around (cx0, cy0)
        syn_v.append((cx0, cy0, 40.0))
        for k in range(30):
            ang_k = (2.0 * math.pi * k) / 30.0
            syn_v.append((cx0 + 25.0 * math.cos(ang_k), cy0 + 25.0 * math.sin(ang_k), 5.0 + 70.0 * (k % 2)))
        for k in range(30):
            syn_t.append((base, base + 1 + k, base + 1 + ((k + 1) % 30)))
    sub_boxes = cluster_shrub_mesh_subboxes(syn_v, syn_t)
    assert len(sub_boxes) == 3, f"expected 3 shrub sub-boxes, got {len(sub_boxes)}"
    for _m, sh in sub_boxes:
        assert max(sh[0] * 2.0, sh[1] * 2.0) <= 60.0, f"shrub sub-box bloated: {sh}"

    # Test 2: Geometric >180 u cluster fallback splitter produces <=180 u segments
    wide_cluster = make_obb_record((0.0, 0.0, 60.0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (150.0, 60.0, 50.0), KIND_SEMI_OPAQUE_FOLIAGE, True, "shrubgroup")
    split_parts = split_shrub_cluster_obb(wide_cluster, max_span=SHRUB_CLUSTER_SPLIT_SPAN)
    assert len(split_parts) == 2, f"expected 2 split parts for 300x120 cluster, got {len(split_parts)}"
    for sp in split_parts:
        assert max(sp["half"][0] * 2.0, sp["half"][1] * 2.0) <= SHRUB_CLUSTER_SPLIT_SPAN + 1e-3

    # Test 3: DenseHedge (kind=1) 18 u walkable .bna inset (one-sided, two-sided, end-gate, full-walkable, untouched)
    hedge = make_obb_record((0.0, 0.0, 80.0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (90.0, 220.0, 80.0), KIND_DENSE_HEDGE, True, "hedge_1")
    # 3a. Walkable path overlapping +X side x in [40, 200], y in [-250, 250], z=0
    poly_pos = ((40.0, -250.0, 200.0, 250.0), 0.0, [(40.0, -250.0), (200.0, -250.0), (200.0, 250.0), (40.0, 250.0)])
    h_in1, st1 = inset_dense_hedge_from_walkable(hedge, [poly_pos], inset_u=18.0)
    assert st1 == "inset", f"expected inset, got {st1}"
    assert (h_in1["center"][0] + h_in1["half"][0]) <= 40.0 - 18.0 + 1e-3, f"+X edge not 18u clear: {h_in1}"
    assert abs((h_in1["center"][0] - h_in1["half"][0]) - (-90.0)) < 1e-3, f"-X edge moved unexpectedly: {h_in1}"
    # 3b. Parallel paths on BOTH sides leaving a narrow 14 u non-walkable gap x in [-7, +7] -> stays solid >=6u inside gap!
    poly_neg = ((-200.0, -250.0, -7.0, 250.0), 0.0, [(-200.0, -250.0), (-7.0, -250.0), (-7.0, 250.0), (-200.0, 250.0)])
    poly_pos2 = ((7.0, -250.0, 200.0, 250.0), 0.0, [(7.0, -250.0), (200.0, -250.0), (200.0, 250.0), (7.0, 250.0)])
    h_in2, st2 = inset_dense_hedge_from_walkable(hedge, [poly_neg, poly_pos2], inset_u=18.0)
    assert st2 == "inset" and (h_in2["kind_flags"] & 0xFF) == KIND_DENSE_HEDGE
    assert (h_in2["center"][0] - h_in2["half"][0]) >= -7.0 - 1e-3 and (h_in2["center"][0] + h_in2["half"][0]) <= 7.0 + 1e-3
    assert h_in2["half"][0] >= DENSE_HEDGE_MIN_CORE_HALF_U - 1e-3
    # 3c. Walkable gate cutting across +Y end y in [160, 260] -> +Y trimmed to <= 142, body intact!
    poly_gate = ((-120.0, 160.0, 120.0, 260.0), 0.0, [(-120.0, 160.0), (120.0, 160.0), (120.0, 260.0), (-120.0, 260.0)])
    h_in3, st3 = inset_dense_hedge_from_walkable(hedge, [poly_gate], inset_u=18.0)
    assert st3 == "inset" and (h_in3["center"][1] + h_in3["half"][1]) <= 160.0 - 18.0 + 1e-3
    assert abs((h_in3["center"][1] - h_in3["half"][1]) - (-220.0)) < 1e-3
    # 3d. Walkable floor covering entire hedge centerline -> downgraded to KIND_SEMI_OPAQUE_FOLIAGE (never a hard mirror)
    poly_all = ((-150.0, -250.0, 150.0, 250.0), 0.0, [(-150.0, -250.0), (150.0, -250.0), (150.0, 250.0), (-150.0, 250.0)])
    h_in4, st4 = inset_dense_hedge_from_walkable(hedge, [poly_all], inset_u=18.0)
    assert st4 == "downgraded_k2" and (h_in4["kind_flags"] & 0xFF) == KIND_SEMI_OPAQUE_FOLIAGE
    # 3e. Non-overlapping hedge and kind=2 bush remain untouched
    poly_far = ((300.0, -250.0, 500.0, 250.0), 0.0, [(300.0, -250.0), (500.0, -250.0), (500.0, 250.0), (300.0, 250.0)])
    h_in5, st5 = inset_dense_hedge_from_walkable(hedge, [poly_far], inset_u=18.0)
    assert st5 == "untouched" and h_in5 == hedge
    bush = make_obb_record((0.0, 0.0, 50.0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (40.0, 40.0, 40.0), KIND_SEMI_OPAQUE_FOLIAGE, True, "bush")
    b_in, st_b = inset_dense_hedge_from_walkable(bush, [poly_all], inset_u=18.0)
    assert st_b == "untouched" and b_in == bush

    print("extract_bvo1 --selftest: PASS (1536 cap + 1160 roundtrip, 6 refusals, L-corner/45-deg splits, shrub-cluster split, 18u DenseHedge walkable inset, invariants)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Extract Tier 2 visual-only BVO1 OBB sidecars from IW5 .ff fastfiles")
    ap.add_argument("mapname", nargs="?", help="IW5 map name (e.g. mp_highrise)")
    ap.add_argument("--ff", type=Path, default=None, help="Explicit .ff path (default: zoneinputs.find_zone)")
    ap.add_argument("--bna", type=Path, default=None, help="Optional paired .bna path for 18u DenseHedge walkable inset")
    ap.add_argument("--out", type=Path, default=None, help="Output .bvo1 file path")
    ap.add_argument("--inspect", action="store_true", help="Print detailed zero-content materials/smodels and extracted OBBs")
    ap.add_argument("--selftest", action="store_true", help="Run pure offline selftest (no .ff inflation)")
    args = ap.parse_args()

    if args.selftest:
        return run_selftest()
    if not args.mapname:
        ap.error("mapname required unless --selftest")

    obbs, meta = extract_map_bvo1(args.mapname, ff_path=args.ff, inspect=args.inspect, bna_path=args.bna)
    blob = pack_bvo1(args.mapname, obbs, source_ff_tag=meta["source_ff_tag"])
    hdr, _ = unpack_bvo1(blob, expected_map=args.mapname)

    print(
        f"{args.mapname}: {len(obbs)} OBBs ({len(blob)} bytes, fnv={hdr['payload_fnv1a']:08x}, "
        f"tag={hdr['source_ff_tag']:08x}) | bsp={meta['bsp_summary']} | smodels={meta['smodel_summary']} | "
        f"pairing={meta['smodel_pairing'][0]}/{meta['smodel_pairing'][1]} | "
        f"surfs_resolved={meta['resolved_surfaces']}/{meta['gfx']['surfaceCount']} | "
        f"skipped_skybox={meta['skipped_skybox']}"
    )

    if args.inspect:
        print(f"  playable_bounds: {meta['playable_bounds']}")
        print(f"  clipMap materials: {meta['clip_materials_total']} total, {len(meta['clip_materials_zero_contents'])} contentFlags==0")
        print(f"  zero-content BSP mats on surfaces: {meta['all_zero_content_bsp_mats']}")
        print(f"  zero-content smodels ({len(meta['all_zero_content_smodels'])}):")
        for nm, st in meta["all_zero_content_smodels"].items():
            if any(w in nm.lower() for w in ("hedge", "bush", "foliage", "blind", "tree", "shrub", "curtain", "plant")):
                print(f"    {nm}: n={st['placements']} drawn={st['drawn']}")
        print(f"  extracted OBBs ({len(obbs)}):")
        for i, r in enumerate(obbs):
            c = r["center"]
            h = r["half"]
            k = r["kind_flags"] & 0xFF
            src = "smodel" if (r["kind_flags"] & FLAG_IS_SMODEL) else "bsp"
            print(
                f"    [{i:2d}] {src:6s} kind={k} center=({c[0]:7.1f},{c[1]:7.1f},{c[2]:6.1f}) "
                f"size=({h[0]*2:5.1f}x{h[1]*2:5.1f}x{h[2]*2:5.1f}) {r.get('label', '')}"
            )

    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_bytes(blob)
        print(f"  wrote {args.out} ({len(blob)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
