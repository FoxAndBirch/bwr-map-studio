"""Pure-Capture ClipMap Surface, Glass, and Trigger Hazard Decoder (Zero External Dumps).

Decodes directly from captured .data.bin + .zones.bin (no brushes.jsonl.gz, no
navmeasure DUMP files required):
  1. SURF_MANTLE (0x2000000 | 0x4000000) vertical clipped face polygons
  2. SURF_LADDER (0x8) vertical/tilted clipped face polygons
  3. Unbreakable glass brush AABBs (contents & 0x10 and glassPieceIndex == 0)
  4. MapEnts trigger_hurt / radiation / minefield / underwater volumes (exact
     trigger hull+slab point test + conservative AABBs for BTZ Section 8)

All clipMap offsets are binary-verified against iw5mp.exe DB3
(tools/plugin/navmeasure_core.hpp kSpecs, tools/navbake/collision.py:141).
"""

from __future__ import annotations

import math
import re
import struct
import sys
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import pure_db3_world as pdw  # noqa: E402

DATA_VA = pdw.DATA_VA
CLIP_ROOT = pdw.CLIP_ROOT
MAPENTS_B_PTR = 0x01C91880

SURF_LADDER = 0x00000008
SURF_MANTLE_ON = 0x02000000
SURF_MANTLE_OVER = 0x04000000
SURF_MANTLE = SURF_MANTLE_ON | SURF_MANTLE_OVER
CONTENTS_GLASS = 0x00000010


class CaptureMemory:
    """Fast VA reader over captured .data.bin + .zones.bin records."""

    def __init__(self, cap: dict[str, Any]) -> None:
        self.data = cap["data"]
        self.data_lo = DATA_VA
        self.data_hi = DATA_VA + len(self.data)
        self.spans: list[tuple[int, int, bytes | bytearray]] = [
            (self.data_lo, self.data_hi, self.data),
        ]
        for r in cap["zones"]["records"]:
            rb = r["bytes"]
            if rb:
                self.spans.append((int(r["va"]), int(r["va"]) + len(rb), rb))

    def read(self, va: int, size: int) -> bytes | None:
        if size <= 0 or va <= 0:
            return b"" if size == 0 else None
        end = va + size
        for lo, hi, buf in self.spans:
            if lo <= va and end <= hi:
                off = va - lo
                return bytes(buf[off : off + size])
        return None

    def u16(self, va: int) -> int:
        b = self.read(va, 2)
        return struct.unpack_from("<H", b, 0)[0] if b else 0

    def u32(self, va: int) -> int:
        b = self.read(va, 4)
        return struct.unpack_from("<I", b, 0)[0] if b else 0

    def cstr(self, va: int, cap_len: int = 128) -> str:
        if va <= 0:
            return ""
        for lo, hi, buf in self.spans:
            if lo <= va < hi:
                off = va - lo
                chunk = bytes(buf[off : min(hi - lo, off + cap_len)])
                return chunk.split(b"\x00", 1)[0].decode("latin1", errors="replace")
        return ""


def _clip_plane_polygon(
    plane_n: np.ndarray,
    plane_d: float,
    halfspaces: list[tuple[np.ndarray, float]],
    skip_idx: int,
    extent: float = 32768.0,
) -> np.ndarray | None:
    """Exact 3D Sutherland-Hodgman polygon on plane (n.p = d) clipped by brush half-spaces."""
    n = plane_n / max(1e-9, float(np.linalg.norm(plane_n)))
    up = np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = np.cross(up, n)
    un = float(np.linalg.norm(u))
    if un < 1e-9:
        return None
    u /= un
    v = np.cross(n, u)
    p0 = n * plane_d

    poly = [
        p0 - u * extent - v * extent,
        p0 + u * extent - v * extent,
        p0 + u * extent + v * extent,
        p0 - u * extent + v * extent,
    ]

    EPS = 1e-3
    for idx, (hn, hd) in enumerate(halfspaces):
        if idx == skip_idx:
            continue
        if len(poly) < 3:
            return None
        dists = [float(np.dot(hn, pt) - hd) for pt in poly]
        if all(di <= EPS for di in dists):
            continue
        if all(di > EPS for di in dists):
            return None
        out: list[np.ndarray] = []
        m = len(poly)
        for i in range(m):
            a, da = poly[i], dists[i]
            b, db = poly[(i + 1) % m], dists[(i + 1) % m]
            if da <= EPS:
                out.append(a)
                if db > EPS:
                    t = da / (da - db)
                    out.append(a + t * (b - a))
            elif db <= EPS:
                t = da / (da - db)
                out.append(a + t * (b - a))
        poly = out

    if len(poly) < 3:
        return None
    return np.asarray(poly, dtype=np.float64)


def decode_clipmap_surfaces(cap: dict[str, Any]) -> dict[str, Any]:
    """Decode SURF_MANTLE faces, SURF_LADDER faces, and unbreakable glass AABBs from capture."""
    mem = CaptureMemory(cap)

    num_mats = mem.u32(CLIP_ROOT + 0x10)
    mats_ptr = mem.u32(CLIP_ROOT + 0x14)
    num_brushes = mem.u16(CLIP_ROOT + 0x38)
    brushes_ptr = mem.u32(CLIP_ROOT + 0x3C)
    bounds_ptr = mem.u32(CLIP_ROOT + 0x40)
    contents_ptr = mem.u32(CLIP_ROOT + 0x44)

    mat_flags: list[int] = []
    if num_mats and mats_ptr:
        mraw = mem.read(mats_ptr, num_mats * 12)
        if mraw:
            for i in range(num_mats):
                _np, sflags, _cflags = struct.unpack_from("<III", mraw, i * 12)
                mat_flags.append(sflags)

    b_raw = mem.read(brushes_ptr, num_brushes * 36) if (num_brushes and brushes_ptr) else None
    bd_raw = mem.read(bounds_ptr, num_brushes * 24) if (num_brushes and bounds_ptr) else None
    ct_raw = mem.read(contents_ptr, num_brushes * 4) if (num_brushes and contents_ptr) else None
    if not (b_raw and bd_raw and ct_raw):
        return {
            "mantle_faces": [],
            "ladder_faces": [],
            "glass_aabbs": [],
            "unbreakable_glass_aabbs": [],
            "brush_count": 0,
            "material_count": len(mat_flags),
        }

    mantle_faces: list[dict[str, Any]] = []
    ladder_faces: list[dict[str, Any]] = []
    all_glass: list[tuple[float, float, float, float, float, float]] = []
    unbreakable_glass: list[tuple[float, float, float, float, float, float]] = []

    def _sflags(mid: int) -> int:
        return mat_flags[mid] if 0 <= mid < len(mat_flags) else 0

    for bid in range(num_brushes):
        cont = struct.unpack_from("<I", ct_raw, bid * 4)[0]
        numsides, glass_piece, sides_ptr = struct.unpack_from("<HHI", b_raw, bid * 36)
        mx, my, mz, hx, hy, hz = struct.unpack_from("<6f", bd_raw, bid * 24)
        lo = (mx - hx, my - hy, mz - hz)
        hi = (mx + hx, my + hy, mz + hz)

        if (cont & CONTENTS_GLASS) != 0:
            aabb_g = (lo[0], lo[1], lo[2], hi[0], hi[1], hi[2])
            all_glass.append(aabb_g)
            if glass_piece == 0:
                unbreakable_glass.append(aabb_g)

        # Read 6 axial material indices: b*36 + 12 + 2*axis + 6*sign (sign 0=min, 1=max)
        axial_mats = [
            struct.unpack_from("<H", b_raw, bid * 36 + 12 + 2 * ax + 6 * sg)[0]
            for sg in (0, 1)
            for ax in (0, 1, 2)
        ]
        # Order: (-x, -y, -z, +x, +y, +z) matching plane_idx 0..5
        axial_flags = [_sflags(m) for m in axial_mats]

        side_flags: list[int] = []
        side_planes: list[tuple[np.ndarray, float]] = []
        if numsides > 0 and sides_ptr:
            sraw = mem.read(sides_ptr, numsides * 8)
            if sraw:
                # Fast pre-check before reading plane pointers
                any_special_side = False
                side_mids = []
                side_pptrs = []
                for si in range(numsides):
                    pptr, mid = struct.unpack_from("<IH", sraw, si * 8)
                    sf = _sflags(mid)
                    side_mids.append(sf)
                    side_pptrs.append(pptr)
                    if sf & (SURF_LADDER | SURF_MANTLE):
                        any_special_side = True
                any_special_axial = any(sf & (SURF_LADDER | SURF_MANTLE) for sf in axial_flags)
                if not any_special_axial and not any_special_side:
                    continue
                for pptr, sf in zip(side_pptrs, side_mids):
                    praw = mem.read(pptr, 16)
                    if not praw:
                        continue
                    nx, ny, nz, pd = struct.unpack_from("<4f", praw, 0)
                    side_planes.append((np.array([nx, ny, nz], dtype=np.float64), float(pd)))
                    side_flags.append(sf)
            else:
                if not any(sf & (SURF_LADDER | SURF_MANTLE) for sf in axial_flags):
                    continue
        else:
            if not any(sf & (SURF_LADDER | SURF_MANTLE) for sf in axial_flags):
                continue

        # Full brush half-space representation (n . p <= d)
        halfspaces: list[tuple[np.ndarray, float]] = [
            (np.array([-1.0, 0.0, 0.0]), -lo[0]),
            (np.array([0.0, -1.0, 0.0]), -lo[1]),
            (np.array([0.0, 0.0, -1.0]), -lo[2]),
            (np.array([1.0, 0.0, 0.0]), hi[0]),
            (np.array([0.0, 1.0, 0.0]), hi[1]),
            (np.array([0.0, 0.0, 1.0]), hi[2]),
        ] + side_planes
        all_flags = axial_flags + side_flags

        for pl_idx, ((pn, pd), sf) in enumerate(zip(halfspaces, all_flags)):
            is_lad = bool(sf & SURF_LADDER)
            is_man = bool(sf & SURF_MANTLE)
            if not (is_lad or is_man):
                continue
            nxy = float(math.hypot(float(pn[0]), float(pn[1])))
            if nxy < 1e-4 or abs(float(pn[2])) > 0.30:
                continue
            verts = _clip_plane_polygon(pn, pd, halfspaces, pl_idx)
            if verts is None or len(verts) < 3:
                continue

            nh = np.array([float(pn[0]) / nxy, float(pn[1]) / nxy], dtype=np.float64)
            t = np.array([-nh[1], nh[0]], dtype=np.float64)
            zmin = float(verts[:, 2].min())
            zmax = float(verts[:, 2].max())
            if zmax - zmin < 4.0:
                continue
            along = verts[:, :2] @ t
            width = float(along.max() - along.min())
            if width < 2.0:
                continue

            zm = 0.5 * (zmin + zmax)
            c_raw = verts[:, :2].mean(axis=0)
            # Project onto the plane at z = zm and center along tangent t
            c_plane = c_raw + nh * ((pd - float(pn[2]) * zm - float(np.dot(pn[:2], c_raw))) / nxy)
            rel_along = (verts[:, :2] - c_plane) @ t
            c_mid = c_plane + t * (0.5 * float(rel_along.min() + rel_along.max()))
            half_w = 0.5 * float(rel_along.max() - rel_along.min())

            if is_man:
                mantle_faces.append({
                    "brush": bid,
                    "plane": pl_idx,
                    "flags": int(sf),
                    "normal": nh,
                    "vertices": verts,
                    "centre": c_mid,
                    "half_width": half_w,
                    "zmin": zmin,
                    "zmax": zmax,
                })
            if is_lad:
                ladder_faces.append({
                    "brush": bid,
                    "plane": pl_idx,
                    "normal": nh,
                    "centre": c_mid,
                    "zmid": zm,
                    "lean": float(-pn[2] / nxy),
                    "half_width": half_w,
                    "z": (zmin, zmax),
                    "vertices": verts,
                })

    return {
        "mantle_faces": mantle_faces,
        "ladder_faces": ladder_faces,
        "glass_aabbs": all_glass,
        "unbreakable_glass_aabbs": unbreakable_glass,
        "brush_count": num_brushes,
        "material_count": len(mat_flags),
    }


_ENTITY_NUM_KEYS = {
    "1668": "classname",
    "1669": "origin",
    "1670": "model",
    "1673": "targetname",
    "1676": "dmg",
    "1677": "angles",
}


def _parse_entity_string(text: str) -> list[dict[str, str]]:
    out: list[dict[str, str]] = []
    cur: dict[str, str] | None = None
    kv_re = re.compile(r'"?([^"\s]+)"?\s+"([^"]*)"')
    for raw in text.splitlines():
        ln = raw.strip()
        if ln == "{":
            cur = {}
        elif ln == "}":
            if cur is not None:
                out.append(cur)
                cur = None
        elif cur is not None:
            m = kv_re.match(ln)
            if m:
                k = m.group(1)
                cur[_ENTITY_NUM_KEYS.get(k, k).lower()] = m.group(2)
    return out


class CaptureHazardEvaluator:
    """Zero-history trigger_hurt / radiation / minefield / kill-plane evaluator from capture.

    Tests bodies against each trigger hull using exact IW5 DB3 capsule + slab math
    (0x4f7520 -> 0x543290 -> 0x542e40, matching tools/plugin/navmeasure_triggers.py):
      - Standing body box (-15,-15,0)..(15,15,70) -> capsule r=15, half_z=35, h=20, mid_z=z+35
      - Hull touched iff strictly:
          |c_i - mid_i| < half_i + bh_i  for i in (x, y, z)
          AND for every slab (dir, sm, sh):
          |dir . c - sm| < sh + r + |dir.z| * h
    """

    def __init__(
        self,
        hurt_aabbs: list[dict[str, Any]],
        kill_plane_z: float,
        hurt_hulls: list[dict[str, Any]] | None = None,
    ) -> None:
        self.hurt_aabbs = [
            {"mins": list(h["mins"]), "maxs": list(h["maxs"]), "flags_dmg": int(h.get("flags_dmg", 100))}
            for h in hurt_aabbs
        ]
        self.kill_plane_z = float(kill_plane_z)
        # Pre-unpack flat tuples: (ox, oy, oz, mx, my, mz, hx, hy, hz, slabs)
        # where slabs is a tuple of (dx, dy, dz, sm, sh).
        self._hulls: list[
            tuple[float, float, float, float, float, float, float, float, float, tuple[tuple[float, float, float, float, float], ...]]
        ] = []
        src_hulls = hurt_hulls if hurt_hulls is not None else hurt_aabbs
        for h in src_hulls:
            if "mid" in h and "half" in h:
                orig = h.get("origin", (0.0, 0.0, 0.0))
                mid = h["mid"]
                half = h["half"]
                slabs = tuple(
                    (float(s[0]), float(s[1]), float(s[2]), float(s[3]), float(s[4]))
                    for s in h.get("slabs", ())
                )
                self._hulls.append(
                    (
                        float(orig[0]), float(orig[1]), float(orig[2]),
                        float(mid[0]), float(mid[1]), float(mid[2]),
                        float(half[0]), float(half[1]), float(half[2]),
                        slabs,
                    )
                )
            else:
                mn, mx = h["mins"], h["maxs"]
                self._hulls.append(
                    (
                        0.0, 0.0, 0.0,
                        0.5 * (float(mn[0]) + float(mx[0])),
                        0.5 * (float(mn[1]) + float(mx[1])),
                        0.5 * (float(mn[2]) + float(mx[2])),
                        0.5 * (float(mx[0]) - float(mn[0])),
                        0.5 * (float(mx[1]) - float(mn[1])),
                        0.5 * (float(mx[2]) - float(mn[2])),
                        (),
                    )
                )

    def is_safe_point(self, pt: tuple[float, float, float] | list[float], stance_bits: int = 0) -> bool:
        x, y, z = float(pt[0]), float(pt[1]), float(pt[2])
        if z < self.kill_plane_z:
            return False
        r = 15.0
        sb = int(stance_bits)
        if sb & 0x8:  # PRONE: 0..30
            bh_z, h = 15.0, 0.0
        elif sb & 0x4:  # CROUCH: 0..50
            bh_z, h = 25.0, 10.0
        else:  # STAND: 0..70
            bh_z, h = 35.0, 20.0
        bmid_z = z + bh_z
        for ox, oy, oz, mx, my, mz, hx, hy, hz, slabs in self._hulls:
            cx = x - ox
            if abs(cx - mx) >= hx + r:
                continue
            cy = y - oy
            if abs(cy - my) >= hy + r:
                continue
            cz = bmid_z - oz
            if abs(cz - mz) >= hz + bh_z:
                continue
            if not slabs:
                return False
            for dx, dy, dz, sm, sh in slabs:
                if abs(dx * cx + dy * cy + dz * cz - sm) >= sh + r + abs(dz) * h:
                    break
            else:
                return False
        return True

    def btz_hazard_aabbs(self) -> list[dict[str, Any]] | None:
        return list(self.hurt_aabbs) if self.hurt_aabbs else None


def decode_capture_hazards(cap: dict[str, Any], min_floor_z: float) -> CaptureHazardEvaluator:
    """Decode MapEnts trigger_hurt / radiation / minefield hulls + slabs directly from capture."""
    mem = CaptureMemory(cap)
    me_a = mem.u32(CLIP_ROOT + 0x98)
    me_b = mem.u32(MAPENTS_B_PTR)

    ent_str = ""
    if me_a:
        ep_va = mem.u32(me_a + 0x04)
        ep_len = mem.u32(me_a + 0x08)
        if ep_va and 0 < ep_len < 16 * 1024 * 1024:
            raw = mem.read(ep_va, ep_len)
            if raw:
                ent_str = raw.split(b"\x00", 1)[0].decode("latin1", errors="replace")

    if not ent_str:
        return CaptureHazardEvaluator([], min_floor_z - 512.0)

    def _read_trig_set(
        base: int,
    ) -> tuple[
        list[tuple[int, int]],
        list[tuple[float, float, float, float, float, float, tuple[tuple[float, float, float, float, float], ...]]],
    ]:
        if not base:
            return [], []
        nm, pm = mem.u32(base + 0x0C), mem.u32(base + 0x10)
        nh, ph = mem.u32(base + 0x14), mem.u32(base + 0x18)
        ns, ps = mem.u32(base + 0x1C), mem.u32(base + 0x20)
        models: list[tuple[int, int]] = []
        slabs: list[tuple[float, float, float, float, float]] = []
        hulls: list[tuple[float, float, float, float, float, float, tuple[tuple[float, float, float, float, float], ...]]] = []
        if nm and pm:
            mr = mem.read(pm, nm * 8)
            if mr:
                for i in range(nm):
                    # IW5 TriggerModel (8B): {u32 contents, u16 hullCount, u16 firstHull}
                    _c, hc, fh = struct.unpack_from("<IHH", mr, i * 8)
                    models.append((fh, hc))
        if ns and ps:
            sr = mem.read(ps, ns * 20)
            if sr:
                for i in range(ns):
                    # IW5 TriggerSlab (20B): {vec3 dir, float midPoint, float halfSize}
                    dx, dy, dz, sm, sh = struct.unpack_from("<5f", sr, i * 20)
                    slabs.append((float(dx), float(dy), float(dz), float(sm), float(sh)))
        if nh and ph:
            hr = mem.read(ph, nh * 32)
            if hr:
                for i in range(nh):
                    # IW5 TriggerHull (32B): {vec3 mid, vec3 half, u32 contents, u16 slabCount, u16 firstSlab}
                    mx, my, mz, hx, hy, hz, _cont, sc, fs = struct.unpack_from("<6fIHH", hr, i * 32)
                    if sc > 0 and fs + sc <= len(slabs):
                        hslabs = tuple(slabs[fs : fs + sc])
                    else:
                        hslabs = ()
                    hulls.append((float(mx), float(my), float(mz), float(hx), float(hy), float(hz), hslabs))
        return models, hulls

    models_a, hulls_a = _read_trig_set(me_a)
    models_b, hulls_b = _read_trig_set(me_b)

    # CoD4 / ported usermaps often bind trigger_hurt entities to inline brush cmodels ("*N")
    # instead of IW5 MapTriggers ("?N"). Read clipMap_t::cmodels (+0x90 count, +0x94 ptr, 72 B stride).
    n_cmodels = mem.u32(CLIP_ROOT + 0x90)
    p_cmodels = mem.u32(CLIP_ROOT + 0x94)
    cmodel_boxes: list[tuple[float, float, float, float, float, float]] = []
    if n_cmodels and p_cmodels and n_cmodels < 65536:
        cm_raw = mem.read(p_cmodels, n_cmodels * 72)
        if cm_raw:
            for i in range(n_cmodels):
                mx, my, mz, hx, hy, hz = struct.unpack_from("<6f", cm_raw, i * 72)
                # IW5 cmodel bounds grow brush bounds by 1.0 u on every face (inline_fit.py).
                cmodel_boxes.append(
                    (
                        float(mx),
                        float(my),
                        float(mz),
                        max(0.0, float(hx) - 1.0),
                        max(0.0, float(hy) - 1.0),
                        max(0.0, float(hz) - 1.0),
                    )
                )

    hurt_aabbs: list[dict[str, Any]] = []
    hurt_hulls: list[dict[str, Any]] = []
    for ent in _parse_entity_string(ent_str):
        cls = ent.get("classname", "").lower()
        tname = ent.get("targetname", "").lower()
        is_hurt = (
            cls == "trigger_hurt"
            or "radiation" in cls
            or "minefield" in cls
            or "radiation" in tname
            or "minefield" in tname
        )
        if not is_hurt:
            continue
        dmg = int(float(ent.get("dmg", "100") or "100"))
        if cls == "trigger_hurt" and dmg <= 0:
            continue
        mdl = ent.get("model", "")
        if mdl.startswith("?"):
            try:
                idx = int(mdl[1:])
            except ValueError:
                continue
            if idx < len(models_a):
                fh, hc = models_a[idx]
                hlist = hulls_a[fh : fh + hc]
            elif idx - len(models_a) < len(models_b):
                fh, hc = models_b[idx - len(models_a)]
                hlist = hulls_b[fh : fh + hc]
            else:
                continue
        elif mdl.startswith("*"):
            try:
                idx = int(mdl[1:])
            except ValueError:
                continue
            if 0 < idx < len(cmodel_boxes):
                mx, my, mz, hx, hy, hz = cmodel_boxes[idx]
                hlist = [(mx, my, mz, hx, hy, hz, ())]
            else:
                continue
        else:
            continue
        if not hlist:
            continue
        orig = (0.0, 0.0, 0.0)
        if "origin" in ent:
            parts = ent["origin"].split()
            if len(parts) == 3:
                orig = (float(parts[0]), float(parts[1]), float(parts[2]))
        # Rotated triggers go through IW5 0x542ef0 (not axis-aligned); conservatively fall back
        # to AABB-only rather than applying unrotated local slabs.
        is_rotated = False
        if "angle" in ent:
            try:
                is_rotated = float(ent["angle"]) != 0.0
            except ValueError:
                is_rotated = True
        if not is_rotated and "angles" in ent:
            try:
                is_rotated = any(float(v) != 0.0 for v in ent["angles"].split())
            except ValueError:
                is_rotated = True
        flags_dmg = min(0xFFFF, max(1, dmg))
        # Emit each convex trigger hull individually (never union a hollow out-of-bounds ring
        # into one giant enclosing AABB that swallows the entire playable map, e.g. mp_afghan).
        for mx, my, mz, hx, hy, hz, hslabs in hlist:
            if is_rotated and mdl.startswith("*"):
                r_xy = math.hypot(hx, hy)
                hx, hy = r_xy, r_xy
            mn = [orig[0] + mx - hx, orig[1] + my - hy, orig[2] + mz - hz]
            mxp = [orig[0] + mx + hx, orig[1] + my + hy, orig[2] + mz + hz]
            hurt_aabbs.append({"mins": mn, "maxs": mxp, "flags_dmg": flags_dmg})
            hurt_hulls.append(
                {
                    "origin": orig,
                    "mid": (mx, my, mz),
                    "half": (hx, hy, hz),
                    "slabs": () if is_rotated else hslabs,
                    "flags_dmg": flags_dmg,
                }
            )

    return CaptureHazardEvaluator(hurt_aabbs, min_floor_z - 512.0, hurt_hulls=hurt_hulls)


def selftest() -> int:
    """Fast offline KG/KB selftest for exact IW5 trigger hull + slab evaluation."""
    # 1. Estate ?28 exact diagonal wire slab: huge 908x768 AABB, thin 10.44u diagonal wire
    estate_h = [
        {
            "origin": (250.0, 1664.0, 56.0),
            "mid": (0.0, 0.0, 0.0),
            "half": (454.0, 384.0, 8.0),
            "slabs": ((-0.6525, 0.7578, 0.0, 0.0, 5.22),),
            "flags_dmg": 10000,
        }
    ]
    estate_aabb = [{"mins": [-204.0, 1280.0, 48.0], "maxs": [704.0, 2048.0, 64.0], "flags_dmg": 10000}]
    ev = CaptureHazardEvaluator(estate_aabb, kill_plane_z=-500.0, hurt_hulls=estate_h)
    # KG: safe ground inside AABB far off the diagonal (dist along normal ~ 282u >> 20.22u)
    assert ev.is_safe_point((450.0, 1464.0, 21.0)), "KG: safe corner inside diagonal AABB must NOT be rejected"
    # KB: directly on the diagonal wire (dist = 0 < 20.22u)
    assert not ev.is_safe_point((250.0, 1664.0, 21.0)), "KB: point on diagonal wire must be rejected"
    # Exact slab normal boundary: sh + r = 5.22 + 15.0 = 20.22u
    nx, ny = -0.6525, 0.7578
    assert not ev.is_safe_point((250.0 + 20.0 * nx, 1664.0 + 20.0 * ny, 21.0)), "KB: 20.0u < 20.22u must touch slab"
    assert ev.is_safe_point((250.0 + 20.5 * nx, 1664.0 + 20.5 * ny, 21.0)), "KG: 20.5u > 20.22u must clear slab"
    # BTZ Section 8 AABBs still clean 3-key dicts
    btz = ev.btz_hazard_aabbs()
    assert btz == estate_aabb, f"btz_hazard_aabbs mismatch: {btz}"

    # 2. Vertical slab: margin r + |dir.z|*h = 15 + 20 = 35u -> |z+35| < 45 -> z < 10 strict
    ev_v = CaptureHazardEvaluator(
        [{"mins": [-100.0, -100.0, -100.0], "maxs": [100.0, 100.0, 100.0], "flags_dmg": 100}],
        kill_plane_z=-500.0,
        hurt_hulls=[
            {
                "origin": (0.0, 0.0, 0.0),
                "mid": (0.0, 0.0, 0.0),
                "half": (100.0, 100.0, 100.0),
                "slabs": ((0.0, 0.0, 1.0, 0.0, 10.0),),
            }
        ],
    )
    assert not ev_v.is_safe_point((0.0, 0.0, 9.99)), "KB: z=9.99 must touch vertical slab (c.z=44.99 < 45)"
    assert ev_v.is_safe_point((0.0, 0.0, 10.0)), "KG: z=10.0 exact boundary must clear (strict <)"

    # 3. Backwards-compatible plain AABB constructor + strict top-face boundary
    ev_box = CaptureHazardEvaluator(
        [{"mins": [-100.0, -100.0, -450.0], "maxs": [100.0, 100.0, -350.0], "flags_dmg": 100}],
        kill_plane_z=-1000.0,
    )
    assert ev_box.is_safe_point((0.0, 0.0, -350.0)), "KG: standing on exact top face does not touch (0x46df90)"
    assert not ev_box.is_safe_point((0.0, 0.0, -350.01)), "KB: 0.01u inside top face touches"
    assert not ev_box.is_safe_point((0.0, 0.0, -1001.0)), "KB: below kill_plane_z rejected"

    # 4. Synthetic CaptureMemory binary round-trip of MapEnts + MapTriggers (+0x0C..+0x20) + numeric keys
    z_base = 0x30000000
    buf = bytearray(0x400)
    ent_bytes = b'{\n1668 "trigger_hurt"\n1669 "250 1664 56"\n1670 "?0"\n1676 "10000"\n}\n\x00'
    me_off, ent_off, mdl_off, hull_off, slab_off = 0x00, 0x40, 0x100, 0x120, 0x160
    buf[ent_off : ent_off + len(ent_bytes)] = ent_bytes
    struct.pack_into("<IHH", buf, mdl_off, 1, 1, 0)  # contents=1, hullCount=1, firstHull=0
    struct.pack_into("<6fIHH", buf, hull_off, 0.0, 0.0, 0.0, 454.0, 384.0, 8.0, 1, 1, 0)  # slabCount=1, firstSlab=0
    struct.pack_into("<5f", buf, slab_off, -0.6525, 0.7578, 0.0, 0.0, 5.22)
    struct.pack_into(
        "<9I",
        buf,
        me_off,
        0,
        z_base + ent_off,
        len(ent_bytes),
        1,
        z_base + mdl_off,
        1,
        z_base + hull_off,
        1,
        z_base + slab_off,
    )
    data_len = max(CLIP_ROOT + 0xA0, MAPENTS_B_PTR + 4) - DATA_VA
    data = bytearray(data_len)
    struct.pack_into("<I", data, (CLIP_ROOT + 0x98) - DATA_VA, z_base + me_off)
    syn_cap = {"data": bytes(data), "zones": {"records": [{"va": z_base, "bytes": bytes(buf)}]}}
    ev_cap = decode_capture_hazards(syn_cap, min_floor_z=0.0)
    assert len(ev_cap.hurt_aabbs) == 1 and len(ev_cap._hulls) == 1 and len(ev_cap._hulls[0][9]) == 1
    assert ev_cap.is_safe_point((450.0, 1464.0, 21.0)), "KG: binary-decoded diagonal slab keeps safe corner"
    assert not ev_cap.is_safe_point((250.0, 1664.0, 21.0)), "KB: binary-decoded diagonal slab blocks wire center"

    # 5. Synthetic CaptureMemory binary round-trip of CoD4 inline cmodel ("*1") trigger_hurt
    buf2 = bytearray(0x400)
    ent2 = b'{\n"classname" "trigger_hurt"\n"origin" "100 200 -40"\n"model" "*1"\n"dmg" "10000"\n}\n\x00'
    cm_off = 0x100
    buf2[ent_off : ent_off + len(ent2)] = ent2
    # cmodel[1]: mid=(0,0,0), half=(51,51,33) -> minus 1u pad = (50,50,32), world z=[-72,-8]
    struct.pack_into("<6f", buf2, cm_off + 72, 0.0, 0.0, 0.0, 51.0, 51.0, 33.0)
    struct.pack_into("<9I", buf2, me_off, 0, z_base + ent_off, len(ent2), 0, 0, 0, 0, 0, 0)
    data2 = bytearray(data_len)
    struct.pack_into("<I", data2, (CLIP_ROOT + 0x90) - DATA_VA, 2)
    struct.pack_into("<I", data2, (CLIP_ROOT + 0x94) - DATA_VA, z_base + cm_off)
    struct.pack_into("<I", data2, (CLIP_ROOT + 0x98) - DATA_VA, z_base + me_off)
    ev_cm = decode_capture_hazards({"data": bytes(data2), "zones": {"records": [{"va": z_base, "bytes": bytes(buf2)}]}}, min_floor_z=-500.0)
    assert len(ev_cm.hurt_aabbs) == 1 and ev_cm.hurt_aabbs[0]["mins"] == [50.0, 150.0, -72.0] and ev_cm.hurt_aabbs[0]["maxs"] == [150.0, 250.0, -8.0]
    assert not ev_cm.is_safe_point((100.0, 200.0, -40.0)), "KB: *1 cmodel trigger_hurt center must be rejected"
    assert ev_cm.is_safe_point((100.0, 200.0, -8.0)), "KG: standing on exact top face of *1 cmodel trigger_hurt clears"

    print("surface_decode selftest PASS: Estate diagonal slab KG/KB, vertical slab margin, strict AABB, binary MapTriggers + *N cmodel decode OK")
    return 0


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest())
    ap.print_help()
