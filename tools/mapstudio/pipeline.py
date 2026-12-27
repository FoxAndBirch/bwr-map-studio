"""Unified Zero-History, 100% Unicorn-Free Bare-Map Pipeline for BWR Map Studio (Stage 2.1).

Runs end-to-end on plain Python 3.14 (ZERO unicorn / uchost / f5 imports, ZERO
external lab history/dumps/floors-v7/scanned-nav/f1237, ZERO AFFINITY_MASK):

  Capture (.data/.zones/.weap/.tpl) + <map>.ff (+ optional botnav_overrides.json)
    -> surface_decode.py     (SURF_MANTLE, SURF_LADDER, unbreakable glass, trigger_hurt)
    -> bare_floor.py         (fast 4-ring super-wavefront 8u BNAV v2/v3 floor)
    -> layer1_bake.py        (s1host.exe live Pmove drops, mantles, ladders)
    -> areafile.py           (<map>.bna v4, frozen base areas/portals/cells)
    -> bnm1.py               (<map>.bnm1 bound motion sidecar)
    -> extract_bvo1.py       (<map>.bvo1 visual-only OBBs, w/ extra_foliage_keywords)
    -> bake_btz.py           (<map>.btz tactical zones + cached visibility rays)
    -> bake_btc1.py          (<map>.btc1 v2 tactical cover/off-angles/vantages)
    -> bake_sky.py           (<map>.bsk1 v1 sky visibility domes)
    -> preview_2d.json       (Wave 3 2D Z-slice canvas inspector data)
    -> readiness.json        (spawn connectivity, floating/isolated warnings, timings)
    -> repack_cache.npz      (< 5 MB offline repack cache for 2s/8s overrides.py)
"""

from __future__ import annotations

import argparse
import base64
import collections
import hashlib
import json
import math
import os
import re
import struct
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path[:0] = [
    str(HERE),
    str(REPO / "tools"),
    str(REPO / "tools" / "enginehost"),
    str(REPO / "tools" / "plugin"),
    str(REPO / "tools" / "navbake"),
    str(REPO / "tools" / "navbake" / "poly"),
]

import bare_floor  # noqa: E402
import layer1_bake  # noqa: E402
import pure_db3_world as pdw  # noqa: E402
import pure_tracesvc  # noqa: E402
import surface_decode as sd  # noqa: E402


_PREVIEW_3D_CACHE_VER = 3

_GRAYBOX_SKIP_MAT_RE = re.compile(
    r"(sky|caulk|nodraw|trigger|decal|_dec($|_)|shadow|fog|fx_|portal|hint|skip|"
    r"clip|glass|window|wire|fence|leaf|foliage|water)",
    re.IGNORECASE,
)
_PROP_EXCLUDE_RE = re.compile(
    r"(^background_|^bg_|_vista|_distant|skybox|treefacade|treeline|_grp_|_group|"
    r"building|house|facade|apartment|tower|bridge|shipwreck|pont_|cliff|terrain|"
    r"mountain|horizon|powerline|streetlight|street_light|lamp_post|lightfluo|light_|"
    r"hanging_wire|wire|cable|rope|hose_|antenna|canopy|awning|"
    r"ashtray|book|bottle|paper|decal|cellphone|laptop|picture_frame|painting|"
    r"curtain|clock|plate_|cup_|mug_|vase|flower|grass|weed|fern|clover|moss|"
    r"ground_debris|rubble_chunk|road_debris|newsp_|trash_paper|beach_rock|boulder)",
    re.IGNORECASE,
)
_PROP_TREE_RE = re.compile(
    r"(^foliage_.*(tree|pine|palm|oak|birch|spruce|cypress|olive|poplar|willow|cedar)|"
    r"(^|_)(tree|pine|palm|oak|birch|spruce|cypress)(_|$))",
    re.IGNORECASE,
)
_PROP_FORCE_KEEP_RE = re.compile(
    r"(vehicle_|_vehicle|car_|truck|van_|bus|sedan|suv|pickup|jeep|hummer|suburban|"
    r"uaz|bm21|forklift|tractor|bulldozer|btr80|tank|locomotive|railcar|boxcar|"
    r"container|crate|dumpster|barrel|sandbag|fence|gate|hedge|bush|shrub|sign_)",
    re.IGNORECASE,
)
_ENT_BLOCK_RE = re.compile(rb"\{[^{}]+\}")
_ENT_KV_RE = re.compile(rb'(?:"([^"]+)"|(\d+))\s+"([^"]*)"')
_BOX_LOCAL_CORNERS = np.array(
    [
        [-1.0, -1.0, -1.0],
        [+1.0, -1.0, -1.0],
        [+1.0, +1.0, -1.0],
        [-1.0, +1.0, -1.0],
        [-1.0, -1.0, +1.0],
        [+1.0, -1.0, +1.0],
        [+1.0, +1.0, +1.0],
        [-1.0, +1.0, +1.0],
    ],
    dtype=np.float32,
)
_BOX_LOCAL_TRIS = np.array(
    [
        0, 2, 1, 0, 3, 2,  # -Z bottom
        4, 5, 6, 4, 6, 7,  # +Z top
        0, 1, 5, 0, 5, 4,  # -Y front
        2, 3, 7, 2, 7, 6,  # +Y back
        0, 4, 7, 0, 7, 3,  # -X left
        1, 2, 6, 1, 6, 5,  # +X right
    ],
    dtype=np.uint32,
)


def _angles_to_axis_rows(pitch_deg: float, yaw_deg: float, roll_deg: float) -> np.ndarray:
    """Return 3x3 axis rows (forward, left, up) matching IW5 AnglesToAxis."""
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)
    r = math.radians(roll_deg)
    sp, cp = math.sin(p), math.cos(p)
    sy, cy = math.sin(y), math.cos(y)
    sr, cr = math.sin(r), math.cos(r)
    fwd = (cp * cy, cp * sy, -sp)
    right = (-sr * sp * cy + cr * sy, -sr * sp * sy - cr * cy, -sr * cp)
    up = (cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp)
    return np.array([fwd, (-right[0], -right[1], -right[2]), up], dtype=np.float32)


def _encode_mesh_3d_payload(
    pos: np.ndarray,
    tri: np.ndarray,
    *,
    box_count: int | None = None,
) -> dict[str, Any]:
    pos32 = np.ascontiguousarray(pos, dtype="<f4").reshape(-1, 3)
    tri32 = np.ascontiguousarray(tri, dtype="<u4").reshape(-1)
    if len(pos32) == 0 or len(tri32) == 0:
        bmin = [0.0, 0.0, 0.0]
        bmax = [0.0, 0.0, 0.0]
    else:
        bmin = [round(float(v), 1) for v in pos32.min(axis=0)]
        bmax = [round(float(v), 1) for v in pos32.max(axis=0)]
    out: dict[str, Any] = {
        "format": "b64_f32_u32",
        "vertex_count": int(len(pos32)),
        "index_count": int(len(tri32)),
        "bounds_min": bmin,
        "bounds_max": bmax,
        "positions_b64": base64.b64encode(pos32.tobytes()).decode("ascii"),
        "indices_b64": base64.b64encode(tri32.tobytes()).decode("ascii"),
    }
    if box_count is not None:
        out["box_count"] = int(box_count)
    return out


def _extract_props_boxes_from_zone(
    zone: bytes,
    pa: dict[str, Any],
    gfx: dict[str, Any],
    dpvs: dict[str, Any],
    eb: Any,
    bounds: dict[str, float] | None,
) -> tuple[np.ndarray, np.ndarray, int]:
    """Extract solid static props & destructible vehicles (cars, trees, crates, fences) as oriented 3D boxes."""
    if bounds:
        lo = np.array(
            [
                float(bounds.get("xmin", -1e6)) - 220.0,
                float(bounds.get("ymin", -1e6)) - 220.0,
                float(bounds.get("zmin", -1e6)) - 48.0,
            ],
            dtype=np.float32,
        )
        hi = np.array(
            [
                float(bounds.get("xmax", 1e6)) + 220.0,
                float(bounds.get("ymax", 1e6)) + 220.0,
                float(bounds.get("zmax", 1e6)) + 220.0,
            ],
            dtype=np.float32,
        )
    else:
        lo = np.array([-1e6, -1e6, -1e6], dtype=np.float32)
        hi = np.array([1e6, 1e6, 1e6], dtype=np.float32)

    centers: list[list[float]] = []
    halfs: list[list[float]] = []
    axes_list: list[np.ndarray] = []

    models: dict[str, Any] = {}
    try:
        rows, models, _pairing = eb.extract_smodels_from_zone(zone, pa, gfx, dpvs)
    except Exception:
        rows = []

    for r in rows:
        mname = str(r.get("model") or "")
        if not mname or _PROP_EXCLUDE_RE.search(mname):
            continue
        inf = models.get(mname)
        if not inf:
            continue
        sc = float(r.get("scale", 1.0))
        if sc <= 0.0 or sc > 2.0:
            continue
        d = inf["drawn"]
        hx, hy, hz = float(d[3]) * sc, float(d[4]) * sc, float(d[5]) * sc
        sx, sy, sz = hx * 2.0, hy * 2.0, hz * 2.0
        ori = r["origin"]
        ax = np.asarray(r["axis"], dtype=np.float32)
        if ax.shape != (3, 3) or not np.all(np.isfinite(ax)):
            continue

        is_tree = bool(_PROP_TREE_RE.search(mname))
        if is_tree:
            # Render solid playable trees as crisp trunk columns instead of 400-800u canopy skyscrapers
            if int(inf.get("contents", 0)) == 0 or sz < 64.0 or max(sx, sy) > 900.0:
                continue
            trunk_r = max(8.0, min(18.0, min(sx, sy) * 0.06))
            trunk_hz = max(36.0, min(110.0, sz * 0.35))
            z_base = float(d[2] - d[5]) * sc
            mid_local = np.array([float(d[0]) * sc, float(d[1]) * sc, z_base + trunk_hz], dtype=np.float32)
            wc = np.asarray(ori, dtype=np.float32) + mid_local @ ax
            if not (np.all(wc >= lo) and np.all(wc <= hi)):
                continue
            centers.append([float(wc[0]), float(wc[1]), float(wc[2])])
            halfs.append([trunk_r, trunk_r, trunk_hz])
            axes_list.append(ax)
            continue

        force_keep = bool(_PROP_FORCE_KEEP_RE.search(mname))
        if int(inf.get("contents", 0)) == 0 and not force_keep:
            continue
        dims = sorted((sx, sy, sz))
        min_d, mid_d, max_d = dims[0], dims[1], dims[2]
        if max_d < 24.0 or sz < 16.0:
            continue
        # Reject oversized architectural / backdrop / massive rock boxes while keeping cars, trucks,
        # containers, crates, barrels, fences, gates, sandbags, bushes, and storefront signs.
        if max_d > 320.0 or mid_d > 150.0:
            continue
        if sz > 170.0 and min_d > 32.0:
            continue
        if sz > 240.0:
            continue
        mid_local = np.array([float(d[0]) * sc, float(d[1]) * sc, float(d[2]) * sc], dtype=np.float32)
        wc = np.asarray(ori, dtype=np.float32) + mid_local @ ax
        if not (np.all(wc >= lo) and np.all(wc <= hi)):
            continue
        centers.append([float(wc[0]), float(wc[1]), float(wc[2])])
        halfs.append([max(hx, 2.0), max(hy, 2.0), max(hz, 2.0)])
        axes_list.append(ax)

    # Also include MapEnts destructible vehicles & solid script_model props (cars/trucks/crates)
    try:
        ws_idx = zone.find(b'"worldspawn"')
        if ws_idx >= 0:
            ent_start = max(0, ws_idx - 64)
            ent_end = zone.find(b"\x00", ws_idx)
            if ent_end > ent_start:
                ents_txt = zone[ent_start:ent_end]
                for blk in _ENT_BLOCK_RE.findall(ents_txt):
                    kvs = {
                        (k1 or k2).decode("ascii", "ignore"): v.decode("ascii", "ignore")
                        for k1, k2, v in _ENT_KV_RE.findall(blk)
                    }
                    tname = (kvs.get("targetname") or "").lower()
                    mname = kvs.get("model") or kvs.get("1713") or ""
                    ori_s = kvs.get("origin") or kvs.get("1669") or ""
                    if not ori_s or not mname or mname.startswith("*"):
                        continue
                    is_dest_veh = "destructible_vehicle" in tname or "vehicle" in mname.lower()
                    if not is_dest_veh and (_PROP_EXCLUDE_RE.search(mname) or not _PROP_FORCE_KEEP_RE.search(mname)):
                        continue
                    parts_o = ori_s.split()
                    if len(parts_o) != 3:
                        continue
                    try:
                        ox, oy, oz = float(parts_o[0]), float(parts_o[1]), float(parts_o[2])
                    except ValueError:
                        continue
                    ang_s = kvs.get("angles") or kvs.get("1670") or "0 0 0"
                    aparts = ang_s.split()
                    try:
                        ap, ay, ar = (
                            (float(aparts[0]), float(aparts[1]), float(aparts[2]))
                            if len(aparts) == 3
                            else (0.0, 0.0, 0.0)
                        )
                    except ValueError:
                        ap, ay, ar = 0.0, 0.0, 0.0
                    try:
                        sc = float(kvs.get("modelscale") or 1.0)
                    except ValueError:
                        sc = 1.0
                    if sc <= 0.0 or sc > 2.0:
                        sc = 1.0
                    ax = _angles_to_axis_rows(ap, ay, ar)
                    inf = models.get(mname)
                    if inf is not None:
                        d = inf["drawn"]
                        mid_local = np.array([float(d[0]) * sc, float(d[1]) * sc, float(d[2]) * sc], dtype=np.float32)
                        hx, hy, hz = float(d[3]) * sc, float(d[4]) * sc, float(d[5]) * sc
                    elif is_dest_veh:
                        # Standard destructible car / SUV / pickup footprint when XModel lives in common_mp.ff
                        mid_local = np.array([0.0, 0.0, 30.0 * sc], dtype=np.float32)
                        hx, hy, hz = 92.0 * sc, 38.0 * sc, 30.0 * sc
                    else:
                        continue
                    dims_e = sorted((hx * 2.0, hy * 2.0, hz * 2.0))
                    if dims_e[2] < 24.0 or dims_e[2] > 320.0 or dims_e[1] > 150.0 or (hz * 2.0) > 200.0:
                        continue
                    wc = np.array([ox, oy, oz], dtype=np.float32) + mid_local @ ax
                    if not (np.all(wc >= lo) and np.all(wc <= hi)):
                        continue
                    centers.append([float(wc[0]), float(wc[1]), float(wc[2])])
                    halfs.append([max(hx, 2.0), max(hy, 2.0), max(hz, 2.0)])
                    axes_list.append(ax)
    except Exception:
        pass

    n_boxes = len(centers)
    if n_boxes == 0:
        return np.zeros((0, 3), dtype="<f4"), np.zeros((0,), dtype="<u4"), 0

    # Cap extreme prop counts cleanly by keeping largest volume props
    max_boxes = 4000
    if n_boxes > max_boxes:
        h_all = np.asarray(halfs, dtype=np.float32)
        vols = h_all[:, 0] * h_all[:, 1] * h_all[:, 2]
        sel = np.argsort(-vols)[:max_boxes]
        centers = [centers[int(i)] for i in sel]
        halfs = [halfs[int(i)] for i in sel]
        axes_list = [axes_list[int(i)] for i in sel]
        n_boxes = max_boxes

    c_arr = np.asarray(centers, dtype=np.float32)
    h_arr = np.asarray(halfs, dtype=np.float32)
    a_arr = np.stack(axes_list, axis=0).astype(np.float32)  # (N, 3, 3)
    # Vectorized corner generation: (N, 8, 3)
    local = _BOX_LOCAL_CORNERS[None, :, :] * h_arr[:, None, :]
    world_v = c_arr[:, None, :] + np.einsum("nkc,ncd->nkd", local, a_arr)
    pos = np.ascontiguousarray(world_v.reshape(-1, 3), dtype="<f4")
    offsets = (np.arange(n_boxes, dtype=np.uint32) * np.uint32(8))[:, None]
    tri = np.ascontiguousarray((_BOX_LOCAL_TRIS[None, :] + offsets).reshape(-1), dtype="<u4")
    return pos, tri, n_boxes


def load_or_build_preview_3d_mesh(
    mapname: str,
    ff_path: Path | None,
    *,
    bounds: dict[str, float] | None = None,
    cache_path: Path | None = None,
) -> tuple[dict[str, Any] | None, dict[str, Any] | None, bool]:
    """Load cached work/<map>/preview_3d.npz (v2) or extract graybox BSP + props meshes from <map>.ff.

    Returns (mesh_3d_or_none, props_mesh_or_none, was_cached). Never raises on unsupported/missing .ff.
    """
    ff_sig = ""
    if ff_path is not None and Path(ff_path).is_file():
        try:
            st = Path(ff_path).stat()
            ff_sig = f"{st.st_size}:{int(st.st_mtime)}"
        except OSError:
            ff_sig = ""

    if cache_path is not None and Path(cache_path).is_file():
        try:
            with np.load(cache_path, allow_pickle=False) as z:
                cver = int(z["cache_ver"].item()) if "cache_ver" in z else 1
                saved_sig = str(z["ff_sig"].item()) if "ff_sig" in z else ""
                if (
                    cver == _PREVIEW_3D_CACHE_VER
                    and (not ff_sig or not saved_sig or saved_sig == ff_sig)
                    and "positions" in z
                    and "indices" in z
                ):
                    pos = np.asarray(z["positions"], dtype="<f4")
                    tri = np.asarray(z["indices"], dtype="<u4")
                    mesh_3d = _encode_mesh_3d_payload(pos, tri) if (len(pos) > 0 and len(tri) >= 3) else None
                    props_mesh: dict[str, Any] | None = None
                    if "props_positions" in z and "props_indices" in z:
                        ppos = np.asarray(z["props_positions"], dtype="<f4")
                        ptri = np.asarray(z["props_indices"], dtype="<u4")
                        pbox = int(z["props_box_count"].item()) if "props_box_count" in z else (len(ppos) // 8)
                        if len(ppos) > 0 and len(ptri) >= 3:
                            props_mesh = _encode_mesh_3d_payload(ppos, ptri, box_count=pbox)
                    if mesh_3d is not None or props_mesh is not None:
                        return mesh_3d, props_mesh, True
        except Exception:
            pass

    if ff_path is None or not Path(ff_path).is_file():
        return None, None, False

    try:
        import extract_bvo1 as eb
        import iw5ff

        _info, zone = iw5ff.inflate(str(ff_path), verify=False)
        pa = iw5ff.parse_assets(zone)
        gfx = eb.parse_gfxworld_header(zone, mapname)
        dpvs = eb.locate_dpvs_tables(zone, gfx)
        v_off, i_off = eb.locate_world_geometry(zone, gfx, dpvs)
        try:
            surf_mats = eb.resolve_surface_materials(
                zone, pa, gfx, dpvs, idx_end=i_off + gfx["indexCount"] * 2
            )
        except Exception:
            surf_mats = {}

        n_sf = int(gfx["surfaceCount"])
        sb = np.frombuffer(zone, dtype="<f4", count=n_sf * 6, offset=dpvs["sb_off"]).reshape(n_sf, 6)
        smin = sb[:, :3] - sb[:, 3:]
        smax = sb[:, :3] + sb[:, 3:]
        keep_sf = sb[:, 3:].max(axis=1) < 3500.0
        if bounds:
            lo = np.array(
                [
                    float(bounds.get("xmin", -1e6)) - 350.0,
                    float(bounds.get("ymin", -1e6)) - 350.0,
                    float(bounds.get("zmin", -1e6)) - 160.0,
                ],
                dtype=np.float32,
            )
            hi = np.array(
                [
                    float(bounds.get("xmax", 1e6)) + 350.0,
                    float(bounds.get("ymax", 1e6)) + 350.0,
                    float(bounds.get("zmax", 1e6)) + 450.0,
                ],
                dtype=np.float32,
            )
            keep_sf &= np.all(smax >= lo, axis=1) & np.all(smin <= hi, axis=1)

        sf_raw = np.frombuffer(zone, dtype=np.uint8, count=n_sf * 24, offset=dpvs["surf_off"]).reshape(n_sf, 24)
        fv_arr = sf_raw[:, 4:8].copy().view("<u4")[:, 0]
        tn_arr = sf_raw[:, 10:12].copy().view("<u2")[:, 0]
        bi_arr = sf_raw[:, 12:16].copy().view("<u4")[:, 0]
        idx_cnt = int(gfx["indexCount"])
        v_cnt = int(gfx["vertexCount"])
        all_idx = np.frombuffer(zone, dtype="<u2", count=idx_cnt, offset=i_off)
        all_vraw = np.frombuffer(zone, dtype=np.uint8, count=v_cnt * 44, offset=v_off).reshape(v_cnt, 44)
        all_xyz = all_vraw[:, :12].copy().view("<f4").reshape(-1, 3)

        parts: list[np.ndarray] = []
        for si in np.flatnonzero(keep_sf):
            mname = surf_mats.get(int(si), "")
            if mname and _GRAYBOX_SKIP_MAT_RE.search(mname):
                continue
            tn = int(tn_arr[si])
            bi = int(bi_arr[si])
            fv = int(fv_arr[si])
            if tn <= 0 or bi + tn * 3 > idx_cnt:
                continue
            inds = all_idx[bi : bi + tn * 3].astype(np.uint32) + np.uint32(fv)
            if inds.size and int(inds.max()) < v_cnt:
                parts.append(inds)

        pos = np.zeros((0, 3), dtype="<f4")
        tri = np.zeros((0,), dtype="<u4")
        if parts:
            raw_tris = np.concatenate(parts).reshape(-1, 3)
            v0 = all_xyz[raw_tris[:, 0]]
            v1 = all_xyz[raw_tris[:, 1]]
            v2 = all_xyz[raw_tris[:, 2]]
            area2 = np.linalg.norm(np.cross(v1 - v0, v2 - v0), axis=1)
            finite = np.isfinite(area2) & np.all(np.isfinite(v0), axis=1)
            keep_t = finite & (area2 >= 24.0)
            if int(keep_t.sum()) > 160_000:
                order = np.argsort(-area2)
                raw_tris = raw_tris[order[:160_000]]
            else:
                raw_tris = raw_tris[keep_t]
            if len(raw_tris) > 0:
                flat = raw_tris.reshape(-1)
                uniq_v, inv1 = np.unique(flat, return_inverse=True)
                pos1 = all_xyz[uniq_v]
                q = np.round(pos1 * 2.0).astype(np.int32)
                _, u_idx, inv2 = np.unique(q, axis=0, return_index=True, return_inverse=True)
                pos = np.ascontiguousarray(pos1[u_idx], dtype="<f4")
                tri = np.ascontiguousarray(inv2[inv1], dtype="<u4")

        ppos, ptri, pbox = _extract_props_boxes_from_zone(zone, pa, gfx, dpvs, eb, bounds)

        if cache_path is not None and (len(pos) > 0 or len(ppos) > 0):
            try:
                cp = Path(cache_path)
                cp.parent.mkdir(parents=True, exist_ok=True)
                tmp = cp.with_name(cp.stem + ".tmp.npz")
                np.savez_compressed(
                    tmp,
                    cache_ver=np.int32(_PREVIEW_3D_CACHE_VER),
                    ff_sig=np.array(ff_sig),
                    positions=pos,
                    indices=tri,
                    props_positions=ppos,
                    props_indices=ptri,
                    props_box_count=np.int32(pbox),
                )
                os.replace(tmp, cp)
            except Exception:
                pass

        mesh_3d = _encode_mesh_3d_payload(pos, tri) if (len(pos) > 0 and len(tri) >= 3) else None
        props_mesh = _encode_mesh_3d_payload(ppos, ptri, box_count=pbox) if (len(ppos) > 0 and len(ptri) >= 3) else None
        return mesh_3d, props_mesh, False
    except Exception:
        return None, None, False


def _extract_bvo1_with_keywords(
    mapname: str,
    ff_path: Path,
    extra_foliage_keywords: list[str] | None = None,
    *,
    bna_path: Path | None = None,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Run extract_bvo1 on ff_path, letting explicit user keywords override default exclude filters."""
    import extract_bvo1 as eb

    kws = [k.strip() for k in (extra_foliage_keywords or ()) if k and k.strip()]
    if not kws:
        return eb.extract_map_bvo1(mapname, ff_path=ff_path, bna_path=bna_path)

    user_re = re.compile("|".join(re.escape(k) for k in kws), re.IGNORECASE)
    orig_bsp_fn = eb.classify_bsp_material
    orig_smod_fn = eb.classify_smodel

    def _bsp_wrap(mat_name: str, clip_zero_names: set):
        res = orig_bsp_fn(mat_name, clip_zero_names)
        if res is not None:
            return res
        base = mat_name.split("/", 1)[-1] if "/" in mat_name else mat_name
        if (base in clip_zero_names or mat_name in clip_zero_names) and user_re.search(base):
            return eb.KIND_SEMI_OPAQUE_FOLIAGE
        return None

    def _smod_wrap(model_name: str, info: dict, scale: float = 1.0):
        res = orig_smod_fn(model_name, info, scale)
        if res is not None:
            return res
        if info["contents"] != 0 or scale <= 0.0:
            return None
        if not user_re.search(model_name):
            return None
        hx, hy, hz = info["drawn"][3:6]
        sx, sy, sz = max(hx * scale, 1.5) * 2.0, max(hy * scale, 1.5) * 2.0, max(hz * scale, 1.5) * 2.0
        dims = sorted([sx, sy, sz])
        if max(sx, sy) < 32.0 or sz < 28.0:
            return None
        if (
            dims[2] > eb.MAX_SMODEL_FOLIAGE_MAX_DIM
            or dims[0] > eb.MAX_SMODEL_FOLIAGE_MIN_DIM
            or sz > eb.MAX_SMODEL_FOLIAGE_Z_DIM
        ):
            return None
        return eb.KIND_SEMI_OPAQUE_FOLIAGE

    try:
        eb.classify_bsp_material = _bsp_wrap
        eb.classify_smodel = _smod_wrap
        return eb.extract_map_bvo1(mapname, ff_path=ff_path, bna_path=bna_path)
    finally:
        eb.classify_bsp_material = orig_bsp_fn
        eb.classify_smodel = orig_smod_fn


def _find_roach_motel_entry_links(bna_bytes: bytes) -> set[int]:
    """Return link indices that enter a dead-end sink SCC unable to return to Primary SCC.

    Removing directed edges (u -> v) where v cannot reach Primary SCC preserves Primary SCC and
    every valid return path identically, while preventing bots from entering one-way roach motels.
    """
    import tempfile
    import bake_btc1

    with tempfile.NamedTemporaryFile(suffix=".bna", delete=False) as tf:
        tf.write(bna_bytes)
        tmp_p = Path(tf.name)
    try:
        parsed = bake_btc1.load_bna(tmp_p)
    finally:
        try:
            tmp_p.unlink()
        except OSError:
            pass

    areas = parsed.get("areas", ())
    n = len(areas)
    if n == 0:
        return set()
    adj: list[list[int]] = [[] for _ in range(n)]
    radj: list[list[int]] = [[] for _ in range(n)]
    for p in parsed.get("portals", ()):
        a, b = int(p["from_area"]), int(p["to_area"])
        if 0 <= a < n and 0 <= b < n:
            adj[a].append(b)
            radj[b].append(a)
            if not p.get("one_way"):
                adj[b].append(a)
                radj[a].append(b)
    links = parsed.get("links", ())
    for lk in links:
        for a in lk.get("from_areas", ()):
            for b in lk.get("to_areas", ()):
                ia, ib = int(a), int(b)
                if 0 <= ia < n and 0 <= ib < n:
                    adj[ia].append(ib)
                    radj[ib].append(ia)

    # Iterative Kosaraju SCC to find largest-area Primary SCC
    visited = [False] * n
    order: list[int] = []
    for s in range(n):
        if visited[s]:
            continue
        stack = [(s, 0)]
        visited[s] = True
        while stack:
            u, idx = stack[-1]
            if idx < len(adj[u]):
                stack[-1] = (u, idx + 1)
                v = adj[u][idx]
                if not visited[v]:
                    visited[v] = True
                    stack.append((v, 0))
            else:
                stack.pop()
                order.append(u)
    scc_id = [-1] * n
    sccs: list[list[int]] = []
    for s in reversed(order):
        if scc_id[s] >= 0:
            continue
        cid = len(sccs)
        comp = [s]
        scc_id[s] = cid
        q = [s]
        while q:
            u = q.pop()
            for v in radj[u]:
                if scc_id[v] < 0:
                    scc_id[v] = cid
                    comp.append(v)
                    q.append(v)
        sccs.append(comp)
    if not sccs:
        return set()
    primary = max(sccs, key=len)
    can_reach_primary = set(primary)
    rq = list(primary)
    while rq:
        u = rq.pop()
        for prev_u in radj[u]:
            if prev_u not in can_reach_primary:
                can_reach_primary.add(prev_u)
                rq.append(prev_u)

    dead_links: set[int] = set()
    for idx_l, lk in enumerate(links):
        f_list = [int(a) for a in lk.get("from_areas", ()) if 0 <= int(a) < n]
        t_list = [int(b) for b in lk.get("to_areas", ()) if 0 <= int(b) < n]
        if f_list and t_list and any(a in can_reach_primary for a in f_list) and all(b not in can_reach_primary for b in t_list):
            dead_links.add(idx_l)
    return dead_links


def _align_kept_links_to_bna(bna_bytes: bytes, source_links: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Align source typed links 1:1 with the LINK4 rows kept inside bna_bytes by areafile.build()."""
    import bnm1

    binding = bnm1.parse_bna_v4_binding(bna_bytes)
    used = [False] * len(source_links)
    kept: list[dict[str, Any]] = []
    for packed in binding["links"]:
        pk = int(packed["kind"])
        ptk = packed["takeoff0"]
        pld = packed["landing0"]
        match_i = None
        for i, sl in enumerate(source_links):
            if used[i] or int(sl["kind"]) != pk:
                continue
            stk = sl["takeoff"][0]
            sld = sl["landing"][0]
            if (
                abs(float(stk[0]) - ptk[0]) <= 0.05
                and abs(float(stk[1]) - ptk[1]) <= 0.05
                and abs(float(stk[2]) - ptk[2]) <= 0.05
                and abs(float(sld[0]) - pld[0]) <= 0.05
                and abs(float(sld[1]) - pld[1]) <= 0.05
                and abs(float(sld[2]) - pld[2]) <= 0.05
            ):
                match_i = i
                break
        if match_i is None:
            raise RuntimeError(f"Could not match packed BNA LINK4 row kind={pk} takeoff={ptk} back to source link")
        used[match_i] = True
        kept.append(source_links[match_i])
    return kept


def _build_preview_and_readiness(
    mapname: str,
    bna_parsed: dict[str, Any],
    btz_parsed: dict[str, Any],
    kept_links: list[dict[str, Any]],
    disabled_links: set[int],
    spawns_raw: list[tuple[float, float, float]],
    spawns_snapped: list[tuple[float, float, float]],
    bf_stats: dict[str, Any],
    l1_stats: dict[str, Any],
    timings: dict[str, float],
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Build compact preview_2d.json (Wave 3 2D Z-slice canvas) & readiness.json."""
    areas_out = []
    all_x: list[float] = []
    all_y: list[float] = []
    all_z: list[float] = []
    for i, a in enumerate(bna_parsed["areas"]):
        pts = a["pts"]
        cx = float(pts[:, 0].mean())
        cy = float(pts[:, 1].mean())
        cz = float(a["z"])
        all_x.extend([float(pts[:, 0].min()), float(pts[:, 0].max())])
        all_y.extend([float(pts[:, 1].min()), float(pts[:, 1].max())])
        all_z.append(cz)
        areas_out.append({
            "id": i,
            "z": round(cz, 1),
            "c": [round(cx, 1), round(cy, 1)],
            "poly": [[round(float(p[0]), 1), round(float(p[1]), 1)] for p in pts],
        })

    zmin = min(all_z) if all_z else 0.0
    zmax = max(all_z) if all_z else 0.0
    n_slices = max(1, min(16, int(math.ceil((zmax - zmin) / 96.0)) + 1))
    z_slices = [round(zmin + (zmax - zmin) * (k / max(1, n_slices - 1)), 1) for k in range(n_slices)] if n_slices > 1 else [round(zmin, 1)]

    links_out = []
    for idx, lk in enumerate(kept_links):
        links_out.append({
            "id": idx,
            "kind": int(lk["kind"]),
            "move_kind": lk.get("move_kind", ""),
            "src": [round(float(v), 1) for v in lk["takeoff"][0]],
            "dst": [round(float(v), 1) for v in lk["landing"][0]],
            "disabled": idx in disabled_links,
        })

    zones_out = []
    for zi, z in enumerate(btz_parsed["zones"]):
        zones_out.append({
            "id": zi,
            "center": [round(float(v), 1) for v in z["center"]],
            "flags": int(z["flags"]),
            "area_count": int(z["area_count"]),
        })

    # Identify any spawns that failed to snap (floating/solid/out-of-world)
    snapped_xy = [(round(p[0], 1), round(p[1], 1)) for p in spawns_snapped]
    snapped_set = set(snapped_xy)
    spawns_out = []
    warnings: list[dict[str, Any]] = []
    for sp in spawns_raw:
        ok_snap = (round(sp[0], 1), round(sp[1], 1)) in snapped_set
        spawns_out.append({
            "pos": [round(float(v), 1) for v in sp],
            "snapped": ok_snap,
        })
        if not ok_snap:
            warnings.append({
                "kind": "spawn_ungrounded",
                "pos": [round(float(v), 1) for v in sp],
                "message": "Spawn could not snap to walkable floor within 192 u",
            })

    bounds = {
        "xmin": round(min(all_x), 1) if all_x else 0.0,
        "xmax": round(max(all_x), 1) if all_x else 0.0,
        "ymin": round(min(all_y), 1) if all_y else 0.0,
        "ymax": round(max(all_y), 1) if all_y else 0.0,
        "zmin": round(zmin, 1),
        "zmax": round(zmax, 1),
    }

    preview = {
        "schema": "bwr-preview-2d-v1",
        "map": mapname,
        "bounds": bounds,
        "z_slices": z_slices,
        "areas": areas_out,
        "links": links_out,
        "zones": zones_out,
        "spawns": spawns_out,
    }
    # Recompute DIRECTED spawn connectivity AFTER Layer 1 links (respecting one-way drops & portals)
    spawn_conn_count = int(bf_stats["spawns_primary_comp"])
    spawn_conn_pct = float(bf_stats["spawn_connectivity_pct"])
    spawn_mutual_pct = spawn_conn_pct
    if bna_parsed["areas"] and spawns_snapped:
        from collections import deque

        areas_raw = bna_parsed["areas"]
        na_post = len(areas_raw)
        cx_arr = np.array([float(a["pts"][:, 0].mean()) for a in areas_raw], dtype=np.float32)
        cy_arr = np.array([float(a["pts"][:, 1].mean()) for a in areas_raw], dtype=np.float32)
        cz_arr = np.array([float(a["z"]) for a in areas_raw], dtype=np.float32)
        x0_arr = np.array([float(a["pts"][:, 0].min()) for a in areas_raw], dtype=np.float32)
        x1_arr = np.array([float(a["pts"][:, 0].max()) for a in areas_raw], dtype=np.float32)
        y0_arr = np.array([float(a["pts"][:, 1].min()) for a in areas_raw], dtype=np.float32)
        y1_arr = np.array([float(a["pts"][:, 1].max()) for a in areas_raw], dtype=np.float32)

        def _nearest_area(px: float, py: float, pz: float) -> int:
            dx = np.maximum(0.0, np.maximum(x0_arr - px, px - x1_arr))
            dy = np.maximum(0.0, np.maximum(y0_arr - py, py - y1_arr))
            score = np.hypot(dx, dy) + np.abs(cz_arr - pz) * 0.5 + np.hypot(cx_arr - px, cy_arr - py) * 0.001
            return int(np.argmin(score))

        # Strictly directed edges: portals are stored per-direction (from_area -> to_area),
        # and links (drops, mantles, panes, ladders) are directed from_areas -> to_areas.
        adj: list[set[int]] = [set() for _ in range(na_post)]
        radj: list[set[int]] = [set() for _ in range(na_post)]
        for p in bna_parsed["portals"]:
            a_i, b_i = int(p["from_area"]), int(p["to_area"])
            adj[a_i].add(b_i)
            radj[b_i].add(a_i)
        for lk in bna_parsed.get("links", ()):
            f_list = lk.get("from_areas") or ()
            t_list = lk.get("to_areas") or ()
            if f_list and t_list:
                for a_i in f_list:
                    ai = int(a_i)
                    for b_i in t_list:
                        bi = int(b_i)
                        adj[ai].add(bi)
                        radj[bi].add(ai)
            else:
                a_i = _nearest_area(*lk["take_mid"])
                b_i = _nearest_area(*lk["land_mid"])
                adj[a_i].add(b_i)
                radj[b_i].add(a_i)

        # Iterative Kosaraju SCC on the directed graph
        vis = [False] * na_post
        order: list[int] = []
        for i in range(na_post):
            if vis[i]:
                continue
            stack: list[tuple[int, bool]] = [(i, False)]
            while stack:
                u, done_u = stack.pop()
                if done_u:
                    order.append(u)
                    continue
                if vis[u]:
                    continue
                vis[u] = True
                stack.append((u, True))
                for v in adj[u]:
                    if not vis[v]:
                        stack.append((v, False))

        scc_id = [-1] * na_post
        sid = 0
        for i in reversed(order):
            if scc_id[i] >= 0:
                continue
            q = deque([i])
            scc_id[i] = sid
            while q:
                u = q.popleft()
                for v in radj[u]:
                    if scc_id[v] < 0:
                        scc_id[v] = sid
                        q.append(v)
            sid += 1

        sp_areas = [_nearest_area(float(sp[0]), float(sp[1]), float(sp[2])) for sp in spawns_snapped]
        scc_counts: dict[int, int] = {}
        for a_i in sp_areas:
            c = scc_id[a_i]
            scc_counts[c] = scc_counts.get(c, 0) + 1
        if scc_counts:
            main_scc = max(scc_counts.keys(), key=lambda c: scc_counts[c])
            main_nodes = [i for i in range(na_post) if scc_id[i] == main_scc]
            # Areas that can legally exit into the main playable SCC via directed paths
            can_reach_main: set[int] = set(main_nodes)
            q = deque(main_nodes)
            while q:
                u = q.popleft()
                for prev_u in radj[u]:
                    if prev_u not in can_reach_main:
                        can_reach_main.add(prev_u)
                        q.append(prev_u)

            spawn_conn_count = sum(1 for a_i in sp_areas if a_i in can_reach_main)
            spawn_conn_pct = round(100.0 * spawn_conn_count / len(spawns_snapped), 2)
            spawn_mutual_pct = round(100.0 * scc_counts[main_scc] / len(spawns_snapped), 2)

            # Flag trapped spawns (cannot reach main playable SCC) so inescapable pits never pass green
            for sp, a_i in zip(spawns_snapped, sp_areas):
                if a_i not in can_reach_main:
                    warnings.append({
                        "kind": "spawn_trapped",
                        "pos": [round(float(v), 1) for v in sp],
                        "message": "Spawn cannot reach the main playable area via directed paths",
                    })
            # Flag dead-end drop links leading out of main SCC into an inescapable pit
            for idx_l, lk in enumerate(bna_parsed.get("links", ())):
                if int(lk.get("kind", 0)) != 1:
                    continue
                f_list = lk.get("from_areas") or (_nearest_area(*lk["take_mid"]),)
                t_list = lk.get("to_areas") or (_nearest_area(*lk["land_mid"]),)
                if any(int(a_i) in can_reach_main for a_i in f_list) and all(int(b_i) not in can_reach_main for b_i in t_list):
                    warnings.append({
                        "kind": "dead_end_drop",
                        "pos": [round(float(v), 1) for v in lk["land_mid"]],
                        "message": f"Drop link #{idx_l} lands in an area with no return path to main map",
                    })

    readiness = {
        "schema": "bwr-readiness-v1",
        "map": mapname,
        "ready": bool(spawn_conn_pct >= 99.0 and len(areas_out) > 0),
        "bounds": bounds,
        "spawn_total": int(bf_stats["spawns_total"]),
        "spawn_snapped": int(bf_stats["spawns_snapped"]),
        "spawn_connected": spawn_conn_count,
        "spawn_connectivity_pct": spawn_conn_pct,
        "spawn_mutual_pct": spawn_mutual_pct,
        "warnings": warnings,
        "counts": {
            "cells_8u": int(bf_stats["kept_8u_cells"]),
            "areas": len(areas_out),
            "portals": len(bna_parsed["portals"]),
            "links_total": len(kept_links),
            "links_active": len(kept_links) - len(disabled_links),
            "links_by_kind": l1_stats.get("links_by_kind", {}),
            "zones": len(zones_out),
        },
        "timings_s": timings,
    }
    return preview, readiness


def _bake_btz_with_cache(
    bna_path: Path,
    obbs: list[dict[str, Any]],
    has_bvo1: bool,
    hazard_aabbs: list[dict[str, Any]] | None,
    w: pdw.PureDB3World,
) -> tuple[bytes, dict[str, Any], dict[str, Any]]:
    """Run bake_btz_core using pure_tracesvc while recording compact repack_cache data."""
    import bake_btz
    import btz as btz_mod

    bna = bake_btz.parse_bna_v4_full(bna_path)
    na = bna["na"]
    centroids = bna["centroids"]
    poly_sq = bna["poly_sq"]
    area_bmin = bna["area_bmin"]
    area_bmax = bna["area_bmax"]

    def roof_and_lowbeam_fn(c_arr: np.ndarray, r_ends: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        s = c_arr.copy()
        s[:, 2] += np.float32(24.0)
        st, raw = pure_tracesvc.bullet_trace(w, s, r_ends, mask=bake_btz.ROOF_MASK, batch=50_000, workers=1)
        if np.any(st != 0):
            raise RuntimeError(f"roof/beam bullet_trace failed")
        frac = raw[:, 0:4].copy().view("<f4")[:, 0]
        solid_start = (raw[:, 0x28] != 0) | (raw[:, 0x29] != 0)
        hit = solid_start | (frac < 1.0)
        hit_dist = np.where(solid_start, 0.0, frac * (bake_btz.ROOF_TRACE_Z - 24.0))
        low_solid = hit & (hit_dist <= 44.0)
        return hit.astype(np.int32), low_solid.astype(np.int32)

    SELF_VIS_SOLID_MASK = (pure_tracesvc.BULLET_MASK | pure_tracesvc.SIGHT_MASK) & ~pure_tracesvc.CONTENTS_FOLIAGE

    def self_vis_fn(starts: np.ndarray, ends: np.ndarray) -> np.ndarray:
        if len(starts) == 0:
            return np.zeros((0,), dtype=np.uint8)
        st, raw = pure_tracesvc.bullet_trace(w, starts, ends, mask=SELF_VIS_SOLID_MASK, batch=50_000, workers=1)
        if np.any(st != 0):
            raise RuntimeError("self_vis bullet_trace failed")
        frac = raw[:, 0:4].copy().view("<f4")[:, 0]
        sflags = raw[:, 0x10:0x14].copy().view("<u4")[:, 0]
        surf_type = (sflags >> np.uint32(20)) & np.uint32(0x1F)
        is_clear = (~(frac < 1.0)) | (surf_type == np.uint32(pure_tracesvc.GLASS_SURFACE_TYPE))
        return np.where(is_clear, 2, 0).astype(np.uint8)

    recorded_vis: dict[str, np.ndarray] = {}

    def vis_fn_record(starts: np.ndarray, ends: np.ndarray) -> np.ndarray:
        res = pure_tracesvc.vis_rays(w, starts, ends, batch=50_000, workers=2)
        q = np.asarray(res["quality"], dtype=np.uint8)
        # The final _compute_dual_visibility call is the full dual-visibility ray batch
        recorded_vis["base_q"] = q.copy()
        return q

    # Execute steps A..C..D identically to bake_btz.bake_btz_core while retaining intermediate state
    step_a = bake_btz.step_a_absorb_micro_islands(bna)
    c_arr = np.asarray(centroids, dtype=np.float32)
    r_ends = c_arr.copy()
    r_ends[:, 2] += np.float32(bake_btz.ROOF_TRACE_Z)
    raw_roof_hits, low_solid_arr = roof_and_lowbeam_fn(c_arr, r_ends)
    raw_roof = [bool(h != 0) for h in raw_roof_hits]
    avoid_low_solid = [bool(f != 0) for f in low_solid_arr]

    wall_segs, wall_grid = bake_btz._find_true_walls(bna)
    sub_components, cut_edge_flags = bake_btz.step_b_structural_partition(bna, step_a, raw_roof, wall_segs, wall_grid)
    zones = bake_btz.step_c_adaptive_voronoi(bna, sub_components, cut_edge_flags)
    solid_obbs = [o for o in obbs if o["kind"] in (btz_mod.OBB_KIND_OPAQUE_BLINDS, btz_mod.OBB_KIND_DENSE_HEDGE)]
    zones, samples, solid_self_clear = bake_btz.step_c_self_vis_falsifier(
        zones, bna, cut_edge_flags, self_vis_fn, solid_obbs, avoid_low_solid=avoid_low_solid
    )
    zones, samples, solid_self_clear = bake_btz._cap_zones_to_budget(
        zones, samples, solid_self_clear, bna, self_vis_fn, solid_obbs,
        avoid_low_solid=avoid_low_solid, max_zones=bake_btz.Z_TARGET_MAX,
    )
    Z = len(zones)

    area_to_zone = [btz_mod.NO_ZONE] * na
    for zi, z in enumerate(zones):
        for a in z["nodes"]:
            area_to_zone[a] = zi
    for abs_a, anchor_a in step_a["absorbed_area_anchor"].items():
        az = area_to_zone[anchor_a]
        if az != btz_mod.NO_ZONE:
            area_to_zone[abs_a] = az

    zone_all_areas: list[list[int]] = [[] for _ in range(Z)]
    for a, zi in enumerate(area_to_zone):
        if zi != btz_mod.NO_ZONE:
            zone_all_areas[zi].append(a)

    zone_centers: list[tuple[float, float, float]] = []
    z_bmin: list[tuple[float, float, float]] = []
    z_bmax: list[tuple[float, float, float]] = []
    for zi in range(Z):
        all_a = zone_all_areas[zi]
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

    exits, walk_time = bake_btz._build_exits_and_walk_time(
        zones, area_to_zone, zone_centers, bna, cut_edge_flags, wall_segs, wall_grid
    )
    chokiness = bake_btz._brandes_chokiness(Z, exits)
    threat_vis, clear_frac, total_vis_rays = bake_btz._compute_dual_visibility(
        Z, samples, z_bmin, z_bmax, vis_fn_record, obbs
    )

    raw_btz = _assemble_btz_bytes(
        bna=bna,
        zones=zones,
        zone_all_areas=zone_all_areas,
        area_to_zone=area_to_zone,
        zone_centers=zone_centers,
        z_bmin=z_bmin,
        z_bmax=z_bmax,
        raw_roof=raw_roof,
        wall_segs=wall_segs,
        wall_grid=wall_grid,
        exits=exits,
        walk_time=walk_time,
        chokiness=chokiness,
        threat_vis=threat_vis,
        clear_frac=clear_frac,
        obbs=obbs,
        has_bvo1=has_bvo1,
        hazard_aabbs=hazard_aabbs,
    )
    verified = btz_mod.read_btz(raw_btz, expected_map=bna["map"], bna_binding=bna["binding"])

    cache_state = {
        "zones": [
            {
                "nodes": [int(a) for a in z["nodes"]],
                "has_roof": bool(z["has_roof"]),
                "is_elevated": bool(z["is_elevated"]),
            }
            for z in zones
        ],
        "area_to_zone": [int(x) for x in area_to_zone],
        "zone_all_areas": [[int(a) for a in al] for al in zone_all_areas],
        "zone_centers": [[float(v) for v in c] for c in zone_centers],
        "z_bmin": [[float(v) for v in c] for c in z_bmin],
        "z_bmax": [[float(v) for v in c] for c in z_bmax],
        "raw_roof": [bool(x) for x in raw_roof],
        "samples": [[[float(v) for v in pt] for pt in s] for s in samples],
        "cut_edge_flags": [[int(k[0]), int(k[1]), int(v)] for k, v in cut_edge_flags.items()],
        "hazard_aabbs": hazard_aabbs,
        "vis_base_q": recorded_vis.get("base_q", np.zeros(0, dtype=np.uint8)),
        "threat_vis": [int(x) for x in threat_vis],
        "clear_frac": [int(x) for x in clear_frac],
        "has_bvo1": bool(has_bvo1),
    }
    stats = {
        "zones": Z,
        "exits": len(exits),
        "vis_rays": total_vis_rays,
        "obbs": len(obbs),
        "bytes": len(raw_btz),
        "payload_fnv": verified["payload_fnv"],
    }
    return raw_btz, stats, cache_state


def _assemble_btz_bytes(
    *,
    bna: dict[str, Any],
    zones: list[dict[str, Any]],
    zone_all_areas: list[list[int]],
    area_to_zone: list[int],
    zone_centers: list[tuple[float, float, float]],
    z_bmin: list[tuple[float, float, float]],
    z_bmax: list[tuple[float, float, float]],
    raw_roof: list[bool],
    wall_segs: Any,
    wall_grid: Any,
    exits: list[dict[str, Any]],
    walk_time: list[int],
    chokiness: list[float],
    threat_vis: list[int],
    clear_frac: list[int],
    obbs: list[dict[str, Any]],
    has_bvo1: bool,
    hazard_aabbs: list[dict[str, Any]] | None,
) -> bytes:
    """Shared deterministic BTZ1 packer used by both initial bake and offline overrides repack."""
    import bake_btz
    import btz as btz_mod

    Z = len(zones)
    centroids = bna["centroids"]
    poly_sq = bna["poly_sq"]

    exit_start = [0] * Z
    exit_count = [0] * Z
    for ex in exits:
        exit_count[ex["from_zone"]] += 1
    cur = 0
    for zi in range(Z):
        exit_start[zi] = cur
        cur += exit_count[zi]

    zone_dicts: list[dict[str, Any]] = []
    for zi in range(Z):
        all_a = zone_all_areas[zi]
        wa = sum(poly_sq[a] for a in all_a)
        sky = min(1.0, max(0.0, sum(poly_sq[a] for a in all_a if not raw_roof[a]) / max(1.0, wa)))

        vis_dzs = []
        vis_other_cnt = 0
        for oj in range(Z):
            if oj != zi and threat_vis[zi * Z + oj] >= 51:
                vis_dzs.append(zone_centers[zi][2] - zone_centers[oj][2])
                vis_other_cnt += 1
        elev_adv = (sum(vis_dzs) / len(vis_dzs)) if vis_dzs else 0.0

        in_vals = []
        for oj in range(Z):
            if oj != zi and bake_btz._dist3d(zone_centers[oj], zone_centers[zi]) <= 2500.0:
                in_vals.append(threat_vis[oj * Z + zi] / 255.0)
        openness = min(1.0, max(0.0, (sum(in_vals) / len(in_vals)) if in_vals else 0.0))

        core_a = zones[zi]["nodes"]
        ovl_a = max(core_a, key=lambda a: (centroids[a][2], poly_sq[a]))
        overlook = centroids[ovl_a]
        has_overlook = bool(zones[zi]["is_elevated"] or (elev_adv >= 36.0 and vis_other_cnt >= 2))
        cover_cnt, cover_pos = bake_btz._pick_cover_anchors(core_a, zone_centers[zi], bna, wall_segs, wall_grid)

        zf = 0
        if zones[zi]["has_roof"]:
            zf |= btz_mod.ZONE_FLAG_HAS_ROOF
        if zones[zi]["is_elevated"]:
            zf |= btz_mod.ZONE_FLAG_ELEVATED_DECK
        if has_overlook:
            zf |= btz_mod.ZONE_FLAG_HAS_OVERLOOK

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

    hdr_flags = btz_mod.HEADER_FLAG_HAS_BVO1_FOLDED if has_bvo1 else 0
    return btz_mod.pack_btz(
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


def bake_map(
    mapname: str,
    capture_dir: Path,
    stem: str,
    ff_path: Path,
    out_dir: Path,
    *,
    nhost_exe: Path | None = None,
    s1host_exe: Path | None = None,
    workers: int = 4,
    overrides_path: Path | None = None,
    progress_stream: Any = None,
    audit_steep_walks: bool = True,
) -> dict[str, Any]:
    """Run the full Stage 2.1 unicorn-free bare-map pipeline and emit all outputs + repack_cache.npz."""
    stream = sys.stdout if progress_stream is None else progress_stream

    def _stage(idx: int, label: str) -> None:
        if stream is not None:
            print(f"STAGE {idx}/8 {label}", file=stream, flush=True)

    def _log(msg: str) -> None:
        if stream is not None:
            print(msg, file=stream, flush=True)

    t_all = time.perf_counter()
    capture_dir = Path(capture_dir).resolve()
    ff_path = Path(ff_path).resolve()
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    work_dir = out_dir / "work"
    work_dir.mkdir(parents=True, exist_ok=True)

    ov: dict[str, Any] = {}
    if overrides_path and Path(overrides_path).is_file():
        ov = json.loads(Path(overrides_path).read_text(encoding="utf-8"))
    extra_foliage = list(ov.get("extra_foliage_keywords") or ())
    extra_seeds = [tuple(float(v) for v in p) for p in (ov.get("extra_seed_points") or ())]
    disabled_links = {int(i) for i in (ov.get("disabled_links") or ())}

    # 1. Load capture + build PureDB3World + install unicorn-free pure_tracesvc
    _stage(2, "Decoding surfaces & hazards...")
    t0 = time.perf_counter()
    cap = pdw.load_capture(capture_dir, stem)
    w = pdw.build_pure_db3_world(capture_dir, stem, mapname=mapname, nhost_exe=nhost_exe)
    pure_tracesvc.install_as_tracesvc(w, work_dir=work_dir / "tracesvc", nhost_exe=nhost_exe)
    t_world = time.perf_counter() - t0

    # Assert zero unicorn / uchost imported!
    assert "unicorn" not in sys.modules and "uchost" not in sys.modules, "unicorn leaked into pipeline!"

    # 2. Decode clipMap surfaces (mantles, ladders, unbreakable glass) + MapEnts trigger hazards
    t0 = time.perf_counter()
    surfaces = sd.decode_clipmap_surfaces(cap)
    t_surf = time.perf_counter() - t0
    _log(
        f"Decoded world + surfaces in {t_world + t_surf:.1f}s "
        f"(ladders={len(surfaces['ladder_faces'])}, mantles={len(surfaces['mantle_faces'])}, "
        f"glass={len(surfaces.get('glass_aabbs', []))})"
    )

    # 3. Fast bare_floor.py -> <map>.nav (pre-decode hazards with kill-plane disabled so floor flood + halo stop at OOB triggers)
    _stage(3, "Walking 8u floor wavefront...")
    t0 = time.perf_counter()
    pre_hazards = sd.decode_capture_hazards(cap, min_floor_z=-1e9)
    nav_p = work_dir / f"{mapname}.nav"
    bf_stats = bare_floor.bake_bare_floor(
        capture_dir,
        stem,
        mapname,
        nav_p,
        nhost_exe=nhost_exe,
        workers=workers,
        world=w,
        cap=cap,
        extra_seeds=extra_seeds,
        mantle_faces=surfaces["mantle_faces"],
        ladder_faces=surfaces["ladder_faces"],
        hazards=pre_hazards,
    )
    t_bare = time.perf_counter() - t0
    _log(
        f"Floor wavefront complete in {t_bare:.1f}s "
        f"({bf_stats['kept_8u_cells']} cells, {bf_stats['spawns_snapped']}/{bf_stats['spawns_total']} spawns snapped, "
        f"hazard_rejected_8u={bf_stats.get('hazard_rejected_8u', 0)})"
    )

    t_steep = 0.0
    steep_diag: dict[str, Any] | None = None
    if audit_steep_walks:
        import polyareas
        import steep_walk_audit as swa

        t0 = time.perf_counter()
        w_walk = layer1_bake._clone_world_broken_glass(w)
        F_nav = polyareas.load(str(nav_p))
        steep_forbid, steep_diag = swa.audit_steep_walks(
            F_nav,
            w_walk,
            nhost_exe=nhost_exe,
            s1host_exe=s1host_exe,
            workers=workers,
        )
        n_dem = swa.demote_nav_forbid_joins(nav_p, steep_forbid)
        steep_diag["demoted_in_nav"] = n_dem
        t_steep = time.perf_counter() - t0
        _log(
            f"Steep uphill walk audit complete in {t_steep:.1f}s "
            f"(tested={steep_diag['stage_c_tested']}, demoted={n_dem})"
        )

    # Re-decode hazards using actual min floor Z for exact kill-plane on Layer 1 links
    nav_meta = layer1_bake.read_bnav_compact(nav_p)
    hazards = sd.decode_capture_hazards(cap, min_floor_z=nav_meta["min_z"])

    # 4. Live s1host.exe Layer 1 link baking (drops, mantles, ladders)
    _stage(4, "Probing drops, mantles & ladders...")
    t0 = time.perf_counter()
    l1_links, l1_stats = layer1_bake.bake_layer1_links(
        mapname,
        nav_p,
        w,
        surfaces,
        hazards,
        s1host_exe=s1host_exe,
        workers=max(1, min(2, workers)),
    )
    l1_json_p = work_dir / f"{mapname}-l1.json"
    floor_sha_hex = hashlib.sha256(nav_p.read_bytes()).hexdigest()
    l1_json_p.write_text(
        json.dumps(
            {
                "map": mapname,
                "asset_sha256": "0" * 64,
                "floor_sha256": floor_sha_hex,
                "links": l1_links,
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    t_l1 = time.perf_counter() - t0
    _log(f"Layer 1 links complete in {t_l1:.1f}s ({len(l1_links)} verified: {l1_stats.get('links_by_kind', {})})")

    # 5. Pack .bna v4 (freezing base polyfilter clear cells!) + .bnm1
    _stage(5, "Freezing .bna & .bnm1...")
    import areafile
    import bnm1

    t0 = time.perf_counter()
    spawns_raw, _ = bare_floor.extract_seeds_from_capture(cap)
    spawns_snapped = bare_floor._snap_points(w, spawns_raw, nhost_exe=nhost_exe, workers=workers)
    anc_p = work_dir / f"{mapname}-anchors.json"
    anc_pts = spawns_snapped if spawns_snapped else spawns_raw
    anc_p.write_text(json.dumps([list(sp) for sp in anc_pts]) + "\n", encoding="utf-8")

    base_bna_bytes = areafile.build(
        str(nav_p),
        None,
        asset_sha=b"\0" * 32,
        builder="shared",
        version=4,
        typed=str(l1_json_p),
        v1=True,
        anchors=str(anc_p),
        strict18=True,
        strict_forbid_twoway=audit_steep_walks,
    )
    kept_links = _align_kept_links_to_bna(base_bna_bytes, l1_links)
    frozen_clear = list(getattr(areafile.build, "v1_extra_clear", None) or ())

    # Prune any dead-end one-way links entering inescapable roach-motel sinks, merged with disabled_links
    roach_links = _find_roach_motel_entry_links(base_bna_bytes)
    if roach_links:
        _log(f"Pruned {len(roach_links)} dead-end roach-motel entry link(s) from .bna")
    eff_disabled = set(disabled_links) | roach_links
    if eff_disabled:
        import overrides as ov_mod
        bna_bytes, active_links = ov_mod.filter_bna_v4_links(base_bna_bytes, kept_links, eff_disabled)
    else:
        bna_bytes, active_links = base_bna_bytes, kept_links

    bna_p = out_dir / f"{mapname}.bna"
    bna_p.write_bytes(bna_bytes)

    bnm1_bytes, _bnm1_info = bnm1.build_bnm1_for_bna(bna_bytes, active_links)
    bnm1_p = out_dir / f"{mapname}.bnm1"
    bnm1_p.write_bytes(bnm1_bytes)
    t_bna = time.perf_counter() - t0
    _log(f"Packed .bna & .bnm1 in {t_bna:.1f}s ({len(active_links)} active links)")

    # 6. Extract .bvo1 (with optional extra_foliage_keywords)
    _stage(6, "Extracting foliage .bvo1...")
    import extract_bvo1

    t0 = time.perf_counter()
    obbs, bvo1_meta = _extract_bvo1_with_keywords(mapname, ff_path, extra_foliage, bna_path=bna_p)
    bvo1_bytes = extract_bvo1.pack_bvo1(mapname, obbs, source_ff_tag=int(bvo1_meta.get("source_ff_tag", 0)))
    bvo1_p = out_dir / f"{mapname}.bvo1"
    bvo1_p.write_bytes(bvo1_bytes)
    t_bvo1 = time.perf_counter() - t0
    _log(f"Extracted .bvo1 foliage in {t_bvo1:.1f}s ({len(obbs)} OBBs)")

    # 7. Bake .btz (via pure_tracesvc, recording compact repack_cache state)
    _stage(7, "Baking .btz zones & .btc1 cover/vantages...")
    import btz as btz_mod

    t0 = time.perf_counter()
    btz_obbs = btz_mod.read_bvo1_bytes(bvo1_bytes, expected_map=mapname)["obbs"]
    btz_bytes, btz_stats, btz_cache = _bake_btz_with_cache(
        bna_p, btz_obbs, True, hazards.btz_hazard_aabbs(), w
    )
    btz_p = out_dir / f"{mapname}.btz"
    btz_p.write_bytes(btz_bytes)
    t_btz = time.perf_counter() - t0
    _log(f"Baked .btz tactical zones in {t_btz:.1f}s ({btz_stats['zones']} zones, {btz_stats['vis_rays']} rays)")

    # 8. Bake .btc1 v2 (100% unicorn-free via pure_tracesvc + explicit ff_path + capture glass)
    _log("Baking .btc1 low cover & window vantages...")
    import bake_btc1
    import zoneinputs

    t0 = time.perf_counter()
    bake_btc1.load_unbreakable_glass_aabbs = lambda m: list(surfaces["unbreakable_glass_aabbs"])
    orig_find_zone = zoneinputs.find_zone
    zoneinputs.find_zone = lambda m: ff_path if m == mapname else orig_find_zone(m)
    btc1_p = out_dir / f"{mapname}.btc1"
    try:
        bake_btc1.bake_map(mapname, out_path=btc1_p, bna_path=bna_p, btz_path=btz_p, workers=workers)
    finally:
        zoneinputs.find_zone = orig_find_zone
    t_btc1 = time.perf_counter() - t0
    _log(f"Baked .btc1 cover & vantages in {t_btc1:.1f}s")

    # 9. Bake .bsk1 v1 (100% unicorn-free via pure_tracesvc)
    _stage(8, "Baking .bsk1 sky shadows & preview...")
    import bake_sky

    t0 = time.perf_counter()
    bsk1_p = out_dir / f"{mapname}.bsk1"
    bake_sky.bake_sky_map(mapname, out_path=bsk1_p, bna_path=bna_p, btz_path=btz_p, btc1_path=btc1_p, workers=workers)
    t_sky = time.perf_counter() - t0
    _log(f"Baked .bsk1 sky shadows in {t_sky:.1f}s")

    # Assert still zero unicorn / uchost imported after ALL 6 bakers!
    assert "unicorn" not in sys.modules and "uchost" not in sys.modules, "unicorn leaked during baking!"

    # 10. Save < 5 MB repack_cache.npz + preview_2d.json + readiness.json
    t0 = time.perf_counter()
    cache_p = out_dir / "repack_cache.npz"
    meta_json = json.dumps({
        "schema": "bwr-repack-cache-v1",
        "map": mapname,
        "ff_path": str(ff_path),
        "frozen_clear_count": len(frozen_clear),
        "applied_extra_seeds": [list(p) for p in extra_seeds],
        "auto_disabled_links": sorted(roach_links),
        "kept_links": kept_links,
        "zones": btz_cache["zones"],
        "area_to_zone": btz_cache["area_to_zone"],
        "zone_all_areas": btz_cache["zone_all_areas"],
        "zone_centers": btz_cache["zone_centers"],
        "z_bmin": btz_cache["z_bmin"],
        "z_bmax": btz_cache["z_bmax"],
        "raw_roof": btz_cache["raw_roof"],
        "samples": btz_cache["samples"],
        "cut_edge_flags": btz_cache["cut_edge_flags"],
        "hazard_aabbs": btz_cache["hazard_aabbs"],
        "threat_vis": btz_cache["threat_vis"],
        "clear_frac": btz_cache["clear_frac"],
        "has_bvo1": btz_cache["has_bvo1"],
    }, separators=(",", ":")).encode("utf-8")

    np.savez_compressed(
        cache_p,
        meta_json=np.frombuffer(meta_json, dtype=np.uint8),
        base_bna_raw=np.frombuffer(base_bna_bytes, dtype=np.uint8),
        vis_base_q=np.asarray(btz_cache["vis_base_q"], dtype=np.uint8),
        frozen_clear=np.asarray(frozen_clear, dtype=np.int32),
    )

    import btz as btz_mod

    bna_parsed = bake_btc1.load_bna(bna_p)
    btz_parsed = btz_mod.read_btz(btz_bytes)
    t_cache = time.perf_counter() - t0
    total_s = time.perf_counter() - t_all

    timings = {
        "world": round(t_world, 2),
        "surfaces": round(t_surf, 2),
        "bare_floor": round(t_bare, 2),
        "steep_walk_audit": round(t_steep, 2),
        "layer1_s1host": round(t_l1, 2),
        "bna_bnm1": round(t_bna, 2),
        "bvo1": round(t_bvo1, 2),
        "btz": round(t_btz, 2),
        "btc1": round(t_btc1, 2),
        "bsk1": round(t_sky, 2),
        "cache_meta": round(t_cache, 2),
        "total_s": round(total_s, 2),
        "total_min": round(total_s / 60.0, 2),
    }

    preview, readiness = _build_preview_and_readiness(
        mapname, bna_parsed, btz_parsed, kept_links, eff_disabled,
        spawns_raw, spawns_snapped, bf_stats, l1_stats, timings,
    )
    (out_dir / "preview_2d.json").write_text(json.dumps(preview, separators=(",", ":")), encoding="utf-8")
    (out_dir / "readiness.json").write_text(json.dumps(readiness, indent=2), encoding="utf-8")
    load_or_build_preview_3d_mesh(
        mapname,
        ff_path,
        bounds=preview.get("bounds"),
        cache_path=out_dir / "preview_3d.npz",
    )
    _log(f"Finished {mapname} in {total_s / 60.0:.2f} min ({len(preview['areas'])} areas, {len(preview['links'])} links)")

    return {
        "map": mapname,
        "out_dir": str(out_dir),
        "repack_cache_bytes": cache_p.stat().st_size,
        "repack_cache_mb": round(cache_p.stat().st_size / (1024 * 1024), 3),
        "outputs": {
            "bna": bna_p.stat().st_size,
            "bnm1": bnm1_p.stat().st_size,
            "bvo1": bvo1_p.stat().st_size,
            "btz": btz_p.stat().st_size,
            "btc1": btc1_p.stat().st_size,
            "bsk1": bsk1_p.stat().st_size,
        },
        "bare_floor": bf_stats,
        "layer1": l1_stats,
        "btz": btz_stats,
        "readiness": readiness,
        "timings_s": timings,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--map", required=True)
    ap.add_argument("--capture-dir", required=True, type=Path)
    ap.add_argument("--stem", required=True)
    ap.add_argument("--ff", required=True, type=Path)
    ap.add_argument("--out-dir", required=True, type=Path)
    ap.add_argument("--nhost", type=Path, default=None)
    ap.add_argument("--s1host", type=Path, default=None)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--overrides", type=Path, default=None)
    ap.add_argument(
        "--audit-steep-walks",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Run live 3 ms steep uphill walk audit before Layer 1 baking (default ON)",
    )
    args = ap.parse_args()
    res = bake_map(
        args.map,
        args.capture_dir,
        args.stem,
        args.ff,
        args.out_dir,
        nhost_exe=args.nhost,
        s1host_exe=args.s1host,
        workers=args.workers,
        overrides_path=args.overrides,
        audit_steep_walks=args.audit_steep_walks,
    )
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
