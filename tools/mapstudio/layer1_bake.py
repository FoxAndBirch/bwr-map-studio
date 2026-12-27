"""Zero-History Pure-DB3 Layer 1 Link Baker (Drops, Mantles, Ladders via s1host.exe).

Uses ONLY:
  - bare .nav floor (BNAV v2/v3 from bare_floor.py)
  - surface_decode.py (SURF_MANTLE, SURF_LADDER, trigger_hurt directly from capture)
  - pure_db3_world.PureS1Worker (live IW5 Pmove 0x424100 via s1host.exe --launch)

ZERO external dumps, ZERO f1237, ZERO unicorn, ZERO AFFINITY_MASK = 0xFFF3.
Emits areafile.py v4 `typed` link JSON (source=2, 0 HP fall damage, 0 trigger_hurt)
compatible with both areafile.build(..., version=4, v1=True, typed=...) and
bnm1.build_bnm1_for_bna(...).
"""

from __future__ import annotations

import collections
import concurrent.futures
import math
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
    str(REPO / "tools" / "enginehost"),
    str(REPO / "tools" / "plugin"),
    str(REPO / "tools" / "navbake"),
]

import bnav  # noqa: E402
from drop_lip_guard import (  # noqa: E402
    DROP_LIP_CLEAR_Z_U,
    DROP_LIP_HORIZ_MIN_FRAC,
    DROP_LIP_HORIZ_PUSH_U,
    DROP_LIP_LAND_Z_PAD_U,
    DROP_LIP_MIN_DZ_U,
    DROP_LIP_Z_LIFT_U,
    eval_drop_lip_horiz_clear,
    eval_drop_lip_vertical_clear,
)
import ehproto as ep  # noqa: E402
import navmeasure_codec as nm  # noqa: E402
import pure_db3_world as pdw  # noqa: E402
import surface_decode as sd  # noqa: E402

BNA_KIND_DROP = 1
BNA_KIND_PANE = 2
BNA_KIND_MANTLE = 3
BNA_KIND_LADDER = 4
VERIFIED_FLAG = 1
GLASS_SILL_MAX_COMP_CELLS = 96
BUTTON_JUMP = 0x400
PMF_LADDER = 0x8
ENTITYNUM_NONE = 2047
FALL_EV_LO = 0x93
FALL_EV_HI = 0xB1
MANTLE_LAND_RADIUS_U = 15.0        # IW5 player horizontal hull half-width [-15, +15]
MANTLE_LAND_Z_START_PAD_U = 18.0   # STEP_H start lift (clears <=45 deg walkable slopes & <=18 u curbs)
MANTLE_LAND_Z_BRUSH_PAD_U = 18.0   # STEP_H lower clearance pad for offline brush-hull check
MANTLE_LAND_HULL_HEIGHT_U = 70.0   # IW5 standing player height (catches head-height brush flares like lk#1003 brush#3646)
MANTLE_LAND_DROP_SPAN_U = 36.0     # downward settle trace span (lz+18 -> lz-18) confirming walkable ground beneath hull
MANTLE_LAND_WALKABLE_NZ = 0.7      # IW5 PM_Walkable surface normal Z threshold
MANTLE_LAND_BRUSH_EPS_U = 0.5      # penetration tolerance (u) for offline brush-hull check
MANTLE_SOLID_MASK = 0x02810011     # IW5 MOVE_MASK (CONTENTS_SOLID | CONTENTS_PLAYERCLIP | ...)
DROP_WALL_RADIUS_U = 15.0          # IW5 player horizontal hull half-width [-15, +15]
DROP_WALL_Z_LO_U = 18.0            # STEP_H lower clearance pad (clears takeoff ledge below a.z)
DROP_WALL_Z_HI_U = 70.0            # IW5 standing player height for horizontal takeoff sweep
DROP_WALL_PEN_EPS_U = 1.0          # strict penetration threshold (u) for solid-brush wall-pierce check
DROP_WALL_SWEEP_STEPS = 12         # interior stations t in [1/N .. (N-1)/N] along takeoff -> landing


def read_bnav_compact(nav_path: Path) -> dict[str, Any]:
    """Read BNAV v2/v3 floor into compact numpy arrays + (ix, iy) spatial map + walked components."""
    raw = nav_path.read_bytes()
    magic, ver, _flags, cell, _up, _dn, _tol, _reach, _nn, ncells, _nl, _u, _fnv = struct.unpack_from(
        "<4sII5fiIIII", raw, 0
    )
    if magic != b"BNAV":
        raise ValueError(f"not a BNAV file: {nav_path}")
    dt = np.dtype([
        ("ix", "<i4"),
        ("iy", "<i4"),
        ("z", "<f4"),
        ("to", "<i4", 8),
        ("code", "u1", 8),
        ("walld", "u1", 8),
        ("node", "<i4"),
    ])
    assert dt.itemsize == 64
    arr = np.frombuffer(raw, dtype=dt, count=ncells, offset=128)
    ix = arr["ix"].copy()
    iy = arr["iy"].copy()
    z = arr["z"].copy()
    to = arr["to"].copy()
    code = arr["code"].copy()
    has_walked_out = ((code == bnav.WALKED) | (code == bnav.GLASS)).any(axis=1)

    by_xy: dict[tuple[int, int], list[int]] = collections.defaultdict(list)
    for ci in range(ncells):
        by_xy[(int(ix[ci]), int(iy[ci]))].append(ci)

    # Read v3 glass piece indices table if present
    pieces: dict[tuple[int, int], int] = {}
    if ver == 3 and len(raw) >= 128 + 64 * ncells + 64:
        npieces = struct.unpack_from("<I", raw, 124)[0]
        tbl_off = 128 + 64 * ncells + 64
        if npieces > 0 and tbl_off + 2 * npieces <= len(raw):
            table = struct.unpack_from(f"<{npieces}H", raw, tbl_off)
            steps = [(int(c), int(d)) for c, d in zip(*np.nonzero((code == bnav.GLASS) | (code == 6)))]
            pieces = dict(zip(steps, table))

    # Undirected WALKED-only connected components (identifies small kPane-entered window sills)
    comp = np.full(ncells, -1, dtype=np.int32)
    comp_sizes: list[int] = []
    cid = 0
    walked_mask = (code == bnav.WALKED) & (to >= 0) & (to < ncells)
    for start in range(ncells):
        if comp[start] >= 0:
            continue
        q = collections.deque([start])
        comp[start] = cid
        sz = 0
        while q:
            u = q.popleft()
            sz += 1
            for d in range(8):
                if walked_mask[u, d]:
                    v = int(to[u, d])
                    if comp[v] < 0:
                        comp[v] = cid
                        q.append(v)
        comp_sizes.append(sz)
        cid += 1

    return {
        "cell": float(cell),
        "n": int(ncells),
        "ix": ix,
        "iy": iy,
        "x": ix.astype(np.float64) * float(cell),
        "y": iy.astype(np.float64) * float(cell),
        "z": z.astype(np.float64),
        "to": to,
        "code": code,
        "walked_mask": walked_mask,
        "has_walked_out": has_walked_out,
        "by_xy": by_xy,
        "pieces": pieces,
        "comp": comp,
        "comp_sizes": comp_sizes,
        "min_z": float(z.min()) if ncells else 0.0,
    }


def _snap_nav(nav: dict[str, Any], x: float, y: float, z: float, r_cells: int = 3, dz_tol: float = 28.0) -> int | None:
    cell = nav["cell"]
    ix0, iy0 = int(round(x / cell)), int(round(y / cell))
    by_xy = nav["by_xy"]
    has_w = nav["has_walked_out"]
    xs, ys, zs = nav["x"], nav["y"], nav["z"]
    best = None
    best_d2 = 1e18
    for dx in range(-r_cells, r_cells + 1):
        for dy in range(-r_cells, r_cells + 1):
            for ci in by_xy.get((ix0 + dx, iy0 + dy), ()):
                if not has_w[ci]:
                    continue
                dz = abs(float(zs[ci]) - z)
                if dz > dz_tol:
                    continue
                d2 = (float(xs[ci]) - x) ** 2 + (float(ys[ci]) - y) ** 2 + dz * dz
                if d2 < best_d2:
                    best_d2 = d2
                    best = ci
    return best


def _extract_fall_damage_hp(steps: list[dict[str, Any]]) -> int:
    """Decode exact DB3 EV_FALL_DAMAGE (0x93..0xB1, parm & 0x7f) from s1host raw104 steps."""
    max_hp = 0
    for st in steps:
        v = nm.MOVE_STEP.unpack(st["raw104"])
        n_ev = min(int(v[19]), 4)
        for k in range(n_ev):
            ev = int(v[21 + k])
            if FALL_EV_LO <= ev <= FALL_EV_HI:
                parm = int(v[25 + k]) & 0x7F
                if parm > max_hp:
                    max_hp = parm
    return max_hp


def _unwrapped_heading(yaw: float, half_ang: float = 5.0) -> tuple[float, float]:
    h0 = (yaw - half_ang) % 360.0
    h1 = h0 + 2.0 * half_ang
    return round(h0, 3), round(h1, 3)


def _build_glass_pane_links(nav: dict[str, Any]) -> list[dict[str, Any]]:
    """Build exact kind=2 (pane, source=2) links from bnav.GLASS joins (0 s1host flights)."""
    code = nav["code"]
    to = nav["to"]
    ix, iy = nav["ix"], nav["iy"]
    xs, ys, zs = nav["x"], nav["y"], nav["z"]
    cell = float(nav["cell"])
    pieces = nav["pieces"]
    dirs = bnav.DIRS

    raw_panes: list[tuple[int, int]] = []
    seen_pairs: set[tuple[int, int]] = set()
    for c, d in zip(*np.nonzero(code == bnav.GLASS)):
        ci, di = int(c), int(d)
        t = int(to[ci, di])
        if t < 0:
            continue
        raw_panes.append((ci, di))
        seen_pairs.add((ci, di))
        # Ensure reverse direction is also linked when destination is a valid cell
        opp = (di + 4) % 8
        if (t, opp) not in seen_pairs and code[t, opp] == bnav.GLASS and int(to[t, opp]) == ci:
            pass

    if not raw_panes:
        return []

    by_key: dict[tuple[int, int], list[tuple[int, int]]] = collections.defaultdict(list)
    for ci, di in raw_panes:
        pid = int(pieces.get((ci, di), 0))
        by_key[(di, pid)].append((ci, di))

    links: list[dict[str, Any]] = []
    for (d, pid), ms in by_key.items():
        dx, dy = dirs[d]
        ulen = math.hypot(dx, dy)
        yaw = round(math.degrees(math.atan2(dy, dx)) % 360.0, 2)
        h0, h1 = _unwrapped_heading(yaw, 12.0)
        side = ((d + 2) % 8, (d + 6) % 8)
        ax_x, ax_y = -dy / ulen, dx / ulen
        at = {c: (c, dd) for c, dd in ms}
        seen: set[int] = set()
        for c0, _ in ms:
            if c0 in seen:
                continue
            grp: list[int] = []
            stack = [c0]
            seen.add(c0)
            while stack:
                c = stack.pop()
                grp.append(c)
                for sd_dir in side:
                    v = int(to[c, sd_dir])
                    if v >= 0 and code[c, sd_dir] == bnav.WALKED and v in at and v not in seen:
                        tc, tv = int(to[c, d]), int(to[v, d])
                        if (
                            tc >= 0
                            and tv >= 0
                            and abs(int(ix[tc]) - int(ix[tv])) <= 2
                            and abs(int(iy[tc]) - int(iy[tv])) <= 2
                            and abs(float(zs[tc]) - float(zs[tv])) <= 18.0
                        ):
                            seen.add(v)
                            stack.append(v)
            grp.sort(key=lambda c_: (float(ix[c_]) * ax_x + float(iy[c_]) * ax_y, c_))
            members = []
            for c_m in grp:
                t_m = int(to[c_m, d])
                tk = [
                    round(float(xs[c_m]) + (dx / ulen) * cell * 0.5, 3),
                    round(float(ys[c_m]) + (dy / ulen) * cell * 0.5, 3),
                    round(float(zs[c_m]), 3),
                ]
                ld = [round(float(xs[t_m]), 3), round(float(ys[t_m]), 3), round(float(zs[t_m]), 3)]
                members.append({
                    "src_idx": c_m,
                    "land_idx": t_m,
                    "takeoff": tk,
                    "landing": ld,
                })
            src0 = [round(float(xs[grp[0]]), 3), round(float(ys[grp[0]]), 3), round(float(zs[grp[0]]), 3)]
            tk_seg = [members[0]["takeoff"], members[-1]["takeoff"]]
            ld_seg = [members[0]["landing"], members[-1]["landing"]]
            mid_m = members[len(members) // 2]
            width = round(math.hypot(tk_seg[1][0] - tk_seg[0][0], tk_seg[1][1] - tk_seg[0][1]), 1)
            links.append({
                "kind": BNA_KIND_PANE,
                "move_kind": "pane",
                "source": 2,
                "record": pid,
                "family": "mapstudio-l1-pane",
                "src": src0,
                "takeoff": tk_seg,
                "landing": ld_seg,
                "center_take": mid_m["takeoff"],
                "center_land": mid_m["landing"],
                "yaw": yaw,
                "h0": h0,
                "h1": h1,
                "dh": 12.0,
                "vmin": 0.0,
                "vmax": 190.0,
                "runup": 0.0,
                "margin": 5.0,
                "flags": VERIFIED_FLAG,
                "damage": [0, 0],
                "time_s": round(cell * 0.5 / 190.0, 3),
                "width": width,
                "count": len(members),
                "members": members,
            })
    return links


def _has_glass_brush_ahead(
    glass_aabbs: list[tuple[float, float, float, float, float, float]],
    src: tuple[float, float, float] | list[float],
    facing: tuple[float, float],
    dist_u: float,
    forward_pad: float = 4.0,
    body_r: float = 15.0,
    body_h: float = 70.0,
) -> bool:
    """True if any glass brush lies strictly ahead of src (> forward_pad along facing) in the drop corridor."""
    if not glass_aabbs:
        return False
    sx, sy, sz = float(src[0]), float(src[1]), float(src[2])
    fx, fy = float(facing[0]), float(facing[1])
    flen = math.hypot(fx, fy)
    if flen < 1e-6:
        return False
    fx /= flen
    fy /= flen
    px, py = -fy, fx
    max_proj = float(dist_u) + float(body_r)
    z_lo, z_hi = sz, sz + float(body_h)
    for x0, y0, gz0, x1, y1, gz1 in glass_aabbs:
        if gz1 <= z_lo + 1.0 or gz0 >= z_hi - 1.0:
            continue
        c_f = (
            (x0 - sx) * fx + (y0 - sy) * fy,
            (x1 - sx) * fx + (y0 - sy) * fy,
            (x0 - sx) * fx + (y1 - sy) * fy,
            (x1 - sx) * fx + (y1 - sy) * fy,
        )
        proj_min = min(c_f)
        proj_max = max(c_f)
        if proj_min <= float(forward_pad) or proj_min > max_proj or proj_max <= float(forward_pad):
            continue
        c_p = (
            (x0 - sx) * px + (y0 - sy) * py,
            (x1 - sx) * px + (y0 - sy) * py,
            (x0 - sx) * px + (y1 - sy) * py,
            (x1 - sx) * px + (y1 - sy) * py,
        )
        if max(c_p) < -float(body_r) or min(c_p) > float(body_r):
            continue
        return True
    return False


def _collect_glass_sill_cells(
    nav: dict[str, Any],
    pane_links: list[dict[str, Any]],
) -> dict[int, list[tuple[float, float]]]:
    """Map cells on kPane-entered narrow window sills to incoming kPane unit directions."""
    if not pane_links:
        return {}
    comp = nav["comp"]
    comp_sizes = nav["comp_sizes"]
    to = nav["to"]
    walked_mask = nav["walked_mask"]

    comp_dirs: dict[int, list[tuple[float, float]]] = collections.defaultdict(list)
    cell_dirs: dict[int, list[tuple[float, float]]] = collections.defaultdict(list)

    def _add_dir(bucket: list[tuple[float, float]], dv: tuple[float, float]) -> None:
        for ex, ey in bucket:
            if ex * dv[0] + ey * dv[1] > 0.98:
                return
        bucket.append(dv)

    for lk in pane_links:
        rad = math.radians(float(lk["yaw"]))
        dvec = (math.cos(rad), math.sin(rad))
        for m in lk.get("members", ()):
            li = int(m["land_idx"])
            cid = int(comp[li])
            if comp_sizes[cid] <= GLASS_SILL_MAX_COMP_CELLS:
                _add_dir(comp_dirs[cid], dvec)
            frontier = {li}
            seen = {li}
            for _hop in range(2):
                nxt: set[int] = set()
                for u in frontier:
                    for d in (0, 2, 4, 6):
                        if walked_mask[u, d]:
                            v = int(to[u, d])
                            if v not in seen:
                                seen.add(v)
                                nxt.add(v)
                frontier = nxt
            for ci in seen:
                _add_dir(cell_dirs[ci], dvec)

    if comp_dirs:
        for idx in range(int(nav["n"])):
            cid = int(comp[idx])
            if cid in comp_dirs:
                for dv in comp_dirs[cid]:
                    _add_dir(cell_dirs[idx], dv)
    return dict(cell_dirs)


def _is_glass_sill_drop_eligible(
    nav: dict[str, Any],
    cell_idx: int,
    d_orth: int,
    src: tuple[float, float, float] | list[float],
    facing: tuple[float, float],
    dist_u: float,
    sill_pane_dirs: dict[int, list[tuple[float, float]]],
    glass_aabbs: list[tuple[float, float, float, float, float, float]],
) -> bool:
    """True iff a drop starts on a kPane-entered sill with NO glass strictly ahead (strict 2-step rule)."""
    if not sill_pane_dirs:
        return False
    if int(nav["code"][cell_idx, d_orth]) == bnav.GLASS:
        return False
    pdirs = sill_pane_dirs.get(int(cell_idx))
    if not pdirs:
        return False
    fx, fy = float(facing[0]), float(facing[1])
    if not any(px * fx + py * fy > 0.35 for px, py in pdirs):
        return False
    return not _has_glass_brush_ahead(glass_aabbs, src, facing, dist_u)


def _clone_world_broken_glass(world: pdw.PureDB3World) -> pdw.PureDB3World:
    """Return a shallow clone of PureDB3World with dynamic breakable GlassPieces shattered (bulletproof solid)."""
    piece_slots = max(int(world.glass_pieces), 1)
    broken_buf = b"".join(struct.pack("<H", 0xFFFF) + bytes(10) for _ in range(piece_slots))
    new_writes = [
        (va, broken_buf if va == pdw.GLASS_PIECES_VA else blob)
        for va, blob in world.base.writes
    ]
    new_base = ep.Call(
        world.base.target,
        args=list(world.base.args),
        writes=new_writes,
        reads=list(world.base.reads),
        flags=world.base.flags,
    )
    return pdw.PureDB3World(
        map=world.map,
        base=new_base,
        ranges=world.ranges,
        stub_va=world.stub_va,
        copy_va=world.copy_va,
        template=world.template,
        fcw=world.fcw,
        mxcsr=world.mxcsr,
        speed=world.speed,
        cmodels_total=world.cmodels_total,
        cmodels_patched=world.cmodels_patched,
        glass_pieces=world.glass_pieces,
        unlinked_clients=world.unlinked_clients,
        stripped_plugin_tls=world.stripped_plugin_tls,
        notes=list(world.notes) + ["glass_broken clone for two-step sill drops"],
    )


def _propose_drops(
    nav: dict[str, Any],
    hazards: sd.CaptureHazardEvaluator,
    sill_pane_dirs: dict[int, list[tuple[float, float]]] | None = None,
    glass_aabbs: list[tuple[float, float, float, float, float, float]] | None = None,
    max_cands: int = 1200,
) -> list[dict[str, Any]]:
    """Propose safe-drop candidates from boundary cells onto lower walked floors (20..160 u down).

    Strictly preserves the two-step mover rule (kPane -> kDrop, 0 single-step GLASS_DROP edges)
    and prioritizes safe 0-HP drops (<= 132 u) and glass-sill exits ahead of taller falls.
    """
    cell = float(nav["cell"])
    code = nav["code"]
    has_w = nav["has_walked_out"]
    xs, ys, zs = nav["x"], nav["y"], nav["z"]
    by_xy = nav["by_xy"]
    sill_dirs = sill_pane_dirs or {}
    g_aabbs = glass_aabbs or []

    # Orthogonal directions only (E=0, N=2, W=4, S=6) for crisp ledge crossings
    orth = ((0, 1, 0, 0.0), (2, 0, 1, 90.0), (4, -1, 0, 180.0), (6, 0, -1, 270.0))
    bins: dict[tuple[int, int, int, int, int], dict[str, Any]] = {}

    bnd_mask = has_w & ((code[:, (0, 2, 4, 6)] != bnav.WALKED).any(axis=1))
    edge_cells = np.flatnonzero(bnd_mask)
    for ci in edge_cells:
        ci = int(ci)
        sx, sy, sz = float(xs[ci]), float(ys[ci]), float(zs[ci])
        if not hazards.is_safe_point((sx, sy, sz)):
            continue
        ix0, iy0 = int(nav["ix"][ci]), int(nav["iy"][ci])
        for d, dx, dy, yaw in orth:
            c_dir = int(code[ci, d])
            # Never propose a drop across an already-walked floor or directly through an unbroken GLASS pane
            if c_dir in (bnav.WALKED, bnav.GLASS):
                continue
            # Look 2..10 cells (16..80 u) ahead along (dx, dy) for a lower walked floor
            best_land = None
            for step in (2, 3, 4, 5, 6, 8, 10):
                for lci in by_xy.get((ix0 + dx * step, iy0 + dy * step), ()):
                    if not has_w[lci]:
                        continue
                    dz = sz - float(zs[lci])
                    if 20.0 <= dz <= 160.0:
                        lx, ly, lz = float(xs[lci]), float(ys[lci]), float(zs[lci])
                        if hazards.is_safe_point((lx, ly, lz)):
                            best_land = (lci, lx, ly, lz, dz, step * cell)
                            break
                if best_land is not None:
                    break
            if best_land is None:
                continue

            dist_u = float(best_land[5])
            is_sill = _is_glass_sill_drop_eligible(
                nav, ci, d, (sx, sy, sz), (float(dx), float(dy)), dist_u, sill_dirs, g_aabbs
            )
            # Reject non-sill drops whose corridor crosses intact glass (strict 2-step rule)
            if (not is_sill) and _has_glass_brush_ahead(g_aabbs, (sx, sy, sz), (float(dx), float(dy)), dist_u):
                continue

            bin_div = 2 if is_sill else 4
            bkey = (1 if is_sill else 0, d, ix0 // bin_div, iy0 // bin_div, int(round(sz / 24.0)))
            if bkey not in bins:
                src_comp = int(nav["comp"][ci])
                land_comp = int(nav["comp"][best_land[0]])
                bins[bkey] = {
                    "kind": "drop",
                    "glass_sill": is_sill,
                    "cross_comp": src_comp != land_comp,
                    "src_idx": ci,
                    "src_comp": src_comp,
                    "est_land_idx": best_land[0],
                    "src": [sx, sy, sz],
                    "est_land": [best_land[1], best_land[2], best_land[3]],
                    "yaw": yaw,
                    "dz": best_land[4],
                }

    # Prioritize: 1) kPane-entered glass sills, 2) safe 0-HP drops (<= 132 u) bridging components,
    # 3) remaining safe 0-HP drops, 4) mid-range drop heights
    cands = sorted(
        bins.values(),
        key=lambda c: (
            0 if c["glass_sill"] else 1,
            0 if c["dz"] <= 132.0 else 1,
            0 if c.get("cross_comp") else 1,
            abs(c["dz"] - 64.0),
            c["src_idx"],
        ),
    )
    return cands[:max_cands]


def _propose_mantles(
    nav: dict[str, Any],
    mantle_faces: list[dict[str, Any]],
    hazards: sd.CaptureHazardEvaluator,
    max_cands: int = 250,
) -> list[dict[str, Any]]:
    """Propose mantle-up candidates from decoded SURF_MANTLE faces."""
    xs, ys, zs = nav["x"], nav["y"], nav["z"]
    bins: dict[tuple[int, int, int, int], dict[str, Any]] = {}

    for f_idx, f in enumerate(mantle_faces):
        nh = f["normal"]
        c = f["centre"]
        hw = float(f["half_width"])
        zmin, zmax = float(f["zmin"]), float(f["zmax"])
        if zmax - zmin < 12.0:
            continue
        t = np.array([-nh[1], nh[0]], dtype=np.float64)
        yaw = float(math.degrees(math.atan2(-nh[1], -nh[0])) % 360.0)
        ybin = int(round(yaw / 30.0)) % 12

        # Sample along face width every 24 u
        n_samp = max(1, min(7, int(round((2.0 * hw) / 24.0)) + 1))
        offsets = [0.0] if n_samp == 1 else np.linspace(-max(0.0, hw - 8.0), max(0.0, hw - 8.0), n_samp).tolist()
        for off in offsets:
            p_face = c + t * float(off)
            # Takeoff: 20..32 u in front of face (+nh)
            src_ci = None
            for dist in (20.0, 28.0, 36.0):
                px, py = float(p_face[0] + nh[0] * dist), float(p_face[1] + nh[1] * dist)
                src_ci = _snap_nav(nav, px, py, zmin, r_cells=2, dz_tol=32.0)
                if src_ci is not None:
                    break
            if src_ci is None:
                continue
            sx, sy, sz = float(xs[src_ci]), float(ys[src_ci]), float(zs[src_ci])
            if not hazards.is_safe_point((sx, sy, sz)):
                continue

            # Landing: 12..36 u behind face (-nh) near zmax (rise 18..64 u)
            land_ci = None
            for dist in (16.0, 24.0, 36.0):
                lx, ly = float(p_face[0] - nh[0] * dist), float(p_face[1] - nh[1] * dist)
                cand_ci = _snap_nav(nav, lx, ly, zmax, r_cells=3, dz_tol=24.0)
                if cand_ci is not None:
                    rise = float(zs[cand_ci]) - sz
                    if 18.0 <= rise <= 66.0:
                        land_ci = cand_ci
                        break
            if land_ci is None:
                continue
            lx, ly, lz = float(xs[land_ci]), float(ys[land_ci]), float(zs[land_ci])
            if not hazards.is_safe_point((lx, ly, lz)):
                continue

            bkey = (int(sx // 24.0), int(sy // 24.0), int(round(sz / 24.0)), ybin)
            if bkey not in bins:
                bins[bkey] = {
                    "kind": "mantle",
                    "face_idx": f_idx,
                    "cross_comp": int(nav["comp"][src_ci]) != int(nav["comp"][land_ci]),
                    "src_idx": src_ci,
                    "src": [sx, sy, sz],
                    "est_land_idx": land_ci,
                    "est_land": [lx, ly, lz],
                    "yaw": yaw,
                    "rise": lz - sz,
                }

    # Prioritize mantles that bridge distinct floor components ahead of same-component mantles
    cands = sorted(bins.values(), key=lambda c: (0 if c.get("cross_comp") else 1, -c["rise"], c["src_idx"]))
    return cands[:max_cands]


def _propose_ladders(
    nav: dict[str, Any],
    ladder_faces: list[dict[str, Any]],
    hazards: sd.CaptureHazardEvaluator,
) -> list[dict[str, Any]]:
    """Propose walk-up ladder candidates from decoded SURF_LADDER faces."""
    xs, ys, zs = nav["x"], nav["y"], nav["z"]
    cands: list[dict[str, Any]] = []
    seen: set[tuple[int, int, int]] = set()

    for f_idx, f in enumerate(ladder_faces):
        nh = f["normal"]
        c = f["centre"]
        zmin, zmax = float(f["z"][0]), float(f["z"][1])
        if zmax - zmin < 24.0:
            continue
        yaw = float(math.degrees(math.atan2(-nh[1], -nh[0])) % 360.0)
        lean = float(f.get("lean", 0.0))
        zmid = float(f.get("zmid", 0.5 * (zmin + zmax)))

        c_bot = c + nh * (lean * (zmin - zmid))
        c_top = c + nh * (lean * (zmax - zmid))

        src_ci = None
        for dist in (16.0, 24.0, 32.0, 44.0):
            px, py = float(c_bot[0] + nh[0] * dist), float(c_bot[1] + nh[1] * dist)
            src_ci = _snap_nav(nav, px, py, zmin, r_cells=3, dz_tol=56.0)
            if src_ci is not None:
                break
        if src_ci is None:
            continue

        key = (int(f["brush"]), int(f["plane"]), src_ci)
        if key not in seen:
            seen.add(key)
            sx, sy, sz = float(xs[src_ci]), float(ys[src_ci]), float(zs[src_ci])
            if hazards.is_safe_point((sx, sy, sz)):
                cands.append({
                    "kind": "ladder",
                    "brush": int(f["brush"]),
                    "plane": int(f["plane"]),
                    "face_idx": f_idx,
                    "normal": [float(nh[0]), float(nh[1])],
                    "src_idx": src_ci,
                    "src": [sx, sy, sz],
                    "yaw": yaw,
                    "zmax": zmax,
                })

        # Walk-down ladder descent candidate from top ledge toward bottom
        top_ci = None
        for dist in (16.0, 24.0, 36.0):
            tx, ty = float(c_top[0] - nh[0] * dist), float(c_top[1] - nh[1] * dist)
            cand_top = _snap_nav(nav, tx, ty, zmax, r_cells=3, dz_tol=32.0)
            if cand_top is not None and float(zs[cand_top]) - zmin >= 36.0:
                top_ci = cand_top
                break
        if top_ci is not None:
            dkey = (int(f["brush"]), int(f["plane"]) + 1000, top_ci)
            if dkey not in seen:
                seen.add(dkey)
                tx, ty, tz = float(xs[top_ci]), float(ys[top_ci]), float(zs[top_ci])
                if hazards.is_safe_point((tx, ty, tz)):
                    cands.append({
                        "kind": "ladder-descend",
                        "brush": int(f["brush"]),
                        "plane": int(f["plane"]),
                        "face_idx": f_idx,
                        "normal": [float(nh[0]), float(nh[1])],
                        "src_idx": top_ci,
                        "src": [tx, ty, tz],
                        "yaw": float((yaw + 180.0) % 360.0),
                        "zmin": zmin,
                    })
    return cands


def _ladder_descend_cmd(latched: bool, cur_z: float, zmin: float) -> tuple[int, float]:
    """Return (fwd, pitch) for reactive PMF_LADDER descent matching v2_layer1.run_reactive_ladder_descend."""
    if not latched:
        return -64, 0.0
    if cur_z <= zmin + 10.0:
        return -127, 0.0
    return 127, 60.0


def _ladder_descend_landing_ok(src: tuple[float, float, float], land: tuple[float, float, float], zmin: float) -> bool:
    """Verify ladder-descend landed safely near the ladder foot (rejects wide off-face drifts)."""
    sx, sy, sz = float(src[0]), float(src[1]), float(src[2])
    ox, oy, oz = float(land[0]), float(land[1]), float(land[2])
    if (sz - oz) < 36.0:
        return False
    if abs(oz - float(zmin)) > 48.0:
        return False
    if math.hypot(ox - sx, oy - sy) > 80.0:
        return False
    return True


def _verify_worker(
    w: pdw.PureDB3World,
    s1host_exe: Path | None,
    nav: dict[str, Any],
    hazards: sd.CaptureHazardEvaluator,
    cands: list[dict[str, Any]],
) -> list[dict[str, Any]]:
    """Verify a chunk of drop/mantle/ladder candidates live in one resident PureS1Worker."""
    if not cands:
        return []
    xs, ys, zs = nav["x"], nav["y"], nav["z"]
    passed: list[dict[str, Any]] = []

    with pdw.PureS1Worker(w, s1host_exe=s1host_exe) as wk:
        for cand in cands:
            kind = cand["kind"]
            sx, sy, sz = cand["src"]
            yaw = float(cand["yaw"])

            if kind == "drop":
                is_sill = bool(cand.get("glass_sill"))
                src_comp = int(cand.get("src_comp", -1))
                # Glass sills try a controlled step-off first so narrow ledges clear stepped trim moldings
                fwd_tries = (48, 127) if is_sill else (127,)
                land_st = None
                land_idx = None
                for fwd_val in fwd_tries:
                    wk.init_state((sx, sy, sz + 1.0), yaw=yaw, pitch=0.0)
                    cmds = [(50, fwd_val, 0, 0, (0.0, yaw, 0.0))] * (54 if fwd_val < 100 else 42)
                    _h, steps = wk.step_batch(cmds, return_all=True)
                    if not steps:
                        continue
                    if _extract_fall_damage_hp(steps) > 0:
                        continue
                    if any(not hazards.is_safe_point(st["origin"]) for st in steps):
                        continue
                    # Find first usable grounded tick after dropping >= 20 u (skipping tiny decorative trims)
                    for i, st in enumerate(steps):
                        ox, oy, oz = st["origin"]
                        if st["ground_entity"] != ENTITYNUM_NONE and (sz - oz) >= 20.0:
                            ci = _snap_nav(nav, ox, oy, oz, r_cells=2, dz_tol=20.0)
                            if ci is None or ci == cand["src_idx"] or (sz - float(zs[ci])) < 20.0:
                                continue
                            if is_sill and int(nav["comp"][ci]) == src_comp:
                                continue
                            if int(nav["comp_sizes"][int(nav["comp"][ci])]) < 8:
                                continue
                            land_st = (i, st)
                            land_idx = ci
                            break
                    if land_st is not None:
                        break
                if land_st is None or land_idx is None:
                    continue
                tick_i, _st = land_st
                lx, ly, lz = float(xs[land_idx]), float(ys[land_idx]), float(zs[land_idx])
                passed.append({
                    **cand,
                    "land_idx": land_idx,
                    "landing": [lx, ly, lz],
                    "time_s": round(max(0.25, (tick_i + 1) * 0.05), 3),
                })

            elif kind == "mantle":
                wk.init_state((sx, sy, sz + 1.0), yaw=yaw, pitch=0.0)
                # Step toward ledge, jump+mantle, then follow through
                cmds = (
                    [(50, 127, 0, 0, (0.0, yaw, 0.0))] * 4
                    + [(50, 127, 0, BUTTON_JUMP, (0.0, yaw, 0.0))] * 6
                    + [(50, 127, 0, 0, (0.0, yaw, 0.0))] * 22
                )
                _h, steps = wk.step_batch(cmds, return_all=True)
                if not steps:
                    continue
                if _extract_fall_damage_hp(steps) > 0:
                    continue
                if any(not hazards.is_safe_point(st["origin"]) for st in steps):
                    continue
                saw_mantle = any(int(st["mantle_flags"]) != 0 for st in steps)
                land_st = None
                land_idx = None
                for i, st in enumerate(steps):
                    ox, oy, oz = st["origin"]
                    if st["ground_entity"] != ENTITYNUM_NONE and (oz - sz) >= 18.0:
                        ci = _snap_nav(nav, ox, oy, oz, r_cells=2, dz_tol=20.0)
                        if ci is not None and ci != cand["src_idx"] and (float(zs[ci]) - sz) >= 18.0:
                            land_st = (i, st)
                            land_idx = ci
                            break
                if land_st is None or land_idx is None:
                    continue
                if not saw_mantle and (float(zs[land_idx]) - sz) < 22.0:
                    continue
                tick_i, _st = land_st
                lx, ly, lz = float(xs[land_idx]), float(ys[land_idx]), float(zs[land_idx])
                passed.append({
                    **cand,
                    "land_idx": land_idx,
                    "landing": [lx, ly, lz],
                    "saw_mantle": saw_mantle,
                    "time_s": round(max(0.35, (tick_i + 1) * 0.05), 3),
                })

            elif kind == "ladder":
                wk.init_state((sx, sy, sz + 1.0), yaw=yaw, pitch=-45.0)
                cmds = [(50, 127, 0, 0, (-45.0, yaw, 0.0))] * 100
                _h, steps = wk.step_batch(cmds, return_all=True)
                if not steps:
                    continue
                saw_ladder = False
                land_st = None
                land_idx = None
                for i, st in enumerate(steps):
                    ox, oy, oz = st["origin"]
                    on_lad = (int(st["pm_flags"]) & PMF_LADDER) != 0
                    if on_lad:
                        saw_ladder = True
                    if saw_ladder and (not on_lad) and st["ground_entity"] != ENTITYNUM_NONE and (oz - sz) >= 24.0:
                        ci = _snap_nav(nav, ox, oy, oz, r_cells=3, dz_tol=28.0)
                        if ci is not None and ci != cand["src_idx"] and (float(zs[ci]) - sz) >= 24.0:
                            land_st = (i, st)
                            land_idx = ci
                            break
                if land_st is None or land_idx is None:
                    continue
                tick_i, _st = land_st
                seg = steps[: tick_i + 2]
                if _extract_fall_damage_hp(seg) > 0:
                    continue
                if any(not hazards.is_safe_point(st["origin"]) for st in seg):
                    continue
                lx, ly, lz = float(xs[land_idx]), float(ys[land_idx]), float(zs[land_idx])
                passed.append({
                    **cand,
                    "land_idx": land_idx,
                    "landing": [lx, ly, lz],
                    "time_s": round(max(0.5, (tick_i + 1) * 0.05), 3),
                })

            elif kind == "ladder-descend":
                # Reactive PMF_LADDER descent (matches v2_layer1.run_reactive_ladder_descend):
                # face into ladder/roof (-nh = climb_yaw), walk slowly backwards onto edge until
                # PMF_LADDER latches, climb down looking down (pitch=60, fwd=+127), then step off
                # cleanly near zmin with 0 HP fall damage and landing near the ladder foot.
                into_yaw = (float(yaw) + 180.0) % 360.0
                zmin = float(cand.get("zmin", sz - 36.0))
                wk.init_state((sx, sy, sz + 1.0), yaw=into_yaw, pitch=0.0)
                latched = False
                steps: list[dict[str, Any]] = []
                land_st = None
                land_idx = None
                cur_z = sz
                for i in range(200):
                    if not latched and i >= 24:
                        break
                    fw, pt = _ladder_descend_cmd(latched, cur_z, zmin)
                    _h, recs = wk.step_batch([(50, fw, 0, 0, (pt, into_yaw, 0.0))], return_all=True)
                    if not recs:
                        break
                    st = recs[0]
                    steps.append(st)
                    ox, oy, oz = st["origin"]
                    cur_z = oz
                    if not hazards.is_safe_point((ox, oy, oz)):
                        land_st = None
                        break
                    on_lad = (int(st["pm_flags"]) & PMF_LADDER) != 0
                    if on_lad and not latched:
                        latched = True
                    elif latched and (not on_lad) and st["ground_entity"] != ENTITYNUM_NONE and (sz - oz) >= 36.0:
                        if _ladder_descend_landing_ok((sx, sy, sz), (ox, oy, oz), zmin):
                            ci = _snap_nav(nav, ox, oy, oz, r_cells=3, dz_tol=28.0)
                            if ci is not None and ci != cand["src_idx"] and (sz - float(zs[ci])) >= 36.0:
                                land_st = (i, st)
                                land_idx = ci
                        break
                if land_st is None or land_idx is None:
                    continue
                tick_i, _st = land_st
                seg = steps[: tick_i + 1]
                if _extract_fall_damage_hp(seg) > 0:
                    continue
                lx, ly, lz = float(xs[land_idx]), float(ys[land_idx]), float(zs[land_idx])
                passed.append({
                    **cand,
                    "land_idx": land_idx,
                    "landing": [lx, ly, lz],
                    "time_s": round(max(0.5, (tick_i + 1) * 0.05), 3),
                })

    return passed


def _build_typed_links(passed: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Format verified Pmove candidates into clean areafile.py v4 + bnm1 typed link dicts."""
    kind_map = {
        "drop": BNA_KIND_DROP,
        "mantle": BNA_KIND_MANTLE,
        "ladder": BNA_KIND_LADDER,
        "ladder-descend": BNA_KIND_LADDER,
    }
    dedup: dict[tuple[str, int, int, int, int], dict[str, Any]] = {}
    for p in passed:
        sx, sy, sz = p["src"]
        lx, ly, lz = p["landing"]
        key = (p["kind"], int(sx // 24.0), int(sy // 24.0), int(lx // 24.0), int(ly // 24.0))
        if key not in dedup:
            dedup[key] = p

    links: list[dict[str, Any]] = []
    for p in dedup.values():
        k_str = p["kind"]
        k_int = kind_map[k_str]
        yaw = float(p["yaw"])
        h0, h1 = _unwrapped_heading(yaw, 5.0)
        src = [round(float(v), 3) for v in p["src"]]
        land = [round(float(v), 3) for v in p["landing"]]
        row: dict[str, Any] = {
            "kind": k_int,
            "move_kind": k_str,
            "source": 2,
            "record": 0,
            "family": f"mapstudio-l1-{k_str}",
            "src": src,
            "takeoff": [src, src],
            "landing": [land, land],
            "center_take": src,
            "center_land": land,
            "yaw": round(yaw, 3),
            "h0": h0,
            "h1": h1,
            "dh": 5.0,
            "vmin": 190.0,
            "vmax": 190.0,
            "runup": 0.0,
            "margin": 5.0,
            "flags": VERIFIED_FLAG,
            "damage": [0, 0],
            "time_s": float(p["time_s"]),
            "width": 0.0,
            "count": 1,
            "members": [
                {
                    "src_idx": int(p["src_idx"]),
                    "land_idx": int(p["land_idx"]),
                    "takeoff": src,
                    "landing": land,
                }
            ],
        }
        if k_str in ("ladder", "ladder-descend"):
            row["v2_meta"] = {
                "meta_flags": 0,
                "ladder_normal": p["normal"],
                "catch_z": 0.0,
                "top_land": [land[0], land[1]],
            }
        links.append(row)
    return links


def eval_mantle_landing_clearance(frac, allsolid, startsolid, walkable, nz):
    """True when a 15 u player hull fits cleanly at a k=3 mantle landing over walkable ground.

    Rejects solid/PLAYERCLIP brush intrusion (allsolid|startsolid, e.g. mp_brecourt lk#1003
    1.8 u from brush#3646), open-air/ledge misses (frac >= 0.999), and steep unwalkable slopes
    (~walkable | (nz < 0.7), e.g. mp_brecourt lk#910 tri#15011 nz=0.45)."""
    return (
        (~np.asarray(allsolid, dtype=bool))
        & (~np.asarray(startsolid, dtype=bool))
        & (np.asarray(frac, dtype=np.float64) < 0.999)
        & np.asarray(walkable, dtype=bool)
        & (np.asarray(nz, dtype=np.float64) >= float(MANTLE_LAND_WALKABLE_NZ))
    )


def mantle_landing_clears_solid_brushes(
    landing_xyz: list[float] | tuple[float, float, float],
    brushes: Any,
    *,
    radius_u: float = MANTLE_LAND_RADIUS_U,
    z_lo_pad: float = MANTLE_LAND_Z_BRUSH_PAD_U,
    z_hi: float = MANTLE_LAND_HULL_HEIGHT_U,
    mask: int = MANTLE_SOLID_MASK,
    eps_u: float = MANTLE_LAND_BRUSH_EPS_U,
) -> bool:
    """Offline 15 u solid-brush/hull landing-clearance gate for k=3 mantles.

    Accepts a sequence of solid brush AABBs (x0, y0, z0, x1, y1, z1[, contents]) or a
    collision.World object. Returns False if any solid/clip brush penetrates
    [lx-r, lx+r] x [ly-r, ly+r] x [lz+z_lo_pad, lz+z_hi] by > eps_u."""
    if brushes is None:
        return True
    lx, ly, lz = float(landing_xyz[0]), float(landing_xyz[1]), float(landing_xyz[2])
    r = float(radius_u)
    plo = np.array([lx - r, ly - r, lz + float(z_lo_pad)], dtype=np.float64)
    phi = np.array([lx + r, ly + r, lz + float(z_hi)], dtype=np.float64)
    eps = float(eps_u)

    if hasattr(brushes, "brush_lo") and hasattr(brushes, "brush_hi"):
        b_cont = np.asarray(brushes.brush_contents, dtype=np.uint32)
        b_lo = np.asarray(brushes.brush_lo, dtype=np.float64)
        b_hi = np.asarray(brushes.brush_hi, dtype=np.float64)
        cand = np.flatnonzero(
            ((b_cont & np.uint32(mask)) != 0)
            & np.all(b_hi > plo + eps, axis=1)
            & np.all(b_lo < phi - eps, axis=1)
        )
        has_planes = hasattr(brushes, "brush_planes")
        for bi in cand.tolist():
            if has_planes:
                planes = np.asarray(brushes.brush_planes[bi], dtype=np.float64)
                if planes.ndim == 2 and planes.shape[1] >= 4 and len(planes) > 0:
                    nrm = planes[:, :3]
                    d = planes[:, 3]
                    sd = np.sum(np.where(nrm > 0.0, nrm * plo, nrm * phi), axis=1) - d
                    if float(sd.max()) < -eps:
                        return False
                    continue
            return False
        return True

    for b in brushes:
        if len(b) >= 7 and (int(b[6]) & int(mask)) == 0:
            continue
        bx0, by0, bz0, bx1, by1, bz1 = float(b[0]), float(b[1]), float(b[2]), float(b[3]), float(b[4]), float(b[5])
        if (
            min(phi[0], bx1) - max(plo[0], bx0) > eps
            and min(phi[1], by1) - max(plo[1], by0) > eps
            and min(phi[2], bz1) - max(plo[2], bz0) > eps
        ):
            return False
    return True


def filter_mantle_landing_clearance(
    mapname: str,
    links: list[dict[str, Any]],
    *,
    world: pdw.PureDB3World | None = None,
    brushes: Any = None,
    radius_u: float = MANTLE_LAND_RADIUS_U,
    hull_height_u: float = MANTLE_LAND_HULL_HEIGHT_U,
    workers: int = 1,
) -> tuple[list[dict[str, Any]], int]:
    """Reject k=3 mantle links whose landing lacks 15 u solid-brush/hull clearance over walkable ground.

    Non-mantle links (panes, drops, ladders) pass through untouched. Runs a single batched
    pure_tracesvc CM_BoxTrace hull-fit + short settle probe when `world` is active in pure_tracesvc,
    and/or offline solid-brush clearance when `brushes` is given."""
    if not links:
        return links, 0

    lpts: list[list[float]] = []
    seen: dict[tuple[int, int, int], int] = {}
    link_lidxs: list[list[int] | None] = []
    for L in links:
        if int(L.get("kind", -1)) != BNA_KIND_MANTLE:
            link_lidxs.append(None)
            continue
        cands: list[list[float]] = []
        cl = L.get("center_land")
        if cl and len(cl) >= 3:
            cands.append([float(cl[0]), float(cl[1]), float(cl[2])])
        ld = L.get("landing")
        if ld and len(ld) == 2 and isinstance(ld[0], (list, tuple)):
            for p in ld:
                cands.append([float(p[0]), float(p[1]), float(p[2])])
        elif ld and len(ld) >= 3 and not isinstance(ld[0], (list, tuple)):
            cands.append([float(ld[0]), float(ld[1]), float(ld[2])])
        idxs: list[int] = []
        for p in cands:
            key = (int(round(p[0] * 2.0)), int(round(p[1] * 2.0)), int(round(p[2] * 2.0)))
            if key not in seen:
                seen[key] = len(lpts)
                lpts.append(p)
            if seen[key] not in idxs:
                idxs.append(seen[key])
        link_lidxs.append(idxs)

    if not lpts:
        return links, 0

    pt_ok = np.ones(len(lpts), dtype=bool)
    if world is not None:
        import pure_tracesvc

        if getattr(world, "base_bytes", None) and pure_tracesvc.NHOST_EXE.is_file():
            pts_arr = np.array(lpts, dtype=np.float32)
            z_pad = float(MANTLE_LAND_Z_START_PAD_U)
            box_h = max(16.0, float(hull_height_u) - z_pad)
            s_m = pts_arr.copy()
            s_m[:, 2] += np.float32(z_pad)
            e_m = s_m.copy()
            e_m[:, 2] -= np.float32(MANTLE_LAND_DROP_SPAN_U)
            r_f = np.float32(radius_u)
            mn_m = np.tile(np.array([-r_f, -r_f, np.float32(0.0)], np.float32), (len(pts_arr), 1))
            mx_m = np.tile(np.array([r_f, r_f, np.float32(box_h)], np.float32), (len(pts_arr), 1))
            st_m, raw_m = pure_tracesvc.ask(
                world,
                pure_tracesvc.questions(s_m, e_m, mn_m, mx_m, pure_tracesvc.MOVE_MASK, pure_tracesvc.NONE),
                workers=max(1, min(2, int(workers))),
            )
            n_err = int(np.sum(st_m != 0))
            if n_err != 0:
                raise RuntimeError(f"{mapname}: pure_tracesvc mantle-clearance probe had {n_err} host error(s)")
            frac_m = raw_m[:, 0:4].copy().view("<f4")[:, 0]
            nz_m = raw_m[:, 12:16].copy().view("<f4")[:, 0]
            allsolid_m = raw_m[:, 0x28] != 0
            startsolid_m = raw_m[:, 0x29] != 0
            walk_m = raw_m[:, 0x2A] != 0
            pt_ok &= eval_mantle_landing_clearance(frac_m, allsolid_m, startsolid_m, walk_m, nz_m)

    if brushes is not None:
        for k, p in enumerate(lpts):
            if pt_ok[k] and not mantle_landing_clears_solid_brushes(
                p, brushes, radius_u=radius_u, z_hi=hull_height_u
            ):
                pt_ok[k] = False

    kept: list[dict[str, Any]] = []
    n_rej = 0
    for L, idxs in zip(links, link_lidxs):
        if idxs is None:
            kept.append(L)
        elif idxs and all(bool(pt_ok[k]) for k in idxs):
            kept.append(L)
        else:
            n_rej += 1
    return kept, n_rej


def eval_drop_wall_clearance(frac, allsolid, startsolid):
    """True when a horizontal standing hull sweep along a k=1 drop clears solid walls/pillars."""
    return (
        (~np.asarray(allsolid, dtype=bool))
        & (~np.asarray(startsolid, dtype=bool))
        & (np.asarray(frac, dtype=np.float64) >= 0.999)
    )


def drop_sweep_clears_solid_brushes(
    takeoff_xyz: list[float] | tuple[float, float, float],
    landing_xyz: list[float] | tuple[float, float, float],
    brushes: Any,
    *,
    radius_u: float = DROP_WALL_RADIUS_U,
    z_lo_off: float = DROP_WALL_Z_LO_U,
    z_hi_off: float = DROP_WALL_Z_HI_U,
    mask: int = MANTLE_SOLID_MASK,
    pen_eps_u: float = DROP_WALL_PEN_EPS_U,
    steps: int = DROP_WALL_SWEEP_STEPS,
    include_end: bool = False,
) -> bool:
    """Offline horizontal solid-brush wall-pierce clearance gate for k=1 drops (z+18..70, strict pen > 1.0 u)."""
    if brushes is None:
        return True
    ax, ay, az = float(takeoff_xyz[0]), float(takeoff_xyz[1]), float(takeoff_xyz[2])
    bx, by = float(landing_xyz[0]), float(landing_xyz[1])
    r = float(radius_u)
    z_lo = az + float(z_lo_off)
    z_hi = az + float(z_hi_off)
    eps = float(pen_eps_u)
    n_steps = max(2, int(steps))
    end_si = n_steps + 1 if include_end else n_steps
    seg_lo = np.array([min(ax, bx) - r, min(ay, by) - r, z_lo], dtype=np.float64)
    seg_hi = np.array([max(ax, bx) + r, max(ay, by) + r, z_hi], dtype=np.float64)

    if hasattr(brushes, "brush_lo") and hasattr(brushes, "brush_hi"):
        b_cont = np.asarray(brushes.brush_contents, dtype=np.uint32)
        b_lo = np.asarray(brushes.brush_lo, dtype=np.float64)
        b_hi = np.asarray(brushes.brush_hi, dtype=np.float64)
        cand = np.flatnonzero(
            ((b_cont & np.uint32(mask)) != 0)
            & np.all(b_hi > seg_lo + eps, axis=1)
            & np.all(b_lo < seg_hi - eps, axis=1)
        )
        if len(cand) == 0:
            return True
        has_planes = hasattr(brushes, "brush_planes")
        p_counts = getattr(brushes, "brush_plane_count", None)
        cz = 0.5 * (z_lo + z_hi)
        hz = 0.5 * (z_hi - z_lo)
        for si in range(1, end_si):
            t = si / float(n_steps)
            cx = ax + (bx - ax) * t
            cy = ay + (by - ay) * t
            bx0, bx1 = cx - r, cx + r
            by0, by1 = cy - r, cy + r
            for bi in cand.tolist():
                if b_hi[bi, 0] <= bx0 or b_lo[bi, 0] >= bx1 or b_hi[bi, 1] <= by0 or b_lo[bi, 1] >= by1:
                    continue
                pen_ax = min(
                    bx1 - b_lo[bi, 0], b_hi[bi, 0] - bx0,
                    by1 - b_lo[bi, 1], b_hi[bi, 1] - by0,
                    z_hi - b_lo[bi, 2], b_hi[bi, 2] - z_lo,
                )
                if pen_ax <= eps:
                    continue
                if has_planes:
                    pc = int(p_counts[bi]) if p_counts is not None else len(brushes.brush_planes[bi])
                    if pc > 0:
                        pls = np.asarray(brushes.brush_planes[bi][:pc], dtype=np.float64)
                        if pls.ndim == 2 and pls.shape[1] >= 4:
                            nx, ny, nz, d = pls[:, 0], pls[:, 1], pls[:, 2], pls[:, 3]
                            r_eff = np.abs(nx) * r + np.abs(ny) * r + np.abs(nz) * hz
                            sd = nx * cx + ny * cy + nz * cz - d - r_eff
                            if np.any(sd >= 0.0):
                                continue
                            pen = min(float(pen_ax), float(np.min(-sd)))
                            if pen > eps:
                                return False
                            continue
                return False
        return True

    filt_b = []
    for b in brushes:
        if len(b) >= 7 and (int(b[6]) & int(mask)) == 0:
            continue
        bx0, by0, bz0, bx1, by1, bz1 = float(b[0]), float(b[1]), float(b[2]), float(b[3]), float(b[4]), float(b[5])
        if bx1 <= seg_lo[0] + eps or bx0 >= seg_hi[0] - eps:
            continue
        if by1 <= seg_lo[1] + eps or by0 >= seg_hi[1] - eps:
            continue
        if bz1 <= z_lo + eps or bz0 >= z_hi - eps:
            continue
        filt_b.append((bx0, by0, bz0, bx1, by1, bz1))
    if not filt_b:
        return True
    for si in range(1, end_si):
        t = si / float(n_steps)
        cx = ax + (bx - ax) * t
        cy = ay + (by - ay) * t
        px0, px1 = cx - r, cx + r
        py0, py1 = cy - r, cy + r
        for bx0, by0, bz0, bx1, by1, bz1 in filt_b:
            if (
                min(px1, bx1) - max(px0, bx0) > eps
                and min(py1, by1) - max(py0, by0) > eps
                and min(z_hi, bz1) - max(z_lo, bz0) > eps
            ):
                return False
    return True


def drop_lip_clears_solid_brushes(
    takeoff_xyz: list[float] | tuple[float, float, float],
    landing_xyz: list[float] | tuple[float, float, float],
    brushes: Any,
    *,
    radius_u: float = DROP_WALL_RADIUS_U,
    mask: int = MANTLE_SOLID_MASK,
    pen_eps_u: float = DROP_WALL_PEN_EPS_U,
    steps: int = DROP_WALL_SWEEP_STEPS,
) -> bool:
    """Offline 2-part drop-lip clearance gate for k=1 drops with |dz| > 36 u.

    (a) If the vertical standing hull at landing clears >= 18 u below takeoff Z, PASS.
    (b) Otherwise (hull at landing overlaps the roof lip), require a 24 u horizontal push past
        takeoff along drop yaw at z = tz + 0.5 to clear solid walls (rejects roof-lip/wall V-notches
        like mp_derail link 1736 while preserving clean dxy=8 u walk-off drops).
    """
    if brushes is None:
        return True
    ax, ay, az = float(takeoff_xyz[0]), float(takeoff_xyz[1]), float(takeoff_xyz[2])
    bx, by, bz = float(landing_xyz[0]), float(landing_xyz[1]), float(landing_xyz[2])
    if (az - bz) <= float(DROP_LIP_MIN_DZ_U):
        return True
    # (a) Check whether vertical drop shaft at landing hits a lip within 18 u below takeoff Z
    vert_clear = drop_sweep_clears_solid_brushes(
        [bx, by, az],
        [bx, by, az],
        brushes,
        radius_u=radius_u,
        z_lo_off=-float(DROP_LIP_CLEAR_Z_U),
        z_hi_off=float(DROP_LIP_Z_LIFT_U),
        mask=mask,
        pen_eps_u=pen_eps_u,
        steps=2,
        include_end=True,
    )
    if vert_clear:
        return True
    # (b) Vertical shaft hits lip -> require 24 u horizontal push along drop yaw to clear walls
    dx, dy = bx - ax, by - ay
    dxy = math.hypot(dx, dy)
    if dxy < 1e-3:
        return False
    push = max(dxy, float(DROP_LIP_HORIZ_PUSH_U))
    px = ax + (dx / dxy) * push
    py = ay + (dy / dxy) * push
    return drop_sweep_clears_solid_brushes(
        [ax, ay, az],
        [px, py, az],
        brushes,
        radius_u=radius_u,
        z_lo_off=float(DROP_LIP_Z_LIFT_U),
        z_hi_off=float(DROP_WALL_Z_HI_U) + float(DROP_LIP_Z_LIFT_U),
        mask=mask,
        pen_eps_u=pen_eps_u,
        steps=steps,
        include_end=True,
    )


def _drop_link_endpoints(L: dict[str, Any]) -> tuple[list[float], list[float]] | None:
    ct = L.get("center_take")
    cl = L.get("center_land")
    if ct and cl and len(ct) >= 3 and len(cl) >= 3:
        return [float(ct[0]), float(ct[1]), float(ct[2])], [float(cl[0]), float(cl[1]), float(cl[2])]
    tk = L.get("takeoff")
    ld = L.get("landing")
    if not tk or not ld:
        return None
    if len(tk) == 2 and isinstance(tk[0], (list, tuple)):
        a = [0.5 * (float(tk[0][k]) + float(tk[1][k])) for k in range(3)]
    elif len(tk) >= 3:
        a = [float(tk[k]) for k in range(3)]
    else:
        return None
    if len(ld) == 2 and isinstance(ld[0], (list, tuple)):
        b = [0.5 * (float(ld[0][k]) + float(ld[1][k])) for k in range(3)]
    elif len(ld) >= 3:
        b = [float(ld[k]) for k in range(3)]
    else:
        return None
    return a, b


def filter_drop_wall_clearance(
    mapname: str,
    links: list[dict[str, Any]],
    *,
    world: pdw.PureDB3World | None = None,
    brushes: Any = None,
    radius_u: float = DROP_WALL_RADIUS_U,
    z_lo_off: float = DROP_WALL_Z_LO_U,
    z_hi_off: float = DROP_WALL_Z_HI_U,
    pen_eps_u: float = DROP_WALL_PEN_EPS_U,
    steps: int = DROP_WALL_SWEEP_STEPS,
    workers: int = 1,
) -> tuple[list[dict[str, Any]], int]:
    """Reject k=1 drop links whose horizontal standing sweep (z+18..70, strict pen > 1.0 u) pierces a solid wall/pillar.

    Non-drop links (panes, mantles, ladders) pass through untouched."""
    if not links:
        return links, 0

    segs: list[tuple[list[float], list[float]]] = []
    link_sidx: list[int | None] = []
    for L in links:
        if int(L.get("kind", -1)) != BNA_KIND_DROP:
            link_sidx.append(None)
            continue
        ep = _drop_link_endpoints(L)
        if ep is None:
            link_sidx.append(None)
            continue
        link_sidx.append(len(segs))
        segs.append(ep)

    if not segs:
        return links, 0

    seg_ok = np.ones(len(segs), dtype=bool)
    if brushes is not None:
        for k, (a, b) in enumerate(segs):
            if not drop_sweep_clears_solid_brushes(
                a, b, brushes,
                radius_u=radius_u, z_lo_off=z_lo_off, z_hi_off=z_hi_off,
                pen_eps_u=pen_eps_u, steps=steps,
            ) or not drop_lip_clears_solid_brushes(
                a, b, brushes,
                radius_u=radius_u, pen_eps_u=pen_eps_u, steps=steps,
            ):
                seg_ok[k] = False

    if world is not None and bool(np.any(seg_ok)):
        import pure_tracesvc

        if getattr(world, "base_bytes", None) and pure_tracesvc.NHOST_EXE.is_file():
            rem = np.flatnonzero(seg_ok).tolist()
            s_arr = np.zeros((len(rem), 3), dtype=np.float32)
            e_arr = np.zeros((len(rem), 3), dtype=np.float32)
            f0 = 1.0 / float(max(2, int(steps)))
            f1 = 1.0 - f0
            for row_i, k in enumerate(rem):
                a, b = segs[k]
                s_arr[row_i] = [a[0] + (b[0] - a[0]) * f0, a[1] + (b[1] - a[1]) * f0, a[2] + float(z_lo_off)]
                e_arr[row_i] = [a[0] + (b[0] - a[0]) * f1, a[1] + (b[1] - a[1]) * f1, a[2] + float(z_lo_off)]
            r_eff = np.float32(max(1.0, float(radius_u) - float(pen_eps_u)))
            box_h = np.float32(max(16.0, float(z_hi_off) - float(z_lo_off)))
            mn = np.tile(np.array([-r_eff, -r_eff, np.float32(0.0)], np.float32), (len(rem), 1))
            mx = np.tile(np.array([r_eff, r_eff, box_h], np.float32), (len(rem), 1))
            st_d, raw_d = pure_tracesvc.ask(
                world,
                pure_tracesvc.questions(s_arr, e_arr, mn, mx, pure_tracesvc.MOVE_MASK, pure_tracesvc.NONE),
                workers=max(1, min(2, int(workers))),
            )
            n_err = int(np.sum(st_d != 0))
            if n_err != 0:
                raise RuntimeError(f"{mapname}: pure_tracesvc drop-wall-clearance probe had {n_err} host error(s)")
            frac_d = raw_d[:, 0:4].copy().view("<f4")[:, 0]
            allsolid_d = raw_d[:, 0x28] != 0
            startsolid_d = raw_d[:, 0x29] != 0
            ok_d = eval_drop_wall_clearance(frac_d, allsolid_d, startsolid_d)
            for row_i, k in enumerate(rem):
                if not bool(ok_d[row_i]):
                    seg_ok[k] = False

            # 2-part drop-lip clearance guard for k=1 drops with |dz| > 36 u:
            # (a) vertical drop shaft at landing (+-15 x 70); (b) if shaft hits lip (< 18 u drop),
            # require 24 u horizontal push past takeoff along drop yaw to clear walls (frac >= 0.99).
            lip_rem = [k for k in np.flatnonzero(seg_ok).tolist() if (segs[k][0][2] - segs[k][1][2]) > float(DROP_LIP_MIN_DZ_U)]
            if lip_rem:
                r_full = np.float32(radius_u)
                h_full = np.float32(z_hi_off)
                sv_arr = np.array(
                    [[segs[k][1][0], segs[k][1][1], segs[k][0][2] + float(DROP_LIP_Z_LIFT_U)] for k in lip_rem],
                    dtype=np.float32,
                )
                ev_arr = np.array(
                    [[segs[k][1][0], segs[k][1][1], segs[k][1][2] + float(DROP_LIP_LAND_Z_PAD_U)] for k in lip_rem],
                    dtype=np.float32,
                )
                mn_v = np.tile(np.array([-r_full, -r_full, np.float32(0.0)], np.float32), (len(lip_rem), 1))
                mx_v = np.tile(np.array([r_full, r_full, h_full], np.float32), (len(lip_rem), 1))
                st_v, raw_v = pure_tracesvc.ask(
                    world,
                    pure_tracesvc.questions(sv_arr, ev_arr, mn_v, mx_v, pure_tracesvc.MOVE_MASK, pure_tracesvc.NONE),
                    workers=max(1, min(2, int(workers))),
                )
                n_err_v = int(np.sum(st_v != 0))
                if n_err_v != 0:
                    raise RuntimeError(f"{mapname}: pure_tracesvc drop-lip vertical probe had {n_err_v} host error(s)")
                frac_v = raw_v[:, 0:4].copy().view("<f4")[:, 0]
                allsolid_v = raw_v[:, 0x28] != 0
                startsolid_v = raw_v[:, 0x29] != 0
                tz_v = np.array([segs[k][0][2] for k in lip_rem], dtype=np.float64)
                lz_v = np.array([segs[k][1][2] for k in lip_rem], dtype=np.float64)
                vert_ok = eval_drop_lip_vertical_clear(tz_v, lz_v, frac_v, allsolid_v, startsolid_v)

                lip_hit = [lip_rem[i] for i in range(len(lip_rem)) if not bool(vert_ok[i])]
                if lip_hit:
                    sh_arr = np.zeros((len(lip_hit), 3), dtype=np.float32)
                    eh_arr = np.zeros((len(lip_hit), 3), dtype=np.float32)
                    valid_dir = np.ones(len(lip_hit), dtype=bool)
                    for row_i, k in enumerate(lip_hit):
                        a, b = segs[k]
                        dx, dy = b[0] - a[0], b[1] - a[1]
                        dxy = math.hypot(dx, dy)
                        if dxy < 1e-3:
                            valid_dir[row_i] = False
                            sh_arr[row_i] = [a[0], a[1], a[2] + float(DROP_LIP_Z_LIFT_U)]
                            eh_arr[row_i] = sh_arr[row_i]
                        else:
                            push = max(dxy, float(DROP_LIP_HORIZ_PUSH_U))
                            sh_arr[row_i] = [a[0], a[1], a[2] + float(DROP_LIP_Z_LIFT_U)]
                            eh_arr[row_i] = [a[0] + (dx / dxy) * push, a[1] + (dy / dxy) * push, a[2] + float(DROP_LIP_Z_LIFT_U)]
                    mn_h = np.tile(np.array([-r_full, -r_full, np.float32(0.0)], np.float32), (len(lip_hit), 1))
                    mx_h = np.tile(np.array([r_full, r_full, h_full], np.float32), (len(lip_hit), 1))
                    st_h, raw_h = pure_tracesvc.ask(
                        world,
                        pure_tracesvc.questions(sh_arr, eh_arr, mn_h, mx_h, pure_tracesvc.MOVE_MASK, pure_tracesvc.NONE),
                        workers=max(1, min(2, int(workers))),
                    )
                    n_err_h = int(np.sum(st_h != 0))
                    if n_err_h != 0:
                        raise RuntimeError(f"{mapname}: pure_tracesvc drop-lip horiz probe had {n_err_h} host error(s)")
                    frac_h = raw_h[:, 0:4].copy().view("<f4")[:, 0]
                    allsolid_h = raw_h[:, 0x28] != 0
                    startsolid_h = raw_h[:, 0x29] != 0
                    horiz_ok = valid_dir & eval_drop_lip_horiz_clear(frac_h, allsolid_h, startsolid_h)
                    for row_i, k in enumerate(lip_hit):
                        if not bool(horiz_ok[row_i]):
                            seg_ok[k] = False

    kept: list[dict[str, Any]] = []
    n_rej = 0
    for L, si in zip(links, link_sidx):
        if si is None or bool(seg_ok[si]):
            kept.append(L)
        else:
            n_rej += 1
    return kept, n_rej


def bake_layer1_links(
    mapname: str,
    nav_path: Path,
    world: pdw.PureDB3World,
    surfaces: dict[str, Any],
    hazards: sd.CaptureHazardEvaluator,
    *,
    s1host_exe: Path | None = None,
    workers: int = 2,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Propose and verify glass panes, drops (incl. two-step glass sills), mantles, and ladders."""
    t0 = time.perf_counter()
    nav = read_bnav_compact(nav_path)

    # 1. Exact kPane (kind=2) glass pane links (0 s1host flights)
    pane_links = _build_glass_pane_links(nav)
    sill_pane_dirs = _collect_glass_sill_cells(nav, pane_links)
    glass_aabbs = list(surfaces.get("glass_aabbs") or surfaces.get("unbreakable_glass_aabbs") or ())

    # 2. Propose drops (splitting normal intact-glass drops vs kPane-entered glass-sill drops), mantles, ladders
    drop_cands = _propose_drops(nav, hazards, sill_pane_dirs=sill_pane_dirs, glass_aabbs=glass_aabbs)
    normal_drops = [c for c in drop_cands if not c.get("glass_sill")]
    sill_drops = [c for c in drop_cands if c.get("glass_sill")]
    mantle_cands = _propose_mantles(nav, surfaces["mantle_faces"], hazards)
    ladder_cands = _propose_ladders(nav, surfaces["ladder_faces"], hazards)
    normal_cands = normal_drops + mantle_cands + ladder_cands

    def _run_pool(w_use: pdw.PureDB3World, cands_use: list[dict[str, Any]]) -> list[dict[str, Any]]:
        if not cands_use:
            return []
        eff_w = max(1, min(int(workers), len(cands_use)))
        chunks = [cands_use[i::eff_w] for i in range(eff_w)]
        if eff_w == 1:
            return _verify_worker(w_use, s1host_exe, nav, hazards, chunks[0])
        out: list[dict[str, Any]] = []
        with concurrent.futures.ThreadPoolExecutor(max_workers=eff_w) as pool:
            futs = [pool.submit(_verify_worker, w_use, s1host_exe, nav, hazards, ch) for ch in chunks]
            for f in futs:
                out.extend(f.result())
        return out

    passed_normal = _run_pool(world, normal_cands)
    passed_sill: list[dict[str, Any]] = []
    w_broken: pdw.PureDB3World | None = None
    if sill_drops or pane_links:
        w_broken = _clone_world_broken_glass(world)
    if sill_drops:
        passed_sill = _run_pool(w_broken, sill_drops)

    passed = passed_normal + passed_sill
    raw_links = pane_links + _build_typed_links(passed)
    links, mantles_clearance_rejected = filter_mantle_landing_clearance(
        mapname, raw_links, world=world, workers=workers
    )
    # Exclude breakable glass when filtering k=1 drops so window-sill exits are preserved
    # while solid walls and pillars are still rejected.
    links, drops_wall_pierce_rejected = filter_drop_wall_clearance(
        mapname, links, world=w_broken if w_broken is not None else world, workers=workers
    )
    by_kind = collections.Counter(l["move_kind"] for l in links)
    stats = {
        "map": mapname,
        "proposed": {
            "pane": len(pane_links),
            "drop": len(drop_cands),
            "glass_sill_drop": len(sill_drops),
            "mantle": len(mantle_cands),
            "ladder": len(ladder_cands),
        },
        "verified_raw": len(passed),
        "verified_sill_drops": len(passed_sill),
        "mantles_clearance_rejected": int(mantles_clearance_rejected),
        "drops_wall_pierce_rejected": int(drops_wall_pierce_rejected),
        "links_emitted": len(links),
        "links_by_kind": dict(by_kind),
        "elapsed_s": round(time.perf_counter() - t0, 2),
    }
    return links, stats


def selftest() -> int:
    """Fast offline KG+KB unit tests for Map Studio Layer 1 mantle landing-clearance gate."""
    fails: list[str] = []

    def check(ok: bool, msg: str) -> None:
        if not ok:
            fails.append(msg)

    # Trace-predicate KG+KB (matches v2_layer1.py)
    check(bool(eval_mantle_landing_clearance(0.11, False, False, True, 0.98)), "KG1 open walkable landing must pass")
    check(not bool(eval_mantle_landing_clearance(0.0, False, True, True, 1.0)), "KB1 startsolid (lk#1003) must fail")
    check(not bool(eval_mantle_landing_clearance(0.15, False, False, False, 0.45)), "KB2 steep slope (lk#910 nz=0.45) must fail")
    check(not bool(eval_mantle_landing_clearance(1.0, False, False, False, 0.0)), "KB3 open-air miss (frac=1.0) must fail")

    # Solid-brush hull clearance KG+KB modeling mp_brecourt lk#1003 vs brush#3646
    b3646 = (809.84, 361.30, 29.15, 834.56, 410.76, 205.10, 0x8031640)
    curb_below = (760.0, 380.0, 20.0, 806.0, 440.0, 58.0, 0x1)
    ceiling_above = (760.0, 380.0, 116.0, 806.0, 440.0, 160.0, 0x1)
    head_flare = (780.0, 396.0, 96.0, 800.0, 420.0, 140.0, 0x1)
    test_brushes = [b3646, curb_below, ceiling_above]
    lk1003_land = [808.0, 408.0, 41.7]
    open_land = [788.0, 408.0, 41.7]
    check(
        not mantle_landing_clears_solid_brushes(lk1003_land, test_brushes),
        "KB4 lk#1003 landing 1.84 u from brush#3646 must be rejected",
    )
    check(
        not mantle_landing_clears_solid_brushes(open_land, [head_flare]),
        "KB5 head-height solid overhang (lz+54..70) must be rejected by standing 70 u hull",
    )
    check(
        mantle_landing_clears_solid_brushes(open_land, test_brushes),
        "KG2 open landing with curb <= lz+18 and ceiling >= lz+70 must pass",
    )
    sample_links = [
        {"kind": BNA_KIND_MANTLE, "move_kind": "mantle", "center_land": lk1003_land, "landing": [lk1003_land, lk1003_land]},
        {"kind": BNA_KIND_MANTLE, "move_kind": "mantle", "center_land": open_land, "landing": [open_land, open_land]},
        {"kind": BNA_KIND_LADDER, "move_kind": "ladder", "center_land": lk1003_land, "landing": [lk1003_land, lk1003_land]},
    ]
    kept, rej = filter_mantle_landing_clearance("mp_brecourt", sample_links, brushes=test_brushes)
    check(
        rej == 1 and len(kept) == 2 and [l["kind"] for l in kept] == [BNA_KIND_MANTLE, BNA_KIND_LADDER]
        and kept[0]["center_land"] == open_land,
        f"KG3 filter_mantle_landing_clearance must reject lk#1003, keep open mantle and ladder: rej={rej} kept={kept}",
    )

    # k=1 drop z+18..70 solid-brush wall-pierce clearance KG+KB (Outpost mp_radar lk#541/834/296 vs lk#808/368)
    check(bool(eval_drop_wall_clearance(1.0, False, False)), "KG4 clear drop sweep must pass")
    check(not bool(eval_drop_wall_clearance(0.12, False, False)), "KB6 wall-hit drop sweep must be rejected")
    check(not bool(eval_drop_wall_clearance(1.0, False, True)), "KB7 startsolid drop sweep must be rejected")
    radar_brushes = [
        (-4936.0, 2676.0, 1170.0, -4920.0, 2712.0, 1420.0, 0x8030000),
        (-4936.0, 2918.0, 1170.0, -4920.0, 2922.0, 1420.0, 0x8000001),
        (-7048.0, 3358.0, 1360.0, -7040.0, 3958.0, 1382.0, 0x8000001),
    ]
    check(
        not drop_sweep_clears_solid_brushes([-4936.0, 2728.0, 1311.0], [-4976.0, 2672.0, 1270.0], radar_brushes),
        "KB8 mp_radar lk#541 piercing brush#9899 must be rejected",
    )
    check(
        not drop_sweep_clears_solid_brushes([-4936.0, 2896.0, 1311.0], [-4976.0, 2952.0, 1270.0], radar_brushes),
        "KB9 mp_radar lk#834 piercing brush#9852 must be rejected",
    )
    check(
        not drop_sweep_clears_solid_brushes([-7040.0, 3976.0, 1352.5], [-7000.0, 3920.0, 1321.2], radar_brushes),
        "KB10 mp_radar lk#296 piercing brush#6592 must be rejected",
    )
    check(
        drop_sweep_clears_solid_brushes([-7040.0, 3984.0, 1352.5], [-7024.0, 3984.0, 1324.1], radar_brushes),
        "KG5 mp_radar lk#808 clean 16 u drop must pass",
    )
    check(
        drop_sweep_clears_solid_brushes([-7040.0, 4048.0, 1352.5], [-7024.0, 4048.0, 1319.4], radar_brushes),
        "KG6 mp_radar lk#368 clean 16 u drop must pass",
    )
    sample_drops = [
        {"kind": BNA_KIND_DROP, "move_kind": "drop", "center_take": [-4936.0, 2728.0, 1311.0], "center_land": [-4976.0, 2672.0, 1270.0]},
        {"kind": BNA_KIND_DROP, "move_kind": "drop", "center_take": [-7040.0, 3976.0, 1352.5], "center_land": [-7000.0, 3920.0, 1321.2]},
        {"kind": BNA_KIND_DROP, "move_kind": "drop", "center_take": [-7040.0, 3984.0, 1352.5], "center_land": [-7024.0, 3984.0, 1324.1]},
        {"kind": BNA_KIND_MANTLE, "move_kind": "mantle", "center_take": [-4936.0, 2728.0, 1311.0], "center_land": [-4976.0, 2672.0, 1270.0]},
    ]
    kept_dr, rej_dr = filter_drop_wall_clearance("mp_radar", sample_drops, brushes=radar_brushes)
    check(
        rej_dr == 2 and len(kept_dr) == 2 and [l["kind"] for l in kept_dr] == [BNA_KIND_DROP, BNA_KIND_MANTLE],
        f"KG7 filter_drop_wall_clearance must reject lk#541/296 and keep lk#808 + mantle: rej={rej_dr} kept={kept_dr}",
    )
    # KG8 + KB11: breakable glass window-sill drop preserved when glass is excluded while solid wall drop stays rejected
    glass_pane_brush = (-2820.0, 7000.0, 2828.0, -2814.0, 7120.0, 2940.0, 0x8000001)
    sill_drop = {"kind": BNA_KIND_DROP, "move_kind": "drop", "center_take": [-2816.0, 7056.0, 2828.1], "center_land": [-2792.0, 7056.0, 2792.1]}
    solid_wall_drop = {"kind": BNA_KIND_DROP, "move_kind": "drop", "center_take": [-4936.0, 2728.0, 1311.0], "center_land": [-4976.0, 2672.0, 1270.0]}
    check(
        not drop_sweep_clears_solid_brushes(sill_drop["center_take"], sill_drop["center_land"], radar_brushes + [glass_pane_brush]),
        "KB11 intact glass pane overlaps sill drop sweep",
    )
    kept_ng, rej_ng = filter_drop_wall_clearance("mp_highrise", [sill_drop, solid_wall_drop], brushes=radar_brushes)
    check(
        rej_ng == 1 and len(kept_ng) == 1 and kept_ng[0]["center_take"] == sill_drop["center_take"],
        f"KG8 noglass filter must keep glass-sill drop and reject solid-wall drop: rej={rej_ng} kept={kept_ng}",
    )

    # KG9 + KB12: reactive ladder-descend state machine & foot-proximity bounds
    check(_ladder_descend_cmd(False, 319.1, 90.0) == (-64, 0.0), "KG9a unlatched backs slowly onto ladder")
    check(_ladder_descend_cmd(True, 200.0, 90.0) == (127, 60.0), "KG9b latched climbs down looking down")
    check(_ladder_descend_cmd(True, 98.0, 90.0) == (-127, 0.0), "KG9c near zmin steps cleanly off foot")
    check(
        _ladder_descend_landing_ok((800.0, -968.0, 319.1), (766.2, -968.0, 87.1), 90.0),
        "KG9d mp_crash roof ladder descent (dxy=33.8u, z=87.1 near zmin=90) passes",
    )
    check(
        not _ladder_descend_landing_ok((-328.0, -32.0, 264.1), (-318.4, -312.3, 46.0), 58.0),
        "KB12 wide off-face drift (dxy=280u) must be rejected",
    )

    # KG10-KG11 + KB13-KB14: 2-part drop-lip clearance guard (mp_derail link 1736 roof-lip/wall snag)
    check(bool(eval_drop_lip_vertical_clear(118.9, 27.7, 0.90, False, False)), "KG10a clear vertical drop shaft passes")
    check(not bool(eval_drop_lip_vertical_clear(118.9, 27.7, 0.026, False, False)), "KB13a lip-hit vertical drop shaft fails")
    check(bool(eval_drop_lip_horiz_clear(1.0, False, False)), "KG10b clear 24 u horizontal push passes")
    check(not bool(eval_drop_lip_horiz_clear(0.549, False, False)), "KB13b wall-blocked 24 u push (link 1736) fails")
    derail_roof = (900.0, 300.0, 100.0, 968.0, 360.0, 118.9, 0x8000001)
    derail_wall = (988.0, 300.0, 20.0, 1010.0, 370.0, 190.0, 0x8000001)
    lk1736_bad = {"kind": BNA_KIND_DROP, "move_kind": "drop", "center_take": [960.0, 336.0, 118.9], "center_land": [968.0, 336.0, 27.7]}
    lk_clean_8u = {"kind": BNA_KIND_DROP, "move_kind": "drop", "center_take": [960.0, 336.0, 118.9], "center_land": [968.0, 336.0, 27.7]}
    lk_wide_32u = {"kind": BNA_KIND_DROP, "move_kind": "drop", "center_take": [960.0, 336.0, 118.9], "center_land": [992.0, 336.0, 27.7]}
    # Confirm lk1736_bad passes the old a->b sweep (8 u stops short of wall at x=988) yet is caught by drop-lip guard!
    check(
        drop_sweep_clears_solid_brushes(lk1736_bad["center_take"], lk1736_bad["center_land"], [derail_roof, derail_wall]),
        "KB13c precondition: 8 u a->b sweep stops short of x=988 wall",
    )
    check(
        not drop_lip_clears_solid_brushes(lk1736_bad["center_take"], lk1736_bad["center_land"], [derail_roof, derail_wall]),
        "KB14 mp_derail link-1736-style lip+wall V-notch must be rejected by drop-lip guard",
    )
    check(
        drop_lip_clears_solid_brushes(lk_clean_8u["center_take"], lk_clean_8u["center_land"], [derail_roof]),
        "KG10c clean dxy=8 u walk-off drop (no blocking wall within 24 u) must pass",
    )
    check(
        drop_lip_clears_solid_brushes(lk_wide_32u["center_take"], lk_wide_32u["center_land"], [derail_roof]),
        "KG11 wide dxy=32 u drop clearing lip vertically must pass",
    )
    kept_lip, rej_lip = filter_drop_wall_clearance("mp_derail", [lk1736_bad], brushes=[derail_roof, derail_wall])
    check(rej_lip == 1 and not kept_lip, f"KB14b filter_drop_wall_clearance must reject lip+wall V-notch: rej={rej_lip}")
    kept_lip_ok, rej_lip_ok = filter_drop_wall_clearance("mp_derail", [lk_clean_8u, lk_wide_32u], brushes=[derail_roof])
    check(rej_lip_ok == 0 and len(kept_lip_ok) == 2, f"KG10d clean 8u & 32u drops must pass: rej={rej_lip_ok}")

    if fails:
        print("mapstudio layer1_bake selftest FAIL:")
        for f in fails:
            print("  -", f)
        return 1
    print("mapstudio layer1_bake selftest PASS: k=3 mantle 15u solid-brush/hull landing-clearance + k=1 drop wall-pierce & drop-lip clearance + reactive ladder-descend KG+KB OK")
    return 0


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="Map Studio Layer 1 link baker")
    ap.add_argument("--selftest", action="store_true")
    if ap.parse_args().selftest:
        sys.exit(selftest())
