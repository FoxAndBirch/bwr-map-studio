"""Zero-History Pure-DB3 Bare-Map Floor Generator (Stage 0 F2 Prototype).

Generates a BNAV v2/v3 8u floor (.nav) directly from a raw map capture
(.data.bin + .zones.bin + .weap.bin + .tpl) using ONLY pure_db3_world.py +
native nhost.exe --launch traces:
  - ZERO scanned-nav, ZERO floors-v7, ZERO f1237, ZERO 684e8844-cells.json
  - ZERO unicorn / uchost imports
  - ZERO AFFINITY_MASK = 0xFFF3 or 1-core throttles

Algorithm (Coarse-to-Fine Native DB3 Wavefront Flood):
  1. Extract spawn & objective seed positions directly from captured .data.bin.
  2. Snap seeds onto walkable floor via batched native DB3 Down traces.
  3. Phase 1: 32u coarse 3D BFS wavefront from snapped spawns (discovers multi-story
     rooms, bridges, and roofs in ~15-30 batched nhost waves).
  4. Phase 2: Expand every reached 32u cell (+ 1-ring halo) into exact 8u columns,
     run batched native DB3 Down traces (stand + crouch fallback) to find all
     walkable 8u surfaces, and batch-verify all 8-direction walk/glass links.
  5. Phase 3: Run 4 fast 8u boundary-growth waves so narrow doorways/alcoves missed
     by the 32u pass are discovered cleanly.
  6. Run exact 8u BFS from all snapped spawns (pruning unreachable islands), verify
     spawn connectivity, and write BNAV v2/v3 via bnav.pack_floor().
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
import struct
import subprocess
import sys
import tempfile
import time
from collections import defaultdict, deque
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
import ehproto as ep  # noqa: E402
import pure_db3_world as pdw  # noqa: E402

CREATE_NO_WINDOW = 0x08000000
_SUBPROCESS_KW = {"creationflags": CREATE_NO_WINDOW} if sys.platform == "win32" else {}

FIT_MASK = 0x810011
STAND_BOX = ((-15.0, -15.0, 0.0), (15.0, 15.0, 70.0))
CROUCH_BOX = ((-15.0, -15.0, 0.0), (15.0, 15.0, 50.0))
# IW5 CM_BoxTrace requires box height >= 2 * XY radius (30u for +-15u hull); shorter boxes
# underflow capsule half-height and shift reported z_hit upward by (30 - height) u.
FLOOR_FINDER_BOX = ((-15.0, -15.0, 0.0), (15.0, 15.0, 30.0))

_TRACE_VA = 0x50CF40
_SCR_OUT = ep.SCRATCH + 0x100
_SCR_START = ep.SCRATCH + 0x200
_SCR_END = ep.SCRATCH + 0x210
_SCR_BOUNDS = ep.SCRATCH + 0x220

_REQ_DTYPE = np.dtype([
    ("target", "<u4"), ("regs", "<u4", 7), ("fcw", "<u2"), ("z", "<u2"), ("mxcsr", "<u4"),
    ("nargs", "<u4"), ("args", "<u4", 6),
    ("nwrites", "<u4"),
    ("w_start_a", "<u4"), ("w_start_n", "<u4"), ("w_start", "<f4", 3),
    ("w_end_a", "<u4"), ("w_end_n", "<u4"), ("w_end", "<f4", 3),
    ("w_bounds_a", "<u4"), ("w_bounds_n", "<u4"), ("w_bounds", "<f4", 6),
    ("nreads", "<u4"), ("r_a", "<u4"), ("r_n", "<u4"),
    ("nclears", "<u4"), ("c_a", "<u4"), ("c_n", "<u4"),
    ("nrestores", "<u4"), ("flags", "<u4"),
])
_RES_DTYPE = np.dtype([("head", "u1", ep.RESULT_HEAD.size), ("st", "u1", 80), ("raw", "u1", 44)])


def _nhost_box_traces(
    w: pdw.PureDB3World,
    starts: np.ndarray,
    ends: np.ndarray,
    box: tuple[tuple[float, float, float], tuple[float, float, float]] = STAND_BOX,
    *,
    mask: int = FIT_MASK,
    nhost_exe: Path | None = None,
    workers: int = 4,
    chunk_size: int = 100_000,
) -> tuple[np.ndarray, np.ndarray]:
    """Run arbitrary box traces (0x50CF40) via parallel nhost.exe --launch (zero unicorn)."""
    starts = np.ascontiguousarray(starts, dtype=np.float32)
    ends = np.ascontiguousarray(ends, dtype=np.float32)
    n = len(starts)
    if n == 0:
        return np.zeros(0, dtype="<u4"), np.zeros((0, 44), dtype=np.uint8)

    nhost = Path(nhost_exe) if nhost_exe is not None else (ep.HOST_HOME / "bin" / "nhost.exe")
    mn = np.asarray(box[0], dtype=np.float32)
    mx = np.asarray(box[1], dtype=np.float32)
    b_mid = (mn + mx) * np.float32(0.5)
    b_half = (mx - mn) * np.float32(0.5)

    def _run_chunk(span: tuple[int, int]) -> tuple[int, int, np.ndarray, np.ndarray]:
        s0, s1 = span
        m = s1 - s0
        r = np.zeros(m, _REQ_DTYPE)
        r["target"], r["fcw"], r["mxcsr"], r["nargs"] = _TRACE_VA, w.fcw, w.mxcsr, 6
        r["args"] = np.array([_SCR_OUT, _SCR_START, _SCR_END, _SCR_BOUNDS, 2047, mask], "<u4")
        r["nwrites"] = 3
        r["w_start_a"], r["w_start_n"], r["w_start"] = _SCR_START, 12, starts[s0:s1]
        r["w_end_a"], r["w_end_n"], r["w_end"] = _SCR_END, 12, ends[s0:s1]
        r["w_bounds_a"], r["w_bounds_n"] = _SCR_BOUNDS, 24
        r["w_bounds"][:, 0:3] = b_mid
        r["w_bounds"][:, 3:6] = b_half
        r["nreads"], r["r_a"], r["r_n"] = 1, _SCR_OUT, 44
        r["nclears"], r["c_a"], r["c_n"] = 1, _SCR_OUT, 44
        r["flags"] = np.uint32(ep.STRICT)
        r["flags"][::1024] = np.uint32(ep.FRESH | ep.STRICT)

        with tempfile.TemporaryDirectory(prefix="barefloor-") as tmp:
            td = Path(tmp)
            req_p = td / "req.ehq1"
            res_p = td / "res.ehr1"
            with req_p.open("wb") as f:
                f.write(b"EHQ1" + struct.pack("<I", 1 + m))
                f.write(w.base_bytes)
                r.tofile(f)
            cmd = [str(nhost), "--launch"]
            if w.ranges:
                cmd += ["--ranges", ep.ranges_arg(w.ranges)]
            cmd += [str(ep.EXE), str(req_p), str(res_p)]
            proc = subprocess.run(cmd, capture_output=True, text=True, **_SUBPROCESS_KW)
            if proc.returncode != 0 or not res_p.is_file():
                raise RuntimeError(f"nhost failed (rc={proc.returncode}): {proc.stdout[-400:]} {proc.stderr[-200:]}")
            b = res_p.read_bytes()
            assert b[:4] == b"EHR1" and struct.unpack_from("<I", b, 4)[0] == 1 + m
            off = 8 + ep.RESULT_HEAD.size + 80 + sum(sz for _a, sz in w.base.reads)
            out = np.frombuffer(b, _RES_DTYPE, count=m, offset=off)
            st = out["head"][:, 0:4].copy().view("<u4")[:, 0]
            return s0, s1, st, out["raw"].copy()

    # Split across workers only when batch is large enough to amortize launch overhead
    eff_workers = max(1, min(workers, (n + 7999) // 8000))
    step = max(8000, min(chunk_size, (n + eff_workers - 1) // eff_workers))
    spans = [(i, min(n, i + step)) for i in range(0, n, step)]

    status = np.zeros(n, dtype="<u4")
    raw = np.zeros((n, 44), dtype=np.uint8)
    if eff_workers == 1 or len(spans) == 1:
        for sp in spans:
            s0, s1, st, rw = _run_chunk(sp)
            status[s0:s1], raw[s0:s1] = st, rw
    else:
        with concurrent.futures.ThreadPoolExecutor(max_workers=eff_workers) as pool:
            for s0, s1, st, rw in pool.map(_run_chunk, spans):
                status[s0:s1], raw[s0:s1] = st, rw
    if np.any(status != 0):
        bad = int(np.flatnonzero(status != 0)[0])
        raise RuntimeError(f"bare_floor trace faulted on {int(np.sum(status != 0))}/{n} rays (first={bad}, st={status[bad]})")
    return status, raw


def _parse_raw44(raw: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return (frac f32, startsolid bool, walkable bool, is_glass bool, glass_piece u16)."""
    frac = raw[:, 0:4].copy().view("<f4")[:, 0]
    startsolid = (raw[:, 0x28] != 0) | (raw[:, 0x29] != 0)
    walkable = raw[:, 0x2A] != 0
    hit_type = raw[:, 0x1C:0x20].copy().view("<i4")[:, 0]
    is_glass = hit_type == 4
    glass_piece = raw[:, 0x20:0x22].copy().view("<u2")[:, 0]
    return frac, startsolid, walkable, is_glass, glass_piece


def extract_seeds_from_capture(cap: dict[str, Any]) -> tuple[list[tuple[float, float, float]], list[tuple[float, float, float]]]:
    """Return (spawns, all_seeds) from captured .data.bin entities + zones.bin MapEnts mode objectives."""
    ents = pdw.scan_entities(cap["data"])
    spawns: list[tuple[float, float, float]] = []
    for e in ents:
        cls = e["classname"].lower()
        orig = e["origin"]
        if not all(math.isfinite(v) for v in orig) or max(abs(v) for v in orig) < 1.0:
            continue
        if "intermission" in cls:
            continue
        if "spawn" in cls or cls == "info_player_start":
            spawns.append(tuple(float(v) for v in orig))

    if not spawns:
        ps_orig = struct.unpack_from("<3f", cap["t"]["ps"], 0x1C)
        spawns.append(tuple(float(v) for v in ps_orig))

    # Dedup close seeds (within 4 u)
    def _dedup(pts: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
        seen: set[tuple[int, int, int]] = set()
        out = []
        for x, y, z in pts:
            k = (int(round(x / 4.0)), int(round(y / 4.0)), int(round(z / 4.0)))
            if k not in seen:
                seen.add(k)
                out.append((x, y, z))
        return out

    spawns = _dedup(spawns)
    obj_recs = pdw.extract_objectives_from_capture(cap, spawn_points=spawns)
    objectives = [tuple(float(v) for v in o["origin"]) for o in obj_recs]
    all_seeds = _dedup(spawns + objectives)
    return spawns, all_seeds


def _evaluate_objective_reachability(
    objectives: list[dict[str, Any]],
    cells_list: list[tuple[int, int, float, bool]],
    primary_comp: set[int],
    *,
    pitch: float = 8.0,
    max_xy_u: float = 64.0,
    max_z_u: float = 48.0,
) -> dict[str, Any]:
    """Check how many real point objectives lie within <=max_xy_u XY and <=max_z_u Z of the primary 8u component."""
    point_objs = [o for o in objectives if o.get("kind") != "HQ_trigger"]
    if not point_objs:
        return {
            "total": 0,
            "reachable": 0,
            "unreachable_count": 0,
            "reachability_pct": 100.0,
            "unreachable": [],
        }

    # Spatial index over primary-component 8u cells (64u buckets)
    bucket_u = 64.0
    grid: dict[tuple[int, int], list[tuple[float, float, float]]] = {}
    for ci in primary_comp:
        ix, iy, cz, _st = cells_list[ci]
        px, py = float(ix) * pitch, float(iy) * pitch
        grid.setdefault((int(math.floor(px / bucket_u)), int(math.floor(py / bucket_u))), []).append((px, py, float(cz)))

    reachable = 0
    unreachable: list[dict[str, Any]] = []
    r_b = int(math.ceil(max_xy_u / bucket_u)) + 1
    for obj in point_objs:
        ox, oy, oz = (float(obj["origin"][0]), float(obj["origin"][1]), float(obj["origin"][2]))
        bx0 = int(math.floor(ox / bucket_u))
        by0 = int(math.floor(oy / bucket_u))
        hit = False
        best_dxy = 1e9
        best_dz = 1e9
        best_score = 1e18
        for dx in range(-r_b, r_b + 1):
            for dy in range(-r_b, r_b + 1):
                for px, py, pz in grid.get((bx0 + dx, by0 + dy), ()):
                    dxy = math.hypot(ox - px, oy - py)
                    dz = oz - pz
                    if dxy <= max_xy_u and abs(dz) <= max_z_u:
                        hit = True
                        break
                    sc = dxy * dxy + (2.0 * dz) * (2.0 * dz)
                    if sc < best_score:
                        best_score = sc
                        best_dxy = dxy
                        best_dz = dz
                if hit:
                    break
            if hit:
                break
        if hit:
            reachable += 1
        else:
            unreachable.append({
                "kind": obj["kind"],
                "targetname": obj["targetname"],
                "label": obj.get("label", ""),
                "origin": [round(ox, 1), round(oy, 1), round(oz, 1)],
                "nearest_dxy": round(best_dxy, 1) if best_dxy < 1e8 else None,
                "nearest_dz": round(best_dz, 1) if best_dz < 1e8 else None,
            })

    return {
        "total": len(point_objs),
        "reachable": reachable,
        "unreachable_count": len(unreachable),
        "reachability_pct": round(100.0 * reachable / len(point_objs), 2),
        "unreachable": unreachable,
    }


def _snap_points(
    w: pdw.PureDB3World,
    pts: list[tuple[float, float, float]],
    *,
    nhost_exe: Path | None,
    workers: int,
    hazards: Any = None,
) -> list[tuple[float, float, float]]:
    arr = np.asarray(pts, dtype=np.float32)
    s = arr.copy()
    e = arr.copy()
    s[:, 2] += 32.0
    e[:, 2] -= 192.0
    _, raw = _nhost_box_traces(w, s, e, STAND_BOX, nhost_exe=nhost_exe, workers=workers)
    frac, ss, walk, _, _ = _parse_raw44(raw)
    out = []
    snapped_ok = [False] * len(arr)
    for i in range(len(arr)):
        if not ss[i] and frac[i] < 1.0 and walk[i]:
            snapped_ok[i] = True
            z_land = float(s[i, 2] + frac[i] * (e[i, 2] - s[i, 2]))
            pt = (float(arr[i, 0]), float(arr[i, 1]), z_land)
            if hazards is None or hazards.is_safe_point(pt):
                out.append(pt)
    # Fallback crouch snap for any missed seeds
    if not all(snapped_ok):
        _, raw_c = _nhost_box_traces(w, s, e, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
        frac_c, ss_c, walk_c, _, _ = _parse_raw44(raw_c)
        for i in range(len(arr)):
            if not snapped_ok[i]:
                if not ss_c[i] and frac_c[i] < 1.0 and walk_c[i]:
                    z_land = float(s[i, 2] + frac_c[i] * (e[i, 2] - s[i, 2]))
                    pt = (float(arr[i, 0]), float(arr[i, 1]), z_land)
                    if hazards is None or hazards.is_safe_point(pt):
                        out.append(pt)
    return out


def _coarse_32u_flood(
    w: pdw.PureDB3World,
    snapped_seeds: list[tuple[float, float, float]],
    *,
    nhost_exe: Path | None,
    workers: int,
    max_waves: int = 45,
    bounds: tuple[float, float, float, float, float, float] | None = None,
    adj_out: dict[tuple[int, int, int], set[tuple[int, int, int]]] | None = None,
    hazards: Any = None,
) -> dict[tuple[int, int, int], float]:
    """Phase 1: 4-ring super-wavefront 32u 3D BFS flood (cuts ~150 nhost waves to ~15 waves)."""
    P = 32.0
    ZB = 24.0
    RING_R = 4
    CARD4 = ((1, 0), (-1, 0), (0, 1), (0, -1))

    visited: dict[tuple[int, int, int], float] = {}
    probed: dict[tuple[int, int, int], tuple[float, float]] = {}
    surface: dict[tuple[int, int, int], float] = {}
    frontier: list[tuple[int, int, int, float]] = []

    # Map each snapped seed to its nearest clear 32u grid corner(s) reachable from the exact
    # seed point so wall-adjacent spawns (whose nearest rounded 32u center clips inside a wall,
    # e.g. rotated buildings on mp_crossfire) still enter the 32u wavefront cleanly.
    seed_pts: list[tuple[float, float, float]] = []
    for x, y, z in snapped_seeds:
        if bounds is not None:
            if not (bounds[0] <= x <= bounds[1] and bounds[2] <= y <= bounds[3] and bounds[4] <= z <= bounds[5]):
                continue
        if hazards is not None and not hazards.is_safe_point((float(x), float(y), float(z))):
            continue
        seed_pts.append((float(x), float(y), float(z)))

    corner_pairs: list[tuple[int, int, int, float]] = []  # (seed_idx, cx, cy, z)
    pa_sc: list[list[float]] = []
    pb_sc: list[list[float]] = []
    for si, (x, y, z) in enumerate(seed_pts):
        x0 = int(math.floor(x / P))
        y0 = int(math.floor(y / P))
        for cx in (x0, x0 + 1):
            if bounds is not None and not (bounds[0] <= cx * P <= bounds[1]):
                continue
            for cy in (y0, y0 + 1):
                if bounds is not None and not (bounds[2] <= cy * P <= bounds[3]):
                    continue
                corner_pairs.append((si, cx, cy, z))
                pa_sc.append([x, y, z + 2.0])
                pb_sc.append([cx * P, cy * P, z + 2.0])

    seed_added: set[int] = set()
    if corner_pairs:
        _, raw_sc = _nhost_box_traces(
            w,
            np.asarray(pa_sc, dtype=np.float32),
            np.asarray(pb_sc, dtype=np.float32),
            CROUCH_BOX,
            nhost_exe=nhost_exe,
            workers=workers,
        )
        f_sc, ss_sc, _, g_sc, _ = _parse_raw44(raw_sc)
        ok_sc = ((~ss_sc) & (f_sc >= 0.999)) | g_sc
        for idx_sc in np.flatnonzero(ok_sc):
            si, cx, cy, z = corner_pairs[int(idx_sc)]
            if hazards is not None and not hazards.is_safe_point((float(cx * P), float(cy * P), float(z))):
                continue
            zb = int(round(z / ZB))
            k = (cx, cy, zb)
            seed_added.add(si)
            if k not in visited:
                visited[k] = z
                surface[k] = z
                probed[k] = (z, z)
                frontier.append((cx, cy, zb, z))

    for si, (x, y, z) in enumerate(seed_pts):
        if si in seed_added:
            continue
        cx, cy = int(round(x / P)), int(round(y / P))
        zb = int(round(z / ZB))
        k = (cx, cy, zb)
        if k not in visited:
            visited[k] = z
            surface[k] = z
            probed[k] = (z, z)
            frontier.append((cx, cy, zb, z))

    for _super_wave in range(max_waves):
        if not frontier:
            break

        # 1. Expand frontier by a RING_R-cell Chebyshev box (all unprobed columns around frontier Z)
        to_probe: dict[tuple[int, int, int], float] = {}
        patch_keys: set[tuple[int, int, int]] = set()
        for cx, cy, zb, z in frontier:
            patch_keys.add((cx, cy, zb))
            for dx in range(-RING_R, RING_R + 1):
                nx = cx + dx
                if bounds is not None and not (bounds[0] <= nx * P <= bounds[1]):
                    continue
                for dy in range(-RING_R, RING_R + 1):
                    ny = cy + dy
                    if bounds is not None and not (bounds[2] <= ny * P <= bounds[3]):
                        continue
                    qk = (nx, ny, zb)
                    if qk in surface:
                        patch_keys.add(qk)
                    else:
                        pz = probed.get(qk)
                        if pz is None or (z > pz[1] + 4.0) or (z < pz[0] - 8.0):
                            prev_z = to_probe.get(qk)
                            if prev_z is None or z > prev_z:
                                to_probe[qk] = z

        if to_probe:
            items = list(to_probe.items())
            xy = np.array([[k[0] * P, k[1] * P] for k, _ in items], dtype=np.float32)
            zq = np.array([z for _, z in items], dtype=np.float32)
            ds = np.column_stack([xy, zq + 40.0]).astype(np.float32)
            de = np.column_stack([xy, zq - 64.0]).astype(np.float32)
            _, raw_d = _nhost_box_traces(w, ds, de, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
            frac_d, ss_d, walk_d, _, _ = _parse_raw44(raw_d)
            z_land = ds[:, 2] + frac_d * (de[:, 2] - ds[:, 2])
            ok_d = (~ss_d) & (frac_d < 1.0) & walk_d
            # Step 1.1: 30u sphere floor-finder retry for startsolid columns under low-lintel (50-82u) doorways
            ff_idx = np.flatnonzero(ss_d)
            if len(ff_idx) > 0:
                ff_s1 = np.column_stack([xy[ff_idx], zq[ff_idx] + 18.0]).astype(np.float32)
                ff_e1 = np.column_stack([xy[ff_idx], zq[ff_idx] - 24.0]).astype(np.float32)
                _, raw_f1 = _nhost_box_traces(w, ff_s1, ff_e1, FLOOR_FINDER_BOX, nhost_exe=nhost_exe, workers=workers)
                f_f1, ss_f1, wk_f1, _, _ = _parse_raw44(raw_f1)
                z_f = ff_s1[:, 2] + f_f1 * (ff_e1[:, 2] - ff_s1[:, 2])
                ok_f = (~ss_f1) & (f_f1 < 1.0) & wk_f1
                sub_ss = np.flatnonzero(ss_f1)
                if len(sub_ss) > 0:
                    ff_s2 = np.column_stack([xy[ff_idx[sub_ss]], zq[ff_idx[sub_ss]] + 2.0]).astype(np.float32)
                    ff_e2 = np.column_stack([xy[ff_idx[sub_ss]], zq[ff_idx[sub_ss]] - 36.0]).astype(np.float32)
                    _, raw_f2 = _nhost_box_traces(w, ff_s2, ff_e2, FLOOR_FINDER_BOX, nhost_exe=nhost_exe, workers=workers)
                    f_f2, ss_f2, wk_f2, _, _ = _parse_raw44(raw_f2)
                    ok_f2 = (~ss_f2) & (f_f2 < 1.0) & wk_f2
                    ok_f[sub_ss[ok_f2]] = True
                    z_f[sub_ss[ok_f2]] = ff_s2[ok_f2, 2] + f_f2[ok_f2] * (ff_e2[ok_f2, 2] - ff_s2[ok_f2, 2])
                cand_f = np.flatnonzero(ok_f)
                if len(cand_f) > 0:
                    # Verify in-place CROUCH_BOX (50u) headroom at z_land + 0.25u before admitting to coarse graph
                    chk_p = np.column_stack([xy[ff_idx[cand_f]], z_f[cand_f] + 0.25]).astype(np.float32)
                    _, raw_hc = _nhost_box_traces(w, chk_p, chk_p, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
                    clear_hc = (raw_hc[:, 0x28] == 0) & (raw_hc[:, 0x29] == 0)
                    good_f = cand_f[clear_hc]
                    if len(good_f) > 0:
                        ok_d[ff_idx[good_f]] = True
                        z_land[ff_idx[good_f]] = z_f[good_f]
            for i, (qk, _z0) in enumerate(items):
                pz = probed.get(qk)
                if pz is None:
                    probed[qk] = (_z0, _z0)
                else:
                    probed[qk] = (min(pz[0], _z0), max(pz[1], _z0))
                if ok_d[i]:
                    zl = float(z_land[i])
                    if bounds is not None and not (bounds[4] <= zl <= bounds[5]):
                        continue
                    if hazards is not None and not hazards.is_safe_point((float(qk[0] * P), float(qk[1] * P), zl)):
                        continue
                    zb_l = int(round(zl / ZB))
                    sk = (qk[0], qk[1], zb_l)
                    if sk not in surface:
                        surface[sk] = zl
                    patch_keys.add(sk)

        # 2. Gather ALL directed 4-neighbor walk edges inside/touching the active patch
        by_xy: dict[tuple[int, int], list[tuple[int, float]]] = defaultdict(list)
        for pk in patch_keys:
            if pk in surface:
                by_xy[(pk[0], pk[1])].append((pk[2], surface[pk]))

        edges: list[tuple[tuple[int, int, int], tuple[int, int, int], float, float]] = []
        edge_seen: set[tuple[tuple[int, int, int], tuple[int, int, int]]] = set()
        for pk in patch_keys:
            if pk not in surface:
                continue
            cx, cy, zb = pk
            z1 = surface[pk]
            for dx, dy in CARD4:
                for zb2, z2 in by_xy.get((cx + dx, cy + dy), ()):
                    dz = z2 - z1
                    # IW5 walkable slope (nz >= 0.7, 45.57 deg) rises up to 32.65u across a 32u coarse cell
                    # (standard CoD 45 deg staircases rise +32.0u/cell); Phase 2b enforces exact 8u step-up <= 18u.
                    if -48.0 <= dz <= 34.0:
                        nk = (cx + dx, cy + dy, zb2)
                        if nk in visited and pk in visited:
                            continue
                        ek = (pk, nk)
                        if ek not in edge_seen:
                            edge_seen.add(ek)
                            edges.append((pk, nk, z1, z2))

        if not edges:
            break

        # 3. Single batched swept-hull walk verification for all patch edges.
        # Retry failed non-glass edges at +18u (IW5 STEPSIZE) so 32u coarse spans
        # stepping over railroad rails, street curbs, or terrain bumps are still
        # discovered (Phase 2b enforces exact 8u-by-8u walkability afterwards).
        base_z = np.array([max(e[2], e[3]) for e in edges], dtype=np.float32)
        pa = np.array([[e[0][0] * P, e[0][1] * P, base_z[i] + 2.0] for i, e in enumerate(edges)], dtype=np.float32)
        pb = np.array([[e[1][0] * P, e[1][1] * P, base_z[i] + 2.0] for i, e in enumerate(edges)], dtype=np.float32)
        _, raw_w = _nhost_box_traces(w, pa, pb, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
        frac_w, ss_w, _, glass_w, _ = _parse_raw44(raw_w)
        pass_w = ((~ss_w) & (frac_w >= 0.999)) | glass_w

        retry_w = np.flatnonzero(~pass_w)
        if len(retry_w) > 0:
            # Ceiling-clamped coarse step-up retry (matching check_ceiling_clamped_step_up):
            # trace UP from base_z + 0.5 -> base_z + 18.0 with CROUCH_BOX so 50-67u low-lintel
            # doorways over curbs clamp cleanly below the soffit instead of hitting startsolid.
            up_a = pa[retry_w].copy()
            up_b = pa[retry_w].copy()
            up_a[:, 2] = base_z[retry_w] + np.float32(0.5)
            up_b[:, 2] = base_z[retry_w] + np.float32(18.0)
            _, raw_up = _nhost_box_traces(w, up_a, up_b, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
            f_up, ss_up, _, _, _ = _parse_raw44(raw_up)
            z_up = up_a[:, 2] + f_up * np.float32(17.5)
            ok_up = (~ss_up) & (z_up >= base_z[retry_w] + np.float32(0.25))
            sub_u = np.flatnonzero(ok_up)
            if len(sub_u) > 0:
                clamped = f_up[sub_u] < 0.999
                z_sw = np.where(
                    clamped,
                    np.maximum(base_z[retry_w[sub_u]] + np.float32(0.125), z_up[sub_u] - np.float32(0.125)),
                    z_up[sub_u],
                ).astype(np.float32)
                pa_hi = pa[retry_w[sub_u]].copy()
                pb_hi = pb[retry_w[sub_u]].copy()
                pa_hi[:, 2] = z_sw
                pb_hi[:, 2] = z_sw
                _, raw_hi = _nhost_box_traces(w, pa_hi, pb_hi, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
                f_hi, ss_hi, _, g_hi, _ = _parse_raw44(raw_hi)
                pass_w[retry_w[sub_u]] = ((~ss_hi) & (f_hi >= 0.999)) | g_hi

        adj: dict[tuple[int, int, int], list[tuple[int, int, int]]] = defaultdict(list)
        for i in np.flatnonzero(pass_w):
            u, v, _, _ = edges[int(i)]
            adj[u].append(v)
            if adj_out is not None:
                adj_out[u].add(v)
                adj_out[v].add(u)

        # 4. Local BFS through verified edges starting from current frontier
        q = deque((cx, cy, zb) for cx, cy, zb, _ in frontier)
        newly_reached: list[tuple[int, int, int, float]] = []
        while q:
            u = q.popleft()
            for v in adj.get(u, ()):
                if v in visited:
                    continue
                zl = surface[v]
                dup = False
                for d_zb in (-1, 0, 1):
                    z_ex = visited.get((v[0], v[1], v[2] + d_zb))
                    if z_ex is not None and abs(z_ex - zl) < 16.0:
                        dup = True
                        break
                if not dup:
                    visited[v] = zl
                    q.append(v)
                    newly_reached.append((v[0], v[1], v[2], zl))

        # Only cells at the boundary (having an unprobed neighbor) remain in the next frontier
        next_frontier: list[tuple[int, int, int, float]] = []
        for cx, cy, zb, zl in newly_reached:
            for dx, dy in CARD4:
                if (cx + dx, cy + dy, zb) not in visited:
                    next_frontier.append((cx, cy, zb, zl))
                    break
        frontier = next_frontier

    return visited


def _select_island_mantle_candidates(
    coarse: dict[tuple[int, int, int], float],
    coarse_adj: dict[tuple[int, int, int], set[tuple[int, int, int]]],
    snapped_spawns: list[tuple[float, float, float]],
    mantle_faces: list[dict[str, Any]],
    *,
    halo_xy: float = 144.0,
    halo_z: float = 96.0,
    max_cands: int = 256,
) -> tuple[list[tuple[float, float, float, float]], tuple[float, float, float, float, float, float] | None]:
    """Select standable mantle-top candidates strictly around disconnected spawn islands.

    Returns (candidates[(bx, by, zmax, front_z)], flood_bounds_or_none).
    When all snapped spawns already share one walked coarse component, returns ([], None).
    """
    if not coarse or not snapped_spawns or not mantle_faces:
        return [], None

    P = 32.0
    c_by_xy: dict[tuple[int, int], list[tuple[tuple[int, int, int], float]]] = defaultdict(list)
    min_gx, max_gx = 1e9, -1e9
    min_gy, max_gy = 1e9, -1e9
    min_gz, max_gz = 1e9, -1e9
    for k, zc in coarse.items():
        c_by_xy[(k[0], k[1])].append((k, zc))
        wx, wy = k[0] * P, k[1] * P
        if wx < min_gx:
            min_gx = wx
        if wx > max_gx:
            max_gx = wx
        if wy < min_gy:
            min_gy = wy
        if wy > max_gy:
            max_gy = wy
        if zc < min_gz:
            min_gz = zc
        if zc > max_gz:
            max_gz = zc

    # Snap each spawn to its nearest coarse cell
    spawn_keys: list[tuple[int, int, int]] = []
    for sx, sy, sz in snapped_spawns:
        cx0, cy0 = int(round(sx / P)), int(round(sy / P))
        best_k = None
        best_d2 = 1e18
        for dcx in (-1, 0, 1):
            for dcy in (-1, 0, 1):
                for k, zc in c_by_xy.get((cx0 + dcx, cy0 + dcy), ()):
                    dz = abs(zc - sz)
                    if dz <= 48.0:
                        d2 = (k[0] * P - sx) ** 2 + (k[1] * P - sy) ** 2 + dz * dz
                        if d2 < best_d2:
                            best_d2 = d2
                            best_k = k
        if best_k is not None:
            spawn_keys.append(best_k)

    if not spawn_keys:
        return [], None

    # Find connected components of coarse cells containing spawns using verified coarse walk edges
    comp_of: dict[tuple[int, int, int], int] = {}
    comp_cells: list[list[tuple[int, int, int]]] = []
    comp_spawn_cnt: list[int] = []
    for sk in spawn_keys:
        if sk in comp_of:
            comp_spawn_cnt[comp_of[sk]] += 1
            continue
        cid = len(comp_cells)
        vis = {sk}
        q = deque([sk])
        while q:
            u = q.popleft()
            for v in coarse_adj.get(u, ()):
                if v in coarse and v not in vis:
                    vis.add(v)
                    q.append(v)
        for k in vis:
            comp_of[k] = cid
        comp_cells.append(list(vis))
        comp_spawn_cnt.append(1)

    if len(comp_cells) <= 1:
        return [], None

    primary_cid = max(range(len(comp_cells)), key=lambda i: (comp_spawn_cnt[i], len(comp_cells[i])))
    iso_boxes: list[tuple[float, float, float, float, float, float]] = []
    for cid, cells_c in enumerate(comp_cells):
        if cid == primary_cid:
            continue
        xs_c = [k[0] * P for k in cells_c]
        ys_c = [k[1] * P for k in cells_c]
        zs_c = [coarse[k] for k in cells_c]
        iso_boxes.append((
            min(xs_c) - halo_xy,
            max(xs_c) + halo_xy,
            min(ys_c) - halo_xy,
            max(ys_c) + halo_xy,
            min(zs_c) - halo_z,
            max(zs_c) + halo_z,
        ))

    if not iso_boxes:
        return [], None

    g_lo_x, g_hi_x = min_gx - 64.0, max_gx + 64.0
    g_lo_y, g_hi_y = min_gy - 64.0, max_gy + 64.0
    g_lo_z, g_hi_z = min_gz - 64.0, max_gz + 72.0

    def _in_iso_halo(x: float, y: float, z: float) -> bool:
        return any(
            b[0] <= x <= b[1] and b[2] <= y <= b[3] and b[4] <= z <= b[5]
            for b in iso_boxes
        )

    cands: dict[tuple[int, int, int], tuple[float, float, float, float]] = {}
    for f in mantle_faces:
        nh = f["normal"]
        c = f["centre"]
        hw = float(f["half_width"])
        zmin, zmax = float(f["zmin"]), float(f["zmax"])
        if zmax - zmin < 12.0 or zmax > g_hi_z:
            continue
        # Quick coarse reject if face center + half_width cannot intersect any isolated halo
        if not any(
            (b[0] - hw) <= float(c[0]) <= (b[1] + hw)
            and (b[2] - hw) <= float(c[1]) <= (b[3] + hw)
            and b[4] <= zmax
            and zmin <= b[5]
            for b in iso_boxes
        ):
            continue

        tx, ty = float(-nh[1]), float(nh[0])
        n_samp = max(1, min(7, int(round((2.0 * hw) / 32.0)) + 1))
        offsets = [0.0] if n_samp == 1 else np.linspace(-max(0.0, hw - 8.0), max(0.0, hw - 8.0), n_samp).tolist()
        for off in offsets:
            pfx = float(c[0]) + tx * float(off)
            pfy = float(c[1]) + ty * float(off)
            if not _in_iso_halo(pfx, pfy, zmax):
                continue

            # Front reachability check: walked coarse cell in front (+nh) within valid mantle rise 18..66u
            front_z: float | None = None
            for fd in (20.0, 32.0):
                fx, fy = pfx + float(nh[0]) * fd, pfy + float(nh[1]) * fd
                fcx, fcy = int(round(fx / P)), int(round(fy / P))
                for dcx in (-1, 0, 1):
                    for dcy in (-1, 0, 1):
                        for _k, zc in c_by_xy.get((fcx + dcx, fcy + dcy), ()):
                            rise = zmax - zc
                            if 18.0 <= rise <= 66.0:
                                front_z = zc
                                break
                        if front_z is not None:
                            break
                    if front_z is not None:
                        break
                if front_z is not None:
                    break
            if front_z is None:
                continue

            # Candidate standable top behind face (-nh), strictly inside playable bounds & not yet walked
            for bd in (16.0, 28.0):
                bx, by = pfx - float(nh[0]) * bd, pfy - float(nh[1]) * bd
                if not (g_lo_x <= bx <= g_hi_x and g_lo_y <= by <= g_hi_y):
                    continue
                bcx, bcy = int(round(bx / P)), int(round(by / P))
                if any(abs(zc - zmax) <= 24.0 for _k, zc in c_by_xy.get((bcx, bcy), ())):
                    continue
                key = (int(round(bx / 24.0)), int(round(by / 24.0)), int(round(zmax / 24.0)))
                if key not in cands:
                    cands[key] = (bx, by, zmax, front_z)
                    if len(cands) >= max_cands:
                        break
            if len(cands) >= max_cands:
                break
        if len(cands) >= max_cands:
            break

    if not cands:
        return [], None

    # Bounded secondary flood box: union of isolated halos (+48u), clamped to global playable bounds
    f_bounds = (
        max(g_lo_x, min(b[0] for b in iso_boxes) - 48.0),
        min(g_hi_x, max(b[1] for b in iso_boxes) + 48.0),
        max(g_lo_y, min(b[2] for b in iso_boxes) - 48.0),
        min(g_hi_y, max(b[3] for b in iso_boxes) + 48.0),
        max(g_lo_z, min(b[4] for b in iso_boxes) - 32.0),
        min(g_hi_z, max(b[5] for b in iso_boxes) + 32.0),
    )
    return list(cands.values()), f_bounds


def _find_reachable_ladder_top_seeds(
    coarse: dict[tuple[int, int, int], float],
    ladder_faces: list[dict[str, Any]],
) -> list[tuple[float, float, float]]:
    """Return top-of-ladder seeds ONLY for ladders whose bottom is reached by the spawn-seeded 32u floor.

    Prevents out-of-bounds decorative ladders outside the map perimeter (e.g. mp_shipment's watchtower
    outside the north fence) from seeding unplayable background terrain.
    """
    if not ladder_faces or not coarse:
        return []
    coarse_xy: dict[tuple[int, int], list[float]] = defaultdict(list)
    for (cx, cy, _zb), zc in coarse.items():
        coarse_xy[(cx, cy)].append(float(zc))

    seeds: list[tuple[float, float, float]] = []
    for f in ladder_faces:
        nh = f["normal"]
        c = f["centre"]
        zmin, zmax = float(f["z"][0]), float(f["z"][1])
        if zmax - zmin < 24.0:
            continue
        zmid = float(f.get("zmid", 0.5 * (zmin + zmax)))
        lean = float(f.get("lean", 0.0))
        cb = c + nh * (lean * (zmin - zmid))
        # Check whether the ladder bottom sits on the spawn-reached 32u floor
        bot_reached = False
        for dist in (20.0, 28.0, 36.0, 48.0):
            bx = float(cb[0] + nh[0] * dist)
            by = float(cb[1] + nh[1] * dist)
            gx, gy = int(round(bx / 32.0)), int(round(by / 32.0))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for zc in coarse_xy.get((gx + dx, gy + dy), ()):
                        if abs(zc - zmin) <= 56.0:
                            bot_reached = True
                            break
                    if bot_reached:
                        break
                if bot_reached:
                    break
            if bot_reached:
                break
        if not bot_reached:
            continue
        ct = c + nh * (lean * (zmax - zmid))
        seeds.append((float(ct[0] - nh[0] * 24.0), float(ct[1] - nh[1] * 24.0), zmax + 12.0))
    return seeds


def _find_reachable_mantle_top_seeds(
    w: pdw.PureDB3World,
    coarse: dict[tuple[int, int, int], float],
    coarse_adj: dict[tuple[int, int, int], set[tuple[int, int, int]]],
    snapped_spawns: list[tuple[float, float, float]],
    mantle_faces: list[dict[str, Any]],
    *,
    nhost_exe: Path | None,
    workers: int,
) -> tuple[list[tuple[float, float, float]], tuple[float, float, float, float, float, float] | None]:
    """Verify standable SURF_MANTLE ledge tops bridging disconnected spawn islands."""
    cands, f_bounds = _select_island_mantle_candidates(
        coarse, coarse_adj, snapped_spawns, mantle_faces
    )
    if not cands:
        return [], None

    starts = np.array([[x, y, zm + 16.0] for x, y, zm, _ in cands], dtype=np.float32)
    ends = np.array([[x, y, zm - 20.0] for x, y, zm, _ in cands], dtype=np.float32)
    _, raw = _nhost_box_traces(w, starts, ends, STAND_BOX, nhost_exe=nhost_exe, workers=workers)
    frac, ss, walk, _, _ = _parse_raw44(raw)

    seeds: list[tuple[float, float, float]] = []
    for i, (bx, by, zm, fz) in enumerate(cands):
        if (not ss[i]) and frac[i] < 1.0 and walk[i]:
            zt = float(starts[i, 2] + frac[i] * (ends[i, 2] - starts[i, 2]))
            rise = zt - fz
            if (zm - 16.0) <= zt <= (zm + 12.0) and 18.0 <= rise <= 66.0:
                seeds.append((bx, by, zt))
    return seeds, f_bounds


def _merge_phase2_8u_cells(
    q_items: list[tuple[tuple[int, int, int], float]],
    ok_s: np.ndarray,
    z_s: np.ndarray,
    ok_c: np.ndarray,
    z_c: np.ndarray,
    *,
    pitch: float = 8.0,
    hazards: Any = None,
    ok_ff: np.ndarray | None = None,
    z_ff: np.ndarray | None = None,
) -> tuple[dict[tuple[int, int], list[tuple[float, bool]]], int]:
    """Merge Phase 2 8u column hits, deduping within 12u and rejecting any point overlapping hazards.

    Floor-finder hits (ok_ff) are merged with is_stand=False and returned in their own layer list;
    use _merge_phase2_8u_cells_with_ff() when the caller needs per-cell floor-finder provenance for
    bidirectional stand/crouch promotion in _verify_8u_cell_headroom().
    """
    by_xy_ext, haz_rej = _merge_phase2_8u_cells_with_ff(
        q_items, ok_s, z_s, ok_c, z_c, pitch=pitch, hazards=hazards, ok_ff=ok_ff, z_ff=z_ff,
    )
    by_xy: dict[tuple[int, int], list[tuple[float, bool]]] = {
        k: [(zl, st) for zl, st, _ff in layers] for k, layers in by_xy_ext.items()
    }
    return by_xy, haz_rej


def _merge_phase2_8u_cells_with_ff(
    q_items: list[tuple[tuple[int, int, int], float]],
    ok_s: np.ndarray,
    z_s: np.ndarray,
    ok_c: np.ndarray,
    z_c: np.ndarray,
    *,
    pitch: float = 8.0,
    hazards: Any = None,
    ok_ff: np.ndarray | None = None,
    z_ff: np.ndarray | None = None,
) -> tuple[dict[tuple[int, int], list[tuple[float, bool, bool]]], int]:
    """Merge Phase 2 8u column hits -> {(ix, iy): [(z_land, is_stand, from_floor_finder)]}."""
    by_xy: dict[tuple[int, int], list[tuple[float, bool, bool]]] = defaultdict(list)
    hazard_rejected = 0
    has_ff = ok_ff is not None and z_ff is not None
    for i, ((ix, iy, _zb), _zq) in enumerate(q_items):
        if ok_s[i]:
            zl, is_stand, is_ff = float(z_s[i]), True, False
        elif ok_c[i]:
            zl, is_stand, is_ff = float(z_c[i]), False, False
        elif has_ff and ok_ff[i]:
            zl, is_stand, is_ff = float(z_ff[i]), False, True
        else:
            continue
        if hazards is not None and not hazards.is_safe_point((float(ix) * pitch, float(iy) * pitch, zl)):
            hazard_rejected += 1
            continue
        layers = by_xy[(ix, iy)]
        merged = False
        for li, (ez, est, eff) in enumerate(layers):
            if abs(ez - zl) < 12.0:
                if is_stand and not est:
                    layers[li] = (zl, True, False)
                elif not is_ff and eff:
                    layers[li] = (zl, is_stand, False)
                merged = True
                break
        if not merged:
            layers.append((zl, is_stand, is_ff))
    return by_xy, hazard_rejected


# Upward step bounds for 8u WALKED edges: IW5 STEPSIZE is 18.0 u; ceiling-clamped
# PM_StepSlideMove (trace-UP-then-sweep) audits all upward edges in (8.0, 18.0].
STEP_UP_MAX_U = 18.0
STEP_UP_CHECK_MIN_DZ = 8.0


def check_ceiling_clamped_step_up(
    world: Any,
    xy_src: np.ndarray,
    xy_dst: np.ndarray,
    z_src: np.ndarray,
    z_dst: np.ndarray,
    want_stand: np.ndarray,
    *,
    nhost_exe: Path | None = None,
    workers: int = 4,
) -> np.ndarray:
    """Shared IW5 PM_StepSlideMove ceiling-clamped step-up audit (bare_floor.py + stamp_nav_stance.py).

    For each upward edge (8.0 < z_dst - z_src <= 18.0):
      (a) Trace UP (x_c, y_c, z_src + 0.5) -> (x_c, y_c, z_src + 18.0) with active hull ->
          z_up = (z_src + 0.5) + frac_up * 17.5.
      (b) Require (~startsolid_up) & (z_up >= z_dst + 0.25).
      (c) Sweep horizontally (x_c, y_c, z_sweep) -> (x_v, y_v, z_sweep) where z_sweep steps
          0.125 u below z_up if clamped by a ceiling (avoiding coplanar ceiling graze) while
          staying >= z_dst + 0.125; require (~startsolid) & (frac >= 0.999).
      (d) If STAND_BOX fails (b) or (c), retry (a)-(c) with CROUCH_BOX.

    Returns uint8 array per edge:
      1 (bnav.STANCE_STAND)  -> clears standing
      2 (bnav.STANCE_CROUCH) -> clears crouched only
      0                      -> blocked even crouched (forbid / demote to WALL)
    """
    m = len(z_src)
    out = np.zeros(m, dtype=np.uint8)
    if m == 0:
        return out

    def _run_hull(idxs: np.ndarray, box: tuple[tuple[float, float, float], tuple[float, float, float]]) -> np.ndarray:
        k = len(idxs)
        passed = np.zeros(k, dtype=bool)
        if k == 0:
            return passed
        xs = xy_src[idxs]
        xd = xy_dst[idxs]
        zs = z_src[idxs]
        zd = z_dst[idxs]
        # (a) Trace UP from z_src + 0.5 to z_src + 18.0
        up_a = np.column_stack([xs, zs + 0.5]).astype(np.float32)
        up_b = np.column_stack([xs, zs + 18.0]).astype(np.float32)
        _, raw_up = _nhost_box_traces(world, up_a, up_b, box, nhost_exe=nhost_exe, workers=workers)
        f_up, ss_up, _, _, _ = _parse_raw44(raw_up)
        z_up = (zs + 0.5) + f_up * 17.5
        # (b) Require clearance above destination floor
        ok_up = (~ss_up) & (z_up >= zd + 0.25)
        sub = np.flatnonzero(ok_up)
        if len(sub) == 0:
            return passed
        # (c) Sweep horizontally at ceiling-clamped z_sweep
        clamped = f_up[sub] < 0.999
        z_sw = np.where(clamped, np.maximum(zd[sub] + 0.125, z_up[sub] - 0.125), z_up[sub]).astype(np.float32)
        sw_a = np.column_stack([xs[sub], z_sw]).astype(np.float32)
        sw_b = np.column_stack([xd[sub], z_sw]).astype(np.float32)
        _, raw_sw = _nhost_box_traces(world, sw_a, sw_b, box, nhost_exe=nhost_exe, workers=workers)
        f_sw, ss_sw, _, _, _ = _parse_raw44(raw_sw)
        ok_sw = (~ss_sw) & (f_sw >= 0.999)
        passed[sub[ok_sw]] = True
        return passed

    st_idx = np.flatnonzero(want_stand)
    retry_crouch_list: list[np.ndarray] = []
    if len(st_idx) > 0:
        ok_st = _run_hull(st_idx, STAND_BOX)
        out[st_idx[ok_st]] = bnav.STANCE_STAND
        if not bool(ok_st.all()):
            retry_crouch_list.append(st_idx[~ok_st])

    cr_init = np.flatnonzero(~want_stand)
    if len(cr_init) > 0:
        retry_crouch_list.append(cr_init)

    if retry_crouch_list:
        cr_idx = np.concatenate(retry_crouch_list)
        ok_cr = _run_hull(cr_idx, CROUCH_BOX)
        out[cr_idx[ok_cr]] = bnav.STANCE_CROUCH

    return out


def _verify_8u_cell_headroom(
    world: Any,
    cells_list: list[tuple[int, int, float, bool]],
    *,
    pitch: float = 8.0,
    nhost_exe: Path | None = None,
    workers: int = 4,
    ff_mask: np.ndarray | None = None,
) -> tuple[list[tuple[int, int, float, bool]], dict[str, int]]:
    """Verify in-place STAND (70u) / CROUCH (50u) headroom at z+0.25 for every 8u cell.

    Catches low ceilings/overhangs where the downward trace started above or slid under
    a 50..69u soffit (demoted to crouch-only) or a <50u wedge trap (dropped).
    For floor-finder cells (ff_mask[i] == True), check is bidirectional: test STAND_BOX (70u)
    first (promoting to stand if clear, e.g. 73.8u doorways), else CROUCH_BOX (50u), else drop.
    """
    if not cells_list:
        return [], {"stand_demoted_crouch": 0, "dropped_under_50u": 0, "ff_promoted_stand": 0, "ff_kept_crouch": 0}
    pts = np.array([[c[0] * pitch, c[1] * pitch, c[2] + 0.25] for c in cells_list], dtype=np.float32)
    is_st = np.array([bool(c[3]) for c in cells_list], dtype=bool)
    is_ff = np.asarray(ff_mask, dtype=bool) if ff_mask is not None else np.zeros(len(cells_list), dtype=bool)
    keep = np.ones(len(cells_list), dtype=bool)

    # 1. Check all stand-flagged cells AND all floor-finder cells in-place with STAND_BOX (70u)
    st_test_idx = np.flatnonzero(is_st | is_ff)
    demoted = 0
    ff_promoted = 0
    if len(st_test_idx) > 0:
        _, raw_s = _nhost_box_traces(world, pts[st_test_idx], pts[st_test_idx], STAND_BOX, nhost_exe=nhost_exe, workers=workers)
        solid_s = (raw_s[:, 0x28] != 0) | (raw_s[:, 0x29] != 0)
        for pos_k, ci in enumerate(st_test_idx.tolist()):
            if is_ff[ci]:
                if not solid_s[pos_k]:
                    is_st[ci] = True
                    ff_promoted += 1
                else:
                    is_st[ci] = False
            elif solid_s[pos_k]:
                is_st[ci] = False
                demoted += 1

    # 2. Check all non-stand cells in-place with CROUCH_BOX (50u); drop any <50u trap
    cr_idx = np.flatnonzero(~is_st)
    dropped = 0
    if len(cr_idx) > 0:
        _, raw_c = _nhost_box_traces(world, pts[cr_idx], pts[cr_idx], CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
        solid_c = (raw_c[:, 0x28] != 0) | (raw_c[:, 0x29] != 0)
        if bool(solid_c.any()):
            bad_cr = cr_idx[solid_c]
            keep[bad_cr] = False
            dropped = int(len(bad_cr))

    ff_kept_crouch = int(np.sum(is_ff & keep & (~is_st)))
    out = [
        (cells_list[i][0], cells_list[i][1], cells_list[i][2], bool(is_st[i]))
        for i in range(len(cells_list))
        if keep[i]
    ]
    return out, {
        "stand_demoted_crouch": demoted,
        "dropped_under_50u": dropped,
        "ff_promoted_stand": ff_promoted,
        "ff_kept_crouch": ff_kept_crouch,
    }


def _phase2_floor_finder_retry(
    world: Any,
    q_xy: np.ndarray,
    q_z: np.ndarray,
    ss_s: np.ndarray,
    ss_c: np.ndarray,
    *,
    nhost_exe: Path | None = None,
    workers: int = 4,
) -> tuple[np.ndarray, np.ndarray]:
    """Step 1.1: 30u sphere floor-finder retry ONLY for Phase 2 columns where BOTH primary passes hit startsolid."""
    n = len(q_xy)
    ok_ff = np.zeros(n, dtype=bool)
    z_ff = np.zeros(n, dtype=np.float32)
    ff_idx = np.flatnonzero(ss_s & ss_c)
    if len(ff_idx) == 0:
        return ok_ff, z_ff
    s1 = np.column_stack([q_xy[ff_idx], q_z[ff_idx] + 18.0]).astype(np.float32)
    e1 = np.column_stack([q_xy[ff_idx], q_z[ff_idx] - 24.0]).astype(np.float32)
    _, raw1 = _nhost_box_traces(world, s1, e1, FLOOR_FINDER_BOX, nhost_exe=nhost_exe, workers=workers)
    f1, ss1, wk1, _, _ = _parse_raw44(raw1)
    hit1 = (~ss1) & (f1 < 1.0) & wk1
    if bool(hit1.any()):
        ok_ff[ff_idx[hit1]] = True
        z_ff[ff_idx[hit1]] = s1[hit1, 2] + f1[hit1] * (e1[hit1, 2] - s1[hit1, 2])
    sub2 = np.flatnonzero(ss1)
    if len(sub2) > 0:
        idx2 = ff_idx[sub2]
        s2 = np.column_stack([q_xy[idx2], q_z[idx2] + 2.0]).astype(np.float32)
        e2 = np.column_stack([q_xy[idx2], q_z[idx2] - 36.0]).astype(np.float32)
        _, raw2 = _nhost_box_traces(world, s2, e2, FLOOR_FINDER_BOX, nhost_exe=nhost_exe, workers=workers)
        f2, ss2, wk2, _, _ = _parse_raw44(raw2)
        hit2 = (~ss2) & (f2 < 1.0) & wk2
        if bool(hit2.any()):
            ok_ff[idx2[hit2]] = True
            z_ff[idx2[hit2]] = s2[hit2, 2] + f2[hit2] * (e2[hit2, 2] - s2[hit2, 2])
    return ok_ff, z_ff


def _erode_lethal_cliff_rims(
    world: Any,
    cells_list: list[tuple[int, int, float, bool]],
    xy_to_indices: dict[tuple[int, int], list[int]],
    to_arr: np.ndarray,
    code_arr: np.ndarray,
    *,
    hazards: Any = None,
    protected_cells: set[int] | None = None,
    pitch: float = 8.0,
    nhost_exe: Path | None = None,
    workers: int = 4,
    cliff_drop_u: float = 180.0,
    waist_drop_u: float = 96.0,
) -> tuple[set[int], dict[str, int]]:
    """Step 1.3: General lethal-cliff-rim margin eroding 1-2 cell unrailed lips overlooking trigger_hurt or >180u cliffs.

    Detects walkable cells with an open cardinal EDGE (no wall/railing blocking a 16u horizontal step-out)
    whose downward landing at 16u out either misses (>256u void), drops >180u, lands inside a trigger_hurt
    AABB, or hits a non-walkable sheer rock crevice with no walkable lower floor within [z-180, z-18].
    Preserves guarded railings, interior drops/balconies with valid lower floors, spawns, and narrow flat bridges.
    """
    n_raw = len(cells_list)
    prot = protected_cells or set()
    if n_raw == 0:
        return set(), {"edge_probes": 0, "lethal_edges": 0, "ring1_eroded": 0, "ring2_eroded": 0}

    # 1. Gather cardinal open-EDGE candidates (d in 0, 2, 4, 6 -> E, N, W, S) where no walkable cell exists within 180u below
    cand_c: list[int] = []
    cand_dx: list[int] = []
    cand_dy: list[int] = []
    card_dirs = (0, 2, 4, 6)
    for ci, (ix, iy, z, _st) in enumerate(cells_list):
        if ci in prot:
            continue
        for d in card_dirs:
            if int(code_arr[ci, d]) != bnav.EDGE:
                continue
            dx, dy = bnav.DIRS[d]
            # If there is already a walkable cell within 1-3 cells (8-24u) in this direction within [z-180, z+18], skip!
            has_lower = False
            for step in (1, 2, 3):
                for nbi in xy_to_indices.get((ix + dx * step, iy + dy * step), ()):
                    dz = cells_list[nbi][2] - z
                    if -cliff_drop_u <= dz <= 18.0:
                        has_lower = True
                        break
                if has_lower:
                    break
            if not has_lower:
                cand_c.append(ci)
                cand_dx.append(dx)
                cand_dy.append(dy)

    if not cand_c:
        return set(), {"edge_probes": 0, "lethal_edges": 0, "ring1_eroded": 0, "ring2_eroded": 0, "bridge_protected": 0, "waist_prop_saved": 0}

    m = len(cand_c)
    c_arr = np.asarray(cand_c, dtype=np.int32)
    dx_arr = np.asarray(cand_dx, dtype=np.float32)
    dy_arr = np.asarray(cand_dy, dtype=np.float32)
    cx = np.array([cells_list[i][0] * pitch for i in cand_c], dtype=np.float32)
    cy = np.array([cells_list[i][1] * pitch for i in cand_c], dtype=np.float32)
    cz = np.array([cells_list[i][2] for i in cand_c], dtype=np.float32)

    # 2. Horizontal step-out check (16u at z+4u with CROUCH_BOX): walls/railings block this -> 0 false positives!
    step_out = np.float32(2.0 * pitch)
    ox = cx + dx_arr * step_out
    oy = cy + dy_arr * step_out
    hs = np.column_stack([cx, cy, cz + 4.0]).astype(np.float32)
    he = np.column_stack([ox, oy, cz + 4.0]).astype(np.float32)
    _, raw_h = _nhost_box_traces(world, hs, he, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
    fh, ssh, _, _, _ = _parse_raw44(raw_h)
    open_idx = np.flatnonzero((~ssh) & (fh >= 0.999))
    if len(open_idx) == 0:
        return set(), {"edge_probes": m, "lethal_edges": 0, "ring1_eroded": 0, "ring2_eroded": 0, "bridge_protected": 0, "waist_prop_saved": 0}

    # 3. Downward drop check at open step-out points (16u out): z+4 -> z-256 with FLOOR_FINDER_BOX
    ds = np.column_stack([ox[open_idx], oy[open_idx], cz[open_idx] + 4.0]).astype(np.float32)
    de = np.column_stack([ox[open_idx], oy[open_idx], cz[open_idx] - 256.0]).astype(np.float32)
    _, raw_d = _nhost_box_traces(world, ds, de, FLOOR_FINDER_BOX, nhost_exe=nhost_exe, workers=workers)
    fd, ssd, wkd, _, _ = _parse_raw44(raw_d)
    z_hit = ds[:, 2] + fd * (de[:, 2] - ds[:, 2])

    ring1_raw: set[int] = set()
    lethal_dirs: dict[int, set[tuple[int, int]]] = defaultdict(set)
    nonwalk_check: list[int] = []  # indices into open_idx needing a 32u follow-up probe to distinguish crevices vs waist-high props
    lethal_edges = 0
    for k_pos, oi in enumerate(open_idx.tolist()):
        ci = int(c_arr[oi])
        px, py, z0 = float(ox[oi]), float(oy[oi]), float(cz[oi])
        is_lethal = False
        if (not ssd[k_pos]) and fd[k_pos] >= 0.999:
            is_lethal = True  # sheer >256u abyss / OOB drop
        elif (not ssd[k_pos]) and (z0 - float(z_hit[k_pos])) > cliff_drop_u:
            is_lethal = True  # >180u fatal cliff
        elif (not ssd[k_pos]) and hazards is not None and not hazards.is_safe_point((px, py, float(z_hit[k_pos]))):
            is_lethal = True  # drops into trigger_hurt / kill plane
        elif hazards is not None and not hazards.is_safe_point((px, py, z0)):
            is_lethal = True  # steps directly into side trigger_hurt (minefield/OOB)
        elif (not ssd[k_pos]) and (not wkd[k_pos]) and (z0 - float(z_hit[k_pos])) >= 24.0:
            if (z0 - float(z_hit[k_pos])) <= waist_drop_u:
                nonwalk_check.append(oi)
            else:
                is_lethal = True  # deep >waist_drop_u non-walkable rock crevice / overhang
        if is_lethal:
            lethal_edges += 1
            ring1_raw.add(ci)
            lethal_dirs[ci].add((int(dx_arr[oi]), int(dy_arr[oi])))

    # 3b. Follow-up 32u outward probe ONLY for non-walkable >=24u hits: distinguishes harmless waist-high
    #     crate/rock prop bevels (which land on safe walkable ground 32u out) from sheer rock crevices (e8 pattern).
    waist_prop_saved = 0
    if nonwalk_check:
        nw_arr = np.asarray(nonwalk_check, dtype=np.int32)
        ox2 = cx[nw_arr] + dx_arr[nw_arr] * np.float32(4.0 * pitch)
        oy2 = cy[nw_arr] + dy_arr[nw_arr] * np.float32(4.0 * pitch)
        ds2 = np.column_stack([ox2, oy2, cz[nw_arr] + 4.0]).astype(np.float32)
        de2 = np.column_stack([ox2, oy2, cz[nw_arr] - 256.0]).astype(np.float32)
        _, raw_d2 = _nhost_box_traces(world, ds2, de2, FLOOR_FINDER_BOX, nhost_exe=nhost_exe, workers=workers)
        fd2, ssd2, wkd2, _, _ = _parse_raw44(raw_d2)
        z_hit2 = ds2[:, 2] + fd2 * (de2[:, 2] - ds2[:, 2])
        for j_pos, oi in enumerate(nonwalk_check):
            ci = int(c_arr[oi])
            z0 = float(cz[oi])
            px2, py2, zh2 = float(ox2[j_pos]), float(oy2[j_pos]), float(z_hit2[j_pos])
            safe_landing_32u = (
                (not ssd2[j_pos])
                and (fd2[j_pos] < 0.999)
                and bool(wkd2[j_pos])
                and ((z0 - zh2) <= waist_drop_u)
                and (hazards is None or hazards.is_safe_point((px2, py2, zh2)))
            )
            if safe_landing_32u:
                waist_prop_saved += 1
            else:
                lethal_edges += 1
                ring1_raw.add(ci)
                lethal_dirs[ci].add((int(dx_arr[oi]), int(dy_arr[oi])))

    if not ring1_raw:
        return set(), {"edge_probes": m, "lethal_edges": 0, "ring1_eroded": 0, "ring2_eroded": 0, "bridge_protected": 0, "waist_prop_saved": waist_prop_saved}

    # Build quick undirected walkable neighbor map for ring-2 downhill/sliver erosion & bridge protection
    nbrs: dict[int, list[int]] = {}
    for ci in range(n_raw):
        ns = []
        for d in range(8):
            if int(code_arr[ci, d]) in (bnav.WALKED, bnav.GLASS):
                t = int(to_arr[ci, d])
                if t >= 0:
                    ns.append(t)
        nbrs[ci] = ns

    # Protect narrow unrailed flat bridges / catwalks / crane beams (e.g. Highrise):
    #   (a) True double-sided open drop width <= 2 cells: ci has a lethal drop in direction (dx_l, dy_l)
    #       AND an actual opposite lethal drop (-dx_l, -dy_l) on ci itself (1-cell bridge) or on the
    #       adjacent opposite cell (2-cell bridge). Distinguishes unrailed bridges from wall-backed ledges!
    #   (b) Local flat cut-vertex: removing ci disconnects its non-ring1_raw flat neighbors in a 2-hop neighborhood.
    def _is_local_cut_vertex(node: int, excluded: set[int], flat_only: bool) -> bool:
        z_n = cells_list[node][2]
        sn = [
            nb for nb in nbrs.get(node, ())
            if nb not in excluded and (not flat_only or abs(cells_list[nb][2] - z_n) <= 3.0)
        ]
        if len(sn) < 2:
            return False
        vis_cv = {sn[0]}
        q_cv = deque([(sn[0], 0)])
        while q_cv:
            u_cv, dep = q_cv.popleft()
            if dep >= 2:
                continue
            for w_cv in nbrs.get(u_cv, ()):
                if w_cv != node and w_cv not in excluded and w_cv not in vis_cv:
                    vis_cv.add(w_cv)
                    q_cv.append((w_cv, dep + 1))
        return not all(nb in vis_cv for nb in sn)

    bridge_protected: set[int] = set()
    for ci in ring1_raw:
        if ci in prot:
            bridge_protected.add(ci)
            continue
        ix_c, iy_c, z_c, _ = cells_list[ci]
        nbs_ci = nbrs.get(ci, ())
        is_flat_walkway = bool(nbs_ci) and any(abs(cells_list[nb][2] - z_c) <= 3.0 for nb in nbs_ci)
        if is_flat_walkway:
            true_double_sided = False
            for dx_l, dy_l in lethal_dirs.get(ci, ()):
                opp = (-dx_l, -dy_l)
                if opp in lethal_dirs.get(ci, ()):
                    true_double_sided = True  # 1-cell unrailed bridge (drops on both opposite sides)
                    break
                for nbi in xy_to_indices.get((ix_c - dx_l, iy_c - dy_l), ()):
                    if abs(cells_list[nbi][2] - z_c) <= 18.0 and opp in lethal_dirs.get(nbi, ()):
                        true_double_sided = True  # 2-cell unrailed bridge (opposite edge also has opposite lethal drop)
                        break
                if true_double_sided:
                    break
            if true_double_sided or _is_local_cut_vertex(ci, ring1_raw, flat_only=True):
                bridge_protected.add(ci)
                continue

    eroded: set[int] = {ci for ci in ring1_raw if ci not in bridge_protected and ci not in prot}

    # Ring-2: erode immediate neighbor v of a ring-1 lethal-rim cell ONLY when:
    #   (a) v slopes downhill toward the lethal rim (z[v] >= z[u] + 3.0 -> momentum carries bot off edge), OR
    #   (b) v is left as a thin 1-2 cell cliff-lip sliver (<= 3 surviving walkable neighbors after ring-1 erosion)
    #       AND v is NOT the flat center spine of a 3-cell unrailed bridge (eroded on opposite sides / local cut-vertex).
    ring2: set[int] = set()
    for u in list(eroded):
        zu = cells_list[u][2]
        for v in nbrs.get(u, ()):
            if v in eroded or v in prot or v in bridge_protected:
                continue
            zv = cells_list[v][2]
            if zv - zu >= 3.0:
                ring2.add(v)
                continue
            surv = sum(1 for w_nb in nbrs.get(v, ()) if w_nb not in eroded)
            if surv <= 3:
                # Preserve flat bridge center spines (3-cell unrailed bridges eroded on both opposite sides)
                ix_v, iy_v = cells_list[v][0], cells_list[v][1]
                opp_eroded = False
                for dx_o, dy_o in ((1, 0), (0, 1)):
                    e_pos = any(n_ in eroded for n_ in xy_to_indices.get((ix_v + dx_o, iy_v + dy_o), ()))
                    e_neg = any(n_ in eroded for n_ in xy_to_indices.get((ix_v - dx_o, iy_v - dy_o), ()))
                    if e_pos and e_neg:
                        opp_eroded = True
                        break
                if opp_eroded or _is_local_cut_vertex(v, eroded, flat_only=True):
                    bridge_protected.add(v)
                    continue
                ring2.add(v)
    eroded.update(ring2)
    return eroded, {
        "edge_probes": m,
        "lethal_edges": lethal_edges,
        "ring1_eroded": len(eroded) - len(ring2),
        "ring2_eroded": len(ring2),
        "bridge_protected": len(bridge_protected - prot),
        "waist_prop_saved": waist_prop_saved,
    }


def _evaluate_8u_neighbor_edges(
    world: Any,
    cells_list: list[tuple[int, int, float, bool]],
    xy_to_indices: dict[tuple[int, int], list[int]],
    *,
    pitch: float = 8.0,
    nhost_exe: Path | None = None,
    workers: int = 4,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, int]]:
    """Evaluate 8-dir neighbor WALKED/GLASS/WALL edges with exact stance walld + z+18 step-up clearance."""
    n_raw = len(cells_list)
    cand_src: list[int] = []
    cand_dir: list[int] = []
    cand_dst: list[int] = []
    cand_stand: list[bool] = []
    step_dz_rejected = 0

    dirs = bnav.DIRS
    for ci, (ix, iy, z, is_stand) in enumerate(cells_list):
        for d, (dx, dy) in enumerate(dirs):
            nb_idxs = xy_to_indices.get((ix + dx, iy + dy))
            if not nb_idxs:
                continue
            best_nb = -1
            best_dz = 1e9
            saw_over_cap = False
            for nbi in nb_idxs:
                z2 = cells_list[nbi][2]
                dz = z2 - z
                # Enforce strict upward step <= 17.5u (IW5 STEPSIZE=18.0u minus sloped-approach margin)
                if -18.0 <= dz <= STEP_UP_MAX_U:
                    score = abs(dz)
                    if score < best_dz:
                        best_dz = score
                        best_nb = nbi
                elif STEP_UP_MAX_U < dz <= 20.0:
                    saw_over_cap = True
            if best_nb >= 0:
                cand_src.append(ci)
                cand_dir.append(d)
                cand_dst.append(best_nb)
                cand_stand.append(is_stand and cells_list[best_nb][3])
            elif saw_over_cap:
                step_dz_rejected += 1

    to_arr = np.full((n_raw, 8), -1, dtype=np.int32)
    code_arr = np.full((n_raw, 8), bnav.EDGE, dtype=np.uint8)
    walld_arr = np.zeros((n_raw, 8), dtype=np.uint16)
    if not cand_src:
        return to_arr, code_arr, walld_arr, {
            "edges_tested": 0,
            "step_dz_rejected": step_dz_rejected,
            "step_up18_rejected": 0,
            "walked_stand": 0,
            "walked_crouch": 0,
        }

    nc = len(cand_src)
    src_arr = np.asarray(cand_src, dtype=np.int32)
    dir_arr = np.asarray(cand_dir, dtype=np.int32)
    dst_arr = np.asarray(cand_dst, dtype=np.int32)
    stand_arr = np.asarray(cand_stand, dtype=bool)

    c_xy_z = np.array([[c[0] * pitch, c[1] * pitch, c[2]] for c in cells_list], dtype=np.float32)
    z_src = c_xy_z[src_arr, 2]
    z_dst = c_xy_z[dst_arr, 2]
    p_a = c_xy_z[src_arr].copy()
    p_b = c_xy_z[dst_arr].copy()
    top_z = np.maximum(z_src, z_dst) + 0.5
    p_a[:, 2] = top_z
    p_b[:, 2] = top_z

    walk_ok = np.zeros(nc, dtype=bool)
    walk_stance = np.zeros(nc, dtype=np.uint8)
    glass_ok = np.zeros(nc, dtype=bool)
    glass_pid = np.zeros(nc, dtype=np.uint16)

    # Stand-box swept traces for stand->stand pairs
    st_idx = np.flatnonzero(stand_arr)
    if len(st_idx) > 0:
        _, raw_w = _nhost_box_traces(world, p_a[st_idx], p_b[st_idx], STAND_BOX, nhost_exe=nhost_exe, workers=workers)
        fw, ssw, _, gw, gpid = _parse_raw44(raw_w)
        ok = (~ssw) & (fw >= 0.999)
        walk_ok[st_idx] = ok
        walk_stance[st_idx[ok]] = bnav.STANCE_STAND
        gl = (~ok) & gw & (gpid < 65535)
        glass_ok[st_idx] = gl
        glass_pid[st_idx] = gpid

    # Crouch-box swept traces for crouch pairs AND stand pairs that failed stand height
    cr_idx = np.flatnonzero((~stand_arr) | ((~walk_ok) & (~glass_ok)))
    if len(cr_idx) > 0:
        _, raw_w = _nhost_box_traces(world, p_a[cr_idx], p_b[cr_idx], CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
        fw, ssw, _, gw, gpid = _parse_raw44(raw_w)
        ok = (~ssw) & (fw >= 0.999)
        walk_ok[cr_idx] = ok
        walk_stance[cr_idx[ok]] = bnav.STANCE_CROUCH
        gl = (~ok) & gw & (gpid < 65535)
        glass_ok[cr_idx] = gl
        glass_pid[cr_idx] = gpid

    # Fix #2 (Catch #1): Ceiling-clamped PM_StepSlideMove trace-UP-then-sweep on all upward
    # WALKED edges (8.0 < dz <= 18.0), so 52u crouch ramps & 78u/84u stair soffits stay intact
    # while unsteppable sloped rock lips are demoted to WALL.
    dz_arr = z_dst - z_src
    up_idx = np.flatnonzero(walk_ok & (dz_arr > STEP_UP_CHECK_MIN_DZ))
    step_up18_rejected = 0
    if len(up_idx) > 0:
        res_up = check_ceiling_clamped_step_up(
            world,
            c_xy_z[src_arr[up_idx], :2],
            c_xy_z[dst_arr[up_idx], :2],
            z_src[up_idx],
            z_dst[up_idx],
            walk_stance[up_idx] == bnav.STANCE_STAND,
            nhost_exe=nhost_exe,
            workers=workers,
        )
        blocked_up = res_up == 0
        if bool(blocked_up.any()):
            walk_ok[up_idx[blocked_up]] = False
            step_up18_rejected = int(blocked_up.sum())
        ok_up = ~blocked_up
        if bool(ok_up.any()):
            walk_stance[up_idx[ok_up]] = res_up[ok_up]

    walked_stand = 0
    walked_crouch = 0
    for k in range(nc):
        si = int(src_arr[k])
        d = int(dir_arr[k])
        di = int(dst_arr[k])
        if walk_ok[k]:
            to_arr[si, d] = di
            code_arr[si, d] = bnav.WALKED
            ws = int(walk_stance[k]) or bnav.STANCE_STAND
            walld_arr[si, d] = ws
            if ws == bnav.STANCE_STAND:
                walked_stand += 1
            else:
                walked_crouch += 1
        elif glass_ok[k]:
            to_arr[si, d] = di
            code_arr[si, d] = bnav.GLASS
            walld_arr[si, d] = int(glass_pid[k])
        else:
            code_arr[si, d] = bnav.WALL

    return to_arr, code_arr, walld_arr, {
        "edges_tested": nc,
        "step_dz_rejected": step_dz_rejected,
        "step_up18_rejected": step_up18_rejected,
        "walked_stand": walked_stand,
        "walked_crouch": walked_crouch,
        "glass_edges": int(np.sum(glass_ok)),
    }


def bake_bare_floor(
    capture_dir: Path,
    stem: str,
    mapname: str,
    out_nav: Path,
    *,
    nhost_exe: Path | None = None,
    workers: int = 4,
    world: pdw.PureDB3World | None = None,
    cap: dict[str, Any] | None = None,
    extra_seeds: list[tuple[float, float, float]] | None = None,
    mantle_faces: list[dict[str, Any]] | None = None,
    ladder_faces: list[dict[str, Any]] | None = None,
    hazards: Any = None,
) -> dict[str, Any]:
    """Generate an 8u BNAV v2/v3 floor strictly from a map's own capture (zero history)."""
    t0 = time.perf_counter()
    if cap is None:
        cap = pdw.load_capture(capture_dir, stem)
    if world is None:
        world = pdw.build_pure_db3_world(capture_dir, stem, mapname=mapname, nhost_exe=nhost_exe)
    t_world = time.perf_counter() - t0

    spawns, all_seeds = extract_seeds_from_capture(cap)
    objectives = pdw.extract_objectives_from_capture(cap, spawn_points=spawns)
    extra_keep: list[tuple[float, float, float]] = []
    if extra_seeds:
        extra_keep = [tuple(float(v) for v in p) for p in extra_seeds]
        all_seeds = list(all_seeds) + extra_keep
    snapped_spawns = _snap_points(world, spawns, nhost_exe=nhost_exe, workers=workers, hazards=hazards)
    snapped_all = _snap_points(world, all_seeds, nhost_exe=nhost_exe, workers=workers, hazards=hazards)
    snapped_extra = _snap_points(world, extra_keep, nhost_exe=nhost_exe, workers=workers, hazards=hazards) if extra_keep else []
    if not snapped_spawns:
        raise RuntimeError(f"{mapname}: zero spawns snapped onto walkable ground")

    # Phase 1: Coarse 32u 3D BFS flood
    t_p1 = time.perf_counter()
    coarse_adj: dict[tuple[int, int, int], set[tuple[int, int, int]]] = defaultdict(set)
    coarse = _coarse_32u_flood(
        world, snapped_all, nhost_exe=nhost_exe, workers=workers, adj_out=coarse_adj, hazards=hazards
    )
    ladder_top_seeds: list[tuple[float, float, float]] = []
    if ladder_faces:
        raw_lad = _find_reachable_ladder_top_seeds(coarse, ladder_faces)
        if raw_lad:
            ladder_top_seeds = _snap_points(world, raw_lad, nhost_exe=nhost_exe, workers=workers, hazards=hazards)
        if ladder_top_seeds:
            l_coarse = _coarse_32u_flood(
                world,
                ladder_top_seeds,
                nhost_exe=nhost_exe,
                workers=workers,
                adj_out=coarse_adj,
                hazards=hazards,
            )
            for k, zc in l_coarse.items():
                if k not in coarse:
                    coarse[k] = zc
            snapped_all = list(snapped_all) + ladder_top_seeds
            snapped_extra = list(snapped_extra) + ladder_top_seeds
    mantle_top_seeds: list[tuple[float, float, float]] = []
    if mantle_faces:
        mantle_top_seeds, m_bounds = _find_reachable_mantle_top_seeds(
            world,
            coarse,
            coarse_adj,
            snapped_spawns,
            mantle_faces,
            nhost_exe=nhost_exe,
            workers=workers,
        )
        if hazards is not None and mantle_top_seeds:
            mantle_top_seeds = [p for p in mantle_top_seeds if hazards.is_safe_point(p)]
        if mantle_top_seeds and m_bounds is not None:
            m_coarse = _coarse_32u_flood(
                world,
                mantle_top_seeds,
                nhost_exe=nhost_exe,
                workers=workers,
                max_waves=4,
                bounds=m_bounds,
                hazards=hazards,
            )
            for k, zc in m_coarse.items():
                if k not in coarse:
                    coarse[k] = zc
            snapped_all = list(snapped_all) + mantle_top_seeds
            snapped_extra = list(snapped_extra) + mantle_top_seeds
    p1_s = time.perf_counter() - t_p1

    # Phase 2: Expand every reached 32u cell + 1-ring halo into exact 8u columns
    t_p2 = time.perf_counter()
    PITCH = 8.0
    ZB8 = 24.0
    col_queries: dict[tuple[int, int, int], float] = {}
    for (cx, cy, _zb), zc in coarse.items():
        # Expand 1-ring 32u halo -> covers [-1..+4] around 4*cx
        for dcx in (-1, 0, 1):
            for dcy in (-1, 0, 1):
                bx = (cx + dcx) * 4
                by = (cy + dcy) * 4
                zb = int(round(zc / ZB8))
                for ox in range(4):
                    for oy in range(4):
                        qk = (bx + ox, by + oy, zb)
                        if qk not in col_queries:
                            col_queries[qk] = zc
    # Also ensure tight 8u neighborhoods around every snapped seed
    for x, y, z in snapped_all:
        ix0, iy0 = int(round(x / PITCH)), int(round(y / PITCH))
        zb = int(round(z / ZB8))
        for dx in range(-2, 3):
            for dy in range(-2, 3):
                qk = (ix0 + dx, iy0 + dy, zb)
                if qk not in col_queries:
                    col_queries[qk] = z

    q_items = list(col_queries.items())
    q_xy = np.array([[k[0] * PITCH, k[1] * PITCH] for k, _ in q_items], dtype=np.float32)
    q_z = np.array([z for _, z in q_items], dtype=np.float32)
    ds = np.column_stack([q_xy, q_z + 32.0]).astype(np.float32)
    de = np.column_stack([q_xy, q_z - 52.0]).astype(np.float32)

    # Stand Down trace first, crouch fallback on startsolid
    _, raw_s = _nhost_box_traces(world, ds, de, STAND_BOX, nhost_exe=nhost_exe, workers=workers)
    frac_s, ss_s, walk_s, _, _ = _parse_raw44(raw_s)
    ok_s = (~ss_s) & (frac_s < 1.0) & walk_s
    z_s = ds[:, 2] + frac_s * (de[:, 2] - ds[:, 2])

    retry_idx = np.flatnonzero(~ok_s)
    ok_c = np.zeros(len(q_items), dtype=bool)
    ss_c_full = np.zeros(len(q_items), dtype=bool)
    z_c = np.zeros(len(q_items), dtype=np.float32)
    if len(retry_idx) > 0:
        _, raw_c = _nhost_box_traces(world, ds[retry_idx], de[retry_idx], CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
        frac_c, ss_c, walk_c, _, _ = _parse_raw44(raw_c)
        ok_rc = (~ss_c) & (frac_c < 1.0) & walk_c
        ok_c[retry_idx] = ok_rc
        ss_c_full[retry_idx] = ss_c
        z_c[retry_idx] = ds[retry_idx, 2] + frac_c * (de[retry_idx, 2] - ds[retry_idx, 2])

    # Step 1.1: 30u sphere floor-finder retry ONLY where both primary passes hit startsolid (50-82u doorways/tunnels)
    ok_ff, z_ff = _phase2_floor_finder_retry(
        world, q_xy, q_z, ss_s, ss_c_full, nhost_exe=nhost_exe, workers=workers
    )

    # Merge discovered 8u cells, deduping layers within 12u at same (ix, iy) and filtering hazards
    by_xy_ext, hazard_rejected_8u = _merge_phase2_8u_cells_with_ff(
        q_items, ok_s, z_s, ok_c, z_c, pitch=PITCH, hazards=hazards, ok_ff=ok_ff, z_ff=z_ff,
    )

    # Build flat cell table (ix, iy, z, is_stand), then verify exact in-place headroom (bidirectional for floor-finder)
    raw_cells_list: list[tuple[int, int, float, bool]] = []
    raw_ff_flags: list[bool] = []
    for (ix, iy) in sorted(by_xy_ext.keys()):
        layers = sorted(by_xy_ext[(ix, iy)], key=lambda x: x[0])
        for zl, is_stand, is_ff in layers:
            raw_cells_list.append((ix, iy, zl, is_stand))
            raw_ff_flags.append(is_ff)
    cells_list, headroom_diag = _verify_8u_cell_headroom(
        world, raw_cells_list, pitch=PITCH, nhost_exe=nhost_exe, workers=workers,
        ff_mask=np.asarray(raw_ff_flags, dtype=bool),
    )
    headroom_diag["ff_recovered_raw"] = int(ok_ff.sum())
    xy_to_indices: dict[tuple[int, int], list[int]] = {}
    for ci, (ix, iy, _zl, _st) in enumerate(cells_list):
        xy_to_indices.setdefault((ix, iy), []).append(ci)
    p2_down_s = time.perf_counter() - t_p2

    # Phase 2b: Batch-evaluate ALL 8-direction neighbor walk/glass links with stance walld + z+18 clearance
    t_p2b = time.perf_counter()
    n_raw = len(cells_list)
    to_arr, code_arr, walld_arr, edge_diag = _evaluate_8u_neighbor_edges(
        world, cells_list, xy_to_indices, pitch=PITCH, nhost_exe=nhost_exe, workers=workers
    )
    p2b_s = time.perf_counter() - t_p2b

    # Phase 3: Exact 8u BFS from all snapped spawns -> keep reachable cells + measure spawn connectivity
    t_p3 = time.perf_counter()
    spawn_cells: list[int] = []
    for x, y, z in snapped_spawns:
        ix0, iy0 = int(round(x / PITCH)), int(round(y / PITCH))
        best_c = -1
        best_d2 = 1e9
        for dx in range(-3, 4):
            for dy in range(-3, 4):
                for ci in xy_to_indices.get((ix0 + dx, iy0 + dy), ()):
                    dz = abs(cells_list[ci][2] - z)
                    if dz <= 36.0:
                        d2 = (dx * PITCH) ** 2 + (dy * PITCH) ** 2 + dz * dz
                        if d2 < best_d2:
                            best_d2 = d2
                            best_c = ci
        if best_c >= 0:
            spawn_cells.append(best_c)

    if not spawn_cells:
        raise RuntimeError(f"{mapname}: no snapped spawns matched an 8u cell")

    # Step 1.3: General lethal cliff-rim margin (erode unrailed 1-2 cell lips over trigger_hurt / >180u cliffs)
    cliff_eroded, cliff_diag = _erode_lethal_cliff_rims(
        world, cells_list, xy_to_indices, to_arr, code_arr,
        hazards=hazards, protected_cells=set(spawn_cells), pitch=PITCH,
        nhost_exe=nhost_exe, workers=workers,
    )
    if cliff_eroded:
        for ci in cliff_eroded:
            to_arr[ci, :] = -1
            code_arr[ci, :] = bnav.EDGE
            walld_arr[ci, :] = 0
        # Also remove incoming walked/glass edges pointing into eroded cliff-rim cells
        eroded_mask = np.zeros(n_raw, dtype=bool)
        eroded_mask[list(cliff_eroded)] = True
        in_e = (to_arr >= 0) & eroded_mask[np.clip(to_arr, 0, n_raw - 1)]
        to_arr[in_e] = -1
        code_arr[in_e] = bnav.EDGE
        walld_arr[in_e] = 0

    # Compute largest connected component containing spawns (and union of all spawn-reachable cells)
    def _bfs(seeds: list[int]) -> set[int]:
        vis = set(seeds)
        q = deque(seeds)
        while q:
            u = q.popleft()
            for d in range(8):
                c = int(code_arr[u, d])
                if c in (bnav.WALKED, bnav.GLASS):
                    v = int(to_arr[u, d])
                    if v >= 0 and v not in vis:
                        vis.add(v)
                        q.append(v)
        return vis

    extra_cells: list[int] = []
    for x, y, z in snapped_extra:
        ix0, iy0 = int(round(x / PITCH)), int(round(y / PITCH))
        for dx in range(-2, 3):
            for dy in range(-2, 3):
                for ci in xy_to_indices.get((ix0 + dx, iy0 + dy), ()):
                    if abs(cells_list[ci][2] - z) <= 36.0:
                        extra_cells.append(ci)
                        break

    reached = _bfs(spawn_cells + extra_cells)
    # Check pairwise spawn connectivity from the largest spawn-containing component
    seen_sp: set[int] = set()
    spawns_in_primary = 0
    primary_comp: set[int] = set()
    for sc in spawn_cells:
        if sc in seen_sp:
            continue
        comp_s = _bfs([sc])
        in_c = [s for s in spawn_cells if s in comp_s]
        seen_sp.update(in_c)
        if len(in_c) > spawns_in_primary:
            spawns_in_primary = len(in_c)
            primary_comp = comp_s
    spawn_conn_pct = 100.0 * spawns_in_primary / len(spawn_cells)
    obj_reach = _evaluate_objective_reachability(objectives, cells_list, primary_comp, pitch=PITCH)

    # Remap kept cells 0..N-1 in sorted order
    kept = sorted(reached)
    remap = {old: new for new, old in enumerate(kept)}
    rows = []
    for old in kept:
        ix, iy, z, _st = cells_list[old]
        to_row = []
        code_row = []
        walld_row = []
        for d in range(8):
            c = int(code_arr[old, d])
            t = int(to_arr[old, d])
            wval = int(walld_arr[old, d])
            if c in (bnav.WALKED, bnav.GLASS) and t in remap:
                to_row.append(remap[t])
                code_row.append(c)
                walld_row.append(wval)
            else:
                to_row.append(-1)
                code_row.append(bnav.WALL if c == bnav.WALL else bnav.EDGE)
                walld_row.append(0)
        rows.append((ix, iy, z, to_row, code_row, walld_row))

    nav_bytes = bnav.pack_floor(mapname, PITCH, rows, v3=True)
    out_nav.parent.mkdir(parents=True, exist_ok=True)
    out_nav.write_bytes(nav_bytes)
    p3_s = time.perf_counter() - t_p3

    stats = {
        "map": mapname,
        "out_nav": str(out_nav),
        "nav_bytes": len(nav_bytes),
        "spawns_total": len(spawns),
        "spawns_snapped": len(snapped_spawns),
        "spawns_matched_8u": len(spawn_cells),
        "spawns_primary_comp": spawns_in_primary,
        "spawn_connectivity_pct": round(spawn_conn_pct, 2),
        "objectives_seeded": len(objectives),
        "objective_reachability": obj_reach,
        "coarse_32u_cells": len(coarse),
        "mantle_top_seeds": len(mantle_top_seeds),
        "raw_8u_cells": n_raw,
        "hazard_rejected_8u": hazard_rejected_8u,
        "headroom_diag": headroom_diag,
        "cliff_rim_diag": cliff_diag,
        "edge_diag": edge_diag,
        "kept_8u_cells": len(kept),
        "walk_edges_tested": int(edge_diag["edges_tested"]),
        "walk_edges_ok": int(edge_diag["walked_stand"] + edge_diag["walked_crouch"]),
        "glass_edges": int(edge_diag["glass_edges"]),
        "world_s": round(t_world, 2),
        "phase1_32u_s": round(p1_s, 2),
        "phase2_8u_down_s": round(p2_down_s, 2),
        "phase2b_8u_edges_s": round(p2b_s, 2),
        "phase3_pack_s": round(p3_s, 2),
        "total_s": round(time.perf_counter() - t0, 2),
    }
    return stats


def _selftest() -> int:
    """Offline unit/regression tests for reachable-mantle-top island seeding and cross-comp link priority."""
    # Synthetic 32u coarse map: main street at x=0..640, y=0..640, z=256 (3 spawns),
    # plus a disconnected walled patio at x=-320..-192, y=0..128, z=293 (1 spawn).
    coarse: dict[tuple[int, int, int], float] = {}
    adj: dict[tuple[int, int, int], set[tuple[int, int, int]]] = defaultdict(set)

    def _add_rect(cx0: int, cx1: int, cy0: int, cy1: int, z: float) -> None:
        zb = int(round(z / 24.0))
        keys = []
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                k = (cx, cy, zb)
                coarse[k] = z
                keys.append(k)
        kset = set(keys)
        for k in keys:
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nk = (k[0] + dx, k[1] + dy, k[2])
                if nk in kset:
                    adj[k].add(nk)

    _add_rect(-2, 20, 0, 20, 256.0)     # main street x=[-64..640], y=[0..640], z=256
    _add_rect(-10, -6, 0, 4, 293.0)     # isolated patio x=[-320..-192], y=[0..128], z=293

    spawns_all_main = [(64.0, 64.0, 256.0), (128.0, 128.0, 256.0), (192.0, 192.0, 256.0)]
    spawns_with_iso = spawns_all_main + [(-256.0, 64.0, 293.0)]

    faces = [
        # 1. Known-good: inner patio mantle wall (z=[297, 341], front inside patio at x=-192, normal -X)
        {"centre": np.array([-172.0, 64.0]), "normal": np.array([-1.0, 0.0]), "half_width": 48.0, "zmin": 297.0, "zmax": 341.0},
        # 2. Known-good: outer HESCO barrier within 144u halo (z=[262, 308], front on street x=-64, normal +X)
        {"centre": np.array([-84.0, 64.0]), "normal": np.array([1.0, 0.0]), "half_width": 48.0, "zmin": 262.0, "zmax": 308.0},
        # 3. Known-bad: far-away crate inside main street (outside 144u halo of patio)
        {"centre": np.array([500.0, 500.0]), "normal": np.array([1.0, 0.0]), "half_width": 32.0, "zmin": 256.0, "zmax": 300.0},
        # 4. Known-bad: out-of-bounds skybox roof far outside global coarse bounds
        {"centre": np.array([-900.0, 64.0]), "normal": np.array([1.0, 0.0]), "half_width": 32.0, "zmin": 293.0, "zmax": 340.0},
        # 5. Known-bad: too tall to mantle (rise = 90u > 66u)
        {"centre": np.array([-172.0, 32.0]), "normal": np.array([-1.0, 0.0]), "half_width": 16.0, "zmin": 293.0, "zmax": 383.0},
        # 6. Known-bad: already-walked top (back behind face is on main street z=256)
        {"centre": np.array([32.0, 64.0]), "normal": np.array([-1.0, 0.0]), "half_width": 16.0, "zmin": 220.0, "zmax": 256.0},
    ]

    # Negative control: all spawns connected -> 0 candidates
    c0, b0 = _select_island_mantle_candidates(coarse, adj, spawns_all_main, faces)
    assert c0 == [] and b0 is None, f"Expected empty when connected, got {len(c0)}"

    # Positive + negative filter check with disconnected patio spawn
    c1, b1 = _select_island_mantle_candidates(coarse, adj, spawns_with_iso, faces)
    assert len(c1) > 0 and b1 is not None, "Expected patio/HESCO mantle-top candidates"
    zmaxs = {round(c[2], 1) for c in c1}
    assert 341.0 in zmaxs and 308.0 in zmaxs, f"Missing patio/HESCO tops in {zmaxs}"
    assert 300.0 not in zmaxs, "Far-away main-street crate leaked into island halo!"
    assert 340.0 not in zmaxs, "Out-of-bounds face leaked!"
    assert 383.0 not in zmaxs, "Over-tall >66u mantle leaked!"
    assert 256.0 not in zmaxs, "Already-walked top leaked!"
    # Flood bounds stay strictly clamped inside global playable bounds + 64u
    assert b1[0] >= -320.0 - 64.0 and b1[1] <= 640.0 + 64.0 and b1[5] <= 293.0 + 72.0, f"Bad flood bounds {b1}"

    # Verify cross-component priority in layer1_bake._propose_mantles under tight max_cands=1
    import layer1_bake

    class _SafeHaz:
        def is_safe_point(self, _p: tuple[float, float, float]) -> bool:
            return True

    # Two mantle faces: face 0 is same-component with higher rise (56u), face 1 bridges comp 0->1 (rise 44u)
    syn_nav = {
        "cell": 8.0,
        "x": np.array([0.0, 48.0, 200.0, 248.0], dtype=np.float32),
        "y": np.array([0.0, 0.0, 0.0, 0.0], dtype=np.float32),
        "z": np.array([100.0, 156.0, 100.0, 144.0], dtype=np.float32),
        "has_walked_out": np.array([True, True, True, True], dtype=bool),
        "comp": np.array([0, 0, 0, 1], dtype=np.int32),
        "by_xy": {(0, 0): [0], (6, 0): [1], (25, 0): [2], (31, 0): [3]},
    }
    syn_faces = [
        {"centre": np.array([24.0, 0.0]), "normal": np.array([-1.0, 0.0]), "half_width": 8.0, "zmin": 100.0, "zmax": 156.0},
        {"centre": np.array([224.0, 0.0]), "normal": np.array([-1.0, 0.0]), "half_width": 8.0, "zmin": 100.0, "zmax": 144.0},
    ]
    top1 = layer1_bake._propose_mantles(syn_nav, syn_faces, _SafeHaz(), max_cands=1)
    assert len(top1) == 1 and top1[0]["cross_comp"] is True and top1[0]["src_idx"] == 2, f"Cross-comp mantle starved: {top1}"

    # Verify 3-stage hazard filter (_snap_points, Phase 1 32u BFS flood, Phase 2 1-ring 32u halo)
    # stops cleanly at an open-terrain minefield / trigger_hurt boundary (mp_afghan H1 pattern: X >= 4248).
    import surface_decode as sd

    haz_oob = sd.CaptureHazardEvaluator(
        [{"mins": [4248.0, 2000.0, -192.0], "maxs": [6504.0, 5064.0, 1408.0], "flags_dmg": 100}],
        kill_plane_z=-1e9,
    )
    # Mock flat open desert at Z=-25 across X=[4000..4400], Y=[2500..2700]
    orig_trace = _nhost_box_traces

    def _mock_flat_desert(_w, starts, ends, _box, *, nhost_exe=None, workers=4):
        n_q = len(starts)
        raw = np.zeros((n_q, 44), dtype=np.uint8)
        for i in range(n_q):
            sz, ez = float(starts[i, 2]), float(ends[i, 2])
            if ez < sz:  # downward floor trace -> hits flat Z=-25.0
                frac = max(0.0, min(1.0, (sz - (-25.0)) / (sz - ez)))
            else:        # horizontal walk trace -> 100% clear open desert
                frac = 1.0
            raw[i, 0:4] = np.frombuffer(struct.pack("<f", frac), dtype=np.uint8)
            raw[i, 0x2A] = 1  # walkable
        return np.zeros(n_q, dtype=np.int32), raw

    globals()["_nhost_box_traces"] = _mock_flat_desert
    try:
        # Stage 1 (_snap_points): safe seed (4160,2600) kept, OOB seed (4257,2617) rejected
        sn_haz = _snap_points(None, [(4160.0, 2600.0, 0.0), (4257.0, 2617.0, 0.0)], nhost_exe=None, workers=1, hazards=haz_oob)
        assert len(sn_haz) == 1 and abs(sn_haz[0][0] - 4160.0) < 1.0, f"Stage 1 snap leaked OOB seed: {sn_haz}"

        # Stage 2 (Phase 1 coarse 32u BFS): floods playable X<=4232 cleanly and stops BEFORE X+15>=4248 (X>=4233)
        b_test = (4128.0, 4352.0, 2560.0, 2656.0, -64.0, 64.0)
        c_haz = _coarse_32u_flood(None, sn_haz, nhost_exe=None, workers=1, max_waves=6, bounds=b_test, hazards=haz_oob)
        assert len(c_haz) > 0, "Stage 2 coarse BFS produced 0 playable cells"
        max_cx_u = max(k[0] * 32.0 for k in c_haz)
        assert max_cx_u <= 4232.0, f"Stage 2 coarse BFS leaked into OOB hazard: max_x={max_cx_u}"
        assert all(haz_oob.is_safe_point((k[0] * 32.0, k[1] * 32.0, zc)) for k, zc in c_haz.items())

        # Stage 3 (Phase 2 1-ring 32u halo -> 8u cells): halo generates 8u columns out to X=4256 (past 4248),
        # and _merge_phase2_8u_cells MUST reject every 8u column overlapping H1 while keeping playable X<=4232!
        q_halo: dict[tuple[int, int, int], float] = {}
        for (cx, cy, _zb), zc in c_haz.items():
            for dcx in (-1, 0, 1):
                for dcy in (-1, 0, 1):
                    bx, by = (cx + dcx) * 4, (cy + dcy) * 4
                    for ox in range(4):
                        for oy in range(4):
                            q_halo.setdefault((bx + ox, by + oy, -1), zc)
        q_list = list(q_halo.items())
        ok_all = np.ones(len(q_list), dtype=bool)
        z_all = np.full(len(q_list), -25.0, dtype=np.float32)
        by_xy_h, rej_h = _merge_phase2_8u_cells(q_list, ok_all, z_all, np.zeros_like(ok_all), z_all, pitch=8.0, hazards=haz_oob)
        assert rej_h > 0, "Expected Phase 2 1-ring halo to probe into OOB zone and be rejected"
        assert len(by_xy_h) > 0, "Expected playable 8u cells to survive Phase 2 hazard filter"
        max_8u_x = max(ix * 8.0 for ix, _iy in by_xy_h)
        assert max_8u_x <= 4232.0, f"Stage 3 Phase 2 halo leaked into OOB H1: max_8u_x={max_8u_x}"
        assert all(haz_oob.is_safe_point((ix * 8.0, iy * 8.0, -25.0)) for ix, iy in by_xy_h)
    finally:
        globals()["_nhost_box_traces"] = orig_trace

    # Verify Fix #1 (in-place headroom + walld STANCE_STAND/STANCE_CROUCH encoding)
    # and Fix #2 (Catch #1: ceiling-clamped PM_StepSlideMove trace-UP-then-sweep on 8<dz<=18):
    #   (i)   52u crouch overhang above +9u ramp (ceil=61) -> MUST PASS as CROUCH (2)
    #   (ii)  78u standing stairwell soffit with +10u step -> MUST DEMOTE to CROUCH (2), NOT delete
    #   (iii) 84u standing stairwell soffit with +10u step -> MUST STAY STAND (1)
    #   (iv)  +17.8u sloped rock lip hitting rock at z_up  -> MUST REJECT (WALL)
    def _mock_stance_and_steps(_w, starts, ends, box, *, nhost_exe=None, workers=4):
        n_q = len(starts)
        raw = np.zeros((n_q, 44), dtype=np.uint8)
        bh = float(box[1][2])
        for i in range(n_q):
            sx, sy, sz = float(starts[i, 0]), float(starts[i, 1]), float(starts[i, 2])
            ex, ey, ez = float(ends[i, 0]), float(ends[i, 1]), float(ends[i, 2])
            frac = 1.0
            ss = 0
            # Row Y=0: ceiling Z=56 at X>=16 (crouch), ceiling Z=42 at X>=32 (<50u wedge trap)
            if abs(sy) < 0.5 and abs(ey) < 0.5:
                if max(sx, ex) >= 32.0 and sz + bh > 42.0:
                    frac, ss = 0.0, 1
                elif max(sx, ex) >= 16.0 and sz + bh > 56.0:
                    frac, ss = 0.0, 1
            # Row Y=8: (i) 52u crouch overhang above +9u ramp -> flat ceiling at Z=61
            elif abs(sy - 8.0) < 0.5 and abs(ey - 8.0) < 0.5:
                ceil_z = 61.0
                if sz + bh >= ceil_z:
                    frac, ss = 0.0, 1
                elif ez > sz and ez + bh > ceil_z:
                    frac = max(0.0, (ceil_z - (sz + bh)) / (ez - sz))
            # Row Y=16: (ii) 78u standing stairwell soffit with +10u step -> flat ceiling at Z=78
            elif abs(sy - 16.0) < 0.5 and abs(ey - 16.0) < 0.5:
                ceil_z = 78.0
                if sz + bh >= ceil_z:
                    frac, ss = 0.0, 1
                elif ez > sz and ez + bh > ceil_z:
                    frac = max(0.0, (ceil_z - (sz + bh)) / (ez - sz))
            # Row Y=24: (iii) 84u standing stairwell soffit with +10u step -> flat ceiling at Z=84
            elif abs(sy - 24.0) < 0.5 and abs(ey - 24.0) < 0.5:
                ceil_z = 84.0
                if sz + bh >= ceil_z:
                    frac, ss = 0.0, 1
                elif ez > sz and ez + bh > ceil_z:
                    frac = max(0.0, (ceil_z - (sz + bh)) / (ez - sz))
            # Row Y=32: (iv) +17.8u sloped rock lip hitting rock at z_up (horizontal sweep blocked)
            elif abs(sy - 32.0) < 0.5 and abs(ey - 32.0) < 0.5:
                if ex > sx + 1.0 and sz <= 18.1:
                    frac = 0.5
            raw[i, 0:4] = np.frombuffer(struct.pack("<f", frac), dtype=np.uint8)
            raw[i, 0x28] = ss
            raw[i, 0x29] = ss
        return np.zeros(n_q, dtype=np.int32), raw

    globals()["_nhost_box_traces"] = _mock_stance_and_steps
    try:
        # Row Y=0: headroom & walld encoding
        syn_raw = [(0, 0, 0.0, True), (1, 0, 0.0, True), (2, 0, 0.0, True), (3, 0, 0.0, True), (4, 0, 0.0, True)]
        cl_ver, hr_d = _verify_8u_cell_headroom(None, syn_raw, pitch=8.0, nhost_exe=None, workers=1)
        assert hr_d["stand_demoted_crouch"] == 3 and hr_d["dropped_under_50u"] == 1, f"Headroom check failed: {hr_d}"
        assert len(cl_ver) == 4 and all(c[0] != 4 for c in cl_ver), "42u wedge trap cell must be dropped"
        xy_map = {(ix_, iy_): [ci] for ci, (ix_, iy_, _z, _st) in enumerate(cl_ver)}
        _t0, code_t, walld_t, _e0 = _evaluate_8u_neighbor_edges(None, cl_ver, xy_map, pitch=8.0, nhost_exe=None, workers=1)
        assert code_t[0, 0] == bnav.WALKED and walld_t[0, 0] == bnav.STANCE_STAND
        assert code_t[1, 0] == bnav.WALKED and walld_t[1, 0] == bnav.STANCE_CROUCH
        assert code_t[2, 0] == bnav.WALKED and walld_t[2, 0] == bnav.STANCE_CROUCH

        # Direct 4-case KG/KB verification of check_ceiling_clamped_step_up
        res4 = check_ceiling_clamped_step_up(
            None,
            np.array([[0.0, 8.0], [0.0, 16.0], [0.0, 24.0], [0.0, 32.0]], dtype=np.float32),
            np.array([[8.0, 8.0], [8.0, 16.0], [8.0, 24.0], [8.0, 32.0]], dtype=np.float32),
            np.array([0.0, 0.0, 0.0, 0.0], dtype=np.float32),
            np.array([9.0, 10.0, 10.0, 17.8], dtype=np.float32),
            np.array([False, True, True, True], dtype=bool),
            nhost_exe=None,
            workers=1,
        )
        assert int(res4[0]) == bnav.STANCE_CROUCH, f"(i) 52u crouch ramp must PASS as CROUCH, got {res4[0]}"
        assert int(res4[1]) == bnav.STANCE_CROUCH, f"(ii) 78u stair soffit +10u must DEMOTE to CROUCH, got {res4[1]}"
        assert int(res4[2]) == bnav.STANCE_STAND, f"(iii) 84u stair soffit +10u must STAY STAND, got {res4[2]}"
        assert int(res4[3]) == 0, f"(iv) +17.8u rock lip must REJECT (0), got {res4[3]}"

        # Step 1.1 & 1.6: Low-lintel floor-finder (73.8u stand on flat & +8u slope, 58u crouch on +8u slope,
        # <48u wedge dropped, -36u crouch stair preserved by primary pass) + Step 1.3 lethal cliff-rim margin
        def _mock_low_lintel(_w, starts, ends, box, *, nhost_exe=None, workers=4):
            n_q = len(starts)
            raw = np.zeros((n_q, 44), dtype=np.uint8)
            bh = float(box[1][2])
            # Columns at X=0 (flat 73.8u), X=8 (+8u slope 73.8u), X=16 (+8u slope 58u), X=24 (+8u slope 46u wedge), X=32 (-36u open stair)
            geom = {
                0: (0.0, 73.8),
                8: (8.0, 81.8),
                16: (8.0, 66.0),
                24: (8.0, 54.0),
                32: (-36.0, 500.0),
            }
            for i in range(n_q):
                sx, sz = float(starts[i, 0]), float(starts[i, 2])
                ez = float(ends[i, 2])
                fz, cz = geom[int(round(sx))]
                if abs(sz - ez) < 1e-4:
                    # In-place headroom check at sz
                    ss = 1 if (sz < fz - 0.1 or sz + bh > cz) else 0
                    frac = 0.0 if ss else 1.0
                    wk = 0
                else:
                    # Downward trace sz -> ez
                    if sz + bh > cz or sz < fz:
                        ss, frac, wk = 1, 0.0, 0
                    elif ez <= fz <= sz:
                        ss, frac, wk = 0, (sz - fz) / (sz - ez), 1
                    else:
                        ss, frac, wk = 0, 1.0, 0
                raw[i, 0:4] = np.frombuffer(struct.pack("<f", frac), dtype=np.uint8)
                raw[i, 0x28] = ss
                raw[i, 0x29] = ss
                raw[i, 0x2A] = wk
            return np.zeros(n_q, dtype=np.int32), raw

        globals()["_nhost_box_traces"] = _mock_low_lintel
        assert (FLOOR_FINDER_BOX[1][2] - FLOOR_FINDER_BOX[0][2]) >= 2.0 * abs(FLOOR_FINDER_BOX[0][0]), (
            f"IW5 CM_BoxTrace requires box height >= 2*XY radius (30u), got {FLOOR_FINDER_BOX}"
        )
        q_ll = [((0, 0, 0), 0.0), ((1, 0, 0), 0.0), ((2, 0, 0), 0.0), ((3, 0, 0), 0.0), ((4, 0, 0), 0.0)]
        q_xy_ll = np.array([[k[0] * 8.0, 0.0] for k, _ in q_ll], dtype=np.float32)
        q_z_ll = np.zeros(len(q_ll), dtype=np.float32)
        ds_ll = np.column_stack([q_xy_ll, q_z_ll + 32.0]).astype(np.float32)
        de_ll = np.column_stack([q_xy_ll, q_z_ll - 52.0]).astype(np.float32)
        _, rs_ll = _nhost_box_traces(None, ds_ll, de_ll, STAND_BOX, workers=1)
        fs_ll, sss_ll, wks_ll, _, _ = _parse_raw44(rs_ll)
        oks_ll = (~sss_ll) & (fs_ll < 1.0) & wks_ll
        zs_ll = ds_ll[:, 2] + fs_ll * (de_ll[:, 2] - ds_ll[:, 2])
        _, rc_ll = _nhost_box_traces(None, ds_ll, de_ll, CROUCH_BOX, workers=1)
        fc_ll, ssc_ll, wkc_ll, _, _ = _parse_raw44(rc_ll)
        okc_ll = (~ssc_ll) & (fc_ll < 1.0) & wkc_ll
        zc_ll = ds_ll[:, 2] + fc_ll * (de_ll[:, 2] - ds_ll[:, 2])
        # All 4 low-lintel cols fail BOTH primary passes with startsolid; -36u stair (col 4) succeeds in primary!
        assert bool(sss_ll[:4].all()) and bool(ssc_ll[:4].all()) and bool(oks_ll[4]), (sss_ll, ssc_ll, oks_ll)
        okff_ll, zff_ll = _phase2_floor_finder_retry(None, q_xy_ll, q_z_ll, sss_ll, ssc_ll, workers=1)
        assert bool(okff_ll[:4].all()) and not bool(okff_ll[4]), (okff_ll, zff_ll)
        by_ll, _ = _merge_phase2_8u_cells_with_ff(q_ll, oks_ll, zs_ll, okc_ll, zc_ll, pitch=8.0, ok_ff=okff_ll, z_ff=zff_ll)
        raw_ll = [(ix_, iy_, zl_, st_) for (ix_, iy_) in sorted(by_ll) for (zl_, st_, _ff) in by_ll[(ix_, iy_)]]
        ff_fl = np.array([ff_ for (ix_, iy_) in sorted(by_ll) for (_zl, _st, ff_) in by_ll[(ix_, iy_)]], dtype=bool)
        ver_ll, hrd_ll = _verify_8u_cell_headroom(None, raw_ll, pitch=8.0, workers=1, ff_mask=ff_fl)
        by_ix_ll = {c[0]: (round(c[2], 1), c[3]) for c in ver_ll}
        assert by_ix_ll[0] == (0.0, True), f"flat 73.8u doorway must promote to stand: {by_ix_ll}"
        assert by_ix_ll[1] == (8.0, True), f"+8u sloped 73.8u doorway must promote to stand: {by_ix_ll}"
        assert by_ix_ll[2] == (8.0, False), f"+8u sloped 58u crouch tunnel must stay crouch: {by_ix_ll}"
        assert 3 not in by_ix_ll, f"46u wedge must be dropped: {by_ix_ll}"
        assert by_ix_ll[4] == (-36.0, True), f"-36u stair must be preserved: {by_ix_ll}"

        # Step 1.3: Lethal cliff-rim erosion KG/KB (unrailed >180u cliff erodes lip+downhill ring-2;
        # guarded wall, safe 80u interior balcony, narrow 2-cell flat bridge, AND harmless waist-high prop bevel
        # above walkable ground all stay 100% intact!)
        def _mock_cliff(_w, starts, ends, _box, *, nhost_exe=None, workers=4):
            n_q = len(starts)
            raw = np.zeros((n_q, 44), dtype=np.uint8)
            for i in range(n_q):
                sx, sy, sz = float(starts[i, 0]), float(starts[i, 1]), float(starts[i, 2])
                ex, ey, ez = float(ends[i, 0]), float(ends[i, 1]), float(ends[i, 2])
                if abs(sz - ez) < 1e-4:
                    # Horizontal check:
                    # - Y=0 (sy < 20): sloped cliff rim backed by interior ground on W, open abyss on E (ex > 16)
                    # - Y=40 (20..60): safe interior balcony (open on all sides, floor below at Z=-80)
                    # - Y=80 (60..100): railed overlook (walls on all sides)
                    # - Y=120..128 (110..145): narrow 2-cell unrailed flat bridge (open abyss on BOTH N and S!)
                    # - Y=180 (165..200): waist-high prop ledge (open on E: at +16u non-walkable bevel -30u, at +32u safe ground -40u)
                    # - Y=224..240 (210..255): 3-cell wide unrailed flat bridge (open abyss on BOTH N and S!)
                    # - Y=280 (270..295): 1-cell cliff ledge backed by solid WALL on N (ey > 280), open abyss on S (ey < 280)!
                    # - Y=320 (305..335): deep 155u rock overhang (open E: +16u non-walkable -46u, +32u walkable -155u -> MUST ERODE!)
                    if 60.0 <= sy < 100.0:
                        frac = 0.2
                    elif sy < 20.0:
                        frac = 1.0 if ex > 16.0 else 0.2
                    elif 165.0 <= sy < 205.0:
                        frac = 1.0 if ex > 16.0 else 0.2
                    elif 270.0 <= sy < 300.0:
                        frac = 1.0 if ey < 280.0 else 0.2
                    elif sy >= 305.0:
                        frac = 1.0 if ex > 16.0 else 0.2
                    elif 210.0 <= sy < 255.0:
                        # 3-cell bridge along X: open abyss ONLY on N (ey > 240) and S (ey < 224); E/W abutments are solid
                        frac = 1.0 if (ey < 224.0 or ey > 240.0) else 0.2
                    else:
                        frac = 1.0
                    wk = 0
                else:
                    if 20.0 <= sy < 60.0:
                        frac = (sz - (-80.0)) / (sz - ez)
                        wk = 1
                    elif 165.0 <= sy < 205.0:
                        # At x=32 (+16u from x=16): non-walkable prop side bevel at z=-30 (wk=0)
                        # At x=48 (+32u from x=16): safe walkable ground at z=-40 (wk=1)
                        if sx < 40.0:
                            frac = (sz - (-30.0)) / (sz - ez)
                            wk = 0
                        else:
                            frac = (sz - (-40.0)) / (sz - ez)
                            wk = 1
                    elif sy >= 305.0:
                        # Deep overhang: +16u non-walkable -46u, +32u walkable -155u (> waist_drop_u=96u -> MUST ERODE!)
                        if sx < 40.0:
                            frac = (sz - (-46.0)) / (sz - ez)
                            wk = 0
                        else:
                            frac = (sz - (-155.0)) / (sz - ez)
                            wk = 1
                    else:
                        frac, wk = 1.0, 0
                raw[i, 0:4] = np.frombuffer(struct.pack("<f", frac), dtype=np.uint8)
                raw[i, 0x2A] = wk
            return np.zeros(n_q, dtype=np.int32), raw

        globals()["_nhost_box_traces"] = _mock_cliff
        # 0..2: Sloped cliff rim backed by interior ground at x=0 (x=0 z=8, x=8 z=8 -> x=16 z=0 overlooking E abyss)
        # 3..4: Safe interior balcony at Y=40 (iy=5)
        # 5..6: Railed overlook at Y=80 (iy=10)
        # 7..10: Narrow 2-cell flat unrailed bridge at Y=120..128 (iy=15..16, ix=0..1, abyss on BOTH N and S!)
        # 11..13: Waist-high prop ledge at Y=184 (iy=23, ix=0..2, z=0; +16u bevel wk=0, +32u ground wk=1)
        # 14..22: 3-cell wide unrailed flat bridge at Y=224..240 (iy=28..30, ix=0..2, abyss on BOTH N and S!)
        # 23..25: 1-cell cliff ledge pinned against solid WALL on N at Y=280 (iy=35, ix=0..2, abyss ONLY on S!)
        # 26..28: Deep 155u overhang ledge at Y=320 (iy=40, ix=0..2, z=0; +16u bevel -46u wk=0, +32u ground -155u wk=1)
        cl_c = [
            (0, 0, 8.0, True), (1, 0, 8.0, True), (2, 0, 0.0, True),
            (0, 5, 0.0, True), (1, 5, 0.0, True),
            (0, 10, 0.0, True), (1, 10, 0.0, True),
            (0, 15, 0.0, True), (1, 15, 0.0, True), (0, 16, 0.0, True), (1, 16, 0.0, True),
            (0, 23, 0.0, True), (1, 23, 0.0, True), (2, 23, 0.0, True),
            (0, 28, 0.0, True), (1, 28, 0.0, True), (2, 28, 0.0, True),
            (0, 29, 0.0, True), (1, 29, 0.0, True), (2, 29, 0.0, True),
            (0, 30, 0.0, True), (1, 30, 0.0, True), (2, 30, 0.0, True),
            (0, 35, 0.0, True), (1, 35, 0.0, True), (2, 35, 0.0, True),
            (0, 40, 0.0, True), (1, 40, 0.0, True), (2, 40, 0.0, True),
        ]
        xy_c = {(c[0], c[1]): [idx] for idx, c in enumerate(cl_c)}
        to_c = np.full((len(cl_c), 8), -1, dtype=np.int32)
        cd_c = np.full((len(cl_c), 8), bnav.EDGE, dtype=np.uint8)
        for a, b, d_ab in (
            (0, 1, 0), (1, 2, 0), (3, 4, 0), (5, 6, 0),
            (7, 8, 0), (9, 10, 0), (7, 9, 2), (8, 10, 2),
            (11, 12, 0), (12, 13, 0),
            # 3-cell bridge grid connections (E and N)
            (14, 15, 0), (15, 16, 0), (17, 18, 0), (18, 19, 0), (20, 21, 0), (21, 22, 0),
            (14, 17, 2), (15, 18, 2), (16, 19, 2), (17, 20, 2), (18, 21, 2), (19, 22, 2),
            # 1-cell wall-backed ledge (E)
            (23, 24, 0), (24, 25, 0),
            # Deep 155u overhang ledge (E)
            (26, 27, 0), (27, 28, 0),
        ):
            to_c[a, d_ab] = b; cd_c[a, d_ab] = bnav.WALKED
            d_ba = (d_ab + 4) % 8
            to_c[b, d_ba] = a; cd_c[b, d_ba] = bnav.WALKED
        er_c, cd_diag = _erode_lethal_cliff_rims(None, cl_c, xy_c, to_c, cd_c, pitch=8.0, workers=1)
        assert 2 in er_c and 1 in er_c, f"sloped lethal cliff lip + downhill neighbor must erode: {er_c}, {cd_diag}"
        assert 3 not in er_c and 4 not in er_c, f"safe 80u interior balcony must NOT erode: {er_c}"
        assert 5 not in er_c and 6 not in er_c, f"railed wall edge must NOT erode: {er_c}"
        assert not ({7, 8, 9, 10} & er_c), f"narrow 2-cell flat unrailed bridge must NOT erode: {er_c}, {cd_diag}"
        assert not ({11, 12, 13} & er_c), f"waist-high prop ledge above walkable ground must NOT erode: {er_c}, {cd_diag}"
        assert not ({17, 18, 19} & er_c), f"3-cell unrailed bridge center spine MUST be preserved: {er_c}, {cd_diag}"
        assert {23, 24, 25}.issubset(er_c), f"1-cell wall-backed cliff ledge (no opposite drop) MUST erode: {er_c}, {cd_diag}"
        assert 28 in er_c, f"deep 155u rock overhang (>waist_drop_u=96u) MUST erode: {er_c}, {cd_diag}"
        assert cd_diag["bridge_protected"] >= 7 and cd_diag["waist_prop_saved"] >= 1, cd_diag

        # Coarse 32u flood KG/KB: 45-deg staircase upward (+32u/32u cell), Z-bin probe poisoning, and sheer +40u wall
        # - Row y=0: 45-deg ramp x=0..128 (z=0, 32, 64, 96, 128)
        # - Row y=256: same-zb=2 probe poisoning (low seed at y=288 z=45.2 vs stair seed at y=256 z=54.4 -> uphill x=32 z=86.4)
        # - Row y=512: sheer +40u wall at x=32 (z=0 -> z=40, MUST NOT climb)
        coarse_surfaces = {
            (0, 0): 0.0, (32, 0): 32.0, (64, 0): 64.0, (96, 0): 96.0, (128, 0): 128.0,
            (0, 288): 45.2, (0, 256): 54.4, (32, 256): 86.4,
            (0, 512): 0.0, (32, 512): 40.0,
        }

        def _mock_coarse_45(world, starts, ends, box=STAND_BOX, **kw):
            n_q = len(starts)
            raw = np.zeros((n_q, 44), dtype=np.uint8)
            for i in range(n_q):
                sx, sy, sz = float(starts[i, 0]), float(starts[i, 1]), float(starts[i, 2])
                ex, ey, ez = float(ends[i, 0]), float(ends[i, 1]), float(ends[i, 2])
                if abs(sz - ez) < 1e-4:
                    # Horizontal sweep: clear if both endpoints are in coarse_surfaces and sweep clears both floors
                    p1 = (int(round(sx)), int(round(sy)))
                    p2 = (int(round(ex)), int(round(ey)))
                    ok_h = (
                        (p1 in coarse_surfaces)
                        and (p2 in coarse_surfaces)
                        and (sz >= coarse_surfaces[p1] + 0.5)
                        and (sz >= coarse_surfaces[p2] + 0.5)
                    )
                    frac, ss, wk = (1.0, 0, 0) if ok_h else (0.0, 1, 0)
                else:
                    # Downward probe: startsolid if start z is below the floor surface at (sx, sy)
                    p = (int(round(sx)), int(round(sy)))
                    zf = coarse_surfaces.get(p)
                    if zf is None:
                        frac, ss, wk = 1.0, 0, 0
                    elif sz < zf + 0.5:
                        frac, ss, wk = 0.0, 1, 0
                    elif ez <= zf <= sz:
                        frac, ss, wk = (sz - zf) / max(sz - ez, 1e-4), 0, 1
                    else:
                        frac, ss, wk = 1.0, 0, 0
                raw[i, 0:4] = np.frombuffer(struct.pack("<f", frac), dtype=np.uint8)
                raw[i, 0x29] = ss
                raw[i, 0x2A] = wk
            return np.zeros(n_q, dtype=np.int32), raw

        globals()["_nhost_box_traces"] = _mock_coarse_45
        c_ramp = _coarse_32u_flood(None, [(0.0, 0.0, 0.0)], nhost_exe=None, workers=1, max_waves=10)
        assert any(k[0] == 4 and k[1] == 0 and abs(z - 128.0) < 1.0 for k, z in c_ramp.items()), (
            f"45-deg coarse ramp (+32u/cell) MUST climb to top (x=128, z=128): {c_ramp}"
        )
        # Cross-wave Z-bin poisoning: wave 0 at z=45.2 (zb=2) probes (32,256) at ds=85.2 < 86.4 (startsolid!)
        # and reaches (0,256) at z=54.4 (still zb=2); wave 1 MUST re-probe (32,256) at z=54.4 -> reaches 86.4!
        c_pois = _coarse_32u_flood(
            None, [(0.0, 288.0, 45.2)], nhost_exe=None, workers=1, max_waves=6
        )
        assert any(k[0] == 1 and k[1] == 8 and abs(z - 86.4) < 1.0 for k, z in c_pois.items()), (
            f"lower z=45.2 in zb=2 MUST NOT poison stair probe from z=54.4 to z=86.4: {c_pois}"
        )
        c_wall = _coarse_32u_flood(None, [(0.0, 512.0, 0.0)], nhost_exe=None, workers=1, max_waves=6)
        assert not any(k[0] == 1 and k[1] == 16 for k in c_wall), (
            f"sheer +40u ledge (>34u) MUST NOT be climbed in coarse flood: {c_wall}"
        )

        # Objective extraction from zones.bin MapEnts + g_entities[ENT_TARGETNAME=0x17A] & reachability check
        syn_data = bytearray(pdw.DATA_LEN)
        sl_base = pdw.DATA_VA + 0x1000
        struct.pack_into("<I", syn_data, pdw.SL_BASE_PTR - pdw.DATA_VA, sl_base)

        def _put_sl(sid: int, text: str) -> None:
            pos = sl_base + sid * 12 + 4 - pdw.DATA_VA
            raw_s = text.encode("latin1") + b"\x00"
            syn_data[pos : pos + len(raw_s)] = raw_s

        _put_sl(1, "mp_tdm_spawn")
        _put_sl(2, "trigger_multiple")
        _put_sl(3, "radiotrigger")
        # Slot 0: spawn at (100, 100, 0)
        o0 = pdw.GENT - pdw.DATA_VA
        struct.pack_into("<H", syn_data, o0 + pdw.ENT_CLASSNAME, 1)
        struct.pack_into("<3f", syn_data, o0 + 0x138, 100.0, 100.0, 0.0)
        # Slot 1: in-bounds radiotrigger at (200, 100, 40) via ENT_TARGETNAME=0x17A
        o1 = pdw.GENT + pdw.GENT_STRIDE - pdw.DATA_VA
        struct.pack_into("<H", syn_data, o1 + pdw.ENT_CLASSNAME, 2)
        struct.pack_into("<H", syn_data, o1 + pdw.ENT_TARGETNAME, 3)
        struct.pack_into("<3f", syn_data, o1 + 0x138, 200.0, 100.0, 40.0)
        # Slot 2: off-map staging radiotrigger at (-8512, 9344, 72) -> MUST BE FILTERED OUT!
        o2 = pdw.GENT + 2 * pdw.GENT_STRIDE - pdw.DATA_VA
        struct.pack_into("<H", syn_data, o2 + pdw.ENT_CLASSNAME, 2)
        struct.pack_into("<H", syn_data, o2 + pdw.ENT_TARGETNAME, 3)
        struct.pack_into("<3f", syn_data, o2 + 0x138, -8512.0, 9344.0, 72.0)

        syn_mapents = (
            '{\n"classname" "worldspawn"\n}\n'
            '{\n"classname" "script_model"\n"targetname" "hq_hardpoint"\n"origin" "220 120 16"\n}\n'
            '{\n"classname" "trigger_radius"\n"targetname" "flag_primary"\n"script_label" "_a"\n"origin" "300 200 0"\n}\n'
            '{\n"classname" "trigger_use_touch"\n"targetname" "bombzone"\n"script_label" "_b"\n"origin" "350 250 8"\n}\n'
            '{\n"classname" "trigger_use_touch"\n"targetname" "dd_bombzone"\n"script_label" "_a"\n"origin" "400 250 8"\n}\n'
            '{\n"classname" "trigger_radius"\n"targetname" "ctf_zone_allies"\n"origin" "450 200 0"\n}\n'
            '{\n"classname" "script_model"\n"targetname" "sab_bomb"\n"origin" "500 200 0"\n}\n'
            '{\n"classname" "trigger_use_touch"\n"targetname" "bombtrigger"\n"origin" "-7272 4736 3668"\n}\n'
            '{\n"classname" "trigger_multiple"\n"targetname" "radiotrigger"\n"origin" "-8512 9344 72"\n}\n'
        ).encode("latin1")
        syn_cap = {
            "data": syn_data,
            "zones": {"records": [{"kind": "zone_block", "bytes": b"\x00" + syn_mapents + b"\x00"}]},
            "t": {"ps": bytearray(0x40)},
        }
        g_ents = pdw.scan_entities(syn_data)
        assert len(g_ents) == 3 and g_ents[1]["targetname"] == "radiotrigger", g_ents
        me_ents = pdw.extract_mapents_from_capture(syn_cap)
        assert len(me_ents) == 9, len(me_ents)
        objs_ex = pdw.extract_objectives_from_capture(syn_cap)
        obj_kinds = sorted(o["kind"] for o in objs_ex)
        assert obj_kinds == ["CTF_flag", "DD_bombzone", "DOM_flag", "HQ_radio", "HQ_trigger", "SAB_bomb", "SD_bombzone"], obj_kinds
        sp_ex, all_ex = extract_seeds_from_capture(syn_cap)
        assert len(sp_ex) == 1 and len(all_ex) == 8, (len(sp_ex), len(all_ex))
        assert not any(abs(p[0] + 8512.0) < 10.0 or abs(p[0] + 7272.0) < 10.0 for p in all_ex), all_ex

        # Objective reachability KG (within <=64u XY, <=48u Z) vs KB (cut-off rooftop +180u Z)
        r_cells = [(27, 15, 0.0, True)]  # (216, 120, 0) -> 4u XY, 16u Z from hq_hardpoint (220, 120, 16)!
        r_objs = [
            {"kind": "HQ_radio", "targetname": "hq_hardpoint", "label": "", "origin": (220.0, 120.0, 16.0)},
            {"kind": "HQ_radio", "targetname": "hq_hardpoint", "label": "", "origin": (220.0, 120.0, 180.0)},
            {"kind": "HQ_trigger", "targetname": "radiotrigger", "label": "", "origin": (220.0, 120.0, 64.0)},
        ]
        or_res = _evaluate_objective_reachability(r_objs, r_cells, {0}, pitch=8.0)
        assert or_res["total"] == 2 and or_res["reachable"] == 1 and or_res["unreachable_count"] == 1, or_res
        assert or_res["unreachable"][0]["origin"] == [220.0, 120.0, 180.0], or_res
    finally:
        globals()["_nhost_box_traces"] = orig_trace

    print(
        f"bare_floor selftest PASS ({len(c1)} patio/HESCO candidates, 0 leaks, cross-comp mantle priority PASS, "
        f"3-stage hazard filter PASS: coarse_max_x={max_cx_u:.0f}, halo_8u_max_x={max_8u_x:.0f}, halo_rejected={rej_h}, "
        f"Fix#1 stance walld + Catch#1 ceiling-clamped step-up 4/4 + Step1.1 low-lintel floor-finder 5/5 + Step1.3 cliff-rim KG/KB + 45deg-stair/zbin + MapEnts/ENT_TARGETNAME objective seeding KG/KB PASS)"
    )
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--selftest", action="store_true", help="Run offline unit tests and exit")
    ap.add_argument("--capture-dir", type=Path)
    ap.add_argument("--stem")
    ap.add_argument("--map")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--nhost", type=Path, default=None)
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    if args.selftest:
        return _selftest()
    if not (args.capture_dir and args.stem and args.map and args.out):
        ap.error("--capture-dir, --stem, --map, and --out are required unless --selftest is given")
    st = bake_bare_floor(
        args.capture_dir,
        args.stem,
        args.map,
        args.out,
        nhost_exe=args.nhost,
        workers=args.workers,
    )
    print(json.dumps(st, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
