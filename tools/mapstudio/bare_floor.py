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
    """Return (spawns, all_seeds) directly from captured .data.bin entity table."""
    ents = pdw.scan_entities(cap["data"])
    spawns: list[tuple[float, float, float]] = []
    objectives: list[tuple[float, float, float]] = []
    for e in ents:
        cls = e["classname"].lower()
        orig = e["origin"]
        if not all(math.isfinite(v) for v in orig) or max(abs(v) for v in orig) < 1.0:
            continue
        if "intermission" in cls:
            continue
        if "spawn" in cls or cls == "info_player_start":
            spawns.append(tuple(float(v) for v in orig))
        elif any(k in cls for k in ("flag", "bombzone", "hq", "dom_flag", "ctf_")):
            objectives.append(tuple(float(v) for v in orig))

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
    all_seeds = _dedup(spawns + objectives)
    return spawns, all_seeds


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
    probed: set[tuple[int, int, int]] = set()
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
                probed.add(k)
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
            probed.add(k)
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
                    elif qk not in probed and qk not in to_probe:
                        to_probe[qk] = z

        if to_probe:
            items = list(to_probe.items())
            xy = np.array([[k[0] * P, k[1] * P] for k, _ in items], dtype=np.float32)
            zq = np.array([z for _, z in items], dtype=np.float32)
            ds = np.column_stack([xy, zq + 36.0]).astype(np.float32)
            de = np.column_stack([xy, zq - 64.0]).astype(np.float32)
            _, raw_d = _nhost_box_traces(w, ds, de, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
            frac_d, ss_d, walk_d, _, _ = _parse_raw44(raw_d)
            z_land = ds[:, 2] + frac_d * (de[:, 2] - ds[:, 2])
            ok_d = (~ss_d) & (frac_d < 1.0) & walk_d
            for i, (qk, _z0) in enumerate(items):
                probed.add(qk)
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
                    if -48.0 <= dz <= 30.0:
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
            pa_hi = pa[retry_w].copy()
            pb_hi = pb[retry_w].copy()
            pa_hi[:, 2] = base_z[retry_w] + np.float32(18.0)
            pb_hi[:, 2] = base_z[retry_w] + np.float32(18.0)
            _, raw_hi = _nhost_box_traces(w, pa_hi, pb_hi, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
            f_hi, ss_hi, _, g_hi, _ = _parse_raw44(raw_hi)
            pass_w[retry_w] = ((~ss_hi) & (f_hi >= 0.999)) | g_hi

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
) -> tuple[dict[tuple[int, int], list[tuple[float, bool]]], int]:
    """Merge Phase 2 8u column hits, deduping within 12u and rejecting any point overlapping hazards."""
    by_xy: dict[tuple[int, int], list[tuple[float, bool]]] = defaultdict(list)
    hazard_rejected = 0
    for i, ((ix, iy, _zb), _zq) in enumerate(q_items):
        if ok_s[i]:
            zl, is_stand = float(z_s[i]), True
        elif ok_c[i]:
            zl, is_stand = float(z_c[i]), False
        else:
            continue
        if hazards is not None and not hazards.is_safe_point((float(ix) * pitch, float(iy) * pitch, zl)):
            hazard_rejected += 1
            continue
        layers = by_xy[(ix, iy)]
        merged = False
        for li, (ez, est) in enumerate(layers):
            if abs(ez - zl) < 12.0:
                if is_stand and not est:
                    layers[li] = (zl, True)
                merged = True
                break
        if not merged:
            layers.append((zl, is_stand))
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
) -> tuple[list[tuple[int, int, float, bool]], dict[str, int]]:
    """Verify in-place STAND (70u) / CROUCH (50u) headroom at z+0.25 for every 8u cell.

    Catches low ceilings/overhangs where the downward trace started above or slid under
    a 50..69u soffit (demoted to crouch-only) or a <50u wedge trap (dropped).
    """
    if not cells_list:
        return [], {"stand_demoted_crouch": 0, "dropped_under_50u": 0}
    pts = np.array([[c[0] * pitch, c[1] * pitch, c[2] + 0.25] for c in cells_list], dtype=np.float32)
    is_st = np.array([bool(c[3]) for c in cells_list], dtype=bool)
    keep = np.ones(len(cells_list), dtype=bool)

    # 1. Check all stand-flagged cells in-place with STAND_BOX (70u)
    st_idx = np.flatnonzero(is_st)
    demoted = 0
    if len(st_idx) > 0:
        _, raw_s = _nhost_box_traces(world, pts[st_idx], pts[st_idx], STAND_BOX, nhost_exe=nhost_exe, workers=workers)
        solid_s = (raw_s[:, 0x28] != 0) | (raw_s[:, 0x29] != 0)
        if bool(solid_s.any()):
            bad_st = st_idx[solid_s]
            is_st[bad_st] = False
            demoted = int(len(bad_st))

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

    out = [
        (cells_list[i][0], cells_list[i][1], cells_list[i][2], bool(is_st[i]))
        for i in range(len(cells_list))
        if keep[i]
    ]
    return out, {"stand_demoted_crouch": demoted, "dropped_under_50u": dropped}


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
    z_c = np.zeros(len(q_items), dtype=np.float32)
    if len(retry_idx) > 0:
        _, raw_c = _nhost_box_traces(world, ds[retry_idx], de[retry_idx], CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
        frac_c, ss_c, walk_c, _, _ = _parse_raw44(raw_c)
        ok_rc = (~ss_c) & (frac_c < 1.0) & walk_c
        ok_c[retry_idx] = ok_rc
        z_c[retry_idx] = ds[retry_idx, 2] + frac_c * (de[retry_idx, 2] - ds[retry_idx, 2])

    # Merge discovered 8u cells, deduping layers within 12u at same (ix, iy) and filtering hazards
    by_xy, hazard_rejected_8u = _merge_phase2_8u_cells(
        q_items, ok_s, z_s, ok_c, z_c, pitch=PITCH, hazards=hazards
    )

    # Build flat cell table (ix, iy, z, is_stand), then verify exact in-place headroom
    raw_cells_list: list[tuple[int, int, float, bool]] = []
    for (ix, iy) in sorted(by_xy.keys()):
        layers = sorted(by_xy[(ix, iy)], key=lambda x: x[0])
        for zl, is_stand in layers:
            raw_cells_list.append((ix, iy, zl, is_stand))
    cells_list, headroom_diag = _verify_8u_cell_headroom(
        world, raw_cells_list, pitch=PITCH, nhost_exe=nhost_exe, workers=workers
    )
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
    for sc in spawn_cells:
        if sc in seen_sp:
            continue
        comp_s = _bfs([sc])
        in_c = [s for s in spawn_cells if s in comp_s]
        seen_sp.update(in_c)
        if len(in_c) > spawns_in_primary:
            spawns_in_primary = len(in_c)
    spawn_conn_pct = 100.0 * spawns_in_primary / len(spawn_cells)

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
        "coarse_32u_cells": len(coarse),
        "mantle_top_seeds": len(mantle_top_seeds),
        "raw_8u_cells": n_raw,
        "hazard_rejected_8u": hazard_rejected_8u,
        "headroom_diag": headroom_diag,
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
    finally:
        globals()["_nhost_box_traces"] = orig_trace

    print(
        f"bare_floor selftest PASS ({len(c1)} patio/HESCO candidates, 0 leaks, cross-comp mantle priority PASS, "
        f"3-stage hazard filter PASS: coarse_max_x={max_cx_u:.0f}, halo_8u_max_x={max_8u_x:.0f}, halo_rejected={rej_h}, "
        f"Fix#1 stance walld + Catch#1 ceiling-clamped step-up 4/4 KG/KB PASS)"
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
