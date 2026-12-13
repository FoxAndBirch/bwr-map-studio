"""Bake-time steep uphill walk audit: batched 3-point nhost pre-filter + live 3 ms PureS1Worker Pmove.

Audits all live WALKED edges (u, v) with 5.0 < (z_rest[v] - z_rest[u]) <= 18.0 and stance <= 2:
  - Stage A: Select surviving WALKED uphill candidates (dz in (5.0, 18.0], stance <= 2).
  - Stage B: Fast batched 3-point nhost ground-normal pre-filter (t = 0.25, 0.50, 0.75) with
    walkable == 1 (normal.z >= 0.7), startsolid == 0, monotonic rise <= 4.5 u per quarter-step,
    and full stance headroom. Smooth ramps fast-pass without Pmove.
  - Stage C: Exact live [3]*16 + [2] (3 ms subtick) PureS1Worker uphill walk test from rest
    (190 u/s standing for 5 frames / crouched for 7 frames, no sprint, no jump). Failing directed
    uphill edges (u, v) are returned for demotion while preserving downhill (v, u).
  - Stage D: Residual diagonal 2-step L-walk guard. If a diagonal (u, v) fails while a cardinal
    L-path u -> w -> v still survives, simulate the 2-step L-walk in PureS1Worker; only if the
    2-step L-walk itself fails, demote the failing uphill cardinal leg so 4-neighbor polygonization
    cannot merge u and v into one convex area.

Usage:
  python tools/navbake/steep_walk_audit.py --selftest
"""

from __future__ import annotations

import argparse
import math
import os
import struct
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _p in (HERE, HERE / "poly", REPO / "tools" / "mapstudio", REPO / "tools" / "plugin", REPO / "tools" / "enginehost"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import bare_floor as bf  # noqa: E402
import bnav  # noqa: E402
import ehproto as ep  # noqa: E402
import pure_db3_world as pdw  # noqa: E402

STAND_BOX = bf.STAND_BOX
CROUCH_BOX = bf.CROUCH_BOX
SETTLE_BOX = ((-15.0, -15.0, 0.0), (15.0, 15.0, 30.0))

CROUCH_BTN = 0x200
NONE_ENT = 2047
FRAME_3MS = (3,) * 16 + (2,)

DEFAULT_MIN_DZ = 5.0
DEFAULT_MAX_DZ = 18.0
MAX_QUARTER_STEP_RISE = 4.5
MIN_QUARTER_STEP_DIP = -2.0


def settle_floor_z(
    F: dict[str, Any],
    world: pdw.PureDB3World,
    *,
    nhost_exe: Path | None = None,
    workers: int = 4,
    active_mask: np.ndarray | None = None,
) -> np.ndarray:
    """Resolve exact nhost floor z_rest using 30u SETTLE_BOX (matching stamp_nav_stance Pass 1)."""
    n = int(F["n"])
    cell = float(F["cell"])
    x = np.asarray(F["ix"], dtype=np.float32) * np.float32(cell)
    y = np.asarray(F["iy"], dtype=np.float32) * np.float32(cell)
    z = np.asarray(F["z"], dtype=np.float32)
    z_rest = z.copy()
    if n == 0:
        return z_rest
    live_idx = np.flatnonzero(active_mask) if active_mask is not None else np.arange(n, dtype=np.int64)
    if len(live_idx) == 0:
        return z_rest

    for z_hi, z_lo in ((18.0, -6.0), (10.0, -6.0), (2.0, -6.0)):
        if len(live_idx) == 0:
            break
        s = np.column_stack([x[live_idx], y[live_idx], z[live_idx] + np.float32(z_hi)]).astype(np.float32)
        e = np.column_stack([x[live_idx], y[live_idx], z[live_idx] + np.float32(z_lo)]).astype(np.float32)
        _, rw = bf._nhost_box_traces(world, s, e, SETTLE_BOX, nhost_exe=nhost_exe, workers=workers)
        f, ss, wk, _, _ = bf._parse_raw44(rw)
        zh = (z[live_idx] + np.float32(z_hi)) - f * np.float32(z_hi - z_lo)
        ok = (~ss) & (f < 1.0) & wk & (np.abs(zh - z[live_idx]) <= 18.0)
        if bool(ok.any()):
            z_rest[live_idx[ok]] = zh[ok]
        live_idx = live_idx[ss]
    return z_rest


def _prefilter_stage_b(
    world: pdw.PureDB3World,
    x: np.ndarray,
    y: np.ndarray,
    z_rest: np.ndarray,
    stance: np.ndarray,
    u_arr: np.ndarray,
    v_arr: np.ndarray,
    *,
    nhost_exe: Path | None = None,
    workers: int = 4,
) -> np.ndarray:
    """Fast batched 3-point nhost ground-normal + monotonic rise + headroom pre-filter.

    Returns bool[M] fast_pass mask (True = smooth walkable ramp; False = send to Stage C Pmove).
    """
    m = len(u_arr)
    if m == 0:
        return np.zeros(0, dtype=bool)

    ux, uy, uz = x[u_arr], y[u_arr], z_rest[u_arr]
    vx, vy, vz = x[v_arr], y[v_arr], z_rest[v_arr]
    want_stand = (stance[u_arr] == 1) & (stance[v_arr] == 1)

    ts = (0.25, 0.50, 0.75)
    z_hits = np.empty((3, m), dtype=np.float32)
    px_all = np.empty((3, m), dtype=np.float32)
    py_all = np.empty((3, m), dtype=np.float32)
    ok = np.ones(m, dtype=bool)

    # Batch all 3 ground-normal settle traces in one nhost call (3*M traces)
    s_list = []
    e_list = []
    for k, t in enumerate(ts):
        tf = np.float32(t)
        px = ux + tf * (vx - ux)
        py = uy + tf * (vy - uy)
        pz = uz + tf * (vz - uz)
        px_all[k] = px
        py_all[k] = py
        s_list.append(np.column_stack([px, py, pz + np.float32(14.0)]))
        e_list.append(np.column_stack([px, py, pz - np.float32(10.0)]))

    s_cat = np.vstack(s_list).astype(np.float32)
    e_cat = np.vstack(e_list).astype(np.float32)
    _, rw = bf._nhost_box_traces(world, s_cat, e_cat, SETTLE_BOX, nhost_exe=nhost_exe, workers=workers)
    frac, ss, walk, _, _ = bf._parse_raw44(rw)
    z_all = s_cat[:, 2] - frac * np.float32(24.0)

    for k in range(3):
        sl = slice(k * m, (k + 1) * m)
        z_hits[k] = z_all[sl]
        ok &= (~ss[sl]) & (frac[sl] < 1.0) & walk[sl]

    # Monotonic gentle rise check across (uz, z25, z50, z75, vz)
    steps_z = (
        z_hits[0] - uz,
        z_hits[1] - z_hits[0],
        z_hits[2] - z_hits[1],
        vz - z_hits[2],
    )
    for dz_q in steps_z:
        ok &= (dz_q <= np.float32(MAX_QUARTER_STEP_RISE)) & (dz_q >= np.float32(MIN_QUARTER_STEP_DIP))

    # Full stance headroom check at all 3 intermediate stations (for remaining fast-pass candidates)
    cand_s = np.flatnonzero(ok & want_stand)
    if len(cand_s) > 0:
        pts_s = np.vstack([
            np.column_stack([px_all[k, cand_s], py_all[k, cand_s], z_hits[k, cand_s] + np.float32(0.25)])
            for k in range(3)
        ]).astype(np.float32)
        _, rws = bf._nhost_box_traces(world, pts_s, pts_s, STAND_BOX, nhost_exe=nhost_exe, workers=workers)
        _, ss_s, _, _, _ = bf._parse_raw44(rws)
        k_len = len(cand_s)
        bad_s = ss_s[0:k_len] | ss_s[k_len : 2 * k_len] | ss_s[2 * k_len : 3 * k_len]
        ok[cand_s[bad_s]] = False

    cand_c = np.flatnonzero(ok & (~want_stand))
    if len(cand_c) > 0:
        pts_c = np.vstack([
            np.column_stack([px_all[k, cand_c], py_all[k, cand_c], z_hits[k, cand_c] + np.float32(0.25)])
            for k in range(3)
        ]).astype(np.float32)
        _, rwc = bf._nhost_box_traces(world, pts_c, pts_c, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
        _, ss_c, _, _, _ = bf._parse_raw44(rwc)
        k_len = len(cand_c)
        bad_c = ss_c[0:k_len] | ss_c[k_len : 2 * k_len] | ss_c[2 * k_len : 3 * k_len]
        ok[cand_c[bad_c]] = False

    return ok


def _sim_uphill_edge(
    wk: pdw.PureS1Worker,
    ux: float,
    uy: float,
    uz: float,
    vx: float,
    vy: float,
    vz: float,
    is_crouch: bool,
) -> bool:
    """Test a single uphill walk edge from rest at exact [3]*16 + [2] bot cadence (no sprint, no jump)."""
    dx = vx - ux
    dy = vy - uy
    hd = math.hypot(dx, dy)
    if hd < 1e-3:
        return True
    dir_x, dir_y = dx / hd, dy / hd
    yaw = math.degrees(math.atan2(dy, dx)) % 360.0
    n_frames = 10 if is_crouch else 8
    bt = CROUCH_BTN if is_crouch else 0
    wk.init_state((ux, uy, uz + 0.125), yaw=yaw, pitch=0.0, stance=(1 if is_crouch else 0), vel=(0.0, 0.0, 0.0))
    cmds = [(ms, 127, 0, bt, (0.0, yaw, 0.0)) for _ in range(n_frames) for ms in FRAME_3MS]
    _head, steps = wk.step_batch(cmds, return_all=True)
    need_along = hd - 2.0
    z_lo = vz - 2.0
    z_hi = vz + 6.0
    for st in steps:
        if int(st["ground_entity"]) == NONE_ENT:
            continue
        ox, oy, oz = st["origin"]
        if not (z_lo <= oz <= z_hi):
            continue
        rx, ry = ox - ux, oy - uy
        along = rx * dir_x + ry * dir_y
        if along < need_along:
            continue
        perp = abs(-rx * dir_y + ry * dir_x)
        if perp <= 6.0:
            return True
    return False


def _sim_lwalk_2step(
    wk: pdw.PureS1Worker,
    ux: float,
    uy: float,
    uz: float,
    wx: float,
    wy: float,
    wz: float,
    vx: float,
    vy: float,
    vz: float,
    is_crouch: bool,
) -> int:
    """Simulate a 2-step cardinal L-walk u -> w -> v from rest at [3]*16 + [2].

    Returns:
      0 = PASS (reached v grounded)
      1 = Leg 1 (u -> w) failed
      2 = Leg 1 reached w, Leg 2 (w -> v) failed
    """
    n_frames = 10 if is_crouch else 8
    bt = CROUCH_BTN if is_crouch else 0

    dx1, dy1 = wx - ux, wy - uy
    hd1 = math.hypot(dx1, dy1)
    dir1x, dir1y = dx1 / max(hd1, 1e-6), dy1 / max(hd1, 1e-6)
    yaw1 = math.degrees(math.atan2(dy1, dx1)) % 360.0

    dx2, dy2 = vx - wx, vy - wy
    hd2 = math.hypot(dx2, dy2)
    dir2x, dir2y = dx2 / max(hd2, 1e-6), dy2 / max(hd2, 1e-6)
    yaw2 = math.degrees(math.atan2(dy2, dx2)) % 360.0

    wk.init_state((ux, uy, uz + 0.125), yaw=yaw1, pitch=0.0, stance=(1 if is_crouch else 0), vel=(0.0, 0.0, 0.0))

    # Leg 1: walk frame-by-frame toward w until grounded at w
    reached_w = False
    for _fr in range(n_frames):
        cmds = [(ms, 127, 0, bt, (0.0, yaw1, 0.0)) for ms in FRAME_3MS]
        _, steps = wk.step_batch(cmds, return_all=True)
        for st in steps:
            if int(st["ground_entity"]) == NONE_ENT:
                continue
            ox, oy, oz = st["origin"]
            rx, ry = ox - ux, oy - uy
            if (
                (rx * dir1x + ry * dir1y) >= hd1 - 2.0
                and abs(-rx * dir1y + ry * dir1x) <= 6.0
                and (wz - 2.0 <= oz <= wz + 6.0)
            ):
                reached_w = True
                break
        if reached_w:
            break
    if not reached_w:
        return 1

    # Leg 2: continue live from current state turning yaw toward v
    cmds2 = [(ms, 127, 0, bt, (0.0, yaw2, 0.0)) for _ in range(n_frames) for ms in FRAME_3MS]
    _, steps2 = wk.step_batch(cmds2, return_all=True)
    for st in steps2:
        if int(st["ground_entity"]) == NONE_ENT:
            continue
        ox, oy, oz = st["origin"]
        rx, ry = ox - wx, oy - wy
        if (
            (rx * dir2x + ry * dir2y) >= hd2 - 2.0
            and abs(-rx * dir2y + ry * dir2x) <= 6.0
            and (vz - 2.0 <= oz <= vz + 6.0)
        ):
            return 0
    return 2


def audit_steep_walks(
    F: dict[str, Any],
    world: pdw.PureDB3World,
    *,
    stance: np.ndarray | None = None,
    z_rest: np.ndarray | None = None,
    existing_forbid: set[tuple[int, int]] | None = None,
    nhost_exe: Path | None = None,
    s1host_exe: Path | None = None,
    workers: int = 4,
    min_dz: float = DEFAULT_MIN_DZ,
    max_dz: float = DEFAULT_MAX_DZ,
) -> tuple[list[list[int]], dict[str, Any]]:
    """Run Stages A–D steep uphill walk audit on floor dict F.

    Returns:
      forbid_pairs: sorted unique [[u, v], ...] directed uphill joins to demote
      diag: per-stage timing and count telemetry
    """
    t0 = time.perf_counter()
    n = int(F["n"])
    if n == 0:
        return [], {"n_cells": 0, "stage_a": 0, "stage_b_fastpass": 0, "stage_c_tested": 0, "stage_c_failed": 0, "stage_d_lwalk_tested": 0, "stage_d_lwalk_failed": 0, "forbid_total": 0, "elapsed_s": 0.0}

    cell = float(F["cell"])
    ix = np.asarray(F["ix"], dtype=np.int32)
    iy = np.asarray(F["iy"], dtype=np.int32)
    to = np.asarray(F["to"], dtype=np.int32)
    code = np.asarray(F["code"], dtype=np.uint8)
    x = ix.astype(np.float32) * np.float32(cell)
    y = iy.astype(np.float32) * np.float32(cell)

    if z_rest is None:
        zr = settle_floor_z(F, world, nhost_exe=nhost_exe, workers=workers)
    else:
        zr = np.asarray(z_rest, dtype=np.float32)

    if stance is None:
        st_arr = np.ones(n, dtype=np.int64)
    else:
        st_arr = np.asarray(stance, dtype=np.int64)

    ex_forbid = set(existing_forbid or ())

    # Stage A: all adjacent WALKED edges (u, v) with min_dz < dz <= max_dz and stance <= 2
    w_u, w_d = np.where((code == bnav.WALKED) & (to >= 0) & (to < n))
    w_v = to[w_u, w_d]
    if len(w_u) > 0:
        adj_ok = (np.abs(ix[w_v] - ix[w_u]) <= 1) & (np.abs(iy[w_v] - iy[w_u]) <= 1)
        dz_all = zr[w_v] - zr[w_u]
        cand_mask = adj_ok & (st_arr[w_u] <= 2) & (st_arr[w_v] <= 2) & (dz_all > min_dz) & (dz_all <= max_dz)
        c_idx = np.flatnonzero(cand_mask)
        if ex_forbid and len(c_idx) > 0:
            keep = [i for i in c_idx.tolist() if (int(w_u[i]), int(w_v[i])) not in ex_forbid]
            c_idx = np.asarray(keep, dtype=np.int64)
        u_cand = w_u[c_idx].astype(np.int32)
        v_cand = w_v[c_idx].astype(np.int32)
    else:
        u_cand = np.zeros(0, dtype=np.int32)
        v_cand = np.zeros(0, dtype=np.int32)

    # When stance was not supplied (e.g. bare-map pipeline), probe STAND/CROUCH on candidate endpoints
    # so crouch-only ramps are simulated crouched instead of falsely failing standing headroom.
    if stance is None and len(u_cand) > 0:
        ep_cells = np.unique(np.concatenate([u_cand, v_cand]))
        pts_ep = np.column_stack([x[ep_cells], y[ep_cells], zr[ep_cells] + np.float32(0.25)]).astype(np.float32)
        _, rw_es = bf._nhost_box_traces(world, pts_ep, pts_ep, STAND_BOX, nhost_exe=nhost_exe, workers=workers)
        _, ss_es, _, _, _ = bf._parse_raw44(rw_es)
        rem_cr = ep_cells[ss_es]
        if len(rem_cr) > 0:
            pts_ec = np.column_stack([x[rem_cr], y[rem_cr], zr[rem_cr] + np.float32(0.25)]).astype(np.float32)
            _, rw_ec = bf._nhost_box_traces(world, pts_ec, pts_ec, CROUCH_BOX, nhost_exe=nhost_exe, workers=workers)
            _, ss_ec, _, _, _ = bf._parse_raw44(rw_ec)
            st_arr[rem_cr[~ss_ec]] = 2
            st_arr[rem_cr[ss_ec]] = 3
            keep_st = (st_arr[u_cand] <= 2) & (st_arr[v_cand] <= 2)
            u_cand = u_cand[keep_st]
            v_cand = v_cand[keep_st]

    t_b0 = time.perf_counter()
    fast_pass = _prefilter_stage_b(world, x, y, zr, st_arr, u_cand, v_cand, nhost_exe=nhost_exe, workers=workers)
    t_b = time.perf_counter() - t_b0

    rem_idx = np.flatnonzero(~fast_pass)
    u_pm = u_cand[rem_idx]
    v_pm = v_cand[rem_idx]

    # Stage C: exact live [3]*16 + [2] PureS1Worker uphill walk test from rest
    t_c0 = time.perf_counter()
    failed_c: set[tuple[int, int]] = set()
    n_pm = len(u_pm)
    if n_pm > 0:
        n_w = max(1, min(int(workers), n_pm))
        items_c = [
            (
                int(u_pm[i]),
                int(v_pm[i]),
                float(x[u_pm[i]]),
                float(y[u_pm[i]]),
                float(zr[u_pm[i]]),
                float(x[v_pm[i]]),
                float(y[v_pm[i]]),
                float(zr[v_pm[i]]),
                bool(st_arr[u_pm[i]] == 2 or st_arr[v_pm[i]] == 2),
            )
            for i in range(n_pm)
        ]
        shards = [items_c[i::n_w] for i in range(n_w)]

        def _run_c(shard: list[tuple[Any, ...]]) -> list[tuple[int, int]]:
            bad: list[tuple[int, int]] = []
            with pdw.PureS1Worker(world, s1host_exe=s1host_exe) as wk:
                for u_i, v_i, ux, uy, uz, vx, vy, vz, is_cr in shard:
                    if not _sim_uphill_edge(wk, ux, uy, uz, vx, vy, vz, is_cr):
                        bad.append((u_i, v_i))
            return bad

        if n_w == 1:
            failed_c.update(_run_c(items_c))
        else:
            with ThreadPoolExecutor(max_workers=n_w) as ex:
                for part in ex.map(_run_c, shards):
                    failed_c.update(part)
    t_c = time.perf_counter() - t_c0

    # Stage D: Residual diagonal 2-step L-walk guard (§4.1 #2b)
    t_d0 = time.perf_counter()
    all_forbid = set(ex_forbid) | failed_c
    lwalk_cands: list[tuple[int, int, int, bool]] = []  # (u, w, v, is_crouch)

    # Index live cardinal WALKED neighbors per cell
    card_out: dict[int, dict[tuple[int, int], int]] = {}
    diag_fails = [(u, v) for u, v in failed_c if abs(int(ix[v]) - int(ix[u])) == 1 and abs(int(iy[v]) - int(iy[u])) == 1]
    if diag_fails:
        need_cells = {u for u, _ in diag_fails}
        for u in list(need_cells):
            dmap: dict[tuple[int, int], int] = {}
            uix, uiy = int(ix[u]), int(iy[u])
            for d in range(8):
                if int(code[u, d]) != bnav.WALKED:
                    continue
                nb = int(to[u, d])
                if nb < 0 or nb >= n or (u, nb) in all_forbid:
                    continue
                ddx, ddy = int(ix[nb]) - uix, int(iy[nb]) - uiy
                if abs(ddx) + abs(ddy) == 1:
                    dmap[(ddx, ddy)] = nb
            card_out[u] = dmap

        seen_lwalk: set[tuple[int, int, int]] = set()
        for u, v in diag_fails:
            ddx, ddy = int(ix[v]) - int(ix[u]), int(iy[v]) - int(iy[u])
            dmap = card_out.get(u, {})
            for step1 in ((ddx, 0), (0, ddy)):
                w_id = dmap.get(step1)
                if w_id is None or st_arr[w_id] > 2:
                    continue
                # Check if cardinal (w_id -> v) survives WALKED
                has_wv = False
                for d in range(8):
                    if int(code[w_id, d]) == bnav.WALKED and int(to[w_id, d]) == v and (w_id, v) not in all_forbid:
                        has_wv = True
                        break
                if has_wv and (u, w_id, v) not in seen_lwalk:
                    seen_lwalk.add((u, w_id, v))
                    is_cr = bool(st_arr[u] == 2 or st_arr[w_id] == 2 or st_arr[v] == 2)
                    lwalk_cands.append((u, w_id, v, is_cr))

    lwalk_added: set[tuple[int, int]] = set()
    if lwalk_cands:
        n_w = max(1, min(int(workers), len(lwalk_cands)))
        shards_d = [lwalk_cands[i::n_w] for i in range(n_w)]

        def _run_d(shard: list[tuple[int, int, int, bool]]) -> list[tuple[int, int]]:
            bad: list[tuple[int, int]] = []
            with pdw.PureS1Worker(world, s1host_exe=s1host_exe) as wk:
                for u_i, w_i, v_i, is_cr in shard:
                    rc = _sim_lwalk_2step(
                        wk,
                        float(x[u_i]), float(y[u_i]), float(zr[u_i]),
                        float(x[w_i]), float(y[w_i]), float(zr[w_i]),
                        float(x[v_i]), float(y[v_i]), float(zr[v_i]),
                        is_cr,
                    )
                    if rc == 1:
                        # Prefer forbidding the uphill leg; if leg 1 failed to reach w, forbid (u, w)
                        bad.append((u_i, w_i))
                    elif rc == 2:
                        bad.append((w_i, v_i))
            return bad

        if n_w == 1:
            lwalk_added.update(_run_d(lwalk_cands))
        else:
            with ThreadPoolExecutor(max_workers=n_w) as ex:
                for part in ex.map(_run_d, shards_d):
                    lwalk_added.update(part)
    t_d = time.perf_counter() - t_d0

    out_set = failed_c | lwalk_added
    out_pairs = [[u, v] for u, v in sorted(out_set)]
    diag = {
        "n_cells": n,
        "min_dz": float(min_dz),
        "max_dz": float(max_dz),
        "stage_a": int(len(u_cand)),
        "stage_b_fastpass": int(fast_pass.sum()),
        "stage_b_s": round(t_b, 3),
        "stage_c_tested": int(n_pm),
        "stage_c_failed": int(len(failed_c)),
        "stage_c_s": round(t_c, 3),
        "stage_d_lwalk_tested": int(len(lwalk_cands)),
        "stage_d_lwalk_failed": int(len(lwalk_added)),
        "stage_d_s": round(t_d, 3),
        "forbid_total": int(len(out_pairs)),
        "elapsed_s": round(time.perf_counter() - t0, 3),
    }
    return out_pairs, diag


def demote_nav_forbid_joins(nav_path: Path, forbid_pairs: list[list[int]]) -> int:
    """Demote directed WALKED edges (u, v) to WALL in a working BNAV v2/v3 file and update cells_fnv.

    Only touches code==WALKED slots (never GLASS/GLASS_DROP or the BNAV v3 pane table).
    NEVER call on stored/pinned floors — only on fresh working .nav files during bare-map baking.
    """
    if not forbid_pairs:
        return 0
    raw = bytearray(Path(nav_path).read_bytes())
    if len(raw) < 128 or raw[0:4] != b"BNAV":
        raise ValueError(f"Not a BNAV file: {nav_path}")
    ncells = struct.unpack_from("<I", raw, 36)[0]
    body_end = 128 + 64 * ncells
    if len(raw) < body_end:
        raise ValueError(f"Truncated BNAV file {nav_path}: {len(raw)} < {body_end}")

    demoted = 0
    for pair in forbid_pairs:
        u, v = int(pair[0]), int(pair[1])
        if not (0 <= u < ncells):
            continue
        base = 128 + 64 * u
        for d in range(8):
            if raw[base + 44 + d] == bnav.WALKED:
                nb = struct.unpack_from("<i", raw, base + 12 + 4 * d)[0]
                if nb == v:
                    struct.pack_into("<i", raw, base + 12 + 4 * d, -1)
                    raw[base + 44 + d] = bnav.WALL
                    demoted += 1

    if demoted > 0:
        new_fnv = bnav.fnv1a(memoryview(raw)[128:body_end])
        struct.pack_into("<I", raw, 48, new_fnv)
        Path(nav_path).write_bytes(raw)
    return demoted


def _resolve_host_exe(name: str) -> Path:
    env_key = "BWR_NHOST_EXE" if "nhost" in name else "BWR_S1HOST_EXE"
    ev = os.environ.get(env_key)
    if ev and Path(ev).is_file():
        return Path(ev)
    p = ep.HOST_HOME / "bin" / name
    if p.is_file():
        return p
    import audit_glass_sills as ags

    cand = ags.DEFAULT_NHOST.parent / name
    if cand.is_file():
        return cand
    raise FileNotFoundError(f"Missing {name}")


def selftest() -> int:
    """Real-engine KG + KB selftest: crouch soffit ramp KG, Highrise tight stairs KG, Afghan 3-spot & Fallen bevel KB."""
    import audit_glass_sills as ags

    nh = _resolve_host_exe("nhost.exe")
    s1 = _resolve_host_exe("s1host.exe")
    fails: list[str] = []

    def check(cond: bool, msg: str) -> None:
        if not cond:
            fails.append(msg)

    # 1. mp_afghan: crouch soffit ramp KG + 3 stuck rock-ridge spots KB
    af_spec = ags._lookup_movement_world("mp_afghan") or ags._find_capture_dir("mp_afghan")
    check(af_spec is not None, "Could not locate mp_afghan movement world")
    if af_spec is not None:
        w_af = pdw.build_pure_db3_world(af_spec[0], af_spec[1], mapname="mp_afghan", nhost_exe=nh, glass_broken=True, unlink_clients=True)
        with pdw.PureS1Worker(w_af, s1host_exe=s1) as wk:
            # KG1: 63.3u soffit +7.2u uphill crouch ramp PASSES crouched and FAILS standing
            ok_cr = _sim_uphill_edge(wk, 304.0, 1112.0, 210.1, 312.0, 1120.0, 217.3, is_crouch=True)
            ok_st = _sim_uphill_edge(wk, 304.0, 1112.0, 210.1, 312.0, 1120.0, 217.3, is_crouch=False)
            check(ok_cr and (not ok_st), f"KG1 Afghan soffit crouch ramp expected crouch=True stand=False, got ({ok_cr}, {ok_st})")

            # KB1: All 3 Afghan owner-match rock-ridge stuck spots MUST FAIL uphill at 3ms from rest
            af_spots = [
                ("spot1_ent6_a", 592.0, 2216.0, 211.9, 600.0, 2224.0, 223.4),
                ("spot2_ent6_b", 512.0, 2312.0, 198.8, 520.0, 2320.0, 215.2),
                ("spot3_ent8_a", 600.0, 2152.0, 176.8, 600.0, 2160.0, 193.7),
                ("spot3_ent8_b", 616.0, 2160.0, 180.1, 608.0, 2168.0, 197.1),
            ]
            for lbl, ux, uy, uz, vx, vy, vz in af_spots:
                ok_up = _sim_uphill_edge(wk, ux, uy, uz, vx, vy, vz, is_crouch=False)
                check(not ok_up, f"KB1 Afghan {lbl} ({ux},{uy},{uz})->({vx},{vy},{vz}) must FAIL uphill")

    # 2. mp_highrise: tight staircase risers KG MUST PASS at 3ms from rest
    hr_spec = ags._lookup_movement_world("mp_highrise") or ags._find_capture_dir("mp_highrise")
    check(hr_spec is not None, "Could not locate mp_highrise movement world")
    if hr_spec is not None:
        w_hr = pdw.build_pure_db3_world(hr_spec[0], hr_spec[1], mapname="mp_highrise", nhost_exe=nh, glass_broken=True, unlink_clients=True)
        with pdw.PureS1Worker(w_hr, s1host_exe=s1) as wk:
            hr_stairs = [
                ("hr_stair_slope_5u", -3632.0, 6960.0, 2846.8, -3640.0, 6960.0, 2852.1),
                ("hr_stair_10u", -3704.0, 6032.0, 2862.125, -3712.0, 6032.0, 2872.125),
                ("hr_stair_16u", -3704.0, 6408.0, 2856.125, -3712.0, 6408.0, 2872.125),
            ]
            for lbl, ux, uy, uz, vx, vy, vz in hr_stairs:
                ok_up = _sim_uphill_edge(wk, ux, uy, uz, vx, vy, vz, is_crouch=False)
                check(ok_up, f"KG2 Highrise {lbl} ({ux},{uy},{uz})->({vx},{vy},{vz}) must PASS uphill")

    # 3. mp_lambeth: Fallen +9.25u 84-deg bevel KB MUST FAIL at 3ms from rest
    la_spec = ags._lookup_movement_world("mp_lambeth") or ags._find_capture_dir("mp_lambeth")
    check(la_spec is not None, "Could not locate mp_lambeth movement world")
    if la_spec is not None:
        w_la = pdw.build_pure_db3_world(la_spec[0], la_spec[1], mapname="mp_lambeth", nhost_exe=nh, glass_broken=True, unlink_clients=True)
        with pdw.PureS1Worker(w_la, s1host_exe=s1) as wk:
            ok_bv = _sim_uphill_edge(wk, 2112.0, 464.0, -283.0, 2104.0, 464.0, -273.8, is_crouch=False)
            check(not ok_bv, "KB2 Fallen +9.25u 3ms bevel (2112,464,-283.0)->(2104,464,-273.8) must FAIL uphill")

    # 4. mp_hardhat: 39.5-deg construction deck ramp KG (small foot-lip hop lands at frame 5) MUST PASS
    hh_spec = ags._lookup_movement_world("mp_hardhat") or ags._find_capture_dir("mp_hardhat")
    check(hh_spec is not None, "Could not locate mp_hardhat movement world")
    if hh_spec is not None:
        w_hh = pdw.build_pure_db3_world(hh_spec[0], hh_spec[1], mapname="mp_hardhat", nhost_exe=nh, glass_broken=True, unlink_clients=True)
        with pdw.PureS1Worker(w_hh, s1host_exe=s1) as wk:
            ok_hh = _sim_uphill_edge(wk, 1184.0, 960.0, 246.1, 1192.0, 960.0, 252.8, is_crouch=False)
            check(ok_hh, "KG3 Hardhat construction deck ramp (1184,960,246.1)->(1192,960,252.8) must PASS uphill")

    if fails:
        print("steep_walk_audit selftest FAIL:")
        for f in fails:
            print("  -", f)
        return 1
    print(
        "steep_walk_audit selftest PASS: "
        "KG1 Afghan crouch soffit ramp PASS (stand FAIL), "
        "KG2 Highrise 5u/10u/16u stairs PASS, "
        "KG3 Hardhat deck ramp PASS, "
        "KB1 Afghan 3 rock-ridge spots FAIL, "
        "KB2 Fallen +9.25u 3ms bevel FAIL"
    )
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    ap.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
