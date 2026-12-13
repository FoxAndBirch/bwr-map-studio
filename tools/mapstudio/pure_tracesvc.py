"""100% Unicorn-Free Native Trace Service for BWR Map Studio.

Implements the exact public API of tools/enginehost/tracesvc.py (ask, fit, rise,
sweep, span, down, walkable, glass, hit_entity, sight_trace, bullet_trace,
vis_rays, world_movement) directly over PureDB3World + nhost.exe --launch, with
ZERO unicorn / uchost / f5 imports and configurable WORK dir + nhost.exe path.

Call `install_as_tracesvc(world, work_dir=..., nhost_exe=...)` before importing
bake_btz / bake_btc1 / bake_sky so the entire Stage 2 pipeline runs on plain
Python 3.14 with zero unicorn dependency.
"""

from __future__ import annotations

import struct
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
if str(REPO / "tools" / "enginehost") not in sys.path:
    sys.path.insert(0, str(REPO / "tools" / "enginehost"))

import ehproto as ep  # noqa: E402

TRACE = 0x50CF40
G_SIGHT_TRACE = 0x50D080
G_BULLET_TRACE = 0x50CFB0

SCR_V = ep.SCRATCH
SCR_OUT = SCR_V + 0x100
SCR_START = SCR_V + 0x200
SCR_END = SCR_V + 0x210
SCR_BOUNDS = SCR_V + 0x220

SIGHT_MASK = 0x801803
BULLET_MASK = 0x806831
CONTENTS_FOLIAGE = 0x2
CONTENTS_GLASS = 0x10
BULLET_FOLIAGE_MASK = 0x806833
SKIP_CONTENTS = 0x30000
GLASS_SURFACE_TYPE = 9

STANCE = {
    "stand": ((-15, -15, 0), (15, 15, 70)),
    "crouch": ((-15, -15, 0), (15, 15, 50)),
    "prone": ((-15, -15, 0), (15, 15, 30)),
}
MOVE_MASK, FIT_MASK, NONE = 0x2810011, 0x810011, 0x7FF

_SUBPROCESS_KW = {"creationflags": 0x08000000} if sys.platform == "win32" else {}

# Configurable runtime endpoints (set by pipeline.py before running bakers)
WORK: Path = Path(tempfile.gettempdir()) / "bwr-mapstudio-tracesvc"
NHOST_EXE: Path = ep.HOST_HOME / "bin" / "nhost.exe"
_ACTIVE_WORLDS: dict[str, Any] = {}

Q_DTYPE = np.dtype([
    ("start", "<f4", 3), ("end", "<f4", 3), ("mins", "<f4", 3), ("maxs", "<f4", 3),
    ("mask", "<u4"), ("pass_entity", "<u4"),
])
REQ_DTYPE = np.dtype([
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
RES_DTYPE = np.dtype([("head", "u1", ep.RESULT_HEAD.size), ("st", "u1", 80), ("raw", "u1", 44)])
SIGHT_REQ_DTYPE = np.dtype([
    ("target", "<u4"), ("regs", "<u4", 7), ("fcw", "<u2"), ("z", "<u2"), ("mxcsr", "<u4"),
    ("nargs", "<u4"), ("args", "<u4", 6),
    ("nwrites", "<u4"),
    ("w_hit_a", "<u4"), ("w_hit_n", "<u4"), ("w_hit", "<i4"),
    ("w_start_a", "<u4"), ("w_start_n", "<u4"), ("w_start", "<f4", 3),
    ("w_end_a", "<u4"), ("w_end_n", "<u4"), ("w_end", "<f4", 3),
    ("nreads", "<u4"), ("r_a", "<u4"), ("r_n", "<u4"),
    ("nclears", "<u4"),
    ("nrestores", "<u4"), ("flags", "<u4"),
])
RES_SIGHT_DTYPE = np.dtype([("head", "u1", ep.RESULT_HEAD.size), ("st", "u1", 80), ("hit", "<i4")])
BULLET_REQ_DTYPE = np.dtype([
    ("target", "<u4"), ("regs", "<u4", 7), ("fcw", "<u2"), ("z", "<u2"), ("mxcsr", "<u4"),
    ("nargs", "<u4"), ("args", "<u4", 6),
    ("nwrites", "<u4"),
    ("w_start_a", "<u4"), ("w_start_n", "<u4"), ("w_start", "<f4", 3),
    ("w_end_a", "<u4"), ("w_end_n", "<u4"), ("w_end", "<f4", 3),
    ("nreads", "<u4"), ("r_a", "<u4"), ("r_n", "<u4"),
    ("nclears", "<u4"), ("c_a", "<u4"), ("c_n", "<u4"),
    ("nrestores", "<u4"), ("flags", "<u4"),
])


def register_world(world: Any, *, work_dir: Path | None = None, nhost_exe: Path | None = None) -> None:
    global WORK, NHOST_EXE
    _ACTIVE_WORLDS[str(world.map)] = world
    if work_dir is not None:
        WORK = Path(work_dir)
        WORK.mkdir(parents=True, exist_ok=True)
    if nhost_exe is not None:
        NHOST_EXE = Path(nhost_exe)


def install_as_tracesvc(world: Any, *, work_dir: Path | None = None, nhost_exe: Path | None = None) -> None:
    """Bind this module into sys.modules['tracesvc'] so downstream bakers stay 100% unicorn-free."""
    register_world(world, work_dir=work_dir, nhost_exe=nhost_exe)
    sys.modules["tracesvc"] = sys.modules[__name__]


def world_movement(mapname: str, **_kw: Any) -> Any:
    if mapname not in _ACTIVE_WORLDS:
        raise KeyError(f"pure_tracesvc: world '{mapname}' not registered (zero-history mode refuses manifest fallback)")
    return _ACTIVE_WORLDS[mapname]


def _box(stance: str, n: int) -> tuple[np.ndarray, np.ndarray]:
    mn, mx = STANCE[stance]
    return np.tile(np.array(mn, np.float32), (n, 1)), np.tile(np.array(mx, np.float32), (n, 1))


def questions(start, end, mins, maxs, mask, pass_entity) -> np.ndarray:
    start = np.asarray(start, np.float32)
    n = len(start)
    q = np.zeros(n, Q_DTYPE)
    q["start"] = start
    q["end"] = np.asarray(end, np.float32)
    q["mins"] = np.asarray(mins, np.float32)
    q["maxs"] = np.asarray(maxs, np.float32)
    q["mask"] = np.asarray(mask, "<u4")
    q["pass_entity"] = np.asarray(pass_entity, "<u4")
    return q


def qhash(q: np.ndarray) -> np.ndarray:
    b = np.ascontiguousarray(q).view(np.uint8).reshape(len(q), 56).astype(np.uint64)
    h = np.full(len(q), 0xCBF29CE484222325, np.uint64)
    with np.errstate(over="ignore"):
        for k in range(56):
            h = (h ^ b[:, k]) * np.uint64(0x100000001B3)
    return h


def encode(q: np.ndarray, check: int = 1024) -> np.ndarray:
    n = len(q)
    r = np.zeros(n, REQ_DTYPE)
    r["target"], r["fcw"], r["mxcsr"], r["nargs"] = TRACE, ep.FCW_WINDOWS, ep.MXCSR_DEFAULT, 6
    r["args"] = np.array([SCR_OUT, SCR_START, SCR_END, SCR_BOUNDS, 0, 0], "<u4")
    r["args"][:, 4], r["args"][:, 5] = q["pass_entity"], q["mask"]
    r["nwrites"] = 3
    r["w_start_a"], r["w_start_n"], r["w_start"] = SCR_START, 12, q["start"]
    r["w_end_a"], r["w_end_n"], r["w_end"] = SCR_END, 12, q["end"]
    mins, maxs = q["mins"].astype(np.float32), q["maxs"].astype(np.float32)
    r["w_bounds_a"], r["w_bounds_n"] = SCR_BOUNDS, 24
    r["w_bounds"][:, 0:3] = (mins + maxs) * np.float32(0.5)
    r["w_bounds"][:, 3:6] = (maxs - mins) * np.float32(0.5)
    r["nreads"], r["r_a"], r["r_n"] = 1, SCR_OUT, 44
    r["nclears"], r["c_a"], r["c_n"] = 1, SCR_OUT, 44
    fresh = (qhash(q) % np.uint64(check)) == 0 if check else np.zeros(n, bool)
    r["flags"] = np.where(fresh, ep.FRESH | ep.STRICT, ep.STRICT)
    return r


def _run_typed(w: Any, recs: np.ndarray, res_dtype: np.dtype, tag: str) -> tuple[np.ndarray, np.ndarray]:
    WORK.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=WORK) as d:
        req, res = Path(d) / f"{tag}.req", Path(d) / f"{tag}.res"
        with open(req, "wb") as f:
            f.write(b"EHQ1" + struct.pack("<I", 1 + len(recs)))
            f.write(w.base_bytes)
            recs.tofile(f)
        extra = ["--ranges", ep.ranges_arg(w.ranges)] if w.ranges else []
        p = subprocess.run(
            [str(NHOST_EXE), "--launch", *extra, str(ep.EXE), str(req), str(res)],
            capture_output=True,
            text=True,
            **_SUBPROCESS_KW,
        )
        if p.returncode:
            raise RuntimeError(f"nhost rc {p.returncode}: {p.stdout[-600:]} {p.stderr[-300:]}")
        b = res.read_bytes()
    assert b[:4] == b"EHR1" and struct.unpack_from("<I", b, 4)[0] == 1 + len(recs)
    head0 = ep.RESULT_HEAD.unpack_from(b, 8)
    if head0[0] != 0:
        raise RuntimeError(f"world call failed: status {head0[0]} at {head0[1]:#x}")
    off = 8 + ep.RESULT_HEAD.size + 80 + sum(n for _a, n in w.base.reads)
    out = np.frombuffer(b, res_dtype, count=len(recs), offset=off)
    assert off + out.nbytes == len(b), "result has trailing bytes"
    status = out["head"][:, 0:4].copy().view("<u4")[:, 0]
    return status, out


def ask(w: Any, q: np.ndarray, batch: int = 200_000, workers: int = 1, check: int = 1024):
    q = np.ascontiguousarray(q, Q_DTYPE)
    n = len(q)
    if n == 0:
        return np.zeros(0, "<u4"), np.zeros((0, 44), np.uint8)
    status, raw = np.zeros(n, "<u4"), np.zeros((n, 44), np.uint8)
    spans = [(s, min(n, s + batch)) for s in range(0, n, batch)]

    def one(span):
        s, e = span
        st, out = _run_typed(w, encode(q[s:e], check), RES_DTYPE, f"b{s}")
        status[s:e], raw[s:e] = st, out["raw"].copy()

    if workers <= 1 or len(spans) <= 1:
        for sp in spans:
            one(sp)
    else:
        with ThreadPoolExecutor(max(1, workers)) as ex:
            list(ex.map(one, spans))
    return status, raw


def fit(w, points, stance="stand", mask=FIT_MASK, pass_entity=NONE, **kw):
    p = np.asarray(points, np.float32)
    mn, mx = _box(stance, len(p))
    return ask(w, questions(p, p, mn, mx, mask, pass_entity), **kw)


def rise(w, points, to_stance="stand", pass_entity=NONE, **kw):
    return fit(w, points, to_stance, FIT_MASK, pass_entity, **kw)


def sweep(w, a, b, stance="stand", mask=MOVE_MASK, pass_entity=NONE, **kw):
    a_, b_ = np.asarray(a, np.float32), np.asarray(b, np.float32)
    mn, mx = _box(stance, len(a_))
    return ask(w, questions(a_, b_, mn, mx, mask, pass_entity), **kw)


def span(w, points, z1, stance="stand", mask=MOVE_MASK, pass_entity=NONE, **kw):
    p = np.asarray(points, np.float32)
    e = p.copy()
    e[:, 2] = np.asarray(z1, np.float32)
    return sweep(w, p, e, stance, mask, pass_entity, **kw)


def down(w, points, length, stance="stand", mask=MOVE_MASK, pass_entity=NONE, **kw):
    p = np.asarray(points, np.float32)
    return span(w, p, p[:, 2] - np.float32(length), stance, mask, pass_entity, **kw)


def walkable(raw):
    return np.asarray(raw)[:, 0x2A]


def glass(raw):
    r = np.asarray(raw)
    t = r[:, 0x1C:0x20].copy().view("<i4")[:, 0]
    return t == 4, r[:, 0x20:0x22].copy().view("<u2")[:, 0]


def hit_entity(raw):
    r = np.asarray(raw)
    t = r[:, 0x1C:0x20].copy().view("<i4")[:, 0]
    return np.where(t == 1, r[:, 0x20:0x22].copy().view("<u2")[:, 0], 0xFFFF)


def _vec3_pair(start, end):
    a = np.asarray(start, np.float32)
    b = np.asarray(end, np.float32)
    if a.ndim != 2 or b.ndim != 2 or a.shape[1] != 3 or b.shape[1] != 3 or a.shape[0] != b.shape[0]:
        raise ValueError(f"expected (N, 3) start/end arrays of matching length, got {a.shape} and {b.shape}")
    return np.ascontiguousarray(a), np.ascontiguousarray(b)


def _fresh_flags(a, b, check):
    n = len(a)
    if not check or n == 0:
        return np.full(n, ep.STRICT, "<u4")
    if check == 1:
        return np.full(n, ep.FRESH | ep.STRICT, "<u4")
    raw = np.concatenate([a, b], axis=1).view(np.uint8).reshape(n, 24).astype(np.uint64)
    h = np.full(n, 0xCBF29CE484222325, np.uint64)
    with np.errstate(over="ignore"):
        for k in range(24):
            h = (h ^ raw[:, k]) * np.uint64(0x100000001B3)
    return np.where((h % np.uint64(check)) == 0, ep.FRESH | ep.STRICT, ep.STRICT).astype("<u4")


def sight_trace(w, start, end, mask=SIGHT_MASK, ignore1=NONE, ignore2=NONE, batch=50_000, workers=1, check=1024):
    a, b = _vec3_pair(start, end)
    n = len(a)
    if n == 0:
        return np.zeros(0, "<u4"), np.zeros(0, "<i4")
    status = np.zeros(n, "<u4")
    hit = np.zeros(n, "<i4")
    spans = [(s, min(n, s + batch)) for s in range(0, n, batch)]

    def one(span):
        s, e = span
        m = e - s
        r = np.zeros(m, SIGHT_REQ_DTYPE)
        r["target"], r["fcw"], r["mxcsr"], r["nargs"] = G_SIGHT_TRACE, ep.FCW_WINDOWS, ep.MXCSR_DEFAULT, 6
        r["args"] = np.array([
            SCR_OUT, SCR_START, SCR_END,
            int(ignore1) & 0xFFFFFFFF, int(ignore2) & 0xFFFFFFFF, int(mask) & 0xFFFFFFFF,
        ], "<u4")
        r["nwrites"] = 3
        r["w_hit_a"], r["w_hit_n"], r["w_hit"] = SCR_OUT, 4, 0
        r["w_start_a"], r["w_start_n"], r["w_start"] = SCR_START, 12, a[s:e]
        r["w_end_a"], r["w_end_n"], r["w_end"] = SCR_END, 12, b[s:e]
        r["nreads"], r["r_a"], r["r_n"] = 1, SCR_OUT, 4
        r["flags"] = _fresh_flags(a[s:e], b[s:e], check)
        st, out = _run_typed(w, r, RES_SIGHT_DTYPE, f"s{s}")
        status[s:e], hit[s:e] = st, out["hit"].copy()

    if workers <= 1 or len(spans) <= 1:
        for sp in spans:
            one(sp)
    else:
        with ThreadPoolExecutor(max(1, workers)) as ex:
            list(ex.map(one, spans))
    return status, hit


def bullet_trace(w, start, end, mask=BULLET_FOLIAGE_MASK, ignore=NONE, hit_characters=0,
                 batch=50_000, workers=1, check=1024):
    a, b = _vec3_pair(start, end)
    n = len(a)
    if n == 0:
        return np.zeros(0, "<u4"), np.zeros((0, 44), np.uint8)
    status = np.zeros(n, "<u4")
    raw = np.zeros((n, 44), np.uint8)
    spans = [(s, min(n, s + batch)) for s in range(0, n, batch)]

    def one(span):
        s, e = span
        m = e - s
        r = np.zeros(m, BULLET_REQ_DTYPE)
        r["target"], r["fcw"], r["mxcsr"], r["nargs"] = G_BULLET_TRACE, ep.FCW_WINDOWS, ep.MXCSR_DEFAULT, 6
        r["args"] = np.array([
            SCR_OUT, SCR_START, SCR_END,
            int(ignore) & 0xFFFFFFFF, int(mask) & 0xFFFFFFFF, int(hit_characters) & 0xFFFFFFFF,
        ], "<u4")
        r["nwrites"] = 2
        r["w_start_a"], r["w_start_n"], r["w_start"] = SCR_START, 12, a[s:e]
        r["w_end_a"], r["w_end_n"], r["w_end"] = SCR_END, 12, b[s:e]
        r["nreads"], r["r_a"], r["r_n"] = 1, SCR_OUT, 44
        r["nclears"], r["c_a"], r["c_n"] = 1, SCR_OUT, 44
        r["flags"] = _fresh_flags(a[s:e], b[s:e], check)
        st, out = _run_typed(w, r, RES_DTYPE, f"u{s}")
        status[s:e], raw[s:e] = st, out["raw"].copy()

    if workers <= 1 or len(spans) <= 1:
        for sp in spans:
            one(sp)
    else:
        with ThreadPoolExecutor(max(1, workers)) as ex:
            list(ex.map(one, spans))
    return status, raw


def vis_rays(w, start, end, sight_mask=SIGHT_MASK, bullet_mask=BULLET_FOLIAGE_MASK,
             skip_contents=SKIP_CONTENTS | CONTENTS_FOLIAGE, max_skips=8, ignore=NONE,
             batch=50_000, workers=1, check=1024):
    a, b = _vec3_pair(start, end)
    n = len(a)
    status = np.zeros(n, "<u4")
    quality = np.zeros(n, np.uint8)
    raw44 = np.zeros((n, 44), np.uint8)
    skipped_out = np.zeros(n, "<u4")
    if n == 0:
        return dict(status=status, quality=quality, sight_hit=np.zeros(0, "<i4"),
                    raw44=raw44, skipped_contents=skipped_out)

    st_s, sight_hit = sight_trace(w, a, b, mask=sight_mask, ignore1=ignore, ignore2=ignore,
                                  batch=batch, workers=workers, check=check)
    if (st_s != 0).any():
        bad_idx = np.flatnonzero(st_s != 0)
        # Retry rare grazing SightTrace faults with +0.5 u Z-nudge; fail closed on systemic faults (>1% and >32 rays).
        if len(bad_idx) <= max(32, n // 100):
            a_n = a[bad_idx].copy()
            b_n = b[bad_idx].copy()
            a_n[:, 2] += np.float32(0.5)
            b_n[:, 2] += np.float32(0.5)
            st_r, hit_r = sight_trace(w, a_n, b_n, mask=sight_mask, ignore1=ignore, ignore2=ignore,
                                      batch=batch, workers=1, check=check)
            st_s[bad_idx] = 0
            sight_hit[bad_idx] = np.where(st_r == 0, hit_r, np.int32(1))
        else:
            bad = int(bad_idx[0])
            raise RuntimeError(f"vis_rays SightTrace stopped on {len(bad_idx)}/{n} rays (first {bad}: {st_s[bad]})")

    idx = np.flatnonzero(sight_hit == 0)
    if len(idx) == 0:
        return dict(status=status, quality=quality, sight_hit=sight_hit,
                    raw44=raw44, skipped_contents=skipped_out)

    st_b, cur_raw = bullet_trace(w, a[idx], b[idx], mask=bullet_mask, ignore=ignore, hit_characters=0,
                                 batch=batch, workers=workers, check=check)
    if (st_b != 0).any():
        bad = int(np.flatnonzero(st_b != 0)[0])
        raise RuntimeError(f"vis_rays BulletTrace stopped on {int((st_b != 0).sum())}/{len(idx)} rays")

    m = len(idx)
    skipped = np.zeros(m, "<u4")
    finished_clear = np.zeros(m, bool)
    prev_was_glass = np.zeros(m, bool)
    prev_glass_cf = np.zeros(m, "<u4")
    if max_skips > 0:
        a_sub = a[idx].astype(np.float64)
        delta = b[idx].astype(np.float64) - a_sub
        ray_len = np.sqrt(np.sum(delta * delta, axis=1))
        done = np.zeros(m, np.float64)
        stepped = np.zeros(m, bool)
        skip_u32 = np.uint32(skip_contents)
        one_f32_bytes = np.array([1.0], dtype="<f4").view(np.uint8)

        for _k in range(int(max_skips)):
            frac = cur_raw[:, 0:4].copy().view("<f4")[:, 0]
            sflags = cur_raw[:, 0x10:0x14].copy().view("<u4")[:, 0]
            cont = cur_raw[:, 0x14:0x18].copy().view("<u4")[:, 0]
            stype = (sflags >> np.uint32(20)) & np.uint32(0x1F)
            is_glass = stype == np.uint32(GLASS_SURFACE_TYPE)
            is_skip_cf = ((cont & skip_u32) != 0) if skip_contents else np.zeros(m, bool)
            need = (~finished_clear) & (ray_len > 1.0) & (frac < 1.0) & (is_glass | is_skip_cf)
            if not need.any():
                break
            ni = np.flatnonzero(need)
            if skip_contents:
                skipped[ni] |= np.where(is_skip_cf[ni], cont[ni], np.uint32(0))
            prev_was_glass[ni] = is_glass[ni]
            prev_glass_cf[ni] = np.where(is_glass[ni], cont[ni], np.uint32(0))
            hit_dist = done[ni] + (ray_len[ni] - done[ni]) * frac[ni].astype(np.float64)
            adv = np.ones(len(ni), dtype=np.float64)
            g_mask = is_glass[ni]
            if g_mask.any():
                gi = ni[g_mask]
                norms = cur_raw[gi, 0x04:0x10].copy().view("<f4").astype(np.float64)
                udir = delta[gi] / np.maximum(ray_len[gi, None], 1e-6)
                nlen = np.linalg.norm(norms, axis=1)
                cos_a = np.abs(np.sum(udir * norms, axis=1)) / np.maximum(nlen, 1e-6)
                adv[g_mask] = np.where(
                    nlen > 0.5,
                    np.clip(2.0 / np.maximum(cos_a, 0.25), 2.0, 8.0),
                    2.0,
                )
            done[ni] = hit_dist + adv
            past = done[ni] >= ray_len[ni]
            if past.any():
                pi = ni[past]
                finished_clear[pi] = True
                cur_raw[pi] = 0
                cur_raw[pi, 0:4] = one_f32_bytes
            go = ni[~past]
            if len(go) == 0:
                break
            u = done[go] / ray_len[go]
            frm = (a_sub[go] + delta[go] * u[:, None]).astype(np.float32)
            st_k, raw_k = bullet_trace(w, frm, b[idx[go]], mask=bullet_mask, ignore=ignore, hit_characters=0,
                                       batch=batch, workers=workers, check=check)
            if (st_k != 0).any():
                raise RuntimeError(f"vis_rays skip step {_k + 1} stopped")
            cur_raw[go] = raw_k
            stepped[go] = True

        frac_end = cur_raw[:, 0:4].copy().view("<f4")[:, 0]
        rescale = stepped & (~finished_clear) & (frac_end < 1.0) & (ray_len > 1.0)
        if rescale.any():
            ri = np.flatnonzero(rescale)
            whole_f = ((done[ri] + (ray_len[ri] - done[ri]) * frac_end[ri].astype(np.float64))
                       / ray_len[ri]).astype(np.float32)
            cur_raw[ri, 0:4] = whole_f.view(np.uint8).reshape(-1, 4)

    frac_f = cur_raw[:, 0:4].copy().view("<f4")[:, 0]
    cf_f = cur_raw[:, 0x14:0x18].copy().view("<u4")[:, 0]
    alls_f = cur_raw[:, 0x28] != 0
    ss_f = cur_raw[:, 0x29] != 0
    ss_ok = (~ss_f) | (
        prev_was_glass
        & ((cf_f & np.uint32(CONTENTS_GLASS)) != 0)
        & ((cf_f & np.uint32(0x1)) == 0)
        & (cf_f == prev_glass_cf)
    )
    is_clear = finished_clear | ((~(frac_f < 1.0)) & (~alls_f) & ss_ok)
    hit_foliage = (skipped & np.uint32(CONTENTS_FOLIAGE)) != 0
    quality[idx] = np.where(~is_clear, 0, np.where(hit_foliage, 1, 2)).astype(np.uint8)
    raw44[idx] = cur_raw
    skipped_out[idx] = skipped
    return dict(status=status, quality=quality, sight_hit=sight_hit, raw44=raw44, skipped_contents=skipped_out)


def _selftest() -> int:
    """Offline KG/KB test for vis_rays grazing SightTrace +0.5 u Z-nudge retry & fail-closed guard."""
    orig_st = sight_trace
    orig_bt = bullet_trace
    try:
        # KG: 2/100 rays fault at z=0.0, recover clear at z=+0.5; 1 stays faulted -> conservative blocked (hit=1)
        def _mock_st_kg(_w, a_in, _b_in, **_kw):
            n = len(a_in)
            st = np.zeros(n, "<u4")
            hit = np.zeros(n, "<i4")
            for i in range(n):
                if abs(float(a_in[i, 0]) - 10.0) < 0.1 and float(a_in[i, 2]) < 0.25:
                    st[i] = 1
                elif abs(float(a_in[i, 0]) - 20.0) < 0.1:
                    st[i] = 1  # stays faulted even after +0.5 u nudge -> must clamp to hit=1 (blocked)
            return st, hit

        def _mock_bt_clear(_w, a_in, _b_in, **_kw):
            n = len(a_in)
            raw = np.zeros((n, 44), np.uint8)
            raw[:, 0:4] = np.array([1.0], dtype="<f4").view(np.uint8)
            return np.zeros(n, "<u4"), raw

        globals()["sight_trace"] = _mock_st_kg
        globals()["bullet_trace"] = _mock_bt_clear
        a = np.zeros((100, 3), dtype=np.float32)
        b = np.ones((100, 3), dtype=np.float32) * 100.0
        a[5, 0] = 10.0
        a[7, 0] = 20.0
        res = vis_rays(object(), a, b)
        assert int(res["quality"][5]) == 2, f"expected nudged ray 5 clear (q=2), got {res['quality'][5]}"
        assert int(res["quality"][7]) == 0 and int(res["sight_hit"][7]) == 1, "persistent fault ray 7 must stay blocked"
        assert int((res["quality"] == 2).sum()) == 99

        # KB: systemic fault (>32 rays AND >1%) MUST still raise RuntimeError fail-closed
        def _mock_st_kb(_w, a_in, _b_in, **_kw):
            n = len(a_in)
            st = np.zeros(n, "<u4")
            st[:40] = 1
            return st, np.zeros(n, "<i4")

        globals()["sight_trace"] = _mock_st_kb
        raised = False
        try:
            vis_rays(object(), a, b)
        except RuntimeError:
            raised = True
        assert raised, "KB failed: systemic SightTrace faults (>32/100) must raise RuntimeError"
    finally:
        globals()["sight_trace"] = orig_st
        globals()["bullet_trace"] = orig_bt
    print("pure_tracesvc selftest PASS: grazing +0.5u Z-nudge KG (recovered=clear, persistent=blocked) + systemic fail-closed KB")
    return 0


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        raise SystemExit(_selftest())
