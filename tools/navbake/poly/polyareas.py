"""Shared BNAV floor loader, join-filter, clearing, and flatness-part helpers for convex polygon builders.

The legacy rectangle builder (polyareas.build / builder='rect') was retired in WS-A.2; use
areafile.build(..., builder='shared') (which dispatches to polyconvex.build_convex + polyborders.py).
"""
import struct
from collections import defaultdict, deque

import numpy as np

WALKED = 1
WALL = 2
# the steepest plane a flatness part may take (nav 11-09): the engine walks a floor whose normal z is at least 0.7
# (engine notes, the walkable byte), a slope of sqrt(1 - 0.49) / 0.7 = 1.02; a steeper plane through cells is a step
MAX_SLOPE = 1.02
DIRS = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))


def load(nav):
    raw = open(nav, "rb").read()
    h = struct.unpack_from("<4sII5fiIIII64sII4s", raw, 0)
    cell, n = h[3], h[9]
    body = np.frombuffer(raw, dtype=np.uint8, count=64 * n, offset=128).reshape(n, 64)
    return dict(cell=cell, n=n, ix=body[:, 0:4].copy().view("<i4")[:, 0], iy=body[:, 4:8].copy().view("<i4")[:, 0],
                z=body[:, 8:12].copy().view("<f4")[:, 0], to=body[:, 12:44].copy().view("<i4"), code=body[:, 44:52].copy())


def cleared(F, mask_cells=()):
    """The .bna v3 no-area cells (polygon 11-10, pin 13's loader): every cell with no walked join out (stage 3 cleared it:
    no body fits), plus the named support mask's cells. One bool per floor cell, read from the floor as written."""
    out = ~np.any((F["code"] == WALKED) & (F["to"] >= 0), axis=1)
    m = np.asarray(sorted(int(c) for c in mask_cells), dtype=np.int64)
    if len(m):
        if m[0] < 0 or m[-1] >= F["n"]:
            raise ValueError("a mask cell is not a cell of this floor")
        out[m] = True
    return out


def apply_clear(F, clear):
    """F with every join out of or into a cleared cell cut (to -1, code 0) and F["clear"] set, so regions, areas, portals
    and the floor's links never touch one; clear None leaves F as it is (a v2 build)."""
    if clear is None:
        return F
    clear = np.asarray(clear, dtype=bool)
    to, code = F["to"].copy(), F["code"].copy()
    to[clear] = -1
    code[clear] = 0
    into = (to >= 0) & clear[np.clip(to, 0, None)]
    to[into] = -1
    code[into] = 0
    return dict(F, to=to, code=code, clear=clear)


def filter_joins(F, strict18=False, forbid_joins=None):
    """Return a copy of floor dict F with impossible upward/forbidden WALKED joins demoted to WALL before polygonization.

    - strict18=True: demotes any adjacent WALKED edge c -> v (|dix|<=1, |diy|<=1) with float(z[v]) - float(z[c]) > 18.0.
    - forbid_joins: optional iterable of directed (c, v) pairs to demote to WALL (e.g. nhost-failed sloped lips).
    """
    if not strict18 and not forbid_joins:
        return F
    to = F["to"].copy()
    code = F["code"].copy()
    ix, iy, z = F["ix"], F["iy"], F["z"]
    n = int(F["n"])
    if strict18 and n > 0:
        w_src, w_dir = np.where((code == WALKED) & (to >= 0) & (to < n))
        if len(w_src) > 0:
            w_dst = to[w_src, w_dir]
            adj = (np.abs(ix[w_dst] - ix[w_src]) <= 1) & (np.abs(iy[w_dst] - iy[w_src]) <= 1)
            dz = z[w_dst].astype(np.float64) - z[w_src].astype(np.float64)
            bad = adj & (dz > 18.0)
            if bool(bad.any()):
                bs, bd = w_src[bad], w_dir[bad]
                to[bs, bd] = -1
                code[bs, bd] = WALL
    if forbid_joins:
        for pair in forbid_joins:
            u, v = int(pair[0]), int(pair[1])
            if 0 <= u < n:
                for d in range(8):
                    if code[u, d] == WALKED and int(to[u, d]) == v:
                        to[u, d] = -1
                        code[u, d] = WALL
    return dict(F, to=to, code=code)


def flat_parts(F, regions, cap):
    """part[cell] (nav 11-09, area-flatness-split): inside each region, cells grown over 4-neighbour joins walked both
    ways while the least-squares plane through the part keeps EVERY member within cap u (areafile's dev, the largest
    |residual|). A step mixed into flat ground (Rust's tower ramp foot and the ground beside it: one area at dev 23.5 u,
    so the side step had no portal) starts a part of its own, and the builders' joined() then sees a border there.
    Exact, and cheap where the floor is flat: a cell is taken when the members' largest residual against the plane last
    checked, plus the new plane's largest move over the part's box, is within cap; otherwise every member is checked
    against the new plane. Seeds lowest first, as the regions. Returns int64[n], -1 for a cell in no region."""
    ix, iy, z, to, code, cell, n = F["ix"], F["iy"], F["z"], F["to"], F["code"], F["cell"], F["n"]
    X, Y, Z = ix.astype(float) * float(cell), iy.astype(float) * float(cell), z.astype(float)
    part = np.full(n, -1, dtype=np.int64)
    pid = 0

    def both(a, b):
        return (any(int(to[a, d]) == b and code[a, d] == WALKED for d in range(8)) and
                any(int(to[b, d]) == a and code[b, d] == WALKED for d in range(8)))

    for members in regions:
        at = {(int(ix[c]), int(iy[c])): c for c in members}
        m = len(members)
        px, py, pz = np.empty(m), np.empty(m), np.empty(m)
        for s in sorted(members, key=lambda c: (float(Z[c]), int(iy[c]), int(ix[c]))):
            if part[s] >= 0:
                continue
            x0, y0, z0 = X[s], Y[s], Z[s]
            k = 0
            S, t = np.zeros((3, 3)), np.zeros(3)
            ref, mref = np.zeros(3), 0.0
            box = [0.0, 0.0, 0.0, 0.0]
            tried = {s}
            q = deque([s])
            while q:
                c = q.popleft()
                u, v, w = X[c] - x0, Y[c] - y0, Z[c] - z0
                p = np.array([u, v, 1.0])
                S2, t2 = S + np.outer(p, p), t + p * w
                if k == 0:
                    plane, ok, newref = np.array([0.0, 0.0, w]), True, True
                    box2 = [u, u, v, v]
                    m2 = 0.0
                else:
                    plane = np.linalg.lstsq(S2, t2, rcond=None)[0]
                    if plane[0] * plane[0] + plane[1] * plane[1] > MAX_SLOPE * MAX_SLOPE:
                        continue    # two or three cells fit any plane: steeper than floor, it is a step
                    box2 = [min(box[0], u), max(box[1], u), min(box[2], v), max(box[3], v)]
                    m2 = max(mref, abs(w - float(ref @ p)))
                    dp = plane - ref
                    move = max(abs(dp[0] * bx + dp[1] * by + dp[2]) for bx in box2[:2] for by in box2[2:])
                    newref = m2 + move > cap
                    if newref:
                        px[k], py[k], pz[k] = u, v, w
                        r = float(np.max(np.abs(px[:k + 1] * plane[0] + py[:k + 1] * plane[1] + plane[2] - pz[:k + 1])))
                        ok = r <= cap
                        m2 = r
                    else:
                        ok = True
                if not ok:
                    continue
                px[k], py[k], pz[k] = u, v, w
                k += 1
                S, t, box = S2, t2, box2
                if newref:
                    ref, mref = plane, m2
                else:
                    mref = m2
                part[c] = pid
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    nb = at.get((int(ix[c]) + dx, int(iy[c]) + dy))
                    if nb is not None and part[nb] < 0 and nb not in tried and both(c, nb):
                        tried.add(nb)
                        q.append(nb)
            pid += 1
    return part
