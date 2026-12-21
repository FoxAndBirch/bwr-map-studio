"""Polygon area file, format v2 (item 4; nav's polygon design 7b, nav 11-08; v2 = the DLL side's corrections, polygon
11-08): the reference writer and reader for <map>.bna. v2 LOADS ALONE: Q1 reads the cells table, every link edge
reads its members' own takeoff and landing points, and no grid floor is needed at runtime. A v1 file is refused by
its version. Little-endian; every table counted and FNV-1a checksummed (as BNAV).

  header   magic "BNA1", version 2, map (64 bytes), bake id (sha256 of floor sha + links sha + asset sha + builder
           version, + "|" + the builder's name for a builder other than rect, so a rect file keeps its id and a convex
           or shared file has its own; nav 11-09), floor sha (the BNAV the cells come from), asset sha (the merged asset the typed links come from;
           zeros when none), cell pitch, counts (areas, vertices, portals, links, members, cells), the six tables'
           FNVs, then the FNV of all header bytes before it
  areas    region, first vertex, vertex count (convex, counter-clockwise), stance (0 unrecorded, 1 stand, 2 crouch,
           3 prone: the most restrictive walked step of its cells, from a stage-3 floor's walld), flags, representative
           cell (a real floor cell of the area, never only a centre), z plane a b c (z = a x + b y + c) and its max
           deviation over the area's cells, cell count
  vertices f32 x, y
  portals  from area, to area, span p and q (f32 xyz; p on the LEFT of travel from -> to), one-way flag
  links    kind (1 drop, 2 pane; 3 mantle, 4 ladder, 5 running catch, 6 jump, 7 run-jump, 8 run-off: typed moves from
           the asset), direction d (0..7), pane piece, from region, to region, takeoff segment (2 xyz), landing
           segment (2 xyz), speed range, heading, damage range, air time (s), first member, member count, time_s (the
           move's own time excluding the walk to its takeoff point: drops and panes cell/2/190 + air), source (0 a
           floor join, 1 an asset record), record
  members  (from cell, to cell, d (255 = a typed move), takeoff xyz f32, landing xyz f32): the points the engine
           checked, written ONCE here; a link edge costs dist(at, takeoff)/190 + time_s and resumes at landing
  cells    per floor cell (ix i32, iy i32, z f32, area u32), the floor's own indices: Q1 project() is one lookup

  VERSIONS 3 and 4 (nav 11-10, agreed with polygon; pin 13 reads 3, pin 14 reads 2 to 4):
  v3       the same tables; a cell with no walked join out (stage 3 cleared it), or in the named support mask, keeps its
           place in the cells table with area 0xFFFFFFFF and is in no area; no join, portal or link touches one. The
           mask's sha and the version fold into the bake id
  v4       LINK rows of 112 bytes: the heading becomes a range h0..h1, a flags byte (bit 0 verified, 1 provisional, 2
           run-up only), and margin and runup; source 2 is a sidecar fall. Evidence goes to <out>-links-evidence.json
  v5       (agreed with polygon 11-10; spec: one build, two files) mode masks and waits. HEADER5 (236 bytes + its FNV)
           counts and checksums eight tables: v4's six, then GROUPS (32-byte tag words, row index = bit, at most 16)
           and GAMETYPES (g_gametype value, u16 active mask, u16 zero). AREA rows are 40 bytes: v4's, then u16
           blocked_by and u16 needs; needs-0 areas are numbered FIRST. LINK rows are 128 bytes: LINK4 with its pad at 79
           as reason (u8), then f32 vexit_min, f32 vexit_max, u16 blocked_by, u16 needs, u16 wait_ms, u16 wait_up_ms.
           Link flags bit 3 rest-only (reason 1 flown only from rest, 2 precision takeoff, 3 starts from a stand by
           nature), bit 4 its landing starts the jump slowdown, bit 5 an UP landing (18 u or more above the takeoff;
           only with bit 4). A row is ABSENT under a gametype's active mask iff (blocked_by & active) != 0, or needs != 0
           and (needs & active) == 0. The masks come from a mode sidecar on the floor (--modes); the exit speeds, waits,
           flags and reasons from one policy, link_policy_v5, written beside each link in the evidence file
           The same build writes the v4 SUBSET (--subset): the needs-0 areas with their ids, the needs areas and every
           link touching one or needing a tag dropped, their cells NO_AREA; read back with those cells named
  write <floor.nav> <out.bna> [--links <contlinks.json>] [--version 2|3|4|5] [--mask <mask.json>]
        [--modes <modes.json> --subset <out-v4.bna>]   (v5)
                                                           (contlinks.py --out, made on the same floor, with --clear and
                                                           the same --mask for v3 and v4)
  read  <file.bna> [<floor.nav>] [--mask <mask.json>]      validate and print the counts
  selftest                                                 write + read on Rust's v7 floor, corrupted copies, and v3/v4
Navmesh venv (numpy, shapely)."""
import argparse
import collections
import hashlib
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np
import shapely

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import polyareas  # noqa: E402
from bnav import fnv1a  # noqa: E402

BUILDER = "areafile-v2-nav-11-08"
VERSION = 2                                            # the version build() writes unless asked for another
VERSIONS = (2, 3, 4, 5)                                # pin 14's loader reads 2 to 4, pin 15 reads 5 (polygon 11-10)
HEADER = struct.Struct("<4sI64s32s32s32sf6I6I")       # + its own FNV (u32)
HEADER5 = struct.Struct("<4sI64s32s32s32sf8I8I")      # 236 bytes + its own FNV: eight tables (v5)
AREA = struct.Struct("<IIHBBIffffI")                    # 36 bytes; the id is the row index
VERT = struct.Struct("<ff")
PORTAL = struct.Struct("<II3f3fB3x")                    # 36 bytes
LINK = struct.Struct("<BBHII3f3f3f3fffffBBxxfIIfB3xI")   # 104 bytes, versions 2 and 3
# version 4 (Design 5, layout agreed with polygon 11-10): the heading becomes a range h0..h1 (offsets 68, 72), a flags
# byte at 78 (bit 0 verified, bit 1 provisional, bit 2 run-up only; bits 3-7 zero), and margin (104) and runup (108) at
# the end. Evidence and lip clearance live in the sidecar <out>-links-evidence.json, never in the file
LINK4 = struct.Struct("<BBHII3f3f3f3fffffBBBxfIIfB3xIff")  # 112 bytes
# version 5 (polygon 11-10): LINK4 with its pad at 79 as reason, then vexit_min @112, vexit_max @116, blocked_by @120,
# needs @122, wait_ms @124, wait_up_ms @126; AREA with blocked_by @36 and needs @38
LINK5 = struct.Struct("<BBHII3f3f3f3fffffBBBBfIIfB3xIffffHHHH")  # 128 bytes
AREA5 = struct.Struct("<IIHBBIffffIHH")                 # 40 bytes
GROUP5 = struct.Struct("<32s")                          # one tag word, NUL-padded ASCII; row index = bit
GAMETYPE5 = struct.Struct("<32sHH")                     # g_gametype value, active mask, zero
MAX_GROUPS = 16
LINK_REST_ONLY, LINK_SLOWDOWN, LINK_UP_LANDING = 8, 16, 32
REASONS = {1: "flown only from rest", 2: "precision takeoff", 3: "starts from a stand by nature"}
WAIT_NONE = 65535      # no wait after a landing lets this move's jump rise enough
MEMBER = struct.Struct("<IIB3x3f3f")                   # 36 bytes
CELL = struct.Struct("<iifI")                          # 16 bytes
NO_AREA = 0xFFFFFFFF   # v3 (pin 13): a cleared or masked cell keeps its place in the cells table with no area
REP_NONE = 0xFFFFFFFF  # cell-less area representative sentinel (ncells 0): position lookup never returns it
LINK_VERIFIED, LINK_PROVISIONAL, LINK_RUNUP_ONLY = 1, 2, 4
# AREA flags: bits 0-1 the support class (Q5's filter); bit 2 (v4+, spec and polygon 11-10) NO-STAND: the area's
# cells are floor a body passes over and no body stands on (a set-down SETTLES there), so routes cross it and Q5/Q6
# never answer it; bits 3-4 (v4+, WaW/T4 backwards-compatible extension) 2-bit water-depth tier:
#   0 (0x00) DRY   (< 3 u)
#   1 (0x08) ANKLE (3..23.99 u, strips prone)
#   2 (0x10) KNEE  (24..44.99 u, strips prone + blocks mantle)
#   3 (0x18) CHEST (>= 45 u, combat-avoid / swim 0.8x / no ADS; >= 54 u drowns)
# The loader refuses bits 2-7 (0xFC) in v2/v3 and bits 5-7 (0xE0) in v4+. Existing IW5 files keep bits 3-4 zero.
AREA_NO_STAND = 4
AREA_WATER_SHIFT = 3
AREA_WATER_MASK = 0x18
AREA_WATER_DRY = 0
AREA_WATER_ANKLE = 1
AREA_WATER_KNEE = 2
AREA_WATER_CHEST = 3
RUN = 190.0
TYPED = 255
WALKED = 1
DIRS = polyareas.DIRS


def link_struct(version):
    return LINK5 if version >= 5 else LINK4 if version >= 4 else LINK


def area_struct(version):
    return AREA5 if version >= 5 else AREA


def header_struct(version):
    return HEADER5 if version >= 5 else HEADER


def link_fields(L, version):
    """One LINK row as named fields, for any version: a v2/v3 row's single heading is the range [heading, heading], its
    flags, margin and runup 0; a v2-v4 row's v5 fields (reason, exit speeds, masks, waits) 0."""
    f = dict(kind=L[0], d=L[1], piece=L[2], from_region=L[3], to_region=L[4], takeoff=(L[5:8], L[8:11]),
             landing=(L[11:14], L[14:17]), vmin=L[17], vmax=L[18], reason=0, vexit=(0.0, 0.0), blocked_by=0, needs=0,
             wait_ms=0, wait_up_ms=0)
    if version >= 5:
        f.update(h0=L[19], h1=L[20], damage=(L[21], L[22]), flags=L[23], reason=L[24], air=L[25], first=L[26], count=L[27],
                 time_s=L[28], source=L[29], record=L[30], margin=L[31], runup=L[32], vexit=(L[33], L[34]),
                 blocked_by=L[35], needs=L[36], wait_ms=L[37], wait_up_ms=L[38])
    elif version >= 4:
        f.update(h0=L[19], h1=L[20], damage=(L[21], L[22]), flags=L[23], air=L[24], first=L[25], count=L[26], time_s=L[27],
                 source=L[28], record=L[29], margin=L[30], runup=L[31])
    else:
        f.update(h0=L[19], h1=L[19], damage=(L[21], L[22]), flags=0, air=L[23], first=L[24], count=L[25], time_s=L[26],
                 source=L[27], record=L[28], margin=0.0, runup=0.0)
    return f


def clear_sha(clear):
    """The name of a clear set (polyareas.cleared): the sha256 of its packed bits, as contlinks.py records it."""
    return hashlib.sha256(np.packbits(np.asarray(clear, dtype=bool)).tobytes()).hexdigest()


def _components(B):
    """{cell: component}: inside each region, the cells joined to a 4-neighbour both ways (polyconvex.py's rule, so a
    convex area never spans two components). Used by the convex portals."""
    from collections import deque
    ix, iy, to, code = B["ix"], B["iy"], B["to"], B["code"]
    part = B.get("part")            # the builder's flatness or step parts: one component never spans two (11-11)
    # the stance split (spec): the builder keeps cells of two stance classes apart, so these components must
    # too, or the one-way promotion below reads a stand area and a prone area a drop apart as one both-ways outline
    # (the first stance build refused 12 such portals, 11-13 04:00, e.g. 11 -> 389 at 33.3 u)
    sc = B.get("stance_class")
    wt = B.get("water_tier")

    def joined(a, b):
        return ((part is None or part[a] == part[b]) and (sc is None or sc[a] == sc[b]) and
                (wt is None or wt[a] == wt[b]) and
                any(int(to[a, d]) == b and code[a, d] == WALKED for d in range(8)) and
                any(int(to[b, d]) == a and code[b, d] == WALKED for d in range(8)))
    comp = {}
    for rid, members in enumerate(B["regions"]):
        at = {(int(ix[c]), int(iy[c])): int(c) for c in members}
        k = 0
        for c0 in members:
            c0 = int(c0)
            if c0 in comp:
                continue
            comp[c0] = (rid, k)
            q = deque([c0])
            while q:
                c = q.popleft()
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    v = at.get((int(ix[c]) + dx, int(iy[c]) + dy))
                    if v is not None and v not in comp and joined(c, v):
                        comp[v] = (rid, k)
                        q.append(v)
            k += 1
    return comp


# the least height between two LEVELS that the portal rule and the crossings' height test judge: above every two-way
# walked join of the floors (cell centres on slopes: Rust 22.4 u, Highrise 19.8 u, 11-11), below any level (128 u)
STEP = 32.0


def impossible_portals(portals, area_of_cell, X, Y, Z, cell=8.0, step=STEP):
    """[(portal index, from, to, height change, one-way)] of the portals no body can cross as written: along its span,
    every cell (8 u) a point, and at each the cells of each side within 1.5 cells of it; a portal whose two sides meet
    NOWHERE along it within a STEP, by any pair of those cells (two-way: either way; one-way: going up), is impossible
    (nav 11-11, crossing-portal-no-join: 2648 to 2776 on Highrise, 128 u all along). Any pair, not the nearest: a point
    portal's joined cell can tie in distance with a cell a riser higher (Highrise 1627-1629, Cement 2989-2991 read 25
    and 27 u by the nearest cell, against joins of +15 and +14.2). STEP is 32 u, not a body's 18: the floors' own two-way
    walked joins reach 22.4 u between cell centres (Rust), and an 18 u rule refused Rust's portal 106-119 at 18.7. A
    one-way portal DOWN is a walk-off and passes; a portal with no point where both sides have a cell is not judged.
    The writer refuses such a file; the reader mirrors."""
    area_of_cell = np.asarray(area_of_cell).astype(np.int64)
    ixs, iys = np.rint(np.asarray(X) / cell).astype(np.int64), np.rint(np.asarray(Y) / cell).astype(np.int64)
    at = collections.defaultdict(list)
    for k in np.nonzero(area_of_cell >= 0)[0]:
        at[(int(ixs[k]), int(iys[k]))].append(int(k))
    out = []
    for i, p in enumerate(portals):
        a, b, one = int(p[0]), int(p[1]), int(p[8])
        p0, p1 = np.array([float(p[2]), float(p[3])]), np.array([float(p[5]), float(p[6])])
        m = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / cell)))
        best, judged = None, False
        for t in np.linspace(0.0, 1.0, m + 1):
            x, y = p0 + (p1 - p0) * t
            kx, ky = int(round(x / cell)), int(round(y / cell))
            near = {a: [], b: []}
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for k in at.get((kx + dx, ky + dy), ()):
                        ar = int(area_of_cell[k])
                        if ar in near and (float(X[k]) - x) ** 2 + (float(Y[k]) - y) ** 2 <= (1.5 * cell) ** 2:
                            near[ar].append(float(Z[k]))
            if not near[a] or not near[b]:
                continue
            judged = True
            ok = False
            for za in near[a]:
                for zb in near[b]:
                    dz = zb - za
                    if abs(dz) <= step if one == 0 else dz <= step:
                        ok = True
                        break
                    if best is None or abs(dz) < abs(best):
                        best = dz
                if ok:
                    break
            if ok:
                best = None
                break
        if judged and best is not None:
            out.append((i, a, b, round(best, 1), one))
    return out


# The pre-fix files something still reads (spec, crossing-portal-no-join step 5): read() reports their
# impossible portals and refuses every other file holding one. sha256 -> reason; never a flag or a caller's argument,
# and no file of a store marked final (the selftest checks it against the floor records). The counts are the reader's.
PRE_FIX_READ = {
    "f9f6071ed43024b8e9f16592cdcf7d15d07da01ebb74d814107915986fca2d25":
        "pre-fix (crossing): read as it was, 88 impossible portals (checks/polygon-seams/mp_rust-dev4-shared-seams.bna: planner.py's floor test subject)",
    "21b0589ede8118cf2cde147ee3c3a8ccb48325f1fa3971c3b806df517b055e19":
        "pre-fix (crossing): read as it was, 87 impossible portals (flatsplit-20261109/mp_rust-dev4-shared.bna: planner.py's floor test pre-seam-fix control)",
    "0fdfad1d36421cfca9bbc85cee25beedbaf608fd842650930f17bde368c841f6":
        "pre-fix (crossing): read as it was, 6 impossible portals (final-floors-20261110/mp_highrise-v5.bna: superseded store, the viewer's older fold)",
    "554b6a0c2e583a9045d11c6d1a1c79dfab1c2ad05f1a362e331ad606af0319da":
        "pre-fix (crossing): read as it was, 6 impossible portals (final-floors-20261110/mp_highrise-v4sub.bna: superseded store, the viewer's older fold)",
    "0f2a7f787577a66c1e0e0e503d76fb36db7f40052f8602ec9909dd793b6b4124":
        "pre-fix (crossing): read as it was, 6 impossible portals (final-floors-20261110b/mp_highrise-v5.bna: superseded store, the viewer's older fold)",
    "0a1069a7d2bd8734ce4a18417931d444d557f13ebd38587bafb01ea8ea0c8def":
        "pre-fix (crossing): read as it was, 6 impossible portals (final-floors-20261110b/mp_highrise-v4sub.bna: superseded store, the viewer's older fold)",
}


class _Crossings:
    """Where a walked join between two cells of different convex areas crosses area borders (polygon 11-08, reviewed by
    nav). The cells' assigned areas are not enough: a polygon may lie half a cell off its cells, so a join's line can
    pass through a third area between them. On Rust's final floor that made a route fold back and the funnel cut 77 u
    across other areas (177 of 255 routes left their areas; the worst 3.1 u after this rule).

    Along the line from cell c's centre to cell v's: the areas of c's own COMPONENT from the start while their pieces
    touch, then the areas of v's component back from the end, crossing between the two where c's chain ends (or at
    the middle of a gap between them: a slit). A walk-off drop joins plan-neighbouring cells of two levels (Rust: a
    walkway at -104 over a floor at -238); ordering every area along its line interleaved the levels and made upward
    portals, so each component is walked on its own. An area touching the line only at the cell's centre (a centre ON
    a shared border) still starts or ends the chain. A join for which no chain from c's area to v's area is found
    keeps the old portal at the joined cells' midpoint (counted in .kept).

    A crossed area counts only where one of its cells lies within 32 u (STEP) of the join's own height along the line
    (nav 11-11, crossing-portal-no-join): one component can hold two LEVELS joined by stairs, and a join on Highrise's
    2776 level whose line passed over an area of the 2648 floor made portals between the levels with no join behind
    them. The joined cells' own areas always count; the others left out are counted in .off_level."""

    def __init__(self, B, ca, X, Y, strict18=False):
        from shapely.geometry import LineString, Point
        self.LineString, self.Point = LineString, Point
        self.ca, self.X, self.Y = ca, X, Y
        self.Z, self.cell = B["z"], float(B["cell"])
        self.to, self.code = B["to"], B["code"]
        self.strict18 = bool(strict18)
        self.at = collections.defaultdict(list)
        for k in np.nonzero(np.asarray(ca) >= 0)[0]:
            self.at[(int(B["ix"][k]), int(B["iy"][k]))].append(int(k))
        self.comp = _components(B)
        self.area_comp = [self.comp[int(cs[0])] for _r, _p, cs in B["areas"]]
        self.polys = [p for _r, p, _c in B["areas"]]
        self.tree = shapely.STRtree(self.polys)
        # Pre-extract CCW convex edge lists + 64 u spatial buckets for fast exact Cyrus-Beck clipping
        self._bsize = 64.0
        self._buckets = collections.defaultdict(list)
        self._edges = []
        self._bounds = []
        for j, pg in enumerate(self.polys):
            bx0, by0, bx1, by1 = pg.bounds
            self._bounds.append((bx0, by0, bx1, by1))
            if pg.geom_type == "Polygon" and not pg.interiors:
                ring = list(shapely.geometry.polygon.orient(pg, 1.0).exterior.coords)[:-1]
                m = len(ring)
                self._edges.append(tuple((ring[k][0], ring[k][1], ring[(k + 1) % m][0] - ring[k][0],
                                          ring[(k + 1) % m][1] - ring[k][1]) for k in range(m)))
            else:
                self._edges.append(None)
            gx0, gx1 = int(math.floor(bx0 / self._bsize)), int(math.floor(bx1 / self._bsize))
            gy0, gy1 = int(math.floor(by0 / self._bsize)), int(math.floor(by1 / self._bsize))
            for gx in range(gx0, gx1 + 1):
                for gy in range(gy0, gy1 + 1):
                    self._buckets[(gx, gy)].append(j)
        self.kept = 0
        self.off_level = 0

    def _level_xy(self, j, x0, y0, dx, dy, t0, t1, z0, z1, L):
        """Has area j a cell within a step of the join's height where the line crosses it (the 3 x 3 cell keys round
        the start, middle and end of its stretch: a polygon may lie half a cell off its cells)?"""
        inv_l = (1.0 / L) if L > 0.0 else 0.0
        inv_c = 1.0 / self.cell
        for t in (t0, (t0 + t1) * 0.5, t1):
            frac = t * inv_l
            qx, qy = x0 + dx * frac, y0 + dy * frac
            ze = z0 + (z1 - z0) * frac
            kx, ky = int(round(qx * inv_c)), int(round(qy * inv_c))
            for dx_ in (-1, 0, 1):
                for dy_ in (-1, 0, 1):
                    for k in self.at.get((kx + dx_, ky + dy_), ()):
                        if int(self.ca[k]) == j:
                            zk = float(self.Z[k])
                            if self.strict18:
                                lo_z, hi_z = (z0, z1) if z0 <= z1 else (z1, z0)
                                if lo_z - 18.0 <= zk <= hi_z + 18.0 and abs(zk - ze) <= 18.0:
                                    return True
                            else:
                                if abs(zk - ze) <= STEP and abs(zk - z0) <= STEP and abs(zk - z1) <= STEP:
                                    return True
        return False

    def _pair_step_ok(self, a, b, px, py, max_up=18.0, require_walked=False):
        """True if areas a and b have an 8-adjacent cell pair within 1.5*cell of (px, py) with z[kb] - z[ka] <= max_up.

        When require_walked=True (forbid_joins / strict_forbid_twoway), additionally requires an actual
        surviving directed WALKED join (ka -> kb) in B['to']/B['code'] so two-way promotion never
        resurrects a forbidden uphill rock/step edge.
        """
        inv_c = 1.0 / self.cell
        kx, ky = int(round(px * inv_c)), int(round(py * inv_c))
        r2 = (1.5 * self.cell) ** 2
        a_list, b_list = [], []
        for dx_ in (-1, 0, 1):
            for dy_ in (-1, 0, 1):
                gx, gy = kx + dx_, ky + dy_
                for k in self.at.get((gx, gy), ()):
                    ar = int(self.ca[k])
                    if ar != a and ar != b:
                        continue
                    if (float(self.X[k]) - px) ** 2 + (float(self.Y[k]) - py) ** 2 <= r2:
                        if ar == a:
                            a_list.append((k, gx, gy, float(self.Z[k])))
                        else:
                            b_list.append((k, gx, gy, float(self.Z[k])))
        if not a_list or not b_list:
            return False
        if require_walked:
            b_ids = {kb for kb, _, _, _ in b_list}
            for ka, _, _, za in a_list:
                for d in range(8):
                    if int(self.code[ka, d]) != WALKED:
                        continue
                    kb = int(self.to[ka, d])
                    if kb in b_ids and float(self.Z[kb]) - za <= max_up:
                        return True
            return False
        for _ka, ixa, iya, za in a_list:
            for _kb, ixb, iyb, zb in b_list:
                if abs(ixa - ixb) <= 1 and abs(iya - iyb) <= 1 and zb - za <= max_up:
                    return True
        return False

    @staticmethod
    def _clip_convex(edges, x0, y0, dx, dy):
        """Exact Cyrus-Beck clipping of segment P(s) = (x0,y0) + s*(dx,dy), s in [0,1], against CCW convex edges."""
        s0, s1 = 0.0, 1.0
        for vx, vy, ex, ey in edges:
            num = ex * (y0 - vy) - ey * (x0 - vx)
            den = ey * dx - ex * dy
            if den > 1e-12:
                r = num / den
                if r < s1:
                    s1 = r
                    if s1 < s0:
                        return None
            elif den < -1e-12:
                r = num / den
                if r > s0:
                    s0 = r
                    if s0 > s1:
                        return None
            elif num < -1e-9:
                return None
        return (s0, s1) if s1 > s0 else None

    def __call__(self, c, v):
        """[(area, next area, x, y)] for the join c -> v, in order along it."""
        a0, b0 = int(self.ca[c]), int(self.ca[v])
        x0, y0 = float(self.X[c]), float(self.Y[c])
        x1, y1 = float(self.X[v]), float(self.Y[v])
        dx, dy = x1 - x0, y1 - y0
        L = math.hypot(dx, dy)
        kc, kv = self.comp[int(c)], self.comp[int(v)]
        sx0, sx1 = (x0, x1) if x0 <= x1 else (x1, x0)
        sy0, sy1 = (y0, y1) if y0 <= y1 else (y1, y0)
        gx0, gx1 = int(math.floor(sx0 / self._bsize)), int(math.floor(sx1 / self._bsize))
        gy0, gy1 = int(math.floor(sy0 / self._bsize)), int(math.floor(sy1 / self._bsize))
        if gx0 == gx1 and gy0 == gy1:
            cand = self._buckets.get((gx0, gy0), ())
        else:
            seen = set()
            cand = []
            for gx in range(gx0, gx1 + 1):
                for gy in range(gy0, gy1 + 1):
                    for j_ in self._buckets.get((gx, gy), ()):
                        if j_ not in seen:
                            seen.add(j_)
                            cand.append(j_)
        seg = None
        ivc, ivv = [], []
        zc, zv = float(self.Z[c]), float(self.Z[v])
        for j in cand:
            ac = self.area_comp[j]
            if ac != kc and ac != kv:
                continue
            bx0, by0, bx1, by1 = self._bounds[j]
            if bx1 < sx0 - 1e-6 or bx0 > sx1 + 1e-6 or by1 < sy0 - 1e-6 or by0 > sy1 + 1e-6:
                continue
            ed = self._edges[j]
            if ed is not None:
                cl = self._clip_convex(ed, x0, y0, dx, dy)
                if cl is None:
                    continue
                t0, t1 = cl[0] * L, cl[1] * L
                if t1 - t0 <= 0.05:
                    continue
            else:
                if seg is None:
                    seg = self.LineString([(x0, y0), (x1, y1)])
                g = self.polys[j].intersection(seg)
                if g.is_empty or g.length <= 0.05:
                    continue
                ts = [seg.project(self.Point(q)) for part in getattr(g, "geoms", [g]) for q in part.coords]
                t0, t1 = min(ts), max(ts)
            if j != a0 and j != b0 and not self._level_xy(j, x0, y0, dx, dy, t0, t1, zc, zv, L):
                self.off_level += 1
                continue
            (ivc if ac == kc else ivv).append((t0, t1, j))
        if kc == kv:
            ivv = ivc
        chain_c, tX = [], 0.0
        for w in sorted(ivc, key=lambda w: (w[0], w[2] != a0, w[2])):
            if w[0] > tX + 0.05:
                break
            chain_c.append(w)
            tX = max(tX, w[1])
        cross = None
        if kc == kv and tX >= L - 0.05:
            seq = chain_c
        else:
            chain_v, tY = [], L
            for w in sorted(ivv, key=lambda w: (-w[1], w[2] != b0, w[2])):
                if w[1] < tY - 0.05:
                    break
                chain_v.append(w)
                tY = min(tY, w[0])
            cross = tX if tY <= tX else (tX + tY) * 0.5
            chain_c = [w for w in chain_c if w[0] < cross - 1e-9] or chain_c[:1]
            chain_v = sorted([w for w in chain_v if w[1] > cross + 1e-9] or chain_v[:1], key=lambda w: (w[0], w[2]))
            seq = chain_c + chain_v
        if seq and seq[0][2] != a0 and self.polys[a0].distance(self.Point(x0, y0)) <= 0.5:
            seq = [(0.0, 0.0, a0)] + [w for w in seq if w[2] != a0]
        if seq and seq[-1][2] != b0 and self.polys[b0].distance(self.Point(x1, y1)) <= 0.5:
            seq = [w for w in seq if w[2] != b0] + [(L, L, b0)]
        if not seq or seq[0][2] != a0 or seq[-1][2] != b0:
            self.kept += 1
            return [(a0, b0, (x0 + x1) * 0.5, (y0 + y1) * 0.5)]
        out = []
        inv_l = (1.0 / L) if L > 0.0 else 0.0
        for w1, w2 in zip(seq, seq[1:]):
            if cross is not None and ((kc != kv and self.area_comp[w1[2]] == kc and self.area_comp[w2[2]] == kv) or
                                      (kc == kv and w1[1] <= cross + 1e-9 and w2[0] >= cross - 1e-9)):
                t = cross
            else:
                t = (w1[1] + w2[0]) * 0.5
            frac = min(max(t, 0.0), L) * inv_l
            out.append((w1[2], w2[2], x0 + dx * frac, y0 + dy * frac))
        if self.strict18 and len(out) > 1:
            if not all(self._pair_step_ok(pa, pb, px, py, 18.0) for pa, pb, px, py in out if pa != pb):
                self.kept += 1
                return [(a0, b0, (x0 + x1) * 0.5, (y0 + y1) * 0.5)]
        return out


def load_modes(path, floor_sha_hex, n):
    """A mode sidecar on this floor (bake-mode-objects, nav 11-10): {"schema": "bna-modes-v1", "floor": sha,
    "groups": [tag word, ...] (row index = bit), "gametypes": [[g_gametype, active], ...], "blocked_by": [[cell, mask],
    ...], "needs": [[cell, mask], ...]} -> (groups, gametypes, blocked_by u16[n], needs u16[n], sha). Refused: another
    floor, more than 16 groups, an empty, non-ASCII, over-31-byte or repeated name, a mask bit past the groups."""
    raw = Path(path).read_bytes()
    mj = json.loads(raw)
    if mj.get("floor") != floor_sha_hex:
        raise ValueError(f"{path} was made on another floor")
    groups, gts = list(mj.get("groups", [])), [(str(g), int(a)) for g, a in mj.get("gametypes", [])]
    if len(groups) > MAX_GROUPS:
        raise ValueError(f"{len(groups)} groups: a v5 file holds at most {MAX_GROUPS}")
    for what, names in (("group", groups), ("gametype", [g for g, _ in gts])):
        for s in names:
            if not s or not s.isascii() or len(s.encode()) > 31:
                raise ValueError(f"{what} name {s!r}: empty, not ASCII or over 31 bytes")
        if len(set(names)) != len(names):
            raise ValueError(f"a {what} name repeats")
    full = (1 << len(groups)) - 1
    if any(a & ~full for _, a in gts):
        raise ValueError("a gametype's active mask names a group the file does not have")
    bb, nd = np.zeros(n, dtype=np.int64), np.zeros(n, dtype=np.int64)
    for key, arr in (("blocked_by", bb), ("needs", nd)):
        for c, m in mj.get(key, []):
            if int(m) & ~full or not 0 <= int(c) < n:
                raise ValueError(f"{key} row {c, m}: a cell off the floor or a mask bit past the groups")
            arr[int(c)] |= int(m)
    return groups, gts, bb, nd, hashlib.sha256(raw).digest()


def sidecar_models(path, groups):
    """[(bits, lo, hi)]: the mode models modefloor.py lists in its sidecar, each with its words' group bits and its
    placed box (polygon 11-10: a link's arc, not only its ends, meets a mode's objective)."""
    bit = {w: 1 << i for i, w in enumerate(groups)}
    out = []
    for m in json.loads(Path(path).read_text()).get("models", []):
        b = sum(bit.get(w, 0) for w in m["words"])
        if b:
            out.append((b, np.array(m["lo"], dtype=float), np.array(m["hi"], dtype=float)))
    return out


ARC_HALF, ARC_STAND, ARC_APEX, ARC_STEP = 15.0, 70.0, 46.0, 8.0


def arc_blocked(take, land, kind, models, skip_bits=0):
    """The group bits of the mode models a link's body sweep meets: its takeoff-to-landing segment sampled every ARC_STEP
    u, the standing box at each (xy +-15; z from 1 u over the feet to 70 u over them, and the jump's 46 u apex on top for
    a move that presses jump, kinds 5-7). Strict overlap, so a body standing ON a model's top does not meet it; a model
    the link needs (skip_bits) is passed over, since a link onto a top always crosses its edge."""
    if not models:
        return 0
    t, l = np.asarray(take, dtype=float), np.asarray(land, dtype=float)
    n = max(1, int(np.ceil(np.linalg.norm(l - t) / ARC_STEP)))
    P = t + (l - t) * (np.arange(n + 1)[:, None] / n)
    top = ARC_STAND + (ARC_APEX if kind in (5, 6, 7) else 0.0)
    got = 0
    for b, lo, hi in models:
        if b & skip_bits:
            continue
        hit = ((lo[0] < P[:, 0] + ARC_HALF) & (hi[0] > P[:, 0] - ARC_HALF) & (lo[1] < P[:, 1] + ARC_HALF) &
               (hi[1] > P[:, 1] - ARC_HALF) & (lo[2] < P[:, 2] + top) & (hi[2] > P[:, 2] + 1.0))
        if hit.any():
            got |= b
    return got


def gameobjects_sha():
    """The sha of gameobjects.py's tables (the lists each mode keeps, and the tags every mode keeps), folded into a v5
    bake id: a file's masks mean what those tables said when it was built."""
    import gameobjects
    return hashlib.sha256(json.dumps(dict(kept=gameobjects.KEPT, always=gameobjects.ALWAYS), sort_keys=True).encode()).digest()


def combine_needs(masks):
    """The one needs mask a link carries from its cells' (ANY semantics), or None when two cells need different non-zero
    masks: 'present when ANY of A and ANY of B' has no single ANY mask, so such a link is dropped and counted."""
    got = {int(m) for m in masks if int(m)}
    return 0 if not got else got.pop() if len(got) == 1 else None


# The per-link v5 fields, one table (nav 11-10; polygon's v5 spec: exit speed on the FIRST walking piece after the move
# over its entry window; waits by physics.rejump_wait for moves that PRESS jump; rest-only and its reason). Every value
# says where it came from in the evidence file. A draft for polygon's review: no engine row yet gives a least rise
# succeeded with, so a jump's needed rise is its own gain (a climb) or a FULL jump (a level or down move, whose air
# time is what it needs): the DLL waits too long rather than too short.
MANTLE_REACH = 60.0    # 0x4179b0 (NOTES "The mantle check, read in iw5mp.exe"): with the jump key down a climb starts at a
                       # marked top more than 18 and at most 60 u above the FEET, on the ground or in the air


def link_policy_v5(kind, vmin, vmax, take_z, land_z, margin=0.0, rise_min=None):
    """(flags to OR in, reason, vexit_min, vexit_max, wait_ms, wait_up_ms, evidence dict). Reviewed by polygon 11-10:
    a mantle whose top is at most 60 u above the takeoff feet climbs from the ground with no takeoff (wait 0, bits 4
    and 5 clear); a taller one needs a jump lifting the feet to top - 60 (needed rise dz - 60 + margin) and takes bits 4
    and 5, conservatively, as a running catch does (whether the climb clears 0x2000 is not read)."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import physics
    gain = float(land_z) - float(take_z)
    up = gain >= physics.LAND_UP
    flags, reason, ev = 0, 0, {}
    presses = kind in (5, 6, 7) or (kind == 3 and gain > MANTLE_REACH)
    if kind in (1, 2, 8):
        vx, ev["vexit"] = (vmin, vmax), "a walk off an edge keeps its air speed: no landing cut (the entry window)"
    elif kind in (6, 7):
        flags |= LINK_SLOWDOWN | (LINK_UP_LANDING if up else 0)
        vx = (physics.landing(vmin, up)[0], physics.landing(vmax, up)[0])
        ev["vexit"] = f"the jump landing's cut x{physics.LAND_CUT_UP if up else physics.LAND_CUT} ({'up' if up else 'level'})"
    else:
        vx, ev["vexit"] = (0.0, 0.0), "assumed rest, unflown (polygon 11-10: 0, so the next move pays its run-up from rest)"
    if presses and kind in (3, 5):
        flags |= LINK_SLOWDOWN | LINK_UP_LANDING
        ev["bits45"] = "conservative: whether the climb clears 0x2000 is not read, so the planner may wait too long"
    if kind == 4:
        flags |= LINK_REST_ONLY; reason = 3
    elif kind in (3, 6) and vmax <= 60.0:
        flags |= LINK_REST_ONLY; reason = 1
        ev["entry"] = (f"vmax {vmax:g} is the record's entry window as typedlinks writes it (from rest unless the record "
                       f"carries more), NOT yet the highest passing entry speed of engine evidence")
    if reason:
        ev["reason"] = REASONS[reason]
    wait = wait_up = 0
    if kind == 3 and not presses:
        ev["rise"] = f"the top is {gain:.1f} u above the feet, at most {MANTLE_REACH:g}: the climb starts from the ground, no takeoff"
    if presses:
        if rise_min is not None:
            need, ev["rise"] = float(rise_min) + margin, "the least rise it succeeded with, plus its margin"
        elif kind == 6 and gain > 0:
            need, ev["rise"] = gain + margin, "its own gain (no engine least rise yet), plus its margin"
        elif kind == 3:
            need, ev["rise"] = gain - MANTLE_REACH + margin, "a jump lifting the feet to the top - 60 (0x4179b0's bound), plus its margin"
        else:
            need, ev["rise"] = physics.APEX - 0.5, ("a full jump (no engine least rise yet: a running catch meets the wall "
                                                    "anywhere along its arc; a level or down jump needs its air time)")
        w, wu = physics.rejump_wait(need, up=False), physics.rejump_wait(need, up=True)
        wait = WAIT_NONE if w is None else min(int(w), WAIT_NONE - 1)
        wait_up = WAIT_NONE if wu is None else min(int(wu), WAIT_NONE - 1)
        ev["needed_rise"] = round(need, 3)
    else:
        ev["rise"] = "presses no jump: no wait"
    vx = (max(0.0, min(400.0, float(vx[0]))), max(0.0, min(400.0, float(vx[1]))))
    return flags, reason, vx[0], vx[1], wait, wait_up, ev


STANCE_SHIFT = 40    # the stance class's place in the builders' split key, above the mode masks (bits 1..32)
WATER_SHIFT = 44     # 2-bit water-depth tier in the builders' split key (values 0..3), above STANCE_SHIFT


def load_water_tiers(water_tiers, floor_sha_hex, n):
    """water_tiers.py's sidecar (bna-water-tiers-v1) or an in-memory length-n sequence of ints in 0..3.
    Returns (tiers_int64_array, sha256_digest). Refused unless made on this floor with valid tiers 0..3."""
    if isinstance(water_tiers, (str, Path)):
        raw = Path(water_tiers).read_bytes()
        wj = json.loads(raw)
        if wj.get("schema") != "bna-water-tiers-v1" or wj.get("floor") != floor_sha_hex:
            raise ValueError(f"{water_tiers}: schema {wj.get('schema')!r}, or made on another floor")
        arr = np.asarray(wj["tiers"], dtype=np.int64)
        sha = hashlib.sha256(raw).digest()
    else:
        arr = np.asarray(water_tiers, dtype=np.int64)
        sha = hashlib.sha256(b"bna-water-tiers-v1|" + np.asarray(arr, dtype=np.uint8).tobytes()).digest()
    if len(arr) != n or not np.isin(arr, (0, 1, 2, 3)).all():
        raise ValueError(f"water_tiers: {len(arr)} tiers for {n} cells, or a tier outside 0..3")
    return arr, sha


def load_stance(path, floor_sha_hex, n):
    """cellstance.py's sidecar (n1d-cell-stance-v1): each floor cell's OWN B1 stance class, 1 stand / 2 crouch /
    3 prone. Refused unless made on this floor, one class per cell."""
    sj = json.loads(Path(path).read_text())
    if sj.get("schema") != "n1d-cell-stance-v1" or sj.get("floor") != floor_sha_hex:
        raise ValueError(f"{path}: schema {sj.get('schema')!r}, or made on another floor")
    cls = np.asarray(sj["class"], dtype=np.int64)
    if len(cls) != n or not np.isin(cls, (1, 2, 3)).all():
        raise ValueError(f"{path}: {len(cls)} classes for {n} cells, or a class outside 1..3")
    return cls


def load_forbid_joins(path, floor_sha_hex, n):
    """stamp_nav_stance.py's sidecar (bna-forbid-joins-v1): directed cell pairs [[c, v], ...] whose upward/choke
    WALKED join must be demoted to WALL before polygonization. Refused unless made on this floor."""
    raw = Path(path).read_bytes()
    fj = json.loads(raw)
    if fj.get("schema") != "bna-forbid-joins-v1" or fj.get("floor") != floor_sha_hex:
        raise ValueError(f"{path}: schema {fj.get('schema')!r}, or made on another floor")
    pairs = set()
    for pair in fj.get("joins", ()):
        if len(pair) != 2:
            raise ValueError(f"{path}: bad join pair {pair!r}")
        c, v = int(pair[0]), int(pair[1])
        if not (0 <= c < n and 0 <= v < n):
            raise ValueError(f"{path}: out-of-range join pair ({c}, {v}) for {n} cells")
        pairs.add((c, v))
    return pairs, hashlib.sha256(raw).digest()


def derive_walld_stance(raw, F0):
    """Derive per-cell stance class (1=stand, 2=crouch, 3=prone) from a .nav floor's own walld bytes.

    Used automatically under --v1 when no --stance sidecar is passed (map-agnostic across all maps).
    Fail-closed: returns None when walked edges carry no nonzero walld (older .nav without stance data).
    Uses min(walld[c, d]) over outgoing walked edges; for no-walk-out cells (e.g. one-way landings),
    falls back to min(walld) over incoming walked edges so valid cells never collapse to stance 0.
    """
    n = int(F0["n"])
    if n == 0:
        return None
    walld = np.frombuffer(raw, dtype=np.uint8, count=64 * n, offset=128).reshape(n, 64)[:, 52:60]
    to, code = F0["to"], F0["code"]
    wmask = (code == WALKED) & (to >= 0) & (to < n)
    w_valid = wmask & (walld >= 1) & (walld <= 3)
    w_valid_n = int(w_valid.sum())
    if w_valid_n == 0 or w_valid_n * 2 < int(wmask.sum()):
        return None
    cls = np.where(w_valid, walld, 99).min(axis=1).astype(np.int64)
    missing = cls == 99
    if bool(missing.any()):
        us, ds = np.nonzero(w_valid)
        vs = to[us, ds]
        keep = missing[vs]
        if bool(keep.any()):
            np.minimum.at(cls, vs[keep], walld[us[keep], ds[keep]].astype(np.int64))
    return np.where(cls == 99, 1, cls)


def centres_inside(poly, xs, ys):
    """The indices of the points (cell centres) the polygon holds, with the representative cell's 1e-3 u slack."""
    P = poly.buffer(1e-3)
    return [i for i, (x, y) in enumerate(zip(xs, ys)) if P.covers(shapely.geometry.Point(float(x), float(y)))]


def refuse_areas_without_centre(rows):
    """spec: the DLL loader refuses a store with an area whose polygon holds none of its own cells' centres
    (botnav_poly.hpp:350, "its representative cell is outside its polygon"), so the builder refuses it first and lists
    every such area: rows [(area, vertices, cells (ix, iy), nearest centre outside, u)]. No quiet fallback."""
    if rows:
        raise ValueError(f"{len(rows)} area(s) hold none of their own cells' centres; the DLL loader would refuse this "
                         f"store ('its representative cell is outside its polygon'). (area, vertices, cells, nearest "
                         f"centre outside u): {rows}")


def _wallfit_set(on):
    """Every wall-fit switch (spec: r9 without (E)) on or off for one build, and its counters cleared:
    exactedge's slit faces, fitted runs, mid reasons and pooled ends; polyborders' other-level split, same-region and
    one-sided walls; wallends' pooled junctions."""
    import exactedge
    import polyborders
    import wallends
    exactedge.SLIT_FACES = exactedge.FIT_RUNS = exactedge.MID_WALLS = exactedge.POOL_ENDS = bool(on)
    exactedge.FIT_RINGS = bool(on)       # fix (i), spec: whole-ring wall chains fitted too
    exactedge.SHORT_SIDES = bool(on)     # fix (ii), spec: a side SLIT_U short at a slit face maps to its cell
    polyborders.SPLIT_OTHER_LEVEL_WALLS = polyborders.SPLIT_SAME_REGION_WALLS = polyborders.ONE_SIDED_WALLS = bool(on)
    wallends.POOL_JUNCTIONS = bool(on)
    exactedge.CROSSED_SLITS.clear()
    exactedge.MID_USED.clear()
    exactedge.MID_WHY.clear()
    exactedge.FIT_STATS.update(runs=0, sides_dropped=0)
    polyborders.FALLBACKS.clear()


def build(nav, links_json=None, asset_sha=b"\0" * 32, builder="shared", dev_cap=None, version=VERSION, mask=None,
          nostand=None, typed=None, modes=None, stance=None, exact_edges=None, exact_mode="A", wallfit=None,
          mid_why=None, v1=False, anchors=None, corners=None, riser_dz=None, drop_half=None, cliff_dz=None,
          clear_cells=None, strict18=False, forbid_joins=None, strict_forbid_twoway=False, water_tiers=None):
    """dev_cap (nav 11-09, area-flatness-split): the builders split areas at polyareas.flat_parts borders, and the bake
    id names the cap; None builds exactly the file it always did. version (nav 11-10): 2 as before; 3 adds the no-area
    sentinel (every cell with no walked join out, and the named support mask's cells, keep their place in the cells table
    with area NO_AREA and are in no area); 4 also writes LINK4 rows. mask: a support-mask json on this floor (v3 and v4);
    its sha folds into the bake id, as the version does from 3 on. A v2 build is byte-identical to before. nostand (v4,
    spec): a json {"floor": sha, "cells": [...]} of cells a body passes over and no body stands on (a set-down
    SETTLES there); the builders keep them in areas of their own (split), each flagged AREA_NO_STAND; its sha folds into
    the bake id. modes (v5, nav 11-10): a mode sidecar (load_modes); no area holds two cells of different
    (no-stand, blocked_by, needs) (the split signature no_stand | blocked_by << 1 | needs << 17), the needs-0 areas are
    numbered first, and its sha and gameobjects.py's tables' fold into the bake id. A v5 file with no sidecar has no
    groups or gametypes and every mask 0. stance (spec, the owner's crouch/prone ruling): cellstance.py's
    sidecar, each cell's OWN B1 stance class; no area holds cells of two classes (split, as no-stand), areafile's own
    components honour it (_components), and an area's stance is its cells' class, exact by construction: each inside
    orthogonal step's walld is min(fit, fit) of two cells of that class. Inside steps whose walld differs (a diagonal
    whose L leg passes a cell of another class) are counted in build.stance_exceptions. Its sha folds into the bake id.
    Without it, the label is as before: the most restrictive walld of every walked step of the area's cells, steps
    leaving the area included (on Rust's r2 floor 38.5 % of the cells sat in prone-labelled areas that way).
    exact_edges (N1d, spec; docs/plans/navmesh-n1d-design.md): B's edges file on this floor (n1b_edges): with the
    shared builder every WALL border runs on the exact floor edge (exact_mode "A", up to half a cell past the squares)
    or on it clipped to the squares ("B"); the file's sha and the mode fold into the bake id. Shared borders, seams, the
    cells table and membership are unchanged."""
    if version not in VERSIONS:
        raise ValueError(f"version {version}: the writer writes {VERSIONS}")
    if builder not in ("shared", "convex"):
        raise ValueError(f"unsupported builder {builder!r}: only 'shared' and 'convex' are supported ('rect' retired)")
    if modes is not None and version < 5:
        raise ValueError("mode masks need version 5")
    if (mask is not None or clear_cells is not None) and version < 3:
        raise ValueError("a mask or clear_cells needs version 3 or later: a v2 file has no no-area sentinel")
    if nostand is not None and version < 4:
        raise ValueError("no-stand areas need version 4: the area flag's bit 2 is refused before it")
    if water_tiers is not None and version < 4:
        raise ValueError("water-tier areas need version 4: the area flag's bits 3-4 are refused before it")
    if v1:
        if version < 3:
            raise ValueError("v1 builder needs version 3 or later (no-area sentinel for filtered stance/island cells)")
        if corners is None:
            corners = 12
        if riser_dz is None:
            riser_dz = 8.2
        if drop_half is None:
            drop_half = 4.0
        if cliff_dz is None:
            cliff_dz = 28.0
    if typed is not None and version < 4:
        raise ValueError("typed links need version 4 (LINK4's speed window, heading range and flags)")
    raw = open(nav, "rb").read()
    floor_sha = hashlib.sha256(raw).digest()
    F_raw = polyareas.load(nav) if (version >= 3 or v1 or strict18 or forbid_joins is not None) else None
    raw_base_clr = polyareas.cleared(F_raw) if F_raw is not None else None
    forbid_set, forbid_sha = None, None
    if forbid_joins is not None:
        n_f = int(F_raw["n"])
        if isinstance(forbid_joins, (str, Path)):
            forbid_set, forbid_sha = load_forbid_joins(forbid_joins, floor_sha.hex(), n_f)
        else:
            forbid_set = set()
            for pair in forbid_joins:
                c_, v_ = int(pair[0]), int(pair[1])
                if not (0 <= c_ < n_f and 0 <= v_ < n_f):
                    raise ValueError(f"forbid_joins: out-of-range pair ({c_}, {v_}) for {n_f} cells")
                forbid_set.add((c_, v_))
            forbid_sha = hashlib.sha256(
                b"forbid_pairs|" + json.dumps([[c_, v_] for c_, v_ in sorted(forbid_set)]).encode()
            ).digest()
    F0 = polyareas.filter_joins(F_raw, strict18=bool(strict18), forbid_joins=forbid_set) if F_raw is not None else None
    clear, mask_sha = None, None
    if version >= 3:
        mcells_set = set()
        mask_sha_parts = []
        if mask is not None:
            mj = json.loads(Path(mask).read_text())
            if mj.get("floor") != floor_sha.hex():
                raise ValueError(f"{mask} was made on another floor")
            mcells_set.update(int(c) for c in mj["cells"])
            mask_sha_parts.append(hashlib.sha256(Path(mask).read_bytes()).digest())
        if clear_cells is not None:
            cc_sorted = sorted({int(c) for c in clear_cells})
            mcells_set.update(cc_sorted)
            mask_sha_parts.append(hashlib.sha256(b"clear_cells|" + np.asarray(cc_sorted, dtype=np.int64).tobytes()).digest())
        if mask_sha_parts:
            mask_sha = mask_sha_parts[0] if len(mask_sha_parts) == 1 else hashlib.sha256(b"".join(mask_sha_parts)).digest()
        clear = polyareas.cleared(F0, sorted(mcells_set))
    split, nostand_sha = None, None
    if nostand is not None:
        nj = json.loads(Path(nostand).read_text())
        if nj.get("floor") != floor_sha.hex():
            raise ValueError(f"{nostand} was made on another floor")
        n0 = struct.unpack_from("<4sII5fiIIII64sII4s", raw, 0)[9]
        split = np.zeros(n0, dtype=np.int64)
        split[np.asarray(sorted(int(c) for c in nj["cells"]), dtype=np.int64)] = 1
        nostand_sha = hashlib.sha256(Path(nostand).read_bytes()).digest()
    groups, gametypes, modes_sha, cbb, cnd, mmodels = [], [], None, None, None, []
    if version >= 5:
        n0 = struct.unpack_from("<4sII5fiIIII64sII4s", raw, 0)[9]
        if modes is not None:
            groups, gametypes, cbb, cnd, modes_sha = load_modes(modes, floor_sha.hex(), n0)
            mmodels = sidecar_models(modes, groups)
        else:
            cbb, cnd = np.zeros(n0, dtype=np.int64), np.zeros(n0, dtype=np.int64)
        if modes is not None and (cbb.any() or cnd.any()):
            split = (np.zeros(n0, dtype=np.int64) if split is None else split) | (cbb << 1) | (cnd << 17)
    scls, stance_sha = None, None
    if stance is not None:
        n0 = struct.unpack_from("<4sII5fiIIII64sII4s", raw, 0)[9]
        scls = load_stance(stance, floor_sha.hex(), n0)
        split = (np.zeros(n0, dtype=np.int64) if split is None else split) | (scls << STANCE_SHIFT)
        stance_sha = hashlib.sha256(Path(stance).read_bytes()).digest()
    elif v1:
        scls = derive_walld_stance(raw, F0)
        if scls is not None:
            n0 = int(F0["n"])
            split = (np.zeros(n0, dtype=np.int64) if split is None else split) | (scls << STANCE_SHIFT)
            stance_sha = hashlib.sha256(b"walld-min-v1|" + np.asarray(scls, dtype=np.uint8).tobytes()).digest()
    wtiers, water_sha = None, None
    if water_tiers is not None:
        n0 = struct.unpack_from("<4sII5fiIIII64sII4s", raw, 0)[9]
        wtiers, water_sha = load_water_tiers(water_tiers, floor_sha.hex(), n0)
        split = (np.zeros(n0, dtype=np.int64) if split is None else split) | (wtiers << WATER_SHIFT)
    build.v1_filter_stats = None
    build.v1_extra_clear = None
    build.v1_link_stats = None
    if v1:
        import polyfilter
        lj_pre = json.loads(Path(links_json).read_text()) if links_json else None
        tj_pre = json.loads(Path(typed).read_text()) if typed else None
        anchor_pts = polyfilter.load_anchor_points(anchors) if anchors else None
        clear, fstats = polyfilter.filter_cells(F0, stance_cls=scls, base_clear=clear, links_data=lj_pre,
                                                typed_data=tj_pre, protect_points=anchor_pts)
        build.v1_filter_stats = fstats
        build.v1_extra_clear = np.flatnonzero(clear & ~raw_base_clr).tolist()
    exact, exact_sha = None, None
    wallfit_on, mid_sha = False, None
    if exact_edges is not None:
        if builder != "shared" or exact_mode not in ("A", "B"):
            raise ValueError(f"exact floor edges need the shared builder and mode A or B (got {builder}, {exact_mode})")
        import exactedge
        cfg_shas = ()
        if stance is not None:
            sb = Path(stance).read_bytes()
            if hashlib.sha256(sb).digest() != stance_sha:
                raise ValueError("stance sidecar changed while binding exact edges")
            cfg_shas = tuple(c["sha256"] for c in json.loads(sb).get("configs", ()))
            if not cfg_shas:
                raise ValueError("exact edges need the stance sidecar's B1 configuration provenance")
        floor_map = struct.unpack_from("<4sII5fiIIII64sII4s", raw, 0)[13].rstrip(b"\0").decode("ascii")
        cross, _off = exactedge.load_crossings(exact_edges, polyareas.load(nav), stance=scls,
                                              expected_map=floor_map, floor_sha256=floor_sha.hex(),
                                              configs_sha256=cfg_shas)
        exact = (cross, exact_mode)
        exact_sha = hashlib.sha256(Path(exact_edges).read_bytes()).digest()
        # wall-fit (spec, r9 without (E), adopted for Rust; adopted for Highrise 11-17 with the whole-ring fit and
        # the slit-shortened sides): None means ON for mp_rust's and mp_highrise's own floors only
        wallfit_on = (floor_map in ("mp_rust", "mp_highrise")) if wallfit is None else bool(wallfit)
        _wallfit_set(wallfit_on)
        if wallfit_on:
            if mid_why is not None:
                exactedge.load_mid_why(mid_why)
                mid_sha = hashlib.sha256(Path(mid_why).read_bytes()).digest()
            bare = [k for k, r in cross.records.items() if r.get("cause") == "fit" and r.get("question") == "fits_mid"
                    and "mid_why" not in r and exactedge._mid_key(r) not in exactedge.MID_WHY]
            if bare:
                side = Path(exact_edges).with_name(Path(exact_edges).name.rsplit(".jsonl", 1)[0] + ".fits_mid_reasons.tsv")
                raise ValueError(f"wallfit: {len(bare)} fits_mid records carry no mid reason and no side table names them: "
                                 f"pass --mid-why {side} (polygon's side table, kept beside its edges file"
                                 f"{'; it is there' if side.exists() else '; NOT there'}), or --no-wallfit: refused, not "
                                 f"read as ledges")
    elif wallfit:
        raise ValueError("wallfit needs exact edges (--exact-edges)")
    else:
        _wallfit_set(False)
    # "shared": convex areas with every border simplified once and straight (polyborders.py); "convex": own borders
    import polyconvex
    B = polyconvex.build_convex(nav, corners=8 if corners is None else int(corners),
                                borders="shared" if builder == "shared" else "own",
                                dev_cap=dev_cap, clear=clear, split=split, exact=exact,
                                riser_dz=riser_dz, drop_half=0.0 if drop_half is None else float(drop_half),
                                cliff_dz=cliff_dz, fast_merge=bool(v1), F=F0)
    if scls is not None:
        B["stance_class"] = scls
    if wtiers is not None:
        B["water_tier"] = wtiers
    ix, iy, z, to, code, cell, n = B["ix"], B["iy"], B["z"], B["to"], B["code"], B["cell"], B["n"]
    build.exact_edge_audit = None
    if exact is not None:
        ecross = exact[0]
        uses = getattr(ecross, "wall_uses", set())
        duplicates = {k for k, r in getattr(ecross, "groups", {}).items() if len(r) > 1}
        build.exact_edge_audit = dict(getattr(ecross, "audit", {}),
                                      requested_wall_sides_before_fallback=len(uses),
                                      duplicate_requested_wall_sides=len(uses & duplicates),
                                      duplicate_wall_examples=[list(k) for k in sorted(uses & duplicates)[:12]],
                                      borders=B.get("borders_report"))
    walld = np.frombuffer(raw, dtype=np.uint8, count=64 * n, offset=128).reshape(n, 64)[:, 52:60]
    mapname = struct.unpack_from("<4sII5fiIIII64sII4s", raw, 0)[13].rstrip(b"\0")    # field 12 is the cell FNV
    X, Y = ix * cell, iy * cell
    ca = B["cell_area"]
    areas, verts, amask = [], [], []   # amask (v5): per area (blocked_by, needs)
    stance_exc = []                    # (area, cell, d, the step's walld, the area's class): inside steps off the label
    part_plane = {}
    if dev_cap is not None:
        # nav 11-09: with a cap an area carries its flatness part's plane, which every cell of the part fits within
        # the cap (polyareas.flat_parts), fitted about the part's centroid so a one-row part has no tilt across it
        groups = {}
        for c in np.nonzero(B["part"] >= 0)[0]:
            groups.setdefault(int(B["part"][c]), []).append(int(c))
        for pid, cs in groups.items():
            cs = np.array(cs)
            x0, y0 = float(X[cs].mean()), float(Y[cs].mean())
            a_, b_, c_ = np.linalg.lstsq(np.c_[X[cs] - x0, Y[cs] - y0, np.ones(len(cs))], z[cs].astype(float), rcond=None)[0]
            part_plane[pid] = np.array([a_, b_, c_ - a_ * x0 - b_ * y0])
    no_centre = []                  # areas holding none of their own cells' centres: refused below (spec)
    for k, (rid, poly, pc) in enumerate(B["areas"]):
        ring = list(poly.exterior.coords)[:-1]
        if shapely.geometry.LinearRing(ring).is_ccw is False:
            ring = ring[::-1]
        first = len(verts)
        verts += [(float(x), float(y)) for x, y in ring]
        pcs = np.array(pc)
        # a real floor cell INSIDE the polygon (a convex area may hold a cell assigned by nearness, polyconvex.py);
        # for whole-cell rectangles every cell is inside, so the choice is the same as before
        inside = [pcs[i] for i in centres_inside(poly, X[pcs], Y[pcs])]
        if not inside:
            no_centre.append((k, len(ring), [(int(ix[c]), int(iy[c])) for c in pcs[:8]],
                              round(min(poly.distance(shapely.geometry.Point(float(X[c]), float(Y[c]))) for c in pcs), 3)))
        rep = int(min(inside or list(pcs), key=lambda c: (int(ix[c]), int(iy[c]), float(z[c]))))
        A = np.c_[X[pcs], Y[pcs], np.ones(len(pcs))]
        coef = np.linalg.lstsq(A, z[pcs].astype(float), rcond=None)[0] if len(pcs) >= 3 else np.array([0.0, 0.0, float(z[pcs].mean())])
        dev = float(np.max(np.abs(A @ coef - z[pcs]))) if len(pcs) else 0.0
        if dev_cap is not None:
            pid = {int(v) for v in B["part"][pcs]}
            if len(pid) != 1:
                raise ValueError(f"area {k} spans flatness parts {sorted(pid)[:4]}: a builder crossed a part border")
            coef = part_plane[pid.pop()]
            dev = float(np.max(np.abs(A @ coef - z[pcs])))
            if dev > dev_cap + 0.01:
                raise ValueError(f"area {k}: dev {dev:.2f} u over the cap {dev_cap:g}: refused")
        a_stance = 0
        if scls is not None:
            cl = {int(scls[c]) for c in pcs}
            if len(cl) != 1:
                raise ValueError(f"area {k} holds cells of {len(cl)} stance classes: a builder crossed the split")
            a_stance = cl.pop()
            for c in pcs:
                for d in range(8):
                    if (code[c, d] == WALKED and int(to[c, d]) >= 0 and ca[int(to[c, d])] == k and
                            int(walld[c, d]) != a_stance):
                        stance_exc.append((k, int(c), d, int(walld[c, d]), a_stance))
        else:
            for c in pcs:
                for d in range(8):
                    if code[c, d] == WALKED:
                        a_stance = max(a_stance, int(walld[c, d]))
        flags = 0
        if split is not None:
            ns = {int(split[c]) for c in pcs}
            if len(ns) != 1:
                raise ValueError(f"area {k} holds cells of two split classes (no-stand, blocked_by, needs, water): a builder "
                                 f"crossed the split")
            sv = ns.pop()
            wt_val = (sv >> WATER_SHIFT) & 3
            flags = (AREA_NO_STAND if ((sv & 1) or wt_val == AREA_WATER_CHEST) else 0) | (wt_val << AREA_WATER_SHIFT)
        if cbb is not None:
            ab, an = {int(cbb[c]) for c in pcs}, {int(cnd[c]) for c in pcs}
            if len(ab) != 1 or len(an) != 1:
                raise ValueError(f"area {k} holds cells of two mode masks: a builder crossed the split")
            amask.append((ab.pop(), an.pop()))
        areas.append((int(rid), first, len(ring), min(a_stance, 3), flags, rep, float(coef[0]), float(coef[1]), float(coef[2]), dev, len(pcs)))
    refuse_areas_without_centre(no_centre)
    # portals: walked joins between areas, spanned along their main axis, p left of travel
    from collections import defaultdict
    joins = defaultdict(list)
    join_card_surv = defaultdict(int)
    join_diag_surv = defaultdict(int)
    cross_dir = defaultdict(lambda: np.zeros(2))   # the sum of the joins' own crossing vectors, per portal
    crossings = _Crossings(B, ca, X, Y, strict18=bool(strict18)) if builder in ("convex", "shared") else None
    # Guard P2: under v1, suppress reverse cardinal AND diagonal WALKED cell joins
    # crossing intact code==5 (GLASS) panes at the exact cell-pair / corner level (never touching open non-glass floor
    # gaps beside glass like Highrise 1831->1842).
    glass_pairs = set()
    glass_dir_from = defaultdict(set)
    glass_walk_suppressed = 0
    if v1:
        gc_, gd_ = np.nonzero((code == 5) & (to >= 0))
        for u_, d_ in zip(gc_.tolist(), gd_.tolist()):
            v_ = int(to[u_, d_])
            glass_pairs.add((u_, v_))
            glass_pairs.add((v_, u_))
            gdx_, gdy_ = int(ix[v_]) - int(ix[u_]), int(iy[v_]) - int(iy[u_])
            if abs(gdx_) + abs(gdy_) == 1:
                glass_dir_from[u_].add((gdx_, gdy_))
                glass_dir_from[v_].add((-gdx_, -gdy_))
    for c in range(n):
        a = int(ca[c])
        for d in range(8):
            v = int(to[c, d])
            # a portal is a step between NEIGHBOURING cells; a walked join landing cells away is a walk-off drop and
            # comes in as a drop link (contlinks.py), never as a portal across the gap
            if v >= 0 and code[c, d] == WALKED and ca[v] != a:
                dx_cv = int(ix[v]) - int(ix[c])
                dy_cv = int(iy[v]) - int(iy[c])
                if abs(dx_cv) > 1 or abs(dy_cv) > 1:
                    continue
                is_card_cv = (abs(dx_cv) + abs(dy_cv) == 1)
                if glass_pairs and (
                    (c, v) in glass_pairs
                    or (dx_cv != 0 and dy_cv != 0 and (
                        (dx_cv, 0) in glass_dir_from.get(c, ())
                        or (0, dy_cv) in glass_dir_from.get(c, ())
                        or (-dx_cv, 0) in glass_dir_from.get(v, ())
                        or (0, -dy_cv) in glass_dir_from.get(v, ())
                    ))
                ):
                    glass_walk_suppressed += 1
                    continue
                if crossings is not None:
                    # a convex area's portals are where the join's own line crosses area borders (_Crossings)
                    for pa, pb, px, py in crossings(c, v):
                        if pa == pb:
                            continue
                        joins[(pa, pb)].append((px, py, (z[c] + z[v]) / 2.0))
                        if is_card_cv:
                            join_card_surv[(pa, pb)] += 1
                        else:
                            join_diag_surv[(pa, pb)] += 1
                        cross_dir[(pa, pb)] += np.array([X[v] - X[c], Y[v] - Y[c]], dtype=float)
                    continue
                b_area = int(ca[v])
                joins[(a, b_area)].append(((X[c] + X[v]) / 2.0, (Y[c] + Y[v]) / 2.0, (z[c] + z[v]) / 2.0))
                if is_card_cv:
                    join_card_surv[(a, b_area)] += 1
                else:
                    join_diag_surv[(a, b_area)] += 1
                cross_dir[(a, b_area)] += np.array([X[v] - X[c], Y[v] - Y[c]], dtype=float)
    build.v1_glass_walk_suppressed = glass_walk_suppressed

    # Step 1.2 (Rev 3): Suppress narrow uphill forbidden-wall corner-sliver portals (e.g. mp_afghan a5123->a5142)
    # where >=1 uphill cardinal edge (avg_dz >= 5.0u) is forbidden, 0 cardinal edges survive, AND the portal is a
    # narrow corner-clip (<=2 surviving diagonals AND clipped portal span <=24u). Preserves broad parallel
    # sloped-ramp seams (e.g. mp_overwatch a514->a510 with 33 downhill diagonals across a 256u seam).
    polys_all = [p for _r, p, _c in B["areas"]]
    suppressed_diag_pairs = set()
    if forbid_set or strict_forbid_twoway:
        forb_card_cnt = defaultdict(int)
        forb_card_dz_sum = defaultdict(float)
        seen_forb_card = set()
        for u_, v_ in (forbid_set or ()):
            if u_ >= n or v_ >= n:
                continue
            au_, av_ = int(ca[u_]), int(ca[v_])
            if au_ < 0 or av_ < 0 or au_ == av_:
                continue
            if abs(int(ix[v_]) - int(ix[u_])) + abs(int(iy[v_]) - int(iy[u_])) == 1:
                seen_forb_card.add((u_, v_))
                forb_card_cnt[(au_, av_)] += 1
                forb_card_dz_sum[(au_, av_)] += float(z[v_]) - float(z[u_])
        if strict_forbid_twoway:
            # Also detect cardinal uphill WALL edges already demoted in .nav (e.g. pipeline steep_walk_audit)
            # where the reverse downhill direction (v -> u) is still WALKED and dz(u -> v) >= 5.0u.
            for d_rev in (0, 2, 4, 6):
                d_fwd = (d_rev + 4) % 8
                vs_ = np.flatnonzero((code[:, d_rev] == WALKED) & (to[:, d_rev] >= 0))
                if len(vs_) == 0:
                    continue
                us_ = to[vs_, d_rev]
                mask_as = (
                    (code[us_, d_fwd] == 2)
                    & ((z[vs_] - z[us_]) >= 5.0)
                    & (np.abs(ix[vs_] - ix[us_]) + np.abs(iy[vs_] - iy[us_]) == 1)
                )
                for u_i, v_i in zip(us_[mask_as].tolist(), vs_[mask_as].tolist()):
                    if (u_i, v_i) in seen_forb_card:
                        continue
                    au_, av_ = int(ca[u_i]), int(ca[v_i])
                    if au_ < 0 or av_ < 0 or au_ == av_:
                        continue
                    seen_forb_card.add((u_i, v_i))
                    forb_card_cnt[(au_, av_)] += 1
                    forb_card_dz_sum[(au_, av_)] += float(z[v_i]) - float(z[u_i])
        for (a, b), pts in list(joins.items()):
            cf = forb_card_cnt.get((a, b), 0)
            if cf < 1 or join_card_surv.get((a, b), 0) > 0:
                continue
            if (forb_card_dz_sum[(a, b)] / float(cf)) < 5.0:
                continue
            if join_diag_surv.get((a, b), 0) > 2:
                continue
            P_c = np.array(pts)
            if len(P_c) == 1:
                plen = 0.0
            else:
                dv_c = P_c[:, :2] - P_c[:, :2].mean(axis=0)
                ax_c = np.linalg.svd(dv_c, full_matrices=False)[2][0]
                s_c = dv_c @ ax_c
                p_c, q_c = P_c[int(np.argmin(s_c)), :2], P_c[int(np.argmax(s_c)), :2]
                plen = float(np.linalg.norm(q_c - p_c))
                if builder in ("convex", "shared"):
                    sh_c = polys_all[a].boundary.intersection(polys_all[b].boundary)
                    segs_c = [g for g in getattr(sh_c, "geoms", [sh_c]) if g.geom_type == "LineString" and g.length > 1e-6]
                    if segs_c:
                        seg_c = max(segs_c, key=lambda g: g.length)
                        a0_c, a1_c = np.array(seg_c.coords[0]), np.array(seg_c.coords[-1])
                        u_c = (a1_c - a0_c) / max(np.linalg.norm(a1_c - a0_c), 1e-9)
                        t_c = (P_c[:, :2] - a0_c) @ u_c
                        lo_c = max(0.0, float(t_c.min()) - cell / 2.0)
                        hi_c = min(float(np.linalg.norm(a1_c - a0_c)), float(t_c.max()) + cell / 2.0)
                        if hi_c > lo_c:
                            plen = float(hi_c - lo_c)
            if plen <= 24.0:
                del joins[(a, b)]
                cross_dir.pop((a, b), None)
                suppressed_diag_pairs.add((a, b))
    build.forbid_diag_suppressed = len(suppressed_diag_pairs)

    if crossings is not None:
        # a one-way portal between two areas of ONE component that share an edge is walkable both ways: both pieces lie
        # inside one both-ways outline and no slit parts them (nav 11-09). Across a slit, or meeting at a point, it keeps
        # its one-way flag: a one-way step inside the component. Counted 11-09 on Rust's and Highrise's final floors, both
        # builders: 1 such pair in 8 files, against 33-135 slit and 6-38 point pairs a file.
        require_walked_twoway = bool(forbid_set) or bool(strict_forbid_twoway)
        for (a, b), pts in list(joins.items()):
            if (b, a) in joins or (b, a) in suppressed_diag_pairs or crossings.area_comp[a] != crossings.area_comp[b]:
                continue
            if crossings.polys[a].boundary.intersection(crossings.polys[b].boundary).length > 0.5:
                if strict18 and not any(
                    crossings._pair_step_ok(b, a, px, py, 18.0, require_walked=require_walked_twoway)
                    for px, py, _pz in pts
                ):
                    continue
                if (not strict18) and require_walked_twoway and not any(
                    crossings._pair_step_ok(b, a, px, py, STEP, require_walked=True)
                    for px, py, _pz in pts
                ):
                    continue
                joins[(b, a)] = list(pts)
                cross_dir[(b, a)] = -cross_dir[(a, b)]
    cent = [np.array(p.centroid.coords[0]) for _r, p, _c in B["areas"]]
    polys = [p for _r, p, _c in B["areas"]]
    portals = []
    for (a, b), pts in sorted(joins.items()):
        P = np.array(pts)
        if len(P) == 1:
            p, q = P[0], P[0]
        else:
            dv = P[:, :2] - P[:, :2].mean(axis=0)
            axis = np.linalg.svd(dv, full_matrices=False)[2][0]
            s = dv @ axis
            p, q = P[int(np.argmin(s))], P[int(np.argmax(s))]
        if builder in ("convex", "shared"):
            # a convex area's portal is the two polygons' SHARED EDGE, clipped to the joined cells' extent along it:
            # joined-cell midpoints sit ON a rectangle's edge but BESIDE a diagonal one, and the funnel then left the
            # areas (28 of 49 steer routes on Rust, 11-08). No shared edge (a slit or a point contact): the old span
            sh = polys[a].boundary.intersection(polys[b].boundary)
            segs = [g for g in getattr(sh, "geoms", [sh]) if g.geom_type == "LineString" and g.length > 1e-6]
            if segs:
                seg = max(segs, key=lambda g: g.length)
                a0, a1 = np.array(seg.coords[0]), np.array(seg.coords[-1])
                u = (a1 - a0) / max(np.linalg.norm(a1 - a0), 1e-9)
                t = (P[:, :2] - a0) @ u
                lo = max(0.0, float(t.min()) - cell / 2.0); hi = min(float(np.linalg.norm(a1 - a0)), float(t.max()) + cell / 2.0)
                if hi > lo:
                    zp = P[int(np.argmin(t)), 2]; zq = P[int(np.argmax(t)), 2]
                    p = np.array([*(a0 + u * lo), zp]); q = np.array([*(a0 + u * hi), zq])
        # orient by the joins' own crossing direction (nav 11-08): the centroid line of two elongated or L-shaped areas
        # can point the wrong way across their portal, which swaps the funnel's left and right
        t = cross_dir[(a, b)] if np.linalg.norm(cross_dir[(a, b)]) > 1e-9 else cent[b] - cent[a]
        m = (p[:2] + q[:2]) / 2.0
        if t[0] * (p[1] - m[1]) - t[1] * (p[0] - m[0]) < 0:
            p, q = q, p
        portals.append((a, b, *map(float, p), *map(float, q), 0 if (b, a) in joins else 1))
    step_lim = 18.0 if strict18 else STEP
    bad = impossible_portals(portals, ca, X, Y, z, cell=float(cell), step=step_lim)
    if bad:
        raise ValueError(f"{len(bad)} portal(s) whose two sides are more than {step_lim:g} u apart where they meet "
                         f"(two-way, or one-way going up): (portal, from, to, dz, one-way) {bad[:4]}")
    build.off_level = crossings.off_level if crossings is not None else 0
    build.stance_exceptions = stance_exc
    links, members = [], []
    v5_evidence, v5_dropped = [], collections.Counter()   # v5: per link where its policy fields came from; links dropped
    v5_dropped_sets, v5_arc = [], collections.Counter()   # v5: each dropped link's needs sets; links an arc blocks, by bits
    links_sha = b"\0" * 32
    if links_json:
        lj = json.loads(Path(links_json).read_text())
        if Path(lj["floor"]).resolve() != Path(nav).resolve() and hashlib.sha256(Path(lj["floor"]).read_bytes()).digest() != floor_sha:
            raise SystemExit("the links file was made on another floor")
        # its regions and members must come from the same clear set as these areas (contlinks.py --clear / --mask)
        if v1:
            import polyfilter
            region_of_cell = np.full(n, -1, dtype=np.int64)
            for rid_, members_ in enumerate(B["regions"]):
                region_of_cell[members_] = rid_
            links_iter, lstats = polyfilter.reattach_floor_links(lj, B, ca, region_of_cell)
            build.v1_link_stats = lstats
            build.v1_reattached_links = links_iter
        else:
            if (lj.get("clear") or {}).get("sha256") != (None if clear is None else clear_sha(clear)):
                raise SystemExit("the links file was made with another clear set than this build's: run contlinks.py with "
                                 "--clear (and the same --mask) for a v3 or v4 build, without both for v2")
            links_iter = lj["links"]
        links_sha = hashlib.sha256(Path(links_json).read_bytes()).digest()
        for L in links_iter:
            first = len(members)
            for c, d in L["members"]:
                c, d = int(c), int(d)
                t = int(to[c, d])
                ddx, ddy = DIRS[d]
                u = math.hypot(ddx, ddy)
                # the rule written ONCE, here: a floor join takes off at the cell's edge toward d and lands on t
                take = (float(X[c]) + ddx / u * cell / 2.0, float(Y[c]) + ddy / u * cell / 2.0, float(z[c]))
                land = (float(X[t]), float(Y[t]), float(z[t]))
                members.append((c, t, d, *take, *land))
            fall = max(0.0, float(L["takeoff"][0][2]) - float(L["landing"][0][2]))
            air = math.sqrt(2.0 * fall / 800.0)
            head = (1 if L["kind"] == "drop" else 2, int(L["d"]), int(L.get("piece", 0)), int(L["from_region"]), int(L["to_region"]),
                    *map(float, L["takeoff"][0]), *map(float, L["takeoff"][1]), *map(float, L["landing"][0]), *map(float, L["landing"][1]),
                    float(L["speed"][0]), float(L["speed"][1]))
            if version >= 5:
                # v5: the link's masks from its members' cells (blocked when any is; needing the one tag set they need),
                # and its exit speed, waits and rest flag from link_policy_v5
                cs = [m_[0] for m_ in members[first:]] + [m_[1] for m_ in members[first:]]
                nd_ = combine_needs(cnd[cs])
                if nd_ is None:
                    del members[first:]
                    v5_dropped["floor join: its cells need two different tag sets"] += 1
                    v5_dropped_sets.append(sorted({int(m) for m in cnd[cs] if m}))
                    continue
                k_ = 1 if L["kind"] == "drop" else 2
                fl, rs, vx0, vx1, w_, wu_, ev = link_policy_v5(k_, float(L["speed"][0]), float(L["speed"][1]),
                                                               float(L["takeoff"][0][2]), float(L["landing"][0][2]))
                arc = arc_blocked(L["takeoff"][0], L["landing"][0], k_, mmodels, skip_bits=nd_)
                bb_ = int(np.bitwise_or.reduce(cbb[cs])) | arc
                if arc:
                    v5_arc[arc] += 1
                    ev["arc"] = f"its sweep meets the mode models of groups {arc}: blocked where they stand"
                links.append((*head, float(L["heading"]), float(L["heading"]), int(L["damage"][0]), int(L["damage"][1]), fl,
                              rs, air, first, len(L["members"]), cell / 2.0 / RUN + air, 0, 0, 0.0, 0.0, vx0, vx1,
                              bb_, nd_, w_, wu_))
                v5_evidence.append(dict(link=len(links) - 1, source=0, kind=k_, **ev))
            elif version >= 4:
                # a floor join's link leaves along its one direction: the range is that heading; no flag is claimed
                # (verified needs the engine's evidence, which a floor join carries only through the bake), no margin
                # or run-up
                links.append((*head, float(L["heading"]), float(L["heading"]), int(L["damage"][0]), int(L["damage"][1]), 0,
                              air, first, len(L["members"]), cell / 2.0 / RUN + air, 0, 0, 0.0, 0.0))
            else:
                links.append((*head, float(L["heading"]), 0.0, int(L["damage"][0]), int(L["damage"][1]), air, first,
                              len(L["members"]), cell / 2.0 / RUN + air, 0, 0))
    if clear is None:
        if np.any(ca < 0):
            raise ValueError("a cell is in no area in a version 2 build")
    elif not np.array_equal(ca < 0, clear):
        raise ValueError("the cells in no area are not the clear set")
    typed_sha, typed_dropped = None, collections.Counter()
    if typed is not None:
        # Design 5's source-1 links (typedlinks.py): one typed member each. Its FROM cell is the link's src NODE (spec
        # 11-17 20:1x): the live floor cell at exactly src's address and rest (within 0.01 u), never a lookup of the
        # takeoff point, which may be the leave-ground point past the floor's edge or over a lower floor. A link with no
        # src, or whose src is no live cell of this floor (none, cleared or masked), is REFUSED and counted. Its TO cell
        # is the live cell at its landing's own address within a step in height; a landing on no live cell is dropped
        # and counted
        tj = json.loads(Path(typed).read_text())
        if bytes.fromhex(tj["asset_sha256"]) != asset_sha:
            raise ValueError("the typed links come from another asset than the header's asset sha")
        typed_sha = hashlib.sha256(Path(typed).read_bytes()).digest()
        at = collections.defaultdict(list)
        for k in range(n):
            if ca[k] >= 0:
                at[(int(ix[k]), int(iy[k]))].append(k)

        def live_cell(p):
            ks = [k for k in at.get((int(round(p[0] / cell)), int(round(p[1] / cell))), ()) if abs(float(z[k]) - p[2]) <= 18.0]
            return min(ks, key=lambda k: abs(float(z[k]) - p[2])) if ks else None
        def src_cell(s):
            ks = [k for k in at.get((int(round(s[0] / cell)), int(round(s[1] / cell))), ())
                  if abs(float(ix[k]) * cell - s[0]) <= 0.01 and abs(float(iy[k]) * cell - s[1]) <= 0.01
                  and abs(float(z[k]) - s[2]) <= 0.01]
            return ks[0] if len(ks) == 1 else None
        region_of_area = [r[0] for r in areas]
        typed_members = []
        same_floor = (tj.get("floor_sha256") == floor_sha.hex())
        for T in tj["links"]:
            src_kind = int(T.get("source", 1))
            if src_kind not in (1, 2):
                raise ValueError(f"unsupported typed link source {src_kind}")
            if src_kind == 2 and version < 4:
                raise ValueError("source=2 typed links require version >= 4")
            if src_kind == 1 and asset_sha == bytes(32):
                raise ValueError("source=1 typed link requires a non-zero asset sha (--asset)")
            tk, ld = T["takeoff"][0], T["landing"][0]
            if T.get("src") is None:
                typed_dropped["REFUSED: no src node"] += 1
                continue
            c = src_cell(T["src"])
            t = live_cell(T.get("center_land", ld)) if src_kind == 2 else live_cell(ld)
            # For source=2 spans on the exact same floor, allow a live span member to anchor if the center cell was cleared
            m_rows = []
            if src_kind == 2 and same_floor and T.get("members"):
                seen_mt = set()
                for mr in T["members"]:
                    mc, mt = int(mr["src_idx"]), int(mr["land_idx"])
                    if 0 <= mc < n and 0 <= mt < n and ca[mc] >= 0 and ca[mt] >= 0 and (mc, mt) not in seen_mt:
                        seen_mt.add((mc, mt))
                        m_rows.append((mc, mt, mr["takeoff"], mr["landing"]))
                if c is None and m_rows:
                    c = m_rows[0][0]
                if t is None and m_rows:
                    t = m_rows[0][1]
            if c is None:
                typed_dropped["REFUSED: src is no live cell of this floor"] += 1
                continue
            if t is None:
                typed_dropped["landing"] += 1
                continue
            from_reg = int(region_of_area[int(ca[c])])
            to_reg = int(region_of_area[int(ca[t])])
            if src_kind == 2 and m_rows:
                m_rows = [r_ for r_ in m_rows if int(region_of_area[int(ca[r_[0]])]) == from_reg
                          and int(region_of_area[int(ca[r_[1]])]) == to_reg]
            if not m_rows:
                m_rows = [(c, t, tk, ld)]
            rec_val = 0 if src_kind == 2 else int(T["record"])
            piece_val = int(T.get("piece", 0))
            if not (0 <= piece_val <= 65535):
                raise ValueError(f"typed link piece {piece_val} out of uint16 range 0..65535")
            first = len(members)
            head_ = (int(T["kind"]), 0, piece_val, from_reg, to_reg,
                     *map(float, T["takeoff"][0]), *map(float, T["takeoff"][1]), *map(float, T["landing"][0]),
                     *map(float, T["landing"][1]), float(T["vmin"]), float(T["vmax"]), float(T["h0"]), float(T["h1"]),
                     int(T["damage"][0]), int(T["damage"][1]))
            air_ = 0.45 if int(T["kind"]) == 7 else 0.0
            if version >= 5:
                cs_ = [r_[0] for r_ in m_rows] + [r_[1] for r_ in m_rows]
                nd_ = combine_needs(cnd[cs_])
                if nd_ is None:
                    v5_dropped["typed: its takeoff and landing need two different tag sets"] += 1
                    v5_dropped_sets.append(sorted({int(x) for x in cnd[cs_] if x}))
                    continue
                fl, rs, vx0, vx1, w_, wu_, ev = link_policy_v5(int(T["kind"]), float(T["vmin"]), float(T["vmax"]),
                                                               float(tk[2]), float(ld[2]), margin=float(T["margin"]),
                                                               rise_min=T.get("rise_min"))
                arc = arc_blocked(tk, ld, int(T["kind"]), mmodels, skip_bits=nd_)
                if arc:
                    v5_arc[arc] += 1
                    ev["arc"] = f"its sweep meets the mode models of groups {arc}: blocked where they stand"
                for mc, mt, mtk, mld in m_rows:
                    members.append((mc, mt, TYPED, *map(float, mtk), *map(float, mld)))
                typed_members.append((rec_val, int(c), int(t)))
                links.append((*head_, int(T["flags"]) | fl, rs, air_, first, len(m_rows), float(T["time_s"]), src_kind, rec_val,
                              float(T["margin"]), float(T["runup"]), vx0, vx1, int(np.bitwise_or.reduce(cbb[cs_])) | arc, nd_, w_, wu_))
                v5_evidence.append(dict(link=len(links) - 1, source=src_kind, kind=int(T["kind"]), record=rec_val,
                                        family=T.get("family"), **ev))
                continue
            for mc, mt, mtk, mld in m_rows:
                members.append((mc, mt, TYPED, *map(float, mtk), *map(float, mld)))
            typed_members.append((rec_val, int(c), int(t)))
            links.append((*head_, int(T["flags"]), air_, first, len(m_rows), float(T["time_s"]), src_kind, rec_val,
                          float(T["margin"]), float(T["runup"])))
        build.typed_dropped = dict(typed_dropped)
        build.typed_members = typed_members      # (record, from cell, to cell) of every typed link taken (selftests)
        if typed_dropped:
            print(f"typed links not taken (counted): {dict(typed_dropped)}")
    # Under v1, drop redundant one-way banister/ledge drop slivers
    # (ow==1, width < 16 u, nearest-cell dz <= -18 u) ONLY when target area remains reachable from source area
    # in the remaining portal + link graph (mathematically 0 reachability loss).
    build.v1_sliver_dropped = 0
    if v1 and portals:
        area_cells_v1 = [pc_ for _r_, _p_, pc_ in B["areas"]]
        cand_slivers = []
        cand_idx_set = set()
        for pi_, pr_ in enumerate(portals):
            if pr_[8] != 1:
                continue
            w_ = math.hypot(pr_[5] - pr_[2], pr_[6] - pr_[3])
            if w_ >= 16.0:
                continue
            a_, b_ = pr_[0], pr_[1]
            ca_cells, cb_cells = area_cells_v1[a_], area_cells_v1[b_]
            if not ca_cells or not cb_cells:
                continue
            mx_, my_ = 0.5 * (pr_[2] + pr_[5]), 0.5 * (pr_[3] + pr_[6])
            na_ = min(ca_cells, key=lambda c_: (float(X[c_]) - mx_) ** 2 + (float(Y[c_]) - my_) ** 2)
            nb_ = min(cb_cells, key=lambda c_: (float(X[c_]) - mx_) ** 2 + (float(Y[c_]) - my_) ** 2)
            if float(z[nb_]) - float(z[na_]) <= -18.0:
                cand_slivers.append((w_, a_, b_, pi_))
                cand_idx_set.add(pi_)
        if cand_slivers:
            adj_s = defaultdict(list)
            for pi_, pr_ in enumerate(portals):
                if pi_ not in cand_idx_set:
                    adj_s[pr_[0]].append(pr_[1])
            for m_ in members:
                mc_, mt_ = int(m_[0]), int(m_[1])
                if ca[mc_] >= 0 and ca[mt_] >= 0 and ca[mc_] != ca[mt_]:
                    adj_s[int(ca[mc_])].append(int(ca[mt_]))
            cand_slivers.sort()
            drop_slivers = set()
            for _w_, a_, b_, pi_ in cand_slivers:
                vis_s = {a_}
                q_s = collections.deque([a_])
                found_b = False
                while q_s:
                    u_ = q_s.popleft()
                    for v_ in adj_s.get(u_, ()):
                        if v_ == b_:
                            found_b = True
                            break
                        if v_ not in vis_s:
                            vis_s.add(v_)
                            q_s.append(v_)
                    if found_b:
                        break
                if found_b:
                    drop_slivers.add(pi_)
                else:
                    adj_s[a_].append(b_)
            if drop_slivers:
                portals = [pr_ for pi_, pr_ in enumerate(portals) if pi_ not in drop_slivers]
                build.v1_sliver_dropped = len(drop_slivers)
    # Post-suppression roach-motel compaction: if Step 1.2 corner-sliver portal suppression turned any
    # tiny dead-end pocket (reachable from Primary SCC, unable to return to Primary via portals+links)
    # into a roach motel, compact those non-anchor sink areas out cleanly (<20 ms, zero isolated islands).
    build.forbid_diag_rm_pruned = 0
    if v1 and suppressed_diag_pairs and areas:
        na_rm = len(areas)
        fwd_rm = [[] for _ in range(na_rm)]
        rev_rm = [[] for _ in range(na_rm)]
        for pr_ in portals:
            u_r, v_r = int(pr_[0]), int(pr_[1])
            if 0 <= u_r < na_rm and 0 <= v_r < na_rm and u_r != v_r:
                fwd_rm[u_r].append(v_r)
                rev_rm[v_r].append(u_r)
        for m_ in members:
            u_r, v_r = int(ca[int(m_[0])]), int(ca[int(m_[1])])
            if 0 <= u_r < na_rm and 0 <= v_r < na_rm and u_r != v_r:
                fwd_rm[u_r].append(v_r)
                rev_rm[v_r].append(u_r)
        # Iterative Kosaraju SCC to locate Primary largest-area SCC
        vis_rm = [False] * na_rm
        ord_rm = []
        for s_r in range(na_rm):
            if vis_rm[s_r]:
                continue
            vis_rm[s_r] = True
            stk_r = [(s_r, 0)]
            while stk_r:
                u_r, idx_r = stk_r[-1]
                if idx_r < len(fwd_rm[u_r]):
                    stk_r[-1] = (u_r, idx_r + 1)
                    v_r = fwd_rm[u_r][idx_r]
                    if not vis_rm[v_r]:
                        vis_rm[v_r] = True
                        stk_r.append((v_r, 0))
                else:
                    stk_r.pop()
                    ord_rm.append(u_r)
        scc_id_rm = [-1] * na_rm
        sccs_rm = []
        for s_r in reversed(ord_rm):
            if scc_id_rm[s_r] >= 0:
                continue
            cid_r = len(sccs_rm)
            comp_r = []
            scc_id_rm[s_r] = cid_r
            q_r = collections.deque([s_r])
            while q_r:
                u_r = q_r.popleft()
                comp_r.append(u_r)
                for v_r in rev_rm[u_r]:
                    if scc_id_rm[v_r] < 0:
                        scc_id_rm[v_r] = cid_r
                        q_r.append(v_r)
            sccs_rm.append(comp_r)
        prim_rm = max(sccs_rm, key=len)
        from_p = [False] * na_rm
        q_r = collections.deque(prim_rm)
        for u_r in prim_rm:
            from_p[u_r] = True
        while q_r:
            u_r = q_r.popleft()
            for v_r in fwd_rm[u_r]:
                if not from_p[v_r]:
                    from_p[v_r] = True
                    q_r.append(v_r)
        to_p = [False] * na_rm
        q_r = collections.deque(prim_rm)
        for u_r in prim_rm:
            to_p[u_r] = True
        while q_r:
            u_r = q_r.popleft()
            for v_r in rev_rm[u_r]:
                if not to_p[v_r]:
                    to_p[v_r] = True
                    q_r.append(v_r)
        # Protect any area containing a spawn/anchor point so trapped spawns are never silently hidden
        prot_areas_rm = set()
        if anchors:
            import polyfilter as _pf_rm
            apts_rm = _pf_rm.load_anchor_points(anchors)
            live_c_rm = np.flatnonzero(ca >= 0)
            if len(live_c_rm) > 0 and apts_rm:
                lx_r, ly_r, lz_r = X[live_c_rm], Y[live_c_rm], z[live_c_rm]
                for ax_r, ay_r, az_r in apts_rm:
                    d2_r = (lx_r - ax_r) ** 2 + (ly_r - ay_r) ** 2
                    m_r = (d2_r <= (4.0 * cell) ** 2) & (np.abs(lz_r - az_r) <= 72.0)
                    if np.any(m_r):
                        sub_r = np.flatnonzero(m_r)
                        best_k = sub_r[int(np.argmin(d2_r[sub_r] + (lz_r[sub_r] - az_r) ** 2))]
                        prot_areas_rm.add(int(ca[live_c_rm[best_k]]))
        # Restrict compaction strictly to tiny sink SCCs (<= 4 areas, <= 24 cells) DIRECTLY disconnected
        # by Step 1.2 suppressed_diag_pairs (never silently erasing unrelated broken rooms/pits/balconies!).
        suppressed_from = {int(a_s) for a_s, _b_s in suppressed_diag_pairs}
        rm_areas = set()
        rm_cells_cnt = 0
        for comp_r in sccs_rm:
            rep_r = comp_r[0]
            if not (from_p[rep_r] and (not to_p[rep_r])):
                continue
            if not any(a_r in suppressed_from for a_r in comp_r):
                continue
            if any(a_r in prot_areas_rm for a_r in comp_r):
                continue
            comp_cells = sum(int(areas[a_r][10]) for a_r in comp_r)
            if len(comp_r) <= 4 and comp_cells <= 24:
                rm_areas.update(comp_r)
                rm_cells_cnt += comp_cells
        if rm_areas:
            print(f"post-suppression corner-sliver sink areas compacted: {len(rm_areas)} areas ({rm_cells_cnt} cells)")
            keep_ord = [a_r for a_r in range(na_rm) if a_r not in rm_areas]
            rm_remap = np.full(na_rm, -1, dtype=np.int64)
            for new_i, old_i in enumerate(keep_ord):
                rm_remap[old_i] = new_i
            areas = [areas[old_i] for old_i in keep_ord]
            if version >= 5:
                amask = [amask[old_i] for old_i in keep_ord]
            portals = [
                (int(rm_remap[p[0]]), int(rm_remap[p[1]]), *p[2:])
                for p in portals
                if int(rm_remap[p[0]]) >= 0 and int(rm_remap[p[1]]) >= 0
            ]
            ca = ca.copy()
            live_m = ca >= 0
            ca[live_m] = rm_remap[ca[live_m]]
            if clear is not None:
                clear = clear | (ca < 0)
                build.v1_extra_clear = np.flatnonzero(clear & ~raw_base_clr).tolist()
            # Filter any link whose member cell was cleared, keeping member offsets exact
            f_idx = 26 if version >= 5 else 25 if version >= 4 else 24
            c_idx = f_idx + 1
            new_links, new_members = [], []
            for L_ in links:
                fst_, cnt_ = int(L_[f_idx]), int(L_[c_idx])
                m_slice = members[fst_:fst_ + cnt_]
                if any(ca[int(m_[0])] < 0 or ca[int(m_[1])] < 0 for m_ in m_slice):
                    continue
                L_list = list(L_)
                L_list[f_idx] = len(new_members)
                L_list[c_idx] = len(m_slice)
                new_members.extend(m_slice)
                new_links.append(tuple(L_list))
            links, members = new_links, new_members
            build.forbid_diag_rm_pruned = len(rm_areas)
    if version >= 5:
        # v5 (spec, one build two files): the needs-0 areas numbered FIRST, so the v4 subset keeps their ids
        order = sorted(range(len(areas)), key=lambda k: (amask[k][1] != 0, k))
        remap = np.empty(len(order), dtype=np.int64)
        remap[np.asarray(order, dtype=np.int64)] = np.arange(len(order))
        areas, amask = [areas[k] for k in order], [amask[k] for k in order]
        portals = sorted(((int(remap[p[0]]), int(remap[p[1]]), *p[2:]) for p in portals), key=lambda p: (p[0], p[1]))
        ca = ca.copy()
        ca[ca >= 0] = remap[ca[ca >= 0]]
        build.v5_evidence, build.v5_dropped = v5_evidence, dict(v5_dropped)
        build.gametypes_active0 = [g for g, a in gametypes if a == 0]
        # polygon 11-10: the modes a dropped link is missed in are those keeping both its needs sets
        build.v5_dropped_modes = sorted({g for sets in v5_dropped_sets for g, a in gametypes if all(a & m for m in sets)})
        build.v5_arc = {"+".join(gr for i, gr in enumerate(groups) if b >> i & 1): n for b, n in v5_arc.items()}
    LS, AS = link_struct(version), area_struct(version)
    tables = [b"".join(AS.pack(*r, *(amask[k] if version >= 5 else ())) for k, r in enumerate(areas)),
              b"".join(VERT.pack(*v) for v in verts),
              b"".join(PORTAL.pack(*p) for p in portals), b"".join(LS.pack(*L) for L in links),
              b"".join(MEMBER.pack(*m) for m in members),
              b"".join(CELL.pack(int(ix[k]), int(iy[k]), float(z[k]), NO_AREA if ca[k] < 0 else int(ca[k])) for k in range(n))]
    if version >= 5:
        tables += [b"".join(GROUP5.pack(g.encode().ljust(32, b"\0")) for g in groups),
                   b"".join(GAMETYPE5.pack(g.encode().ljust(32, b"\0"), a, 0) for g, a in gametypes)]
    bake_id = hashlib.sha256(floor_sha + links_sha + asset_sha + BUILDER.encode() +
                             b"|" + builder.encode() +
                             # polyborders: walls trim up to half a cell, and so do step seams, once for
                             # both levels; walk-off seams keep their cell edges
                             (b"|seams-half|half-cell" if builder == "shared" else b"") +
                             (b"" if dev_cap is None else b"|dev%g" % float(dev_cap)) +
                             (b"" if version == 2 else b"|v%d" % version) +        # nav 11-10: v3 on, the version and
                             (b"" if mask_sha is None else b"|mask" + mask_sha) +   # the mask name the bake
                             (b"" if nostand_sha is None else b"|nostand" + nostand_sha) +
                             (b"" if water_sha is None else b"|water" + water_sha) +
                             (b"" if stance_sha is None else b"|stance" + stance_sha) +
                             (b"" if exact_sha is None else b"|exact" + exact_mode.encode() + exact_sha) +
                             (b"" if exact_sha is None else b"|first-observed-leave|solid-fit|wall-tol05-vertices|bilateral-ends-v2") +
                             (b"" if not wallfit_on else b"|wallfit-r9|ring-fit|short-sides" + (mid_sha or b"|no-side-table")) +
                             (b"" if typed_sha is None else b"|typed" + typed_sha) +
                             (b"" if not v1 else f"|v1|opt2r2|k{corners}|r{riser_dz:g}|d{drop_half:g}|c{cliff_dz:g}|clr{clear_sha(clear)}".encode()) +
                             (b"|strict18" if strict18 else b"") +
                             (b"" if forbid_sha is None else b"|forbid" + forbid_sha) +
                             (b"" if version < 5 else b"|modes" + (modes_sha or b"none") + b"|gameobjects" +
                              gameobjects_sha())).digest()
    counts = [len(areas), len(verts), len(portals), len(links), len(members), n] + ([len(groups), len(gametypes)] if version >= 5 else [])
    head = header_struct(version).pack(b"BNA1", version, mapname.ljust(64, b"\0"), bake_id, floor_sha, asset_sha, float(cell),
                                       *counts, *(fnv1a(t) for t in tables))
    return head + struct.pack("<I", fnv1a(head)) + b"".join(tables)


def subset_v4(data5, nostand_ok=True):
    """The v4 SUBSET of a v5 file (spec, one build two files): the needs-0 areas with their v5 ids (they are
    numbered first), every needs area dropped and its cells NO_AREA, every portal touching one and every link that needs
    a tag or has a member cell in a dropped area dropped (their members with them), the rows cut to v4's (an AREA without
    its masks; a LINK4 without reason, exit speeds, masks and waits, its flags' bits 3-5 cleared). Returns (bytes, the
    sorted cells the subset clears, the counts it dropped)."""
    h = HEADER5.unpack_from(data5)
    if h[1] != 5:
        raise ValueError("subset_v4 takes a version 5 file")
    counts = h[7:15]
    sizes = [AREA5.size, VERT.size, PORTAL.size, LINK5.size, MEMBER.size, CELL.size, GROUP5.size, GAMETYPE5.size]
    pos, tabs = HEADER5.size + 4, []
    for cnt, size in zip(counts, sizes):
        tabs.append(data5[pos:pos + cnt * size]); pos += cnt * size
    A = [AREA5.unpack_from(tabs[0], i * AREA5.size) for i in range(counts[0])]
    keep = sum(1 for a in A if a[12] == 0)
    if any(a[12] == 0 for a in A[keep:]):
        raise ValueError("the needs-0 areas are not numbered first")
    crows = np.frombuffer(tabs[5], dtype=np.dtype([("ix", "<i4"), ("iy", "<i4"), ("z", "<f4"), ("area", "<u4")])).copy()
    gone_now = (crows["area"] != NO_AREA) & (crows["area"] >= keep)
    crows["area"][gone_now] = NO_AREA
    P = [PORTAL.unpack_from(tabs[2], i * PORTAL.size) for i in range(counts[2])]
    P = [p for p in P if p[0] < keep and p[1] < keep]
    M = [MEMBER.unpack_from(tabs[4], i * MEMBER.size) for i in range(counts[4])]
    links, members, dropped = [], [], collections.Counter()
    for i in range(counts[3]):
        L = LINK5.unpack_from(tabs[3], i * LINK5.size)
        f = link_fields(L, 5)
        mem = M[f["first"]:f["first"] + f["count"]]
        if f["needs"]:
            dropped["a link that needs a tag"] += 1; continue
        if any(crows["area"][m[0]] == NO_AREA or crows["area"][m[1]] == NO_AREA for m in mem):
            dropped["a link with a member cell in no area"] += 1; continue
        first = len(members)
        members += mem
        links.append((*L[:23], L[23] & 0x07, L[25], first, len(mem), *L[28:33]))
    dropped["needs areas"] = counts[0] - keep
    dropped["portals"] = counts[2] - len(P)
    tables = [b"".join(AREA.pack(*a[:11]) for a in A[:keep]), tabs[1], b"".join(PORTAL.pack(*p) for p in P),
              b"".join(LINK4.pack(*L) for L in links), b"".join(MEMBER.pack(*m) for m in members), crows.tobytes()]
    bake_id = hashlib.sha256(h[3] + b"|v4-subset").digest()
    head = HEADER.pack(b"BNA1", 4, h[2], bake_id, h[4], h[5], h[6], keep, counts[1], len(P), len(links), len(members),
                       counts[5], *(fnv1a(t) for t in tables))
    return head + struct.pack("<I", fnv1a(head)) + b"".join(tables), sorted(int(c) for c in np.nonzero(gone_now)[0]), dict(dropped)


def read(data, nav=None, mask=None, nostand=None, modes=None, dropped=None, water_tiers=None):
    """The file as dicts, after every check; raises ValueError naming the first that fails. Versions 2 to 5 (pin 14's
    loader reads 2 to 4, pin 15's 5); the v3 sentinel, v4 link and v5 mask checks in the order and words of polygon's
    loaders (botnav_poly.hpp, 11-10). With nav (and the mask the file was made with), the no-area cells must be exactly
    the floor's cleared cells and the mask's, plus `dropped` (a v4 subset's cleared needs cells): the DLL cannot check
    that, having no joins and no mask. With modes (v5), every live cell's area carries that cell's masks, and the groups
    and gametypes are the sidecar's."""
    def need(ok, why):
        if not ok:
            raise ValueError(why)
    need(len(data) >= 8, "shorter than a header")
    need(data[:4] == b"BNA1", "magic")
    version = struct.unpack_from("<I", data, 4)[0]
    need(version in VERSIONS, f"version {version}: this reader reads versions {VERSIONS[0]} to {VERSIONS[-1]}")
    HS = header_struct(version)
    need(len(data) >= HS.size + 4, "shorter than a header")
    h = HS.unpack_from(data)
    need(fnv1a(data[:HS.size]) == struct.unpack_from("<I", data, HS.size)[0], "header checksum")
    nt = 8 if version >= 5 else 6
    counts, fnvs = h[7:7 + nt], h[7 + nt:7 + 2 * nt]
    LS, AS = link_struct(version), area_struct(version)
    sizes = [AS.size, VERT.size, PORTAL.size, LS.size, MEMBER.size, CELL.size, GROUP5.size, GAMETYPE5.size][:nt]
    pos, tables = HS.size + 4, []
    for cnt, size, f in zip(counts, sizes, fnvs):
        t = data[pos:pos + cnt * size]
        need(len(t) == cnt * size, "a table is short")
        need(fnv1a(t) == f, "a table's checksum")
        tables.append(t); pos += cnt * size
    need(pos == len(data), "bytes after the last table")
    groups, gametypes, full = [], [], 0
    if version >= 5:
        # GROUP5 and GAMETYPE5 (polygon 11-10): at most 16 groups, names unique, non-empty ASCII NUL-padded; a gametype's
        # active mask inside the groups and its reserved u16 zero
        need(counts[6] <= MAX_GROUPS, f"{counts[6]} groups: a v5 file holds at most {MAX_GROUPS}")

        def name_of(raw, what):
            nm = raw.split(b"\0", 1)[0]
            need(len(nm) > 0 and nm.isascii() and raw[len(nm):].strip(b"\0") == b"",
                 f"{what}: its name is empty, not ASCII or not NUL-padded")
            return nm.decode()
        groups = [name_of(GROUP5.unpack_from(tables[6], i * GROUP5.size)[0], f"group {i}") for i in range(counts[6])]
        need(len(set(groups)) == len(groups), "a group name repeats")
        full = (1 << len(groups)) - 1
        for i in range(counts[7]):
            raw, active, zero = GAMETYPE5.unpack_from(tables[7], i * GAMETYPE5.size)
            gametypes.append((name_of(raw, f"gametype {i}"), active))
            need(zero == 0, f"gametype {i}: its reserved field is not zero")
            need(active & ~full == 0, f"gametype {i}: its active mask names a group the file does not have")
        need(len({g for g, _ in gametypes}) == len(gametypes), "a gametype name repeats")
    areas = [AS.unpack_from(tables[0], i * AS.size) for i in range(counts[0])]
    verts = [VERT.unpack_from(tables[1], i * VERT.size) for i in range(counts[1])]
    portals = [PORTAL.unpack_from(tables[2], i * PORTAL.size) for i in range(counts[2])]
    links = [LS.unpack_from(tables[3], i * LS.size) for i in range(counts[3])]
    members = [MEMBER.unpack_from(tables[4], i * MEMBER.size) for i in range(counts[4])]
    crows = np.frombuffer(tables[5], dtype=np.dtype([("ix", "<i4"), ("iy", "<i4"), ("z", "<f4"), ("area", "<u4")]))
    cells = crows["area"]
    na = counts[0]
    gone = cells == NO_AREA
    need(version >= 3 or not bool(np.any(gone)), "a cell with no area (0xFFFFFFFF) in a version 2 file")
    need(bool(np.all((cells < na) | gone)), "a cell's area is out of range")
    per = np.bincount(cells[~gone], minlength=na)
    seen_needs = False
    for k, a in enumerate(areas):
        region, first, nv, stance, flags, rep, pa, pb, pc, dev, ncells = a[:11]
        need(first + nv <= len(verts) and nv >= 3, f"area {k}: vertex range")
        ring = verts[first:first + nv]
        # a ring that touches itself (a vertex repeated away from its neighbour) or turns back on itself (a spike): the
        # convexity test below reads the reversal as collinear (polygon 11-11, Highrise's merge-notch rings). An
        # ADJACENT repeat is a zero-length edge, which the DLL's inside test skips: it is read, as the DLL reads it
        at_ = {}
        for i_, v_ in enumerate((float(x), float(y)) for x, y in ring):
            at_.setdefault(v_, []).append(i_)
        need(all(len(ix_) == 1 or (len(ix_) == 2 and (ix_[1] - ix_[0]) % nv in (1, nv - 1)) for ix_ in at_.values()),
             f"area {k}: its ring touches itself (a vertex repeats away from its neighbour)")
        # a corner turning back on itself (a spike) is collinear to the cross test, and misleads the orientation test,
        # which reads the turn at an extreme vertex: it is refused first, orientation-free
        Rs = np.array(ring, dtype=float)
        f1 = np.roll(Rs, -1, axis=0) - Rs; f0 = Rs - np.roll(Rs, 1, axis=0)
        cr = f0[:, 0] * f1[:, 1] - f0[:, 1] * f1[:, 0]
        sc = np.linalg.norm(f0, axis=1) * np.linalg.norm(f1, axis=1)
        need(not bool(np.any((np.abs(cr) <= 1e-6 * np.maximum(sc, 1e-12)) & ((f0 * f1).sum(axis=1) < 0))),
             f"area {k}: its ring turns back on itself (a spike)")
        need(shapely.geometry.LinearRing(ring).is_ccw, f"area {k}: not counter-clockwise")
        if ncells == 0:
            # A cell-less area holds no cell and carries REP_NONE as its representative sentinel
            # the sentinel for a representative cell; position lookup never returns it, a route crosses it by its portals
            need(rep == REP_NONE, f"area {k}: a cell-less area's representative cell is not the sentinel")
            need(int(per[k]) == 0, f"area {k}: cell count")
        else:
            need(rep < len(cells), f"area {k}: its representative cell is out of range")
            need(not bool(gone[rep]), f"area {k}: its representative cell is a cleared cell")
            need(int(cells[rep]) == k, f"area {k}: its representative cell is in another area")
            need(int(per[k]) == ncells, f"area {k}: cell count")
        need(stance <= 3, f"area {k}: stance")
        need(flags & (0xE0 if version >= 4 else 0xFC) == 0, f"area {k}: flags bits set that version {version} does not have")
        if version >= 5:
            need((a[11] | a[12]) & ~full == 0, f"area {k}: a mask bit past the groups")
            need(not (seen_needs and a[12] == 0), f"area {k}: a needs-0 area after a needs area (needs-0 areas come first)")
            seen_needs = seen_needs or a[12] != 0
        # no reflex corner (the DLL loader refuses one, polygon 11-08); collinear passes at a relative 1e-6
        R = np.array(ring, dtype=float)
        e1 = np.roll(R, -1, axis=0) - R; e0 = R - np.roll(R, 1, axis=0)
        cross = e0[:, 0] * e1[:, 1] - e0[:, 1] * e1[:, 0]
        scale = np.linalg.norm(e0, axis=1) * np.linalg.norm(e1, axis=1)
        need(bool(np.all(cross >= -1e-6 * np.maximum(scale, 1e-12))), f"area {k}: not convex")
        # the DLL's own inside test (botnav_poly.hpp inside(), tol 1e-3) on the representative cell's centre: every edge
        # of nonzero length, the centre at most 1e-3 behind it (shapely's buffered contains passed area 2342's spike)
        if ncells == 0:
            continue                    # G1-D: no representative cell to test
        E = np.roll(R, -1, axis=0) - R
        L = np.hypot(E[:, 0], E[:, 1])
        px_, py_ = float(crows["ix"][rep]) * float(h[6]), float(crows["iy"][rep]) * float(h[6])
        live = L >= 1e-12
        sd = (E[live, 0] * (py_ - R[live, 1]) - E[live, 1] * (px_ - R[live, 0])) / L[live]
        need(bool(np.all(sd >= -1e-3)), f"area {k}: its representative cell is outside its polygon (the DLL's inside test)")
    for i, p in enumerate(portals):
        need(p[0] < na and p[1] < na and p[0] != p[1], f"portal {i}: areas")
    # ONE ROW PER DIRECTED PAIR (spec, 11-18): the reference planner keeps one span per directed pair, the DLL
    # every row; G1's first map-wide file held 190 such pairs and check_b found their routes apart (area 546 -> 508:
    # 426 u by the DLL, 446 u by the reference). A row is ONE direction, from -> to; its one-way flag says only whether
    # the reverse row exists (build: 0 when (to, from) is joined too), so a two-way step is two rows.
    seen_dir = {}
    for i, p in enumerate(portals):
        key = (p[0], p[1])
        need(key not in seen_dir, f"portal {i}: two rows for one directed pair {key[0]} -> {key[1]} "
                                  f"(the other is portal {seen_dir.get(key)})")
        seen_dir[key] = i
    imp_portals = impossible_portals(portals, crows["area"], crows["ix"] * float(h[6]), crows["iy"] * float(h[6]),
                                     crows["z"], cell=float(h[6]))
    pre_fix = PRE_FIX_READ.get(hashlib.sha256(data).hexdigest()) if imp_portals else None
    need(not imp_portals or pre_fix is not None,
         f"portal {imp_portals[0][0] if imp_portals else 0}: its two sides are more than {STEP:g} u apart where they "
         f"meet ({'two-way' if imp_portals and imp_portals[0][4] == 0 else 'one-way going up'}, dz "
         f"{imp_portals[0][3] if imp_portals else 0}; {len(imp_portals)} such)")
    region_of = [a[0] for a in areas]
    for i, L in enumerate(links):
        f = link_fields(L, version)
        first, nm = f["first"], f["count"]
        need(first + nm <= len(members) and nm > 0, f"link {i}: member range")
        need(1 <= f["kind"] <= 8 and f["time_s"] >= 0.0 and f["source"] in ((0, 1, 2) if version >= 4 else (0, 1)),
             f"link {i}: kind, time or source")
        if version >= 4:
            # Design 5's rules, as the loader states them (polygon 11-10)
            need(f["vmin"] <= f["vmax"], f"link {i}: vmin over vmax")
            need(f["h0"] <= f["h1"] < f["h0"] + 360.0, f"link {i}: heading range")
            need(all(math.isfinite(v) and v >= 0.0 for v in (f["margin"], f["runup"])), f"link {i}: margin or runup")
            need(f["source"] != 1 or h[5] != bytes(32), f"link {i}: an asset record's link in a file with no asset sha")
        if version == 4:
            need(f["flags"] & 0xF8 == 0, f"link {i}: flags bits 3-7 set")
        if version >= 5:
            fl = f["flags"]
            need(fl & 0xC0 == 0, f"link {i}: flags bits 6-7 set")
            need(not (fl & LINK_UP_LANDING) or bool(fl & LINK_SLOWDOWN), f"link {i}: an up landing without the slowdown bit")
            need(f["reason"] <= 3, f"link {i}: reason {f['reason']} is none of 1-3")
            need(bool(fl & LINK_REST_ONLY) == (f["reason"] != 0), f"link {i}: the rest-only bit and its reason disagree")
            vx0, vx1 = f["vexit"]
            need(math.isfinite(vx0) and math.isfinite(vx1) and 0.0 <= vx0 <= vx1 <= 400.0, f"link {i}: exit speed range")
            need(f["wait_up_ms"] <= f["wait_ms"], f"link {i}: wait_up_ms over wait_ms")
            need((f["blocked_by"] | f["needs"]) & ~full == 0, f"link {i}: a mask bit past the groups")
            # pin 15's invariant (polygon 11-10): a link's masks cover every member's area, so the link alone decides it
            # (the DLL reads only the link's masks at runtime): A.blocked_by inside L.blocked_by, and A.needs 0 or L.needs a
            # non-zero subset of A.needs. A writer bug is then refused here as there, never masked in one reader
            for m in members[first:first + nm]:
                for cc in (m[0], m[1]):
                    if cc < len(cells) and not bool(gone[cc]):
                        A = areas[int(cells[cc])]
                        need(A[11] & ~f["blocked_by"] == 0 and (A[12] == 0 or (f["needs"] != 0 and f["needs"] & ~A[12] == 0)),
                             f"link {i}: its masks do not cover a member's area {int(cells[cc])}")
        for m in members[first:first + nm]:
            c, t, d = m[0], m[1], m[2]
            need(c < len(cells) and t < len(cells), f"link {i}: a member's cell is out of range")
            need(d < 8 or d == TYPED, f"link {i}: a member's direction")
            need(not bool(gone[c]) and not bool(gone[t]), f"link {i}: a member is on a cleared cell (no area)")
            need(region_of[int(cells[c])] == f["from_region"], f"link {i}: a member leaves from another region")
    if nav is not None:
        need(hashlib.sha256(Path(nav).read_bytes()).digest() == h[4], "the floor is not the one the file was made on")
        B = polyareas.load(nav)
        need(len(crows) == B["n"] and np.array_equal(crows["ix"], B["ix"]) and np.array_equal(crows["iy"], B["iy"])
             and np.array_equal(crows["z"], B["z"].astype("<f4")), "the cells table is not the floor's cells")
        mcells = ()
        if mask is not None:
            mj = json.loads(Path(mask).read_text())
            need(mj.get("floor") == h[4].hex(), "the mask was made on another floor")
            mcells = mj["cells"]
        if version >= 3:
            # sentinel <=> no walked join out, or in the named mask (nav and polygon 11-10), or a v4 subset's dropped
            # needs cell (spec)
            want = polyareas.cleared(B, mcells).copy()
            if dropped is not None:
                want[np.asarray(list(dropped), dtype=np.int64)] = True
            need(np.array_equal(gone, want),
                 "the no-area cells are not the floor's cleared cells" + (" and the mask's" if mask else
                                                                          " (give the mask the file was made with)") +
                 ("" if dropped is None else " and the subset's dropped cells"))
        if nostand is not None:
            # an area is flagged no-stand exactly when every cell it holds is in the list, and none mixes the two
            nj = json.loads(Path(nostand).read_text())
            need(nj.get("floor") == h[4].hex(), "the no-stand list was made on another floor")
            inl = np.zeros(len(cells), dtype=bool)
            inl[np.asarray(sorted(int(c) for c in nj["cells"]), dtype=np.int64)] = True
            live = ~gone
            for k, a in enumerate(areas):
                if a[10] == 0:
                    continue            # G1-D: a cell-less area has no cells to be no-stand or standing
                mine = inl[(cells == k) & live]
                need(bool(mine.all()) or not bool(mine.any()), f"area {k}: holds no-stand and standing cells")
                want_ns = bool(mine.all()) or (((a[4] & AREA_WATER_MASK) >> AREA_WATER_SHIFT) == AREA_WATER_CHEST)
                need(bool(a[4] & AREA_NO_STAND) == want_ns, f"area {k}: its no-stand flag is not its cells'")
        if water_tiers is not None:
            warr, _wsha = load_water_tiers(water_tiers, h[4].hex(), len(cells))
            live = ~gone
            for k, a in enumerate(areas):
                if a[10] == 0:
                    continue
                mine_w = warr[(cells == k) & live]
                uniq_w = np.unique(mine_w)
                need(len(uniq_w) == 1, f"area {k}: holds cells of multiple water tiers ({uniq_w.tolist()})")
                got_w = (a[4] & AREA_WATER_MASK) >> AREA_WATER_SHIFT
                need(got_w == int(uniq_w[0]), f"area {k}: its water tier ({got_w}) is not its cells' ({int(uniq_w[0])})")
                if got_w == AREA_WATER_CHEST:
                    need(bool(a[4] & AREA_NO_STAND), f"area {k}: chest-deep water tier 3 missing AREA_NO_STAND")
        if modes is not None and version >= 5:
            mg, mgt, mbb, mnd, _sha = load_modes(modes, h[4].hex(), len(cells))
            need(mg == groups and [tuple(x) for x in mgt] == gametypes, "the groups or gametypes are not the sidecar's")
            live = np.nonzero(~gone)[0]
            abb = np.array([a[11] for a in areas], dtype=np.int64); and_ = np.array([a[12] for a in areas], dtype=np.int64)
            need(np.array_equal(abb[cells[live]], mbb[live]) and np.array_equal(and_[cells[live]], mnd[live]),
                 "an area's masks are not its cells' (the mode sidecar)")
        for i, L in enumerate(links):
            f = link_fields(L, version)
            for m in members[f["first"]:f["first"] + f["count"]]:
                if m[2] != TYPED:
                    need(int(B["to"][m[0], m[2]]) == m[1], f"link {i}: a member's landing cell is not the floor join's")
        X, Y = B["ix"] * B["cell"], B["iy"] * B["cell"]
        for k, a in enumerate(areas):
            if a[10] == 0:
                continue                # G1-D: a cell-less area has no representative cell
            ring = shapely.geometry.Polygon(verts[a[1]:a[1] + a[2]])
            rep = a[5]
            need(ring.buffer(1e-3).contains(shapely.geometry.Point(float(X[rep]), float(Y[rep]))),
                 f"area {k}: its representative cell is outside its polygon")
    names = ("areas", "vertices", "portals", "links", "members", "cells", "groups", "gametypes")
    out = dict(map=h[2].rstrip(b"\0").decode(), version=version, counts=dict(zip(names, counts)), bake_id=h[3].hex(),
               impossible_portals=len(imp_portals), pre_fix=pre_fix,
               floor_sha=h[4].hex(), asset_sha=h[5].hex(), cell=h[6], no_area=int(np.sum(gone)))
    if version >= 5:
        out.update(groups=groups, gametypes=gametypes, active0=[g for g, a in gametypes if a == 0],
                   needs_areas=sum(1 for a in areas if a[12]), blocked_areas=sum(1 for a in areas if a[11]))
    return out


def _retable(data, version=None, table=None, fn=None):
    """A copy of a file with its header's version replaced and/or one table passed through fn (bytes -> bytes; a v5
    table may change its row count, which the header then counts), every checksum recomputed: so a selftest's
    corruption reaches the check it is aimed at."""
    v = struct.unpack_from("<I", data, 4)[0]
    HS = header_struct(v)
    h = list(HS.unpack_from(data))
    nt = 8 if v >= 5 else 6
    sizes = [area_struct(v).size, VERT.size, PORTAL.size, link_struct(v).size, MEMBER.size, CELL.size, GROUP5.size,
             GAMETYPE5.size][:nt]
    pos, tabs = HS.size + 4, []
    for cnt, size in zip(h[7:7 + nt], sizes):
        tabs.append(bytes(data[pos:pos + cnt * size])); pos += cnt * size
    if table is not None:
        tabs[table] = fn(tabs[table])
        h[7 + table] = len(tabs[table]) // sizes[table]
    if version is not None:
        h[1] = version
    h[7 + nt:7 + 2 * nt] = [fnv1a(t) for t in tabs]
    head = HS.pack(*h)
    return head + struct.pack("<I", fnv1a(head)) + b"".join(tabs)


def _ring_made(data, how):
    """A copy of a file whose first area of four or more corners gets a bad ring (selftest): "pinched" moves its third
    vertex onto its first (the ring touches itself), "spike" onto the midpoint of its first edge (it turns back)."""
    v = struct.unpack_from("<I", data, 4)[0]
    HS = header_struct(v)
    h = HS.unpack_from(data)
    AS = area_struct(v)
    tab = bytes(data[HS.size + 4:HS.size + 4 + h[7] * AS.size])
    first, nv = next((a[1], a[2]) for a in (AS.unpack_from(tab, i * AS.size) for i in range(h[7])) if a[2] >= 4)

    def fn(t):
        b = bytearray(t)
        x0, y0 = VERT.unpack_from(t, first * VERT.size)
        x1, y1 = VERT.unpack_from(t, (first + 1) * VERT.size)
        to = (x0, y0) if how == "pinched" else ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
        VERT.pack_into(b, (first + 2) * VERT.size, *to)
        return bytes(b)
    return _retable(data, table=1, fn=fn)


def _row_mut(S, i, field, value):
    """fn for _retable: row i of a table of struct S with one field replaced."""
    def fn(t):
        row = list(S.unpack_from(t, i * S.size))
        row[field] = value
        return t[:i * S.size] + S.pack(*row) + t[(i + 1) * S.size:]
    return fn


def write_floor_links(floor, out_json, mask=None, max_links=None):
    """Build floor drop/pane links JSON in-process using polyconvex (replaces retired contlinks.py prototype)."""
    import polyconvex
    F0 = polyareas.load(str(floor))
    clear = None
    clear_info = None
    if mask is not None:
        mj = json.loads(Path(mask).read_text())
        clear = polyareas.cleared(F0, mj["cells"])
        clear_info = dict(
            mask=str(mask),
            mask_sha256=hashlib.sha256(Path(mask).read_bytes()).hexdigest(),
            cells=int(clear.sum()),
            sha256=clear_sha(clear),
        )
    B = polyconvex.build_convex(str(floor), borders="shared", clear=clear)
    ix, iy, z, to, code, cell, n = B["ix"], B["iy"], B["z"], B["to"], B["code"], B["cell"], B["n"]
    region = np.full(n, -1, dtype=np.int64)
    for rid, members in enumerate(B["regions"]):
        region[members] = rid
    raw = Path(floor).read_bytes()
    walld = np.frombuffer(raw, dtype=np.uint8, count=64 * n, offset=128).reshape(n, 64)[:, 52:60]
    links = []
    for c in range(n):
        if region[c] < 0:
            continue
        for d in range(8):
            t = int(to[c, d])
            if t < 0 or region[t] < 0:
                continue
            cd = int(code[c, d])
            is_pane = cd in (5, 6)
            is_drop = (cd == 4) or (cd == WALKED and (abs(int(ix[t]) - int(ix[c])) > 1 or abs(int(iy[t]) - int(iy[c])) > 1))
            if not (is_drop or is_pane):
                continue
            dx, dy = DIRS[d]
            u = math.hypot(dx, dy)
            tk = [float(ix[c] * cell + dx / u * cell / 2.0), float(iy[c] * cell + dy / u * cell / 2.0), float(z[c])]
            ld = [float(ix[t] * cell), float(iy[t] * cell), float(z[t])]
            dmg = int(walld[c, d]) if cd == 4 else 0
            rec = dict(
                kind="pane" if is_pane else "drop",
                d=d,
                heading=round(math.degrees(math.atan2(dy, dx)) % 360.0, 1),
                from_region=int(region[c]),
                to_region=int(region[t]),
                takeoff=[tk, tk],
                landing=[ld, ld],
                speed=[30.0, 285.0],
                damage=[dmg, dmg],
                members=[[c, d]],
            )
            if is_pane:
                rec["piece"] = int(walld[c, d])
            links.append(rec)
            if max_links is not None and len(links) >= max_links:
                break
        if max_links is not None and len(links) >= max_links:
            break
    Path(out_json).write_text(json.dumps(dict(floor=str(floor), clear=clear_info, links=links)))
    return len(links)


def _selftest_floor_links(floor, out_json, mask=None):
    return write_floor_links(floor, out_json, mask=mask, max_links=64)


def selftest_v34(floor, tmp, v2_ids):
    """v3 and v4 (nav 11-10) on a real floor with a synthetic support mask: written and read back with the floor and
    the mask; then each of polygon's loader refusals made to fire on its own check, from a file that otherwise passes."""
    F = polyareas.load(str(floor))
    inner = [k for k in range(0, F["n"], 997) if all(F["to"][k, d] >= 0 and F["code"][k, d] == WALKED for d in range(8))][:40]
    assert len(inner) >= 10, "the floor has too few interior cells for a synthetic mask"
    mp = Path(tmp) / "mask.json"
    mp.write_text(json.dumps(dict(schema="support-mask-v1", floor=hashlib.sha256(floor.read_bytes()).hexdigest(), cells=inner)))
    lm_json = Path(tmp) / "links-mask.json"
    _selftest_floor_links(floor, lm_json, mask=mp)
    d3 = build(str(floor), str(lm_json), version=3, mask=str(mp))
    d4 = build(str(floor), str(lm_json), version=4, mask=str(mp))
    g3, g4 = read(d3, str(floor), mask=str(mp)), read(d4, str(floor), mask=str(mp))
    want = len(inner) + int(polyareas.cleared(F).sum())
    assert g3["no_area"] == g4["no_area"] == want and g4["version"] == 4, (g3, g4, want)
    assert g3["counts"] == g4["counts"] and len({g3["bake_id"], g4["bake_id"], *v2_ids}) == 2 + len(v2_ids), "bake ids collide"
    gone = sorted(inner)
    # crossing-portal-no-join (nav 11-11): impossible_portals on synthetic portals, both ways. Area 0 on z 0 (x 0..16),
    # area 1 on z 128 beside it (the two Highrise levels), area 2 on z 10, and a point portal from area 4 (z 0) to area
    # 3 whose cell a riser up (+15) ties in distance with one higher (+40): it must refuse the two-way 128 u portal and
    # the 128 u climb, and pass the 10 u step, the 128 u walk-off down and the tied point portal
    ax = np.array([0.0, 8.0, 16.0, 24.0, 32.0, 24.0, 24.0, 40.0, 48.0, 48.0])
    ay = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 8.0, -8.0, 0.0, 8.0, -8.0])
    az = np.array([0.0, 0.0, 0.0, 128.0, 128.0, 10.0, 10.0, 0.0, 15.0, 40.0])
    aa = np.array([0, 0, 0, 1, 1, 2, 2, 4, 3, 3])

    def span_(a_, b_, x, y, one):
        return (a_, b_, x, y, 0.0, x, y, 0.0, one)
    syn = [span_(0, 1, 20.0, 0.0, 0), span_(0, 2, 20.0, 4.0, 0), span_(1, 0, 20.0, 0.0, 1), span_(0, 1, 20.0, 0.0, 1),
           span_(4, 3, 44.0, 0.0, 0)]
    got_ = sorted(i for i, *_r in impossible_portals(syn, aa, ax, ay, az))
    assert got_ == [0, 3], f"impossible_portals: {got_}, want [0, 3] (two-way 128 u, one-way up 128 u)"
    h4 = HEADER.unpack_from(d4)
    assert h4[10] > 0, "the v4 file has no link to corrupt"
    # crossing-portal-no-join (nav 11-11): a one-way portal DOWN a walk-off of more than a step, made two-way, is one no
    # body can climb back; the reader must refuse it (the file as written passes, read throughout this test)
    _o = HEADER.size + 4
    _po = _o + h4[7] * AREA.size + h4[8] * VERT.size
    _P4 = [PORTAL.unpack_from(d4, _po + i * PORTAL.size) for i in range(h4[9])]
    _co = _po + h4[9] * PORTAL.size + h4[10] * LINK4.size + h4[11] * MEMBER.size
    _C4 = np.frombuffer(d4[_co:_co + h4[12] * CELL.size], dtype=np.dtype([("ix", "<i4"), ("iy", "<i4"), ("z", "<f4"),
                                                                       ("area", "<u4")]))
    _two = impossible_portals([(*q_[:8], 0) for q_ in _P4], _C4["area"], _C4["ix"] * float(h4[6]),
                              _C4["iy"] * float(h4[6]), _C4["z"], cell=float(h4[6]))
    drops_ = [i for i, _a, _b, dz, _o_ in _two if _P4[i][8] == 1 and dz < -STEP]
    assert drops_, "the selftest file holds no one-way walk-off portal: the crossing mutant has nothing to flip"
    drop_i = drops_[0]
    cases = [
        ("the sentinel in a version 2 file", lambda: read(_retable(d3, version=2)), "in a version 2 file"),
        ("version 6", lambda: read(_retable(d4, version=6)), "this reader reads versions"),
        ("vmin over vmax", lambda: read(_retable(d4, table=3, fn=_row_mut(LINK4, 0, 17, 500.0))), "vmin over vmax"),
        ("a heading range of 360", lambda: read(_retable(d4, table=3, fn=_row_mut(LINK4, 0, 20, LINK4.unpack_from(
            d4, HEADER.size + 4 + sum(c * s for c, s in zip(h4[7:10], (AREA.size, VERT.size, PORTAL.size))))[19] + 360.0))),
         "heading range"),
        ("flags bit 3", lambda: read(_retable(d4, table=3, fn=_row_mut(LINK4, 0, 23, 8))), "flags bits 3-7"),
        ("a negative margin", lambda: read(_retable(d4, table=3, fn=_row_mut(LINK4, 0, 30, -1.0))), "margin or runup"),
        ("a non-finite runup", lambda: read(_retable(d4, table=3, fn=_row_mut(LINK4, 0, 31, math.inf))), "margin or runup"),
        ("source 3", lambda: read(_retable(d4, table=3, fn=_row_mut(LINK4, 0, 28, 3))), "kind, time or source"),
        ("an asset link with no asset sha", lambda: read(_retable(d4, table=3, fn=_row_mut(LINK4, 0, 28, 1))), "no asset sha"),
        ("a member on a cleared cell", lambda: read(_retable(d4, table=4, fn=_row_mut(MEMBER, 0, 1, gone[0]))),
         "a member is on a cleared cell"),
        ("a representative on a cleared cell", lambda: read(_retable(d4, table=0, fn=_row_mut(AREA, 0, 5, gone[0]))),
         "representative cell is a cleared cell"),
        ("a ring that touches itself (11-11)", lambda: read(_ring_made(d4, "pinched")), "ring touches itself"),
        ("a ring that turns back on itself (11-11)", lambda: read(_ring_made(d4, "spike")), "turns back on itself"),
        ("read without its mask", lambda: read(d4, str(floor)), "not the floor's cleared cells"),
        ("no-stand in a version 3 file", lambda: read(_retable(d3, table=0, fn=_row_mut(AREA, 0, 4, AREA_NO_STAND))),
         "flags bits set that version 3"),
        ("water tier in a version 3 file", lambda: read(_retable(d3, table=0, fn=_row_mut(AREA, 0, 4, 1 << AREA_WATER_SHIFT))),
         "flags bits set that version 3"),
        ("area flags bit 5 in a version 4 file", lambda: read(_retable(d4, table=0, fn=_row_mut(AREA, 0, 4, 32))),
         "flags bits set that version 4"),
        ("a walk-off portal made two-way (crossing-portal-no-join)",
         lambda: read(_retable(d4, table=2, fn=_row_mut(PORTAL, drop_i, 8, 0))), "apart where they meet"),
        ("two rows for one directed pair (spec: portal row 1 an exact copy of row 0)",
         lambda: read(_retable(d4, table=2, fn=lambda t: t[:PORTAL.size] + t[:PORTAL.size] + t[2 * PORTAL.size:])),
         "two rows for one directed pair"),
    ]
    # and the known-good side: no-stand IS a v4 area flag
    read(_retable(d4, table=0, fn=_row_mut(AREA, 0, 4, AREA_NO_STAND)))
    # no-stand areas built (spec): a 6 x 6 block of interior cells as the list; every flagged area holds only listed
    # cells, every listed live cell sits in a flagged area; a copy with one flag cleared is refused with the list
    at = {(int(F["ix"][k]), int(F["iy"][k])): k for k in range(F["n"])}
    c0 = next(k for k in range(0, F["n"], 397) if all((int(F["ix"][k]) + dx, int(F["iy"][k]) + dy) in at
                                                      for dx in range(6) for dy in range(6)))
    block = sorted({at[(int(F["ix"][c0]) + dx, int(F["iy"][c0]) + dy)] for dx in range(6) for dy in range(6)} - set(inner))
    np_ = Path(tmp) / "nostand.json"
    np_.write_text(json.dumps(dict(floor=hashlib.sha256(floor.read_bytes()).hexdigest(), cells=block)))
    dn = build(str(floor), str(lm_json), version=4, mask=str(mp), nostand=str(np_))
    gn = read(dn, str(floor), mask=str(mp), nostand=str(np_))
    hn = HEADER.unpack_from(dn)
    arows = [AREA.unpack_from(dn, HEADER.size + 4 + i * AREA.size) for i in range(hn[7])]
    flagged = [i for i, r_ in enumerate(arows) if r_[4] & AREA_NO_STAND]
    assert flagged and gn["bake_id"] != g4["bake_id"], (len(flagged), gn["bake_id"])
    try:
        read(_retable(dn, table=0, fn=_row_mut(AREA, flagged[0], 4, 0)), str(floor), mask=str(mp), nostand=str(np_))
        raise AssertionError("accepted: a no-stand area with its flag cleared")
    except ValueError as exc:
        assert "no-stand flag" in str(exc), exc
    for what, fn, words in cases:
        try:
            fn()
        except ValueError as exc:
            assert words in str(exc), f"{what}: refused by another check: {exc}"
            continue
        raise AssertionError(f"accepted: {what}")
    # the allow-list both ways (spec): the walk-off mutant passes once its sha is listed and reports its count; the
    # same bytes with one harmless byte changed (another portal's span nudged, every checksum recomputed: a file of its
    # own) are refused; the clean file passes and reports 0; and no listed sha is a file of a store no record supersedes
    bad4 = _retable(d4, table=2, fn=_row_mut(PORTAL, drop_i, 8, 0))
    key = hashlib.sha256(bad4).hexdigest()
    other = next(i for i in range(h4[9]) if i != drop_i)
    nudged = _retable(bad4, table=2, fn=_row_mut(PORTAL, other, 2, float(_P4[other][2]) + 0.001))
    assert hashlib.sha256(nudged).hexdigest() != key
    PRE_FIX_READ[key] = "selftest: listed"
    try:
        g_ok = read(bad4)
        assert g_ok["impossible_portals"] >= 1 and g_ok["pre_fix"] == "selftest: listed", g_ok
        try:
            read(nudged)
            raise AssertionError("accepted: the listed file with one byte changed")
        except ValueError as exc:
            assert "apart where they meet" in str(exc), f"the changed file refused by another check: {exc}"
    finally:
        del PRE_FIX_READ[key]
    g_clean = read(d4)
    assert g_clean["impossible_portals"] == 0 and g_clean["pre_fix"] is None, g_clean
    recs = sorted((Path(__file__).resolve().parent.parent / "floors").glob("*/record.json"))
    superseded = {json.loads(r.read_text()).get("supersedes", "").split(" ")[0] for r in recs}
    final_shas = {f["sha256"] for r in recs if str(r.relative_to(Path(__file__).resolve().parents[3])).replace("\\", "/")
                  not in superseded for n_, f in json.loads(r.read_text()).get("files", {}).items() if n_.endswith(".bna")}
    assert final_shas and not (final_shas & set(PRE_FIX_READ)), f"a listed sha is a final store's file: {final_shas & set(PRE_FIX_READ)}"
    return g3, g4, len(cases)


def _compose(*fns):
    """fn for _retable: several row mutations of one table, in order."""
    def fn(t):
        for f in fns:
            t = f(t)
        return t
    return fn


def selftest_v5(floor, tmp, prior_ids):
    """v5 (nav 11-10, polygon's layout; design one build, two files) on a real floor with a synthetic mode sidecar:
    group 'bombzone' blocks a block of cells in sd, group 'hq' is the only floor of another block (a top) in koth.
    Written and read back with the floor, the mask and the sidecar; the needs-0 areas first; the v4 subset read back
    with its dropped cells named, and refused without them; each v5 refusal fired by its own check; the known-good
    flag forms accepted; the policy table's values checked."""
    F = polyareas.load(str(floor))
    fsha = hashlib.sha256(floor.read_bytes()).hexdigest()
    mp, lm = Path(tmp) / "mask.json", str(Path(tmp) / "links-mask") + ".json"
    masked = set(json.loads(mp.read_text())["cells"])
    at = {(int(F["ix"][k]), int(F["iy"][k])): k for k in range(F["n"])}

    def block(start, size):
        c0 = next(k for k in range(start, F["n"], 211) if all(
            (int(F["ix"][k]) + dx, int(F["iy"][k]) + dy) in at and at[(int(F["ix"][k]) + dx, int(F["iy"][k]) + dy)] not in masked
            for dx in range(size) for dy in range(size)))
        return sorted({at[(int(F["ix"][c0]) + dx, int(F["iy"][c0]) + dy)] for dx in range(size) for dy in range(size)})
    blocked = block(1000, 4)
    tops = [c for c in block(F["n"] // 2, 6) if c not in set(blocked)]
    md = Path(tmp) / "modes.json"
    md.write_text(json.dumps(dict(schema="bna-modes-v1", floor=fsha, groups=["bombzone", "hq"],
                                  gametypes=[["war", 0], ["sd", 1], ["koth", 2], ["dom", 0]],
                                  blocked_by=[[c, 1] for c in blocked], needs=[[c, 2] for c in tops])))
    d5 = build(str(floor), lm, version=5, mask=str(mp), modes=str(md))
    g5 = read(d5, str(floor), mask=str(mp), modes=str(md))
    assert g5["version"] == 5 and g5["groups"] == ["bombzone", "hq"] and g5["active0"] == ["war", "dom"], g5
    assert g5["needs_areas"] > 0 and g5["blocked_areas"] > 0, g5
    assert g5["bake_id"] not in prior_ids, "the v5 bake id collides"
    h5 = HEADER5.unpack_from(d5)
    assert h5[7 + 3] > 0, "the v5 file has no link to corrupt"
    off = HEADER5.size + 4
    A = [AREA5.unpack_from(d5, off + i * AREA5.size) for i in range(h5[7])]
    lpos = off + sum(c * s for c, s in zip(h5[7:10], (AREA5.size, VERT.size, PORTAL.size)))
    L5 = [LINK5.unpack_from(d5, lpos + i * LINK5.size) for i in range(h5[10])]
    for L in L5:
        f = link_fields(L, 5)
        assert f["vexit"] == (f["vmin"], f["vmax"]) and f["reason"] == 0 and f["wait_ms"] == f["wait_up_ms"] == 0, f
    # with no sidecar: no groups, no gametypes, every mask 0, and it reads back
    g50 = read(build(str(floor), lm, version=5, mask=str(mp)), str(floor), mask=str(mp))
    assert g50["counts"]["groups"] == 0 and g50["needs_areas"] == g50["blocked_areas"] == 0, g50
    # the v4 subset: the needs-0 areas with their v5 ids, the tops' cells NO_AREA; refused when they are not named
    s4, drop_cells, dropped = subset_v4(d5)
    gs = read(s4, str(floor), mask=str(mp), dropped=drop_cells)
    live_tops = sorted(c for c in tops if c not in masked and not polyareas.cleared(F, list(masked))[c])
    assert drop_cells == live_tops and gs["version"] == 4 and gs["counts"]["areas"] == h5[7] - g5["needs_areas"], (len(drop_cells), len(live_tops), gs)
    h4 = HEADER.unpack_from(s4)
    assert all(AREA.unpack_from(s4, HEADER.size + 4 + i * AREA.size) == A[i][:11] for i in range(h4[7])), "subset ids moved"
    try:
        read(s4, str(floor), mask=str(mp))
        raise AssertionError("accepted: a v4 subset read back without its dropped cells")
    except ValueError as exc:
        assert "not the floor's cleared cells" in str(exc), exc
    kb = next(i for i, a in enumerate(A) if a[11])
    # the area link 0's first member stands in (for the cover mutant: give that area a mask the link lacks)
    mpos = lpos + h5[10] * LINK5.size
    m0 = MEMBER.unpack_from(d5, mpos + link_fields(L5[0], 5)["first"] * MEMBER.size)
    a0 = CELL.unpack_from(d5, mpos + h5[11] * MEMBER.size + m0[0] * CELL.size)[3]
    assert a0 != NO_AREA and A[a0][11] == 0 and link_fields(L5[0], 5)["blocked_by"] == 0, "the cover mutant's setup"
    G, GT = 6, 7

    def gname(i, raw):
        def fn(t):
            return t[:i * GROUP5.size] + GROUP5.pack(raw) + t[(i + 1) * GROUP5.size:]
        return fn
    cases = [
        ("version 6", lambda: read(_retable(d5, version=6)), "this reader reads versions"),
        ("area flags bit 5", lambda: read(_retable(d5, table=0, fn=_row_mut(AREA5, 0, 4, 32))), "flags bits set that version 5"),
        ("an area mask bit past the groups", lambda: read(_retable(d5, table=0, fn=_row_mut(AREA5, 0, 11, 4))), "a mask bit past the groups"),
        ("a needs area before a needs-0 area", lambda: read(_retable(d5, table=0, fn=_row_mut(AREA5, 0, 12, 2))), "needs-0 areas come first"),
        ("link flags bit 6", lambda: read(_retable(d5, table=3, fn=_row_mut(LINK5, 0, 23, 64))), "flags bits 6-7"),
        ("an up landing without the slowdown", lambda: read(_retable(d5, table=3, fn=_row_mut(LINK5, 0, 23, LINK_UP_LANDING))), "without the slowdown"),
        ("a reason without rest-only", lambda: read(_retable(d5, table=3, fn=_row_mut(LINK5, 0, 24, 1))), "rest-only bit and its reason disagree"),
        ("rest-only without a reason", lambda: read(_retable(d5, table=3, fn=_row_mut(LINK5, 0, 23, LINK_REST_ONLY))), "rest-only bit and its reason disagree"),
        ("reason 4", lambda: read(_retable(d5, table=3, fn=_compose(_row_mut(LINK5, 0, 23, LINK_REST_ONLY), _row_mut(LINK5, 0, 24, 4)))), "is none of 1-3"),
        ("an exit speed over 400", lambda: read(_retable(d5, table=3, fn=_row_mut(LINK5, 0, 34, 401.0))), "exit speed range"),
        ("a negative exit speed", lambda: read(_retable(d5, table=3, fn=_row_mut(LINK5, 0, 33, -1.0))), "exit speed range"),
        ("vexit_min over vexit_max", lambda: read(_retable(d5, table=3, fn=_compose(_row_mut(LINK5, 0, 33, 200.0), _row_mut(LINK5, 0, 34, 100.0)))), "exit speed range"),
        ("wait_up_ms over wait_ms", lambda: read(_retable(d5, table=3, fn=_row_mut(LINK5, 0, 38, 10))), "wait_up_ms over wait_ms"),
        ("a link mask bit past the groups", lambda: read(_retable(d5, table=3, fn=_row_mut(LINK5, 0, 35, 8))), "a mask bit past the groups"),
        ("17 groups", lambda: read(_retable(d5, table=G, fn=lambda t: t + b"".join(GROUP5.pack(b"g%d" % i) for i in range(15)))), "17 groups"),
        ("a repeated group name", lambda: read(_retable(d5, table=G, fn=gname(1, b"bombzone"))), "a group name repeats"),
        ("an empty group name", lambda: read(_retable(d5, table=G, fn=gname(1, b""))), "not NUL-padded"),
        ("a group name not NUL-padded", lambda: read(_retable(d5, table=G, fn=gname(1, b"hq\0x"))), "not NUL-padded"),
        ("a gametype mask past the groups", lambda: read(_retable(d5, table=GT, fn=_row_mut(GAMETYPE5, 1, 1, 4))), "names a group the file does not have"),
        ("a repeated gametype name", lambda: read(_retable(d5, table=GT, fn=_row_mut(GAMETYPE5, 1, 0, b"war"))), "a gametype name repeats"),
        ("a gametype's reserved field", lambda: read(_retable(d5, table=GT, fn=_row_mut(GAMETYPE5, 0, 2, 1))), "reserved field"),
        ("an area's masks not its cells'", lambda: read(_retable(d5, table=0, fn=_row_mut(AREA5, kb, 11, 0)), str(floor), mask=str(mp), modes=str(md)),
         "masks are not its cells'"),
        ("a link whose masks do not cover its member's area", lambda: read(_retable(d5, table=0, fn=_row_mut(AREA5, a0, 11, 1))),
         "do not cover a member's area"),
    ]
    for what, fn, words in cases:
        try:
            fn()
        except ValueError as exc:
            assert words in str(exc), f"{what}: refused by another check: {exc}"
            continue
        raise AssertionError(f"accepted: {what}")
    # the known-good forms (each must NOT over-fire): rest-only with each reason, slowdown alone, slowdown with an up landing,
    # equal waits, an exit window at 400
    for name, fn in (("rest-only reason 1", _compose(_row_mut(LINK5, 0, 23, LINK_REST_ONLY), _row_mut(LINK5, 0, 24, 1))),
                     ("rest-only reason 3", _compose(_row_mut(LINK5, 0, 23, LINK_REST_ONLY), _row_mut(LINK5, 0, 24, 3))),
                     ("slowdown", _row_mut(LINK5, 0, 23, LINK_SLOWDOWN)),
                     ("slowdown with an up landing", _row_mut(LINK5, 0, 23, LINK_SLOWDOWN | LINK_UP_LANDING)),
                     ("waits 1967 and 1367", _compose(_row_mut(LINK5, 0, 37, 1967), _row_mut(LINK5, 0, 38, 1367))),
                     ("no wait suffices", _compose(_row_mut(LINK5, 0, 37, WAIT_NONE), _row_mut(LINK5, 0, 38, WAIT_NONE))),
                     ("an exit window 0..400", _compose(_row_mut(LINK5, 0, 33, 0.0), _row_mut(LINK5, 0, 34, 400.0)))):
        try:
            read(_retable(d5, table=3, fn=fn))
        except ValueError as exc:
            raise AssertionError(f"refused a good form, {name}: {exc}")
    # the policy table, on values worked by hand (physics.py): hop 202 (2776.125 -> 2820.125, from rest), a walk-off drop,
    # a ladder, a level flight
    import physics
    pf, pr, v0, v1, w, wu, ev = link_policy_v5(6, 0.0, 60.0, 2776.125, 2820.125)
    assert pf == LINK_SLOWDOWN | LINK_UP_LANDING | LINK_REST_ONLY and pr == 1 and (v0, v1) == (0.0, 30.0), (pf, pr, v0, v1)
    assert w == physics.rejump_wait(44.0, up=False) and wu == physics.rejump_wait(44.0, up=True) and 0 < wu <= w, (w, wu)
    assert link_policy_v5(1, 0.0, 190.0, 100.0, 70.0)[:7][:6] == (0, 0, 0.0, 190.0, 0, 0)
    assert link_policy_v5(4, 0.0, 60.0, 0.0, 200.0)[:2] == (LINK_REST_ONLY, 3)
    ff, fr, f0, f1, fw, fwu, _ = link_policy_v5(7, 170.0, 200.0, 100.0, 100.0)
    assert ff == LINK_SLOWDOWN and fr == 0 and abs(f0 - 170 * physics.LAND_CUT) < 1e-9 and abs(f1 - 200 * physics.LAND_CUT) < 1e-9
    assert fwu <= fw and fw > 0, (fw, fwu)
    # mantles split at 0x4179b0's 60 u (polygon 11-10): 559 (2824.125 -> 2912.125, 88 u) needs a jump of 28 u and bits 4|5;
    # a 40 u mantle climbs from the ground (no wait, no bits 4|5); a running catch a full jump with bits 4|5
    mf, mr, _a, _b, mw, mwu, mev = link_policy_v5(3, 0.0, 60.0, 2824.125, 2912.125)
    assert mf == LINK_REST_ONLY | LINK_SLOWDOWN | LINK_UP_LANDING and mr == 1 and mwu <= mw == physics.rejump_wait(28.0), (mf, mr, mw)
    sf, _sr, _a, _b, sw, swu, _e = link_policy_v5(3, 0.0, 60.0, 0.0, 40.0)
    assert sf == LINK_REST_ONLY and sw == swu == 0, (sf, sw, swu)
    cf, cr, c0, c1, cw, cwu, _e = link_policy_v5(5, 170.0, 295.0, 0.0, 100.0)
    assert cf == LINK_SLOWDOWN | LINK_UP_LANDING and cr == 0 and (c0, c1) == (0.0, 0.0) and cw == physics.rejump_wait(physics.APEX - 0.5)
    # the arc sweep: a box between takeoff and landing blocks; a body landing ON a box's top it needs does not; a box
    # beside the path does not
    box = [(1, np.array([40.0, -20.0, 0.0]), np.array([60.0, 20.0, 40.0]))]
    assert arc_blocked((0, 0, 0), (100, 0, 0), 1, box) == 1
    assert arc_blocked((0, 0, 40), (50, 0, 40), 6, box, skip_bits=1) == 0
    assert arc_blocked((0, 0, 40), (50, 0, 40), 6, box) == 0          # standing on its top at z 40: strict overlap
    assert arc_blocked((0, 100, 0), (100, 100, 0), 1, box) == 0
    hop202 = (physics.rejump_wait(44.0, up=False), physics.rejump_wait(44.0, up=True))
    return g5, gs, len(cases), dropped, hop202


def selftest_cellless(data, floor):
    """G1-D (the owner 11-19 23:00 via spec; polygon's design-g1d.md), both ways, on a built file: the smallest area
    that a portal joins to a neighbour hands its cells to that neighbour and becomes CELL-LESS (ncells 0, the REP_NONE
    sentinel): read, with the floor, ACCEPTS it. Refused: the cell-less area with a real representative cell, and an
    area holding cells with the sentinel."""
    v = struct.unpack_from("<I", data, 4)[0]
    HS, AS = header_struct(v), area_struct(v)
    h = HS.unpack_from(data)
    nt = 8 if v >= 5 else 6
    pos, tabs = HS.size + 4, []
    for cnt, size in zip(h[7:7 + nt], [AS.size, VERT.size, PORTAL.size, link_struct(v).size, MEMBER.size, CELL.size,
                                       GROUP5.size, GAMETYPE5.size][:nt]):
        tabs.append(bytes(data[pos:pos + cnt * size])); pos += cnt * size
    areas = [AS.unpack_from(tabs[0], i * AS.size) for i in range(h[7])]
    nbr = {}
    for i in range(h[9]):
        p = PORTAL.unpack_from(tabs[2], i * PORTAL.size)
        if areas[p[0]][0] == areas[p[1]][0]:          # the same file-region, so link members keep theirs
            nbr.setdefault(p[0], p[1])
    k = min(nbr, key=lambda a: (areas[a][10], a))
    j = nbr[k]
    n = areas[k][10]
    cells_ = bytearray(tabs[5])
    for i in range(h[12]):
        if struct.unpack_from("<I", cells_, i * CELL.size + 12)[0] == k:
            struct.pack_into("<I", cells_, i * CELL.size + 12, j)

    def made(rep_k, cells_k, keep_cells=False):
        def fn(t):
            b = bytearray(t)
            rk, rj = list(AS.unpack_from(t, k * AS.size)), list(AS.unpack_from(t, j * AS.size))
            rk[5], rk[10] = rep_k, cells_k
            if not keep_cells:
                rj[10] += n
            AS.pack_into(b, k * AS.size, *rk)
            AS.pack_into(b, j * AS.size, *rj)
            return bytes(b)
        d1 = _retable(data, table=0, fn=fn)
        return d1 if keep_cells else _retable(d1, table=5, fn=lambda _t: bytes(cells_))
    good = made(REP_NONE, 0)
    got = read(good, str(floor))
    assert got["counts"]["areas"] == h[7], "the cell-less file read with another area count"
    bad = []
    for what, d_, word in (("a cell-less area with a real representative cell", made(areas[j][5], 0),
                            "not the sentinel"),
                           ("an area holding cells with the sentinel", made(REP_NONE, n, keep_cells=True), "out of range")):
        try:
            read(d_, str(floor))
        except ValueError as e:
            assert word in str(e), (what, str(e))
        else:
            bad.append(what)
    assert not bad, f"not refused: {bad}"
    return (f"areafile G1-D: area {k} ({n} cells) made cell-less beside area {j}: read with the floor ACCEPTS it; a real "
            f"rep on it and the sentinel on an area with cells both REFUSED")


def selftest_centre_gate():
    """spec, both ways: Highrise's wallfit sliver (area 2532: 3 vertices, cells (-299, 1112) and (-298, 1112),
    centres 3 u and more outside) holds none of its centres and is refused; a cell square holding its centre is not."""
    sliver = shapely.geometry.Polygon([(-2392.0, 8892.63), (-2399.19, 8896.0), (-2396.0, 8892.0)])
    xs, ys = np.array([-2392.0, -2384.0]), np.array([8896.0, 8896.0])
    assert centres_inside(sliver, xs, ys) == [], "the sliver holds a centre"
    try:
        refuse_areas_without_centre([(2532, 3, [(-299, 1112), (-298, 1112)],
                                      round(min(sliver.distance(shapely.geometry.Point(x, y)) for x, y in zip(xs, ys)), 3))])
    except ValueError as e:
        assert "2532" in str(e)
    else:
        raise AssertionError("an area holding none of its centres was not refused")
    square = shapely.geometry.box(-2396.0, 8892.0, -2388.0, 8900.0)
    assert centres_inside(square, xs, ys) == [0], "the square does not hold its own centre"
    refuse_areas_without_centre([])
    print("areafile centre gate: a sliver holding none of its cells' centres refused (area named); a square holding its "
          "centre kept")


def selftest():
    import tempfile
    import os
    env_floor = os.environ.get("BWR_TEST_RUST_NAV")
    floor = Path(env_floor if env_floor else "mp_rust.nav")
    if not floor.is_file():
        if env_floor:
            raise FileNotFoundError(f"BWR_TEST_RUST_NAV not found: {floor}")
        print(f"areafile selftest: real-floor test skipped (set BWR_TEST_RUST_NAV to a .nav file or place {floor} in CWD)")
        return
    with tempfile.TemporaryDirectory() as tmp:
        lj_json = Path(tmp) / "links.json"
        _selftest_floor_links(floor, lj_json)
        data = build(str(floor), str(lj_json))
        got = read(data, str(floor))
        assert got["counts"]["cells"] > 0 and got["counts"]["links"] > 0 and got["counts"]["portals"] > 0, got
        print(selftest_cellless(data, floor))
        bad = []
        for what, mut in (("a flipped cell byte", lambda d: d[:-3] + bytes([d[-3] ^ 1]) + d[-2:]),
                          ("a flipped header byte", lambda d: d[:70] + bytes([d[70] ^ 1]) + d[71:]),
                          ("a cut table", lambda d: d[:-8]),
                          ("a version-1 header", lambda d: d[:4] + struct.pack("<I", 1) + d[8:])):
            try:
                read(mut(data), str(floor)); bad.append(what)
            except ValueError:
                pass
        assert not bad, f"accepted: {bad}"
        # Retired 'rect' and unknown builders MUST fail closed (WS-A.2)!
        for bad_b in ("rect", "unknown_builder"):
            try:
                build(str(floor), str(lj_json), builder=bad_b)
                raise AssertionError(f"accepted retired/unknown builder={bad_b!r}")
            except ValueError:
                pass
        # Default builder MUST be 'shared', and 'convex' stays distinct & readable
        cgot = read(build(str(floor), str(lj_json), builder="convex"), str(floor))
        sgot = read(build(str(floor), str(lj_json), builder="shared"), str(floor))
        for k in (cgot, sgot):
            assert k["counts"]["areas"] > 0 and k["counts"]["portals"] > 0 and k["counts"]["cells"] == got["counts"]["cells"], k
        assert got["bake_id"] == sgot["bake_id"], ("default builder must be shared", got["bake_id"], sgot["bake_id"])
        assert cgot["bake_id"] != sgot["bake_id"], "convex and shared builders share a bake id"
        # the stance split (spec): a made sidecar with an 8 x 8 block of prone (3) cells, the rest stand (1):
        # every area holds one class and is labelled by it (the block's cells in prone areas, every other cell in a
        # stand one), its own bake id; a sidecar of another floor, and one a cell short, are refused
        Fs = polyareas.load(str(floor))
        at_s = {(int(Fs["ix"][k]), int(Fs["iy"][k])): k for k in range(Fs["n"])}
        s0 = next(k for k in range(0, Fs["n"], 397) if all((int(Fs["ix"][k]) + dx, int(Fs["iy"][k]) + dy) in at_s
                                                           for dx in range(8) for dy in range(8)))
        blk = {at_s[(int(Fs["ix"][s0]) + dx, int(Fs["iy"][s0]) + dy)] for dx in range(8) for dy in range(8)}
        cls_s = [3 if k in blk else 1 for k in range(Fs["n"])]
        fsha = hashlib.sha256(floor.read_bytes()).hexdigest()
        sp_ = Path(tmp) / "stance.json"
        sp_.write_text(json.dumps({"schema": "n1d-cell-stance-v1", "floor": fsha, "class": cls_s}))
        ds = build(str(floor), str(lj_json), builder="shared", stance=str(sp_))
        gs_ = read(ds, str(floor))
        v_ = struct.unpack_from("<I", ds, 4)[0]          # 2: the cells table is the file's last
        Hs_, As_ = header_struct(v_), area_struct(v_)
        h_ = Hs_.unpack_from(ds)
        alab = [As_.unpack_from(ds, Hs_.size + 4 + i * As_.size)[3] for i in range(h_[7])]
        assert gs_["bake_id"] not in (sgot["bake_id"],), "the stance split shares the shared builder's bake id"
        cell_area = [CELL.unpack_from(ds, len(ds) - CELL.size * Fs["n"] + CELL.size * k)[3] for k in range(Fs["n"])]
        wrong = [k for k in range(Fs["n"]) if cell_area[k] < len(alab) and alab[cell_area[k]] != cls_s[k]]
        assert v_ == 2 and not wrong and 3 in alab and 1 in alab, ("an area labelled off its cells' class", wrong[:5])
        for what, side in (("another floor", {"schema": "n1d-cell-stance-v1", "floor": "0" * 64, "class": cls_s}),
                           ("a cell short", {"schema": "n1d-cell-stance-v1", "floor": fsha, "class": cls_s[:-1]})):
            sp_.write_text(json.dumps(side))
            try:
                build(str(floor), str(lj_json), builder="shared", stance=str(sp_))
                raise AssertionError(f"accepted: a stance sidecar of {what}")
            except ValueError:
                pass
        # the flatness cap (nav 11-09, area-flatness-split): every area within the cap, every cell kept, its own bake id;
        # and a builder that ignores the parts (every cell one part) is refused, so the cap check can fail
        capped = build(str(floor), str(lj_json), dev_cap=4.0)
        kgot = read(capped, str(floor))
        kh = HEADER.unpack_from(capped, 0)
        worst = max(AREA.unpack_from(capped, HEADER.size + 4 + i * AREA.size)[9] for i in range(kh[7]))
        assert worst <= 4.01 and kgot["counts"]["cells"] == got["counts"]["cells"], (worst, kgot["counts"])
        assert kgot["bake_id"] not in (cgot["bake_id"], sgot["bake_id"]), "the cap shares a bake id"
        real = polyareas.flat_parts
        polyareas.flat_parts = lambda F, regions, cap: np.zeros(F["n"], dtype=np.int64)
        try:
            build(str(floor), str(lj_json), dev_cap=4.0)
            refused = False
        except ValueError:
            refused = True
        finally:
            polyareas.flat_parts = real
        assert refused, "a file whose areas break the cap was written: the cap check cannot fail"
        g3, g4, nref = selftest_v34(floor, tmp, (cgot["bake_id"], sgot["bake_id"], kgot["bake_id"]))
        g5, gs, nref5, dropped5, hop202 = selftest_v5(floor, tmp, (cgot["bake_id"], sgot["bake_id"],
                                                                   kgot["bake_id"], g3["bake_id"], g4["bake_id"]))
        print(f"areafile selftest: Rust v7 written and read back as version {got['version']} ({got['counts']}); a flipped "
              f"cell byte, a flipped header byte, a cut table and a version-1 header are each refused; the convex "
              f"builders' files read back too: own borders {cgot['counts']['areas']} areas, {cgot['counts']['portals']} "
              f"portals; shared borders {sgot['counts']['areas']} areas, {sgot['counts']['portals']} portals; "
              f"cap 4: {kgot['counts']['areas']} areas, worst dev {worst:.2f}, a part-blind build refused; "
              f"v3 and v4 with a synthetic mask: {g4['no_area']} no-area cells, {g4['counts']['areas']} areas, both read "
              f"back with the floor and the mask, and {nref} loader refusals each fired by its own check; v5 with a "
              f"synthetic mode sidecar: {g5['counts']['areas']} areas ({g5['needs_areas']} need a tag, {g5['blocked_areas']} "
              f"blocked), gametypes at mask 0 {g5['active0']}, read back with its sidecar; its v4 subset {gs['counts']['areas']} "
              f"areas (dropped {dropped5}) read back with its dropped cells named and refused without them; {nref5} v5 "
              f"refusals each fired by its own check, the known-good flag forms accepted, the policy table on hand values "
              f"(hop 202 from rest: wait_ms {hop202[0]}, wait_up_ms {hop202[1]}, by physics.rejump_wait(44.0); mantles split "
              f"at 60 u; the catch a full jump; the arc sweep on a made box)")
        print(selftest_typed_src(floor, tmp))


def selftest_typed_src(floor, tmp):
    """spec, both ways on made typed links over a real floor: a typed member attaches to its src NODE.
    (1) a takeoff 6 u past a floor edge (no cell at the takeoff's address): the old point lookup finds NO cell (the link
    was dropped); src attaches it to its own cell. (2) a short drop whose takeoff lies over a LOWER floor within one step:
    the old lookup picks the lower cell (the wrong area); src attaches the upper. (3) no src: refused and counted.
    (4) a src 5 u off any rest: refused and counted. The old rule is evaluated on the same points, so each case shows the
    change at work, not only the new rule's output."""
    F = polyareas.load(floor)
    clear = polyareas.cleared(F)
    cell = float(F["cell"])
    at = collections.defaultdict(list)
    for k in range(F["n"]):
        if not clear[k]:
            at[(int(F["ix"][k]), int(F["iy"][k]))].append(k)

    def old_lookup(p):
        ks = [k for k in at.get((int(round(p[0] / cell)), int(round(p[1] / cell))), ()) if abs(float(F["z"][k]) - p[2]) <= 18.0]
        return min(ks, key=lambda k: abs(float(F["z"][k]) - p[2])) if ks else None

    def node(k):
        return [float(F["ix"][k]) * cell, float(F["iy"][k]) * cell, float(F["z"][k])]
    edge = drop = None
    for (i, j), ks in sorted(at.items()):
        for k in ks:
            zk = float(F["z"][k])
            nb = [float(F["z"][q]) for q in at.get((i + 1, j), ())]
            if edge is None and not any(abs(zq - zk) <= 18.0 for zq in nb):
                edge = k
            if drop is None and nb and all(zk - 18.0 <= zq <= zk - 2.0 for zq in nb if abs(zq - zk) <= 18.0) and \
                    any(zk - 18.0 <= zq <= zk - 2.0 for zq in nb):
                drop = k
        if edge is not None and drop is not None:
            break
    assert edge is not None and drop is not None, (edge, drop)
    land = node(edge)
    e_take = [node(edge)[0] + 6.0, node(edge)[1], node(edge)[2]]
    d_take = [node(drop)[0] + cell, node(drop)[1], node(drop)[2]]
    assert old_lookup(e_take) is None, "case 1 is no case: the old lookup finds a cell past the edge"
    assert old_lookup(d_take) not in (None, drop), "case 2 is no case: the old lookup does not pick the lower floor"

    def T(rec, src, take):
        return dict(kind=6, record=rec, id=f"made/{rec}", family="native-supported-hop", src=src, takeoff=[take, take],
                    landing=[land, land], vmin=0.0, vmax=60.0, h0=0.0, h1=0.0, flags=2, margin=0.0, runup=0.0,
                    damage=[0, 0], time_s=0.5)
    asset_sha = hashlib.sha256(b"selftest_typed_src made asset").digest()
    off = node(edge)
    off[2] += 5.0
    tl = [T(1, node(edge), e_take), T(2, node(drop), d_take), T(3, None, e_take), T(4, off, e_take)]
    tj = Path(tmp) / "typed-src.json"
    tj.write_text(json.dumps(dict(schema="bna-typed-links-v2", asset_sha256=asset_sha.hex(), links=tl)))
    data = build(floor, None, asset_sha=asset_sha, version=4, typed=str(tj))
    mem = {r: (c, t) for r, c, t in build.typed_members}
    assert mem.get(1, (None,))[0] == edge, ("case 1: the takeoff past the edge did not attach to its src cell", mem)
    assert mem.get(2, (None,))[0] == drop, ("case 2: the short drop did not attach to its upper src cell", mem)
    assert 3 not in mem and 4 not in mem, ("a link with no src or a bad src was written", mem)
    assert build.typed_dropped == {"REFUSED: no src node": 1, "REFUSED: src is no live cell of this floor": 1}, \
        build.typed_dropped
    read(data, floor)
    return (f"areafile typed src: a takeoff past the edge (old lookup: no cell) attaches to its src cell {edge}; a short "
            f"drop over a lower floor (old lookup: cell {old_lookup(d_take)}) attaches to its upper src cell {drop}; no "
            f"src and a src off every rest are refused and counted {build.typed_dropped}: PASS")


def selftest_v1():
    """Fast synthetic end-to-end test of the Navmesh v1 Reset builder (zero saved .nav files needed):
    (1) Upper 45-deg cliff (z=128) dropping one-way onto lower floor (z=0) -> cliff_dz=28 decouples cleanly,
        preserves one_way==1 walk-off portals (zero lost drops), and passes areafile.read (0 impossible portals).
    (2) 14 u two-way riser beside a 36 u one-way drop -> B['part'] prevents false two-way promotion (0 impossible).
    (3) Stance==3 prone strip, 1-cell crouch fringe, and unprotected <8-cell island are cleared; spawn-protected
        <8-cell island is kept; floor links re-attach cleanly onto updated regions."""
    import tempfile
    cell = 8.0
    # Build synthetic cells: (ix, iy, z, stance)
    specs = []
    # Lower floor slab: i in 0..9, j in 0..9 where j <= i (45-deg cliff shadow along diagonal) at z=0
    for i in range(10):
        for j in range(10):
            if j <= i:
                specs.append((i, j, 0.0, 1))
    # Upper diagonal cliff: i in 0..9, j in 0..9 where j > i at z=128 (one-way drop across diagonal!)
    for i in range(10):
        for j in range(10):
            if j > i:
                specs.append((i, j, 128.0, 1))
    # Mid terrace connected to lower floor via 14 u two-way riser along x=10..12, y=0..2 (z=14)
    # and an adjacent higher step at x=13..15, y=0..2 (z=36, one-way drop to lower y=-1..2)
    for i in range(10, 13):
        for j in range(3):
            specs.append((i, j, 14.0, 1))
    for i in range(13, 16):
        for j in range(3):
            specs.append((i, j, 28.0, 1))
    # Prone-only strip along j=-1, i=0..3 (must clear)
    for i in range(4):
        specs.append((i, -1, 0.0, 3))
    # 1-cell crouch wall fringe along j=-1, i=5..7 (must clear)
    for i in range(5, 8):
        specs.append((i, -1, 0.0, 2))
    # Unprotected 4-cell island at i=30..31, j=0..1 (must clear)
    for i in (30, 31):
        for j in (0, 1):
            specs.append((i, j, 0.0, 1))
    # Spawn-protected 4-cell island at i=40..41, j=0..1 (must keep)
    for i in (40, 41):
        for j in (0, 1):
            specs.append((i, j, 0.0, 1))

    n = len(specs)
    at = {(s[0], s[1]): idx for idx, s in enumerate(specs)}
    to = np.full((n, 8), -1, dtype=np.int32)
    code = np.zeros((n, 8), dtype=np.uint8)
    walld = np.zeros((n, 8), dtype=np.uint8)
    for c, (ix_, iy_, z_, st_) in enumerate(specs):
        for d, (dx, dy) in enumerate(DIRS):
            if abs(dx) + abs(dy) != 1:
                continue
            v = at.get((ix_ + dx, iy_ + dy))
            if v is None:
                continue
            zv, stv = specs[v][2], specs[v][3]
            dz = zv - z_
            # Two-way walked if |dz| <= 18, one-way walk-off drop if dz < -18
            if abs(dz) <= 18.0 or dz < -18.0:
                to[c, d] = v
                code[c, d] = WALKED
                walld[c, d] = max(st_, stv)
    # Add a long-jump link from (9, 0) east to protected island (40, 0)
    src_l, dst_l = at[(9, 0)], at[(40, 0)]
    to[src_l, 0] = dst_l
    code[src_l, 0] = WALKED
    walld[src_l, 0] = 1

    # Pack valid BNAV binary (128-byte header + n * 64-byte cells)
    hdr = struct.pack("<4sII5fiIIII64sII4s", b"BNAV", 1, 0, cell, 0.0, 0.0, 0.0, 0.0, 0, n, 0, 0, 0,
                      b"mp_synth_v1".ljust(64, b"\0"), 0, 0, b"\0\0\0\0")
    assert len(hdr) == 128
    cell_st = struct.Struct("<iif8i8B8Bi")
    body = b"".join(cell_st.pack(specs[c][0], specs[c][1], float(specs[c][2]),
                                 *map(int, to[c]), *map(int, code[c]), *map(int, walld[c]), 0)
                    for c in range(n))
    nav_bytes = hdr + body
    fsha = hashlib.sha256(nav_bytes).hexdigest()

    with tempfile.TemporaryDirectory() as tmp:
        tp = Path(tmp)
        nav_p = tp / "synth.nav"
        nav_p.write_bytes(nav_bytes)
        st_p = tp / "synth.stance.json"
        st_p.write_text(json.dumps({"schema": "n1d-cell-stance-v1", "floor": fsha,
                                    "class": [s[3] for s in specs]}), encoding="utf-8")
        anc_p = tp / "anchors.json"
        anc_p.write_text(json.dumps([[40 * cell, 0.0, 0.0]]), encoding="utf-8")
        lnk_p = tp / "links.json"
        lnk_p.write_text(json.dumps({"floor": str(nav_p), "links": [
            {"kind": "drop", "d": 0, "from_region": 99, "to_region": 88, "heading": 0.0,
             "takeoff": [[9 * cell + 4.0, 0.0, 0.0], [9 * cell + 4.0, 0.0, 0.0]],
             "landing": [[40 * cell, 0.0, 0.0], [40 * cell, 0.0, 0.0]],
             "speed": [0.0, 190.0], "damage": [0, 0], "members": [[src_l, 0], [at[(0, -1)], 2]]},
        ]}), encoding="utf-8")

        data = build(str(nav_p), str(lnk_p), version=3, stance=str(st_p), v1=True, anchors=str(anc_p))
        mask_p = tp / "synth.mask.json"
        mask_p.write_text(json.dumps({"floor": fsha, "cells": build.v1_extra_clear}), encoding="utf-8")
        info = read(data, str(nav_p), mask=str(mask_p))
        assert info["impossible_portals"] == 0, info
        # Verify one_way==1 walk-off portals off the 128 u cliff survived decoupling!
        h3 = header_struct(3).unpack_from(data)
        pos = header_struct(3).size + 4 + h3[7] * area_struct(3).size + h3[8] * VERT.size
        portals = [PORTAL.unpack_from(data, pos + i * PORTAL.size) for i in range(h3[9])]
        one_way = [p for p in portals if p[8] == 1]
        assert len(one_way) >= 1, f"expected >= 1 one_way cliff drop portal, got {len(one_way)}"
        # Verify cells table: prone/crouch-fringe/unprotected island cleared, protected island kept
        cpos = len(data) - n * CELL.size
        ca = [CELL.unpack_from(data, cpos + c * CELL.size)[3] for c in range(n)]
        assert all(ca[at[(i, -1)]] == NO_AREA for i in range(4)), "prone strip must be cleared"
        assert all(ca[at[(i, -1)]] == NO_AREA for i in range(5, 8)), "1-cell crouch fringe must be cleared"
        assert all(ca[at[(i, j)]] == NO_AREA for i in (30, 31) for j in (0, 1)), "unprotected island must be cleared"
        assert all(ca[at[(i, j)]] != NO_AREA for i in (40, 41) for j in (0, 1)), "spawn-protected island must be kept"
        assert info["counts"]["links"] == 1 and info["counts"]["members"] == 1, info["counts"]
        # Stage M1 (source=2 Tier A launch envelopes without .blg1 asset): KG + KB both ways
        src2_p = tp / "tier_a_src2.json"
        src2_p.write_text(json.dumps({
            "schema": "bna-typed-links-v2",
            "floor_sha256": fsha,
            "asset_sha256": "00" * 32,
            "links": [{
                "kind": 6, "source": 2, "record": 0, "piece": 42, "family": "v1-jump",
                "src": [9 * cell, 0.0, 0.0],
                "takeoff": [[9 * cell, 0.0, 0.0], [9 * cell, 8.0, 0.0]],
                "landing": [[40 * cell, 0.0, 0.0], [40 * cell, 8.0, 0.0]],
                "center_land": [40 * cell, 0.0, 0.0],
                "vmin": 160.0, "vmax": 190.0, "h0": 355.0, "h1": 365.0,
                "damage": [0, 0], "flags": 1, "time_s": 0.45, "margin": 5.0, "runup": 40.0,
                "members": [
                    {"src_idx": at[(9, 0)], "land_idx": at[(40, 0)], "takeoff": [9 * cell, 0.0, 0.0], "landing": [40 * cell, 0.0, 0.0]},
                    {"src_idx": at[(9, 1)], "land_idx": at[(40, 1)], "takeoff": [9 * cell, 8.0, 0.0], "landing": [40 * cell, 8.0, 0.0]},
                ],
            }],
        }), encoding="utf-8")
        data_s2 = build(str(nav_p), None, version=4, stance=str(st_p), v1=True, anchors=str(anc_p), typed=str(src2_p))
        info_s2 = read(data_s2, str(nav_p), mask=str(mask_p))
        assert info_s2["impossible_portals"] == 0 and info_s2["counts"]["links"] == 1 and info_s2["counts"]["members"] == 2, info_s2
        # Verify unpacked LINK4 carries source=2, piece=42, h0=355, h1=365, runup=40, record=0
        h4 = header_struct(4).unpack_from(data_s2)
        lpos = header_struct(4).size + 4 + h4[7] * area_struct(4).size + h4[8] * VERT.size + h4[9] * PORTAL.size
        lf = link_fields(LINK4.unpack_from(data_s2, lpos), 4)
        assert (lf["source"] == 2 and lf["piece"] == 42 and lf["record"] == 0
                and lf["h0"] == 355.0 and lf["h1"] == 365.0 and lf["runup"] == 40.0), lf
        # KB #0: out-of-range uint16 piece must be REFUSED
        bad_piece_p = tp / "bad_piece.json"
        bad_piece_d = json.loads(src2_p.read_text(encoding="utf-8"))
        bad_piece_d["links"][0]["piece"] = 70000
        bad_piece_p.write_text(json.dumps(bad_piece_d), encoding="utf-8")
        try:
            build(str(nav_p), None, version=4, stance=str(st_p), v1=True, anchors=str(anc_p), typed=str(bad_piece_p))
            raise AssertionError("accepted out-of-range piece=70000")
        except ValueError as exc:
            assert "piece" in str(exc), exc
        # KB #1: source=1 with zero asset_sha must be REFUSED
        src1_bad = tp / "bad_src1.json"
        src1_bad.write_text(json.dumps({
            "schema": "bna-typed-links-v2", "floor_sha256": fsha, "asset_sha256": "00" * 32,
            "links": [{
                "kind": 6, "source": 1, "record": 0, "src": [9 * cell, 0.0, 0.0],
                "takeoff": [[9 * cell, 0.0, 0.0], [9 * cell, 0.0, 0.0]],
                "landing": [[40 * cell, 0.0, 0.0], [40 * cell, 0.0, 0.0]],
                "vmin": 160.0, "vmax": 190.0, "h0": 0.0, "h1": 10.0,
                "damage": [0, 0], "flags": 1, "time_s": 0.45, "margin": 5.0, "runup": 40.0,
            }],
        }), encoding="utf-8")
        try:
            build(str(nav_p), None, version=4, stance=str(st_p), v1=True, anchors=str(anc_p), typed=str(src1_bad))
            raise AssertionError("accepted source=1 typed link with zero asset sha")
        except ValueError as exc:
            assert "source=1" in str(exc), exc
        # KB #2: source=2 in version 3 must be REFUSED
        try:
            build(str(nav_p), None, version=3, stance=str(st_p), v1=True, anchors=str(anc_p), typed=str(src2_p))
            raise AssertionError("accepted source=2 typed link in version 3")
        except ValueError as exc:
            assert "version 4" in str(exc), exc
        # KB #3: wrapped heading h0 > h1 on source=2 must be REFUSED by read()
        try:
            read(_retable(data_s2, table=3, fn=_row_mut(LINK4, 0, 20, 10.0)))
            raise AssertionError("accepted source=2 link with wrapped h1 < h0")
        except ValueError as exc:
            assert "heading range" in str(exc), exc
        # Auto walld stance derivation under --v1 with stance=None (KG + incoming no-walk-out + KB all-zero walld)
        data_auto = build(str(nav_p), str(lnk_p), version=3, stance=None, v1=True, anchors=str(anc_p))
        mask_auto_p = tp / "synth_auto.mask.json"
        mask_auto_p.write_text(json.dumps({"floor": fsha, "cells": build.v1_extra_clear}), encoding="utf-8")
        info_auto = read(data_auto, str(nav_p), mask=str(mask_auto_p))
        assert info_auto["impossible_portals"] == 0, info_auto
        assert build.v1_filter_stats["dropped_prone"] == 4 and build.v1_filter_stats["dropped_crouch"] == 3, build.v1_filter_stats
        ha = header_struct(3).unpack_from(data_auto)
        a_st = {AREA.unpack_from(data_auto, header_struct(3).size + 4 + i * AREA.size)[3] for i in range(ha[7])}
        assert a_st <= {1, 2} and 0 not in a_st and 3 not in a_st, f"auto walld bad area stances: {a_st}"
        # KG Catch #1a: no_walk_out cell inherits incoming walked edge walld instead of collapsing to 0
        inc_to = np.array([[1, -1, -1, -1, -1, -1, -1, -1],
                           [2, 0, -1, -1, -1, -1, -1, -1],
                           [-1, -1, -1, -1, -1, -1, -1, -1]], dtype=np.int32)
        inc_code = np.array([[WALKED, 0, 0, 0, 0, 0, 0, 0],
                             [WALKED, WALKED, 0, 0, 0, 0, 0, 0],
                             [0, 0, 0, 0, 0, 0, 0, 0]], dtype=np.uint8)
        inc_wd = np.array([[1, 0, 0, 0, 0, 0, 0, 0],
                           [2, 1, 0, 0, 0, 0, 0, 0],
                           [0, 0, 0, 0, 0, 0, 0, 0]], dtype=np.uint8)
        inc_raw = hdr[:128] + b"".join(cell_st.pack(i, 0, 0.0, *map(int, inc_to[i]), *map(int, inc_code[i]),
                                                    *map(int, inc_wd[i]), 0) for i in range(3))
        inc_cls = derive_walld_stance(inc_raw, {"n": 3, "to": inc_to, "code": inc_code})
        assert inc_cls is not None and inc_cls.tolist() == [1, 1, 2], f"incoming walld fallback failed: {inc_cls}"
        # KB Catch #1b: older .nav with all-zero walld returns None (fail-closed, no misclassification)
        zero_body = b"".join(cell_st.pack(specs[c][0], specs[c][1], float(specs[c][2]),
                                          *map(int, to[c]), *map(int, code[c]), *([0] * 8), 0)
                             for c in range(n))
        zero_raw = hdr + zero_body
        zero_p = tp / "synth_zero_walld.nav"
        zero_p.write_bytes(zero_raw)
        assert derive_walld_stance(zero_raw, polyareas.load(str(zero_p))) is None, "all-zero walld must return None"
        data_z = build(str(zero_p), None, version=3, stance=None, v1=True, anchors=str(anc_p))
        assert build.v1_filter_stats["dropped_prone"] == 0 and build.v1_filter_stats["dropped_crouch"] == 0, build.v1_filter_stats
        # KG+KB: asymmetric glass walk suppression + 0-reachability-loss drop slivers
        # Build a synthetic floor with:
        #   - Room A (x=0..2, y=0..2, z=0) & Room B (x=3..5, y=0..2, z=0): joined at x=2<->3 by code=5 (GLASS) A->B
        #     and reverse code=1 (WALKED) B->A on y=1,2 (asymmetric glass!), plus open gap code=1 both ways on y=0.
        #   - Banister ledge C (x=0..1, y=3, z=36): 1-way drop (-36u) South into Room A (wide 16u on x=0..1) AND
        #     1-way sliver drop (-36u, w<=8u) East to Room B's top cell (2,3)->(3,3) (redundant -> MUST DROP).
        #   - Solo ledge D (x=4..5, y=4, z=36): ONLY 1-way sliver drop (-36u, w=0u) South to (4,2) (bridge -> MUST KEEP).
        sp_g = []
        for x_ in range(6):
            for y_ in range(3):
                sp_g.append((x_, y_, 0.0))
        sp_g += [(0, -1, 36.0), (1, -1, 36.0), (2, -1, 36.0), (4, 4, 36.0), (5, 4, 36.0), (4, 3, 0.0)]
        at_g = {(x_, y_): i for i, (x_, y_, _z) in enumerate(sp_g)}
        ng = len(sp_g)
        tog = np.full((ng, 8), -1, dtype=np.int32)
        cdg = np.full((ng, 8), 2, dtype=np.uint8)
        wdg = np.zeros((ng, 8), dtype=np.uint8)
        def _link_g(a_, b_, c_=WALKED, w_=1):
            dx_, dy_ = sp_g[b_][0] - sp_g[a_][0], sp_g[b_][1] - sp_g[a_][1]
            dd_ = DIRS.index((dx_, dy_))
            tog[a_, dd_] = b_; cdg[a_, dd_] = c_; wdg[a_, dd_] = w_
        # Two-way walked inside Room A (x=0..2,y=0..2), Room B (x=3..5,y=0..2), C (y=-1,x=0..2), D (y=4,x=4..5)
        for u_ in range(ng):
            ux, uy, uz = sp_g[u_]
            for d_, (dx_, dy_) in enumerate(DIRS):
                v_ = at_g.get((ux + dx_, uy + dy_))
                if v_ is None or abs(sp_g[v_][2] - uz) > 1.0:
                    continue
                if {ux, ux + dx_} == {2, 3} and (uy >= 1 or uy + dy_ >= 1):
                    continue
                if (ux, uy) == (4, 3) or (ux + dx_, uy + dy_) == (4, 3):
                    if {uy, uy + dy_} == {2, 3} and ux == 4 and ux + dx_ == 4:
                        _link_g(u_, v_)
                    continue
                _link_g(u_, v_)
        # Asymmetric glass on y=1,2 between x=2 and x=3: 2->3 is cardinal GLASS(5),
        # while reverse 3->2 has BOTH cardinal WALKED(1) AND diagonal WALKED(1) leaks across the pane!
        # Open floor gap sits at y=0 ((2,0)<->(3,0)).
        for y_ in (1, 2):
            _link_g(at_g[(2, y_)], at_g[(3, y_)], c_=5, w_=7)
            _link_g(at_g[(3, y_)], at_g[(2, y_)], c_=WALKED, w_=1)
        _link_g(at_g[(3, 2)], at_g[(2, 1)], c_=WALKED, w_=1)
        _link_g(at_g[(3, 1)], at_g[(2, 2)], c_=WALKED, w_=1)
        _link_g(at_g[(3, 1)], at_g[(2, 0)], c_=WALKED, w_=1)
        # C (y=-1, z=36) drops wide North into Room A (x=0,1,2 -> y=0) AND redundant sliver (2,-1)->(3,0) into Room B
        for x_ in (0, 1, 2):
            _link_g(at_g[(x_, -1)], at_g[(x_, 0)], c_=WALKED, w_=1)
        _link_g(at_g[(2, -1)], at_g[(3, 0)], c_=WALKED, w_=1)
        # D (z=36) ONLY drops via single sliver (4,4)->(4,3) (bridge!)
        _link_g(at_g[(4, 4)], at_g[(4, 3)], c_=WALKED, w_=1)
        body_g = b"".join(cell_st.pack(sp_g[c][0], sp_g[c][1], float(sp_g[c][2]),
                                       *map(int, tog[c]), *map(int, cdg[c]), *map(int, wdg[c]), 0) for c in range(ng))
        hdr_g = struct.pack("<4sII5fiIIII64sII4s", b"BNAV", 2, 1, cell, 18.0, 48.0, 1.0, 512.0, 0, ng, 0, 0,
                            fnv1a(body_g), b"synth_sliver".ljust(64, b"\0"), 0, 2166136261, b"\0\0\0\0")
        nav_g = tp / "synth_sliver.nav"
        nav_g.write_bytes(hdr_g + body_g)
        anc_g = tp / "anc_g.json"
        anc_g.write_text(json.dumps([[0.0, 0.0, 0.0], [40.0, 0.0, 0.0], [0.0, -8.0, 36.0], [32.0, 32.0, 36.0]]), encoding="utf-8")
        data_g = build(str(nav_g), None, version=3, stance=None, v1=True, anchors=str(anc_g))
        assert build.v1_glass_walk_suppressed == 5, (
            f"expected 5 (2 cardinal + 3 diagonal) asym glass joins suppressed, got {build.v1_glass_walk_suppressed}")
        assert build.v1_sliver_dropped >= 1, f"expected redundant sliver (2,-1)->(3,0) dropped, got {build.v1_sliver_dropped}"
        # Verify solo bridge D->(4,3) was KEPT AND open gap (2,0)<->(3,0) survived without extending into glass y=1..2
        hg = header_struct(3).unpack_from(data_g)
        p_off = header_struct(3).size + 4 + hg[7] * AREA.size + hg[8] * VERT.size
        ps_g = [PORTAL.unpack_from(data_g, p_off + i * PORTAL.size) for i in range(hg[9])]
        c_off = p_off + hg[9] * PORTAL.size + hg[10] * LINK.size + hg[11] * MEMBER.size
        ca_g = [CELL.unpack_from(data_g, c_off + i * CELL.size)[3] for i in range(ng)]
        a_D = ca_g[at_g[(4, 4)]]
        a_43 = ca_g[at_g[(4, 3)]]
        assert any(pr[0] == a_D and pr[1] == a_43 for pr in ps_g), "solo bridge drop D->(4,3) must be KEPT"
        a_A0, a_B0 = ca_g[at_g[(2, 0)]], ca_g[at_g[(3, 0)]]
        ba_portals = [pr for pr in ps_g if pr[0] == a_B0 and pr[1] == a_A0]
        assert ba_portals, "open floor gap (3,0)->(2,0) next to glass must survive"
        assert max(max(pr[3], pr[6]) for pr in ba_portals) <= cell * 0.5 + 1e-3, (
            f"B->A portal leaked into glass row y>=1: {ba_portals}")
        # Guard R6 (pre-bake external overhang clear_cells & mask union under v1=True):
        # Clear cell (0,0) (even though an anchor sits right on it!) via clear_cells AND via mask JSON;
        # verify it stays NO_AREA (never re-protected), v1_extra_clear holds the full union, and read() passes!
        ov_cell = at[(0, 0)]
        anc_ov = tp / "anchors_ov.json"
        anc_ov.write_text(json.dumps([[0.0, 0.0, 0.0], [40 * cell, 0.0, 0.0]]), encoding="utf-8")
        data_ov = build(str(nav_p), None, version=3, stance=str(st_p), v1=True, anchors=str(anc_ov),
                        clear_cells=[ov_cell])
        assert ov_cell in build.v1_extra_clear, f"external clear_cells {ov_cell} missing from v1_extra_clear"
        assert at[(0, -1)] in build.v1_extra_clear, "polyfilter prone clear must union with external clear_cells"
        ov_mask_out = tp / "synth_ov_union.mask.json"
        ov_mask_out.write_text(json.dumps({"floor": fsha, "cells": build.v1_extra_clear}), encoding="utf-8")
        info_ov = read(data_ov, str(nav_p), mask=str(ov_mask_out))
        assert info_ov["impossible_portals"] == 0, info_ov
        ca_ov = [CELL.unpack_from(data_ov, len(data_ov) - n * CELL.size + c * CELL.size)[3] for c in range(n)]
        assert ca_ov[ov_cell] == NO_AREA, "external overhang clear cell must remain NO_AREA even with anchor on it"
        # Same via mask JSON path
        ov_in_mask = tp / "pre_overhang.mask.json"
        ov_in_mask.write_text(json.dumps({"floor": fsha, "cells": [ov_cell]}), encoding="utf-8")
        data_ovm = build(str(nav_p), None, version=3, stance=str(st_p), v1=True, anchors=str(anc_ov),
                         mask=str(ov_in_mask))
        assert build.v1_extra_clear == json.loads(ov_mask_out.read_text())["cells"], (
            "mask= and clear_cells= paths must produce identical v1_extra_clear union")
        assert read(data_ovm, str(nav_p), mask=str(ov_mask_out))["impossible_portals"] == 0
        # KB: out-of-range clear_cells and version=2 clear_cells must be REFUSED
        try:
            build(str(nav_p), None, version=3, v1=True, clear_cells=[999999])
            raise AssertionError("accepted out-of-range clear_cells")
        except ValueError:
            pass
        try:
            build(str(nav_p), None, version=2, clear_cells=[ov_cell])
            raise AssertionError("accepted clear_cells in version 2")
        except ValueError as exc:
            assert "version 3" in str(exc), exc
        print(f"areafile selftest_v1 PASS: {info['counts']}, one_way_portals={len(one_way)}, "
              f"impossible_portals=0, source2_ok=True, auto_walld_ok=True, asym_glass_suppressed={build.v1_glass_walk_suppressed}, "
              f"sliver_dropped={build.v1_sliver_dropped}, overhang_union_ok=True, filter={build.v1_filter_stats}, links={build.v1_link_stats}")


def selftest_strict18():
    """Offline KG/KB unit tests for Workstream B pre-polygonization join filtering & safe strict18 portals."""
    import tempfile
    assert STEP == 32.0, f"legacy STEP must stay 32.0, got {STEP}"

    def _write_synthetic_nav(path, cells_xyz, extra_edges=(), drop_edges=()):
        """Build a valid BNAV v2 floor from [(ix, iy, z), ...] with 8-dir WALKED edges where |dz|<=18 (or overridden)."""
        n = len(cells_xyz)
        at = {(ix, iy): k for k, (ix, iy, _z) in enumerate(cells_xyz)}
        dirs = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
        to = np.full((n, 8), -1, dtype=np.int32)
        code = np.full((n, 8), 2, dtype=np.uint8)
        walld = np.zeros((n, 8), dtype=np.uint8)
        for k, (ix, iy, zk) in enumerate(cells_xyz):
            for d, (dx, dy) in enumerate(dirs):
                v = at.get((ix + dx, iy + dy))
                if v is None:
                    continue
                dz = float(cells_xyz[v][2]) - float(zk)
                if dz <= 18.0 and dz >= -18.0:
                    to[k, d], code[k, d], walld[k, d] = v, WALKED, 1
        for u, d, v in extra_edges:
            to[u, d], code[u, d], walld[u, d] = v, WALKED, 1
        for u, v in drop_edges:
            for d in range(8):
                if to[u, d] == v:
                    to[u, d], code[u, d], walld[u, d] = -1, 2, 0
        head = struct.pack(
            "<4sII5fiIIII64sII4s",
            b"BNAV", 2, 0, 8.0, 18.0, 18.0, 1.0, 64.0, 0, n, 0, 0, 0,
            b"mp_strict18_test".ljust(64, b"\0"), 0, 0, b"\0\0\0\0",
        )
        body = bytearray()
        for k, (ix, iy, zk) in enumerate(cells_xyz):
            body += struct.pack(
                "<iif8i8B8Bi",
                ix, iy, float(zk),
                *[int(x) for x in to[k]],
                *[int(x) for x in code[k]],
                *[int(x) for x in walld[k]],
                0,
            )
        Path(path).write_bytes(head + bytes(body))
        return at

    with tempfile.TemporaryDirectory(prefix="areafile-strict18-") as td:
        tp = Path(td)
        # 1. Internal ridge polygon split (Black Box area 1008 pattern) + >18u upward diagonal + 35u downward walk-off
        # Grid: 8x4 flat/stepped block:
        #   cols 0..3: z = 0.0 (lower terrace)
        #   cols 4..7: z = 16.0 (upper terrace -> dz = +16.0u across x=3->4; two-way in raw floor, forbidden upward!)
        #   cols 8..11: z = 51.0 (35u higher ledge -> one-way WALKED drop 8->7 with dz = -35.0u, plus illegal +21u diag test)
        cells = []
        for y in range(4):
            for x in range(12):
                if x < 4:
                    z = 0.0
                elif x < 8:
                    z = 16.0
                else:
                    z = 51.0
                cells.append((x, y, z))
        # Add one-way 35u walk-off from col 8 -> col 7 (dir 4 = west), PLUS an illegal +22u diagonal edge from (3,0)->(4,1)
        # Wait: let's add a 22u rise at cell (11,3) -> extra cell (12,3) z=73.0 (stranded cell when strict18 cuts upward join!)
        cells.append((12, 3, 73.0))  # idx 48: sits +22u above (11,3)
        at = {(ix, iy): k for k, (ix, iy, _z) in enumerate(cells)}
        extra = []
        for y in range(4):
            extra.append((at[(8, y)], 4, at[(7, y)]))   # 35u downward walk-off (legal one-way!)
        extra.append((at[(11, 3)], 0, at[(12, 3)]))      # illegal +22u upward join (must be cut by strict18)
        nav_p = tp / "ridge.nav"
        _write_synthetic_nav(nav_p, cells, extra_edges=extra)
        fhex = hashlib.sha256(nav_p.read_bytes()).hexdigest()

        # Forbid upward 3->4 joins across the ridge (simulating nhost-failed +16u sloped rock lip)
        forbid = []
        for y in range(4):
            for dy in (-1, 0, 1):
                if 0 <= y + dy < 4:
                    forbid.append([at[(3, y)], at[(4, y + dy)]])
        fj_p = tp / "ridge-forbid-joins.json"
        fj_p.write_text(json.dumps({"schema": "bna-forbid-joins-v1", "floor": fhex, "joins": forbid}), encoding="utf-8")

        bna = build(str(nav_p), None, builder="shared", version=3, v1=True, strict18=True, forbid_joins=str(fj_p))
        assert build.v1_extra_clear is not None
        mask_p = tp / "ridge.mask.json"
        mask_p.write_text(json.dumps({"floor": fhex, "cells": build.v1_extra_clear}), encoding="utf-8")
        info = read(bna, str(nav_p), mask=str(mask_p))
        assert info["impossible_portals"] == 0, info

        # Inspect areas & portals: cols 0..3 and cols 4..7 MUST be in different areas, with one-way 4->3 portal ONLY!
        h = HEADER.unpack_from(bna, 0)
        n_ar, n_vt, n_po, n_lk, n_mb, n_cl = h[7:13]
        off = HEADER.size + 4
        po_off = off + n_ar * AREA.size + n_vt * VERT.size
        cl_off = po_off + n_po * PORTAL.size + n_lk * LINK.size + n_mb * MEMBER.size
        ca = [CELL.unpack_from(bna, cl_off + c * CELL.size)[3] for c in range(n_cl)]
        a_lo = ca[at[(1, 1)]]
        a_mid = ca[at[(5, 1)]]
        a_hi = ca[at[(10, 1)]]
        assert a_lo != NO_AREA and a_mid != NO_AREA and a_hi != NO_AREA
        assert a_lo != a_mid, "forbid_joins failed to split internal ridge polygon (area 1008 pattern)!"
        assert ca[at[(12, 3)]] == NO_AREA, "cell with only >18u upward incoming join should be cleared"
        portals = [PORTAL.unpack_from(bna, po_off + i * PORTAL.size) for i in range(n_po)]
        F_chk = polyareas.load(str(nav_p))
        X_chk, Y_chk, Z_chk = F_chk["ix"] * F_chk["cell"], F_chk["iy"] * F_chk["cell"], F_chk["z"]
        ca_arr = np.array([-1 if v == NO_AREA else v for v in ca], dtype=np.int64)
        assert impossible_portals(portals, ca_arr, X_chk, Y_chk, Z_chk, cell=8.0, step=18.0) == []
        # Downward 4->3 portal (a_mid -> a_lo) must exist as one-way; upward a_lo -> a_mid must NOT exist!
        p_mid_lo = [p for p in portals if p[0] == a_mid and p[1] == a_lo]
        p_lo_mid = [p for p in portals if p[0] == a_lo and p[1] == a_mid]
        assert p_mid_lo and p_mid_lo[0][8] == 1, f"expected one-way downward ridge portal, got {p_mid_lo}"
        assert not p_lo_mid, f"forbidden upward ridge portal leaked: {p_lo_mid}"
        # 35u downward walk-off portal (a_hi -> a_mid) MUST be preserved as one-way, and NO upward a_mid -> a_hi!
        p_hi_mid = [p for p in portals if p[0] == a_hi and p[1] == a_mid]
        p_mid_hi = [p for p in portals if p[0] == a_mid and p[1] == a_hi]
        assert p_hi_mid and p_hi_mid[0][8] == 1, f"35u downward walk-off lost: {p_hi_mid}"
        assert not p_mid_hi, f"35u upward portal leaked: {p_mid_hi}"

        # 2. Synthetic _Crossings pairwise step check: reject +17 / -17 -> +34u opposing-sign stacked chain!
        # Construct mock _Crossings where area 0 (z=0) -> area 2 (z=-17) -> area 1 (z=+17) has step +34u on (2->1)
        from shapely.geometry import box as _sbox
        B_mock = {
            "n": 3, "cell": 8.0,
            "ix": np.array([0, 2, 1], dtype=np.int32),
            "iy": np.array([0, 0, 0], dtype=np.int32),
            "z": np.array([0.0, 17.0, -17.0], dtype=np.float32),
            "to": np.full((3, 8), -1, dtype=np.int32),
            "code": np.full((3, 8), 2, dtype=np.uint8),
            "regions": [[0, 1, 2]],
            "areas": [
                (0, _sbox(-4.0, -4.0, 4.0, 4.0), [0]),
                (0, _sbox(12.0, -4.0, 20.0, 4.0), [1]),
                (0, _sbox(4.0, -4.0, 12.0, 4.0), [2]),
            ],
        }
        # Connect all 3 in one component so _Crossings considers area 2 between area 0 and area 1
        B_mock["to"][0, 0], B_mock["code"][0, 0] = 2, WALKED
        B_mock["to"][2, 4], B_mock["code"][2, 4] = 0, WALKED
        B_mock["to"][2, 0], B_mock["code"][2, 0] = 1, WALKED
        B_mock["to"][1, 4], B_mock["code"][1, 4] = 2, WALKED
        ca_m = np.array([0, 1, 2], dtype=np.int64)
        Xm = B_mock["ix"] * 8.0
        Ym = B_mock["iy"] * 8.0
        cr_strict = _Crossings(B_mock, ca_m, Xm, Ym, strict18=True)
        # Call on join (0 -> 1): direct dz = +17u (valid), but chain 0->2->1 has (2->1) dz = +34u!
        # strict18 MUST reject the 0->2->1 chain and fall back to direct [(0, 1, ...)]!
        res_cr = cr_strict(0, 1)
        assert len(res_cr) == 1 and res_cr[0][0] == 0 and res_cr[0][1] == 1, (
            f"strict18 _Crossings failed to reject +17/-17 stacked chain: {res_cr}"
        )

        # 3. One-way promotion gate test: same-component areas sharing an edge with dz = -22u must NOT promote upward!
        # Build two cells (z=22 and z=0) connected around a 2-step bridge in the same component (22->11->0)
        # so they share a component AND share an edge with a one-way 22u drop!
        cells_p = [
            (0, 0, 22.0), (1, 0, 22.0), (0, 1, 22.0), (1, 1, 22.0),  # upper block
            (2, 0, 0.0),  (3, 0, 0.0),  (2, 1, 0.0),  (3, 1, 0.0),   # lower block (22u drop from col 1 -> col 2)
            (1, 2, 11.0), (2, 2, 11.0),                               # 2-way ramp bridge joining upper & lower in 1 component!
        ]
        at_p = {(ix, iy): k for k, (ix, iy, _z) in enumerate(cells_p)}
        extra_p = [
            (at_p[(1, 0)], 0, at_p[(2, 0)]),  # 22u one-way drop
            (at_p[(1, 1)], 0, at_p[(2, 1)]),  # 22u one-way drop
        ]
        nav_prom = tp / "promo.nav"
        _write_synthetic_nav(nav_prom, cells_p, extra_edges=extra_p)
        bna_pr = build(str(nav_prom), None, builder="shared", version=3, v1=True, strict18=True)
        h_pr = HEADER.unpack_from(bna_pr, 0)
        n_ar2, n_vt2, n_po2, n_lk2, n_mb2, n_cl2 = h_pr[7:13]
        off2 = HEADER.size + 4
        po_off2 = off2 + n_ar2 * AREA.size + n_vt2 * VERT.size
        cl_off2 = po_off2 + n_po2 * PORTAL.size + n_lk2 * LINK.size + n_mb2 * MEMBER.size
        ca2 = [CELL.unpack_from(bna_pr, cl_off2 + c * CELL.size)[3] for c in range(n_cl2)]
        portals2 = [PORTAL.unpack_from(bna_pr, po_off2 + i * PORTAL.size) for i in range(n_po2)]
        F_p2 = polyareas.load(str(nav_prom))
        ca2_arr = np.array([-1 if v == NO_AREA else v for v in ca2], dtype=np.int64)
        assert impossible_portals(portals2, ca2_arr, F_p2["ix"] * 8.0, F_p2["iy"] * 8.0, F_p2["z"], cell=8.0, step=18.0) == []

        # 4. Forbidden uphill <=18u join must NOT be resurrected by two-way promotion (downhill stays one-way)!
        cells_f = [
            (0, 0, 12.0), (1, 0, 12.0), (0, 1, 12.0), (1, 1, 12.0),  # upper rock ledge (z=12)
            (2, 0, 0.0),  (3, 0, 0.0),  (2, 1, 0.0),  (3, 1, 0.0),   # lower floor (z=0; dz=+12u <= 18u!)
            (1, 2, 6.0),  (2, 2, 6.0),                               # 2-way walk-around ramp joining both in 1 component!
        ]
        at_f = {(ix, iy): k for k, (ix, iy, _z) in enumerate(cells_f)}
        nav_fb = tp / "forbid_promo.nav"
        _write_synthetic_nav(nav_fb, cells_f)
        forbid_up = [
            [at_f[(2, 0)], at_f[(1, 0)]],
            [at_f[(2, 0)], at_f[(1, 1)]],
            [at_f[(2, 1)], at_f[(1, 0)]],
            [at_f[(2, 1)], at_f[(1, 1)]],
        ]
        bna_fb = build(str(nav_fb), None, builder="shared", version=3, v1=True, strict18=True, forbid_joins=forbid_up)
        h_fb = HEADER.unpack_from(bna_fb, 0)
        n_ar3, n_vt3, n_po3, n_lk3, n_mb3, n_cl3 = h_fb[7:13]
        off3 = HEADER.size + 4
        po_off3 = off3 + n_ar3 * AREA.size + n_vt3 * VERT.size
        cl_off3 = po_off3 + n_po3 * PORTAL.size + n_lk3 * LINK.size + n_mb3 * MEMBER.size
        ca3 = [CELL.unpack_from(bna_fb, cl_off3 + c * CELL.size)[3] for c in range(n_cl3)]
        po3 = [PORTAL.unpack_from(bna_fb, po_off3 + i * PORTAL.size) for i in range(n_po3)]
        a_hi = ca3[at_f[(1, 0)]]
        a_lo = ca3[at_f[(2, 0)]]
        assert a_hi != a_lo, "forbidden uphill seam must split upper & lower rock areas"
        assert any(p[0] == a_hi and p[1] == a_lo and p[8] == 1 for p in po3), (
            f"downhill (upper->lower) must stay one-way portal: {[(p[0],p[1],p[8]) for p in po3]}"
        )
        assert not any(p[0] == a_lo and p[1] == a_hi for p in po3), (
            f"forbidden uphill (lower->upper) must NOT be resurrected by two-way promotion: {[(p[0],p[1],p[8]) for p in po3]}"
        )

        # 5. Step 1.2 KB (mp_afghan a5123->a5142 pattern): narrow uphill wall with all cardinals forbidden
        #    and ONE surviving corner diagonal MUST NOT resurrect a portal a_lo -> a_hi; ramp a_lo -> a_ramp -> a_hi stays intact!
        cells_d = [
            (0, 0, 12.0), (1, 0, 12.0), (0, 1, 12.0), (1, 1, 12.0), (0, 2, 12.0), (1, 2, 12.0),  # upper wall (z=12)
            (2, 0, 0.0),  (3, 0, 0.0),  (2, 1, 0.0),  (3, 1, 0.0),                                # lower floor (z=0)
            (2, 2, 6.0),  (3, 2, 6.0),                                                            # adjacent walkable ramp (z=6)
        ]
        at_d = {(ix, iy): k for k, (ix, iy, _z) in enumerate(cells_d)}
        nav_dc = tp / "forbid_diag_corner.nav"
        _write_synthetic_nav(nav_dc, cells_d)
        # Forbid all cardinal uphill edges (2,0)->(1,0), (2,1)->(1,1) AND lower diagonals EXCEPT ONE corner diagonal (2,1)->(1,2)!
        forbid_dc = [
            [at_d[(2, 0)], at_d[(1, 0)]],
            [at_d[(2, 1)], at_d[(1, 1)]],
            [at_d[(2, 0)], at_d[(1, 1)]],
            [at_d[(2, 1)], at_d[(1, 0)]],
        ]
        bna_dc = build(str(nav_dc), None, builder="shared", version=3, v1=True, strict18=True, forbid_joins=forbid_dc)
        assert getattr(build, "forbid_diag_suppressed", 0) >= 1, "expected narrow uphill corner-sliver portal suppression"
        h_dc = HEADER.unpack_from(bna_dc, 0)
        n_ar4, n_vt4, n_po4, n_lk4, n_mb4, n_cl4 = h_dc[7:13]
        off4 = HEADER.size + 4
        po_off4 = off4 + n_ar4 * AREA.size + n_vt4 * VERT.size
        cl_off4 = po_off4 + n_po4 * PORTAL.size + n_lk4 * LINK.size + n_mb4 * MEMBER.size
        ca4 = [CELL.unpack_from(bna_dc, cl_off4 + c * CELL.size)[3] for c in range(n_cl4)]
        po4 = [PORTAL.unpack_from(bna_dc, po_off4 + i * PORTAL.size) for i in range(n_po4)]
        a_hi4, a_lo4, a_rmp4 = ca4[at_d[(1, 0)]], ca4[at_d[(2, 0)]], ca4[at_d[(2, 2)]]
        assert not any(p[0] == a_lo4 and p[1] == a_hi4 for p in po4), "single corner diagonal resurrected forbidden wall!"
        assert any(p[0] == a_lo4 and p[1] == a_rmp4 for p in po4) and any(p[0] == a_rmp4 and p[1] == a_hi4 for p in po4), (
            "walkable ramp path a_lo -> a_ramp -> a_hi must stay connected!"
        )
        # Also verify the pipeline.py path where steep_walk_audit already demoted cardinal uphill edges to WALL(2)
        # inside .nav and areafile.build() is called with forbid_joins=None, strict_forbid_twoway=True!
        import steep_walk_audit as _swa
        nav_dc_dem = tp / "diag_corner_demoted.nav"
        nav_dc_dem.write_bytes(nav_dc.read_bytes())
        _swa.demote_nav_forbid_joins(nav_dc_dem, forbid_dc)
        bna_dc2 = build(str(nav_dc_dem), None, builder="shared", version=3, v1=True, strict18=True, strict_forbid_twoway=True)
        assert getattr(build, "forbid_diag_suppressed", 0) >= 1, "expected suppression on already-demoted .nav!"
        h_dc2 = HEADER.unpack_from(bna_dc2, 0)
        n_ar4b, n_vt4b, n_po4b, n_lk4b, n_mb4b, n_cl4b = h_dc2[7:13]
        off4b = HEADER.size + 4
        po_off4b = off4b + n_ar4b * AREA.size + n_vt4b * VERT.size
        cl_off4b = po_off4b + n_po4b * PORTAL.size + n_lk4b * LINK.size + n_mb4b * MEMBER.size
        ca4b = [CELL.unpack_from(bna_dc2, cl_off4b + c * CELL.size)[3] for c in range(n_cl4b)]
        po4b = [PORTAL.unpack_from(bna_dc2, po_off4b + i * PORTAL.size) for i in range(n_po4b)]
        assert not any(p[0] == ca4b[at_d[(2, 0)]] and p[1] == ca4b[at_d[(1, 0)]] for p in po4b), (
            "already-demoted .nav corner diagonal resurrected forbidden wall!"
        )

        # 6. Step 1.2 KG (mp_overwatch a514->a510 Rev 3 guardrail): broad parallel sloped-ramp seam (>=6 uphill
        #    cardinals forbidden, >=5 downhill diagonals surviving across >32u seam) MUST BE PRESERVED!
        cells_ov = []
        for iy in range(7):
            z_lo = float(iy) * 6.0          # ramp A rising N at 6u/cell
            z_hi = z_lo + 10.0              # parallel ramp B +10u higher at same iy (so NE diag to iy-1 is +4u, SE diag to iy-1 is -4u!)
            cells_ov.append((0, iy, z_lo))
            cells_ov.append((1, iy, z_lo))
            cells_ov.append((2, iy, z_hi))
            cells_ov.append((3, iy, z_hi))
        at_ov = {(ix, iy): k for k, (ix, iy, _z) in enumerate(cells_ov)}
        nav_ov = tp / "overwatch_parallel_ramps.nav"
        _write_synthetic_nav(nav_ov, cells_ov)
        # Forbid all 7 cardinal uphill edges (1, iy) -> (2, iy) (dz=+10u), leaving 6 downhill/gentle diagonals (1, iy) -> (2, iy-1) intact!
        forbid_ov = [[at_ov[(1, iy)], at_ov[(2, iy)]] for iy in range(7)]
        bna_ov = build(str(nav_ov), None, builder="shared", version=3, v1=True, strict18=True, forbid_joins=forbid_ov)
        h_ov = HEADER.unpack_from(bna_ov, 0)
        n_ar5, n_vt5, n_po5, n_lk5, n_mb5, n_cl5 = h_ov[7:13]
        off5 = HEADER.size + 4
        po_off5 = off5 + n_ar5 * AREA.size + n_vt5 * VERT.size
        cl_off5 = po_off5 + n_po5 * PORTAL.size + n_lk5 * LINK.size + n_mb5 * MEMBER.size
        ca5 = [CELL.unpack_from(bna_ov, cl_off5 + c * CELL.size)[3] for c in range(n_cl5)]
        po5 = [PORTAL.unpack_from(bna_ov, po_off5 + i * PORTAL.size) for i in range(n_po5)]
        a_ov_lo, a_ov_hi = ca5[at_ov[(1, 3)]], ca5[at_ov[(2, 3)]]
        assert any(p[0] == a_ov_lo and p[1] == a_ov_hi for p in po5), (
            "broad parallel sloped-ramp seam (mp_overwatch a514->a510 pattern) MUST be preserved!"
        )

        print("areafile selftest_strict18 PASS (STEP=32 legacy intact, internal ridge split, +17/-17 chain rejected, 35u drop kept, one-way promo gated + forbid_joins no-resurrection + narrow-corner diag suppression KB & parallel-ramp KG, mask roundtrip OK)")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "write":
        ap = argparse.ArgumentParser(); ap.add_argument("cmd"); ap.add_argument("nav"); ap.add_argument("out"); ap.add_argument("--links")
        ap.add_argument("--builder", default="shared", choices=("shared", "convex"))
        ap.add_argument("--dev-cap", type=float, default=None)
        ap.add_argument("--version", type=int, default=VERSION, choices=VERSIONS)
        ap.add_argument("--mask", help="a support mask on this floor (v3 on): its cells take the no-area sentinel")
        ap.add_argument("--modes", help="v5: the mode sidecar on this floor (bna-modes-v1)")
        ap.add_argument("--subset", help="v5: also write the v4 needs-0 subset here (spec, one build two files)")
        ap.add_argument("--typed", help="v4 on: typedlinks.py (source=1, with --asset) or v1_moves.py (source=2, no --asset)")
        ap.add_argument("--asset", help="the merged .blg1 the typed links come from: its sha256 goes into the header")
        ap.add_argument("--nostand", help="v4 on: the no-stand cell list on this floor")
        ap.add_argument("--water-tiers", dest="water_tiers", help="v4 on: bna-water-tiers-v1 JSON sidecar for 2-bit water-depth tier flags")
        ap.add_argument("--stance", help="cellstance.py's sidecar on this floor: areas split by each cell's own stance "
                                         "class, labels exact (spec)")
        ap.add_argument("--exact-edges", help="B's edges file on this floor: wall borders on the exact floor edges (N1d)")
        ap.add_argument("--wallfit", action=argparse.BooleanOptionalAction, default=None,
                        help="wall-fit (spec) on or off; default: on for mp_rust's and mp_highrise's floors only")
        ap.add_argument("--mid-why", help="wallfit: polygon's fits_mid side table, for an edges file without mid_why "
                                          "(kept beside it: <edges>.fits_mid_reasons.tsv)")
        ap.add_argument("--exact-mode", default="A", choices=("A", "B"),
                        help="A: on the exact edge; B: clipped to the cell squares (the owner chooses by looking)")
        ap.add_argument("--v1", action="store_true",
                        help="Navmesh v1 Reset builder: stance/island pre-filter, |dz|>8.2u riser split, "
                             "upper-bounded drop + decoupled cliff smoothing, corners=12, fast merge")
        ap.add_argument("--anchors", help="v1: optional spawns/waypoints JSON whose cells are protected from pruning")
        ap.add_argument("--corners", type=int, default=None, help="max polygon corners (default 8; 12 under --v1)")
        ap.add_argument("--strict18", action="store_true", help="Pre-filter >18u upward WALKED joins and enforce 18u portal step gate")
        ap.add_argument("--forbid-joins", help="bna-forbid-joins-v1 sidecar of directed [c, v] joins to demote before polygonization")
        a = ap.parse_args()
        if a.v1:
            if a.version < 3:
                a.version = 4 if (a.typed or a.nostand or a.water_tiers) else 3
        if a.subset and a.version != 5:
            sys.exit("--subset needs --version 5")
        if a.asset and not a.typed:
            sys.exit("--asset needs --typed")
        if a.typed and not a.asset:
            _tj_cli = json.loads(Path(a.typed).read_text())
            if any(int(T.get("source", 1)) == 1 for T in _tj_cli.get("links", ())):
                sys.exit("--typed with source=1 links needs --asset: the header names the asset the typed links come from")
        asha = hashlib.sha256(Path(a.asset).read_bytes()).digest() if a.asset else b"\0" * 32
        data = build(a.nav, a.links, asset_sha=asha, builder=a.builder, dev_cap=a.dev_cap, version=a.version, mask=a.mask,
                     nostand=a.nostand, typed=a.typed, modes=a.modes if a.version >= 5 else None, stance=a.stance,
                     exact_edges=a.exact_edges, exact_mode=a.exact_mode, wallfit=a.wallfit, mid_why=a.mid_why,
                     v1=a.v1, anchors=a.anchors, corners=a.corners, strict18=a.strict18, forbid_joins=a.forbid_joins,
                     water_tiers=a.water_tiers)
        Path(a.out).write_bytes(data)
        read_mask = a.mask
        if a.v1 and build.v1_extra_clear is not None:
            mp = Path(a.out).with_suffix(".mask.json")
            fhex = hashlib.sha256(Path(a.nav).read_bytes()).hexdigest()
            mp.write_text(json.dumps({"floor": fhex, "cells": build.v1_extra_clear}), encoding="utf-8")
            read_mask = str(mp)
            print(f"v1 filter: {build.v1_filter_stats}; links: {build.v1_link_stats}; mask -> {mp}")
        if a.stance:
            exc = build.stance_exceptions
            print(f"stance split: {len(exc)} inside walked steps whose walld differs from their area's class, by "
                  f"(diagonal, walld, class) {dict(collections.Counter((e[2] % 2 == 1, e[3], e[4]) for e in exc))}; "
                  f"first {exc[:5]}")
        got = read(data, a.nav, mask=read_mask, nostand=a.nostand, modes=a.modes if a.version >= 5 else None,
                   water_tiers=a.water_tiers)
        if a.version >= 4:
            # the evidence sidecar (Design 5, A5): per link its source and what proves it; a floor join's link is proved
            # by its member joins (cell, d) of the floor named by the header's floor sha; v5 adds where each link's
            # exit speed, waits and rest flag came from (link_policy_v5)
            if a.v1 and getattr(build, "v1_reattached_links", None) is not None:
                lj = {"links": build.v1_reattached_links}
            else:
                lj = json.loads(Path(a.links).read_text()) if a.links else {"links": []}
            pol = {e["link"]: e for e in getattr(build, "v5_evidence", [])} if a.version >= 5 else {}
            side = dict(schema="bna-links-evidence-v1", bna=Path(a.out).name, bake_id=got["bake_id"], floor_sha=got["floor_sha"],
                        links=[dict(link=i, source=0, kind=L["kind"], evidence="floor joins", members=L["members"],
                                    **({"policy": pol[i]} if i in pol else {}))
                               for i, L in enumerate(lj["links"])] if a.version < 5 else
                        [dict(e, evidence="floor joins" if e["source"] == 0 else ("v1 launch envelope" if e["source"] == 2 else "asset record"))
                         for e in build.v5_evidence],
                        dropped=getattr(build, "v5_dropped", {}) if a.version >= 5 else {})
            sp = Path(a.out).with_name(Path(a.out).stem + "-links-evidence.json")
            sp.write_text(json.dumps(side) + "\n", encoding="utf8", newline="\n")
            print(f"evidence: {sp}")
        print(f"{a.out}: version {got['version']}, {got['counts']}, no-area cells {got['no_area']}, {len(data)} bytes")
        if a.version >= 5:
            print(f"gametypes whose active mask is 0 on {got['map']} (the v4 subset is exact there): {got['active0']}; "
                  f"areas needing a tag {got['needs_areas']}, blocked in some mode {got['blocked_areas']}; links dropped "
                  f"{getattr(build, 'v5_dropped', {})} (missed in {getattr(build, 'v5_dropped_modes', [])}); links an "
                  f"arc sweep blocks, by groups: {getattr(build, 'v5_arc', {})}")
        if a.subset:
            s4, cells_, dropped_ = subset_v4(data)
            Path(a.subset).write_bytes(s4)
            gs = read(s4, a.nav, mask=a.mask, dropped=cells_)
            sc = Path(a.subset).with_name(Path(a.subset).stem + "-dropped-cells.json")
            sc.write_text(json.dumps(dict(schema="bna-subset-dropped-v1", v5_bake_id=got["bake_id"], v4_bake_id=gs["bake_id"],
                                          floor_sha=got["floor_sha"], cells=cells_, dropped=dropped_)) + "\n",
                          encoding="utf8", newline="\n")
            print(f"{a.subset}: version 4 subset, {gs['counts']}, dropped {dropped_}; its cleared cells in {sc}")
    elif cmd == "floor-links":
        ap = argparse.ArgumentParser(); ap.add_argument("cmd"); ap.add_argument("nav"); ap.add_argument("out")
        ap.add_argument("--mask")
        a = ap.parse_args()
        nlinks = write_floor_links(a.nav, a.out, mask=a.mask)
        print(f"{a.out}: {nlinks} floor links")
    elif cmd == "read":
        ap = argparse.ArgumentParser(); ap.add_argument("cmd"); ap.add_argument("bna"); ap.add_argument("nav", nargs="?")
        ap.add_argument("--mask"); ap.add_argument("--modes", help="v5: the mode sidecar it was built with")
        ap.add_argument("--dropped", help="a v4 subset's -dropped-cells.json: those cells may be NO_AREA")
        a = ap.parse_args()
        dc = json.loads(Path(a.dropped).read_text())["cells"] if a.dropped else None
        print(read(Path(a.bna).read_bytes(), a.nav, mask=a.mask, modes=a.modes, dropped=dc))
    elif cmd in ("selftest", "--selftest"):
        selftest_centre_gate()
        selftest_v1()
        selftest_strict18()
        selftest()
    elif cmd == "selftest-v1":
        selftest_v1()
    elif cmd == "selftest-strict18":
        selftest_strict18()
    else:
        sys.exit(__doc__)
