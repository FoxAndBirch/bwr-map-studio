#!/usr/bin/env python3
"""Stage 2 Coarse Tactical Zone Graph (<map>-v2.btz) binary wire format (BTZ1 v1).

Plan: docs/plans/post-navmesh-tactical-zone-layer.md Section 2.
Schema locked by spec, review, viewer-fa65, and nav-64dc:
  - MAX_ZONES = 255 (valid zone IDs 0..254; NO_ZONE = 0xFF never collides)
  - Fail-closed zero check on all 4-byte section pad bytes
  - threat_vis[A][B] defined per sample ray-pair as (stand_clear || crouch_clear)
    so bots never ignore threats crouched under low overhangs AND
    clear_frac[i] <= threat_vis[i] holds mathematically by construction.

Binary Wire Format (Little-Endian, FNV-1a 32-bit matching bnav.py & botnav_eyes.hpp):
  Header (136 B + 4 B header_fnv = 140 B):
    <4sI64s32s8I + <I
      magic            : "BTZ1" (4 B)
      version          : 1 (u32)
      mapname          : NUL-terminated ASCII (64 B)
      bna_bake_sha256  : exact Header.bake[32] from paired -v2.bna v4 (32 B)
      bna_area_count   : exact Header.counts[0] from paired -v2.bna v4 (u32)
      bna_areas_fnv    : exact Header.fnvs[0] from paired -v2.bna v4 (u32)
      zone_count       : Z, 1 <= Z <= 255 (u32)
      exit_count       : E (u32)
      obb_count        : O, 0 <= O <= 1536 (u32)
      flags            : bit 0 = HEADER_FLAG_HAS_BVO1_FOLDED (u32)
      bvo1_payload_fnv : FNV-1a over visual_obbs[O] raw bytes (u32)
      payload_fnv      : FNV-1a over ALL bytes after offset 140 to EOF (u32)
      header_fnv       : FNV-1a over bytes 0..136 (u32)

  Payload (all sections 4-byte aligned with explicit 0x00 pad bytes):
    1. area_to_zone[bna_area_count] : u8 (0..Z-1 or 0xFF=NO_ZONE) + 0..3 zero pad
    2. zones[Z]                     : BtzZoneDisk (100 B each, <HHHBB5f3f3f6f3f3f)
    3. exits[E]                     : BtzExitDisk (48 B each, <BBBB3f3f3ffHH),
                                      grouped contiguously by ascending from_zone
    4. walk_time[Z*Z]               : u16 (0.1 s units, 0 diag, 0xFFFF unreachable) + 0..2 zero pad
    5. threat_vis[Z*Z]              : u8 (0..255 = 0..100%) + 0..3 zero pad
    6. clear_frac[Z*Z]              : u8 (0..255 = 0..100%, <= threat_vis) + 0..3 zero pad
    7. visual_obbs[O]               : VisualObbDisk (64 B each, <15fI, exact BVO1 parity)

Usage:
  python tools/navbake/btz.py --selftest
  python tools/navbake/btz.py --verify MAP.btz [MAP.bna]
"""
from __future__ import annotations

import argparse
import hashlib
import math
import struct
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from bnav import fnv1a  # noqa: E402

# ------------------------------------------------------------------ Constants
MAGIC = b"BTZ1"
VERSION = 1

MAX_ZONES = 255          # valid zone IDs: 0..254
NO_ZONE = 0xFF           # sentinel for unassigned / unreachable area
MAX_OBBS = 1536
WALK_UNREACHABLE = 0xFFFF

HEADER_FLAG_HAS_BVO1_FOLDED = 0x01
HEADER_FLAG_HAS_HAZARD_AABBS = 0x02
VALID_HEADER_FLAGS = HEADER_FLAG_HAS_BVO1_FOLDED | HEADER_FLAG_HAS_HAZARD_AABBS

MAX_HAZARD_AABBS = 64
HAZARD_AABB_STRUCT = struct.Struct("<6fI")  # 28 B: min[3], max[3], flags_dmg
HAZARD_FLAG_LETHAL = 0x01000000
HAZARD_FLAG_RADIATION = 0x02000000
HAZARD_FLAG_MINEFIELD = 0x04000000
HAZARD_RESERVED_MASK = 0xF8000000

ZONE_FLAG_HAS_ROOF = 0x01
ZONE_FLAG_ELEVATED_DECK = 0x02
ZONE_FLAG_HAS_OVERLOOK = 0x04
VALID_ZONE_FLAGS = ZONE_FLAG_HAS_ROOF | ZONE_FLAG_ELEVATED_DECK | ZONE_FLAG_HAS_OVERLOOK

# Exact BNA1 LINK4.kind numbering (tools/navbake/poly/areafile.py:17)
LINK_WALK = 0
LINK_DROP = 1
LINK_PANE = 2
LINK_MANTLE = 3
LINK_LADDER = 4
LINK_CATCH = 5
LINK_JUMP = 6
LINK_RUNJUMP = 7
LINK_RUNOFF = 8
MAX_LINK_KIND = LINK_RUNOFF

LINK_KIND_NAMES = (
    "walk",
    "drop",
    "pane",
    "mantle",
    "ladder",
    "catch",
    "jump",
    "runjump",
    "runoff",
)

EXIT_FLAG_ONE_WAY = 0x01
EXIT_FLAG_CHOKE = 0x02
EXIT_FLAG_ROOF_CUT = 0x04
EXIT_FLAG_VORONOI_CUT = 0x08
EXIT_FLAG_VIS_CUT = 0x10
VALID_EXIT_FLAGS = (
    EXIT_FLAG_ONE_WAY
    | EXIT_FLAG_CHOKE
    | EXIT_FLAG_ROOF_CUT
    | EXIT_FLAG_VORONOI_CUT
    | EXIT_FLAG_VIS_CUT
)

# BVO1 constants (exact parity with tools/plugin/botnav_eyes.hpp)
BVO1_MAGIC = b"BVO1"
BVO1_VERSION = 1
BVO1_HEADER_STRUCT = struct.Struct("<4sIIIII40s")  # 64 B
OBB_STRUCT = struct.Struct("<15fI")                # 64 B
OBB_KIND_OPAQUE_BLINDS = 0
OBB_KIND_DENSE_HEDGE = 1
OBB_KIND_SEMI_OPAQUE_FOLIAGE = 2
OBB_FLAG_IS_SMODEL = 0x100

RAY_CLEAR = 0
RAY_DEGRADED = 1
RAY_BLOCKED = 2

# ------------------------------------------------------------------ Structs
HEADER_BODY = struct.Struct("<4sI64s32s8I")        # 136 B
U32 = struct.Struct("<I")                          # 4 B
HEADER_SIZE = HEADER_BODY.size + U32.size          # 140 B
ZONE_STRUCT = struct.Struct("<HHHBB5f3f3f6f3f3f")  # 100 B
EXIT_STRUCT = struct.Struct("<BBBB3f3f3ffHH")      # 48 B

assert HEADER_BODY.size == 136
assert HEADER_SIZE == 140
assert ZONE_STRUCT.size == 100
assert EXIT_STRUCT.size == 48
assert BVO1_HEADER_STRUCT.size == 64
assert OBB_STRUCT.size == 64
assert HAZARD_AABB_STRUCT.size == 28

# Subset of BNA1 v4 header layout (tools/navbake/poly/areafile.py)
BNA_HEADER4 = struct.Struct("<4sI64s32s32s32sf6I6I")
BNA_AREA4 = struct.Struct("<IIHBBIffffI")


class BtzError(ValueError):
    """Fail-closed BTZ1 validation, read, or pack error."""


def _pad4_len(n: int) -> int:
    return (4 - (n & 3)) & 3


def _all_finite(vals: Sequence[float]) -> bool:
    for v in vals:
        if not math.isfinite(float(v)):
            return False
    return True


def _v3_dot(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


# ------------------------------------------------------------------ BNA1 v4 binding
def parse_bna_v4_binding(bna_bytes: bytes) -> Dict[str, Any]:
    """Extract (map, bake_sha256, area_count, areas_fnv) from a durable -v2.bna v4 file."""
    if len(bna_bytes) < BNA_HEADER4.size + 4:
        raise BtzError(f"BNA too short: {len(bna_bytes)} B")
    h = BNA_HEADER4.unpack_from(bna_bytes, 0)
    magic, ver = h[0], int(h[1])
    if magic != b"BNA1":
        raise BtzError(f"bad BNA magic: {magic!r}")
    if ver != 4:
        raise BtzError(f"BTZ1 pairs with durable .bna v4, got version {ver}")
    hdr_fnv_stored = U32.unpack_from(bna_bytes, BNA_HEADER4.size)[0]
    if fnv1a(bna_bytes[: BNA_HEADER4.size]) != hdr_fnv_stored:
        raise BtzError("BNA header FNV mismatch")

    raw_map = bytes(h[2])
    nul = raw_map.find(b"\0")
    if nul < 0:
        raise BtzError("BNA mapname not NUL-terminated")
    mapname = raw_map[:nul].decode("ascii", "replace")
    bake_sha = bytes(h[3])
    n_areas = int(h[7])
    areas_fnv = int(h[13])

    apos = BNA_HEADER4.size + 4
    aend = apos + n_areas * BNA_AREA4.size
    if aend > len(bna_bytes):
        raise BtzError(f"BNA areas table runs past EOF ({aend} > {len(bna_bytes)})")
    if fnv1a(bna_bytes[apos:aend]) != areas_fnv:
        raise BtzError("BNA areas table FNV mismatch")

    return {
        "map": mapname,
        "version": ver,
        "bna_bake_sha256": bake_sha,
        "bna_area_count": n_areas,
        "bna_areas_fnv": areas_fnv,
    }


# ------------------------------------------------------------------ BVO1 reader & OBB ray test
def _validate_obb_tuple(rec: Sequence[Any], idx: int) -> Dict[str, Any]:
    if len(rec) != 16:
        raise BtzError(f"obb[{idx}]: expected 16 unpacked fields, got {len(rec)}")
    vals = [float(x) for x in rec[:15]]
    if not _all_finite(vals):
        raise BtzError(f"obb[{idx}]: non-finite float")
    center = (vals[0], vals[1], vals[2])
    axis0 = (vals[3], vals[4], vals[5])
    axis1 = (vals[6], vals[7], vals[8])
    axis2 = (vals[9], vals[10], vals[11])
    half = (vals[12], vals[13], vals[14])
    if half[0] < 0.5 or half[1] < 0.5 or half[2] < 0.5:
        raise BtzError(f"obb[{idx}]: half-extent < 0.5 ({half})")
    axes = (axis0, axis1, axis2)
    for k, ax in enumerate(axes):
        lsq = _v3_dot(ax, ax)
        if abs(lsq - 1.0) > 0.1:
            raise BtzError(f"obb[{idx}]: axis[{k}] non-unit (len_sq={lsq:.4f})")
    if (
        abs(_v3_dot(axis0, axis1)) > 0.05
        or abs(_v3_dot(axis0, axis2)) > 0.05
        or abs(_v3_dot(axis1, axis2)) > 0.05
    ):
        raise BtzError(f"obb[{idx}]: axes non-orthogonal")
    kind_flags = int(rec[15])
    if kind_flags < 0 or kind_flags > 0xFFFFFFFF:
        raise BtzError(f"obb[{idx}]: invalid kind_flags {kind_flags}")
    kind = kind_flags & 0xFF
    if kind > OBB_KIND_SEMI_OPAQUE_FOLIAGE:
        raise BtzError(f"obb[{idx}]: unknown OBB kind {kind}")
    bound_radius = math.sqrt(half[0] * half[0] + half[1] * half[1] + half[2] * half[2])
    return {
        "center": center,
        "axis0": axis0,
        "axis1": axis1,
        "axis2": axis2,
        "half": half,
        "kind_flags": kind_flags,
        "kind": kind,
        "is_smodel": bool(kind_flags & OBB_FLAG_IS_SMODEL),
        "bound_radius": bound_radius,
    }


def pack_obb_record(obb: Dict[str, Any]) -> bytes:
    """Pack one validated VisualObbDisk (64 B)."""
    c = obb["center"]
    a0 = obb["axis0"]
    a1 = obb["axis1"]
    a2 = obb["axis2"]
    h = obb["half"]
    kf = int(obb["kind_flags"])
    rec = (
        float(c[0]), float(c[1]), float(c[2]),
        float(a0[0]), float(a0[1]), float(a0[2]),
        float(a1[0]), float(a1[1]), float(a1[2]),
        float(a2[0]), float(a2[1]), float(a2[2]),
        float(h[0]), float(h[1]), float(h[2]),
        kf,
    )
    _validate_obb_tuple(rec, 0)
    return OBB_STRUCT.pack(*rec)


def read_bvo1_bytes(raw: bytes, expected_map: Optional[str] = None) -> Dict[str, Any]:
    """Fail-closed reader for a standalone BVO1 v1 sidecar (matching botnav_eyes.hpp)."""
    if len(raw) < BVO1_HEADER_STRUCT.size:
        raise BtzError(f"BVO1 too short: {len(raw)} B")
    magic, ver, flags, obb_count, payload_fnv, source_ff_tag, raw_map = (
        BVO1_HEADER_STRUCT.unpack_from(raw, 0)
    )
    if magic != BVO1_MAGIC:
        raise BtzError(f"bad BVO1 magic: {magic!r}")
    if ver != BVO1_VERSION:
        raise BtzError(f"unsupported BVO1 version: {ver}")
    if obb_count > MAX_OBBS:
        raise BtzError(f"BVO1 obb_count {obb_count} > {MAX_OBBS}")
    expected_sz = BVO1_HEADER_STRUCT.size + obb_count * OBB_STRUCT.size
    if len(raw) != expected_sz:
        raise BtzError(f"BVO1 size mismatch: got {len(raw)}, expected {expected_sz}")
    nul = raw_map.find(b"\0")
    if nul < 0:
        raise BtzError("BVO1 mapname not NUL-terminated")
    mapname = raw_map[:nul].decode("ascii", "replace")
    if expected_map is not None and mapname != expected_map:
        raise BtzError(f"BVO1 mapname mismatch: {mapname!r} != {expected_map!r}")
    payload = raw[BVO1_HEADER_STRUCT.size :]
    got_fnv = fnv1a(payload)
    if got_fnv != payload_fnv:
        raise BtzError(f"BVO1 payload FNV mismatch: 0x{got_fnv:08x} != 0x{payload_fnv:08x}")
    obbs = []
    for i in range(obb_count):
        rec = OBB_STRUCT.unpack_from(payload, i * OBB_STRUCT.size)
        obbs.append(_validate_obb_tuple(rec, i))
    return {
        "mapname": mapname,
        "flags": int(flags),
        "source_ff_tag": int(source_ff_tag),
        "payload_fnv": int(payload_fnv),
        "obbs": obbs,
        "raw_payload": payload,
    }


def test_obb_segment(
    a: Tuple[float, float, float],
    b: Tuple[float, float, float],
    obbs: Sequence[Dict[str, Any]],
) -> int:
    """Exact Python mirror of botnav_eyes.hpp::test_obb_segment.

    Returns RAY_CLEAR (0), RAY_DEGRADED (1), or RAY_BLOCKED (2).
    - kind=0 (opaque blinds): hard block, NO inside-skip
    - kind=1 (dense hedge):   hard block outside; RAY_DEGRADED when observer eye `a` is inside
    - kind=2 (semi-opaque):   RAY_DEGRADED both outside and when observer eye `a` is inside
    """
    if not obbs:
        return RAY_CLEAR
    ax, ay, az = a
    bx, by, bz = b
    mx = (ax + bx) * 0.5
    my = (ay + by) * 0.5
    mz = (az + bz) * 0.5
    dx = bx - ax
    dy = by - ay
    dz = bz - az
    hl = math.sqrt(dx * dx + dy * dy + dz * dz) * 0.5

    worst = RAY_CLEAR
    for o in obbs:
        cx, cy, cz = o["center"]
        reach = hl + o["bound_radius"]
        dmx = mx - cx
        dmy = my - cy
        dmz = mz - cz
        if dmx * dmx + dmy * dmy + dmz * dmz > reach * reach:
            continue

        dax, day, daz = ax - cx, ay - cy, az - cz
        dbx, dby, dbz = bx - cx, by - cy, bz - cz
        t0 = 0.0
        t1 = 1.0
        hit = True
        inside = True
        axes = (o["axis0"], o["axis1"], o["axis2"])
        half = o["half"]

        for k in range(3):
            ux, uy, uz = axes[k]
            p = dax * ux + day * uy + daz * uz
            q = dbx * ux + dby * uy + dbz * uz
            h = half[k]
            if p < -h or p > h:
                inside = False
            d = q - p
            if -1e-4 < d < 1e-4:
                if p < -h or p > h:
                    hit = False
                    break
                continue
            x0 = (-h - p) / d
            x1 = (h - p) / d
            if x0 > x1:
                x0, x1 = x1, x0
            if x0 > t0:
                t0 = x0
            if x1 < t1:
                t1 = x1
            if t0 > t1:
                hit = False
                break

        if not hit:
            continue
        kind = o["kind"]
        if inside and kind != OBB_KIND_OPAQUE_BLINDS:
            worst = max(worst, RAY_DEGRADED)
            continue
        if kind == OBB_KIND_OPAQUE_BLINDS or kind == OBB_KIND_DENSE_HEDGE:
            return RAY_BLOCKED
        worst = RAY_DEGRADED
    return worst


# ------------------------------------------------------------------ Hazard AABBs (Section 8)
def _validate_hazard_aabb(hz: Dict[str, Any], idx: int) -> Tuple[float, float, float, float, float, float, int]:
    mins = hz["mins"]
    maxs = hz["maxs"]
    vals = (float(mins[0]), float(mins[1]), float(mins[2]), float(maxs[0]), float(maxs[1]), float(maxs[2]))
    if not _all_finite(vals):
        raise BtzError(f"hazard[{idx}]: non-finite float")
    if vals[0] > vals[3] or vals[1] > vals[4] or vals[2] > vals[5]:
        raise BtzError(f"hazard[{idx}]: mins > maxs ({vals[:3]} vs {vals[3:]})")
    fd = int(hz.get("flags_dmg", HAZARD_FLAG_LETHAL | 1000))
    if fd < 0 or fd > 0xFFFFFFFF or (fd & HAZARD_RESERVED_MASK) != 0:
        raise BtzError(f"hazard[{idx}]: invalid flags_dmg 0x{fd:x}")
    return vals[0], vals[1], vals[2], vals[3], vals[4], vals[5], fd


def extract_hazard_aabbs_for_map(mapname: str) -> Optional[List[Dict[str, Any]]]:
    """Extract conservative world-space trigger_hurt/radiation/minefield AABBs via v2_hazards.py.

    Returns None if no navmeasure dump exists for mapname; otherwise returns a list of
    {mins, maxs, flags_dmg} dicts (1..4 entries on stock MW3 maps, < 128 B serialized).
    """
    import v2_hazards as vh
    import navmeasure_triggers as nt

    try:
        he = vh.HazardEvaluator.for_map(mapname)
    except FileNotFoundError:
        return None

    out: List[Dict[str, Any]] = []
    for t in he.hurts:
        hulls = he.T.hulls(t)
        if not hulls:
            continue
        tname = str(t["keys"].get("targetname") or t["keys"].get("1673") or "").lower()
        try:
            dmg = int(max(0.0, min(float(0xFFFFFF), float(t["keys"].get("dmg", "1000")))))
        except ValueError:
            dmg = 1000
        fd = dmg & 0xFFFFFF
        if dmg >= 100:
            fd |= HAZARD_FLAG_LETHAL
        if tname == "radiation":
            fd |= HAZARD_FLAG_RADIATION
        if "minefield" in tname:
            fd |= HAZARD_FLAG_MINEFIELD
        for h in hulls:
            lo, hi = nt.world_box(t, h)
            out.append({
                "mins": (float(lo[0]), float(lo[1]), float(lo[2])),
                "maxs": (float(hi[0]), float(hi[1]), float(hi[2])),
                "flags_dmg": fd,
            })
            if len(out) >= MAX_HAZARD_AABBS:
                return out
    return out


# ------------------------------------------------------------------ BTZ1 Packer
def pack_btz(
    *,
    mapname: str,
    bna_bake_sha256: bytes,
    bna_area_count: int,
    bna_areas_fnv: int,
    area_to_zone: Sequence[int],
    zones: Sequence[Dict[str, Any]],
    exits: Sequence[Dict[str, Any]],
    walk_time: Sequence[int],
    threat_vis: Sequence[int],
    clear_frac: Sequence[int],
    visual_obbs: Sequence[Dict[str, Any]] = (),
    flags: int = 0,
    hazard_aabbs: Optional[Sequence[Dict[str, Any]]] = None,
) -> bytes:
    """Validate all invariants and serialize a BTZ1 v1 binary buffer (fail-closed)."""
    if not mapname or len(mapname.encode("ascii")) >= 64:
        raise BtzError(f"invalid mapname: {mapname!r}")
    map_bytes = mapname.encode("ascii")
    map_padded = map_bytes + b"\0" * (64 - len(map_bytes))

    if not isinstance(bna_bake_sha256, (bytes, bytearray)) or len(bna_bake_sha256) != 32:
        raise BtzError("bna_bake_sha256 must be exactly 32 bytes")
    bna_area_count = int(bna_area_count)
    bna_areas_fnv = int(bna_areas_fnv) & 0xFFFFFFFF
    if bna_area_count <= 0:
        raise BtzError(f"bna_area_count must be > 0, got {bna_area_count}")
    if len(area_to_zone) != bna_area_count:
        raise BtzError(
            f"area_to_zone len {len(area_to_zone)} != bna_area_count {bna_area_count}"
        )

    Z = len(zones)
    E = len(exits)
    O = len(visual_obbs)
    if not (1 <= Z <= MAX_ZONES):
        raise BtzError(f"zone_count {Z} out of range [1, {MAX_ZONES}]")
    if E > 0xFFFF:
        raise BtzError(f"exit_count {E} exceeds u16 exit_start/exit_count addressing")
    if O > MAX_OBBS:
        raise BtzError(f"obb_count {O} exceeds MAX_OBBS {MAX_OBBS}")
    flags = int(flags)
    if flags & ~VALID_HEADER_FLAGS:
        raise BtzError(f"invalid header flags: 0x{flags:x}")

    # 1. area_to_zone
    a2z = bytearray(bna_area_count)
    zone_area_counts = [0] * Z
    for i, z in enumerate(area_to_zone):
        zi = int(z)
        if not ((0 <= zi < Z) or zi == NO_ZONE):
            raise BtzError(f"area_to_zone[{i}]={zi} out of range (Z={Z})")
        a2z[i] = zi
        if zi < Z:
            zone_area_counts[zi] += 1
    sec1 = bytes(a2z) + b"\0" * _pad4_len(bna_area_count)

    # 2 & 3. exits sorted contiguously by from_zone matching zones[z].exit_start/exit_count
    exit_chunks = bytearray()
    prev_fz = -1
    fz_counts = [0] * Z
    for ei, ex in enumerate(exits):
        fz = int(ex["from_zone"])
        tz = int(ex["to_zone"])
        lk = int(ex["link_kind"])
        ef = int(ex["flags"])
        if not (0 <= fz < Z) or not (0 <= tz < Z):
            raise BtzError(f"exit[{ei}]: zone out of range ({fz} -> {tz}, Z={Z})")
        if fz == tz:
            raise BtzError(f"exit[{ei}]: self-loop zone {fz}")
        if fz < prev_fz:
            raise BtzError(f"exits not sorted by ascending from_zone at idx {ei} ({fz} < {prev_fz})")
        prev_fz = fz
        fz_counts[fz] += 1
        if not (0 <= lk <= MAX_LINK_KIND):
            raise BtzError(f"exit[{ei}]: invalid link_kind {lk}")
        if ef & ~VALID_EXIT_FLAGS:
            raise BtzError(f"exit[{ei}]: invalid exit flags 0x{ef:x}")
        c = ex["center"]
        p0 = ex["p0"]
        p1 = ex["p1"]
        width_u = float(ex["width_u"])
        travel_ds = int(ex["travel_ds"])
        if not _all_finite((c[0], c[1], c[2], p0[0], p0[1], p0[2], p1[0], p1[1], p1[2], width_u)):
            raise BtzError(f"exit[{ei}]: non-finite geometry")
        if width_u < 0.0:
            raise BtzError(f"exit[{ei}]: negative width_u {width_u}")
        if not (1 <= travel_ds < WALK_UNREACHABLE):
            raise BtzError(f"exit[{ei}]: travel_ds {travel_ds} out of [1, 65534]")
        exit_chunks += EXIT_STRUCT.pack(
            fz, tz, lk, ef,
            float(c[0]), float(c[1]), float(c[2]),
            float(p0[0]), float(p0[1]), float(p0[2]),
            float(p1[0]), float(p1[1]), float(p1[2]),
            width_u, travel_ds, 0,
        )
    sec3 = bytes(exit_chunks)

    zone_chunks = bytearray()
    cursor = 0
    for zi, z in enumerate(zones):
        ac = int(z["area_count"])
        es = int(z["exit_start"])
        ec = int(z["exit_count"])
        zf = int(z["flags"])
        cc = int(z["cover_count"])
        if not (1 <= ac <= 0xFFFF):
            raise BtzError(f"zone[{zi}]: area_count {ac} out of [1, 65535]")
        if ac != zone_area_counts[zi]:
            raise BtzError(
                f"zone[{zi}]: area_count {ac} != area_to_zone count {zone_area_counts[zi]}"
            )
        if es != cursor or ec != fz_counts[zi]:
            raise BtzError(
                f"zone[{zi}]: exit span ({es}, {ec}) != expected ({cursor}, {fz_counts[zi]})"
            )
        cursor += ec
        if zf & ~VALID_ZONE_FLAGS:
            raise BtzError(f"zone[{zi}]: invalid flags 0x{zf:x}")
        if not (0 <= cc <= 2):
            raise BtzError(f"zone[{zi}]: cover_count {cc} out of 0..2")
        wa = float(z["walkable_area"])
        sky = float(z["sky_exposure"])
        chk = float(z["chokiness"])
        elv = float(z["elevation_advantage"])
        opn = float(z["openness"])
        ctr = z["center"]
        ovl = z["overlook"]
        cov = z["cover_pos"]
        if len(cov) != 2:
            raise BtzError(f"zone[{zi}]: cover_pos must have 2 3-tuples")
        bmin = z["bounds_min"]
        bmax = z["bounds_max"]
        floats_all = (
            wa, sky, chk, elv, opn,
            ctr[0], ctr[1], ctr[2],
            ovl[0], ovl[1], ovl[2],
            cov[0][0], cov[0][1], cov[0][2],
            cov[1][0], cov[1][1], cov[1][2],
            bmin[0], bmin[1], bmin[2],
            bmax[0], bmax[1], bmax[2],
        )
        if not _all_finite(floats_all):
            raise BtzError(f"zone[{zi}]: non-finite float field")
        if wa < 0.0:
            raise BtzError(f"zone[{zi}]: negative walkable_area {wa}")
        if not (0.0 <= sky <= 1.0 and 0.0 <= chk <= 1.0 and 0.0 <= opn <= 1.0):
            raise BtzError(
                f"zone[{zi}]: normalized metric out of [0,1] (sky={sky}, chk={chk}, opn={opn})"
            )
        if bmin[0] > bmax[0] or bmin[1] > bmax[1] or bmin[2] > bmax[2]:
            raise BtzError(f"zone[{zi}]: bounds_min > bounds_max ({bmin} vs {bmax})")
        zone_chunks += ZONE_STRUCT.pack(
            ac, es, ec, zf, cc,
            wa, sky, chk, elv, opn,
            float(ctr[0]), float(ctr[1]), float(ctr[2]),
            float(ovl[0]), float(ovl[1]), float(ovl[2]),
            float(cov[0][0]), float(cov[0][1]), float(cov[0][2]),
            float(cov[1][0]), float(cov[1][1]), float(cov[1][2]),
            float(bmin[0]), float(bmin[1]), float(bmin[2]),
            float(bmax[0]), float(bmax[1]), float(bmax[2]),
        )
    if cursor != E:
        raise BtzError(f"total zone exit_count sum {cursor} != exit_count {E}")
    sec2 = bytes(zone_chunks)

    # 4. walk_time[Z*Z]
    zz = Z * Z
    if len(walk_time) != zz:
        raise BtzError(f"walk_time len {len(walk_time)} != Z*Z ({zz})")
    wt_vals = [int(v) for v in walk_time]
    for i, v in enumerate(wt_vals):
        if not (0 <= v <= WALK_UNREACHABLE):
            raise BtzError(f"walk_time[{i}]={v} out of u16")
    for z in range(Z):
        if wt_vals[z * Z + z] != 0:
            raise BtzError(f"walk_time[{z}][{z}]={wt_vals[z * Z + z]} must be 0")
    wt_raw = struct.pack(f"<{zz}H", *wt_vals)
    sec4 = wt_raw + b"\0" * _pad4_len(len(wt_raw))

    # 5 & 6. threat_vis[Z*Z] and clear_frac[Z*Z]
    if len(threat_vis) != zz or len(clear_frac) != zz:
        raise BtzError(
            f"vis matrix len mismatch: threat={len(threat_vis)}, clear={len(clear_frac)}, Z*Z={zz}"
        )
    tv_b = bytearray(zz)
    cf_b = bytearray(zz)
    for i in range(zz):
        t = int(threat_vis[i])
        c = int(clear_frac[i])
        if not (0 <= t <= 255) or not (0 <= c <= 255):
            raise BtzError(f"vis[{i}] out of u8 (threat={t}, clear={c})")
        if c > t:
            raise BtzError(
                f"clear_frac[{i}]={c} > threat_vis[{i}]={t} violates construction invariant"
            )
        tv_b[i] = t
        cf_b[i] = c
    sec5 = bytes(tv_b) + b"\0" * _pad4_len(zz)
    sec6 = bytes(cf_b) + b"\0" * _pad4_len(zz)

    # 7. visual_obbs[O]
    obb_chunks = bytearray()
    for oi, obb in enumerate(visual_obbs):
        try:
            obb_chunks += pack_obb_record(obb)
        except BtzError as exc:
            raise BtzError(f"visual_obbs[{oi}]: {exc}") from exc
    sec7 = bytes(obb_chunks)
    bvo1_payload_fnv = fnv1a(sec7)

    # 8. Optional hazard_aabbs (present iff hazard_aabbs is not None or HEADER_FLAG_HAS_HAZARD_AABBS)
    sec8 = b""
    if hazard_aabbs is not None or (flags & HEADER_FLAG_HAS_HAZARD_AABBS):
        flags |= HEADER_FLAG_HAS_HAZARD_AABBS
        hlist = list(hazard_aabbs) if hazard_aabbs is not None else []
        if len(hlist) > MAX_HAZARD_AABBS:
            raise BtzError(f"hazard_count {len(hlist)} exceeds MAX_HAZARD_AABBS {MAX_HAZARD_AABBS}")
        h_chunks = bytearray(U32.pack(len(hlist)))
        for hi, hz in enumerate(hlist):
            h_chunks += HAZARD_AABB_STRUCT.pack(*_validate_hazard_aabb(hz, hi))
        sec8 = bytes(h_chunks)

    payload = sec1 + sec2 + sec3 + sec4 + sec5 + sec6 + sec7 + sec8
    payload_fnv = fnv1a(payload)

    hdr_body = HEADER_BODY.pack(
        MAGIC,
        VERSION,
        map_padded,
        bytes(bna_bake_sha256),
        bna_area_count,
        bna_areas_fnv,
        Z,
        E,
        O,
        flags,
        bvo1_payload_fnv,
        payload_fnv,
    )
    hdr_fnv = U32.pack(fnv1a(hdr_body))
    return hdr_body + hdr_fnv + payload


# ------------------------------------------------------------------ BTZ1 Reader
def read_btz(
    raw: bytes,
    *,
    expected_map: Optional[str] = None,
    bna_binding: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Fail-closed BTZ1 v1 binary parser and full structural verifier."""
    if len(raw) < HEADER_SIZE:
        raise BtzError(f"BTZ too short for header: {len(raw)} B < {HEADER_SIZE} B")

    hdr = HEADER_BODY.unpack_from(raw, 0)
    hdr_fnv_stored = U32.unpack_from(raw, HEADER_BODY.size)[0]
    hdr_fnv_calc = fnv1a(raw[: HEADER_BODY.size])
    if hdr_fnv_calc != hdr_fnv_stored:
        raise BtzError(
            f"BTZ header FNV mismatch: calc 0x{hdr_fnv_calc:08x} != stored 0x{hdr_fnv_stored:08x}"
        )

    (
        magic,
        ver,
        raw_map,
        bna_bake_sha256,
        bna_area_count,
        bna_areas_fnv,
        Z,
        E,
        O,
        flags,
        bvo1_payload_fnv,
        payload_fnv,
    ) = hdr

    if magic != MAGIC:
        raise BtzError(f"bad BTZ magic: {magic!r}")
    if ver != VERSION:
        raise BtzError(f"unsupported BTZ version: {ver}")
    nul = raw_map.find(b"\0")
    if nul < 0 or nul == 0:
        raise BtzError("BTZ mapname missing or not NUL-terminated")
    mapname = raw_map[:nul].decode("ascii", "replace")
    if expected_map is not None and mapname != expected_map:
        raise BtzError(f"BTZ mapname mismatch: {mapname!r} != {expected_map!r}")
    if bna_area_count <= 0:
        raise BtzError(f"invalid bna_area_count {bna_area_count}")
    if not (1 <= Z <= MAX_ZONES):
        raise BtzError(f"zone_count {Z} out of [1, {MAX_ZONES}]")
    if E > 0xFFFF:
        raise BtzError(f"exit_count {E} exceeds u16")
    if O > MAX_OBBS:
        raise BtzError(f"obb_count {O} exceeds {MAX_OBBS}")
    if flags & ~VALID_HEADER_FLAGS:
        raise BtzError(f"invalid header flags 0x{flags:x}")

    if bna_binding is not None:
        if mapname != bna_binding["map"]:
            raise BtzError(
                f"BTZ/BNA map mismatch: {mapname!r} != {bna_binding['map']!r}"
            )
        if bytes(bna_bake_sha256) != bytes(bna_binding["bna_bake_sha256"]):
            raise BtzError("BTZ bna_bake_sha256 mismatch against paired .bna")
        if bna_area_count != int(bna_binding["bna_area_count"]):
            raise BtzError(
                f"BTZ bna_area_count {bna_area_count} != BNA {bna_binding['bna_area_count']}"
            )
        if bna_areas_fnv != int(bna_binding["bna_areas_fnv"]):
            raise BtzError(
                f"BTZ bna_areas_fnv 0x{bna_areas_fnv:08x} != BNA 0x{bna_binding['bna_areas_fnv']:08x}"
            )

    zz = Z * Z
    pad1 = _pad4_len(bna_area_count)
    pad4 = _pad4_len(zz * 2)
    pad5 = _pad4_len(zz)
    pad6 = _pad4_len(zz)

    expected_base = (
        (bna_area_count + pad1)
        + Z * ZONE_STRUCT.size
        + E * EXIT_STRUCT.size
        + (zz * 2 + pad4)
        + (zz + pad5)
        + (zz + pad6)
        + O * OBB_STRUCT.size
    )
    has_hazards = (flags & HEADER_FLAG_HAS_HAZARD_AABBS) != 0
    if not has_hazards:
        expected_total = HEADER_SIZE + expected_base
        if len(raw) != expected_total:
            raise BtzError(f"BTZ file size mismatch: got {len(raw)} B, expected {expected_total} B")
    else:
        min_total = HEADER_SIZE + expected_base + U32.size
        if len(raw) < min_total:
            raise BtzError(f"BTZ truncated before hazard_count: got {len(raw)} B < {min_total} B")
        h_cnt = U32.unpack_from(raw, HEADER_SIZE + expected_base)[0]
        if h_cnt > MAX_HAZARD_AABBS:
            raise BtzError(f"BTZ hazard_count {h_cnt} exceeds MAX_HAZARD_AABBS {MAX_HAZARD_AABBS}")
        expected_total = min_total + h_cnt * HAZARD_AABB_STRUCT.size
        if len(raw) != expected_total:
            raise BtzError(f"BTZ file size mismatch (with hazards): got {len(raw)} B, expected {expected_total} B")

    payload = raw[HEADER_SIZE:]
    payload_fnv_calc = fnv1a(payload)
    if payload_fnv_calc != payload_fnv:
        raise BtzError(
            f"BTZ payload FNV mismatch: calc 0x{payload_fnv_calc:08x} != stored 0x{payload_fnv:08x}"
        )

    pos = HEADER_SIZE

    # Sec 1: area_to_zone + zero pad
    a2z = list(raw[pos : pos + bna_area_count])
    pos += bna_area_count
    if pad1 and any(raw[pos : pos + pad1]):
        raise BtzError("non-zero pad byte after area_to_zone")
    pos += pad1
    zone_area_counts = [0] * Z
    for i, zi in enumerate(a2z):
        if not (zi < Z or zi == NO_ZONE):
            raise BtzError(f"area_to_zone[{i}]={zi} invalid for Z={Z}")
        if zi < Z:
            zone_area_counts[zi] += 1

    # Sec 2: zones[Z]
    zones: List[Dict[str, Any]] = []
    for zi in range(Z):
        tup = ZONE_STRUCT.unpack_from(raw, pos)
        pos += ZONE_STRUCT.size
        ac, es, ec, zf, cc = tup[0], tup[1], tup[2], tup[3], tup[4]
        if ac < 1 or ac != zone_area_counts[zi]:
            raise BtzError(
                f"zone[{zi}]: area_count {ac} != area_to_zone count {zone_area_counts[zi]}"
            )
        floats_all = tup[5:]
        if not _all_finite(floats_all):
            raise BtzError(f"zone[{zi}]: non-finite float")
        if zf & ~VALID_ZONE_FLAGS:
            raise BtzError(f"zone[{zi}]: invalid flags 0x{zf:x}")
        if cc > 2:
            raise BtzError(f"zone[{zi}]: cover_count {cc} > 2")
        wa, sky, chk, elv, opn = floats_all[0:5]
        if wa < 0.0:
            raise BtzError(f"zone[{zi}]: negative walkable_area {wa}")
        if not (0.0 <= sky <= 1.0 and 0.0 <= chk <= 1.0 and 0.0 <= opn <= 1.0):
            raise BtzError(f"zone[{zi}]: normalized metric out of [0,1]")
        ctr = (floats_all[5], floats_all[6], floats_all[7])
        ovl = (floats_all[8], floats_all[9], floats_all[10])
        cov0 = (floats_all[11], floats_all[12], floats_all[13])
        cov1 = (floats_all[14], floats_all[15], floats_all[16])
        bmin = (floats_all[17], floats_all[18], floats_all[19])
        bmax = (floats_all[20], floats_all[21], floats_all[22])
        if bmin[0] > bmax[0] or bmin[1] > bmax[1] or bmin[2] > bmax[2]:
            raise BtzError(f"zone[{zi}]: bounds_min > bounds_max")
        zones.append({
            "zone_id": zi,
            "area_count": int(ac),
            "exit_start": int(es),
            "exit_count": int(ec),
            "flags": int(zf),
            "cover_count": int(cc),
            "walkable_area": float(wa),
            "sky_exposure": float(sky),
            "chokiness": float(chk),
            "elevation_advantage": float(elv),
            "openness": float(opn),
            "center": ctr,
            "overlook": ovl,
            "cover_pos": (cov0, cov1),
            "bounds_min": bmin,
            "bounds_max": bmax,
        })

    # Sec 3: exits[E]
    exits: List[Dict[str, Any]] = []
    prev_fz = -1
    fz_counts = [0] * Z
    for ei in range(E):
        tup = EXIT_STRUCT.unpack_from(raw, pos)
        pos += EXIT_STRUCT.size
        fz, tz, lk, ef = tup[0], tup[1], tup[2], tup[3]
        if fz >= Z or tz >= Z or fz == tz:
            raise BtzError(f"exit[{ei}]: bad zone endpoints {fz} -> {tz} (Z={Z})")
        if fz < prev_fz:
            raise BtzError(f"exit[{ei}]: not sorted by from_zone ({fz} < {prev_fz})")
        prev_fz = fz
        fz_counts[fz] += 1
        if lk > MAX_LINK_KIND:
            raise BtzError(f"exit[{ei}]: invalid link_kind {lk}")
        if ef & ~VALID_EXIT_FLAGS:
            raise BtzError(f"exit[{ei}]: invalid flags 0x{ef:x}")
        fvals = tup[4:14]
        if not _all_finite(fvals) or fvals[9] < 0.0:
            raise BtzError(f"exit[{ei}]: invalid geometry or negative width_u")
        travel_ds, reserved = tup[14], tup[15]
        if not (1 <= travel_ds < WALK_UNREACHABLE):
            raise BtzError(f"exit[{ei}]: invalid travel_ds {travel_ds}")
        if reserved != 0:
            raise BtzError(f"exit[{ei}]: non-zero reserved field {reserved}")
        exits.append({
            "from_zone": int(fz),
            "to_zone": int(tz),
            "link_kind": int(lk),
            "flags": int(ef),
            "center": (fvals[0], fvals[1], fvals[2]),
            "p0": (fvals[3], fvals[4], fvals[5]),
            "p1": (fvals[6], fvals[7], fvals[8]),
            "width_u": float(fvals[9]),
            "travel_ds": int(travel_ds),
        })

    # Verify contiguous zone exit spans
    cursor = 0
    for zi, z in enumerate(zones):
        if z["exit_start"] != cursor or z["exit_count"] != fz_counts[zi]:
            raise BtzError(
                f"zone[{zi}]: exit span ({z['exit_start']}, {z['exit_count']}) != ({cursor}, {fz_counts[zi]})"
            )
        cursor += z["exit_count"]
    if cursor != E:
        raise BtzError(f"zone exit sum {cursor} != E {E}")

    # Sec 4: walk_time[Z*Z] + zero pad
    walk_time = list(struct.unpack_from(f"<{zz}H", raw, pos))
    pos += zz * 2
    if pad4 and any(raw[pos : pos + pad4]):
        raise BtzError("non-zero pad byte after walk_time")
    pos += pad4
    for z in range(Z):
        if walk_time[z * Z + z] != 0:
            raise BtzError(f"walk_time[{z}][{z}]={walk_time[z * Z + z]} != 0")

    # Sec 5: threat_vis[Z*Z] + zero pad
    threat_vis = list(raw[pos : pos + zz])
    pos += zz
    if pad5 and any(raw[pos : pos + pad5]):
        raise BtzError("non-zero pad byte after threat_vis")
    pos += pad5

    # Sec 6: clear_frac[Z*Z] + zero pad
    clear_frac = list(raw[pos : pos + zz])
    pos += zz
    if pad6 and any(raw[pos : pos + pad6]):
        raise BtzError("non-zero pad byte after clear_frac")
    pos += pad6

    for i in range(zz):
        if clear_frac[i] > threat_vis[i]:
            raise BtzError(
                f"clear_frac[{i}]={clear_frac[i]} > threat_vis[{i}]={threat_vis[i]}"
            )

    # Sec 7: visual_obbs[O]
    obb_raw = raw[pos : pos + O * OBB_STRUCT.size]
    if fnv1a(obb_raw) != bvo1_payload_fnv:
        raise BtzError(
            f"bvo1_payload_fnv mismatch: calc 0x{fnv1a(obb_raw):08x} != stored 0x{bvo1_payload_fnv:08x}"
        )
    visual_obbs: List[Dict[str, Any]] = []
    for oi in range(O):
        rec = OBB_STRUCT.unpack_from(obb_raw, oi * OBB_STRUCT.size)
        visual_obbs.append(_validate_obb_tuple(rec, oi))
    pos += O * OBB_STRUCT.size

    # Sec 8 (optional): hazard_aabbs[H]
    hazard_aabbs: List[Dict[str, Any]] = []
    if has_hazards:
        h_cnt = U32.unpack_from(raw, pos)[0]
        pos += U32.size
        for hi in range(h_cnt):
            rec = HAZARD_AABB_STRUCT.unpack_from(raw, pos)
            pos += HAZARD_AABB_STRUCT.size
            hz = {
                "mins": (float(rec[0]), float(rec[1]), float(rec[2])),
                "maxs": (float(rec[3]), float(rec[4]), float(rec[5])),
                "flags_dmg": int(rec[6]),
            }
            _validate_hazard_aabb(hz, hi)
            hazard_aabbs.append(hz)

    assert pos == len(raw)

    return {
        "mapname": mapname,
        "version": int(ver),
        "bna_bake_sha256": bytes(bna_bake_sha256),
        "bna_area_count": int(bna_area_count),
        "bna_areas_fnv": int(bna_areas_fnv),
        "zone_count": int(Z),
        "exit_count": int(E),
        "obb_count": int(O),
        "hazard_count": len(hazard_aabbs),
        "has_hazard_aabbs": bool(has_hazards),
        "flags": int(flags),
        "bvo1_payload_fnv": int(bvo1_payload_fnv),
        "payload_fnv": int(payload_fnv),
        "area_to_zone": a2z,
        "zones": zones,
        "exits": exits,
        "walk_time": walk_time,
        "threat_vis": threat_vis,
        "clear_frac": clear_frac,
        "visual_obbs": visual_obbs,
        "hazard_aabbs": hazard_aabbs,
    }


def patch_btz_hazards(
    raw: bytes,
    hazard_aabbs: Sequence[Dict[str, Any]],
    *,
    expected_map: Optional[str] = None,
) -> bytes:
    """Attach/replace Section 8 hazard_aabbs on an existing verified BTZ1 blob without re-baking."""
    d = read_btz(raw, expected_map=expected_map)
    return pack_btz(
        mapname=d["mapname"],
        bna_bake_sha256=d["bna_bake_sha256"],
        bna_area_count=d["bna_area_count"],
        bna_areas_fnv=d["bna_areas_fnv"],
        area_to_zone=d["area_to_zone"],
        zones=d["zones"],
        exits=d["exits"],
        walk_time=d["walk_time"],
        threat_vis=d["threat_vis"],
        clear_frac=d["clear_frac"],
        visual_obbs=d["visual_obbs"],
        flags=d["flags"] | HEADER_FLAG_HAS_HAZARD_AABBS,
        hazard_aabbs=hazard_aabbs,
    )


def read_btz_file(
    path: Path | str,
    *,
    expected_map: Optional[str] = None,
    bna_path: Optional[Path | str] = None,
) -> Dict[str, Any]:
    raw = Path(path).read_bytes()
    binding = parse_bna_v4_binding(Path(bna_path).read_bytes()) if bna_path else None
    return read_btz(raw, expected_map=expected_map, bna_binding=binding)


# ------------------------------------------------------------------ Selftest (KG + KB)
def _make_sample_btz_kwargs() -> Dict[str, Any]:
    # 3 zones (odd Z -> exercises 2-byte pad on walk_time and 3-byte pad on vis matrices!),
    # 5 areas (exercises 3-byte pad on area_to_zone), 1 NO_ZONE sentinel, 2 OBBs.
    return {
        "mapname": "mp_selftest",
        "bna_bake_sha256": hashlib.sha256(b"selftest-bna").digest(),
        "bna_area_count": 5,
        "bna_areas_fnv": 0x12345678,
        "area_to_zone": [0, 0, 1, 2, NO_ZONE],
        "zones": [
            {
                "area_count": 2,
                "exit_start": 0,
                "exit_count": 1,
                "flags": ZONE_FLAG_HAS_ROOF | ZONE_FLAG_HAS_OVERLOOK,
                "cover_count": 1,
                "walkable_area": 42000.0,
                "sky_exposure": 0.05,
                "chokiness": 0.40,
                "elevation_advantage": 12.0,
                "openness": 0.35,
                "center": (100.0, 200.0, 0.0),
                "overlook": (120.0, 210.0, 8.0),
                "cover_pos": ((80.0, 190.0, 0.0), (0.0, 0.0, 0.0)),
                "bounds_min": (0.0, 100.0, 0.0),
                "bounds_max": (200.0, 300.0, 16.0),
            },
            {
                "area_count": 1,
                "exit_start": 1,
                "exit_count": 2,
                "flags": 0,
                "cover_count": 2,
                "walkable_area": 85000.0,
                "sky_exposure": 0.95,
                "chokiness": 0.85,
                "elevation_advantage": -20.0,
                "openness": 0.70,
                "center": (400.0, 200.0, 0.0),
                "overlook": (400.0, 200.0, 0.0),
                "cover_pos": ((350.0, 180.0, 0.0), (450.0, 220.0, 0.0)),
                "bounds_min": (200.0, 50.0, 0.0),
                "bounds_max": (600.0, 350.0, 0.0),
            },
            {
                "area_count": 1,
                "exit_start": 3,
                "exit_count": 1,
                "flags": ZONE_FLAG_ELEVATED_DECK | ZONE_FLAG_HAS_OVERLOOK,
                "cover_count": 0,
                "walkable_area": 18000.0,
                "sky_exposure": 1.0,
                "chokiness": 0.10,
                "elevation_advantage": 140.0,
                "openness": 0.90,
                "center": (400.0, 450.0, 140.0),
                "overlook": (400.0, 410.0, 140.0),
                "cover_pos": ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                "bounds_min": (340.0, 400.0, 140.0),
                "bounds_max": (460.0, 500.0, 140.0),
            },
        ],
        "exits": [
            {
                "from_zone": 0,
                "to_zone": 1,
                "link_kind": LINK_WALK,
                "flags": EXIT_FLAG_CHOKE | EXIT_FLAG_ROOF_CUT,
                "center": (200.0, 200.0, 0.0),
                "p0": (200.0, 150.0, 0.0),
                "p1": (200.0, 250.0, 0.0),
                "width_u": 100.0,
                "travel_ds": 15,
            },
            {
                "from_zone": 1,
                "to_zone": 0,
                "link_kind": LINK_WALK,
                "flags": EXIT_FLAG_CHOKE | EXIT_FLAG_ROOF_CUT,
                "center": (200.0, 200.0, 0.0),
                "p0": (200.0, 250.0, 0.0),
                "p1": (200.0, 150.0, 0.0),
                "width_u": 100.0,
                "travel_ds": 15,
            },
            {
                "from_zone": 1,
                "to_zone": 2,
                "link_kind": LINK_LADDER,
                "flags": EXIT_FLAG_ONE_WAY,
                "center": (400.0, 390.0, 70.0),
                "p0": (400.0, 380.0, 0.0),
                "p1": (400.0, 400.0, 140.0),
                "width_u": 32.0,
                "travel_ds": 28,
            },
            {
                "from_zone": 2,
                "to_zone": 1,
                "link_kind": LINK_DROP,
                "flags": EXIT_FLAG_ONE_WAY,
                "center": (400.0, 390.0, 70.0),
                "p0": (400.0, 405.0, 140.0),
                "p1": (400.0, 370.0, 0.0),
                "width_u": 64.0,
                "travel_ds": 8,
            },
        ],
        "walk_time": [
            0, 15, 43,
            15, 0, 28,
            23, 8, 0,
        ],
        # Diagonal internal vis >= 60%, overhang example on 0->1 where threat=180 > clear=110
        "threat_vis": [
            255, 180, 120,
            175, 255, 210,
            160, 240, 255,
        ],
        "clear_frac": [
            250, 110, 80,
            100, 245, 180,
            130, 220, 255,
        ],
        "visual_obbs": [
            {
                "center": (250.0, 200.0, 50.0),
                "axis0": (1.0, 0.0, 0.0),
                "axis1": (0.0, 1.0, 0.0),
                "axis2": (0.0, 0.0, 1.0),
                "half": (2.0, 40.0, 30.0),
                "kind_flags": OBB_KIND_OPAQUE_BLINDS,
            },
            {
                "center": (500.0, 200.0, 40.0),
                "axis0": (1.0, 0.0, 0.0),
                "axis1": (0.0, 1.0, 0.0),
                "axis2": (0.0, 0.0, 1.0),
                "half": (25.0, 25.0, 35.0),
                "kind_flags": OBB_KIND_SEMI_OPAQUE_FOLIAGE | OBB_FLAG_IS_SMODEL,
            },
        ],
        "flags": HEADER_FLAG_HAS_BVO1_FOLDED,
    }


def _expect_err(label: str, fn) -> None:
    try:
        fn()
    except BtzError:
        return
    raise AssertionError(f"KB case {label!r} unexpectedly succeeded")


def run_selftest() -> None:
    # KG1: round-trip pack -> read with odd Z=3, non-4-aligned area_count=5, NO_ZONE, 2 OBBs
    kw = _make_sample_btz_kwargs()
    raw = pack_btz(**kw)
    # Exact hand-worked byte length:
    # Header=140, Sec1=5+3=8, Sec2=3*100=300, Sec3=4*48=192,
    # Sec4=9*2+2=20, Sec5=9+3=12, Sec6=9+3=12, Sec7=2*64=128 => total = 812 B
    assert len(raw) == 812, f"expected 812 B, got {len(raw)}"
    parsed = read_btz(raw, expected_map="mp_selftest")
    assert parsed["zone_count"] == 3
    assert parsed["exit_count"] == 4
    assert parsed["obb_count"] == 2
    assert parsed["area_to_zone"] == [0, 0, 1, 2, NO_ZONE]
    assert parsed["walk_time"] == kw["walk_time"]
    assert parsed["threat_vis"] == kw["threat_vis"]
    assert parsed["clear_frac"] == kw["clear_frac"]

    # KG2: OBB slab parity (kind=0 NO inside-skip; kind=1/2 inside -> RAY_DEGRADED matching botnav_eyes.hpp)
    obbs = parsed["visual_obbs"]
    assert test_obb_segment((200.0, 200.0, 50.0), (300.0, 200.0, 50.0), obbs) == RAY_BLOCKED
    assert test_obb_segment((250.0, 200.0, 50.0), (300.0, 200.0, 50.0), obbs) == RAY_BLOCKED
    assert test_obb_segment((400.0, 200.0, 40.0), (600.0, 200.0, 40.0), obbs) == RAY_DEGRADED
    assert test_obb_segment((500.0, 200.0, 40.0), (600.0, 200.0, 40.0), obbs) == RAY_DEGRADED
    assert test_obb_segment((200.0, 350.0, 50.0), (300.0, 350.0, 50.0), obbs) == RAY_CLEAR
    # Verify kind=1 dense hedge: outside -> RAY_BLOCKED, inside -> RAY_DEGRADED
    hedge_obb = dict(obbs[1], kind=OBB_KIND_DENSE_HEDGE)
    assert test_obb_segment((400.0, 200.0, 40.0), (600.0, 200.0, 40.0), [hedge_obb]) == RAY_BLOCKED
    assert test_obb_segment((500.0, 200.0, 40.0), (600.0, 200.0, 40.0), [hedge_obb]) == RAY_DEGRADED

    # KG3: Boundary MAX_ZONES = 255 (valid zone IDs 0..254, NO_ZONE = 0xFF distinct)
    z255 = []
    for zi in range(255):
        z255.append({
            "area_count": 1, "exit_start": 0, "exit_count": 0, "flags": 0, "cover_count": 0,
            "walkable_area": 100.0, "sky_exposure": 0.0, "chokiness": 0.0,
            "elevation_advantage": 0.0, "openness": 0.0,
            "center": (0.0, 0.0, 0.0), "overlook": (0.0, 0.0, 0.0),
            "cover_pos": ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            "bounds_min": (0.0, 0.0, 0.0), "bounds_max": (1.0, 1.0, 1.0),
        })
    wt255 = [WALK_UNREACHABLE] * (255 * 255)
    for zi in range(255):
        wt255[zi * 255 + zi] = 0
    raw255 = pack_btz(
        mapname="mp_max255",
        bna_bake_sha256=b"\x11" * 32,
        bna_area_count=256,
        bna_areas_fnv=1,
        area_to_zone=list(range(255)) + [NO_ZONE],
        zones=z255,
        exits=[],
        walk_time=wt255,
        threat_vis=[0] * (255 * 255),
        clear_frac=[0] * (255 * 255),
    )
    p255 = read_btz(raw255, expected_map="mp_max255")
    assert p255["zone_count"] == 255 and p255["area_to_zone"][255] == NO_ZONE

    # KB1: Z=256 rejected (would collide with NO_ZONE=0xFF)
    _expect_err("Z=256", lambda: pack_btz(
        mapname="mp_bad256", bna_bake_sha256=b"\x11" * 32, bna_area_count=1,
        bna_areas_fnv=1, area_to_zone=[0], zones=z255 + [z255[0]], exits=[],
        walk_time=[0] * (256 * 256), threat_vis=[0] * (256 * 256), clear_frac=[0] * (256 * 256),
    ))

    # KB2: clear_frac > threat_vis rejected both at pack and at read
    bad_cf = dict(kw)
    bad_cf["clear_frac"] = [250, 200, 80, 100, 245, 180, 130, 220, 255]
    _expect_err("clear_frac > threat_vis (pack)", lambda: pack_btz(**bad_cf))

    # KB3: corrupted payload byte rejected by payload_fnv
    corrupt = bytearray(raw)
    corrupt[HEADER_SIZE] ^= 0x01
    _expect_err("corrupted payload FNV", lambda: read_btz(bytes(corrupt)))

    # KB4: non-zero pad byte (even with recomputed payload_fnv!) rejected fail-closed
    bad_pad = bytearray(raw)
    bad_pad[HEADER_SIZE + 5] = 0xAA  # pad byte after 5-byte area_to_zone
    new_pfnv = fnv1a(bytes(bad_pad[HEADER_SIZE:]))
    struct.pack_into("<I", bad_pad, HEADER_BODY.size - 4, new_pfnv)
    struct.pack_into("<I", bad_pad, HEADER_BODY.size, fnv1a(bytes(bad_pad[: HEADER_BODY.size])))
    _expect_err("non-zero pad byte", lambda: read_btz(bytes(bad_pad)))

    # KB5: BNA hash mismatch rejected fail-closed
    _expect_err("BNA sha mismatch", lambda: read_btz(
        raw,
        bna_binding={
            "map": "mp_selftest",
            "bna_bake_sha256": b"\x99" * 32,
            "bna_area_count": 5,
            "bna_areas_fnv": 0x12345678,
        },
    ))

    # KB6: corrupted header FNV rejected
    bad_hdr = bytearray(raw)
    bad_hdr[10] ^= 0x01
    _expect_err("corrupted header FNV", lambda: read_btz(bytes(bad_hdr)))

    # KB7: zone area_count mismatch vs area_to_zone rejected
    bad_ac = dict(kw)
    bad_ac["zones"] = [dict(z) for z in kw["zones"]]
    bad_ac["zones"][0]["area_count"] = 1  # area_to_zone has two 0s
    _expect_err("area_count mismatch", lambda: pack_btz(**bad_ac))

    # KG4: Optional Section 8 hazard_aabbs round-trip + patch_btz_hazards (< 128 B for 1..4 AABBs)
    hz_sample = [
        {"mins": (-5632.0, 2176.0, -3504.0), "maxs": (2256.0, 10736.0, 2560.0), "flags_dmg": HAZARD_FLAG_LETHAL | 5000},
    ]
    raw_hz = patch_btz_hazards(raw, hz_sample, expected_map="mp_selftest")
    assert len(raw_hz) == 812 + 4 + 28, f"expected 844 B with 1 hazard, got {len(raw_hz)}"
    p_hz = read_btz(raw_hz, expected_map="mp_selftest")
    assert p_hz["has_hazard_aabbs"] and p_hz["hazard_count"] == 1
    assert p_hz["hazard_aabbs"][0]["maxs"] == (2256.0, 10736.0, 2560.0)

    # KB8: Inverted hazard AABB (mins > maxs) rejected fail-closed
    _expect_err("inverted hazard AABB", lambda: patch_btz_hazards(
        raw, [{"mins": (10.0, 0.0, 0.0), "maxs": (5.0, 1.0, 1.0), "flags_dmg": HAZARD_FLAG_LETHAL | 500}],
    ))

    print("btz.py --selftest PASS (4 KG + 8 KB, 812 B roundtrip + 844 B hazard ext + MAX_ZONES=255 + OBB parity)")


def main() -> int:
    ap = argparse.ArgumentParser(description="BTZ1 v1 binary verifier and selftest")
    ap.add_argument("--selftest", action="store_true", help="Run KG + KB selftests")
    ap.add_argument("--verify", nargs="+", metavar="PATH", help="Verify MAP.btz [MAP.bna]")
    args = ap.parse_args()

    if args.selftest:
        run_selftest()
        return 0

    if args.verify:
        btz_path = Path(args.verify[0])
        bna_path = Path(args.verify[1]) if len(args.verify) >= 2 else None
        data = read_btz_file(btz_path, bna_path=bna_path)
        assigned = sum(1 for z in data["area_to_zone"] if z != NO_ZONE)
        Z = data["zone_count"]
        min_self = min(data["clear_frac"][z * Z + z] for z in range(Z)) / 255.0
        print(
            f"OK {btz_path.name}: map={data['mapname']} Z={Z} E={data['exit_count']} "
            f"O={data['obb_count']} areas={assigned}/{data['bna_area_count']} "
            f"min_self_clear={min_self:.3f} size={btz_path.stat().st_size} B"
        )
        return 0

    ap.print_help()
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
