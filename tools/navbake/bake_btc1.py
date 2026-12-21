#!/usr/bin/env python3
"""Offline Tactical Sidecar Baker (.ff + .bna + .btz + movement-worlds -> <map>.btc1)
for docs/plans/low-cover-and-routes.md Stage 2 ().

Builds compact, fail-closed <map>.btc1 binary sidecars bound to <map>.bna via bna_bake_sha256 + FNV-1a:
  Header (128 bytes, little-endian):
    magic="BTC1", version=1, flags=0, payload_fnv1a, bna_bake_sha256[32], mapname[32],
    btz_zone_count, bna_portal_count, low_cover_count, portal_mask_count, off_angle_count,
    source_ff_tag, btz_header_fnv, btz_payload_fnv, reserved[16]=0
  Section 1 — Verified Low-Cover Spots (20 bytes each, up to 8 per BTZ zone):
    pos[3] f32, zone_id u16, cover_mask_8 u8, shoot_mask_8 u8, flags u16, cover_top_dz_q u16
  Section 2 — 16-Sector Portal Obstacle-Occlusion Masks (4 bytes per .bna portal):
    mask_left_16 u16, mask_right_16 u16
  Section 3 — Off-Angle & Concealment Spots (24 bytes each, up to 6 per BTZ zone):
    pos[3] f32, zone_id u16, watch_exit_idx u16, approach_offset_deg u16, flags u16,
    watch_sector_8 u8, score_u8 u8, reserved u16

Usage (engine-host venv):
    P=python
    $P tools/navbake/bake_btc1.py --selftest
    $P tools/navbake/bake_btc1.py mp_terminal_cls --out out/mp_terminal_cls.btc1 --overlay out/mp_terminal_cls-overlay.html
"""
from __future__ import annotations

import argparse
import ctypes
import html
import json
import math
import re
import struct
import sys
import zlib
from collections import Counter, defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

REPO = Path(__file__).resolve().parents[2]
for _p in (REPO / "tools", REPO / "tools" / "enginehost", REPO / "tools" / "navbake", REPO / "tools" / "navbake" / "poly"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

# ------------------------------------------------------------------ BTC1 Locked Wire Format (v1 + v2)
BTC1_MAGIC = b"BTC1"
BTC1_VERSION_V1 = 1
BTC1_VERSION = 2
BTC1_HEADER_FMT = "<4sIII32s32sIIIIIIIIII8s"
BTC1_LOW_FMT = "<3fHBBHH"
BTC1_PORTAL_FMT = "<HH"
BTC1_OFF_FMT = "<3fHHHHBBH"
BTC1_VANTAGE_FMT = "<6fIHHHHHBB"
BTC1_VANTAGE_VIS_FMT = "<HBB"

BTC1_HEADER_SIZE = struct.calcsize(BTC1_HEADER_FMT)        # 128
BTC1_LOW_SIZE = struct.calcsize(BTC1_LOW_FMT)              # 20
BTC1_PORTAL_SIZE = struct.calcsize(BTC1_PORTAL_FMT)        # 4
BTC1_OFF_SIZE = struct.calcsize(BTC1_OFF_FMT)              # 24
BTC1_VANTAGE_SIZE = struct.calcsize(BTC1_VANTAGE_FMT)      # 40
BTC1_VANTAGE_VIS_SIZE = struct.calcsize(BTC1_VANTAGE_VIS_FMT)  # 4

assert BTC1_HEADER_SIZE == 128
assert BTC1_LOW_SIZE == 20
assert BTC1_PORTAL_SIZE == 4
assert BTC1_OFF_SIZE == 24
assert BTC1_VANTAGE_SIZE == 40
assert BTC1_VANTAGE_VIS_SIZE == 4

# Section 1 flags
LOW_FLAG_SOLID_BSP = 0x0001
LOW_FLAG_VERIFIED_SMODEL = 0x0002
LOW_FLAG_VEHICLE_HULL = 0x0004
LOW_FLAG_HAS_FALLBACK = 0x0008

# Section 3 flags
OFF_FLAG_ARCH_ROOF = 0x0001
OFF_FLAG_WALL_ALCOVE = 0x0002
OFF_FLAG_TALL_GRASS = 0x0004
OFF_FLAG_HAS_FALLBACK = 0x0008

# Section 4 — Elevated Vantage Posts flags (BTC1 v2)
VANTAGE_HIGH_GROUND = 0x0001
VANTAGE_SILL_COVER = 0x0002
VANTAGE_CROUCH_SHOOT = 0x0004
VANTAGE_HAS_DROP = 0x0008
VANTAGE_BREAKABLE_GLASS = 0x0010
VANTAGE_ROOF_SHELTER = 0x0020
VANTAGE_NARROW_LEDGE = 0x0040
VANTAGE_VALID_FLAGS = (
    VANTAGE_HIGH_GROUND | VANTAGE_SILL_COVER | VANTAGE_CROUCH_SHOOT |
    VANTAGE_HAS_DROP | VANTAGE_BREAKABLE_GLASS | VANTAGE_ROOF_SHELTER |
    VANTAGE_NARROW_LEDGE
)

# Section 4B — Per-sightline flags (u8)
VANTAGE_VIS_BREAKABLE_GLASS = 0x01
VANTAGE_VIS_CROUCH_CLEAR = 0x02
VANTAGE_VIS_VALID_FLAGS = VANTAGE_VIS_BREAKABLE_GLASS | VANTAGE_VIS_CROUCH_CLEAR

MAX_LOW_PER_ZONE = 8
MAX_OFF_PER_ZONE = 6
MAX_VANTAGE_PER_ZONE = 4
MAX_TARGETS_PER_VANTAGE = 12
VANTAGE_DEDUP_DIST = 68.0
VANTAGE_MAX_CONE_DEG = 50.0
VANTAGE_CONE_COS_STRICT = math.cos(math.radians(49.5))  # 0.5 deg margin against float32 quantization
VANTAGE_FACING_DEDUP_COS = math.cos(math.radians(50.0))
VANTAGE_INDOOR_SKY_MAX = 0.35
VANTAGE_INDOOR_DOORWAY_DIST = 320.0
VANTAGE_INDOOR_REAR_DIST = 600.0
VANTAGE_INDOOR_REAR_DOT_MAX = 0.15
NO_EXIT_IDX = 0xFFFF

# Vantage-specific crouch heights (Eye 60/40 u, Muzzle 52/32 u)
VANTAGE_EYE_CROUCH_Z = 40.0
VANTAGE_MUZZLE_CROUCH_Z = 32.0

# Dead-end mantle perch exclusion thresholds (reject tiny single-entry mantle/drop traps)
DEAD_END_PERCH_MAX_AREA_U2 = 2600.0
DEAD_END_PERCH_MAX_WIDTH_U = 42.0
LINK_KIND_DROP = 1
LINK_KIND_PANE = 2
LINK_KIND_MANTLE = 3
LINK_KIND_LADDER = 4
LINK_KIND_RUNOFF = 8

# Verified IW5 collision contents & surface constants (Plan v2 Sec 2 & 5)
CONTENTS_SOLID = 0x00000001
CONTENTS_FOLIAGE = 0x00000002
CONTENTS_GLASS = 0x00000010
CONTENTS_OPAQUE_SIGHT = 0x00001000
CONTENTS_CLIPSHOT = 0x00002000
CONTENTS_MESH_SKIP = 0x00030000
CONTENTS_SMODEL = 0x00800000
VISUAL_SOLID_BITS = CONTENTS_SOLID | CONTENTS_OPAQUE_SIGHT | CONTENTS_SMODEL  # 0x801001
GLASS_SURF_TYPE = 9

# Geometry constants
BODY_R = 15.0
EYE_STAND_Z = 60.0
MUZZLE_STAND_Z = 52.0
EYE_CROUCH_Z = 44.0
CHEST_CROUCH_Z = 28.0
SHOULDER_CROUCH_Z = 36.0
SHOULDER_HALF_W = 9.0
COVER_TOP_MIN = 30.0
COVER_TOP_MAX = 58.0
VEHICLE_SILL_MAX = 46.0

# .ff material / model classifiers
_NON_OPAQUE_MAT_RE = re.compile(
    r"(glass|window|wire|chainlink|fence|grate|grille|mesh|grid|alpha_fence|rail|"
    r"decal|_dec($|_)|shadow|poster|paper|stain|grime|blood|crack|graffiti|sign|"
    r"sky|caulk|clip|trigger|nodraw|water|puddle|foliage|leaf|leaves|grass|weed|fern|bush|shrub|hedge)",
    re.IGNORECASE,
)
_FENCE_OR_GLASS_MODEL_RE = re.compile(
    r"(fence|chainlink|wire|grate|grille|glass|window|railing|lattice|barbed|mesh_)",
    re.IGNORECASE,
)
_VEHICLE_MODEL_RE = re.compile(
    r"(^veh_|vehicle_|car_|truck|van|sedan|taxi|suv|jeep|humvee|bus_)",
    re.IGNORECASE,
)
_VEHICLE_NO_CABIN_RE = re.compile(
    r"(cart|wheel|trailer|pallet|flatbed)",
    re.IGNORECASE,
)
_TALL_GRASS_MODEL_RE = re.compile(
    r"(grass|weed|fern|bush|shrub|hedge)",
    re.IGNORECASE,
)
_GRASS_EXCLUDE_RE = re.compile(
    r"(ground|litter|leaf_ground|leaves_ground|decal|flower_pot|pot|planter|vista|_distant|tree_|tuft_tallnarrow)",
    re.IGNORECASE,
)


def is_tall_grass_smodel(name: str, height: float, max_xy: float) -> bool:
    """True only for dense crouching-height concealment grass/foliage (>= 40 u, excluding narrow desert tufts)."""
    if not _TALL_GRASS_MODEL_RE.search(name) or _GRASS_EXCLUDE_RE.search(name):
        return False
    return height >= 40.0 and max_xy <= 260.0


def is_fence_or_glass_smodel(name: str, height: float) -> bool:
    """True for standing see-through fences/windows/railings (>= 24 u); ignores flat floor debris (broken glass piles, ground wires)."""
    return bool(_FENCE_OR_GLASS_MODEL_RE.search(name)) and height >= 24.0
_DECAL_OR_FX_MODEL_RE = re.compile(
    r"(decal|paper|trash|litter|rope|cable|wire|lamp|light_bulb|sign_hanging|poster|vista|_distant|sky|tree_)",
    re.IGNORECASE,
)
_EXPLOSIVE_ENT_RE = re.compile(
    r"(destructible_vehicle|explodable_barrel|barrel_benzin|destruct_mtl_barrel|propane|car_exp|"
    r"destructible_transformer|destructible_gas|fuel_tank|destructible_toy)",
    re.IGNORECASE,
)
_NON_HAZARD_TOY_RE = re.compile(
    r"(flatscreen_tv|tubetv|light_fluo|ceiling_fan|wallfan|chicken|electricalbox|filecabinet|locker|trashcan|trashbin|trash_bin|airconditioner)",
    re.IGNORECASE,
)
_ORIGIN_RE = re.compile(rb'(?:"origin"|\b1669)\s+"(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)"')

DEFAULT_BNA_FMT = "{}.bna"
DEFAULT_BTZ_FMT = "{}.btz"


def fnv1a_32(data: bytes) -> int:
    h = 2166136261
    for b in data:
        h ^= b
        h = (h * 16777619) & 0xFFFFFFFF
    return h


# ------------------------------------------------------------------ BTC1 Pack / Unpack (Fail-Closed, v1 & v2)
def pack_btc1(
    mapname: str,
    bna_bake_sha256: bytes,
    btz_zone_count: int,
    bna_portal_count: int,
    low_cover: Sequence[dict],
    portal_masks: Sequence[Tuple[int, int]],
    off_angles: Sequence[dict],
    source_ff_tag: int = 0,
    btz_header_fnv: int = 0,
    btz_payload_fnv: int = 0,
    vantages: Optional[Sequence[dict]] = None,
    version: int = BTC1_VERSION,
) -> bytes:
    """Serialize validated Tactical Positioning v2 records into locked BTC1 v1 or v2 bytes."""
    if version not in (BTC1_VERSION_V1, BTC1_VERSION):
        raise ValueError(f"unsupported BTC1 version: {version}")
    if version == BTC1_VERSION_V1 and vantages:
        raise ValueError("BTC1 v1 cannot carry Section 4 vantages")
    name_b = mapname.encode("ascii")
    if not name_b or len(name_b) >= 32:
        raise ValueError(f"invalid BTC1 mapname: {mapname!r}")
    if not isinstance(bna_bake_sha256, (bytes, bytearray)) or len(bna_bake_sha256) != 32:
        raise ValueError("bna_bake_sha256 must be 32 bytes")
    if btz_zone_count <= 0 or btz_zone_count > 65535:
        raise ValueError(f"invalid btz_zone_count: {btz_zone_count}")
    if bna_portal_count < 0 or bna_portal_count > 0xFFFFFFFF:
        raise ValueError(f"invalid bna_portal_count: {bna_portal_count}")
    if len(portal_masks) not in (0, bna_portal_count):
        raise ValueError(f"portal_masks len {len(portal_masks)} must be 0 or {bna_portal_count}")

    parts: List[bytes] = []
    # Section 1: Low cover (sorted deterministically by zone_id, then position)
    low_sorted = sorted(
        low_cover,
        key=lambda r: (int(r["zone_id"]), -bin(int(r["cover_mask_8"]) & int(r["shoot_mask_8"])).count("1"),
                       round(float(r["pos"][0]), 2), round(float(r["pos"][1]), 2)),
    )
    for r in low_sorted:
        p = r["pos"]
        if len(p) != 3 or not all(math.isfinite(float(v)) for v in p):
            raise ValueError(f"non-finite low_cover pos: {p}")
        z = int(r["zone_id"])
        if not (0 <= z < btz_zone_count):
            raise ValueError(f"low_cover zone_id {z} out of range [0, {btz_zone_count})")
        cm = int(r["cover_mask_8"]) & 0xFF
        sm = int(r["shoot_mask_8"]) & 0xFF
        fl = int(r["flags"]) & 0xFFFF
        top_q = max(0, min(65535, int(round(float(r.get("cover_top_dz", 40.0)) * 4.0))))
        parts.append(struct.pack(BTC1_LOW_FMT, float(p[0]), float(p[1]), float(p[2]), z, cm, sm, fl, top_q))

    # Section 2: Portal masks (in exact .bna portal index order)
    for ml, mr in portal_masks:
        parts.append(struct.pack(BTC1_PORTAL_FMT, int(ml) & 0xFFFF, int(mr) & 0xFFFF))

    # Section 3: Off-angle & concealment spots (sorted deterministically)
    off_sorted = sorted(
        off_angles,
        key=lambda r: (int(r["zone_id"]), -int(r["score_u8"]),
                       round(float(r["pos"][0]), 2), round(float(r["pos"][1]), 2)),
    )
    for r in off_sorted:
        p = r["pos"]
        if len(p) != 3 or not all(math.isfinite(float(v)) for v in p):
            raise ValueError(f"non-finite off_angle pos: {p}")
        z = int(r["zone_id"])
        if not (0 <= z < btz_zone_count):
            raise ValueError(f"off_angle zone_id {z} out of range [0, {btz_zone_count})")
        wx = int(r["watch_exit_idx"]) & 0xFFFF
        deg = max(0, min(180, int(round(float(r["approach_offset_deg"])))))
        fl = int(r["flags"]) & 0xFFFF
        sec = int(r.get("watch_sector_8", 0)) & 0x07
        sc = max(0, min(255, int(r["score_u8"])))
        parts.append(struct.pack(BTC1_OFF_FMT, float(p[0]), float(p[1]), float(p[2]), z, wx, deg, fl, sec, sc, 0))

    # Section 4 (v2 only): Elevated Vantage Posts (4A) + Sparse Forward Sightlines (4B)
    vant_list = list(vantages or ()) if version >= BTC1_VERSION else []
    vant_sorted = sorted(
        vant_list,
        key=lambda r: (int(r["zone_id"]), -int(r.get("pie_score_u8", 0)),
                       round(float(r["stand_pos"][0]), 2), round(float(r["stand_pos"][1]), 2)),
    )
    vant_post_bytes: List[bytes] = []
    vant_vis_bytes: List[bytes] = []
    vis_cursor = 0
    for r in vant_sorted:
        sp = r["stand_pos"]
        wp = r["window_aim_pos"]
        if len(sp) != 3 or not all(math.isfinite(float(v)) for v in sp):
            raise ValueError(f"non-finite vantage stand_pos: {sp}")
        if len(wp) != 3 or not all(math.isfinite(float(v)) for v in wp):
            raise ValueError(f"non-finite vantage window_aim_pos: {wp}")
        z = int(r["zone_id"])
        if not (0 <= z < btz_zone_count):
            raise ValueError(f"vantage zone_id {z} out of range [0, {btz_zone_count})")
        fl = int(r["flags"])
        if fl < 0 or (fl & ~VANTAGE_VALID_FLAGS) != 0:
            raise ValueError(f"invalid vantage flags: {fl:#x}")
        drop_q = max(0, min(65535, int(round(max(0.0, float(r.get("drop_height_u", 0.0))) * 4.0))))
        sill_q = max(0, min(65535, int(round(max(0.0, float(r.get("sill_top_dz", 0.0))) * 4.0))))
        pie_sc = max(0, min(255, int(r.get("pie_score_u8", 0))))
        exp_m8 = int(r.get("exposed_mask_8", 0)) & 0xFF
        tgts_raw = r.get("targets", ())
        if not tgts_raw:
            raise ValueError(f"vantage in zone {z} has empty targets slice")
        tgts_sorted = sorted(tgts_raw, key=lambda t: int(t["target_zone"]))
        seen_tz = set()
        for t in tgts_sorted:
            tz = int(t["target_zone"])
            if not (0 <= tz < btz_zone_count) or tz == z or tz in seen_tz:
                raise ValueError(f"invalid/duplicate vantage target_zone {tz} for post zone {z}")
            seen_tz.add(tz)
            if "vis_frac_u8" in t:
                vf_u8 = int(t["vis_frac_u8"])
            else:
                vf_u8 = int(round(float(t["vis_frac"]) * 255.0))
            if not (1 <= vf_u8 <= 255):
                raise ValueError(f"vantage vis_frac_u8 {vf_u8} out of [1, 255]")
            vfl = int(t.get("vis_flags", 0))
            if vfl < 0 or (vfl & ~VANTAGE_VIS_VALID_FLAGS) != 0:
                raise ValueError(f"invalid vantage vis_flags: {vfl:#x}")
            vant_vis_bytes.append(struct.pack(BTC1_VANTAGE_VIS_FMT, tz, vf_u8, vfl))
        vcnt = len(tgts_sorted)
        if vcnt > 65535:
            raise ValueError(f"vantage vis_count overflow: {vcnt}")
        vant_post_bytes.append(struct.pack(
            BTC1_VANTAGE_FMT,
            float(sp[0]), float(sp[1]), float(sp[2]),
            float(wp[0]), float(wp[1]), float(wp[2]),
            vis_cursor, vcnt, z, fl, drop_q, sill_q, pie_sc, exp_m8,
        ))
        vis_cursor += vcnt

    if version >= BTC1_VERSION:
        parts.extend(vant_post_bytes)
        parts.extend(vant_vis_bytes)

    payload = b"".join(parts)
    fnv = fnv1a_32(payload)
    hdr = struct.pack(
        BTC1_HEADER_FMT,
        BTC1_MAGIC,
        version,
        0,
        fnv,
        bytes(bna_bake_sha256),
        name_b.ljust(32, b"\x00"),
        btz_zone_count,
        bna_portal_count,
        len(low_sorted),
        len(portal_masks),
        len(off_sorted),
        source_ff_tag & 0xFFFFFFFF,
        btz_header_fnv & 0xFFFFFFFF,
        btz_payload_fnv & 0xFFFFFFFF,
        len(vant_sorted),
        vis_cursor,
        b"\x00" * 8,
    )
    return hdr + payload


def unpack_btc1(
    data: bytes,
    expected_map: Optional[str] = None,
    expected_bna_sha: Optional[bytes] = None,
    expected_zone_count: Optional[int] = None,
    expected_portal_count: Optional[int] = None,
    expected_btz_header_fnv: Optional[int] = None,
    expected_btz_payload_fnv: Optional[int] = None,
) -> dict:
    """Fail-closed BTC1 v1/v2 parser mirroring the Stage 3/4 C++ loader and Map Viewer reader."""
    if len(data) < BTC1_HEADER_SIZE:
        raise ValueError("BTC1 too small for header")
    (magic, ver, flags, fnv, bna_sha, raw_map, z_cnt, p_cnt,
     n_low, n_port, n_off, ff_tag, btz_h_fnv, btz_p_fnv,
     n_vant, n_vvis, reserved) = struct.unpack_from(BTC1_HEADER_FMT, data, 0)
    if magic != BTC1_MAGIC:
        raise ValueError(f"bad BTC1 magic: {magic!r}")
    if ver not in (BTC1_VERSION_V1, BTC1_VERSION):
        raise ValueError(f"bad BTC1 version: {ver}")
    if flags != 0 or any(b != 0 for b in reserved):
        raise ValueError("non-zero BTC1 header flags or reserved bytes")
    if ver == BTC1_VERSION_V1 and (n_vant != 0 or n_vvis != 0):
        raise ValueError("non-zero BTC1 v1 reserved vantage counts")
    if n_port not in (0, p_cnt):
        raise ValueError(f"BTC1 portal_mask_count {n_port} incompatible with bna_portal_count {p_cnt}")
    want_sz = (
        BTC1_HEADER_SIZE
        + n_low * BTC1_LOW_SIZE
        + n_port * BTC1_PORTAL_SIZE
        + n_off * BTC1_OFF_SIZE
        + n_vant * BTC1_VANTAGE_SIZE
        + n_vvis * BTC1_VANTAGE_VIS_SIZE
    )
    if len(data) != want_sz:
        raise ValueError(f"BTC1 size mismatch: got {len(data)}, expected {want_sz}")
    mapname = raw_map.split(b"\x00", 1)[0].decode("ascii")
    if expected_map is not None and mapname != expected_map:
        raise ValueError(f"BTC1 mapname {mapname!r} != expected {expected_map!r}")
    if expected_bna_sha is not None and bna_sha != expected_bna_sha:
        raise ValueError("BTC1 bna_bake_sha256 mismatch")
    if expected_zone_count is not None and z_cnt != expected_zone_count:
        raise ValueError(f"BTC1 zone_count {z_cnt} != expected {expected_zone_count}")
    if expected_portal_count is not None and p_cnt != expected_portal_count:
        raise ValueError(f"BTC1 portal_count {p_cnt} != expected {expected_portal_count}")
    if expected_btz_header_fnv is not None and btz_h_fnv != (expected_btz_header_fnv & 0xFFFFFFFF):
        raise ValueError(f"BTC1 btz_header_fnv {btz_h_fnv:#010x} != expected {expected_btz_header_fnv:#010x}")
    if expected_btz_payload_fnv is not None and btz_p_fnv != (expected_btz_payload_fnv & 0xFFFFFFFF):
        raise ValueError(f"BTC1 btz_payload_fnv {btz_p_fnv:#010x} != expected {expected_btz_payload_fnv:#010x}")

    payload = data[BTC1_HEADER_SIZE:]
    if fnv1a_32(payload) != fnv:
        raise ValueError("BTC1 payload FNV-1a mismatch")

    off = BTC1_HEADER_SIZE
    low_cover = []
    for _ in range(n_low):
        x, y, z, zid, cm, sm, fl, top_q = struct.unpack_from(BTC1_LOW_FMT, data, off)
        off += BTC1_LOW_SIZE
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            raise ValueError("BTC1 non-finite low_cover pos")
        if zid >= z_cnt:
            raise ValueError(f"BTC1 low_cover zone_id {zid} >= {z_cnt}")
        low_cover.append({
            "pos": (x, y, z), "zone_id": zid, "cover_mask_8": cm, "shoot_mask_8": sm,
            "flags": fl, "cover_top_dz": top_q * 0.25,
        })

    portal_masks = []
    for _ in range(n_port):
        ml, mr = struct.unpack_from(BTC1_PORTAL_FMT, data, off)
        off += BTC1_PORTAL_SIZE
        portal_masks.append((ml, mr))

    off_angles = []
    for _ in range(n_off):
        x, y, z, zid, wx, deg, fl, sec, sc, res0 = struct.unpack_from(BTC1_OFF_FMT, data, off)
        off += BTC1_OFF_SIZE
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            raise ValueError("BTC1 non-finite off_angle pos")
        if zid >= z_cnt or deg > 180 or res0 != 0:
            raise ValueError(f"BTC1 invalid off_angle record: zid={zid}, deg={deg}, res={res0}")
        off_angles.append({
            "pos": (x, y, z), "zone_id": zid, "watch_exit_idx": wx, "approach_offset_deg": deg,
            "flags": fl, "watch_sector_8": sec, "score_u8": sc,
        })

    # Section 4A + 4B (v2 only)
    vant_raw = []
    expected_first = 0
    for _ in range(n_vant):
        (sx, sy, sz, wx, wy, wz, vfirst, vcnt, zid, fl, drop_q, sill_q, pie_sc, exp_m8) = struct.unpack_from(
            BTC1_VANTAGE_FMT, data, off
        )
        off += BTC1_VANTAGE_SIZE
        if not all(math.isfinite(v) for v in (sx, sy, sz, wx, wy, wz)):
            raise ValueError("BTC1 non-finite vantage pos")
        if zid >= z_cnt or (fl & ~VANTAGE_VALID_FLAGS) != 0:
            raise ValueError(f"BTC1 invalid vantage record: zid={zid}, fl={fl:#x}")
        if vcnt < 1 or vfirst != expected_first or vfirst + vcnt > n_vvis:
            raise ValueError(f"BTC1 invalid vantage vis slice: first={vfirst}, cnt={vcnt}, expected={expected_first}, total={n_vvis}")
        expected_first += vcnt
        vant_raw.append({
            "stand_pos": (sx, sy, sz), "window_aim_pos": (wx, wy, wz),
            "zone_id": zid, "flags": fl,
            "drop_height_u": drop_q * 0.25, "sill_top_dz": sill_q * 0.25,
            "pie_score_u8": pie_sc, "exposed_mask_8": exp_m8,
            "vis_first": vfirst, "vis_count": vcnt,
        })
    if expected_first != n_vvis:
        raise ValueError(f"BTC1 trailing unreferenced vantage_vis rows: used {expected_first} != {n_vvis}")

    vis_all = []
    for _ in range(n_vvis):
        tz, vf_u8, vfl = struct.unpack_from(BTC1_VANTAGE_VIS_FMT, data, off)
        off += BTC1_VANTAGE_VIS_SIZE
        if tz >= z_cnt or vf_u8 < 1 or (vfl & ~VANTAGE_VIS_VALID_FLAGS) != 0:
            raise ValueError(f"BTC1 invalid vantage_vis record: tz={tz}, vf={vf_u8}, vfl={vfl:#x}")
        vis_all.append({
            "target_zone": tz, "vis_frac_u8": vf_u8, "vis_frac": vf_u8 / 255.0, "vis_flags": vfl,
        })

    vantages = []
    for vr in vant_raw:
        sl = vis_all[vr["vis_first"]:vr["vis_first"] + vr["vis_count"]]
        prev_tz = -1
        for t in sl:
            if t["target_zone"] == vr["zone_id"] or t["target_zone"] <= prev_tz:
                raise ValueError(f"BTC1 unsorted/self vantage target_zone {t['target_zone']} in zone {vr['zone_id']}")
            prev_tz = t["target_zone"]
        vantages.append({
            "stand_pos": vr["stand_pos"], "window_aim_pos": vr["window_aim_pos"],
            "zone_id": vr["zone_id"], "flags": vr["flags"],
            "drop_height_u": vr["drop_height_u"], "sill_top_dz": vr["sill_top_dz"],
            "pie_score_u8": vr["pie_score_u8"], "exposed_mask_8": vr["exposed_mask_8"],
            "targets": sl,
        })

    return {
        "mapname": mapname, "version": ver, "bna_bake_sha256": bna_sha,
        "btz_zone_count": z_cnt, "bna_portal_count": p_cnt,
        "source_ff_tag": ff_tag, "payload_fnv1a": fnv,
        "btz_header_fnv": btz_h_fnv, "btz_payload_fnv": btz_p_fnv,
        "low_cover": low_cover, "portal_masks": portal_masks, "off_angles": off_angles,
        "vantages": vantages,
    }


def read_btc1_v2(path: Path, **expected_kwargs) -> dict:
    """Convenience shared reader for Map Viewer and offline tools (supports both v1 and v2)."""
    return unpack_btc1(Path(path).read_bytes(), **expected_kwargs)


# ------------------------------------------------------------------ .ff Visual Geometry Index
class BoxGrid:
    """Fast 2D spatial hash over AABBs/OBBs for visual-truth hit-point verification."""

    def __init__(self, boxes: List[dict], cell: float = 128.0):
        self.boxes = boxes
        self.cell = cell
        self.grid: Dict[Tuple[int, int], List[int]] = {}
        for idx, b in enumerate(boxes):
            x0, y0, _z0, x1, y1, _z1 = b["aabb"]
            for gx in range(int(math.floor(x0 / cell)), int(math.floor(x1 / cell)) + 1):
                for gy in range(int(math.floor(y0 / cell)), int(math.floor(y1 / cell)) + 1):
                    self.grid.setdefault((gx, gy), []).append(idx)

    def hit_matches(self, x: float, y: float, z: float, pad: float = 6.0) -> List[dict]:
        gx, gy = int(math.floor(x / self.cell)), int(math.floor(y / self.cell))
        out = []
        for idx in self.grid.get((gx, gy), ()):
            b = self.boxes[idx]
            x0, y0, z0, x1, y1, z1 = b["aabb"]
            if not (x0 - pad <= x <= x1 + pad and y0 - pad <= y <= y1 + pad and z0 - pad <= z <= z1 + pad):
                continue
            if "axis" in b:
                # Exact rotated OBB test
                cx, cy, cz = b["center"]
                dx, dy, dz = x - cx, y - cy, z - cz
                a0, a1, a2 = b["axis"]
                hx, hy, hz = b["half"]
                if (abs(dx * a0[0] + dy * a0[1] + dz * a0[2]) <= hx + pad and
                        abs(dx * a1[0] + dy * a1[1] + dz * a1[2]) <= hy + pad and
                        abs(dx * a2[0] + dy * a2[1] + dz * a2[2]) <= hz + pad):
                    out.append(b)
            else:
                out.append(b)
        return out


class VisualTruthIndex:
    """Drawn opaque .ff geometry + vehicle/fence/explosive/grass catalog for a map."""

    def __init__(
        self,
        bsp_opaque: List[dict],
        smodel_opaque: List[dict],
        smodel_vehicle: List[dict],
        smodel_fence: List[dict],
        smodel_grass: List[dict],
        source_ff_tag: int,
        explosive_ents: Optional[List[dict]] = None,
    ):
        self.bsp_opaque = BoxGrid(bsp_opaque)
        self.smodel_opaque = BoxGrid(smodel_opaque)
        self.smodel_vehicle = BoxGrid(smodel_vehicle)
        self.smodel_fence = BoxGrid(smodel_fence)
        self.explosive_ents = BoxGrid(explosive_ents or [])
        self.explosive_list = list(explosive_ents or [])
        self.grass_list = smodel_grass
        self.source_ff_tag = source_ff_tag

    def near_explosive(self, x: float, y: float, z: float) -> Optional[str]:
        hits = self.explosive_ents.hit_matches(x, y, z, pad=0.0)
        return hits[0]["name"] if hits else None

    def classify_crouch_hit(
        self,
        hit_pt: Tuple[float, float, float],
        floor_z: float,
        contents: int,
        sflags: int,
        sight_blocked: bool,
    ) -> Tuple[str, int, str]:
        """Classify one crouched-ray hit point using Plan v2 Pillar 1 visual-truth rules.
        Returns (verdict, low_flag_bit, detail_label):
          verdict in ('accept', 'explosive_prop', 'glass_window', 'vehicle_window', 'chainlink_fence', 'invisible_clip')
        """
        x, y, z = hit_pt
        # Reject explosive destructible_vehicle / explodable_barrel / propane / explosive destructible_toy FIRST!
        exp = self.explosive_ents.hit_matches(x, y, z, pad=8.0)
        if exp:
            return "explosive_prop", 0, exp[0]["name"]

        surf_type = (sflags >> 20) & 0x1F
        if surf_type == GLASS_SURF_TYPE or (contents & CONTENTS_GLASS) != 0:
            return "glass_window", 0, "glass"
        if (contents & CONTENTS_MESH_SKIP) != 0 or (contents & CONTENTS_FOLIAGE) != 0:
            return "chainlink_fence", 0, "mesh_or_foliage"

        # Check explicit fence/glass XModel first (catches 0x2080 clip-wrapped chainlink fences!)
        fences = self.smodel_fence.hit_matches(x, y, z, pad=8.0)
        if fences:
            return "chainlink_fence", 0, fences[0]["name"]

        # Check vehicle XModels (Plan v2 Sec 7 Weakest Assumption #1: accept solid hull <= sill, reject upper cabin window!)
        vehs = self.smodel_vehicle.hit_matches(x, y, z, pad=10.0)
        if vehs:
            v = vehs[0]
            # Open carts/wheels/flatbeds have no cabin windows; sedans/trucks/vans have window sills ~48-49 u above base
            has_cabin = (not _VEHICLE_NO_CABIN_RE.search(v["name"])) and (v.get("height", 64.0) >= 54.0)
            sill_z = v["aabb"][2] + 49.0
            if (not has_cabin) or (z <= sill_z):
                return "accept", LOW_FLAG_VEHICLE_HULL, v["name"]
            return "vehicle_window", 0, v["name"]

        # Standard IW5 visual-solid bits (CONTENTS_SOLID 0x1 | CONTENTS_OPAQUE_SIGHT 0x1000 | static model 0x800000)
        if (contents & VISUAL_SOLID_BITS) != 0:
            sm = self.smodel_opaque.hit_matches(x, y, z, pad=12.0)
            if sm or (contents & CONTENTS_SMODEL) != 0:
                return "accept", LOW_FLAG_VERIFIED_SMODEL, (sm[0]["name"] if sm else "smodel")
            return "accept", LOW_FLAG_SOLID_BSP, "bsp_solid"

        # Bare clipshot (e.g. 0x2080 clip-wrapped crate vs invisible skybox/clip air!):
        # Pass ONLY if hit intersects actual drawn opaque .ff geometry (smodel or BSP) OR SightTrace blocked!
        sm = self.smodel_opaque.hit_matches(x, y, z, pad=14.0)
        if sm:
            return "accept", LOW_FLAG_VERIFIED_SMODEL, sm[0]["name"]
        bsp = self.bsp_opaque.hit_matches(x, y, z, pad=10.0)
        if bsp and sight_blocked:
            return "accept", LOW_FLAG_SOLID_BSP, bsp[0]["name"]
        return "invisible_clip", 0, f"clip_contents_{contents:#x}"


def load_ff_visual_index(mapname: str) -> VisualTruthIndex:
    """Extract drawn opaque BSP surfaces, solid props, vehicles, fences, and tall grass from <map>.ff."""
    import extract_bvo1 as eb
    import iw5ff
    import zoneinputs

    ff_path = zoneinputs.find_zone(mapname)
    if ff_path is None:
        raise FileNotFoundError(f"no .ff fastfile found for {mapname}")
    info, zone = iw5ff.inflate(str(ff_path), verify=False)
    source_tag = zlib.crc32(f"{mapname}:{info['timestamp']}:{len(zone)}".encode("ascii")) & 0xFFFFFFFF
    pa = iw5ff.parse_assets(zone)
    pbounds = eb.playable_bounds_from_zone(zone)

    gfx = eb.parse_gfxworld_header(zone, mapname)
    dpvs = eb.locate_dpvs_tables(zone, gfx)
    _v_off, idx_off = eb.locate_world_geometry(zone, gfx, dpvs)
    surf_mats = eb.resolve_surface_materials(zone, pa, gfx, dpvs, idx_end=idx_off + gfx["indexCount"] * 2)
    rows, models, _pairing = eb.extract_smodels_from_zone(zone, pa, gfx, dpvs)

    # 1. Drawn opaque BSP surface AABBs from dpvs["sb_off"] (24-byte Bounds: mid[3], half[3])
    bsp_opaque: List[dict] = []
    sb_off = dpvs["sb_off"]
    for si in range(gfx["surfaceCount"]):
        mname = surf_mats.get(si) or ""
        if not mname or _NON_OPAQUE_MAT_RE.search(mname):
            continue
        mx, my, mz, hx, hy, hz = struct.unpack_from("<6f", zone, sb_off + si * 24)
        if not all(math.isfinite(v) for v in (mx, my, mz, hx, hy, hz)):
            continue
        if not eb._point_in_bounds((mx, my, mz), pbounds):
            continue
        if max(hx, hy, hz) > 2048.0:  # skip giant outer sky/vista envelopes
            continue
        bsp_opaque.append({
            "name": mname,
            "aabb": (mx - hx, my - hy, mz - hz, mx + hx, my + hy, mz + hz),
        })

    # 2. Drawn static models (vehicles, fences, opaque crates/props, tall grass)
    smodel_opaque: List[dict] = []
    smodel_vehicle: List[dict] = []
    smodel_fence: List[dict] = []
    smodel_grass: List[dict] = []

    for row in rows:
        nm = row["model"]
        if not nm or nm not in models:
            continue
        minfo = models[nm]
        s = float(row["scale"])
        if s <= 0.0:
            continue
        ox, oy, oz = row["origin"]
        a0, a1, a2 = row["axis"]
        mx, my, mz, hx, hy, hz = minfo["drawn"]
        cx = ox + s * (mx * a0[0] + my * a1[0] + mz * a2[0])
        cy = oy + s * (mx * a0[1] + my * a1[1] + mz * a2[1])
        cz = oz + s * (mx * a0[2] + my * a1[2] + mz * a2[2])
        if not eb._point_in_bounds((cx, cy, cz), pbounds):
            continue
        shx, shy, shz = max(hx * s, 1.0), max(hy * s, 1.0), max(hz * s, 1.0)
        # World AABB of rotated OBB
        ex = abs(a0[0]) * shx + abs(a1[0]) * shy + abs(a2[0]) * shz
        ey = abs(a0[1]) * shx + abs(a1[1]) * shy + abs(a2[1]) * shz
        ez = abs(a0[2]) * shx + abs(a1[2]) * shy + abs(a2[2]) * shz
        rec = {
            "name": nm,
            "center": (cx, cy, cz),
            "axis": (a0, a1, a2),
            "half": (shx, shy, shz),
            "aabb": (cx - ex, cy - ey, cz - ez, cx + ex, cy + ey, cz + ez),
            "height": 2.0 * ez,
            "max_xy": 2.0 * max(ex, ey),
        }
        if _TALL_GRASS_MODEL_RE.search(nm) and not _GRASS_EXCLUDE_RE.search(nm):
            if is_tall_grass_smodel(nm, rec["height"], rec["max_xy"]):
                smodel_grass.append(rec)
            continue
        if _FENCE_OR_GLASS_MODEL_RE.search(nm):
            if is_fence_or_glass_smodel(nm, rec["height"]):
                smodel_fence.append(rec)
            continue
        if _VEHICLE_MODEL_RE.search(nm):
            smodel_vehicle.append(rec)
            continue
        if _DECAL_OR_FX_MODEL_RE.search(nm):
            continue
        if rec["max_xy"] <= 600.0 and rec["height"] >= 16.0:
            smodel_opaque.append(rec)

    # 3. Explosive destructible_vehicle / explodable_barrel / propane / explosive destructible_toy mapEnts
    explosive_ents: List[dict] = []
    for blk in re.findall(rb"\{[^{}]{10,1600}\}", zone):
        bl = blk.lower()
        if not (b"destructible" in bl or b"barrel" in bl or b"explodable" in bl):
            continue
        om = _ORIGIN_RE.search(blk)
        if not om:
            continue
        qs = [q.decode("ascii", "ignore") for q in re.findall(rb'"([^"]{2,96})"', blk)]
        joined = " ".join(qs)
        if not _EXPLOSIVE_ENT_RE.search(joined):
            continue
        is_veh = ("destructible_vehicle" in joined.lower()) or ("car_exp" in joined.lower())
        is_barrel_or_fuel = any(k in joined.lower() for k in ("explodable_barrel", "barrel_benzin", "destruct_mtl_barrel",
                                                              "propane", "fuel_tank", "gas_station", "transformer"))
        # Skip purely decorative non-explosive wall/ceiling toys (TVs, fluorescent lights, fans, chickens)
        if (not is_veh) and (not is_barrel_or_fuel) and _NON_HAZARD_TOY_RE.search(joined):
            continue
        ex, ey, ez = float(om.group(1)), float(om.group(2)), float(om.group(3))
        if not eb._point_in_bounds((ex, ey, ez), pbounds):
            continue
        label_tags = [q for q in qs if any(k in q.lower() for k in ("destructible_", "barrel", "propane", "vehicle_"))]
        label = label_tags[0] if label_tags else "explosive_mapent"
        rad = 120.0 if is_veh else 64.0
        z_hi = 96.0 if is_veh else 72.0
        explosive_ents.append({
            "name": label,
            "origin": (ex, ey, ez),
            "aabb": (ex - rad, ey - rad, ez - 24.0, ex + rad, ey + rad, ez + z_hi),
        })

    return VisualTruthIndex(bsp_opaque, smodel_opaque, smodel_vehicle, smodel_fence, smodel_grass, source_tag,
                            explosive_ents=explosive_ents)


# ------------------------------------------------------------------ .bna / .btz Loader & Floor Grid
def load_bna(path: Path) -> dict:
    """Read v2..v5 .bna file (header bake_id, areas, vertices, portals, cells)."""
    import areafile as af

    raw = path.read_bytes()
    version = struct.unpack_from("<I", raw, 4)[0]
    hs = af.header_struct(version)
    h = hs.unpack_from(raw, 0)
    magic = h[0]
    if magic != b"BNA1":
        raise ValueError(f"bad BNA magic: {magic!r}")
    mapname = h[2].split(b"\x00", 1)[0].decode("ascii")
    bake_sha = h[3]  # 32-byte bna_bake_sha256
    counts = h[7:7 + (8 if version >= 5 else 6)]
    n_areas, n_verts, n_portals, n_links, n_members, n_cells = counts[:6]
    as_st = af.area_struct(version)
    ls_st = af.link_struct(version)
    sizes = [as_st.size, af.VERT.size, af.PORTAL.size, ls_st.size, af.MEMBER.size, af.CELL.size]
    starts = [hs.size + 4 + sum(c * z for c, z in zip(counts[:k], sizes[:k])) for k in range(6)]

    areas = []
    for i in range(n_areas):
        row = as_st.unpack_from(raw, starts[0] + i * sizes[0])
        first, nv, stance, flags, rep = row[1], row[2], row[3], row[4], row[5]
        pa, pb, pc, dev = row[6], row[7], row[8], row[9]
        pts = np.frombuffer(raw, "<f4", count=2 * nv, offset=starts[1] + first * sizes[1]).reshape(-1, 2).astype(np.float64)
        rep_z = float(af.CELL.unpack_from(raw, starts[5] + rep * sizes[5])[2]) if rep < n_cells else float(pc)
        areas.append({
            "id": i, "pts": pts, "stance": stance, "flags": flags, "z": rep_z,
            "plane": (pa, pb, pc, dev),
            "bbox": (float(pts[:, 0].min()), float(pts[:, 1].min()), float(pts[:, 0].max()), float(pts[:, 1].max())),
        })

    portals = []
    for i in range(n_portals):
        fr, to, px, py, pz, qx, qy, qz, ow = af.PORTAL.unpack_from(raw, starts[2] + i * sizes[2])
        portals.append({
            "idx": i, "from_area": fr, "to_area": to,
            "p": (px, py, pz), "q": (qx, qy, qz), "one_way": ow,
            "length": math.hypot(qx - px, qy - py),
        })

    cell_area = (
        np.frombuffer(
            raw,
            dtype=np.dtype([("ix", "<i4"), ("iy", "<i4"), ("z", "<f4"), ("area", "<u4")]),
            count=n_cells,
            offset=starts[5],
        )["area"]
        if n_cells > 0
        else np.empty(0, dtype=np.uint32)
    )
    mem_arr = (
        np.frombuffer(
            raw,
            dtype=np.dtype([("fc", "<u4"), ("tc", "<u4"), ("pad", "V28")]),
            count=n_members,
            offset=starts[4],
        )
        if n_members > 0
        else np.empty(0, dtype=np.dtype([("fc", "<u4"), ("tc", "<u4"), ("pad", "V28")]))
    )

    links = []
    for i in range(n_links):
        row = ls_st.unpack_from(raw, starts[3] + i * sizes[3])
        lf = af.link_fields(row, version)
        kind = int(row[0])
        take0, take1 = row[5:8], row[8:11]
        land0, land1 = row[11:14], row[14:17]
        tmid = (0.5 * (take0[0] + take1[0]), 0.5 * (take0[1] + take1[1]), 0.5 * (take0[2] + take1[2]))
        lmid = (0.5 * (land0[0] + land1[0]), 0.5 * (land0[1] + land1[1]), 0.5 * (land0[2] + land1[2]))
        fm = int(lf["first"])
        mc = int(lf["count"])
        from_set = set()
        to_set = set()
        if mc > 0 and fm + mc <= n_members:
            for fc in mem_arr["fc"][fm:fm + mc]:
                fc_i = int(fc)
                if fc_i < n_cells:
                    faid = int(cell_area[fc_i])
                    if faid != af.NO_AREA:
                        from_set.add(faid)
            for tc in mem_arr["tc"][fm:fm + mc]:
                tc_i = int(tc)
                if tc_i < n_cells:
                    taid = int(cell_area[tc_i])
                    if taid != af.NO_AREA:
                        to_set.add(taid)
        links.append({
            "idx": i, "kind": kind, "piece": int(row[2]),
            "take0": take0, "take1": take1, "take_mid": tmid,
            "land_mid": lmid, "drop_dz": max(0.0, float(tmid[2] - lmid[2])),
            "from_areas": sorted(from_set), "to_areas": sorted(to_set),
        })

    return {
        "mapname": mapname, "version": version, "bake_sha": bake_sha,
        "areas": areas, "portals": portals, "links": links,
    }


def _point_in_poly(x: float, y: float, pts: np.ndarray) -> bool:
    n = len(pts)
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = pts[i, 0], pts[i, 1]
        xj, yj = pts[j, 0], pts[j, 1]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi + 1e-18) + xi):
            inside = not inside
        j = i
    return inside


class BnaFloor:
    """Fast spatial index over .bna convex areas -> (area_id, z, zone_id)."""

    def __init__(self, areas: List[dict], area_to_zone: Sequence[int], cell: float = 128.0):
        self.areas = areas
        self.a2z = area_to_zone
        self.cell = cell
        self.grid: Dict[Tuple[int, int], List[int]] = {}
        for a in areas:
            x0, y0, x1, y1 = a["bbox"]
            for gx in range(int(math.floor(x0 / cell)), int(math.floor(x1 / cell)) + 1):
                for gy in range(int(math.floor(y0 / cell)), int(math.floor(y1 / cell)) + 1):
                    self.grid.setdefault((gx, gy), []).append(a["id"])

    def query(self, x: float, y: float, ref_z: float, z_tol: float = 44.0) -> Optional[Tuple[int, float, int]]:
        gx, gy = int(math.floor(x / self.cell)), int(math.floor(y / self.cell))
        best = None
        for aid in self.grid.get((gx, gy), ()):
            a = self.areas[aid]
            x0, y0, x1, y1 = a["bbox"]
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                continue
            pa, pb, pc, _dev = a["plane"]
            z = pa * x + pb * y + pc
            if abs(z - ref_z) > z_tol:
                continue
            if _point_in_poly(x, y, a["pts"]):
                if best is None or abs(z - ref_z) < abs(best[1] - ref_z):
                    zid = int(self.a2z[aid]) if aid < len(self.a2z) else -1
                    best = (aid, float(z), zid)
        return best


# ------------------------------------------------------------------ Section 1: Low-Cover Baker
def sample_boundary_candidates(bna: dict, floor: BnaFloor, spacing: float = 36.0) -> List[dict]:
    """Sample walkable points inset ~18 u from non-portal polygon boundary edges (adjacent to walls/props/crates)."""
    # Index portal endpoints per area so we skip open portal edges between walkable polygons
    portals_by_area: Dict[int, List[Tuple[Tuple[float, float], Tuple[float, float]]]] = defaultdict(list)
    for po in bna["portals"]:
        p2 = (po["p"][0], po["p"][1])
        q2 = (po["q"][0], po["q"][1])
        portals_by_area[po["from_area"]].append((p2, q2))
        portals_by_area[po["to_area"]].append((p2, q2))

    def _edge_covered_by_portal(aid: int, mx: float, my: float) -> bool:
        for (px, py), (qx, qy) in portals_by_area.get(aid, ()):
            vx, vy = qx - px, qy - py
            l2 = vx * vx + vy * vy
            if l2 < 1e-4:
                continue
            t = max(0.0, min(1.0, ((mx - px) * vx + (my - py) * vy) / l2))
            if math.hypot(mx - (px + t * vx), my - (py + t * vy)) <= 10.0:
                return True
        return False

    seen_cells: set = set()
    cands: List[dict] = []
    for a in bna["areas"]:
        if a["stance"] > 1 or (a["flags"] & 4):  # standable areas only
            continue
        aid = a["id"]
        zid = int(floor.a2z[aid]) if aid < len(floor.a2z) else -1
        if zid < 0:
            continue
        pts = a["pts"]
        n = len(pts)
        # Polygon centroid for inward normal check
        cx, cy = float(pts[:, 0].mean()), float(pts[:, 1].mean())
        for i in range(n):
            p0 = pts[i]
            p1 = pts[(i + 1) % n]
            ex, ey = float(p1[0] - p0[0]), float(p1[1] - p0[1])
            elen = math.hypot(ex, ey)
            if elen < 20.0:
                continue
            # Inward normal
            nx, ny = -ey / elen, ex / elen
            midx, midy = 0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])
            if nx * (cx - midx) + ny * (cy - midy) < 0:
                nx, ny = -nx, -ny
            steps = max(1, int(round(elen / spacing)))
            for k in range(steps):
                t = (k + 0.5) / steps
                bx = float(p0[0] + t * ex)
                by = float(p0[1] + t * ey)
                if _edge_covered_by_portal(aid, bx, by):
                    continue
                px = bx + 4.0 * nx
                py = by + 4.0 * ny
                hit = floor.query(px, py, a["z"], z_tol=32.0)
                if hit is None or hit[2] < 0:
                    continue
                key = (hit[2], int(round(px / spacing)), int(round(py / spacing)), int(round(hit[1] / 64.0)))
                if key in seen_cells:
                    continue
                seen_cells.add(key)
                cands.append({"pos": (px, py, hit[1]), "zone_id": hit[2], "area_id": hit[0]})
    return cands


def bake_low_cover(
    w,
    bna: dict,
    btz_data: dict,
    floor: BnaFloor,
    vindex: VisualTruthIndex,
    workers: int = 2,
) -> Tuple[List[dict], List[dict]]:
    """Bake Section 1 .ff-verified low-cover spots + rejected Red traps for Checkpoint A."""
    import tracesvc as ts

    cands = sample_boundary_candidates(bna, floor, spacing=36.0)
    if not cands:
        return [], [], 0

    # 8 compass unit vectors: sector k = k * 45 deg
    sec_dirs = [(math.cos(math.radians(k * 45.0)), math.sin(math.radians(k * 45.0))) for k in range(8)]

    # Pass 1: short 56 u probe at chest height (z+30) across all 8 sectors to find adjacent obstacles
    starts, ends, meta = [], [], []
    for ci, c in enumerate(cands):
        x, y, z = c["pos"]
        for k, (dx, dy) in enumerate(sec_dirs):
            starts.append((x, y, z + 30.0))
            ends.append((x + 56.0 * dx, y + 56.0 * dy, z + 30.0))
            meta.append((ci, k))
    st1, raw1 = ts.bullet_trace(w, np.array(starts, np.float32), np.array(ends, np.float32),
                                mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
    if (st1 != 0).any():
        raise RuntimeError(f"low_cover Pass 1 bullet_trace failed on {int((st1 != 0).sum())} rays")
    frac1 = raw1[:, 0:4].copy().view("<f4")[:, 0]
    ss1 = raw1[:, 0x28] | raw1[:, 0x29]

    # Keep (ci, k) pairs with an obstacle hit within 52 u (not startsolid)
    near_pairs = []
    for idx, (ci, k) in enumerate(meta):
        if ss1[idx] == 0 and 0.05 < frac1[idx] < 0.93:
            x, y, z = cands[ci]["pos"]
            dx, dy = sec_dirs[k]
            dist_hit = float(frac1[idx]) * 56.0
            near_pairs.append((ci, k, x + dist_hit * dx, y + dist_hit * dy))
    if not near_pairs:
        return [], [], 0

    # Pass 2: quick standing-eye (60 u) AND standing-muzzle (52 u) screen at d=160u
    # (immediately drops full-height walls >= 60u AND ledges 52..59u where eye sees over but rifle muzzle hits cover!)
    s_pre_s = np.array([(cands[ci]["pos"][0], cands[ci]["pos"][1], cands[ci]["pos"][2] + EYE_STAND_Z)
                        for ci, _k, _hx, _hy in near_pairs], dtype=np.float32)
    s_pre_e = np.array([(cands[ci]["pos"][0] + 160.0 * sec_dirs[k][0],
                         cands[ci]["pos"][1] + 160.0 * sec_dirs[k][1],
                         cands[ci]["pos"][2] + EYE_STAND_Z)
                        for ci, k, _hx, _hy in near_pairs], dtype=np.float32)
    m_pre_s = s_pre_s.copy(); m_pre_s[:, 2] += (MUZZLE_STAND_Z - EYE_STAND_Z)
    m_pre_e = s_pre_e.copy(); m_pre_e[:, 2] += (MUZZLE_STAND_Z - EYE_STAND_Z)
    vr_pre = ts.vis_rays(w, np.vstack([s_pre_s, m_pre_s]), np.vstack([s_pre_e, m_pre_e]), workers=workers)
    n_np = len(near_pairs)

    # Filter to pairs where BOTH standing eye (60 u) AND standing muzzle (52 u) clear the nearby obstacle!
    bvo_hard = [o for o in btz_data.get("visual_obbs", []) if (o["kind_flags"] & 0xFF) in (0, 1)]
    import btz as btz_mod

    waist_pairs = []
    top_s, top_e = [], []
    muzzle_blocked_count = 0
    for i, (ci, k, hx, hy) in enumerate(near_pairs):
        eye_ok = (int(vr_pre["quality"][i]) == 2 and
                  not (bvo_hard and btz_mod.test_obb_segment(tuple(s_pre_s[i]), tuple(s_pre_e[i]), bvo_hard) == btz_mod.RAY_BLOCKED))
        if not eye_ok:
            continue
        muz_ok = (int(vr_pre["quality"][n_np + i]) == 2 and
                  not (bvo_hard and btz_mod.test_obb_segment(tuple(m_pre_s[i]), tuple(m_pre_e[i]), bvo_hard) == btz_mod.RAY_BLOCKED))
        if not muz_ok:
            muzzle_blocked_count += 1
            continue
        z = cands[ci]["pos"][2]
        dx, dy = sec_dirs[k]
        waist_pairs.append((ci, k, hx, hy))
        top_s.append((hx + 2.0 * dx, hy + 2.0 * dy, z + 62.0))
        top_e.append((hx + 2.0 * dx, hy + 2.0 * dy, z + 12.0))
    if not waist_pairs:
        return [], [], muzzle_blocked_count

    st_t, raw_t = ts.bullet_trace(w, np.array(top_s, np.float32), np.array(top_e, np.float32),
                                  mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
    if (st_t != 0).any():
        raise RuntimeError("low_cover top-height bullet_trace failed")
    frac_t = raw_t[:, 0:4].copy().view("<f4")[:, 0]
    ss_t = raw_t[:, 0x28] | raw_t[:, 0x29]
    top_dzs = [
        (62.0 - float(frac_t[i]) * 50.0) if (ss_t[i] == 0 and frac_t[i] < 0.99) else 46.0
        for i in range(len(waist_pairs))
    ]

    # Sub-batch B: Standing eye at d=420u + 4 crouched body rays at d=160u & 420u
    stand_s, stand_e = [], []
    crouch_s, crouch_e = [], []
    for ci, k, _hx, _hy in waist_pairs:
        x, y, z = cands[ci]["pos"]
        dx, dy = sec_dirs[k]
        px, py = -dy * SHOULDER_HALF_W, dx * SHOULDER_HALF_W
        stand_s.append((x, y, z + EYE_STAND_Z))
        stand_e.append((x + 420.0 * dx, y + 420.0 * dy, z + EYE_STAND_Z))
        for rng in (160.0, 420.0):
            ex, ey, ez = x + rng * dx, y + rng * dy, z + EYE_STAND_Z
            crouch_s.append((ex, ey, ez)); crouch_e.append((x, y, z + EYE_CROUCH_Z))
            crouch_s.append((ex, ey, ez)); crouch_e.append((x, y, z + CHEST_CROUCH_Z))
            crouch_s.append((ex, ey, ez)); crouch_e.append((x + px, y + py, z + SHOULDER_CROUCH_Z))
            crouch_s.append((ex, ey, ez)); crouch_e.append((x - px, y - py, z + SHOULDER_CROUCH_Z))

    stand_s_a, stand_e_a = np.array(stand_s, np.float32), np.array(stand_e, np.float32)
    vr_stand = ts.vis_rays(w, stand_s_a, stand_e_a, workers=workers)

    crouch_s_a, crouch_e_a = np.array(crouch_s, np.float32), np.array(crouch_e, np.float32)
    st_cb, raw_cb = ts.bullet_trace(w, crouch_s_a, crouch_e_a, mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
    st_cs, hit_cs = ts.sight_trace(w, crouch_s_a, crouch_e_a, mask=ts.SIGHT_MASK, workers=workers)
    if (st_cb != 0).any() or (st_cs != 0).any():
        raise RuntimeError("low_cover crouched trace failed")

    cb_frac = raw_cb[:, 0:4].copy().view("<f4")[:, 0]
    cb_sflags = raw_cb[:, 0x10:0x14].copy().view("<u4")[:, 0]
    cb_cont = raw_cb[:, 0x14:0x18].copy().view("<u4")[:, 0]
    cb_ss = raw_cb[:, 0x28] | raw_cb[:, 0x29]

    # Evaluate each (ci, k) pair
    by_cand: Dict[int, dict] = {}
    traps: List[dict] = []
    seen_trap_cells: set = set()

    for wi, (ci, k, _hx, _hy) in enumerate(waist_pairs):
        top_dz = top_dzs[wi]
        c = cands[ci]
        x, y, z = c["pos"]
        # Reject bots crouching right next to an explosive destructible vehicle/barrel/propane mapent!
        near_exp = vindex.near_explosive(x, y, z + 24.0)
        if near_exp is not None:
            tkey = (c["zone_id"], int(round(x / 48.0)), int(round(y / 48.0)), "explosive_prop")
            if tkey not in seen_trap_cells:
                seen_trap_cells.add(tkey)
                traps.append({
                    "pos": [round(x, 1), round(y, 1), round(z, 1)],
                    "zone_id": c["zone_id"], "sector": k,
                    "reason": "explosive_prop", "detail": near_exp, "top_dz": round(top_dz, 1),
                })
            continue
        s1_ok = (int(vr_stand["quality"][wi]) == 2 and
                 not (bvo_hard and btz_mod.test_obb_segment(stand_s[wi], stand_e[wi], bvo_hard) == btz_mod.RAY_BLOCKED))

        # Evaluate crouched rays at d=160u (rays 8*wi..8*wi+3) and d=420u (8*wi+4..8*wi+7 if s1_ok else check 160u)
        ranges_to_check = (0, 1) if s1_ok else (0,)
        all_ok = True
        trap_reason = None
        trap_detail = ""
        flag_bits = 0
        for r_off in ranges_to_check:
            base = 8 * wi + 4 * r_off
            for sub in range(4):
                ri = base + sub
                if cb_ss[ri] != 0 or cb_frac[ri] >= 0.99:
                    all_ok = False
                    break
                f = float(cb_frac[ri])
                sx, sy, sz = crouch_s[ri]
                ex, ey, ez = crouch_e[ri]
                hit_pt = (sx + f * (ex - sx), sy + f * (ey - sy), sz + f * (ez - sz))
                verdict, fbit, detail = vindex.classify_crouch_hit(
                    hit_pt, z, int(cb_cont[ri]), int(cb_sflags[ri]), bool(hit_cs[ri] != 0)
                )
                if verdict != "accept":
                    all_ok = False
                    trap_reason = verdict
                    trap_detail = detail
                    break
                flag_bits |= fbit
            if not all_ok:
                break

        if all_ok:
            entry = by_cand.setdefault(ci, {
                "pos": c["pos"], "zone_id": c["zone_id"],
                "cover_mask_8": 0, "shoot_mask_8": 0, "flags": 0, "tops": [],
            })
            entry["cover_mask_8"] |= (1 << k)
            entry["shoot_mask_8"] |= (1 << k)
            entry["flags"] |= flag_bits
            entry["tops"].append(top_dz)
        elif trap_reason is not None:
            tkey = (c["zone_id"], int(round(x / 48.0)), int(round(y / 48.0)), trap_reason)
            if tkey not in seen_trap_cells:
                seen_trap_cells.add(tkey)
                traps.append({
                    "pos": [round(x, 1), round(y, 1), round(z, 1)],
                    "zone_id": c["zone_id"], "sector": k,
                    "reason": trap_reason, "detail": trap_detail, "top_dz": round(top_dz, 1),
                })

    # Cluster accepted spots per zone (>= 48 u spacing, up to MAX_LOW_PER_ZONE=8)
    by_zone: Dict[int, List[dict]] = defaultdict(list)
    for entry in by_cand.values():
        entry["cover_top_dz"] = float(np.median(entry["tops"]))
        entry["n_sec"] = bin(entry["cover_mask_8"] & entry["shoot_mask_8"]).count("1")
        by_zone[entry["zone_id"]].append(entry)

    accepted: List[dict] = []
    for zid in sorted(by_zone):
        # Prefer spots covering 2-5 contiguous sectors (real corners/barriers), vehicle hulls/verified crates
        pool = sorted(
            by_zone[zid],
            key=lambda e: (-e["n_sec"], -(1 if (e["flags"] & LOW_FLAG_VERIFIED_SMODEL) else 0),
                           round(e["pos"][0], 1), round(e["pos"][1], 1)),
        )
        picked = []
        for e in pool:
            if any(math.hypot(e["pos"][0] - p["pos"][0], e["pos"][1] - p["pos"][1]) < 48.0 and
                   abs(e["pos"][2] - p["pos"][2]) < 48.0 for p in picked):
                continue
            picked.append({
                "pos": e["pos"], "zone_id": zid,
                "cover_mask_8": e["cover_mask_8"], "shoot_mask_8": e["shoot_mask_8"],
                "flags": e["flags"], "cover_top_dz": e["cover_top_dz"],
            })
            if len(picked) >= MAX_LOW_PER_ZONE:
                break
        accepted.extend(picked)

    return accepted, traps, muzzle_blocked_count


# ------------------------------------------------------------------ Section 2: 16-Sector Portal Occlusion
def bake_portal_masks(
    w,
    bna: dict,
    vindex: VisualTruthIndex,
    workers: int = 2,
) -> Tuple[List[Tuple[int, int]], List[dict]]:
    """Bake 16-sector (22.5 deg) short-range (<= 220 u) solid occlusion masks for every .bna portal's left/right walk nodes.
    Also returns Blue column-occluded portal pairs for Checkpoint A visualization."""
    import tracesvc as ts

    portals = bna["portals"]
    n_p = len(portals)
    if n_p == 0:
        return [], []

    sec16 = [(math.cos(math.radians(k * 22.5)), math.sin(math.radians(k * 22.5))) for k in range(16)]
    nodes_l = []
    nodes_r = []
    for po in portals:
        px, py, pz = po["p"]
        qx, qy, qz = po["q"]
        L = po["length"]
        if L <= 2.0 * BODY_R:
            mx, my, mz = 0.5 * (px + qx), 0.5 * (py + qy), 0.5 * (pz + qz)
            nodes_l.append((mx, my, mz))
            nodes_r.append((mx, my, mz))
        else:
            f = BODY_R / L
            nodes_l.append((px + f * (qx - px), py + f * (qy - py), pz + f * (qz - pz)))
            nodes_r.append((qx + f * (px - qx), qy + f * (py - qy), qz + f * (pz - qz)))

    # Deduplicate identical query points (e.g. narrow portals where L==R or shared vertices) for speed
    unique_pts: Dict[Tuple[int, int, int], int] = {}
    pt_list: List[Tuple[float, float, float]] = []
    p_idx_lr: List[Tuple[int, int]] = []
    for nl, nr in zip(nodes_l, nodes_r):
        kl = (int(round(nl[0] * 2)), int(round(nl[1] * 2)), int(round(nl[2] * 2)))
        if kl not in unique_pts:
            unique_pts[kl] = len(pt_list)
            pt_list.append(nl)
        kr = (int(round(nr[0] * 2)), int(round(nr[1] * 2)), int(round(nr[2] * 2)))
        if kr not in unique_pts:
            unique_pts[kr] = len(pt_list)
            pt_list.append(nr)
        p_idx_lr.append((unique_pts[kl], unique_pts[kr]))

    # Batch 16 rays per unique point (range 220 u at chest/eye height z+48)
    starts = np.empty((len(pt_list) * 16, 3), dtype=np.float32)
    ends = np.empty((len(pt_list) * 16, 3), dtype=np.float32)
    for i, (x, y, z) in enumerate(pt_list):
        base = i * 16
        starts[base:base + 16, 0] = x
        starts[base:base + 16, 1] = y
        starts[base:base + 16, 2] = z + 48.0
        for k, (dx, dy) in enumerate(sec16):
            ends[base + k, 0] = x + 220.0 * dx
            ends[base + k, 1] = y + 220.0 * dy
            ends[base + k, 2] = z + 48.0

    st, raw = ts.bullet_trace(w, starts, ends, mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
    if (st != 0).any():
        raise RuntimeError(f"portal_masks bullet_trace failed on {int((st != 0).sum())} rays")
    frac = raw[:, 0:4].copy().view("<f4")[:, 0]
    sflags = raw[:, 0x10:0x14].copy().view("<u4")[:, 0]
    cont = raw[:, 0x14:0x18].copy().view("<u4")[:, 0]
    ss = raw[:, 0x28] | raw[:, 0x29]

    pt_masks = [0] * len(pt_list)
    for i in range(len(pt_list)):
        mask = 0
        base = i * 16
        for k in range(16):
            ri = base + k
            if ss[ri] != 0 or frac[ri] >= 0.99:
                continue
            sf_type = (int(sflags[ri]) >> 20) & 0x1F
            c = int(cont[ri])
            if sf_type == GLASS_SURF_TYPE or (c & (CONTENTS_GLASS | CONTENTS_MESH_SKIP | CONTENTS_FOLIAGE)) != 0:
                continue
            if (c & VISUAL_SOLID_BITS) != 0:
                mask |= (1 << k)
            else:
                # Verify 0x2080 clip-wrapped pillar/kiosk against drawn .ff geometry
                f = float(frac[ri])
                hx = float(starts[ri, 0] + f * (ends[ri, 0] - starts[ri, 0]))
                hy = float(starts[ri, 1] + f * (ends[ri, 1] - starts[ri, 1]))
                hz = float(starts[ri, 2])
                if vindex.smodel_opaque.hit_matches(hx, hy, hz, pad=8.0) or vindex.bsp_opaque.hit_matches(hx, hy, hz, pad=8.0):
                    mask |= (1 << k)
        pt_masks[i] = mask

    masks = [(pt_masks[il], pt_masks[ir]) for il, ir in p_idx_lr]

    # Identify Blue column-occluded portal pairs for Checkpoint A:
    # Portals whose left/right nodes differ meaningfully (shelter on one side of a wide span)
    # OR pairs of nearby portals (<= 220 u apart, same floor, different areas) that offer complementary
    # partial occlusion (2..8 blocked sectors each, non-identical masks — classic Terminal pillar sides!).
    blue_portals: List[dict] = []
    seen_blue: set = set()
    # First: portals with a compact partial shadow (2..9 blocked sectors out of 16 -> beside a pillar/column, not deep wall)
    cand_p = []
    for idx, (po, (ml, mr)) in enumerate(zip(portals, masks)):
        if po["one_way"] != 0 or po["length"] < 40.0:
            continue
        cl, cr = bin(ml).count("1"), bin(mr).count("1")
        if (2 <= cl <= 9) or (2 <= cr <= 9):
            mid = (0.5 * (po["p"][0] + po["q"][0]), 0.5 * (po["p"][1] + po["q"][1]), 0.5 * (po["p"][2] + po["q"][2]))
            cand_p.append((idx, po, ml, mr, cl, cr, mid))

    for i, (idx1, po1, ml1, mr1, cl1, cr1, m1) in enumerate(cand_p):
        # Wide portal with strong left-vs-right asymmetry across a pillar/corner
        diff_lr = bin(ml1 ^ mr1).count("1")
        if po1["length"] >= 72.0 and diff_lr >= 3:
            key = (int(round(m1[0] / 80.0)), int(round(m1[1] / 80.0)))
            if key not in seen_blue:
                seen_blue.add(key)
                blue_portals.append({
                    "portal_idx": idx1, "kind": "wide_asymmetric",
                    "p": [round(v, 1) for v in po1["p"]], "q": [round(v, 1) for v in po1["q"]],
                    "mask_l": ml1, "mask_r": mr1, "diff_sectors": diff_lr,
                })
                continue
        # Complementary pair around a column (40..220 u apart, masks differ on >= 4 sectors, both partially open)
        for idx2, po2, ml2, mr2, cl2, cr2, m2 in cand_p[i + 1:]:
            if abs(m1[2] - m2[2]) > 32.0:
                continue
            d = math.hypot(m1[0] - m2[0], m1[1] - m2[1])
            if 48.0 <= d <= 200.0:
                m_a = ml1 | mr1
                m_b = ml2 | mr2
                if bin(m_a).count("1") <= 10 and bin(m_b).count("1") <= 10 and bin(m_a ^ m_b).count("1") >= 5:
                    key = (int(round(0.5 * (m1[0] + m2[0]) / 96.0)), int(round(0.5 * (m1[1] + m2[1]) / 96.0)))
                    if key not in seen_blue:
                        seen_blue.add(key)
                        blue_portals.append({
                            "portal_idx": idx1, "pair_idx": idx2, "kind": "column_pair",
                            "p": [round(v, 1) for v in po1["p"]], "q": [round(v, 1) for v in po1["q"]],
                            "p2": [round(v, 1) for v in po2["p"]], "q2": [round(v, 1) for v in po2["q"]],
                            "mask_l": ml1, "mask_r": mr1, "diff_sectors": bin(m_a ^ m_b).count("1"),
                        })
                    break

    return masks, blue_portals


# ------------------------------------------------------------------ Section 3: Off-Angles & Tall Grass
def bake_off_angles(
    w,
    btz_data: dict,
    floor: BnaFloor,
    vindex: VisualTruthIndex,
    workers: int = 2,
) -> List[dict]:
    """Bake Section 3 off-angle alcoves, sheltered arches (roof<=160u), and .ff tall-grass stalking pockets."""
    import btz as btz_mod
    import tracesvc as ts

    zones = btz_data["zones"]
    exits = btz_data["exits"]
    bvo_obbs = btz_data.get("visual_obbs", [])

    # Pre-index walk doorways (width <= 220 u) with their oncoming travel axis v_in
    walk_exits = []
    exits_by_to: Dict[int, List[dict]] = defaultdict(list)
    for ei, ex in enumerate(exits):
        if ex["link_kind"] != 0 or ex["width_u"] > 220.0:
            continue
        fz, tz = ex["from_zone"], ex["to_zone"]
        ec = ex["center"]
        v1 = (ec[0] - zones[fz]["center"][0], ec[1] - zones[fz]["center"][1])
        v2 = (zones[tz]["center"][0] - ec[0], zones[tz]["center"][1] - ec[1])
        l1, l2 = math.hypot(*v1), math.hypot(*v2)
        if l1 < 16.0 or l2 < 16.0:
            continue
        vx, vy = v1[0] / l1 + v2[0] / l2, v1[1] / l1 + v2[1] / l2
        lv = math.hypot(vx, vy)
        v_in = (v2[0] / l2, v2[1] / l2) if lv < 0.3 else (vx / lv, vy / lv)
        rec = {"idx": ei, "from_zone": fz, "to_zone": tz, "ec": ec, "v_in": v_in, "width_u": ex["width_u"]}
        walk_exits.append(rec)
        exits_by_to[tz].append(rec)

    cands: List[dict] = []
    seen_grid: set = set()

    # A. Polar off-angle probes (30..75 deg off v_in, 180..520 u) inside defending zone
    for ex in walk_exits:
        tz = ex["to_zone"]
        ec = ex["ec"]
        base_ang = math.atan2(ex["v_in"][1], ex["v_in"][0])
        for side in (-1, 1):
            for deg in (35, 50, 65, 75):
                ang = base_ang + side * math.radians(deg)
                ca, sa = math.cos(ang), math.sin(ang)
                for rad in (180.0, 280.0, 400.0, 500.0):
                    px, py = ec[0] + rad * ca, ec[1] + rad * sa
                    hit = floor.query(px, py, ec[2], z_tol=64.0)
                    if hit is None or hit[2] < 0:
                        continue
                    zid = hit[2]
                    gkey = (zid, ex["idx"], int(round(px / 56.0)), int(round(py / 56.0)))
                    if gkey in seen_grid:
                        continue
                    seen_grid.add(gkey)
                    cands.append({
                        "pos": (px, py, hit[1]), "zone_id": zid, "watch_exit": ex,
                        "offset_deg": float(deg), "is_grass": False,
                    })

    # B. Tall-grass stalking pockets from .ff GfxStaticModelDrawInst (height >= 28 u)
    for g in vindex.grass_list:
        gx, gy, gz_bot = g["center"][0], g["center"][1], g["aabb"][2]
        # Snap to walkable floor within 24 u
        hit = floor.query(gx, gy, gz_bot, z_tol=48.0)
        if hit is None:
            for ox, oy in ((18, 0), (-18, 0), (0, 18), (0, -18), (16, 16), (-16, -16)):
                hit = floor.query(gx + ox, gy + oy, gz_bot, z_tol=48.0)
                if hit is not None:
                    gx, gy = gx + ox, gy + oy
                    break
        if hit is None or hit[2] < 0:
            continue
        zid = hit[2]
        # Find nearest walk exit within 100..650 u to watch from this grass pocket
        best_ex = None
        best_d = 1e9
        for ex in walk_exits:
            d = math.hypot(ex["ec"][0] - gx, ex["ec"][1] - gy)
            if 100.0 <= d <= 650.0 and abs(ex["ec"][2] - hit[1]) <= 120.0 and d < best_d:
                best_d = d
                best_ex = ex
        if best_ex is None:
            continue
        to_p = (gx - best_ex["ec"][0], gy - best_ex["ec"][1])
        lt = max(math.hypot(*to_p), 1.0)
        dot = max(-1.0, min(1.0, (best_ex["v_in"][0] * to_p[0] + best_ex["v_in"][1] * to_p[1]) / lt))
        off_deg = math.degrees(math.acos(dot))
        cands.append({
            "pos": (gx, gy, hit[1]), "zone_id": zid, "watch_exit": best_ex,
            "offset_deg": off_deg, "is_grass": True, "grass_name": g["name"],
        })

    if not cands:
        return []

    # Batch 1: standing sightline to watched exit (vis_rays)
    s_s = np.array([(c["pos"][0], c["pos"][1], c["pos"][2] + EYE_STAND_Z) for c in cands], dtype=np.float32)
    s_e = np.array([(c["watch_exit"]["ec"][0], c["watch_exit"]["ec"][1], c["watch_exit"]["ec"][2] + EYE_STAND_Z) for c in cands], dtype=np.float32)
    vr = ts.vis_rays(w, s_s, s_e, workers=workers)

    bvo_blinds = [o for o in bvo_obbs if (o["kind_flags"] & 0xFF) == 0]
    vis_cands = []
    for i, c in enumerate(cands):
        # Standing sightline clear (or degraded foliage for tall-grass pockets!)
        q = int(vr["quality"][i])
        if q == 0 or (not c["is_grass"] and q != 2):
            continue
        # Reject if blocked by hard BVO1 blinds
        if bvo_blinds and btz_mod.test_obb_segment(tuple(s_s[i]), tuple(s_e[i]), bvo_blinds) == btz_mod.RAY_BLOCKED:
            continue
        vis_cands.append(c)
    if not vis_cands:
        return []

    # Batch 2: overhead roof probe (z+60 -> z+240, ARCH_ROOF if hit <= 160 u above floor)
    # + 8-way short wall-backing rays (72 u at z+48 -> WALL_ALCOVE if >= 2 adjacent sectors hit solid walls)
    sec8 = [(math.cos(math.radians(k * 45.0)), math.sin(math.radians(k * 45.0))) for k in range(8)]
    b2_s, b2_e = [], []
    for c in vis_cands:
        x, y, z = c["pos"]
        b2_s.append((x, y, z + 60.0))
        b2_e.append((x, y, z + 240.0))
        for dx, dy in sec8:
            b2_s.append((x, y, z + 48.0))
            b2_e.append((x + 72.0 * dx, y + 72.0 * dy, z + 48.0))

    st2, raw2 = ts.bullet_trace(w, np.array(b2_s, np.float32), np.array(b2_e, np.float32),
                                mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
    if (st2 != 0).any():
        raise RuntimeError("off_angles roof/alcove trace failed")
    f2 = raw2[:, 0:4].copy().view("<f4")[:, 0]
    c2 = raw2[:, 0x14:0x18].copy().view("<u4")[:, 0]
    ss2 = raw2[:, 0x28] | raw2[:, 0x29]

    # Batch 3: quick fallback step check (walkable point 48 u sideways breaks sight to watched exit)
    fb_s, fb_e, fb_owner = [], [], []
    for ci, c in enumerate(vis_cands):
        x, y, z = c["pos"]
        ec = c["watch_exit"]["ec"]
        dx, dy = ec[0] - x, ec[1] - y
        d = max(math.hypot(dx, dy), 1.0)
        px, py = -dy / d * 48.0, dx / d * 48.0
        for sgn in (-1.0, 1.0):
            fx, fy = x + sgn * px, y + sgn * py
            fh = floor.query(fx, fy, z, z_tol=32.0)
            if fh is not None:
                fb_s.append((fx, fy, fh[1] + EYE_STAND_Z))
                fb_e.append((ec[0], ec[1], ec[2] + EYE_STAND_Z))
                fb_owner.append(ci)
    has_fb = [False] * len(vis_cands)
    if fb_s:
        vr_fb = ts.vis_rays(w, np.array(fb_s, np.float32), np.array(fb_e, np.float32), workers=workers)
        for fi, ci in enumerate(fb_owner):
            if int(vr_fb["quality"][fi]) == 0:
                has_fb[ci] = True

    by_zone: Dict[int, List[dict]] = defaultdict(list)
    for ci, c in enumerate(vis_cands):
        base = ci * 9
        # Roof check
        roof_hit = (ss2[base] == 0) and (f2[base] < 1.0) and ((int(c2[base]) & VISUAL_SOLID_BITS) != 0)
        roof_dz = 60.0 + float(f2[base]) * 180.0 if roof_hit else 999.0
        is_arch = roof_dz <= 160.0

        # Wall backing check (>= 2 adjacent wall sectors within 72 u)
        wmask = 0
        for k in range(8):
            ri = base + 1 + k
            if ss2[ri] == 0 and f2[ri] < 0.99 and (int(c2[ri]) & VISUAL_SOLID_BITS) != 0:
                wmask |= (1 << k)
        adj_walls = sum(bool((wmask & (1 << k)) and (wmask & (1 << ((k + 1) % 8)))) for k in range(8))
        is_alcove = adj_walls >= 1 and bin(wmask).count("1") <= 6

        flags = (
            (OFF_FLAG_ARCH_ROOF if is_arch else 0)
            | (OFF_FLAG_WALL_ALCOVE if is_alcove else 0)
            | (OFF_FLAG_TALL_GRASS if c["is_grass"] else 0)
            | (OFF_FLAG_HAS_FALLBACK if has_fb[ci] else 0)
        )
        # Keep only spots with real concealment/structural backing (arch roof, wall alcove, or tall grass!)
        if (flags & (OFF_FLAG_ARCH_ROOF | OFF_FLAG_WALL_ALCOVE | OFF_FLAG_TALL_GRASS)) == 0:
            continue

        # Score 0..255: sweet-spot off-angle (45..75 deg) + arch/grass/alcove + fallback
        deg = c["offset_deg"]
        ang_score = max(0.0, 1.0 - abs(deg - 58.0) / 45.0)
        score = 80.0 * ang_score
        if is_arch:
            score += 65.0
        if c["is_grass"]:
            score += 80.0
        if is_alcove:
            score += 45.0
        if has_fb[ci]:
            score += 30.0
        score_u8 = max(1, min(255, int(round(score))))

        ex = c["watch_exit"]
        watch_ang = math.degrees(math.atan2(ex["ec"][1] - c["pos"][1], ex["ec"][0] - c["pos"][0])) % 360.0
        watch_sec = int(round(watch_ang / 45.0)) % 8
        by_zone[c["zone_id"]].append({
            "pos": c["pos"], "zone_id": c["zone_id"],
            "watch_exit_idx": ex["idx"], "approach_offset_deg": deg,
            "flags": flags, "watch_sector_8": watch_sec, "score_u8": score_u8,
            "watch_ec": ex["ec"], "grass_name": c.get("grass_name", ""),
        })

    # Cluster per zone (>= 64 u spacing, up to MAX_OFF_PER_ZONE=6)
    picked_all: List[dict] = []
    for zid in sorted(by_zone):
        pool = sorted(by_zone[zid], key=lambda e: (-e["score_u8"], -int(bool(e["flags"] & OFF_FLAG_TALL_GRASS))))
        picked = []
        for e in pool:
            if any(math.hypot(e["pos"][0] - p["pos"][0], e["pos"][1] - p["pos"][1]) < 64.0 and
                   abs(e["pos"][2] - p["pos"][2]) < 48.0 for p in picked):
                continue
            picked.append(e)
            if len(picked) >= MAX_OFF_PER_ZONE:
                break
        picked_all.extend(picked)
    return picked_all


# ------------------------------------------------------------------ Section 4: Elevated Vantage Posts (.btc1 v2)
def load_unbreakable_glass_aabbs(mapname: str) -> List[Tuple[float, float, float, float, float, float]]:
    """Extract world AABBs of all unbreakable/bulletproof glass brushes (contents & 0x10 and piece == 0, glassfind.py)."""
    from bake import world_for

    bw = world_for(mapname)
    idx = np.flatnonzero((bw.brush_contents & CONTENTS_GLASS) != 0)
    aabbs: List[Tuple[float, float, float, float, float, float]] = []
    for i in idx:
        bid = int(bw.brush_id[i])
        piece = struct.unpack_from("<H", bw._raw_brushes, bid * 36 + 2)[0]
        if piece == 0:
            lo = bw.brush_lo[i]
            hi = bw.brush_hi[i]
            aabbs.append((float(lo[0]), float(lo[1]), float(lo[2]),
                          float(hi[0]), float(hi[1]), float(hi[2])))
    return aabbs


def segment_hits_aabb(
    a: Tuple[float, float, float],
    b: Tuple[float, float, float],
    aabb: Tuple[float, float, float, float, float, float],
    pad: float = 0.5,
) -> bool:
    """Exact 3D Kay-Kajiya segment-vs-AABB intersection."""
    t0, t1 = 0.0, 1.0
    for k in range(3):
        lo = aabb[k] - pad
        hi = aabb[k + 3] + pad
        d = b[k] - a[k]
        if abs(d) < 1e-8:
            if a[k] < lo or a[k] > hi:
                return False
            continue
        inv = 1.0 / d
        x0 = (lo - a[k]) * inv
        x1 = (hi - a[k]) * inv
        if x0 > x1:
            x0, x1 = x1, x0
        if x0 > t0:
            t0 = x0
        if x1 < t1:
            t1 = x1
        if t0 > t1:
            return False
    return True


def classify_vantage_bullet_hit(frac: float, sflags: int, cont: int, hit_type: int, hit_id: int) -> str:
    """Classify one BulletTrace raw44 hit under Rev 2 Pillar 1 glass rules.
    Returns one of: 'clear', 'breakable_glass', 'bulletproof_glass', 'skip_mesh', 'solid'.
    """
    if not (frac < 1.0):
        return "clear"
    is_brk_glass = (hit_type == 4) and (hit_id > 0)
    if is_brk_glass:
        return "breakable_glass"
    surf_type = (sflags >> 20) & 0x1F
    if surf_type == GLASS_SURF_TYPE or (cont & CONTENTS_GLASS) != 0:
        return "bulletproof_glass"
    if (cont & (CONTENTS_MESH_SKIP | CONTENTS_FOLIAGE)) != 0:
        return "skip_mesh"
    return "solid"


def vantage_trace_rays(
    w,
    start: np.ndarray,
    end: np.ndarray,
    bvo_hard: Sequence[dict],
    unbreakable_aabbs: Sequence[Tuple[float, float, float, float, float, float]],
    workers: int = 2,
    max_skips: int = 8,
) -> dict:
    """Engine-exact visibility + gunfire ray test enforcing ALL 3 Rev 2 Pillar 1 glass rules:
      1) Bulletproof glass (piece==0 -> hitType!=4 on glass hit OR unbreakable_aabbs) -> HARD BLOCKED.
      2) Breakable glass (piece>0 -> hitType==4, hitId>0) -> explicitly stepped past (+1.5 u) to full target
         so outdoor trucks/crates/walls behind the glass are honestly detected.
      3) Folds .btz BVO1 hard OBBs (opaque blinds / dense hedges) -> HARD BLOCKED.
    """
    import btz as btz_mod
    import tracesvc as ts

    a = np.asarray(start, dtype=np.float32)
    b = np.asarray(end, dtype=np.float32)
    n = len(a)
    clear = np.zeros(n, dtype=bool)
    crossed_glass = np.zeros(n, dtype=bool)
    first_glass_dist = np.full(n, -1.0, dtype=np.float32)
    hit_bulletproof = np.zeros(n, dtype=bool)
    hit_bvo = np.zeros(n, dtype=bool)
    fault_rays = 0
    if n == 0:
        return dict(clear=clear, crossed_glass=crossed_glass, first_glass_dist=first_glass_dist,
                    hit_bulletproof=hit_bulletproof, hit_bvo=hit_bvo, fault_rays=0)

    def _check_access_faults(st_arr: np.ndarray, total_n: int, label: str) -> np.ndarray:
        nonlocal fault_rays
        bad_mask = st_arr != 0
        if not bad_mask.any():
            return bad_mask
        non_access = bad_mask & (st_arr != 1)
        if non_access.any():
            codes = sorted({int(c) for c in np.unique(st_arr[non_access])})
            raise RuntimeError(
                f"vantage_trace_rays {label} non-access-fault status {codes} on "
                f"{int(non_access.sum())}/{total_n} rays"
            )
        bad_n = int(bad_mask.sum())
        max_allow = int(0.01 * total_n)  # strict <=1%, 0 tolerated when total_n < 100
        if bad_n > max_allow:
            raise RuntimeError(
                f"vantage_trace_rays {label} access fault (st=1) on {bad_n}/{total_n} rays "
                f"(exceeds 1% cap {max_allow})"
            )
        fault_rays += bad_n
        print(
            f"[warn] vantage_trace_rays {label}: {bad_n}/{total_n} st=1 access-fault rays treated as blocked",
            file=sys.stderr,
        )
        return bad_mask

    st_s, sight_hit = ts.sight_trace(w, a, b, mask=ts.SIGHT_MASK, workers=workers)
    bad_s = _check_access_faults(st_s, n, "sight_trace")
    if bad_s.any():
        sight_hit = np.array(sight_hit, copy=True)
        sight_hit[bad_s] = 1  # fail-closed: treat st=1 access faults as blocked

    idx = np.flatnonzero(sight_hit == 0)
    if len(idx) == 0:
        return dict(clear=clear, crossed_glass=crossed_glass, first_glass_dist=first_glass_dist,
                    hit_bulletproof=hit_bulletproof, hit_bvo=hit_bvo, fault_rays=int(fault_rays))

    st_b, cur_raw = ts.bullet_trace(w, a[idx], b[idx], mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
    bad_b = _check_access_faults(st_b, len(idx), "bullet_trace")
    if bad_b.any():
        cur_raw = np.array(cur_raw, copy=True)
        cur_raw[bad_b] = 0  # fail-closed: frac=0.0 -> solid blocked

    m = len(idx)
    a_sub = a[idx].astype(np.float64)
    delta = b[idx].astype(np.float64) - a_sub
    ray_len = np.sqrt(np.sum(delta * delta, axis=1))
    done = np.zeros(m, dtype=np.float64)
    finished_clear = np.zeros(m, dtype=bool)
    blocked_bp = np.zeros(m, dtype=bool)
    sub_glass = np.zeros(m, dtype=bool)
    sub_gdist = np.full(m, -1.0, dtype=np.float32)
    skip_u32 = np.uint32(CONTENTS_MESH_SKIP | CONTENTS_FOLIAGE)
    one_f32_bytes = np.array([1.0], dtype="<f4").view(np.uint8)

    for _step in range(int(max_skips)):
        frac = cur_raw[:, 0:4].copy().view("<f4")[:, 0]
        sflags = cur_raw[:, 0x10:0x14].copy().view("<u4")[:, 0]
        cont = cur_raw[:, 0x14:0x18].copy().view("<u4")[:, 0]
        htype = cur_raw[:, 0x1C:0x20].copy().view("<i4")[:, 0]
        hid = cur_raw[:, 0x20:0x22].copy().view("<u2")[:, 0]
        stype = (sflags >> np.uint32(20)) & np.uint32(0x1F)

        active = (~finished_clear) & (~blocked_bp) & (frac < 1.0)
        if not active.any():
            break

        is_brk = active & (htype == 4) & (hid > 0)
        is_any_glass = active & ((stype == np.uint32(GLASS_SURF_TYPE)) | ((cont & np.uint32(CONTENTS_GLASS)) != 0))
        is_bp = is_any_glass & (~is_brk)
        blocked_bp |= is_bp

        is_skip = active & (~is_bp) & (is_brk | ((cont & skip_u32) != 0))
        if not is_skip.any():
            break

        ni = np.flatnonzero(is_skip)
        hit_dist = done[ni] + (ray_len[ni] - done[ni]) * frac[ni].astype(np.float64)

        brk_ni = ni[is_brk[ni]]
        if len(brk_ni):
            first_set = ~sub_glass[brk_ni]
            if first_set.any():
                fi = brk_ni[first_set]
                sub_gdist[fi] = (done[fi] + (ray_len[fi] - done[fi]) * frac[fi].astype(np.float64)).astype(np.float32)
            sub_glass[brk_ni] = True

        done[ni] = hit_dist + 1.5
        past = done[ni] >= ray_len[ni]
        if past.any():
            pi = ni[past]
            finished_clear[pi] = True
            cur_raw[pi] = 0
            cur_raw[pi, 0:4] = one_f32_bytes

        go = ni[(~past) & (ray_len[ni] > 1.0)]
        if len(go) == 0:
            break
        u = done[go] / ray_len[go]
        frm = (a_sub[go] + delta[go] * u[:, None]).astype(np.float32)
        st_k, raw_k = ts.bullet_trace(w, frm, b[idx[go]], mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
        bad_k = _check_access_faults(st_k, len(go), f"step {_step + 1} bullet_trace")
        if bad_k.any():
            raw_k = np.array(raw_k, copy=True)
            raw_k[bad_k] = 0  # fail-closed: frac=0.0 -> solid blocked
        cur_raw[go] = raw_k

    # Final check on remaining rays: clear ONLY if full segment finished without hitting solid or bulletproof glass!
    frac_end = cur_raw[:, 0:4].copy().view("<f4")[:, 0]
    sflags_end = cur_raw[:, 0x10:0x14].copy().view("<u4")[:, 0]
    cont_end = cur_raw[:, 0x14:0x18].copy().view("<u4")[:, 0]
    htype_end = cur_raw[:, 0x1C:0x20].copy().view("<i4")[:, 0]
    hid_end = cur_raw[:, 0x20:0x22].copy().view("<u2")[:, 0]
    stype_end = (sflags_end >> np.uint32(20)) & np.uint32(0x1F)
    is_brk_end = (frac_end < 1.0) & (htype_end == 4) & (hid_end > 0)
    is_bp_end = (frac_end < 1.0) & (~is_brk_end) & ((stype_end == np.uint32(GLASS_SURF_TYPE)) | ((cont_end & np.uint32(CONTENTS_GLASS)) != 0))
    blocked_bp |= is_bp_end

    sub_clear = (finished_clear | (~(frac_end < 1.0))) & (~blocked_bp)

    # Belt-and-suspenders: check unbreakable glass brush AABBs + BVO1 hard OBBs on all provisionally clear rays
    clear_local = np.flatnonzero(sub_clear)
    if len(clear_local) and (unbreakable_aabbs or bvo_hard):
        ub_arr = np.array(unbreakable_aabbs, dtype=np.float64) if unbreakable_aabbs else None
        for li in clear_local:
            gi = int(idx[li])
            pa = (float(a[gi, 0]), float(a[gi, 1]), float(a[gi, 2]))
            pb = (float(b[gi, 0]), float(b[gi, 1]), float(b[gi, 2]))
            if ub_arr is not None:
                rx0, rx1 = min(pa[0], pb[0]) - 0.5, max(pa[0], pb[0]) + 0.5
                ry0, ry1 = min(pa[1], pb[1]) - 0.5, max(pa[1], pb[1]) + 0.5
                rz0, rz1 = min(pa[2], pb[2]) - 0.5, max(pa[2], pb[2]) + 0.5
                cand_ub = np.flatnonzero(
                    (ub_arr[:, 3] >= rx0) & (ub_arr[:, 0] <= rx1) &
                    (ub_arr[:, 4] >= ry0) & (ub_arr[:, 1] <= ry1) &
                    (ub_arr[:, 5] >= rz0) & (ub_arr[:, 2] <= rz1)
                )
                hit_ub = False
                for ui in cand_ub:
                    if segment_hits_aabb(pa, pb, unbreakable_aabbs[int(ui)], pad=0.5):
                        hit_ub = True
                        break
                if hit_ub:
                    sub_clear[li] = False
                    blocked_bp[li] = True
                    continue
            if bvo_hard and btz_mod.test_obb_segment(pa, pb, bvo_hard) == btz_mod.RAY_BLOCKED:
                sub_clear[li] = False
                hit_bvo[gi] = True

    clear[idx] = sub_clear
    crossed_glass[idx] = sub_glass
    first_glass_dist[idx] = sub_gdist
    hit_bulletproof[idx] = blocked_bp
    return dict(clear=clear, crossed_glass=crossed_glass, first_glass_dist=first_glass_dist,
                hit_bulletproof=hit_bulletproof, hit_bvo=hit_bvo, fault_rays=int(fault_rays))


def _poly_min_width_and_axes(pts: np.ndarray) -> Tuple[float, Tuple[float, float], Tuple[float, float]]:
    """Compute oriented minimum width of a 2D convex polygon and its (major_dir, minor_dir) unit vectors."""
    c = pts.mean(axis=0)
    q = pts - c
    if len(pts) < 3:
        return 0.0, (1.0, 0.0), (0.0, 1.0)
    cov = q.T @ q
    vals, vecs = np.linalg.eigh(cov)
    maj = vecs[:, 1]
    mn = vecs[:, 0]
    maj_u = (float(maj[0]), float(maj[1]))
    min_u = (float(mn[0]), float(mn[1]))
    proj_min = q @ mn
    width = float(proj_min.max() - proj_min.min())
    return width, maj_u, min_u


def _poly_area_2d(pts: np.ndarray) -> float:
    """Compute unsigned 2D area of a polygon via the shoelace formula."""
    if len(pts) < 3:
        return 0.0
    x = pts[:, 0]
    y = pts[:, 1]
    return float(0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def is_dead_end_mantle_perch_area(
    poly_area_u2: float,
    min_width_u: float,
    walk_portal_neighbors: int,
    in_link_kinds: Sequence[int],
    out_link_kinds: Sequence[int],
    max_area_u2: float = DEAD_END_PERCH_MAX_AREA_U2,
    max_width_u: float = DEAD_END_PERCH_MAX_WIDTH_U,
) -> bool:
    """True when an area is a tiny single-entry dead-end mantle/drop perch (e.g. Dome area 603).

    Rejects small narrow ledges (<= 2600 u^2, min width <= 42 u) with <= 1 walk portal neighbor
    and mantle/drop-only choke access, while preserving:
      - wide overlooks (area > 2600 u^2 or min width > 42 u),
      - multi-exit walkways / catwalks (>= 2 distinct walk portal neighbors),
      - breakable glass window sills (LINK_KIND_PANE) and ladder-top landings (LINK_KIND_LADDER).
    """
    if poly_area_u2 > max_area_u2 or min_width_u > max_width_u:
        return False
    if walk_portal_neighbors > 1:
        return False
    in_set = {int(k) for k in in_link_kinds}
    out_set = {int(k) for k in out_link_kinds}
    if (in_set | out_set) & {LINK_KIND_PANE, LINK_KIND_LADDER}:
        return False
    has_mantle_in = LINK_KIND_MANTLE in in_set
    has_drop_out = bool(out_set & {LINK_KIND_DROP, LINK_KIND_RUNOFF})
    has_mantle_or_drop = bool((in_set | out_set) & {LINK_KIND_DROP, LINK_KIND_MANTLE, LINK_KIND_RUNOFF})
    if walk_portal_neighbors == 0:
        return has_mantle_or_drop
    return has_mantle_in and has_drop_out


def find_dead_end_mantle_perch_areas(bna: dict, floor: BnaFloor) -> set:
    """Return the set of .bna area IDs classified as tiny single-entry dead-end mantle perches."""
    walk_nbrs: Dict[int, set] = defaultdict(set)
    for po in bna.get("portals", ()):
        fr = int(po["from_area"])
        to = int(po["to_area"])
        if fr != to:
            walk_nbrs[fr].add(to)
            walk_nbrs[to].add(fr)

    links_in: Dict[int, set] = defaultdict(set)
    links_out: Dict[int, set] = defaultdict(set)
    for lk in bna.get("links", ()):
        kind = int(lk["kind"])
        from_aids = lk.get("from_areas")
        to_aids = lk.get("to_areas")
        if from_aids is None and "from_area" in lk:
            from_aids = [int(lk["from_area"])]
        if to_aids is None and "to_area" in lk:
            to_aids = [int(lk["to_area"])]
        if from_aids is None and "take_mid" in lk:
            hf = floor.query(*lk["take_mid"], z_tol=32.0)
            from_aids = [hf[0]] if hf is not None else []
        if to_aids is None and "land_mid" in lk:
            ht = floor.query(*lk["land_mid"], z_tol=32.0)
            to_aids = [ht[0]] if ht is not None else []
        for aid in (from_aids or ()):
            links_out[int(aid)].add(kind)
        for aid in (to_aids or ()):
            links_in[int(aid)].add(kind)

    excluded: set = set()
    for a in bna.get("areas", ()):
        aid = int(a["id"])
        pts = a["pts"]
        pa = _poly_area_2d(pts)
        min_w, _maj_u, _min_u = _poly_min_width_and_axes(pts)
        if is_dead_end_mantle_perch_area(
            poly_area_u2=pa,
            min_width_u=min_w,
            walk_portal_neighbors=len(walk_nbrs[aid]),
            in_link_kinds=links_in[aid],
            out_link_kinds=links_out[aid],
        ):
            excluded.add(aid)
    return excluded


def sample_vantage_candidates(
    bna: dict,
    floor: BnaFloor,
    vindex: VisualTruthIndex,
    spacing: float = 32.0,
    dead_end_perch_areas: Optional[set] = None,
) -> Tuple[List[dict], int]:
    """Sample vantage standing candidates:
      - 4-8 u inward (6.0 u, fallback 4.0 u) from non-portal .bna boundary edges, AND
      - polygon-centerline fallback for narrow 16-32 u ledges/catwalks (<= 40 u wide, Highrise cranes / Favela lips).
      - Rejects spots inside VisualTruthIndex explosive-hazard zones and tiny single-entry dead-end mantle perches.
    Returns (candidates, explosive_rejected_count).
    """
    if dead_end_perch_areas is None:
        dead_end_perch_areas = find_dead_end_mantle_perch_areas(bna, floor)

    portals_by_area: Dict[int, List[Tuple[Tuple[float, float], Tuple[float, float]]]] = defaultdict(list)
    for po in bna["portals"]:
        p2 = (po["p"][0], po["p"][1])
        q2 = (po["q"][0], po["q"][1])
        portals_by_area[po["from_area"]].append((p2, q2))
        portals_by_area[po["to_area"]].append((p2, q2))

    def _edge_covered_by_portal(aid: int, mx: float, my: float) -> bool:
        for (px, py), (qx, qy) in portals_by_area.get(aid, ()):
            vx, vy = qx - px, qy - py
            l2 = vx * vx + vy * vy
            if l2 < 1e-4:
                continue
            t = max(0.0, min(1.0, ((mx - px) * vx + (my - py) * vy) / l2))
            if math.hypot(mx - (px + t * vx), my - (py + t * vy)) <= 10.0:
                return True
        return False

    seen: set = set()
    cands: List[dict] = []
    explosive_rejected = 0

    def _try_add(px: float, py: float, ref_z: float, ox: float, oy: float, narrow: bool) -> bool:
        nonlocal explosive_rejected
        hit = floor.query(px, py, ref_z, z_tol=32.0)
        if hit is None or hit[2] < 0:
            return False
        aid, fz, zid = hit
        if aid in dead_end_perch_areas:
            return False
        if (vindex.near_explosive(px, py, fz + 24.0) is not None or
                vindex.near_explosive(px, py, fz + 12.0) is not None):
            explosive_rejected += 1
            return False
        sec8 = int(round((math.degrees(math.atan2(oy, ox)) % 360.0) / 45.0)) % 8
        key = (zid, int(round(px / 28.0)), int(round(py / 28.0)), int(round(fz / 64.0)), sec8)
        if key in seen:
            return False
        seen.add(key)
        cands.append({
            "pos": (float(px), float(py), float(fz)),
            "zone_id": int(zid),
            "area_id": int(aid),
            "out_dir": (float(ox), float(oy)),
            "narrow_ledge": bool(narrow),
        })
        return True

    for a in bna["areas"]:
        if a["stance"] > 1 or (a["flags"] & 4):  # standable areas only
            continue
        aid = a["id"]
        if aid in dead_end_perch_areas:
            continue
        zid = int(floor.a2z[aid]) if aid < len(floor.a2z) else -1
        if zid < 0:
            continue
        pts = a["pts"]
        n = len(pts)
        cx, cy = float(pts[:, 0].mean()), float(pts[:, 1].mean())
        min_w, maj_u, min_u = _poly_min_width_and_axes(pts)
        if min_w <= 40.0:
            off_plus = floor.query(cx + 26.0 * min_u[0], cy + 26.0 * min_u[1], a["z"], z_tol=14.0) is None
            off_minus = floor.query(cx - 26.0 * min_u[0], cy - 26.0 * min_u[1], a["z"], z_tol=14.0) is None
            is_narrow_poly = bool(off_plus and off_minus)
        else:
            is_narrow_poly = False

        # A) Boundary edges (6.0 u inward, fallback 4.0 u, then centerline if narrow)
        for i in range(n):
            p0 = pts[i]
            p1 = pts[(i + 1) % n]
            ex, ey = float(p1[0] - p0[0]), float(p1[1] - p0[1])
            elen = math.hypot(ex, ey)
            if elen < 18.0:
                continue
            nx, ny = -ey / elen, ex / elen
            midx, midy = 0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])
            if nx * (cx - midx) + ny * (cy - midy) < 0.0:
                nx, ny = -nx, -ny
            ox, oy = -nx, -ny  # outward normal facing window/ledge
            steps = max(1, int(round(elen / spacing)))
            for k in range(steps):
                t = (k + 0.5) / steps
                bx = float(p0[0] + t * ex)
                by = float(p0[1] + t * ey)
                if _edge_covered_by_portal(aid, bx, by):
                    continue
                added = _try_add(bx + 6.0 * nx, by + 6.0 * ny, a["z"], ox, oy, is_narrow_poly)
                if not added:
                    added = _try_add(bx + 4.0 * nx, by + 4.0 * ny, a["z"], ox, oy, is_narrow_poly)
                if not added and is_narrow_poly:
                    # Centerline fallback when boundary edge is on a razor-thin catwalk/lip
                    _try_add(cx, cy, a["z"], ox, oy, True)

        # B) Explicit polygon-centerline sampling on narrow 16-32 u ledges/catwalks (Highrise cranes, Favela roof lips)
        if is_narrow_poly:
            q = pts - np.array([cx, cy])
            proj_maj = q @ np.array(maj_u)
            t_lo, t_hi = float(proj_maj.min()), float(proj_maj.max())
            span = max(0.0, t_hi - t_lo)
            steps = max(1, int(round(span / 36.0)))
            for k in range(steps):
                t = t_lo + (k + 0.5) / steps * span if span > 8.0 else 0.0
                sx = cx + t * maj_u[0]
                sy = cy + t * maj_u[1]
                _try_add(sx, sy, a["z"], min_u[0], min_u[1], True)
                _try_add(sx, sy, a["z"], -min_u[0], -min_u[1], True)

    return cands, explosive_rejected


def zone_sample_points(bna: dict, btz_data: dict) -> Dict[int, List[Tuple[float, float, float]]]:
    """Return up to 4 well-spread walkable floor sample points per BTZ zone."""
    areas_by_zone: Dict[int, List[Tuple[float, float, float]]] = defaultdict(list)
    a2z = btz_data["area_to_zone"]
    for a in bna["areas"]:
        if a["stance"] > 1 or (a["flags"] & 4):
            continue
        aid = a["id"]
        zid = int(a2z[aid]) if aid < len(a2z) else -1
        if zid < 0 or zid >= len(btz_data["zones"]):
            continue
        pts = a["pts"]
        cx, cy = float(pts[:, 0].mean()), float(pts[:, 1].mean())
        pa, pb, pc, _dev = a["plane"]
        cz = float(pa * cx + pb * cy + pc)
        areas_by_zone[zid].append((cx, cy, cz))

    out: Dict[int, List[Tuple[float, float, float]]] = {}
    for z in btz_data["zones"]:
        zid = int(z["zone_id"])
        pool = areas_by_zone.get(zid, [])
        if not pool:
            out[zid] = [tuple(float(v) for v in z["center"])]
            continue
        # Start with the point closest to zone center, then greedy farthest-point up to 4 samples
        zc = z["center"]
        first = min(pool, key=lambda p: (p[0] - zc[0]) ** 2 + (p[1] - zc[1]) ** 2)
        picked = [first]
        while len(picked) < 4 and len(picked) < len(pool):
            best_p = max(
                pool,
                key=lambda p: min((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 for q in picked),
            )
            if min(math.hypot(best_p[0] - q[0], best_p[1] - q[1]) for q in picked) < 24.0:
                break
            picked.append(best_p)
        out[zid] = picked
    return out


def angle_to_sec8(dx: float, dy: float) -> int:
    """Quantize 2D world direction (dx, dy) into 8 compass sectors: bit k = 45*k deg CCW from +X East."""
    return int(round((math.degrees(math.atan2(dy, dx)) % 360.0) / 45.0)) % 8


def filter_targets_within_cone(
    stand_pos: Tuple[float, float, float],
    window_aim_pos: Tuple[float, float, float],
    ranked_tzs: Sequence[Tuple[int, dict]],
    zones: Sequence[dict],
    min_cos: float = VANTAGE_CONE_COS_STRICT,
) -> List[Tuple[int, dict]]:
    """Keep ONLY target zones whose BTZ zone center lies strictly within <=50 deg of stand_pos -> window_aim_pos."""
    sx, sy = float(stand_pos[0]), float(stand_pos[1])
    adx = float(window_aim_pos[0]) - sx
    ady = float(window_aim_pos[1]) - sy
    alen = math.hypot(adx, ady)
    if alen < 1e-4:
        return []
    ax, ay = adx / alen, ady / alen
    kept: List[Tuple[int, dict]] = []
    for tz, rec in ranked_tzs:
        tx, ty = float(zones[tz]["center"][0]), float(zones[tz]["center"][1])
        dx, dy = tx - sx, ty - sy
        d2d = math.hypot(dx, dy)
        if d2d < 1e-4:
            continue
        if (dx * ax + dy * ay) / d2d >= min_cos:
            kept.append((tz, rec))
    return kept


def compute_vantage_pie_score(
    primary_vf: float,
    exposed_mask_8: int,
    aim_dx: float,
    aim_dy: float,
    is_high_ground: bool,
    is_sill_cover: bool,
    roof_shelter: bool,
    primary_crouch: bool,
    primary_glass: bool,
    n_cone_targets: int,
) -> int:
    """Angular pie_score_u8 (1..255): rewards strong primary sightline + sill/roof cover while heavily penalizing
    angular spread (popcount(exposed_mask_8)) and open back/flank sectors opposite stand_pos -> window_aim_pos.
    Walled office windows (1-2 bits, covered back) score ~200-230; 360-deg crane/helipad perches (6-8 bits) score ~50-80.
    """
    m8 = int(exposed_mask_8) & 0xFF
    exp_bits = bin(m8).count("1")
    aim_sec = angle_to_sec8(aim_dx, aim_dy)
    direct_back = 1 if (m8 & (1 << ((aim_sec + 4) % 8))) else 0
    rear_flanks = (
        (1 if (m8 & (1 << ((aim_sec + 3) % 8))) else 0)
        + (1 if (m8 & (1 << ((aim_sec + 5) % 8))) else 0)
    )
    side_flanks = (
        (1 if (m8 & (1 << ((aim_sec + 2) % 8))) else 0)
        + (1 if (m8 & (1 << ((aim_sec + 6) % 8))) else 0)
    )

    base = (
        135.0
        + 25.0 * max(0.0, min(1.0, float(primary_vf)))
        + (20.0 if is_high_ground else 5.0)
        + (28.0 if is_sill_cover else 0.0)
        + (22.0 if roof_shelter else 0.0)
        + (10.0 if primary_crouch else 0.0)
        - (8.0 if primary_glass else 0.0)
    )
    walled_bonus = 0.0
    if direct_back == 0 and rear_flanks == 0:
        if exp_bits <= 2:
            walled_bonus = 20.0
        elif exp_bits == 3 and side_flanks == 0:
            walled_bonus = 10.0
    spread_pen = 12.0 * max(0, exp_bits - 2)
    back_pen = 26.0 * direct_back + 11.0 * rear_flanks + 6.0 * side_flanks
    fan_pen = min(16.0, 4.0 * max(0, int(n_cone_targets) - 4))
    score = base + walled_bonus - spread_pen - back_pen - fan_pen
    return max(1, min(255, int(round(score))))


def _vantage_mask_key(p: dict) -> Tuple[int, int, int, int, int]:
    sx, sy, sz = p["stand_pos"]
    wx, wy = float(p["window_aim_pos"][0]), float(p["window_aim_pos"][1])
    adx, ady = wx - float(sx), wy - float(sy)
    asec = angle_to_sec8(adx, ady) if (adx * adx + ady * ady) >= 1e-6 else 0
    return (int(p["zone_id"]), int(round(sx * 10.0)), int(round(sy * 10.0)), int(round(sz * 10.0)), asec)


def compute_vantage_exposed_masks(
    w,
    posts: Sequence[dict],
    zones: Sequence[dict],
    pool_xyz: np.ndarray,
    pool_z: np.ndarray,
    pool_pri: np.ndarray,
    pool_is_edge: np.ndarray,
    bvo_hard: Sequence[dict],
    unbreakable_aabbs: Sequence[Tuple[float, float, float, float, float, float]],
    workers: int = 2,
    probes_per_sector: int = 4,
    seed_masks: Optional[Dict[Tuple[int, int, int, int, int], int]] = None,
    btz_exits: Optional[Sequence[dict]] = None,
) -> Dict[Tuple[int, int, int, int, int], int]:
    """Compute 360-deg other-zone exterior gunfire exposure mask (exposed_mask_8, bit k = 45*k deg CCW from +X East)
    from other-zone shooter points (tz != my_zone at ANY elevation: below, same floor, or higher roofs/windows)
    onto stand_pos + (0, 0, 56.0), folding BVO1 hard OBBs and bulletproof glass.
    Own-zone interior air (tz == my_zone) and skybox cliffs (no zones) set 0 bits.
    For enclosed roofed indoor vantage posts (roof_shelter and zone sky_exposure <= 0.35), excludes short-range
    same-building interior back-room/hallway doorway shooters while keeping true outdoor courtyard/roof/opposite-
    building snipers; open cranes and unroofed/open-sided perches retain full 360-deg gunfire exposure.
    """
    n_zones = len(zones)
    indoor_z = np.array(
        [float(z.get("sky_exposure", 1.0)) <= VANTAGE_INDOOR_SKY_MAX for z in zones],
        dtype=bool,
    )
    indoor_comp = np.full(n_zones, -1, dtype=np.int32)
    has_exits = bool(btz_exits)
    if has_exits and n_zones > 0:
        adj_in: List[List[int]] = [[] for _ in range(n_zones)]
        for ex in btz_exits or ():
            u = int(ex["from_zone"])
            v = int(ex["to_zone"])
            if 0 <= u < n_zones and 0 <= v < n_zones and indoor_z[u] and indoor_z[v]:
                adj_in[u].append(v)
                adj_in[v].append(u)
        cid = 0
        for zi in range(n_zones):
            if not indoor_z[zi] or indoor_comp[zi] >= 0:
                continue
            stack = [zi]
            indoor_comp[zi] = cid
            while stack:
                u = stack.pop()
                for nb in adj_in[u]:
                    if indoor_comp[nb] < 0:
                        indoor_comp[nb] = cid
                        stack.append(nb)
            cid += 1

    masks: Dict[Tuple[int, int, int, int, int], int] = {}
    # pk -> (my_z, sx, sy, sz, aim_ux, aim_uy, roof_shelter)
    unique_posts: Dict[Tuple[int, int, int, int, int], Tuple[int, float, float, float, float, float, bool]] = {}
    for p in posts:
        pk = _vantage_mask_key(p)
        sx, sy, sz = p["stand_pos"]
        wx, wy = float(p["window_aim_pos"][0]), float(p["window_aim_pos"][1])
        adx, ady = wx - float(sx), wy - float(sy)
        alen = math.hypot(adx, ady)
        aux, auy = (adx / alen, ady / alen) if alen > 1e-4 else (1.0, 0.0)
        roof_sh = bool(p.get("_roof_shelter", bool(int(p.get("flags", 0)) & VANTAGE_ROOF_SHELTER)))
        if pk not in unique_posts:
            unique_posts[pk] = (int(p["zone_id"]), float(sx), float(sy), float(sz), aux, auy, roof_sh)
            masks[pk] = int(seed_masks.get(pk, 0)) if seed_masks else 0
        # Seed bits already proven by this post's own verified Pass-2 targets (guaranteed reciprocal gunfire!)
        for t in p.get("targets", ()):
            tz = int(t["target_zone"])
            tx, ty = float(zones[tz]["center"][0]), float(zones[tz]["center"][1])
            dx, dy = tx - sx, ty - sy
            if dx * dx + dy * dy >= 16.0:
                masks[pk] |= (1 << angle_to_sec8(dx, dy))

    if len(pool_xyz) == 0 or not unique_posts:
        return masks

    ray_a: List[Tuple[float, float, float]] = []
    ray_b: List[Tuple[float, float, float]] = []
    ray_meta: List[Tuple[Tuple[int, int, int, int, int], int]] = []  # (pos_key, sector_k)

    px_all = pool_xyz[:, 0]
    py_all = pool_xyz[:, 1]
    pz_all = pool_xyz[:, 2]

    for pk, (my_z, sx, sy, sz, aux, auy, roof_sh) in unique_posts.items():
        cur_m = masks[pk]
        if cur_m == 0xFF:
            continue
        dx = px_all - sx
        dy = py_all - sy
        dz = pz_all - sz
        d2d_sq = dx * dx + dy * dy
        d3d_sq = d2d_sq + dz * dz
        valid = (pool_z != my_z) & (d2d_sq >= 1024.0) & (d3d_sq <= 2600.0 * 2600.0)
        if roof_sh and 0 <= my_z < n_zones and bool(indoor_z[my_z]):
            d2d_all = np.sqrt(d2d_sq)
            shooter_in = indoor_z[pool_z]
            if has_exits:
                my_comp = int(indoor_comp[my_z])
                same_bldg = shooter_in & (indoor_comp[pool_z] == my_comp) & (my_comp >= 0)
            else:
                same_bldg = shooter_in & (d2d_all <= VANTAGE_INDOOR_REAR_DIST)
            dot_aim = (dx * aux + dy * auy) / np.maximum(d2d_all, 1e-6)
            # Strictly same-building interior exclusion ONLY (never excludes separate buildings across streets/courtyards
            # or wide open-office side crossfire >320 u with dot > 0.15):
            is_back_doorway = same_bldg & (
                (d2d_all <= VANTAGE_INDOOR_DOORWAY_DIST)
                | ((dot_aim <= VANTAGE_INDOOR_REAR_DOT_MAX) & (d2d_all <= VANTAGE_INDOOR_REAR_DIST))
            )
            valid = valid & (~is_back_doorway)
        vi = np.flatnonzero(valid)
        if len(vi) == 0:
            continue
        ang_deg = np.degrees(np.arctan2(dy[vi], dx[vi])) % 360.0
        secs = (np.rint(ang_deg / 45.0).astype(np.int32)) % 8
        d2d_v = np.sqrt(d2d_sq[vi])
        pz_v = pz_all[vi]
        pri_v = pool_pri[vi]
        z_v = pool_z[vi]
        edge_v = pool_is_edge[vi]

        tgt_pt = (sx, sy, sz + 56.0)
        for k in range(8):
            if cur_m & (1 << k):
                continue
            sk = np.flatnonzero(secs == k)
            if len(sk) == 0:
                continue
            picked_local: List[int] = []
            used_z: set = set()

            def _pick_best(score_arr: np.ndarray, prefer_new_zone: bool = True) -> None:
                order = np.argsort(-score_arr)
                for oi in order:
                    loc = int(sk[int(oi)])
                    if loc in picked_local:
                        continue
                    zz = int(z_v[loc])
                    if prefer_new_zone and zz in used_z:
                        continue
                    picked_local.append(loc)
                    used_z.add(zz)
                    return
                # Fallback if all remaining points are in already-used zones
                for oi in order:
                    loc = int(sk[int(oi)])
                    if loc not in picked_local:
                        picked_local.append(loc)
                        return

            # 1) Closest other-zone shooter in sector k (adjacent doorway/alley/opposite balcony)
            _pick_best(-d2d_v[sk], prefer_new_zone=False)
            if len(picked_local) < probes_per_sector and len(sk) > len(picked_local):
                # 2) Highest-elevation other-zone shooter in sector k (sniper rooftops/windows looking down!)
                _pick_best(pz_v[sk] - 0.08 * d2d_v[sk], prefer_new_zone=True)
            if len(picked_local) < probes_per_sector and len(sk) > len(picked_local):
                # 3) Most prominent open/window-edge shooter in sector k
                _pick_best(pri_v[sk] + 350.0 * edge_v[sk] - 0.18 * d2d_v[sk], prefer_new_zone=True)
            # 4..probes_per_sector) Additional distinct-zone / diverse-distance shooters
            while len(picked_local) < probes_per_sector and len(picked_local) < len(sk):
                # Prefer high-elevation or window-edge points from untested zones
                _pick_best(pri_v[sk] + 250.0 * edge_v[sk] + 0.5 * (pz_v[sk] - sz) - 0.25 * d2d_v[sk], prefer_new_zone=True)

            for loc in picked_local:
                gi = int(vi[loc])
                ray_a.append((float(px_all[gi]), float(py_all[gi]), float(pz_all[gi]) + 56.0))
                ray_b.append(tgt_pt)
                ray_meta.append((pk, k))

    if ray_a:
        vr = vantage_trace_rays(
            w, np.array(ray_a, np.float32), np.array(ray_b, np.float32),
            bvo_hard=bvo_hard, unbreakable_aabbs=unbreakable_aabbs, workers=workers,
        )
        clear_arr = vr["clear"]
        for i, (pk, k) in enumerate(ray_meta):
            if clear_arr[i]:
                masks[pk] |= (1 << k)

    return masks


def dedup_and_select_vantages(
    raw_vantages: Sequence[dict],
    max_per_zone: int = MAX_VANTAGE_PER_ZONE,
    dedup_dist: float = VANTAGE_DEDUP_DIST,
) -> List[dict]:
    """Frame-pieing priority + facing-aware 64-72 u wall deduplication keeping K <= 4 per zone.
    Same-facing spots within dedup_dist (dot(aim_a, aim_b) >= cos(50 deg)) collapse to the best-pied spot,
    while distinct openings facing >50 deg apart (corner rooms, two-sided ledges) remain separate single-opening posts
    and twin windows >= 68 u apart along the same wall both stay distinct.
    """
    def _aim_xy(e: dict) -> Tuple[float, float]:
        sx, sy = float(e["stand_pos"][0]), float(e["stand_pos"][1])
        wx, wy = float(e["window_aim_pos"][0]), float(e["window_aim_pos"][1])
        dx, dy = wx - sx, wy - sy
        l = math.hypot(dx, dy)
        return (dx / l, dy / l) if l > 1e-4 else (1.0, 0.0)

    by_zone: Dict[int, List[dict]] = defaultdict(list)
    for v in raw_vantages:
        by_zone[int(v["zone_id"])].append(v)

    selected: List[dict] = []
    for zid in sorted(by_zone):
        pool = list(by_zone[zid])
        picked: List[dict] = []
        picked_dirs: List[Tuple[float, float]] = []
        covered_primaries: set = set()
        while len(picked) < max_per_zone and pool:
            best_idx = -1
            best_key = None
            for idx_e, e in enumerate(pool):
                sx, sy, sz = e["stand_pos"]
                ex_dir, ey_dir = _aim_xy(e)
                is_dup = False
                for p, (px_dir, py_dir) in zip(picked, picked_dirs):
                    if (
                        math.hypot(sx - p["stand_pos"][0], sy - p["stand_pos"][1]) < dedup_dist
                        and abs(sz - p["stand_pos"][2]) < 20.0
                        and (ex_dir * px_dir + ey_dir * py_dir) >= VANTAGE_FACING_DEDUP_COS
                    ):
                        is_dup = True
                        break
                if is_dup:
                    continue
                ptz = int(e["targets"][0]["target_zone"]) if e.get("targets") else -1
                div_bonus = 20 if (ptz >= 0 and ptz not in covered_primaries) else 0
                key = (
                    -(int(e["pie_score_u8"]) + div_bonus),
                    -float(e.get("_primary_vis", 0.0)),
                    -int(bool(e["flags"] & VANTAGE_SILL_COVER)),
                    round(float(sx), 2),
                    round(float(sy), 2),
                )
                if best_key is None or key < best_key:
                    best_key = key
                    best_idx = idx_e
            if best_idx < 0:
                break
            chosen = pool.pop(best_idx)
            picked.append(chosen)
            picked_dirs.append(_aim_xy(chosen))
            if chosen.get("targets"):
                covered_primaries.add(int(chosen["targets"][0]["target_zone"]))
        selected.extend(picked)
    return selected


def bake_vantages(
    w,
    mapname: str,
    bna: dict,
    btz_data: dict,
    floor: BnaFloor,
    vindex: VisualTruthIndex,
    workers: int = 2,
) -> Tuple[List[dict], dict]:
    """Bake Section 4 Elevated Vantage Posts (.btc1 v2, docs/plans/vantage-spots-btc1-v2.md Pillar 1)."""
    import tracesvc as ts

    bvo_hard = [o for o in btz_data.get("visual_obbs", []) if (o["kind_flags"] & 0xFF) in (0, 1)]
    unbreakable_aabbs = load_unbreakable_glass_aabbs(mapname)
    dead_end_perch_areas = find_dead_end_mantle_perch_areas(bna, floor)
    cands, exp_rej = sample_vantage_candidates(
        bna, floor, vindex, spacing=32.0, dead_end_perch_areas=dead_end_perch_areas
    )
    stats = {
        "candidates_sampled": len(cands),
        "unbreakable_glass_brushes": len(unbreakable_aabbs),
        "rejected_dead_end_mantle_perch_areas": len(dead_end_perch_areas),
        "rejected_explosive": exp_rej,
        "rejected_bulletproof_glass": 0,
        "rejected_muzzle_sill_52u": 0,
        "fault_rays": 0,
        "rejected_bvo_obb": 0,
        "surviving_after_outward_screen": 0,
        "raw_vantages_before_dedup": 0,
    }
    if not cands:
        return [], stats

    # Pass 1: fast 56 u outward dual Eye (60 u) + Muzzle (52 u) window/sill/glass clearance screen
    # (56 u clears immediate window frame/glass/blinds without falsely hitting opposite walls across narrow urban streets!)
    n_c = len(cands)
    eye_s = np.array([(c["pos"][0], c["pos"][1], c["pos"][2] + EYE_STAND_Z) for c in cands], dtype=np.float32)
    eye_e = np.array([(c["pos"][0] + 56.0 * c["out_dir"][0], c["pos"][1] + 56.0 * c["out_dir"][1],
                       c["pos"][2] + EYE_STAND_Z) for c in cands], dtype=np.float32)
    muz_s = eye_s.copy(); muz_s[:, 2] += (MUZZLE_STAND_Z - EYE_STAND_Z)
    muz_e = eye_e.copy(); muz_e[:, 2] += (MUZZLE_STAND_Z - EYE_STAND_Z)

    vr1 = vantage_trace_rays(
        w, np.vstack([eye_s, muz_s]), np.vstack([eye_e, muz_e]),
        bvo_hard=bvo_hard, unbreakable_aabbs=unbreakable_aabbs, workers=workers,
    )

    surv: List[dict] = []
    for i, c in enumerate(cands):
        eye_ok = bool(vr1["clear"][i])
        muz_ok = bool(vr1["clear"][n_c + i])
        if vr1["hit_bulletproof"][i] or vr1["hit_bulletproof"][n_c + i]:
            stats["rejected_bulletproof_glass"] += 1
            continue
        if vr1["hit_bvo"][i] or vr1["hit_bvo"][n_c + i]:
            stats["rejected_bvo_obb"] += 1
            continue
        if eye_ok and not muz_ok:
            stats["rejected_muzzle_sill_52u"] += 1
            continue
        if not (eye_ok and muz_ok):
            continue
        c2 = dict(c)
        c2["out_crossed_glass"] = bool(vr1["crossed_glass"][i] or vr1["crossed_glass"][n_c + i])
        gdist = float(vr1["first_glass_dist"][n_c + i]) if vr1["first_glass_dist"][n_c + i] > 0.0 else float(vr1["first_glass_dist"][i])
        c2["out_glass_dist"] = gdist
        surv.append(c2)
    stats["surviving_after_outward_screen"] = len(surv)
    if not surv:
        return [], stats

    # Pass 1B: Roof shelter (up 180 u), Sill/parapet probe (outward 56 u at z+28 & z+38),
    # and Ledge-drop probe (down 260 u at stand_pos + 36*out_dir from z+52) to separate real overlooks from flat sloped streets!
    roof_s, roof_e = [], []
    sill_s, sill_e = [], []
    drop_s, drop_e = [], []
    for c in surv:
        x, y, z = c["pos"]
        ox, oy = c["out_dir"]
        roof_s.append((x, y, z + EYE_STAND_Z))
        roof_e.append((x, y, z + EYE_STAND_Z + 180.0))
        sill_s.append((x, y, z + 28.0))
        sill_e.append((x + 56.0 * ox, y + 56.0 * oy, z + 28.0))
        sill_s.append((x, y, z + 38.0))
        sill_e.append((x + 56.0 * ox, y + 56.0 * oy, z + 38.0))
        drop_s.append((x + 36.0 * ox, y + 36.0 * oy, z + MUZZLE_STAND_Z))
        drop_e.append((x + 36.0 * ox, y + 36.0 * oy, z - 256.0))

    st_r, raw_r = ts.bullet_trace(w, np.array(roof_s, np.float32), np.array(roof_e, np.float32),
                                  mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
    st_sl, raw_sl = ts.bullet_trace(w, np.array(sill_s, np.float32), np.array(sill_e, np.float32),
                                    mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
    st_dr, raw_dr = ts.bullet_trace(w, np.array(drop_s, np.float32), np.array(drop_e, np.float32),
                                    mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
    if (st_r != 0).any() or (st_sl != 0).any() or (st_dr != 0).any():
        raise RuntimeError("bake_vantages roof/sill/drop bullet_trace failed")

    fr_r = raw_r[:, 0:4].copy().view("<f4")[:, 0]
    co_r = raw_r[:, 0x14:0x18].copy().view("<u4")[:, 0]
    ss_r = raw_r[:, 0x28] | raw_r[:, 0x29]

    fr_sl = raw_sl[:, 0:4].copy().view("<f4")[:, 0]
    sf_sl = raw_sl[:, 0x10:0x14].copy().view("<u4")[:, 0]
    co_sl = raw_sl[:, 0x14:0x18].copy().view("<u4")[:, 0]
    ss_sl = raw_sl[:, 0x28] | raw_sl[:, 0x29]

    fr_dr = raw_dr[:, 0:4].copy().view("<f4")[:, 0]
    ss_dr = raw_dr[:, 0x28] | raw_dr[:, 0x29]

    # Measure exact top height of detected solid sills + outward ledge drop height
    top_s, top_e, top_owner = [], [], []
    for i, c in enumerate(surv):
        x, y, z = c["pos"]
        ox, oy = c["out_dir"]
        c["roof_shelter"] = bool(ss_r[i] == 0 and fr_r[i] < (100.0 / 180.0) and (int(co_r[i]) & VISUAL_SOLID_BITS) != 0)
        if ss_dr[i] == 0:
            hit_z = (z + MUZZLE_STAND_Z) - float(fr_dr[i]) * (MUZZLE_STAND_Z + 256.0)
            c["edge_drop_u"] = max(0.0, z - hit_z)
        else:
            c["edge_drop_u"] = 0.0
        c["has_solid_sill"] = False
        c["sill_dist"] = -1.0
        c["sill_top_dz"] = 0.0
        # Check z+28 (2*i) and z+38 (2*i+1)
        for off_idx, hz in ((2 * i, 28.0), (2 * i + 1, 38.0)):
            if ss_sl[off_idx] == 0 and 0.05 < fr_sl[off_idx] < 0.93:
                d_hit = float(fr_sl[off_idx]) * 56.0
                hpt = (x + d_hit * ox, y + d_hit * oy, z + hz)
                verdict, _fl, _det = vindex.classify_crouch_hit(hpt, z, int(co_sl[off_idx]), int(sf_sl[off_idx]), True)
                if verdict == "accept":
                    c["has_solid_sill"] = True
                    c["sill_dist"] = d_hit
                    # Start downward sill-top trace at z+52 (already proven clear in Pass 1!) so lintels never startsolid
                    top_s.append((hpt[0] + 2.0 * ox, hpt[1] + 2.0 * oy, z + MUZZLE_STAND_Z))
                    top_e.append((hpt[0] + 2.0 * ox, hpt[1] + 2.0 * oy, z + 10.0))
                    top_owner.append(i)
                    break

    if top_s:
        st_tp, raw_tp = ts.bullet_trace(w, np.array(top_s, np.float32), np.array(top_e, np.float32),
                                        mask=ts.BULLET_FOLIAGE_MASK, workers=workers)
        if (st_tp != 0).any():
            raise RuntimeError("bake_vantages sill top_height bullet_trace failed")
        fr_tp = raw_tp[:, 0:4].copy().view("<f4")[:, 0]
        ss_tp = raw_tp[:, 0x28] | raw_tp[:, 0x29]
        for ti, ci in enumerate(top_owner):
            if ss_tp[ti] == 0 and fr_tp[ti] < 0.99:
                dz_top = MUZZLE_STAND_Z - float(fr_tp[ti]) * (MUZZLE_STAND_Z - 10.0)
                if 24.0 <= dz_top <= 51.5:
                    surv[ci]["sill_top_dz"] = dz_top
                else:
                    surv[ci]["has_solid_sill"] = False
            else:
                surv[ci]["sill_top_dz"] = 38.0

    # Keep only candidates with true vantage geometry (sill/window, real ledge drop >= 36 u, narrow catwalk, or elevated roof shelter)
    # This eliminates flat hillside road curbs while keeping every balcony, rooftop lip, window, crane, and tower ledge!
    geom_surv = [
        c for c in surv
        if c["has_solid_sill"] or c["out_crossed_glass"] or c["edge_drop_u"] >= 36.0 or c["narrow_ledge"] or c["roof_shelter"]
    ]
    stats["surviving_after_vantage_geom"] = len(geom_surv)
    surv = geom_surv
    if not surv:
        return [], stats

    # Pass 2: Multi-point target-zone sightline verification (4 walkable points per zone, BOTH Eye 60 u & Muzzle 52 u)
    zones = btz_data["zones"]
    z_pts = zone_sample_points(bna, btz_data)

    pair_meta: List[Tuple[int, int, int]] = []  # (surv_idx, target_zone_id, sample_pt_idx)
    p2_eye_s, p2_eye_e = [], []
    p2_muz_s, p2_muz_e = [], []

    for ci, c in enumerate(surv):
        x, y, z = c["pos"]
        ox, oy = c["out_dir"]
        my_z = c["zone_id"]
        is_framed = c["has_solid_sill"] or c["out_crossed_glass"]
        cand_tzs: List[Tuple[float, int]] = []
        for tz_obj in zones:
            tz = int(tz_obj["zone_id"])
            if tz == my_z:
                continue
            tx, ty, tz_z = tz_obj["center"]
            dx, dy = tx - x, ty - y
            d2d = math.hypot(dx, dy)
            if not (72.0 <= d2d <= 2200.0):
                continue
            dot = (dx * ox + dy * oy) / d2d
            if dot < 0.25:
                continue
            dz = z - tz_z
            # Elevated overlook (>= 48 u; steep balconies down to 72 u 2D) OR framed/windowed slight overlook
            if dz >= 48.0 and (d2d >= 110.0 or dz >= 80.0):
                pass
            elif is_framed and dz >= 20.0 and d2d >= 110.0 and (c["roof_shelter"] or float(tz_obj["sky_exposure"]) >= 0.35):
                pass
            elif is_framed and c["roof_shelter"] and d2d >= 180.0 and float(tz_obj["sky_exposure"]) >= 0.45 and dz >= -8.0:
                pass
            else:
                continue
            pri = (1000.0 if dz >= 64.0 else 0.0) + float(tz_obj["walkable_area"]) * 0.002 - d2d * 0.15 + dot * 120.0
            cand_tzs.append((pri, tz))
        if not cand_tzs:
            continue
        cand_tzs.sort(key=lambda t: -t[0])
        for _pri, tz in cand_tzs[:16]:
            for pi, (px, py, pz) in enumerate(z_pts[tz]):
                p2_eye_s.append((x, y, z + EYE_STAND_Z))
                p2_eye_e.append((px, py, pz + 48.0))
                p2_muz_s.append((x, y, z + MUZZLE_STAND_Z))
                p2_muz_e.append((px, py, pz + 48.0))
                pair_meta.append((ci, tz, pi))

    if not pair_meta:
        return [], stats

    n_p2 = len(pair_meta)
    vr2 = vantage_trace_rays(
        w,
        np.vstack([np.array(p2_eye_s, np.float32), np.array(p2_muz_s, np.float32)]),
        np.vstack([np.array(p2_eye_e, np.float32), np.array(p2_muz_e, np.float32)]),
        bvo_hard=bvo_hard, unbreakable_aabbs=unbreakable_aabbs, workers=workers,
    )
    stats["fault_rays"] += int(vr2.get("fault_rays", 0))

    # Aggregate cleared points per (surv_idx, target_zone)
    by_cand_tz: Dict[int, Dict[int, dict]] = defaultdict(dict)
    for k, (ci, tz, pi) in enumerate(pair_meta):
        e_ok = bool(vr2["clear"][k])
        m_ok = bool(vr2["clear"][n_p2 + k])
        if vr2["hit_bulletproof"][k] or vr2["hit_bulletproof"][n_p2 + k]:
            stats["rejected_bulletproof_glass"] += 1
        elif e_ok and not m_ok:
            stats["rejected_muzzle_sill_52u"] += 1
        if not (e_ok and m_ok):
            continue
        rec = by_cand_tz[ci].get(tz)
        if rec is None:
            rec = {"cleared": 0, "total": len(z_pts[tz]), "glass": False, "gdist": -1.0, "pts": []}
            by_cand_tz[ci][tz] = rec
        rec["cleared"] += 1
        rec["pts"].append(z_pts[tz][pi])
        if vr2["crossed_glass"][k] or vr2["crossed_glass"][n_p2 + k]:
            rec["glass"] = True
            gd = float(vr2["first_glass_dist"][n_p2 + k]) if vr2["first_glass_dist"][n_p2 + k] > 0.0 else float(vr2["first_glass_dist"][k])
            if gd > 0.0 and (rec["gdist"] < 0.0 or gd < rec["gdist"]):
                rec["gdist"] = gd

    if not by_cand_tz:
        return [], stats

    # Pass 3: Crouched Eye (40 u) + Muzzle (32 u) test toward primary cleared point of each surviving vantage
    cr_eye_s, cr_eye_e = [], []
    cr_muz_s, cr_muz_e = [], []
    cr_owner: List[Tuple[int, int]] = []  # (ci, primary_tz)
    for ci, tz_map in by_cand_tz.items():
        x, y, z = surv[ci]["pos"]
        for tz, rec in tz_map.items():
            pt0 = rec["pts"][0]
            cr_eye_s.append((x, y, z + VANTAGE_EYE_CROUCH_Z))
            cr_eye_e.append((pt0[0], pt0[1], pt0[2] + 48.0))
            cr_muz_s.append((x, y, z + VANTAGE_MUZZLE_CROUCH_Z))
            cr_muz_e.append((pt0[0], pt0[1], pt0[2] + 48.0))
            cr_owner.append((ci, tz))

    n_cr = len(cr_owner)
    vr3 = vantage_trace_rays(
        w,
        np.vstack([np.array(cr_eye_s, np.float32), np.array(cr_muz_s, np.float32)]),
        np.vstack([np.array(cr_eye_e, np.float32), np.array(cr_muz_e, np.float32)]),
        bvo_hard=bvo_hard, unbreakable_aabbs=unbreakable_aabbs, workers=workers,
    )
    stats["fault_rays"] += int(vr3.get("fault_rays", 0))
    crouch_ok_map: Dict[Tuple[int, int], bool] = {}
    for k, (ci, tz) in enumerate(cr_owner):
        crouch_ok_map[(ci, tz)] = bool(vr3["clear"][k] and vr3["clear"][n_cr + k])

    # Index drop/pane/runoff links from .bna for VANTAGE_HAS_DROP + drop_height_u
    drop_links = [lk for lk in bna.get("links", ()) if lk["kind"] in (1, 2, 8) and lk["drop_dz"] >= 24.0]

    def _find_drop_dz(x: float, y: float, z: float) -> float:
        best_dz = 0.0
        for lk in drop_links:
            tx, ty, tz_l = lk["take_mid"]
            if abs(tz_l - z) <= 24.0 and math.hypot(tx - x, ty - y) <= 48.0:
                if lk["drop_dz"] > best_dz:
                    best_dz = lk["drop_dz"]
        return best_dz

    # Build raw vantage records: strict ONE opening per post (every target <= 50 deg from stand_pos -> window_aim_pos)
    raw_vantages: List[dict] = []
    for ci, tz_map in by_cand_tz.items():
        c = surv[ci]
        x, y, z = c["pos"]
        ox, oy = c["out_dir"]
        zid = c["zone_id"]

        ranked_tzs = sorted(
            tz_map.items(),
            key=lambda kv: (-(kv[1]["cleared"] / max(1, kv[1]["total"])), -zones[kv[0]]["walkable_area"], kv[0]),
        )
        primary_tz, primary_rec = ranked_tzs[0]

        # Compute exact window_aim_pos along sightline toward primary watched target.
        # Use primary_rec["pts"][0] if within <=35 deg of primary zone center; otherwise aim toward primary zone center
        # so primary_tz itself is strictly inside the <=50 deg cone for street pre-aim consistency.
        pt_aim = primary_rec["pts"][0]
        zc_p = zones[primary_tz]["center"]
        cdx, cdy = float(zc_p[0]) - x, float(zc_p[1]) - y
        clen = math.hypot(cdx, cdy)
        pdx, pdy = pt_aim[0] - x, pt_aim[1] - y
        plen = math.hypot(pdx, pdy)
        if clen > 1e-4 and plen > 1e-4 and ((pdx * cdx + pdy * cdy) / (plen * clen)) < math.cos(math.radians(35.0)):
            aim_tx, aim_ty, aim_tz = float(zc_p[0]), float(zc_p[1]), float(zc_p[2])
        else:
            aim_tx, aim_ty, aim_tz = float(pt_aim[0]), float(pt_aim[1]), float(pt_aim[2])

        adx = aim_tx - x
        ady = aim_ty - y
        adz = (aim_tz + 48.0) - (z + MUZZLE_STAND_Z)
        # Keep horizontal window_aim_pos squarely along the physical opening normal out_dir
        # whenever primary_tz itself lies within <=48 deg of out_dir, so window_aim_pos sits dead-center
        # in the window opening (never skewed into a jamb) and captures targets symmetrically within <=50 deg!
        dxy_p = math.hypot(adx, ady)
        if dxy_p > 1e-4:
            px_u, py_u = adx / dxy_p, ady / dxy_p
            dot_o = max(-1.0, min(1.0, px_u * ox + py_u * oy))
            if dot_o >= math.cos(math.radians(48.0)):
                adx = ox * dxy_p
                ady = oy * dxy_p
        alen = max(math.sqrt(adx * adx + ady * ady + adz * adz), 1.0)
        ux, uy, uz = adx / alen, ady / alen, adz / alen
        if primary_rec["gdist"] > 0.0 and primary_rec["gdist"] <= 56.0:
            out_step = min(60.0, primary_rec["gdist"] + 4.0)
        elif c["sill_dist"] > 0.0 and c["sill_dist"] <= 48.0:
            out_step = min(56.0, c["sill_dist"] + 8.0)
        else:
            out_step = 22.0
        win_aim = (
            float(x + ux * out_step),
            float(y + uy * out_step),
            float(z + MUZZLE_STAND_Z + max(-12.0, min(12.0, uz * out_step))),
        )

        # Enforce strict <=50 deg cone around stand_pos -> window_aim_pos (0 backwards sightlines!)
        cone_tzs = filter_targets_within_cone((x, y, z), win_aim, ranked_tzs, zones, min_cos=VANTAGE_CONE_COS_STRICT)
        if not cone_tzs:
            continue
        kept_tzs = cone_tzs[:MAX_TARGETS_PER_VANTAGE]
        primary_tz, primary_rec = kept_tzs[0]

        max_dz = max(z - float(zones[tz]["center"][2]) for tz, _r in kept_tzs)
        is_high_ground = (max_dz >= 64.0) or bool(zones[zid]["flags"] & 0x02)
        primary_crouch = crouch_ok_map.get((ci, primary_tz), False)
        is_sill_cover = bool(c["has_solid_sill"] and (24.0 <= c["sill_top_dz"] <= 51.5))
        primary_glass = bool(primary_rec["glass"])
        drop_dz = _find_drop_dz(x, y, z)
        # Require non-sill/non-glass roof-only spots to have real elevation >= 64 u (filters flat indoor archways!)
        if not (is_sill_cover or primary_glass or c["out_crossed_glass"] or c["edge_drop_u"] >= 36.0 or drop_dz >= 24.0 or c["narrow_ledge"]):
            if max_dz < 64.0:
                continue

        flags = (
            (VANTAGE_HIGH_GROUND if is_high_ground else 0)
            | (VANTAGE_SILL_COVER if is_sill_cover else 0)
            | (VANTAGE_CROUCH_SHOOT if primary_crouch else 0)
            | (VANTAGE_HAS_DROP if drop_dz >= 24.0 else 0)
            | (VANTAGE_BREAKABLE_GLASS if primary_glass else 0)
            | (VANTAGE_ROOF_SHELTER if c["roof_shelter"] else 0)
            | (VANTAGE_NARROW_LEDGE if c["narrow_ledge"] else 0)
        )

        primary_vf = primary_rec["cleared"] / max(1, primary_rec["total"])
        targets = []
        for tz, rec in kept_tzs:
            vf = rec["cleared"] / max(1, rec["total"])
            vf_u8 = max(1, min(255, int(round(vf * 255.0))))
            vfl = (
                (VANTAGE_VIS_BREAKABLE_GLASS if rec["glass"] else 0)
                | (VANTAGE_VIS_CROUCH_CLEAR if crouch_ok_map.get((ci, tz), False) else 0)
            )
            targets.append({
                "target_zone": int(tz),
                "vis_frac": vf_u8 / 255.0,
                "vis_frac_u8": vf_u8,
                "vis_flags": vfl,
            })

        raw_vantages.append({
            "stand_pos": (float(x), float(y), float(z)),
            "window_aim_pos": win_aim,
            "zone_id": int(zid),
            "flags": int(flags),
            "drop_height_u": float(drop_dz),
            "sill_top_dz": float(c["sill_top_dz"]) if is_sill_cover else 0.0,
            "pie_score_u8": 1,
            "exposed_mask_8": 0,
            "targets": targets,
            "_primary_vis": float(primary_vf),
            "_n_cone_targets": len(cone_tzs),
            "_roof_shelter": bool(c["roof_shelter"]),
            "_is_high_ground": bool(is_high_ground),
            "_is_sill_cover": bool(is_sill_cover),
            "_primary_crouch": bool(primary_crouch),
            "_primary_glass": bool(primary_glass),
        })

    if not raw_vantages:
        return [], stats

    # Build shooter-point pool for 360-deg other-zone gunfire exposure (all zone floor samples + up to 3 edge/window spots per zone)
    pool_xyz_l: List[Tuple[float, float, float]] = []
    pool_z_l: List[int] = []
    pool_pri_l: List[float] = []
    pool_edge_l: List[float] = []
    for tz_obj in zones:
        tz = int(tz_obj["zone_id"])
        pri_z = float(tz_obj["sky_exposure"]) * 400.0 + float(tz_obj["walkable_area"]) * 0.0008
        for p in z_pts[tz]:
            pool_xyz_l.append((float(p[0]), float(p[1]), float(p[2])))
            pool_z_l.append(tz)
            pool_pri_l.append(pri_z)
            pool_edge_l.append(0.0)
    # Add up to 3 well-spread surviving window/ledge spots per zone so enemy office windows looking at cranes/roofs are tested!
    surv_by_z: Dict[int, List[Tuple[float, float, float]]] = defaultdict(list)
    for c in surv:
        surv_by_z[int(c["zone_id"])].append(c["pos"])
    for tz, pts_s in surv_by_z.items():
        if not pts_s:
            continue
        pri_z = float(zones[tz]["sky_exposure"]) * 400.0 + float(zones[tz]["walkable_area"]) * 0.0008
        picked_s = [pts_s[0]]
        while len(picked_s) < 3 and len(picked_s) < len(pts_s):
            nxt = max(pts_s, key=lambda p: min((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 for q in picked_s))
            if min(math.hypot(nxt[0] - q[0], nxt[1] - q[1]) for q in picked_s) < 64.0:
                break
            picked_s.append(nxt)
        for p in picked_s:
            pool_xyz_l.append((float(p[0]), float(p[1]), float(p[2])))
            pool_z_l.append(tz)
            pool_pri_l.append(pri_z)
            pool_edge_l.append(1.0)

    pool_xyz = np.array(pool_xyz_l, dtype=np.float64)
    pool_z = np.array(pool_z_l, dtype=np.int32)
    pool_pri = np.array(pool_pri_l, dtype=np.float64)
    pool_edge = np.array(pool_edge_l, dtype=np.float64)

    btz_exits = btz_data.get("exits", ())

    # Pass 1: 360-deg other-zone gunfire exposure mask across all raw vantage candidates (4 probes/unchecked sector)
    masks_w1 = compute_vantage_exposed_masks(
        w, raw_vantages, zones, pool_xyz, pool_z, pool_pri, pool_edge,
        bvo_hard=bvo_hard, unbreakable_aabbs=unbreakable_aabbs, workers=workers, probes_per_sector=4,
        btz_exits=btz_exits,
    )
    for v in raw_vantages:
        m8 = masks_w1.get(_vantage_mask_key(v), 0)
        v["exposed_mask_8"] = int(m8)
        adx = v["window_aim_pos"][0] - v["stand_pos"][0]
        ady = v["window_aim_pos"][1] - v["stand_pos"][1]
        v["pie_score_u8"] = compute_vantage_pie_score(
            primary_vf=v["_primary_vis"],
            exposed_mask_8=m8,
            aim_dx=adx, aim_dy=ady,
            is_high_ground=v["_is_high_ground"],
            is_sill_cover=v["_is_sill_cover"],
            roof_shelter=v["_roof_shelter"],
            primary_crouch=v["_primary_crouch"],
            primary_glass=v["_primary_glass"],
            n_cone_targets=v["_n_cone_targets"],
        )

    stats["raw_vantages_before_dedup"] = len(raw_vantages)
    selected = dedup_and_select_vantages(raw_vantages, max_per_zone=MAX_VANTAGE_PER_ZONE, dedup_dist=VANTAGE_DEDUP_DIST)

    # Pass 2 precision refinement on final selected posts (up to 10 probes on any remaining 0-bit sectors, <0.2 s)
    masks_w2 = compute_vantage_exposed_masks(
        w, selected, zones, pool_xyz, pool_z, pool_pri, pool_edge,
        bvo_hard=bvo_hard, unbreakable_aabbs=unbreakable_aabbs, workers=workers,
        probes_per_sector=10, seed_masks=masks_w1, btz_exits=btz_exits,
    )
    max_cone_deg = 0.0
    for v in selected:
        m8 = masks_w2.get(_vantage_mask_key(v), v["exposed_mask_8"])
        v["exposed_mask_8"] = int(m8)
        adx = v["window_aim_pos"][0] - v["stand_pos"][0]
        ady = v["window_aim_pos"][1] - v["stand_pos"][1]
        v["pie_score_u8"] = compute_vantage_pie_score(
            primary_vf=v["_primary_vis"],
            exposed_mask_8=m8,
            aim_dx=adx, aim_dy=ady,
            is_high_ground=v["_is_high_ground"],
            is_sill_cover=v["_is_sill_cover"],
            roof_shelter=v["_roof_shelter"],
            primary_crouch=v["_primary_crouch"],
            primary_glass=v["_primary_glass"],
            n_cone_targets=v["_n_cone_targets"],
        )
        # Fail-closed invariant: verify 0 backwards (>50 deg) targets against BTZ zone center!
        alen = max(math.hypot(adx, ady), 1e-6)
        ax, ay = adx / alen, ady / alen
        sx, sy = v["stand_pos"][0], v["stand_pos"][1]
        for t in v["targets"]:
            tz = int(t["target_zone"])
            dx = float(zones[tz]["center"][0]) - sx
            dy = float(zones[tz]["center"][1]) - sy
            d2d = max(math.hypot(dx, dy), 1e-6)
            cos_v = max(-1.0, min(1.0, (dx * ax + dy * ay) / d2d))
            deg = math.degrees(math.acos(cos_v))
            if deg > max_cone_deg:
                max_cone_deg = deg
            if deg > VANTAGE_MAX_CONE_DEG + 1e-3:
                raise RuntimeError(f"vantage cone invariant violated: zone {v['zone_id']} -> tz {tz} angle {deg:.2f} deg > 50")

    exp_counts = [bin(v["exposed_mask_8"]).count("1") for v in selected]
    stats["max_target_cone_deg"] = round(max_cone_deg, 2)
    stats["exposed_bits_min"] = min(exp_counts) if exp_counts else 0
    stats["exposed_bits_mean"] = round(sum(exp_counts) / len(exp_counts), 2) if exp_counts else 0.0
    stats["exposed_bits_max"] = max(exp_counts) if exp_counts else 0
    return selected, stats


# ------------------------------------------------------------------ Checkpoint A Visual Overlay Renderer
def render_checkpoint_a_html(
    mapname: str,
    bna: dict,
    btc_data: dict,
    traps: List[dict],
    blue_portals: List[dict],
    off_rich: List[dict],
    out_path: Path,
) -> None:
    """Render clean interactive top-down SVG + zoomed inset panels for Owner Checkpoint A eyeball check.
    Colors match Plan v2 Sec 4:
      Green = verified low cover spots (with protected threat sector arcs)
      Red   = rejected fake cover traps (car windows, chain-link fences, invisible clips)
      Blue  = column-occluded portal pairs
      Cyan  = arch / alcove / tall-grass off-angle stalking spots
    """
    areas = bna["areas"]
    xs = [a["bbox"][0] for a in areas] + [a["bbox"][2] for a in areas]
    ys = [a["bbox"][1] for a in areas] + [a["bbox"][3] for a in areas]
    x0, x1 = min(xs) - 120.0, max(xs) + 120.0
    y0, y1 = min(ys) - 120.0, max(ys) + 120.0
    W, H = 1120, int(round(1120 * (y1 - y0) / max(x1 - x0, 1.0)))
    sc = W / max(x1 - x0, 1.0)

    def sx(x: float) -> float:
        return (x - x0) * sc

    def sy(y: float) -> float:
        return (y1 - y) * sc

    def draw_panel(bx0: float, by0: float, bx1: float, by1: float, pw: int, ph: int, z_filter: Optional[float] = None) -> str:
        psc = min(pw / max(bx1 - bx0, 1.0), ph / max(by1 - by0, 1.0))
        ox = 0.5 * (pw - (bx1 - bx0) * psc)
        oy = 0.5 * (ph - (by1 - by0) * psc)

        def px(x: float) -> float:
            return ox + (x - bx0) * psc

        def py(y: float) -> float:
            return oy + (by1 - y) * psc

        parts = [f'<svg width="{pw}" height="{ph}" viewBox="0 0 {pw} {ph}">',
                 f'<rect width="{pw}" height="{ph}" fill="#1d2228"/>']
        # Floor polygons
        for a in areas:
            ax0, ay0, ax1, ay1 = a["bbox"]
            if ax1 < bx0 or ax0 > bx1 or ay1 < by0 or ay0 > by1:
                continue
            if z_filter is not None and abs(a["z"] - z_filter) > 120.0:
                continue
            pstr = " ".join(f"{px(p[0]):.1f},{py(p[1]):.1f}" for p in a["pts"])
            parts.append(f'<polygon points="{pstr}" fill="#d6dce2" stroke="#b0b9c2" stroke-width="0.5"/>')

        # Blue: column-occluded portal pairs
        parts.append('<g class="layer-blue">')
        for bp in blue_portals:
            p, q = bp["p"], bp["q"]
            if not (bx0 <= p[0] <= bx1 and by0 <= p[1] <= by1):
                continue
            parts.append(f'<line x1="{px(p[0]):.1f}" y1="{py(p[1]):.1f}" x2="{px(q[0]):.1f}" y2="{py(q[1]):.1f}" '
                         f'stroke="#1d74f5" stroke-width="3.2" stroke-linecap="round">'
                         f'<title>Blue portal #{bp["portal_idx"]} ({bp["kind"]}, diff={bp["diff_sectors"]} sectors)</title></line>')
            if "p2" in bp:
                p2, q2 = bp["p2"], bp["q2"]
                parts.append(f'<line x1="{px(p2[0]):.1f}" y1="{py(p2[1]):.1f}" x2="{px(q2[0]):.1f}" y2="{py(q2[1]):.1f}" '
                             f'stroke="#4ea1ff" stroke-width="2.8" stroke-dasharray="4,2" stroke-linecap="round"/>')
        parts.append('</g>')

        # Red: rejected fake cover traps
        parts.append('<g class="layer-red">')
        for tr in traps:
            tx, ty, tz = tr["pos"]
            if not (bx0 <= tx <= bx1 and by0 <= ty <= by1):
                continue
            if z_filter is not None and abs(tz - z_filter) > 120.0:
                continue
            r = 4.5 if pw < 500 else 3.8
            x_, y_ = px(tx), py(ty)
            parts.append(f'<g><title>REJECTED TRAP ({html.escape(tr["reason"])}: {html.escape(tr["detail"])}) @ ({tx:.0f},{ty:.0f},{tz:.0f})</title>'
                         f'<line x1="{x_-r:.1f}" y1="{y_-r:.1f}" x2="{x_+r:.1f}" y2="{y_+r:.1f}" stroke="#e53935" stroke-width="2"/>'
                         f'<line x1="{x_+r:.1f}" y1="{y_-r:.1f}" x2="{x_-r:.1f}" y2="{y_+r:.1f}" stroke="#e53935" stroke-width="2"/></g>')
        parts.append('</g>')

        # Cyan: off-angle / arch / alcove / tall-grass spots
        parts.append('<g class="layer-cyan">')
        for oa in off_rich:
            ox_, oy_, oz_ = oa["pos"]
            if not (bx0 <= ox_ <= bx1 and by0 <= oy_ <= by1):
                continue
            if z_filter is not None and abs(oz_ - z_filter) > 120.0:
                continue
            fl = oa["flags"]
            tags = []
            if fl & OFF_FLAG_TALL_GRASS:
                tags.append(f"TALL_GRASS:{oa.get('grass_name','')}")
            if fl & OFF_FLAG_ARCH_ROOF:
                tags.append("ARCH_ROOF")
            if fl & OFF_FLAG_WALL_ALCOVE:
                tags.append("WALL_ALCOVE")
            if fl & OFF_FLAG_HAS_FALLBACK:
                tags.append("FALLBACK")
            x_, y_ = px(ox_), py(oy_)
            # Sightline stub toward watched exit
            wec = oa.get("watch_ec")
            if wec:
                dx, dy = wec[0] - ox_, wec[1] - oy_
                d = max(math.hypot(dx, dy), 1.0)
                ex_, ey_ = px(ox_ + dx / d * 55.0), py(oy_ + dy / d * 55.0)
                parts.append(f'<line x1="{x_:.1f}" y1="{y_:.1f}" x2="{ex_:.1f}" y2="{ey_:.1f}" stroke="#00bcd4" stroke-width="1.4" opacity="0.8"/>')
            rad = 5.5 if (fl & OFF_FLAG_TALL_GRASS) else 4.2
            fill = "#00e5ff" if (fl & OFF_FLAG_TALL_GRASS) else "#00acc1"
            parts.append(f'<circle cx="{x_:.1f}" cy="{y_:.1f}" r="{rad}" fill="{fill}" stroke="#00363d" stroke-width="1">'
                         f'<title>OFF-ANGLE ({",".join(tags)}) offset={oa["approach_offset_deg"]:.0f}deg score={oa["score_u8"]} @ ({ox_:.0f},{oy_:.0f},{oz_:.0f})</title></circle>')
        parts.append('</g>')

        # Green: verified low-cover spots with protected sector wedges
        parts.append('<g class="layer-green">')
        for lc in btc_data["low_cover"]:
            lx, ly, lz = lc["pos"]
            if not (bx0 <= lx <= bx1 and by0 <= ly <= by1):
                continue
            if z_filter is not None and abs(lz - z_filter) > 120.0:
                continue
            x_, y_ = px(lx), py(ly)
            mask = lc["cover_mask_8"] & lc["shoot_mask_8"]
            fl = lc["flags"]
            tags = []
            if fl & LOW_FLAG_VEHICLE_HULL:
                tags.append("VEHICLE_HULL")
            if fl & LOW_FLAG_VERIFIED_SMODEL:
                tags.append("SMODEL")
            if fl & LOW_FLAG_SOLID_BSP:
                tags.append("BSP")
            # Draw short direction ticks for protected threat sectors
            for k in range(8):
                if mask & (1 << k):
                    ang = math.radians(k * 45.0)
                    tx_, ty_ = x_ + 11.0 * math.cos(ang), y_ - 11.0 * math.sin(ang)
                    parts.append(f'<line x1="{x_:.1f}" y1="{y_:.1f}" x2="{tx_:.1f}" y2="{ty_:.1f}" stroke="#1b9e3e" stroke-width="2"/>')
            parts.append(f'<circle cx="{x_:.1f}" cy="{y_:.1f}" r="4.2" fill="#2ecc71" stroke="#0d4a1e" stroke-width="1">'
                         f'<title>LOW COVER ({",".join(tags)}) top={lc["cover_top_dz"]:.0f}u sectors={bin(mask).count("1")} @ ({lx:.0f},{ly:.0f},{lz:.0f})</title></circle>')
        parts.append('</g>')
        parts.append('</svg>')
        return "".join(parts)

    main_svg = draw_panel(x0, y0, x1, y1, W, max(620, min(H, 920)))

    # Build 4 zoomed 360x360 inset panels around highest-density clusters (low cover, blue columns, cyan tall grass/arches, red traps)
    insets = []
    inset_centers = []
    if btc_data["low_cover"]:
        # Densest Green low-cover area
        best_g = max(btc_data["low_cover"], key=lambda r: sum(math.hypot(r["pos"][0] - q["pos"][0], r["pos"][1] - q["pos"][1]) < 300 for q in btc_data["low_cover"]))
        inset_centers.append(("Green: Low-Cover Cluster", best_g["pos"]))
    if blue_portals:
        best_b = max(blue_portals, key=lambda r: r["diff_sectors"])
        bp = (0.5 * (best_b["p"][0] + best_b["q"][0]), 0.5 * (best_b["p"][1] + best_b["q"][1]), best_b["p"][2])
        inset_centers.append(("Blue: Column-Occluded Portals", bp))
    grass_spots = [o for o in off_rich if o["flags"] & OFF_FLAG_TALL_GRASS]
    arch_spots = [o for o in off_rich if o["flags"] & OFF_FLAG_ARCH_ROOF]
    if grass_spots:
        inset_centers.append(("Cyan: Tall-Grass Stalking Pocket", grass_spots[0]["pos"]))
    elif arch_spots:
        inset_centers.append(("Cyan: Sheltered Arch / Alcove", arch_spots[0]["pos"]))
    if traps:
        inset_centers.append((f"Red: Rejected Fake Traps ({traps[0]['reason']})", tuple(traps[0]["pos"])))

    for title, (cx, cy, cz) in inset_centers[:4]:
        insets.append(f'<div class="inset"><h3>{html.escape(title)} @ ({cx:.0f}, {cy:.0f}, {cz:.0f})</h3>'
                      + draw_panel(cx - 320, cy - 320, cx + 320, cy + 320, 340, 340, z_filter=cz) + '</div>')

    trap_counts = dict(Counter(t["reason"] for t in traps))
    off_counts = {
        "total": len(off_rich),
        "arch_roof": sum(bool(o["flags"] & OFF_FLAG_ARCH_ROOF) for o in off_rich),
        "wall_alcove": sum(bool(o["flags"] & OFF_FLAG_WALL_ALCOVE) for o in off_rich),
        "tall_grass": sum(bool(o["flags"] & OFF_FLAG_TALL_GRASS) for o in off_rich),
        "has_fallback": sum(bool(o["flags"] & OFF_FLAG_HAS_FALLBACK) for o in off_rich),
    }
    low_counts = {
        "total": len(btc_data["low_cover"]),
        "bsp_solid": sum(bool(r["flags"] & LOW_FLAG_SOLID_BSP) for r in btc_data["low_cover"]),
        "verified_smodel": sum(bool(r["flags"] & LOW_FLAG_VERIFIED_SMODEL) for r in btc_data["low_cover"]),
        "vehicle_hull": sum(bool(r["flags"] & LOW_FLAG_VEHICLE_HULL) for r in btc_data["low_cover"]),
    }

    page = f"""<!doctype html><html><head><meta charset="utf-8">
<title>Checkpoint A: {html.escape(mapname)} (.btc1 Tactical Overlay)</title>
<style>
body{{font-family:Segoe UI,Arial,sans-serif;margin:16px;background:#12161b;color:#e6edf3}}
h1,h2,h3{{margin:6px 0}} .bar{{display:flex;gap:14px;flex-wrap:wrap;margin:10px 0;align-items:center}}
.pill{{padding:5px 10px;border-radius:14px;font-size:13px;font-weight:600;cursor:pointer;border:1px solid #30363d;background:#1c2128;color:#e6edf3}}
.stats{{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:10px;margin:10px 0}}
.box{{background:#1c2128;border:1px solid #30363d;border-radius:6px;padding:10px;font-size:13px}}
.insets{{display:flex;flex-wrap:wrap;gap:12px;margin-top:12px}}
.inset{{background:#1c2128;border:1px solid #30363d;border-radius:6px;padding:8px}}
svg{{border-radius:4px;display:block;max-width:100%;height:auto}}
.hide-green .layer-green, .hide-red .layer-red, .hide-blue .layer-blue, .hide-cyan .layer-cyan {{ display:none; }}
</style></head><body>
<h1>Checkpoint A Visual Sanity Check: {html.escape(mapname)}</h1>
<div class="bar">
  <label class="pill"><input type="checkbox" checked onchange="document.body.classList.toggle('hide-green')"> <span style="color:#2ecc71">● Green</span>: Low Cover ({low_counts['total']})</label>
  <label class="pill"><input type="checkbox" checked onchange="document.body.classList.toggle('hide-red')"> <span style="color:#e53935">✕ Red</span>: Rejected Traps ({len(traps)})</label>
  <label class="pill"><input type="checkbox" checked onchange="document.body.classList.toggle('hide-blue')"> <span style="color:#4ea1ff">━ Blue</span>: Column Portals ({len(blue_portals)})</label>
  <label class="pill"><input type="checkbox" checked onchange="document.body.classList.toggle('hide-cyan')"> <span style="color:#00e5ff">● Cyan</span>: Off-Angles / Arches / Tall Grass ({off_counts['total']})</label>
</div>
<div class="stats">
  <div class="box"><b>Section 1 — Verified Low Cover</b><br>Total: {low_counts['total']} spots<br>BSP solid: {low_counts['bsp_solid']} | .ff smodel: {low_counts['verified_smodel']} | Vehicle hull: {low_counts['vehicle_hull']}</div>
  <div class="box"><b>Rejected Fake Traps (Red ✕)</b><br>Total rejected: {len(traps)}<br>{html.escape(json.dumps(trap_counts))}</div>
  <div class="box"><b>Section 2 — Portal Occlusion</b><br>Baked portals: {len(btc_data['portal_masks'])}<br>Blue column/pillar pairs: {len(blue_portals)}</div>
  <div class="box"><b>Section 3 — Off-Angles &amp; Stalking</b><br>Total: {off_counts['total']}<br>Arch roof: {off_counts['arch_roof']} | Alcove: {off_counts['wall_alcove']} | Tall grass: {off_counts['tall_grass']} | Fallback: {off_counts['has_fallback']}</div>
</div>
<h2>Full Map Top-Down (hover any marker for coordinates &amp; classification)</h2>
{main_svg}
<h2>Zoomed Insets (Checkpoint A 2-Minute Eyeball Spots)</h2>
<div class="insets">{''.join(insets)}</div>
</body></html>"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(page, encoding="utf-8", newline="\n")


# ------------------------------------------------------------------ Bake Driver & Selftest
def bake_map(
    mapname: str,
    out_path: Path,
    bna_path: Optional[Path] = None,
    btz_path: Optional[Path] = None,
    overlay_path: Optional[Path] = None,
    report_path: Optional[Path] = None,
    workers: int = 2,
) -> dict:
    import btz as btz_mod
    import tracesvc as ts

    if sys.platform == "win32":
        k = ctypes.windll.kernel32
        k.GetCurrentProcess.restype = ctypes.c_void_p
        k.SetPriorityClass(ctypes.c_void_p(k.GetCurrentProcess()), 0x4000)  # BELOW_NORMAL

    bna_p = bna_path or Path(DEFAULT_BNA_FMT.format(mapname))
    btz_p = btz_path or Path(DEFAULT_BTZ_FMT.format(mapname))
    bna = load_bna(bna_p)
    btz_raw = btz_p.read_bytes()
    btz_data = btz_mod.read_btz(btz_raw)
    btz_header_fnv = struct.unpack_from("<I", btz_raw, 136)[0]
    btz_payload_fnv = int(btz_data["payload_fnv"])
    btz_sha = btz_data["bna_bake_sha256"]
    btz_sha_b = bytes.fromhex(btz_sha) if isinstance(btz_sha, str) else bytes(btz_sha)
    if btz_sha_b != bna["bake_sha"]:
        raise ValueError(f"BNA/BTZ bake_sha mismatch for {mapname}: bna={bna['bake_sha'].hex()} vs btz={btz_sha_b.hex()}")

    floor = BnaFloor(bna["areas"], btz_data["area_to_zone"])
    vindex = load_ff_visual_index(mapname)
    w = ts.world_movement(mapname)

    low_cover, traps, muzzle_blocked_count = bake_low_cover(w, bna, btz_data, floor, vindex, workers=workers)
    portal_masks, blue_portals = bake_portal_masks(w, bna, vindex, workers=workers)
    off_rich = bake_off_angles(w, btz_data, floor, vindex, workers=workers)
    vantages, vantage_stats = bake_vantages(w, mapname, bna, btz_data, floor, vindex, workers=workers)

    raw = pack_btc1(
        mapname=mapname,
        bna_bake_sha256=bna["bake_sha"],
        btz_zone_count=len(btz_data["zones"]),
        bna_portal_count=len(bna["portals"]),
        low_cover=low_cover,
        portal_masks=portal_masks,
        off_angles=off_rich,
        source_ff_tag=vindex.source_ff_tag,
        btz_header_fnv=btz_header_fnv,
        btz_payload_fnv=btz_payload_fnv,
        vantages=vantages,
        version=BTC1_VERSION,
    )
    # Fail-closed self-verification immediately on pack
    parsed = unpack_btc1(
        raw,
        expected_map=mapname,
        expected_bna_sha=bna["bake_sha"],
        expected_zone_count=len(btz_data["zones"]),
        expected_portal_count=len(bna["portals"]),
        expected_btz_header_fnv=btz_header_fnv,
        expected_btz_payload_fnv=btz_payload_fnv,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(raw)

    if overlay_path is not None:
        render_checkpoint_a_html(mapname, bna, parsed, traps, blue_portals, off_rich, overlay_path)

    vantage_vis_total = sum(len(v["targets"]) for v in vantages)
    sec4_bytes = len(vantages) * BTC1_VANTAGE_SIZE + vantage_vis_total * BTC1_VANTAGE_VIS_SIZE
    summary = {
        "mapname": mapname,
        "btc1_version": BTC1_VERSION,
        "btc1_path": str(out_path),
        "btc1_bytes": len(raw),
        "sec4_vantage_bytes": sec4_bytes,
        "bna_bake_sha256": bna["bake_sha"].hex(),
        "btz_header_fnv": f"{btz_header_fnv:08x}",
        "btz_payload_fnv": f"{btz_payload_fnv:08x}",
        "payload_fnv1a": f"{parsed['payload_fnv1a']:08x}",
        "btz_zones": len(btz_data["zones"]),
        "bna_portals": len(bna["portals"]),
        "low_cover_count": len(low_cover),
        "muzzle_52u_blocked_filtered": muzzle_blocked_count,
        "ff_explosive_mapents": len(vindex.explosive_list),
        "low_cover_by_flag": {
            "bsp_solid": sum(bool(r["flags"] & LOW_FLAG_SOLID_BSP) for r in low_cover),
            "verified_smodel": sum(bool(r["flags"] & LOW_FLAG_VERIFIED_SMODEL) for r in low_cover),
            "vehicle_hull": sum(bool(r["flags"] & LOW_FLAG_VEHICLE_HULL) for r in low_cover),
        },
        "rejected_traps_count": len(traps),
        "rejected_traps_by_reason": dict(Counter(t["reason"] for t in traps)),
        "portal_masks_count": len(portal_masks),
        "portal_nonempty_masks": sum((ml != 0 or mr != 0) for ml, mr in portal_masks),
        "blue_column_portals": len(blue_portals),
        "off_angle_count": len(off_rich),
        "off_angle_by_flag": {
            "arch_roof": sum(bool(o["flags"] & OFF_FLAG_ARCH_ROOF) for o in off_rich),
            "wall_alcove": sum(bool(o["flags"] & OFF_FLAG_WALL_ALCOVE) for o in off_rich),
            "tall_grass": sum(bool(o["flags"] & OFF_FLAG_TALL_GRASS) for o in off_rich),
            "has_fallback": sum(bool(o["flags"] & OFF_FLAG_HAS_FALLBACK) for o in off_rich),
        },
        "vantage_count": len(vantages),
        "vantage_vis_count": vantage_vis_total,
        "vantage_zones_covered": len({v["zone_id"] for v in vantages}),
        "vantage_by_flag": {
            "high_ground": sum(bool(v["flags"] & VANTAGE_HIGH_GROUND) for v in vantages),
            "sill_cover": sum(bool(v["flags"] & VANTAGE_SILL_COVER) for v in vantages),
            "crouch_shoot": sum(bool(v["flags"] & VANTAGE_CROUCH_SHOOT) for v in vantages),
            "has_drop": sum(bool(v["flags"] & VANTAGE_HAS_DROP) for v in vantages),
            "breakable_glass": sum(bool(v["flags"] & VANTAGE_BREAKABLE_GLASS) for v in vantages),
            "roof_shelter": sum(bool(v["flags"] & VANTAGE_ROOF_SHELTER) for v in vantages),
            "narrow_ledge": sum(bool(v["flags"] & VANTAGE_NARROW_LEDGE) for v in vantages),
        },
        "vantage_bake_stats": vantage_stats,
        "ff_tall_grass_instances": len(vindex.grass_list),
        "overlay_path": str(overlay_path) if overlay_path else None,
    }
    if report_path is not None:
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report_path.write_text(json.dumps({"summary": summary, "traps": traps[:80], "blue_portals": blue_portals[:80]}, indent=1), encoding="utf-8")
    return summary


def run_selftest() -> int:
    checks = 0
    fails = []

    def check(ok: bool, name: str, info: str = ""):
        nonlocal checks
        checks += 1
        if not ok:
            fails.append(f"{name}: {info}")
            print(f"[FAIL] {name} {info}")

    def expect_err(name: str, fn):
        nonlocal checks
        checks += 1
        try:
            fn()
        except ValueError:
            return
        fails.append(f"{name}: did not raise ValueError")
        print(f"[FAIL] {name}: expected ValueError")

    # 1) Known-good pack/unpack roundtrip (both v1 backwards-compat AND v2 with Section 4 vantages)
    sha = bytes(range(32))
    low = [{"pos": (10.0, 20.0, 30.0), "zone_id": 1, "cover_mask_8": 0x07, "shoot_mask_8": 0x07,
            "flags": LOW_FLAG_VERIFIED_SMODEL, "cover_top_dz": 42.5}]
    pmasks = [(0x00FF, 0xFF00), (0x0003, 0x000C), (0, 0)]
    offs = [{"pos": (50.0, 60.0, 30.0), "zone_id": 2, "watch_exit_idx": 4, "approach_offset_deg": 55,
             "flags": OFF_FLAG_ARCH_ROOF | OFF_FLAG_HAS_FALLBACK, "watch_sector_8": 3, "score_u8": 210}]
    vants = [{
        "stand_pos": (100.0, 200.0, 128.0),
        "window_aim_pos": (122.0, 200.0, 180.0),
        "zone_id": 3,
        "flags": VANTAGE_HIGH_GROUND | VANTAGE_SILL_COVER | VANTAGE_ROOF_SHELTER | VANTAGE_BREAKABLE_GLASS,
        "drop_height_u": 132.5,
        "sill_top_dz": 42.25,
        "pie_score_u8": 215,
        "exposed_mask_8": 0xC3,
        "targets": [
            {"target_zone": 4, "vis_frac": 0.75, "vis_flags": VANTAGE_VIS_BREAKABLE_GLASS},
            {"target_zone": 1, "vis_frac": 1.0, "vis_flags": VANTAGE_VIS_CROUCH_CLEAR},
        ],
    }]
    # v1 roundtrip (must return vantages=[])
    blob_v1 = pack_btc1("mp_test", sha, 5, 3, low, pmasks, offs, source_ff_tag=0x12345678,
                        btz_header_fnv=0xCAFEBABE, btz_payload_fnv=0xDEADBEEF, version=BTC1_VERSION_V1)
    check(len(blob_v1) == 128 + 20 * 1 + 4 * 3 + 24 * 1, "exact_v1_wire_size", str(len(blob_v1)))
    got_v1 = unpack_btc1(blob_v1, expected_map="mp_test", expected_bna_sha=sha, expected_zone_count=5,
                         expected_portal_count=3, expected_btz_header_fnv=0xCAFEBABE, expected_btz_payload_fnv=0xDEADBEEF)
    check(got_v1["version"] == 1 and got_v1["vantages"] == [], "v1_compat_empty_vantages", str(got_v1["version"]))

    # v2 roundtrip (exact 40 B post + 4 B vis entries)
    blob = pack_btc1("mp_test", sha, 5, 3, low, pmasks, offs, source_ff_tag=0x12345678,
                     btz_header_fnv=0xCAFEBABE, btz_payload_fnv=0xDEADBEEF, vantages=vants, version=BTC1_VERSION)
    check(len(blob) == 128 + 20 * 1 + 4 * 3 + 24 * 1 + 40 * 1 + 4 * 2, "exact_v2_wire_size", str(len(blob)))
    got = unpack_btc1(blob, expected_map="mp_test", expected_bna_sha=sha, expected_zone_count=5, expected_portal_count=3,
                      expected_btz_header_fnv=0xCAFEBABE, expected_btz_payload_fnv=0xDEADBEEF)
    check(got["version"] == 2 and got["low_cover"][0]["cover_top_dz"] == 42.5 and got["portal_masks"] == pmasks and
          got["off_angles"][0]["approach_offset_deg"] == 55 and
          len(got["vantages"]) == 1 and got["vantages"][0]["drop_height_u"] == 132.5 and
          got["vantages"][0]["sill_top_dz"] == 42.25 and
          got["vantages"][0]["exposed_mask_8"] == 0xC3 and
          [t["target_zone"] for t in got["vantages"][0]["targets"]] == [1, 4], "v2_roundtrip_values", str(got["vantages"]))

    # 2) Fail-closed known-bad controls
    expect_err("bad_magic", lambda: unpack_btc1(b"XXXX" + blob[4:]))
    expect_err("bad_version", lambda: unpack_btc1(blob[:4] + struct.pack("<I", 3) + blob[8:]))
    expect_err("bad_fnv", lambda: unpack_btc1(blob[:-1] + bytes([blob[-1] ^ 0xFF])))
    expect_err("bad_mapname", lambda: unpack_btc1(blob, expected_map="mp_other"))
    expect_err("bad_bna_sha", lambda: unpack_btc1(blob, expected_bna_sha=b"\x00" * 32))
    expect_err("bad_zone_count", lambda: unpack_btc1(blob, expected_zone_count=4))
    expect_err("bad_portal_count", lambda: unpack_btc1(blob, expected_portal_count=2))
    expect_err("bad_btz_header_fnv", lambda: unpack_btc1(blob, expected_btz_header_fnv=0x11111111))
    expect_err("bad_btz_payload_fnv", lambda: unpack_btc1(blob, expected_btz_payload_fnv=0x22222222))
    expect_err("truncated_file", lambda: unpack_btc1(blob[:-4]))
    expect_err("bad_zone_id_on_pack", lambda: pack_btc1("mp_test", sha, 1, 3, low, pmasks, []))
    expect_err("nan_pos_on_pack", lambda: pack_btc1("mp_test", sha, 5, 3, [{**low[0], "pos": (float("nan"), 0.0, 0.0)}], pmasks, []))
    expect_err("vantage_empty_targets", lambda: pack_btc1("mp_test", sha, 5, 3, low, pmasks, offs, vantages=[{**vants[0], "targets": []}]))
    expect_err("vantage_self_target", lambda: pack_btc1("mp_test", sha, 5, 3, low, pmasks, offs, vantages=[{**vants[0], "targets": [{"target_zone": 3, "vis_frac": 1.0}]}]))
    expect_err("vantage_bad_flags", lambda: pack_btc1("mp_test", sha, 5, 3, low, pmasks, offs, vantages=[{**vants[0], "flags": 0x8000}]))

    # 3) Visual-truth classifier known-good & known-bad controls (Plan v2 Sec 7 + spec)
    vi = VisualTruthIndex(
        bsp_opaque=[{"name": "concrete_wall", "aabb": (0, 0, 0, 100, 20, 48)}],
        smodel_opaque=[{"name": "com_crate_wood", "aabb": (200, 0, 0, 250, 50, 44)}],
        smodel_vehicle=[{"name": "vehicle_80s_sedan1", "aabb": (400, 0, 0, 580, 80, 64), "height": 64.0}],
        smodel_fence=[{"name": "ch_chainlink_fence", "aabb": (700, 0, 0, 800, 8, 96)}],
        smodel_grass=[], source_ff_tag=0,
        explosive_ents=[{"name": "com_barrel_benzin", "origin": (1200, 0, 0), "aabb": (1136, -64, -24, 1264, 64, 72)}],
    )
    check(MUZZLE_STAND_Z == 52.0 and EYE_STAND_Z == 60.0, "muzzle_height_constant")
    # Known-good: solid BSP, .ff-verified 0x2080 crate, vehicle solid hull below sill (z=36)
    check(vi.classify_crouch_hit((50, 10, 32), 0.0, CONTENTS_SOLID, 0, True)[0] == "accept", "good_solid_bsp")
    check(vi.classify_crouch_hit((220, 25, 32), 0.0, CONTENTS_CLIPSHOT, 0, False)[0] == "accept", "good_ff_verified_clip_crate")
    check(vi.classify_crouch_hit((450, 40, 36), 0.0, CONTENTS_SMODEL, 0, True)[0] == "accept", "good_vehicle_hull_below_sill")
    # Known-bad traps: explosive barrel, glass surface, chain-link contents, clip-wrapped fence model, vehicle upper cabin window, empty skybox clip
    check(vi.classify_crouch_hit((1200, 0, 32), 0.0, CONTENTS_SOLID, 0, True)[0] == "explosive_prop", "bad_explosive_barrel")
    check(vi.near_explosive(1210, 10, 24) == "com_barrel_benzin", "bad_near_explosive_barrel")
    check(vi.classify_crouch_hit((50, 10, 32), 0.0, CONTENTS_SOLID, GLASS_SURF_TYPE << 20, True)[0] == "glass_window", "bad_glass_surface")
    check(vi.classify_crouch_hit((50, 10, 32), 0.0, CONTENTS_MESH_SKIP, 0, False)[0] == "chainlink_fence", "bad_mesh_contents")
    check(vi.classify_crouch_hit((750, 4, 32), 0.0, CONTENTS_CLIPSHOT, 0, False)[0] == "chainlink_fence", "bad_fence_smodel")
    check(vi.classify_crouch_hit((450, 40, 52), 0.0, CONTENTS_SMODEL, 0, True)[0] == "vehicle_window", "bad_vehicle_cabin_window")
    check(vi.classify_crouch_hit((999, 999, 32), 0.0, CONTENTS_CLIPSHOT, 0, False)[0] == "invisible_clip", "bad_empty_skybox_clip")
    # 4) Tall-grass & fence/debris smodel height/name filters (spec)
    check(is_tall_grass_smodel("foliage_afr_grass_tallcluster_01a", 73.7, 90.0), "good_tall_grass_cluster")
    check(not is_tall_grass_smodel("foliage_grass_tuft_tallnarrow_yellow_flag", 45.0, 20.0), "bad_tuft_tallnarrow")
    check(not is_tall_grass_smodel("foliage_grass_tuft_shortwide_yellow", 34.1, 45.0), "bad_short_grass_under_40u")
    check(is_fence_or_glass_smodel("ch_chainlink_fence", 96.0), "good_standing_fence_smodel")
    check(not is_fence_or_glass_smodel("brokenglass_pile05", 6.0), "bad_flat_brokenglass_pile")
    check(not is_fence_or_glass_smodel("comunication_wire_ground_e_1_lod0", 8.0), "bad_flat_ground_wire")

    # 5) Section 4 Elevated Vantage positive & negative controls:
    # 5a) Bulletproof glass (piece==0 -> hitType==1, surf_type==9) MUST be rejected, while breakable (hitType==4, piece>0) steps through!
    check(classify_vantage_bullet_hit(0.45, GLASS_SURF_TYPE << 20, 0x8002010, 1, 2046) == "bulletproof_glass",
          "vantage_rejects_bulletproof_glass_piece0")
    check(classify_vantage_bullet_hit(0.45, GLASS_SURF_TYPE << 20, 0x8000010, 4, 126) == "breakable_glass",
          "vantage_steps_past_breakable_glass_piece_gt0")
    check(segment_hits_aabb((0.0, 0.0, 52.0), (200.0, 0.0, 52.0), (98.0, -40.0, 20.0, 102.0, 40.0, 100.0)),
          "vantage_bulletproof_aabb_blocks")
    # 5b) 55 u sill trap: standing eye (60 u) clears over z=55 sill, standing muzzle (52 u) hits it -> rejected!
    sill_55 = (24.0, -40.0, 0.0, 32.0, 40.0, 55.0)
    eye_clears_55 = not segment_hits_aabb((0.0, 0.0, EYE_STAND_Z), (200.0, 0.0, EYE_STAND_Z), sill_55, pad=0.0)
    muz_clears_55 = not segment_hits_aabb((0.0, 0.0, MUZZLE_STAND_Z), (200.0, 0.0, MUZZLE_STAND_Z), sill_55, pad=0.0)
    check(eye_clears_55 and (not muz_clears_55), "vantage_55u_sill_rejected_on_muzzle")
    # 5c) Narrow 24 u catwalk / raised roof lip kept (VANTAGE_NARROW_LEDGE), interior flat sliver NOT narrow, explosive barrel rejected!
    catwalk_pts = np.array([[0.0, -12.0], [200.0, -12.0], [200.0, 12.0], [0.0, 12.0]], dtype=np.float64)
    exp_ledge_pts = np.array([[1180.0, -12.0], [1220.0, -12.0], [1220.0, 12.0], [1180.0, 12.0]], dtype=np.float64)
    flat_sliver_pts = np.array([[500.0, -10.0], [600.0, -10.0], [600.0, 10.0], [500.0, 10.0]], dtype=np.float64)
    flat_adj_pts = np.array([[500.0, 10.0], [600.0, 10.0], [600.0, 120.0], [500.0, 120.0]], dtype=np.float64)
    syn_areas = [
        {"id": 0, "pts": catwalk_pts, "stance": 1, "flags": 0, "z": 200.0, "plane": (0.0, 0.0, 200.0, 0.0), "bbox": (0.0, -12.0, 200.0, 12.0)},
        {"id": 1, "pts": exp_ledge_pts, "stance": 1, "flags": 0, "z": 0.0, "plane": (0.0, 0.0, 0.0, 0.0), "bbox": (1180.0, -12.0, 1220.0, 12.0)},
        {"id": 2, "pts": flat_sliver_pts, "stance": 1, "flags": 0, "z": 152.0, "plane": (0.0, 0.0, 152.0, 0.0), "bbox": (500.0, -10.0, 600.0, 10.0)},
        {"id": 3, "pts": flat_adj_pts, "stance": 1, "flags": 0, "z": 152.0, "plane": (0.0, 0.0, 152.0, 0.0), "bbox": (500.0, 10.0, 600.0, 120.0)},
    ]
    syn_bna = {"areas": syn_areas, "portals": [], "links": []}
    syn_floor = BnaFloor(syn_areas, [0, 1, 2, 2])
    syn_cands, syn_exp_rej = sample_vantage_candidates(syn_bna, syn_floor, vi, spacing=32.0)
    check(any(c["zone_id"] == 0 and c["narrow_ledge"] for c in syn_cands), "vantage_narrow_24u_catwalk_kept")
    check(not any(c["zone_id"] == 2 and c["narrow_ledge"] for c in syn_cands), "vantage_flat_interior_sliver_not_narrow")
    check((not any(c["zone_id"] == 1 for c in syn_cands)) and syn_exp_rej > 0, "vantage_explosive_barrel_rejected")
    # 5d) Twin windows 80 u apart BOTH kept (dedup 68 u, K<=4), while 36 u neighbor on same window collapses!
    twin_pool = [
        {"stand_pos": (0.0, 0.0, 128.0), "window_aim_pos": (22.0, 0.0, 180.0), "zone_id": 2, "flags": VANTAGE_HIGH_GROUND,
         "drop_height_u": 0.0, "sill_top_dz": 40.0, "pie_score_u8": 220, "targets": [{"target_zone": 0, "vis_frac": 1.0}], "_primary_vis": 1.0},
        {"stand_pos": (0.0, 36.0, 128.0), "window_aim_pos": (22.0, 36.0, 180.0), "zone_id": 2, "flags": VANTAGE_HIGH_GROUND,
         "drop_height_u": 0.0, "sill_top_dz": 40.0, "pie_score_u8": 200, "targets": [{"target_zone": 0, "vis_frac": 1.0}], "_primary_vis": 1.0},
        {"stand_pos": (0.0, 80.0, 128.0), "window_aim_pos": (22.0, 80.0, 180.0), "zone_id": 2, "flags": VANTAGE_HIGH_GROUND,
         "drop_height_u": 0.0, "sill_top_dz": 40.0, "pie_score_u8": 210, "targets": [{"target_zone": 0, "vis_frac": 1.0}], "_primary_vis": 1.0},
    ]
    twin_sel = dedup_and_select_vantages(twin_pool)
    check(len(twin_sel) == 2 and {round(v["stand_pos"][1]) for v in twin_sel} == {0, 80},
          "vantage_twin_windows_kept_and_same_sill_collapsed", str([v["stand_pos"] for v in twin_sel]))
    # 5e) Rev 2.1 Final: One opening per post — opposite (>50 deg) facings at same roof lip stay SEPARATE posts (never merged!),
    #     and filter_targets_within_cone strictly rejects >50 deg backwards targets!
    lip_pool = [
        {"stand_pos": (-932.0, -151.5, 180.0), "window_aim_pos": (-910.0, -152.0, 228.0), "zone_id": 21,
         "flags": VANTAGE_HIGH_GROUND | VANTAGE_NARROW_LEDGE, "drop_height_u": 164.0, "sill_top_dz": 0.0,
         "pie_score_u8": 150, "exposed_mask_8": 0x03,
         "targets": [{"target_zone": 9, "vis_frac": 1.0, "vis_frac_u8": 255, "vis_flags": 2}], "_primary_vis": 1.0},
        {"stand_pos": (-932.0, -151.5, 180.0), "window_aim_pos": (-938.0, -130.0, 228.0), "zone_id": 21,
         "flags": VANTAGE_HIGH_GROUND | VANTAGE_NARROW_LEDGE, "drop_height_u": 164.0, "sill_top_dz": 0.0,
         "pie_score_u8": 145, "exposed_mask_8": 0x0C,
         "targets": [{"target_zone": 115, "vis_frac": 0.75, "vis_frac_u8": 191, "vis_flags": 2}], "_primary_vis": 0.75},
    ]
    lip_sel = dedup_and_select_vantages(lip_pool)
    check(len(lip_sel) == 2 and {v["targets"][0]["target_zone"] for v in lip_sel} == {9, 115},
          "vantage_opposite_facings_kept_separate_no_merge", str(lip_sel))
    cone_zones = [
        {"center": (200.0, 0.0, 0.0)},      # 0 deg (+X) -> KEEP
        {"center": (140.0, 130.0, 0.0)},    # 42.9 deg -> KEEP
        {"center": (80.0, 160.0, 0.0)},     # 63.4 deg -> REJECT (>50 deg)
        {"center": (-200.0, 0.0, 0.0)},     # 180 deg backwards -> REJECT
    ]
    cone_kept = filter_targets_within_cone(
        (0.0, 0.0, 128.0), (22.0, 0.0, 180.0),
        [(0, {}), (1, {}), (2, {}), (3, {})], cone_zones,
    )
    check([tz for tz, _ in cone_kept] == [0, 1], "vantage_strict_50deg_cone_rejects_backwards", str(cone_kept))
    # 5f) Rev 2.1 Final: Angular pie_score_u8 strongly separates walled office (1-2 bits, pie >= 200) vs 360-deg crane perch (7-8 bits, pie <= 80)!
    pie_office = compute_vantage_pie_score(
        primary_vf=1.0, exposed_mask_8=0x03, aim_dx=22.0, aim_dy=0.0,
        is_high_ground=True, is_sill_cover=True, roof_shelter=True,
        primary_crouch=False, primary_glass=True, n_cone_targets=3,
    )
    pie_crane = compute_vantage_pie_score(
        primary_vf=1.0, exposed_mask_8=0xFE, aim_dx=22.0, aim_dy=0.0,
        is_high_ground=True, is_sill_cover=False, roof_shelter=False,
        primary_crouch=True, primary_glass=False, n_cone_targets=6,
    )
    check(pie_office >= 200 and pie_crane <= 80 and (pie_office - pie_crane) >= 120,
          "vantage_pie_score_walled_office_vs_crane_gap", f"office={pie_office} crane={pie_crane}")
    # 5f-2) Rev 2.2 Track 2: Indoor bunker window with same-building back doorway scores walled (<=2-3 exterior bits,
    #       high pie_score_u8), while open Highrise crane and open-sided gazebo remain 7-8 Fishbowl bits!
    syn_zones = [
        {"zone_id": 0, "center": (0.0, 0.0, 128.0), "sky_exposure": 0.0},      # Indoor bunker window room
        {"zone_id": 1, "center": (-180.0, 0.0, 128.0), "sky_exposure": 0.0},   # Same-building back hallway (W)
        {"zone_id": 2, "center": (-240.0, -180.0, 128.0), "sky_exposure": 0.0},# Same-building back room (SW)
        {"zone_id": 3, "center": (-220.0, 180.0, 48.0), "sky_exposure": 0.05}, # Same-building back stairwell (NW)
        {"zone_id": 4, "center": (0.0, -160.0, 128.0), "sky_exposure": 0.0},   # Same-building side room (S)
        {"zone_id": 5, "center": (0.0, 160.0, 128.0), "sky_exposure": 0.0},    # Same-building side room (N)
        {"zone_id": 6, "center": (450.0, 0.0, 0.0), "sky_exposure": 0.95},     # Outdoor courtyard in front (E)
        {"zone_id": 7, "center": (420.0, 320.0, 0.0), "sky_exposure": 0.90},   # Outdoor courtyard front-left (NE)
        {"zone_id": 8, "center": (650.0, -120.0, 128.0), "sky_exposure": 0.0}, # Opposite building sniper window (E)
        {"zone_id": 9, "center": (0.0, 0.0, 260.0), "sky_exposure": 1.0},      # Open Highrise crane perch
        {"zone_id": 10, "center": (0.0, 0.0, 128.0), "sky_exposure": 0.60},    # Open-sided gazebo (roofed but sky>0.35)
    ]
    syn_exits = [
        {"from_zone": 0, "to_zone": 1}, {"from_zone": 1, "to_zone": 0},
        {"from_zone": 1, "to_zone": 2}, {"from_zone": 2, "to_zone": 1},
        {"from_zone": 1, "to_zone": 3}, {"from_zone": 3, "to_zone": 1},
        {"from_zone": 0, "to_zone": 4}, {"from_zone": 4, "to_zone": 0},
        {"from_zone": 0, "to_zone": 5}, {"from_zone": 5, "to_zone": 0},
        {"from_zone": 0, "to_zone": 6}, {"from_zone": 6, "to_zone": 0},
        {"from_zone": 6, "to_zone": 8}, {"from_zone": 8, "to_zone": 6},
    ]
    syn_pool_pts = [
        (450.0, 0.0, 0.0),      # E  (z6 outdoor)
        (420.0, 320.0, 0.0),    # NE (z7 outdoor)
        (650.0, -120.0, 128.0), # E  (z8 opposite building indoor!)
        (0.0, 160.0, 128.0),    # N  (z5 same-bldg indoor)
        (-220.0, 180.0, 48.0),  # NW (z3 same-bldg stairwell)
        (-180.0, 0.0, 128.0),   # W  (z1 same-bldg hallway)
        (-240.0, -180.0, 128.0),# SW (z2 same-bldg back room)
        (0.0, -160.0, 128.0),   # S  (z4 same-bldg side room)
        (420.0, -320.0, 0.0),   # SE (z6 outdoor)
    ]
    syn_pool_z = np.array([6, 7, 8, 5, 3, 1, 2, 4, 6], dtype=np.int32)
    syn_pool_xyz = np.array(syn_pool_pts, dtype=np.float64)
    syn_pool_pri = np.ones(len(syn_pool_pts), dtype=np.float64) * 100.0
    syn_pool_edge = np.ones(len(syn_pool_pts), dtype=np.float64)
    syn_post_bunker = {
        "zone_id": 0, "stand_pos": (0.0, 0.0, 128.0), "window_aim_pos": (24.0, 0.0, 178.0),
        "flags": VANTAGE_HIGH_GROUND | VANTAGE_SILL_COVER | VANTAGE_ROOF_SHELTER,
        "_roof_shelter": True, "targets": [{"target_zone": 6}],
    }
    syn_post_crane = {
        "zone_id": 9, "stand_pos": (0.0, 0.0, 260.0), "window_aim_pos": (24.0, 0.0, 310.0),
        "flags": VANTAGE_HIGH_GROUND,
        "_roof_shelter": False, "targets": [{"target_zone": 6}],
    }
    syn_post_gazebo = {
        "zone_id": 10, "stand_pos": (0.0, 0.0, 128.0), "window_aim_pos": (24.0, 0.0, 178.0),
        "flags": VANTAGE_HIGH_GROUND | VANTAGE_SILL_COVER | VANTAGE_ROOF_SHELTER,
        "_roof_shelter": True, "targets": [{"target_zone": 6}],
    }
    orig_trace_fn = globals()["vantage_trace_rays"]
    try:
        globals()["vantage_trace_rays"] = lambda _w, ra, rb, **kw: {
            "clear": np.ones(len(ra), dtype=bool),
            "hit_bulletproof": np.zeros(len(ra), dtype=bool),
        }
        syn_masks = compute_vantage_exposed_masks(
            None, [syn_post_bunker, syn_post_crane, syn_post_gazebo], syn_zones,
            syn_pool_xyz, syn_pool_z, syn_pool_pri, syn_pool_edge,
            bvo_hard=[], unbreakable_aabbs=[], workers=1, probes_per_sector=4,
            btz_exits=syn_exits,
        )
    finally:
        globals()["vantage_trace_rays"] = orig_trace_fn
    m_bunker = syn_masks[_vantage_mask_key(syn_post_bunker)]
    m_crane = syn_masks[_vantage_mask_key(syn_post_crane)]
    m_gazebo = syn_masks[_vantage_mask_key(syn_post_gazebo)]
    b_bunker = bin(m_bunker).count("1")
    b_crane = bin(m_crane).count("1")
    b_gazebo = bin(m_gazebo).count("1")
    pie_bunker = compute_vantage_pie_score(
        primary_vf=0.9, exposed_mask_8=m_bunker, aim_dx=24.0, aim_dy=0.0,
        is_high_ground=True, is_sill_cover=True, roof_shelter=True,
        primary_crouch=True, primary_glass=False, n_cone_targets=2,
    )
    pie_open_crane = compute_vantage_pie_score(
        primary_vf=0.9, exposed_mask_8=m_crane, aim_dx=24.0, aim_dy=0.0,
        is_high_ground=True, is_sill_cover=False, roof_shelter=False,
        primary_crouch=True, primary_glass=False, n_cone_targets=2,
    )
    check(
        b_bunker <= 3 and (m_bunker & (1 << 0)) != 0 and (m_bunker & (1 << 4)) == 0 and pie_bunker >= 210,
        "vantage_indoor_bunker_excludes_back_doorways_keeps_front",
        f"mask={m_bunker:#04x} bits={b_bunker} pie={pie_bunker}",
    )
    check(
        b_crane == 8 and b_gazebo == 8 and pie_open_crane <= 95,
        "vantage_open_crane_and_gazebo_remain_fishbowl_8bits",
        f"crane={b_crane}b(pie={pie_open_crane}) gazebo={b_gazebo}b",
    )
    # Verify separate-building indoor sniper across street (same_bldg=False, dz=0, d2=260 u, rear/side) is NEVER excluded,
    # and same-building open-office side crossfire (d2=420 u, dot=+0.30) is ALSO kept!
    sep_zones = list(syn_zones) + [
        {"zone_id": 11, "center": (0.0, -260.0, 128.0), "sky_exposure": 0.0},   # Separate building across alley (S, same_bldg=False)
        {"zone_id": 12, "center": (126.0, 400.0, 128.0), "sky_exposure": 0.0},  # Same-building open-office side crossfire (N, d2=419, dot=+0.30)
    ]
    sep_exits = list(syn_exits) + [{"from_zone": 0, "to_zone": 12}, {"from_zone": 12, "to_zone": 0}]
    sep_pool_xyz = np.array([(0.0, -260.0, 128.0), (126.0, 400.0, 128.0)], dtype=np.float64)
    sep_pool_z = np.array([11, 12], dtype=np.int32)
    sep_pool_pri = np.array([100.0, 100.0], dtype=np.float64)
    sep_pool_edge = np.array([1.0, 1.0], dtype=np.float64)
    orig_trace_fn2 = globals()["vantage_trace_rays"]
    try:
        globals()["vantage_trace_rays"] = lambda _w, ra, rb, **kw: {
            "clear": np.ones(len(ra), dtype=bool),
            "hit_bulletproof": np.zeros(len(ra), dtype=bool),
        }
        sep_masks = compute_vantage_exposed_masks(
            None, [syn_post_bunker], sep_zones,
            sep_pool_xyz, sep_pool_z, sep_pool_pri, sep_pool_edge,
            bvo_hard=[], unbreakable_aabbs=[], workers=1, probes_per_sector=4,
            btz_exits=sep_exits,
        )
    finally:
        globals()["vantage_trace_rays"] = orig_trace_fn2
    m_sep = sep_masks[_vantage_mask_key(syn_post_bunker)]
    check(
        (m_sep & (1 << 6)) != 0 and (m_sep & (1 << 2)) != 0,
        "vantage_keeps_separate_building_and_open_office_side_crossfire",
        f"mask={m_sep:#04x}",
    )
    # 5g) Dead-end mantle perch exclusion: Dome area 603 (Vantage #14) & isolated tiny mantle/drop ledges
    #     MUST be excluded, while multi-exit catwalks, wide overlooks, glass sills, and ladder landings stay kept!
    dome_603_pts = np.array(
        [[1388.0, 1068.0], [1372.0, 1132.0], [1348.0, 1132.0], [1356.0, 1060.0], [1388.0, 1060.0]],
        dtype=np.float64,
    )
    dome_591_pts = np.array(
        [[1476.0, 1124.0], [1372.0, 1132.0], [1388.0, 1068.0], [1500.0, 1068.0]],
        dtype=np.float64,
    )
    iso_crate_pts = np.array([[0.0, 0.0], [24.0, 0.0], [24.0, 16.0], [0.0, 16.0]], dtype=np.float64)
    wide_overlook_pts = np.array([[200.0, 0.0], [340.0, 0.0], [340.0, 120.0], [200.0, 120.0]], dtype=np.float64)
    multi_catwalk_pts = np.array([[500.0, 0.0], [532.0, 0.0], [532.0, 24.0], [500.0, 24.0]], dtype=np.float64)
    cat_n1_pts = np.array([[470.0, 0.0], [500.0, 0.0], [500.0, 24.0], [470.0, 24.0]], dtype=np.float64)
    cat_n2_pts = np.array([[532.0, 0.0], [562.0, 0.0], [562.0, 24.0], [532.0, 24.0]], dtype=np.float64)
    glass_sill_pts = np.array([[700.0, 0.0], [740.0, 0.0], [740.0, 24.0], [700.0, 24.0]], dtype=np.float64)
    ladder_top_pts = np.array([[900.0, 0.0], [932.0, 0.0], [932.0, 32.0], [900.0, 32.0]], dtype=np.float64)
    perch_areas = [
        {"id": 0, "pts": dome_603_pts, "stance": 1, "flags": 0, "z": -254.875, "plane": (0.0, 0.0, -254.875, 0.0),
         "bbox": (1348.0, 1060.0, 1388.0, 1132.0)},      # Dome area 603 exact geometry (single-portal mantle+drop lip)
        {"id": 1, "pts": dome_591_pts, "stance": 1, "flags": 0, "z": -254.875, "plane": (0.0, 0.0, -254.875, 0.0),
         "bbox": (1372.0, 1068.0, 1500.0, 1132.0)},      # Dome area 591 adjacent platform (wide)
        {"id": 2, "pts": iso_crate_pts, "stance": 1, "flags": 0, "z": 64.0, "plane": (0.0, 0.0, 64.0, 0.0),
         "bbox": (0.0, 0.0, 24.0, 16.0)},                # Isolated 0-portal tiny mantle/drop perch -> EXCLUDE
        {"id": 3, "pts": wide_overlook_pts, "stance": 1, "flags": 0, "z": 64.0, "plane": (0.0, 0.0, 64.0, 0.0),
         "bbox": (200.0, 0.0, 340.0, 120.0)},            # Wide overlook even with mantle+drop -> KEEP
        {"id": 4, "pts": multi_catwalk_pts, "stance": 1, "flags": 0, "z": 64.0, "plane": (0.0, 0.0, 64.0, 0.0),
         "bbox": (500.0, 0.0, 532.0, 24.0)},             # Multi-exit narrow catwalk (2 walk portals + mantle+drop) -> KEEP
        {"id": 5, "pts": cat_n1_pts, "stance": 1, "flags": 0, "z": 64.0, "plane": (0.0, 0.0, 64.0, 0.0),
         "bbox": (470.0, 0.0, 500.0, 24.0)},
        {"id": 6, "pts": cat_n2_pts, "stance": 1, "flags": 0, "z": 64.0, "plane": (0.0, 0.0, 64.0, 0.0),
         "bbox": (532.0, 0.0, 562.0, 24.0)},
        {"id": 7, "pts": glass_sill_pts, "stance": 1, "flags": 0, "z": 128.0, "plane": (0.0, 0.0, 128.0, 0.0),
         "bbox": (700.0, 0.0, 740.0, 24.0)},             # Narrow breakable glass window sill (pane link) -> KEEP
        {"id": 8, "pts": ladder_top_pts, "stance": 1, "flags": 0, "z": 128.0, "plane": (0.0, 0.0, 128.0, 0.0),
         "bbox": (900.0, 0.0, 932.0, 32.0)},             # Ladder-top landing (ladder link) -> KEEP
    ]
    perch_portals = [
        {"from_area": 0, "to_area": 1, "p": (1372.0, 1132.0, -254.875), "q": (1388.0, 1068.0, -254.875), "one_way": 0, "length": 65.7},
        {"from_area": 1, "to_area": 0, "p": (1388.0, 1068.0, -254.875), "q": (1372.0, 1132.0, -254.875), "one_way": 0, "length": 65.7},
        {"from_area": 4, "to_area": 5, "p": (500.0, 0.0, 64.0), "q": (500.0, 24.0, 64.0), "one_way": 0, "length": 24.0},
        {"from_area": 4, "to_area": 6, "p": (532.0, 0.0, 64.0), "q": (532.0, 24.0, 64.0), "one_way": 0, "length": 24.0},
    ]
    perch_links = [
        {"kind": LINK_KIND_MANTLE, "from_areas": [99], "to_areas": [0], "take_mid": (1364.0, 1036.0, -312.1), "land_mid": (1368.0, 1060.0, -254.875), "drop_dz": 0.0},
        {"kind": LINK_KIND_DROP, "from_areas": [0], "to_areas": [99], "take_mid": (1376.0, 1064.0, -254.875), "land_mid": (1376.0, 1032.0, -312.1), "drop_dz": 57.2},
        {"kind": LINK_KIND_MANTLE, "from_areas": [99], "to_areas": [2], "take_mid": (12.0, -20.0, 0.0), "land_mid": (12.0, 8.0, 64.0), "drop_dz": 0.0},
        {"kind": LINK_KIND_DROP, "from_areas": [2], "to_areas": [99], "take_mid": (12.0, 8.0, 64.0), "land_mid": (12.0, -20.0, 0.0), "drop_dz": 64.0},
        {"kind": LINK_KIND_MANTLE, "from_areas": [99], "to_areas": [3], "take_mid": (270.0, -20.0, 0.0), "land_mid": (270.0, 20.0, 64.0), "drop_dz": 0.0},
        {"kind": LINK_KIND_DROP, "from_areas": [3], "to_areas": [99], "take_mid": (270.0, 20.0, 64.0), "land_mid": (270.0, -20.0, 0.0), "drop_dz": 64.0},
        {"kind": LINK_KIND_MANTLE, "from_areas": [99], "to_areas": [4], "take_mid": (516.0, -20.0, 0.0), "land_mid": (516.0, 12.0, 64.0), "drop_dz": 0.0},
        {"kind": LINK_KIND_DROP, "from_areas": [4], "to_areas": [99], "take_mid": (516.0, 12.0, 64.0), "land_mid": (516.0, -20.0, 0.0), "drop_dz": 64.0},
        {"kind": LINK_KIND_PANE, "from_areas": [99], "to_areas": [7], "take_mid": (720.0, -8.0, 128.0), "land_mid": (720.0, 12.0, 128.0), "drop_dz": 0.0},
        {"kind": LINK_KIND_LADDER, "from_areas": [99], "to_areas": [8], "take_mid": (916.0, -16.0, 0.0), "land_mid": (916.0, 16.0, 128.0), "drop_dz": 0.0},
    ]
    perch_bna = {"areas": perch_areas, "portals": perch_portals, "links": perch_links}
    perch_floor = BnaFloor(perch_areas, [0, 1, 2, 3, 4, 4, 4, 5, 6])
    excl_perch = find_dead_end_mantle_perch_areas(perch_bna, perch_floor)
    check(excl_perch == {0, 2}, "vantage_dead_end_perch_excludes_dome603_and_isolated_only", str(sorted(excl_perch)))
    perch_cands, _ = sample_vantage_candidates(perch_bna, perch_floor, vi, spacing=32.0)
    sampled_aids = {c["area_id"] for c in perch_cands}
    check(0 not in sampled_aids and 2 not in sampled_aids,
          "vantage_candidates_skip_dome603_and_isolated_perch", str(sorted(sampled_aids)))
    check({1, 3, 4, 7, 8}.issubset(sampled_aids),
          "vantage_candidates_keep_wide_multiexit_glass_and_ladder_overlooks", str(sorted(sampled_aids)))
    # Ensure low-cover boundary candidate sampling runs cleanly without depending on vantage-only perch state
    low_bound_cands = sample_boundary_candidates(perch_bna, perch_floor, spacing=36.0)
    check(len(low_bound_cands) > 0, "low_cover_boundary_candidates_runs_cleanly", str(len(low_bound_cands)))

    # 6) vantage_trace_rays fault handling: strict st==1 only, <=1% (0 tolerated when n<100), fail-closed + fault_rays
    import types as _types
    prev_ts_mod = sys.modules.get("tracesvc")
    try:
        mock_ts = _types.ModuleType("tracesvc")
        mock_ts.SIGHT_MASK = 1
        mock_ts.BULLET_FOLIAGE_MASK = 1
        one_f32_b = np.array([1.0], dtype="<f4").view(np.uint8)

        def _make_mock_ts(sight_st: np.ndarray):
            mock_ts.sight_trace = lambda _w, a_, b_, **kw: (sight_st.copy(), np.zeros(len(a_), dtype=np.int32))
            def _bt(_w, a_, b_, **kw):
                raw_ = np.zeros((len(a_), 44), dtype=np.uint8)
                raw_[:, 0:4] = one_f32_b
                return np.zeros(len(a_), dtype=np.uint32), raw_
            mock_ts.bullet_trace = _bt

        sys.modules["tracesvc"] = mock_ts
        # 6a) st!=1 (e.g. st=2 import trap) MUST raise even on 1/200 rays
        st_200_badcode = np.zeros(200, dtype=np.uint32); st_200_badcode[7] = 2
        _make_mock_ts(st_200_badcode)
        a200 = np.zeros((200, 3), dtype=np.float32); b200 = np.ones((200, 3), dtype=np.float32) * 100.0
        raised_non1 = False
        try:
            vantage_trace_rays(None, a200, b200, bvo_hard=[], unbreakable_aabbs=[], workers=1)
        except RuntimeError as exc:
            raised_non1 = "non-access-fault" in str(exc)
        check(raised_non1, "vantage_trace_rays_raises_on_non_access_fault_st2")

        # 6b) Small batch (n=50 < 100) with 1 st=1 ray MUST raise (no flat 16-ray floor!)
        st_50_one = np.zeros(50, dtype=np.uint32); st_50_one[0] = 1
        _make_mock_ts(st_50_one)
        a50 = np.zeros((50, 3), dtype=np.float32); b50 = np.ones((50, 3), dtype=np.float32) * 100.0
        raised_small = False
        try:
            vantage_trace_rays(None, a50, b50, bvo_hard=[], unbreakable_aabbs=[], workers=1)
        except RuntimeError as exc:
            raised_small = "exceeds 1% cap" in str(exc)
        check(raised_small, "vantage_trace_rays_raises_on_small_batch_st1")

        # 6c) Large batch (n=200) with 2 st=1 rays (<=1%) fails closed on faulted indices & counts fault_rays==2
        st_200_ok = np.zeros(200, dtype=np.uint32); st_200_ok[3] = 1; st_200_ok[11] = 1
        _make_mock_ts(st_200_ok)
        vr_ok = vantage_trace_rays(None, a200, b200, bvo_hard=[], unbreakable_aabbs=[], workers=1)
        check(
            vr_ok["fault_rays"] == 2 and not vr_ok["clear"][3] and not vr_ok["clear"][11]
            and int(vr_ok["clear"].sum()) == 198,
            "vantage_trace_rays_st1_under_1pct_fail_closed_and_counted",
            f"fault_rays={vr_ok['fault_rays']} clear={int(vr_ok['clear'].sum())}",
        )
    finally:
        if prev_ts_mod is None:
            sys.modules.pop("tracesvc", None)
        else:
            sys.modules["tracesvc"] = prev_ts_mod

    print(f"[bake_btc1 selftest] {checks - len(fails)} of {checks} checks passed")
    return 1 if fails else 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mapname", nargs="?", help="Map name, e.g. mp_terminal_cls or mp_seatown")
    ap.add_argument("--out", type=Path, help="Output .btc1 path")
    ap.add_argument("--bna", type=Path, help="Optional explicit .bna path")
    ap.add_argument("--btz", type=Path, help="Optional explicit .btz path")
    ap.add_argument("--overlay", type=Path, help="Optional Checkpoint A HTML/SVG overlay output path")
    ap.add_argument("--report", type=Path, help="Optional JSON summary report path")
    ap.add_argument("--workers", type=int, default=2, help="tracesvc workers (default 2)")
    ap.add_argument("--selftest", action="store_true", help="Run fail-closed & visual-truth selftest")
    args = ap.parse_args()

    if args.selftest:
        return run_selftest()
    if not args.mapname or not args.out:
        ap.error("mapname and --out are required unless --selftest is given")

    summ = bake_map(
        args.mapname, args.out,
        bna_path=args.bna, btz_path=args.btz,
        overlay_path=args.overlay, report_path=args.report,
        workers=args.workers,
    )
    print(json.dumps(summ, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
