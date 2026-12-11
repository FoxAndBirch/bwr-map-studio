#!/usr/bin/env python3
"""Offline Sky Shadow Map Baker (.bna + .btz + .btc1 v2 + movement-worlds -> <map>.bsk1)
for docs/plans/sky-shadow-map.md (Rev 2, Phase 1A — Compact 24x6 + Roof Sky Dome).

Builds compact, fail-closed <map>.bsk1 binary sidecars bound to .bna (SHA-256),
.btz (zone count + header/payload FNV), and .btc1 v2 (payload FNV + counts)
without touching any .bna, .btz, or .btc1 store!

Locked Wire Format (BSK1 v1, little-endian, every section 4-byte aligned):
  Header (160 bytes, <4sIII32s32sIIIIIIIIIIIIII24s):
    0..3    magic="BSK1"
    4..7    version=1 (u32)
    8..11   flags=0 (u32, must be 0)
    12..15  payload_fnv1a (u32, FNV-1a over all bytes after header)
    16..47  bna_bake_sha256[32]
    48..79  mapname[32] (ASCII, NUL-padded)
    80..83  bna_area_count (u32)
    84..87  bna_portal_count (u32)
    88..91  btz_zone_count (u32)
    92..95  btz_header_fnv (u32)
    96..99  btz_payload_fnv (u32)
    100..103 btc1_payload_fnv (u32)
    104..107 btc1_low_count (u32)
    108..111 btc1_off_count (u32)
    112..115 btc1_vantage_count (u32)
    116..119 dome_count (u32, unique 40 B domes in Sec 1; 1 <= dome_count <= 65535)
    120..123 hold_count (u32, curated .btc1 v2 hold spots in Sec 3)
    124..127 az_bins=24 (u32, 15 deg each CCW from +X East)
    128..131 el_bins=6 (u32, 15 deg bands [0..90): centers 7.5..82.5 deg)
    132..135 fault_ray_count (u32, conservative trace-fault count across map)
    136..159 reserved[24]=0 (must be 0)

  Section 1 — Unique Sky Domes (dome_count * 40 bytes, <18s18sHBB):
    0..17   solid_shaded[18]   144 bits (bit = el*24 + az), 1=SHADED at ALL 3 body
                               heights (12u feet, 40u chest, 60u head) by SOLID geometry
                               ONLY (mask 0x800001, traced sky->ground; fault -> 0).
    18..35  clear_sight[18]    144 bits (bit = el*24 + az), 1=CLEAR sightline from 60u
                               eye WITH foliage/leaves blocking (mask 0x801003, traced
                               ground->sky; fault -> 0).
    36..37  flags (u16)        0x0001 ROOF (90 deg zenith solid at 12/40/60u)
                               0x0002 ROOF_CLEAR_SIGHT (90 deg zenith clear w/ foliage)
                               0x0004 HAD_FAULT (conservative fault on >=1 ray)
                               0x0008 INSET_SHIFTED (dome came from inset-shifted hold)
    38      solid_shade_pct    u8 (0..255 = round(255 * popcount(solid_shaded) / 144))
    39      clear_sight_pct    u8 (0..255 = round(255 * popcount(clear_sight) / 144))

  Section 2 — Portal Corner Sky Indices (bna_portal_count * 4 bytes, <HH):
    left_dome_idx (u16), right_dome_idx (u16) — indexed by portal_id (15 u inset from
    portal endpoints p=left / q=right, matching PortalExtra in botnav_poly.hpp).

  Section 3 — Curated .btc1 v2 Tactical Hold Spots (hold_count * 24 bytes, <3fHHHBBH):
    pos[3] (3f, walkable floor; inset ~16 u deeper into shade if shadow edge found),
    zone_id (u16), dome_idx (u16), source_idx (u16), source_kind (u8: 0=low_cover,
    1=off_angle, 2=vantage), hold_flags (u8: 0x01 INSET_SHIFTED, 0x02 HAS_ROOF,
    0x04 HIGH_SHADE), inset_dist_q (u16, 0.25 u units), reserved (u16=0).

  Section 4 — Navmesh Area Sky Indices (bna_area_count * 2 bytes, <H):
    area_dome_idx (u16) — indexed directly by area_id (O(1) lookup).

Usage (engine-host venv):
    P=python
    $P tools/navbake/bake_sky.py --selftest
    $P tools/navbake/bake_sky.py mp_dome --out out/mp_dome.bsk1
"""
from __future__ import annotations

import argparse
import ctypes
import hashlib
import json
import math
import struct
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

REPO = Path(__file__).resolve().parents[2]
for _p in (REPO / "tools", REPO / "tools" / "enginehost", REPO / "tools" / "navbake", REPO / "tools" / "navbake" / "poly"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import bake_btc1 as btc1_mod  # noqa: E402

# ------------------------------------------------------------------ BSK1 Locked Wire Format
BSK1_MAGIC = b"BSK1"
BSK1_VERSION = 1
BSK1_AZ_BINS = 24
BSK1_EL_BINS = 6
BSK1_DOME_BITS = BSK1_AZ_BINS * BSK1_EL_BINS  # 144
BSK1_DOME_MASK_BYTES = BSK1_DOME_BITS // 8    # 18
BSK1_MAX_DOMES = 65535

BSK1_HEADER_FMT = "<4sIII32s32sIIIIIIIIIIIIII24s"
BSK1_DOME_FMT = "<18s18sHBB"
BSK1_PORTAL_FMT = "<HH"
BSK1_HOLD_FMT = "<3fHHHBBHH"
BSK1_AREA_FMT = "<H"

BSK1_HEADER_SIZE = struct.calcsize(BSK1_HEADER_FMT)  # 160
BSK1_DOME_SIZE = struct.calcsize(BSK1_DOME_FMT)      # 40
BSK1_PORTAL_SIZE = struct.calcsize(BSK1_PORTAL_FMT)  # 4
BSK1_HOLD_SIZE = struct.calcsize(BSK1_HOLD_FMT)      # 24
BSK1_AREA_SIZE = struct.calcsize(BSK1_AREA_FMT)      # 2

assert BSK1_HEADER_SIZE == 160, f"header size {BSK1_HEADER_SIZE} != 160"
assert BSK1_DOME_SIZE == 40, f"dome size {BSK1_DOME_SIZE} != 40"
assert BSK1_PORTAL_SIZE == 4, f"portal size {BSK1_PORTAL_SIZE} != 4"
assert BSK1_HOLD_SIZE == 24, f"hold size {BSK1_HOLD_SIZE} != 24"
assert BSK1_AREA_SIZE == 2, f"area size {BSK1_AREA_SIZE} != 2"

# Dome flags (u16)
BSK1_DOME_ROOF = 0x0001
BSK1_DOME_ROOF_CLEAR_SIGHT = 0x0002
BSK1_DOME_HAD_FAULT = 0x0004
BSK1_DOME_INSET_SHIFTED = 0x0008
BSK1_DOME_VALID_FLAGS = (
    BSK1_DOME_ROOF | BSK1_DOME_ROOF_CLEAR_SIGHT | BSK1_DOME_HAD_FAULT | BSK1_DOME_INSET_SHIFTED
)

# Hold source kinds (u8)
BSK1_HOLD_SRC_LOW_COVER = 0
BSK1_HOLD_SRC_OFF_ANGLE = 1
BSK1_HOLD_SRC_VANTAGE = 2
BSK1_HOLD_VALID_SRCS = (BSK1_HOLD_SRC_LOW_COVER, BSK1_HOLD_SRC_OFF_ANGLE, BSK1_HOLD_SRC_VANTAGE)

# Hold flags (u8)
BSK1_HOLD_INSET_SHIFTED = 0x01
BSK1_HOLD_HAS_ROOF = 0x02
BSK1_HOLD_HIGH_SHADE = 0x04
BSK1_HOLD_VALID_FLAGS = BSK1_HOLD_INSET_SHIFTED | BSK1_HOLD_HAS_ROOF | BSK1_HOLD_HIGH_SHADE

# IW5 Sky Trace Masks (verified empirically on mp_dome, mp_meteora, mp_brecourt; docs/engine/body-and-traces.md)
#   0x000001 CONTENTS_SOLID, 0x000002 CONTENTS_FOLIAGE, 0x000800 CONTENTS_SKY (OMITTED!),
#   0x001000 CONTENTS_OPAQUE_SIGHT (ai_nosight), 0x800000 CONTENTS_SMODEL
SOLID_SKY_MASK = 0x00800001    # Pure physical solid BSP + static models ONLY (no foliage, no ai_nosight, no skybox)
CLEAR_SIGHT_MASK = 0x00801003  # Solid + foliage/leaves + ai_nosight + static models (no skybox)

# Full-body heights (feet 12u, chest 40u, head 60u) & ray length (matches IW5 3700u heli envelope)
BODY_HEIGHTS_U = (60.0, 40.0, 12.0)  # Order: head first for exact zero-loss short-circuit!
EYE_HEIGHT_U = 60.0
SKY_RAY_LEN = 3500.0
PORTAL_CORNER_INSET_U = 15.0         # Matches BODY_R in botnav_poly.hpp & bake_btc1.py
SPATIAL_DEDUP_XY_U = 16.0            # Navmesh vertex spatial dedup cell (capsule radius = 15 u)
SPATIAL_DEDUP_Z_U = 16.0
HOLD_INSET_SHIFT_U = 16.0            # Shadow-edge inward shift for curated .btc1 hold spots
LOW_COVER_MIN_SHADE_PCT = 90         # Low cover kept ONLY if roofed OR >=35% (90/255) sky blocked by tall wall

DEFAULT_BTC1_V2_FMT = "{}.btc1"
DEFAULT_SKY_OUT_DIR = Path(".")

# Precompute unit direction vectors for the 144 (el, az) rays + 1 overhead zenith ray (index 144)
# Bit index = el * 24 + az:
#   az in 0..23 -> angle = az * 15 deg CCW from +X East
#   el in 0..5  -> elevation center = el * 15 + 7.5 deg (bands [0,15), [15,30), ..., [75,90))
#   ray 144     -> overhead zenith (0, 0, +1) at 90 deg
def build_dome_ray_dirs() -> np.ndarray:
    dirs = np.zeros((BSK1_DOME_BITS + 1, 3), dtype=np.float32)
    for el in range(BSK1_EL_BINS):
        el_rad = math.radians(el * 15.0 + 7.5)
        ce = math.cos(el_rad)
        se = math.sin(el_rad)
        for az in range(BSK1_AZ_BINS):
            az_rad = math.radians(az * 15.0)
            idx = el * BSK1_AZ_BINS + az
            dirs[idx, 0] = ce * math.cos(az_rad)
            dirs[idx, 1] = ce * math.sin(az_rad)
            dirs[idx, 2] = se
    dirs[BSK1_DOME_BITS] = (0.0, 0.0, 1.0)
    return dirs


DOME_RAY_DIRS = build_dome_ray_dirs()
DOME_RAY_OFFSETS = (DOME_RAY_DIRS * np.float32(SKY_RAY_LEN)).astype(np.float32)


def dir_to_az_el(dx: float, dy: float, dz: float) -> Tuple[int, int, bool]:
    """Quantize a spot -> aircraft vector into (az in 0..23, el in 0..5, is_zenith).
    Matches runtime C++ & Map Viewer quantization bit-for-bit.
    """
    d2d = math.hypot(dx, dy)
    if d2d < 1e-4:
        return 0, BSK1_EL_BINS - 1, (dz >= 0.0)
    deg = math.degrees(math.atan2(dy, dx))
    if deg < 0.0:
        deg += 360.0
    az = int(math.floor(deg / 15.0 + 0.5)) % BSK1_AZ_BINS
    elev_deg = math.degrees(math.atan2(dz, d2d))
    is_zenith = elev_deg >= 85.0
    el = max(0, min(BSK1_EL_BINS - 1, int(math.floor(elev_deg / 15.0))))
    return az, el, is_zenith


def dome_bit_get(mask18: bytes, az: int, el: int) -> bool:
    idx = el * BSK1_AZ_BINS + az
    return bool(mask18[idx >> 3] & (1 << (idx & 7)))


def pack_bits_144(bool_arr_144: np.ndarray) -> bytes:
    """Pack a 144-element bool array (index = el*24 + az) into 18 little-endian bit bytes."""
    packed = np.packbits(bool_arr_144.astype(np.uint8), bitorder="little")
    return packed.tobytes()


def popcount_bytes(buf: bytes) -> int:
    return sum(bin(b).count("1") for b in buf)


def evaluate_spot_dome_bits(
    solid_hit_60: np.ndarray, solid_st_60: np.ndarray,
    solid_hit_40: np.ndarray, solid_st_40: np.ndarray,
    solid_hit_12: np.ndarray, solid_st_12: np.ndarray,
    clear_hit_60: np.ndarray, clear_st_60: np.ndarray,
    inset_shifted: bool = False,
) -> Tuple[dict, int]:
    """Combine 3-height solid (12/40/60u) and 60u foliage-clear trace results for ONE spot (145 rays)
    into a Bsk1DomeDisk dict plus the conservative fault count for this spot.

    Rules (docs/plans/sky-shadow-map.md Pillar 1):
      - Solid Sky Mask bit=1 ONLY if ALL THREE heights (60u, 40u, 12u) returned st==0 AND hit!=0.
      - Clear Sight Mask bit=1 ONLY if 60u foliage trace returned st==0 AND hit==0.
      - Any trace fault (st!=0) is conservative: solid_shaded=0 (exposed) AND clear_sight=0 (blocked),
        setting BSK1_DOME_HAD_FAULT without failing the map.
    """
    solid_ok = (solid_st_60 == 0) & (solid_st_40 == 0) & (solid_st_12 == 0)
    solid_blocked_all3 = solid_ok & (solid_hit_60 != 0) & (solid_hit_40 != 0) & (solid_hit_12 != 0)
    clear_open = (clear_st_60 == 0) & (clear_hit_60 == 0)

    fault_n = int((solid_st_60 != 0).sum() + (solid_st_40 != 0).sum() + (solid_st_12 != 0).sum() + (clear_st_60 != 0).sum())
    solid_144 = solid_blocked_all3[:BSK1_DOME_BITS]
    clear_144 = clear_open[:BSK1_DOME_BITS]

    solid_bytes = pack_bits_144(solid_144)
    clear_bytes = pack_bits_144(clear_144)

    flags = 0
    if bool(solid_blocked_all3[BSK1_DOME_BITS]):
        flags |= BSK1_DOME_ROOF
    if bool(clear_open[BSK1_DOME_BITS]):
        flags |= BSK1_DOME_ROOF_CLEAR_SIGHT
    if fault_n > 0:
        flags |= BSK1_DOME_HAD_FAULT
    if inset_shifted:
        flags |= BSK1_DOME_INSET_SHIFTED

    solid_pct = max(0, min(255, int(round(255.0 * int(solid_144.sum()) / BSK1_DOME_BITS))))
    clear_pct = max(0, min(255, int(round(255.0 * int(clear_144.sum()) / BSK1_DOME_BITS))))
    return {
        "solid_shaded": solid_bytes,
        "clear_sight": clear_bytes,
        "flags": flags,
        "solid_shade_pct": solid_pct,
        "clear_sight_pct": clear_pct,
    }, fault_n


# ------------------------------------------------------------------ Pack / Unpack (Fail-Closed)
def pack_bsk1(
    mapname: str,
    bna_bake_sha256: bytes,
    bna_area_count: int,
    bna_portal_count: int,
    btz_zone_count: int,
    btz_header_fnv: int,
    btz_payload_fnv: int,
    btc1_payload_fnv: int,
    btc1_low_count: int,
    btc1_off_count: int,
    btc1_vantage_count: int,
    domes: Sequence[dict],
    portal_domes: Sequence[Tuple[int, int]],
    holds: Sequence[dict],
    area_domes: Sequence[int],
    fault_ray_count: int = 0,
) -> bytes:
    """Serialize .bsk1 v1 sidecar with fail-closed validation on every field."""
    name_b = mapname.encode("ascii")
    if len(name_b) == 0 or len(name_b) > 31:
        raise ValueError(f"invalid mapname length: {mapname!r}")
    if len(bna_bake_sha256) != 32:
        raise ValueError("bna_bake_sha256 must be 32 bytes")
    n_domes = len(domes)
    if not (1 <= n_domes <= BSK1_MAX_DOMES):
        raise ValueError(f"dome_count {n_domes} out of [1, {BSK1_MAX_DOMES}]")
    if len(portal_domes) != bna_portal_count:
        raise ValueError(f"portal_domes len {len(portal_domes)} != bna_portal_count {bna_portal_count}")
    if len(area_domes) != bna_area_count:
        raise ValueError(f"area_domes len {len(area_domes)} != bna_area_count {bna_area_count}")

    parts: List[bytes] = []

    # Section 1: Unique Sky Domes (40 B each)
    for idx, dm in enumerate(domes):
        sb = dm["solid_shaded"]
        cb = dm["clear_sight"]
        if not isinstance(sb, (bytes, bytearray)) or len(sb) != BSK1_DOME_MASK_BYTES:
            raise ValueError(f"dome[{idx}] invalid solid_shaded bytes")
        if not isinstance(cb, (bytes, bytearray)) or len(cb) != BSK1_DOME_MASK_BYTES:
            raise ValueError(f"dome[{idx}] invalid clear_sight bytes")
        fl = int(dm["flags"])
        if fl < 0 or (fl & ~BSK1_DOME_VALID_FLAGS) != 0:
            raise ValueError(f"dome[{idx}] invalid flags {fl:#x}")
        sp = int(dm["solid_shade_pct"])
        cp = int(dm["clear_sight_pct"])
        if not (0 <= sp <= 255 and 0 <= cp <= 255):
            raise ValueError(f"dome[{idx}] pct out of range: {sp}, {cp}")
        parts.append(struct.pack(BSK1_DOME_FMT, bytes(sb), bytes(cb), fl, sp, cp))

    # Section 2: Portal Corner Sky Indices (4 B each)
    for pid, (ld, rd) in enumerate(portal_domes):
        if not (0 <= ld < n_domes and 0 <= rd < n_domes):
            raise ValueError(f"portal[{pid}] dome idx ({ld}, {rd}) out of [0, {n_domes})")
        parts.append(struct.pack(BSK1_PORTAL_FMT, int(ld), int(rd)))

    # Section 3: Curated .btc1 v2 Tactical Hold Spots (24 B each)
    holds_sorted = sorted(
        holds,
        key=lambda h: (int(h["zone_id"]), int(h["source_kind"]), int(h["source_idx"]),
                       round(float(h["pos"][0]), 2), round(float(h["pos"][1]), 2)),
    )
    for hi, h in enumerate(holds_sorted):
        p = h["pos"]
        if len(p) != 3 or not all(math.isfinite(float(v)) for v in p):
            raise ValueError(f"hold[{hi}] non-finite pos: {p}")
        zid = int(h["zone_id"])
        if not (0 <= zid < btz_zone_count):
            raise ValueError(f"hold[{hi}] zone_id {zid} out of [0, {btz_zone_count})")
        didx = int(h["dome_idx"])
        if not (0 <= didx < n_domes):
            raise ValueError(f"hold[{hi}] dome_idx {didx} out of [0, {n_domes})")
        sidx = int(h["source_idx"])
        sk = int(h["source_kind"])
        if sk not in BSK1_HOLD_VALID_SRCS:
            raise ValueError(f"hold[{hi}] invalid source_kind {sk}")
        if sk == BSK1_HOLD_SRC_LOW_COVER and not (0 <= sidx < btc1_low_count):
            raise ValueError(f"hold[{hi}] low_cover source_idx {sidx} >= {btc1_low_count}")
        if sk == BSK1_HOLD_SRC_OFF_ANGLE and not (0 <= sidx < btc1_off_count):
            raise ValueError(f"hold[{hi}] off_angle source_idx {sidx} >= {btc1_off_count}")
        if sk == BSK1_HOLD_SRC_VANTAGE and not (0 <= sidx < btc1_vantage_count):
            raise ValueError(f"hold[{hi}] vantage source_idx {sidx} >= {btc1_vantage_count}")
        hfl = int(h["hold_flags"])
        if hfl < 0 or (hfl & ~BSK1_HOLD_VALID_FLAGS) != 0:
            raise ValueError(f"hold[{hi}] invalid hold_flags {hfl:#x}")
        inset_q = max(0, min(65535, int(round(max(0.0, float(h.get("inset_dist_u", 0.0))) * 4.0))))
        parts.append(struct.pack(
            BSK1_HOLD_FMT,
            float(p[0]), float(p[1]), float(p[2]),
            zid, didx, sidx, sk, hfl, inset_q, 0,
        ))

    # Section 4: Navmesh Area Sky Indices (2 B each)
    for aid, ad in enumerate(area_domes):
        if not (0 <= ad < n_domes):
            raise ValueError(f"area[{aid}] dome idx {ad} out of [0, {n_domes})")
        parts.append(struct.pack(BSK1_AREA_FMT, int(ad)))

    payload = b"".join(parts)
    fnv = btc1_mod.fnv1a_32(payload)
    hdr = struct.pack(
        BSK1_HEADER_FMT,
        BSK1_MAGIC,
        BSK1_VERSION,
        0,
        fnv,
        bytes(bna_bake_sha256),
        name_b.ljust(32, b"\x00"),
        int(bna_area_count),
        int(bna_portal_count),
        int(btz_zone_count),
        int(btz_header_fnv) & 0xFFFFFFFF,
        int(btz_payload_fnv) & 0xFFFFFFFF,
        int(btc1_payload_fnv) & 0xFFFFFFFF,
        int(btc1_low_count),
        int(btc1_off_count),
        int(btc1_vantage_count),
        n_domes,
        len(holds_sorted),
        BSK1_AZ_BINS,
        BSK1_EL_BINS,
        int(fault_ray_count) & 0xFFFFFFFF,
        b"\x00" * 24,
    )
    return hdr + payload


def unpack_bsk1(
    data: bytes,
    expected_map: Optional[str] = None,
    expected_bna_sha: Optional[bytes] = None,
    expected_area_count: Optional[int] = None,
    expected_portal_count: Optional[int] = None,
    expected_zone_count: Optional[int] = None,
    expected_btz_header_fnv: Optional[int] = None,
    expected_btz_payload_fnv: Optional[int] = None,
    expected_btc1_payload_fnv: Optional[int] = None,
    expected_btc1_low_count: Optional[int] = None,
    expected_btc1_off_count: Optional[int] = None,
    expected_btc1_vantage_count: Optional[int] = None,
) -> dict:
    """Fail-closed BSK1 v1 reader mirroring the C++ loader and Map Viewer overlay."""
    if len(data) < BSK1_HEADER_SIZE:
        raise ValueError("BSK1 too small for header")
    (magic, ver, flags, fnv, bna_sha, raw_map,
     a_cnt, p_cnt, z_cnt, btz_h_fnv, btz_p_fnv,
     btc1_fnv, btc1_low, btc1_off, btc1_vant,
     n_domes, n_holds, az_b, el_b, fault_cnt, reserved) = struct.unpack_from(BSK1_HEADER_FMT, data, 0)

    if magic != BSK1_MAGIC:
        raise ValueError(f"bad BSK1 magic: {magic!r}")
    if ver != BSK1_VERSION:
        raise ValueError(f"bad BSK1 version: {ver}")
    if flags != 0 or any(b != 0 for b in reserved):
        raise ValueError("non-zero BSK1 header flags or reserved bytes")
    if az_b != BSK1_AZ_BINS or el_b != BSK1_EL_BINS:
        raise ValueError(f"unexpected BSK1 dome grid {az_b}x{el_b} (expected 24x6)")
    if not (1 <= n_domes <= BSK1_MAX_DOMES):
        raise ValueError(f"invalid BSK1 dome_count {n_domes}")

    want_sz = (
        BSK1_HEADER_SIZE
        + n_domes * BSK1_DOME_SIZE
        + p_cnt * BSK1_PORTAL_SIZE
        + n_holds * BSK1_HOLD_SIZE
        + a_cnt * BSK1_AREA_SIZE
    )
    if len(data) != want_sz:
        raise ValueError(f"BSK1 size mismatch: got {len(data)}, expected {want_sz}")

    mapname = raw_map.split(b"\x00", 1)[0].decode("ascii")
    if expected_map is not None and mapname != expected_map:
        raise ValueError(f"BSK1 mapname {mapname!r} != expected {expected_map!r}")
    if expected_bna_sha is not None and bna_sha != expected_bna_sha:
        raise ValueError("BSK1 bna_bake_sha256 mismatch")
    if expected_area_count is not None and a_cnt != expected_area_count:
        raise ValueError(f"BSK1 area_count {a_cnt} != expected {expected_area_count}")
    if expected_portal_count is not None and p_cnt != expected_portal_count:
        raise ValueError(f"BSK1 portal_count {p_cnt} != expected {expected_portal_count}")
    if expected_zone_count is not None and z_cnt != expected_zone_count:
        raise ValueError(f"BSK1 zone_count {z_cnt} != expected {expected_zone_count}")
    if expected_btz_header_fnv is not None and btz_h_fnv != (expected_btz_header_fnv & 0xFFFFFFFF):
        raise ValueError(f"BSK1 btz_header_fnv mismatch")
    if expected_btz_payload_fnv is not None and btz_p_fnv != (expected_btz_payload_fnv & 0xFFFFFFFF):
        raise ValueError(f"BSK1 btz_payload_fnv mismatch")
    if expected_btc1_payload_fnv is not None and btc1_fnv != (expected_btc1_payload_fnv & 0xFFFFFFFF):
        raise ValueError(f"BSK1 btc1_payload_fnv mismatch")
    if expected_btc1_low_count is not None and btc1_low != expected_btc1_low_count:
        raise ValueError(f"BSK1 btc1_low_count {btc1_low} != expected {expected_btc1_low_count}")
    if expected_btc1_off_count is not None and btc1_off != expected_btc1_off_count:
        raise ValueError(f"BSK1 btc1_off_count {btc1_off} != expected {expected_btc1_off_count}")
    if expected_btc1_vantage_count is not None and btc1_vant != expected_btc1_vantage_count:
        raise ValueError(f"BSK1 btc1_vantage_count {btc1_vant} != expected {expected_btc1_vantage_count}")

    payload = data[BSK1_HEADER_SIZE:]
    if btc1_mod.fnv1a_32(payload) != fnv:
        raise ValueError("BSK1 payload FNV-1a mismatch")

    off = BSK1_HEADER_SIZE
    domes = []
    for _ in range(n_domes):
        sb, cb, fl, sp, cp = struct.unpack_from(BSK1_DOME_FMT, data, off)
        off += BSK1_DOME_SIZE
        if (fl & ~BSK1_DOME_VALID_FLAGS) != 0:
            raise ValueError(f"BSK1 invalid dome flags {fl:#x}")
        domes.append({
            "solid_shaded": sb, "clear_sight": cb, "flags": fl,
            "solid_shade_pct": sp, "clear_sight_pct": cp,
        })

    portal_domes = []
    for _ in range(p_cnt):
        ld, rd = struct.unpack_from(BSK1_PORTAL_FMT, data, off)
        off += BSK1_PORTAL_SIZE
        if ld >= n_domes or rd >= n_domes:
            raise ValueError(f"BSK1 portal dome idx ({ld}, {rd}) >= {n_domes}")
        portal_domes.append((ld, rd))

    holds = []
    for _ in range(n_holds):
        px, py, pz, zid, didx, sidx, sk, hfl, inset_q, res0 = struct.unpack_from(BSK1_HOLD_FMT, data, off)
        off += BSK1_HOLD_SIZE
        if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(pz)):
            raise ValueError("BSK1 non-finite hold pos")
        if zid >= z_cnt or didx >= n_domes or sk not in BSK1_HOLD_VALID_SRCS or (hfl & ~BSK1_HOLD_VALID_FLAGS) != 0 or res0 != 0:
            raise ValueError(f"BSK1 invalid hold record: zid={zid} didx={didx} sk={sk} hfl={hfl:#x} res={res0}")
        if sk == BSK1_HOLD_SRC_LOW_COVER and sidx >= btc1_low:
            raise ValueError(f"BSK1 hold low_cover source_idx {sidx} >= {btc1_low}")
        if sk == BSK1_HOLD_SRC_OFF_ANGLE and sidx >= btc1_off:
            raise ValueError(f"BSK1 hold off_angle source_idx {sidx} >= {btc1_off}")
        if sk == BSK1_HOLD_SRC_VANTAGE and sidx >= btc1_vant:
            raise ValueError(f"BSK1 hold vantage source_idx {sidx} >= {btc1_vant}")
        holds.append({
            "pos": (px, py, pz), "zone_id": zid, "dome_idx": didx,
            "source_idx": sidx, "source_kind": sk, "hold_flags": hfl,
            "inset_dist_u": inset_q * 0.25,
        })

    area_domes = []
    for _ in range(a_cnt):
        (ad,) = struct.unpack_from(BSK1_AREA_FMT, data, off)
        off += BSK1_AREA_SIZE
        if ad >= n_domes:
            raise ValueError(f"BSK1 area dome idx {ad} >= {n_domes}")
        area_domes.append(ad)

    return {
        "mapname": mapname, "version": ver, "payload_fnv1a": fnv,
        "bna_bake_sha256": bna_sha,
        "bna_area_count": a_cnt, "bna_portal_count": p_cnt, "btz_zone_count": z_cnt,
        "btz_header_fnv": btz_h_fnv, "btz_payload_fnv": btz_p_fnv,
        "btc1_payload_fnv": btc1_fnv,
        "btc1_low_count": btc1_low, "btc1_off_count": btc1_off, "btc1_vantage_count": btc1_vant,
        "az_bins": az_b, "el_bins": el_b, "fault_ray_count": fault_cnt,
        "domes": domes, "portal_domes": portal_domes, "holds": holds, "area_domes": area_domes,
    }


def read_bsk1(path: Path, **expected_kwargs) -> dict:
    """Convenience shared reader for Map Viewer and offline audit scripts."""
    return unpack_bsk1(Path(path).read_bytes(), **expected_kwargs)


# ------------------------------------------------------------------ Batched Sky Dome Tracer
def trace_sky_domes_batch(
    w,
    points: np.ndarray,
    workers: int = 4,
    chunk_spots: int = 2000,
    inset_flags: Optional[Sequence[bool]] = None,
) -> Tuple[List[dict], int]:
    """Trace 24x6 (+ overhead roof) Solid Sky Mask (12/40/60u SOLID, sky->ground) and Clear Sight Mask
    (60u eye WITH foliage, ground->sky) for an (N, 3) array of floor positions.

    Uses exact zero-loss short-circuit on Solid Sky Mask:
      1) Trace h=60u (head) for all 145 rays.
      2) Trace h=40u (chest) ONLY where h=60u had st==0 and hit!=0.
      3) Trace h=12u (feet)  ONLY where both h=60u and h=40u had st==0 and hit!=0.
      4) Trace Clear Sight Mask at h=60u (ground->sky, mask=0x801003) for all 145 rays.
    Conservative fault handling: any st!=0 marks that ray solid_shaded=0 & clear_sight=0.
    """
    import tracesvc as ts

    pts = np.asarray(points, dtype=np.float32)
    n_pts = len(pts)
    if n_pts == 0:
        return [], 0

    n_rays_per = BSK1_DOME_BITS + 1  # 145
    domes_out: List[dict] = []
    total_faults = 0

    for s0 in range(0, n_pts, chunk_spots):
        s1 = min(n_pts, s0 + chunk_spots)
        m = s1 - s0
        sub = pts[s0:s1]  # (m, 3)

        # Expand (m, 145, 3) -> (m*145, 3)
        base_g = np.repeat(sub, n_rays_per, axis=0)
        offs = np.tile(DOME_RAY_OFFSETS, (m, 1))

        # 1) Solid Sky Mask: h=60u (head), traced sky -> ground (catches 1-sided roofs on Dome/Rust!)
        g60 = base_g.copy()
        g60[:, 2] += np.float32(BODY_HEIGHTS_U[0])
        sky60 = g60 + offs
        st60, hit60 = ts.sight_trace(w, sky60, g60, mask=SOLID_SKY_MASK, workers=workers, batch=50_000)

        # 2) Solid Sky Mask: h=40u (chest), ONLY on rays blocked at h=60u with st==0
        st40 = np.zeros_like(st60)
        hit40 = np.zeros_like(hit60)
        need40 = np.flatnonzero((st60 == 0) & (hit60 != 0))
        if len(need40):
            g40 = base_g[need40].copy()
            g40[:, 2] += np.float32(BODY_HEIGHTS_U[1])
            sky40 = g40 + offs[need40]
            st_sub, hit_sub = ts.sight_trace(w, sky40, g40, mask=SOLID_SKY_MASK, workers=workers, batch=50_000)
            st40[need40] = st_sub
            hit40[need40] = hit_sub

        # 3) Solid Sky Mask: h=12u (feet), ONLY on rays blocked at BOTH 60u and 40u with st==0
        st12 = np.zeros_like(st60)
        hit12 = np.zeros_like(hit60)
        need12 = need40[(st40[need40] == 0) & (hit40[need40] != 0)] if len(need40) else np.empty(0, dtype=np.int64)
        if len(need12):
            g12 = base_g[need12].copy()
            g12[:, 2] += np.float32(BODY_HEIGHTS_U[2])
            sky12 = g12 + offs[need12]
            st_sub, hit_sub = ts.sight_trace(w, sky12, g12, mask=SOLID_SKY_MASK, workers=workers, batch=50_000)
            st12[need12] = st_sub
            hit12[need12] = hit_sub

        # 4) Clear Sight Mask: h=60u (eye), traced ground -> sky WITH foliage blocking (0x801003)
        st_clr, hit_clr = ts.sight_trace(w, g60, sky60, mask=CLEAR_SIGHT_MASK, workers=workers, batch=50_000)

        # Pack each spot's 145 rays into its 40-byte Sky Dome
        for i in range(m):
            a = i * n_rays_per
            b = a + n_rays_per
            is_in = bool(inset_flags[s0 + i]) if inset_flags is not None else False
            dm, flt = evaluate_spot_dome_bits(
                hit60[a:b], st60[a:b],
                hit40[a:b], st40[a:b],
                hit12[a:b], st12[a:b],
                hit_clr[a:b], st_clr[a:b],
                inset_shifted=is_in,
            )
            domes_out.append(dm)
            total_faults += flt

    return domes_out, total_faults


# ------------------------------------------------------------------ Curated .btc1 v2 Hold Spots + ~16 u Inset
def curate_btc1_hold_candidates(btc1_data: dict) -> List[dict]:
    """Select curated tactical hold candidates from .btc1 v2:
      - Off-angles with arch_roof or wall_alcove (skip pure open-field tall_grass-only spots!)
      - Elevated vantages (all windows/balconies/doorway overlooks)
      - Low cover candidates (filtered AFTER dome tracing to keep ONLY tall-wall/roof-backed spots!)
    """
    cands: List[dict] = []
    for idx, lc in enumerate(btc1_data["low_cover"]):
        cands.append({
            "pos": tuple(float(v) for v in lc["pos"]),
            "zone_id": int(lc["zone_id"]),
            "source_kind": BSK1_HOLD_SRC_LOW_COVER,
            "source_idx": idx,
            "requires_backing": True,
        })
    for idx, oa in enumerate(btc1_data["off_angles"]):
        fl = int(oa["flags"])
        if (fl & (btc1_mod.OFF_FLAG_ARCH_ROOF | btc1_mod.OFF_FLAG_WALL_ALCOVE)) == 0:
            continue  # Skip open-field tall_grass-only spots (leaves don't hide from sky!)
        cands.append({
            "pos": tuple(float(v) for v in oa["pos"]),
            "zone_id": int(oa["zone_id"]),
            "source_kind": BSK1_HOLD_SRC_OFF_ANGLE,
            "source_idx": idx,
            "requires_backing": False,
        })
    for idx, va in enumerate(btc1_data.get("vantages", ())):
        cands.append({
            "pos": tuple(float(v) for v in va["stand_pos"]),
            "zone_id": int(va["zone_id"]),
            "source_kind": BSK1_HOLD_SRC_VANTAGE,
            "source_idx": idx,
            "requires_backing": False,
        })
    return cands


def keep_curated_hold(cand: dict, dome: dict) -> bool:
    """Filter low_cover candidates: skip exposed waist-high crates unless backed by a tall wall or roof."""
    if not cand.get("requires_backing", False):
        return True
    has_roof = bool(dome["flags"] & BSK1_DOME_ROOF)
    return has_roof or (int(dome["solid_shade_pct"]) >= LOW_COVER_MIN_SHADE_PCT)


def dominant_shade_direction(dome: dict) -> Tuple[float, float]:
    """Return unit 2D vector pointing toward the most-shaded compass quadrant of a dome (for ~16 u shadow-edge inset)."""
    sb = dome["solid_shaded"]
    vx, vy = 0.0, 0.0
    for az in range(BSK1_AZ_BINS):
        cnt = 0
        for el in range(BSK1_EL_BINS):
            if dome_bit_get(sb, az, el):
                cnt += 1
        if cnt:
            ang = math.radians(az * 15.0)
            vx += cnt * math.cos(ang)
            vy += cnt * math.sin(ang)
    mag = math.hypot(vx, vy)
    if mag < 1e-4:
        return 0.0, 0.0
    return vx / mag, vy / mag


def bake_curated_holds(
    w,
    btc1_data: dict,
    floor: btc1_mod.BnaFloor,
    workers: int = 4,
) -> Tuple[List[dict], List[dict], int]:
    """Trace exact curated .btc1 v2 hold spots, apply ~16 u shadow-edge inset where beneficial,
    and drop exposed waist-high low_cover spots without tall-wall/roof backing.
    Returns (holds_meta, hold_domes, fault_count).
    """
    cands = curate_btc1_hold_candidates(btc1_data)
    if not cands:
        return [], [], 0

    pts0 = np.array([c["pos"] for c in cands], dtype=np.float32)
    domes0, faults = trace_sky_domes_batch(w, pts0, workers=workers)

    # Test ~16 u shadow-edge inset for non-vantage spots (doorways/archways/alcoves/low_cover) that lack overhead roof
    # OR sit near a shadow threshold (solid_shade_pct < 235), stepping toward the shaded wall/roof interior.
    # (Vantage spots keep exact stand_pos behind their window sill so muzzle clearance is never disturbed!)
    nudge_pts: List[Tuple[float, float, float]] = []
    nudge_owner: List[int] = []
    for i, (c, dm) in enumerate(zip(cands, domes0)):
        if c["source_kind"] == BSK1_HOLD_SRC_VANTAGE:
            continue
        has_roof = bool(dm["flags"] & BSK1_DOME_ROOF)
        if has_roof and int(dm["solid_shade_pct"]) >= 235:
            continue
        dx, dy = dominant_shade_direction(dm)
        if dx == 0.0 and dy == 0.0:
            continue
        x, y, z = c["pos"]
        # Try primary shaded direction + +/-45 deg flanks at 16 u inward, staying on same-zone walkable floor!
        base_ang = math.atan2(dy, dx)
        for off_deg in (0.0, 45.0, -45.0):
            ang = base_ang + math.radians(off_deg)
            nx = x + HOLD_INSET_SHIFT_U * math.cos(ang)
            ny = y + HOLD_INSET_SHIFT_U * math.sin(ang)
            hit = floor.query(nx, ny, z, z_tol=18.0)
            if hit is not None and hit[2] == c["zone_id"]:
                nudge_pts.append((float(nx), float(ny), float(hit[1])))
                nudge_owner.append(i)

    best_nudge: Dict[int, Tuple[Tuple[float, float, float], dict]] = {}
    if nudge_pts:
        nudge_domes, n_faults = trace_sky_domes_batch(
            w, np.array(nudge_pts, dtype=np.float32), workers=workers,
            inset_flags=[True] * len(nudge_pts),
        )
        faults += n_faults
        for pt, ci, ndm in zip(nudge_pts, nudge_owner, nudge_domes):
            orig = domes0[ci]
            o_roof = bool(orig["flags"] & BSK1_DOME_ROOF)
            n_roof = bool(ndm["flags"] & BSK1_DOME_ROOF)
            o_bits = popcount_bytes(orig["solid_shaded"])
            n_bits = popcount_bytes(ndm["solid_shaded"])
            # Accept 16 u inset ONLY if it gains overhead roof OR increases solid shade by >=12 bits without losing roof!
            improved = (n_roof and not o_roof) or ((n_roof == o_roof) and (n_bits >= o_bits + 12))
            if not improved:
                continue
            prev = best_nudge.get(ci)
            if prev is None:
                best_nudge[ci] = (pt, ndm)
            else:
                p_dm = prev[1]
                p_key = (int(bool(p_dm["flags"] & BSK1_DOME_ROOF)), popcount_bytes(p_dm["solid_shaded"]))
                n_key = (int(n_roof), n_bits)
                if n_key > p_key:
                    best_nudge[ci] = (pt, ndm)

    holds_out: List[dict] = []
    hold_domes_out: List[dict] = []
    for i, c in enumerate(cands):
        if i in best_nudge:
            pos, dm = best_nudge[i]
            shifted = True
            inset_u = math.hypot(pos[0] - c["pos"][0], pos[1] - c["pos"][1])
        else:
            pos, dm = c["pos"], domes0[i]
            shifted = False
            inset_u = 0.0
        if not keep_curated_hold(c, dm):
            continue
        has_roof = bool(dm["flags"] & BSK1_DOME_ROOF)
        high_shade = int(dm["solid_shade_pct"]) >= 128
        hfl = (
            (BSK1_HOLD_INSET_SHIFTED if shifted else 0)
            | (BSK1_HOLD_HAS_ROOF if has_roof else 0)
            | (BSK1_HOLD_HIGH_SHADE if high_shade else 0)
        )
        holds_out.append({
            "pos": pos,
            "zone_id": c["zone_id"],
            "source_kind": c["source_kind"],
            "source_idx": c["source_idx"],
            "hold_flags": hfl,
            "inset_dist_u": inset_u,
        })
        hold_domes_out.append(dm)

    return holds_out, hold_domes_out, faults


# ------------------------------------------------------------------ Content-Addressed Dome Pool
def intern_dome(dome_pool: List[dict], dome_map: Dict[bytes, int], dm: dict) -> int:
    key = struct.pack(
        BSK1_DOME_FMT,
        dm["solid_shaded"], dm["clear_sight"],
        int(dm["flags"]), int(dm["solid_shade_pct"]), int(dm["clear_sight_pct"]),
    )
    idx = dome_map.get(key)
    if idx is None:
        idx = len(dome_pool)
        dome_map[key] = idx
        dome_pool.append(dm)
    return idx


# ------------------------------------------------------------------ Map Bake Driver
def bake_sky_map(
    mapname: str,
    out_path: Path,
    bna_path: Optional[Path] = None,
    btz_path: Optional[Path] = None,
    btc1_path: Optional[Path] = None,
    report_path: Optional[Path] = None,
    workers: int = 4,
) -> dict:
    import btz as btz_mod
    import tracesvc as ts

    t0 = time.monotonic()
    if sys.platform == "win32":
        k = ctypes.windll.kernel32
        k.GetCurrentProcess.restype = ctypes.c_void_p
        k.SetPriorityClass(ctypes.c_void_p(k.GetCurrentProcess()), 0x4000)  # BELOW_NORMAL

    bna_p = bna_path or Path(btc1_mod.DEFAULT_BNA_FMT.format(mapname))
    btz_p = btz_path or Path(btc1_mod.DEFAULT_BTZ_FMT.format(mapname))
    btc1_p = btc1_path or Path(DEFAULT_BTC1_V2_FMT.format(mapname))

    bna = btc1_mod.load_bna(bna_p)
    btz_raw = btz_p.read_bytes()
    btz_data = btz_mod.read_btz(btz_raw)
    btz_header_fnv = struct.unpack_from("<I", btz_raw, 136)[0]
    btz_payload_fnv = int(btz_data["payload_fnv"])
    btz_sha = btz_data["bna_bake_sha256"]
    btz_sha_b = bytes.fromhex(btz_sha) if isinstance(btz_sha, str) else bytes(btz_sha)
    if btz_sha_b != bna["bake_sha"]:
        raise ValueError(f"BNA/BTZ bake_sha mismatch for {mapname}")

    btc1_data = btc1_mod.unpack_btc1(
        btc1_p.read_bytes(),
        expected_map=mapname,
        expected_bna_sha=bna["bake_sha"],
        expected_zone_count=len(btz_data["zones"]),
        expected_portal_count=len(bna["portals"]),
        expected_btz_header_fnv=btz_header_fnv,
        expected_btz_payload_fnv=btz_payload_fnv,
    )
    if btc1_data["version"] < 2:
        raise ValueError(f"expected .btc1 v2 for {mapname}, got v{btc1_data['version']}")

    floor = btc1_mod.BnaFloor(bna["areas"], btz_data["area_to_zone"])
    w = ts.world_movement(mapname)

    # Collect spatially-deduped 16 u vertices for (1) all .bna areas and (2) all .bna portal left/right corners
    # Portal corners inset 15 u from endpoints p (left) and q (right), matching botnav_poly.hpp PortalExtra!
    vtx_map: Dict[Tuple[int, int, int], int] = {}
    vtx_pts: List[Tuple[float, float, float]] = []

    def _add_vtx(px: float, py: float, pz: float) -> int:
        key = (int(round(px / SPATIAL_DEDUP_XY_U)), int(round(py / SPATIAL_DEDUP_XY_U)), int(round(pz / SPATIAL_DEDUP_Z_U)))
        idx = vtx_map.get(key)
        if idx is None:
            idx = len(vtx_pts)
            vtx_map[key] = idx
            vtx_pts.append((float(px), float(py), float(pz)))
        return idx

    area_vtx_idx: List[int] = []
    for a in bna["areas"]:
        pts = a["pts"]
        cx, cy = float(pts[:, 0].mean()), float(pts[:, 1].mean())
        pa, pb, pc, _dev = a["plane"]
        cz = float(pa * cx + pb * cy + pc)
        area_vtx_idx.append(_add_vtx(cx, cy, cz))

    portal_vtx_lr: List[Tuple[int, int]] = []
    for po in bna["portals"]:
        px, py, pz = po["p"]
        qx, qy, qz = po["q"]
        L = math.hypot(qx - px, qy - py)
        if L <= 2.0 * PORTAL_CORNER_INSET_U + 1.0:
            mx, my, mz = 0.5 * (px + qx), 0.5 * (py + qy), 0.5 * (pz + qz)
            mi = _add_vtx(mx, my, mz)
            portal_vtx_lr.append((mi, mi))
        else:
            f = PORTAL_CORNER_INSET_U / L
            li = _add_vtx(px + f * (qx - px), py + f * (qy - py), pz + f * (qz - pz))
            ri = _add_vtx(qx + f * (px - qx), qy + f * (py - qy), qz + f * (pz - qz))
            portal_vtx_lr.append((li, ri))

    # Trace all unique navmesh area + portal vertices
    vtx_domes, faults_nav = trace_sky_domes_batch(w, np.array(vtx_pts, dtype=np.float32), workers=workers)

    # Trace curated .btc1 v2 tactical hold spots at exact coordinates (+ ~16 u shadow-edge inset)
    holds_meta, hold_domes, faults_holds = bake_curated_holds(w, btc1_data, floor, workers=workers)
    total_faults = faults_nav + faults_holds

    # Content-address all domes into Section 1 unique pool
    dome_pool: List[dict] = []
    dome_map: Dict[bytes, int] = {}
    vtx_to_dome = [intern_dome(dome_pool, dome_map, dm) for dm in vtx_domes]
    area_domes = [vtx_to_dome[vi] for vi in area_vtx_idx]
    portal_domes = [(vtx_to_dome[li], vtx_to_dome[ri]) for li, ri in portal_vtx_lr]

    holds_packed: List[dict] = []
    for hm, hdm in zip(holds_meta, hold_domes):
        didx = intern_dome(dome_pool, dome_map, hdm)
        holds_packed.append(dict(hm, dome_idx=didx))

    raw = pack_bsk1(
        mapname=mapname,
        bna_bake_sha256=bna["bake_sha"],
        bna_area_count=len(bna["areas"]),
        bna_portal_count=len(bna["portals"]),
        btz_zone_count=len(btz_data["zones"]),
        btz_header_fnv=btz_header_fnv,
        btz_payload_fnv=btz_payload_fnv,
        btc1_payload_fnv=btc1_data["payload_fnv1a"],
        btc1_low_count=len(btc1_data["low_cover"]),
        btc1_off_count=len(btc1_data["off_angles"]),
        btc1_vantage_count=len(btc1_data.get("vantages", ())),
        domes=dome_pool,
        portal_domes=portal_domes,
        holds=holds_packed,
        area_domes=area_domes,
        fault_ray_count=total_faults,
    )

    # Immediate fail-closed roundtrip verification
    parsed = unpack_bsk1(
        raw,
        expected_map=mapname,
        expected_bna_sha=bna["bake_sha"],
        expected_area_count=len(bna["areas"]),
        expected_portal_count=len(bna["portals"]),
        expected_zone_count=len(btz_data["zones"]),
        expected_btz_header_fnv=btz_header_fnv,
        expected_btz_payload_fnv=btz_payload_fnv,
        expected_btc1_payload_fnv=btc1_data["payload_fnv1a"],
        expected_btc1_low_count=len(btc1_data["low_cover"]),
        expected_btc1_off_count=len(btc1_data["off_angles"]),
        expected_btc1_vantage_count=len(btc1_data.get("vantages", ())),
    )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(raw)
    elapsed = time.monotonic() - t0

    # Summary stats
    area_roofs = sum(1 for di in area_domes if dome_pool[di]["flags"] & BSK1_DOME_ROOF)
    area_shade_mean = sum(dome_pool[di]["solid_shade_pct"] for di in area_domes) / max(1, len(area_domes)) / 255.0
    area_clear_mean = sum(dome_pool[di]["clear_sight_pct"] for di in area_domes) / max(1, len(area_domes)) / 255.0
    # Foliage gap: rays that are NOT solid-shaded yet NOT clear-sight (i.e. blocked specifically by leaves/ai_nosight!)
    foliage_blocked_areas = 0
    for di in area_domes:
        dm = dome_pool[di]
        if (dm["solid_shade_pct"] + dm["clear_sight_pct"]) < 245:
            foliage_blocked_areas += 1

    holds_by_src = {
        "low_cover": sum(1 for h in holds_packed if h["source_kind"] == BSK1_HOLD_SRC_LOW_COVER),
        "off_angle": sum(1 for h in holds_packed if h["source_kind"] == BSK1_HOLD_SRC_OFF_ANGLE),
        "vantage": sum(1 for h in holds_packed if h["source_kind"] == BSK1_HOLD_SRC_VANTAGE),
    }
    holds_inset = sum(1 for h in holds_packed if h["hold_flags"] & BSK1_HOLD_INSET_SHIFTED)
    holds_roofed = sum(1 for h in holds_packed if h["hold_flags"] & BSK1_HOLD_HAS_ROOF)

    summary = {
        "mapname": mapname,
        "bsk1_version": BSK1_VERSION,
        "bsk1_path": str(out_path),
        "bsk1_bytes": len(raw),
        "bsk1_sha256": hashlib.sha256(raw).hexdigest(),
        "payload_fnv1a": f"{parsed['payload_fnv1a']:08x}",
        "bna_bake_sha256": bna["bake_sha"].hex(),
        "btz_header_fnv": f"{btz_header_fnv:08x}",
        "btz_payload_fnv": f"{btz_payload_fnv:08x}",
        "btc1_payload_fnv": f"{btc1_data['payload_fnv1a']:08x}",
        "bna_areas": len(bna["areas"]),
        "bna_portals": len(bna["portals"]),
        "unique_traced_vertices": len(vtx_pts),
        "unique_domes": len(dome_pool),
        "hold_count": len(holds_packed),
        "holds_by_source": holds_by_src,
        "holds_inset_shifted": holds_inset,
        "holds_roofed": holds_roofed,
        "area_roof_count": area_roofs,
        "area_roof_frac": round(area_roofs / max(1, len(area_domes)), 3),
        "area_solid_shade_mean": round(area_shade_mean, 3),
        "area_clear_sight_mean": round(area_clear_mean, 3),
        "foliage_affected_areas": foliage_blocked_areas,
        "fault_ray_count": total_faults,
        "elapsed_sec": round(elapsed, 2),
    }
    if report_path is not None:
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


# ------------------------------------------------------------------ Selftest (Known-Good, Known-Bad, Mutants)
def run_selftest() -> int:
    checks = 0
    fails: List[str] = []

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

    # 1) Angular grid quantization roundtrip (all 24 azimuths x 6 elevation bands + zenith)
    az_el_ok = True
    for el in range(BSK1_EL_BINS):
        for az in range(BSK1_AZ_BINS):
            idx = el * BSK1_AZ_BINS + az
            dx, dy, dz = float(DOME_RAY_DIRS[idx, 0]), float(DOME_RAY_DIRS[idx, 1]), float(DOME_RAY_DIRS[idx, 2])
            q_az, q_el, _zen = dir_to_az_el(dx * 2000.0, dy * 2000.0, dz * 2000.0)
            if (q_az, q_el) != (az, el):
                az_el_ok = False
    check(az_el_ok, "grid_24x6_exact_quantization_roundtrip")
    check(dir_to_az_el(0.0, 0.0, 2500.0)[2] is True, "zenith_overhead_flag")

    # 2) 3-height body check (12u, 40u, 60u), leafy canopy separation, and conservative fault handling
    n = BSK1_DOME_BITS + 1
    z0 = np.zeros(n, dtype=np.int32)
    z0u = np.zeros(n, dtype=np.uint32)
    h60, h40, h12, hclr = z0.copy(), z0.copy(), z0.copy(), z0.copy()
    s60, s40, s12, sclr = z0u.copy(), z0u.copy(), z0u.copy(), z0u.copy()

    # Ray 0 (az=0, el=0): solid wall at ALL 3 heights (60, 40, 12) + clear_sight blocked -> shaded=1, clear=0
    h60[0] = h40[0] = h12[0] = hclr[0] = 1
    # Ray 1 (az=1, el=0): AWNING TRAP (60u & 40u blocked, 12u FEET EXPOSED!) -> MUST be shaded=0!
    h60[1] = h40[1] = hclr[1] = 1
    h12[1] = 0
    # Ray 2 (az=2, el=0): LEAFY TREE CANOPY (solid 60/40/12 clear, foliage clear_sight HIT!) -> shaded=0 AND clear=0!
    hclr[2] = 1
    # Ray 3 (az=3, el=0): OPEN SKY (all clear) -> shaded=0 AND clear=1!
    # Ray 4 (az=4, el=0): TRACE FAULT on h12 (st!=0) & clear_sight fault -> conservative shaded=0, clear=0, HAD_FAULT!
    h60[4] = h40[4] = 1
    s12[4] = 99
    sclr[4] = 99
    # Zenith (ray 144): solid roof at all 3 heights -> ROOF=1, ROOF_CLEAR_SIGHT=0
    h60[144] = h40[144] = h12[144] = hclr[144] = 1

    dm, flt = evaluate_spot_dome_bits(h60, s60, h40, s40, h12, s12, hclr, sclr)
    check(dome_bit_get(dm["solid_shaded"], 0, 0) is True and dome_bit_get(dm["clear_sight"], 0, 0) is False, "good_solid_all3_shaded")
    check(dome_bit_get(dm["solid_shaded"], 1, 0) is False, "bad_awning_feet_12u_exposed_not_shaded")
    check(dome_bit_get(dm["solid_shaded"], 2, 0) is False and dome_bit_get(dm["clear_sight"], 2, 0) is False, "bad_leafy_tree_not_shade_and_blocks_aa")
    check(dome_bit_get(dm["solid_shaded"], 3, 0) is False and dome_bit_get(dm["clear_sight"], 3, 0) is True, "good_open_sky_aa_clear")
    check(dome_bit_get(dm["solid_shaded"], 4, 0) is False and dome_bit_get(dm["clear_sight"], 4, 0) is False, "conservative_fault_exposed_and_blocked")
    check(flt == 2 and bool(dm["flags"] & BSK1_DOME_HAD_FAULT), "fault_count_and_flag_recorded", str((flt, dm["flags"])))
    check(bool(dm["flags"] & BSK1_DOME_ROOF) and not bool(dm["flags"] & BSK1_DOME_ROOF_CLEAR_SIGHT), "roof_zenith_flag")

    # 3) Mutant check: confirm ignoring 12u feet would falsely shade the awning ray (proves test sensitivity!)
    mutant_ignore_feet = ((s60 == 0) & (s40 == 0) & (h60 != 0) & (h40 != 0))[1]
    check(bool(mutant_ignore_feet) is True and dome_bit_get(dm["solid_shaded"], 1, 0) is False, "mutant_caught_missing_12u_feet_check")

    # 4) Curated hold filter: exposed waist-high low_cover rejected, roofed/wall-backed low_cover kept!
    open_dome = {"solid_shaded": b"\x00" * 18, "clear_sight": b"\xff" * 18, "flags": BSK1_DOME_ROOF_CLEAR_SIGHT, "solid_shade_pct": 0, "clear_sight_pct": 255}
    roofed_dome = {"solid_shaded": b"\xff" * 18, "clear_sight": b"\x00" * 18, "flags": BSK1_DOME_ROOF, "solid_shade_pct": 255, "clear_sight_pct": 0}
    wall_dome = {"solid_shaded": b"\x0f" * 18, "clear_sight": b"\xf0" * 18, "flags": 0, "solid_shade_pct": 128, "clear_sight_pct": 128}
    check(keep_curated_hold({"requires_backing": True}, open_dome) is False, "bad_exposed_low_cover_rejected")
    check(keep_curated_hold({"requires_backing": True}, roofed_dome) is True, "good_roofed_low_cover_kept")
    check(keep_curated_hold({"requires_backing": True}, wall_dome) is True, "good_tall_wall_backed_low_cover_kept")

    # 5) Content-addressed dome interning collapses identical domes
    pool: List[dict] = []
    dmap: Dict[bytes, int] = {}
    i0 = intern_dome(pool, dmap, open_dome)
    i1 = intern_dome(pool, dmap, dict(open_dome))
    i2 = intern_dome(pool, dmap, roofed_dome)
    check(i0 == i1 == 0 and i2 == 1 and len(pool) == 2, "dome_pool_content_dedup")

    # 6) Exact wire format pack / unpack roundtrip
    sha = bytes(range(32))
    domes = [open_dome, roofed_dome, dm]
    portals = [(0, 1), (1, 2), (0, 2)]
    holds = [
        {"pos": (10.0, 20.0, 30.0), "zone_id": 1, "dome_idx": 1, "source_idx": 0,
         "source_kind": BSK1_HOLD_SRC_OFF_ANGLE, "hold_flags": BSK1_HOLD_HAS_ROOF | BSK1_HOLD_INSET_SHIFTED, "inset_dist_u": 16.0},
        {"pos": (100.0, 200.0, 128.0), "zone_id": 2, "dome_idx": 2, "source_idx": 0,
         "source_kind": BSK1_HOLD_SRC_VANTAGE, "hold_flags": BSK1_HOLD_HAS_ROOF, "inset_dist_u": 0.0},
    ]
    areas = [0, 1, 2, 0, 1]
    blob = pack_bsk1(
        "mp_test", sha,
        bna_area_count=5, bna_portal_count=3, btz_zone_count=4,
        btz_header_fnv=0x11223344, btz_payload_fnv=0x55667788,
        btc1_payload_fnv=0x99AABBCC, btc1_low_count=2, btc1_off_count=3, btc1_vantage_count=4,
        domes=domes, portal_domes=portals, holds=holds, area_domes=areas, fault_ray_count=2,
    )
    want_len = 160 + 3 * 40 + 3 * 4 + 2 * 24 + 5 * 2
    check(len(blob) == want_len, "exact_bsk1_wire_size", f"got {len(blob)} != {want_len}")
    got = unpack_bsk1(
        blob, expected_map="mp_test", expected_bna_sha=sha,
        expected_area_count=5, expected_portal_count=3, expected_zone_count=4,
        expected_btz_header_fnv=0x11223344, expected_btz_payload_fnv=0x55667788,
        expected_btc1_payload_fnv=0x99AABBCC, expected_btc1_low_count=2,
        expected_btc1_off_count=3, expected_btc1_vantage_count=4,
    )
    check(
        got["version"] == 1 and len(got["domes"]) == 3 and got["portal_domes"] == portals
        and got["area_domes"] == areas and len(got["holds"]) == 2
        and got["holds"][0]["inset_dist_u"] == 16.0 and got["fault_ray_count"] == 2,
        "bsk1_roundtrip_values",
    )

    # 7) Fail-closed known-bad controls
    expect_err("bad_magic", lambda: unpack_bsk1(b"XXXX" + blob[4:]))
    expect_err("bad_version", lambda: unpack_bsk1(blob[:4] + struct.pack("<I", 2) + blob[8:]))
    expect_err("bad_flags", lambda: unpack_bsk1(blob[:8] + struct.pack("<I", 1) + blob[12:]))
    expect_err("bad_fnv", lambda: unpack_bsk1(blob[:-1] + bytes([blob[-1] ^ 0xFF])))
    expect_err("bad_mapname", lambda: unpack_bsk1(blob, expected_map="mp_other"))
    expect_err("bad_bna_sha", lambda: unpack_bsk1(blob, expected_bna_sha=b"\x00" * 32))
    expect_err("bad_area_count", lambda: unpack_bsk1(blob, expected_area_count=4))
    expect_err("bad_portal_count", lambda: unpack_bsk1(blob, expected_portal_count=2))
    expect_err("bad_zone_count", lambda: unpack_bsk1(blob, expected_zone_count=3))
    expect_err("bad_btz_header_fnv", lambda: unpack_bsk1(blob, expected_btz_header_fnv=0xDEADBEEF))
    expect_err("bad_btz_payload_fnv", lambda: unpack_bsk1(blob, expected_btz_payload_fnv=0xDEADBEEF))
    expect_err("bad_btc1_payload_fnv", lambda: unpack_bsk1(blob, expected_btc1_payload_fnv=0xDEADBEEF))
    expect_err("bad_btc1_vantage_count", lambda: unpack_bsk1(blob, expected_btc1_vantage_count=99))
    expect_err("bad_grid_bins", lambda: unpack_bsk1(blob[:124] + struct.pack("<I", 16) + blob[128:]))
    expect_err("truncated_file", lambda: unpack_bsk1(blob[:-2]))
    expect_err("bad_dome_idx_on_pack", lambda: pack_bsk1(
        "mp_test", sha, 5, 3, 4, 1, 2, 3, 2, 3, 4, domes, portals, holds, [0, 1, 2, 99, 0],
    ))
    expect_err("nan_hold_pos_on_pack", lambda: pack_bsk1(
        "mp_test", sha, 5, 3, 4, 1, 2, 3, 2, 3, 4, domes, portals, [{**holds[0], "pos": (float("nan"), 0.0, 0.0)}], areas,
    ))
    expect_err("bad_hold_source_idx_on_pack", lambda: pack_bsk1(
        "mp_test", sha, 5, 3, 4, 1, 2, 3, 2, 3, 4, domes, portals, [{**holds[0], "source_idx": 99}], areas,
    ))

    print(f"[bake_sky selftest] {checks - len(fails)} of {checks} checks passed")
    return 1 if fails else 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mapname", nargs="?", help="Map name, e.g. mp_dome or mp_meteora")
    ap.add_argument("--out", type=Path, help="Output .bsk1 path")
    ap.add_argument("--bna", type=Path, help="Optional explicit .bna path")
    ap.add_argument("--btz", type=Path, help="Optional explicit .btz path")
    ap.add_argument("--btc1", type=Path, help="Optional explicit .btc1 v2 path")
    ap.add_argument("--report", type=Path, help="Optional JSON summary report path")
    ap.add_argument("--workers", type=int, default=4, help="tracesvc workers (default 4)")
    ap.add_argument("--selftest", action="store_true", help="Run fail-closed & 3-height sky dome selftest")
    args = ap.parse_args()

    if args.selftest:
        return run_selftest()
    if not args.mapname or not args.out:
        ap.error("mapname and --out are required unless --selftest is given")

    summ = bake_sky_map(
        args.mapname, args.out,
        bna_path=args.bna, btz_path=args.btz, btc1_path=args.btc1,
        report_path=args.report, workers=args.workers,
    )
    print(json.dumps(summ, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
