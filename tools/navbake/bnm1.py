"""Clean-Slate Plan v2 Component 5: Hash-Bound Companion Metadata Sidecar (<map>.bnm1).

Plan: docs/plans/navmesh-v2-wow-moves.md.
Option (B) locked unanimously by nav, polygon, review, and spec (44a0):
Keeps durable .bna v4 files 100% unmodified and compatible with navview, planner.py,
botnav_host, and botplay.py, while storing compact per-link target-convergent and
ladder-catch execution metadata in a fail-closed binary sidecar (<stem>.bnm1).

Binary Wire Format (Little-Endian, FNV-1a 32-bit matching tools/navbake/bnav.py & botnav_poly.hpp:92):
  Header (56 B + 4 B header_fnv = 60 B):
    <4sI32sIIII
      magic           : "BNM1" (4 B)
      version         : 1 (u32)
      bna_bake_sha256 : exact Header.bake[32] from paired .bna v4 (32 B)
      bna_link_count  : exact Header.counts[3] from paired .bna v4 (u32)
      bna_links_fnv   : exact Header.fnvs[3] from paired .bna v4 (u32)
      row_count       : number of metadata rows (u32)
      table_fnv       : FNV-1a over all row_count * 36 B row bytes (u32)
    <I
      header_fnv      : FNV-1a over the 56 B header above (u32)

  Rows (row_count * 36 B, strictly sorted by ascending unique link_idx):
    <II7f
      link_idx        : u32 index into paired .bna LINK4 table (0 <= link_idx < bna_link_count)
      meta_flags      : u32 bitmask (bit 0 = FLAG_TARGET_CONVERGENT, bit 1 = FLAG_LADDER_CATCH)
                        FLAG_LADDER_CATCH implies FLAG_TARGET_CONVERGENT (meta_flags == 0x03)
      target_x        : f32 targetCenter[0]
      target_y        : f32 targetCenter[1]
      normal_x        : f32 ladderFaceNormal[0] (0.0 if not FLAG_LADDER_CATCH)
      normal_y        : f32 ladderFaceNormal[1] (0.0 if not FLAG_LADDER_CATCH)
      catch_z         : f32 catchZ (0.0 if not FLAG_LADDER_CATCH)
      top_x           : f32 topLand[0] (0.0 if not FLAG_LADDER_CATCH)
      top_y           : f32 topLand[1] (0.0 if not FLAG_LADDER_CATCH)

Four Fail-Closed Invariants (spec / polygon 2d53 / review):
  (a) Header binds bna_bake_sha256 + bna_link_count + bna_links_fnv + header_fnv + table_fnv.
  (b) Built strictly AFTER areafile.build(), asserting typed_dropped == {} and cross-checking
      every row's link_idx/kind/takeoff[0] against the packed .bna v4 LINK4 table.
  (c) Every FLAG_LADDER_CATCH row enforces L.kind == kCatch (5), FLAG_TARGET_CONVERGENT set,
      0.9 <= hypot(normal_x, normal_y) <= 1.1, finite floats; AND every kCatch (5) link in the
      paired .bna MUST have a FLAG_LADDER_CATCH row in BNM1.
  (d) Shared Python writer/reader/verifier with KG/KB selftests for Stage 2 C++ parity fixtures.

Usage:
  python tools/navbake/bnm1.py --selftest
  python tools/navbake/bnm1.py --verify MAP.bnm1 MAP.bna
"""
from __future__ import annotations

import argparse
import hashlib
import math
import struct
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
POLY_DIR = HERE / "poly"
for _p in (HERE, POLY_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from bnav import fnv1a  # noqa: E402

MAGIC = b"BNM1"
VERSION = 1

FLAG_TARGET_CONVERGENT = 0x01
FLAG_LADDER_CATCH = 0x02
VALID_META_FLAGS = FLAG_TARGET_CONVERGENT | FLAG_LADDER_CATCH

KIND_CATCH = 5

HEADER = struct.Struct("<4sI32sIIII")  # 56 bytes
U32 = struct.Struct("<I")              # 4 bytes
ROW = struct.Struct("<II7f")           # 36 bytes

# Subset of areafile.py v4 layouts (kept in sync with tools/navbake/poly/areafile.py)
BNA_HEADER4 = struct.Struct("<4sI64s32s32s32sf6I6I")
BNA_AREA4 = struct.Struct("<IIHBBIffffI")
BNA_VERT = struct.Struct("<ff")
BNA_PORTAL = struct.Struct("<II3f3fB3x")
BNA_LINK4 = struct.Struct("<BBHII3f3f3f3fffffBBBxfIIfB3xIff")


class Bnm1Error(ValueError):
    """Fail-closed BNM1 validation or emission error."""


def parse_bna_v4_binding(bna_bytes: bytes) -> dict:
    """Extract (bake_sha256, link_count, links_fnv, packed_links) from a durable .bna v4 file."""
    if len(bna_bytes) < BNA_HEADER4.size + 4:
        raise Bnm1Error(f"BNA too short: {len(bna_bytes)} B")
    h = BNA_HEADER4.unpack_from(bna_bytes, 0)
    magic, ver = h[0], int(h[1])
    if magic != b"BNA1":
        raise Bnm1Error(f"bad BNA magic: {magic!r}")
    if ver != 4:
        raise Bnm1Error(f"BNM1 pairs with durable .bna v4, got version {ver}")
    hdr_fnv_stored = U32.unpack_from(bna_bytes, BNA_HEADER4.size)[0]
    if fnv1a(bna_bytes[: BNA_HEADER4.size]) != hdr_fnv_stored:
        raise Bnm1Error("BNA header FNV mismatch")

    bake_sha = bytes(h[3])
    n_areas, n_verts, n_portals, n_links = int(h[7]), int(h[8]), int(h[9]), int(h[10])
    links_fnv = int(h[16])

    lpos = (
        BNA_HEADER4.size
        + 4
        + n_areas * BNA_AREA4.size
        + n_verts * BNA_VERT.size
        + n_portals * BNA_PORTAL.size
    )
    lend = lpos + n_links * BNA_LINK4.size
    if lend > len(bna_bytes):
        raise Bnm1Error(f"BNA links table runs past EOF ({lend} > {len(bna_bytes)})")
    if fnv1a(bna_bytes[lpos:lend]) != links_fnv:
        raise Bnm1Error("BNA links table FNV mismatch")

    packed_links = []
    for i in range(n_links):
        row = BNA_LINK4.unpack_from(bna_bytes, lpos + i * BNA_LINK4.size)
        # BNA_LINK4: (kind, d, piece, from_reg, to_reg, tx0, ty0, tz0, tx1, ty1, tz1, lx0, ly0, lz0, lx1, ly1, lz1, ...)
        packed_links.append(
            dict(
                link_idx=i,
                kind=int(row[0]),
                takeoff0=(float(row[5]), float(row[6]), float(row[7])),
                landing0=(float(row[11]), float(row[12]), float(row[13])),
                source=int(row[28]),
            )
        )

    return dict(
        map=h[2].split(b"\0", 1)[0].decode("ascii", "replace"),
        version=ver,
        bake_sha=bake_sha,
        link_count=n_links,
        links_fnv=links_fnv,
        links=packed_links,
    )


def _validate_row_fields(
    link_idx: int,
    meta_flags: int,
    target_xy: tuple[float, float],
    normal_xy: tuple[float, float],
    catch_z: float,
    top_xy: tuple[float, float],
    bna_link_count: int,
    bna_link_kind: int | None = None,
) -> tuple[int, int, float, float, float, float, float, float, float]:
    if not (0 <= int(link_idx) < int(bna_link_count)):
        raise Bnm1Error(f"link_idx {link_idx} out of range [0, {bna_link_count})")
    mf = int(meta_flags)
    if mf == 0 or (mf & ~VALID_META_FLAGS) != 0:
        raise Bnm1Error(f"link {link_idx}: invalid meta_flags 0x{mf:x}")
    if (mf & FLAG_LADDER_CATCH) and not (mf & FLAG_TARGET_CONVERGENT):
        raise Bnm1Error(f"link {link_idx}: FLAG_LADDER_CATCH requires FLAG_TARGET_CONVERGENT")

    tx, ty = float(target_xy[0]), float(target_xy[1])
    nx, ny = float(normal_xy[0]), float(normal_xy[1])
    cz = float(catch_z)
    topx, topy = float(top_xy[0]), float(top_xy[1])
    vals = (tx, ty, nx, ny, cz, topx, topy)
    if not all(math.isfinite(v) for v in vals):
        raise Bnm1Error(f"link {link_idx}: non-finite float in metadata {vals}")

    if mf & FLAG_LADDER_CATCH:
        if bna_link_kind is not None and int(bna_link_kind) != KIND_CATCH:
            raise Bnm1Error(f"link {link_idx}: FLAG_LADDER_CATCH requires L.kind==5 (kCatch), got {bna_link_kind}")
        nlen = math.hypot(nx, ny)
        if not (0.9 <= nlen <= 1.1):
            raise Bnm1Error(f"link {link_idx}: FLAG_LADDER_CATCH normal length {nlen:.4f} outside [0.9, 1.1]")
    else:
        if bna_link_kind is not None and int(bna_link_kind) == KIND_CATCH:
            raise Bnm1Error(f"link {link_idx}: kCatch link missing FLAG_LADDER_CATCH")
        nx, ny, cz, topx, topy = 0.0, 0.0, 0.0, 0.0, 0.0

    return (int(link_idx), mf, tx, ty, nx, ny, cz, topx, topy)


def encode_bnm1(
    bake_sha: bytes,
    bna_link_count: int,
    bna_links_fnv: int,
    rows: list[dict],
    bna_links: list[dict] | None = None,
) -> bytes:
    """Encode validated BNM1 bytes from binding fields and metadata rows."""
    if len(bake_sha) != 32:
        raise Bnm1Error(f"bake_sha must be 32 bytes, got {len(bake_sha)}")

    sorted_rows = sorted(rows, key=lambda r: int(r["link_idx"]))
    packed_parts: list[bytes] = []
    seen_ids: set[int] = set()
    catch_rows: set[int] = set()

    for r in sorted_rows:
        lid = int(r["link_idx"])
        if lid in seen_ids:
            raise Bnm1Error(f"duplicate link_idx {lid} in BNM1")
        seen_ids.add(lid)
        kind_chk = bna_links[lid]["kind"] if (bna_links is not None and 0 <= lid < len(bna_links)) else None
        tup = _validate_row_fields(
            lid,
            int(r["meta_flags"]),
            r["target_center"],
            r.get("ladder_normal", (0.0, 0.0)),
            r.get("catch_z", 0.0),
            r.get("top_land", (0.0, 0.0)),
            bna_link_count=bna_link_count,
            bna_link_kind=kind_chk,
        )
        if tup[1] & FLAG_LADDER_CATCH:
            catch_rows.add(lid)
        packed_parts.append(ROW.pack(*tup))

    if bna_links is not None:
        for b in bna_links:
            if b["kind"] == KIND_CATCH and b["link_idx"] not in catch_rows:
                raise Bnm1Error(f"BNA link {b['link_idx']} is kCatch (5) but has no FLAG_LADDER_CATCH row in BNM1")

    table_bytes = b"".join(packed_parts)
    table_fnv = fnv1a(table_bytes)
    hdr = HEADER.pack(
        MAGIC,
        VERSION,
        bake_sha,
        int(bna_link_count),
        int(bna_links_fnv) & 0xFFFFFFFF,
        len(sorted_rows),
        table_fnv,
    )
    hdr_fnv = fnv1a(hdr)
    return hdr + U32.pack(hdr_fnv) + table_bytes


def build_bnm1_for_bna(
    bna_bytes: bytes,
    combined_links: list[dict],
    typed_dropped: dict | None = None,
) -> tuple[bytes, dict]:
    """Build BNM1 strictly AFTER areafile.build(), cross-checking link_idx/kind/takeoff against packed v4 rows."""
    if typed_dropped:
        raise Bnm1Error(f"refusing BNM1 emission with non-empty typed_dropped: {typed_dropped}")

    binding = parse_bna_v4_binding(bna_bytes)
    if len(combined_links) != binding["link_count"]:
        raise Bnm1Error(
            f"combined_links count ({len(combined_links)}) != packed BNA link_count ({binding['link_count']})"
        )

    rows: list[dict] = []
    for i, (src_link, packed) in enumerate(zip(combined_links, binding["links"])):
        sk = int(src_link["kind"])
        if sk != packed["kind"]:
            raise Bnm1Error(f"link {i}: kind mismatch source={sk} vs packed={packed['kind']}")
        stk = src_link["takeoff"][0]
        ptk = packed["takeoff0"]
        if (
            abs(float(stk[0]) - ptk[0]) > 0.05
            or abs(float(stk[1]) - ptk[1]) > 0.05
            or abs(float(stk[2]) - ptk[2]) > 0.05
        ):
            raise Bnm1Error(f"link {i}: takeoff[0] mismatch source={stk} vs packed={ptk}")
        if "landing" in src_link and src_link["landing"]:
            sld = src_link["landing"][0]
            pld = packed["landing0"]
            if (
                abs(float(sld[0]) - pld[0]) > 0.05
                or abs(float(sld[1]) - pld[1]) > 0.05
                or abs(float(sld[2]) - pld[2]) > 0.05
            ):
                raise Bnm1Error(f"link {i}: landing[0] mismatch source={sld} vs packed={pld}")

        meta = src_link.get("v2_meta")
        if meta is None:
            if sk == KIND_CATCH:
                raise Bnm1Error(f"link {i}: kCatch (5) link missing v2_meta")
            continue

        mf = int(meta.get("meta_flags", 0))
        if mf == 0:
            continue
        rows.append(
            dict(
                link_idx=i,
                meta_flags=mf,
                target_center=tuple(meta["target_center"]),
                ladder_normal=tuple(meta.get("ladder_normal", (0.0, 0.0))),
                catch_z=float(meta.get("catch_z", 0.0)),
                top_land=tuple(meta.get("top_land", (0.0, 0.0))),
            )
        )

    bnm1_bytes = encode_bnm1(
        bake_sha=binding["bake_sha"],
        bna_link_count=binding["link_count"],
        bna_links_fnv=binding["links_fnv"],
        rows=rows,
        bna_links=binding["links"],
    )
    info = dict(
        bytes=len(bnm1_bytes),
        sha16=hashlib.sha256(bnm1_bytes).hexdigest()[:16],
        bna_bake_sha16=binding["bake_sha"].hex()[:16],
        bna_link_count=binding["link_count"],
        row_count=len(rows),
        target_convergent_rows=sum(1 for r in rows if (r["meta_flags"] & FLAG_TARGET_CONVERGENT) and not (r["meta_flags"] & FLAG_LADDER_CATCH)),
        ladder_catch_rows=sum(1 for r in rows if (r["meta_flags"] & FLAG_LADDER_CATCH)),
    )
    return bnm1_bytes, info


def read_bnm1(bnm1_bytes: bytes, bna_bytes: bytes | None = None) -> dict:
    """Decode and fail-closed verify BNM1 bytes (and bind against paired .bna v4 when provided)."""
    hdr_total = HEADER.size + U32.size
    if len(bnm1_bytes) < hdr_total:
        raise Bnm1Error(f"BNM1 too short: {len(bnm1_bytes)} B")
    hdr_raw = bnm1_bytes[: HEADER.size]
    hdr_fnv_stored = U32.unpack_from(bnm1_bytes, HEADER.size)[0]
    if fnv1a(hdr_raw) != hdr_fnv_stored:
        raise Bnm1Error("BNM1 header FNV mismatch")

    magic, ver, bake_sha, bna_link_count, bna_links_fnv, row_count, table_fnv = HEADER.unpack_from(hdr_raw, 0)
    if magic != MAGIC:
        raise Bnm1Error(f"bad BNM1 magic: {magic!r}")
    if ver != VERSION:
        raise Bnm1Error(f"unsupported BNM1 version {ver} (expected {VERSION})")

    expected_len = hdr_total + row_count * ROW.size
    if len(bnm1_bytes) != expected_len:
        raise Bnm1Error(f"BNM1 size mismatch: got {len(bnm1_bytes)}, expected {expected_len}")
    table_bytes = bnm1_bytes[hdr_total:]
    if fnv1a(table_bytes) != table_fnv:
        raise Bnm1Error("BNM1 table FNV mismatch")

    binding = parse_bna_v4_binding(bna_bytes) if bna_bytes is not None else None
    if binding is not None:
        if bake_sha != binding["bake_sha"]:
            raise Bnm1Error(f"BNM1 bake_sha mismatch ({bake_sha.hex()[:12]} != {binding['bake_sha'].hex()[:12]})")
        if bna_link_count != binding["link_count"]:
            raise Bnm1Error(f"BNM1 link_count mismatch ({bna_link_count} != {binding['link_count']})")
        if bna_links_fnv != binding["links_fnv"]:
            raise Bnm1Error(f"BNM1 links_fnv mismatch (0x{bna_links_fnv:08x} != 0x{binding['links_fnv']:08x})")

    rows: list[dict] = []
    prev_idx = -1
    catch_seen: set[int] = set()
    for i in range(row_count):
        lid, mf, tx, ty, nx, ny, cz, topx, topy = ROW.unpack_from(table_bytes, i * ROW.size)
        if lid <= prev_idx:
            raise Bnm1Error(f"BNM1 rows not strictly ascending at row {i}: {lid} <= {prev_idx}")
        prev_idx = lid
        kind_chk = binding["links"][lid]["kind"] if binding is not None else None
        _validate_row_fields(
            lid, mf, (tx, ty), (nx, ny), cz, (topx, topy), bna_link_count=bna_link_count, bna_link_kind=kind_chk
        )
        if mf & FLAG_LADDER_CATCH:
            catch_seen.add(lid)
        rows.append(
            dict(
                link_idx=int(lid),
                meta_flags=int(mf),
                target_center=[tx, ty],
                ladder_normal=[nx, ny],
                catch_z=cz,
                top_land=[topx, topy],
            )
        )

    if binding is not None:
        for b in binding["links"]:
            if b["kind"] == KIND_CATCH and b["link_idx"] not in catch_seen:
                raise Bnm1Error(f"paired BNA has kCatch link {b['link_idx']} missing from BNM1")

    return dict(
        version=ver,
        bna_bake_sha256=bake_sha.hex(),
        bna_link_count=bna_link_count,
        bna_links_fnv=bna_links_fnv,
        row_count=row_count,
        rows=rows,
    )


def _make_synthetic_bna_v4(links_spec: list[tuple[int, tuple[float, float, float]]]) -> bytes:
    """Build a minimal valid .bna v4 byte buffer (0 areas/verts/portals/members/cells, N LINK4 rows) for selftest."""
    lbytes = bytearray()
    for kind, tk0 in links_spec:
        lbytes += BNA_LINK4.pack(
            kind, 0, 0, 0, 0,
            tk0[0], tk0[1], tk0[2], tk0[0], tk0[1], tk0[2],
            tk0[0] + 64.0, tk0[1], tk0[2], tk0[0] + 64.0, tk0[1], tk0[2],
            190.0, 285.0, 0.0, 0.0,
            0, 0, 1,
            0.0, 0, 1, 0.5, 2, 0, 5.0, 0.0,
        )
    table_bytes = bytes(lbytes)
    bake_sha = hashlib.sha256(b"synthetic-bnm1-selftest").digest()
    floor_sha = hashlib.sha256(b"synthetic-floor").digest()
    asset_sha = b"\0" * 32
    fnvs = [fnv1a(b""), fnv1a(b""), fnv1a(b""), fnv1a(table_bytes), fnv1a(b""), fnv1a(b"")]
    hdr = BNA_HEADER4.pack(
        b"BNA1", 4, b"mp_synth".ljust(64, b"\0"), bake_sha, floor_sha, asset_sha, 8.0,
        0, 0, 0, len(links_spec), 0, 0,
        *fnvs,
    )
    return hdr + U32.pack(fnv1a(hdr)) + table_bytes


def selftest() -> int:
    """Both-way KG + KB unit selftest for BNM1 binary format and all 4 fail-closed invariants."""
    fails: list[str] = []

    def check(ok: bool, msg: str):
        if not ok:
            fails.append(msg)

    def expect_fail(fn, label: str):
        try:
            fn()
            fails.append(f"KB expected Bnm1Error for {label}, but succeeded")
        except Bnm1Error:
            pass

    # Synthetic v4 .bna: link 0 = wide jump (kind 6, no BNM1 row), link 1 = narrow girder (kind 6, TARGET_CONVERGENT),
    # link 2 = ladder catch (kind 5, TARGET_CONVERGENT | LADDER_CATCH).
    bna_ok = _make_synthetic_bna_v4([(6, (0.0, 0.0, 0.0)), (6, (100.0, 0.0, 0.0)), (5, (200.0, 50.0, 10.0))])
    combined = [
        dict(kind=6, takeoff=[[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]),
        dict(kind=6, takeoff=[[100.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
             v2_meta=dict(meta_flags=FLAG_TARGET_CONVERGENT, target_center=[180.0, 0.0])),
        dict(kind=5, takeoff=[[200.0, 50.0, 10.0], [200.0, 50.0, 10.0]],
             v2_meta=dict(meta_flags=FLAG_TARGET_CONVERGENT | FLAG_LADDER_CATCH,
                          target_center=[280.0, 50.0], ladder_normal=[-1.0, 0.0], catch_z=45.0, top_land=[296.0, 50.0])),
    ]

    # KG: valid build + roundtrip read with paired BNA (verify source==2 index row[28] too!)
    bind_chk = parse_bna_v4_binding(bna_ok)
    check(all(L["source"] == 2 for L in bind_chk["links"]), f"KG parsed source expected all 2: {bind_chk['links']}")
    bnm1_bytes, info = build_bnm1_for_bna(bna_ok, combined, typed_dropped={})
    check(info["row_count"] == 2 and info["target_convergent_rows"] == 1 and info["ladder_catch_rows"] == 1, f"KG info: {info}")
    dec = read_bnm1(bnm1_bytes, bna_bytes=bna_ok)
    check(dec["row_count"] == 2 and dec["rows"][0]["link_idx"] == 1 and dec["rows"][1]["link_idx"] == 2, f"KG decode: {dec}")
    check(abs(dec["rows"][1]["catch_z"] - 45.0) < 1e-5 and abs(dec["rows"][1]["ladder_normal"][0] + 1.0) < 1e-5, f"KG catch fields: {dec['rows'][1]}")

    # KB1: non-empty typed_dropped refused
    expect_fail(lambda: build_bnm1_for_bna(bna_ok, combined, typed_dropped={"landing": 1}), "non-empty typed_dropped")

    # KB2: corrupted header_fnv refused
    bad_hdr = bytearray(bnm1_bytes)
    bad_hdr[HEADER.size] ^= 0xFF
    expect_fail(lambda: read_bnm1(bytes(bad_hdr), bna_bytes=bna_ok), "corrupted header_fnv")

    # KB3: corrupted table byte refused (table_fnv mismatch)
    bad_tbl = bytearray(bnm1_bytes)
    bad_tbl[-1] ^= 0xFF
    expect_fail(lambda: read_bnm1(bytes(bad_tbl), bna_bytes=bna_ok), "corrupted table_fnv")

    # KB4: mismatched paired BNA (different link_count / bake_sha) refused
    bna_other = _make_synthetic_bna_v4([(6, (0.0, 0.0, 0.0)), (5, (200.0, 50.0, 10.0))])
    expect_fail(lambda: read_bnm1(bnm1_bytes, bna_bytes=bna_other), "mismatched paired BNA")

    # KB5: FLAG_LADDER_CATCH with zero/short normal (<0.9) refused
    bad_norm = [dict(c) for c in combined]
    bad_norm[2] = dict(combined[2], v2_meta=dict(combined[2]["v2_meta"], ladder_normal=[0.0, 0.0]))
    expect_fail(lambda: build_bnm1_for_bna(bna_ok, bad_norm, typed_dropped={}), "zero ladder_normal")

    # KB6: FLAG_LADDER_CATCH on kJump (6) instead of kCatch (5) refused
    bad_kind = [dict(c) for c in combined]
    bad_kind[1] = dict(combined[1], v2_meta=dict(meta_flags=FLAG_TARGET_CONVERGENT | FLAG_LADDER_CATCH,
                                                 target_center=[180.0, 0.0], ladder_normal=[1.0, 0.0], catch_z=10.0, top_land=[190.0, 0.0]))
    expect_fail(lambda: build_bnm1_for_bna(bna_ok, bad_kind, typed_dropped={}), "FLAG_LADDER_CATCH on kJump")

    # KB7: kCatch link in BNA missing from BNM1 refused
    missing_catch = [dict(c) for c in combined]
    missing_catch[2] = dict(kind=5, takeoff=[[200.0, 50.0, 10.0], [200.0, 50.0, 10.0]])
    expect_fail(lambda: build_bnm1_for_bna(bna_ok, missing_catch, typed_dropped={}), "kCatch missing from BNM1")

    # KB8: takeoff[0] mismatch between combined_links and packed BNA refused
    shifted = [dict(c) for c in combined]
    shifted[0] = dict(kind=6, takeoff=[[5.0, 0.0, 0.0], [5.0, 0.0, 0.0]])
    expect_fail(lambda: build_bnm1_for_bna(bna_ok, shifted, typed_dropped={}), "takeoff mismatch")

    if fails:
        print("bnm1 selftest FAIL:")
        for f in fails:
            print("  -", f)
        return 1
    print("bnm1 selftest PASS: roundtrip KG + 8 fail-closed KB checks (typed_dropped, header/table FNV, bake/count binding, zero normal, wrong kind, missing kCatch, takeoff shift) OK")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--verify", nargs=2, metavar=("BNM1", "BNA"))
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    if a.verify:
        dec = read_bnm1(Path(a.verify[0]).read_bytes(), bna_bytes=Path(a.verify[1]).read_bytes())
        print(f"BNM1 PASS: v{dec['version']} bake={dec['bna_bake_sha256'][:16]} links={dec['bna_link_count']} rows={dec['row_count']}")
        sys.exit(0)
    ap.error("Provide --selftest or --verify BNM1 BNA")


if __name__ == "__main__":
    main()
