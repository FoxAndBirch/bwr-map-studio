"""Offline Override Repack Engine for BWR Map Studio (Pass 2 R4 Frozen-Area Contract).

Reads repack_cache.npz + botnav_overrides.json and repacks all 6 shipping files
completely offline (ZERO nhost.exe calls, ZERO s1host.exe calls, ZERO server runs,
ZERO unicorn imports):

  1. disabled_links (~1-2 s offline):
     - Filters LINK4/MEMBER rows directly on top of the frozen BNA1 v4 AREA/VERT/
       PORTAL/CELL tables -> bit-for-bit INVARIANT area_count, portal_count,
       area_id, portal_id, and areas_fnv!
     - Rebuilds <map>.bnm1 bound to the updated .bna.
     - Recomputes .btz exits, walk_time[Z*Z], and chokiness from cached zones.
     - Re-stamps <map>.btc1 v2 and <map>.bsk1 v1 headers with the new bna_bake_sha256,
       btz_header_fnv, and btz_payload_fnv.
  2. extra_foliage_keywords (~3-6 s offline):
     - Re-runs extract_bvo1 on <map>.ff with the extra foliage substrings -> <map>.bvo1.
     - Re-intersects the new OBBs against repack_cache.npz's cached visibility ray
       base qualities (0 nhost traces!) -> rebuilds <map>.btz + re-stamps .btc1/.bsk1.
  3. extra_seed_points:
     - Detects new seeds not present when repack_cache.npz was built and sets
       requires_floor_rebake = True clearly for the CLI/GUI.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import struct
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path[:0] = [
    str(HERE),
    str(REPO / "tools"),
    str(REPO / "tools" / "enginehost"),
    str(REPO / "tools" / "plugin"),
    str(REPO / "tools" / "navbake"),
    str(REPO / "tools" / "navbake" / "poly"),
]


def filter_bna_v4_links(
    base_bna_bytes: bytes,
    kept_src_links: list[dict[str, Any]],
    disabled_links: set[int],
) -> tuple[bytes, list[dict[str, Any]]]:
    """Filter LINK4 rows on frozen BNA1 v4 AREA/VERT/PORTAL/CELL tables (100% invariant area/portal IDs)."""
    import areafile

    h = areafile.HEADER.unpack_from(base_bna_bytes, 0)
    if h[0] != b"BNA1" or h[1] != 4:
        raise ValueError(f"Expected BNA1 v4, got magic={h[0]!r} ver={h[1]}")
    counts = h[7:13]  # areas, verts, portals, links, members, cells
    sizes = (
        areafile.AREA.size,
        areafile.VERT.size,
        areafile.PORTAL.size,
        areafile.LINK4.size,
        areafile.MEMBER.size,
        areafile.CELL.size,
    )
    pos = areafile.HEADER.size + 4
    tabs: list[bytes] = []
    for cnt, sz in zip(counts, sizes):
        tabs.append(base_bna_bytes[pos : pos + cnt * sz])
        pos += cnt * sz

    n_links = counts[3]
    if len(kept_src_links) != n_links:
        raise ValueError(f"kept_src_links ({len(kept_src_links)}) != base BNA link_count ({n_links})")

    M = [areafile.MEMBER.unpack_from(tabs[4], i * areafile.MEMBER.size) for i in range(counts[4])]
    new_links_packed: list[bytes] = []
    new_members: list[tuple[int, int]] = []
    active_src_links: list[dict[str, Any]] = []

    for i in range(n_links):
        if i in disabled_links:
            continue
        L = list(areafile.LINK4.unpack_from(tabs[3], i * areafile.LINK4.size))
        old_first = int(L[25])
        old_count = int(L[26])
        new_first = len(new_members)
        new_members.extend(M[old_first : old_first + old_count])
        L[25] = new_first
        L[26] = old_count
        new_links_packed.append(areafile.LINK4.pack(*L))
        active_src_links.append(kept_src_links[i])

    new_links_b = b"".join(new_links_packed)
    new_members_b = b"".join(areafile.MEMBER.pack(*m) for m in new_members)
    new_tables = [tabs[0], tabs[1], tabs[2], new_links_b, new_members_b, tabs[5]]

    dis_key = ",".join(str(x) for x in sorted(disabled_links)).encode("ascii")
    new_bake_id = (
        h[3]
        if not disabled_links
        else hashlib.sha256(h[3] + b"|overrides|" + dis_key).digest()
    )
    head = areafile.HEADER.pack(
        b"BNA1",
        4,
        h[2],
        new_bake_id,
        h[4],
        h[5],
        h[6],
        counts[0],
        counts[1],
        counts[2],
        len(new_links_packed),
        len(new_members),
        counts[5],
        *(areafile.fnv1a(t) for t in new_tables),
    )
    out = head + struct.pack("<I", areafile.fnv1a(head)) + b"".join(new_tables)
    return out, active_src_links


def restamp_btc1_header(
    btc1_bytes: bytes,
    *,
    bna_bake_sha256: bytes,
    btz_header_fnv: int,
    btz_payload_fnv: int,
) -> bytes:
    """Re-stamp BTC1 v2 header binding fields without touching the precomputed tactical payload."""
    import bake_btc1

    if len(btc1_bytes) < bake_btc1.BTC1_HEADER_SIZE:
        raise ValueError("BTC1 shorter than header")
    fields = list(struct.unpack_from(bake_btc1.BTC1_HEADER_FMT, btc1_bytes, 0))
    fields[4] = bytes(bna_bake_sha256)
    fields[12] = int(btz_header_fnv) & 0xFFFFFFFF
    fields[13] = int(btz_payload_fnv) & 0xFFFFFFFF
    new_hdr = struct.pack(bake_btc1.BTC1_HEADER_FMT, *fields)
    return new_hdr + btc1_bytes[bake_btc1.BTC1_HEADER_SIZE :]


def restamp_bsk1_header(
    bsk1_bytes: bytes,
    *,
    bna_bake_sha256: bytes,
    btz_header_fnv: int,
    btz_payload_fnv: int,
) -> bytes:
    """Re-stamp BSK1 v1 header binding fields without touching the precomputed sky dome payload."""
    import bake_sky

    if len(bsk1_bytes) < bake_sky.BSK1_HEADER_SIZE:
        raise ValueError("BSK1 shorter than header")
    fields = list(struct.unpack_from(bake_sky.BSK1_HEADER_FMT, bsk1_bytes, 0))
    fields[4] = bytes(bna_bake_sha256)
    fields[9] = int(btz_header_fnv) & 0xFFFFFFFF
    fields[10] = int(btz_payload_fnv) & 0xFFFFFFFF
    new_hdr = struct.pack(bake_sky.BSK1_HEADER_FMT, *fields)
    return new_hdr + bsk1_bytes[bake_sky.BSK1_HEADER_SIZE :]


def repack_from_overrides(
    out_dir: Path,
    overrides_path: Path,
    *,
    ff_path: Path | None = None,
    game_id: str | None = None,
    plut_dir: Path | None = None,
    game_dir: Path | None = None,
) -> dict[str, Any]:
    """Apply botnav_overrides.json completely offline using repack_cache.npz (0 nhost, 0 server).

    Routes foliage keyword repacking through GameBakerAdapter.repack_bvo1_with_keywords() so
    MW3 (IW5) and WaW (T4) use their own native fastfile extractors (T4 never touches iw5ff),
    preserves .bna v4 water-tier bits & .btc1 v2 hazards, and validates optional .bvt1 sidecars.
    """
    import bake_btz
    import bnm1
    import btz as btz_mod
    import games as games_mod
    import pipeline

    t0 = time.perf_counter()
    out_dir = Path(out_dir).resolve()
    ov_path = Path(overrides_path).resolve()
    cache_p = out_dir / "repack_cache.npz"
    if not cache_p.is_file():
        raise FileNotFoundError(f"Missing repack_cache.npz in {out_dir}")

    ov = json.loads(ov_path.read_text(encoding="utf-8"))
    disabled_links = {int(i) for i in (ov.get("disabled_links") or ())}
    extra_foliage = [str(k).strip() for k in (ov.get("extra_foliage_keywords") or ()) if str(k).strip()]
    extra_seeds = [[float(v) for v in p] for p in (ov.get("extra_seed_points") or ())]

    with np.load(cache_p, allow_pickle=False) as z:
        meta = json.loads(z["meta_json"].tobytes().decode("utf-8"))
        base_bna_bytes = z["base_bna_raw"].tobytes()
        vis_base_q = z["vis_base_q"].copy()
    mapname = str(meta["map"])
    eff_game = games_mod.normalize_game_id(game_id or meta.get("game") or "iw5")
    adapter = games_mod.get_game(eff_game)
    prof = adapter.profile
    kept_links = meta["kept_links"]
    auto_disabled = {int(i) for i in (meta.get("auto_disabled_links") or ())}
    eff_disabled = disabled_links | auto_disabled

    # Check if extra_seed_points require a full floor rebake
    applied_seeds = meta.get("applied_extra_seeds") or []
    requires_floor_rebake = extra_seeds != applied_seeds and len(extra_seeds) > 0

    bna_p = out_dir / prof.file_name_for_ext(mapname, ".bna")
    bnm1_p = out_dir / prof.file_name_for_ext(mapname, ".bnm1")
    bvo1_p = out_dir / prof.file_name_for_ext(mapname, ".bvo1")
    btz_p = out_dir / prof.file_name_for_ext(mapname, ".btz")
    btc1_p = out_dir / prof.file_name_for_ext(mapname, ".btc1")
    bsk1_p = out_dir / prof.file_name_for_ext(mapname, ".bsk1")

    # 1. Repack .bna v4 on frozen areas/portals/cells (preserves v4 water-tier bits!) + .bnm1
    t_bna0 = time.perf_counter()
    new_bna_bytes, active_links = filter_bna_v4_links(base_bna_bytes, kept_links, eff_disabled)
    bna_p.write_bytes(new_bna_bytes)

    new_bnm1_bytes, _ = bnm1.build_bnm1_for_bna(new_bna_bytes, active_links)
    bnm1_p.write_bytes(new_bnm1_bytes)
    t_bna = time.perf_counter() - t_bna0

    # 2. If extra_foliage_keywords provided (or .bvo1 missing), rebuild .bvo1 via game adapter + re-fold cached rays!
    t_bvo0 = time.perf_counter()
    rebuilt_bvo1 = False
    if extra_foliage or not bvo1_p.is_file():
        meta_ff = Path(meta["ff_path"]) if meta.get("ff_path") else None
        eff_ff = Path(ff_path).resolve() if ff_path is not None else meta_ff
        bvo1_bytes, _bvo1_meta = adapter.repack_bvo1_with_keywords(
            mapname,
            out_dir,
            extra_foliage,
            ff_path=eff_ff,
            bna_path=bna_p,
            plut_dir=plut_dir,
            game_dir=game_dir,
        )
        bvo1_p.write_bytes(bvo1_bytes)
        obbs = btz_mod.read_bvo1_bytes(bvo1_bytes, expected_map=mapname)["obbs"]
        rebuilt_bvo1 = True
    else:
        obbs = btz_mod.read_bvo1_bytes(bvo1_p.read_bytes(), expected_map=mapname)["obbs"]
    t_bvo1 = time.perf_counter() - t_bvo0

    # 3. Rebuild .btz exits, walk_time, chokiness (and threat_vis/clear_frac if .bvo1 changed)
    t_btz0 = time.perf_counter()
    bna = bake_btz.parse_bna_v4_full(bna_p)
    zones = meta["zones"]
    Z = len(zones)
    area_to_zone = meta["area_to_zone"]
    zone_all_areas = meta["zone_all_areas"]
    zone_centers = [tuple(c) for c in meta["zone_centers"]]
    z_bmin = [tuple(c) for c in meta["z_bmin"]]
    z_bmax = [tuple(c) for c in meta["z_bmax"]]
    raw_roof = meta["raw_roof"]
    samples = [[tuple(pt) for pt in s] for s in meta["samples"]]
    cut_edge_flags = {(int(a), int(b)): int(fl) for a, b, fl in meta["cut_edge_flags"]}
    hazard_aabbs = meta["hazard_aabbs"]

    wall_segs, wall_grid = bake_btz._find_true_walls(bna)
    exits, walk_time = bake_btz._build_exits_and_walk_time(
        zones, area_to_zone, zone_centers, bna, cut_edge_flags, wall_segs, wall_grid
    )
    chokiness = bake_btz._brandes_chokiness(Z, exits)

    if rebuilt_bvo1:
        # Cached ray replay: 0 nhost calls! Fold new OBBs straight onto vis_base_q!
        def cached_vis_fn(starts: np.ndarray, ends: np.ndarray) -> np.ndarray:
            if len(starts) != len(vis_base_q):
                raise RuntimeError(
                    f"repack_cache vis_base_q len ({len(vis_base_q)}) != dual_vis ray count ({len(starts)})"
                )
            return vis_base_q

        threat_vis, clear_frac, _n_rays = bake_btz._compute_dual_visibility(
            Z, samples, z_bmin, z_bmax, cached_vis_fn, obbs
        )
    else:
        threat_vis = meta["threat_vis"]
        clear_frac = meta["clear_frac"]

    new_btz_bytes = pipeline._assemble_btz_bytes(
        bna=bna,
        zones=zones,
        zone_all_areas=zone_all_areas,
        area_to_zone=area_to_zone,
        zone_centers=zone_centers,
        z_bmin=z_bmin,
        z_bmax=z_bmax,
        raw_roof=raw_roof,
        wall_segs=wall_segs,
        wall_grid=wall_grid,
        exits=exits,
        walk_time=walk_time,
        chokiness=chokiness,
        threat_vis=threat_vis,
        clear_frac=clear_frac,
        obbs=obbs,
        has_bvo1=bool(meta.get("has_bvo1", True)),
        hazard_aabbs=hazard_aabbs,
    )
    verified_btz = btz_mod.read_btz(new_btz_bytes, expected_map=mapname, bna_binding=bna["binding"])
    btz_p.write_bytes(new_btz_bytes)
    new_btz_hdr_fnv = struct.unpack_from("<I", new_btz_bytes, 136)[0]
    new_btz_pay_fnv = int(verified_btz["payload_fnv"])
    t_btz = time.perf_counter() - t_btz0

    # 4. Re-stamp .btc1 v2 and .bsk1 v1 headers (< 10 ms)
    t_st0 = time.perf_counter()
    new_bna_sha = bytes(bna["binding"]["bna_bake_sha256"])
    if btc1_p.is_file():
        btc1_p.write_bytes(
            restamp_btc1_header(
                btc1_p.read_bytes(),
                bna_bake_sha256=new_bna_sha,
                btz_header_fnv=new_btz_hdr_fnv,
                btz_payload_fnv=new_btz_pay_fnv,
            )
        )
    if bsk1_p.is_file():
        bsk1_p.write_bytes(
            restamp_bsk1_header(
                bsk1_p.read_bytes(),
                bna_bake_sha256=new_bna_sha,
                btz_header_fnv=new_btz_hdr_fnv,
                btz_payload_fnv=new_btz_pay_fnv,
            )
        )
    t_stamp = time.perf_counter() - t_st0

    # 4b. Preserve & re-validate optional .bvt1 tank corridor sidecar (T4 tank maps)
    bvt1_preserved = False
    if prof.supports_tank_corridors:
        bvt1_p = prof.resolve_file_for_ext(out_dir, mapname, ".bvt1")
        if bvt1_p is not None and bvt1_p.is_file():
            import bake_tank

            bake_tank.read_bvt1(bvt1_p.read_bytes())
            bvt1_preserved = True

    # 5. Refresh preview_2d.json and readiness.json disabled flags
    prev_p = out_dir / "preview_2d.json"
    if prev_p.is_file():
        prev = json.loads(prev_p.read_text(encoding="utf-8"))
        for lk in prev.get("links", []):
            lk["disabled"] = int(lk["id"]) in eff_disabled
        prev_p.write_text(json.dumps(prev, separators=(",", ":")), encoding="utf-8")
    rdy_p = out_dir / "readiness.json"
    if rdy_p.is_file():
        rdy = json.loads(rdy_p.read_text(encoding="utf-8"))
        rdy.setdefault("counts", {})["links_active"] = len(active_links)
        rdy["requires_floor_rebake"] = requires_floor_rebake
        rdy_p.write_text(json.dumps(rdy, indent=2), encoding="utf-8")

    total_s = time.perf_counter() - t0
    import areafile
    hdr_bna = areafile.HEADER.unpack_from(new_bna_bytes, 0)
    return {
        "map": mapname,
        "game": eff_game,
        "requires_floor_rebake": requires_floor_rebake,
        "rebuilt_bvo1": rebuilt_bvo1,
        "bvt1_preserved": bvt1_preserved,
        "obbs_count": len(obbs),
        "area_count": int(hdr_bna[7]),
        "portal_count": int(hdr_bna[9]),
        "areas_fnv": f"{bna['binding']['bna_areas_fnv']:08x}",
        "links_total": len(kept_links),
        "links_active": len(active_links),
        "disabled_links": sorted(eff_disabled),
        "auto_disabled_links": sorted(auto_disabled),
        "btz_exits": len(exits),
        "timings_s": {
            "bna_bnm1": round(t_bna, 3),
            "bvo1": round(t_bvo1, 3),
            "btz": round(t_btz, 3),
            "restamp": round(t_stamp, 3),
            "total_s": round(total_s, 3),
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dir", required=True, type=Path, help="Map output directory containing repack_cache.npz")
    ap.add_argument("--overrides", required=True, type=Path, help="Path to botnav_overrides.json")
    ap.add_argument("--ff", type=Path, default=None, help="Optional explicit <map>.ff path")
    ap.add_argument("--game", default=None, help="Game id (iw5 or t4; defaults to cache metadata)")
    args = ap.parse_args()
    res = repack_from_overrides(args.dir, args.overrides, ff_path=args.ff, game_id=args.game)
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
