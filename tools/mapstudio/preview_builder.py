"""Shared live 3D/2D preview payload builder for BWR Map Studio (IW5 + T4 + future titles).

Extracted from gui/api.py so both CLI/bakers and the desktop GUI share one
canonical parser for .bna/.bnm1/.btz/.btc1/.bsk1/.bvo1 (+ optional T4 .bvt1
tank corridors and .bna v4 2-bit water-depth tiers).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

from games import GameProfile, get_game

_FOLIAGE_KIND_NAMES: dict[int, str] = {
    0: "opaque_blinds",
    1: "dense_hedge",
    2: "semi_opaque_foliage",
}


def classify_link_name(
    kind: int,
    start: list[float] | tuple[float, ...],
    end: list[float] | tuple[float, ...],
    bnm_meta_flags: int = 0,
    move_kind: str = "",
) -> str:
    if kind == 1:
        return "Drop"
    if kind == 2:
        return "Glass"
    if kind == 3:
        return "Mantle"
    if kind == 4:
        return "LadderUp" if float(end[2]) > float(start[2]) else "LadderDown"
    if kind == 5:
        return "LadderCatch"
    if bnm_meta_flags & 0x02:  # bnm1.FLAG_LADDER_CATCH
        return "LadderCatch"
    if bnm_meta_flags & 0x01:  # bnm1.FLAG_TARGET_CONVERGENT
        return "NarrowJump"
    mk = (move_kind or "").lower()
    if "narrow" in mk:
        return "NarrowJump"
    if "catch" in mk:
        return "LadderCatch"
    return "WideJump"


def _load_bvt1_preview(bvt1_path: Path) -> dict[str, Any] | None:
    """Decode optional WaW .bvt1 tank corridor graph into compact 3D/2D preview nodes + edges."""
    try:
        import bake_tank

        raw = bake_tank.read_bvt1(bvt1_path.read_bytes())
    except Exception:
        return None
    nodes_raw = raw.get("nodes") or ()
    edges_raw = raw.get("edges") or ()
    if not nodes_raw:
        return None

    nodes_out: list[dict[str, Any]] = []
    seen_e: set[tuple[int, int]] = set()
    edges_out: list[list[int]] = []
    n_nodes = len(nodes_raw)
    n_edges_raw = len(edges_raw)
    for i, nd in enumerate(nodes_raw):
        if isinstance(nd, dict):
            pos = nd.get("pos")
            if pos is not None and len(pos) >= 3:
                x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
            else:
                x, y, z = float(nd["x"]), float(nd["y"]), float(nd["z"])
            fl = int(nd.get("flags", 0))
            kind = int(nd.get("kind", 1))
            btz_z = int(nd.get("btz_zone", 255))
            es = int(nd.get("edge_start", 0))
            ec = int(nd.get("edge_count", 0))
        else:
            pos = getattr(nd, "pos", None)
            if pos is not None and len(pos) >= 3:
                x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
            else:
                x, y, z = float(nd.x), float(nd.y), float(nd.z)
            fl = int(getattr(nd, "flags", 0))
            kind = int(getattr(nd, "kind", 1))
            btz_z = int(getattr(nd, "btz_zone", 255))
            es = int(getattr(nd, "edge_start", 0))
            ec = int(getattr(nd, "edge_count", 0))
        nodes_out.append({
            "id": i,
            "pos": [round(x, 1), round(y, 1), round(z, 1)],
            "kind": kind,
            "flags": fl,
            "zone_id": -1 if btz_z == 255 else btz_z,
        })
        if ec > 0 and 0 <= es and es + ec <= n_edges_raw:
            for j in range(es, es + ec):
                ed = edges_raw[j]
                v = int(ed["to_node"]) if isinstance(ed, dict) else int(getattr(ed, "to_node", -1))
                if 0 <= v < n_nodes and v != i:
                    pair = (i, v) if i < v else (v, i)
                    if pair not in seen_e:
                        seen_e.add(pair)
                        edges_out.append([pair[0], pair[1]])

    step_u = float(raw.get("cell_size", 32.0))
    return {
        "step_u": round(step_u, 1),
        "node_count": n_nodes,
        "edge_count": len(edges_out),
        "nodes": nodes_out,
        "edges": edges_out,
    }


def build_live_preview_from_dir(
    mapname: str,
    nav_dir: Path,
    *,
    source: str,
    read_only: bool,
    profile: GameProfile | None = None,
    base_preview_2d: dict[str, Any] | None = None,
    disabled_links: set[int] | None = None,
) -> tuple[dict[str, Any], dict[str, bool]]:
    """Parse live .bna/.bnm1/.btz/.btc1/.bsk1/.bvo1 (+ optional .bvt1) into 3D/2D preview payload."""
    import bake_btc1
    import bake_sky
    import bnm1
    import btz as btz_mod
    import extract_bvo1

    prof = profile if profile is not None else get_game("iw5").profile
    nav_dir = Path(nav_dir)

    bna_p = prof.resolve_file_for_ext(nav_dir, mapname, ".bna")
    if bna_p is None:
        raise FileNotFoundError(f"Missing .bna for {mapname} in {nav_dir}")
    bnm1_p = prof.resolve_file_for_ext(nav_dir, mapname, ".bnm1")
    btz_p = prof.resolve_file_for_ext(nav_dir, mapname, ".btz")
    btc1_p = prof.resolve_file_for_ext(nav_dir, mapname, ".btc1")
    bsk1_p = prof.resolve_file_for_ext(nav_dir, mapname, ".bsk1")
    bvo1_p = prof.resolve_file_for_ext(nav_dir, mapname, ".bvo1")
    bvt1_p = prof.resolve_file_for_ext(nav_dir, mapname, ".bvt1") if prof.supports_tank_corridors else None

    bna_bytes = bna_p.read_bytes()
    bna_parsed = bake_btc1.load_bna(bna_p)
    areas_raw = bna_parsed["areas"]
    n_areas = len(areas_raw)

    # Optional sidecars (fail-soft individually so partial dirs still render cleanly)
    bnm_flags_by_link: dict[int, int] = {}
    if bnm1_p is not None and bnm1_p.is_file():
        try:
            bnm_info = bnm1.read_bnm1(bnm1_p.read_bytes(), bna_bytes)
            for row in bnm_info.get("rows") or ():
                bnm_flags_by_link[int(row["link_idx"])] = int(row.get("meta_flags", 0))
        except Exception:
            pass

    btz_info: dict[str, Any] | None = None
    if btz_p is not None and btz_p.is_file():
        try:
            btz_info = btz_mod.read_btz(btz_p.read_bytes())
        except Exception:
            btz_info = None

    btc1_info: dict[str, Any] | None = None
    if btc1_p is not None and btc1_p.is_file():
        try:
            btc1_info = bake_btc1.read_btc1_v2(btc1_p)
        except Exception:
            btc1_info = None

    bsk1_info: dict[str, Any] | None = None
    if bsk1_p is not None and bsk1_p.is_file():
        try:
            bsk1_info = bake_sky.read_bsk1(bsk1_p)
        except Exception:
            bsk1_info = None

    bvo_obbs: list[dict[str, Any]] = []
    if bvo1_p is not None and bvo1_p.is_file():
        try:
            _hdr, bvo_obbs = extract_bvo1.unpack_bvo1(bvo1_p.read_bytes())
        except Exception:
            bvo_obbs = []

    tanks_info: dict[str, Any] | None = None
    if bvt1_p is not None and bvt1_p.is_file():
        tanks_info = _load_bvt1_preview(bvt1_p)

    area_to_zone: list[int] = list(btz_info.get("area_to_zone") or ()) if btz_info else []
    sky_area_domes: list[int] = list(bsk1_info.get("area_domes") or ()) if bsk1_info else []
    sky_domes: list[dict[str, Any]] = list(bsk1_info.get("domes") or ()) if bsk1_info else []

    areas_out: list[dict[str, Any]] = []
    water_areas_count = 0
    xmin = float("inf")
    xmax = float("-inf")
    ymin = float("inf")
    ymax = float("-inf")
    zmin = float("inf")
    zmax = float("-inf")

    cx_arr = np.zeros(n_areas, dtype=np.float32)
    cy_arr = np.zeros(n_areas, dtype=np.float32)
    cz_arr = np.zeros(n_areas, dtype=np.float32)
    x0_arr = np.zeros(n_areas, dtype=np.float32)
    x1_arr = np.zeros(n_areas, dtype=np.float32)
    y0_arr = np.zeros(n_areas, dtype=np.float32)
    y1_arr = np.zeros(n_areas, dtype=np.float32)

    for i, a in enumerate(areas_raw):
        pts = a["pts"]
        px0 = float(pts[:, 0].min())
        px1 = float(pts[:, 0].max())
        py0 = float(pts[:, 1].min())
        py1 = float(pts[:, 1].max())
        cx = float(pts[:, 0].mean())
        cy = float(pts[:, 1].mean())
        cz = float(a["z"])
        ax, ay, b_off, _err = a["plane"]
        use_plane = abs(ax) <= 1.5 and abs(ay) <= 1.5

        poly_2d: list[list[float]] = []
        poly_3d: list[list[float]] = []
        az_min = cz
        az_max = cz
        first_v = True
        for p in pts:
            vx = float(p[0])
            vy = float(p[1])
            vz = (ax * vx + ay * vy + b_off) if use_plane else cz
            if not math.isfinite(vz) or abs(vz - cz) > 256.0:
                vz = cz
            rx = round(vx, 1)
            ry = round(vy, 1)
            rz = round(vz, 1)
            poly_2d.append([rx, ry])
            poly_3d.append([rx, ry, rz])
            if first_v:
                az_min = vz
                az_max = vz
                first_v = False
            else:
                if vz < az_min:
                    az_min = vz
                if vz > az_max:
                    az_max = vz

        if px0 < xmin:
            xmin = px0
        if px1 > xmax:
            xmax = px1
        if py0 < ymin:
            ymin = py0
        if py1 > ymax:
            ymax = py1
        if az_min < zmin:
            zmin = az_min
        if az_max > zmax:
            zmax = az_max

        cx_arr[i] = cx
        cy_arr[i] = cy
        cz_arr[i] = cz
        x0_arr[i] = px0
        x1_arr[i] = px1
        y0_arr[i] = py0
        y1_arr[i] = py1

        zid = -1
        if i < len(area_to_zone):
            zv = int(area_to_zone[i])
            if zv != btz_mod.NO_ZONE and zv >= 0:
                zid = zv

        sky_vis = -1.0
        has_roof = False
        if i < len(sky_area_domes):
            di = int(sky_area_domes[i])
            if 0 <= di < len(sky_domes):
                dm = sky_domes[di]
                sky_vis = round(float(dm.get("clear_sight_pct", 0)) / 255.0, 3)
                has_roof = bool(int(dm.get("flags", 0)) & 1)

        a_flags = int(a.get("flags", 0))
        # .bna v4 bits 3-4: 2-bit water-depth tier (0=dry, 1=ankle, 2=knee/waist, 3=chest)
        water_tier = (a_flags >> 3) & 0x3 if prof.supports_water_tiers else 0
        if water_tier > 0:
            water_areas_count += 1

        areas_out.append({
            "id": i,
            "z": round(cz, 1),
            "z_min": round(az_min, 1),
            "z_max": round(az_max, 1),
            "c": [round(cx, 1), round(cy, 1)],
            "center": [round(cx, 1), round(cy, 1), round(cz, 1)],
            "poly": poly_2d,
            "poly_3d": poly_3d,
            "stance": int(a.get("stance", 0)),
            "flags": a_flags,
            "water_tier": int(water_tier),
            "zone_id": zid,
            "sky_vis": sky_vis,
            "roof": has_roof,
        })

    if not areas_out:
        xmin = xmax = ymin = ymax = zmin = zmax = 0.0

    bounds = {
        "xmin": round(xmin, 1),
        "xmax": round(xmax, 1),
        "ymin": round(ymin, 1),
        "ymax": round(ymax, 1),
        "zmin": round(zmin, 1),
        "zmax": round(zmax, 1),
    }
    n_slices = max(1, min(16, int(math.ceil((zmax - zmin) / 96.0)) + 1))
    z_slices = (
        [round(zmin + (zmax - zmin) * (k / max(1, n_slices - 1)), 1) for k in range(n_slices)]
        if n_slices > 1
        else [round(zmin, 1)]
    )

    bna_portals = bna_parsed.get("portals") or ()
    directed_pairs: set[tuple[int, int]] = {
        (int(pr["from_area"]), int(pr["to_area"])) for pr in bna_portals
    }
    portals_out: list[dict[str, Any]] = []
    seen_pairs: set[tuple[int, int]] = set()
    for pr in bna_portals:
        ai = int(pr["from_area"])
        bi = int(pr["to_area"])
        pair = (ai, bi) if ai <= bi else (bi, ai)
        if pair in seen_pairs:
            continue
        seen_pairs.add(pair)
        p0 = pr["p"]
        p1 = pr["q"]
        portals_out.append({
            "id": len(portals_out),
            "a": ai,
            "b": bi,
            "p0": [round(float(p0[0]), 1), round(float(p0[1]), 1), round(float(p0[2]), 1)],
            "p1": [round(float(p1[0]), 1), round(float(p1[1]), 1), round(float(p1[2]), 1)],
            "one_way": (bi, ai) not in directed_pairs,
        })

    def _nearest_area(px: float, py: float, pz: float) -> int:
        if n_areas == 0:
            return -1
        dx = np.maximum(0.0, np.maximum(x0_arr - px, px - x1_arr))
        dy = np.maximum(0.0, np.maximum(y0_arr - py, py - y1_arr))
        score = np.hypot(dx, dy) + np.abs(cz_arr - pz) * 0.5 + np.hypot(cx_arr - px, cy_arr - py) * 0.001
        return int(np.argmin(score))

    dis_set = disabled_links or set()
    links_out: list[dict[str, Any]] = []
    if (not read_only) and base_preview_2d and isinstance(base_preview_2d.get("links"), list):
        active_cursor = 0
        bna_links = bna_parsed.get("links") or ()
        for raw_lk in base_preview_2d["links"]:
            lid = int(raw_lk["id"])
            is_dis = (lid in dis_set) or bool(raw_lk.get("disabled"))
            kind = int(raw_lk.get("kind", 0))
            src = [round(float(v), 1) for v in (raw_lk.get("src") or raw_lk.get("start") or (0.0, 0.0, 0.0))]
            dst = [round(float(v), 1) for v in (raw_lk.get("dst") or raw_lk.get("end") or (0.0, 0.0, 0.0))]
            meta_fl = 0
            fa = -1
            ta = -1
            if not is_dis and active_cursor < len(bna_links):
                blk = bna_links[active_cursor]
                meta_fl = bnm_flags_by_link.get(active_cursor, 0)
                f_list = blk.get("from_areas") or ()
                t_list = blk.get("to_areas") or ()
                fa = int(f_list[0]) if f_list else _nearest_area(*src)
                ta = int(t_list[0]) if t_list else _nearest_area(*dst)
                active_cursor += 1
            else:
                fa = _nearest_area(*src)
                ta = _nearest_area(*dst)
            kname = classify_link_name(kind, src, dst, meta_fl, str(raw_lk.get("move_kind", "")))
            links_out.append({
                "id": lid,
                "kind": kind,
                "kind_name": kname,
                "move_kind": str(raw_lk.get("move_kind") or kname.lower()),
                "src": src,
                "dst": dst,
                "start": src,
                "end": dst,
                "from_area": fa,
                "to_area": ta,
                "disabled": is_dis,
            })
    else:
        for idx, lk in enumerate(bna_parsed.get("links") or ()):
            kind = int(lk.get("kind", 0))
            src = [round(float(v), 1) for v in lk["take_mid"]]
            dst = [round(float(v), 1) for v in lk["land_mid"]]
            meta_fl = bnm_flags_by_link.get(idx, 0)
            kname = classify_link_name(kind, src, dst, meta_fl)
            f_list = lk.get("from_areas") or ()
            t_list = lk.get("to_areas") or ()
            fa = int(f_list[0]) if f_list else _nearest_area(*src)
            ta = int(t_list[0]) if t_list else _nearest_area(*dst)
            links_out.append({
                "id": idx,
                "kind": kind,
                "kind_name": kname,
                "move_kind": kname.lower(),
                "src": src,
                "dst": dst,
                "start": src,
                "end": dst,
                "from_area": fa,
                "to_area": ta,
                "disabled": (not read_only) and (idx in dis_set),
            })

    zones_out: list[dict[str, Any]] = []
    if btz_info:
        for zi, z in enumerate(btz_info.get("zones") or ()):
            zones_out.append({
                "id": zi,
                "center": [round(float(v), 1) for v in z["center"]],
                "bounds_min": [round(float(v), 1) for v in z.get("bounds_min", z["center"])],
                "bounds_max": [round(float(v), 1) for v in z.get("bounds_max", z["center"])],
                "flags": int(z.get("flags", 0)),
                "area_count": int(z.get("area_count", 0)),
                "sky_exposure": round(float(z.get("sky_exposure", 0.0)), 3),
                "chokiness": round(float(z.get("chokiness", 0.0)), 3),
            })

    vantages_out: list[dict[str, Any]] = []
    if btc1_info:
        for vi, vt in enumerate(btc1_info.get("vantages") or ()):
            sp = vt["stand_pos"]
            ap = vt["window_aim_pos"]
            dx = float(ap[0]) - float(sp[0])
            dy = float(ap[1]) - float(sp[1])
            dz = float(ap[2]) - float(sp[2])
            dn = math.sqrt(dx * dx + dy * dy + dz * dz) or 1.0
            vantages_out.append({
                "id": vi,
                "pos": [round(float(sp[0]), 1), round(float(sp[1]), 1), round(float(sp[2]), 1)],
                "aim": [round(float(ap[0]), 1), round(float(ap[1]), 1), round(float(ap[2]), 1)],
                "dir": [round(dx / dn, 3), round(dy / dn, 3), round(dz / dn, 3)],
                "score": int(vt.get("pie_score_u8", 0)),
                "area_id": _nearest_area(float(sp[0]), float(sp[1]), float(sp[2])),
                "zone_id": int(vt.get("zone_id", -1)),
                "flags": int(vt.get("flags", 0)),
                "drop_height": round(float(vt.get("drop_height_u", 0.0)), 1),
                "target_count": len(vt.get("targets") or ()),
            })

    foliage_out: list[dict[str, Any]] = []
    for oi, obb in enumerate(bvo_obbs):
        kf = int(obb.get("kind_flags", 0))
        kind = kf & 0xFF
        is_smodel = bool(kf & 0x100)
        axis = obb.get("axis") or ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        a0 = axis[0]
        yaw = round(math.atan2(float(a0[1]), float(a0[0])), 4)
        foliage_out.append({
            "id": oi,
            "center": [round(float(v), 1) for v in obb["center"]],
            "half": [round(float(v), 1) for v in obb["half"]],
            "axis": [[round(float(x), 4) for x in row] for row in axis],
            "yaw": yaw,
            "kind": kind,
            "kind_name": _FOLIAGE_KIND_NAMES.get(kind, f"kind_{kind}"),
            "is_smodel": is_smodel,
        })

    spawns_out = list(base_preview_2d.get("spawns") or ()) if base_preview_2d else []

    preview = {
        "schema": "bwr-preview-3d-v2",
        "game": prof.game_id,
        "map": mapname,
        "source": source,
        "read_only": read_only,
        "bounds": bounds,
        "z_slices": z_slices,
        "areas": areas_out,
        "portals": portals_out,
        "links": links_out,
        "zones": zones_out,
        "vantages": vantages_out,
        "foliage": foliage_out,
        "spawns": spawns_out,
        "tanks": tanks_info,
        "overlay_counts": {
            "areas": len(areas_out),
            "portals": len(portals_out),
            "links": len(links_out),
            "zones": len(zones_out),
            "vantages": len(vantages_out),
            "foliage": len(foliage_out),
            "sky_domes": len(sky_domes),
            "water_areas": water_areas_count,
            "tank_nodes": int(tanks_info["node_count"]) if tanks_info else 0,
        },
    }
    flags = {
        "has_zones": bool(zones_out),
        "has_vantages": bool(vantages_out),
        "has_foliage": bool(foliage_out),
        "has_sky": bool(sky_domes),
        "has_water": water_areas_count > 0,
        "has_tanks": tanks_info is not None,
    }
    return preview, flags
