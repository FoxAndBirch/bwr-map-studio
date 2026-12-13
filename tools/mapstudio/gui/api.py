"""Backend js_api controller for BWR Map Studio Desktop GUI.

Pure Python controller exposed directly to the local HTML5 canvas UI via
pywebview js_api (zero HTTP server, zero FastAPI/Uvicorn, zero 3D engine).
Reuses tools/mapstudio/{capture.py, cli.py, overrides.py} read-only.
"""

from __future__ import annotations

import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import threading
import time
import zipfile
from pathlib import Path
from typing import Any

import numpy as np

GUI_DIR = Path(__file__).resolve().parent
MAPSTUDIO_DIR = GUI_DIR.parent
if getattr(sys, "frozen", False):
    _BUNDLE_ROOT = Path(sys._MEIPASS)  # type: ignore[attr-defined]
    for _p in (_BUNDLE_ROOT, _BUNDLE_ROOT / "mapstudio", GUI_DIR):
        if str(_p) not in sys.path:
            sys.path.insert(0, str(_p))
else:
    _REPO_ROOT = MAPSTUDIO_DIR.parents[1]
    for _p in (
        MAPSTUDIO_DIR,
        GUI_DIR,
        _REPO_ROOT / "tools",
        _REPO_ROOT / "tools" / "enginehost",
        _REPO_ROOT / "tools" / "plugin",
        _REPO_ROOT / "tools" / "navbake",
        _REPO_ROOT / "tools" / "navbake" / "poly",
    ):
        if str(_p) not in sys.path:
            sys.path.insert(0, str(_p))

import capture as cap_mod  # noqa: E402
import cli as cli_mod  # noqa: E402
import map_names  # noqa: E402

CREATE_NO_WINDOW = 0x08000000
_SUBPROCESS_KW = {"creationflags": CREATE_NO_WINDOW} if sys.platform == "win32" else {}
SHIPPING_EXTS = cap_mod.REQUIRED_SHIPPING_EXTS

_STAGE_LINE_RE = re.compile(r"^STAGE\s+(\d+)\s*/\s*(\d+)\s+(.+)$", re.IGNORECASE)
_STAGE_PCT_MAP: dict[int, int] = {
    1: 8,
    2: 18,
    3: 32,
    4: 50,
    5: 64,
    6: 74,
    7: 84,
    8: 95,
}
_FOLIAGE_KIND_NAMES: dict[int, str] = {
    0: "opaque_blinds",
    1: "dense_hedge",
    2: "semi_opaque_foliage",
}
_STAGE_HINTS: tuple[tuple[str, str, int], ...] = (
    ("capture", "Capturing map geometry in isolated LAN sandbox...", 12),
    ("world", "Loading map geometry...", 22),
    ("surface", "Decoding mantle, ladder, and glass surfaces...", 26),
    ("bare_floor", "Building 3D walkable floor mesh...", 42),
    ("floor wavefront", "Walking 8u floor wavefront...", 44),
    ("layer 1", "Probing drops, mantles & ladders...", 56),
    ("layer1", "Probing drops, mantles & ladders...", 56),
    ("bna", "Freezing .bna & .bnm1...", 68),
    ("bvo1", "Extracting foliage .bvo1...", 76),
    ("btz", "Baking .btz tactical zones...", 86),
    ("btc1", "Baking .btc1 cover & window vantages...", 91),
    ("bsk1", "Baking .bsk1 sky shadows & preview...", 97),
    ("readiness", "Finalizing readiness report...", 99),
)


def _classify_link_name(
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


def _build_live_preview_from_dir(
    mapname: str,
    nav_dir: Path,
    *,
    source: str,
    read_only: bool,
    base_preview_2d: dict[str, Any] | None = None,
    disabled_links: set[int] | None = None,
) -> tuple[dict[str, Any], dict[str, bool]]:
    """Parse live .bna/.bnm1/.btz/.btc1/.bsk1/.bvo1 into the unified v2.3 3D/2D preview payload."""
    import bake_btc1
    import bake_sky
    import bnm1
    import btz as btz_mod
    import extract_bvo1

    bna_p = nav_dir / f"{mapname}.bna"
    bnm1_p = nav_dir / f"{mapname}.bnm1"
    btz_p = nav_dir / f"{mapname}.btz"
    btc1_p = nav_dir / f"{mapname}.btc1"
    bsk1_p = nav_dir / f"{mapname}.bsk1"
    bvo1_p = nav_dir / f"{mapname}.bvo1"

    bna_bytes = bna_p.read_bytes()
    bna_parsed = bake_btc1.load_bna(bna_p)
    areas_raw = bna_parsed["areas"]
    n_areas = len(areas_raw)

    # Optional sidecars (fail-soft individually so partial dirs still render cleanly)
    bnm_flags_by_link: dict[int, int] = {}
    if bnm1_p.is_file():
        try:
            bnm_info = bnm1.read_bnm1(bnm1_p.read_bytes(), bna_bytes)
            for row in bnm_info.get("rows") or ():
                bnm_flags_by_link[int(row["link_idx"])] = int(row.get("meta_flags", 0))
        except Exception:
            pass

    btz_info: dict[str, Any] | None = None
    if btz_p.is_file():
        try:
            btz_info = btz_mod.read_btz(btz_p.read_bytes())
        except Exception:
            btz_info = None

    btc1_info: dict[str, Any] | None = None
    if btc1_p.is_file():
        try:
            btc1_info = bake_btc1.read_btc1_v2(btc1_p)
        except Exception:
            btc1_info = None

    bsk1_info: dict[str, Any] | None = None
    if bsk1_p.is_file():
        try:
            bsk1_info = bake_sky.read_bsk1(bsk1_p)
        except Exception:
            bsk1_info = None

    bvo_obbs: list[dict[str, Any]] = []
    if bvo1_p.is_file():
        try:
            _hdr, bvo_obbs = extract_bvo1.unpack_bvo1(bvo1_p.read_bytes())
        except Exception:
            bvo_obbs = []

    area_to_zone: list[int] = list(btz_info.get("area_to_zone") or ()) if btz_info else []
    sky_area_domes: list[int] = list(bsk1_info.get("area_domes") or ()) if bsk1_info else []
    sky_domes: list[dict[str, Any]] = list(bsk1_info.get("domes") or ()) if bsk1_info else []

    areas_out: list[dict[str, Any]] = []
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
            "flags": int(a.get("flags", 0)),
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

    # Portals (deduplicated undirected edges for 3D wireframe / seam inspection, with directed one_way flag)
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

    # Links: preserve full base_preview_2d link list (including disabled links with stable IDs!)
    # when editing custom maps with overrides; otherwise read directly from live .bna + .bnm1.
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
            kname = _classify_link_name(kind, src, dst, meta_fl, str(raw_lk.get("move_kind", "")))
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
            kname = _classify_link_name(kind, src, dst, meta_fl)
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

    # Zones from .btz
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

    # Vantages from .btc1 v2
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

    # Foliage OBBs from .bvo1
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
        "overlay_counts": {
            "areas": len(areas_out),
            "portals": len(portals_out),
            "links": len(links_out),
            "zones": len(zones_out),
            "vantages": len(vantages_out),
            "foliage": len(foliage_out),
            "sky_domes": len(sky_domes),
        },
    }
    flags = {
        "has_zones": bool(zones_out),
        "has_vantages": bool(vantages_out),
        "has_foliage": bool(foliage_out),
        "has_sky": bool(sky_domes),
    }
    return preview, flags


def _default_app_root() -> Path:
    local = os.environ.get("LOCALAPPDATA")
    if local:
        return Path(local) / "BWRMapStudio"
    return Path.home() / ".bwr_mapstudio"


def _atomic_write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text, encoding="utf-8", newline="\n")
    os.replace(tmp, path)


def _atomic_copy(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    tmp = dst.with_name(dst.name + ".tmp")
    shutil.copy2(src, tmp)
    os.replace(tmp, dst)


def _is_junction_or_link(path: Path) -> bool:
    """Return True for symlinks or Windows NTFS junctions (never descend into them)."""
    try:
        is_junc = getattr(os.path, "isjunction", None)
        if is_junc is not None and is_junc(path):
            return True
    except OSError:
        pass
    try:
        return os.path.islink(path)
    except OSError:
        return False


def _safe_dir_size_bytes(root: Path) -> int:
    """Sum file sizes under root while pruning all NTFS junctions and symlinks."""
    if not root.exists() or _is_junction_or_link(root):
        return 0
    total = 0
    for dp, dns, fns in os.walk(root, topdown=True, followlinks=False):
        base = Path(dp)
        dns[:] = [d for d in dns if not _is_junction_or_link(base / d)]
        for fn in fns:
            fp = base / fn
            if _is_junction_or_link(fp):
                continue
            try:
                total += fp.stat().st_size
            except OSError:
                pass
    return total


def _safe_rmtree(root: Path) -> None:
    """Delete root safely: unlink any NTFS junctions/symlinks first, never descend into them."""
    if not root.exists() and not _is_junction_or_link(root):
        return
    if _is_junction_or_link(root):
        try:
            os.rmdir(root)
        except OSError:
            try:
                os.unlink(root)
            except OSError:
                pass
        return
    for dp, dns, fns in os.walk(root, topdown=True, followlinks=False):
        base = Path(dp)
        keep: list[str] = []
        for d in dns:
            sub = base / d
            if _is_junction_or_link(sub):
                try:
                    os.rmdir(sub)
                except OSError:
                    try:
                        os.unlink(sub)
                    except OSError:
                        pass
            else:
                keep.append(d)
        dns[:] = keep
        for fn in fns:
            fp = base / fn
            if _is_junction_or_link(fp):
                try:
                    os.unlink(fp)
                except OSError:
                    pass
    shutil.rmtree(root, ignore_errors=True)


def _cleanup_capture_roots(work_root: Path) -> None:
    """Shallow-scan work_root and work_root/<map> for capture_root_* without rglob()."""
    if not work_root.is_dir() or _is_junction_or_link(work_root):
        return
    cands: list[Path] = []
    for p in work_root.glob("capture_root_*"):
        if p.is_dir() and not _is_junction_or_link(p):
            cands.append(p)
    for child in work_root.iterdir():
        if not child.is_dir() or _is_junction_or_link(child) or child.name.startswith("capture_root_"):
            continue
        for p in child.glob("capture_root_*"):
            if p.is_dir() and not _is_junction_or_link(p):
                cands.append(p)
    for cr in cands:
        try:
            cap_mod.remove_capture_root(cr)
        except Exception:
            pass
        if cr.exists():
            _safe_rmtree(cr)


def _normalize_overrides(raw: dict[str, Any] | None) -> dict[str, Any]:
    obj = raw if isinstance(raw, dict) else {}
    links: list[int] = []
    seen_links: set[int] = set()
    for v in obj.get("disabled_links") or ():
        try:
            iv = int(v)
        except (TypeError, ValueError):
            continue
        if iv >= 0 and iv not in seen_links:
            seen_links.add(iv)
            links.append(iv)
    links.sort()

    kws: list[str] = []
    seen_kw: set[str] = set()
    for v in obj.get("extra_foliage_keywords") or ():
        s = str(v).strip()
        if not s:
            continue
        low = s.lower()
        if low not in seen_kw:
            seen_kw.add(low)
            kws.append(s)

    seeds: list[list[float]] = []
    for pt in obj.get("extra_seed_points") or ():
        if isinstance(pt, (list, tuple)) and len(pt) == 3:
            try:
                seeds.append([round(float(pt[0]), 1), round(float(pt[1]), 1), round(float(pt[2]), 1)])
            except (TypeError, ValueError):
                continue

    return {
        "disabled_links": links,
        "extra_foliage_keywords": kws,
        "extra_seed_points": seeds,
    }


def _read_bvo1_obb_count(bvo1_path: Path) -> int | None:
    if not bvo1_path.is_file():
        return None
    try:
        import extract_bvo1
        _hdr, obbs = extract_bvo1.unpack_bvo1(bvo1_path.read_bytes())
        return len(obbs)
    except Exception:
        return None


def _validate_shipping_dir(mapname: str, folder: Path) -> dict[str, Any]:
    """Validate all 6 shipping files' magic headers, versions, and hash bindings."""
    cap_mod.require_safe_map_name(mapname)
    missing = [ext for ext in SHIPPING_EXTS if not (folder / f"{mapname}{ext}").is_file()]
    if missing:
        raise FileNotFoundError(f"Missing shipping file(s) in {folder}: {', '.join(missing)}")

    import areafile
    import bake_btc1
    import bake_sky
    import bnm1
    import btz as btz_mod
    import extract_bvo1

    bna_p = folder / f"{mapname}.bna"
    bnm1_p = folder / f"{mapname}.bnm1"
    bvo1_p = folder / f"{mapname}.bvo1"
    btz_p = folder / f"{mapname}.btz"
    btc1_p = folder / f"{mapname}.btc1"
    bsk1_p = folder / f"{mapname}.bsk1"

    bna_bytes = bna_p.read_bytes()
    bna_info = areafile.read(bna_bytes)
    bna_parsed = bake_btc1.load_bna(bna_p)
    bna_bind = btz_mod.parse_bna_v4_binding(bna_bytes)

    bnm1_info = bnm1.read_bnm1(bnm1_p.read_bytes(), bna_bytes)
    _bvo_hdr, bvo_obbs = extract_bvo1.unpack_bvo1(bvo1_p.read_bytes(), expected_map=mapname)

    btz_raw = btz_p.read_bytes()
    btz_info = btz_mod.read_btz(btz_raw, expected_map=mapname, bna_binding=bna_bind)
    btz_hdr_fnv = struct.unpack_from("<I", btz_raw, 136)[0]
    btz_pay_fnv = int(btz_info["payload_fnv"])

    btc1_info = bake_btc1.read_btc1_v2(
        btc1_p,
        expected_map=mapname,
        expected_bna_sha=bna_parsed["bake_sha"],
        expected_zone_count=len(btz_info["zones"]),
        expected_portal_count=len(bna_parsed["portals"]),
        expected_btz_header_fnv=btz_hdr_fnv,
        expected_btz_payload_fnv=btz_pay_fnv,
    )
    bsk1_info = bake_sky.read_bsk1(
        bsk1_p,
        expected_map=mapname,
        expected_bna_sha=bna_parsed["bake_sha"],
    )
    return {
        "valid": True,
        "bna_version": int(bna_info["version"]),
        "areas": len(bna_parsed["areas"]),
        "portals": len(bna_parsed["portals"]),
        "links": len(bna_parsed.get("links", [])),
        "bnm1_rows": int(bnm1_info.get("row_count", len(bnm1_info.get("rows", [])))),
        "bvo1_obbs": len(bvo_obbs),
        "btz_zones": len(btz_info["zones"]),
        "btc1_vantages": len(btc1_info.get("vantages", [])),
        "bsk1_domes": len(bsk1_info.get("domes", [])),
    }


def _build_install_txt(mapname: str) -> str:
    return (
        f"Bot Warfare Reborn - Baked Map Package ({mapname})\n"
        "==================================================\n\n"
        "How to install:\n"
        "1. Extract the 'usermaps' folder from this ZIP into your Plutonium IW5\n"
        "   storage folder:\n"
        "     %LOCALAPPDATA%\\Plutonium\\storage\\iw5\\\n"
        f"   so the 6 files land inside:\n"
        f"     %LOCALAPPDATA%\\Plutonium\\storage\\iw5\\usermaps\\{mapname}\\botnav\\\n\n"
        "2. Launch Plutonium MW3 in LAN mode (or upload to your dedicated server).\n"
        "3. Open PRIVATE MATCH -> BOT WARFARE -> Custom Map, pick this map, and\n"
        "   press START GAME. Bot Warfare Reborn v1.0+ loads the navmesh automatically.\n\n"
        "Generated with BWR Map Studio.\n"
    )


class StudioAPI:
    """pywebview js_api backend for BWR Map Studio."""

    def __init__(
        self,
        *,
        plutonium_dir: Path | None = None,
        game_dir: Path | None = None,
        work_root: Path | None = None,
        settings_path: Path | None = None,
        initial_map: str | None = None,
        on_shutdown_release: Any = None,
        updater_manager: Any = None,
    ) -> None:
        self._window: Any = None
        self._win_restore_rect: tuple[int, int, int, int] | None = None
        self._on_shutdown_release = on_shutdown_release
        self._app_root = _default_app_root()
        self._settings_path = Path(settings_path) if settings_path else (self._app_root / "settings.json")
        self._cli_plutonium_dir = Path(plutonium_dir).resolve() if plutonium_dir else None
        self._cli_game_dir = Path(game_dir).resolve() if game_dir else None
        self._cli_work_root = Path(work_root).resolve() if work_root else None
        self._initial_map = initial_map

        self._settings = self._load_settings_file()

        if updater_manager is not None:
            self._updater = updater_manager
        else:
            import updater as updater_mod

            self._updater = updater_mod.UpdaterManager(data_dir=self._app_root)

        self._bake_lock = threading.RLock()
        self._shutting_down = False
        self._bake_proc: subprocess.Popen[str] | None = None
        self._preview_cache: dict[str, tuple[tuple[Any, ...], dict[str, Any], dict[str, bool]]] = {}
        self._bake_state: dict[str, Any] = {
            "running": False,
            "map": None,
            "stage": "",
            "stage_idx": 0,
            "stage_total": 8,
            "stage_label": "",
            "progress_pct": 0,
            "pct": 0,
            "started_at": 0.0,
            "elapsed_s": 0.0,
            "done": False,
            "cancelled": False,
            "ok": False,
            "error": None,
            "error_log_path": None,
            "error_log_text": None,
            "log_tail": [],
            "readiness": None,
            "batch": False,
            "batch_total": 0,
            "batch_index": 0,
            "batch_queue": [],
            "batch_completed": [],
            "batch_failed": [],
        }

    def attach_window(self, window: Any) -> None:
        self._window = window

    def _native_hwnd(self) -> int | None:
        win = self._window
        if win is None:
            return None
        native = getattr(win, "native", None)
        if native is None:
            return None
        handle = getattr(native, "Handle", None)
        if handle is None:
            return None
        for fn in ("ToInt64", "ToInt32"):
            m = getattr(handle, fn, None)
            if callable(m):
                try:
                    return int(m())
                except Exception:
                    pass
        try:
            return int(handle)
        except Exception:
            return None

    def win_minimize(self) -> dict[str, Any]:
        win = self._window
        if self._shutting_down or win is None:
            return {"ok": False}
        try:
            win.minimize()
            return {"ok": True}
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

    def win_toggle_maximize(self) -> dict[str, Any]:
        win = self._window
        if self._shutting_down or win is None:
            return {"ok": False, "maximized": False}
        if sys.platform == "win32":
            hwnd = self._native_hwnd()
            if hwnd:
                try:
                    import ctypes
                    from ctypes import wintypes

                    class _MONITORINFO(ctypes.Structure):
                        _fields_ = [
                            ("cbSize", wintypes.DWORD),
                            ("rcMonitor", wintypes.RECT),
                            ("rcWork", wintypes.RECT),
                            ("dwFlags", wintypes.DWORD),
                        ]

                    user32 = ctypes.windll.user32
                    SWP_NOZORDER = 0x0004
                    SWP_SHOWWINDOW = 0x0040
                    if self._win_restore_rect is not None:
                        rx, ry, rw, rh = self._win_restore_rect
                        self._win_restore_rect = None
                        user32.SetWindowPos(hwnd, 0, rx, ry, rw, rh, SWP_NOZORDER | SWP_SHOWWINDOW)
                        return {"ok": True, "maximized": False}

                    rect = wintypes.RECT()
                    user32.GetWindowRect(hwnd, ctypes.byref(rect))
                    hmon = user32.MonitorFromWindow(hwnd, 2)  # MONITOR_DEFAULTTONEAREST
                    mi = _MONITORINFO()
                    mi.cbSize = ctypes.sizeof(_MONITORINFO)
                    if hmon and user32.GetMonitorInfoW(hmon, ctypes.byref(mi)):
                        wk = mi.rcWork
                        self._win_restore_rect = (
                            int(rect.left),
                            int(rect.top),
                            max(640, int(rect.right - rect.left)),
                            max(480, int(rect.bottom - rect.top)),
                        )
                        user32.SetWindowPos(
                            hwnd,
                            0,
                            int(wk.left),
                            int(wk.top),
                            int(wk.right - wk.left),
                            int(wk.bottom - wk.top),
                            SWP_NOZORDER | SWP_SHOWWINDOW,
                        )
                        return {"ok": True, "maximized": True}
                except Exception:
                    pass
        try:
            if self._win_restore_rect is not None:
                self._win_restore_rect = None
                win.restore()
                return {"ok": True, "maximized": False}
            self._win_restore_rect = (0, 0, 1360, 860)
            win.maximize()
            return {"ok": True, "maximized": True}
        except Exception as exc:
            return {"ok": False, "error": str(exc), "maximized": False}

    def win_resize(self, width: int, height: int) -> dict[str, Any]:
        win = self._window
        if self._shutting_down or win is None:
            return {"ok": False}
        try:
            w = max(1040, int(round(float(width))))
            h = max(680, int(round(float(height))))
            self._win_restore_rect = None
            win.resize(w, h)
            return {"ok": True, "width": w, "height": h}
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

    def win_close(self) -> dict[str, Any]:
        win = self._window
        if win is None:
            return {"ok": False}
        try:
            win.destroy()
            return {"ok": True}
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

    def shutdown(self) -> None:
        """Idempotent window teardown: detach window handle and cleanly reap any active bake child."""
        running = False
        with self._bake_lock:
            self._shutting_down = True
            self._window = None
            running = bool(self._bake_state.get("running"))
        if running:
            try:
                self.cancel_bake()
            except Exception:
                pass

    # ------------------------------------------------------------------
    # Settings & Path Resolution
    # ------------------------------------------------------------------
    def _load_settings_file(self) -> dict[str, str]:
        data: dict[str, str] = {"plutonium_dir": "", "game_dir": "", "work_root": ""}
        if self._settings_path.is_file():
            try:
                raw = json.loads(self._settings_path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    for k in ("plutonium_dir", "game_dir", "work_root"):
                        v = raw.get(k)
                        if isinstance(v, str):
                            data[k] = v.strip()
            except Exception:
                pass
        return data

    def _effective_work_root(self) -> Path:
        if self._cli_work_root is not None:
            return self._cli_work_root
        if self._settings.get("work_root"):
            return Path(self._settings["work_root"]).resolve()
        return cli_mod._default_work_root().resolve()

    def _resolve_plutonium_dir(self) -> tuple[Path | None, str | None]:
        override = self._cli_plutonium_dir or (
            Path(self._settings["plutonium_dir"]) if self._settings.get("plutonium_dir") else None
        )
        try:
            return cap_mod.discover_plutonium_dir(override), None
        except cap_mod.CaptureError as exc:
            return None, str(exc)

    def _resolve_game_dir(self, plut_dir: Path | None) -> tuple[Path | None, str | None]:
        override = self._cli_game_dir or (
            Path(self._settings["game_dir"]) if self._settings.get("game_dir") else None
        )
        if plut_dir is None:
            if override is not None:
                try:
                    return cap_mod.discover_game_dir(Path("."), override), None
                except cap_mod.CaptureError as exc:
                    return None, str(exc)
            return None, "Plutonium folder not configured yet."
        try:
            return cap_mod.discover_game_dir(plut_dir, override), None
        except cap_mod.CaptureError as exc:
            return None, str(exc)

    def _free_disk_gb(self, path: Path) -> float:
        probe = path.resolve()
        while not probe.exists() and probe.parent != probe:
            probe = probe.parent
        try:
            usage = shutil.disk_usage(probe)
            return round(float(usage.free) / (1024.0 ** 3), 2)
        except OSError:
            return 0.0

    def get_settings(self) -> dict[str, Any]:
        plut_dir, plut_err = self._resolve_plutonium_dir()
        game_dir, game_err = self._resolve_game_dir(plut_dir)
        work_root = self._effective_work_root()
        running_game = []
        try:
            running_game = [name for _pid, name in cap_mod.find_running_game_processes()]
        except Exception:
            pass
        return {
            "ok": True,
            "app_version": self._updater.status().get("installed_version", "1.0.0"),
            "plutonium_dir": str(plut_dir) if plut_dir else self._settings.get("plutonium_dir", ""),
            "game_dir": str(game_dir) if game_dir else self._settings.get("game_dir", ""),
            "work_root": str(work_root),
            "plutonium_ok": plut_dir is not None,
            "game_ok": game_dir is not None,
            "plutonium_error": plut_err,
            "game_error": game_err,
            "free_disk_gb": self._free_disk_gb(work_root),
            "cache_size_mb": round(_safe_dir_size_bytes(work_root) / (1024.0 * 1024.0), 2),
            "game_running": len(running_game) > 0,
            "game_processes": running_game,
            "initial_map": self._initial_map,
        }

    def save_settings(
        self,
        plutonium_dir: str = "",
        game_dir: str = "",
        work_root: str | None = None,
    ) -> dict[str, Any]:
        self._cli_plutonium_dir = None
        self._cli_game_dir = None
        self._settings["plutonium_dir"] = (plutonium_dir or "").strip()
        self._settings["game_dir"] = (game_dir or "").strip()
        if work_root is not None:
            self._cli_work_root = None
            self._settings["work_root"] = (work_root or "").strip()
        _atomic_write_text(self._settings_path, json.dumps(self._settings, indent=2))
        return self.get_settings()

    def pick_folder(self, which: str) -> dict[str, Any]:
        if which not in ("plutonium_dir", "game_dir", "work_root"):
            return {"ok": False, "error": f"Unknown folder target: {which}"}
        win = self._window
        if self._shutting_down or win is None:
            return {"ok": False, "error": "Folder dialog unavailable in headless mode."}
        import webview

        dialog_type = getattr(webview, "FileDialog", None)
        folder_const = dialog_type.FOLDER if dialog_type is not None else webview.FOLDER_DIALOG
        cur = self.get_settings().get(which) or ""
        init_dir = cur if cur and Path(cur).is_dir() else ""
        res = win.create_file_dialog(folder_const, directory=init_dir)
        if not res:
            return {"ok": True, "cancelled": True, "settings": self.get_settings()}
        chosen = res[0] if isinstance(res, (list, tuple)) else str(res)
        if which == "plutonium_dir":
            st = self.save_settings(chosen, self._settings.get("game_dir", ""), None)
        elif which == "game_dir":
            st = self.save_settings(self._settings.get("plutonium_dir", ""), chosen, None)
        else:
            st = self.save_settings(
                self._settings.get("plutonium_dir", ""),
                self._settings.get("game_dir", ""),
                chosen,
            )
        return {"ok": True, "cancelled": False, "path": chosen, "settings": st}

    # ------------------------------------------------------------------
    # Map Listing & Loading
    # ------------------------------------------------------------------
    def _find_map_dirs(self, mapname: str) -> tuple[Path, Path | None, Path | None]:
        """Return (map_work_dir, botnav_dir_or_none, ff_path_or_none)."""
        cap_mod.require_safe_map_name(mapname)
        work_root = self._effective_work_root()
        map_work = (work_root / mapname).resolve()
        plut_dir, _ = self._resolve_plutonium_dir()
        game_dir, _ = self._resolve_game_dir(plut_dir)

        botnav_dir: Path | None = None
        ff_path: Path | None = None
        if plut_dir is not None:
            botnav_dir = cli_mod._default_map_out_dir(mapname, plut_dir, game_dir)
            try:
                ff_path = cap_mod.find_map_ff(mapname, plut_dir, game_dir)
            except cap_mod.CaptureError:
                ff_path = None
        elif game_dir is not None and (game_dir / "usermaps" / mapname).is_dir():
            botnav_dir = (game_dir / "usermaps" / mapname / "botnav").resolve()
            cand_ff = game_dir / "usermaps" / mapname / f"{mapname}.ff"
            if cand_ff.is_file():
                ff_path = cand_ff.resolve()
        return map_work, botnav_dir, ff_path

    def _read_overrides_for_map(self, map_work: Path, botnav_dir: Path | None) -> tuple[dict[str, Any], bool]:
        for cand in (
            map_work / "botnav_overrides.json",
            (botnav_dir / "botnav_overrides.json") if botnav_dir else None,
        ):
            if cand is not None and cand.is_file():
                try:
                    raw = json.loads(cand.read_text(encoding="utf-8"))
                    norm = _normalize_overrides(raw)
                    has_any = bool(
                        norm["disabled_links"] or norm["extra_foliage_keywords"] or norm["extra_seed_points"]
                    )
                    return norm, has_any
                except Exception:
                    pass
        return _normalize_overrides(None), False

    def _is_work_newer_than_saved(self, mapname: str, map_work: Path, botnav_dir: Path | None) -> bool:
        if botnav_dir is None:
            return False
        w_bna = map_work / f"{mapname}.bna"
        s_bna = botnav_dir / f"{mapname}.bna"
        if not w_bna.is_file():
            return False
        if not s_bna.is_file():
            return True
        try:
            return w_bna.stat().st_size != s_bna.stat().st_size or (
                w_bna.stat().st_mtime > s_bna.stat().st_mtime + 1.0
            )
        except OSError:
            return False

    def list_maps(self) -> dict[str, Any]:
        plut_dir, _ = self._resolve_plutonium_dir()
        game_dir, _ = self._resolve_game_dir(plut_dir)
        work_root = self._effective_work_root()

        entries: dict[str, dict[str, Any]] = {}
        if plut_dir is not None:
            for m in cap_mod.list_usermaps(plut_dir, game_dir):
                name = m["map"]
                entries[name] = {
                    "map": name,
                    "ff_path": m["ff_path"],
                    "botnav_dir": m["botnav_dir"],
                    "saved_to_map": bool(m.get("custom_baked", m["baked"])),
                    "builtin_baked": bool(m.get("builtin_baked", False)),
                    "builtin_bna_path": str(m.get("builtin_bna_path", "")),
                    "present_files": int(m["present_files"]),
                    "from_usermaps": True,
                }

        if work_root.is_dir():
            for child in sorted(work_root.iterdir()):
                if not child.is_dir():
                    continue
                name = child.name
                if not cap_mod.is_safe_map_name(name):
                    continue
                if not (
                    (child / "preview_2d.json").is_file()
                    or (child / f"{name}.bna").is_file()
                    or (child / "last_error.log").is_file()
                ):
                    continue
                if name not in entries:
                    botnav_dir = (
                        cli_mod._default_map_out_dir(name, plut_dir, game_dir) if plut_dir is not None else None
                    )
                    saved_cnt = (
                        sum(1 for ext in SHIPPING_EXTS if (botnav_dir / f"{name}{ext}").is_file())
                        if botnav_dir is not None
                        else 0
                    )
                    builtin_bna = (
                        (plut_dir / "plugins" / "bwded" / "data" / f"{name}.bna")
                        if plut_dir is not None
                        else None
                    )
                    is_builtin = bool(builtin_bna is not None and builtin_bna.is_file())
                    entries[name] = {
                        "map": name,
                        "ff_path": "",
                        "botnav_dir": str(botnav_dir) if botnav_dir else "",
                        "saved_to_map": saved_cnt == len(SHIPPING_EXTS),
                        "builtin_baked": is_builtin,
                        "builtin_bna_path": str(builtin_bna.resolve()) if is_builtin and builtin_bna else "",
                        "present_files": saved_cnt,
                        "from_usermaps": False,
                    }

        rows: list[dict[str, Any]] = []
        for name in sorted(entries.keys(), key=map_names.map_sort_key):
            e = entries[name]
            map_work = work_root / name
            botnav_dir = Path(e["botnav_dir"]) if e["botnav_dir"] else None
            work_present = sum(1 for ext in SHIPPING_EXTS if (map_work / f"{name}{ext}").is_file())
            has_repack = (map_work / "repack_cache.npz").is_file()
            has_error = (map_work / "last_error.log").is_file()
            ov, has_ov = self._read_overrides_for_map(map_work, botnav_dir)
            custom_baked = e["saved_to_map"] or (work_present == len(SHIPPING_EXTS))
            builtin_baked = bool(e.get("builtin_baked", False))
            baked = custom_baked or builtin_baked
            has_preview = bool((map_work / "preview_2d.json").is_file() or custom_baked or builtin_baked)

            ready: bool | None = None
            warn_cnt = 0
            conn_pct: float | None = None
            req_rebake = False
            rdy_p = map_work / "readiness.json"
            if rdy_p.is_file():
                try:
                    rd = json.loads(rdy_p.read_text(encoding="utf-8"))
                    ready = bool(rd.get("ready"))
                    warn_cnt = len(rd.get("warnings") or ())
                    conn_pct = rd.get("spawn_connectivity_pct")
                    req_rebake = bool(rd.get("requires_floor_rebake"))
                except Exception:
                    pass

            unsaved_changes = self._is_work_newer_than_saved(name, map_work, botnav_dir)
            if custom_baked:
                if has_ov or unsaved_changes:
                    status = "modified"
                else:
                    status = "baked"
            elif builtin_baked:
                status = "builtin"
            else:
                status = "unbaked"

            rows.append({
                "map": name,
                "display_name": map_names.display_name(name),
                "label": map_names.format_map_label(name),
                "status": status,
                "baked": baked,
                "custom_baked": custom_baked,
                "builtin_baked": builtin_baked,
                "builtin_bna_path": e.get("builtin_bna_path", ""),
                "saved_to_map": e["saved_to_map"],
                "unsaved_changes": unsaved_changes,
                "present_files": max(e["present_files"], work_present),
                "has_preview": has_preview,
                "has_repack_cache": has_repack,
                "has_overrides": has_ov,
                "has_error": has_error,
                "disabled_links_count": len(ov["disabled_links"]),
                "foliage_keywords_count": len(ov["extra_foliage_keywords"]),
                "extra_seeds_count": len(ov["extra_seed_points"]),
                "requires_floor_rebake": req_rebake,
                "ready": ready,
                "warnings_count": warn_cnt,
                "spawn_connectivity_pct": conn_pct,
                "from_usermaps": e["from_usermaps"],
                "botnav_dir": e["botnav_dir"],
            })

        return {"ok": True, "maps": rows, "work_root": str(work_root)}

    def _resolve_nav_source(
        self,
        mapname: str,
        map_work: Path,
        botnav_dir: Path | None,
        plut_dir: Path | None,
    ) -> tuple[Path | None, str, bool]:
        """Return (nav_dir, source_tag, read_only) for inspecting baked or Built-in maps."""
        if (map_work / f"{mapname}.bna").is_file():
            return map_work, "work", False
        if botnav_dir is not None and (botnav_dir / f"{mapname}.bna").is_file():
            return botnav_dir, "custom", False
        if plut_dir is not None:
            builtin_dir = plut_dir / "plugins" / "bwded" / "data"
            if (builtin_dir / f"{mapname}.bna").is_file():
                return builtin_dir, "builtin", True
        return None, "none", False

    def _load_live_preview_cached(
        self,
        mapname: str,
        nav_dir: Path,
        *,
        source: str,
        read_only: bool,
        base_preview_2d: dict[str, Any] | None,
        disabled_links: set[int],
        preview_2d_mtime: float,
    ) -> tuple[dict[str, Any], dict[str, bool]]:
        sig_parts: list[Any] = [str(nav_dir), source, read_only, preview_2d_mtime, tuple(sorted(disabled_links))]
        for ext in SHIPPING_EXTS:
            p = nav_dir / f"{mapname}{ext}"
            if p.is_file():
                try:
                    st = p.stat()
                    sig_parts.append((ext, st.st_size, int(st.st_mtime_ns)))
                except OSError:
                    sig_parts.append((ext, 0, 0))
            else:
                sig_parts.append((ext, -1, 0))
        sig = tuple(sig_parts)
        cached = self._preview_cache.get(mapname)
        if cached is not None and cached[0] == sig:
            return cached[1], cached[2]

        preview, flags = _build_live_preview_from_dir(
            mapname,
            nav_dir,
            source=source,
            read_only=read_only,
            base_preview_2d=base_preview_2d,
            disabled_links=disabled_links,
        )
        self._preview_cache[mapname] = (sig, preview, flags)
        return preview, flags

    def load_map(self, mapname: str) -> dict[str, Any]:
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}

        map_work, botnav_dir, ff_path = self._find_map_dirs(mapname)
        plut_dir, _ = self._resolve_plutonium_dir()
        preview_p = map_work / "preview_2d.json"
        readiness_p = map_work / "readiness.json"

        base_preview_2d: dict[str, Any] | None = None
        preview_2d_mtime = 0.0
        readiness: dict[str, Any] | None = None
        if preview_p.is_file():
            try:
                preview_2d_mtime = float(preview_p.stat().st_mtime)
                base_preview_2d = json.loads(preview_p.read_text(encoding="utf-8"))
            except Exception:
                base_preview_2d = None
        if readiness_p.is_file():
            try:
                readiness = json.loads(readiness_p.read_text(encoding="utf-8"))
            except Exception:
                readiness = None

        overrides_obj, has_ov = self._read_overrides_for_map(map_work, botnav_dir)
        disabled_set = {int(x) for x in (overrides_obj.get("disabled_links") or ())}
        work_shipping = sum(1 for ext in SHIPPING_EXTS if (map_work / f"{mapname}{ext}").is_file())
        saved_shipping = (
            sum(1 for ext in SHIPPING_EXTS if (botnav_dir / f"{mapname}{ext}").is_file())
            if botnav_dir is not None
            else 0
        )

        nav_dir, nav_source, read_only = self._resolve_nav_source(mapname, map_work, botnav_dir, plut_dir)
        preview: dict[str, Any] | None = None
        overlay_flags = {"has_zones": False, "has_vantages": False, "has_foliage": False, "has_sky": False}
        if nav_dir is not None:
            try:
                preview, overlay_flags = self._load_live_preview_cached(
                    mapname,
                    nav_dir,
                    source=nav_source,
                    read_only=read_only,
                    base_preview_2d=base_preview_2d,
                    disabled_links=disabled_set,
                    preview_2d_mtime=preview_2d_mtime,
                )
            except Exception:
                preview = base_preview_2d
        elif base_preview_2d is not None:
            preview = base_preview_2d

        if readiness is None and preview is not None:
            oc = preview.get("overlay_counts") or {}
            links_list = preview.get("links") or ()
            active_links_cnt = sum(1 for lk in links_list if not lk.get("disabled"))
            readiness = {
                "schema": "bwr-readiness-v1",
                "map": mapname,
                "ready": True,
                "read_only": read_only,
                "source": nav_source,
                "bounds": preview.get("bounds"),
                "spawn_total": len(preview.get("spawns") or ()),
                "spawn_snapped": len(preview.get("spawns") or ()),
                "spawn_connected": len(preview.get("spawns") or ()),
                "spawn_connectivity_pct": 100.0,
                "warnings": [],
                "counts": {
                    "areas": int(oc.get("areas", len(preview.get("areas") or ()))),
                    "portals": int(oc.get("portals", len(preview.get("portals") or ()))),
                    "links_total": len(links_list),
                    "links_active": active_links_cnt,
                    "zones": int(oc.get("zones", len(preview.get("zones") or ()))),
                    "vantages": int(oc.get("vantages", len(preview.get("vantages") or ()))),
                    "foliage": int(oc.get("foliage", len(preview.get("foliage") or ()))),
                    "sky_domes": int(oc.get("sky_domes", 0)),
                },
            }

        cache_p = map_work / "repack_cache.npz"
        cache_mb = round(cache_p.stat().st_size / (1024.0 * 1024.0), 2) if cache_p.is_file() else 0.0
        bvo1_src = (nav_dir / f"{mapname}.bvo1") if nav_dir is not None else (map_work / f"{mapname}.bvo1")
        if not bvo1_src.is_file() and botnav_dir is not None:
            bvo1_src = botnav_dir / f"{mapname}.bvo1"
        obbs_count = (
            len(preview.get("foliage") or ())
            if preview is not None and "foliage" in preview
            else _read_bvo1_obb_count(bvo1_src)
        )

        builtin_bna = (
            (plut_dir / "plugins" / "bwded" / "data" / f"{mapname}.bna")
            if plut_dir is not None
            else None
        )
        builtin_baked = bool(builtin_bna is not None and builtin_bna.is_file())
        mesh_cache_p = map_work / "preview_3d.npz"
        has_3d_mesh = bool(mesh_cache_p.is_file() or (ff_path is not None and ff_path.is_file()))

        err_log_p = map_work / "last_error.log"
        last_error_text = ""
        if err_log_p.is_file():
            try:
                last_error_text = err_log_p.read_text(encoding="utf-8", errors="replace")
            except OSError:
                last_error_text = ""

        return {
            "ok": True,
            "map": mapname,
            "display_name": map_names.display_name(mapname),
            "label": map_names.format_map_label(mapname),
            "preview": preview,
            "readiness": readiness,
            "overrides": overrides_obj,
            "meta": {
                "display_name": map_names.display_name(mapname),
                "label": map_names.format_map_label(mapname),
                "work_dir": str(map_work),
                "botnav_dir": str(botnav_dir) if botnav_dir else "",
                "ff_path": str(ff_path) if ff_path else "",
                "nav_source": nav_source,
                "read_only": read_only,
                "has_preview": preview is not None,
                "has_3d_mesh": has_3d_mesh,
                "has_zones": overlay_flags["has_zones"],
                "has_vantages": overlay_flags["has_vantages"],
                "has_foliage": overlay_flags["has_foliage"],
                "has_sky": overlay_flags["has_sky"],
                "has_repack_cache": cache_p.is_file(),
                "repack_cache_mb": cache_mb,
                "has_all_shipping_work": work_shipping == len(SHIPPING_EXTS),
                "saved_to_map": saved_shipping == len(SHIPPING_EXTS),
                "builtin_baked": builtin_baked,
                "builtin_bna_path": str(builtin_bna.resolve()) if builtin_baked and builtin_bna else "",
                "unsaved_changes": self._is_work_newer_than_saved(mapname, map_work, botnav_dir),
                "has_overrides": has_ov,
                "obbs_count": obbs_count,
                "requires_floor_rebake": bool((readiness or {}).get("requires_floor_rebake")),
                "last_error": last_error_text,
                "last_error_path": str(err_log_p) if last_error_text else "",
            },
        }

    def get_map_3d_mesh(self, mapname: str) -> dict[str, Any]:
        """Return lightweight graybox BSP geometry (cached in work/<map>/preview_3d.npz), or null."""
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}

        map_work, botnav_dir, ff_path = self._find_map_dirs(mapname)
        bounds: dict[str, float] | None = None
        cached_prev = self._preview_cache.get(mapname)
        if cached_prev is not None:
            bounds = cached_prev[1].get("bounds")
        elif (map_work / "preview_2d.json").is_file():
            try:
                bounds = json.loads((map_work / "preview_2d.json").read_text(encoding="utf-8")).get("bounds")
            except Exception:
                bounds = None
        else:
            plut_dir, _ = self._resolve_plutonium_dir()
            nav_dir, nav_source, read_only = self._resolve_nav_source(mapname, map_work, botnav_dir, plut_dir)
            if nav_dir is not None:
                try:
                    prev, _fl = self._load_live_preview_cached(
                        mapname,
                        nav_dir,
                        source=nav_source,
                        read_only=read_only,
                        base_preview_2d=None,
                        disabled_links=set(),
                        preview_2d_mtime=0.0,
                    )
                    bounds = prev.get("bounds")
                except Exception:
                    bounds = None

        import pipeline

        mesh_3d, props_mesh, was_cached = pipeline.load_or_build_preview_3d_mesh(
            mapname,
            ff_path,
            bounds=bounds,
            cache_path=map_work / "preview_3d.npz",
        )
        return {
            "ok": True,
            "map": mapname,
            "cached": was_cached,
            "mesh_3d": mesh_3d,
            "props_mesh": props_mesh,
        }

    def get_map_3d_overlays(self, mapname: str, include_mesh: bool = True) -> dict[str, Any]:
        """Return full 3D nav overlays (areas, portals, links, zones, vantages, foliage, sky) + optional meshes."""
        loaded = self.load_map(mapname)
        if not loaded.get("ok"):
            return loaded
        prev = loaded.get("preview")
        if prev is None:
            return {"ok": False, "error": f"No baked or built-in navmesh found for {mapname}."}
        mesh_3d: dict[str, Any] | None = None
        props_mesh: dict[str, Any] | None = None
        if include_mesh:
            mres = self.get_map_3d_mesh(mapname)
            if mres.get("ok"):
                mesh_3d = mres.get("mesh_3d")
                props_mesh = mres.get("props_mesh")
        return {
            "ok": True,
            "map": mapname,
            "source": prev.get("source", loaded["meta"].get("nav_source", "none")),
            "read_only": bool(prev.get("read_only", loaded["meta"].get("read_only", False))),
            "bounds": prev.get("bounds"),
            "areas": prev.get("areas") or [],
            "portals": prev.get("portals") or [],
            "links": prev.get("links") or [],
            "zones": prev.get("zones") or [],
            "vantages": prev.get("vantages") or [],
            "foliage": prev.get("foliage") or [],
            "spawns": prev.get("spawns") or [],
            "overlay_counts": prev.get("overlay_counts") or {},
            "mesh_3d": mesh_3d,
            "props_mesh": props_mesh,
        }

    # ------------------------------------------------------------------
    # Instant Offline Overrides & Repack
    # ------------------------------------------------------------------
    def save_overrides(
        self,
        mapname: str,
        overrides_obj: dict[str, Any],
        auto_repack: bool = False,
    ) -> dict[str, Any]:
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}

        map_work, _botnav_dir, _ff_path = self._find_map_dirs(mapname)
        norm = _normalize_overrides(overrides_obj)
        ov_path = map_work / "botnav_overrides.json"
        _atomic_write_text(ov_path, json.dumps(norm, indent=2))

        if auto_repack and (map_work / "repack_cache.npz").is_file():
            return self.repack_map(mapname, norm)
        loaded = self.load_map(mapname)
        loaded["saved_overrides_path"] = str(ov_path)
        return loaded

    def repack_map(
        self,
        mapname: str,
        overrides_obj: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}

        map_work, botnav_dir, ff_path = self._find_map_dirs(mapname)
        cache_p = map_work / "repack_cache.npz"
        if not cache_p.is_file():
            return {
                "ok": False,
                "error": f"No repack cache found for {mapname}. Run Bake Map first.",
            }

        prev_ov, _ = self._read_overrides_for_map(map_work, botnav_dir)
        ov_path = map_work / "botnav_overrides.json"
        if overrides_obj is not None:
            norm = _normalize_overrides(overrides_obj)
            _atomic_write_text(ov_path, json.dumps(norm, indent=2))
        else:
            norm = prev_ov
            if not ov_path.is_file():
                _atomic_write_text(ov_path, json.dumps(norm, indent=2))

        # If the user cleared all extra_foliage_keywords after previously adding them,
        # rebuild stock .bvo1 cleanly by temporarily removing the cached .bvo1 file.
        bvo1_p = map_work / f"{mapname}.bvo1"
        bvo1_backup: bytes | None = None
        if prev_ov["extra_foliage_keywords"] and not norm["extra_foliage_keywords"] and bvo1_p.is_file():
            bvo1_backup = bvo1_p.read_bytes()
            bvo1_p.unlink()

        import overrides as ov_mod

        try:
            res = ov_mod.repack_from_overrides(map_work, ov_path, ff_path=ff_path)
        except Exception as exc:
            if bvo1_backup is not None and not bvo1_p.is_file():
                bvo1_p.write_bytes(bvo1_backup)
            return {"ok": False, "error": f"Repack failed: {exc}"}

        loaded = self.load_map(mapname)
        loaded["repack"] = res
        return loaded

    # ------------------------------------------------------------------
    # Background Bake Worker (Subprocess + Live Progress + Cancel)
    # ------------------------------------------------------------------
    def _build_bake_cmd(self, mapname: str, workers: int) -> list[str]:
        work_root = self._effective_work_root()
        plut_dir, _ = self._resolve_plutonium_dir()
        game_dir, _ = self._resolve_game_dir(plut_dir)

        if getattr(sys, "frozen", False):
            cmd = [sys.executable, "--run-cli"]
        else:
            cmd = [sys.executable, "-u", str(GUI_DIR / "app.py"), "--run-cli"]

        if plut_dir is not None:
            cmd.extend(["--plutonium-dir", str(plut_dir)])
        if game_dir is not None:
            cmd.extend(["--game-dir", str(game_dir)])
        cmd.extend(["--work-root", str(work_root)])
        cmd.extend(["bake", mapname, "--workers", str(max(1, min(int(workers), 16)))])

        map_work = work_root / mapname
        ov_path = map_work / "botnav_overrides.json"
        if ov_path.is_file():
            cmd.extend(["--overrides", str(ov_path)])
        return cmd

    def _persist_error_log(
        self,
        mapname: str,
        error_summary: str,
        lines: list[str],
        cmd: list[str] | None = None,
        rc: int | None = None,
    ) -> tuple[str, str]:
        """Persist %LOCALAPPDATA%/BWRMapStudio/work/<map>/last_error.log atomically."""
        err_p = self._effective_work_root() / mapname / "last_error.log"
        hdr = [
            "BWR Map Studio Bake Failure",
            f"Map: {mapname}",
            f"Time (UTC): {time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())}",
            f"Exit Code: {rc if rc is not None else 'n/a'}",
            f"Error: {error_summary}",
        ]
        if cmd:
            hdr.append("Command: " + " ".join(str(x) for x in cmd))
        hdr.append("")
        hdr.append("--- Full Output ---")
        body = "\n".join(hdr + (lines or [error_summary])) + "\n"
        try:
            _atomic_write_text(err_p, body)
        except OSError:
            pass
        return str(err_p), body

    def _clear_error_log(self, mapname: str) -> None:
        err_p = self._effective_work_root() / mapname / "last_error.log"
        if err_p.is_file():
            try:
                err_p.unlink()
            except OSError:
                pass

    def clear_map_error(self, mapname: str) -> dict[str, Any]:
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}
        self._clear_error_log(mapname)
        return {"ok": True, "map": mapname}

    def start_bake(self, mapname: str, workers: int = 4) -> dict[str, Any]:
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}

        with self._bake_lock:
            if self._bake_state["running"]:
                return {"ok": False, "error": f"Bake already running for {self._bake_state['map']}."}

        # Fail-closed safety checks before launching anything
        try:
            cap_mod.refuse_if_game_running()
            work_root = self._effective_work_root()
            work_root.mkdir(parents=True, exist_ok=True)
            cap_mod.check_free_disk_gb(work_root)
            plut_dir, plut_err = self._resolve_plutonium_dir()
            if plut_dir is None:
                raise cap_mod.CaptureError(plut_err or "Plutonium folder not found.")
            game_dir, game_err = self._resolve_game_dir(plut_dir)
            if game_dir is None:
                raise cap_mod.CaptureError(game_err or "MW3 game folder not found.")
            cap_mod.find_map_ff(mapname, plut_dir, game_dir)
        except cap_mod.CaptureError as exc:
            err_p, err_txt = self._persist_error_log(mapname, str(exc), [str(exc)])
            return {"ok": False, "error": str(exc), "error_log_path": err_p, "error_log_text": err_txt}

        cmd = self._build_bake_cmd(mapname, workers)
        with self._bake_lock:
            self._bake_state = {
                "running": True,
                "map": mapname,
                "stage": "Starting isolated map capture...",
                "stage_idx": 1,
                "stage_total": 8,
                "stage_label": "Starting isolated map capture...",
                "progress_pct": 5,
                "pct": 5,
                "started_at": time.monotonic(),
                "elapsed_s": 0.0,
                "done": False,
                "cancelled": False,
                "ok": False,
                "error": None,
                "error_log_path": None,
                "error_log_text": None,
                "log_tail": [],
                "readiness": None,
                "batch": False,
                "batch_total": 1,
                "batch_index": 1,
                "batch_queue": [mapname],
                "batch_completed": [],
                "batch_failed": [],
            }

        t = threading.Thread(target=self._bake_worker, args=(mapname, cmd), daemon=True)
        t.start()
        return {"ok": True, "status": self.get_bake_status()}

    def start_batch_bake(self, maps: list[str] | None = None, workers: int = 4) -> dict[str, Any]:
        """Sequentially bake all unbaked custom maps (skipping Built-in and already-baked maps)."""
        with self._bake_lock:
            if self._bake_state["running"]:
                return {"ok": False, "error": f"Bake already running for {self._bake_state['map']}."}

        if maps is None:
            lm = self.list_maps()
            queue = [m["map"] for m in (lm.get("maps") or ()) if m.get("status") == "unbaked"]
        else:
            queue = []
            for raw_m in maps:
                try:
                    m_safe = cap_mod.require_safe_map_name(str(raw_m))
                except cap_mod.CaptureError as exc:
                    return {"ok": False, "error": str(exc)}
                if m_safe not in queue:
                    queue.append(m_safe)

        if not queue:
            return {
                "ok": False,
                "error": "No unbaked maps found (all maps are already baked or built-in).",
            }

        try:
            cap_mod.refuse_if_game_running()
            work_root = self._effective_work_root()
            work_root.mkdir(parents=True, exist_ok=True)
            cap_mod.check_free_disk_gb(work_root)
            plut_dir, plut_err = self._resolve_plutonium_dir()
            if plut_dir is None:
                raise cap_mod.CaptureError(plut_err or "Plutonium folder not found.")
            game_dir, game_err = self._resolve_game_dir(plut_dir)
            if game_dir is None:
                raise cap_mod.CaptureError(game_err or "MW3 game folder not found.")
            for m in queue:
                cap_mod.find_map_ff(m, plut_dir, game_dir)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}

        with self._bake_lock:
            self._bake_state = {
                "running": True,
                "map": queue[0],
                "stage": f"[1/{len(queue)}] Starting {queue[0]}...",
                "stage_idx": 1,
                "stage_total": 8,
                "stage_label": f"Starting {queue[0]}...",
                "progress_pct": 2,
                "pct": 2,
                "started_at": time.monotonic(),
                "elapsed_s": 0.0,
                "done": False,
                "cancelled": False,
                "ok": False,
                "error": None,
                "error_log_path": None,
                "error_log_text": None,
                "log_tail": [],
                "readiness": None,
                "batch": True,
                "batch_total": len(queue),
                "batch_index": 1,
                "batch_queue": list(queue),
                "batch_completed": [],
                "batch_failed": [],
            }

        t = threading.Thread(target=self._batch_bake_worker, args=(list(queue), int(workers)), daemon=True)
        t.start()
        return {"ok": True, "status": self.get_bake_status()}

    def _run_one_bake_subprocess(
        self,
        mapname: str,
        cmd: list[str],
        *,
        batch_idx: int = 1,
        batch_total: int = 1,
        is_batch: bool = False,
    ) -> tuple[bool, bool, str | None, str | None, str | None, dict[str, Any] | None]:
        """Run one CLI bake subprocess with unbuffered live line-by-line progress streaming."""
        proc: subprocess.Popen[str] | None = None
        last_err_line = ""
        full_lines: list[str] = []
        prefix = f"[{batch_idx}/{batch_total}] {mapname}: " if is_batch else ""
        child_env = dict(os.environ)
        child_env["PYTHONUNBUFFERED"] = "1"
        child_env["PYTHONIOENCODING"] = "utf-8"
        try:
            proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
                env=child_env,
                **_SUBPROCESS_KW,
            )
            with self._bake_lock:
                self._bake_proc = proc

            assert proc.stdout is not None
            for raw_line in iter(proc.stdout.readline, ""):
                line = raw_line.rstrip()
                if not line:
                    continue
                full_lines.append(line)
                low = line.lower()
                if "error" in low or "refused" in low or "traceback" in low or "exception" in low:
                    last_err_line = line
                m_stage = _STAGE_LINE_RE.match(line)
                with self._bake_lock:
                    tail = self._bake_state["log_tail"]
                    tail.append(line)
                    if len(tail) > 120:
                        del tail[:-120]
                    if m_stage:
                        s_idx = int(m_stage.group(1))
                        s_tot = max(1, int(m_stage.group(2)))
                        s_lbl = m_stage.group(3).strip()
                        s_pct = _STAGE_PCT_MAP.get(s_idx, min(98, int((s_idx / s_tot) * 95)))
                        self._bake_state["stage_idx"] = s_idx
                        self._bake_state["stage_total"] = s_tot
                        self._bake_state["stage_label"] = s_lbl
                        if is_batch:
                            overall = int(((batch_idx - 1) + s_pct / 100.0) / max(1, batch_total) * 100.0)
                            self._bake_state["progress_pct"] = max(self._bake_state["progress_pct"], overall)
                            self._bake_state["stage"] = prefix + f"[{s_idx}/{s_tot}] {s_lbl}"
                        else:
                            self._bake_state["progress_pct"] = max(self._bake_state["progress_pct"], s_pct)
                            self._bake_state["stage"] = f"[{s_idx}/{s_tot}] {s_lbl}"
                        self._bake_state["pct"] = self._bake_state["progress_pct"]
                    else:
                        for key, label, pct in _STAGE_HINTS:
                            if key in low:
                                if is_batch:
                                    overall = int(((batch_idx - 1) + pct / 100.0) / max(1, batch_total) * 100.0)
                                    if overall >= self._bake_state["progress_pct"]:
                                        self._bake_state["progress_pct"] = overall
                                        self._bake_state["pct"] = overall
                                    self._bake_state["stage"] = prefix + label
                                    self._bake_state["stage_label"] = label
                                elif pct > self._bake_state["progress_pct"]:
                                    self._bake_state["stage"] = label
                                    self._bake_state["stage_label"] = label
                                    self._bake_state["progress_pct"] = pct
                                    self._bake_state["pct"] = pct
                                break

            rc = proc.wait()
            with self._bake_lock:
                cancelled = bool(self._bake_state["cancelled"])
                self._bake_proc = None

            if cancelled:
                return False, True, None, None, None, None
            if rc == 0:
                self._clear_error_log(mapname)
                self._preview_cache.pop(mapname, None)
                rdy_obj = None
                rdy_p = self._effective_work_root() / mapname / "readiness.json"
                if rdy_p.is_file():
                    try:
                        rdy_obj = json.loads(rdy_p.read_text(encoding="utf-8"))
                    except Exception:
                        rdy_obj = None
                return True, False, None, None, None, rdy_obj

            err_msg = last_err_line or (full_lines[-1] if full_lines else f"Bake process exited with code {rc}.")
            err_p, err_txt = self._persist_error_log(mapname, err_msg, full_lines, cmd=cmd, rc=rc)
            return False, False, err_msg, err_p, err_txt, None
        except Exception as exc:
            with self._bake_lock:
                self._bake_proc = None
            err_msg = str(exc)
            err_p, err_txt = self._persist_error_log(mapname, err_msg, full_lines + [err_msg], cmd=cmd)
            return False, False, err_msg, err_p, err_txt, None

    def _bake_worker(self, mapname: str, cmd: list[str]) -> None:
        ok, cancelled, err_msg, err_p, err_txt, rdy = self._run_one_bake_subprocess(
            mapname, cmd, batch_idx=1, batch_total=1, is_batch=False
        )
        with self._bake_lock:
            elapsed = round(time.monotonic() - self._bake_state["started_at"], 1)
            self._bake_state["running"] = False
            self._bake_state["done"] = True
            self._bake_state["elapsed_s"] = elapsed
            if cancelled:
                self._bake_state["ok"] = False
                self._bake_state["stage"] = "Cancelled"
                self._bake_state["stage_label"] = "Cancelled"
            elif ok:
                self._bake_state["ok"] = True
                self._bake_state["stage_idx"] = self._bake_state.get("stage_total", 8)
                self._bake_state["progress_pct"] = 100
                self._bake_state["pct"] = 100
                self._bake_state["stage"] = "Bake complete"
                self._bake_state["stage_label"] = "Bake complete"
                self._bake_state["readiness"] = rdy
                self._bake_state["batch_completed"] = [mapname]
            else:
                self._bake_state["ok"] = False
                self._bake_state["stage"] = "Bake failed"
                self._bake_state["stage_label"] = "Bake failed"
                self._bake_state["error"] = err_msg or "Bake failed."
                self._bake_state["error_log_path"] = err_p
                self._bake_state["error_log_text"] = err_txt
                self._bake_state["batch_failed"] = [
                    {"map": mapname, "error": err_msg or "Bake failed.", "error_log_path": err_p}
                ]

    def _batch_bake_worker(self, queue: list[str], workers: int) -> None:
        total = len(queue)
        completed: list[str] = []
        failed: list[dict[str, Any]] = []
        last_err_p: str | None = None
        last_err_txt: str | None = None
        last_rdy: dict[str, Any] | None = None

        for idx, mapname in enumerate(queue, 1):
            with self._bake_lock:
                if self._bake_state["cancelled"]:
                    break
                self._bake_state["map"] = mapname
                self._bake_state["batch_index"] = idx
                self._bake_state["stage_idx"] = 1
                self._bake_state["stage_total"] = 8
                self._bake_state["stage_label"] = f"Starting {mapname}..."
                self._bake_state["stage"] = f"[{idx}/{total}] {mapname}: Starting isolated capture..."
                p0 = max(2, int(((idx - 1) / max(1, total)) * 100.0))
                self._bake_state["progress_pct"] = p0
                self._bake_state["pct"] = p0
                self._bake_state["log_tail"].append(f"=== [{idx}/{total}] Baking {mapname} ===")

            # Re-verify game is not running before each map in the batch
            try:
                cap_mod.refuse_if_game_running()
            except cap_mod.CaptureError as exc:
                err_msg = str(exc)
                last_err_p, last_err_txt = self._persist_error_log(mapname, err_msg, [err_msg])
                failed.append({"map": mapname, "error": err_msg, "error_log_path": last_err_p})
                break

            cmd = self._build_bake_cmd(mapname, workers)
            ok, cancelled, err_msg, err_p, err_txt, rdy = self._run_one_bake_subprocess(
                mapname, cmd, batch_idx=idx, batch_total=total, is_batch=True
            )
            if cancelled:
                break
            if ok:
                completed.append(mapname)
                last_rdy = rdy
            else:
                last_err_p = err_p
                last_err_txt = err_txt
                failed.append({
                    "map": mapname,
                    "error": err_msg or "Bake failed.",
                    "error_log_path": err_p,
                })
            with self._bake_lock:
                self._bake_state["batch_completed"] = list(completed)
                self._bake_state["batch_failed"] = list(failed)

        with self._bake_lock:
            cancelled = bool(self._bake_state["cancelled"])
            elapsed = round(time.monotonic() - self._bake_state["started_at"], 1)
            self._bake_state["running"] = False
            self._bake_state["done"] = True
            self._bake_state["elapsed_s"] = elapsed
            self._bake_state["batch_completed"] = list(completed)
            self._bake_state["batch_failed"] = list(failed)
            self._bake_state["readiness"] = last_rdy
            if cancelled:
                self._bake_state["ok"] = False
                self._bake_state["stage"] = f"Batch cancelled ({len(completed)}/{total} done)"
                self._bake_state["stage_label"] = self._bake_state["stage"]
            elif not failed:
                self._bake_state["ok"] = True
                self._bake_state["stage_idx"] = self._bake_state.get("stage_total", 8)
                self._bake_state["progress_pct"] = 100
                self._bake_state["pct"] = 100
                self._bake_state["stage"] = f"Batch complete ({len(completed)}/{total} baked)"
                self._bake_state["stage_label"] = self._bake_state["stage"]
            else:
                self._bake_state["ok"] = False
                self._bake_state["progress_pct"] = 100
                self._bake_state["pct"] = 100
                self._bake_state["stage"] = f"Batch finished with {len(failed)} failure(s)"
                self._bake_state["stage_label"] = self._bake_state["stage"]
                summary = "; ".join(f"{f['map']}: {f['error']}" for f in failed[:3])
                self._bake_state["error"] = f"{len(completed)}/{total} baked, {len(failed)} failed - {summary}"
                self._bake_state["error_log_path"] = last_err_p
                self._bake_state["error_log_text"] = last_err_txt

    def _get_bake_status_unlocked(self) -> dict[str, Any]:
        st = dict(self._bake_state)
        st["log_tail"] = list(self._bake_state["log_tail"])
        st["batch_queue"] = list(self._bake_state.get("batch_queue") or ())
        st["batch_completed"] = list(self._bake_state.get("batch_completed") or ())
        st["batch_failed"] = list(self._bake_state.get("batch_failed") or ())
        st["pct"] = int(st.get("progress_pct", 0))
        if st["running"] and st["started_at"] > 0:
            st["elapsed_s"] = round(time.monotonic() - st["started_at"], 1)
        st.pop("started_at", None)
        return st

    def get_bake_status(self) -> dict[str, Any]:
        with self._bake_lock:
            return self._get_bake_status_unlocked()

    def get_job_status(self) -> dict[str, Any]:
        return self.get_bake_status()

    def cancel_bake(self) -> dict[str, Any]:
        proc: subprocess.Popen[str] | None = None
        mapname: str | None = None
        with self._bake_lock:
            if not self._bake_state["running"]:
                return {"ok": True, "status": self._get_bake_status_unlocked()}
            self._bake_state["cancelled"] = True
            self._bake_state["stage"] = "Cancelling bake..."
            self._bake_state["stage_label"] = "Cancelling bake..."
            proc = self._bake_proc
            mapname = self._bake_state["map"]

        if proc is not None and proc.poll() is None:
            try:
                if sys.platform == "win32":
                    subprocess.run(
                        ["taskkill", "/F", "/T", "/PID", str(proc.pid)],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=10,
                        **_SUBPROCESS_KW,
                    )
                else:
                    proc.terminate()
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
            try:
                proc.wait(timeout=3.0)
            except Exception:
                pass

        # Safely unlink any leftover capture_root_* junctions inside map work dir (shallow, no rglob)
        if mapname:
            map_work = self._effective_work_root() / mapname
            if map_work.is_dir() and not _is_junction_or_link(map_work):
                for p in list(map_work.glob("capture_root_*")):
                    if p.is_dir() and not _is_junction_or_link(p):
                        try:
                            cap_mod.remove_capture_root(p)
                        except Exception:
                            pass
                        if p.exists():
                            _safe_rmtree(p)

        return {"ok": True, "status": self.get_bake_status()}

    # ------------------------------------------------------------------
    # Save into Map Folder, Export .zip, and Clear Temp Cache
    # ------------------------------------------------------------------
    def _resolve_shipping_source(self, mapname: str) -> tuple[Path, Path | None]:
        map_work, botnav_dir, _ = self._find_map_dirs(mapname)
        work_ok = all((map_work / f"{mapname}{ext}").is_file() for ext in SHIPPING_EXTS)
        if work_ok:
            return map_work, botnav_dir
        if botnav_dir is not None and all((botnav_dir / f"{mapname}{ext}").is_file() for ext in SHIPPING_EXTS):
            return botnav_dir, botnav_dir
        raise FileNotFoundError(f"All 6 baked navmesh files were not found for {mapname}. Run Bake Map first.")

    def save_to_map_folder(self, mapname: str, dest_dir: str | None = None) -> dict[str, Any]:
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
            src_dir, default_botnav = self._resolve_shipping_source(mapname)
            validation = _validate_shipping_dir(mapname, src_dir)
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

        if dest_dir:
            out_dir = Path(dest_dir).resolve()
        elif default_botnav is not None:
            out_dir = default_botnav
        else:
            return {
                "ok": False,
                "error": "Plutonium folder is not configured. Set Plutonium Folder in Settings first.",
            }

        out_dir.mkdir(parents=True, exist_ok=True)
        total_bytes = 0
        written: list[str] = []
        for ext in SHIPPING_EXTS:
            src_f = src_dir / f"{mapname}{ext}"
            dst_f = out_dir / f"{mapname}{ext}"
            if src_f.resolve() != dst_f.resolve():
                _atomic_copy(src_f, dst_f)
            total_bytes += dst_f.stat().st_size
            written.append(dst_f.name)

        ov_src = src_dir / "botnav_overrides.json"
        if ov_src.is_file():
            ov_dst = out_dir / "botnav_overrides.json"
            if ov_src.resolve() != ov_dst.resolve():
                _atomic_copy(ov_src, ov_dst)
            written.append(ov_dst.name)

        return {
            "ok": True,
            "map": mapname,
            "out_dir": str(out_dir),
            "files_written": written,
            "bytes_total": total_bytes,
            "validation": validation,
        }

    def export_zip(self, mapname: str, dest_path: str | None = None) -> dict[str, Any]:
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
            src_dir, _ = self._resolve_shipping_source(mapname)
            validation = _validate_shipping_dir(mapname, src_dir)
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

        target: Path | None = Path(dest_path).resolve() if dest_path else None
        if target is None:
            win = self._window
            if self._shutting_down or win is None:
                return {"ok": False, "error": "Save dialog unavailable in headless mode; pass dest_path."}
            import webview

            dialog_type = getattr(webview, "FileDialog", None)
            save_const = dialog_type.SAVE if dialog_type is not None else webview.SAVE_DIALOG
            res = win.create_file_dialog(
                save_const,
                save_filename=f"BWR-{mapname}-botnav.zip",
                file_types=("ZIP Archives (*.zip)",),
            )
            if not res:
                return {"ok": True, "cancelled": True}
            chosen = res[0] if isinstance(res, (list, tuple)) else str(res)
            target = Path(chosen).resolve()

        if target.suffix.lower() != ".zip":
            target = target.with_suffix(".zip")
        target.parent.mkdir(parents=True, exist_ok=True)
        tmp = target.with_name(target.name + ".tmp")

        entries: list[str] = []
        with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
            for ext in SHIPPING_EXTS:
                src_f = src_dir / f"{mapname}{ext}"
                arc = f"usermaps/{mapname}/botnav/{mapname}{ext}"
                zf.write(src_f, arcname=arc)
                entries.append(arc)
            zf.writestr("INSTALL.txt", _build_install_txt(mapname).encode("utf-8"))
            entries.append("INSTALL.txt")

        os.replace(tmp, target)
        return {
            "ok": True,
            "cancelled": False,
            "map": mapname,
            "zip_path": str(target),
            "entries": entries,
            "size_bytes": target.stat().st_size,
            "validation": validation,
        }

    def clear_temp_cache(self) -> dict[str, Any]:
        with self._bake_lock:
            if self._bake_state["running"]:
                return {"ok": False, "error": "Cannot clear temp cache while a bake is running."}

        work_root = self._effective_work_root()
        if not work_root.exists():
            return {"ok": True, "work_root": str(work_root), "freed_mb": 0.0}

        # CRITICAL: unlink all capture_root_* NTFS junctions FIRST (shallow scan, never rglob)
        # before measuring bytes or removing work_root.
        _cleanup_capture_roots(work_root)
        freed = _safe_dir_size_bytes(work_root)
        _safe_rmtree(work_root)
        return {
            "ok": True,
            "work_root": str(work_root),
            "freed_mb": round(freed / (1024.0 * 1024.0), 2),
        }

    # ------------------------------------------------------------------
    # Signed GitHub Releases Auto-Updater
    # ------------------------------------------------------------------
    def start_background_update_check(self, delay_s: float = 2.0) -> None:
        """Start the 2 s delayed check-only background thread (zero downloads)."""
        self._updater.start_background_check(delay_s=delay_s)

    def get_update_status(self) -> dict[str, Any]:
        return self._updater.status()

    def check_for_updates(self) -> dict[str, Any]:
        return self._updater.check_for_updates(manual=True)

    def update_updater_settings(
        self,
        auto_check: bool | None = None,
        skip_version: str | None = None,
    ) -> dict[str, Any]:
        return self._updater.update_settings(
            auto_check=auto_check,
            skip_version=skip_version,
        )

    def _active_bake_guard(self) -> str | None:
        with self._bake_lock:
            if self._bake_state.get("running"):
                return "A map bake is currently running. Finish or cancel the active bake before installing an update."
        return None

    def _finish_update_shutdown(self) -> None:
        if callable(self._on_shutdown_release):
            try:
                self._on_shutdown_release()
            except Exception:
                pass
        win = self._window
        try:
            self.shutdown()
        except Exception:
            pass
        if win is not None:
            try:
                win.destroy()
            except Exception:
                pass

    def download_and_apply_update(self) -> dict[str, Any]:
        return self._updater.download_and_apply(
            is_busy_guard=self._active_bake_guard,
            on_launch_success=self._finish_update_shutdown,
        )

    def open_external_url(self, url: str) -> dict[str, Any]:
        import webbrowser
        import updater as updater_mod

        try:
            safe = updater_mod.validate_download_url(str(url or ""))
            webbrowser.open(safe)
            return {"ok": True, "url": safe}
        except Exception as exc:
            return {"ok": False, "error": str(exc)}
