"""BWR Map Studio Mapper CLI (bwr-bake.exe) — Stage 2.2.

Subcommands:
  bwr-bake list                    List installed usermaps/mp_* and bake status
  bwr-bake bake <mapname>          Capture (or --from-capture), bake 6 files, auto-purge raw capture
  bwr-bake repack <mapname>        Fast offline link (~0.25s) / foliage (~2.2s) override repack
  bwr-bake check <mapname>         Validate all 6 shipping files' magic/version/hash bindings
  bwr-bake clean                   Clear BWRMapStudio temporary work caches
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import struct
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
if getattr(sys, "frozen", False):
    _BUNDLE_ROOT = Path(sys._MEIPASS)  # type: ignore[attr-defined]
else:
    _BUNDLE_ROOT = HERE.parents[1]
    for _p in (
        HERE,
        _BUNDLE_ROOT / "tools",
        _BUNDLE_ROOT / "tools" / "enginehost",
        _BUNDLE_ROOT / "tools" / "plugin",
        _BUNDLE_ROOT / "tools" / "navbake",
        _BUNDLE_ROOT / "tools" / "navbake" / "poly",
    ):
        if str(_p) not in sys.path:
            sys.path.insert(0, str(_p))

import capture as cap_mod  # noqa: E402
import map_names  # noqa: E402

SHIPPING_EXTS = cap_mod.REQUIRED_SHIPPING_EXTS


def _default_work_root() -> Path:
    local = os.environ.get("LOCALAPPDATA")
    if local:
        return Path(local) / "BWRMapStudio" / "work"
    return Path.home() / ".bwr_mapstudio" / "work"


def _resolve_bundled_bins(bin_dir_override: Path | None = None) -> dict[str, Path]:
    """Locate nhost.exe, s1host.exe, bwmapcap.dll, and bwmapcap_spawn.gsc."""
    roots: list[Path] = []
    if bin_dir_override is not None:
        roots.append(Path(bin_dir_override).resolve())
    if getattr(sys, "frozen", False):
        roots.append(Path(sys._MEIPASS) / "bin")  # type: ignore[attr-defined]
        roots.append(Path(sys.executable).resolve().parent / "bin")
    roots.append(HERE / "bin")
    roots.append(HERE)

    out: dict[str, Path] = {}
    for name in ("nhost.exe", "s1host.exe", "bwmapcap.dll", "bwmapcap_spawn.gsc"):
        for r in roots:
            cand = r / name
            if cand.is_file():
                out[name] = cand.resolve()
                break
    return out


def _detect_capture_stem(capture_dir: Path, stem_override: str | None = None) -> str:
    if stem_override:
        return stem_override
    cands = sorted(capture_dir.glob("*.data.bin"))
    if not cands:
        cands = sorted(capture_dir.glob("*.data.bin.zst"))
    if not cands:
        raise cap_mod.CaptureError(f"No *.data.bin capture file found in {capture_dir}")
    # Prefer cap_02_move or k01 if multiple present
    stems = [p.name.split(".data.bin")[0] for p in cands]
    for pref in ("cap_02_move", "k01"):
        if pref in stems:
            return pref
    return stems[0]


def _default_map_out_dir(mapname: str, plut_dir: Path, game_dir: Path | None) -> Path:
    for root in (plut_dir / "storage" / "iw5" / "usermaps", (game_dir / "usermaps") if game_dir else None):
        if root is not None and (root / mapname).is_dir():
            return (root / mapname / "botnav").resolve()
    return (plut_dir / "storage" / "iw5" / "usermaps" / mapname / "botnav").resolve()


def _dir_size_bytes(path: Path) -> int:
    """Sum file bytes under path without EVER descending into NTFS junctions or symlinks."""
    if not path.exists() or cap_mod.is_reparse_point(path):
        return 0
    total = 0
    for dp, dns, fns in os.walk(path, followlinks=False):
        dp_path = Path(dp)
        dns[:] = [d for d in dns if not cap_mod.is_reparse_point(dp_path / d)]
        for fn in fns:
            fp = dp_path / fn
            if cap_mod.is_reparse_point(fp):
                continue
            try:
                total += fp.stat().st_size
            except OSError:
                pass
    return total


def _enable_line_buffering() -> None:
    for stream in (sys.stdout, sys.stderr):
        reconf = getattr(stream, "reconfigure", None)
        if callable(reconf):
            try:
                reconf(line_buffering=True)
            except Exception:
                pass


def _emit_stage(idx: int, total: int, label: str, *, stream: Any = None) -> None:
    out = sys.stdout if stream is None else stream
    if out is not None:
        print(f"STAGE {idx}/{total} {label}", file=out, flush=True)


def _print_readiness(mapname: str, out_dir: Path, res: dict[str, Any]) -> None:
    rdy = res.get("readiness") or {}
    cnt = rdy.get("counts") or {}
    tm = res.get("timings_s") or {}
    warns = rdy.get("warnings") or []
    print(f"\n=== BWR Map Studio Readiness: {map_names.format_map_label(mapname)} ===")
    print(f"  Status        : {'READY' if rdy.get('ready') else 'NEEDS ATTENTION'}")
    print(f"  Output folder : {out_dir}")
    print(f"  Spawns        : {rdy.get('spawn_connected', 0)}/{rdy.get('spawn_snapped', 0)} connected "
          f"({rdy.get('spawn_connectivity_pct', 0.0):.1f}%), {rdy.get('spawn_total', 0)} total")
    print(f"  Navmesh       : {cnt.get('areas', 0)} areas, {cnt.get('portals', 0)} portals, "
          f"{cnt.get('links_active', 0)} links ({cnt.get('links_by_kind', {})}), {cnt.get('zones', 0)} zones")
    print(f"  Repack cache  : {res.get('repack_cache_mb', 0.0):.2f} MB")
    print(f"  Bake time     : {tm.get('total_min', 0.0):.2f} min ({tm.get('total_s', 0.0):.1f} s)")
    if warns:
        print(f"  Warnings ({len(warns)}):")
        for w in warns[:5]:
            print(f"    - {w.get('kind')}: {w.get('message')} at {w.get('pos')}")


def _configure_engine_exe(plut_dir: Path) -> Path:
    import ehproto as ep

    exe = (plut_dir / "games" / "iw5mp.exe").resolve()
    if not exe.is_file():
        raise cap_mod.CaptureError(f"Missing IW5 binary at {exe}")
    ep.EXE = exe
    return exe


def cmd_list(args: argparse.Namespace) -> int:
    plut_dir = cap_mod.discover_plutonium_dir(args.plutonium_dir)
    game_dir: Path | None = None
    try:
        game_dir = cap_mod.discover_game_dir(plut_dir, args.game_dir)
    except cap_mod.CaptureError:
        pass
    maps = cap_mod.list_usermaps(plut_dir, game_dir)
    if args.json:
        print(json.dumps({"plutonium_dir": str(plut_dir), "maps": maps}, indent=2))
        return 0
    if not maps:
        print(f"No usermaps/mp_* found under {plut_dir / 'storage/iw5/usermaps'}.")
        return 0
    labels = [m.get("label") or map_names.format_map_label(m["map"]) for m in maps]
    col_w = max(26, max(len(lbl) for lbl in labels) + 2)
    print(f"{'MAP':{col_w}s} {'STATUS':10s} {'FILES':9s} {'OVERRIDES':10s}")
    print("-" * (col_w + 32))
    for m, lbl in zip(maps, labels):
        if m.get("custom_baked"):
            st = "BAKED"
        elif m.get("builtin_baked"):
            st = "BUILTIN"
        elif m["baked"]:
            st = "BAKED"
        else:
            st = "UNBAKED"
        ov = "yes" if m["has_overrides"] else "no"
        files_s = "built-in" if (st == "BUILTIN" and m["present_files"] == 0) else f"{m['present_files']}/6"
        print(f"{lbl:{col_w}s} {st:10s} {files_s:9s} {ov:10s}")
    return 0


def cmd_bake(args: argparse.Namespace) -> int:
    mapname = cap_mod.require_safe_map_name(args.mapname)
    plut_dir = cap_mod.discover_plutonium_dir(args.plutonium_dir)
    game_dir: Path | None = None
    if args.from_capture is None or args.game_dir is not None:
        game_dir = cap_mod.discover_game_dir(plut_dir, args.game_dir)
    else:
        try:
            game_dir = cap_mod.discover_game_dir(plut_dir, None)
        except cap_mod.CaptureError:
            game_dir = None

    ff_path = Path(args.ff).resolve() if args.ff else cap_mod.find_map_ff(mapname, plut_dir, game_dir)
    work_root = Path(args.work_root).resolve() if args.work_root else _default_work_root()
    map_work = work_root / mapname
    map_work.mkdir(parents=True, exist_ok=True)
    out_dir = Path(args.out).resolve() if args.out else _default_map_out_dir(mapname, plut_dir, game_dir)

    bins = _resolve_bundled_bins(args.bin_dir)
    nhost_exe = bins.get("nhost.exe")
    s1host_exe = bins.get("s1host.exe")
    if not nhost_exe or not s1host_exe:
        raise cap_mod.CaptureError(
            "Bundled nhost.exe / s1host.exe not found. Pass --bin-dir <dir> or run frozen bwr-bake.exe."
        )
    _configure_engine_exe(plut_dir)

    progress_stream = sys.stderr if args.json else sys.stdout
    capture_root: Path | None = None
    if args.from_capture is not None:
        _emit_stage(1, 8, "Loading saved map capture...", stream=progress_stream)
        cap_dir = Path(args.from_capture).resolve()
        stem = _detect_capture_stem(cap_dir, args.stem)
    else:
        bwmapcap_dll = bins.get("bwmapcap.dll")
        spawn_gsc = bins.get("bwmapcap_spawn.gsc")
        if not bwmapcap_dll or not spawn_gsc:
            raise cap_mod.CaptureError("Bundled bwmapcap.dll / bwmapcap_spawn.gsc not found.")
        assert game_dir is not None
        if not args.dry_run_capture:
            _emit_stage(1, 8, "Capturing map geometry...", stream=progress_stream)
        capture_root = map_work / f"capture_root_{int(time.time())}"
        spec = cap_mod.run_isolated_capture(
            mapname=mapname,
            plutonium_dir=plut_dir,
            game_dir=game_dir,
            bwmapcap_dll=bwmapcap_dll,
            spawn_gsc=spawn_gsc,
            capture_root=capture_root,
            port=args.port,
            timeout_s=args.timeout,
            copy_bin=args.copy_bin,
            dry_run=args.dry_run_capture,
            progress_stream=progress_stream,
        )
        if args.dry_run_capture:
            cap_mod.remove_capture_root(capture_root)
            print(json.dumps(spec, indent=2), flush=True)
            return 0
        cap_dir = Path(spec["capture_dir"])
        stem = str(spec["stem"])

    import pipeline

    ov_path: Path | None = Path(args.overrides).resolve() if args.overrides else None
    if ov_path is None:
        for cand in (out_dir / "botnav_overrides.json", map_work / "botnav_overrides.json"):
            if cand.is_file():
                ov_path = cand
                break

    err_log_p = map_work / "last_error.log"
    try:
        res = pipeline.bake_map(
            mapname,
            cap_dir,
            stem,
            ff_path,
            map_work,
            nhost_exe=nhost_exe,
            s1host_exe=s1host_exe,
            workers=args.workers,
            overrides_path=ov_path,
            progress_stream=progress_stream,
        )
        # Copy the 6 shipping files into out_dir (default: usermaps/<mapname>/botnav/)
        out_dir.mkdir(parents=True, exist_ok=True)
        for ext in SHIPPING_EXTS:
            shutil.copy2(map_work / f"{mapname}{ext}", out_dir / f"{mapname}{ext}")
        print(f"Saved 6 shipping files to {out_dir}", file=progress_stream, flush=True)
        if err_log_p.is_file():
            try:
                err_log_p.unlink()
            except OSError:
                pass
    except Exception as exc:
        import traceback

        tb_text = traceback.format_exc()
        log_body = (
            f"BWR Map Studio Bake Failure\n"
            f"Map: {mapname}\n"
            f"Time (UTC): {time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())}\n"
            f"Error: {exc}\n\n"
            f"{tb_text}"
        )
        try:
            err_log_p.write_text(log_body, encoding="utf-8", newline="\n")
        except OSError:
            pass
        raise
    finally:
        # Auto-purge raw capture_root + heavy intermediate scratch unless --keep-capture
        if not args.keep_capture:
            if capture_root is not None and capture_root.exists():
                cap_mod.remove_capture_root(capture_root)
            scratch = map_work / "work"
            if scratch.exists():
                shutil.rmtree(scratch, ignore_errors=True)

    res["shipping_out_dir"] = str(out_dir)
    res["work_dir"] = str(map_work)
    res["purged_raw_capture"] = not bool(args.keep_capture)
    if args.json:
        print(json.dumps(res, indent=2))
    else:
        _print_readiness(mapname, out_dir, res)
    return 0


def cmd_repack(args: argparse.Namespace) -> int:
    mapname = cap_mod.require_safe_map_name(args.mapname)
    plut_dir = cap_mod.discover_plutonium_dir(args.plutonium_dir)
    game_dir: Path | None = None
    try:
        game_dir = cap_mod.discover_game_dir(plut_dir, args.game_dir)
    except cap_mod.CaptureError:
        pass

    work_root = Path(args.work_root).resolve() if args.work_root else _default_work_root()
    map_work = work_root / mapname
    out_dir = Path(args.out).resolve() if args.out else _default_map_out_dir(mapname, plut_dir, game_dir)
    ff_path = Path(args.ff).resolve() if args.ff else None

    ov_path: Path | None = Path(args.overrides).resolve() if args.overrides else None
    if ov_path is None:
        for cand in (out_dir / "botnav_overrides.json", map_work / "botnav_overrides.json"):
            if cand.is_file():
                ov_path = cand
                break
    if ov_path is None or not ov_path.is_file():
        raise cap_mod.CaptureError(
            f"No botnav_overrides.json found for '{mapname}'. Pass --overrides <path>."
        )

    import overrides

    res = overrides.repack_from_overrides(map_work, ov_path, ff_path=ff_path)
    out_dir.mkdir(parents=True, exist_ok=True)
    for ext in SHIPPING_EXTS:
        shutil.copy2(map_work / f"{mapname}{ext}", out_dir / f"{mapname}{ext}")
    res["shipping_out_dir"] = str(out_dir)

    if args.json:
        print(json.dumps(res, indent=2))
    else:
        print(f"Repacked {mapname} -> {out_dir} in {res['timings_s']['total_s']:.2f}s "
              f"(areas={res['area_count']}, portals={res['portal_count']}, "
              f"links={res['links_active']}/{res['links_total']}, obbs={res['obbs_count']})")
        if res["requires_floor_rebake"]:
            print(f"NOTE: extra_seed_points changed -- Requires Floor Re-Bake (run: bwr-bake bake {mapname})")
    return 0


def cmd_check(args: argparse.Namespace) -> int:
    mapname = cap_mod.require_safe_map_name(args.mapname)
    if args.dir:
        botnav_dir = Path(args.dir).resolve()
    else:
        plut_dir = cap_mod.discover_plutonium_dir(args.plutonium_dir)
        game_dir: Path | None = None
        try:
            game_dir = cap_mod.discover_game_dir(plut_dir, args.game_dir)
        except cap_mod.CaptureError:
            pass
        botnav_dir = _default_map_out_dir(mapname, plut_dir, game_dir)

    missing = [ext for ext in SHIPPING_EXTS if not (botnav_dir / f"{mapname}{ext}").is_file()]
    if missing:
        raise cap_mod.CaptureError(f"Missing shipping file(s) in {botnav_dir}: {missing}")

    import areafile
    import bake_btc1
    import bake_sky
    import bnm1
    import btz as btz_mod
    import extract_bvo1

    bna_p = botnav_dir / f"{mapname}.bna"
    bnm1_p = botnav_dir / f"{mapname}.bnm1"
    bvo1_p = botnav_dir / f"{mapname}.bvo1"
    btz_p = botnav_dir / f"{mapname}.btz"
    btc1_p = botnav_dir / f"{mapname}.btc1"
    bsk1_p = botnav_dir / f"{mapname}.bsk1"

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

    report = {
        "map": mapname,
        "display_name": map_names.display_name(mapname),
        "label": map_names.format_map_label(mapname),
        "dir": str(botnav_dir),
        "valid": True,
        "bna_version": int(bna_info["version"]),
        "areas": len(bna_parsed["areas"]),
        "portals": len(bna_parsed["portals"]),
        "links": len(bna_parsed.get("links", [])),
        "bnm1_rows": int(bnm1_info.get("row_count", len(bnm1_info.get("rows", [])))),
        "bvo1_obbs": len(bvo_obbs),
        "btz_zones": len(btz_info["zones"]),
        "btc1_low_cover": len(btc1_info["low_cover"]),
        "btc1_vantages": len(btc1_info.get("vantages", [])),
        "bsk1_domes": len(bsk1_info.get("domes", [])),
    }
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(f"CHECK PASS: {map_names.format_map_label(mapname)} ({botnav_dir}) -- "
              f"{report['areas']} areas, {report['portals']} portals, {report['bvo1_obbs']} OBBs, "
              f"{report['btz_zones']} zones, {report['btc1_vantages']} vantages, {report['bsk1_domes']} sky domes")
    return 0


def cmd_clean(args: argparse.Namespace) -> int:
    work_root = Path(args.work_root).resolve() if args.work_root else _default_work_root()
    if not work_root.exists() and not cap_mod.is_reparse_point(work_root):
        print(f"Already clean: {work_root}")
        return 0
    # Measure real bytes only (never descends into NTFS junctions / symlinks)
    freed = _dir_size_bytes(work_root)
    # Shallow scan ONLY (never rglob across junctions) to unlink leftover capture_root_* first
    if not cap_mod.is_reparse_point(work_root) and work_root.is_dir():
        for p in list(work_root.glob("capture_root_*")):
            if p.is_dir() or cap_mod.is_reparse_point(p):
                cap_mod.remove_capture_root(p)
        for child in list(work_root.iterdir()):
            if cap_mod.is_reparse_point(child) or not child.is_dir():
                continue
            for p in list(child.glob("capture_root_*")):
                if p.is_dir() or cap_mod.is_reparse_point(p):
                    cap_mod.remove_capture_root(p)
    cap_mod.safe_rmtree(work_root)
    res = {"work_root": str(work_root), "freed_mb": round(freed / (1024 * 1024), 2)}
    if args.json:
        print(json.dumps(res, indent=2))
    else:
        print(f"Cleaned {work_root} ({res['freed_mb']:.2f} MB freed)")
    return 0


def cmd_check_update(args: argparse.Namespace) -> int:
    """Explicit opt-in CLI update check (zero network calls during normal bakes)."""
    import updater as updater_mod

    mgr = updater_mod.UpdaterManager(prefer_cli=True)
    st = mgr.check_for_updates(manual=True)
    if args.json:
        print(json.dumps(st, indent=2))
    else:
        inst = st.get("installed_version", "?")
        if st.get("error"):
            print(f"Update check failed (installed v{inst}): {st['error']}", file=sys.stderr)
            return 1
        if st.get("available"):
            ver = st.get("latest_version", "")
            sz_mb = float(st.get("size_bytes") or 0) / (1024.0 * 1024.0)
            print(f"Update available: BWR Map Studio v{ver} (installed v{inst}, {sz_mb:.1f} MB)")
            if st.get("summary"):
                print(f"  Summary : {st['summary']}")
            print(f"  Download: {st.get('download_url') or st.get('release_url')}")
            print(f"  Release : {st.get('release_url')}")
        else:
            print(f"BWR Map Studio CLI is up to date (v{inst}).")
    return 1 if st.get("error") else 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="bwr-bake", description="BWR Map Studio Mapper CLI")
    ap.add_argument("--plutonium-dir", type=Path, default=None, help="Override Plutonium root folder")
    ap.add_argument("--game-dir", type=Path, default=None, help="Override MW3 game folder (zone/<lang>/)")
    ap.add_argument("--work-root", type=Path, default=None, help="Override work/cache directory")
    ap.add_argument("--bin-dir", type=Path, default=None, help="Override bundled host binaries directory")
    ap.add_argument("--json", action="store_true", help="Emit JSON output")
    ap.add_argument("--check-update", action="store_true", help="Check GitHub Releases for a newer signed BWR Map Studio release")

    sub = ap.add_subparsers(dest="command", required=False)

    sub.add_parser("list", help="List installed usermaps/mp_* with baked/unbaked status")

    p_bake = sub.add_parser("bake", help="Capture and bake a custom map into usermaps/<map>/botnav/")
    p_bake.add_argument("mapname", help="Map name (e.g. mp_compact or mp_nuketown-v2)")
    p_bake.add_argument("--from-capture", type=Path, default=None, help="Bake from an existing capture directory")
    p_bake.add_argument("--stem", default=None, help="Capture file stem (auto-detected if omitted)")
    p_bake.add_argument("--ff", type=Path, default=None, help="Explicit path to <mapname>.ff")
    p_bake.add_argument("--out", type=Path, default=None, help="Output folder (default: usermaps/<map>/botnav/)")
    p_bake.add_argument("--overrides", type=Path, default=None, help="Optional botnav_overrides.json")
    p_bake.add_argument("--keep-capture", action="store_true", help="Keep raw capture files after baking")
    p_bake.add_argument("--copy-bin", action="store_true", help="Copy bin/ instead of junctioning during capture")
    p_bake.add_argument("--dry-run-capture", action="store_true", help="Run capture preflight & sandbox prep only")
    p_bake.add_argument("--port", type=int, default=28995, help="Local UDP port for isolated capture server")
    p_bake.add_argument("--timeout", type=float, default=45.0, help="Capture timeout in seconds")
    p_bake.add_argument("--workers", type=int, default=4, help="Worker count for native trace baking")

    p_rep = sub.add_parser("repack", help="Fast offline repack using repack_cache.npz + botnav_overrides.json")
    p_rep.add_argument("mapname", help="Map name")
    p_rep.add_argument("--overrides", type=Path, default=None, help="Path to botnav_overrides.json")
    p_rep.add_argument("--out", type=Path, default=None, help="Output folder (default: usermaps/<map>/botnav/)")
    p_rep.add_argument("--ff", type=Path, default=None, help="Optional explicit <mapname>.ff path")

    p_chk = sub.add_parser("check", help="Validate all 6 shipping files for a map")
    p_chk.add_argument("mapname", help="Map name")
    p_chk.add_argument("--dir", type=Path, default=None, help="Explicit botnav folder to validate")

    sub.add_parser("clean", help="Remove temporary BWRMapStudio work caches")
    return ap


def main(argv: list[str] | None = None) -> int:
    _enable_line_buffering()
    ap = build_parser()
    args = ap.parse_args(argv)
    try:
        if args.check_update:
            return cmd_check_update(args)
        if not args.command:
            ap.error("the following arguments are required: command")
            return 2
        if args.command == "list":
            return cmd_list(args)
        if args.command == "bake":
            return cmd_bake(args)
        if args.command == "repack":
            return cmd_repack(args)
        if args.command == "check":
            return cmd_check(args)
        if args.command == "clean":
            return cmd_clean(args)
        ap.error(f"Unknown command: {args.command}")
        return 2
    except (cap_mod.CaptureError, FileNotFoundError, ValueError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
