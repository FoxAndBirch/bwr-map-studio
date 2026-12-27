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
import games as games_mod  # noqa: E402
import map_names  # noqa: E402

SHIPPING_EXTS = cap_mod.REQUIRED_SHIPPING_EXTS


def _default_work_root(game_id: str = "iw5") -> Path:
    local = os.environ.get("LOCALAPPDATA")
    base = (Path(local) / "BWRMapStudio" / "work") if local else (Path.home() / ".bwr_mapstudio" / "work")
    gid = games_mod.normalize_game_id(game_id)
    return base if gid == "iw5" else (base / gid)


def _game_work_root(work_root_override: Path | None, game_id: str = "iw5") -> Path:
    gid = games_mod.normalize_game_id(game_id)
    if work_root_override is None:
        return _default_work_root(gid).resolve()
    base = Path(work_root_override).resolve()
    if gid == "iw5" or base.name.lower() == gid:
        return base
    return (base / gid).resolve()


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


def _default_map_out_dir(
    mapname: str,
    plut_dir: Path,
    game_dir: Path | None,
    game_id: str = "iw5",
) -> Path:
    adapter = games_mod.get_game(game_id)
    out = adapter.profile.custom_nav_dir(plut_dir, game_dir, mapname)
    assert out is not None
    return out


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
    adapter = games_mod.get_game(args.game)
    prof = adapter.profile
    plut_dir = cap_mod.discover_plutonium_dir(args.plutonium_dir, game_id=prof.game_id)
    game_dir: Path | None = None
    try:
        game_dir = adapter.discover_game_dir(plut_dir, args.game_dir)
    except cap_mod.CaptureError:
        pass
    maps = adapter.discover_maps(plut_dir, game_dir)
    if args.json:
        print(json.dumps({"game": prof.game_id, "plutonium_dir": str(plut_dir), "maps": maps}, indent=2))
        return 0
    if not maps:
        print(f"No {prof.display_name} maps found under {plut_dir / 'storage' / prof.storage_subdir}.")
        return 0
    labels = [m.get("label") or map_names.format_map_label(m["map"], game=prof.game_id) for m in maps]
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
    adapter = games_mod.get_game(args.game)
    prof = adapter.profile
    mapname = cap_mod.require_safe_map_name(args.mapname)
    plut_dir = cap_mod.discover_plutonium_dir(args.plutonium_dir, game_id=prof.game_id)
    game_dir: Path | None = None
    if args.from_capture is None or args.game_dir is not None:
        game_dir = adapter.discover_game_dir(plut_dir, args.game_dir)
    else:
        try:
            game_dir = adapter.discover_game_dir(plut_dir, None)
        except cap_mod.CaptureError:
            game_dir = None

    work_root = _game_work_root(args.work_root, prof.game_id)
    map_work = work_root / mapname
    map_work.mkdir(parents=True, exist_ok=True)
    out_dir = Path(args.out).resolve() if args.out else _default_map_out_dir(mapname, plut_dir, game_dir, prof.game_id)
    progress_stream = sys.stderr if args.json else sys.stdout
    err_log_p = map_work / "last_error.log"

    try:
        bres = adapter.bake_full(
            mapname,
            map_work,
            out_dir,
            plut_dir=plut_dir,
            game_dir=game_dir,
            ff_path=Path(args.ff).resolve() if args.ff else None,
            overrides_path=Path(args.overrides).resolve() if args.overrides else None,
            bin_dir=args.bin_dir,
            workers=args.workers,
            progress_stream=progress_stream,
            from_capture=args.from_capture,
            stem=args.stem,
            port=args.port,
            timeout_s=args.timeout,
            copy_bin=args.copy_bin,
            keep_capture=args.keep_capture,
            dry_run_capture=args.dry_run_capture,
            rpc_port=args.rpc_port,
        )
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
            f"Game: {prof.game_id}\n"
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

    res = bres.to_dict()
    if args.dry_run_capture and "dry_run_spec" in res:
        print(json.dumps(res["dry_run_spec"], indent=2), flush=True)
        return 0
    if args.json:
        print(json.dumps(res, indent=2))
    else:
        _print_readiness(mapname, out_dir, res)
    return 0


def cmd_bake_batch(args: argparse.Namespace) -> int:
    adapter = games_mod.get_game(args.game)
    prof = adapter.profile
    mapnames = [cap_mod.require_safe_map_name(m) for m in args.maps]
    plut_dir = cap_mod.discover_plutonium_dir(args.plutonium_dir, game_id=prof.game_id)
    game_dir = adapter.discover_game_dir(plut_dir, args.game_dir)
    work_root = _game_work_root(args.work_root, prof.game_id)
    work_root.mkdir(parents=True, exist_ok=True)
    progress_stream = sys.stderr if args.json else sys.stdout

    def _out_for(m: str) -> Path:
        if args.out_root:
            return (Path(args.out_root).resolve() / m)
        return _default_map_out_dir(m, plut_dir, game_dir, prof.game_id)

    res = adapter.bake_batch(
        mapnames,
        work_root,
        plut_dir=plut_dir,
        game_dir=game_dir,
        out_dir_fn=_out_for,
        bin_dir=args.bin_dir,
        workers=args.workers,
        progress_stream=progress_stream,
    )
    # Clean up stale last_error.log for every map that succeeded in this batch
    for mp in res.completed:
        err_p = work_root / mp / "last_error.log"
        if err_p.is_file():
            try:
                err_p.unlink()
            except OSError:
                pass
    payload = res.to_dict()
    if args.json:
        print(json.dumps(payload, indent=2))
    else:
        print(f"Batch bake ({prof.display_name}): {len(res.completed)}/{len(mapnames)} succeeded, {len(res.failed)} failed")
        for f in res.failed:
            print(f"  FAIL {f['map']}: {f['error']}", file=sys.stderr)
    return 0 if res.ok else 1


def cmd_repack(args: argparse.Namespace) -> int:
    adapter = games_mod.get_game(args.game)
    prof = adapter.profile
    mapname = cap_mod.require_safe_map_name(args.mapname)
    plut_dir = cap_mod.discover_plutonium_dir(args.plutonium_dir, game_id=prof.game_id)
    game_dir: Path | None = None
    try:
        game_dir = adapter.discover_game_dir(plut_dir, args.game_dir)
    except cap_mod.CaptureError:
        pass

    work_root = _game_work_root(args.work_root, prof.game_id)
    map_work = work_root / mapname
    out_dir = Path(args.out).resolve() if args.out else _default_map_out_dir(mapname, plut_dir, game_dir, prof.game_id)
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

    res = overrides.repack_from_overrides(
        map_work,
        ov_path,
        ff_path=ff_path,
        game_id=prof.game_id,
        plut_dir=plut_dir,
        game_dir=game_dir,
    )
    out_dir.mkdir(parents=True, exist_ok=True)
    for ext in prof.required_exts + prof.optional_exts:
        src_f = prof.resolve_file_for_ext(map_work, mapname, ext)
        if src_f is not None and src_f.is_file():
            shutil.copy2(src_f, out_dir / prof.file_name_for_ext(mapname, ext))
    res["shipping_out_dir"] = str(out_dir)

    if args.json:
        print(json.dumps(res, indent=2))
    else:
        print(f"Repacked {mapname} ({prof.game_id}) -> {out_dir} in {res['timings_s']['total_s']:.2f}s "
              f"(areas={res['area_count']}, portals={res['portal_count']}, "
              f"links={res['links_active']}/{res['links_total']}, obbs={res['obbs_count']})")
        if res["requires_floor_rebake"]:
            print(f"NOTE: extra_seed_points changed -- Requires Floor Re-Bake (run: bwr-bake --game {prof.game_id} bake {mapname})")
    return 0


def cmd_check(args: argparse.Namespace) -> int:
    adapter = games_mod.get_game(args.game)
    prof = adapter.profile
    mapname = cap_mod.require_safe_map_name(args.mapname)
    if args.dir:
        botnav_dir = Path(args.dir).resolve()
    else:
        plut_dir = cap_mod.discover_plutonium_dir(args.plutonium_dir, game_id=prof.game_id)
        game_dir: Path | None = None
        try:
            game_dir = adapter.discover_game_dir(plut_dir, args.game_dir)
        except cap_mod.CaptureError:
            pass
        botnav_dir = _default_map_out_dir(mapname, plut_dir, game_dir, prof.game_id)

    report = adapter.validate_shipping_dir(mapname, botnav_dir)
    report["map"] = mapname
    report["label"] = map_names.format_map_label(mapname, game=prof.game_id)
    report["dir"] = str(botnav_dir)
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(f"CHECK PASS ({prof.display_name}): {report['label']} ({botnav_dir}) -- "
              f"{report['areas']} areas, {report['portals']} portals, {report['bvo1_obbs']} OBBs, "
              f"{report['btz_zones']} zones, {report['btc1_vantages']} vantages, {report['bsk1_domes']} sky domes")
    return 0


def cmd_clean(args: argparse.Namespace) -> int:
    adapter = games_mod.get_game(args.game)
    prof = adapter.profile
    work_root = _game_work_root(args.work_root, prof.game_id)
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
            if prof.game_id == "iw5" and child.name.lower() in games_mod.GAME_ORDER and child.name.lower() != "iw5":
                continue
            for p in list(child.glob("capture_root_*")):
                if p.is_dir() or cap_mod.is_reparse_point(p):
                    cap_mod.remove_capture_root(p)
    if prof.game_id == "iw5" and work_root.is_dir() and any(
        (work_root / gid).exists() for gid in games_mod.GAME_ORDER if gid != "iw5"
    ):
        # Preserve sibling game work subdirs (e.g. work/t4) when cleaning IW5
        for child in list(work_root.iterdir()):
            if child.name.lower() in games_mod.GAME_ORDER and child.name.lower() != "iw5":
                continue
            if child.is_dir() or cap_mod.is_reparse_point(child):
                cap_mod.safe_rmtree(child)
            else:
                try:
                    child.unlink()
                except OSError:
                    pass
    else:
        cap_mod.safe_rmtree(work_root)
    res = {"game": prof.game_id, "work_root": str(work_root), "freed_mb": round(freed / (1024 * 1024), 2)}
    if args.json:
        print(json.dumps(res, indent=2))
    else:
        print(f"Cleaned {work_root} ({res['freed_mb']:.2f} MB freed)")
    return 0


def run_cli_selftest(game_id: str = "iw5") -> int:
    """Offline selftest for cli.py (--game iw5|t4): profile, demonware safety, running-game guard, parser."""
    import tempfile

    adapter = games_mod.get_game(game_id)
    prof = adapter.profile
    assert prof.game_id == games_mod.normalize_game_id(game_id)

    # 1. Exact per-extension filename mapping
    if prof.game_id == "t4":
        assert prof.file_name_for_ext("mp_castle", ".bna") == "mp_castle-v2.bna"
        assert prof.file_name_for_ext("mp_castle", ".bnm1") == "mp_castle-v2.bnm1"
        assert prof.file_name_for_ext("mp_castle", ".bvo1") == "mp_castle.bvo1"
        assert ".bvt1" in prof.optional_exts and prof.supports_water_tiers and prof.supports_tank_corridors
    else:
        assert prof.file_name_for_ext("mp_dome", ".bna") == "mp_dome.bna"
        assert prof.file_name_for_ext("mp_dome", ".bnm1") == "mp_dome.bnm1"
        assert not prof.supports_water_tiers and not prof.supports_tank_corridors

    # 2. Known-bad: external running game refused; owned sandbox PID ignored cleanly
    ext_exe = "t4mp.exe" if prof.game_id == "t4" else "iw5mp.exe"
    try:
        adapter.refuse_if_game_running(probe_fn=lambda: [(4242, ext_exe)])
        raise AssertionError(f"Expected CaptureError when external {ext_exe} is running")
    except cap_mod.CaptureError:
        pass
    # Owned sandbox PID must NOT self-refuse (bake-batch Map #2 safety)
    adapter.refuse_if_game_running(ignore_pids={4242}, probe_fn=lambda: [(4242, ext_exe)])

    # 3. Map discovery + stock vs custom separation + demonware NEVER touched
    with tempfile.TemporaryDirectory(prefix=f"bwr_cli_selftest_{prof.game_id}_") as td:
        root = Path(td)
        plut = root / "Plutonium"
        (plut / "bin").mkdir(parents=True)
        (plut / "games").mkdir(parents=True)
        (plut / "bin" / "plutonium-bootstrapper-win32.exe").write_bytes(b"MZ")
        (plut / "games" / ("t4mp.exe" if prof.game_id == "t4" else "iw5mp.exe")).write_bytes(b"MZ")
        # Verify single-game Plutonium discovery (WaW-only works without iw5mp.exe, and vice versa)
        assert cap_mod.discover_plutonium_dir(plut, game_id=prof.game_id) == plut.resolve()
        assert cap_mod.discover_plutonium_dir(plut) == plut.resolve()
        other_gid = "iw5" if prof.game_id == "t4" else "t4"
        try:
            cap_mod.discover_plutonium_dir(plut, game_id=other_gid)
            raise AssertionError(f"Expected CaptureError when requesting {other_gid} on {prof.game_id}-only dir")
        except cap_mod.CaptureError:
            pass
        # Create storage/demonware sentinel; verify discovery never inspects it
        dw = plut / "storage" / "demonware"
        dw.mkdir(parents=True)
        (dw / "secret_sentinel.bin").write_bytes(b"DO_NOT_TOUCH")

        gdir = root / "Game"
        (gdir / "zone" / "english").mkdir(parents=True)
        if prof.game_id == "t4":
            (gdir / "zone" / "english" / "mp_castle.ff").write_bytes(b"IWffu100")
            st_dir = plut / "storage" / "t4" / "botnav" / "mp_castle"
            st_dir.mkdir(parents=True)
            (st_dir / "mp_castle-v2.bna").write_bytes(b"BNA1")
            um_custom = plut / "storage" / "t4" / "usermaps" / "mp_custom_waw"
            um_custom.mkdir(parents=True)
            (um_custom / "mp_custom_waw.ff").write_bytes(b"IWffu100")
            found = adapter.discover_maps(plut, gdir)
            by_m = {r["map"]: r for r in found}
            assert "mp_castle" in by_m and by_m["mp_castle"]["builtin_baked"] is True
            assert "mp_custom_waw" in by_m and by_m["mp_custom_waw"]["from_usermaps"] is True
            assert prof.stock_nav_dir(plut, "mp_castle") != prof.custom_nav_dir(plut, gdir, "mp_castle")
        else:
            (gdir / "zone" / "english" / "mp_dome.ff").write_bytes(b"IWff")
            um = plut / "storage" / "iw5" / "usermaps" / "mp_custom_mw3"
            um.mkdir(parents=True)
            (um / "mp_custom_mw3.ff").write_bytes(b"IWff")
            found = adapter.discover_maps(plut, gdir)
            by_m = {r["map"]: r for r in found}
            assert "mp_custom_mw3" in by_m

        # Parser handles --game + bake-batch
        ap = build_parser()
        pa = ap.parse_args(["--game", prof.game_id, "bake-batch", "mp_castle", "mp_makin"])
        assert pa.game == prof.game_id and pa.command == "bake-batch" and pa.maps == ["mp_castle", "mp_makin"]

    print(f"[PASS] cli --game {prof.game_id} --selftest: profile, filename map, demonware isolation, running-game & ignore_pids guard, bake-batch parser OK")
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
    ap.add_argument(
        "--game",
        default="iw5",
        choices=games_mod.GAME_ORDER,
        help=f"Target Plutonium game id ({' or '.join(games_mod.GAME_ORDER)}; default iw5)",
    )
    ap.add_argument("--plutonium-dir", type=Path, default=None, help="Override Plutonium root folder")
    ap.add_argument("--game-dir", type=Path, default=None, help="Override game folder (zone/<lang>/)")
    ap.add_argument("--work-root", type=Path, default=None, help="Override work/cache directory")
    ap.add_argument("--bin-dir", type=Path, default=None, help="Override bundled host binaries directory")
    ap.add_argument("--json", action="store_true", help="Emit JSON output")
    ap.add_argument("--check-update", action="store_true", help="Check GitHub Releases for a newer signed BWR Map Studio release")
    ap.add_argument("--selftest", action="store_true", help="Run offline multi-game CLI selftest")

    sub = ap.add_subparsers(dest="command", required=False)

    sub.add_parser("list", help="List installed maps with baked/unbaked status")

    p_bake = sub.add_parser("bake", help="Capture and bake a map into usermaps/<map>/botnav/")
    p_bake.add_argument("mapname", help="Map name (e.g. mp_compact or mp_castle)")
    p_bake.add_argument("--from-capture", type=Path, default=None, help="Bake from an existing capture directory (IW5)")
    p_bake.add_argument("--stem", default=None, help="Capture file stem (auto-detected if omitted)")
    p_bake.add_argument("--ff", type=Path, default=None, help="Explicit path to <mapname>.ff")
    p_bake.add_argument("--out", type=Path, default=None, help="Output folder (default: usermaps/<map>/botnav/)")
    p_bake.add_argument("--overrides", type=Path, default=None, help="Optional botnav_overrides.json")
    p_bake.add_argument("--keep-capture", action="store_true", help="Keep raw capture files after baking")
    p_bake.add_argument("--copy-bin", action="store_true", help="Copy bin/ instead of junctioning during capture")
    p_bake.add_argument("--dry-run-capture", action="store_true", help="Run capture preflight & sandbox prep only")
    p_bake.add_argument("--port", type=int, default=28995, help="Local UDP port for isolated capture server")
    p_bake.add_argument("--rpc-port", type=int, default=None, help="Connect to an existing T4 navmeasure RPC port")
    p_bake.add_argument("--timeout", type=float, default=45.0, help="Capture timeout in seconds")
    p_bake.add_argument("--workers", type=int, default=4, help="Worker count for native trace baking")

    p_bb = sub.add_parser("bake-batch", help="Batch-bake multiple maps (single persistent RPC host on T4)")
    p_bb.add_argument("maps", nargs="+", help="Map names to bake sequentially")
    p_bb.add_argument("--out-root", type=Path, default=None, help="Optional root directory for per-map outputs")
    p_bb.add_argument("--workers", type=int, default=4, help="Worker count for native trace baking")

    p_rep = sub.add_parser("repack", help="Fast offline repack using repack_cache.npz + botnav_overrides.json")
    p_rep.add_argument("mapname", help="Map name")
    p_rep.add_argument("--overrides", type=Path, default=None, help="Path to botnav_overrides.json")
    p_rep.add_argument("--out", type=Path, default=None, help="Output folder (default: usermaps/<map>/botnav/)")
    p_rep.add_argument("--ff", type=Path, default=None, help="Optional explicit <mapname>.ff path")

    p_chk = sub.add_parser("check", help="Validate all 6 shipping files for a map")
    p_chk.add_argument("mapname", help="Map name")
    p_chk.add_argument("--dir", type=Path, default=None, help="Explicit botnav folder to validate")

    sub.add_parser("clean", help="Remove temporary BWRMapStudio work caches for the selected game")
    return ap


def main(argv: list[str] | None = None) -> int:
    _enable_line_buffering()
    ap = build_parser()
    args = ap.parse_args(argv)
    try:
        if args.selftest:
            return run_cli_selftest(args.game)
        if args.check_update:
            return cmd_check_update(args)
        if not args.command:
            ap.error("the following arguments are required: command")
            return 2
        if args.command == "list":
            return cmd_list(args)
        if args.command == "bake":
            return cmd_bake(args)
        if args.command == "bake-batch":
            return cmd_bake_batch(args)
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
