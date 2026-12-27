"""MW3 (Plutonium IW5) GameProfile & GameBakerAdapter.

Wraps the shipping v1.0.3 offline pipeline (capture.py + pipeline.py + layer1_bake.py)
completely untouched so MW3 behavior stays 100% bit-identical.
"""

from __future__ import annotations

import shutil
import struct
import time
from pathlib import Path
from typing import Any, Callable, Sequence

import capture as cap_mod
import map_names

from .base import (
    ALL_KNOWN_GAME_EXES,
    BakeResult,
    BatchBakeResult,
    GameProfile,
    find_running_processes_by_name,
    refuse_if_external_game_running,
)

IW5_PROFILE = GameProfile(
    game_id="iw5",
    display_name="MW3 (IW5)",
    short_name="MW3",
    bootstrapper_target="iw5mp",
    game_exe_names=("iw5mp.exe", "plutonium-bootstrapper-win32.exe"),
    storage_subdir="iw5",
    required_exts=cap_mod.REQUIRED_SHIPPING_EXTS,
    optional_exts=(),
    v2_suffixed_exts=(),
    supports_water_tiers=False,
    supports_tank_corridors=False,
    uses_live_rpc_batch=False,
    stock_nav_rel="plugins/bwded/data",
    game_dir_label="MW3 Game Folder (zone/<lang>/)",
    game_dir_placeholder=r"Steam\steamapps\common\Call of Duty Modern Warfare 3",
)


class IW5BakerAdapter:
    """Thin adapter delegating MW3 operations directly to capture.py and pipeline.py."""

    profile: GameProfile = IW5_PROFILE

    def discover_game_dir(self, plut_dir: Path | None, override: Path | None = None) -> Path:
        return cap_mod.discover_game_dir(plut_dir if plut_dir is not None else Path("."), override)

    def discover_maps(self, plut_dir: Path | None, game_dir: Path | None = None) -> list[dict[str, Any]]:
        if plut_dir is None:
            return []
        return cap_mod.list_usermaps(plut_dir, game_dir)

    def find_map_ff(self, mapname: str, plut_dir: Path | None, game_dir: Path | None = None) -> Path | None:
        if plut_dir is None and game_dir is None:
            return None
        try:
            return cap_mod.find_map_ff(mapname, plut_dir if plut_dir is not None else Path("."), game_dir)
        except cap_mod.CaptureError:
            return None

    def find_running_game_processes(
        self,
        *,
        ignore_pids: set[int] | None = None,
    ) -> list[tuple[int, str]]:
        return find_running_processes_by_name(self.profile.game_exe_names, ignore_pids=ignore_pids)

    def refuse_if_game_running(
        self,
        *,
        ignore_pids: set[int] | None = None,
        probe_fn: Callable[[], list[tuple[int, str]]] | None = None,
    ) -> None:
        refuse_if_external_game_running(ALL_KNOWN_GAME_EXES, ignore_pids=ignore_pids, probe_fn=probe_fn)

    def bake_full(
        self,
        mapname: str,
        work_dir: Path,
        out_dir: Path,
        *,
        plut_dir: Path,
        game_dir: Path | None = None,
        ff_path: Path | None = None,
        overrides_path: Path | None = None,
        bin_dir: Path | None = None,
        workers: int = 4,
        progress_stream: Any = None,
        from_capture: Path | None = None,
        stem: str | None = None,
        port: int = 28995,
        timeout_s: float = 45.0,
        copy_bin: bool = False,
        keep_capture: bool = False,
        dry_run_capture: bool = False,
        **kwargs: Any,
    ) -> BakeResult:
        import cli as cli_mod
        import pipeline

        mapname = cap_mod.require_safe_map_name(mapname)
        eff_ff = Path(ff_path).resolve() if ff_path else cap_mod.find_map_ff(mapname, plut_dir, game_dir)
        work_dir = Path(work_dir).resolve()
        work_dir.mkdir(parents=True, exist_ok=True)
        out_dir = Path(out_dir).resolve()

        bins = cli_mod._resolve_bundled_bins(bin_dir)
        nhost_exe = bins.get("nhost.exe")
        s1host_exe = bins.get("s1host.exe")
        if not nhost_exe or not s1host_exe:
            raise cap_mod.CaptureError(
                "Bundled nhost.exe / s1host.exe not found. Pass --bin-dir <dir> or run frozen bwr-bake.exe."
            )
        cli_mod._configure_engine_exe(plut_dir)

        capture_root: Path | None = None
        if from_capture is not None:
            cli_mod._emit_stage(1, 8, "Loading saved map capture...", stream=progress_stream)
            cap_dir = Path(from_capture).resolve()
            cap_stem = cli_mod._detect_capture_stem(cap_dir, stem)
        else:
            bwmapcap_dll = bins.get("bwmapcap.dll")
            spawn_gsc = bins.get("bwmapcap_spawn.gsc")
            if not bwmapcap_dll or not spawn_gsc:
                raise cap_mod.CaptureError("Bundled bwmapcap.dll / bwmapcap_spawn.gsc not found.")
            if game_dir is None:
                game_dir = self.discover_game_dir(plut_dir, None)
            if not dry_run_capture:
                cli_mod._emit_stage(1, 8, "Capturing map geometry...", stream=progress_stream)
            capture_root = work_dir / f"capture_root_{int(time.time())}"
            spec = cap_mod.run_isolated_capture(
                mapname=mapname,
                plutonium_dir=plut_dir,
                game_dir=game_dir,
                bwmapcap_dll=bwmapcap_dll,
                spawn_gsc=spawn_gsc,
                capture_root=capture_root,
                port=port,
                timeout_s=timeout_s,
                copy_bin=copy_bin,
                dry_run=dry_run_capture,
                progress_stream=progress_stream,
            )
            if dry_run_capture:
                cap_mod.remove_capture_root(capture_root)
                return BakeResult(
                    ok=True,
                    map=mapname,
                    game_id="iw5",
                    work_dir=work_dir,
                    out_dir=out_dir,
                    extra={"dry_run_spec": spec},
                )
            cap_dir = Path(spec["capture_dir"])
            cap_stem = str(spec["stem"])

        ov_path: Path | None = Path(overrides_path).resolve() if overrides_path else None
        if ov_path is None:
            for cand in (out_dir / "botnav_overrides.json", work_dir / "botnav_overrides.json"):
                if cand.is_file():
                    ov_path = cand
                    break

        try:
            res = pipeline.bake_map(
                mapname,
                cap_dir,
                cap_stem,
                eff_ff,
                work_dir,
                nhost_exe=nhost_exe,
                s1host_exe=s1host_exe,
                workers=workers,
                overrides_path=ov_path,
                progress_stream=progress_stream,
            )
            out_dir.mkdir(parents=True, exist_ok=True)
            for ext in self.profile.required_exts:
                fn = self.profile.file_name_for_ext(mapname, ext)
                shutil.copy2(work_dir / fn, out_dir / fn)
            if progress_stream is not None:
                print(f"Saved 6 shipping files to {out_dir}", file=progress_stream, flush=True)
        finally:
            if not keep_capture:
                if capture_root is not None and capture_root.exists():
                    cap_mod.remove_capture_root(capture_root)
                scratch = work_dir / "work"
                if scratch.exists():
                    shutil.rmtree(scratch, ignore_errors=True)

        extra = dict(res)
        extra["purged_raw_capture"] = not bool(keep_capture)
        return BakeResult(
            ok=True,
            map=mapname,
            game_id="iw5",
            work_dir=work_dir,
            out_dir=out_dir,
            readiness=res.get("readiness"),
            repack_cache_mb=float(res.get("repack_cache_mb") or 0.0),
            timings_s=dict(res.get("timings_s") or {}),
            extra=extra,
        )

    def bake_batch(
        self,
        mapnames: Sequence[str],
        work_root: Path,
        *,
        plut_dir: Path,
        game_dir: Path | None = None,
        out_dir_fn: Callable[[str], Path] | None = None,
        bin_dir: Path | None = None,
        workers: int = 4,
        progress_stream: Any = None,
        **kwargs: Any,
    ) -> BatchBakeResult:
        completed: list[str] = []
        failed: list[dict[str, Any]] = []
        results: dict[str, dict[str, Any]] = {}
        for m in mapnames:
            try:
                out_dir = out_dir_fn(m) if out_dir_fn else self.profile.custom_nav_dir(plut_dir, game_dir, m)
                assert out_dir is not None
                res = self.bake_full(
                    m,
                    Path(work_root) / m,
                    out_dir,
                    plut_dir=plut_dir,
                    game_dir=game_dir,
                    bin_dir=bin_dir,
                    workers=workers,
                    progress_stream=progress_stream,
                    **kwargs,
                )
                completed.append(m)
                results[m] = res.to_dict()
            except Exception as exc:
                failed.append({"map": m, "error": str(exc)})
        return BatchBakeResult(
            ok=len(failed) == 0,
            game_id="iw5",
            completed=completed,
            failed=failed,
            results=results,
        )

    def repack_bvo1_with_keywords(
        self,
        mapname: str,
        work_dir: Path,
        keywords: list[str],
        *,
        ff_path: Path | None = None,
        bna_path: Path | None = None,
        plut_dir: Path | None = None,
        game_dir: Path | None = None,
    ) -> tuple[bytes, dict[str, Any]]:
        import extract_bvo1
        import pipeline

        eff_ff = Path(ff_path).resolve() if ff_path is not None else self.find_map_ff(mapname, plut_dir, game_dir)
        if eff_ff is None or not eff_ff.is_file():
            raise FileNotFoundError(f"IW5 fastfile not found for {mapname}: {eff_ff}")
        raw_obbs, bvo1_meta = pipeline._extract_bvo1_with_keywords(mapname, eff_ff, keywords)
        bvo1_bytes = extract_bvo1.pack_bvo1(
            mapname, raw_obbs, source_ff_tag=int(bvo1_meta.get("source_ff_tag", 0))
        )
        return bvo1_bytes, bvo1_meta

    def build_preview_3d_mesh(
        self,
        mapname: str,
        work_dir: Path,
        nav_dir: Path | None,
        *,
        ff_path: Path | None = None,
        bounds: dict[str, float] | None = None,
        plut_dir: Path | None = None,
        game_dir: Path | None = None,
    ) -> tuple[dict[str, Any] | None, dict[str, Any] | None, bool]:
        import pipeline

        return pipeline.load_or_build_preview_3d_mesh(
            mapname,
            ff_path,
            bounds=bounds,
            cache_path=Path(work_dir) / "preview_3d.npz",
        )

    def validate_shipping_dir(self, mapname: str, folder: Path) -> dict[str, Any]:
        """Validate all 6 MW3 shipping files' magic headers, versions, and hash bindings."""
        cap_mod.require_safe_map_name(mapname)
        folder = Path(folder)
        missing = [ext for ext in self.profile.required_exts if self.profile.resolve_file_for_ext(folder, mapname, ext) is None]
        if missing:
            raise FileNotFoundError(f"Missing shipping file(s) in {folder}: {', '.join(missing)}")

        import areafile
        import bake_btc1
        import bake_sky
        import bnm1
        import btz as btz_mod
        import extract_bvo1

        bna_p = self.profile.resolve_file_for_ext(folder, mapname, ".bna")
        bnm1_p = self.profile.resolve_file_for_ext(folder, mapname, ".bnm1")
        bvo1_p = self.profile.resolve_file_for_ext(folder, mapname, ".bvo1")
        btz_p = self.profile.resolve_file_for_ext(folder, mapname, ".btz")
        btc1_p = self.profile.resolve_file_for_ext(folder, mapname, ".btc1")
        bsk1_p = self.profile.resolve_file_for_ext(folder, mapname, ".bsk1")
        assert bna_p and bnm1_p and bvo1_p and btz_p and btc1_p and bsk1_p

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
            "game": "iw5",
            "display_name": map_names.display_name(mapname, game="iw5"),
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
