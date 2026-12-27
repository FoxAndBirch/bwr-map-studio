"""Multi-game profile and baker adapter contracts for BWR Map Studio.

Keeps game-specific paths, filenames, process names, and baking backends isolated
behind a thin high-level seam so gui/api.py, cli.py, and overrides.py contain zero
hardcoded game assumptions and MW3's shipping pipeline stays bit-identical.
"""

from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Protocol, Sequence

COMMON_BOOTSTRAPPER_EXES: tuple[str, ...] = ("plutonium-bootstrapper-win32.exe",)
ALL_KNOWN_GAME_EXES: tuple[str, ...] = (
    "iw5mp.exe",
    "t4mp.exe",
    "codwawmp.exe",
    "plutonium-bootstrapper-win32.exe",
)


@dataclass(frozen=True)
class GameProfile:
    """Declarative metadata and path rules for one supported Plutonium title."""

    game_id: str
    display_name: str
    short_name: str
    bootstrapper_target: str
    game_exe_names: tuple[str, ...]
    storage_subdir: str
    required_exts: tuple[str, ...] = (".bna", ".bnm1", ".bvo1", ".btz", ".btc1", ".bsk1")
    optional_exts: tuple[str, ...] = ()
    v2_suffixed_exts: tuple[str, ...] = ()
    supports_water_tiers: bool = False
    supports_tank_corridors: bool = False
    uses_live_rpc_batch: bool = False
    stock_nav_rel: str = ""
    game_dir_label: str = "Game Folder (zone/<lang>/)"
    game_dir_placeholder: str = ""

    def file_name_for_ext(self, mapname: str, ext: str) -> str:
        """Return canonical shipping filename for (mapname, ext) in this game."""
        e = ext if ext.startswith(".") else f".{ext}"
        if e in self.v2_suffixed_exts:
            return f"{mapname}-v2{e}"
        return f"{mapname}{e}"

    def candidate_names_for_ext(self, mapname: str, ext: str) -> tuple[str, ...]:
        """Return ordered candidate filenames to accept when reading (canonical first)."""
        e = ext if ext.startswith(".") else f".{ext}"
        canon = self.file_name_for_ext(mapname, e)
        alt = f"{mapname}{e}" if e in self.v2_suffixed_exts else f"{mapname}-v2{e}"
        if e in (".bna", ".bnm1") and alt != canon:
            return (canon, alt)
        return (canon,)

    def resolve_file_for_ext(self, folder: Path | None, mapname: str, ext: str) -> Path | None:
        """Return the first existing file matching (mapname, ext) in folder, or None."""
        if folder is None or not folder.is_dir():
            return None
        for name in self.candidate_names_for_ext(mapname, ext):
            cand = folder / name
            if cand.is_file():
                return cand
        return None

    def count_shipping_files(self, folder: Path | None, mapname: str) -> int:
        if folder is None or not folder.is_dir():
            return 0
        return sum(1 for ext in self.required_exts if self.resolve_file_for_ext(folder, mapname, ext) is not None)

    def has_all_shipping_files(self, folder: Path | None, mapname: str) -> bool:
        return self.count_shipping_files(folder, mapname) == len(self.required_exts)

    def stock_nav_dir(self, plut_dir: Path | None, mapname: str) -> Path | None:
        """Return the directory holding shipped stock nav files for mapname."""
        if plut_dir is None:
            return None
        if self.game_id == "iw5":
            return (plut_dir / "plugins" / "bwded" / "data").resolve()
        return (plut_dir / "storage" / self.storage_subdir / "botnav" / mapname).resolve()

    def custom_nav_dir(
        self,
        plut_dir: Path | None,
        game_dir: Path | None,
        mapname: str,
    ) -> Path | None:
        """Return the usermaps/<map>/botnav override folder (never overwrites stock nav)."""
        if plut_dir is not None:
            um_plut = plut_dir / "storage" / self.storage_subdir / "usermaps" / mapname
            if um_plut.is_dir():
                return (um_plut / "botnav").resolve()
        if game_dir is not None:
            um_game = game_dir / "usermaps" / mapname
            if um_game.is_dir():
                return (um_game / "botnav").resolve()
        if plut_dir is not None:
            return (plut_dir / "storage" / self.storage_subdir / "usermaps" / mapname / "botnav").resolve()
        return None

    def to_dict(self) -> dict[str, Any]:
        return {
            "game_id": self.game_id,
            "display_name": self.display_name,
            "short_name": self.short_name,
            "bootstrapper_target": self.bootstrapper_target,
            "storage_subdir": self.storage_subdir,
            "required_exts": list(self.required_exts),
            "optional_exts": list(self.optional_exts),
            "supports_water_tiers": self.supports_water_tiers,
            "supports_tank_corridors": self.supports_tank_corridors,
            "uses_live_rpc_batch": self.uses_live_rpc_batch,
            "game_dir_label": self.game_dir_label,
            "game_dir_placeholder": self.game_dir_placeholder,
        }


@dataclass
class BakeResult:
    """Normalized result returned by GameBakerAdapter.bake_full."""

    ok: bool
    map: str
    game_id: str
    work_dir: Path
    out_dir: Path
    readiness: dict[str, Any] | None = None
    repack_cache_mb: float = 0.0
    timings_s: dict[str, Any] = field(default_factory=dict)
    extra: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {
            "ok": self.ok,
            "map": self.map,
            "game": self.game_id,
            "work_dir": str(self.work_dir),
            "shipping_out_dir": str(self.out_dir),
            "readiness": self.readiness,
            "repack_cache_mb": self.repack_cache_mb,
            "timings_s": self.timings_s,
        }
        d.update(self.extra)
        return d


@dataclass
class BatchBakeResult:
    """Normalized result returned by GameBakerAdapter.bake_batch."""

    ok: bool
    game_id: str
    completed: list[str] = field(default_factory=list)
    failed: list[dict[str, Any]] = field(default_factory=list)
    results: dict[str, dict[str, Any]] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "game": self.game_id,
            "completed": list(self.completed),
            "failed": list(self.failed),
            "results": dict(self.results),
        }


class GameBakerAdapter(Protocol):
    """High-level game adapter interface implemented by iw5.py, t4.py, and future titles."""

    profile: GameProfile

    def discover_game_dir(self, plut_dir: Path | None, override: Path | None = None) -> Path: ...

    def discover_maps(self, plut_dir: Path | None, game_dir: Path | None = None) -> list[dict[str, Any]]: ...

    def find_map_ff(self, mapname: str, plut_dir: Path | None, game_dir: Path | None = None) -> Path | None: ...

    def find_running_game_processes(
        self,
        *,
        ignore_pids: set[int] | None = None,
    ) -> list[tuple[int, str]]: ...

    def refuse_if_game_running(
        self,
        *,
        ignore_pids: set[int] | None = None,
        probe_fn: Callable[[], list[tuple[int, str]]] | None = None,
    ) -> None: ...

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
        **kwargs: Any,
    ) -> BakeResult: ...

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
    ) -> BatchBakeResult: ...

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
    ) -> tuple[bytes, dict[str, Any]]: ...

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
    ) -> tuple[dict[str, Any] | None, dict[str, Any] | None, bool]: ...

    def validate_shipping_dir(self, mapname: str, folder: Path) -> dict[str, Any]: ...


# ---------------------------------------------------------------------------
# Toolhelp32 Running-Game Probe (szExeFile ONLY -- never reads command lines)
# ---------------------------------------------------------------------------
_TH32CS_SNAPPROCESS = 0x00000002
_INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value


class _PROCESSENTRY32W(ctypes.Structure):
    _fields_ = [
        ("dwSize", wt.DWORD),
        ("cntUsage", wt.DWORD),
        ("th32ProcessID", wt.DWORD),
        ("th32DefaultHeapID", ctypes.c_size_t),
        ("th32ModuleID", wt.DWORD),
        ("cntThreads", wt.DWORD),
        ("th32ParentProcessID", wt.DWORD),
        ("pcPriClassBase", wt.LONG),
        ("dwFlags", wt.DWORD),
        ("szExeFile", wt.WCHAR * 260),
    ]


def find_running_processes_by_name(
    exe_names: Sequence[str],
    *,
    ignore_pids: set[int] | None = None,
) -> list[tuple[int, str]]:
    """Return [(pid, exe_name)] for running processes in exe_names via Toolhelp32 (szExeFile only)."""
    if sys.platform != "win32":
        return []
    wanted = {n.lower() for n in exe_names}
    ignored = set(ignore_pids or ())
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.CreateToolhelp32Snapshot.argtypes = [wt.DWORD, wt.DWORD]
    k32.CreateToolhelp32Snapshot.restype = wt.HANDLE
    k32.Process32FirstW.argtypes = [wt.HANDLE, ctypes.POINTER(_PROCESSENTRY32W)]
    k32.Process32FirstW.restype = wt.BOOL
    k32.Process32NextW.argtypes = [wt.HANDLE, ctypes.POINTER(_PROCESSENTRY32W)]
    k32.Process32NextW.restype = wt.BOOL
    k32.CloseHandle.argtypes = [wt.HANDLE]
    k32.CloseHandle.restype = wt.BOOL

    snap = k32.CreateToolhelp32Snapshot(_TH32CS_SNAPPROCESS, 0)
    if not snap or snap == _INVALID_HANDLE_VALUE:
        raise RuntimeError("Toolhelp32 snapshot failed; cannot verify game is not running.")
    found: list[tuple[int, str]] = []
    try:
        pe = _PROCESSENTRY32W()
        pe.dwSize = ctypes.sizeof(_PROCESSENTRY32W)
        ok = k32.Process32FirstW(snap, ctypes.byref(pe))
        while ok:
            pid = int(pe.th32ProcessID)
            exe = pe.szExeFile.lower()
            if exe in wanted and pid not in ignored:
                found.append((pid, pe.szExeFile))
            ok = k32.Process32NextW(snap, ctypes.byref(pe))
    finally:
        k32.CloseHandle(snap)
    return found


def refuse_if_external_game_running(
    exe_names: Sequence[str],
    *,
    ignore_pids: set[int] | None = None,
    probe_fn: Callable[[], list[tuple[int, str]]] | None = None,
) -> None:
    """Raise CaptureError if any external game/Plutonium process is running (ignoring owned sandbox PIDs)."""
    import capture as cap_mod

    if probe_fn is not None:
        raw = probe_fn()
        ignored = set(ignore_pids or ())
        running = [(int(pid), str(name)) for pid, name in raw if int(pid) not in ignored]
    else:
        running = find_running_processes_by_name(exe_names, ignore_pids=ignore_pids)
    if running:
        desc = ", ".join(f"{name} (PID {pid})" for pid, name in running)
        raise cap_mod.CaptureError(
            f"Refused to start while game/Plutonium is running: {desc}. "
            "Close your game first, then retry."
        )
