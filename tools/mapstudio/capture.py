"""User-Facing Isolated Map Capture Sandbox for BWR Map Studio (Stage 2.2).

Safety guarantees:
  - Toolhelp32 running-game refusal: refuses to start if iw5mp.exe or
    plutonium-bootstrapper-win32.exe is running (reads szExeFile ONLY; never
    reads process command lines, never terminates the user's game).
  - Enforces >= 5.0 GB free disk space before creating a capture sandbox.
  - Never opens, lists, or walks storage/demonware.
  - Never modifies the user's real Plutonium/plugins/ or storage/iw5/scripts/
    (runs in an isolated capture_root with isolated child LOCALAPPDATA).
  - Attaches the hidden (CREATE_NO_WINDOW) capture process to a Win32
    KILL_ON_JOB_CLOSE Job Object so the process tree cannot leak on exit/timeout.
  - Safe junction-aware teardown unlinks NTFS junctions via os.rmdir() before
    removing capture_root (never recurses into real game/Plutonium directories).
"""

from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Callable

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _p in (HERE, REPO / "tools" / "plugin"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import map_names  # noqa: E402
import navmeasure_codec as nm  # noqa: E402

CREATE_NO_WINDOW = 0x08000000
_SUBPROCESS_KW = {"creationflags": CREATE_NO_WINDOW} if sys.platform == "win32" else {}

SAFE_MAP_RE = re.compile(r"^mp_[a-z0-9][a-z0-9_-]{0,59}$")
GAME_PROCESS_NAMES = frozenset({
    "iw5mp.exe",
    "plutonium-bootstrapper-win32.exe",
})
MIN_FREE_DISK_GB = 5.0
REQUIRED_SHIPPING_EXTS = (".bna", ".bnm1", ".bvo1", ".btz", ".btc1", ".bsk1")


class CaptureError(RuntimeError):
    """Raised when a safety check, path discovery, or capture step fails."""


def is_safe_map_name(name: str) -> bool:
    """Validate map name: lowercase mp_* with digits/underscores/hyphens only (no traversal)."""
    if not isinstance(name, str) or not name:
        return False
    if ".." in name or "/" in name or "\\" in name:
        return False
    return bool(SAFE_MAP_RE.match(name))


def require_safe_map_name(name: str) -> str:
    if not is_safe_map_name(name):
        raise CaptureError(
            f"Refused unsafe map name {name!r}: must match mp_<lowercase/digits/underscore/hyphen> with no path separators."
        )
    return name


def sanitized_child_env(extra: dict[str, str] | None = None) -> dict[str, str]:
    """Strip PyInstaller/Python variables so WOW64 32-bit child binaries get a clean Win32 env."""
    drop_prefixes = ("PYTHON", "_MEIPASS", "PYINSTALLER")
    env = {
        k: v
        for k, v in os.environ.items()
        if not any(k.upper().startswith(p) for p in drop_prefixes)
    }
    if extra:
        env.update(extra)
    return env


# ---------------------------------------------------------------------------
# Toolhelp32 Running-Game Refusal (szExeFile ONLY — never reads command lines)
# ---------------------------------------------------------------------------
TH32CS_SNAPPROCESS = 0x00000002
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value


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


def find_running_game_processes() -> list[tuple[int, str]]:
    """Return [(pid, exe_name)] for any running IW5/Plutonium process via Toolhelp32."""
    if sys.platform != "win32":
        return []
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.CreateToolhelp32Snapshot.argtypes = [wt.DWORD, wt.DWORD]
    k32.CreateToolhelp32Snapshot.restype = wt.HANDLE
    k32.Process32FirstW.argtypes = [wt.HANDLE, ctypes.POINTER(_PROCESSENTRY32W)]
    k32.Process32FirstW.restype = wt.BOOL
    k32.Process32NextW.argtypes = [wt.HANDLE, ctypes.POINTER(_PROCESSENTRY32W)]
    k32.Process32NextW.restype = wt.BOOL
    k32.CloseHandle.argtypes = [wt.HANDLE]
    k32.CloseHandle.restype = wt.BOOL

    snap = k32.CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0)
    if not snap or snap == INVALID_HANDLE_VALUE:
        raise CaptureError("Toolhelp32 snapshot failed; cannot verify game is not running.")
    found: list[tuple[int, str]] = []
    try:
        pe = _PROCESSENTRY32W()
        pe.dwSize = ctypes.sizeof(_PROCESSENTRY32W)
        ok = k32.Process32FirstW(snap, ctypes.byref(pe))
        while ok:
            exe = pe.szExeFile.lower()
            if exe in GAME_PROCESS_NAMES:
                found.append((int(pe.th32ProcessID), pe.szExeFile))
            ok = k32.Process32NextW(snap, ctypes.byref(pe))
    finally:
        k32.CloseHandle(snap)
    return found


def refuse_if_game_running(probe_fn: Callable[[], list[tuple[int, str]]] | None = None) -> None:
    """Refuse to start capture while IW5 or Plutonium is running (never kills user's game)."""
    active = (probe_fn or find_running_game_processes)()
    if active:
        desc = ", ".join(f"{name} (pid {pid})" for pid, name in active)
        raise CaptureError(
            f"Refused: Modern Warfare 3 / Plutonium is currently running ({desc}). "
            "Close the game first before running a map capture."
        )


def check_free_disk_gb(
    target_path: Path,
    min_gb: float = MIN_FREE_DISK_GB,
    disk_usage_fn: Callable[[Path], Any] | None = None,
) -> float:
    """Ensure >= min_gb free disk space on the volume holding target_path."""
    probe = Path(target_path).resolve()
    while not probe.exists() and probe.parent != probe:
        probe = probe.parent
    usage = (disk_usage_fn or shutil.disk_usage)(probe)
    free_gb = float(usage.free) / (1024.0 ** 3)
    if free_gb < min_gb:
        raise CaptureError(
            f"Refused: only {free_gb:.2f} GB free on {probe.drive or probe} "
            f"(at least {min_gb:.1f} GB free required for safe map capture and bake)."
        )
    return free_gb


# ---------------------------------------------------------------------------
# Auto-Discovery (Plutonium Dir, Steam/IW5 Game Dir across all zone/<lang>/)
# ---------------------------------------------------------------------------
_PLUTONIUM_GAME_EXES: dict[str, tuple[str, ...]] = {
    "iw5": ("iw5mp.exe",),
    "t4": ("t4mp.exe",),
}
_ALL_PLUTONIUM_GAME_EXES: tuple[str, ...] = ("iw5mp.exe", "t4mp.exe")


def discover_plutonium_dir(
    override: Path | None = None,
    *,
    game_id: str | None = None,
    required_exes: tuple[str, ...] | list[str] | None = None,
) -> Path:
    """Locate the Plutonium directory containing bin/plutonium-bootstrapper-win32.exe and a game exe.

    When ``game_id`` (e.g. ``'iw5'`` or ``'t4'``) or ``required_exes`` is supplied, requires one of
    that game's executables under ``games/``. When omitted, accepts any supported Plutonium game
    executable (``iw5mp.exe`` or ``t4mp.exe``) so WaW-only installs work cleanly.
    """
    if required_exes is not None:
        check_exes = tuple(required_exes)
    elif game_id is not None:
        gid = str(game_id).strip().lower()
        check_exes = _PLUTONIUM_GAME_EXES.get(gid, _ALL_PLUTONIUM_GAME_EXES)
    else:
        check_exes = _ALL_PLUTONIUM_GAME_EXES

    cands: list[Path] = []
    if override is not None:
        cands.append(Path(override))
    else:
        local = os.environ.get("LOCALAPPDATA")
        if local:
            cands.append(Path(local) / "Plutonium")
    for c in cands:
        p = c.resolve()
        if (p / "bin" / "plutonium-bootstrapper-win32.exe").is_file() and any(
            (p / "games" / exe).is_file() for exe in check_exes
        ):
            return p
    exe_desc = " or ".join(f"games/{exe}" for exe in check_exes)
    if override is not None:
        raise CaptureError(
            f"Invalid --plutonium-dir {override}: missing bin/plutonium-bootstrapper-win32.exe or {exe_desc}."
        )
    raise CaptureError(
        f"Could not find Plutonium installation at %LOCALAPPDATA%\\Plutonium ({exe_desc}). Pass --plutonium-dir <path>."
    )


def _steam_library_roots() -> list[Path]:
    roots: list[Path] = []
    pf86 = os.environ.get("PROGRAMFILES(X86)") or r"C:\Program Files (x86)"
    default_steam = Path(pf86) / "Steam"
    if default_steam.is_dir():
        roots.append(default_steam)
    vdf = default_steam / "steamapps" / "libraryfolders.vdf"
    if vdf.is_file():
        try:
            text = vdf.read_text(encoding="utf-8", errors="ignore")
            for m in re.finditer(r'"path"\s+"([^"]+)"', text):
                p = Path(m.group(1).replace("\\\\", "\\"))
                if p.is_dir() and p not in roots:
                    roots.append(p)
        except OSError:
            pass
    return roots


def _has_iw5_zone_dir(game_dir: Path) -> bool:
    zone = game_dir / "zone"
    if not zone.is_dir():
        return False
    # Accept any Steam language folder under zone/<lang>/ (english, french, german, etc.) or direct .ff files
    for child in zone.iterdir():
        if child.is_file() and child.suffix.lower() == ".ff":
            return True
        if child.is_dir():
            for ff in child.glob("*.ff"):
                return True
    return False


def discover_game_dir(plutonium_dir: Path, override: Path | None = None) -> Path:
    """Locate the IW5 game data directory (main/ + zone/<lang>/)."""
    if override is not None:
        p = Path(override).resolve()
        if p.is_dir() and _has_iw5_zone_dir(p):
            return p
        raise CaptureError(f"Invalid --game-dir {override}: expected IW5 folder containing zone/<lang>/*.ff.")

    cands: list[Path] = []
    for root in _steam_library_roots():
        cands.append(root / "steamapps" / "common" / "Call of Duty Modern Warfare 3")
    # Also check Plutonium launcher config if present (never reads demonware!)
    for cfg_name in ("launcher.json", "config.json"):
        cfg = plutonium_dir / cfg_name
        if cfg.is_file():
            try:
                doc = json.loads(cfg.read_text(encoding="utf-8", errors="ignore"))
                for key in ("iw5Path", "iw5_path", "iw5"):
                    val = doc.get(key)
                    if isinstance(val, str) and val:
                        cands.append(Path(val))
            except Exception:
                pass
    for c in cands:
        if c.is_dir() and _has_iw5_zone_dir(c):
            return c.resolve()
    raise CaptureError(
        "Could not auto-detect Call of Duty: Modern Warfare 3 game folder (zone/<lang>/*.ff). "
        "Pass --game-dir <path>."
    )


def find_map_ff(mapname: str, plutonium_dir: Path, game_dir: Path | None = None) -> Path:
    """Find <mapname>.ff across Plutonium usermaps/, game usermaps/, and all zone/<lang>/ folders."""
    require_safe_map_name(mapname)
    fname = f"{mapname}.ff"
    search: list[Path] = [
        plutonium_dir / "storage" / "iw5" / "usermaps" / mapname / fname,
        plutonium_dir / "storage" / "iw5" / "zone" / fname,
    ]
    if game_dir is not None:
        search.append(game_dir / "usermaps" / mapname / fname)
        zone = game_dir / "zone"
        if zone.is_dir():
            search.append(zone / fname)
            for child in sorted(zone.iterdir()):
                if child.is_dir():
                    search.append(child / fname)
    for p in search:
        if p.is_file():
            return p.resolve()
    raise CaptureError(f"Could not find {fname} in usermaps/ or zone/<lang>/ folders.")


def list_usermaps(plutonium_dir: Path, game_dir: Path | None = None) -> list[dict[str, Any]]:
    """List installed usermaps/mp_* maps with baked, built-in shipped, and overrides status."""
    seen: dict[str, dict[str, Any]] = {}
    um_roots = [plutonium_dir / "storage" / "iw5" / "usermaps"]
    if game_dir is not None:
        um_roots.append(game_dir / "usermaps")
    builtin_data_dir = plutonium_dir / "plugins" / "bwded" / "data"

    for um_root in um_roots:
        if not um_root.is_dir():
            continue
        for child in sorted(um_root.iterdir()):
            if not child.is_dir():
                continue
            name = child.name
            if not is_safe_map_name(name) or name in seen:
                continue
            ff = child / f"{name}.ff"
            if not ff.is_file():
                continue
            botnav_dir = child / "botnav"
            present = [ext for ext in REQUIRED_SHIPPING_EXTS if (botnav_dir / f"{name}{ext}").is_file()]
            missing = [ext for ext in REQUIRED_SHIPPING_EXTS if ext not in present]
            builtin_bna = builtin_data_dir / f"{name}.bna"
            builtin_baked = builtin_bna.is_file()
            custom_baked = len(missing) == 0
            ov_p = botnav_dir / "botnav_overrides.json"
            seen[name] = {
                "map": name,
                "display_name": map_names.display_name(name),
                "label": map_names.format_map_label(name),
                "ff_path": str(ff.resolve()),
                "botnav_dir": str(botnav_dir.resolve()),
                "baked": custom_baked or builtin_baked,
                "custom_baked": custom_baked,
                "builtin_baked": builtin_baked,
                "builtin_bna_path": str(builtin_bna.resolve()) if builtin_baked else "",
                "present_files": len(present),
                "missing_exts": missing,
                "has_overrides": ov_p.is_file(),
            }
    return [seen[k] for k in sorted(seen.keys(), key=map_names.map_sort_key)]


# ---------------------------------------------------------------------------
# Win32 Kill-on-Close Job Object
# ---------------------------------------------------------------------------
JobObjectExtendedLimitInformation = 9
JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE = 0x00002000


class _IO_COUNTERS(ctypes.Structure):
    _fields_ = [
        ("ReadOperationCount", ctypes.c_uint64),
        ("WriteOperationCount", ctypes.c_uint64),
        ("OtherOperationCount", ctypes.c_uint64),
        ("ReadTransferCount", ctypes.c_uint64),
        ("WriteTransferCount", ctypes.c_uint64),
        ("OtherTransferCount", ctypes.c_uint64),
    ]


class _JOBOBJECT_BASIC_LIMIT_INFORMATION(ctypes.Structure):
    _fields_ = [
        ("PerProcessUserTimeLimit", ctypes.c_int64),
        ("PerJobUserTimeLimit", ctypes.c_int64),
        ("LimitFlags", wt.DWORD),
        ("MinimumWorkingSetSize", ctypes.c_size_t),
        ("MaximumWorkingSetSize", ctypes.c_size_t),
        ("ActiveProcessLimit", wt.DWORD),
        ("Affinity", ctypes.c_size_t),
        ("PriorityClass", wt.DWORD),
        ("SchedulingClass", wt.DWORD),
    ]


class _JOBOBJECT_EXTENDED_LIMIT_INFORMATION(ctypes.Structure):
    _fields_ = [
        ("BasicLimitInformation", _JOBOBJECT_BASIC_LIMIT_INFORMATION),
        ("IoInfo", _IO_COUNTERS),
        ("ProcessMemoryLimit", ctypes.c_size_t),
        ("JobMemoryLimit", ctypes.c_size_t),
        ("PeakProcessMemoryUsed", ctypes.c_size_t),
        ("PeakJobMemoryUsed", ctypes.c_size_t),
    ]


class KillOnCloseJob:
    """Win32 Job Object configured with JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE."""

    def __init__(self) -> None:
        self.handle: int | None = None
        if sys.platform != "win32":
            return
        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.CreateJobObjectW.argtypes = [ctypes.c_void_p, wt.LPCWSTR]
        k32.CreateJobObjectW.restype = wt.HANDLE
        k32.SetInformationJobObject.argtypes = [wt.HANDLE, ctypes.c_int, ctypes.c_void_p, wt.DWORD]
        k32.SetInformationJobObject.restype = wt.BOOL
        k32.CloseHandle.argtypes = [wt.HANDLE]
        k32.CloseHandle.restype = wt.BOOL
        self._k32 = k32

        h = k32.CreateJobObjectW(None, None)
        if not h:
            raise CaptureError(f"CreateJobObjectW failed (err={ctypes.get_last_error()})")
        info = _JOBOBJECT_EXTENDED_LIMIT_INFORMATION()
        info.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
        ok = k32.SetInformationJobObject(
            h, JobObjectExtendedLimitInformation, ctypes.byref(info), ctypes.sizeof(info)
        )
        if not ok:
            err = ctypes.get_last_error()
            k32.CloseHandle(h)
            raise CaptureError(f"SetInformationJobObject failed (err={err})")
        self.handle = h

    def assign_pid(self, pid: int) -> None:
        if not self.handle or sys.platform != "win32":
            return
        PROCESS_ALL_ACCESS = 0x1F0FFF
        self._k32.OpenProcess.argtypes = [wt.DWORD, wt.BOOL, wt.DWORD]
        self._k32.OpenProcess.restype = wt.HANDLE
        self._k32.AssignProcessToJobObject.argtypes = [wt.HANDLE, wt.HANDLE]
        self._k32.AssignProcessToJobObject.restype = wt.BOOL
        hp = self._k32.OpenProcess(PROCESS_ALL_ACCESS, False, int(pid))
        if not hp:
            return
        try:
            self._k32.AssignProcessToJobObject(self.handle, hp)
        finally:
            self._k32.CloseHandle(hp)

    def terminate_and_close(self) -> None:
        if self.handle and sys.platform == "win32":
            self._k32.TerminateJobObject.argtypes = [wt.HANDLE, wt.UINT]
            self._k32.TerminateJobObject.restype = wt.BOOL
            try:
                self._k32.TerminateJobObject(self.handle, 0)
            except Exception:
                pass
            self._k32.CloseHandle(self.handle)
            self.handle = None

    def __enter__(self) -> KillOnCloseJob:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.terminate_and_close()


# ---------------------------------------------------------------------------
# Isolated capture_root Setup & Safe Junction Teardown
# ---------------------------------------------------------------------------
_SANDBOX_JUNCTION_RELS = (
    Path("games"),
    Path("bin"),
    Path("storage/iw5/zone"),
    Path("storage/iw5/usermaps"),
    Path("storage/iw5/main"),
    Path("localappdata/Plutonium"),
)


def _make_junction(link_path: Path, target_path: Path) -> bool:
    link_path.parent.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(
        ["cmd", "/c", "mklink", "/J", str(link_path), str(target_path.resolve())],
        capture_output=True,
        text=True,
        **_SUBPROCESS_KW,
    )
    return r.returncode == 0 and link_path.exists()


def is_reparse_point(path: Path) -> bool:
    """Return True if path is an NTFS junction, directory symlink, or symlink."""
    p_str = str(path)
    if os.path.islink(p_str):
        return True
    is_junc = getattr(os.path, "isjunction", None)
    if is_junc is not None:
        try:
            if is_junc(p_str):
                return True
        except OSError:
            pass
    if sys.platform != "win32":
        return False
    INVALID_FILE_ATTRIBUTES = 0xFFFFFFFF
    FILE_ATTRIBUTE_REPARSE_POINT = 0x0400
    k32 = ctypes.windll.kernel32
    k32.GetFileAttributesW.argtypes = [wt.LPCWSTR]
    k32.GetFileAttributesW.restype = wt.DWORD
    attrs = k32.GetFileAttributesW(p_str)
    return attrs != INVALID_FILE_ATTRIBUTES and bool(attrs & FILE_ATTRIBUTE_REPARSE_POINT)


# Backward-compatible internal alias
_is_reparse_point = is_reparse_point


def safe_rmtree(root: Path) -> None:
    """Recursively delete a directory tree while NEVER descending into junctions or symlinks."""
    root = Path(root)
    if not root.exists() and not is_reparse_point(root):
        return
    if is_reparse_point(root):
        try:
            os.rmdir(root)
        except OSError:
            try:
                os.unlink(root)
            except OSError:
                pass
        return
    if not root.is_dir():
        try:
            os.unlink(root)
        except OSError:
            pass
        return
    try:
        with os.scandir(root) as it:
            entries = list(it)
    except OSError:
        return
    for entry in entries:
        ep = Path(entry.path)
        if is_reparse_point(ep):
            try:
                os.rmdir(ep)
            except OSError:
                try:
                    os.unlink(ep)
                except OSError:
                    pass
        elif entry.is_dir(follow_symlinks=False):
            safe_rmtree(ep)
        else:
            try:
                os.unlink(ep)
            except OSError:
                pass
    try:
        os.rmdir(root)
    except OSError:
        pass


def remove_capture_root(capture_root: Path) -> None:
    """Safely remove capture_root by unlinking all NTFS junctions BEFORE deleting files."""
    capture_root = Path(capture_root)
    if not capture_root.exists() and not is_reparse_point(capture_root):
        return
    if is_reparse_point(capture_root):
        try:
            os.rmdir(capture_root)
        except OSError:
            pass
        return
    for rel in _SANDBOX_JUNCTION_RELS:
        jp = capture_root / rel
        if is_reparse_point(jp):
            try:
                os.rmdir(jp)
            except OSError:
                pass
    safe_rmtree(capture_root)


def _build_capture_nmq(mapname: str) -> tuple[bytes, bytes]:
    dump_nmq = nm.encode_request(nm.KIND_DUMP, mapname, (), (0, 0, 0, 0))
    move_row = nm.move_row(
        row_id=0,
        origin=(0.0, 0.0, 0.0),
        velocity=(0.0, 0.0, 0.0),
        view=(0.0, 0.0, 0.0),
        commands=[(50, 0, 0, 0, (0.0, 0.0, 0.0))],
        stance_bits=0,
    )
    params = nm.move_params(client=0, capture=True, data_dump=True, zone_dump=True)
    move_nmq = nm.encode_request(nm.KIND_MOVE, mapname, [move_row], params)
    return dump_nmq, move_nmq


def prepare_capture_sandbox(
    *,
    mapname: str,
    plutonium_dir: Path,
    game_dir: Path,
    bwmapcap_dll: Path,
    spawn_gsc: Path,
    capture_root: Path,
    port: int = 28995,
    stem: str = "cap",
    copy_bin: bool = False,
) -> dict[str, Any]:
    """Prepare isolated capture_root with automatic --copy-bin fallback if bin/ junction fails."""
    require_safe_map_name(mapname)
    plutonium_dir = plutonium_dir.resolve()
    game_dir = game_dir.resolve()
    capture_root = capture_root.resolve()
    if capture_root.exists():
        remove_capture_root(capture_root)
    capture_root.mkdir(parents=True, exist_ok=True)

    # Junction games/ (fallback error if cannot link)
    if not _make_junction(capture_root / "games", plutonium_dir / "games"):
        raise CaptureError(f"Failed to create NTFS junction for games/ -> {plutonium_dir / 'games'}")

    # Junction bin/ with automatic copy fallback if junction fails or copy_bin=True
    used_copy_bin = bool(copy_bin)
    if copy_bin or not _make_junction(capture_root / "bin", plutonium_dir / "bin"):
        used_copy_bin = True
        shutil.copytree(plutonium_dir / "bin", capture_root / "bin")

    iw5_dst = capture_root / "storage" / "iw5"
    iw5_dst.mkdir(parents=True, exist_ok=True)
    iw5_src = plutonium_dir / "storage" / "iw5"
    for sub in ("zone", "usermaps", "main"):
        src_sub = iw5_src / sub
        if src_sub.is_dir():
            _make_junction(iw5_dst / sub, src_sub)

    plug_dir = capture_root / "plugins"
    req_dir = plug_dir / "bwmapcap"
    req_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(bwmapcap_dll, plug_dir / "bwmapcap.dll")
    (plug_dir / f"bwmapcap.on.{port}").write_text("1\n", encoding="utf-8")

    dump_nmq, move_nmq = _build_capture_nmq(mapname)
    (req_dir / f"{stem}_01_dump.nmq").write_bytes(dump_nmq)
    (req_dir / f"{stem}_02_move.nmq").write_bytes(move_nmq)

    gsc_dir = iw5_dst / "scripts" / "mp"
    gsc_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(spawn_gsc, gsc_dir / "bwmapcap_spawn.gsc")
    (iw5_dst / "bots.txt").write_text("MapCapBot\n", encoding="utf-8")

    local_app = capture_root / "localappdata"
    local_app.mkdir(parents=True, exist_ok=True)
    if not _make_junction(local_app / "Plutonium", capture_root):
        raise CaptureError("Failed to create isolated LOCALAPPDATA\\Plutonium junction.")

    boot = capture_root / "bin" / "plutonium-bootstrapper-win32.exe"
    argv = [
        str(boot),
        "iw5mp",
        str(game_dir),
        "-dedicated",
        "-lan",
        "+set", "dedicated", "1",
        "+set", "net_port", str(port),
        "+set", "sv_lanOnly", "1",
        "+set", "sv_maxclients", "2",
        "+set", "g_gametype", "war",
        "+map", mapname,
    ]
    return {
        "map": mapname,
        "port": port,
        "stem": f"{stem}_02_move",
        "capture_root": str(capture_root),
        "capture_dir": str(req_dir),
        "cwd": str(capture_root),
        "child_LOCALAPPDATA": str(local_app),
        "used_copy_bin": used_copy_bin,
        "argv": argv,
        "sentinel_nmr": str(req_dir / f"{stem}_02_move.{port}.nmr"),
        "expected_files": [
            str(req_dir / f"{stem}_01_dump.{port}.nmr"),
            str(req_dir / f"{stem}_02_move.{port}.nmr"),
            str(req_dir / f"{stem}_02_move.data.bin"),
            str(req_dir / f"{stem}_02_move.zones.bin"),
            str(req_dir / f"{stem}_02_move.weap.bin"),
            str(req_dir / f"{stem}_02_move.tpl"),
        ],
    }


def run_isolated_capture(
    *,
    mapname: str,
    plutonium_dir: Path,
    game_dir: Path,
    bwmapcap_dll: Path,
    spawn_gsc: Path,
    capture_root: Path,
    port: int = 28995,
    timeout_s: float = 45.0,
    copy_bin: bool = False,
    dry_run: bool = False,
    game_probe_fn: Callable[[], list[tuple[int, str]]] | None = None,
    disk_usage_fn: Callable[[Path], Any] | None = None,
    progress_stream: Any = None,
) -> dict[str, Any]:
    """Run all preflight gates and execute isolated capture inside a KillOnCloseJob."""
    def _emit(msg: str) -> None:
        if dry_run:
            return
        stream = sys.stdout if progress_stream is None else progress_stream
        if stream is not None:
            print(msg, file=stream, flush=True)

    require_safe_map_name(mapname)
    refuse_if_game_running(probe_fn=game_probe_fn)
    free_gb = check_free_disk_gb(capture_root, min_gb=MIN_FREE_DISK_GB, disk_usage_fn=disk_usage_fn)

    _emit(f"Preparing isolated LAN capture sandbox for {mapname}...")
    spec = prepare_capture_sandbox(
        mapname=mapname,
        plutonium_dir=plutonium_dir,
        game_dir=game_dir,
        bwmapcap_dll=bwmapcap_dll,
        spawn_gsc=spawn_gsc,
        capture_root=capture_root,
        port=port,
        copy_bin=copy_bin,
    )
    spec["free_disk_gb"] = round(free_gb, 2)

    if dry_run:
        with KillOnCloseJob() as job:
            spec["job_object_ok"] = bool(job.handle) or sys.platform != "win32"
        spec["dry_run"] = True
        return spec

    env = sanitized_child_env({"LOCALAPPDATA": spec["child_LOCALAPPDATA"]})
    sentinel = Path(spec["sentinel_nmr"])
    t0 = time.perf_counter()

    _emit(f"Launching hidden IW5 capture server for {mapname} (timeout {timeout_s:.0f}s)...")
    with KillOnCloseJob() as job:
        proc = subprocess.Popen(
            spec["argv"],
            cwd=spec["cwd"],
            env=env,
            **_SUBPROCESS_KW,
        )
        job.assign_pid(proc.pid)
        try:
            deadline = t0 + float(timeout_s)
            next_tick = t0 + 5.0
            while time.perf_counter() < deadline:
                if sentinel.is_file():
                    time.sleep(0.5)
                    break
                if proc.poll() is not None:
                    break
                now = time.perf_counter()
                if now >= next_tick:
                    _emit(f"Waiting for isolated map capture ({now - t0:.0f}s)...")
                    next_tick = now + 5.0
                time.sleep(0.2)
        finally:
            job.terminate_and_close()
            try:
                proc.wait(timeout=3.0)
            except Exception:
                proc.kill()

    elapsed_s = round(time.perf_counter() - t0, 2)
    missing = [p for p in spec["expected_files"] if not Path(p).is_file()]
    if missing:
        raise CaptureError(
            f"Map capture for '{mapname}' did not complete within {timeout_s:.0f}s "
            f"(missing {len(missing)} output(s): {[Path(m).name for m in missing]})."
        )
    _emit(f"Map capture complete for {mapname} ({elapsed_s:.1f}s).")
    spec["elapsed_s"] = elapsed_s
    spec["dry_run"] = False
    return spec
