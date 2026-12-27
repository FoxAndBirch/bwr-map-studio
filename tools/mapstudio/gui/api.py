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
import games as games_mod  # noqa: E402
import map_names  # noqa: E402
import preview_builder  # noqa: E402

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
    return preview_builder.classify_link_name(kind, start, end, bnm_meta_flags, move_kind)


def _build_live_preview_from_dir(
    mapname: str,
    nav_dir: Path,
    *,
    source: str,
    read_only: bool,
    profile: games_mod.GameProfile | None = None,
    base_preview_2d: dict[str, Any] | None = None,
    disabled_links: set[int] | None = None,
) -> tuple[dict[str, Any], dict[str, bool]]:
    """Delegate to shared preview_builder.build_live_preview_from_dir()."""
    return preview_builder.build_live_preview_from_dir(
        mapname,
        nav_dir,
        source=source,
        read_only=read_only,
        profile=profile,
        base_preview_2d=base_preview_2d,
        disabled_links=disabled_links,
    )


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


def _same_file_content(a: Path | None, b: Path | None) -> bool:
    """Return True if two files exist and have identical byte contents."""
    if a is None or b is None:
        return False
    try:
        sa = a.stat()
        sb = b.stat()
        if sa.st_size != sb.st_size:
            return False
        return a.read_bytes() == b.read_bytes()
    except OSError:
        return False


def _list_work_map_dirs(work_root: Path, *, exclude_game_dirs: bool = False) -> list[Path]:
    """Shallow-list local per-map work subdirectories directly under work_root."""
    if not work_root.is_dir() or _is_junction_or_link(work_root):
        return []
    out: list[Path] = []
    for child in work_root.iterdir():
        if not child.is_dir() or _is_junction_or_link(child):
            continue
        if child.name.startswith("capture_root_"):
            continue
        if exclude_game_dirs and child.name.lower() in games_mod.GAME_ORDER:
            continue
        out.append(child)
    return out


def _cleanup_map_capture_roots(map_dir: Path) -> None:
    """Shallow-scan a single map work dir for capture_root_* without rglob()."""
    if not map_dir.is_dir() or _is_junction_or_link(map_dir):
        return
    cands: list[Path] = []
    for p in map_dir.glob("capture_root_*"):
        if p.is_dir() and not _is_junction_or_link(p):
            cands.append(p)
    for cr in cands:
        try:
            cap_mod.remove_capture_root(cr)
        except Exception:
            pass
        if cr.exists():
            _safe_rmtree(cr)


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


def _validate_shipping_dir(mapname: str, folder: Path, game_id: str = "iw5") -> dict[str, Any]:
    """Validate all 6 shipping files' magic headers, versions, and hash bindings via game adapter."""
    return games_mod.get_game(game_id).validate_shipping_dir(mapname, folder)


def _build_install_txt(mapname: str, game_id: str = "iw5") -> str:
    prof = games_mod.get_game(game_id).profile
    sub = prof.storage_subdir
    return (
        f"Bot Warfare Reborn - Baked Map Package ({mapname}, {prof.display_name})\n"
        "==================================================\n\n"
        "How to install:\n"
        f"1. Extract the 'usermaps' folder from this ZIP into your Plutonium {sub.upper()}\n"
        "   storage folder:\n"
        f"     %LOCALAPPDATA%\\Plutonium\\storage\\{sub}\\\n"
        f"   so the baked files land inside:\n"
        f"     %LOCALAPPDATA%\\Plutonium\\storage\\{sub}\\usermaps\\{mapname}\\botnav\\\n\n"
        f"2. Launch Plutonium {prof.display_name} in LAN mode (or upload to your dedicated server).\n"
        "3. Start a match on this map; Bot Warfare Reborn loads the navmesh automatically.\n\n"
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
        game: str | None = None,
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
        self._active_game = games_mod.normalize_game_id(
            game if game is not None else self._settings.get("active_game", "iw5")
        )

        if updater_manager is not None:
            self._updater = updater_manager
        else:
            import updater as updater_mod

            self._updater = updater_mod.UpdaterManager(data_dir=self._app_root)

        self._bake_lock = threading.RLock()
        self._shutting_down = False
        self._bake_proc: subprocess.Popen[str] | None = None
        self._preview_cache: dict[tuple[str, str], tuple[tuple[Any, ...], dict[str, Any], dict[str, bool]]] = {}
        self._source_overrides: dict[tuple[str, str], str] = {}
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
    # Settings, Game Selection & Path Resolution
    # ------------------------------------------------------------------
    def _adapter(self, game_id: str | None = None) -> games_mod.GameBakerAdapter:
        return games_mod.get_game(self._active_game if game_id is None else game_id)

    def _profile(self, game_id: str | None = None) -> games_mod.GameProfile:
        return self._adapter(game_id).profile

    def _load_settings_file(self) -> dict[str, Any]:
        data: dict[str, Any] = {
            "plutonium_dir": "",
            "game_dir": "",
            "game_dirs": {"iw5": "", "t4": ""},
            "active_game": "iw5",
            "work_root": "",
        }
        if self._settings_path.is_file():
            try:
                raw = json.loads(self._settings_path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    for k in ("plutonium_dir", "game_dir", "work_root"):
                        v = raw.get(k)
                        if isinstance(v, str):
                            data[k] = v.strip()
                    ag = raw.get("active_game")
                    if isinstance(ag, str) and ag.strip():
                        try:
                            data["active_game"] = games_mod.normalize_game_id(ag)
                        except ValueError:
                            pass
                    gds = raw.get("game_dirs")
                    if isinstance(gds, dict):
                        for gid in games_mod.GAME_ORDER:
                            gv = gds.get(gid)
                            if isinstance(gv, str):
                                data["game_dirs"][gid] = gv.strip()
                    if data["game_dir"] and not data["game_dirs"].get("iw5"):
                        data["game_dirs"]["iw5"] = data["game_dir"]
            except Exception:
                pass
        return data

    def _base_work_root(self) -> Path:
        if self._cli_work_root is not None:
            return self._cli_work_root
        if self._settings.get("work_root"):
            return Path(self._settings["work_root"]).resolve()
        return cli_mod._default_work_root("iw5").resolve()

    def _effective_work_root(self, game_id: str | None = None) -> Path:
        gid = self._active_game if game_id is None else games_mod.normalize_game_id(game_id)
        return cli_mod._game_work_root(self._base_work_root(), gid)

    def _resolve_plutonium_dir(self) -> tuple[Path | None, str | None]:
        override = self._cli_plutonium_dir or (
            Path(self._settings["plutonium_dir"]) if self._settings.get("plutonium_dir") else None
        )
        try:
            return cap_mod.discover_plutonium_dir(override), None
        except cap_mod.CaptureError as exc:
            return None, str(exc)

    def _game_dir_setting(self, game_id: str | None = None) -> str:
        gid = self._active_game if game_id is None else games_mod.normalize_game_id(game_id)
        gds = self._settings.get("game_dirs") or {}
        val = str(gds.get(gid) or "").strip()
        if not val and gid == "iw5":
            val = str(self._settings.get("game_dir") or "").strip()
        return val

    def _resolve_game_dir(
        self,
        plut_dir: Path | None,
        game_id: str | None = None,
    ) -> tuple[Path | None, str | None]:
        gid = self._active_game if game_id is None else games_mod.normalize_game_id(game_id)
        adapter = self._adapter(gid)
        s_val = self._game_dir_setting(gid)
        cli_ov = self._cli_game_dir if gid == self._active_game else None
        override = cli_ov or (Path(s_val) if s_val else None)
        if plut_dir is None and gid == "iw5":
            if override is not None:
                try:
                    return adapter.discover_game_dir(None, override), None
                except cap_mod.CaptureError as exc:
                    return None, str(exc)
            return None, "Plutonium folder not configured yet."
        try:
            return adapter.discover_game_dir(plut_dir, override), None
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

    def list_games(self) -> dict[str, Any]:
        """Return all registered games and their local installation detection status."""
        plut_dir, _ = self._resolve_plutonium_dir()
        overrides: dict[str, Path | None] = {}
        for gid in games_mod.GAME_ORDER:
            sv = self._game_dir_setting(gid)
            if gid == self._active_game and self._cli_game_dir is not None:
                overrides[gid] = self._cli_game_dir
            elif sv:
                overrides[gid] = Path(sv)
            else:
                overrides[gid] = None
        return {
            "ok": True,
            "active_game": self._active_game,
            "games": games_mod.discover_installed_games(plut_dir, overrides),
        }

    def set_game(self, game_id: str) -> dict[str, Any]:
        """Switch active game ('iw5' or 't4'), persist in settings.json, and return fresh state."""
        with self._bake_lock:
            if self._bake_state["running"]:
                return {"ok": False, "error": "Cannot switch games while a bake is running."}
        try:
            gid = games_mod.normalize_game_id(game_id)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        self._active_game = gid
        self._cli_game_dir = None
        self._settings["active_game"] = gid
        try:
            _atomic_write_text(self._settings_path, json.dumps(self._settings, indent=2))
        except OSError:
            pass
        lm = self.list_maps()
        return {
            "ok": True,
            "active_game": gid,
            "profile": self._profile().to_dict(),
            "settings": self.get_settings(),
            "maps": lm.get("maps") or [],
        }

    def get_settings(self) -> dict[str, Any]:
        plut_dir, plut_err = self._resolve_plutonium_dir()
        prof = self._profile()
        adapter = self._adapter()
        game_dir, game_err = self._resolve_game_dir(plut_dir)
        work_root = self._effective_work_root()
        running_game = []
        try:
            running_game = [name for _pid, name in adapter.find_running_game_processes()]
        except Exception:
            pass
        map_dirs = _list_work_map_dirs(work_root, exclude_game_dirs=(prof.game_id == "iw5"))
        if prof.game_id == "iw5" and work_root.is_dir():
            cache_bytes = sum(_safe_dir_size_bytes(d) for d in map_dirs)
        else:
            cache_bytes = _safe_dir_size_bytes(work_root)
        return {
            "ok": True,
            "app_version": self._updater.status().get("installed_version", "1.0.0"),
            "active_game": prof.game_id,
            "game_profile": prof.to_dict(),
            "games": self.list_games().get("games", []),
            "plutonium_dir": str(plut_dir) if plut_dir else self._settings.get("plutonium_dir", ""),
            "game_dir": str(game_dir) if game_dir else self._game_dir_setting(),
            "game_dirs": {gid: self._game_dir_setting(gid) for gid in games_mod.GAME_ORDER},
            "work_root": str(work_root),
            "base_work_root": str(self._base_work_root()),
            "plutonium_ok": plut_dir is not None,
            "game_ok": game_dir is not None,
            "plutonium_error": plut_err,
            "game_error": game_err,
            "free_disk_gb": self._free_disk_gb(work_root),
            "cache_size_mb": round(cache_bytes / (1024.0 * 1024.0), 2),
            "cache_map_count": len(map_dirs),
            "game_running": len(running_game) > 0,
            "game_processes": running_game,
            "initial_map": self._initial_map,
        }

    def save_settings(
        self,
        plutonium_dir: str = "",
        game_dir: str = "",
        work_root: str | None = None,
        game_id: str | None = None,
    ) -> dict[str, Any]:
        gid = self._active_game if game_id is None else games_mod.normalize_game_id(game_id)
        self._cli_plutonium_dir = None
        if gid == self._active_game:
            self._cli_game_dir = None
        self._settings["plutonium_dir"] = (plutonium_dir or "").strip()
        g_clean = (game_dir or "").strip()
        gds = dict(self._settings.get("game_dirs") or {})
        gds[gid] = g_clean
        self._settings["game_dirs"] = gds
        if gid == "iw5":
            self._settings["game_dir"] = g_clean
        self._settings["active_game"] = self._active_game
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
            st = self.save_settings(chosen, self._game_dir_setting(), None)
        elif which == "game_dir":
            st = self.save_settings(self._settings.get("plutonium_dir", ""), chosen, None)
        else:
            st = self.save_settings(
                self._settings.get("plutonium_dir", ""),
                self._game_dir_setting(),
                chosen,
            )
        return {"ok": True, "cancelled": False, "path": chosen, "settings": st}

    # ------------------------------------------------------------------
    # Map Listing & Loading
    # ------------------------------------------------------------------
    def _find_map_dirs(self, mapname: str) -> tuple[Path, Path | None, Path | None]:
        """Return (map_work_dir, botnav_dir_or_none, ff_path_or_none)."""
        cap_mod.require_safe_map_name(mapname)
        adapter = self._adapter()
        prof = adapter.profile
        work_root = self._effective_work_root()
        map_work = (work_root / mapname).resolve()
        plut_dir, _ = self._resolve_plutonium_dir()
        game_dir, _ = self._resolve_game_dir(plut_dir)

        botnav_dir = prof.custom_nav_dir(plut_dir, game_dir, mapname)
        ff_path = adapter.find_map_ff(mapname, plut_dir, game_dir)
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
                    # Fail safe: treat an unreadable/corrupt non-empty overrides file as present
                    # so stale-work detection never silently hides or discards user edits.
                    try:
                        if cand.stat().st_size > 0:
                            return _normalize_overrides(None), True
                    except OSError:
                        return _normalize_overrides(None), True
        return _normalize_overrides(None), False

    def _is_work_newer_than_saved(self, mapname: str, map_work: Path, botnav_dir: Path | None) -> bool:
        if botnav_dir is None:
            return False
        prof = self._profile()
        w_bna = prof.resolve_file_for_ext(map_work, mapname, ".bna")
        s_bna = prof.resolve_file_for_ext(botnav_dir, mapname, ".bna")
        if w_bna is None or not w_bna.is_file():
            return False
        if s_bna is None or not s_bna.is_file():
            return True
        try:
            return w_bna.stat().st_size != s_bna.stat().st_size or (
                w_bna.stat().st_mtime > s_bna.stat().st_mtime + 1.0
            )
        except OSError:
            return False

    def list_maps(self) -> dict[str, Any]:
        adapter = self._adapter()
        prof = adapter.profile
        plut_dir, _ = self._resolve_plutonium_dir()
        game_dir, _ = self._resolve_game_dir(plut_dir)
        work_root = self._effective_work_root()

        entries: dict[str, dict[str, Any]] = {}
        for m in adapter.discover_maps(plut_dir, game_dir):
            name = m["map"]
            entries[name] = {
                "map": name,
                "ff_path": m.get("ff_path", ""),
                "botnav_dir": m.get("botnav_dir", ""),
                "saved_to_map": bool(m.get("custom_baked", m.get("saved_to_map", m.get("baked")))),
                "builtin_baked": bool(m.get("builtin_baked", False)),
                "builtin_bna_path": str(m.get("builtin_bna_path", "")),
                "present_files": int(m.get("present_files", 0)),
                "from_usermaps": bool(m.get("from_usermaps", False)),
            }

        if work_root.is_dir():
            for child in sorted(work_root.iterdir()):
                if not child.is_dir() or _is_junction_or_link(child):
                    continue
                name = child.name
                if not cap_mod.is_safe_map_name(name):
                    continue
                if not (
                    (child / "preview_2d.json").is_file()
                    or prof.resolve_file_for_ext(child, name, ".bna") is not None
                    or (child / "last_error.log").is_file()
                ):
                    continue
                if name not in entries:
                    botnav_dir = prof.custom_nav_dir(plut_dir, game_dir, name)
                    saved_cnt = prof.count_shipping_files(botnav_dir, name)
                    stock_dir = prof.stock_nav_dir(plut_dir, name)
                    builtin_bna = prof.resolve_file_for_ext(stock_dir, name, ".bna")
                    is_builtin = builtin_bna is not None
                    entries[name] = {
                        "map": name,
                        "ff_path": "",
                        "botnav_dir": str(botnav_dir) if botnav_dir else "",
                        "saved_to_map": saved_cnt == len(prof.required_exts),
                        "builtin_baked": is_builtin,
                        "builtin_bna_path": str(builtin_bna.resolve()) if is_builtin and builtin_bna else "",
                        "present_files": saved_cnt,
                        "from_usermaps": False,
                    }

        rows: list[dict[str, Any]] = []
        for name in sorted(entries.keys(), key=lambda m: map_names.map_sort_key(m, game=prof.game_id)):
            e = entries[name]
            map_work = work_root / name
            botnav_dir = Path(e["botnav_dir"]) if e["botnav_dir"] else None
            work_present = prof.count_shipping_files(map_work, name)
            has_repack = (map_work / "repack_cache.npz").is_file()
            has_error = (map_work / "last_error.log").is_file()
            ov, has_ov = self._read_overrides_for_map(map_work, botnav_dir)
            src_info = self._inspect_nav_sources(name, map_work, botnav_dir, plut_dir, has_ov)
            is_stale_work = bool(src_info["is_stale_work"])
            nav_source = str(src_info["nav_source"])
            custom_baked = bool(e["saved_to_map"] or (work_present == len(prof.required_exts) and not is_stale_work))
            builtin_baked = bool(e.get("builtin_baked", False))
            baked = custom_baked or builtin_baked
            has_preview = bool(
                (not is_stale_work and (map_work / "preview_2d.json").is_file())
                or custom_baked
                or builtin_baked
            )

            ready: bool | None = None
            warn_cnt = 0
            conn_pct: float | None = None
            req_rebake = False
            rdy_p = map_work / "readiness.json"
            if nav_source == "work" and rdy_p.is_file():
                try:
                    rd = json.loads(rdy_p.read_text(encoding="utf-8"))
                    ready = bool(rd.get("ready"))
                    warn_cnt = len(rd.get("warnings") or ())
                    conn_pct = rd.get("spawn_connectivity_pct")
                    req_rebake = bool(rd.get("requires_floor_rebake"))
                except Exception:
                    pass

            unsaved_changes = False if is_stale_work else self._is_work_newer_than_saved(name, map_work, botnav_dir)
            if is_stale_work and builtin_baked:
                status = "builtin"
            elif custom_baked:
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
                "game": prof.game_id,
                "display_name": map_names.display_name(name, game=prof.game_id),
                "label": map_names.format_map_label(name, game=prof.game_id),
                "status": status,
                "nav_source": nav_source,
                "is_stale_work": is_stale_work,
                "older_than_live": bool(src_info["older_than_live"]),
                "available_sources": list(src_info["available_sources"]),
                "baked": baked,
                "custom_baked": custom_baked,
                "builtin_baked": builtin_baked,
                "builtin_bna_path": e.get("builtin_bna_path", ""),
                "saved_to_map": e["saved_to_map"],
                "unsaved_changes": unsaved_changes,
                "present_files": max(e["present_files"], 0 if is_stale_work else work_present),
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

        return {"ok": True, "game": prof.game_id, "maps": rows, "work_root": str(work_root)}

    def _inspect_nav_sources(
        self,
        mapname: str,
        map_work: Path,
        botnav_dir: Path | None,
        plut_dir: Path | None,
        has_ov: bool = False,
    ) -> dict[str, Any]:
        """Inspect available nav sources (custom > builtin; work is uninstalled local cache)."""
        prof = self._profile()
        work_bna = prof.resolve_file_for_ext(map_work, mapname, ".bna")
        custom_bna = prof.resolve_file_for_ext(botnav_dir, mapname, ".bna")
        builtin_dir = prof.stock_nav_dir(plut_dir, mapname)
        builtin_bna = prof.resolve_file_for_ext(builtin_dir, mapname, ".bna")

        has_work = work_bna is not None and work_bna.is_file()
        has_custom = custom_bna is not None and custom_bna.is_file()
        has_builtin = builtin_bna is not None and builtin_bna.is_file()

        def _mtime(p: Path | None) -> float:
            if p is None or not p.is_file():
                return 0.0
            try:
                return float(p.stat().st_mtime)
            except OSError:
                return 0.0

        work_mtime = _mtime(work_bna) if has_work else 0.0
        custom_mtime = _mtime(custom_bna) if has_custom else 0.0
        builtin_mtime = _mtime(builtin_bna) if has_builtin else 0.0

        avail_dirs: dict[str, Path] = {}
        if has_custom and botnav_dir is not None:
            avail_dirs["custom"] = botnav_dir
        if has_builtin and builtin_dir is not None:
            avail_dirs["builtin"] = builtin_dir
        if has_work:
            avail_dirs["work"] = map_work

        work_older_than_builtin = bool(
            has_work
            and has_builtin
            and (builtin_mtime - work_mtime) > 1.0
            and not _same_file_content(work_bna, builtin_bna)
        )
        custom_older_than_builtin = bool(
            has_custom
            and has_builtin
            and (builtin_mtime - custom_mtime) > 1.0
            and not _same_file_content(custom_bna, builtin_bna)
        )
        is_stale_work = bool(work_older_than_builtin and (not has_ov) and (not has_custom))

        live_source = "custom" if has_custom else ("builtin" if has_builtin else "none")
        override = self._source_overrides.get((prof.game_id, mapname), "")
        if override and override in avail_dirs:
            nav_source = override
            nav_dir: Path | None = avail_dirs[override]
        elif has_custom and botnav_dir is not None:
            if has_work and (work_mtime - custom_mtime) > 1.0:
                nav_source = "work"
                nav_dir = map_work
            else:
                nav_source = "custom"
                nav_dir = botnav_dir
        elif has_work and not is_stale_work:
            nav_source = "work"
            nav_dir = map_work
        elif has_builtin and builtin_dir is not None:
            nav_source = "builtin"
            nav_dir = builtin_dir
        elif has_work:
            nav_source = "work"
            nav_dir = map_work
        else:
            nav_source = "none"
            nav_dir = None

        read_only = nav_source == "builtin"
        older_than_live = bool(
            (nav_source == "work" and work_older_than_builtin)
            or (nav_source == "custom" and custom_older_than_builtin)
        )
        return {
            "nav_dir": nav_dir,
            "nav_source": nav_source,
            "read_only": read_only,
            "avail_dirs": avail_dirs,
            "available_sources": [k for k in ("custom", "builtin", "work") if k in avail_dirs],
            "is_stale_work": is_stale_work,
            "work_older_than_live": work_older_than_builtin,
            "older_than_live": older_than_live,
            "live_source": live_source,
            "source_override": override if override in avail_dirs else "",
            "work_bna_mtime": work_mtime,
            "builtin_bna_mtime": builtin_mtime,
            "custom_bna_mtime": custom_mtime,
        }

    def _resolve_nav_source(
        self,
        mapname: str,
        map_work: Path,
        botnav_dir: Path | None,
        plut_dir: Path | None,
        has_ov: bool | None = None,
    ) -> tuple[Path | None, str, bool]:
        """Return (nav_dir, source_tag, read_only) for inspecting baked or Built-in maps."""
        if has_ov is None:
            _ov, has_ov = self._read_overrides_for_map(map_work, botnav_dir)
        info = self._inspect_nav_sources(mapname, map_work, botnav_dir, plut_dir, bool(has_ov))
        return info["nav_dir"], str(info["nav_source"]), bool(info["read_only"])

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
        prof = self._profile()
        sig_parts: list[Any] = [prof.game_id, str(nav_dir), source, read_only, preview_2d_mtime, tuple(sorted(disabled_links))]
        for ext in prof.required_exts + prof.optional_exts:
            p = prof.resolve_file_for_ext(nav_dir, mapname, ext)
            if p is not None and p.is_file():
                try:
                    st = p.stat()
                    sig_parts.append((ext, p.name, st.st_size, int(st.st_mtime_ns)))
                except OSError:
                    sig_parts.append((ext, p.name, 0, 0))
            else:
                sig_parts.append((ext, "", -1, 0))
        sig = tuple(sig_parts)
        cache_key = (prof.game_id, mapname)
        cached = self._preview_cache.get(cache_key)
        if cached is not None and cached[0] == sig:
            return cached[1], cached[2]

        preview, flags = _build_live_preview_from_dir(
            mapname,
            nav_dir,
            source=source,
            read_only=read_only,
            profile=prof,
            base_preview_2d=base_preview_2d,
            disabled_links=disabled_links,
        )
        self._preview_cache[cache_key] = (sig, preview, flags)
        return preview, flags

    def load_map(self, mapname: str) -> dict[str, Any]:
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}

        prof = self._profile()
        map_work, botnav_dir, ff_path = self._find_map_dirs(mapname)
        plut_dir, _ = self._resolve_plutonium_dir()

        overrides_obj, has_ov = self._read_overrides_for_map(map_work, botnav_dir)
        disabled_set = {int(x) for x in (overrides_obj.get("disabled_links") or ())}
        work_shipping = prof.count_shipping_files(map_work, mapname)
        saved_shipping = prof.count_shipping_files(botnav_dir, mapname)

        src_info = self._inspect_nav_sources(mapname, map_work, botnav_dir, plut_dir, has_ov)
        nav_dir = src_info["nav_dir"]
        nav_source = str(src_info["nav_source"])
        read_only = bool(src_info["read_only"])

        # CRITICAL: Never read work/<map>/{preview_2d.json,readiness.json} when viewing
        # a non-work source (builtin/custom), so stale scratch metadata cannot contaminate live views.
        base_preview_2d: dict[str, Any] | None = None
        preview_2d_mtime = 0.0
        readiness: dict[str, Any] | None = None
        if nav_source == "work":
            preview_p = map_work / "preview_2d.json"
            readiness_p = map_work / "readiness.json"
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

        preview: dict[str, Any] | None = None
        overlay_flags = {
            "has_zones": False,
            "has_vantages": False,
            "has_foliage": False,
            "has_sky": False,
            "has_water": False,
            "has_tanks": False,
        }
        if nav_dir is not None:
            try:
                preview, overlay_flags = self._load_live_preview_cached(
                    mapname,
                    nav_dir,
                    source=nav_source,
                    read_only=read_only,
                    base_preview_2d=base_preview_2d,
                    disabled_links=set() if nav_source == "builtin" else disabled_set,
                    preview_2d_mtime=preview_2d_mtime,
                )
            except Exception:
                preview = base_preview_2d
        elif base_preview_2d is not None:
            preview = base_preview_2d

        cache_p = map_work / "repack_cache.npz"
        cache_mb = round(cache_p.stat().st_size / (1024.0 * 1024.0), 2) if cache_p.is_file() else 0.0
        bvo1_src = prof.resolve_file_for_ext(nav_dir, mapname, ".bvo1") or prof.resolve_file_for_ext(map_work, mapname, ".bvo1")
        if bvo1_src is None and botnav_dir is not None:
            bvo1_src = prof.resolve_file_for_ext(botnav_dir, mapname, ".bvo1")
        obbs_count = (
            len(preview.get("foliage") or ())
            if preview is not None and "foliage" in preview
            else (_read_bvo1_obb_count(bvo1_src) if bvo1_src is not None else None)
        )

        stock_dir = prof.stock_nav_dir(plut_dir, mapname)
        builtin_bna = prof.resolve_file_for_ext(stock_dir, mapname, ".bna")
        builtin_baked = builtin_bna is not None
        mesh_cache_p = map_work / "preview_3d.npz"
        has_3d_mesh = bool(mesh_cache_p.is_file() or (ff_path is not None and ff_path.is_file()))

        err_log_p = map_work / "last_error.log"
        last_error_text = ""
        if err_log_p.is_file():
            try:
                last_error_text = err_log_p.read_text(encoding="utf-8", errors="replace")
            except OSError:
                last_error_text = ""

        has_work_cache = bool(map_work.is_dir() and not _is_junction_or_link(map_work))
        work_cache_mb = round(_safe_dir_size_bytes(map_work) / (1024.0 * 1024.0), 2) if has_work_cache else 0.0
        repack_cache_stale = self._is_repack_cache_stale_for_custom(mapname, map_work, botnav_dir, src_info)

        disp_name = map_names.display_name(mapname, game=prof.game_id)
        disp_label = map_names.format_map_label(mapname, game=prof.game_id)
        return {
            "ok": True,
            "game": prof.game_id,
            "map": mapname,
            "display_name": disp_name,
            "label": disp_label,
            "preview": preview,
            "readiness": readiness,
            "overrides": overrides_obj,
            "meta": {
                "game": prof.game_id,
                "game_profile": prof.to_dict(),
                "display_name": disp_name,
                "label": disp_label,
                "work_dir": str(map_work),
                "has_work_cache": has_work_cache,
                "work_cache_mb": work_cache_mb,
                "repack_cache_stale": repack_cache_stale,
                "botnav_dir": str(botnav_dir) if botnav_dir else "",
                "stock_nav_dir": str(stock_dir) if stock_dir else "",
                "ff_path": str(ff_path) if ff_path else "",
                "nav_source": nav_source,
                "read_only": read_only,
                "available_sources": list(src_info["available_sources"]),
                "is_stale_work": bool(src_info["is_stale_work"]),
                "work_older_than_live": bool(src_info["work_older_than_live"]),
                "older_than_live": bool(src_info["older_than_live"]),
                "live_source": str(src_info["live_source"]),
                "source_override": str(src_info["source_override"]),
                "has_preview": preview is not None,
                "has_3d_mesh": has_3d_mesh,
                "has_zones": overlay_flags.get("has_zones", False),
                "has_vantages": overlay_flags.get("has_vantages", False),
                "has_foliage": overlay_flags.get("has_foliage", False),
                "has_sky": overlay_flags.get("has_sky", False),
                "has_water": overlay_flags.get("has_water", False),
                "has_tanks": overlay_flags.get("has_tanks", False),
                "has_repack_cache": cache_p.is_file(),
                "repack_cache_mb": cache_mb,
                "has_all_shipping_work": work_shipping == len(prof.required_exts),
                "saved_to_map": saved_shipping == len(prof.required_exts),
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

        adapter = self._adapter()
        prof = adapter.profile
        map_work, botnav_dir, ff_path = self._find_map_dirs(mapname)
        plut_dir, _ = self._resolve_plutonium_dir()
        game_dir, _ = self._resolve_game_dir(plut_dir)
        _ov, has_ov = self._read_overrides_for_map(map_work, botnav_dir)
        nav_dir, nav_source, read_only = self._resolve_nav_source(
            mapname, map_work, botnav_dir, plut_dir, has_ov=has_ov
        )
        bounds: dict[str, float] | None = None
        cached_prev = self._preview_cache.get((prof.game_id, mapname))
        if cached_prev is not None and cached_prev[0][2] == nav_source:
            bounds = cached_prev[1].get("bounds")
        elif nav_source == "work" and (map_work / "preview_2d.json").is_file():
            try:
                bounds = json.loads((map_work / "preview_2d.json").read_text(encoding="utf-8")).get("bounds")
            except Exception:
                bounds = None
        elif nav_dir is not None:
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

        mesh_3d, props_mesh, was_cached = adapter.build_preview_3d_mesh(
            mapname,
            map_work,
            nav_dir,
            ff_path=ff_path,
            bounds=bounds,
            plut_dir=plut_dir,
            game_dir=game_dir,
        )
        return {
            "ok": True,
            "game": prof.game_id,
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

    def _is_repack_cache_stale_for_custom(
        self,
        mapname: str,
        map_work: Path,
        botnav_dir: Path | None,
        src_info: dict[str, Any],
    ) -> bool:
        """Return True when active source is 'custom' and local repack_cache belongs to a different/older work bake."""
        if str(src_info.get("nav_source")) != "custom" or botnav_dir is None:
            return False
        if not (map_work / "repack_cache.npz").is_file():
            return False
        prof = self._profile()
        return not _same_file_content(
            prof.resolve_file_for_ext(map_work, mapname, ".bna"),
            prof.resolve_file_for_ext(botnav_dir, mapname, ".bna"),
        )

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
        plut_dir, _ = self._resolve_plutonium_dir()
        prev_ov, has_ov = self._read_overrides_for_map(map_work, botnav_dir)
        src_info = self._inspect_nav_sources(mapname, map_work, botnav_dir, plut_dir, has_ov)
        if str(src_info["nav_source"]) == "builtin":
            return {
                "ok": False,
                "error": f"Cannot repack {mapname} while viewing the built-in shipped navmesh (read-only). Run Bake Custom Override first.",
            }
        cache_p = map_work / "repack_cache.npz"
        if not cache_p.is_file():
            return {
                "ok": False,
                "error": f"No repack cache found for {mapname}. Run Bake Map first.",
            }
        if self._is_repack_cache_stale_for_custom(mapname, map_work, botnav_dir, src_info):
            return {
                "ok": False,
                "error": (
                    f"Local repack cache for {mapname} is older than the installed usermaps override. "
                    "Run Re-Bake Map first before repacking overrides so newer installed geometry is not reverted."
                ),
            }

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
        prof = self._profile()
        game_dir, _ = self._resolve_game_dir(plut_dir)
        bvo1_p = map_work / prof.file_name_for_ext(mapname, ".bvo1")
        bvo1_backup: bytes | None = None
        if prev_ov["extra_foliage_keywords"] and not norm["extra_foliage_keywords"] and bvo1_p.is_file():
            bvo1_backup = bvo1_p.read_bytes()
            bvo1_p.unlink()

        import overrides as ov_mod

        try:
            res = ov_mod.repack_from_overrides(
                map_work,
                ov_path,
                ff_path=ff_path,
                game_id=prof.game_id,
                plut_dir=plut_dir,
                game_dir=game_dir,
            )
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
        prof = self._profile()
        work_root = self._effective_work_root()
        plut_dir, _ = self._resolve_plutonium_dir()
        game_dir, _ = self._resolve_game_dir(plut_dir)

        if getattr(sys, "frozen", False):
            cmd = [sys.executable, "--run-cli"]
        else:
            cmd = [sys.executable, "-u", str(GUI_DIR / "app.py"), "--run-cli"]

        cmd.extend(["--game", prof.game_id])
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

    def _build_batch_bake_cmd(self, mapnames: list[str], workers: int) -> list[str]:
        prof = self._profile()
        work_root = self._effective_work_root()
        plut_dir, _ = self._resolve_plutonium_dir()
        game_dir, _ = self._resolve_game_dir(plut_dir)

        if getattr(sys, "frozen", False):
            cmd = [sys.executable, "--run-cli"]
        else:
            cmd = [sys.executable, "-u", str(GUI_DIR / "app.py"), "--run-cli"]

        cmd.extend(["--game", prof.game_id])
        if plut_dir is not None:
            cmd.extend(["--plutonium-dir", str(plut_dir)])
        if game_dir is not None:
            cmd.extend(["--game-dir", str(game_dir)])
        cmd.extend(["--work-root", str(work_root)])
        cmd.extend(["bake-batch", *mapnames, "--workers", str(max(1, min(int(workers), 16)))])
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
            adapter = self._adapter()
            prof = adapter.profile
            adapter.refuse_if_game_running()
            work_root = self._effective_work_root()
            work_root.mkdir(parents=True, exist_ok=True)
            cap_mod.check_free_disk_gb(work_root)
            plut_dir, plut_err = self._resolve_plutonium_dir()
            if plut_dir is None:
                raise cap_mod.CaptureError(plut_err or "Plutonium folder not found.")
            game_dir, game_err = self._resolve_game_dir(plut_dir)
            if game_dir is None:
                raise cap_mod.CaptureError(game_err or f"{prof.display_name} game folder not found.")
            if adapter.find_map_ff(mapname, plut_dir, game_dir) is None and prof.game_id == "iw5":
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
            adapter = self._adapter()
            prof = adapter.profile
            adapter.refuse_if_game_running()
            work_root = self._effective_work_root()
            work_root.mkdir(parents=True, exist_ok=True)
            cap_mod.check_free_disk_gb(work_root)
            plut_dir, plut_err = self._resolve_plutonium_dir()
            if plut_dir is None:
                raise cap_mod.CaptureError(plut_err or "Plutonium folder not found.")
            game_dir, game_err = self._resolve_game_dir(plut_dir)
            if game_dir is None:
                raise cap_mod.CaptureError(game_err or f"{prof.display_name} game folder not found.")
            if prof.game_id == "iw5":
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
                self._preview_cache.pop((self._active_game, mapname), None)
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

    def _parse_rpc_batch_failures(
        self,
        queue: list[str],
        err_txt: str | None,
        err_msg: str | None,
        err_p: str | None,
    ) -> tuple[list[str], list[dict[str, Any]]]:
        """Extract exact per-map FAIL lines from a multi-map RPC batch failure instead of blaming queue[0]."""
        q_set = set(queue)
        parsed_failed: list[dict[str, Any]] = []
        failed_names: set[str] = set()
        haystack = "\n".join(s for s in (err_txt or "", err_msg or "") if s)
        for m in re.finditer(r"^\s*FAIL\s+(mp_[a-z0-9_-]+):\s*(.+?)\s*$", haystack, flags=re.MULTILINE):
            mp = m.group(1)
            reason = m.group(2).strip() or "Batch bake failed."
            if mp in q_set and mp not in failed_names:
                failed_names.add(mp)
                mp_err_p = err_p
                if mp != queue[0]:
                    mp_err_p, _ = self._persist_error_log(mp, reason, haystack.splitlines())
                parsed_failed.append({"map": mp, "error": reason, "error_log_path": mp_err_p})
        if parsed_failed:
            completed = [m for m in queue if m not in failed_names]
            return completed, parsed_failed
        return [], [{"map": queue[0], "error": err_msg or "Batch bake failed.", "error_log_path": err_p}]

    def _batch_bake_worker(self, queue: list[str], workers: int) -> None:
        total = len(queue)
        prof = self._profile()
        completed: list[str] = []
        failed: list[dict[str, Any]] = []
        last_err_p: str | None = None
        last_err_txt: str | None = None
        last_rdy: dict[str, Any] | None = None

        if prof.uses_live_rpc_batch and total >= 1:
            # RPC-backed games (e.g. WaW T4) run a single persistent bake-batch process
            # so one isolated t4mp.exe -dedicated stays alive across the entire queue.
            cmd = self._build_batch_bake_cmd(queue, workers)
            ok, cancelled, err_msg, err_p, err_txt, rdy = self._run_one_bake_subprocess(
                queue[0], cmd, batch_idx=1, batch_total=1, is_batch=False
            )
            if not cancelled:
                if ok:
                    completed = list(queue)
                    last_rdy = rdy
                else:
                    last_err_p = err_p
                    last_err_txt = err_txt
                    completed, failed = self._parse_rpc_batch_failures(queue, err_txt, err_msg, err_p)
                    if failed and failed[0]["map"] != queue[0]:
                        last_err_p = failed[0].get("error_log_path") or err_p
                # Remove stale last_error.log for every map that succeeded in this RPC batch
                for mp in completed:
                    mp_err = self._effective_work_root() / mp / "last_error.log"
                    if mp_err.is_file():
                        try:
                            mp_err.unlink()
                        except OSError:
                            pass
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
                    self._bake_state["error"] = err_msg or "Batch bake failed."
                    self._bake_state["error_log_path"] = last_err_p
                    self._bake_state["error_log_text"] = last_err_txt
            return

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
        prof = self._profile()
        map_work, botnav_dir, _ = self._find_map_dirs(mapname)
        plut_dir, _ = self._resolve_plutonium_dir()
        _ov, has_ov = self._read_overrides_for_map(map_work, botnav_dir)
        info = self._inspect_nav_sources(mapname, map_work, botnav_dir, plut_dir, has_ov)
        nav_source = str(info["nav_source"])
        nav_dir = info["nav_dir"]

        if nav_source == "builtin":
            raise ValueError(
                f"{mapname} is currently viewing the built-in shipped navmesh (read-only). "
                "Switch to a custom/work source or run Bake Custom Override first."
            )
        if nav_source == "custom" and botnav_dir is not None:
            if prof.has_all_shipping_files(botnav_dir, mapname):
                return botnav_dir, botnav_dir
            raise FileNotFoundError(
                f"Active usermaps override for {mapname} is missing one or more of the 6 shipping files."
            )
        if nav_source == "work" and nav_dir is not None:
            if prof.has_all_shipping_files(map_work, mapname):
                return map_work, botnav_dir
            raise FileNotFoundError(
                f"Active local work cache for {mapname} is missing one or more of the 6 shipping files."
            )

        if botnav_dir is not None and prof.has_all_shipping_files(botnav_dir, mapname):
            return botnav_dir, botnav_dir
        if prof.has_all_shipping_files(map_work, mapname):
            return map_work, botnav_dir
        raise FileNotFoundError(f"All 6 baked navmesh files were not found for {mapname}. Run Bake Map first.")

    def save_to_map_folder(self, mapname: str, dest_dir: str | None = None) -> dict[str, Any]:
        prof = self._profile()
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
            src_dir, default_botnav = self._resolve_shipping_source(mapname)
            validation = _validate_shipping_dir(mapname, src_dir, game_id=prof.game_id)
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

        same_dir = src_dir.resolve() == out_dir.resolve()
        out_dir.mkdir(parents=True, exist_ok=True)
        total_bytes = 0
        written: list[str] = []
        for ext in prof.required_exts + prof.optional_exts:
            src_f = prof.resolve_file_for_ext(src_dir, mapname, ext)
            if src_f is None or not src_f.is_file():
                continue
            dst_f = out_dir / prof.file_name_for_ext(mapname, ext)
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
            "game": prof.game_id,
            "map": mapname,
            "out_dir": str(out_dir),
            "already_saved": same_dir,
            "files_written": written,
            "bytes_total": total_bytes,
            "validation": validation,
        }

    def export_zip(self, mapname: str, dest_path: str | None = None) -> dict[str, Any]:
        prof = self._profile()
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
            src_dir, _ = self._resolve_shipping_source(mapname)
            validation = _validate_shipping_dir(mapname, src_dir, game_id=prof.game_id)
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
            for ext in prof.required_exts + prof.optional_exts:
                src_f = prof.resolve_file_for_ext(src_dir, mapname, ext)
                if src_f is None or not src_f.is_file():
                    continue
                arc_name = prof.file_name_for_ext(mapname, ext)
                arc = f"usermaps/{mapname}/botnav/{arc_name}"
                zf.write(src_f, arcname=arc)
                entries.append(arc)
            zf.writestr("INSTALL.txt", _build_install_txt(mapname, game_id=prof.game_id).encode("utf-8"))
            entries.append("INSTALL.txt")

        os.replace(tmp, target)
        return {
            "ok": True,
            "cancelled": False,
            "game": prof.game_id,
            "map": mapname,
            "zip_path": str(target),
            "entries": entries,
            "size_bytes": target.stat().st_size,
            "validation": validation,
        }

    def set_map_source(self, mapname: str, source: str) -> dict[str, Any]:
        """Explicitly switch active inspection source ('builtin', 'work', 'custom', or 'auto')."""
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}

        src = (source or "").strip().lower()
        if src not in ("builtin", "work", "custom", "auto"):
            return {"ok": False, "error": f"Invalid nav source: {source!r}"}

        gid = self._active_game
        if src == "auto":
            self._source_overrides.pop((gid, mapname), None)
        else:
            map_work, botnav_dir, _ff = self._find_map_dirs(mapname)
            plut_dir, _ = self._resolve_plutonium_dir()
            _ov, has_ov = self._read_overrides_for_map(map_work, botnav_dir)
            info = self._inspect_nav_sources(mapname, map_work, botnav_dir, plut_dir, has_ov)
            if src not in info["avail_dirs"]:
                return {"ok": False, "error": f"Source '{src}' is not available for {mapname}."}
            self._source_overrides[(gid, mapname)] = src

        self._preview_cache.pop((gid, mapname), None)
        return self.load_map(mapname)

    def discard_stale_work_cache(self, mapname: str) -> dict[str, Any]:
        """Remove a single map's stale work/<map>/ scratch folder via clear_map_cache()."""
        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}
        self._source_overrides.pop((self._active_game, mapname), None)
        return self.clear_map_cache(mapname)

    def clear_map_cache(self, mapname: str) -> dict[str, Any]:
        with self._bake_lock:
            if self._bake_state["running"]:
                return {"ok": False, "error": "Cannot clear map cache while a bake is running."}

        try:
            mapname = cap_mod.require_safe_map_name(mapname)
        except cap_mod.CaptureError as exc:
            return {"ok": False, "error": str(exc)}

        work_root = self._effective_work_root().resolve()
        target = (work_root / mapname).resolve()
        if target.parent != work_root:
            return {"ok": False, "error": f"Refusing to clear path outside work root: {mapname}"}

        gid = self._active_game
        self._preview_cache.pop((gid, mapname), None)
        if self._source_overrides.get((gid, mapname)) == "work":
            self._source_overrides.pop((gid, mapname), None)
        if not target.exists() and not _is_junction_or_link(target):
            return {
                "ok": True,
                "game": gid,
                "map": mapname,
                "work_dir": str(target),
                "freed_mb": 0.0,
                "existed": False,
            }

        # CRITICAL: unlink capture_root_* NTFS junctions inside target FIRST (shallow scan)
        # before measuring bytes or removing the single map subfolder.
        _cleanup_map_capture_roots(target)
        freed = _safe_dir_size_bytes(target)
        _safe_rmtree(target)
        return {
            "ok": True,
            "game": gid,
            "map": mapname,
            "work_dir": str(target),
            "freed_mb": round(freed / (1024.0 * 1024.0), 2),
            "existed": True,
        }

    def clear_temp_cache(self) -> dict[str, Any]:
        with self._bake_lock:
            if self._bake_state["running"]:
                return {"ok": False, "error": "Cannot clear temp cache while a bake is running."}

        gid = self._active_game
        work_root = self._effective_work_root()
        for k in [k for k in self._preview_cache if k[0] == gid]:
            self._preview_cache.pop(k, None)
        for k in [k for k in self._source_overrides if k[0] == gid]:
            self._source_overrides.pop(k, None)
        if not work_root.exists():
            return {"ok": True, "game": gid, "work_root": str(work_root), "freed_mb": 0.0, "cleared_maps": 0}

        # CRITICAL: unlink all capture_root_* NTFS junctions FIRST (shallow scan, never rglob)
        # before measuring bytes or removing work_root.
        map_dirs = _list_work_map_dirs(work_root, exclude_game_dirs=(gid == "iw5"))
        cleared_maps = len(map_dirs)
        has_sibling_games = gid == "iw5" and any(
            (work_root / og).exists() for og in games_mod.GAME_ORDER if og != "iw5"
        )
        if has_sibling_games:
            freed = 0
            for p in list(work_root.glob("capture_root_*")):
                if p.is_dir() and not _is_junction_or_link(p):
                    try:
                        cap_mod.remove_capture_root(p)
                    except Exception:
                        pass
                    if p.exists():
                        _safe_rmtree(p)
            for child in list(work_root.iterdir()):
                if child.name.lower() in games_mod.GAME_ORDER and child.name.lower() != "iw5":
                    continue
                if child.is_dir() and not _is_junction_or_link(child):
                    _cleanup_map_capture_roots(child)
                    freed += _safe_dir_size_bytes(child)
                    _safe_rmtree(child)
                elif _is_junction_or_link(child):
                    _safe_rmtree(child)
                else:
                    try:
                        freed += child.stat().st_size
                        child.unlink()
                    except OSError:
                        pass
        else:
            _cleanup_capture_roots(work_root)
            freed = _safe_dir_size_bytes(work_root)
            _safe_rmtree(work_root)
        return {
            "ok": True,
            "game": gid,
            "work_root": str(work_root),
            "freed_mb": round(freed / (1024.0 * 1024.0), 2),
            "cleared_maps": cleared_maps,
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
