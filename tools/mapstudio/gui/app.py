"""BWR Map Studio Desktop GUI Launcher (pywebview js_api, zero HTTP server).

Usage:
  python tools/mapstudio/gui/app.py
  python tools/mapstudio/gui/app.py --work-root <dir> --map mp_compact
  python tools/mapstudio/gui/app.py --run-cli <bwr-bake args...>
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any

SINGLE_INSTANCE_MUTEX = "Local\\BWRMapStudio.SingleInstance"


def acquire_single_instance(name: str = SINGLE_INSTANCE_MUTEX) -> int | None:
    """Acquire a Windows named mutex; return handle or None if already running."""
    if sys.platform != "win32":
        return 1
    try:
        import ctypes

        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.CreateMutexW.restype = ctypes.c_void_p
        k32.CreateMutexW.argtypes = [ctypes.c_void_p, ctypes.c_bool, ctypes.c_wchar_p]
        handle = k32.CreateMutexW(None, False, name)
        if not handle:
            return None
        if ctypes.get_last_error() == 183:  # ERROR_ALREADY_EXISTS
            k32.CloseHandle(ctypes.c_void_p(handle))
            return None
        return int(handle)
    except Exception:
        return 1


def release_single_instance(handle: int | None) -> None:
    if sys.platform != "win32" or not handle or handle == 1:
        return
    try:
        import ctypes

        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.CloseHandle(ctypes.c_void_p(int(handle)))
    except Exception:
        pass


def _show_info_box(title: str, message: str) -> None:
    if sys.platform != "win32":
        return
    try:
        import ctypes

        ctypes.windll.user32.MessageBoxW(None, str(message), str(title), 0x40)
    except Exception:
        pass

GUI_DIR = Path(__file__).resolve().parent
MAPSTUDIO_DIR = GUI_DIR.parent
if getattr(sys, "frozen", False):
    _BUNDLE_ROOT = Path(sys._MEIPASS)  # type: ignore[attr-defined]
    for _p in (_BUNDLE_ROOT, _BUNDLE_ROOT / "mapstudio", _BUNDLE_ROOT / "mapstudio" / "gui", GUI_DIR):
        if str(_p) not in sys.path:
            sys.path.insert(0, str(_p))
else:
    for _p in (MAPSTUDIO_DIR, GUI_DIR):
        if str(_p) not in sys.path:
            sys.path.insert(0, str(_p))


def _resolve_index_html() -> Path:
    cands = [GUI_DIR / "index.html"]
    if getattr(sys, "frozen", False):
        meipass = Path(sys._MEIPASS)  # type: ignore[attr-defined]
        cands.insert(0, meipass / "mapstudio" / "gui" / "index.html")
        cands.insert(1, meipass / "gui" / "index.html")
    for c in cands:
        if c.is_file():
            return c.resolve()
    raise FileNotFoundError(f"Could not find index.html (searched: {cands})")


def _resolve_icon_ico() -> Path | None:
    cands = [GUI_DIR / "studio.ico"]
    if getattr(sys, "frozen", False):
        meipass = Path(sys._MEIPASS)  # type: ignore[attr-defined]
        cands.insert(0, meipass / "mapstudio" / "gui" / "studio.ico")
        cands.insert(1, meipass / "gui" / "studio.ico")
    for c in cands:
        if c.is_file():
            return c.resolve()
    return None


def main(argv: list[str] | None = None) -> int:
    raw_argv = list(sys.argv[1:] if argv is None else argv)

    # Child bake worker delegation (works identically from source and frozen .exe)
    if raw_argv and raw_argv[0] == "--run-cli":
        for _s in (sys.stdout, sys.stderr):
            _rc = getattr(_s, "reconfigure", None)
            if callable(_rc):
                try:
                    _rc(line_buffering=True)
                except Exception:
                    pass
        import cli as cli_mod

        return int(cli_mod.main(raw_argv[1:]))

    ap = argparse.ArgumentParser(prog="bwr-mapstudio", description="BWR Map Studio Desktop GUI")
    ap.add_argument("--plutonium-dir", type=Path, default=None, help="Override Plutonium root folder")
    ap.add_argument("--game-dir", type=Path, default=None, help="Override MW3 game folder")
    ap.add_argument("--work-root", type=Path, default=None, help="Override work/cache directory")
    ap.add_argument("--map", dest="initial_map", default=None, help="Initial map to open")
    ap.add_argument("--debug", action="store_true", help="Enable WebView DevTools")
    args = ap.parse_args(raw_argv)

    import webview
    from api import StudioAPI

    frozen = bool(getattr(sys, "frozen", False))
    mutex: int | None = None
    if frozen:
        mutex = acquire_single_instance()
        if mutex is None:
            _show_info_box("BWR Map Studio", "BWR Map Studio is already running.")
            return 0

    def _release_mutex_once() -> None:
        nonlocal mutex
        if mutex is not None:
            h = mutex
            mutex = None
            release_single_instance(h)

    index_path = _resolve_index_html()
    icon_path = _resolve_icon_ico()
    api = StudioAPI(
        plutonium_dir=args.plutonium_dir,
        game_dir=args.game_dir,
        work_root=args.work_root,
        initial_map=args.initial_map,
        on_shutdown_release=_release_mutex_once,
    )

    window = webview.create_window(
        title="BWR Map Studio",
        url=index_path.as_uri(),
        js_api=api,
        width=1360,
        height=860,
        min_size=(1040, 680),
        frameless=True,
        easy_drag=False,
        background_color="#c0c0c0",
    )
    api.attach_window(window)
    api.start_background_update_check(delay_s=2.0)

    def _on_closing() -> None:
        try:
            api.shutdown()
        except Exception:
            pass

    def _on_closed() -> None:
        try:
            api.shutdown()
        except Exception:
            pass

    window.events.closing += _on_closing
    window.events.closed += _on_closed
    try:
        start_kw: dict[str, Any] = {"debug": bool(args.debug)}
        if icon_path is not None:
            start_kw["icon"] = str(icon_path)
        webview.start(**start_kw)  # type: ignore[arg-type]
    finally:
        try:
            api.shutdown()
        except Exception:
            pass
        _release_mutex_once()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
