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

    index_path = _resolve_index_html()
    icon_path = _resolve_icon_ico()
    api = StudioAPI(
        plutonium_dir=args.plutonium_dir,
        game_dir=args.game_dir,
        work_root=args.work_root,
        initial_map=args.initial_map,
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
        start_kw: dict[str, object] = {"debug": bool(args.debug)}
        if icon_path is not None:
            start_kw["icon"] = str(icon_path)
        webview.start(**start_kw)  # type: ignore[arg-type]
    finally:
        try:
            api.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
