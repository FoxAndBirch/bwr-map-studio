"""Multi-game registry for BWR Map Studio (MW3 IW5, WaW T4, future Plutonium titles)."""

from __future__ import annotations

from pathlib import Path
from typing import Any

from .base import BakeResult, BatchBakeResult, GameBakerAdapter, GameProfile
from .iw5 import IW5_PROFILE, IW5BakerAdapter

try:
    from .t4 import T4_PROFILE, T4BakerAdapter
except ImportError:
    T4_PROFILE = None  # type: ignore[assignment]
    T4BakerAdapter = None  # type: ignore[assignment]

_ADAPTER_FACTORIES: dict[str, type[Any]] = {
    "iw5": IW5BakerAdapter,
}
if T4BakerAdapter is not None:
    _ADAPTER_FACTORIES["t4"] = T4BakerAdapter

GAME_ORDER: tuple[str, ...] = tuple(_ADAPTER_FACTORIES.keys())


def normalize_game_id(game_id: str | None) -> str:
    gid = (game_id or "iw5").strip().lower()
    if gid in ("mw3", "iw5mp"):
        gid = "iw5"
    elif "t4" in _ADAPTER_FACTORIES and gid in ("waw", "t4mp", "cod5"):
        gid = "t4"
    if gid not in _ADAPTER_FACTORIES:
        raise ValueError(f"Unknown game id {game_id!r}; expected one of: {', '.join(GAME_ORDER)}")
    return gid


def get_game(game_id: str | None = "iw5") -> GameBakerAdapter:
    gid = normalize_game_id(game_id)
    return _ADAPTER_FACTORIES[gid]()


def list_game_profiles() -> list[GameProfile]:
    return [get_game(gid).profile for gid in GAME_ORDER]


def discover_installed_games(
    plut_dir: Path | None,
    game_dirs: dict[str, Path | None] | None = None,
) -> list[dict[str, Any]]:
    """Return profile metadata + detection status for every registered game."""
    overrides = game_dirs or {}
    rows: list[dict[str, Any]] = []
    for gid in GAME_ORDER:
        adapter = get_game(gid)
        ov = overrides.get(gid)
        detected_dir: Path | None = None
        err: str | None = None
        try:
            detected_dir = adapter.discover_game_dir(plut_dir, ov)
        except Exception as exc:
            err = str(exc)
        d = adapter.profile.to_dict()
        d["game_dir"] = str(detected_dir) if detected_dir else (str(ov) if ov else "")
        d["game_ok"] = detected_dir is not None
        d["game_error"] = err
        rows.append(d)
    return rows


__all__ = [
    "BakeResult",
    "BatchBakeResult",
    "GAME_ORDER",
    "GameBakerAdapter",
    "GameProfile",
    "IW5BakerAdapter",
    "IW5_PROFILE",
    "T4BakerAdapter",
    "T4_PROFILE",
    "discover_installed_games",
    "get_game",
    "list_game_profiles",
    "normalize_game_id",
]
