"""Canonical friendly in-game map display names for IW5, DLC, and ported IW4/CoD4 maps.

Single lightweight, pure-Python, ASCII-only source shared by:
  - tools/navview/serve.py (Map Viewer)
  - tools/mapstudio/capture.py, cli.py, gui/api.py (Map Studio Baker GUI & CLI)

Matches tools/botplay.py::SHIPPED_MAP_NAMES and botwarfare/ui/bots_nextmatch.lua
on all 52 shipped IW5/DLC/ported maps (plus mp_test) and adds the 14 ported
MW2/CoD4 usermaps shipped in the 66-map v2 navmesh set.
Safe for PyInstaller frozen bundles (no external imports or file I/O).
"""

from __future__ import annotations

MAP_DISPLAY_NAMES: dict[str, str] = {
    "mp_abandon": "Carnival",
    "mp_afghan": "Afghan",
    "mp_aground_ss": "Aground",
    "mp_alpha": "Lockdown",
    "mp_boardwalk": "Boardwalk",
    "mp_boneyard": "Scrapyard",
    "mp_bootleg": "Bootleg",
    "mp_bravo": "Mission",
    "mp_brecourt": "Wasteland",
    "mp_burn_ss": "U-Turn",
    "mp_carbon": "Carbon",
    "mp_cement": "Foundation",
    "mp_checkpoint": "Karachi",
    "mp_citystreets": "District",
    "mp_compact": "Salvage",
    "mp_complex": "Bailout",
    "mp_convoy": "Ambush",
    "mp_countdown": "Countdown",
    "mp_courtyard_ss": "Erosion",
    "mp_crash": "Crash",
    "mp_creek": "Creek",
    "mp_crossfire": "Crossfire",
    "mp_crosswalk_ss": "Intersection",
    "mp_derail": "Derail",
    "mp_dome": "Dome",
    "mp_estate": "Estate",
    "mp_exchange": "Downturn",
    "mp_farm": "Downpour",
    "mp_favela": "Favela",
    "mp_fuel2": "Fuel",
    "mp_hardhat": "Hardhat",
    "mp_highrise": "Highrise",
    "mp_hillside_ss": "Getaway",
    "mp_interchange": "Interchange",
    "mp_invasion": "Invasion",
    "mp_italy": "Piazza",
    "mp_lambeth": "Fallen",
    "mp_meteora": "Sanctuary",
    "mp_moab": "Gulch",
    "mp_mogadishu": "Bakaara",
    "mp_morningwood": "Black Box",
    "mp_nightshift": "Skidrow",
    "mp_nola": "Parish",
    "mp_nuked": "Nuketown",
    "mp_overgrown": "Overgrown",
    "mp_overwatch": "Overwatch",
    "mp_paris": "Resistance",
    "mp_park": "Liberation",
    "mp_plaza2": "Arkaden",
    "mp_qadeem": "Oasis",
    "mp_radar": "Outpost",
    "mp_restrepo_ss": "Lookout",
    "mp_roughneck": "Off Shore",
    "mp_rust": "Rust",
    "mp_seatown": "Seatown",
    "mp_shipbreaker": "Decommission",
    "mp_shipment": "Shipment",
    "mp_six_ss": "Vortex",
    "mp_storm": "Storm",
    "mp_subbase": "Sub Base",
    "mp_terminal_cls": "Terminal",
    "mp_test": "TestMap",
    "mp_trailerpark": "Trailer Park",
    "mp_underground": "Underground",
    "mp_underpass": "Underpass",
    "mp_vacant": "Vacant",
    "mp_village": "Village",
}


def display_name(mapname: str | None) -> str:
    """Return the friendly in-game name for mapname, or '' if unknown."""
    key = str(mapname or "").strip().lower()
    return MAP_DISPLAY_NAMES.get(key, "")


def format_map_label(mapname: str | None) -> str:
    """Return 'Friendly (codename)' for known maps, or the raw codename for unknown maps."""
    raw = str(mapname or "").strip()
    if not raw:
        return ""
    friendly = display_name(raw)
    if friendly and friendly.lower() != raw.lower():
        return f"{friendly} ({raw})"
    return raw


def map_sort_key(mapname: str | None) -> tuple[str, str]:
    """Alphabetical sort key by friendly display name (falling back to codename), then codename."""
    raw = str(mapname or "").strip()
    friendly = display_name(raw)
    return ((friendly or raw).lower(), raw.lower())


def matches_map_query(mapname: str | None, query: str | None) -> bool:
    """Case-insensitive substring match against codename, friendly name, or 'Friendly (codename)'."""
    q = str(query or "").strip().lower()
    if not q:
        return True
    raw = str(mapname or "").strip()
    friendly = display_name(raw)
    haystack = f"{friendly} ({raw}) {raw}".lower() if friendly else raw.lower()
    return q in haystack
