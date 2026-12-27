# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller spec for standalone x64 bwr-bake.exe (BWR Map Studio Wave 2.5 CLI).

Bundles:
  - 32-bit /Brepro /PDBALTPATH:%_PDB% nhost.exe, s1host.exe, bwmapcap.dll
  - bwmapcap_spawn.gsc
  - Pure-Python Map Studio + navbake pipeline with optimize=2 (docstrings stripped)
  - Explicitly excludes unicorn / uchost / f5 / f7b
"""

import os
from pathlib import Path

SPEC_DIR = Path(SPECPATH).resolve()
REPO_ROOT = SPEC_DIR.parents[1]
STAGED_BIN = Path(os.environ.get("BWR_MAPSTUDIO_STAGED_BIN", str(SPEC_DIR / "staged_bin"))).resolve()

_HAS_T4 = (SPEC_DIR / "games" / "t4.py").is_file()

binaries = [
    (str(STAGED_BIN / "nhost.exe"), "bin"),
    (str(STAGED_BIN / "s1host.exe"), "bin"),
    (str(STAGED_BIN / "bwmapcap.dll"), "bin"),
]
if _HAS_T4 and (STAGED_BIN / "navmeasure_t4.dll").is_file():
    binaries.append((str(STAGED_BIN / "navmeasure_t4.dll"), "bin"))
datas = [
    (str(SPEC_DIR / "bwmapcap_spawn.gsc"), "bin"),
    (str(SPEC_DIR / "version.json"), "mapstudio"),
]

pathex = [
    str(SPEC_DIR),
    str(REPO_ROOT / "tools"),
    str(REPO_ROOT / "tools" / "enginehost"),
    str(REPO_ROOT / "tools" / "plugin"),
    str(REPO_ROOT / "tools" / "navbake"),
    str(REPO_ROOT / "tools" / "navbake" / "poly"),
]

hiddenimports = [
    "numpy",
    "shapely",
    "shapely.geometry",
    "shapely.ops",
    "shapely.strtree",
    "shapely.prepared",
    "pyzstd",
    "updater",
    "capture",
    "map_names",
    "preview_builder",
    "games",
    "games.base",
    "games.iw5",
    "pure_db3_world",
    "pure_tracesvc",
    "bare_floor",
    "surface_decode",
    "layer1_bake",
    "pipeline",
    "overrides",
    "ehproto",
    "navmeasure_codec",
    "navmeasure_triggers",
    "iw5ff",
    "zoneinputs",
    "physics",
    "gameobjects",
    "v2_hazards",
    "steep_walk_audit",
    "drop_lip_guard",
    "bnav",
    "bnm1",
    "btz",
    "extract_bvo1",
    "bake_btz",
    "bake_btc1",
    "bake_sky",
    "areafile",
    "polyareas",
    "polyconvex",
    "polyfilter",
    "exactedge",
    "polyborders",
    "wallends",
    "planner",
]
if _HAS_T4:
    hiddenimports += [
        "games.t4",
        "t4_seed_bake",
        "t4_batch_bake",
        "t4_moves",
        "t4_bvo1",
        "t4_hazards",
        "t4_rpc_client",
        "water_tiers",
        "bake_tank",
        "btc1vantages",
    ]

excludes = [
    "unicorn",
    "uchost",
    "tracesvc",
    "f5",
    "f5_stored",
    "f7b",
    "n2replay",
    "s0replay",
    "s1client",
    "s1ents",
    "s2move",
    "capworld",
    "worldgate",
    "tkinter",
    "_tkinter",
    "unittest",
    "pydoc",
    "doctest",
    "matplotlib",
    "scipy",
    "PIL",
]

a = Analysis(
    [str(SPEC_DIR / "cli.py")],
    pathex=pathex,
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=excludes,
    noarchive=False,
    optimize=2,
)

pyz = PYZ(a.pure, a.zipped_data)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="bwr-bake",
    icon=str(SPEC_DIR / "gui" / "studio.ico"),
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=True,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)
