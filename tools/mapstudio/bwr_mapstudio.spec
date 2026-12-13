# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller spec for standalone x64 BWR-MapStudio.exe (Desktop GUI + CLI worker).

Bundles:
  - tools/mapstudio/gui/{index.html,studio.css,studio.js} + pywebview runtime
  - 32-bit /Brepro /PDBALTPATH:%_PDB% nhost.exe, s1host.exe, bwmapcap.dll
  - bwmapcap_spawn.gsc
  - Pure-Python Map Studio + navbake pipeline with optimize=2 (docstrings stripped)
  - Explicitly excludes unicorn / uchost / tracesvc / f5 / f7b
"""

import os
from pathlib import Path
from PyInstaller.utils.hooks import collect_data_files, collect_dynamic_libs, collect_submodules

SPEC_DIR = Path(SPECPATH).resolve()
GUI_DIR = SPEC_DIR / "gui"
REPO_ROOT = SPEC_DIR.parents[1]
STAGED_BIN = Path(os.environ.get("BWR_MAPSTUDIO_STAGED_BIN", str(SPEC_DIR / "staged_bin"))).resolve()

binaries = [
    (str(STAGED_BIN / "nhost.exe"), "bin"),
    (str(STAGED_BIN / "s1host.exe"), "bin"),
    (str(STAGED_BIN / "bwmapcap.dll"), "bin"),
]
datas = [
    (str(SPEC_DIR / "bwmapcap_spawn.gsc"), "bin"),
    (str(SPEC_DIR / "version.json"), "mapstudio"),
    (str(GUI_DIR / "index.html"), "mapstudio/gui"),
    (str(GUI_DIR / "studio.css"), "mapstudio/gui"),
    (str(GUI_DIR / "studio.js"), "mapstudio/gui"),
    (str(GUI_DIR / "studio.ico"), "mapstudio/gui"),
]

# Collect pywebview / pythonnet / clr_loader Windows WebView2 runtime data & DLLs
for pkg in ("webview", "clr_loader", "pythonnet"):
    try:
        datas += collect_data_files(pkg)
    except Exception:
        pass
    try:
        binaries += collect_dynamic_libs(pkg)
    except Exception:
        pass

pathex = [
    str(GUI_DIR),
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
    "webview",
    "webview.platforms.winforms",
    "webview.platforms.edgechromium",
    "clr",
    "clr_loader",
    "pythonnet",
    "api",
    "cli",
    "updater",
    "capture",
    "map_names",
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
try:
    hiddenimports += [
        m for m in collect_submodules("webview")
        if not any(bad in m for bad in ("qt", "gtk", "cocoa", "android", "cef"))
    ]
except Exception:
    pass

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
    "PyQt5",
    "PyQt6",
    "PySide2",
    "PySide6",
    "qtpy",
    "gi",
    "cefpython3",
]

a = Analysis(
    [str(GUI_DIR / "app.py")],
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
    name="BWR-MapStudio",
    icon=str(GUI_DIR / "studio.ico"),
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)
