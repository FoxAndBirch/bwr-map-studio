"""Build standalone bwmapcap.dll (x86, /Brepro, /PDBALTPATH:%_PDB%, /DBWMAPCAP_STANDALONE).

Plutonium-update immune capture plugin for BWR Map Studio:
  - Armed only by plugins/bwmapcap.on.<net_port> beside the DLL in a dedicated server.
  - Reads/writes plugins/bwmapcap/*.nmq and *.nmr.
  - kStartAfterMs = 3000 (fast map capture).
  - Omits Plutonium 0x4F93D7 / 0x543450 kLiveForms detour checks (checks DB3 PE +
    unpatched DB3 windows only) and omits weapontime_probe plugin_tls.
  - Verifies PE machine 0x014C, on_initialize export, and 0 binary leaks via
    tools/release.py --scan-only.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
PLUGIN_DIR = REPO / "tools" / "plugin"

CREATE_NO_WINDOW = 0x08000000
_SUBPROCESS_KW = {"creationflags": CREATE_NO_WINDOW} if sys.platform == "win32" else {}


def _resolve_msvc_x86(tmp: Path, extra_include: tuple[Path, ...] = ()) -> tuple[Path, dict[str, str]]:
    """Locate x86 MSVC cl.exe + INCLUDE/LIB from active dev shell or vswhere.exe."""
    cl_on_path = shutil.which("cl.exe")
    if cl_on_path and os.environ.get("INCLUDE") and os.environ.get("LIB"):
        cl_p = Path(cl_on_path).resolve()
        inc_str = ";".join(str(p) for p in extra_include)
        env = dict(os.environ, TMP=str(tmp), TEMP=str(tmp))
        if inc_str:
            env["INCLUDE"] = inc_str + ";" + env["INCLUDE"]
        return cl_p, env

    vs_roots: list[Path] = []
    vswhere = Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
    if vswhere.is_file():
        r = subprocess.run(
            [
                str(vswhere),
                "-latest",
                "-products",
                "*",
                "-requires",
                "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
                "-property",
                "installationPath",
            ],
            capture_output=True,
            text=True,
            **_SUBPROCESS_KW,
        )
        for line in r.stdout.splitlines():
            cand = Path(line.strip())
            if cand.is_dir():
                vs_roots.append(cand)
    for pf in (os.environ.get("ProgramFiles", r"C:\Program Files"), os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")):
        base = Path(pf) / "Microsoft Visual Studio"
        if base.is_dir():
            for yr in sorted(base.iterdir(), reverse=True):
                for ed in ("BuildTools", "Community", "Professional", "Enterprise"):
                    cand = yr / ed
                    if cand.is_dir() and cand not in vs_roots:
                        vs_roots.append(cand)

    msvc_dir: Path | None = None
    cl_path: Path | None = None
    for vs in vs_roots:
        tools_dir = vs / "VC" / "Tools" / "MSVC"
        if not tools_dir.is_dir():
            continue
        for ver_dir in sorted((p for p in tools_dir.iterdir() if p.is_dir()), reverse=True):
            for host_sub in (("Hostx64", "x86"), ("HostX64", "x86"), ("Hostx86", "x86")):
                c = ver_dir / "bin" / host_sub[0] / host_sub[1] / "cl.exe"
                if c.is_file():
                    msvc_dir = ver_dir
                    cl_path = c
                    break
            if cl_path is not None:
                break
        if cl_path is not None:
            break
    if msvc_dir is None or cl_path is None:
        raise FileNotFoundError("Could not locate x86 MSVC cl.exe (run from an x86 MSVC Developer Prompt or install VS C++ Build Tools)")

    sdk_root = Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) / "Windows Kits" / "10"
    sdk_inc_base = sdk_root / "Include"
    sdk_vers = sorted((p.name for p in sdk_inc_base.iterdir() if p.is_dir() and (p / "ucrt").is_dir()), reverse=True) if sdk_inc_base.is_dir() else []
    if not sdk_vers:
        raise FileNotFoundError(f"Could not locate Windows 10 SDK under {sdk_root}")
    sdk_ver = sdk_vers[0]

    inc = [
        *extra_include,
        msvc_dir / "include",
        sdk_root / "Include" / sdk_ver / "ucrt",
        sdk_root / "Include" / sdk_ver / "um",
        sdk_root / "Include" / sdk_ver / "shared",
    ]
    lib = [
        msvc_dir / "lib" / "x86",
        sdk_root / "Lib" / sdk_ver / "ucrt" / "x86",
        sdk_root / "Lib" / sdk_ver / "um" / "x86",
    ]
    env = dict(
        os.environ,
        INCLUDE=";".join(map(str, inc)),
        LIB=";".join(map(str, lib)),
        TMP=str(tmp),
        TEMP=str(tmp),
        PATH=str(cl_path.parent) + ";" + os.environ.get("PATH", ""),
    )
    return cl_path, env


def _pe_machine(path: Path) -> tuple[int, int]:
    b = path.read_bytes()
    pe = struct.unpack_from("<I", b, 0x3C)[0]
    return struct.unpack_from("<H", b, pe + 4)[0], len(b)


def build_bwmapcap(out_dir: Path, *, check_leaks: bool = True) -> Path:
    for p in (
        PLUGIN_DIR / "sdk" / "plutonium_sdk.hpp",
        PLUGIN_DIR / "navmeasure.cpp",
        PLUGIN_DIR / "navmeasure_core.hpp",
        PLUGIN_DIR / "navmeasure_guards.hpp",
        PLUGIN_DIR / "navmeasure_fault.hpp",
        PLUGIN_DIR / "navmeasure_chain.hpp",
        PLUGIN_DIR / "iw5_trace_guards.hpp",
    ):
        if not p.exists():
            raise FileNotFoundError(f"Missing required build input: {p}")

    out_dir.mkdir(parents=True, exist_ok=True)
    tmp = out_dir / "tmp"
    tmp.mkdir(parents=True, exist_ok=True)

    cl_path, env = _resolve_msvc_x86(tmp, extra_include=(PLUGIN_DIR / "sdk", PLUGIN_DIR))

    dll_path = out_dir / "bwmapcap.dll"
    cmd = [
        str(cl_path),
        "/nologo",
        "/std:c++20",
        "/MT",
        "/W3",
        "/O2",
        "/EHa",
        "/LD",
        "/Brepro",
        "/D_CRT_SECURE_NO_WARNINGS",
        "/DBWMAPCAP_STANDALONE",
        str(PLUGIN_DIR / "navmeasure.cpp"),
        f"/Fo:{out_dir / 'bwmapcap.obj'}",
        "/link",
        "/DLL",
        "/MACHINE:X86",
        "/Brepro",
        "/PDBALTPATH:%_PDB%",
        f"/OUT:{dll_path}",
    ]
    r = subprocess.run(cmd, cwd=out_dir, env=env, capture_output=True, text=True, **_SUBPROCESS_KW)
    text = (r.stdout + r.stderr).strip()
    if text:
        print(text)
    if r.returncode != 0 or not dll_path.is_file():
        raise RuntimeError(f"bwmapcap.dll compile failed (rc={r.returncode})")

    machine, nbytes = _pe_machine(dll_path)
    if machine != 0x014C:
        raise RuntimeError(f"Expected x86 PE machine 0x014C, got 0x{machine:04x}")

    dump = subprocess.run(
        [str(cl_path.parent / "dumpbin.exe"), "/exports", str(dll_path)],
        env=env,
        capture_output=True,
        text=True,
        **_SUBPROCESS_KW,
    )
    exports = [ln.strip() for ln in dump.stdout.splitlines() if "on_initialize" in ln]
    if not any(ln.split()[-1] == "on_initialize" for ln in exports):
        raise RuntimeError(f"on_initialize export missing from {dll_path}")

    # Verify the stripped build omitted probe-only code paths
    raw = dll_path.read_bytes().lower()
    if b"weapontime_probe" in raw:
        raise RuntimeError(f"Unexpected probe symbol leaked into {dll_path}")

    release_py = REPO / "tools" / "release.py"
    if check_leaks and release_py.is_file():
        scan_dir = Path(tempfile.mkdtemp(prefix="bwmapcap-scan-"))
        try:
            shutil.copy2(dll_path, scan_dir / dll_path.name)
            sr = subprocess.run(
                [sys.executable, str(release_py), "--scan-only", str(scan_dir)],
                cwd=REPO,
                capture_output=True,
                text=True,
                **_SUBPROCESS_KW,
            )
            if sr.stdout.strip():
                print(sr.stdout.strip())
            if sr.returncode != 0:
                raise RuntimeError(f"release.py --scan-only failed:\n{sr.stdout}\n{sr.stderr}")
        finally:
            shutil.rmtree(scan_dir, ignore_errors=True)

    sha = hashlib.sha256(dll_path.read_bytes()).hexdigest()
    print(f"built bwmapcap.dll: {nbytes} bytes, PE machine 0x{machine:04x}, sha256 {sha}")
    print(f"exports: {exports[0]}")
    print(f"out: {dll_path}")
    return dll_path


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", help="Output directory (defaults to <TEMP>/bwmapcap-build-<stamp>)")
    ap.add_argument("--no-leak-scan", action="store_true", help="Skip release.py --scan-only check")
    args = ap.parse_args()
    out = (
        Path(args.out).resolve()
        if args.out
        else Path(tempfile.gettempdir()) / time.strftime("bwmapcap-build-%Y%m%d-%H%M%S")
    )
    build_bwmapcap(out, check_leaks=not args.no_leak_scan)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
