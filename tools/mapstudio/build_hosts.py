"""Build clean, reproducible /PDBALTPATH:%_PDB% x86 nhost.exe and s1host.exe for Map Studio.

Verifies PE layout (x86, base 0x400000, relocation-free, LAA, no ASLR, .game ERW
0x401000..0x6C46000) and scans output with tools/release.py --scan-only for 0 leaks.
Always builds into an explicit output folder so existing host binaries stay untouched.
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
EH_DIR = REPO / "tools" / "enginehost"
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import build_bwmapcap  # noqa: E402

BASE = 0x400000
GAME_LO, GAME_HI = 0x401000, 0x6C46000
CREATE_NO_WINDOW = 0x08000000
_SUBPROCESS_KW = {"creationflags": CREATE_NO_WINDOW} if sys.platform == "win32" else {}


def _verify_host_pe(path: Path) -> dict[str, bool]:
    b = path.read_bytes()
    pe = struct.unpack_from("<I", b, 0x3C)[0]
    machine, chars = struct.unpack_from("<H", b, pe + 4)[0], struct.unpack_from("<H", b, pe + 22)[0]
    base = struct.unpack_from("<I", b, pe + 24 + 28)[0]
    dllch = struct.unpack_from("<H", b, pe + 24 + 70)[0]
    optsz = struct.unpack_from("<H", b, pe + 20)[0]
    nm, vs, va, rs = struct.unpack_from("<8sIII", b, pe + 24 + optsz)
    ch = struct.unpack_from("<I", b, pe + 24 + optsz + 36)[0]
    first = (nm.rstrip(b"\0").decode(), BASE + va, BASE + va + vs, rs, ch)
    return {
        "x86": machine == 0x14C,
        "base_400000": base == BASE,
        "no_relocs": bool(chars & 1),
        "laa": bool(chars & 0x20),
        "no_aslr": not (dllch & 0x40),
        "game_section": (
            first[0] == ".game"
            and first[1] == GAME_LO
            and ((first[2] + 0xFFF) & ~0xFFF) == GAME_HI
            and first[3] == 0
            and bool(ch & 0x20000000)
        ),
    }


def build_hosts(out_dir: Path, *, check_leaks: bool = True) -> tuple[Path, Path]:
    for p in (EH_DIR / "nhost.cpp", EH_DIR / "s1host.cpp"):
        if not p.exists():
            raise FileNotFoundError(f"Missing build input: {p}")

    out_dir.mkdir(parents=True, exist_ok=True)
    tmp = out_dir / "tmp"
    tmp.mkdir(parents=True, exist_ok=True)

    cl_path, env = build_bwmapcap._resolve_msvc_x86(tmp)

    built: list[Path] = []
    for name in ("nhost", "s1host"):
        src = EH_DIR / f"{name}.cpp"
        exe = out_dir / f"{name}.exe"
        cmd = [
            str(cl_path),
            "/nologo",
            "/std:c++17",
            "/EHa",
            "/MT",
            "/W3",
            "/O2",
            "/Brepro",
            f"/Fo:{out_dir / (name + '.obj')}",
            str(src),
            "/link",
            "/MACHINE:X86",
            "/SUBSYSTEM:CONSOLE",
            f"/BASE:{BASE:#x}",
            "/FIXED",
            "/DYNAMICBASE:NO",
            "/LARGEADDRESSAWARE",
            "/ENTRY:early_entry",
            "/SAFESEH:NO",
            "/LAST:.text",
            "/SECTION:.game,ERW",
            "/Brepro",
            "/PDBALTPATH:%_PDB%",
            f"/OUT:{exe}",
        ]
        r = subprocess.run(cmd, cwd=out_dir, env=env, capture_output=True, text=True, **_SUBPROCESS_KW)
        if r.stdout.strip():
            print(r.stdout.strip())
        if r.stderr.strip():
            print(r.stderr.strip())
        if r.returncode != 0 or not exe.is_file():
            raise RuntimeError(f"{name}.exe build failed (rc={r.returncode})")

        checks = _verify_host_pe(exe)
        if not all(checks.values()):
            raise RuntimeError(f"{name}.exe PE checks failed: {checks}")
        sha = hashlib.sha256(exe.read_bytes()).hexdigest()
        print(f"built {exe.name}: {exe.stat().st_size} bytes, sha256 {sha}, checks={checks}")
        built.append(exe)

    release_py = REPO / "tools" / "release.py"
    if check_leaks and release_py.is_file():
        scan_dir = Path(tempfile.mkdtemp(prefix="mapstudio-hosts-scan-"))
        try:
            for p in built:
                shutil.copy2(p, scan_dir / p.name)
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

    return built[0], built[1]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", help="Output directory")
    ap.add_argument("--no-leak-scan", action="store_true")
    args = ap.parse_args()
    out = (
        Path(args.out).resolve()
        if args.out
        else Path(tempfile.gettempdir()) / time.strftime("mapstudio-hosts-%Y%m%d-%H%M%S")
    )
    build_hosts(out, check_leaks=not args.no_leak_scan)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
