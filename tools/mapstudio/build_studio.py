"""Build standalone frozen BWR-MapStudio.exe + /PDBALTPATH host binaries + leak scan.

Steps:
  1. Builds /Brepro /PDBALTPATH:%_PDB% bwmapcap.dll, nhost.exe, s1host.exe into <out>/staged_bin/.
  2. Ensures a clean scratch PyInstaller venv with pyinstaller, numpy, shapely, pyzstd, pywebview.
  3. Freezes BWR-MapStudio.exe via bwr_mapstudio.spec (windowed, optimize=2, zero unicorn/uchost).
  4. Runs tools/release.py --scan-only on BOTH staged_bin/ and dist/ -> 0 leaks.
  5. Optionally runs headless --run-cli verification (no GUI window spawned, never steals focus).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import build_bwmapcap  # noqa: E402
import build_hosts  # noqa: E402

CREATE_NO_WINDOW = 0x08000000
_SUBPROCESS_KW = {"creationflags": CREATE_NO_WINDOW} if sys.platform == "win32" else {}

_STUDIO_REQUIRED_IMPORTS = ("PyInstaller", "numpy", "shapely", "pyzstd", "webview")
_STUDIO_PIP_PACKAGES = ("pyinstaller", "numpy", "shapely", "pyzstd", "pywebview")


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _ensure_studio_python(venv_dir: Path, override: Path | None = None) -> Path:
    check_expr = "import " + ", ".join(_STUDIO_REQUIRED_IMPORTS)
    if override is not None:
        py = Path(override).resolve()
        chk_o = subprocess.run([str(py), "-c", check_expr], capture_output=True, text=True, **_SUBPROCESS_KW)
        if chk_o.returncode != 0:
            subprocess.run(
                [str(py), "-m", "pip", "install", "--quiet", *_STUDIO_PIP_PACKAGES],
                check=True,
                **_SUBPROCESS_KW,
            )
        return py
    chk = subprocess.run([sys.executable, "-c", check_expr], capture_output=True, text=True, **_SUBPROCESS_KW)
    if chk.returncode == 0:
        return Path(sys.executable)
    vpy = venv_dir / "Scripts" / "python.exe"
    if not vpy.is_file():
        subprocess.run([sys.executable, "-m", "venv", str(venv_dir)], check=True, **_SUBPROCESS_KW)
    chk2 = subprocess.run([str(vpy), "-c", check_expr], capture_output=True, **_SUBPROCESS_KW)
    if chk2.returncode != 0:
        subprocess.run(
            [str(vpy), "-m", "pip", "install", "--quiet", *_STUDIO_PIP_PACKAGES],
            check=True,
            **_SUBPROCESS_KW,
        )
    return vpy


def build_bwr_mapstudio(
    out_dir: Path,
    *,
    pyinstaller_python: Path | None = None,
    reuse_staged_bin: Path | None = None,
    check_leaks: bool = True,
) -> dict:
    out_dir = Path(out_dir).resolve()
    staged_bin = out_dir / "staged_bin"
    dist_dir = out_dir / "dist"
    work_dir = out_dir / "pyi_build"
    venv_dir = out_dir / "pyi_venv"

    staged_bin.mkdir(parents=True, exist_ok=True)
    dist_dir.mkdir(parents=True, exist_ok=True)

    # 1. Stage /Brepro /PDBALTPATH host binaries
    if reuse_staged_bin is not None:
        src_bin = Path(reuse_staged_bin).resolve()
        for name in ("bwmapcap.dll", "nhost.exe", "s1host.exe"):
            sp = src_bin / name
            if not sp.is_file():
                raise FileNotFoundError(f"Missing staged binary: {sp}")
            shutil.copy2(sp, staged_bin / name)
    else:
        dll_p = build_bwmapcap.build_bwmapcap(out_dir / "build_bwmapcap", check_leaks=check_leaks)
        nhost_p, s1host_p = build_hosts.build_hosts(out_dir / "build_hosts", check_leaks=check_leaks)
        for src in (dll_p, nhost_p, s1host_p):
            shutil.copy2(src, staged_bin / src.name)

    # 2. Freeze BWR-MapStudio.exe with PyInstaller
    pyi_py = _ensure_studio_python(venv_dir, override=pyinstaller_python)
    env = dict(os.environ, BWR_MAPSTUDIO_STAGED_BIN=str(staged_bin))
    cmd = [
        str(pyi_py),
        "-m",
        "PyInstaller",
        "--noconfirm",
        "--clean",
        "--distpath",
        str(dist_dir),
        "--workpath",
        str(work_dir),
        str(HERE / "bwr_mapstudio.spec"),
    ]
    r = subprocess.run(cmd, cwd=REPO, env=env, capture_output=True, text=True, **_SUBPROCESS_KW)
    if r.returncode != 0:
        raise RuntimeError(f"PyInstaller failed (rc={r.returncode}):\n{r.stdout[-1500:]}\n{r.stderr[-1500:]}")

    exe_p = dist_dir / "BWR-MapStudio.exe"
    if not exe_p.is_file():
        raise RuntimeError(f"Expected frozen executable missing: {exe_p}")

    # 3. Leak scan BOTH staged_bin/ and dist/ when release.py is present
    release_py = REPO / "tools" / "release.py"
    if check_leaks and release_py.is_file():
        for target in (staged_bin, dist_dir):
            sr = subprocess.run(
                [sys.executable, str(release_py), "--scan-only", str(target)],
                cwd=REPO,
                capture_output=True,
                text=True,
                **_SUBPROCESS_KW,
            )
            if sr.stdout.strip():
                print(sr.stdout.strip())
            if sr.returncode != 0:
                raise RuntimeError(f"release.py --scan-only failed on {target}:\n{sr.stdout}\n{sr.stderr}")

    artifacts = {}
    for p in (exe_p, staged_bin / "bwmapcap.dll", staged_bin / "nhost.exe", staged_bin / "s1host.exe"):
        artifacts[p.name] = {
            "path": str(p),
            "bytes": p.stat().st_size,
            "mb": round(p.stat().st_size / (1024 * 1024), 2),
            "sha256": _sha256(p),
        }
    return {"out_dir": str(out_dir), "exe": str(exe_p), "artifacts": artifacts}


def verify_frozen_studio_headless(
    exe: Path,
    *,
    plutonium_dir: Path | None = None,
    check_map: str | None = None,
    check_dir: Path | None = None,
) -> dict:
    """Verify frozen BWR-MapStudio.exe via --run-cli without opening any GUI window."""
    exe = Path(exe).resolve()
    base = [str(exe), "--run-cli"]
    if plutonium_dir is not None:
        base += ["--plutonium-dir", str(plutonium_dir)]
    base += ["--json"]

    r_list = subprocess.run(base + ["list"], capture_output=True, text=True, **_SUBPROCESS_KW)
    if r_list.returncode != 0:
        raise RuntimeError(f"BWR-MapStudio.exe --run-cli --json list failed (rc={r_list.returncode}):\n{r_list.stderr}")
    listed = json.loads(r_list.stdout)

    listed_maps = listed.get("maps", []) if isinstance(listed, dict) else (listed if isinstance(listed, list) else [])
    out: dict = {"list_rc": r_list.returncode, "listed_count": len(listed_maps)}

    if check_map and check_dir:
        r_chk = subprocess.run(
            base + ["check", check_map, "--dir", str(check_dir)],
            capture_output=True,
            text=True,
            **_SUBPROCESS_KW,
        )
        if r_chk.returncode != 0:
            raise RuntimeError(
                f"BWR-MapStudio.exe --run-cli --json check {check_map} failed (rc={r_chk.returncode}):\n{r_chk.stderr}"
            )
        out["check_rc"] = r_chk.returncode
        out["check"] = json.loads(r_chk.stdout)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--pyinstaller-python", type=Path, default=None)
    ap.add_argument("--reuse-staged-bin", type=Path, default=None)
    ap.add_argument("--no-leak-scan", action="store_true")
    ap.add_argument("--verify-plutonium-dir", type=Path, default=None)
    ap.add_argument("--verify-map", default=None)
    ap.add_argument("--verify-dir", type=Path, default=None)
    args = ap.parse_args()
    out = args.out or (Path(tempfile.gettempdir()) / time.strftime("bwr-mapstudio-build-%Y%m%d-%H%M%S"))
    info = build_bwr_mapstudio(
        out,
        pyinstaller_python=args.pyinstaller_python,
        reuse_staged_bin=args.reuse_staged_bin,
        check_leaks=not args.no_leak_scan,
    )
    if args.verify_plutonium_dir or args.verify_map:
        info["headless_verify"] = verify_frozen_studio_headless(
            Path(info["exe"]),
            plutonium_dir=args.verify_plutonium_dir,
            check_map=args.verify_map,
            check_dir=args.verify_dir,
        )
    print(json.dumps(info, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
