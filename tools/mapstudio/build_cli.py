"""Build standalone frozen bwr-bake.exe + /PDBALTPATH host binaries + leak scan (Stage 2.2).

Steps:
  1. Builds /Brepro /PDBALTPATH:%_PDB% bwmapcap.dll, nhost.exe, s1host.exe into <out>/staged_bin/.
  2. Ensures a clean scratch PyInstaller venv (or uses --pyinstaller-python).
  3. Freezes bwr-bake.exe via bwr_bake.spec (optimize=2, zero unicorn/uchost/f5).
  4. Runs tools/release.py --scan-only on BOTH staged_bin/ and dist/bwr-bake.exe -> 0 leaks.
  5. Prints exact path, byte size, and SHA-256 of every built binary.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import shutil
import subprocess
import sys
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


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


_PYI_REQUIRED_IMPORTS = ("PyInstaller", "numpy", "shapely", "pyzstd")
_PYI_PIP_PACKAGES = ("pyinstaller", "numpy", "shapely", "pyzstd")


def _ensure_pyinstaller_python(venv_dir: Path, override: Path | None = None) -> Path:
    check_expr = "import " + ", ".join(_PYI_REQUIRED_IMPORTS)
    if override is not None:
        py = Path(override).resolve()
        chk_o = subprocess.run([str(py), "-c", check_expr], capture_output=True, text=True, **_SUBPROCESS_KW)
        if chk_o.returncode != 0:
            subprocess.run(
                [str(py), "-m", "pip", "install", "--quiet", *_PYI_PIP_PACKAGES],
                check=True,
                **_SUBPROCESS_KW,
            )
        return py
    # Check if current python already has all required packages
    chk = subprocess.run(
        [sys.executable, "-c", check_expr],
        capture_output=True,
        text=True,
        **_SUBPROCESS_KW,
    )
    if chk.returncode == 0:
        return Path(sys.executable)
    vpy = venv_dir / "Scripts" / "python.exe"
    if not vpy.is_file():
        subprocess.run([sys.executable, "-m", "venv", str(venv_dir)], check=True, **_SUBPROCESS_KW)
    chk2 = subprocess.run([str(vpy), "-c", check_expr], capture_output=True, **_SUBPROCESS_KW)
    if chk2.returncode != 0:
        subprocess.run(
            [str(vpy), "-m", "pip", "install", "--quiet", *_PYI_PIP_PACKAGES],
            check=True,
            **_SUBPROCESS_KW,
        )
    return vpy


def build_bwr_bake(out_dir: Path, *, pyinstaller_python: Path | None = None) -> dict:
    out_dir = Path(out_dir).resolve()
    staged_bin = out_dir / "staged_bin"
    dist_dir = out_dir / "dist"
    work_dir = out_dir / "pyi_build"
    venv_dir = out_dir / "pyi_venv"

    staged_bin.mkdir(parents=True, exist_ok=True)
    dist_dir.mkdir(parents=True, exist_ok=True)

    # 1. Build /Brepro /PDBALTPATH:%_PDB% bwmapcap.dll + nhost.exe + s1host.exe (0 leaks)
    dll_p = build_bwmapcap.build_bwmapcap(out_dir / "build_bwmapcap", check_leaks=True)
    nhost_p, s1host_p = build_hosts.build_hosts(out_dir / "build_hosts", check_leaks=True)
    for src in (dll_p, nhost_p, s1host_p):
        shutil.copy2(src, staged_bin / src.name)

    # 2. Run PyInstaller with bwr_bake.spec
    pyi_py = _ensure_pyinstaller_python(venv_dir, override=pyinstaller_python)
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
        str(HERE / "bwr_bake.spec"),
    ]
    r = subprocess.run(cmd, cwd=REPO, env=env, capture_output=True, text=True, **_SUBPROCESS_KW)
    if r.returncode != 0:
        raise RuntimeError(f"PyInstaller failed (rc={r.returncode}):\n{r.stdout[-1500:]}\n{r.stderr[-1500:]}")

    exe_p = dist_dir / "bwr-bake.exe"
    if not exe_p.is_file():
        raise RuntimeError(f"Expected frozen executable missing: {exe_p}")

    # 3. Leak scan BOTH dist/ (bwr-bake.exe) AND staged_bin/ when release.py is present
    release_py = REPO / "tools" / "release.py"
    if release_py.is_file():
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


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--pyinstaller-python", type=Path, default=None)
    args = ap.parse_args()
    out = args.out or (Path(os.environ.get("TEMP", ".")) / time.strftime("bwr-bake-build-%Y%m%d-%H%M%S"))
    import json
    info = build_bwr_bake(out, pyinstaller_python=args.pyinstaller_python)
    print(json.dumps(info, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
