# Contributing to BWR Map Studio

Thanks for helping improve BWR Map Studio! This guide covers setting up the Python and 32-bit C++ build toolchain, running the GUI and CLI from source, building standalone executables, and verifying changes cleanly before opening a pull request.

---

## Prerequisites

- **Windows 10 / 11 (64-bit)**
- **Python 3.11 - 3.13**
- **Visual Studio 2022** with the **Desktop development with C++** workload (MSVC C++20, **Win32 / x86** toolset for `nhost.exe`, `s1host.exe`, and `bwmapcap.dll`)
- **Call of Duty: Modern Warfare 3 (PC) with Plutonium IW5** (required only for live map capture/baking; UI and offline repack development can run on existing work caches)

Install Python dependencies:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install pyinstaller numpy shapely pyzstd pywebview
```

---

## Running from Source

```powershell
# Mapper CLI
python tools/mapstudio/cli.py list
python tools/mapstudio/cli.py check mp_my_map

# Desktop Studio GUI (native pywebview window, zero HTTP server)
python tools/mapstudio/gui/app.py
```

---

## Building the Native Hosts & Standalone Executables

Open a **Visual Studio 2022 x86 Native Tools Command Prompt** (or activate `amd64_x86` MSVC environment variables) so 32-bit `cl.exe` and `link.exe` are on `PATH`:

```powershell
# 1. Syntax check all Python modules
python -m compileall -q tools

# 2. Build frozen Mapper CLI (bwr-bake.exe) and stage native x86 capture/host binaries
python tools/mapstudio/build_cli.py --out build-cli

# 3. Build frozen Desktop Studio GUI (BWR-MapStudio.exe), reusing staged native binaries
python tools/mapstudio/build_studio.py --out build-studio --reuse-staged-bin build-cli/staged_bin
```

To compile the Windows installer (`BWR-MapStudio-<ver>-Setup.exe`) with Inno Setup 6, stage both `.exe` files into a folder and run:

```powershell
ISCC.exe /DAppVersion=v1.0.0 /DDistDir=release-out\stage-setup-dist /Orelease-out installer\bwr_mapstudio.iss
```

---

## Style & Safety Rules

- **Zero-touch capture isolation:** Capture must always run inside a temporary isolated sandbox. Never modify the user's real Plutonium `plugins/` folder, config files, or read account files/command lines.
- **Refuse capture while MW3 is running:** Preserve the running-process guard and the 5 GB free-disk-space check before starting any capture.
- **Keep 3D/2D GUI assets pure ASCII & 100% offline:** `tools/mapstudio/gui/` (`index.html`, `studio.css`, `studio.js`) must have zero external CDN imports, zero background web server, and 0% idle GPU usage when the 3D view is idle.
- **Clean binary hygiene:** Native x86 binaries must link with `/PDBALTPATH:%_PDB%` so local paths are never embedded.
- **No retail game assets:** Never commit `.ff` map files, raw capture dumps, or personal paths. Preserve LF line endings across all Python, C++, and web files.

---

## Pull Request Checklist

- [ ] `python -m compileall -q tools` passes cleanly
- [ ] `bwr-bake.exe` and `BWR-MapStudio.exe` build cleanly under MSVC x86 + PyInstaller (if touching builders, native C++, or packaging)
- [ ] Any baked map change passes `bwr-bake check <mapname>` with all 6 file hash bindings valid
- [ ] GUI changes verified in both 2D Floor-Slice and 3D WebGL2 views with clean window close
- [ ] No personal paths, credentials, raw capture dumps, or retail `.ff` files included
