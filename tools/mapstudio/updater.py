"""Standalone signed GitHub Releases auto-updater for BWR Map Studio.

100% standalone (stdlib + Windows CNG bcrypt.dll + shell32.dll via ctypes,
zero imports from codlab, zero third-party packages).

Security & UX invariants:
- Background startup check fetches ONLY the tiny signed latest.json +
  latest.json.sig manifest (check-only, 5 s timeout, silent when offline).
  Zero installer/ZIP bytes are ever downloaded until the user explicitly clicks
  Download & Install.
- Fail closed on invalid/missing signature, unknown key_id, repo mismatch,
  non-HTTPS URL, redirect > 5 hops or off the 4-host GitHub allowlist,
  downgrade (semver(remote) <= semver(installed)), or SHA-256 mismatch (deletes
  staged file immediately).
"""

from __future__ import annotations

import base64
import ctypes
from ctypes import wintypes
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import ssl
import struct
import subprocess
import sys
import threading
import time
from typing import Any, Callable
import urllib.error
import urllib.parse
import urllib.request

EXPECTED_REPO = "FoxAndBirch/bwr-map-studio"
PRODUCT_NAME = "BWR Map Studio"
LOCALAPPDATA_DIRNAME = "BWRMapStudio"
FORCE_CHECK_ENV = "BWR_MAPSTUDIO_FORCE_UPDATE_CHECK"
FALLBACK_VERSION = "1.0.0"

LATEST_MANIFEST_URL = (
    f"https://github.com/{EXPECTED_REPO}/releases/latest/download/latest.json"
)
LATEST_SIG_URL = (
    f"https://github.com/{EXPECTED_REPO}/releases/latest/download/latest.json.sig"
)

ALLOWED_HOSTS: frozenset[str] = frozenset({
    "github.com",
    "objects.githubusercontent.com",
    "release-assets.githubusercontent.com",
    "github-releases.githubusercontent.com",
})

MAX_REDIRECTS = 5
CHECK_TIMEOUT_S = 5.0
DOWNLOAD_TIMEOUT_S = 60.0
MAX_MANIFEST_BYTES = 256 * 1024
MAX_SIG_BYTES = 4096
DOWNLOAD_CHUNK_BYTES = 64 * 1024

# Pinned ECDSA-P256 public keys in 72-byte Windows CNG BCRYPT_ECCPUBLIC_BLOB
# layout: struct.pack("<II", 0x31534345, 32) + X(32B) + Y(32B) (144 hex chars).
PINNED_PUBLIC_KEYS: dict[str, str] = {
    "foxandbirch-release-2026-1": (
        "454353312000000066ad1745ff02d384a4f69c26177d8e0f9afadffeeae20b46"
        "ea7479637a736105519836617114b44907cb125928fbc1edfce1ddb4c09a4979"
        "5117c6f22e46ff46"
    ),
}

BCRYPT_ECDSA_PUBLIC_P256_MAGIC = 0x31534345  # "ECS1"
BCRYPT_ECDSA_P256_ALGORITHM = "ECDSA_P256"
BCRYPT_ECCPUBLIC_BLOB = "ECCPUBLICBLOB"

_SEMVER_RE = re.compile(
    r"^[vV]?(\d+)\.(\d+)\.(\d+)(?:-([0-9A-Za-z.-]+))?(?:\+[0-9A-Za-z.-]+)?$"
)
_SHA256_RE = re.compile(r"^[0-9a-fA-F]{64}$")
_SAFE_FILENAME_RE = re.compile(r"^[A-Za-z0-9._-]+$")


class UpdateError(Exception):
    """Base error raised by the Map Studio updater."""


class UpdateSecurityError(UpdateError):
    """Raised when signature, host, redirect, repo, or hash validation fails."""


# -- Version & path helpers ---------------------------------------------------


def normalize_version(version: str) -> str:
    """Strip whitespace and leading v/V prefix."""
    text = str(version or "").strip()
    if text[:1] in ("v", "V"):
        text = text[1:]
    return text


def parse_semver(version: str) -> tuple[int, int, int, str]:
    """Parse [v]MAJOR.MINOR.PATCH[-prerelease] strictly."""
    text = str(version or "").strip()
    m = _SEMVER_RE.match(text)
    if not m:
        raise ValueError(f"Invalid semantic version: {version!r}")
    return int(m.group(1)), int(m.group(2)), int(m.group(3)), (m.group(4) or "")


def is_newer_version(remote: str, installed: str) -> bool:
    """Return True iff remote > installed (strictly rejects downgrades/equals)."""
    rmaj, rmin, rpat, rpre = parse_semver(remote)
    imaj, imin, ipat, ipre = parse_semver(installed)
    if (rmaj, rmin, rpat) != (imaj, imin, ipat):
        return (rmaj, rmin, rpat) > (imaj, imin, ipat)
    if rpre == ipre:
        return False
    if not rpre and ipre:
        return True
    if rpre and not ipre:
        return False
    return rpre > ipre


def is_frozen() -> bool:
    return bool(getattr(sys, "frozen", False))


def app_install_dir() -> Path:
    if is_frozen():
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


def local_data_dir() -> Path:
    local = os.environ.get("LOCALAPPDATA") or str(Path.home() / "AppData" / "Local")
    return Path(local) / LOCALAPPDATA_DIRNAME


def read_installed_version(version_file: Path | None = None) -> tuple[str, str]:
    """Return (version, repo) from bundled tools/mapstudio/version.json."""
    candidates: list[Path] = []
    if version_file is not None:
        candidates.append(Path(version_file))
    else:
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass:
            candidates.append(Path(meipass) / "mapstudio" / "version.json")
            candidates.append(Path(meipass) / "version.json")
        candidates.append(Path(__file__).resolve().parent / "version.json")
    for p in candidates:
        if p.is_file():
            try:
                data = json.loads(p.read_text(encoding="utf-8"))
                ver = normalize_version(data.get("version") or FALLBACK_VERSION)
                repo = str(data.get("repo") or EXPECTED_REPO).strip() or EXPECTED_REPO
                parse_semver(ver)
                return ver, repo
            except Exception:
                pass
    return FALLBACK_VERSION, EXPECTED_REPO


def detect_install_mode(install_dir: Path | None = None, *, frozen: bool | None = None) -> str:
    """Return 'source', 'setup', or 'portable'."""
    is_frz = is_frozen() if frozen is None else bool(frozen)
    if not is_frz:
        return "source"
    root = Path(install_dir) if install_dir is not None else app_install_dir()
    meta_path = root / "install_meta.json"
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            if str(meta.get("install_type") or "").strip().lower() == "setup":
                return "setup"
        except Exception:
            pass
    return "portable"


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8", newline="\n")
    os.replace(tmp, path)


def _downloads_dir() -> Path:
    return Path.home() / "Downloads"


# -- Preferences (updater.json) -----------------------------------------------


def default_prefs() -> dict[str, Any]:
    return {
        "auto_check": True,
        "skipped_version": "",
        "last_checked_utc": "",
        "last_attempted_apply_version": "",
    }


def load_prefs(path: Path) -> dict[str, Any]:
    prefs = default_prefs()
    if path.is_file():
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                if "auto_check" in raw:
                    prefs["auto_check"] = bool(raw["auto_check"])
                if "skipped_version" in raw:
                    prefs["skipped_version"] = normalize_version(str(raw["skipped_version"] or ""))
                if "last_checked_utc" in raw:
                    prefs["last_checked_utc"] = str(raw["last_checked_utc"] or "")
                if "last_attempted_apply_version" in raw:
                    prefs["last_attempted_apply_version"] = normalize_version(
                        str(raw["last_attempted_apply_version"] or "")
                    )
        except Exception:
            pass
    return prefs


def save_prefs(path: Path, prefs: dict[str, Any]) -> None:
    clean = {
        "auto_check": bool(prefs.get("auto_check", True)),
        "skipped_version": normalize_version(str(prefs.get("skipped_version") or "")),
        "last_checked_utc": str(prefs.get("last_checked_utc") or ""),
        "last_attempted_apply_version": normalize_version(
            str(prefs.get("last_attempted_apply_version") or "")
        ),
    }
    _atomic_write_json(path, clean)


# -- Windows CNG ECDSA-P256 verification (bcrypt.dll) -------------------------


def _parse_public_blob_hex(blob_hex: str) -> bytes:
    text = str(blob_hex or "").strip()
    if len(text) != 144:
        raise UpdateSecurityError("Pinned public key blob must be 72 bytes (144 hex chars)")
    try:
        blob = bytes.fromhex(text)
    except ValueError as exc:
        raise UpdateSecurityError("Pinned public key blob is not valid hex") from exc
    magic, cb_key = struct.unpack_from("<II", blob, 0)
    if magic != BCRYPT_ECDSA_PUBLIC_P256_MAGIC or cb_key != 32:
        raise UpdateSecurityError("Pinned public key blob header is invalid or unconfigured")
    return blob


def verify_ecdsa_p256_signature(
    payload_bytes: bytes,
    sig_b64: str,
    key_id: str,
    *,
    pinned_keys: dict[str, str] | None = None,
) -> None:
    """Verify a raw 64-byte IEEE P1363 ECDSA-P256 SHA-256 signature via Windows CNG."""
    if sys.platform != "win32":
        raise UpdateSecurityError("ECDSA-P256 verification via Windows CNG requires Windows")
    keys = PINNED_PUBLIC_KEYS if pinned_keys is None else pinned_keys
    if not key_id or key_id not in keys:
        raise UpdateSecurityError(f"Unknown signing key_id: {key_id!r}")
    pub_blob = _parse_public_blob_hex(keys[key_id])

    sig_text = (sig_b64 or "").strip()
    if not sig_text:
        raise UpdateSecurityError("Missing signature payload")
    try:
        sig_raw = base64.b64decode(sig_text, validate=True)
    except Exception as exc:
        raise UpdateSecurityError("Signature is not valid base64") from exc
    if len(sig_raw) != 64:
        raise UpdateSecurityError(f"Expected 64-byte raw P1363 signature, got {len(sig_raw)} bytes")

    digest = hashlib.sha256(payload_bytes).digest()

    bcrypt = ctypes.WinDLL("bcrypt")
    bcrypt.BCryptOpenAlgorithmProvider.argtypes = [
        ctypes.POINTER(ctypes.c_void_p),
        wintypes.LPCWSTR,
        wintypes.LPCWSTR,
        wintypes.DWORD,
    ]
    bcrypt.BCryptOpenAlgorithmProvider.restype = ctypes.c_long

    bcrypt.BCryptImportKeyPair.argtypes = [
        ctypes.c_void_p,
        ctypes.c_void_p,
        wintypes.LPCWSTR,
        ctypes.POINTER(ctypes.c_void_p),
        ctypes.c_char_p,
        wintypes.DWORD,
        wintypes.DWORD,
    ]
    bcrypt.BCryptImportKeyPair.restype = ctypes.c_long

    bcrypt.BCryptVerifySignature.argtypes = [
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_char_p,
        wintypes.DWORD,
        ctypes.c_char_p,
        wintypes.DWORD,
        wintypes.DWORD,
    ]
    bcrypt.BCryptVerifySignature.restype = ctypes.c_long

    bcrypt.BCryptDestroyKey.argtypes = [ctypes.c_void_p]
    bcrypt.BCryptDestroyKey.restype = ctypes.c_long
    bcrypt.BCryptCloseAlgorithmProvider.argtypes = [ctypes.c_void_p, wintypes.DWORD]
    bcrypt.BCryptCloseAlgorithmProvider.restype = ctypes.c_long

    h_alg = ctypes.c_void_p()
    h_key = ctypes.c_void_p()
    try:
        st = bcrypt.BCryptOpenAlgorithmProvider(
            ctypes.byref(h_alg), BCRYPT_ECDSA_P256_ALGORITHM, None, 0
        )
        if st != 0:
            raise UpdateSecurityError(f"BCryptOpenAlgorithmProvider failed (0x{st & 0xFFFFFFFF:08x})")
        st = bcrypt.BCryptImportKeyPair(
            h_alg,
            None,
            BCRYPT_ECCPUBLIC_BLOB,
            ctypes.byref(h_key),
            ctypes.create_string_buffer(pub_blob, len(pub_blob)),
            len(pub_blob),
            0,
        )
        if st != 0:
            raise UpdateSecurityError(f"BCryptImportKeyPair failed (0x{st & 0xFFFFFFFF:08x})")
        st = bcrypt.BCryptVerifySignature(
            h_key,
            None,
            ctypes.create_string_buffer(digest, len(digest)),
            len(digest),
            ctypes.create_string_buffer(sig_raw, len(sig_raw)),
            len(sig_raw),
            0,
        )
        if st != 0:
            raise UpdateSecurityError(f"Release signature verification failed (0x{st & 0xFFFFFFFF:08x})")
    finally:
        if h_key:
            bcrypt.BCryptDestroyKey(h_key)
        if h_alg:
            bcrypt.BCryptCloseAlgorithmProvider(h_alg, 0)


# -- Strict HTTPS fetch with manual <= 5-hop 4-host redirect loop ------------


def validate_download_url(
    url: str,
    *,
    allowed_hosts: frozenset[str] = ALLOWED_HOSTS,
) -> str:
    """Validate URL is strict HTTPS on the exact allowed host list."""
    text = str(url or "").strip()
    parsed = urllib.parse.urlsplit(text)
    if parsed.scheme.lower() != "https":
        raise UpdateSecurityError(f"Non-HTTPS URL rejected: {text!r}")
    if parsed.username or parsed.password:
        raise UpdateSecurityError("URL credentials are not allowed")
    host = (parsed.hostname or "").lower()
    if not host or host not in allowed_hosts:
        raise UpdateSecurityError(f"Host {host!r} is not on the release allowlist")
    return text


class _NoRedirectHandler(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):  # noqa: ANN001
        return None


def open_https_allowlisted(
    url: str,
    *,
    timeout: float,
    allowed_hosts: frozenset[str] = ALLOWED_HOSTS,
    ssl_context: ssl.SSLContext | None = None,
    max_redirects: int = MAX_REDIRECTS,
):
    """Open an HTTPS response enforcing scheme + host allowlist on every redirect hop."""
    ctx = ssl_context if ssl_context is not None else ssl.create_default_context()
    opener = urllib.request.build_opener(
        urllib.request.HTTPSHandler(context=ctx),
        _NoRedirectHandler(),
    )
    current = validate_download_url(url, allowed_hosts=allowed_hosts)
    hops = 0
    while True:
        req = urllib.request.Request(
            current,
            headers={
                "User-Agent": "BWRMapStudio-Updater/1.0",
                "Accept": "*/*",
            },
        )
        try:
            resp = opener.open(req, timeout=timeout)
            return resp, current
        except urllib.error.HTTPError as exc:
            if exc.code in (301, 302, 303, 307, 308):
                loc = exc.headers.get("Location")
                exc.close()
                if not loc:
                    raise UpdateSecurityError("Redirect response missing Location header") from exc
                hops += 1
                if hops > max_redirects:
                    raise UpdateSecurityError(f"Exceeded maximum redirects ({max_redirects})") from exc
                nxt = urllib.parse.urljoin(current, loc.strip())
                current = validate_download_url(nxt, allowed_hosts=allowed_hosts)
                continue
            raise


def fetch_bytes_allowlisted(
    url: str,
    *,
    timeout: float = CHECK_TIMEOUT_S,
    max_bytes: int = MAX_MANIFEST_BYTES,
    allowed_hosts: frozenset[str] = ALLOWED_HOSTS,
    ssl_context: ssl.SSLContext | None = None,
) -> bytes:
    resp, _final_url = open_https_allowlisted(
        url,
        timeout=timeout,
        allowed_hosts=allowed_hosts,
        ssl_context=ssl_context,
    )
    try:
        chunks: list[bytes] = []
        total = 0
        while True:
            chunk = resp.read(16384)
            if not chunk:
                break
            total += len(chunk)
            if total > max_bytes:
                raise UpdateSecurityError(f"Response exceeded {max_bytes} byte limit")
            chunks.append(chunk)
        return b"".join(chunks)
    finally:
        resp.close()


# -- Signed manifest parsing & validation -------------------------------------


def _validate_asset(
    raw: Any,
    label: str,
    *,
    allowed_hosts: frozenset[str] = ALLOWED_HOSTS,
) -> dict[str, Any]:
    if not isinstance(raw, dict):
        raise UpdateSecurityError(f"Manifest {label} asset missing or invalid")
    filename = str(raw.get("filename") or "").strip()
    if not filename or not _SAFE_FILENAME_RE.match(filename) or ".." in filename:
        raise UpdateSecurityError(f"Unsafe {label} filename: {filename!r}")
    url = validate_download_url(str(raw.get("url") or ""), allowed_hosts=allowed_hosts)
    sha256 = str(raw.get("sha256") or "").strip().lower()
    if not _SHA256_RE.match(sha256):
        raise UpdateSecurityError(f"Invalid {label} SHA-256")
    try:
        size_bytes = int(raw.get("size_bytes") or 0)
    except (TypeError, ValueError) as exc:
        raise UpdateSecurityError(f"Invalid {label} size_bytes") from exc
    if size_bytes <= 0:
        raise UpdateSecurityError(f"Invalid {label} size_bytes: {size_bytes}")
    return {
        "filename": filename,
        "url": url,
        "sha256": sha256,
        "size_bytes": size_bytes,
    }


def verify_and_parse_manifest(
    manifest_bytes: bytes,
    sig_text: str,
    *,
    expected_repo: str = EXPECTED_REPO,
    pinned_keys: dict[str, str] | None = None,
    allowed_hosts: frozenset[str] = ALLOWED_HOSTS,
) -> dict[str, Any]:
    """Verify ECDSA-P256 signature over raw latest.json bytes and validate schema."""
    try:
        data = json.loads(manifest_bytes.decode("utf-8"))
    except Exception as exc:
        raise UpdateSecurityError("Manifest is not valid UTF-8 JSON") from exc
    if not isinstance(data, dict):
        raise UpdateSecurityError("Manifest root must be a JSON object")

    key_id = str(data.get("key_id") or "").strip()
    verify_ecdsa_p256_signature(manifest_bytes, sig_text, key_id, pinned_keys=pinned_keys)

    if data.get("schema_version") != 1:
        raise UpdateSecurityError(f"Unsupported manifest schema_version: {data.get('schema_version')!r}")
    repo = str(data.get("repo") or "").strip()
    if repo != expected_repo:
        raise UpdateSecurityError(f"Manifest repo mismatch: expected {expected_repo!r}, got {repo!r}")

    version = normalize_version(str(data.get("version") or ""))
    try:
        parse_semver(version)
    except ValueError as exc:
        raise UpdateSecurityError(str(exc)) from exc

    tag = str(data.get("tag") or f"v{version}").strip()
    published_at = str(data.get("published_at") or "").strip()
    release_url = validate_download_url(
        str(data.get("release_url") or f"https://github.com/{expected_repo}/releases/tag/{tag}"),
        allowed_hosts=allowed_hosts,
    )
    summary = " ".join(str(data.get("summary") or "").split())[:500]
    installer = _validate_asset(data.get("installer"), "installer", allowed_hosts=allowed_hosts)
    portable = None
    if data.get("portable") is not None:
        portable = _validate_asset(data.get("portable"), "portable", allowed_hosts=allowed_hosts)
    cli_asset = None
    if data.get("cli") is not None:
        cli_asset = _validate_asset(data.get("cli"), "cli", allowed_hosts=allowed_hosts)

    return {
        "schema_version": 1,
        "key_id": key_id,
        "repo": repo,
        "version": version,
        "tag": tag,
        "published_at": published_at,
        "release_url": release_url,
        "summary": summary,
        "installer": installer,
        "portable": portable,
        "cli": cli_asset,
    }


# -- Streaming verified download ----------------------------------------------


def download_and_verify_file(
    url: str,
    dest_path: Path,
    expected_sha256: str,
    *,
    expected_size: int = 0,
    timeout: float = DOWNLOAD_TIMEOUT_S,
    progress_cb: Callable[[int, int], None] | None = None,
    allowed_hosts: frozenset[str] = ALLOWED_HOSTS,
    ssl_context: ssl.SSLContext | None = None,
) -> Path:
    """Download url to dest_path verifying SHA-256; delete staged file on mismatch."""
    want_sha = expected_sha256.strip().lower()
    if not _SHA256_RE.match(want_sha):
        raise UpdateSecurityError("Expected SHA-256 is invalid")

    dest_path.parent.mkdir(parents=True, exist_ok=True)
    part_path = dest_path.with_name(dest_path.name + ".part")
    hasher = hashlib.sha256()
    downloaded = 0

    try:
        resp, _final_url = open_https_allowlisted(
            url,
            timeout=timeout,
            allowed_hosts=allowed_hosts,
            ssl_context=ssl_context,
        )
        try:
            header_len = 0
            try:
                header_len = int(resp.headers.get("Content-Length") or 0)
            except (TypeError, ValueError):
                header_len = 0
            total = expected_size or header_len
            with part_path.open("wb") as out:
                while True:
                    chunk = resp.read(DOWNLOAD_CHUNK_BYTES)
                    if not chunk:
                        break
                    out.write(chunk)
                    hasher.update(chunk)
                    downloaded += len(chunk)
                    if progress_cb is not None:
                        progress_cb(downloaded, total)
        finally:
            resp.close()

        got_sha = hasher.hexdigest().lower()
        if got_sha != want_sha:
            try:
                part_path.unlink(missing_ok=True)
            except OSError:
                pass
            raise UpdateSecurityError(
                f"SHA-256 mismatch for {dest_path.name}: expected {want_sha[:12]}..., got {got_sha[:12]}..."
            )
        os.replace(part_path, dest_path)
        return dest_path
    except Exception:
        try:
            part_path.unlink(missing_ok=True)
        except OSError:
            pass
        raise


# -- Elevation-safe installer launch (ShellExecuteExW) ------------------------


class _SHELLEXECUTEINFOW(ctypes.Structure):
    _fields_ = [
        ("cbSize", wintypes.DWORD),
        ("fMask", wintypes.ULONG),
        ("hwnd", wintypes.HWND),
        ("lpVerb", wintypes.LPCWSTR),
        ("lpFile", wintypes.LPCWSTR),
        ("lpParameters", wintypes.LPCWSTR),
        ("lpDirectory", wintypes.LPCWSTR),
        ("nShow", ctypes.c_int),
        ("hInstApp", wintypes.HINSTANCE),
        ("lpIDList", ctypes.c_void_p),
        ("lpClass", wintypes.LPCWSTR),
        ("hkeyClass", wintypes.HKEY),
        ("dwHotKey", wintypes.DWORD),
        ("hIconOrMonitor", wintypes.HANDLE),
        ("hProcess", wintypes.HANDLE),
    ]


def launch_installer_shellexecute(
    installer_path: Path,
    parameters: str = "/SILENT /SUPPRESSMSGBOXES /NORESTART /RELAUNCH=1",
) -> None:
    """Launch Setup.exe via ShellExecuteExW (handles UAC elevation cleanly)."""
    if sys.platform != "win32":
        raise UpdateError("Installer launch is only supported on Windows")
    if not installer_path.is_file():
        raise UpdateError(f"Installer file not found: {installer_path}")

    SEE_MASK_NOCLOSEPROCESS = 0x00000040
    SEE_MASK_FLAG_NO_UI = 0x00000400
    SW_SHOWNORMAL = 1

    shell32 = ctypes.WinDLL("shell32", use_last_error=True)
    shell32.ShellExecuteExW.argtypes = [ctypes.POINTER(_SHELLEXECUTEINFOW)]
    shell32.ShellExecuteExW.restype = wintypes.BOOL

    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.CloseHandle.argtypes = [wintypes.HANDLE]
    k32.CloseHandle.restype = wintypes.BOOL

    sei = _SHELLEXECUTEINFOW()
    sei.cbSize = ctypes.sizeof(_SHELLEXECUTEINFOW)
    sei.fMask = SEE_MASK_NOCLOSEPROCESS | SEE_MASK_FLAG_NO_UI
    sei.lpVerb = "open"
    sei.lpFile = str(installer_path)
    sei.lpParameters = parameters
    sei.lpDirectory = str(installer_path.parent)
    sei.nShow = SW_SHOWNORMAL

    ok = shell32.ShellExecuteExW(ctypes.byref(sei))
    if not ok:
        err = ctypes.get_last_error()
        if err == 1223:  # ERROR_CANCELLED
            raise UpdateError("Installation was cancelled at the Windows elevation prompt.")
        raise UpdateError(f"Could not launch installer (Windows error {err}).")
    if sei.hProcess:
        k32.CloseHandle(sei.hProcess)


def reveal_in_explorer(path: Path) -> None:
    if sys.platform != "win32":
        return
    try:
        subprocess.Popen(
            ["explorer.exe", f"/select,{path}"],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            close_fds=True,
        )
    except OSError:
        pass


# -- Stateful updater manager -------------------------------------------------


class UpdaterManager:
    """Thread-safe state machine for BWR Map Studio update checks and installs."""

    def __init__(
        self,
        *,
        data_dir: Path | None = None,
        install_dir: Path | None = None,
        version_file: Path | None = None,
        manifest_url: str = LATEST_MANIFEST_URL,
        sig_url: str = LATEST_SIG_URL,
        pinned_keys: dict[str, str] | None = None,
        allowed_hosts: frozenset[str] = ALLOWED_HOSTS,
        ssl_context: ssl.SSLContext | None = None,
        frozen: bool | None = None,
        installer_launcher: Callable[[Path, str], None] | None = None,
        downloads_dir: Path | None = None,
        prefer_cli: bool = False,
    ) -> None:
        self._lock = threading.Lock()
        self._data_dir = Path(data_dir) if data_dir is not None else local_data_dir()
        self._prefs_path = self._data_dir / "updater.json"
        self._staging_dir = self._data_dir / "updates" / "staging"
        self._downloads_dir = Path(downloads_dir) if downloads_dir is not None else _downloads_dir()
        self._frozen = is_frozen() if frozen is None else bool(frozen)
        self._install_dir = Path(install_dir) if install_dir is not None else app_install_dir()
        self._installed_version, self._expected_repo = read_installed_version(version_file)
        self._install_mode = detect_install_mode(self._install_dir, frozen=self._frozen)
        self._manifest_url = manifest_url
        self._sig_url = sig_url
        self._pinned_keys = pinned_keys
        self._allowed_hosts = allowed_hosts
        self._ssl_context = ssl_context
        self._launcher = installer_launcher or launch_installer_shellexecute
        self._prefer_cli = bool(prefer_cli)
        self._prefs = load_prefs(self._prefs_path)

        self._state: str = "idle"
        self._manifest: dict[str, Any] | None = None
        self._error: str = ""
        self._loop_warning: str = ""
        self._downloaded_bytes: int = 0
        self._total_bytes: int = 0
        self._portable_path: str = ""
        self._busy: bool = False

    def _selected_asset(self, manifest: dict[str, Any] | None) -> dict[str, Any] | None:
        if not manifest:
            return None
        if self._prefer_cli and manifest.get("cli"):
            return manifest["cli"]
        if self._install_mode == "portable" and manifest.get("portable"):
            return manifest["portable"]
        return manifest.get("installer")

    def status(self) -> dict[str, Any]:
        with self._lock:
            manifest = self._manifest
            asset = self._selected_asset(manifest)
            skipped = self._prefs.get("skipped_version", "")
            available = False
            if manifest is not None and self._state not in ("idle", "up_to_date"):
                ver = manifest["version"]
                if is_newer_version(ver, self._installed_version) and ver != skipped:
                    available = True
            pct = 0
            if self._total_bytes > 0:
                pct = min(100, int(round(100.0 * self._downloaded_bytes / self._total_bytes)))
            return {
                "ok": True,
                "installed_version": self._installed_version,
                "install_mode": self._install_mode,
                "repo": self._expected_repo,
                "auto_check": bool(self._prefs.get("auto_check", True)),
                "skipped_version": skipped,
                "last_checked_utc": self._prefs.get("last_checked_utc", ""),
                "last_attempted_apply_version": self._prefs.get("last_attempted_apply_version", ""),
                "state": self._state,
                "available": available,
                "busy": self._busy,
                "latest_version": manifest["version"] if manifest else "",
                "tag": manifest["tag"] if manifest else "",
                "summary": manifest["summary"] if manifest else "",
                "release_url": manifest["release_url"] if manifest else "",
                "download_url": asset["url"] if asset else "",
                "filename": asset["filename"] if asset else "",
                "size_bytes": asset["size_bytes"] if asset else 0,
                "sha256": asset["sha256"] if asset else "",
                "downloaded_bytes": self._downloaded_bytes,
                "total_bytes": self._total_bytes,
                "percent": pct,
                "portable_path": self._portable_path,
                "loop_warning": self._loop_warning,
                "error": self._error,
            }

    def should_auto_check_on_startup(self) -> bool:
        with self._lock:
            if not self._prefs.get("auto_check", True):
                return False
            if self._frozen:
                return True
            return os.environ.get(FORCE_CHECK_ENV) == "1"

    def start_background_check(self, delay_s: float = 2.0) -> threading.Thread | None:
        """Spawn a check-only daemon thread (2 s delay, zero downloads)."""
        if not self.should_auto_check_on_startup():
            return None

        def _worker() -> None:
            if delay_s > 0:
                time.sleep(delay_s)
            if not self.should_auto_check_on_startup():
                return
            try:
                self.check_for_updates(manual=False)
            except Exception:
                pass

        t = threading.Thread(target=_worker, name="mapstudio-update-check", daemon=True)
        t.start()
        return t

    def update_settings(
        self,
        *,
        auto_check: bool | None = None,
        skip_version: str | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if auto_check is not None:
                self._prefs["auto_check"] = bool(auto_check)
                if not auto_check and self._state == "available":
                    self._state = "idle"
            if skip_version is not None:
                self._prefs["skipped_version"] = normalize_version(skip_version)
                if self._manifest and self._manifest["version"] == self._prefs["skipped_version"]:
                    self._state = "idle"
            save_prefs(self._prefs_path, self._prefs)
        return self.status()

    def check_for_updates(self, *, manual: bool = True) -> dict[str, Any]:
        """Fetch ONLY latest.json + latest.json.sig and verify ECDSA-P256."""
        with self._lock:
            if self._busy:
                return self.status()
            self._busy = True
            self._state = "checking"
            self._error = ""
            self._loop_warning = ""
        try:
            manifest_bytes = fetch_bytes_allowlisted(
                self._manifest_url,
                timeout=CHECK_TIMEOUT_S,
                max_bytes=MAX_MANIFEST_BYTES,
                allowed_hosts=self._allowed_hosts,
                ssl_context=self._ssl_context,
            )
            sig_bytes = fetch_bytes_allowlisted(
                self._sig_url,
                timeout=CHECK_TIMEOUT_S,
                max_bytes=MAX_SIG_BYTES,
                allowed_hosts=self._allowed_hosts,
                ssl_context=self._ssl_context,
            )
            sig_text = sig_bytes.decode("ascii", errors="strict").strip()
            parsed = verify_and_parse_manifest(
                manifest_bytes,
                sig_text,
                expected_repo=self._expected_repo,
                pinned_keys=self._pinned_keys,
                allowed_hosts=self._allowed_hosts,
            )
            with self._lock:
                self._manifest = parsed
                self._prefs["last_checked_utc"] = _utc_now_iso()
                if manual and self._prefs.get("skipped_version") == parsed["version"]:
                    self._prefs["skipped_version"] = ""
                save_prefs(self._prefs_path, self._prefs)

                ver = parsed["version"]
                if not is_newer_version(ver, self._installed_version):
                    self._state = "up_to_date"
                elif not manual and ver == self._prefs.get("skipped_version"):
                    self._state = "idle"
                elif not manual and ver == self._prefs.get("last_attempted_apply_version"):
                    self._loop_warning = (
                        f"Update v{ver} was previously attempted but v{self._installed_version} is still installed."
                    )
                    self._state = "idle"
                else:
                    if ver == self._prefs.get("last_attempted_apply_version"):
                        self._loop_warning = (
                            f"Update v{ver} was previously attempted without changing the installed version."
                        )
                    self._state = "available"
        except (UpdateError, urllib.error.URLError, OSError, UnicodeDecodeError) as exc:
            with self._lock:
                if manual:
                    self._state = "error"
                    self._error = str(exc)
                else:
                    self._state = "idle"
                    self._error = ""
        finally:
            with self._lock:
                self._busy = False
        return self.status()

    def download_and_apply(
        self,
        *,
        is_busy_guard: Callable[[], str | None] | None = None,
        on_launch_success: Callable[[], None] | None = None,
    ) -> dict[str, Any]:
        """Download, SHA-256 verify, and apply (launch Setup or reveal portable ZIP)."""
        if is_busy_guard is not None:
            reason = is_busy_guard()
            if reason:
                return {"ok": False, "launching": False, "error": reason, "status": self.status()}

        with self._lock:
            if self._busy:
                return {
                    "ok": False,
                    "launching": False,
                    "error": "An update operation is already in progress.",
                    "status": self.status(),
                }
            manifest = self._manifest
            if manifest is None:
                return {
                    "ok": False,
                    "launching": False,
                    "error": "No verified update manifest loaded. Check for updates first.",
                    "status": self.status(),
                }
            ver = manifest["version"]
            if not is_newer_version(ver, self._installed_version):
                return {
                    "ok": False,
                    "launching": False,
                    "error": f"v{ver} is not newer than installed v{self._installed_version}.",
                    "status": self.status(),
                }
            asset = self._selected_asset(manifest)
            if asset is None:
                return {
                    "ok": False,
                    "launching": False,
                    "error": "Release manifest has no downloadable asset for this install mode.",
                    "status": self.status(),
                }
            self._busy = True
            self._state = "downloading"
            self._error = ""
            self._downloaded_bytes = 0
            self._total_bytes = int(asset["size_bytes"])
            self._portable_path = ""
            mode = self._install_mode

        def _progress(done: int, total: int) -> None:
            with self._lock:
                self._downloaded_bytes = done
                if total > 0:
                    self._total_bytes = total

        try:
            if mode == "portable":
                dest = self._downloads_dir / asset["filename"]
            else:
                dest = self._staging_dir / asset["filename"]

            verified_path = download_and_verify_file(
                asset["url"],
                dest,
                asset["sha256"],
                expected_size=int(asset["size_bytes"]),
                timeout=DOWNLOAD_TIMEOUT_S,
                progress_cb=_progress,
                allowed_hosts=self._allowed_hosts,
                ssl_context=self._ssl_context,
            )

            if is_busy_guard is not None:
                reason = is_busy_guard()
                if reason:
                    with self._lock:
                        self._state = "available"
                        self._busy = False
                    return {"ok": False, "launching": False, "error": reason, "status": self.status()}

            if mode == "portable":
                reveal_in_explorer(verified_path)
                with self._lock:
                    self._portable_path = str(verified_path)
                    self._state = "portable_ready"
                    self._busy = False
                return {"ok": True, "launching": False, "portable": True, "status": self.status()}

            self._launcher(verified_path, "/SILENT /SUPPRESSMSGBOXES /NORESTART /RELAUNCH=1")

            with self._lock:
                self._prefs["last_attempted_apply_version"] = ver
                save_prefs(self._prefs_path, self._prefs)
                self._state = "launching"
                self._busy = False

            if on_launch_success is not None:
                timer = threading.Timer(0.15, on_launch_success)
                timer.daemon = True
                timer.start()

            return {"ok": True, "launching": True, "portable": False, "status": self.status()}
        except Exception as exc:
            with self._lock:
                self._state = "error"
                self._error = str(exc)
                self._busy = False
            return {"ok": False, "launching": False, "error": str(exc), "status": self.status()}
