#!/usr/bin/env python3
"""ECDSA-P256 release signing & verification helper for Bot Warfare Reborn, CoD Weapon Lab, and BWR Map Studio.

Dev/CI helper ONLY (never shipped inside end-user apps). Uses Windows CNG
(``bcrypt.dll`` via stdlib ``ctypes``, zero pip packages) on Windows, with an
``openssl`` CLI fallback for Linux GitHub Actions runners.

Cryptographic contract (shared across bwr-updater.exe, codlab/updater.py, tools/mapstudio/updater.py):
  - Algorithm: ECDSA P-256 (secp256r1) + SHA-256
  - Signature file (``latest.json.sig``): base64-encoded raw 64-byte IEEE P1363 ``r || s``
    computed over the exact raw UTF-8 bytes of ``latest.json``.
  - Pinned public key: 72-byte ``BCRYPT_ECCPUBLIC_BLOB`` hex (144 lowercase hex chars):
    ``<II`` (magic ``0x31534345`` ``ECS1``, ``cbKey = 32``) || 32-byte BE ``X`` || 32-byte BE ``Y``.

Usage:
    python tools/sign_release.py --keygen --out-key ../release-keys/release-2026-1.pem --key-id foxandbirch-release-2026-1
    python tools/sign_release.py --sign --key <pem> --in latest.json --out latest.json.sig
    python tools/sign_release.py --sign --in latest.json --out latest.json.sig   # reads RELEASE_SIGNING_PRIVATE_KEY_PEM
    python tools/sign_release.py --verify --pub-hex <144-hex> --in latest.json --sig latest.json.sig
    python tools/sign_release.py --pub-from-key --key <pem>
    python tools/sign_release.py --selftest
"""

from __future__ import annotations

import argparse
import base64
import ctypes
import hashlib
import os
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

DEFAULT_KEY_ID = "foxandbirch-release-2026-1"
BCRYPT_ECDSA_PUBLIC_P256_MAGIC = 0x31534345   # 'ECS1'
BCRYPT_ECDSA_PRIVATE_P256_MAGIC = 0x32534345  # 'ECS2'
BCRYPT_ECCPUBLIC_BLOB_LEN = 72
BCRYPT_ECCPRIVATE_BLOB_LEN = 104
P256_SIG_LEN = 64

# NIST P-256 (secp256r1) curve parameters for pure-Python public-key derivation Q = d * G
_P256_P = 0xFFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFF
_P256_A = _P256_P - 3
_P256_N = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551
_P256_GX = 0x6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296
_P256_GY = 0x4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5

# DER OIDs
_OID_EC_PUBLIC_KEY = bytes.fromhex("06072a8648ce3d0201")      # 1.2.840.10045.2.1
_OID_PRIME256V1 = bytes.fromhex("06082a8648ce3d030107")       # 1.2.840.10045.3.1.7


# ---------------------------------------------------------------------------
# Pure-Python P-256 scalar multiplication (only used if a PEM omits publicKey)
# ---------------------------------------------------------------------------

def _p256_add(p1: tuple[int, int] | None, p2: tuple[int, int] | None) -> tuple[int, int] | None:
    if p1 is None:
        return p2
    if p2 is None:
        return p1
    x1, y1 = p1
    x2, y2 = p2
    if x1 == x2:
        if (y1 + y2) % _P256_P == 0:
            return None
        lam = ((3 * x1 * x1 + _P256_A) * pow(2 * y1, _P256_P - 2, _P256_P)) % _P256_P
    else:
        lam = ((y2 - y1) * pow(x2 - x1, _P256_P - 2, _P256_P)) % _P256_P
    x3 = (lam * lam - x1 - x2) % _P256_P
    y3 = (lam * (x1 - x3) - y1) % _P256_P
    return (x3, y3)


def _p256_pub_from_d(d_bytes: bytes) -> tuple[bytes, bytes]:
    d = int.from_bytes(d_bytes, "big")
    if not (1 <= d < _P256_N):
        raise ValueError("P-256 private scalar out of range")
    acc: tuple[int, int] | None = None
    addend: tuple[int, int] | None = (_P256_GX, _P256_GY)
    while d:
        if d & 1:
            acc = _p256_add(acc, addend)
        addend = _p256_add(addend, addend)
        d >>= 1
    if acc is None:
        raise ValueError("P-256 scalar multiplication yielded point at infinity")
    return acc[0].to_bytes(32, "big"), acc[1].to_bytes(32, "big")


# ---------------------------------------------------------------------------
# Minimal ASN.1 DER + PEM helpers (SEC1 EC PRIVATE KEY, PKCS#8, SPKI, Sig)
# ---------------------------------------------------------------------------

def _der_len(n: int) -> bytes:
    if n < 0x80:
        return bytes([n])
    raw = n.to_bytes((n.bit_length() + 7) // 8, "big")
    return bytes([0x80 | len(raw)]) + raw


def _der_tlv(tag: int, body: bytes) -> bytes:
    return bytes([tag]) + _der_len(len(body)) + body


def _der_int(val: int) -> bytes:
    if val < 0:
        raise ValueError("negative DER integer unsupported")
    raw = b"\x00" if val == 0 else val.to_bytes((val.bit_length() + 7) // 8, "big")
    if raw[0] & 0x80:
        raw = b"\x00" + raw
    return _der_tlv(0x02, raw)


def _der_read_tlv(buf: bytes, pos: int) -> tuple[int, bytes, int]:
    if pos >= len(buf):
        raise ValueError("truncated DER TLV")
    tag = buf[pos]
    pos += 1
    if pos >= len(buf):
        raise ValueError("truncated DER length")
    first = buf[pos]
    pos += 1
    if first < 0x80:
        length = first
    else:
        nbytes = first & 0x7F
        if nbytes == 0 or pos + nbytes > len(buf):
            raise ValueError("invalid DER length")
        length = int.from_bytes(buf[pos:pos + nbytes], "big")
        pos += nbytes
    if pos + length > len(buf):
        raise ValueError("truncated DER body")
    return tag, buf[pos:pos + length], pos + length


def _pem_encode(label: str, der: bytes) -> str:
    b64 = base64.b64encode(der).decode("ascii")
    lines = [b64[i:i + 64] for i in range(0, len(b64), 64)]
    return f"-----BEGIN {label}-----\n" + "\n".join(lines) + f"\n-----END {label}-----\n"


def _pem_decode(pem_text: str) -> tuple[str, bytes]:
    m = re.search(
        r"-----BEGIN ([A-Z0-9 ]+)-----\s*([A-Za-z0-9+/=\s]+?)\s*-----END \1-----",
        pem_text,
    )
    if not m:
        raise ValueError("invalid PEM block")
    return m.group(1), base64.b64decode(re.sub(r"\s+", "", m.group(2)))


def encode_sec1_private_pem(x: bytes, y: bytes, d: bytes) -> str:
    if len(x) != 32 or len(y) != 32 or len(d) != 32:
        raise ValueError("P-256 key components must be 32 bytes each")
    pub_uncompressed = b"\x04" + x + y
    sec1_body = (
        _der_int(1)
        + _der_tlv(0x04, d)
        + _der_tlv(0xA0, _OID_PRIME256V1)
        + _der_tlv(0xA1, _der_tlv(0x03, b"\x00" + pub_uncompressed))
    )
    return _pem_encode("EC PRIVATE KEY", _der_tlv(0x30, sec1_body))


def encode_spki_public_pem(pub_blob: bytes) -> str:
    x, y = parse_public_blob(pub_blob)
    alg_id = _der_tlv(0x30, _OID_EC_PUBLIC_KEY + _OID_PRIME256V1)
    bit_str = _der_tlv(0x03, b"\x00\x04" + x + y)
    return _pem_encode("PUBLIC KEY", _der_tlv(0x30, alg_id + bit_str))


def _parse_sec1_der(der: bytes) -> tuple[bytes, bytes, bytes]:
    tag, body, end = _der_read_tlv(der, 0)
    if tag != 0x30 or end != len(der):
        raise ValueError("expected SEQUENCE in SEC1 ECPrivateKey")
    pos = 0
    vtag, vbody, pos = _der_read_tlv(body, pos)
    if vtag != 0x02 or vbody != b"\x01":
        raise ValueError("unsupported SEC1 version")
    ktag, d_raw, pos = _der_read_tlv(body, pos)
    if ktag != 0x04 or len(d_raw) == 0 or len(d_raw) > 32:
        raise ValueError("invalid SEC1 privateKey length")
    d = d_raw.rjust(32, b"\x00")
    x: bytes | None = None
    y: bytes | None = None
    while pos < len(body):
        otag, obody, pos = _der_read_tlv(body, pos)
        if otag == 0xA0:
            if obody != _OID_PRIME256V1:
                raise ValueError("unsupported EC curve OID (expected prime256v1 / P-256)")
        elif otag == 0xA1:
            btag, bbody, _ = _der_read_tlv(obody, 0)
            if btag != 0x03 or len(bbody) != 66 or bbody[0] != 0x00 or bbody[1] != 0x04:
                raise ValueError("invalid SEC1 uncompressed publicKey")
            x = bbody[2:34]
            y = bbody[34:66]
    if x is None or y is None:
        x, y = _p256_pub_from_d(d)
    return x, y, d


def parse_private_pem(pem_text: str) -> tuple[bytes, bytes, bytes]:
    """Parse SEC1 (EC PRIVATE KEY) or PKCS#8 (PRIVATE KEY) P-256 PEM -> (X, Y, d)."""
    label, der = _pem_decode(pem_text)
    if label == "EC PRIVATE KEY":
        return _parse_sec1_der(der)
    if label == "PRIVATE KEY":
        tag, body, end = _der_read_tlv(der, 0)
        if tag != 0x30 or end != len(der):
            raise ValueError("expected SEQUENCE in PKCS#8 PrivateKeyInfo")
        pos = 0
        vtag, vbody, pos = _der_read_tlv(body, pos)
        if vtag != 0x02 or vbody != b"\x00":
            raise ValueError("unsupported PKCS#8 version")
        atag, abody, pos = _der_read_tlv(body, pos)
        if atag != 0x30 or abody != (_OID_EC_PUBLIC_KEY + _OID_PRIME256V1):
            raise ValueError("PKCS#8 key is not ECDSA P-256 (prime256v1)")
        otag, inner_sec1, pos = _der_read_tlv(body, pos)
        if otag != 0x04:
            raise ValueError("expected OCTET STRING in PKCS#8 privateKey")
        return _parse_sec1_der(inner_sec1)
    raise ValueError(f"unsupported PEM private key label: {label!r}")


def make_public_blob(x: bytes, y: bytes) -> bytes:
    if len(x) != 32 or len(y) != 32:
        raise ValueError("X and Y must be 32 bytes each")
    return struct.pack("<II", BCRYPT_ECDSA_PUBLIC_P256_MAGIC, 32) + x + y


def make_private_blob(x: bytes, y: bytes, d: bytes) -> bytes:
    if len(x) != 32 or len(y) != 32 or len(d) != 32:
        raise ValueError("X, Y, and d must be 32 bytes each")
    return struct.pack("<II", BCRYPT_ECDSA_PRIVATE_P256_MAGIC, 32) + x + y + d


def parse_public_blob(blob: bytes) -> tuple[bytes, bytes]:
    if len(blob) != BCRYPT_ECCPUBLIC_BLOB_LEN:
        raise ValueError(f"expected {BCRYPT_ECCPUBLIC_BLOB_LEN}-byte BCRYPT_ECCPUBLIC_BLOB, got {len(blob)}")
    magic, cb_key = struct.unpack("<II", blob[:8])
    if magic != BCRYPT_ECDSA_PUBLIC_P256_MAGIC or cb_key != 32:
        raise ValueError(f"invalid BCRYPT_ECCPUBLIC_BLOB header: magic=0x{magic:08x} cbKey={cb_key}")
    return blob[8:40], blob[40:72]


def public_blob_from_hex(pub_hex: str) -> bytes:
    clean = pub_hex.strip().lower()
    if len(clean) != BCRYPT_ECCPUBLIC_BLOB_LEN * 2 or not re.fullmatch(r"[0-9a-f]{144}", clean):
        raise ValueError("public key hex must be exactly 144 lowercase/uppercase hex chars (72-byte BCRYPT_ECCPUBLIC_BLOB)")
    blob = bytes.fromhex(clean)
    parse_public_blob(blob)
    return blob


def der_sig_to_p1363(der_sig: bytes) -> bytes:
    tag, body, end = _der_read_tlv(der_sig, 0)
    if tag != 0x30 or end != len(der_sig):
        raise ValueError("invalid DER ECDSA signature")
    pos = 0
    rtag, rraw, pos = _der_read_tlv(body, pos)
    stag, sraw, pos = _der_read_tlv(body, pos)
    if rtag != 0x02 or stag != 0x02 or pos != len(body):
        raise ValueError("invalid DER ECDSA r/s integers")
    r = int.from_bytes(rraw, "big")
    s = int.from_bytes(sraw, "big")
    if not (1 <= r < _P256_N and 1 <= s < _P256_N):
        raise ValueError("ECDSA r/s out of P-256 range")
    return r.to_bytes(32, "big") + s.to_bytes(32, "big")


def p1363_sig_to_der(p1363_sig: bytes) -> bytes:
    if len(p1363_sig) != P256_SIG_LEN:
        raise ValueError(f"expected {P256_SIG_LEN}-byte P1363 signature, got {len(p1363_sig)}")
    r = int.from_bytes(p1363_sig[:32], "big")
    s = int.from_bytes(p1363_sig[32:], "big")
    return _der_tlv(0x30, _der_int(r) + _der_int(s))


# ---------------------------------------------------------------------------
# Windows CNG bcrypt.dll backend (zero external dependencies)
# ---------------------------------------------------------------------------

def _bcrypt_dll():
    dll = ctypes.WinDLL("bcrypt.dll")
    c_void_p = ctypes.c_void_p
    c_ulong = ctypes.c_ulong
    c_wchar_p = ctypes.c_wchar_p

    dll.BCryptOpenAlgorithmProvider.argtypes = [ctypes.POINTER(c_void_p), c_wchar_p, c_wchar_p, c_ulong]
    dll.BCryptOpenAlgorithmProvider.restype = ctypes.c_long
    dll.BCryptCloseAlgorithmProvider.argtypes = [c_void_p, c_ulong]
    dll.BCryptCloseAlgorithmProvider.restype = ctypes.c_long
    dll.BCryptGenerateKeyPair.argtypes = [c_void_p, ctypes.POINTER(c_void_p), c_ulong, c_ulong]
    dll.BCryptGenerateKeyPair.restype = ctypes.c_long
    dll.BCryptFinalizeKeyPair.argtypes = [c_void_p, c_ulong]
    dll.BCryptFinalizeKeyPair.restype = ctypes.c_long
    dll.BCryptExportKey.argtypes = [c_void_p, c_void_p, c_wchar_p, c_void_p, c_ulong, ctypes.POINTER(c_ulong), c_ulong]
    dll.BCryptExportKey.restype = ctypes.c_long
    dll.BCryptImportKeyPair.argtypes = [c_void_p, c_void_p, c_wchar_p, ctypes.POINTER(c_void_p), c_void_p, c_ulong, c_ulong]
    dll.BCryptImportKeyPair.restype = ctypes.c_long
    dll.BCryptSignHash.argtypes = [c_void_p, c_void_p, c_void_p, c_ulong, c_void_p, c_ulong, ctypes.POINTER(c_ulong), c_ulong]
    dll.BCryptSignHash.restype = ctypes.c_long
    dll.BCryptVerifySignature.argtypes = [c_void_p, c_void_p, c_void_p, c_ulong, c_void_p, c_ulong, c_ulong]
    dll.BCryptVerifySignature.restype = ctypes.c_long
    dll.BCryptDestroyKey.argtypes = [c_void_p]
    dll.BCryptDestroyKey.restype = ctypes.c_long
    return dll


def _cng_keygen() -> tuple[str, bytes]:
    dll = _bcrypt_dll()
    alg = ctypes.c_void_p()
    key = ctypes.c_void_p()
    st = dll.BCryptOpenAlgorithmProvider(ctypes.byref(alg), "ECDSA_P256", None, 0)
    if st != 0:
        raise OSError(f"BCryptOpenAlgorithmProvider(ECDSA_P256) failed: 0x{st & 0xFFFFFFFF:08x}")
    try:
        st = dll.BCryptGenerateKeyPair(alg, ctypes.byref(key), 256, 0)
        if st != 0:
            raise OSError(f"BCryptGenerateKeyPair failed: 0x{st & 0xFFFFFFFF:08x}")
        try:
            st = dll.BCryptFinalizeKeyPair(key, 0)
            if st != 0:
                raise OSError(f"BCryptFinalizeKeyPair failed: 0x{st & 0xFFFFFFFF:08x}")
            priv_buf = ctypes.create_string_buffer(BCRYPT_ECCPRIVATE_BLOB_LEN)
            cb = ctypes.c_ulong(0)
            st = dll.BCryptExportKey(key, None, "ECCPRIVATEBLOB", priv_buf, BCRYPT_ECCPRIVATE_BLOB_LEN, ctypes.byref(cb), 0)
            if st != 0 or cb.value != BCRYPT_ECCPRIVATE_BLOB_LEN:
                raise OSError(f"BCryptExportKey(ECCPRIVATEBLOB) failed: 0x{st & 0xFFFFFFFF:08x} cb={cb.value}")
            raw = priv_buf.raw
            magic, key_sz = struct.unpack("<II", raw[:8])
            if magic != BCRYPT_ECDSA_PRIVATE_P256_MAGIC or key_sz != 32:
                raise OSError("unexpected ECCPRIVATEBLOB header")
            x, y, d = raw[8:40], raw[40:72], raw[72:104]
            return encode_sec1_private_pem(x, y, d), make_public_blob(x, y)
        finally:
            dll.BCryptDestroyKey(key)
    finally:
        dll.BCryptCloseAlgorithmProvider(alg, 0)


def _cng_sign_digest(digest32: bytes, priv_blob: bytes) -> bytes:
    dll = _bcrypt_dll()
    alg = ctypes.c_void_p()
    key = ctypes.c_void_p()
    st = dll.BCryptOpenAlgorithmProvider(ctypes.byref(alg), "ECDSA_P256", None, 0)
    if st != 0:
        raise OSError(f"BCryptOpenAlgorithmProvider failed: 0x{st & 0xFFFFFFFF:08x}")
    try:
        blob_buf = ctypes.create_string_buffer(priv_blob, len(priv_blob))
        st = dll.BCryptImportKeyPair(alg, None, "ECCPRIVATEBLOB", ctypes.byref(key), blob_buf, len(priv_blob), 0)
        if st != 0:
            raise OSError(f"BCryptImportKeyPair(ECCPRIVATEBLOB) failed: 0x{st & 0xFFFFFFFF:08x}")
        try:
            d_buf = ctypes.create_string_buffer(digest32, len(digest32))
            sig_buf = ctypes.create_string_buffer(P256_SIG_LEN)
            cb = ctypes.c_ulong(0)
            st = dll.BCryptSignHash(key, None, d_buf, len(digest32), sig_buf, P256_SIG_LEN, ctypes.byref(cb), 0)
            if st != 0 or cb.value != P256_SIG_LEN:
                raise OSError(f"BCryptSignHash failed: 0x{st & 0xFFFFFFFF:08x} cb={cb.value}")
            return sig_buf.raw
        finally:
            dll.BCryptDestroyKey(key)
    finally:
        dll.BCryptCloseAlgorithmProvider(alg, 0)


def _cng_verify_digest(digest32: bytes, sig64: bytes, pub_blob: bytes) -> bool:
    if len(digest32) != 32 or len(sig64) != P256_SIG_LEN or len(pub_blob) != BCRYPT_ECCPUBLIC_BLOB_LEN:
        return False
    dll = _bcrypt_dll()
    alg = ctypes.c_void_p()
    key = ctypes.c_void_p()
    if dll.BCryptOpenAlgorithmProvider(ctypes.byref(alg), "ECDSA_P256", None, 0) != 0:
        return False
    try:
        blob_buf = ctypes.create_string_buffer(pub_blob, len(pub_blob))
        if dll.BCryptImportKeyPair(alg, None, "ECCPUBLICBLOB", ctypes.byref(key), blob_buf, len(pub_blob), 0) != 0:
            return False
        try:
            d_buf = ctypes.create_string_buffer(digest32, len(digest32))
            s_buf = ctypes.create_string_buffer(sig64, len(sig64))
            st = dll.BCryptVerifySignature(key, None, d_buf, len(digest32), s_buf, len(sig64), 0)
            return st == 0
        finally:
            dll.BCryptDestroyKey(key)
    finally:
        dll.BCryptCloseAlgorithmProvider(alg, 0)


# ---------------------------------------------------------------------------
# OpenSSL CLI fallback (for Linux GitHub Actions runners)
# ---------------------------------------------------------------------------

def _openssl_keygen() -> tuple[str, bytes]:
    proc = subprocess.run(
        ["openssl", "ecparam", "-name", "prime256v1", "-genkey", "-noout"],
        capture_output=True,
        check=True,
    )
    pem_text = proc.stdout.decode("utf-8")
    x, y, d = parse_private_pem(pem_text)
    return encode_sec1_private_pem(x, y, d), make_public_blob(x, y)


def _openssl_sign_bytes(payload: bytes, pem_text: str) -> bytes:
    with tempfile.TemporaryDirectory(prefix="bwr_sign_") as td:
        kp = Path(td) / "k.pem"
        kp.write_text(pem_text, encoding="utf-8", newline="\n")
        os.chmod(kp, 0o600)
        proc = subprocess.run(
            ["openssl", "dgst", "-sha256", "-sign", str(kp)],
            input=payload,
            capture_output=True,
            check=True,
        )
        return der_sig_to_p1363(proc.stdout)


def _openssl_verify_bytes(payload: bytes, sig64: bytes, pub_blob: bytes) -> bool:
    if len(sig64) != P256_SIG_LEN:
        return False
    try:
        der_sig = p1363_sig_to_der(sig64)
        pub_pem = encode_spki_public_pem(pub_blob)
    except ValueError:
        return False
    with tempfile.TemporaryDirectory(prefix="bwr_verify_") as td:
        pp = Path(td) / "pub.pem"
        sp = Path(td) / "sig.der"
        pp.write_text(pub_pem, encoding="utf-8", newline="\n")
        sp.write_bytes(der_sig)
        proc = subprocess.run(
            ["openssl", "dgst", "-sha256", "-verify", str(pp), "-signature", str(sp)],
            input=payload,
            capture_output=True,
        )
        return proc.returncode == 0


# ---------------------------------------------------------------------------
# High-level cross-platform API
# ---------------------------------------------------------------------------

def generate_keypair() -> tuple[str, str]:
    """Return ``(private_pem_text, public_blob_144_hex)``."""
    if sys.platform == "win32":
        pem, pub_blob = _cng_keygen()
    else:
        pem, pub_blob = _openssl_keygen()
    return pem, pub_blob.hex()


def public_hex_from_private_pem(pem_text: str) -> str:
    x, y, _ = parse_private_pem(pem_text)
    return make_public_blob(x, y).hex()


def sign_payload(payload: bytes, pem_text: str) -> str:
    """Sign exact raw UTF-8 bytes of ``latest.json`` -> base64 64-byte IEEE P1363 signature."""
    x, y, d = parse_private_pem(pem_text)
    if sys.platform == "win32":
        digest = hashlib.sha256(payload).digest()
        sig64 = _cng_sign_digest(digest, make_private_blob(x, y, d))
    else:
        sig64 = _openssl_sign_bytes(payload, encode_sec1_private_pem(x, y, d))
    if len(sig64) != P256_SIG_LEN:
        raise RuntimeError(f"unexpected signature length {len(sig64)}")
    return base64.b64encode(sig64).decode("ascii") + "\n"


def verify_payload(payload: bytes, sig_b64_text: str, pub_hex: str) -> bool:
    """Verify base64 64-byte IEEE P1363 signature over exact payload bytes. Fail-closed."""
    try:
        pub_blob = public_blob_from_hex(pub_hex)
        sig64 = base64.b64decode(sig_b64_text.strip(), validate=True)
    except Exception:
        return False
    if len(sig64) != P256_SIG_LEN:
        return False
    if sys.platform == "win32":
        digest = hashlib.sha256(payload).digest()
        return _cng_verify_digest(digest, sig64, pub_blob)
    return _openssl_verify_bytes(payload, sig64, pub_blob)


def _read_private_key(key_path: Path | None) -> str:
    if key_path is not None:
        return key_path.read_text(encoding="utf-8")
    env_pem = os.environ.get("RELEASE_SIGNING_PRIVATE_KEY_PEM", "").strip()
    if env_pem:
        # Handle single-line escaped newlines if set via some CI secret shells
        if "\\n" in env_pem and "\n" not in env_pem:
            env_pem = env_pem.replace("\\n", "\n")
        return env_pem + "\n"
    raise RuntimeError("no private key supplied (pass --key <pem> or set RELEASE_SIGNING_PRIVATE_KEY_PEM)")


def _path_is_inside_repo(p: Path) -> bool:
    try:
        p.resolve().relative_to(REPO_ROOT.resolve())
        return True
    except ValueError:
        return False


def selftest() -> int:
    failures: list[str] = []

    def check(cond: bool, label: str) -> None:
        if not cond:
            failures.append(label)
            print(f"[sign_release] FAIL: {label}")
        else:
            print(f"[sign_release] PASS: {label}")

    with tempfile.TemporaryDirectory(prefix="bwr_sign_st_") as td:
        root = Path(td)
        pem, pub_hex = generate_keypair()
        check(len(pub_hex) == 144 and pub_hex.startswith("4543533120000000"), "keygen_pub_blob_header_and_len")
        check(public_hex_from_private_pem(pem) == pub_hex, "pub_from_private_matches_keygen")

        # Verify pure-Python scalar mult Q = d*G matches CNG's exported (X, Y)
        x, y, d = parse_private_pem(pem)
        x_calc, y_calc = _p256_pub_from_d(d)
        check(x_calc == x and y_calc == y, "p256_scalar_mult_matches_cng_pubkey")

        # Verify PKCS#8 PEM without embedded publicKey parses cleanly
        sec1_no_pub = _der_tlv(0x30, _der_int(1) + _der_tlv(0x04, d))
        pkcs8_der = _der_tlv(
            0x30,
            _der_int(0) + _der_tlv(0x30, _OID_EC_PUBLIC_KEY + _OID_PRIME256V1) + _der_tlv(0x04, sec1_no_pub),
        )
        pkcs8_pem = _pem_encode("PRIVATE KEY", pkcs8_der)
        check(public_hex_from_private_pem(pkcs8_pem) == pub_hex, "pkcs8_pem_without_pubkey_parses")

        # Known-good sign + verify
        payload = (
            '{"schema_version":1,"key_id":"foxandbirch-release-2026-1",'
            '"repo":"FoxAndBirch/bot-warfare-reborn","version":"1.2.0"}\n'
        ).encode("utf-8")
        sig_b64 = sign_payload(payload, pem)
        sig_raw = base64.b64decode(sig_b64.strip())
        check(len(sig_raw) == 64, "signature_is_64_byte_p1363")
        check(verify_payload(payload, sig_b64, pub_hex), "known_good_signature_verifies")

        # Verify DER <-> P1363 roundtrip
        check(der_sig_to_p1363(p1363_sig_to_der(sig_raw)) == sig_raw, "der_p1363_roundtrip")

        # Known-bad: 1-byte tampered payload
        bad_payload = bytearray(payload)
        bad_payload[len(bad_payload) // 2] ^= 0x01
        check(not verify_payload(bytes(bad_payload), sig_b64, pub_hex), "tampered_payload_rejected")

        # Known-bad: 1-byte tampered signature
        bad_sig = bytearray(sig_raw)
        bad_sig[17] ^= 0x01
        check(not verify_payload(payload, base64.b64encode(bytes(bad_sig)).decode("ascii"), pub_hex), "tampered_sig_rejected")

        # Known-bad: wrong public key
        _, other_pub_hex = generate_keypair()
        check(not verify_payload(payload, sig_b64, other_pub_hex), "wrong_pubkey_rejected")

        # Known-bad: truncated signature & malformed base64
        check(not verify_payload(payload, base64.b64encode(sig_raw[:63]).decode("ascii"), pub_hex), "truncated_sig_rejected")
        check(not verify_payload(payload, "!!!not-base64!!!", pub_hex), "malformed_b64_rejected")

        # Repo-write guard
        check(_path_is_inside_repo(REPO_ROOT / "secret.pem"), "repo_path_guard_detects_in_repo")
        check(not _path_is_inside_repo(root / "secret.pem"), "repo_path_guard_allows_outside_repo")

        # Round-trip file CLI via env var
        payload_file = root / "latest.json"
        sig_file = root / "latest.json.sig"
        payload_file.write_bytes(payload)
        old_env = os.environ.get("RELEASE_SIGNING_PRIVATE_KEY_PEM")
        try:
            os.environ["RELEASE_SIGNING_PRIVATE_KEY_PEM"] = pkcs8_pem
            rc_sign = main(["--sign", "--in", str(payload_file), "--out", str(sig_file)])
            rc_ver = main(["--verify", "--pub-hex", pub_hex, "--in", str(payload_file), "--sig", str(sig_file)])
        finally:
            if old_env is None:
                os.environ.pop("RELEASE_SIGNING_PRIVATE_KEY_PEM", None)
            else:
                os.environ["RELEASE_SIGNING_PRIVATE_KEY_PEM"] = old_env
        check(rc_sign == 0 and rc_ver == 0, "cli_env_sign_and_verify_roundtrip")

    if failures:
        print(f"[sign_release] FAILED ({len(failures)} failures)")
        return 1
    print("[sign_release] PASS: all ECDSA-P256 keygen/sign/verify known-good & known-bad checks passed")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="ECDSA-P256 release signing & verification helper")
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--keygen", action="store_true", help="generate a new ECDSA-P256 keypair")
    mode.add_argument("--sign", action="store_true", help="sign a latest.json file into latest.json.sig")
    mode.add_argument("--verify", action="store_true", help="verify latest.json against latest.json.sig")
    mode.add_argument("--pub-from-key", action="store_true", help="print 144-hex BCRYPT_ECCPUBLIC_BLOB for a private PEM")
    mode.add_argument("--selftest", action="store_true", help="run offline cryptographic self-tests")

    ap.add_argument("--out-key", type=Path, help="output path for generated private PEM (must be outside repo)")
    ap.add_argument("--key-id", default=DEFAULT_KEY_ID, help=f"key_id label (default: {DEFAULT_KEY_ID})")
    ap.add_argument("--key", type=Path, default=None, help="private key PEM path (or use RELEASE_SIGNING_PRIVATE_KEY_PEM)")
    ap.add_argument("--in", dest="in_path", type=Path, help="input latest.json path")
    ap.add_argument("--out", dest="out_path", type=Path, help="output latest.json.sig path")
    ap.add_argument("--sig", type=Path, help="signature file path for --verify")
    ap.add_argument("--pub-hex", help="144-hex BCRYPT_ECCPUBLIC_BLOB for --verify")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    if args.keygen:
        if not args.out_key:
            ap.error("--keygen requires --out-key <pem_path>")
        if _path_is_inside_repo(args.out_key):
            print(f"[sign_release] REFUSED: --out-key ({args.out_key}) is inside the git repo! Store private keys outside the repo.", file=sys.stderr)
            return 2
        if args.out_key.exists():
            print(f"[sign_release] REFUSED: {args.out_key} already exists (delete manually before overwriting).", file=sys.stderr)
            return 2
        pem, pub_hex = generate_keypair()
        args.out_key.parent.mkdir(parents=True, exist_ok=True)
        args.out_key.write_text(pem, encoding="utf-8", newline="\n")
        print(f"key_id: {args.key_id}")
        print(f"private_key_saved: {args.out_key.resolve()}")
        print(f"public_key_blob_hex: {pub_hex}")
        return 0

    if args.pub_from_key:
        pem = _read_private_key(args.key)
        print(public_hex_from_private_pem(pem))
        return 0

    if args.sign:
        if not args.in_path or not args.out_path:
            ap.error("--sign requires --in <latest.json> --out <latest.json.sig>")
        pem = _read_private_key(args.key)
        payload = args.in_path.read_bytes()
        sig_b64 = sign_payload(payload, pem)
        args.out_path.parent.mkdir(parents=True, exist_ok=True)
        args.out_path.write_text(sig_b64, encoding="utf-8", newline="\n")
        # Fail-closed self-check before returning success
        pub_hex = public_hex_from_private_pem(pem)
        if not verify_payload(payload, sig_b64, pub_hex):
            print("[sign_release] ERROR: self-verification of freshly signed payload failed!", file=sys.stderr)
            return 1
        print(f"[sign_release] SIGNED {args.in_path} -> {args.out_path} ({len(payload)} bytes)")
        return 0

    if args.verify:
        if not args.in_path or not args.sig or not args.pub_hex:
            ap.error("--verify requires --pub-hex <144-hex> --in <latest.json> --sig <latest.json.sig>")
        payload = args.in_path.read_bytes()
        sig_text = args.sig.read_text(encoding="utf-8")
        if not verify_payload(payload, sig_text, args.pub_hex):
            print(f"[sign_release] FAIL: invalid ECDSA-P256 signature for {args.in_path}", file=sys.stderr)
            return 1
        print(f"[sign_release] VERIFIED {args.in_path} against {args.sig}")
        return 0

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
