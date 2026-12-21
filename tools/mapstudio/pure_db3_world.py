"""Plutonium-independent pure-DB3 offline world builder for tracesvc and s1host.

Constructs an offline IW5 world strictly from a map capture's own data files
(``<stem>.data.bin``, ``<stem>.zones.bin``, ``<stem>.weap.bin``, ``<stem>.tpl``)
and the unmodified DB3 ``iw5mp.exe`` image -- with ZERO Plutonium bootstrapper
``0x12xxxxxx`` pages, ZERO ``684e8844-cells.json``, ZERO ``f1237`` dependency,
and ZERO ``uchost`` / ``unicorn`` imports.

Pass 2 R2 invariants handled explicitly:
  1. Inline cmodels with ``cmodel + 0x1C == 0`` (100% of ZoneBuilder/OAT usermaps)
     are patched to ``0x1C91788`` (``clipMap.info``) in the zone block so raw DB3
     ``.text`` handles ``script_brushmodel`` traces with zero ``[0x00000024]`` faults.
  2. Intact (or broken) glass scratch tables are synthesized from the capture's own
     ``clipMap`` brushes array and wired into ``[0x1A39DF4]``, ``[0x1A39DFC]``,
     and ``[0x1A39DEC]`` inside ``.data``.
  3. Only the 3 pure-DB3 code stubs are applied (``__getptd_noexit`` ``0x73D16E``,
     ``Sys_IsMainThread`` ``0x55FB70``, ``Sys_IsServerThread`` ``0x55F9A0``).
  4. Any ``plugin_tls`` records in ``zones.bin`` are stripped.
"""

from __future__ import annotations

import ctypes
import hashlib
import json
import os
import struct
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path[:0] = [str(REPO / "tools" / "enginehost"), str(REPO / "tools" / "plugin")]

import ehproto as ep  # noqa: E402
import navmeasure_codec as nm  # noqa: E402

DATA_VA = 0x008A8000
DATA_LEN = 0x06384DFC

CLIP_ROOT = 0x01C91780
CLIP_INFO = CLIP_ROOT + 0x08          # 0x01C91788: global clipMap.info
CMODEL_COUNT_OFF = 0x90               # [0x1C91810] u32 numSubModels
CMODEL_PTR_OFF = 0x94                 # [0x1C91814] u32 cmodels ptr
CMODEL_STRIDE = 0x48                  # 72 bytes per cmodel_t
CMODEL_CLIP_OFF = 0x1C                # cmodel_t::clipInfo pointer

BRUSH_COUNT_OFF = 0x38                # [0x1C917B8] u16 numBrushes
BRUSH_PTR_OFF = 0x3C                  # [0x1C917BC] u32 brushes ptr
BRUSH_STRIDE = 36                     # 36 bytes per cbrush_t (u16 glass id at +2)

PARTITION_COUNT_OFF = 0x80            # [0x1C91800] u32 partitionCount
TRACE_SLOT0 = 0x05A62DE8              # {u32 checkcount, u32 stamps_ptr}
VALUE_TABLE = 0x01D6E380              # thread 0 value table (written at TLS_BLOCK + 8)
BGS_VA = 0x01BA0EA0

POOL_PTR = 0x008AB258
POOL_COUNT = 0x008AAF78

GENT = 0x01A66E28
GENT_STRIDE = 0x274
NGENT = 2048
ENT_LINKED = 0x100
ENT_LINKTYPE = 0x101
ENT_MODEL = 0x8C
ENT_CLIENT = 0x158
ENT_CLASSNAME = 0x174
ENT_TARGETNAME = 0x17A
SL_BASE_PTR = 0x01E32000

S1_VA, S1_LEN = 0x01C918B0, 24604     # world sectors
S2_VA, S2_LEN = 0x020FC1EC, 49176     # svEntity link records
UNLINK_FN = 0x0057C830
PMOVE_FN = 0x00424100
VEL_SNAP_FN = 0x005CE820

# Pure-DB3 code stubs (zero Plutonium 0x12xxxxxx pages)
GETPTD_NOEXIT_VA = 0x0073D16E
SYS_IS_MAIN_THREAD_VA = 0x0055FB70
SYS_IS_SERVER_THREAD_VA = 0x0055F9A0
PURE_DB3_STUBS: tuple[tuple[int, bytes], ...] = (
    (GETPTD_NOEXIT_VA, b"\x33\xC0\xC3"),        # xor eax, eax; ret
    (SYS_IS_MAIN_THREAD_VA, b"\x31\xC0\xC3"),   # xor eax, eax; ret
    (SYS_IS_SERVER_THREAD_VA, b"\x31\xC0\xC3"), # xor eax, eax; ret
)

# Glass scratch blocks inside ep.SCRATCH (0x20000000..0x20100000)
GLASS_PTR_OTHER = 0x01A39DEC
GLASS_PTR_STRUCT = 0x01A39DF4
GLASS_PTR_DESTROY = 0x01A39DFC
GLASS_STRUCT_VA = ep.SCRATCH + 0x10000
GLASS_DESTROY_VA = ep.SCRATCH + 0x10040
GLASS_OTHER_VA = ep.SCRATCH + 0x10080
GLASS_PIECES_VA = ep.SCRATCH + 0x10100
GLASS_DAMAGE_TO_DESTROY = 100
GLASS_OTHER_DEFAULT = 25

# Pmove playerState offsets (DB3)
PS_SPEED = 0x5C
PS_FLAG_TIME_A = 0x57C
PS_FLAG_TIME_B = 0x580
PM_VA = ep.SCRATCH + 0x400

# Fixed host virtual spans that capture heap blocks must never collide with
HOST_FIXED: tuple[tuple[int, int], ...] = (
    (ep.SCRATCH, ep.SCRATCH + ep.SCRATCH_LEN),
    (ep.TRAP_BASE, ep.TRAP_BASE + ep.TRAP_LEN),
    (ep.IMAGE_BASE, ep.IMAGE_END),
)

_SUBPROCESS_KW = dict(creationflags=0x08000000) if sys.platform == "win32" else {}


def _u16(buf: bytes | bytearray, off: int) -> int:
    return struct.unpack_from("<H", buf, off)[0]


def _u32(buf: bytes | bytearray, off: int) -> int:
    return struct.unpack_from("<I", buf, off)[0]


def _sha256(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def _pmove_step_stub(base: int) -> bytes:
    """Clear pm_flags 0x8000 when cmd.serverTime > flag_time_b + flag_time_a, then jmp Pmove."""
    c = bytearray()
    c += b"\x8b\x44\x24\x04"                                    # mov eax, [esp+4]   (pm)
    c += b"\x8b\x08"                                            # mov ecx, [eax]     (ps)
    c += b"\x8b\x91" + struct.pack("<I", PS_FLAG_TIME_B)        # mov edx, [ecx+0x580]
    c += b"\x03\x91" + struct.pack("<I", PS_FLAG_TIME_A)        # add edx, [ecx+0x57c]
    c += b"\x39\x50\x04"                                        # cmp [eax+4], edx
    c += b"\x7e\x07"                                            # jle skip
    c += b"\x81\x61\x0c" + struct.pack("<I", 0xFFFF7FFF)        # and dword [ecx+0xc], ~0x8000
    at = base + len(c)
    c += b"\xe9" + struct.pack("<i", PMOVE_FN - (at + 5))       # jmp 0x424100
    return bytes(c)


def _free_slot_64k(ranges: list[tuple[int, int, bool]], lo: int = 0x40000000, hi: int = 0x60000000) -> int:
    a = lo
    for r0, r1, _x in sorted(ranges):
        if r1 <= a:
            continue
        if r0 >= a + 0x10000:
            break
        a = (r1 + 0xFFFF) & ~0xFFFF
    if a + 0x10000 > hi:
        raise RuntimeError("No free 64 KiB slot in [0x40000000, 0x60000000) for Pmove step stub")
    return a


def _cut_reserve(writes: list[tuple[int, bytes]], extra: list[tuple[int, int, bool]]):
    """Split writes and extra ranges around ep.DUMP_RESERVE (fixed committed host span)."""
    r0, r1 = ep.DUMP_RESERVE
    parts = []
    for lo, hi, x in extra:
        if lo < r0:
            parts.append((lo, min(hi, r0), x))
        if hi > r1:
            parts.append((max(lo, r1), hi, x))
    ranges = ep.extra_ranges(parts)
    split = []
    for a, d in writes:
        cuts = [c for c in (r0, r1) if a < c < a + len(d)]
        for s, e in zip([a] + cuts, cuts + [a + len(d)]):
            split.append((s, d[s - a:e - a]))
    return split, ranges


def _sl_str(data: bytes | bytearray, sid: int) -> str:
    base = _u32(data, SL_BASE_PTR - DATA_VA)
    o = base + sid * 12 + 4 - DATA_VA
    if not sid or not (0 <= o < len(data)):
        return ""
    return bytes(data[o:o + 64]).split(b"\x00", 1)[0].decode("latin1")


def scan_entities(data: bytes | bytearray) -> list[dict[str, Any]]:
    """List every entity slot with a non-empty classname in captured .data (including ENT_TARGETNAME at +0x17A)."""
    out: list[dict[str, Any]] = []
    for n in range(NGENT):
        o = GENT + n * GENT_STRIDE - DATA_VA
        cls = _sl_str(data, _u16(data, o + ENT_CLASSNAME))
        if not cls:
            continue
        tn = _sl_str(data, _u16(data, o + ENT_TARGETNAME))
        origin = struct.unpack_from("<3f", data, o + 0x138)
        absmid = struct.unpack_from("<3f", data, o + 0x120)
        abshalf = struct.unpack_from("<3f", data, o + 0x12C)
        absmin = (absmid[0] - abshalf[0], absmid[1] - abshalf[1], absmid[2] - abshalf[2])
        absmax = (absmid[0] + abshalf[0], absmid[1] + abshalf[1], absmid[2] + abshalf[2])
        out.append({
            "slot": n,
            "classname": cls,
            "targetname": tn,
            "linked": int(data[o + ENT_LINKED]),
            "link_type": int(data[o + ENT_LINKTYPE]),
            "contents": _u32(data, o + 0x11C),
            "model": _u32(data, o + ENT_MODEL),
            "client": _u32(data, o + ENT_CLIENT),
            "origin": origin,
            "absmin": absmin,
            "absmax": absmax,
        })
    return out


# Objective targetnames across IW5 multiplayer modes (excludes off-map skybox template 'bombtrigger')
IW5_OBJECTIVE_TARGETNAMES: dict[str, str] = {
    "hq_hardpoint": "HQ_radio",
    "radiotrigger": "HQ_trigger",
    "flag_primary": "DOM_flag",
    "ctf_zone_allies": "CTF_flag",
    "ctf_zone_axis": "CTF_flag",
    "ctf_trig_allies": "CTF_flag",
    "ctf_trig_axis": "CTF_flag",
    "bombzone": "SD_bombzone",
    "dd_bombzone": "DD_bombzone",
    "sab_bomb": "SAB_bomb",
    "sab_bomb_allies": "SAB_site",
    "sab_bomb_axis": "SAB_site",
    "grnd_dropzone": "GRND_dropzone",
    "grnd_zone": "GRND_zone",
}


def parse_mapents_text(txt: str) -> list[dict[str, str]]:
    """Parse Quake/IW5 MapEnts entityString (`{ "key" "val" }`) into a list of dicts."""
    ents: list[dict[str, str]] = []
    cur: dict[str, str] | None = None
    for raw_ln in txt.splitlines():
        ln = raw_ln.strip()
        if not ln:
            continue
        if ln == "{":
            cur = {}
        elif ln == "}":
            if cur is not None:
                ents.append(cur)
                cur = None
        elif cur is not None and ln.startswith('"'):
            parts = ln.split('"')
            if len(parts) >= 4:
                cur[parts[1]] = parts[3]
    return ents


def extract_mapents_from_capture(cap: dict[str, Any]) -> list[dict[str, str]]:
    """Extract the full un-deleted MapEnts entity list directly from cap['zones']['records'].

    TDM captures delete other modes' objective entities from g_entities at map init, whereas
    zones.bin retains the complete raw MapEnts->entityString containing all HQ/DOM/CTF/SD/DD/SAB/GRND entities.
    """
    zones = cap.get("zones")
    if not isinstance(zones, dict):
        return []
    for rec in zones.get("records") or ():
        blob = rec.get("bytes") if isinstance(rec, dict) else None
        if not isinstance(blob, (bytes, bytearray)):
            continue
        pos = blob.find(b'"worldspawn"')
        if pos < 0:
            continue
        s = blob.rfind(b"\x00", 0, pos) + 1
        e = blob.find(b"\x00", pos)
        if e < 0:
            e = len(blob)
        txt = bytes(blob[s:e]).decode("latin1", "replace")
        if '"classname"' in txt:
            return parse_mapents_text(txt)
    return []


def _parse_origin_3f(val: Any) -> tuple[float, float, float] | None:
    if val is None:
        return None
    if isinstance(val, (tuple, list)) and len(val) >= 3:
        pts = (float(val[0]), float(val[1]), float(val[2]))
    else:
        parts = str(val).split()
        if len(parts) < 3:
            return None
        try:
            pts = (float(parts[0]), float(parts[1]), float(parts[2]))
        except ValueError:
            return None
    if not all(abs(v) < 32768.0 and v == v for v in pts):
        return None
    if max(abs(v) for v in pts) < 1.0:
        return None
    return pts


def extract_objectives_from_capture(
    cap: dict[str, Any],
    *,
    spawn_points: list[tuple[float, float, float]] | None = None,
    bounds_pad_xy: float = 1536.0,
    bounds_pad_z: float = 1024.0,
) -> list[dict[str, Any]]:
    """Extract real in-bounds IW5 mode objectives from zones.bin MapEnts (+ g_entities[ENT_TARGETNAME] fallback).

    Skips off-map staging templates (e.g. bombtrigger skybox template and off-map radiotriggers such as
    (-8512, 9344, 72) on mp_boardwalk/mp_terminal_cls) by bounding against map spawns when available.
    """
    mapents = extract_mapents_from_capture(cap)
    gents = scan_entities(cap["data"]) if isinstance(cap.get("data"), (bytes, bytearray)) else []

    # Derive playable world bounds from spawns (MapEnts spawns + g_entities spawns + caller spawn_points)
    sp_pts: list[tuple[float, float, float]] = list(spawn_points or ())
    if not sp_pts:
        for e in mapents:
            cls = str(e.get("classname") or "").lower()
            if ("spawn" in cls or cls == "info_player_start") and "intermission" not in cls and "worldspawn" not in cls:
                org = _parse_origin_3f(e.get("origin"))
                if org is not None:
                    sp_pts.append(org)
        for e in gents:
            cls = str(e.get("classname") or "").lower()
            if ("spawn" in cls or cls == "info_player_start") and "intermission" not in cls and "worldspawn" not in cls:
                org = _parse_origin_3f(e.get("origin"))
                if org is not None:
                    sp_pts.append(org)

    bounds: tuple[float, float, float, float, float, float] | None = None
    if sp_pts:
        xs = [p[0] for p in sp_pts]
        ys = [p[1] for p in sp_pts]
        zs = [p[2] for p in sp_pts]
        bounds = (
            min(xs) - bounds_pad_xy, max(xs) + bounds_pad_xy,
            min(ys) - bounds_pad_xy, max(ys) + bounds_pad_xy,
            min(zs) - bounds_pad_z, max(zs) + bounds_pad_z,
        )

    def _in_bounds(pt: tuple[float, float, float]) -> bool:
        if bounds is None:
            return True
        return (
            bounds[0] <= pt[0] <= bounds[1]
            and bounds[2] <= pt[1] <= bounds[3]
            and bounds[4] <= pt[2] <= bounds[5]
        )

    def _classify_tn(tn_low: str) -> str | None:
        if not tn_low or tn_low == "bombtrigger":
            return None
        kind = IW5_OBJECTIVE_TARGETNAMES.get(tn_low)
        if kind is not None:
            return kind
        if "ctf" in tn_low and ("flag" in tn_low or "zone" in tn_low or "trig" in tn_low):
            return "CTF_flag"
        return None

    out: list[dict[str, Any]] = []
    seen: set[tuple[str, int, int, int]] = set()

    def _add(kind: str, tn: str, lbl: str, org: tuple[float, float, float], source: str) -> None:
        if not _in_bounds(org):
            return
        key = (kind, int(round(org[0] / 4.0)), int(round(org[1] / 4.0)), int(round(org[2] / 4.0)))
        if key in seen:
            return
        seen.add(key)
        out.append({
            "kind": kind,
            "targetname": tn,
            "label": lbl,
            "origin": org,
            "source": source,
        })

    for e in mapents:
        tn = str(e.get("targetname") or "").strip()
        kind = _classify_tn(tn.lower())
        if kind is None:
            continue
        org = _parse_origin_3f(e.get("origin"))
        if org is not None:
            _add(kind, tn, str(e.get("script_label") or "").strip(), org, "zones_mapents")

    for e in gents:
        tn = str(e.get("targetname") or "").strip()
        kind = _classify_tn(tn.lower())
        if kind is None:
            continue
        org = _parse_origin_3f(e.get("origin"))
        if org is not None:
            _add(kind, tn, "", org, "gentity_targetname")

    return out


def load_capture(folder: Path, stem: str) -> dict[str, Any]:
    """Load a map capture folder/stem without any Plutonium code/cell or f1237 files."""
    folder = Path(folder)
    data = bytearray(ep.read_stored(folder / f"{stem}.data.bin"))
    if len(data) != DATA_LEN:
        raise ValueError(f"{stem}.data.bin length {len(data):#x} != expected {DATA_LEN:#x}")
    weap = ep.read_stored(folder / f"{stem}.weap.bin")
    zones = nm.decode_zones(ep.read_stored(folder / f"{stem}.zones.bin"))
    tpl = nm.decode_template(ep.read_stored(folder / f"{stem}.tpl"))

    # Optional env file for FPU control word / MXCSR (defaults to standard x87 0x27F / MXCSR 0x1F80)
    fcw, mxcsr = 0x27F, 0x1F80
    env_files = sorted(folder.glob(f"{stem}.*.env.txt"))
    if env_files:
        env_d = nm.decode_env(env_files[0].read_text(encoding="utf-8", errors="replace"))
        if "fpu_cw_before" in env_d:
            fcw = int(env_d["fpu_cw_before"], 16)
        if "mxcsr_before" in env_d:
            mxcsr = int(env_d["mxcsr_before"], 16)

    # Strip any plugin_tls records (pure DB3 has no plugin TLS)
    stripped_tls = sum(1 for r in zones["records"] if r["kind"] == "plugin_tls")
    zones["records"] = [r for r in zones["records"] if r["kind"] != "plugin_tls"]

    # Map name from clipMap root name pointer or stem
    mapname = ""
    nmq_path = folder / f"{stem}.nmq"
    nmr_files = ep.stored_glob(folder, f"{stem}.*.nmr")
    if nmq_path.exists() and len(nmr_files) == 1:
        try:
            res = nm.decode_result(ep.read_stored(nmr_files[0]), ep.read_stored(nmq_path))
            mapname = str(res.get("map") or "")
        except Exception:
            mapname = ""
    if not mapname:
        mapname = stem.split("-", 1)[1] if "-" in stem else stem

    return {
        "folder": folder,
        "stem": stem,
        "map": mapname,
        "data": data,
        "weap": weap,
        "zones": zones,
        "t": tpl,
        "fcw": fcw,
        "mxcsr": mxcsr,
        "stripped_plugin_tls": stripped_tls,
    }


def _resolve_zone_blocks(cap: dict[str, Any]) -> list[tuple[str, int, bytearray]]:
    """Resolve all zone_block and zone_ref records in ``zones.bin`` into mutable bytearrays."""
    z = cap["zones"]
    folder = cap["folder"]
    refs: dict[str, dict[str, Any]] = {}
    out: list[tuple[str, int, bytearray]] = []
    for r in z["records"]:
        if r.get("unreadable"):
            raise RuntimeError(f"zone record {r['kind']} {r['name']} has {r['unreadable']} unreadable chunks")
        if r["kind"] == "zone_block":
            out.append((r["name"], r["va"], bytearray(r["bytes"])))
        elif r["kind"] == "zone_ref":
            f = r["ref_file"]
            if f not in refs:
                raw = ep.read_stored(folder / f)
                if _sha256(raw) != r["ref_sha256"]:
                    raise RuntimeError(f"zone_ref {f} sha256 mismatch")
                refs[f] = nm.decode_zones(raw)
            matches = [x for x in refs[f]["records"] if x["kind"] == "zone_block" and x["name"] == r["name"]]
            if len(matches) != 1:
                raise RuntimeError(f"zone_ref {r['name']} in {f}: expected 1 block, got {len(matches)}")
            x = matches[0]
            if r.get("live_sha256"):
                ok, why = nm.zone_ref_check(r, x)
                if not ok:
                    raise RuntimeError(f"zone_ref drift check failed: {why}")
            out.append((r["name"], x["va"], bytearray(x["bytes"])))
    return out


def _run_nhost_calls(
    exe: Path,
    nhost_exe: Path,
    base_call: ep.Call,
    extra_calls: list[ep.Call],
    ranges: list[tuple[int, int, bool]],
    tag: str,
) -> list[ep.Result]:
    """Run calls natively via nhost.exe --launch (zero unicorn/uchost)."""
    with tempfile.TemporaryDirectory(prefix=f"puredb3-{tag}-") as tmp:
        td = Path(tmp)
        req_p = td / "req.ehq1"
        res_p = td / "res.ehr1"
        all_calls = [base_call, *extra_calls]
        req_p.write_bytes(ep.encode_request(all_calls))
        cmd = [str(nhost_exe), "--launch"]
        if ranges:
            cmd += ["--ranges", ep.ranges_arg(ranges)]
        cmd += [str(exe), str(req_p), str(res_p)]
        proc = subprocess.run(cmd, capture_output=True, text=True, **_SUBPROCESS_KW)
        if proc.returncode != 0 or not res_p.is_file():
            raise RuntimeError(f"nhost failed (rc={proc.returncode}): {proc.stdout} {proc.stderr}")
        return ep.decode_result(res_p.read_bytes(), all_calls)[1:]


@dataclass
class PureDB3World:
    """Self-contained pure-DB3 world usable by both tracesvc (nhost) and s1host (Pmove)."""

    map: str
    base: ep.Call
    ranges: list[tuple[int, int, bool]]
    stub_va: int
    copy_va: int
    template: dict[str, Any]
    fcw: int
    mxcsr: int
    speed: int
    cmodels_total: int = 0
    cmodels_patched: int = 0
    glass_pieces: int = 0
    unlinked_clients: list[int] = field(default_factory=list)
    stripped_plugin_tls: int = 0
    notes: list[str] = field(default_factory=list)
    base_bytes: bytes = field(init=False)
    key: str = field(init=False)

    def __post_init__(self) -> None:
        self.base_bytes = ep.encode_request([self.base])[8:]
        h = hashlib.sha256(b"pure-db3-world v1")
        h.update(self.base_bytes)
        h.update(json.dumps([[lo, hi, bool(x)] for lo, hi, x in self.ranges]).encode())
        self.key = h.hexdigest()


def build_pure_db3_world(
    folder: Path,
    stem: str,
    *,
    mapname: str | None = None,
    exe: Path = ep.EXE,
    nhost_exe: Path | None = None,
    patch_cmodel_clip: bool = True,
    synthesize_glass: bool = True,
    glass_broken: bool = False,
    unlink_clients: bool = True,
    keep_client_slot: int | None = None,
) -> PureDB3World:
    """Build a Plutonium-independent pure-DB3 world from a single map capture.

    Parameters
    ----------
    patch_cmodel_clip:
        When True (default), patches every inline cmodel with ``+0x1C == 0`` to
        ``0x1C91788`` (Pass 2 R2 fix for ZoneBuilder/OAT usermaps). Set False only
        for known-bad negative tests proving raw DB3 faults at ``[0x00000024]``.
    unlink_clients:
        When True, unlinks linked client slots via DB3 ``0x57C830`` using native
        ``nhost.exe`` and folds the updated sector/link/entity bytes into ``base``.
    keep_client_slot:
        Optional client entity slot to keep linked (e.g. for Pmove pass-entity).
    """
    cap = load_capture(folder, stem)
    mname = mapname or cap["map"]
    data = bytearray(cap["data"])
    notes: list[str] = []

    # 1. .data setup: TLS index slot & CRT SSE2 check
    struct.pack_into("<I", data, ep.TLS_INDEX_SLOT - DATA_VA, ep.TLS_INDEX)
    for va in (ep.CRT_SSE2_LIBM, ep.CRT_SSE2_FTOL):
        if _u32(data, va - DATA_VA) != 1:
            struct.pack_into("<I", data, va - DATA_VA, 1)

    # 2. Resolve zone blocks (block 3) and apply Pass 2 R2 cmodel +0x1C fix
    zone_blocks = _resolve_zone_blocks(cap)
    num_cmodels = _u32(data, CLIP_ROOT + CMODEL_COUNT_OFF - DATA_VA)
    cmodels_ptr = _u32(data, CLIP_ROOT + CMODEL_PTR_OFF - DATA_VA)
    cmodels_patched = 0
    if num_cmodels > 1 and cmodels_ptr:
        cm_bytes = num_cmodels * CMODEL_STRIDE
        holder = next(
            ((n, va, blob) for n, va, blob in zone_blocks if va <= cmodels_ptr and cmodels_ptr + cm_bytes <= va + len(blob)),
            None,
        )
        if holder is None:
            raise RuntimeError(f"{mname}: cmodels array ({num_cmodels} at {cmodels_ptr:#x}) not inside any zone block")
        zname, zva, zblob = holder
        base_off = cmodels_ptr - zva
        for i in range(1, num_cmodels):
            off = base_off + i * CMODEL_STRIDE + CMODEL_CLIP_OFF
            if _u32(zblob, off) == 0:
                if patch_cmodel_clip:
                    struct.pack_into("<I", zblob, off, CLIP_INFO)
                    cmodels_patched += 1
        notes.append(
            f"cmodels: {num_cmodels - 1} inline models in zone {zname}; "
            f"patched +0x1C==0 -> {CLIP_INFO:#x} on {cmodels_patched}"
            + (" (DISABLED for negative test)" if not patch_cmodel_clip else "")
        )

    # 3. Synthesize glass scratch tables from the capture's own clipMap brushes array
    n_glass = 0
    glass_writes: list[tuple[int, bytes]] = []
    if synthesize_glass:
        num_brushes = _u16(data, CLIP_ROOT + BRUSH_COUNT_OFF - DATA_VA)
        brushes_ptr = _u32(data, CLIP_ROOT + BRUSH_PTR_OFF - DATA_VA)
        if num_brushes > 0 and brushes_ptr:
            b_bytes = num_brushes * BRUSH_STRIDE
            b_holder = next(
                ((va, blob) for _n, va, blob in zone_blocks if va <= brushes_ptr and brushes_ptr + b_bytes <= va + len(blob)),
                None,
            )
            if b_holder is not None:
                bva, bblob = b_holder
                boff = brushes_ptr - bva
                n_glass = max(_u16(bblob, boff + k * BRUSH_STRIDE + 2) for k in range(num_brushes))
        # Always wire scratch structs (even when n_glass == 0, allocate 1 dummy slot safely)
        piece_slots = max(n_glass, 1)
        if glass_broken:
            pieces_buf = b"".join(struct.pack("<H", 0xFFFF) + bytes(10) for _ in range(piece_slots))
        else:
            pieces_buf = bytes(12 * piece_slots)
        glass_writes = [
            (GLASS_STRUCT_VA, struct.pack("<II", GLASS_PIECES_VA, n_glass) + bytes(0x18)),
            (GLASS_PIECES_VA, pieces_buf),
            (GLASS_DESTROY_VA, bytes(0xC) + struct.pack("<I", GLASS_DAMAGE_TO_DESTROY) + bytes(0x10)),
            (GLASS_OTHER_VA, bytes(0xC) + struct.pack("<I", GLASS_OTHER_DEFAULT) + bytes(0x10)),
        ]
        struct.pack_into("<I", data, GLASS_PTR_STRUCT - DATA_VA, GLASS_STRUCT_VA)
        struct.pack_into("<I", data, GLASS_PTR_DESTROY - DATA_VA, GLASS_DESTROY_VA)
        struct.pack_into("<I", data, GLASS_PTR_OTHER - DATA_VA, GLASS_OTHER_VA)
        notes.append(f"glass: {n_glass} pieces synthesized {'broken' if glass_broken else 'intact'} in SCRATCH")

    # 4. Collect heap pieces: zone blocks, heap_pools, mantle_trees, weapon blocks, trace stamps
    heap: list[tuple[str, int, bytes]] = [(f"zone {n}", va, bytes(blob)) for n, va, blob in zone_blocks]
    for r in cap["zones"]["records"]:
        if r["kind"] == "heap_pool":
            heap.append((f"heap_pool {r['id']}", r["va"], r["bytes"]))
        elif r["kind"] == "mantle_tree":
            heap.append((f"mantle_tree {r['id']}", r["va"], r["bytes"]))

    rec_sz = 16 + 0x1000
    weap = cap["weap"]
    spans = [(n, va, va + len(b)) for n, va, b in heap]
    for i in range(len(weap) // rec_sz):
        k, table, ptr, have = struct.unpack_from("<IIII", weap, i * rec_sz)
        if not have:
            continue
        if DATA_VA <= ptr < DATA_VA + DATA_LEN:
            continue
        if any(lo <= ptr and ptr + 0x1000 <= hi for _n, lo, hi in spans):
            continue
        blk = weap[i * rec_sz + 16:(i + 1) * rec_sz]
        heap.append((f"weapon {k} ({table:#x})", ptr, blk))
        spans.append((heap[-1][0], ptr, ptr + 0x1000))

    # Derived trace stamps + TLS value table pointer
    counter, stamps_va = struct.unpack_from("<II", data, TRACE_SLOT0 - DATA_VA)
    n_part = _u32(data, CLIP_ROOT + PARTITION_COUNT_OFF - DATA_VA)
    if not (counter and n_part and stamps_va):
        raise RuntimeError(f"{mname}: invalid trace stamps state (counter={counter}, n_part={n_part}, va={stamps_va:#x})")
    heap.append((f"trace_stamps ({n_part})", stamps_va, bytes(4 * n_part)))

    # Validate non-overlapping heap blocks and ensure zero 0x12xxxxxx Plutonium addresses!
    hs = sorted((va, va + len(b), n) for n, va, b in heap)
    for (lo1, hi1, n1), (lo2, hi2, n2) in zip(hs, hs[1:]):
        if hi1 > lo2:
            raise RuntimeError(f"Heap overlap: {n1} ({lo1:#x}..{hi1:#x}) vs {n2} ({lo2:#x}..{hi2:#x})")
    for lo, hi, n in hs:
        if 0x12000000 <= lo < 0x13000000:
            raise RuntimeError(f"Forbidden Plutonium 0x12xxxxxx range in pure DB3 world: {n} ({lo:#x})")
        for flo, fhi in HOST_FIXED:
            if not (hi <= flo or lo >= fhi):
                raise RuntimeError(f"Heap block {n} ({lo:#x}..{hi:#x}) overlaps fixed host span {flo:#x}..{fhi:#x}")

    # 5. Assemble writes & extra ranges (pure DB3: ZERO 0x12xxxxxx pages!)
    writes: list[tuple[int, bytes]] = [
        (DATA_VA, bytes(data)),
        (ep.TLS_BLOCK + 8, struct.pack("<I", VALUE_TABLE)),
        *glass_writes,
        *PURE_DB3_STUBS,
    ]
    extra: list[tuple[int, int, bool]] = []
    for _n, va, blob in heap:
        writes.append((va, blob))
        extra.append((va, va + len(blob), False))

    # Allocate 64 KiB executable slot for Pmove step stub + playerState copy
    stub_va = _free_slot_64k(ep.extra_ranges(extra))
    copy_va = stub_va + 0x1000
    writes.append((stub_va, _pmove_step_stub(stub_va)))
    writes.append((copy_va, bytes(nm.PS_COPY)))
    extra.append((stub_va, stub_va + 0x10000, True))

    writes, ranges = _cut_reserve(writes, extra)
    assert all(not (0x12000000 <= lo < 0x13000000) for lo, _hi, _x in ranges), "0x12xxxxxx range leaked!"

    base_call = ep.Call(VEL_SNAP_FN, args=[ep.SCRATCH], writes=writes, flags=ep.FRESH | ep.BASE)

    # 6. Unlink linked client entities (via native DB3 0x57C830) so world is clean
    unlinked: list[int] = []
    if unlink_clients:
        client_slots = [
            e["slot"] for e in scan_entities(data)
            if e["linked"] == 1 and (e["client"] != 0 or e["slot"] < 18) and e["slot"] != keep_client_slot
        ]
        if client_slots:
            nhost = nhost_exe or (ep.HOST_HOME / "bin" / "nhost.exe")
            un_calls = [
                ep.Call(UNLINK_FN, args=[GENT + n * GENT_STRIDE], flags=ep.FRESH | ep.STRICT)
                for n in client_slots
            ]
            reads = [(S1_VA, S1_LEN), (S2_VA, S2_LEN)] + [
                (GENT + n * GENT_STRIDE, GENT_STRIDE) for n in client_slots
            ]
            snap_call = ep.Call(VEL_SNAP_FN, args=[ep.SCRATCH], reads=reads, flags=ep.FRESH)
            rs = _run_nhost_calls(exe, nhost, base_call, un_calls + [snap_call], ranges, tag="unlink")
            for i, r in enumerate(rs):
                if r.status != 0:
                    raise RuntimeError(f"{mname}: client unlink call {i} faulted: {ep.describe(r)}")
            after = rs[-1].reads
            # Patch updated S1, S2, and unlinked entity slots into base writes
            base_call.writes = list(base_call.writes) + [
                (S1_VA, after[0]),
                (S2_VA, after[1]),
                *((GENT + n * GENT_STRIDE, b) for n, b in zip(client_slots, after[2:])),
            ]
            unlinked = client_slots
            notes.append(f"unlinked {len(client_slots)} client slot(s): {client_slots}")

    speed = struct.unpack_from("<i", cap["t"]["ps"], PS_SPEED)[0]
    return PureDB3World(
        map=mname,
        base=base_call,
        ranges=ranges,
        stub_va=stub_va,
        copy_va=copy_va,
        template=cap["t"],
        fcw=cap["fcw"],
        mxcsr=cap["mxcsr"],
        speed=speed,
        cmodels_total=max(0, num_cmodels - 1),
        cmodels_patched=cmodels_patched,
        glass_pieces=n_glass,
        unlinked_clients=unlinked,
        stripped_plugin_tls=cap["stripped_plugin_tls"],
        notes=notes,
    )


class PureS1Worker:
    """Resident s1host.exe worker backed by PureDB3World (ZERO Plutonium pages, ZERO AFFINITY_MASK)."""

    INIT_HDR = struct.Struct("<11I8s44s44sI")
    STEP_CMD = struct.Struct("<ibbHI3f")
    STEP_REP = struct.Struct("<6I")
    STEP_OUT = struct.Struct("<104s5i")

    def __init__(
        self,
        world: PureDB3World,
        *,
        s1host_exe: Path | None = None,
        exe: Path = ep.EXE,
        restore_bgs: bool = False,
        work_dir: Path | None = None,
    ) -> None:
        self.world = world
        self.restore_bgs = bool(restore_bgs)
        s1 = Path(s1host_exe) if s1host_exe else (ep.HOST_HOME / "bin" / "s1host.exe")
        if not s1.is_file():
            raise FileNotFoundError(f"Missing {s1}")

        self._tmp_obj = None
        if work_dir is None:
            self._tmp_obj = tempfile.TemporaryDirectory(prefix="pures1-")
            self.work_dir = Path(self._tmp_obj.name)
        else:
            self.work_dir = Path(work_dir)
            self.work_dir.mkdir(parents=True, exist_ok=True)

        self.base_req = self.work_dir / "base.ehq1"
        self.base_req.write_bytes(ep.encode_request([world.base]))
        cmd = [str(s1), "--launch"]
        if world.ranges:
            cmd += ["--ranges", ep.ranges_arg(world.ranges)]
        cmd += [str(exe), str(self.base_req)]

        self.err_path = self.work_dir / "s1host.err"
        self._err_file = open(self.err_path, "wb")
        flags = subprocess.CREATE_NO_WINDOW | subprocess.BELOW_NORMAL_PRIORITY_CLASS if sys.platform == "win32" else 0
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=self._err_file,
            creationflags=flags,
        )
        banner = self._read_exact(8)
        if banner != b"S1RD\x01\x00\x00\x00":
            self._err_file.flush()
            err = self.err_path.read_bytes().decode("utf-8", "replace")
            raise RuntimeError(f"s1host failed to start (banner={banner!r}): {err[-600:]}")
        self._t0 = world.template["t0"]
        self._event_seq = 0

    def _read_exact(self, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = self.proc.stdout.read(n - len(buf))
            if not chunk:
                self._err_file.flush()
                err = self.err_path.read_bytes().decode("utf-8", "replace")
                raise RuntimeError(f"s1host EOF reading {n} bytes: {err[-600:]}")
            buf += chunk
        return bytes(buf)

    def init_state(
        self,
        origin: tuple[float, float, float],
        yaw: float = 0.0,
        pitch: float = 0.0,
        stance: int = 0,
        vel: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> tuple[int, int, int, int, int]:
        t = self.world.template
        ps = bytearray(t["ps"])
        struct.pack_into("<i", ps, 0x00, int(self._t0))      # commandTime
        struct.pack_into("<i", ps, 0x04, 0)                  # pm_type = PM_NORMAL
        struct.pack_into("<i", ps, 0x08, 0)                  # pm_time = 0
        pm_flags = 0
        stance_w = _u32(ps, 0xF8) & ~0xC
        vh_target = 60
        vh_current = 60.0
        if stance == 1:
            pm_flags |= 0x2       # PMF_DUCKED (50u crouch hull from tick 0)
            stance_w |= 0x4
            vh_target = 40
            vh_current = 40.0
        elif stance == 2:
            pm_flags |= 0x1       # PMF_PRONE (30u prone hull from tick 0)
            stance_w |= 0x8
            vh_target = 11
            vh_current = 11.0
        struct.pack_into("<I", ps, 0x0C, pm_flags)           # clears PMF_FROZEN 0x800, sets crouch/prone flag
        struct.pack_into("<3f", ps, 0x1C, float(origin[0]), float(origin[1]), float(origin[2]))
        struct.pack_into("<3f", ps, 0x28, float(vel[0]), float(vel[1]), float(vel[2]))
        struct.pack_into("<i", ps, 0x5C, int(self.world.speed))
        struct.pack_into("<3f", ps, 0x60, 0.0, 0.0, 0.0)     # delta_angles
        struct.pack_into("<i", ps, 0x6C, 2046)               # groundEntityNum = world
        struct.pack_into("<3f", ps, 0x70, 0.0, 0.0, 0.0)     # ladder_normal
        struct.pack_into("<I", ps, 0xF8, stance_w)
        struct.pack_into("<3f", ps, 0x158, float(pitch), float(yaw), 0.0)  # viewangles
        struct.pack_into("<i", ps, 0x164, vh_target)         # viewHeightTarget (int32: 60/40/11)
        struct.pack_into("<f", ps, 0x168, vh_current)        # viewHeightCurrent (float32: 60/40/11)
        struct.pack_into("<I", ps, 0x238, 0)                 # mantle_flags = 0

        pm_type = struct.unpack_from("<i", ps, 0x04)[0]
        pm_mask = 0x2810011 if pm_type < 8 else 0x810011
        msg = struct.pack("<I", 1) + self.INIT_HDR.pack(
            self.world.stub_va,
            self.world.copy_va,
            PM_VA,
            BGS_VA,
            len(t["bgs"]),
            1 if self.restore_bgs else 0,
            pm_mask,
            int(self.world.speed),
            int(self.world.fcw),
            int(self.world.mxcsr),
            ep.STRICT,
            bytes(t["ent58"]),
            bytes(t["oldcmd"]),
            bytes(t["cmd"]),
            nm.PS_COPY,
        ) + bytes(ps)
        self.proc.stdin.write(msg)
        self.proc.stdin.flush()
        status, s0, s1, s2, s3, s4 = struct.unpack("<I5i", self._read_exact(24))
        if status != 0:
            raise RuntimeError(f"s1host INIT_ROW failed: status={status}")
        return (s0, s1, s2, s3, s4)

    def step_batch(
        self,
        commands: list[tuple[int, int, int, int, tuple[float, float, float]]],
        *,
        return_all: bool = True,
    ) -> tuple[tuple[int, ...], list[dict[str, Any]]]:
        """Execute [(msec, fwd, right, buttons, (pitch, yaw, roll)), ...] via DB3 Pmove 0x424100."""
        n = len(commands)
        flags_out = 1 if return_all else 0
        parts = [struct.pack("<III", 2, n, flags_out)]
        for msec, fwd, right, buttons, (pitch, yaw, roll) in commands:
            parts.append(self.STEP_CMD.pack(
                int(msec), int(fwd), int(right), 0, int(buttons) & 0xFFFFFFFF,
                float(pitch), float(yaw), float(roll),
            ))
        self.proc.stdin.write(b"".join(parts))
        self.proc.stdin.flush()
        head = self.STEP_REP.unpack(self._read_exact(self.STEP_REP.size))
        done, last_status, fault_eip, fault_kind, fault_addr, trap_slot = head
        count = done if return_all else (1 if done > 0 else 0)
        raw = self._read_exact(count * self.STEP_OUT.size) if count else b""
        steps: list[dict[str, Any]] = []
        for i in range(count):
            raw104 = raw[i * 124:i * 124 + 104]
            v = nm.MOVE_STEP.unpack(raw104)
            steps.append({
                "command_time": v[0],
                "origin": v[1:4],
                "velocity": v[4:7],
                "view": v[7:10],
                "pm_flags": v[10],
                "pm_type": v[11],
                "pm_time": v[12],
                "stance_bits": v[13],
                "mantle_flags": v[14],
                "ground_entity": v[15],
                "raw104": raw104,
            })
        if last_status != 0:
            raise RuntimeError(
                f"s1host Pmove fault at step {done}: status={last_status} eip={fault_eip:#x} "
                f"kind={fault_kind} addr={fault_addr:#x} trap={trap_slot:#x}"
            )
        return head, steps

    def __enter__(self) -> PureS1Worker:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def close(self) -> None:
        try:
            if self.proc.poll() is None:
                try:
                    self.proc.stdin.write(struct.pack("<I", 0))
                    self.proc.stdin.flush()
                    self.proc.stdin.close()
                except OSError:
                    pass
                self.proc.wait(timeout=3)
        except Exception:
            self.proc.kill()
        finally:
            self._err_file.close()
            if self._tmp_obj is not None:
                self._tmp_obj.cleanup()


def selftest() -> int:
    """Verify PureS1Worker.init_state crouch/prone packing and (when host binaries exist) live crouch soffit parity."""
    # 1. Offline binary-layout check: stance=1 sets PMF_DUCKED (0x2), stance_bits 0x4, viewHeight 40/40.0
    class _FakePipe:
        def __init__(self) -> None:
            self.buf = bytearray()

        def write(self, data: bytes) -> int:
            self.buf.extend(data)
            return len(data)

        def flush(self) -> None:
            pass

    class _FakeProc:
        def __init__(self) -> None:
            self.stdin = _FakePipe()
            self.stdout = None

    import math
    import types

    ps_tpl = bytearray(nm.PS_COPY)
    struct.pack_into("<I", ps_tpl, 0x0C, 0x800)  # PMF_FROZEN must be cleared
    struct.pack_into("<i", ps_tpl, 0x164, 60)
    struct.pack_into("<f", ps_tpl, 0x168, 60.0)
    w_mock = types.SimpleNamespace(
        template={
            "t0": 1000,
            "bgs": b"\x00" * 16,
            "ent58": b"\x00" * 0x58,
            "oldcmd": b"\x00" * 0x24,
            "cmd": b"\x00" * 0x24,
            "ps": bytes(ps_tpl),
        },
        speed=190,
        fcw=0x27F,
        mxcsr=0x1F80,
        copy_va=0,
        stub_va=0,
    )
    wk = PureS1Worker.__new__(PureS1Worker)
    wk.world = w_mock
    wk.restore_bgs = False
    wk._t0 = 1000
    wk.proc = _FakeProc()  # type: ignore[assignment]
    wk._read_exact = lambda n: struct.pack("<I5i", 0, 0, 0, 0, 0, 0)  # type: ignore[method-assign]

    for st_id, exp_pmf, exp_sb, exp_vh in ((0, 0x0, 0x0, 60), (1, 0x2, 0x4, 40), (2, 0x1, 0x8, 11)):
        wk.proc.stdin.buf.clear()
        wk.init_state((10.0, 20.0, 30.0), yaw=45.0, pitch=0.0, stance=st_id)
        ps_out = bytes(wk.proc.stdin.buf[-nm.PS_COPY:])
        got_pmf = struct.unpack_from("<I", ps_out, 0x0C)[0]
        got_sb = struct.unpack_from("<I", ps_out, 0xF8)[0] & 0xC
        got_vht = struct.unpack_from("<i", ps_out, 0x164)[0]
        got_vhc = struct.unpack_from("<f", ps_out, 0x168)[0]
        assert got_pmf == exp_pmf, f"stance={st_id} pm_flags={got_pmf:#x} != {exp_pmf:#x}"
        assert got_sb == exp_sb, f"stance={st_id} stance_bits={got_sb:#x} != {exp_sb:#x}"
        assert got_vht == exp_vh and abs(got_vhc - float(exp_vh)) < 1e-4, (
            f"stance={st_id} viewHeight=({got_vht}, {got_vhc}) != {exp_vh}"
        )

    # 2. Live s1host crouch-under-soffit + ramp check when capture & host binaries are supplied via env or host home
    live_note = "live skipped (no capture env)"
    cap_dir_env = os.environ.get("BWR_SELFTEST_AFGHAN_CAP")
    if cap_dir_env:
        cap_dir = Path(cap_dir_env)
        nh = Path(os.environ.get("BWR_NHOST_EXE", "")) if os.environ.get("BWR_NHOST_EXE") else None
        s1 = Path(os.environ.get("BWR_S1HOST_EXE", "")) if os.environ.get("BWR_S1HOST_EXE") else None
        if cap_dir.is_dir() and (cap_dir / "cap_02_move.data.bin").is_file():
            world = build_pure_db3_world(
                cap_dir, "cap_02_move", mapname="mp_afghan", nhost_exe=nh, glass_broken=True, unlink_clients=True
            )
            with PureS1Worker(world, s1host_exe=s1) as live_wk:
                # Afghan 63.3u soffit +7.2u uphill crouch ramp: (304,1112,210.1) -> (312,1120,217.3)
                yaw = 45.0
                frame3 = (3,) * 16 + (2,)
                live_wk.init_state((304.0, 1112.0, 210.225), yaw=yaw, pitch=0.0, stance=1)
                _, st_c = live_wk.step_batch([(ms, 127, 0, 0x200, (0.0, yaw, 0.0)) for _ in range(7) for ms in frame3])
                live_wk.init_state((304.0, 1112.0, 210.225), yaw=yaw, pitch=0.0, stance=0)
                _, st_s = live_wk.step_batch([(ms, 127, 0, 0, (0.0, yaw, 0.0)) for _ in range(5) for ms in frame3])
                dc = math.hypot(st_c[-1]["origin"][0] - 304.0, st_c[-1]["origin"][1] - 1112.0)
                ds = math.hypot(st_s[-1]["origin"][0] - 304.0, st_s[-1]["origin"][1] - 1112.0)
                assert dc >= 10.0 and st_c[-1]["origin"][2] >= 216.0 and st_c[-1]["ground_entity"] != 2047, (
                    f"KG crouch soffit ramp failed: dist={dc:.1f} end={st_c[-1]['origin']} gnd={st_c[-1]['ground_entity']}"
                )
                assert ds < 4.0, f"KB stand under 63u soffit should fail: dist={ds:.1f}"
                live_note = f"live mp_afghan 63u-soffit ramp KG PASS (crouch={dc:.1f}u z={st_c[-1]['origin'][2]:.1f} vs stand={ds:.1f}u)"

    print(f"pure_db3_world selftest PASS: init_state stand/crouch(PMF_DUCKED+vh40)/prone binary OK; {live_note}")
    return 0


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--selftest", action="store_true")
    if ap.parse_args().selftest:
        raise SystemExit(selftest())
