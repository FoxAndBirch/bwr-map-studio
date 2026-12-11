#!/usr/bin/env python3
r"""
iw5ff.py -- Modern Warfare 3 (IW5) fastfile reader. Pure stdlib (Python 3.14+
for the Plutonium/zstd variant; 3.x for retail zlib zones).

    python iw5ff.py <file.ff> [--raw out.zone] [--weapons] [--noverify]

TWO FASTFILE VARIANTS ARE SUPPORTED
===================================

(A) RETAIL IW5  -- magic "IWff0100", version 1
    NOT encrypted. There is no Salsa20 here (that is T6/Black Ops 2). Retail
    zones are RSA-2048/SHA256 *signed* and zlib *deflated*, with the deflate
    stream sliced into SHA256-authenticated 0x2000-byte chunks.

    Verified byte-exact against zone/english/patch_mp.ff of a retail Steam MW3:

      0x0000  char   magic[8]      "IWff0100" signed | "IWffu100" unsigned
      0x0008  uint32 version       == 1
      0x000C  uint8  unknown       (the game ignores it)
      0x000D  uint64 timestamp
      0x0015  ---- first authed chunk (0x2000 bytes) ----
      0x0015  char   authMagic[8]  "IWffs100"
      0x001D  uint32 reserved
      0x0021  uint8  subheaderHash[32]           SHA256 of DB_AuthSubHeader
      0x0041  uint8  signedSubheaderHash[256]    RSA-2048 PSS sig of the above
      0x0141  char   fastfileName[32]            e.g. "patch_mp\0..."
      0x0161  uint32 reserved
      0x0165  uint8  masterBlockHashes[244][32]  SHA256 of each group's hash chunk
      ....    padding out to 0x0015 + 0x2000
      0x2015  ---- chunk stream ----

    Chunk stream: fixed 0x2000-byte chunks. Chunk index n (0-based from 0x2015):
      n % 257 == 0 -> "hash table" chunk: 256 x SHA256 of the 256 chunks that
                      follow. Its own SHA256 == masterBlockHashes[n // 257].
      otherwise    -> payload chunk. Concatenated payload chunks form ONE zlib
                      stream, which begins 0x78 0xDA at file offset 0x4015.

(B) PLUTONIUM IW5 -- magic "IWffu100", version 2000 (0x7D0)
    Unsigned, so no auth header and no chunking at all, and the payload is a
    raw *Zstandard* frame (magic 28 B5 2F FD) starting immediately at 0x0015.
    Discovered by inspecting the fastfiles Plutonium ships in
    %LOCALAPPDATA%\Plutonium\storage\iw5\zone\ (plutonium_common_mp.ff etc).

ZONE CONTENT (identical for both variants)
==========================================
      uint32 size                     inflated size minus this header
      uint32 externalSize
      uint32 blockSize[9]             TEMP PHYSICAL RUNTIME VIRTUAL LARGE
                                      CALLBACK VERTEX INDEX SCRIPT
      int32  stringList.count
      uint32 stringList.strings       0xFFFFFFFF = array follows inline
             uint32 ptr[count]        0xFFFFFFFF = NUL-terminated string follows
             char   strings[]         NOTE: no re-alignment after this block
      int32  assetCount
      uint32 assets                   0xFFFFFFFF = array follows inline
             XAsset[assetCount]       { uint32 type; uint32 headerPtr; }

CAVEAT ON ASSET COUNTS
======================
The XAssetList holds only the zone's TOP-LEVEL assets. Assets nested inside
another asset (images inside materials, pixel/vertex shaders inside technique
sets, xmodelsurfs/physpreset/physcollmap inside xmodels, menus inside menulists,
tracers inside weapons, ...) are registered in the runtime pool but are NOT in
the XAssetList. So for retail common_mp.ff this script reports 5640 top-level
assets while OpenAssetTools' Unlinker reports 15075 pool entries. Every asset
type that cannot be nested matches OAT exactly (xanim 2780, techniqueset 273,
fx 498, rawfile 296, scriptfile 289, sound 23, menulist 43, vehicle 11,
stringtable 6, surfacefx 1, impactfx 1, lightdef 1).

Sources:
  OpenAssetTools src/ZoneLoading/Game/IW5/ZoneLoaderFactoryIW5.cpp   (step order)
  OpenAssetTools src/ZoneCommon/Game/IW5/ZoneConstantsIW5.h          (0x2000 / 256)
  OpenAssetTools src/ZoneLoading/Loading/Processor/ProcessorAuthedBlocks.cpp
  OpenAssetTools src/Common/Game/IW5/IW5.h                (DB_Auth*, XAssetType)
"""
import hashlib
import struct
import sys
import zlib
from collections import Counter

AUTHED_CHUNK_SIZE = 0x2000
AUTHED_CHUNK_COUNT_PER_GRP = 256
HEADER_SIZE = 0x15  # 8 magic + 4 version + 1 unknown + 8 timestamp
MASTER_BLOCK_COUNT = 244

MAGIC_SIGNED = b"IWff0100"
MAGIC_OAT = b"ABff0100"
MAGIC_UNSIGNED = b"IWffu100"
MAGIC_AUTH = b"IWffs100"

ZONE_VERSION_RETAIL = 1
ZONE_VERSION_PLUTONIUM = 2000

ZSTD_MAGIC = b"\x28\xb5\x2f\xfd"

# IW5 XAssetType, in enum order. Source: OpenAssetTools src/Common/Game/IW5/IW5.h
ASSET_TYPES = [
    "physpreset", "physcollmap", "xanimparts", "xmodelsurfs", "xmodel",
    "material", "pixelshader", "vertexshader", "vertexdecl", "techniqueset",
    "image", "sound", "soundcurve", "loadedsound", "clipmap", "comworld",
    "glassworld", "pathdata", "vehicletrack", "mapents", "fxworld", "gfxworld",
    "lightdef", "uimap", "font", "menulist", "menu", "localize", "attachment",
    "weapon", "snddriverglobals", "fx", "impactfx", "surfacefx", "aitype",
    "mptype", "character", "xmodelalias", "rawfile", "scriptfile", "stringtable",
    "leaderboard", "structureddatadef", "tracer", "vehicle", "addonmapents",
]
T_ATTACHMENT = ASSET_TYPES.index("attachment")   # 28
T_WEAPON = ASSET_TYPES.index("weapon")           # 29


class FFError(Exception):
    pass


# ------------------------------------------------------------- container ----
def parse_header(buf):
    magic = buf[0:8]
    version = struct.unpack_from("<I", buf, 8)[0]
    if magic not in (MAGIC_SIGNED, MAGIC_OAT, MAGIC_UNSIGNED):
        raise FFError("not an IW5 fastfile: magic %r" % magic)
    if version not in (ZONE_VERSION_RETAIL, ZONE_VERSION_PLUTONIUM):
        raise FFError("unexpected zone version %d" % version)
    signed = magic != MAGIC_UNSIGNED
    info = {
        "magic": magic.decode(),
        "version": version,
        "signed": signed,
        "flavour": "plutonium" if version == ZONE_VERSION_PLUTONIUM else "retail",
        "timestamp": struct.unpack_from("<Q", buf, 13)[0],
        "codec": "zstd" if buf[0x15:0x19] == ZSTD_MAGIC else "zlib",
    }
    if signed:
        if buf[0x15:0x1D] != MAGIC_AUTH:
            raise FFError("bad auth magic %r" % buf[0x15:0x1D])
        info["name"] = buf[0x141:0x161].split(b"\0")[0].decode("latin-1")
        info["subhash"] = buf[0x21:0x41]
        info["sig"] = buf[0x41:0x141]
        base = 0x165
        info["master"] = [buf[base + i * 32: base + i * 32 + 32]
                          for i in range(MASTER_BLOCK_COUNT)]
    return info


def extract_payload(buf, verify=True):
    """Strip the auth header and hash-table chunks; return the compressed payload."""
    info = parse_header(buf)
    pos = HEADER_SIZE

    if not info["signed"]:
        return info, buf[pos:]  # unsigned: one contiguous stream, no chunking

    if verify:
        sub = buf[0x141:0x141 + 32 + 4 + MASTER_BLOCK_COUNT * 32]
        if hashlib.sha256(sub).digest() != info["subhash"]:
            raise FFError("subheader SHA256 mismatch")
    pos += AUTHED_CHUNK_SIZE  # skip the whole first (auth header) chunk

    out, table, n = [], None, 0
    while pos < len(buf):
        chunk = buf[pos:pos + AUTHED_CHUNK_SIZE]
        pos += AUTHED_CHUNK_SIZE
        idx = n % (AUTHED_CHUNK_COUNT_PER_GRP + 1)
        if idx == 0:
            if verify:
                grp = n // (AUTHED_CHUNK_COUNT_PER_GRP + 1)
                if hashlib.sha256(chunk).digest() != info["master"][grp]:
                    raise FFError("master hash mismatch, group %d" % grp)
            table = chunk
        else:
            if verify and len(chunk) == AUTHED_CHUNK_SIZE:
                if hashlib.sha256(chunk).digest() != table[(idx - 1) * 32: idx * 32]:
                    raise FFError("chunk hash mismatch at chunk %d" % n)
            out.append(chunk)
        n += 1
    return info, b"".join(out)


def inflate(path, verify=True):
    with open(path, "rb") as fh:
        buf = fh.read()
    info, payload = extract_payload(buf, verify)
    if info["codec"] == "zstd":
        try:
            from compression import zstd            # Python 3.14+ (PEP 784)
        except ImportError:
            try:
                import pyzstd as zstd               # optional fallback
            except ImportError:
                raise FFError("zstd payload needs Python 3.14+ or pyzstd")
        return info, zstd.decompress(payload)
    return info, zlib.decompressobj().decompress(payload)


# ----------------------------------------------------------- zone parsing ----
class Stream(object):
    """ZoneInputStream: 32-bit little endian."""

    def __init__(self, b):
        self.b, self.p = b, 0

    def u32(self):
        v = struct.unpack_from("<I", self.b, self.p)[0]
        self.p += 4
        return v

    def i32(self):
        v = struct.unpack_from("<i", self.b, self.p)[0]
        self.p += 4
        return v

    def cstr(self):
        e = self.b.index(b"\0", self.p)
        s = self.b[self.p:e].decode("latin-1")
        self.p = e + 1
        return s


def parse_assets(zone):
    """Parse the XFile header and the XAssetList that opens the zone."""
    s = Stream(zone)
    size, external = s.u32(), s.u32()
    blocks = [s.u32() for _ in range(9)]

    str_count, str_ptr = s.i32(), s.u32()
    asset_count, asset_ptr = s.i32(), s.u32()

    strings = []
    if str_ptr == 0xFFFFFFFF and str_count:
        ptrs = [s.u32() for _ in range(str_count)]
        for pv in ptrs:
            strings.append(s.cstr() if pv == 0xFFFFFFFF else "")
        # NOTE: verified empirically -- IW5 does NOT re-align after this block.

    types = []
    if asset_ptr == 0xFFFFFFFF and asset_count:
        for _ in range(asset_count):
            types.append(s.u32())
            s.u32()  # XAssetHeader pointer marker

    return {"size": size, "external": external, "blocks": blocks,
            "strings": strings, "asset_types": types, "data_offset": s.p}


# --------------------------------------------------------- name recovery ----
import re  # noqa: E402

_STR = re.compile(rb"\x00([\x20-\x7e]{2,64})\x00")


def find_attachments(zone):
    """Exact: WeaponAttachment begins szInternalName, szDisplayName -- and the
    loader writes those two strings back to back right after the struct."""
    out = []
    for m in re.finditer(rb"\x00([a-z0-9_]{2,32})\x00(WEAPON_[A-Z0-9_]+_ATTACHMENT)\x00",
                         zone):
        out.append((m.group(1).decode(), m.group(2).decode()))
    return out


def find_weapons(zone):
    """HEURISTIC, not exact. MP weapon asset names end in `_mp`, so scan the
    inline strings for that suffix.

    Scored against OpenAssetTools' Unlinker list for retail common_mp.ff
    (156 weapons, 153 of which end in `_mp`):
        recall    150/153  -- misses ac130_{25,40,105}mm_mp, whose names are
                              emitted somewhere this scan does not reach
        exact     +3 non-`_mp` names never found: none, destructible_car,
                              destructible_toy
        false pos 36        -- all of them material/image names that also end
                              in `_mp` (compassping_*, ammo_counter_*,
                              *_overlay_mp, hud_icon_g36c_mp, ...)

    The *count* of weapon assets from parse_assets() IS exact (151 top-level in
    common_mp.ff). For a guaranteed-exact name list use OpenAssetTools:
        Unlinker.exe --list common_mp.ff
    Structural extraction would need the full WeaponCompleteDef/WeaponDef
    layout walk, which this script deliberately does not implement."""
    return sorted({m.group(1).decode()
                   for m in re.finditer(rb"\x00([a-z0-9_]{3,48}_mp)\x00", zone)})


def main():
    argv = sys.argv[1:]
    if not argv:
        print(__doc__)
        return 1
    path = argv[0]
    info, zone = inflate(path, verify="--noverify" not in argv)

    print("== %s" % path)
    for k in ("magic", "version", "flavour", "signed", "codec", "name"):
        if k in info:
            print("   %-10s %s" % (k, info[k]))
    print("   inflated   %d bytes" % len(zone))
    if "--raw" in argv:
        out = argv[argv.index("--raw") + 1]
        with open(out, "wb") as fh:
            fh.write(zone)
        print("   wrote      %s" % out)

    a = parse_assets(zone)
    print("   xfile.size=%d external=%d blocks=%s"
          % (a["size"], a["external"], a["blocks"]))
    print("   scriptStrings=%d  top-level assets=%d  dataOffset=0x%x"
          % (len(a["strings"]), len(a["asset_types"]), a["data_offset"]))
    for t, c in sorted(Counter(a["asset_types"]).items()):
        nm = ASSET_TYPES[t] if t < len(ASSET_TYPES) else "?%d" % t
        print("     %-20s %6d  (type %d)" % (nm, c, t))

    if "--weapons" in argv:
        w = find_weapons(zone)
        print("\n   -- weapon asset names (%d found / %d declared) --"
              % (len(w), Counter(a["asset_types"])[T_WEAPON]))
        for n in w:
            print("      %s" % n)
        at = find_attachments(zone)
        print("\n   -- attachment assets (%d found / %d declared) --"
              % (len(at), Counter(a["asset_types"])[T_ATTACHMENT]))
        for i, dsp in at:
            print("      %-16s %s" % (i, dsp))
    return 0


if __name__ == "__main__":
    sys.exit(main())
