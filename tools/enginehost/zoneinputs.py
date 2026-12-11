"""The two clipMap inputs a navmeasure DUMP lacks, read from the map's own zone file (engine F5; the planner's reading
of 11-11, NOTES "2026-11-11: the engine's own trace, run offline on Highrise's dump ...").

    from zoneinputs import zone_inputs
    z = zone_inputs("mp_highrise", arrays, root)   # arrays: name -> (va, bytes) of the dump; root: its 256 bytes
    z["edge_bits"]      (va, bytes)   root+0x74's array: bit triangle x 3 + edge (0x53bad0)
    z["part_borders"]   (va, bytes)   the partitions' own border records (0x53dfa0 -> 0x53d990)

    python tools/enginehost/zoneinputs.py mp_highrise DUMPDIR     # prints the checks, exit 0 when every one holds

THE ZONE. Plutonium's <map>.ff (LOCALAPPDATA/Plutonium/storage/iw5/zone), inflated by tools/iw5ff.py. The zone load
lays the clipMap's arrays in its stream in memory order, so each array the dump holds appears in it byte-exact:
  - EDGE BITS: right after the triangles array come ceil(3 x triangles / 8) bytes; the borders array follows at once
    in the zone (in memory 4-aligned, so root+0x74 + that length rounds up to root+0x7c's array).
  - BORDER BLOCK: right after the borders array come the partitions, 12 bytes each, whose first 8 bytes equal the
    dump's; a partition whose border pointer (+8) is 0xFFFFFFFF in the zone ("data follows") points live into a block
    that follows the partitions, 28 bytes for each such partition, up to the aabb array.
CHECKS (each refuses): every array used is found byte-exact exactly once; the borders array starts right after the
edge bits; root+0x74 is the triangles' end; every partition's first 8 bytes equal the dump's; the live pointers of
exactly the "data follows" partitions point into the block, the j-th of them at block + 28 j; the block is 28 bytes
per such partition and ends where aabb starts. ASSUMED (the weakest point): the zone load copies both blocks verbatim
and nothing writes them later; F5's rerun tests it.
"""
import os
import struct
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(REPO / "tools"))
import iw5ff  # noqa: E402

STORAGE = Path(os.environ.get("LOCALAPPDATA", str(Path.home() / "AppData" / "Local"))) / "Plutonium/storage/iw5"
GAME = Path(os.environ.get("IW5_GAME_DIR", str(Path.home() / "Documents" / "plutonium" / "iw5")))
ZONE_DIR = STORAGE / "zone"
BORDER = 28


def find_zone(mapname):
    """A map's main zone file: Plutonium's storage zone (the ported maps), its usermaps, then the game's zone/dlc and
    zone/english, in that order. None when no such file exists."""
    for p in (STORAGE / "zone" / f"{mapname}.ff", STORAGE / "usermaps" / mapname / f"{mapname}.ff",
              GAME / "zone" / "dlc" / f"{mapname}.ff", GAME / "zone" / "english" / f"{mapname}.ff"):
        if p.exists():
            return p
    return None


class ZoneError(Exception):
    pass


def need(ok, why):
    if not ok:
        raise ZoneError(why)


def once(zone, data, name):
    k = zone.find(data)
    need(k >= 0, f"{name}: not found in the zone")
    need(zone.find(data, k + 1) < 0, f"{name}: found more than once in the zone")
    return k


def zone_inputs(mapname, arrays, root, zone=None):
    if zone is None:
        path = find_zone(mapname)
        need(path is not None, f"{mapname}: no zone file found")
        _info, zone = iw5ff.inflate(path, verify=False)
    checks = []
    root74 = struct.unpack_from("<I", root, 0x74)[0]
    if "triangles" not in arrays or "partitions" not in arrays:
        # a map with no terrain (mp_test: no triangles, no partitions): 0x53bad0 and the border test have nothing to
        # read, so neither input exists. Empty blocks; callers write nothing for them.
        need("triangles" not in arrays and "partitions" not in arrays and struct.unpack_from("<I", root, 0x6C)[0] == 0,
             "triangles without partitions, or the reverse")
        return dict(edge_bits=(root74, b""), part_borders=(0, b""),
                    checks=["no triangles and no partitions: neither input exists on this map"])
    tri_va, tri = arrays["triangles"]
    bord_va, bord = arrays["borders"]
    part_va, part = arrays["partitions"]
    aabb_va, aabb = arrays["aabb"]
    n_tri = len(tri) // 6
    nbits = (3 * n_tri + 7) // 8
    need(root74 == tri_va + len(tri), f"root+0x74 {root74:#x} is not the triangles' end {tri_va + len(tri):#x}")
    kt = once(zone, tri, "triangles")
    edge = zone[kt + len(tri):kt + len(tri) + nbits]
    kb = once(zone, bord, "borders")
    pad = kb - (kt + len(tri) + nbits)   # the zone stream 4-aligns the borders, in its own space
    need(0 <= pad <= 3, f"the borders array is not right after the edge bits (gap {pad})")
    # In memory the borders start 2 to 5 bytes after the bits on the 53 maps (11-12): not always the next 4-byte
    # boundary. 0x53bad0 reads bit triangle x 3 + edge, below 3 x triangles, so the gap is never read; required is only
    # that the bits start at the triangles' end (above) and do not run into the borders.
    gap = bord_va - (root74 + nbits)
    need(0 <= gap <= 8, f"the borders array is {gap} bytes from the edge bits' end in memory (expected 0..8)")
    checks.append(f"edge bits: {nbits} bytes after the triangles ({n_tri} x 3 bits), {sum(bin(c).count('1') for c in edge)} "
                  f"set of {8 * nbits}; borders follow after {pad} pad bytes in the zone ({gap} in memory)")
    pz = kb + len(bord)
    zp = zone[pz:pz + len(part)]
    n_part = len(part) // 12
    need(all(zp[12 * i:12 * i + 8] == part[12 * i:12 * i + 8] for i in range(n_part)),
         "a partition's first 8 bytes differ between the zone and the dump")
    zptr = [struct.unpack_from("<I", zp, 12 * i + 8)[0] for i in range(n_part)]
    lptr = [struct.unpack_from("<I", part, 12 * i + 8)[0] for i in range(n_part)]
    follows = [i for i in range(n_part) if zptr[i] == 0xFFFFFFFF]
    ka = once(zone, aabb, "aabb")
    blk = zone[pz + len(part):ka]
    need(len(blk) == BORDER * len(follows), f"the block is {len(blk)} bytes, not {BORDER} x {len(follows)}")
    blk_va = part_va + len(part)
    need(aabb_va - blk_va - len(blk) in range(0, 16), "the block does not end where aabb starts (allowing alignment)")
    bad = [i for j, i in enumerate(follows) if lptr[i] != blk_va + BORDER * j]
    need(not bad, f"{len(bad)} 'data follows' partitions do not point at block + 28 j (first {bad[:3]})")
    inside = [i for i in range(n_part) if blk_va <= lptr[i] < blk_va + len(blk)]
    need(sorted(inside) == follows, "a partition that is not 'data follows' points into the block")
    checks.append(f"border block: {len(follows)} 'data follows' partitions of {n_part}, the j-th at block + 28 j; "
                  f"{len(blk)} bytes at {blk_va:#x}, ending {aabb_va - blk_va - len(blk)} bytes before aabb")
    return dict(edge_bits=(root74, edge), part_borders=(blk_va, blk), checks=checks)


def dump_arrays(dumpdir):
    """name -> (va, bytes) and the root, from a navmeasure DUMP folder (zip + manifest, or loose files + nmr)."""
    import json
    import zipfile
    d = Path(dumpdir)
    if (d / "dump.zip").exists():
        man = json.loads((d / "manifest.json").read_text())
        z = zipfile.ZipFile(d / "dump.zip")
        pre = next(n for n in z.namelist() if n.endswith(".root.bin"))[:-len("root.bin")]
        arrays = {a["name"]: (a["va"], z.read(f"{pre}{a['name']}.bin")) for a in man["arrays"] if a["bytes"]}
        return arrays, z.read(f"{pre}root.bin")
    sys.path.insert(0, str(REPO / "tools/plugin"))
    import navmeasure_codec as nm
    nav = d / "navmeasure" if (d / "navmeasure").exists() else d
    import ehproto as ep
    nmr = next(iter(ep.stored_glob(nav, "*-dump.*.nmr")))
    pre = nmr.name[:-len("nmr")]
    files = {p.name[len(pre):-4]: ep.read_stored(p) for p in ep.stored_glob(nav, pre + "*.bin")}
    res = nm.decode_result(ep.read_stored(nmr), None, files)
    arrays = {r["name"]: (r["va"], files[r["name"]]) for r in res["rows"] if r["bytes"]}
    return arrays, files["root"]


def main():
    mapname, dumpdir = sys.argv[1], sys.argv[2]
    arrays, root = dump_arrays(dumpdir)
    try:
        z = zone_inputs(mapname, arrays, root)
    except ZoneError as e:
        print(f"REFUSED: {e}")
        sys.exit(1)
    for c in z["checks"]:
        print(c)
    print(f"edge bits at {z['edge_bits'][0]:#x}, {len(z['edge_bits'][1])} bytes; border block at "
          f"{z['part_borders'][0]:#x}, {len(z['part_borders'][1])} bytes")


if __name__ == "__main__":
    main()
