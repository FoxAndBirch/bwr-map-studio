"""The engine host's shared ground: the DB3 image's facts, the address map both hosts use, and the request/result
files they both speak (offline engine host specification).

Two hosts run the game's OWN code from <Plutonium>/games/iw5mp.exe, outside the game:
  uchost.py  under Unicorn (every memory access can be logged: the missing-input finder);
  nhost.exe  natively, in a 32-bit process whose own image holds the game's range (the real x87 unit: the
             exact one; nhost.cpp's top comment says why the range must be the host exe's own section).
Both read the same request file and write the same result file, so their answers are compared byte for byte.

THE IMAGE (read from the PE headers, polygon 11-11): relocations stripped, DYNAMIC_BASE off, so it runs only at its
base 0x400000..0x6C46000 (104.3 MiB; .data 99.5 MiB virtual, 0x2DA00 raw, the rest zero-fill). TLS: a 36-byte
all-zero template, its index slot at 0x6C28E70, no callbacks. 377 IAT slots at 0x7E0000 (13 DLLs): none is resolved;
each is pointed at a trap that names it. No CRT start-up runs, so the two CRT maths flags it would set from CPUID
([0x6C2BDBC] SSE2 libm, [0x6C2BDC0] SSE2 _ftol2) are set to 1 by hand, as on any SSE2 machine (plan F2).

ADDRESS MAP (both hosts; the native one reserves every range before its CRT starts):
  0x00400000..0x06C46000  the game image
  0x20000000..0x20100000  SCRATCH: call inputs; the game's TLS block sits at TLS_BLOCK inside it
  0x23000000..0x23002000  IAT traps: slot i's trap at TRAP_BASE + 16 i
  0x36E00000..0x37800000  reserved for F5's DUMP arrays (Highrise dump1 spans 0x36ED46CF..0x37754DA0)
Unicorn only: its stack, its TEB and TLS vector, and the return stub (below 0x23000000, above SCRATCH).

REQUEST (little-endian): b"EHQ1", u32 ncalls, then per call:
  u32 target; u32 regs[7] (eax ecx edx ebx esi edi ebp); u16 fcw; u16 0; u32 mxcsr;
  u32 nargs; u32 args[nargs] (pushed right to left: args[0] at [esp+4] on entry);
  u32 nwrites; per write: u32 addr, u32 len, bytes   (applied before the call)
  u32 nreads;  per read:  u32 addr, u32 len          (read after the call, or after its fault)
  u32 nclears; per clear: u32 addr, u32 len          (zero-filled BEFORE the writes, and NOT supplied: a read of a
                                                       cleared byte nobody wrote since is still an unsupplied read)
  u32 nrestores; per restore: u32 addr, u32 len      (saved after the writes, put back after the reads: what the
                                                       game wrote there is undone, as navmeasure's run_around
                                                       undoes Pmove's writes into the BG region; F7(b))
  u32 flags: bit 0 FRESH  before anything else, forget every supply a request or the game made in earlier calls
                          (memory keeps its bytes; only the host's setup stays supplied): one case cannot lean on
                          another's inputs. Native: every request-supplied zero-fill page is closed again.
             bit 1 STRICT a READ of an unsupplied zero-fill byte (Unicorn) or of a closed zero-fill page (native)
                          stops the call there: status 1, kind 0, that address, the reading instruction.
             bit 2 BASE   the call's writes are persistent supplies, which a later FRESH keeps (a world: F5's dump
                          arrays, its root, the trace's per-thread buffers). Native: zero-fill pages it writes stay
                          open like the host's own.
             bit 3 LANDED (native, only with NHOST_LANDED_STOP set; docs/plans/landed-stop.md) the call belongs to a
                          walk-off row that may end 2 frames after its flight's landing; past that step it is not run
                          (status 5). Carries no clears.
Every call starts with an empty x87 stack (fninit), then loads fcw and mxcsr. Memory persists from call to call.

RESULT: b"EHR1", u32 ncalls, then per call:
  u32 status (0 returned, 1 access fault, 2 import trap, 3 other exception, 4 instruction limit, 5 not run: past
             the landed stop, every other field 0 and the reads zeros);
  u32 fault_eip, u32 fault_kind (0 read, 1 write, 8 execute), u32 fault_addr, u32 trap_slot (IAT slot va);
  u32 regs[7] after; i32 esp_delta (esp after the return minus esp before the args were pushed);
  u16 fcw, u16 fsw, u8 ftw (fxsave's abridged tag), u8 0, u16 0, u32 mxcsr, 8 x 10 bytes ST0..ST7 (fxsave);
  per read: bytes.
"""
import hashlib
import json
import os
import struct
from dataclasses import dataclass, field
from pathlib import Path

EXE = Path(os.environ.get("IW5_EXE", str(Path(os.environ.get("LOCALAPPDATA", "")) / "Plutonium" / "games" / "iw5mp.exe")))
DB3 = "db3e87dcee15a172d393a32cd79159fd07bfef8b318a1e9bf3cf5fc98734bde2"
HOST_HOME = Path(os.environ.get("BWR_ENGINE_HOST", str(Path(__file__).resolve().parent)))

IMAGE_BASE, IMAGE_END = 0x400000, 0x6C46000
TLS_INDEX_SLOT = 0x6C28E70
TLS_TEMPLATE_RAW, TLS_TEMPLATE_LEN = 0x6C2D000, 36
CRT_SSE2_LIBM, CRT_SSE2_FTOL = 0x6C2BDBC, 0x6C2BDC0
IAT_VA, IAT_BYTES = 0x7E0000, 0x618
SCRATCH, SCRATCH_LEN = 0x20000000, 0x100000
TLS_BLOCK = SCRATCH + 0xFF000          # the game's TLS block (36 bytes) in both hosts
TLS_INDEX = 8                          # the index both hosts write to TLS_INDEX_SLOT (the native host refuses if its own
                                       # modules already use index 8 or more), so the two .data images stay equal
TRAP_BASE, TRAP_LEN = 0x23000000, 0x2000
DUMP_RESERVE = (0x36E00000, 0x37800000)  # committed read+write in both hosts: a DUMP's arrays sit at their own VAs
# .data's zero-fill part (finding 1 of the stage F review, 11-11): nothing on disk stands behind it, so a read of it is
# a read of an input nobody supplied unless someone wrote the byte first. BSS_LO is the first byte past the raw data;
# the native host guards whole pages from BSS_PAGE_LO (its partial page stays readable; Unicorn tracks bytes).
BSS_LO, BSS_PAGE_LO, BSS_HI = 0x8A8000 + 0x2DA00, 0x8D6000, 0x6C2D000
def read_stored(path):
    """A file of the engine store, whether it is kept plain or zstd-compressed (nav's store build 1cb84c566, 11-12:
    captures, and later results over 16 MB, are kept as <name>.zst after a byte-equal check). A path ending in .zst
    is decompressed; otherwise the plain file if it exists, else <path>.zst decompressed."""
    from pathlib import Path as _P
    p = _P(path)
    if p.suffix != ".zst" and p.exists():
        return p.read_bytes()
    z = p if p.suffix == ".zst" else _P(str(p) + ".zst")
    from compression import zstd
    return zstd.decompress(z.read_bytes())


def stored_glob(folder, pattern):
    """The store's files matching pattern, plain or as <name>.zst, each named by its plain path (read it with
    read_stored)."""
    from pathlib import Path as _P
    f = _P(folder)
    found = {p for p in f.glob(pattern)} | {p.with_suffix("") for p in f.glob(pattern + ".zst")}
    return sorted(found)


def extra_ranges(ranges):
    """Extra fixed ranges a world needs, (lo, hi, executable), aligned outward to the 64 KB allocation granularity
    (VirtualAllocEx rounds a reservation's base down to it, found 11-11) and merged where they touch (executable if any
    part is). Give both hosts this same list: uchost.Host(extra=...) and nhost --ranges (ranges_arg)."""
    out = []
    for lo, hi, x in sorted((lo & ~0xFFFF, (hi + 0xFFFF) & ~0xFFFF, bool(x)) for lo, hi, x in ranges):
        if out and lo <= out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], hi), out[-1][2] or x)
        else:
            out.append((lo, hi, x))
    return out


def ranges_arg(ranges):
    """nhost's --ranges value for extra_ranges(ranges): lo-hi[:x],... in hex. The native host refuses a range not
    aligned to 64 KB, one that overlaps a fixed range or another, and any its launching parent could not reserve."""
    return ",".join(f"{lo:x}-{hi:x}" + (":x" if x else "") for lo, hi, x in extra_ranges(ranges))


BREAKPOINT = 0x80000003                # status 3's code when a call stops at an int3 a request wrote
FRESH, STRICT, BASE = 1, 2, 4          # the call flags
LANDED = 8                             # the landed stop's call flag (nhost, opt-in by NHOST_LANDED_STOP; landed-stop.md)

STATUS = {0: "returned", 1: "access fault", 2: "import trap", 3: "exception", 4: "instruction limit",
          5: "not run: past the landed stop"}
REGS = ("eax", "ecx", "edx", "ebx", "esi", "edi", "ebp")
FCW_WINDOWS, MXCSR_DEFAULT = 0x27F, 0x1F80


def image_bytes():
    b = EXE.read_bytes()
    got = hashlib.sha256(b).hexdigest()
    if got != DB3:
        raise SystemExit(f"REFUSED: {EXE} is sha256 {got[:12]}, not DB3 {DB3[:12]}: every address here is DB3's")
    return b


def sections(b):
    """[(name, va, vsize, raw_off, raw_size, characteristics)] from the PE header."""
    pe = struct.unpack_from("<I", b, 0x3C)[0]
    nsec, optsz = struct.unpack_from("<H", b, pe + 6)[0], struct.unpack_from("<H", b, pe + 20)[0]
    base = struct.unpack_from("<I", b, pe + 24 + 28)[0]
    assert base == IMAGE_BASE, hex(base)
    out = []
    so = pe + 24 + optsz
    for i in range(nsec):
        nm, vsz, va, rsz, rptr = struct.unpack_from("<8sIIII", b, so + 40 * i)
        ch = struct.unpack_from("<I", b, so + 40 * i + 36)[0]
        out.append((nm.rstrip(b"\0").decode(), IMAGE_BASE + va, vsz, rptr, rsz, ch))
    return out


def iat_names(b=None):
    """{slot va: 'DLL!name'} for every IAT slot, read from the import directory."""
    b = b or image_bytes()
    secs = sections(b)

    def off(va):
        for _n, v, vs, r, rs, _c in secs:
            if v <= va < v + max(vs, rs):
                return r + va - v
        raise ValueError(hex(va))
    pe = struct.unpack_from("<I", b, 0x3C)[0]
    imp_rva = struct.unpack_from("<I", b, pe + 24 + 96 + 8)[0]
    names, k = {}, 0
    while True:
        oft, _t, _f, nm, ft = struct.unpack_from("<IIIII", b, off(IMAGE_BASE + imp_rva) + 20 * k)
        if not nm:
            break
        p = off(IMAGE_BASE + nm)
        dll = b[p:b.index(b"\0", p)].decode()
        j = 0
        while True:
            e = struct.unpack_from("<I", b, off(IMAGE_BASE + (oft or ft)) + 4 * j)[0]
            if not e:
                break
            if e & 0x80000000:
                n = f"#{e & 0xFFFF}"
            else:
                q = off(IMAGE_BASE + e) + 2
                n = b[q:b.index(b"\0", q)].decode()
            names[IMAGE_BASE + ft + 4 * j] = f"{dll}!{n}"
            j += 1
        k += 1
    return names


@dataclass
class Call:
    target: int
    regs: dict = field(default_factory=dict)          # name -> u32; missing ones are 0
    args: list = field(default_factory=list)
    writes: list = field(default_factory=list)        # [(addr, bytes)]
    reads: list = field(default_factory=list)         # [(addr, len)]
    clears: list = field(default_factory=list)        # [(addr, len)]: zero-filled before the writes, not supplied
    flags: int = 0                                    # FRESH | STRICT
    fcw: int = FCW_WINDOWS
    mxcsr: int = MXCSR_DEFAULT
    label: str = ""
    restores: list = field(default_factory=list)      # [(addr, len)]: saved after the writes, put back after the reads


def encode_request(calls):
    # a launch carries about 90,000 calls but only a few distinct headers and read/clear/restore tails (11-24 count):
    # each distinct part is packed once and its bytes reused; the writes are packed per call. The same bytes.
    out = [b"EHQ1", struct.pack("<I", len(calls))]
    heads, tails = {}, {}
    for c in calls:
        regs = tuple(c.regs.get(r, 0) & 0xFFFFFFFF for r in REGS)
        args = tuple(a & 0xFFFFFFFF for a in c.args)
        hk = (c.target, regs, c.fcw, c.mxcsr, args)
        h = heads.get(hk)
        if h is None:
            h = heads[hk] = (struct.pack("<I", c.target) + struct.pack("<7I", *regs) + struct.pack("<HHI", c.fcw, 0, c.mxcsr)
                             + struct.pack("<I", len(args)) + b"".join(struct.pack("<I", a) for a in args))
        out.append(h)
        out.append(struct.pack("<I", len(c.writes)))
        for a, data in c.writes:
            out.append(struct.pack("<II", a, len(data)) + bytes(data))
        tk = (tuple(tuple(x) for x in c.reads), tuple(tuple(x) for x in c.clears), tuple(tuple(x) for x in c.restores), c.flags)
        tl = tails.get(tk)
        if tl is None:
            parts = [struct.pack("<I", len(c.reads))] + [struct.pack("<II", a, n) for a, n in c.reads]
            parts += [struct.pack("<I", len(c.clears))] + [struct.pack("<II", a, n) for a, n in c.clears]
            parts += [struct.pack("<I", len(c.restores))] + [struct.pack("<II", a, n) for a, n in c.restores]
            parts.append(struct.pack("<I", c.flags))
            tl = tails[tk] = b"".join(parts)
        out.append(tl)
    return b"".join(out)


def decode_request(b):
    assert b[:4] == b"EHQ1", b[:4]
    n = struct.unpack_from("<I", b, 4)[0]
    p, calls = 8, []
    for _ in range(n):
        target = struct.unpack_from("<I", b, p)[0]
        regs = dict(zip(REGS, struct.unpack_from("<7I", b, p + 4)))
        fcw, _z, mxcsr = struct.unpack_from("<HHI", b, p + 32)
        p += 40
        na = struct.unpack_from("<I", b, p)[0]
        args = list(struct.unpack_from(f"<{na}I", b, p + 4))
        p += 4 + 4 * na
        nw = struct.unpack_from("<I", b, p)[0]
        p += 4
        writes = []
        for _w in range(nw):
            a, ln = struct.unpack_from("<II", b, p)
            writes.append((a, b[p + 8:p + 8 + ln]))
            p += 8 + ln
        nr = struct.unpack_from("<I", b, p)[0]
        p += 4
        reads = [struct.unpack_from("<II", b, p + 8 * i) for i in range(nr)]
        p += 8 * nr
        nc = struct.unpack_from("<I", b, p)[0]
        p += 4
        clears = [struct.unpack_from("<II", b, p + 8 * i) for i in range(nc)]
        p += 8 * nc
        ns = struct.unpack_from("<I", b, p)[0]
        p += 4
        restores = [struct.unpack_from("<II", b, p + 8 * i) for i in range(ns)]
        p += 8 * ns
        flags = struct.unpack_from("<I", b, p)[0]
        p += 4
        calls.append(Call(target, regs, args, writes, reads, clears, flags, fcw, mxcsr, restores=restores))
    assert p == len(b), (p, len(b))
    return calls


@dataclass
class Result:
    status: int
    fault_eip: int
    fault_kind: int
    fault_addr: int
    trap_slot: int
    regs: dict
    esp_delta: int
    fcw: int
    fsw: int
    ftw: int
    mxcsr: int
    st: list                                          # 8 x 10-byte raw x87 registers, ST0 first
    reads: list                                       # bytes per requested read

    def st0_value(self):
        """ST0 as a Python float (from the 80-bit register), for printing only."""
        return x87_to_float(self.st[0])

    def key(self):
        """Everything compared between hosts. The fault eip and kind are kept; regs are kept whole."""
        return (self.status, self.fault_eip, self.fault_kind, self.fault_addr, self.trap_slot,
                tuple(self.regs[r] for r in REGS), self.esp_delta, self.fcw, self.fsw, self.ftw, self.mxcsr,
                tuple(self.st), tuple(self.reads))


RESULT_HEAD = struct.Struct("<5I7IiHHBBHI")


def encode_result(results):
    out = [b"EHR1", struct.pack("<I", len(results))]
    for r in results:
        out.append(RESULT_HEAD.pack(r.status, r.fault_eip, r.fault_kind, r.fault_addr, r.trap_slot,
                                    *[r.regs[x] for x in REGS], r.esp_delta, r.fcw, r.fsw, r.ftw, 0, 0, r.mxcsr))
        out.append(b"".join(bytes(s) for s in r.st))
        out.append(b"".join(bytes(x) for x in r.reads))
    return b"".join(out)


def decode_result(b, calls):
    assert b[:4] == b"EHR1", b[:4]
    n = struct.unpack_from("<I", b, 4)[0]
    assert n == len(calls), (n, len(calls))
    p, out = 8, []
    for c in calls:
        f = RESULT_HEAD.unpack_from(b, p)
        p += RESULT_HEAD.size
        st = [b[p + 10 * i:p + 10 * i + 10] for i in range(8)]
        p += 80
        reads = []
        for _a, ln in c.reads:
            reads.append(b[p:p + ln])
            p += ln
        out.append(Result(f[0], f[1], f[2], f[3], f[4], dict(zip(REGS, f[5:12])), f[12], f[13], f[14], f[15],
                          f[18], st, reads))
    assert p == len(b), (p, len(b))
    return out


def x87_to_float(raw10):
    mant, se = struct.unpack("<QH", bytes(raw10))
    sign, exp = se >> 15, se & 0x7FFF
    if exp == 0 and mant == 0:
        return -0.0 if sign else 0.0
    if exp == 0x7FFF:
        return float("nan") if mant & ((1 << 63) - 1) else (-1) ** sign * float("inf")
    return (-1) ** sign * mant * 2.0 ** (exp - 16383 - 63)


def describe(r, names=None):
    s = STATUS.get(r.status, str(r.status))
    if r.status == 1:
        s += f" at eip {r.fault_eip:#x}: {('read', 'write')[r.fault_kind] if r.fault_kind in (0, 1) else 'execute'} " \
             f"of {r.fault_addr:#x}"
    elif r.status == 2:
        s += f" at eip {r.fault_eip:#x}: slot {r.trap_slot:#x} {(names or {}).get(r.trap_slot, '?')}"
    elif r.status in (3, 4):
        s += f" at eip {r.fault_eip:#x} (code {r.fault_addr:#x})"
    return s


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, indent=1) + "\n", encoding="utf-8", newline="\n")
