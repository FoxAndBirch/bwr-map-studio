"""navmeasure request/result codec (NMQ1 / NMR1), format v1.

navmeasure.dll (lab servers only) reads one request file and writes one result
file. Both are binary little-endian. This module is the only definition of the
layout; the DLL's C++ structs are checked against it by the selftest's fixtures.

    python tools/plugin/navmeasure_codec.py --selftest
    python tools/plugin/navmeasure_codec.py --show FILE      # header and first rows

Request  = HEADER_Q (96 bytes) + payload.  Result = HEADER_R (256 bytes) + payload.
Counts and byte sizes are refused from the header BEFORE any row is allocated.
A result with zero rows is INVALID, never a pass.

Kinds:
  1 TRACE  one engine trace per row, through the six-operand wrapper at 0x50CF40.
  2 MOVE   the engine's own Pmove (0x424100) on a COPY of a playerState, one call
           per command; every command's state is returned.
  3 DUMP   the world clipMap arrays, each written as its own file with its sha256.
"""
import argparse
import collections
import hashlib
import math
import struct
import sys

VERSION = 1
KIND_TRACE, KIND_MOVE, KIND_DUMP, KIND_CODE, KIND_CHAIN = 1, 2, 3, 4, 5
KINDS = {KIND_TRACE: "TRACE", KIND_MOVE: "MOVE", KIND_DUMP: "DUMP", KIND_CODE: "CODE", KIND_CHAIN: "CHAIN"}
# CHAIN (navmeasure_chain.hpp): no rows. params[1] the level time the hooks go in at,
# params[2] the level time they come out at (at most CHAIN_WINDOW_CAP later), params[3] CHAIN_CAPTURE / CHAIN_ZONES
# above the entity number (a client, below 18). One result row of CHAIN_R; the records in <stem>.<port>.chain.bin.
CHAIN_CAPTURE, CHAIN_ZONES, CHAIN_NOHOOKS, CHAIN_WINDOW_CAP = 1 << 31, 1 << 25, 1 << 30, 5000
CHAIN_R = struct.Struct("<IiiiiIIIIIIIIIII32sI32s")   # entity, in/out asked, in/out at, frames, entries, steps, returns,
#               others, open, dropped, unreadable, fault, restored, bytes, file sha256, BODY count, body file sha256
# A BODY (<stem>.<port>.body.bin), one a frame callback from the hooks' frame to the end frame, in both arms: level time,
# 1 when read, the client pointer, then the client's first 0x500 bytes.
CHAIN_BODY_HEAD = 0x500
CHAIN_BODY = struct.Struct("<iII")
# CODE: rows (va, size); compares the live image against the disk file (navmeasure_core.hpp kCode*).
CODE_ROW_CAP, CODE_LEN_CAP, CODE_OUT_CAP = 64, 16 * 1024 * 1024, 32 * 1024 * 1024
CODE_Q = struct.Struct("<II")
CODE_RH = struct.Struct("<IIIII")            # type, va, length, a, b (type 0: compared, runs; type 1: flags, 0)
# MOVE switches in params[3] above its template-client byte (navmeasure_core.hpp).
FLAG_CAPTURE, FLAG_PINNED, FLAG_PMOVE_BLOCK = 1 << 31, 1 << 30, 1 << 29
FLAG_CHANGED_MAP, FLAG_DATA_DUMP, FLAG_PIN_BGS = 1 << 28, 1 << 27, 1 << 26
FLAG_ZONE_DUMP = 1 << 25   # with capture: <stem>.zones.bin, each zone once per process (dump_zones)
FLAG_WAIT_MAP = 1 << 24    # a request for a map not loaded waits for it (one job, several maps), not refused
FLAG_MASK, CLIENT_MASK = 0xFF000000, 0xFF
# TRACE switches in params[3] (navmeasure_core.hpp kTraceEnts, kTraceZones)
TRACE_ENTS = 1 << 31    # at the start of every frame the rows run in: the ENTS snapshot to <stem>.ents.bin
TRACE_ZONES = 1 << 25   # with ents: <stem>.zones.bin at the request's start (each zone once per process)
PMOVE_SIZE, PS_COPY = 0x138, 0x3800
CHANGED_MAP = PS_COPY // 8
TEMPLATE_HEAD = struct.Struct("<4sHHiIIiIIIIIIIIi4x32s")   # NMT1 (navmeasure_core.hpp encode_template)
assert CODE_Q.size == 8 and CODE_RH.size == 20 and TEMPLATE_HEAD.size == 96

ROW_CAP = 1_048_576             # rows per request
PAYLOAD_CAP = 256 * 1024 * 1024  # bytes per request or result payload
CMD_CAP = 2000                  # commands per MOVE row (100 s at 50 ms)
CMD_TOTAL_CAP = 4_000_000       # commands per MOVE request
OVERRIDE_CAP = 16               # playerState overrides per MOVE row
OVERRIDE_LEN_CAP = 64
RAW_WINDOW_CAP = 0x3800         # playerState bytes copied out per MOVE step (full copy)

# ---- headers ---------------------------------------------------------------
# magic, version, kind, rows, payload_bytes, param0..3, map, payload_sha256
HEADER_Q = struct.Struct("<4sHHII4I32s32s")
# param use:  TRACE  p0 = frame budget in microseconds (0 = DLL default)
#             MOVE   p0 = frame budget, p1 = raw window offset, p2 = raw window
#                    length (0 = none), p3 = template client number
#             DUMP   p0 = array mask (bit i = DUMP_ARRAYS[i]; 0 = all)
# magic, version, kind, status, reason, rows_in, rows_out, payload_bytes,
# frames, wall_ms, server_ms, max_frame_us, budget_us, map,
# request_sha256, payload_sha256, dll_sha256, engine_sha256, digest_index, digest_raw,
# level_time_start, level_time_end, pid, port,
# template_client, template_weapon (ps+0x23c u32, unconfirmed weapon index), template_gravity,
# template_speed (ps+0x58/+0x5c AS COPIED),
# handler_swaps, handler_restores (kept for a handler swap; v1 swaps nothing, both 0),
# template_perks0 (ps+0x4ec) and template_perks1 (ps+0x4f0) AS COPIED (0 unless MOVE): bit 0
# of the second is fast mantle (Mantle_Start 0x417345 sets mantle flag 0x40 on it), reserved
HEADER_R = struct.Struct("<4sHHHHIIIIIIII32s32s32s32s32s32s32siiIIiIiiIIII4x")
assert HEADER_Q.size == 96 and HEADER_R.size == 320

STATUS = {0: "COMPLETE", 1: "REFUSED", 2: "CANCELLED"}
# Why a request was refused or cancelled. The DLL also writes one log line.
REASON = {0: "none", 1: "bad-header", 2: "over-cap", 3: "payload-sha", 4: "bad-row",
          5: "map-mismatch", 6: "guard-mismatch", 7: "map-change", 8: "no-template",
          9: "exception", 10: "io", 11: "handler-restore"}

ENGINE_SHA = "db3e87dcee15a172d393a32cd79159fd07bfef8b318a1e9bf3cf5fc98734bde2"
BODY_MASK = 0x810011            # the trace adapter's geometry mask
PLAYER_MASK = 0x2810011         # Pmove's mask for a live player (0x4f939d)
ENTITYNUM_NONE = 0x7FF

# ---- TRACE -----------------------------------------------------------------
# row_id, mask, pass_entity, op(0), start, end, mins, maxs
TRACE_Q = struct.Struct("<IIiI3f3f3f3f")
# row_id, status(0 ok, 1 exception), raw44, fraction, end, normal,
# surface_flags, contents, hit_type, hit_id, allsolid, startsolid, walkable
TRACE_R = struct.Struct("<II44sf3f3fIIiHBBB3x")
assert TRACE_Q.size == 64 and TRACE_R.size == 100
TRACE_LIMITS = dict(extent=256.0, coord=1_000_000.0, travel=4096.0)

# ---- MOVE ------------------------------------------------------------------
# row_id, n_commands, n_overrides, origin, velocity, view_angles(deg),
# pm_flags, stance_bits (written to ps+0xf8 under mask 0xc), ground_entity,
# perks_set, perks_clear: applied to the copy's ps+0x4f0 as (word & ~clear) | set; 0, 0 = the
# template's own perks (older DLL builds without perk overrides refuse nonzero here)
# stance_bits bit 31, ROW_ORIGIN_RELATIVE: the origin is an offset from the LIVE template client's
# origin at its part's start; the bit never reaches ps (older DLL builds without it refuse the row)
ROW_ORIGIN_RELATIVE = 0x80000000
MOVE_Q = struct.Struct("<IHH3f3f3fIIiII")
OVERRIDE_Q = struct.Struct("<HH")         # ps offset, length; then bytes padded to 4
CMD_Q = struct.Struct("<HbbI3f")          # msec, forward, right, buttons, view_angles(deg)
# row_id, status, n_steps, raw_len
MOVE_RH = struct.Struct("<IIHH")
# MOVE row status 2: the row was stopped early on purpose by n2replay --landed-stop, 2 frames
# after its flight's landing; fewer steps than commands, no fault. Decoded as status 0 with landed_stop=True.
MOVE_LANDED_STOP = 2
# command_time(ps+0), origin(ps+0x1c), velocity(ps+0x28), view_angles(ps+0x158),
# pm_flags(ps+0xc), pm_type(ps+4), pm_time(ps+8), stance_bits(ps+0xf8),
# mantle_flags(ps+0x238), ground_entity(ps+0x6c), ladder_normal(ps+0x70),
# n_events (new events in the ring at ps+0xfc/+0x100/+0x110 during this command;
# above 4 means the ring wrapped), num_touch(pm+0x60), events[4], parms[4]
# (the newest min(n_events, 4), oldest first). Pmove only WRITES events into
# that ring; they are delivered after it returns (0x41c380, called from 0x4f7ec8
# and 0x4f9ecf), so a copy's events reach nobody.
MOVE_STEP = struct.Struct("<i3f3f3fIiiIIi3fHH4H4I")
assert MOVE_Q.size == 64 and CMD_Q.size == 20 and MOVE_RH.size == 12 and MOVE_STEP.size == 104
BUTTON_JUMP = 0x400                        # NOTES "The mantle check": cmd.buttons & 0x400

# ---- DUMP ------------------------------------------------------------------
# name, va, count, stride, bytes, sha256 of the file
DUMP_R = struct.Struct("<24sIIII32s")
assert DUMP_R.size == 72
# The clipMap root is at 0x01C91780 (reference collision_snapshot.py). These are
# its arrays, in this order. Two digests cover the first ten arrays' bytes
# concatenated in this order:
#   digest_raw    the bytes exactly as read;
#   digest_index  the same with every pointer field replaced by the index of
#                 its target in the target array (0xFFFFFFFF outside it), so
#                 it does not move with heap addresses.
# name: (where, count, pointer, stride). R = the root 0x01C91780, A = the map's
# MapEnts at [R+0x98], B = a second MapEnts at [0x01C91880] (0x53b650 turns to it
# for trigger indexes past A's count; absent when 0), "u16"/"u32" = the count's
# width. The strides are the engine's own, read where noted.
DUMP_SPEC = {
    "planes":          ("R", ("u32", 0x08), 0x0C, 20),   # plane type byte at +0x10 (0x53e641)
    "sides":           ("R", ("u32", 0x18), 0x1C, 8),
    "brushes":         ("R", ("u16", 0x38), 0x3C, 36),
    "brush_bounds":    ("R", ("u16", 0x38), 0x40, 24),
    "brush_contents":  ("R", ("u16", 0x38), 0x44, 4),
    "vertices":        ("R", ("u32", 0x64), 0x68, 12),
    "triangles":       ("R", ("u32", 0x6C), 0x70, 6),
    "partitions":      ("R", ("u32", 0x80), 0x84, 12),
    "aabb":            ("R", ("u32", 0x88), 0x8C, 32),
    "cmodels":         ("R", ("u32", 0x90), 0x94, 72),
    "brush_edges":     ("R", ("u32", 0x20), 0x24, 1),
    "borders":         ("R", ("u32", 0x78), 0x7C, 28),
    "nodes":           ("R", ("u32", 0x54), 0x58, 8),    # plane ptr +0, children s16 +4/+6 (0x53e630)
    "leafs":           ("R", ("u32", 0x5C), 0x60, 40),   # bounds +0xc/+0x18, leafbrush node +0x24 (0x53e9ba)
    "leafbrush_nodes": ("R", ("u32", 0x28), 0x2C, 20),   # x20 (0x5eb45c, 0x53ea44)
    "leafbrushes":     ("R", ("u32", 0x30), 0x34, 2),
    "materials":       ("R", ("u32", 0x10), 0x14, 12),   # contents +8 (0x53e26e)
    "entity_string":   ("A", ("u32", 0x08), 0x04, 1),
    "trigger_models":  ("A", ("u32", 0x0C), 0x10, 8),    # contents, u16 hullCount +4, firstHull +6 (0x53b670)
    "trigger_hulls":   ("A", ("u32", 0x14), 0x18, 32),   # bounds, contents +0x18, u16 slabCount +0x1c, firstSlab +0x1e (0x543300)
    "trigger_slabs":   ("A", ("u32", 0x1C), 0x20, 20),   # x20 off triggers+0x14 (0x543379)
    "trigger2_models": ("B", ("u32", 0x0C), 0x10, 8),
    "trigger2_hulls":  ("B", ("u32", 0x14), 0x18, 32),
    "trigger2_slabs":  ("B", ("u32", 0x1C), 0x20, 20),
    "root_trigger_models": ("R", ("u32", 0xA4), 0xA8, 8),  # a third set in the root (0x543456); 0 on Highrise
    "root_trigger_hulls":  ("R", ("u32", 0xAC), 0xB0, 32),
    "root_trigger_slabs":  ("R", ("u32", 0xB4), 0xB8, 20),
    "root":            ("R", None, None, 256),
    # T = derived, after the others: the inline models' leaf brush lists, which lie past the
    # world's numLeafBrushes. From the end of leafbrushes to the largest ptr + 2 x count over
    # every leaf-brush node with a list (s16 count at +2 > 0, pointer at +8). Concatenated after
    # leafbrushes it is one array: a list pointer's index is (ptr - leafbrushes.va) / 2.
    "leafbrushes_tail": ("T", None, None, 2),
}
DUMP_ARRAYS = tuple(DUMP_SPEC)
DIGEST_ARRAYS = DUMP_ARRAYS[:10]
# array -> [(byte offset of a u32 pointer inside each record, target array)],
# every pointer field in the digested arrays, verified against clipMap root spans:
# side -> plane, brush+4 -> sides, brush+8 -> brush_edges, partition+8 -> borders.
# Null entries hold 0 and normalize to 0xFFFFFFFF.
POINTER_FIELDS = {"sides": [(0, "planes")], "brushes": [(4, "sides"), (8, "brush_edges")],
                  "partitions": [(8, "borders")], "nodes": [(0, "planes")]}


def need(ok, why):
    if not ok:
        raise ValueError(why)


def sha(data):
    return hashlib.sha256(data).digest()


def _map(name):
    need(type(name) is str and 1 <= len(name) <= 31 and name.isascii() and
         all(c.isalnum() or c == "_" for c in name), "map token")
    return name.encode().ljust(32, b"\0")


def _unmap(raw):
    name, _, rest = raw.partition(b"\0")
    need(not rest.strip(b"\0"), "map field has bytes after its NUL")
    return name.decode("ascii")


def _f32(x):
    need(type(x) in (int, float) and math.isfinite(x), "finite number")
    y = struct.unpack("<f", struct.pack("<f", x))[0]
    need(math.isfinite(y), "finite F32")
    return y


def _vec(v):
    need(type(v) in (list, tuple) and len(v) == 3, "XYZ")
    return [_f32(x) for x in v]


# ---- request ---------------------------------------------------------------
def trace_row(row_id, start, end, mins=(-15, -15, 0), maxs=(15, 15, 70),
              mask=BODY_MASK, pass_entity=ENTITYNUM_NONE):
    return dict(row_id=row_id, start=_vec(start), end=_vec(end), mins=_vec(mins),
                maxs=_vec(maxs), mask=mask, pass_entity=pass_entity)


def _check_trace(r):
    lim = TRACE_LIMITS
    need(type(r["row_id"]) is int and 0 <= r["row_id"] <= 0xFFFFFFFF, "u32 row id")
    need(type(r["mask"]) is int and 0 < r["mask"] <= 0xFFFFFFFF, "nonzero u32 mask")
    need(type(r["pass_entity"]) is int and 0 <= r["pass_entity"] <= ENTITYNUM_NONE, "pass entity 0..2047")
    for i in range(3):
        lo, hi = r["mins"][i], r["maxs"][i]
        need(lo <= hi and abs(lo) <= lim["extent"] and abs(hi) <= lim["extent"], "hull within 256")
        need(abs(r["start"][i]) <= lim["coord"] and abs(r["end"][i]) <= lim["coord"], "coordinate within 1e6")
        need(abs(r["end"][i] - r["start"][i]) <= lim["travel"], "travel within 4096 per axis")


PERK_FAST_MANTLE = 0x1            # ps+0x4f0 bit 0 (NOTES "The mantle check"); automantle is 0x400


def move_row(row_id, origin, velocity, view, commands, pm_flags=0, stance_bits=0,
             ground_entity=ENTITYNUM_NONE, overrides=(), perks_set=0, perks_clear=0):
    """commands: (msec, forward, right, buttons, view) tuples. overrides: (ps_offset, bytes).
    perks_set / perks_clear: bits of ps+0x4f0 to force on / off (0, 0 = as the template)."""
    return dict(row_id=row_id, origin=_vec(origin), velocity=_vec(velocity), view=_vec(view),
                pm_flags=pm_flags, stance_bits=stance_bits, ground_entity=ground_entity,
                perks_set=perks_set, perks_clear=perks_clear,
                overrides=[(o, bytes(b)) for o, b in overrides],
                commands=[(m, f, r, b, _vec(v)) for m, f, r, b, v in commands])


def _check_move(r):
    need(type(r["row_id"]) is int and 0 <= r["row_id"] <= 0xFFFFFFFF, "u32 row id")
    need(1 <= len(r["commands"]) <= CMD_CAP, "1..2000 commands")
    need(len(r["overrides"]) <= OVERRIDE_CAP, "at most 16 overrides")
    need(r["stance_bits"] & ~(0xC | ROW_ORIGIN_RELATIVE) == 0, "stance bits are 4 and 8, and the row flag bit 31, only")
    need(all(type(r[k]) is int and 0 <= r[k] <= 0xFFFFFFFF for k in ("perks_set", "perks_clear")), "u32 perk masks")
    for off, b in r["overrides"]:
        need(0 <= off <= 0xFFFF and 1 <= len(b) <= OVERRIDE_LEN_CAP, "override offset/length")
    for msec, fwd, right, buttons, view in r["commands"]:
        need(1 <= msec <= 200, "msec 1..200 (the engine's clamp, 0x423adc)")
        need(-128 <= fwd <= 127 and -128 <= right <= 127, "signed byte moves")
        need(0 <= buttons <= 0xFFFFFFFF, "u32 buttons")


def _row_bytes(kind, r):
    if kind == KIND_TRACE:
        _check_trace(r)
        return TRACE_Q.pack(r["row_id"], r["mask"], r["pass_entity"], 0,
                            *r["start"], *r["end"], *r["mins"], *r["maxs"])
    _check_move(r)
    out = [MOVE_Q.pack(r["row_id"], len(r["commands"]), len(r["overrides"]), *r["origin"],
                       *r["velocity"], *r["view"], r["pm_flags"], r["stance_bits"], r["ground_entity"],
                       r["perks_set"], r["perks_clear"])]
    for off, b in r["overrides"]:
        out.append(OVERRIDE_Q.pack(off, len(b)) + b + b"\0" * (-len(b) % 4))
    for msec, fwd, right, buttons, view in r["commands"]:
        out.append(CMD_Q.pack(msec, fwd, right, buttons, *view))
    return b"".join(out)


def trace_flags_ok(params):
    """navmeasure_core.hpp trace_flags_ok: p2 zero, no unknown bit in p3, the zones file only with the snapshot; p1 (the
    level time in ms the request waits for, below 2^31) only with the snapshot."""
    p3 = params[3]
    return (params[2] == 0 and 0 <= params[1] < 1 << 31 and not (params[1] and not p3 & TRACE_ENTS)
            and not p3 & ~(TRACE_ENTS | TRACE_ZONES) and not (p3 & TRACE_ZONES and not p3 & TRACE_ENTS))


def trace_params(budget_us=0, ents=False, zones=False, not_before_ms=0):
    """A TRACE request's four params: the frame budget, the level time it waits for (with the snapshot only), the switches."""
    p = (budget_us, not_before_ms, 0, (TRACE_ENTS if ents else 0) | (TRACE_ZONES if zones else 0))
    need(trace_flags_ok(p), "TRACE switches: the zones file and a level-time wait only with the ENTS snapshot")
    return p


def chain_params_ok(params):
    p0, p1, p2, p3 = params
    return (0 < p1 < 0x80000000 and p1 < p2 <= p1 + CHAIN_WINDOW_CAP
            and not p3 & ~(CHAIN_CAPTURE | CHAIN_ZONES | CHAIN_NOHOOKS | CLIENT_MASK)
            and (p3 & CLIENT_MASK) < 18 and (not p3 & CHAIN_ZONES or p3 & CHAIN_CAPTURE))


def chain_request(map_name, entity, t_in, t_out, capture=True, zones=False, hooks=True, budget_us=0):
    """One CHAIN row: the hooks go in for `entity` at the first frame at or after level time t_in, out at t_out.
    hooks=False: the twin arm (the same job and BODYs, no hook installed)."""
    p3 = entity | (CHAIN_CAPTURE if capture else 0) | (CHAIN_ZONES if zones else 0) | (0 if hooks else CHAIN_NOHOOKS)
    return encode_request(KIND_CHAIN, map_name, (), (budget_us, t_in, t_out, p3))


def move_flags_ok(p3):
    """navmeasure_core.hpp move_flags_ok: no unknown bits; capture and pinned not both; a data or zone dump only with
    a capture; a BG pin only with pinned."""
    f = p3 & FLAG_MASK
    return (not p3 & ~(FLAG_MASK | CLIENT_MASK) and not (f & FLAG_CAPTURE and f & FLAG_PINNED)
            and not (f & FLAG_DATA_DUMP and not f & FLAG_CAPTURE) and not (f & FLAG_ZONE_DUMP and not f & FLAG_CAPTURE)
            and not (f & FLAG_PIN_BGS and not f & FLAG_PINNED))


def move_params(client=0, budget_us=0, raw_off=0, raw_len=0, capture=False, pinned=False, pmove_block=False,
                changed_map=False, data_dump=False, pin_bgs=False, zone_dump=False, wait_map=False):
    """A MOVE request's four params, its switches in params[3] above the template client."""
    flags = ((FLAG_CAPTURE if capture else 0) | (FLAG_PINNED if pinned else 0) | (FLAG_PMOVE_BLOCK if pmove_block else 0)
             | (FLAG_CHANGED_MAP if changed_map else 0) | (FLAG_DATA_DUMP if data_dump else 0) | (FLAG_PIN_BGS if pin_bgs else 0)
             | (FLAG_ZONE_DUMP if zone_dump else 0) | (FLAG_WAIT_MAP if wait_map else 0))
    need(0 <= client <= CLIENT_MASK, "template client 0..255")
    p3 = flags | client
    need(move_flags_ok(p3), "MOVE switches: capture xor pinned; a data or zone dump needs capture; BG pin needs pinned")
    return (budget_us, raw_off, raw_len, p3)


def encode_request(kind, map_name, rows=(), params=(0, 0, 0, 0)):
    need(kind in KINDS, "kind")
    rows = list(rows)
    need(len(params) == 4 and all(type(p) is int and 0 <= p <= 0xFFFFFFFF for p in params), "four u32 params")
    if kind in (KIND_DUMP, KIND_CHAIN):
        need(not rows, "a DUMP or CHAIN request has no rows")
    else:
        need(1 <= len(rows) <= ROW_CAP, "1..1,048,576 rows")
    if kind == KIND_CHAIN:
        need(chain_params_ok(params), "CHAIN params: 0 < in < out <= in + 5000, switches and an entity below 18")
    if kind == KIND_TRACE:
        need(trace_flags_ok(params), "TRACE switches in params[3]; params[1] and [2] are 0")
    if kind == KIND_MOVE:
        need(params[2] <= RAW_WINDOW_CAP, "raw window within the 0x3800-byte copy")
        need(params[1] + params[2] <= PS_COPY, "raw window inside the copy")
        need(sum(len(r["commands"]) for r in rows) <= CMD_TOTAL_CAP, "commands within 4e6")
        need(move_flags_ok(params[3]), "MOVE switches in params[3]")
    if kind == KIND_CODE:
        need(len(rows) <= CODE_ROW_CAP, "1..64 CODE ranges")
        for va, size in rows:
            need(type(va) is int and type(size) is int and 1 <= size <= CODE_LEN_CAP and 0 <= va and va + size <= 1 << 32,
                 "CODE range: 1..16 MiB inside 32 bits")
        payload = b"".join(CODE_Q.pack(va, size) for va, size in rows)
        return HEADER_Q.pack(b"NMQ1", VERSION, kind, len(rows), len(payload), *params, _map(map_name), sha(payload)) + payload
    payload = b"".join(_row_bytes(kind, r) for r in rows)
    need(len(payload) <= PAYLOAD_CAP, "payload within 256 MiB")
    return HEADER_Q.pack(b"NMQ1", VERSION, kind, len(rows), len(payload), *params,
                         _map(map_name), sha(payload)) + payload


class Reader:
    def __init__(self, data, pos=0):
        self.data, self.pos = data, pos

    def take(self, n):
        need(0 <= n <= len(self.data) - self.pos, "truncated")
        out = self.data[self.pos:self.pos + n]
        self.pos += n
        return out

    def unpack(self, s):
        return s.unpack(self.take(s.size))


def decode_request(data):
    need(len(data) >= HEADER_Q.size, "shorter than a header")
    (magic, ver, kind, nrows, nbytes, p0, p1, p2, p3, mp, psha) = HEADER_Q.unpack_from(data)
    need(magic == b"NMQ1", "magic")
    need(ver == VERSION, "version")
    need(kind in KINDS, "kind")
    # caps from the header alone, before anything is allocated
    need(nrows <= ROW_CAP and nbytes <= PAYLOAD_CAP, "over cap")
    need(len(data) == HEADER_Q.size + nbytes, "payload length differs from the header")
    payload = data[HEADER_Q.size:]
    need(sha(payload) == psha, "payload sha256")
    rd, rows = Reader(payload), []
    if kind == KIND_DUMP:
        need(nrows == 0 and nbytes == 0, "a DUMP request has no rows")
    elif kind == KIND_CHAIN:
        need(nrows == 0 and nbytes == 0, "a CHAIN request has no rows")
        need(chain_params_ok((p0, p1, p2, p3)), "CHAIN params")
    elif kind == KIND_CODE:
        need(1 <= nrows <= CODE_ROW_CAP and nbytes == nrows * CODE_Q.size, "CODE payload is 1..64 rows x 8")
        for _ in range(nrows):
            va, size = rd.unpack(CODE_Q)
            need(1 <= size <= CODE_LEN_CAP and va + size <= 1 << 32, "CODE range")
            rows.append((va, size))
    elif kind == KIND_TRACE:
        need(nrows >= 1 and nbytes == nrows * TRACE_Q.size, "TRACE payload is rows x 64")
        for _ in range(nrows):
            rid, mask, pas, op, *f = rd.unpack(TRACE_Q)
            need(op == 0, "trace op 0")
            r = dict(row_id=rid, mask=mask, pass_entity=pas, start=f[0:3], end=f[3:6],
                     mins=f[6:9], maxs=f[9:12])
            need(all(math.isfinite(x) for x in f), "finite operands")
            _check_trace(r)
            rows.append(r)
    else:
        need(nrows >= 1 and p2 <= RAW_WINDOW_CAP, "MOVE rows and raw window")
        need(move_flags_ok(p3), "MOVE switches in params[3]")
        total = 0
        for _ in range(nrows):
            rid, ncmd, nover, *f, pmf, stance, ground, pset, pclear = rd.unpack(MOVE_Q)
            total += ncmd
            need(1 <= ncmd <= CMD_CAP and nover <= OVERRIDE_CAP and total <= CMD_TOTAL_CAP, "MOVE counts")
            over = []
            for _ in range(nover):
                off, n = rd.unpack(OVERRIDE_Q)
                need(1 <= n <= OVERRIDE_LEN_CAP, "override length")
                b = rd.take(n + (-n % 4))
                need(not b[n:].strip(b"\0"), "override padding")
                over.append((off, b[:n]))
            cmds = []
            for _ in range(ncmd):
                m, fw, rt, bt, *v = rd.unpack(CMD_Q)
                cmds.append((m, fw, rt, bt, v))
            r = dict(row_id=rid, origin=f[0:3], velocity=f[3:6], view=f[6:9], pm_flags=pmf,
                     stance_bits=stance, ground_entity=ground, overrides=over, commands=cmds,
                     perks_set=pset, perks_clear=pclear)
            need(all(math.isfinite(x) for x in f) and all(math.isfinite(x) for c in cmds for x in c[4]),
                 "finite operands")
            _check_move(r)
            rows.append(r)
        need(rd.pos == len(payload), "bytes after the last MOVE row")
    return dict(kind=kind, map=_unmap(mp), params=(p0, p1, p2, p3), rows=rows,
                request_sha=sha(data), payload_sha=psha)


# ---- result ----------------------------------------------------------------
def decode_raw44(raw):
    """The 44 bytes as B's iw5_trace_adapter.hpp decode() reads them."""
    need(len(raw) == 44, "raw44")
    frac, nx, ny, nz, sflags, contents = struct.unpack_from("<f3fII", raw, 0)
    hit_type, = struct.unpack_from("<i", raw, 0x1C)
    hit_id, = struct.unpack_from("<H", raw, 0x20)
    return dict(fraction=frac, normal=[nx, ny, nz], surface_flags=sflags, contents=contents,
                hit_type=hit_type, hit_id=hit_id, allsolid=raw[0x28], startsolid=raw[0x29],
                walkable=raw[0x2A])


def trace_end(start, end, frac):
    """start + (end - start) * fraction, each step rounded to F32 as the DLL computes it."""
    f = lambda x: struct.unpack("<f", struct.pack("<f", x))[0]
    return [f(s + f(f(e - s) * frac)) for s, e in zip(start, end)]


def _decode_trace_rows(rd, n, req_rows):
    rows = []
    for i in range(n):
        rid, status, raw, frac, *rest = rd.unpack(TRACE_R)
        end, normal = list(rest[0:3]), list(rest[3:6])
        sflags, contents, htype, hid, alls, starts, walk = rest[6:]
        row = dict(row_id=rid, status=status, raw44=raw, fraction=frac, end=end, normal=normal,
                   surface_flags=sflags, contents=contents, hit_type=htype, hit_id=hid,
                   allsolid=alls, startsolid=starts, walkable=walk)
        need(status in (0, 1), "trace row status")
        if status == 0:
            d = decode_raw44(raw)
            # The DLL's decoded fields must equal a decode of its own raw bytes.
            for k, v in d.items():
                same = (struct.pack("<3f", *v) == struct.pack("<3f", *row[k])) if k == "normal" else (
                    struct.pack("<f", v) == struct.pack("<f", row[k]) if k == "fraction" else v == row[k])
                need(same, "decoded field differs from its raw44: " + k)
            need(0.0 <= frac <= 1.0 and alls <= 1 and starts <= 1 and walk <= 1, "trace value domains")
            if req_rows is not None:
                q = req_rows[i]
                need(q["row_id"] == rid, "result row order differs from the request")
                need(struct.pack("<3f", *trace_end(q["start"], q["end"], frac)) == struct.pack("<3f", *end),
                     "end is not start + (end - start) * fraction")
        rows.append(row)
    return rows


def _decode_move_rows(rd, n, raw_len, req_rows, pmove_block=False, changed_map=False):
    """pmove_block: each step carries the 0x138-byte pmove_t after its raw window (its first dword is the copy's
    address, so it differs between runs by design); changed_map: each row ends with a 0x700-byte map, bit i set when
    copy byte i differs between the row's start and its end (navmeasure.cpp kFlagPmoveBlock, kFlagChangedMap)."""
    rows = []
    for i in range(n):
        rid, status, nsteps, rlen = rd.unpack(MOVE_RH)
        need(status in (0, 1, MOVE_LANDED_STOP) and rlen == raw_len, "MOVE row status / raw window")
        if req_rows is not None:
            need(req_rows[i]["row_id"] == rid, "result row order differs from the request")
            need(status != 0 or nsteps == len(req_rows[i]["commands"]), "a step per command")
            need(status != MOVE_LANDED_STOP or 0 < nsteps < len(req_rows[i]["commands"]), "a landed stop ends early")
        steps = []
        for _ in range(nsteps):
            v = rd.unpack(MOVE_STEP)
            steps.append(dict(command_time=v[0], origin=list(v[1:4]), velocity=list(v[4:7]),
                              view=list(v[7:10]), pm_flags=v[10], pm_type=v[11], pm_time=v[12],
                              stance_bits=v[13], mantle_flags=v[14], ground_entity=v[15],
                              ladder_normal=list(v[16:19]), n_events=v[19], num_touch=v[20],
                              events=list(v[21:21 + min(v[19], 4)]), parms=list(v[25:25 + min(v[19], 4)]),
                              raw=rd.take(rlen)))
            if pmove_block:
                steps[-1]["pmove"] = rd.take(PMOVE_SIZE)
        row = dict(row_id=rid, status=status, steps=steps)
        if status == MOVE_LANDED_STOP:              # a whole flight, ended on purpose: no fault to the readers (status 0)
            row.update(status=0, landed_stop=True)
        if changed_map:
            m = rd.take(CHANGED_MAP)
            row["changed"] = [i for i in range(PS_COPY) if m[i >> 3] >> (i & 7) & 1]
        rows.append(row)
    return rows


# ---- the ENTS file: navmeasure.cpp take_ents / write_ents. One record per frame a
# TRACE request's rows ran in, taken before that frame's first row: S1 the sector block, S2 the entity links, S3
# g_entities. Pair a row with its frame's record by ents_for_row.
ENTS_H = struct.Struct("<4sIIII32s")    # "NME1", version, pid, port, records, the request's sha256 (52 B)
ENTS_RH = struct.Struct("<IIiIIIIII")   # frame, first row, level time, [0x2108208], unreadable chunks, S1, S2, S3, S5 sizes
ENTS_VERSION = 2                        # version 2 adds S5 (client bodies)
ENTS_SECTORS, ENTS_SECTORS_SIZE = 0x1C918B0, 24604
ENTS_LINKS, ENTS_LINKS_SIZE = 0x20FC1EC, 49176
ENTS_GENT_PTR, ENTS_GENT_FIXED, ENTS_GENT_SIZE = 0x2108208, 0x1A66E28, 2048 * 0x274
# S5 (navmeasure_core.hpp kEntsClients...): for entity n < 18, {u32 the client pointer the S3 copy holds at +0x158,
# that client's first 0x500 bytes}; the playerState is at client +0. Every client SLOT's entity carries its pointer,
# connected or not, so an unused slot has a non-null pointer with an empty playerState; a zero pointer has a zero head.
# Pick active bodies by their state, never by the pointer alone.
ENTS_CLIENTS, ENTS_CLIENT_PTR, ENTS_PS_HEAD = 18, 0x158, 0x500
ENTS_CLIENTS_SIZE = ENTS_CLIENTS * (4 + ENTS_PS_HEAD)
ENTS_RECORD_CAP = 16


def decode_ents(data, request=None):
    """request: the request file's bytes, which the file must name."""
    need(len(data) >= ENTS_H.size + 32, "shorter than an ENTS file")
    need(sha(data[:-32]) == data[-32:], "ENTS sha256")
    magic, ver, pid, port, n, rsha = ENTS_H.unpack_from(data)
    need(magic == b"NME1" and ver == ENTS_VERSION, "ENTS magic/version")
    need(1 <= n <= ENTS_RECORD_CAP, "ENTS records 1..16")
    if request is not None:
        need(rsha == sha(request), "the ENTS file names another request")
    at, end, recs = ENTS_H.size, len(data) - 32, []
    sizes = (ENTS_SECTORS_SIZE, ENTS_LINKS_SIZE, ENTS_GENT_SIZE, ENTS_CLIENTS_SIZE)
    for _ in range(n):
        need(end - at >= ENTS_RH.size, "an ENTS record header")
        frame, first, lt, gent, bad, s1, s2, s3, s5 = ENTS_RH.unpack_from(data, at)
        at += ENTS_RH.size
        need((s1, s2, s3, s5) == sizes, "ENTS part sizes")
        need(end - at >= s1 + s2 + s3 + s5, "an ENTS record's parts")
        g = data[at + s1 + s2:at + s1 + s2 + s3]
        rec = dict(frame=frame, first_row=first, level_time=lt, gent_ptr=gent, unreadable_chunks=bad,
                   sectors=data[at:at + s1], links=data[at + s1:at + s1 + s2], gentities=g, clients=[])
        c_at = at + s1 + s2 + s3
        for k in range(ENTS_CLIENTS):
            ptr, = struct.unpack_from("<I", data, c_at)
            head = data[c_at + 4:c_at + 4 + ENTS_PS_HEAD]
            need(ptr == struct.unpack_from("<I", g, k * 0x274 + ENTS_CLIENT_PTR)[0], "an ENTS body's pointer is not its entity's +0x158")
            need(ptr or not any(head), "an ENTS body with no client and a head")
            rec["clients"].append(dict(ptr=ptr, head=head))
            c_at += 4 + ENTS_PS_HEAD
        at += s1 + s2 + s3 + s5
        if recs:
            need(frame > recs[-1]["frame"] and first > recs[-1]["first_row"], "ENTS records in frame and row order")
        else:
            need(first == 0, "the first ENTS record is taken before row 0")
        recs.append(rec)
    need(at == end, "bytes after the last ENTS record")
    return dict(pid=pid, port=port, request_sha=rsha.hex(), records=recs)


def encode_ents(records, pid=1, port=27100, request=b""):
    """What write_ents writes (fixtures and the selftest). records: dicts as decode_ents gives them; a record with no
    "clients" takes each body's pointer from its gentities and a zero head."""
    out = [ENTS_H.pack(b"NME1", ENTS_VERSION, pid, port, len(records), sha(request))]
    for r in records:
        cl = r.get("clients") or [dict(ptr=struct.unpack_from("<I", r["gentities"], k * 0x274 + ENTS_CLIENT_PTR)[0],
                                       head=bytes(ENTS_PS_HEAD)) for k in range(ENTS_CLIENTS)]
        s5 = b"".join(struct.pack("<I", c["ptr"]) + c["head"] for c in cl)
        out.append(ENTS_RH.pack(r["frame"], r["first_row"], r["level_time"], r["gent_ptr"], r["unreadable_chunks"],
                                len(r["sectors"]), len(r["links"]), len(r["gentities"]), len(s5)))
        out += [r["sectors"], r["links"], r["gentities"], s5]
    body = b"".join(out)
    return body + sha(body)


def ents_body(rec, n):
    """Entity n's body as its live playerState had it in that frame, or None when entity n's pointer is 0 (an unused
    client slot still has one, with an empty state: check the origin or pm_type). stance as
    getstance (0x51b8e0) reads pm_flags: bit 1 prone, bit 2 crouch; frozen is pm_flags 0x800 (freezecontrols, after
    ClientEndFrame); view_height_target is +0x164 (60/40/11 by stance, an int: 0x41f4d0 writes 0x3c/0x28/0xb)."""
    c = rec["clients"][n]
    if not c["ptr"]:
        return None
    h = c["head"]
    flags, = struct.unpack_from("<I", h, 0xC)
    return dict(ptr=c["ptr"], pm_type=struct.unpack_from("<i", h, 0x4)[0], pm_flags=flags,
                stance="prone" if flags & 1 else "crouch" if flags & 2 else "stand", frozen=bool(flags & 0x800),
                origin=list(struct.unpack_from("<3f", h, 0x1C)), velocity=list(struct.unpack_from("<3f", h, 0x28)),
                ground_entity=struct.unpack_from("<i", h, 0x6C)[0], stance_word=struct.unpack_from("<I", h, 0xF8)[0],
                view_height_target=struct.unpack_from("<i", h, 0x164)[0])


# ------------------------------------------------------------------ chain records (navmeasure_chain.hpp)
# A head of CHAIN_HEAD, then its regions, each {u32 va, u32 size, bytes}. FRAME on a piece's entry when level time
# changed; STEP at 0x4f93f7 (region 0: the 104-byte MOVE step record, va 0); RETURN at 0x4f9741; OPEN when the named
# entity's last piece left by another exit.
CHAIN_HEAD = struct.Struct("<IIIiiIIIIII")   # type, frame, piece, level time, cmd time, entity, client, extra, regions, unreadable, body
CHAIN_TYPES = {1: "frame", 2: "step", 3: "return", 4: "open"}
assert CHAIN_HEAD.size == 44


def decode_chain(result, data):
    """A CHAIN result (decode_result's) and its records file, checked against each other: the file's size and sha256
    are the row's, every record names the row's entity, and the counts agree. Returns the records."""
    need(result["kind"] == "CHAIN" and len(result["rows"]) == 1, "a CHAIN result with its row")
    row = result["rows"][0]
    need(len(data) == row["bytes"] and sha(data).hex() == row["sha256"], "the records file differs from its result row")
    recs = decode_chain_records(data)
    want = 0x01A66E28 + row["entity"] * 0x274
    need(all(r["ent"] == want for r in recs), "a record names another entity")
    # the order the hooks write in: frames never go back; a FRAME (piece 0) opens its frame; pieces never go back in a
    # frame; a piece has at most one STEP and one RETURN, the RETURN after the STEP (a piece that returned before Pmove
    # has a RETURN alone); an OPEN closes the piece before it
    last, stepped, returned = (0, 0), set(), set()
    for r in recs:
        key = (r["frame"], r["piece"])
        need(key >= last or (r["type"] == "open" and r["frame"] == last[0]), f"a {r['type']} record out of order at {key} after {last}")
        if r["type"] == "frame":
            need(r["piece"] == 0 and r["frame"] > last[0], f"a FRAME that does not open frame {r['frame']}")
        elif r["type"] == "step":
            need(key not in stepped and key not in returned, f"a second STEP, or a STEP after its RETURN, at {key}")
            stepped.add(key)
        elif r["type"] == "return":
            need(key not in returned, f"a second RETURN at {key}")
            returned.add(key)
        last = max(last, key)
    kinds = collections.Counter(r["type"] for r in recs)
    need((kinds["step"], kinds["return"], kinds["open"]) == (row["steps"], row["returns"], row["open"]) or row["dropped"] or row["fault"],
         "the records' counts differ from the row's")
    return recs


def decode_chain_bodies(result, data):
    """A CHAIN result's BODY file, checked against its row (count and sha256): [{level, read, client, head}] in order."""
    need(result["kind"] == "CHAIN" and len(result["rows"]) == 1, "a CHAIN result with its row")
    row = result["rows"][0]
    size = CHAIN_BODY.size + CHAIN_BODY_HEAD
    need(len(data) == row["bodies"] * size and sha(data).hex() == row["body_sha256"], "the BODY file differs from its result row")
    out = []
    for k in range(row["bodies"]):
        lt, ok, client = CHAIN_BODY.unpack_from(data, k * size)
        out.append(dict(level=lt, read=bool(ok), client=client, head=bytes(data[k * size + CHAIN_BODY.size:(k + 1) * size])))
    return out


def decode_chain_records(data):
    """Every record, in order. Refuses a cut head or body, an unknown type, and regions that do not fill the body."""
    out, at, b = [], 0, bytes(data)
    while at < len(b):
        if at + CHAIN_HEAD.size > len(b):
            raise ValueError(f"chain: a cut head at byte {at}")
        typ, frame, piece, lt, cmd_time, ent, client, extra, nreg, bad, body = CHAIN_HEAD.unpack_from(b, at)
        if typ not in CHAIN_TYPES:
            raise ValueError(f"chain: unknown record type {typ} at byte {at}")
        at += CHAIN_HEAD.size
        end = at + body
        if end > len(b):
            raise ValueError(f"chain: a cut body at byte {at}")
        regions = []
        for _ in range(nreg):
            if at + 8 > end:
                raise ValueError(f"chain: a cut region head at byte {at}")
            va, size = struct.unpack_from("<II", b, at)
            at += 8
            if at + size > end:
                raise ValueError(f"chain: region 0x{va:08x} of {size} runs past its record")
            regions.append((va, b[at:at + size]))
            at += size
        if at != end:
            raise ValueError(f"chain: {end - at} bytes of a record's body left over")
        rec = dict(type=CHAIN_TYPES[typ], frame=frame, piece=piece, level=lt, cmd_time=cmd_time, ent=ent, client=client,
                   extra=extra, unreadable=bad, regions=regions)
        if rec["type"] == "step":
            if not regions or regions[0][0] != 0 or len(regions[0][1]) != MOVE_STEP.size:
                raise ValueError("chain: a step record without its 104-byte MOVE step first")
            rec["step"] = MOVE_STEP.unpack(regions[0][1])
        out.append(rec)
    return out


def ents_for_row(ents, row_index):
    """The record taken in the frame row_index (the request's row order) ran in."""
    recs = ents["records"]
    k = max(i for i, r in enumerate(recs) if r["first_row"] <= row_index)
    return recs[k]


# The playerState offsets each decoded MOVE step field is written from (navmeasure_core.hpp ps::, put_step): the
# fields and the raw window are copied from the same client copy, so where the window covers a field they must agree.
STEP_FIELDS = (("command_time", 0x0, "<i"), ("pm_type", 0x4, "<i"), ("pm_time", 0x8, "<i"), ("pm_flags", 0xC, "<I"),
               ("origin", 0x1C, "<3f"), ("velocity", 0x28, "<3f"), ("ground_entity", 0x6C, "<i"),
               ("ladder_normal", 0x70, "<3f"), ("stance_bits", 0xF8, "<I"), ("view", 0x158, "<3f"),
               ("mantle_flags", 0x238, "<I"))


def step_window_mismatches(step, raw_off=0):
    """The names of a decoded MOVE step's fields that differ from its raw window's bytes at their playerState offset
    (raw_off: the request's window offset, params[1]); only fields the window wholly covers are compared, as bytes, so
    -0.0 and NaN compare exactly. [] when they all agree: the window is the client copy from raw_off, aligned."""
    w, out = step["raw"], []
    for name, off, fmt in STEP_FIELDS:
        size = struct.calcsize(fmt)
        if raw_off <= off and off + size <= raw_off + len(w):
            v = step[name]
            mine = struct.pack(fmt, *v) if isinstance(v, list) else struct.pack(fmt, v)
            if mine != w[off - raw_off:off - raw_off + size]:
                out.append(name)
    return out


def _decode_code_rows(rd, n):
    """CODE rows: per range a summary (type 0: va, size, bytes compared, runs) followed by its runs (type 1: va,
    length, flags bit 0 live unreadable / bit 1 no disk byte, then the live and the disk bytes)."""
    rows, left = [], n
    while left:
        typ, va, ln, a, b = rd.unpack(CODE_RH)
        left -= 1
        need(typ == 0, "a CODE range's summary row first")
        rng = dict(va=va, size=ln, compared=a, runs=[])
        need(b <= left, "CODE runs within the rows")
        for _ in range(b):
            t1, rva, rlen, flags, z = rd.unpack(CODE_RH)
            need(t1 == 1 and z == 0 and va <= rva and rva + rlen <= va + ln and flags <= 3, "CODE run row")
            rng["runs"].append(dict(va=rva, length=rlen, flags=flags, live=rd.take(rlen), disk=rd.take(rlen)))
            left -= 1
        rows.append(rng)
    return rows


def decode_result(data, request=None, files=None):
    """request: the request file's bytes. files: {name: bytes} for a DUMP's array files."""
    need(len(data) >= HEADER_R.size, "shorter than a header")
    h = HEADER_R.unpack_from(data)
    (magic, ver, kind, status, reason, rows_in, rows_out, nbytes, frames, wall_ms, server_ms,
     max_frame_us, budget_us, mp, req_sha, psha, dll_sha, eng_sha, dig_index, dig_raw, t0, t1, pid, port,
     t_client, t_weapon, t_gravity, t_speed, swaps, restores, t_perks0, t_perks1) = h
    # kind 0 only on a refusal of a request whose header could not be read
    need(magic == b"NMR1" and ver == VERSION and (kind in KINDS or (kind == 0 and status == 1)), "magic/version/kind")
    need(rows_out <= ROW_CAP and nbytes <= PAYLOAD_CAP, "over cap")
    need(len(data) == HEADER_R.size + nbytes, "payload length differs from the header")
    payload = data[HEADER_R.size:]
    need(sha(payload) == psha, "payload sha256")
    out = dict(kind=KINDS.get(kind, "NONE"), status=STATUS.get(status, status), reason=REASON.get(reason, reason),
               rows_in=rows_in, rows_out=rows_out, frames=frames, wall_ms=wall_ms, server_ms=server_ms,
               max_frame_us=max_frame_us, budget_us=budget_us, map=_unmap(mp),
               request_sha=req_sha.hex(), dll_sha=dll_sha.hex(), engine_sha=eng_sha.hex(),
               digest_index=dig_index.hex(), digest_raw=dig_raw.hex(), level_time=(t0, t1), pid=pid,
               port=port, template=dict(client=t_client, weapon=t_weapon, gravity=t_gravity, speed=t_speed,
                                        perks0=t_perks0, perks1=t_perks1),
               handler_swaps=swaps, handler_restores=restores)
    need(eng_sha.hex() == ENGINE_SHA, "engine sha is not DB3")
    req = None
    if request is not None:
        req = decode_request(request)
        need(req["request_sha"] == req_sha, "result names a different request")
        need(req["kind"] == kind and req["map"] == out["map"], "result kind/map differ from the request")
        need(status != 0 or kind in (KIND_DUMP, KIND_CODE, KIND_CHAIN) or rows_in == rows_out == len(req["rows"]), "rows in/out")
    rd = Reader(payload)
    if kind == KIND_TRACE:
        need(nbytes == rows_out * TRACE_R.size, "TRACE payload is rows x 100")
        out["rows"] = _decode_trace_rows(rd, rows_out, req and req["rows"])
    elif kind == KIND_MOVE:
        raw_len = req["params"][2] if req else None
        if raw_len is None:   # without the request, take the first row's window
            raw_len = MOVE_RH.unpack_from(payload)[3] if payload else 0
        p3 = req["params"][3] if req else 0   # without the request, a result with switches does not decode
        out["rows"] = _decode_move_rows(rd, rows_out, raw_len, req and req["rows"],
                                        pmove_block=bool(p3 & FLAG_PMOVE_BLOCK), changed_map=bool(p3 & FLAG_CHANGED_MAP))
    elif kind == KIND_CHAIN:
        need(rows_out <= 1 and nbytes == rows_out * CHAIN_R.size, "CHAIN payload is at most one row of 132")
        rows = []
        for _ in range(rows_out):
            (ent, t_in, t_out, at_in, at_out, frames_, entries, steps, rets, others, opens, dropped, bad, fault, restored,
             nb, fsha, nbody, bsha) = rd.unpack(CHAIN_R)
            rows.append(dict(entity=ent, asked=(t_in, t_out), at=(at_in, at_out), frames=frames_, entries=entries, steps=steps,
                             returns=rets, others=others, open=opens, dropped=dropped, unreadable=bad, fault=bool(fault),
                             restored=bool(restored), bytes=nb, sha256=fsha.hex(), bodies=nbody, body_sha256=bsha.hex()))
            if req is not None:
                need((ent, t_in, t_out) == (req["params"][3] & CLIENT_MASK, req["params"][1], req["params"][2]),
                     "CHAIN row differs from its request")
        out["rows"] = rows
    elif kind == KIND_CODE:
        out["rows"] = _decode_code_rows(rd, rows_out)
        if req is not None and status == 0:
            need([(r["va"], r["size"]) for r in out["rows"]] == list(req["rows"]), "CODE ranges differ from the request")
    else:
        rows = []
        for _ in range(rows_out):
            name, va, count, stride, nb, fsha = rd.unpack(DUMP_R)
            name = _unmap(name.ljust(32, b"\0")[:32]) if name.strip(b"\0") else ""
            need(name in DUMP_ARRAYS, "unknown dump array " + name)
            need(nb == count * stride, "dump bytes = count x stride")
            if files is not None:
                need(name in files and len(files[name]) == nb and sha(files[name]) == fsha,
                     "dump file differs from its manifest: " + name)
            rows.append(dict(name=name, va=va, count=count, stride=stride, bytes=nb, sha256=fsha.hex()))
        out["rows"] = rows
        have = {r["name"]: r for r in rows}
        if files is not None and all(n in have for n in DIGEST_ARRAYS):
            need(digest_raw(files) == dig_raw, "digest_raw differs from the arrays")
            need(digest_index(files, {n: r["va"] for n, r in have.items()}, have) == dig_index,
                 "digest_index differs from the arrays")
    need(rd.pos == len(payload), "bytes after the last row")
    if kind == KIND_MOVE:
        need(swaps == restores, "handler swaps differ from restores")
    # Zero rows is INVALID, never a pass; so is a MOVE whose swaps and restores differ.
    out["valid"] = status == 0 and rows_out > 0 and swaps == restores
    return out


def digest_raw(files):
    return sha(b"".join(files[n] for n in DIGEST_ARRAYS))


def index_form(name, data, vas, strides):
    """The array with each pointer field replaced by its target's index."""
    fields = POINTER_FIELDS.get(name)
    if not fields:
        return data
    stride = strides[name]
    for _, target in fields:
        need(target in vas, "index form needs the target array in the manifest: " + target)
    out = bytearray(data)
    for rec in range(len(data) // stride):
        for off, target in fields:
            p, = struct.unpack_from("<I", data, rec * stride + off)
            base, tstride, tcount = vas[target], strides[target], strides[target + "#count"]
            i = (p - base) // tstride if p >= base and (p - base) % tstride == 0 else -1
            struct.pack_into("<I", out, rec * stride + off, i if 0 <= i < tcount else 0xFFFFFFFF)
    return bytes(out)


def digest_index(files, vas, manifest):
    strides = {n: r["stride"] for n, r in manifest.items()}
    strides.update({n + "#count": r["count"] for n, r in manifest.items()})
    return sha(b"".join(index_form(n, files[n], vas, strides) for n in DIGEST_ARRAYS))


def encode_result(kind, map_name, request, payload, rows_out, status=0, reason=0, dll_sha=b"\x11" * 32,
                  digests=(b"\x22" * 32, b"\x33" * 32), engine_sha=bytes.fromhex(ENGINE_SHA), frames=1,
                  wall_ms=1, server_ms=50, max_frame_us=100, budget_us=20000, level_time=(1000, 1050), pid=1,
                  port=27100, template=(-1, 0, 0, 0), handler=(0, 0), perks=(0, 0), rows_in=None):
    """What the DLL writes. Used for fixtures and the selftest. rows_in: the request's row count when the caller already
    holds it (n2replay); omitted, the request is decoded to count them, as before."""
    if rows_in is None:
        req = decode_request(request) if request else None
        rows_in = len(req["rows"]) if req else 0
    return HEADER_R.pack(b"NMR1", VERSION, kind, status, reason, rows_in, rows_out, len(payload), frames,
                         wall_ms, server_ms, max_frame_us, budget_us, _map(map_name),
                         sha(request) if request else b"\0" * 32, sha(payload), dll_sha, engine_sha,
                         digests[0], digests[1], level_time[0], level_time[1], pid, port,
                         *template, *handler, *perks) + payload


def trace_result_row(q, raw):
    d = decode_raw44(raw)
    end = trace_end(q["start"], q["end"], d["fraction"])
    return TRACE_R.pack(q["row_id"], 0, raw, d["fraction"], *end, *d["normal"], d["surface_flags"],
                        d["contents"], d["hit_type"], d["hit_id"], d["allsolid"], d["startsolid"],
                        d["walkable"])


# ---- selftest --------------------------------------------------------------
def _raw44(frac=0.25, normal=(0, 0, 1), sflags=0x10, contents=1, hit_type=1, hit_id=0x7FE,
           allsolid=0, startsolid=0, walkable=1):
    b = bytearray(44)
    struct.pack_into("<f3fII", b, 0, frac, *normal, sflags, contents)
    struct.pack_into("<i", b, 0x1C, hit_type)
    struct.pack_into("<H", b, 0x20, hit_id)
    b[0x28], b[0x29], b[0x2A] = allsolid, startsolid, walkable
    return bytes(b)


def _refuses(why, fn):
    try:
        fn()
    except ValueError as e:
        return str(e)
    raise AssertionError("not refused: " + why)


def encode_template(client, t0, ps, cmd, oldcmd, ent58, bgs=b"", bgs_va=0x01BA0EA0, client_ptr=0, ent_ptr=0,
                    pid=0, port=0, level_time=0, request_sha=b"\0" * 32):
    """NMT1, as navmeasure_core.hpp encode_template writes it (for tests, and for a placed template)."""
    need(len(ps) == PS_COPY and len(cmd) == 44 and len(oldcmd) == 44 and len(ent58) == 8 and len(bgs) <= 0x100000,
         "template blob sizes")
    head = TEMPLATE_HEAD.pack(b"NMT1", 1, 0, client, client_ptr, ent_ptr, t0, len(ps), len(cmd), len(oldcmd), len(ent58),
                              bgs_va, len(bgs), pid, port, level_time, request_sha)
    body = head + bytes(ps) + bytes(cmd) + bytes(oldcmd) + bytes(ent58) + bytes(bgs)
    return body + hashlib.sha256(body).digest()


def decode_template(data):
    """A <stem>.tpl a capture wrote (navmeasure_core.hpp decode_template's rules)."""
    need(len(data) >= TEMPLATE_HEAD.size + 32, "template shorter than its header")
    (magic, ver, _pad, client, cptr, eptr, t0, nps, ncmd, nold, nent, bgs_va, nbgs, pid, port, lt,
     rsha) = TEMPLATE_HEAD.unpack_from(data)
    need(magic == b"NMT1" and ver == 1, "template magic/version")
    need(nps == PS_COPY and ncmd == 44 and nold == 44 and nent == 8 and nbgs <= 0x100000, "template sizes")
    need(len(data) == TEMPLATE_HEAD.size + nps + ncmd + nold + nent + nbgs + 32, "template length")
    need(hashlib.sha256(data[:-32]).digest() == data[-32:], "template sha256")
    at = TEMPLATE_HEAD.size
    out = dict(client=client, client_ptr=cptr, ent_ptr=eptr, t0=t0, bgs_va=bgs_va, pid=pid, port=port, level_time=lt,
               request_sha=rsha.hex(), sha256=sha(data))
    for k, n_ in (("ps", nps), ("cmd", ncmd), ("oldcmd", nold), ("ent58", nent), ("bgs", nbgs)):
        out[k] = data[at:at + n_]; at += n_
    return out


def decode_env(text):
    """<stem>.<port>.env.txt: one "key value" a line; repeated keys (capture, data_dump, weapons) are lists."""
    out = {}
    for line in text.splitlines():
        if not line.strip():
            continue
        k, _, v = line.partition(" ")
        if k in out:
            out[k] = out[k] if isinstance(out[k], list) else [out[k]]
            out[k].append(v)
        else:
            out[k] = v
    return out


WEAPON_BLOCK = 0x1000
WEAPON_R = struct.Struct("<IIII")   # weapon, table (0x8dfd88 definitions / 0x8df9c0 variants), pointer, read


def decode_weapons(data):
    """<stem>.weap.bin: per weapon and table, the pointer and 0x1000 bytes at it (zeros where unreadable)."""
    rec = WEAPON_R.size + WEAPON_BLOCK
    need(len(data) % rec == 0, "weapon file is whole records")
    out = []
    for at in range(0, len(data), rec):
        w, table, ptr, ok = WEAPON_R.unpack_from(data, at)
        out.append(dict(weapon=w, table=table, pointer=ptr, read=bool(ok), bytes=data[at + WEAPON_R.size:at + rec]))
    return out


ZONE_H = struct.Struct("<4sIIIiI32s")      # "NMZ1", version, pid, port, level time, records, the request's sha256
ZONE_RH = struct.Struct("<IIIIII48s")      # kind, id, va, size, aux, aux2, name
ZONE_KINDS = {1: "zone_block", 2: "heap_pool", 3: "mantle_tree", 4: "zone_ref", 5: "plugin_tls"}
PLUGIN_TLS_SIZE = 520   # optional plugin TLS block: 8 bytes header, then g_carry, 64 x {u32 key, i32 rem}
ZONE_RECORD_CAP, ZONE_FILE_CAP = 256 << 20, 1 << 30
# a zone reference (kind 4): version 1 is 96 bytes (the file sha256, its name); version 2 is 128
# bytes, adding the sha256 of the zone's LIVE bytes at that capture at +96
ZONE_REF_SIZE = {1: 96, 2: 128}
ZONE_VERSIONS = (1, 2)


def decode_zones(data):
    """<stem>.zones.bin (navmeasure.cpp dump_zones): every loaded zone's block 3 (kind 1: id = the
    slot, aux = the block), every asset pool outside the image (kind 2: id = the type, aux = N, aux2 = the stride, size
    = 4 + N x stride), the mantle's animation trees (kind 3: id = 0/1, aux = the count, size = 4 + 8 x count), and, for
    a zone an earlier file of the same process holds (kind 4, zone_ref: aux2 = the zone's size), that file's name and
    sha256 (and from version 2 the sha256 of the zone's live bytes at this capture, live_sha256). Each record's
    bytes are zeros where a 64 KiB chunk was unreadable; 'unreadable' counts those chunks (for a version 2 reference:
    the chunks unreadable while its live bytes were hashed)."""
    need(len(data) >= ZONE_H.size, "zones file shorter than its header")
    magic, version, pid, port, level_time, nrec, req_sha = ZONE_H.unpack_from(data)
    need(magic == b"NMZ1" and version in ZONE_VERSIONS, "zones file magic / version")
    at, recs, total = ZONE_H.size, [], 0
    for _ in range(nrec):
        need(at + ZONE_RH.size <= len(data), "zones record header")
        kind, rid, va, size, aux, aux2, name = ZONE_RH.unpack_from(data, at)
        at += ZONE_RH.size
        need(kind in ZONE_KINDS and 1 <= size <= ZONE_RECORD_CAP and va + max(size, aux2 if kind == 4 else 0) <= 1 << 32,
             "zones record kind / size")
        total += size
        need(total <= ZONE_FILE_CAP and at + size + 4 <= len(data), "zones record bytes")
        if kind == 2:
            need(aux2 > 0 and size == 4 + aux * aux2, "a pool record is 4 + N x stride")
        if kind == 3:
            need(size == 4 + 8 * aux, "a tree record is 4 + 8 x count")
        if kind == 4:
            need(size == ZONE_REF_SIZE[version] and aux2 > 0,
                 f"a zone reference is {ZONE_REF_SIZE[version]} bytes (version {version}) and names the zone's size")
        if kind == 5:
            need(size == PLUGIN_TLS_SIZE, "a plugin_tls record is the plugin's 520-byte TLS block")
        body = data[at:at + size]
        at += size
        bad = struct.unpack_from("<I", data, at)[0]
        at += 4
        rec = dict(kind=ZONE_KINDS[kind], id=rid, va=va, size=size, aux=aux, aux2=aux2,
                   name=name.split(bytes(1))[0].decode("latin-1"), unreadable=bad, bytes=body)
        if kind == 4:
            rec["ref_sha256"] = body[:32].hex()
            rec["ref_file"] = body[32:96].split(bytes(1))[0].decode("latin-1")
            rec["live_sha256"] = body[96:128].hex() if version >= 2 else None
        recs.append(rec)
    need(at == len(data), "zones file has bytes past its last record")
    return dict(version=version, pid=pid, port=port, level_time=level_time, request_sha=req_sha.hex(), records=recs)


def encode_zones(records, pid=1, port=27100, level_time=0, request_sha=bytes(32), version=1):
    """The inverse of decode_zones, for selftests: records as decode_zones returns them."""
    kinds = {v: k for k, v in ZONE_KINDS.items()}
    out = [ZONE_H.pack(b"NMZ1", version, pid, port, level_time, len(records), request_sha)]
    for r in records:
        out.append(ZONE_RH.pack(kinds[r["kind"]], r["id"], r["va"], len(r["bytes"]), r["aux"], r["aux2"],
                                r["name"].encode("latin-1")[:47]))
        out.append(r["bytes"] + struct.pack("<I", r.get("unreadable", 0)))
    return b"".join(out)


def zone_ref_check(ref, held):
    """Zone drift check: compare a version 2 reference against the zone record it names (kind 1, the
    same name, base and size, from the referenced file). (ok, why): ok when the reference's live sha256 equals the
    sha256 of the held bytes, and neither read had an unreadable chunk. A replay refuses a row that is not ok, by the
    zone's name. A version 1 reference carries no live hash: (False, why), never assumed equal."""
    if ref.get("kind") != "zone_ref" or held.get("kind") != "zone_block":
        return False, "not a zone reference and its zone record"
    if (ref["name"], ref["va"], ref["aux2"]) != (held["name"], held["va"], held["size"]):
        return False, f"the reference names {ref['name']}@{ref['va']:08x}+{ref['aux2']}, the record is {held['name']}@{held['va']:08x}+{held['size']}"
    if not ref.get("live_sha256"):
        return False, f"zone {ref['name']}: a version 1 reference, no live hash"
    if ref["unreadable"] or held["unreadable"]:
        return False, f"zone {ref['name']}: unreadable chunks (live {ref['unreadable']}, held {held['unreadable']})"
    have = hashlib.sha256(held["bytes"]).hexdigest()
    if have != ref["live_sha256"]:
        return False, f"zone {ref['name']} drifted: live {ref['live_sha256']}, {ref['ref_file']} holds {have}"
    return True, ""


def code_ranges_default(exe):
    """Default CODE ranges from the disk iw5mp.exe's PE header: all of .text, .rdata less the import address table
    (the loader fills it), and the handler tables 0x8a8de8..0x8a8e48 inside .data."""
    pe = struct.unpack_from("<I", exe, 0x3C)[0]
    need(exe[pe:pe + 4] == b"PE\0\0", "a PE file")
    nsec, opt = struct.unpack_from("<H", exe, pe + 6)[0], struct.unpack_from("<H", exe, pe + 20)[0]
    base = struct.unpack_from("<I", exe, pe + 24 + 28)[0]
    iat_rva, iat_size = struct.unpack_from("<II", exe, pe + 24 + 96 + 12 * 8)
    secs = {}
    for i in range(nsec):
        s = pe + 24 + opt + 40 * i
        name = exe[s:s + 8].rstrip(b"\0").decode("latin-1")
        vsize, va = struct.unpack_from("<II", exe, s + 8)
        secs[name] = (base + va, vsize)
    text, rdata = secs[".text"], secs[".rdata"]
    rows = []
    for va in range(text[0], text[0] + text[1], CODE_LEN_CAP):
        rows.append((va, min(CODE_LEN_CAP, text[0] + text[1] - va)))
    iat = (base + iat_rva, iat_size)
    need(rdata[0] <= iat[0] and iat[0] + iat[1] <= rdata[0] + rdata[1], "the import address table lies in .rdata")
    if iat[0] > rdata[0]:
        rows.append((rdata[0], iat[0] - rdata[0]))
    rows.append((iat[0] + iat[1], rdata[0] + rdata[1] - iat[0] - iat[1]))
    rows.append((0x008A8DE8, 0x60))
    return rows


def selftest():
    n = 0
    # A known-good TRACE request round-trips and its result decodes as VALID.
    rows = [trace_row(i, (-467.85791015625, 6848.0, 2763.740966796875 + i),
                      (-467.85791015625, 6848.0, 2697.740966796875 + i)) for i in range(3)]
    req = encode_request(KIND_TRACE, "mp_highrise", rows)
    d = decode_request(req)
    assert d["kind"] == KIND_TRACE and d["map"] == "mp_highrise" and len(d["rows"]) == 3
    assert d["rows"][1]["start"][2] == _f32(2764.740966796875); n += 1
    payload = b"".join(trace_result_row(q, _raw44(frac=0.08509)) for q in d["rows"])
    res = encode_result(KIND_TRACE, "mp_highrise", req, payload, 3)
    out = decode_result(res, req)
    assert out["valid"] and len(out["rows"]) == 3 and out["rows"][0]["walkable"] == 1; n += 1
    # Zero rows is INVALID, and a status other than COMPLETE is never valid.
    assert not decode_result(encode_result(KIND_TRACE, "mp_highrise", None, b"", 0))["valid"]; n += 1
    assert not decode_result(encode_result(KIND_TRACE, "mp_highrise", req, payload, 3, status=2))["valid"]; n += 1
    # Refusals: each must fire, and the good input above must not.
    bad = bytearray(req); bad[HEADER_Q.size + 20] ^= 1
    _refuses("payload sha", lambda: decode_request(bytes(bad))); n += 1
    over = bytearray(req); struct.pack_into("<I", over, 8, ROW_CAP + 1)
    assert "over cap" in _refuses("row cap from the header", lambda: decode_request(bytes(over))); n += 1
    big = bytearray(req); struct.pack_into("<I", big, 12, PAYLOAD_CAP + 1)
    assert "over cap" in _refuses("byte cap from the header", lambda: decode_request(bytes(big))); n += 1
    _refuses("travel", lambda: encode_request(KIND_TRACE, "mp_highrise",
                                              [trace_row(0, (0, 0, 0), (0, 0, -5000))])); n += 1
    _refuses("hull", lambda: encode_request(KIND_TRACE, "mp_highrise",
                                            [trace_row(0, (0, 0, 0), (0, 0, 1), mins=(-300, 0, 0))])); n += 1
    _refuses("nan", lambda: trace_row(0, (math.nan, 0, 0), (0, 0, 1))); n += 1
    _refuses("map", lambda: encode_request(KIND_TRACE, "mp high", rows)); n += 1
    _refuses("other request", lambda: decode_result(res, encode_request(KIND_TRACE, "mp_highrise", rows[:2]))); n += 1
    # A DLL whose decoded fields disagree with its own raw44 is caught.
    p2 = bytearray(payload); struct.pack_into("<I", p2, 4 + 4 + 44 + 4 + 12 + 12, 0x99)
    assert "surface_flags" in _refuses("decode drift", lambda: decode_result(
        encode_result(KIND_TRACE, "mp_highrise", req, bytes(p2), 3), req)); n += 1
    # A wrong end point is caught.
    p3 = bytearray(payload); struct.pack_into("<f", p3, 4 + 4 + 44 + 4 + 8, 1.0)
    assert "end is not" in _refuses("end", lambda: decode_result(
        encode_result(KIND_TRACE, "mp_highrise", req, bytes(p3), 3), req)); n += 1
    # MOVE: a 50 ms jump held for ten commands round-trips, with an override.
    cmds = [(50, 0, 0, BUTTON_JUMP, (0.0, 180.0, 0.0))] * 10
    mreq = encode_request(KIND_MOVE, "mp_highrise",
                          [move_row(7, (-2799.9, 7200.1, 3155.7), (0, 0, 0), (0, 180, 0), cmds,
                                    overrides=[(0x58, struct.pack("<i", 800))])], params=(0, 0, 16, 3))
    md = decode_request(mreq)
    preq = encode_request(KIND_MOVE, "mp_highrise", [move_row(1, (0, 0, 0), (0, 0, 0), (0, 0, 0), cmds[:1],
                                                         perks_set=PERK_FAST_MANTLE, perks_clear=0x400)])
    pr = decode_request(preq)["rows"][0]
    assert (pr["perks_set"], pr["perks_clear"]) == (1, 0x400); n += 1
    ph = decode_result(encode_result(KIND_MOVE, "mp_highrise", None, b"", 0, perks=(0x10, 0x401)))
    assert ph["template"]["perks0"] == 0x10 and ph["template"]["perks1"] == 0x401; n += 1
    assert md["rows"][0]["overrides"] == [(0x58, struct.pack("<i", 800))] and len(md["rows"][0]["commands"]) == 10; n += 1
    step = MOVE_STEP.pack(1050, 1.0, 2.0, 3.0, 0, 0, 250, 0, 180, 0, 0x400, 0, 0, 0, 8, ENTITYNUM_NONE,
                          0, 0, 0, 1, 0, 14, 0, 0, 0, 39, 0, 0, 0)
    mp = MOVE_RH.pack(7, 0, 10, 16) + (step + b"\xab" * 16) * 10
    mo = decode_result(encode_result(KIND_MOVE, "mp_highrise", mreq, mp, 1), mreq)
    assert mo["valid"] and mo["rows"][0]["steps"][0]["events"] == [14] and mo["rows"][0]["steps"][0]["parms"] == [39] and mo["rows"][0]["steps"][9]["raw"] == b"\xab" * 16; n += 1
    _refuses("msec", lambda: move_row(0, (0, 0, 0), (0, 0, 0), (0, 0, 0), [(201, 0, 0, 0, (0, 0, 0))]) and
             encode_request(KIND_MOVE, "mp_highrise", [move_row(0, (0, 0, 0), (0, 0, 0), (0, 0, 0),
                                                               [(201, 0, 0, 0, (0, 0, 0))])])); n += 1
    short = MOVE_RH.pack(7, 0, 9, 16) + (step + b"\xab" * 16) * 9
    assert "a step per command" in _refuses("steps", lambda: decode_result(
        encode_result(KIND_MOVE, "mp_highrise", mreq, short, 1), mreq)); n += 1
    # MOVE row status 2, the landed stop (n2replay --landed-stop): a short row is a whole flight ended on purpose, read as
    # status 0 with landed_stop; a landed-stop row as long as its commands, or empty, is refused
    ls = decode_result(encode_result(KIND_MOVE, "mp_highrise", mreq, MOVE_RH.pack(7, MOVE_LANDED_STOP, 9, 16) + (step + b"\xab" * 16) * 9, 1), mreq)
    assert ls["rows"][0]["status"] == 0 and ls["rows"][0]["landed_stop"] and len(ls["rows"][0]["steps"]) == 9; n += 1
    assert "a landed stop ends early" in _refuses("landed full", lambda: decode_result(encode_result(
        KIND_MOVE, "mp_highrise", mreq, MOVE_RH.pack(7, MOVE_LANDED_STOP, 10, 16) + (step + b"\xab" * 16) * 10, 1), mreq)); n += 1
    assert "a landed stop ends early" in _refuses("landed empty", lambda: decode_result(encode_result(
        KIND_MOVE, "mp_highrise", mreq, MOVE_RH.pack(7, MOVE_LANDED_STOP, 0, 16), 1), mreq)); n += 1
    assert "landed_stop" not in mo["rows"][0]; n += 1
    # MOVE: swaps that differ from restores are refused, equal ones pass.
    _refuses("swaps", lambda: decode_result(encode_result(KIND_MOVE, "mp_highrise", mreq, mp, 1, handler=(10, 9)), mreq)); n += 1
    assert decode_result(encode_result(KIND_MOVE, "mp_highrise", mreq, mp, 1, handler=(10, 10)), mreq)["valid"]; n += 1

    # DUMP: brushes point at sides, sides at planes. A heap shift moves digest_raw
    # and leaves digest_index where it was.
    def world(heap):
        va = {"planes": heap + 0x10000, "sides": heap + 0x20000, "brushes": heap + 0x30000}
        planes = b"".join(struct.pack("<4fI", 0, 0, 1, 64.0 * k, 0) for k in range(3))
        sides = b"".join(struct.pack("<II", va["planes"] + 20 * (k % 3), k) for k in range(4))
        va.update(brush_edges=heap + 0x50000, borders=heap + 0x60000, partitions=heap + 0x70000)
        brushes = b"".join(struct.pack("<HHII", 2, 0, va["sides"] + 8 * 2 * j, va["brush_edges"] + 3 * j) + bytes(24)
                           for j in range(2))
        partitions = b"".join(struct.pack("<BBBBII", 1, 1, 0, 0, k, va["borders"] + 28 * k if k else 0) for k in range(2))
        files = {"planes": planes, "sides": sides, "brushes": brushes, "partitions": partitions,
                 "brush_edges": bytes(range(6)), "borders": bytes(56)}
        strides = {"planes": 20, "sides": 8, "brushes": 36, "partitions": 12, "brush_edges": 1, "borders": 28}
        for i, name in enumerate(DUMP_ARRAYS[3:10]):
            if name in files:
                continue
            strides[name] = DUMP_SPEC[name][3]
            files[name] = bytes([i + 1]) * strides[name] * 2
            va[name] = heap + 0x40000 + 0x1000 * i
        man = b"".join(DUMP_R.pack(k.encode(), va[k], len(v) // strides[k], strides[k], len(v), sha(v))
                       for k, v in files.items())
        manifest = {k: dict(va=va[k], stride=strides[k], count=len(v) // strides[k]) for k, v in files.items()}
        return files, man, (digest_index(files, va, manifest), digest_raw(files))
    dreq = encode_request(KIND_DUMP, "mp_highrise")
    files, man, digs = world(0)
    dres = encode_result(KIND_DUMP, "mp_highrise", dreq, man, 12, digests=digs)
    assert decode_result(dres, dreq, files)["valid"]; n += 1
    files_s, man_s, digs_s = world(0x01230000)
    assert digs_s[0] == digs[0] and digs_s[1] != digs[1]; n += 1
    assert decode_result(encode_result(KIND_DUMP, "mp_highrise", dreq, man_s, 12, digests=digs_s), dreq, files_s)["valid"]; n += 1
    files2 = dict(files); files2["planes"] = b"\x07" + files["planes"][1:]
    assert "planes" in _refuses("dump file", lambda: decode_result(dres, dreq, files2)); n += 1
    # A side pointing at a different plane changes digest_index.
    files3 = dict(files); s = bytearray(files["sides"]); struct.pack_into("<I", s, 0, 0x10000 + 40)
    files3["sides"] = bytes(s)
    man3 = {k: dict(va=v, stride=st, count=c) for k, (v, st, c) in
            {n_: (DUMP_R.unpack_from(man, i * 72)[1], DUMP_R.unpack_from(man, i * 72)[3],
                  DUMP_R.unpack_from(man, i * 72)[2]) for i, n_ in enumerate(files)}.items()}
    assert digest_index(files3, {k: v["va"] for k, v in man3.items()}, man3) != digs[0]; n += 1
    # ---- MOVE switches, CODE, template file, env sidecar
    p = move_params(client=3, raw_off=0xFC, raw_len=0x54, capture=True, pmove_block=True, changed_map=True, data_dump=True)
    assert p[3] == FLAG_CAPTURE | FLAG_PMOVE_BLOCK | FLAG_CHANGED_MAP | FLAG_DATA_DUMP | 3 and move_flags_ok(p[3]); n += 1
    assert move_flags_ok(move_params(pinned=True, pin_bgs=True)[3]) and move_flags_ok(0) and move_flags_ok(5); n += 1
    _refuses("capture and pinned", lambda: move_params(capture=True, pinned=True)); n += 1
    _refuses("data dump without capture", lambda: move_params(data_dump=True)); n += 1
    _refuses("BG pin without pinned", lambda: move_params(pin_bgs=True)); n += 1
    assert not move_flags_ok(1 << 12) and not move_flags_ok(FLAG_CAPTURE | FLAG_PINNED); n += 1
    mrows = [move_row(i, (0, 0, 0), (1, 2, 3), (0, 90, 0), [(50, 127, 0, 0, (0, 90, 0))] * 2) for i in range(2)]
    mreq = encode_request(KIND_MOVE, "mp_rust", mrows, params=p)
    assert decode_request(mreq)["params"][3] == p[3]; n += 1
    badp = bytearray(mreq); struct.pack_into("<I", badp, 28, (1 << 12) | 3)
    _refuses("unknown MOVE switch", lambda: decode_request(bytes(badp))); n += 1
    step = MOVE_STEP.pack(*([0] * 29))
    raw, pmb = b"\x11" * 0x54, bytes(range(256)) * 2
    cmap = bytearray(CHANGED_MAP); cmap[0] = 0x05; cmap[0x3000 >> 3] = 0x01
    mpay = b"".join(MOVE_RH.pack(i, 0, 2, 0x54) + (step + raw + pmb[:PMOVE_SIZE]) * 2 + bytes(cmap) for i in range(2))
    mout = decode_result(encode_result(KIND_MOVE, "mp_rust", mreq, mpay, 2), mreq)
    assert mout["valid"] and mout["rows"][1]["steps"][1]["pmove"] == pmb[:PMOVE_SIZE] and mout["rows"][0]["changed"] == [0, 2, 0x3000]; n += 1
    _refuses("a switched MOVE result decoded without its blocks", lambda: decode_result(
        encode_result(KIND_MOVE, "mp_rust", mreq, mpay[:-1], 2), mreq)); n += 1
    creq = encode_request(KIND_CODE, "mp_rust", [(0x401000, 0x100), (0x7E0618, 0x10)])
    assert decode_request(creq)["rows"] == [(0x401000, 0x100), (0x7E0618, 0x10)]; n += 1
    _refuses("an empty CODE range", lambda: encode_request(KIND_CODE, "mp_rust", [(0x401000, 0)])); n += 1
    _refuses("65 CODE ranges", lambda: encode_request(KIND_CODE, "mp_rust", [(0x401000, 1)] * 65)); n += 1
    cpay = (CODE_RH.pack(0, 0x401000, 0x100, 0x100, 1) + CODE_RH.pack(1, 0x401010, 3, 0, 0) + b"abc" + b"xyz"
            + CODE_RH.pack(0, 0x7E0618, 0x10, 0x10, 0))
    cout = decode_result(encode_result(KIND_CODE, "mp_rust", creq, cpay, 3), creq)
    assert cout["valid"] and cout["rows"][0]["runs"][0] == dict(va=0x401010, length=3, flags=0, live=b"abc", disk=b"xyz"); n += 1
    bad_run = CODE_RH.pack(0, 0x401000, 0x100, 0x100, 1) + CODE_RH.pack(1, 0x402000, 3, 0, 0) + b"abcxyz" + CODE_RH.pack(0, 0x7E0618, 0x10, 0x10, 0)
    _refuses("a CODE run outside its range", lambda: decode_result(encode_result(KIND_CODE, "mp_rust", creq, bad_run, 3), creq)); n += 1
    tpl = encode_template(0, 12345, bytes(range(256)) * 56, b"c" * 44, b"o" * 44, b"e" * 8, bgs=b"\x07" * 0x8C5A0, port=27100)
    t = decode_template(tpl)
    assert t["t0"] == 12345 and t["ps"][:3] == b"\x00\x01\x02" and t["bgs"][:1] == b"\x07" and t["port"] == 27100; n += 1
    tb = bytearray(tpl); tb[200] ^= 1
    _refuses("a template with a flipped byte", lambda: decode_template(bytes(tb))); n += 1
    e = decode_env("request m01\nfpu_cw_before 0x0000027f\ncapture written m01.tpl\ncapture kept_existing m01.tpl\n")
    assert e["fpu_cw_before"] == "0x0000027f" and e["capture"] == ["written m01.tpl", "kept_existing m01.tpl"]; n += 1
    # ---- zone switch, zones file, full-copy raw window
    pz = move_params(capture=True, zone_dump=True, data_dump=True)
    assert pz[3] & FLAG_ZONE_DUMP and move_flags_ok(pz[3]); n += 1
    _refuses("zone dump without capture", lambda: move_params(zone_dump=True)); n += 1
    assert encode_request(KIND_MOVE, "mp_rust", mrows, params=(0, 0, 0x3800, pz[3])); n += 1
    _refuses("a raw window past the copy", lambda: encode_request(KIND_MOVE, "mp_rust", mrows, params=(0, 4, 0x3800, 0))); n += 1
    _refuses("a raw window over the cap", lambda: encode_request(KIND_MOVE, "mp_rust", mrows, params=(0, 0, 0x3801, 0))); n += 1
    zr = [dict(kind="zone_block", id=11, va=0x26000000, aux=3, aux2=0, name="mp_rust", bytes=bytes(range(256)) * 4),
          dict(kind="heap_pool", id=28, va=0x14D1D198, aux=2, aux2=164, name="", bytes=b"\x05" * (4 + 2 * 164)),
          dict(kind="mantle_tree", id=0, va=0x18040060, aux=11, aux2=0, name="", bytes=struct.pack("<I", 11) + b"\x09" * 88)]
    zf = encode_zones(zr, pid=7, level_time=18000)
    zd = decode_zones(zf)
    assert [r["kind"] for r in zd["records"]] == ["zone_block", "heap_pool", "mantle_tree"] and zd["level_time"] == 18000; n += 1
    assert zd["records"][0]["bytes"] == zr[0]["bytes"] and zd["records"][0]["name"] == "mp_rust" and zd["records"][1]["aux2"] == 164; n += 1
    _refuses("a truncated zones file", lambda: decode_zones(zf[:-1])); n += 1
    _refuses("a zones file with bytes past its end", lambda: decode_zones(zf + b"\0")); n += 1
    zbad = bytearray(zf); struct.pack_into("<I", zbad, ZONE_H.size + ZONE_RH.size + 1024 + 4 + 16, 3)   # pool N 2 -> 3
    _refuses("a pool record whose size is not 4 + N x stride", lambda: decode_zones(bytes(zbad))); n += 1
    # ---- zone reference (kind 4) and wait-map switch (multi-map job)
    pw = move_params(capture=True, zone_dump=True, wait_map=True)
    assert pw[3] & FLAG_WAIT_MAP and move_flags_ok(pw[3]); n += 1
    zref = dict(kind="zone_ref", id=13, va=0x26000000, aux=3, aux2=0x1000, name="common_mp",
                bytes=bytes(range(32)) + b"m01.zones.bin".ljust(64, bytes(1)))
    zr2 = decode_zones(encode_zones([zref, zr[1]]))
    ref = zr2["records"][0]
    assert ref["kind"] == "zone_ref" and ref["ref_file"] == "m01.zones.bin" and ref["ref_sha256"] == bytes(range(32)).hex() and ref["aux2"] == 0x1000; n += 1
    _refuses("a zone reference not 96 bytes", lambda: decode_zones(encode_zones([dict(zref, bytes=zref["bytes"][:95])]))); n += 1
    _refuses("a zone reference without the zone's size", lambda: decode_zones(encode_zones([dict(zref, aux2=0)]))); n += 1
    assert ref["live_sha256"] is None and zr2["version"] == 1; n += 1
    # ---- zone drift check: a version 2 reference carries the zone's live sha256 at +96, and
    # zone_ref_check holds it against the zone record it names, both ways
    held = dict(kind="zone_block", id=13, va=0x26000000, size=0x1000, aux=3, aux2=0, name="common_mp", unreadable=0,
                bytes=bytes(range(256)) * 16)
    live = hashlib.sha256(held["bytes"]).digest()
    zref2 = dict(zref, bytes=bytes(range(32)) + b"m01.zones.bin".ljust(64, bytes(1)) + live)
    r2 = decode_zones(encode_zones([zref2, zr[1]], version=2))
    ref2 = r2["records"][0]
    assert r2["version"] == 2 and ref2["ref_file"] == "m01.zones.bin" and ref2["live_sha256"] == live.hex(); n += 1
    assert zone_ref_check(ref2, held) == (True, ""); n += 1
    moved = dict(held, bytes=held["bytes"][:5] + bytes([held["bytes"][5] ^ 0x5A]) + held["bytes"][6:])
    ok_, why_ = zone_ref_check(ref2, moved)
    assert not ok_ and "common_mp drifted" in why_; n += 1
    assert not zone_ref_check(ref, held)[0] and "version 1" in zone_ref_check(ref, held)[1]; n += 1
    assert not zone_ref_check(ref2, dict(held, va=0x27000000))[0]; n += 1
    assert not zone_ref_check(dict(ref2, unreadable=1), held)[0]; n += 1
    _refuses("a version 2 zone reference of 96 bytes", lambda: decode_zones(encode_zones([zref], version=2))); n += 1
    _refuses("a zones file of version 3", lambda: decode_zones(encode_zones([zr[1]], version=3))); n += 1
    # ---- plugin TLS carry block (kind 5)
    ptls = dict(kind="plugin_tls", id=0, va=0x00930000, aux=0x61000000, aux2=3, name="weapontime_probe.dll", bytes=bytes(range(256)) * 2 + bytes(8))
    assert decode_zones(encode_zones([ptls]))["records"][0]["bytes"] == ptls["bytes"]; n += 1
    _refuses("a plugin_tls record that is not 520 bytes", lambda: decode_zones(encode_zones([dict(ptls, bytes=bytes(512))]))); n += 1
    # ---- TRACE switches and ENTS file, both ways
    assert trace_flags_ok(trace_params(ents=True, zones=True)) and trace_flags_ok((0, 0, 0, 0)); n += 1
    _refuses("the zones file without the ENTS snapshot", lambda: trace_params(zones=True)); n += 1
    assert trace_params(ents=True, not_before_ms=30000)[1] == 30000; n += 1
    _refuses("a level-time wait without the ENTS snapshot", lambda: trace_params(not_before_ms=30000)); n += 1
    _refuses("a level-time wait of 2^31 ms or more", lambda: trace_params(ents=True, not_before_ms=1 << 31)); n += 1
    _refuses("a TRACE with params[1] set", lambda: encode_request(KIND_TRACE, "mp_rust", [trace_row(0, (0, 0, 9), (0, 0, 1))], params=(0, 4, 0, 0))); n += 1
    _refuses("a TRACE with an unknown switch", lambda: encode_request(KIND_TRACE, "mp_rust", [trace_row(0, (0, 0, 9), (0, 0, 1))], params=(0, 0, 0, 1 << 30))); n += 1
    eq = encode_request(KIND_TRACE, "mp_rust", [trace_row(i, (0, 0, 9), (0, 0, 1)) for i in range(5)], params=trace_params(ents=True))
    erec = lambda f_, r_, fill: dict(frame=f_, first_row=r_, level_time=18000 + f_ * 50, gent_ptr=ENTS_GENT_FIXED, unreadable_chunks=0,
                                     sectors=bytes([fill]) * ENTS_SECTORS_SIZE, links=bytes([fill + 1]) * ENTS_LINKS_SIZE,
                                     gentities=bytes([fill + 2]) * ENTS_GENT_SIZE)
    ef = encode_ents([erec(1, 0, 3), erec(2, 3, 7)], pid=9, port=27600, request=eq)
    ed = decode_ents(ef, eq)
    assert [r_["first_row"] for r_ in ed["records"]] == [0, 3] and ed["records"][1]["links"][:1] == b"\x08" and ed["pid"] == 9; n += 1
    assert ents_for_row(ed, 2)["frame"] == 1 and ents_for_row(ed, 3)["frame"] == 2 and ents_for_row(ed, 4)["frame"] == 2; n += 1
    _refuses("an ENTS file with a flipped byte", lambda: decode_ents(ef[:100] + bytes([ef[100] ^ 1]) + ef[101:])); n += 1
    _refuses("an ENTS file naming another request", lambda: decode_ents(ef, eq + b"x")); n += 1
    _refuses("ENTS records out of row order", lambda: decode_ents(encode_ents([erec(1, 0, 3), erec(2, 0, 7)], request=eq))); n += 1
    _refuses("an ENTS file whose first record is not before row 0", lambda: decode_ents(encode_ents([erec(1, 2, 3)], request=eq))); n += 1
    _refuses("an ENTS record with a short part", lambda: decode_ents(encode_ents([dict(erec(1, 0, 3), links=bytes(10))], request=eq))); n += 1
    # version 2: S5 client bodies. Entity 1 is a frozen crouched client, entity 0 none; each pointer is its entity's +0x158
    bg = bytearray(ENTS_GENT_SIZE); struct.pack_into("<I", bg, 1 * 0x274 + ENTS_CLIENT_PTR, 0x01C2D440)
    bh = bytearray(ENTS_PS_HEAD); struct.pack_into("<I", bh, 0xC, 0x802); struct.pack_into("<3f", bh, 0x1C, 10.0, -20.0, 816.125)
    struct.pack_into("<i", bh, 0x164, 40)
    bcl = [dict(ptr=0, head=bytes(ENTS_PS_HEAD)), dict(ptr=0x01C2D440, head=bytes(bh))] + [dict(ptr=0, head=bytes(ENTS_PS_HEAD))] * (ENTS_CLIENTS - 2)
    brec = dict(erec(1, 0, 3), gentities=bytes(bg), clients=bcl)
    bd = decode_ents(encode_ents([brec], request=eq), eq)["records"][0]
    b1 = ents_body(bd, 1)
    assert ents_body(bd, 0) is None and b1["stance"] == "crouch" and b1["frozen"] and b1["origin"] == [10.0, -20.0, 816.125] and b1["view_height_target"] == 40; n += 1
    _refuses("an ENTS body whose pointer is not its entity's +0x158",
             lambda: decode_ents(encode_ents([dict(brec, clients=[bcl[1], bcl[0]] + bcl[2:])], request=eq))); n += 1
    _refuses("an ENTS body with no client and a head", lambda: decode_ents(encode_ents(
        [dict(brec, clients=[dict(ptr=0, head=bytes(bh))] + bcl[1:])], request=eq))); n += 1
    v1 = bytearray(encode_ents([brec], request=eq)[:-32]); struct.pack_into("<I", v1, 4, 1)
    _refuses("a version 1 ENTS file (no bodies)", lambda: decode_ents(bytes(v1) + sha(bytes(v1)))); n += 1
    # ---- full 0x3800 window decoded from a real DLL result fixture in reference/ (zstd-compressed,
    # 4.5 KB for 1.5 MB). Every step's fields equal its window at their playerState offsets, and
    # commandTime rises step by step; a window misread by 4 bytes, one flipped origin byte and one flipped payload byte
    # each fail.
    import os
    from compression import zstd
    ref = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reference", "s0-fullwindow-c1-brecourt-v1")
    with open(os.path.join(ref, "c1-mp_brecourt.nmq"), "rb") as f:
        rq = f.read()
    with open(os.path.join(ref, "c1-mp_brecourt.27600.nmr.zst"), "rb") as f:
        rr = zstd.decompress(f.read())
    assert sha(rr).hex() == "ae0d24456af09bffd7e97b8a54fffaea303904dae551a47f7fe072303448e273"; n += 1
    assert sha(rq).hex() == "cf08cef47b2b60b316557e76bae03f790176751224a5e910bdba83f062e8390a"; n += 1
    real = decode_result(rr, rq)
    rst = real["rows"][0]["steps"]
    assert real["valid"] and real["map"] == "mp_brecourt" and list(decode_request(rq)["params"][1:3]) == [0, RAW_WINDOW_CAP]; n += 1
    assert len(rst) == 102 and all(len(s["raw"]) == RAW_WINDOW_CAP and len(s["pmove"]) == PMOVE_SIZE for s in rst); n += 1
    assert all(step_window_mismatches(s) == [] for s in rst); n += 1
    assert all(b_["command_time"] > a_["command_time"] for a_, b_ in zip(rst, rst[1:])); n += 1
    assert all(step_window_mismatches(s, raw_off=4) for s in rst); n += 1   # the same bytes read as a window at +4
    w50 = rst[50]["raw"]
    assert step_window_mismatches(dict(rst[50], raw=w50[:0x20] + bytes([w50[0x20] ^ 1]) + w50[0x21:])) == ["origin"]; n += 1
    rb = bytearray(rr); rb[len(rb) // 2] ^= 1
    _refuses("the real result with one flipped byte", lambda: decode_result(bytes(rb), rq)); n += 1
    # ---- ENTS file decoded from a real capture fixture in reference/ (zstd-compressed, 17.7 KB for 1.38 MB):
    # one record before row 0 at level time 60,050; three frozen bots standing, crouched and prone at their spots;
    # entity 3 an unused slot whose pointer is set and whose state is empty; a test crate clone at entity 605
    # (link type 4, model *2, yaw 30); a flipped byte and another request are refused
    ref = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reference", "s1-ents-morningwood-v1")
    with open(os.path.join(ref, "e01-ents.nmq"), "rb") as f:
        eqr = f.read()
    with open(os.path.join(ref, "e01-ents.ents.bin.zst"), "rb") as f:
        er = zstd.decompress(f.read())
    assert sha(er).hex() == "d353590188d4c21ccc6cc82d2da9dd76b8fc693b77de380add036a8ef831ad9d"; n += 1
    assert sha(eqr).hex() == "e537a3e6ffead3477fe1bf8608239449a5ea1aef849ecf83da9a7317ba91db95"; n += 1
    ereal = decode_ents(er, eqr)
    r0 = ereal["records"][0]
    assert (len(ereal["records"]), r0["first_row"], r0["level_time"], r0["unreadable_chunks"], r0["gent_ptr"]) == (1, 0, 60050, 0, ENTS_GENT_FIXED); n += 1
    want = {0: ("stand", 898.125, 60), 1: ("crouch", 897.125, 40), 2: ("prone", 902.125, 11)}
    got = {k: ents_body(r0, k) for k in want}
    assert all(got[k]["frozen"] and got[k]["stance"] == v[0] and got[k]["origin"][2] == v[1] and got[k]["view_height_target"] == v[2]
               for k, v in want.items()); n += 1
    b3 = ents_body(r0, 3)
    assert b3 is not None and b3["pm_type"] == 0 and b3["origin"] == [0.0, 0.0, 0.0] and not b3["frozen"]; n += 1
    c605 = r0["gentities"][605 * 0x274:606 * 0x274]
    assert c605[0x101] == 4 and struct.unpack_from("<I", c605, 0x8C)[0] == 2 and struct.unpack_from("<3f", c605, 0x144)[1] == 30.0; n += 1
    eb = bytearray(er); eb[len(eb) // 3] ^= 1
    _refuses("the real ENTS file with one flipped byte", lambda: decode_ents(bytes(eb), eqr)); n += 1
    _refuses("the real ENTS file against another request", lambda: decode_ents(er, eqr + b"x")); n += 1
    # chain records: synthetic FRAME and STEP decode and refusal checks (the fake-engine selftest decodes live ones)
    def chain_rec(typ, regions, frame=1, piece=1):
        body = b"".join(struct.pack("<II", va, len(d)) + d for va, d in regions)
        return CHAIN_HEAD.pack(typ, frame, piece, 1150, 1103, 0x01A67A6C, 0x5CBCA0, 0, len(regions), 0, len(body)) + body
    good = chain_rec(1, [(0x5CBCA0, b"\x01" * 16), (0x01C6D980, b"\x00" * 12)]) + chain_rec(2, [(0, bytes(MOVE_STEP.size)), (0x5CBCA0, b"\x02" * 8)])
    cr = decode_chain_records(good)
    assert [r["type"] for r in cr] == ["frame", "step"] and cr[1]["step"][0] == 0 and cr[0]["regions"][1][0] == 0x01C6D980; n += 1
    _refuses("a chain record cut in its head", lambda: decode_chain_records(good[:-len(good) // 2 - 50])); n += 1
    _refuses("a chain record of an unknown type", lambda: decode_chain_records(chain_rec(9, []))); n += 1
    over = bytearray(chain_rec(3, [(0x5CBCA0, b"\x03" * 8)])); struct.pack_into("<I", over, CHAIN_HEAD.size + 4, 9)
    _refuses("a chain region running past its record", lambda: decode_chain_records(bytes(over))); n += 1
    _refuses("a chain step without its 104-byte step first", lambda: decode_chain_records(chain_rec(2, [(0x5CBCA0, b"\x02" * 8)]))); n += 1
    # a CHAIN request: a good one round-trips; each bad window or switch is refused
    kq = chain_request("mp_highrise", 3, 16000, 18000, zones=True)
    kd = decode_request(kq)
    assert kd["kind"] == KIND_CHAIN and kd["rows"] == [] and kd["params"] == (0, 16000, 18000, 3 | CHAIN_CAPTURE | CHAIN_ZONES); n += 1
    _refuses("a CHAIN that ends where it starts", lambda: chain_request("mp_highrise", 0, 16000, 16000)); n += 1
    _refuses("a CHAIN longer than 5,000 ms", lambda: chain_request("mp_highrise", 0, 16000, 21001)); n += 1
    _refuses("a CHAIN for entity 18", lambda: chain_request("mp_highrise", 18, 16000, 16500)); n += 1
    _refuses("a CHAIN with zones but no capture", lambda: chain_request("mp_highrise", 0, 16000, 16500, capture=False, zones=True)); n += 1
    krow = CHAIN_R.pack(4, 16000, 18000, 16000, 18000, 40, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, sha(b""), 0, sha(b""))
    _refuses("a CHAIN result whose row names another entity",
             lambda: decode_result(encode_result(KIND_CHAIN, "mp_highrise", kq, krow, 1), kq)); n += 1
    print(f"navmeasure_codec selftest: {n} checks PASS")
    return 0


def show(path):
    data = open(path, "rb").read()
    if data[:4] == b"NMQ1":
        d = decode_request(data)
        print(KINDS[d["kind"]], d["map"], "rows", len(d["rows"]), "params", d["params"], "sha", d["request_sha"].hex())
        for r in d["rows"][:5]:
            print(" ", r)
    else:
        d = decode_result(data)
        rows = d.pop("rows")
        print(d)
        for r in rows[:5]:
            print(" ", r)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--show")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    if a.show:
        show(a.show)
    else:
        ap.print_help()
