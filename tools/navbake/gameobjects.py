"""Which map entities a game mode keeps: the one source for the bake's per-mode objective blocks (row bake-mode-objects)
and the Viewer's props layer (row viewer-props-layer), so the floor and the picture cannot disagree (spec).

    from gameobjects import KEPT, ALWAYS, kept, present
    present("dom onslaught", "war")                      # False: IW5 War deletes Domination flags
    present("hq", "koth", game="t4")                     # True: WaW KOTH keeps "hq"
    present("[all_modes]", "tdm", game="t4")             # True: WaW keeps "[all_modes]" in every mode
    python tools/navbake/gameobjects.py --selftest       # IW5 + WaW logic and source pins

IW5 RULE (maps/mp/gametypes/_gameobjects.gsc main(), patch_mp.ff script 852):
main(list) appends "airdrop_pallet" to the mode's list, then deletes every entity that HAS a
script_gameobjectname none of whose space-separated words is in the list. An entity with no
script_gameobjectname is never touched.

WaW / T4 RULE (maps/mp/gametypes/_gameobjects.gsc main(), common_mp.ff):
1. When scr_vehicles_enabled != 0 (default in WaW MP), main(allowed) appends "vehicle" and calls
   filter_script_vehicles_from_vehicle_descriptors(allowed), which matches each
   targetname=="vehicle_descriptor" to its nearest classname=="script_vehicle" (3D DistanceSquared
   < 1e12) and deletes that vehicle if the descriptor is not allowed in the current mode.
2. Entities with no script_gameobjectname OR script_gameobjectname == "[all_modes]" always survive.
3. Otherwise at least one space-separated word in script_gameobjectname must be in allowed.
A mode not named here is unknown: kept() refuses it rather than guess.
"""
import os
import re
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

ALWAYS = ["airdrop_pallet"]          # IW5 _gameobjects main()'s first line appends it to every mode's list

KEPT = {
    # common_mp.ff (the checkout) runs these
    "war": ["war", "airdrop_pallet"],
    "dom": ["dom"],
    "koth": ["hq"],
    "gtnw": ["airdrop_pallet", "gtnw", "gtnw_zone"],
    "arena": ["dom", "airdrop_pallet", "arena"],
    "vip": ["vip", "sd"],
    "oneflag": ["ctf"],
    "ctfpro": ["ctf_pro"],
    # patch_mp.ff overrides these by name
    "sab": ["sab"],
    "sd": ["sd", "bombzone", "blocker"],
    "dd": ["dd", "dd_bombzone", "blocker"],
    "ctf": ["ctf"],
    "conf": ["conf"],
    "dm": ["dm"],
    "tdef": ["tdef", "tdm"],
    "grnd": ["grnd", "tdm"],
    "tjugg": ["tjugg"],
    "infect": [],
    "gun": [],
    "jugg": [],
    "oic": [],
}

#: where each IW5 list was read: "patch_mp" or "checkout" (common_mp's copy)
SOURCE = {m: ("patch_mp" if m in ("sab", "sd", "dd", "ctf", "conf", "dm", "tdef", "grnd", "tjugg", "infect", "gun", "jugg",
                                  "oic") else "checkout") for m in KEPT}

# --- WaW / T4 tables (verified directly from C:/Games/cod-waw/zone/english/common_mp.ff & patch_mp.ff) ---
T4_ALL_MODES = "[all_modes]"
T4_ALWAYS = ["vehicle"]              # appended in _gameobjects::main() when scr_vehicles_enabled != 0
T4_VEHICLE_DESC_MAX_DIST_SQ = 1000000000000.0

T4_KEPT = {
    "tdm": ["tdm"],                  # + "hardpoint" only when scr_oldHardpoints > 0
    "dm": ["dm"],
    "dom": ["dom"],
    "sd": ["sd", "bombzone", "blocker"],
    "sab": ["sab"],                  # overtime tiebreaker uses ["tdm"]
    "koth": ["hq"],
    "ctf": ["ctf"],
    "twar": ["twar"],                # + "dom" only on legacy maps missing mp_twar_spawn* (0 of 23 stock maps)
    "sur": ["sur"],
}

T4_SOURCE = {m: ("patch_mp" if m == "sd" else "common_mp") for m in T4_KEPT}

PATCH_MP = Path(os.environ.get("IW5_GAME_DIR", str(Path.home() / "Documents" / "plutonium" / "iw5"))) / "zone/english/patch_mp.ff"
CHECKOUT = Path(os.environ.get("IW5_GSC_CHECKOUT", str(Path.home() / "Downloads" / "Plutonium-IW5-GSC-master" / "maps" / "mp" / "gametypes")))
T4_ZONE_DIR = Path(os.environ.get("T4_GAME_DIR", r"C:\Games\cod-waw")) / "zone/english"
REPO = Path(__file__).resolve().parents[2]
GSC_TOOL = REPO / "tools/gsc/gsc-tool.exe"
GAMEOBJECTS_SCRIPT = "852"           # _gameobjects in IW5 patch_mp, by numeric id
_CREATE_NO_WINDOW = 0x08000000 if os.name == "nt" else 0


def kept(mode, game="iw5", *, vehicles_enabled=True, old_hardpoints=False, twar_allow_dom=False):
    """The set of tags mode keeps (airdrop_pallet for IW5; vehicle for WaW when vehicles_enabled).
    An unknown mode or game is refused."""
    if game == "iw5":
        if mode not in KEPT:
            raise KeyError(f"gameobjects: no IW5 list read for mode {mode!r}; known: {sorted(KEPT)}")
        return set(KEPT[mode]) | set(ALWAYS)
    if game == "t4":
        if mode not in T4_KEPT:
            raise KeyError(f"gameobjects: no T4 list read for mode {mode!r}; known: {sorted(T4_KEPT)}")
        out = set(T4_KEPT[mode])
        if mode == "tdm" and old_hardpoints:
            out.add("hardpoint")
        if mode == "twar" and twar_allow_dom:
            out.add("dom")
        if vehicles_enabled:
            out.update(T4_ALWAYS)
        return out
    raise ValueError(f"gameobjects: unknown game {game!r}; expected 'iw5' or 't4'")


def present(gameobjectname, mode, game="iw5", *, vehicles_enabled=True, old_hardpoints=False, twar_allow_dom=False):
    """Does an entity with this script_gameobjectname survive when mode runs?
    None (no name) always survives; in WaW (t4), '[all_modes]' also always survives."""
    if gameobjectname is None:
        return True
    if game == "t4" and gameobjectname == T4_ALL_MODES:
        return True
    return bool(set(gameobjectname.split()) & kept(
        mode, game=game,
        vehicles_enabled=vehicles_enabled,
        old_hardpoints=old_hardpoints,
        twar_allow_dom=twar_allow_dom,
    ))


def _parse_origin(val):
    if isinstance(val, (tuple, list)) and len(val) == 3:
        return (float(val[0]), float(val[1]), float(val[2]))
    parts = str(val).split()
    if len(parts) != 3:
        raise ValueError(f"invalid entity origin: {val!r}")
    return (float(parts[0]), float(parts[1]), float(parts[2]))


def filter_t4_vehicles(entities, mode, *, vehicles_enabled=True, old_hardpoints=False, twar_allow_dom=False):
    """Apply WaW _gameobjects::filter_script_vehicles_from_vehicle_descriptors(allowed) plus
    the vehicle entity_is_allowed pass to a map's parsed MapEnts dicts.

    Returns (kept_vehicles, removed_vehicles), each a list of entity dicts with classname=='script_vehicle'.
    Matches shipping common_mp.ff maps/mp/gametypes/_gameobjects.gsc exactly (including mp_roundhouse's
    Dom-only 3rd tank swap).
    """
    vehicles = [e for e in entities if e.get("classname") == "script_vehicle"]
    descriptors = [e for e in entities if e.get("targetname") == "vehicle_descriptor"]
    if not vehicles:
        return [], []
    if not vehicles_enabled:
        kept_v, rem_v = [], []
        for v in vehicles:
            if present(v.get("script_gameobjectname"), mode, game="t4",
                       vehicles_enabled=False, old_hardpoints=old_hardpoints, twar_allow_dom=twar_allow_dom):
                kept_v.append(v)
            else:
                rem_v.append(v)
        return kept_v, rem_v

    v_origins = [_parse_origin(v["origin"]) for v in vehicles]
    removed_idx = set()
    for d in descriptors:
        dx, dy, dz = _parse_origin(d["origin"])
        best_dsq = T4_VEHICLE_DESC_MAX_DIST_SQ
        best_i = None
        for i, (vx, vy, vz) in enumerate(v_origins):
            dsq = (vx - dx) ** 2 + (vy - dy) ** 2 + (vz - dz) ** 2
            if dsq < best_dsq:
                best_dsq = dsq
                best_i = i
        if best_i is not None:
            if not present(d.get("script_gameobjectname"), mode, game="t4",
                           vehicles_enabled=True, old_hardpoints=old_hardpoints, twar_allow_dom=twar_allow_dom):
                removed_idx.add(best_i)
    # Also enforce entity_is_allowed on each vehicle itself (e.g. if a vehicle has non-'vehicle' tags)
    for i, v in enumerate(vehicles):
        if i not in removed_idx and not present(
            v.get("script_gameobjectname"), mode, game="t4",
            vehicles_enabled=True, old_hardpoints=old_hardpoints, twar_allow_dom=twar_allow_dom,
        ):
            removed_idx.add(i)
    kept_v = [v for i, v in enumerate(vehicles) if i not in removed_idx]
    rem_v = [v for i, v in enumerate(vehicles) if i in removed_idx]
    return kept_v, rem_v


def list_from_source(text, mode):
    """The list a gametype script passes to _gameobjects::main: the variable in the call, and every 'var[k] = "tag";' or
    'var[k] = level.gametype;' assigned to it in the same function before the call (level.gametype is the mode's name).
    None when the script holds no such call."""
    m = re.search(r"maps\\mp\\gametypes\\_gameobjects::main\(\s*(\w+)\s*\);", text)
    if not m:
        return None
    var, head = m.group(1), text[:m.start()]
    start = head.rfind("\n}\n")              # the function the call is in starts after the previous one's end
    body = head[start + 1:] if start >= 0 else head
    tags = []
    for a in re.finditer(r"\b" + re.escape(var) + r"\[(\d+)\]\s*=\s*([^;]+);", body):
        v = a.group(2).strip()
        if v == "level.gametype":
            tags.append(mode)
        elif re.fullmatch(r'"[^"]*"', v):
            tags.append(v.strip('"'))
        else:
            raise ValueError(f"{mode}: {var}[{a.group(1)}] = {v!r} is neither a literal nor level.gametype")
    return tags


def _t4_read_ff_rawfile(ff_path, rel_name):
    raw = Path(ff_path).read_bytes()
    if not raw.startswith(b"IWffu100"):
        raise ValueError(f"not an IWffu100 fastfile: {ff_path}")
    blob = zlib.decompress(raw[12:])
    pat = rel_name.encode("ascii") + b"\x00"
    pos = blob.find(pat)
    if pos < 0:
        return None
    start = pos + len(pat)
    end = blob.find(b"\x00", start)
    return blob[start:end].decode("latin-1", "replace")


def _t4_parse_mapents_from_ff(ff_path):
    raw = Path(ff_path).read_bytes()
    blob = zlib.decompress(raw[12:])
    pos = blob.find(b'"worldspawn"')
    if pos < 0:
        return []
    s = blob.rfind(b"\x00", 0, pos) + 1
    e = blob.find(b"\x00", pos)
    txt = blob[s:e].decode("latin-1", "replace")
    ents, cur = [], None
    for line in txt.splitlines():
        line = line.strip()
        if line == "{":
            cur = {}
        elif line == "}":
            if cur is not None:
                ents.append(cur)
            cur = None
        elif cur is not None and line.startswith('"'):
            m = re.match(r'"([^"]+)"\s+"([^"]*)"', line)
            if m:
                cur[m.group(1)] = m.group(2)
    return ents


def t4_list_from_source(text, mode):
    """Extract the base (non-conditional, non-tiebreaker) allowed list passed to _gameobjects::main in WaW GSC."""
    # Strip // line comments so commented-out allowed[1] = "hardpoint"; lines (e.g. dom.gsc) are ignored.
    clean = re.sub(r"//[^\n]*", "", text)
    matches = list(re.finditer(r"maps\\mp\\gametypes\\_gameobjects::main\(\s*(\w+)\s*\);", clean))
    if not matches:
        return None
    # sab.gsc has an early tiebreaker return (`if ( game["tiebreaker"] ) { allowed[0] = "tdm"; ... return; }`)
    # followed by the regular mode call (`allowed[0] = "sab";`). Take the last call in onStartGameType.
    m = matches[-1]
    var = m.group(1)
    # Walk back to previous _gameobjects::main or function start (`\n}\n` or `\r\n}\r\n`)
    prev_end = matches[-2].end() if len(matches) > 1 else 0
    head = clean[prev_end:m.start()]
    fn_split = max(head.rfind("\n}\n"), head.rfind("\r\n}\r\n"))
    body = head[fn_split + 1:] if fn_split >= 0 else head
    # Exclude conditional `if (...) allowed[1] = ...;` / `if (...) { allowed[1] = ... }` blocks (with nested parens)
    body_no_cond = re.sub(r"if\s*\((?:[^()]|\([^()]*\))*\)\s*(?:\{[^}]*\}|[^;]*;)", "", body)
    tags = []
    for a in re.finditer(r"\b" + re.escape(var) + r"\[(\d+)\]\s*=\s*([^;]+);", body_no_cond):
        v = a.group(2).strip()
        if re.fullmatch(r'"[^"]*"', v):
            tags.append(v.strip('"'))
        else:
            raise ValueError(f"t4/{mode}: unexpected assignment {a.group(0)!r}")
    return tags


def decompile_patch_mp(names, work):
    """{name: decompiled text} for scripts out of IW5 patch_mp.ff (tools/zone_scripts.py, then gsc-tool)."""
    out = {}
    for n in names:
        r = subprocess.run([sys.executable, "-B", str(REPO / "tools/zone_scripts.py"), str(PATCH_MP), str(work), n],
                           capture_output=True, text=True, creationflags=_CREATE_NO_WINDOW)
        if r.returncode:
            raise RuntimeError(f"zone_scripts refused {n}: {(r.stdout + r.stderr).strip()[-200:]}")
        gscbin = work / (n + ".gscbin")
        r = subprocess.run([str(GSC_TOOL), "-m", "decomp", "-g", "iw5", "-s", "pc", str(gscbin)], capture_output=True,
                           text=True, cwd=work, creationflags=_CREATE_NO_WINDOW)
        dec = next(iter((work / "decompiled").rglob(Path(n).name + ".gsc")), None)
        if r.returncode or dec is None:
            raise RuntimeError(f"gsc-tool could not decompile {n}: {(r.stdout + r.stderr).strip()[-200:]}")
        out[n] = dec.read_text(errors="replace")
    return out


def verify():
    """[(what, ok, detail)] for every IW5 list against the running source, and for _gameobjects' rule itself."""
    rows = []
    for need in (PATCH_MP, CHECKOUT, GSC_TOOL):
        if not need.exists():
            return [("sources", False, f"{need} is missing: the lists cannot be pinned on this machine")]
    with tempfile.TemporaryDirectory() as d:
        work = Path(d)
        names = [GAMEOBJECTS_SCRIPT] + [f"maps/mp/gametypes/{m}" for m, s in SOURCE.items() if s == "patch_mp"]
        texts = decompile_patch_mp(names, work)
    go = texts[GAMEOBJECTS_SCRIPT]
    main = go[go.find("main( var_0 )"):go.find("\ninit()")]
    rule = ('var_0[var_0.size] = "airdrop_pallet";' in main and 'strtok( var_1[var_2].script_gameobjectname, " " )' in main
            and "delete();" in main)
    rows.append(("_gameobjects main (patch_mp 852)", rule, "appends airdrop_pallet, splits the name on spaces, deletes"
                 if rule else "the rule's shape changed: read main() again"))
    for mode, src in sorted(SOURCE.items()):
        text = texts[f"maps/mp/gametypes/{mode}"] if src == "patch_mp" else (CHECKOUT / f"{mode}.gsc").read_text(errors="replace")
        got = list_from_source(text, mode)
        rows.append((f"{mode} ({src})", got == KEPT[mode], f"source {got}, module {KEPT[mode]}"))
    return rows


def verify_t4():
    """[(what, ok, detail)] for every WaW (T4) list and vehicle_descriptor rule against shipping common_mp/patch_mp."""
    common_ff = T4_ZONE_DIR / "common_mp.ff"
    patch_ff = T4_ZONE_DIR / "patch_mp.ff"
    roundhouse_ff = T4_ZONE_DIR / "mp_roundhouse.ff"
    for need in (common_ff, patch_ff):
        if not need.exists():
            return [("t4 sources", False, f"{need} is missing: WaW lists cannot be pinned on this machine")]
    rows = []
    go = _t4_read_ff_rawfile(common_ff, "maps/mp/gametypes/_gameobjects.gsc") or ""
    rule = (
        '"vehicle"' in go
        and '"[all_modes]"' in go
        and "filter_script_vehicles_from_vehicle_descriptors" in go
        and "1000000000000.0" in go
        and 'strtok(entity.script_gameobjectname, " ")' in go
    )
    rows.append(("t4 _gameobjects main (common_mp.ff)", rule,
                 "appends vehicle, keeps [all_modes], filters script_vehicle via vehicle_descriptor"
                 if rule else "t4 _gameobjects.gsc shape changed"))
    for mode, src in sorted(T4_SOURCE.items()):
        ff = patch_ff if src == "patch_mp" else common_ff
        txt = _t4_read_ff_rawfile(ff, f"maps/mp/gametypes/{mode}.gsc")
        if txt is None:
            rows.append((f"t4/{mode} ({src})", False, "rawfile missing from fastfile"))
            continue
        got = t4_list_from_source(txt, mode)
        rows.append((f"t4/{mode} ({src})", got == T4_KEPT[mode], f"source {got}, module {T4_KEPT[mode]}"))
    if roundhouse_ff.exists():
        ents = _t4_parse_mapents_from_ff(roundhouse_ff)
        dom_k, dom_r = filter_t4_vehicles(ents, "dom")
        tdm_k, tdm_r = filter_t4_vehicles(ents, "tdm")
        dom_origins = {v["origin"] for v in dom_k}
        tdm_origins = {v["origin"] for v in tdm_k}
        ok_rh = (
            len(dom_k) == 2 and len(dom_r) == 1
            and len(tdm_k) == 2 and len(tdm_r) == 1
            and "2960.2 -2603.5 -450.2" in dom_origins
            and "2960.2 -2603.5 -450.2" not in tdm_origins
            and "2256 16 -482.2" in tdm_origins
            and "2256 16 -482.2" not in dom_origins
        )
        rows.append(("t4/mp_roundhouse vehicle_descriptor swap", ok_rh,
                     f"dom_kept={sorted(dom_origins)} tdm_kept={sorted(tdm_origins)}"))
    return rows


def selftest():
    bad = 0
    checks = [
        # IW5 checks (100% unchanged)
        (present("dom onslaught", "war"), False, "IW5: a Domination flag is deleted in War"),
        (present("dom onslaught", "dom"), True, "IW5: and kept in Domination"),
        (present("sab", "sab"), True, "IW5: a Sabotage site is kept in Sabotage"),
        (present("sab", "dom"), False, "IW5: and deleted in Domination"),
        (present("airdrop_pallet", "dm"), True, "IW5: airdrop pallets stay in every mode"),
        (present("bombzone", "sd"), True, "IW5: S&D keeps its bombzones"),
        (present("blocker", "dd"), True, "IW5: Demolition keeps blockers"),
        (present(None, "war"), True, "IW5: an untagged entity is never touched"),
        (present("ctf dm sab sd tdm", "tdef"), True, "IW5: multi-word name survives on any word (tdm in tdef)"),
        # WaW / T4 checks
        (present("tdm", "tdm", game="t4"), True, "T4: tdm entity kept in tdm (not war)"),
        (present("twar", "twar", game="t4"), True, "T4: twar entity kept in twar"),
        (present("dom", "twar", game="t4"), False, "T4: dom entity dropped in stock twar"),
        (present("dom", "twar", game="t4", twar_allow_dom=True), True, "T4: dom entity kept when legacy twar_allow_dom"),
        (present("hq", "koth", game="t4"), True, "T4: hq entity kept in koth"),
        (present("[all_modes]", "sd", game="t4"), True, "T4: [all_modes] survives every mode"),
        (present("vehicle", "tdm", game="t4"), True, "T4: vehicle kept when vehicles_enabled=True"),
        (present("vehicle", "tdm", game="t4", vehicles_enabled=False), False, "T4: vehicle dropped when vehicles_enabled=False"),
        (present("airdrop_pallet", "tdm", game="t4"), False, "T4: IW5 airdrop_pallet is NOT auto-kept in WaW"),
        (present(None, "twar", game="t4"), True, "T4: untagged entity always survives"),
    ]
    for got, want, what in checks:
        if got != want:
            print(f"FAIL logic: {what}: {got}"); bad += 1
    for fn_call, label in [
        (lambda: kept("nope"), "IW5 unknown mode refused"),
        (lambda: kept("war", game="t4"), "T4 refuses IW5 'war' mode name"),
        (lambda: kept("tdm", game="bogus"), "unknown game refused"),
    ]:
        try:
            fn_call()
            print(f"FAIL logic: {label} was not refused"); bad += 1
        except (KeyError, ValueError):
            pass
    # Synthetic vehicle_descriptor test (known-good + known-bad)
    syn_ents = [
        {"classname": "script_vehicle", "origin": "0 0 0", "script_gameobjectname": "vehicle"},
        {"classname": "script_vehicle", "origin": "500 0 0", "script_gameobjectname": "vehicle"},
        {"classname": "script_origin", "targetname": "vehicle_descriptor", "origin": "10 0 100", "script_gameobjectname": "tdm"},
        {"classname": "script_origin", "targetname": "vehicle_descriptor", "origin": "490 0 100", "script_gameobjectname": "dom"},
    ]
    k_dom, r_dom = filter_t4_vehicles(syn_ents, "dom")
    k_off, r_off = filter_t4_vehicles(syn_ents, "dom", vehicles_enabled=False)
    if len(k_dom) != 1 or k_dom[0]["origin"] != "500 0 0" or len(r_dom) != 1 or len(k_off) != 0 or len(r_off) != 2:
        print(f"FAIL logic: synthetic vehicle_descriptor filter mismatch"); bad += 1
    print(f"logic: {len(checks) + 4 - bad} of {len(checks) + 4} ok")

    rows = verify()
    for what, ok, detail in rows:
        print(f"  {'ok  ' if ok else 'FAIL'} {what}: {detail}")
        bad += 0 if ok else 1
    # IW5 mutant: a list missing one tag is caught
    saved = KEPT["sd"]
    KEPT["sd"] = ["sd", "bombzone"]
    try:
        caught = any(w.startswith("sd ") and not ok for w, ok, _d in verify())
    finally:
        KEPT["sd"] = saved
    print(f"  {'ok  ' if caught else 'FAIL'} mutant (iw5): sd without 'blocker' is {'caught' if caught else 'MISSED'}")
    bad += 0 if caught else 1

    # WaW / T4 source pins + mutant
    t4_rows = verify_t4()
    for what, ok, detail in t4_rows:
        print(f"  {'ok  ' if ok else 'FAIL'} {what}: {detail}")
        bad += 0 if ok else 1
    saved_t4 = T4_KEPT["sd"]
    T4_KEPT["sd"] = ["sd", "bombzone"]
    try:
        caught_t4 = any(w.startswith("t4/sd ") and not ok for w, ok, _d in verify_t4())
    finally:
        T4_KEPT["sd"] = saved_t4
    print(f"  {'ok  ' if caught_t4 else 'FAIL'} mutant (t4): sd without 'blocker' is {'caught' if caught_t4 else 'MISSED'}")
    bad += 0 if caught_t4 else 1

    print(f"selftest: {'OK, every IW5 and T4 list agrees with the script the game runs' if not bad else str(bad) + ' failure(s)'}")
    return bad


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(1 if selftest() else 0)
    game = "t4" if "--t4" in sys.argv else "iw5"
    table = T4_KEPT if game == "t4" else KEPT
    src = T4_SOURCE if game == "t4" else SOURCE
    for m in sorted(table):
        print(f"{game}:{m:8s} {src[m]:9s} {sorted(kept(m, game=game))}")
