"""Which map entities a game mode keeps: the one source for the bake's per-mode objective blocks (row bake-mode-objects)
and the Viewer's props layer (row viewer-props-layer), so the floor and the picture cannot disagree (spec).

    from gameobjects import KEPT, ALWAYS, kept, present
    present("dom onslaught", "war")   # False: an entity tagged so is deleted when War runs
    python tools/navbake/gameobjects.py --selftest   # the logic, then EVERY list pinned to the running source

THE RULE (maps/mp/gametypes/_gameobjects.gsc main(), the RUNNING copy: patch_mp.ff script 852, decompiled; byte for
byte the checkout's): main( list ) first appends "airdrop_pallet" to the mode's list, then deletes every entity that HAS
a script_gameobjectname none of whose space-separated words is in the list. An entity with no script_gameobjectname is
never touched by this rule. Each mode passes its own list from its main(), just before the call.

THE LISTS, read 11-10 by nav, each from the script the game RUNS: english/patch_mp.ff overrides 13 gametype scripts by
name (NOTES, "The running gametype scripts are patch_mp.ff's"); the other modes run common_mp.ff's copy, which is the
stock GSC checkout (IW5_GSC_CHECKOUT). level.gametype in a list is the mode's own name.
A mode not named here is unknown: kept() refuses it rather than guess.
"""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ALWAYS = ["airdrop_pallet"]          # _gameobjects main()'s first line appends it to every mode's list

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

#: where each list was read: "patch_mp" (english/patch_mp.ff, extracted and decompiled) or "checkout" (common_mp's copy)
SOURCE = {m: ("patch_mp" if m in ("sab", "sd", "dd", "ctf", "conf", "dm", "tdef", "grnd", "tjugg", "infect", "gun", "jugg",
                                  "oic") else "checkout") for m in KEPT}

import os
PATCH_MP = Path(os.environ.get("IW5_GAME_DIR", str(Path.home() / "Documents" / "plutonium" / "iw5"))) / "zone/english/patch_mp.ff"
CHECKOUT = Path(os.environ.get("IW5_GSC_CHECKOUT", str(Path.home() / "Downloads" / "Plutonium-IW5-GSC-master" / "maps" / "mp" / "gametypes")))
REPO = Path(__file__).resolve().parents[2]
GSC_TOOL = REPO / "tools/gsc/gsc-tool.exe"
GAMEOBJECTS_SCRIPT = "852"           # _gameobjects in patch_mp, by numeric id


def kept(mode):
    """The set of tags mode keeps, airdrop_pallet included. An unknown mode is refused."""
    if mode not in KEPT:
        raise KeyError(f"gameobjects: no list read for mode {mode!r}; known: {sorted(KEPT)}")
    return set(KEPT[mode]) | set(ALWAYS)


def present(gameobjectname, mode):
    """Does an entity with this script_gameobjectname survive when mode runs? None (no name) always does."""
    if gameobjectname is None:
        return True
    return bool(set(gameobjectname.split()) & kept(mode))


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


def decompile_patch_mp(names, work):
    """{name: decompiled text} for scripts out of patch_mp.ff (tools/zone_scripts.py, then gsc-tool)."""
    out = {}
    for n in names:
        r = subprocess.run([sys.executable, "-B", str(REPO / "tools/zone_scripts.py"), str(PATCH_MP), str(work), n],
                           capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(f"zone_scripts refused {n}: {(r.stdout + r.stderr).strip()[-200:]}")
        gscbin = work / (n + ".gscbin")
        r = subprocess.run([str(GSC_TOOL), "-m", "decomp", "-g", "iw5", "-s", "pc", str(gscbin)], capture_output=True,
                           text=True, cwd=work)
        dec = next(iter((work / "decompiled").rglob(Path(n).name + ".gsc")), None)
        if r.returncode or dec is None:
            raise RuntimeError(f"gsc-tool could not decompile {n}: {(r.stdout + r.stderr).strip()[-200:]}")
        out[n] = dec.read_text(errors="replace")
    return out


def verify():
    """[(what, ok, detail)] for every list against the running source, and for _gameobjects' rule itself."""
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


def selftest():
    bad = 0
    checks = [
        (present("dom onslaught", "war"), False, "a Domination flag is deleted in War"),
        (present("dom onslaught", "dom"), True, "and kept in Domination"),
        (present("sab", "sab"), True, "a Sabotage site is kept in Sabotage"),
        (present("sab", "dom"), False, "and deleted in Domination"),
        (present("airdrop_pallet", "dm"), True, "airdrop pallets stay in every mode"),
        (present("bombzone", "sd"), True, "S&D keeps its bombzones"),
        (present("blocker", "dd"), True, "Demolition keeps blockers"),
        (present(None, "war"), True, "an untagged entity is never touched"),
        (present("ctf dm sab sd tdm", "tdef"), True, "a multi-word name survives on any word (tdm, in tdef's list)"),
    ]
    for got, want, what in checks:
        if got != want:
            print(f"FAIL logic: {what}: {got}"); bad += 1
    try:
        kept("nope"); print("FAIL logic: an unknown mode was not refused"); bad += 1
    except KeyError:
        pass
    print(f"logic: {len(checks) + 1 - bad} of {len(checks) + 1} ok")
    rows = verify()
    for what, ok, detail in rows:
        print(f"  {'ok  ' if ok else 'FAIL'} {what}: {detail}")
        bad += 0 if ok else 1
    # the pin must be able to fail: a list missing one tag is caught
    saved = KEPT["sd"]
    KEPT["sd"] = ["sd", "bombzone"]
    try:
        caught = any(w.startswith("sd ") and not ok for w, ok, _d in verify())
    finally:
        KEPT["sd"] = saved
    print(f"  {'ok  ' if caught else 'FAIL'} mutant: sd without 'blocker' is {'caught' if caught else 'MISSED'}")
    bad += 0 if caught else 1
    print(f"selftest: {'OK, every list agrees with the script the game runs' if not bad else str(bad) + ' failure(s)'}")
    return bad


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(1 if selftest() else 0)
    for m in sorted(KEPT):
        print(f"{m:8s} {SOURCE[m]:9s} {sorted(kept(m))}")
