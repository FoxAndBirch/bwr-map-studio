"""Trigger volumes ("?N" models) from a navmeasure DUMP, tested as iw5mp.exe (DB3) tests them.

    python tools/plugin/navmeasure_triggers.py DUMPDIR                 # every trigger_hurt, world boxes
    python tools/plugin/navmeasure_triggers.py DUMPDIR --feet x,y,z ...  # which triggers a standing body touches
    python tools/plugin/navmeasure_triggers.py --selftest

DUMPDIR is a collected run's navmeasure/ folder (or any folder holding the r1-dump.*.bin files).
Every DUMP since the first carries the three trigger sets; nothing new is needed from the DLL.

Read in iw5mp.exe (DB3), optimization 2026-11-05:
- Layout. MapEnts {name +0, entityString +4, numEntityChars +8, MapTriggers +0xc}.
  MapTriggers {count, models*, hullCount, hulls*, slabCount, slabs*}.
  TriggerModel (8) {u32 contents; u16 hullCount; u16 firstHull}.
  TriggerHull (32) {vec3 midPoint; vec3 halfSize; u32 contents; u16 slabCount; u16 firstSlab}.
  TriggerSlab (20) {vec3 dir; float midPoint; float halfSize}.
  Read at 0x53b670 (model), 0x53b650 (its set), 0x543300 (hull and slabs).
- "?N". The spawn parser (0x52b721) sets entity +0x8c = N and link type +0x101 = 3; "*N" sets
  link type 4, a brush model. N below set A's model count reads A (MapEnts at [root+0x98]),
  otherwise set B ([0x01C91880]) at N - countA (0x53b670). firstHull and firstSlab index the
  SAME set the model came from (0x53b650). The root's own set (+0xa4) is the stages' (0x687a00
  reads it through each stage's u16 at +0x10); when present it is set A's memory.
- Frame. Hulls are model-local. The point goes in as p - r.currentOrigin (+0x138) when every
  r.currentAngles (+0x144) is 0, rotated by the angles' axis otherwise (0x53ea60).
- POINT test (0x5433e0, used by point contents 0x57df20): OR of every hull's contents with
  |p - mid| < half on all three axes AND, for each slab, |dir . p - slab.mid| < slab.half. Strict.
- BODY test, which is what a touch is (G_TouchTriggers-like 0x4f7520 -> 0x4f7420 -> 0x573500,
  case 3 -> 0x543290):
  - the body is Bounds {mid = origin + r.box mid (+0x104), half = r.box half (+0x110)}, then
    r = max(half.x, half.y), half = (r, r, max(half.z, r));
  - 0x543290 makes it a vertical capsule: radius r, half-segment h = half.z - r, centre mid;
  - a hull is touched (0x542e40) when the bounds overlap strictly, |c - mid| < hull.half + body.half
    on all three axes (0x46df90), AND every slab passes |dir . c - slab.mid| < slab.half + r + |dir.z| h;
  - the trigger is touched when any of its hulls is. A rotated trigger goes through 0x542ef0
    instead, which this module does not model and refuses.
  A standing body, box (-15,-15,0)-(15,15,70), is r 15, h 20, centre feet + 35.
"""
import argparse
import glob
import math
import os
import re
import struct
import sys
import tempfile
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
STAND = ((-15.0, -15.0, 0.0), (15.0, 15.0, 70.0))

# Live entity strings name keys by script-string number on most maps, by name on some
# (Highrise, Favela). Numbers identified by their values: 1668 classname ("worldspawn",
# "trigger_hurt"), 1669 origin, 1670 model ("?N", "*N"), 1676 dmg (10000), 1677 angles.
KEYS = {"1668": "classname", "1669": "origin", "1670": "model", "1676": "dmg", "1677": "angles"}


class Refused(Exception):
    pass


def _arr(d, name):
    p = glob.glob(os.path.join(d, f"*.{name}.bin"))
    if len(p) != 1:
        raise Refused(f"{name}: expected one file in {d}, found {len(p)}")
    return Path(p[0]).read_bytes()


def _set(d, prefix):
    m, h, s = _arr(d, prefix + "_models"), _arr(d, prefix + "_hulls"), _arr(d, prefix + "_slabs")
    if len(m) % 8 or len(h) % 32 or len(s) % 20:
        raise Refused(f"{prefix}: sizes {len(m)}/{len(h)}/{len(s)} are not whole records")
    models = [struct.unpack_from("<IHH", m, 8 * i) for i in range(len(m) // 8)]
    hulls = [(struct.unpack_from("<3f", h, 32 * i), struct.unpack_from("<3f", h, 32 * i + 12),
              *struct.unpack_from("<IHH", h, 32 * i + 24)) for i in range(len(h) // 32)]
    slabs = [(struct.unpack_from("<3f", s, 20 * i), *struct.unpack_from("<2f", s, 20 * i + 12))
             for i in range(len(s) // 20)]
    for c, nh, fh in models:
        if fh + nh > len(hulls):
            raise Refused(f"{prefix}: a model's hulls {fh}+{nh} run past {len(hulls)}")
    for *_, ns, fs in hulls:
        if fs + ns > len(slabs):
            raise Refused(f"{prefix}: a hull's slabs {fs}+{ns} run past {len(slabs)}")
    return {"models": models, "hulls": hulls, "slabs": slabs}


def parse_entities(text):
    ents = []
    for block in re.findall(r"\{([^{}]*)\}", text):
        e = {}
        for k, v in re.findall(r'^\s*"?([^"\s]+)"?\s+"([^"]*)"', block, re.M):
            e[KEYS.get(k, k)] = v
        ents.append(e)
    return ents


def _vec(s):
    v = tuple(float(x) for x in s.split()) if s else (0.0, 0.0, 0.0)
    if len(v) != 3:
        raise Refused(f"not a vector: {s!r}")
    return v


class Triggers:
    def __init__(self, sets, ents):
        self.sets = sets
        self.ents = []
        for e in ents:
            mdl = e.get("model", "")
            if not mdl.startswith("?"):
                continue
            if "angle" in e or any(_vec(e.get("angles"))):
                raise Refused(f"{mdl} is rotated ({e.get('angles') or e.get('angle')}): 0x542ef0 is not modelled")
            n = int(mdl[1:])
            st, model = self.model_of(n)
            self.ents.append({"name": mdl, "n": n, "classname": e.get("classname", ""),
                              "origin": _vec(e.get("origin")), "set": st, "model": model, "keys": e})

    @classmethod
    def from_dump(cls, d):
        d = str(d)
        sets = {"A": _set(d, "trigger"), "B": _set(d, "trigger2")}
        text = _arr(d, "entity_string").split(b"\0")[0].decode("latin1")
        return cls(sets, parse_entities(text))

    def model_of(self, n):
        a, b = self.sets["A"], self.sets["B"]
        if n < len(a["models"]):
            return a, a["models"][n]
        if n - len(a["models"]) < len(b["models"]):
            return b, b["models"][n - len(a["models"])]
        raise Refused(f"?{n} is past both sets ({len(a['models'])} + {len(b['models'])})")

    @staticmethod
    def hulls(t):
        _, nh, fh = t["model"]
        return t["set"]["hulls"][fh:fh + nh]

    def point_contents(self, t, p):
        """0x5433e0 on world point p."""
        lp = tuple(p[i] - t["origin"][i] for i in range(3))
        got = 0
        for mid, half, contents, ns, fs in self.hulls(t):
            if not all(abs(lp[i] - mid[i]) < half[i] for i in range(3)):
                continue
            if all(abs(_dot(dr, lp) - sm) < sh for dr, sm, sh in t["set"]["slabs"][fs:fs + ns]):
                got |= contents
        return got

    def body_touches(self, t, origin, box=STAND):
        """0x4f7520's body, 0x543290's capsule, 0x542e40 per hull; origin = the feet."""
        mins, maxs = box
        bmid = tuple(origin[i] + (mins[i] + maxs[i]) / 2 for i in range(3))
        bh = [(maxs[i] - mins[i]) / 2 for i in range(3)]
        r = max(bh[0], bh[1])
        bh = (r, r, max(bh[2], r))
        h = bh[2] - r
        c = tuple(bmid[i] - t["origin"][i] for i in range(3))
        for mid, half, contents, ns, fs in self.hulls(t):
            if not all(abs(c[i] - mid[i]) < half[i] + bh[i] for i in range(3)):
                continue
            if all(abs(_dot(dr, c) - sm) < sh + r + abs(dr[2]) * h for dr, sm, sh in t["set"]["slabs"][fs:fs + ns]):
                return True
        return False

    def touched(self, feet, box=STAND, classname=None):
        return [t for t in self.ents if (classname is None or t["classname"] == classname)
                and self.body_touches(t, feet, box)]

    def hurts(self):
        return [t for t in self.ents if t["classname"] == "trigger_hurt"]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def world_box(t, hull):
    mid, half = hull[0], hull[1]
    return (tuple(t["origin"][i] + mid[i] - half[i] for i in range(3)),
            tuple(t["origin"][i] + mid[i] + half[i] for i in range(3)))


# ------------------------------------------------------------------ selftest
def _fake(models_a, hulls_a, slabs_a, models_b=(), hulls_b=(), slabs_b=(), ents=()):
    sets = {"A": {"models": list(models_a), "hulls": list(hulls_a), "slabs": list(slabs_a)},
            "B": {"models": list(models_b), "hulls": list(hulls_b), "slabs": list(slabs_b)}}
    return Triggers(sets, list(ents))


def selftest():
    fails = []

    def check(ok, what):
        print(("ok   " if ok else "FAIL ") + what)
        if not ok:
            fails.append(what)

    # A box hull 100 x 100 x 50 half-sizes at local (0,0,0); one entity at z -400.
    box = ((0.0, 0.0, 0.0), (100.0, 100.0, 50.0), 0x28000001, 0, 0)
    t = _fake([(0x28000001, 1, 0)], [box], [], ents=[{"classname": "trigger_hurt", "origin": "0 0 -400", "model": "?0"}])
    e = t.ents[0]
    check(t.point_contents(e, (0, 0, -400)) == 0x28000001, "a point at the hull's centre has its contents")
    check(t.point_contents(e, (0, 0, -350)) == 0, "a point exactly on the top face is OUTSIDE (strict, 0x543300)")
    check(t.point_contents(e, (0, 0, -350.01)) == 0x28000001, "a point 0.01 below the top is inside")
    # Standing body: centre feet + 35, half (15, 15, 35). Top of the hull is z -350.
    check(not t.body_touches(e, (0, 0, -350)), "a body standing exactly on the top does NOT touch (strict overlap, 0x46df90)")
    check(t.body_touches(e, (0, 0, -350.01)), "a body 0.01 lower touches")
    check(t.body_touches(e, (114.99, 0, -380)) and not t.body_touches(e, (115, 0, -380)),
          "sideways the body reaches 15 past the hull (r 15)")
    check(not t.body_touches(e, (0, 0, -520)) and t.body_touches(e, (0, 0, -519.99)),
          "from below the body's top (feet + 70) must pass the hull's bottom")
    check(t.touched((0, 0, -360), classname="trigger_hurt") == [e], "touched() returns the trigger")
    check(t.point_contents(e, (0, 0, -1024)) == 0 and not t.body_touches(e, (0, 0, -1024)), "far below: nothing")

    # A slab cuts the hull's +x+y corner: dir (0.7071, 0.7071, 0), mid 0, half 100.
    s = 0.70710678
    slabbed = ((0.0, 0.0, 0.0), (100.0, 100.0, 50.0), 1, 1, 0)
    t2 = _fake([(1, 1, 0)], [slabbed], [((s, s, 0.0), 0.0, 100.0)], ents=[{"classname": "trigger_hurt", "origin": "0 0 0", "model": "?0"}])
    e2 = t2.ents[0]
    check(t2.point_contents(e2, (90, 90, 0)) == 0, "the slab removes the corner a box test would keep")
    check(t2.point_contents(e2, (60, 60, 0)) == 1, "inside the slab (127.3 x 0.7071 = 84.9 < 100)")
    # The body's slab margin is r + |dir.z| h = 15 for a level slab: dir.c < 115.
    check(t2.body_touches(e2, (81, 81, -35)) and not t2.body_touches(e2, (82, 82, -35)),
          "a body reaches 15 past a level slab (dir.c 114.55 touches, 115.97 does not)")
    up = ((0.0, 0.0, 1.0), 0.0, 10.0)
    t3 = _fake([(1, 1, 0)], [((0.0, 0.0, 0.0), (100.0, 100.0, 100.0), 1, 1, 0)], [up],
               ents=[{"classname": "trigger_hurt", "origin": "0 0 0", "model": "?0"}])
    e3 = t3.ents[0]
    # Vertical slab: margin r + h = 35, so |c.z| < 45; c.z = feet + 35.
    check(t3.body_touches(e3, (0, 0, 9.99)) and not t3.body_touches(e3, (0, 0, 10)),
          "a vertical slab's margin is r + h = 35 (the capsule's half-height)")

    # ?N past set A reads set B at N - countA, with B's own hulls.
    tb = _fake([(1, 1, 0)], [box], [], [(2, 1, 0)], [((0.0, 0.0, 0.0), (8.0, 8.0, 8.0), 2, 0, 0)], [],
               ents=[{"classname": "trigger_multiple", "origin": "0 0 0", "model": "?1"}])
    eb = tb.ents[0]
    check(eb["model"] == (2, 1, 0) and tb.point_contents(eb, (7, 0, 0)) == 2 and tb.point_contents(eb, (9, 0, 0)) == 0,
          "?1 with one model in A reads B's model 0 and B's hull, not A's")
    for bad, why in (({"model": "?5", "origin": "0 0 0"}, "past both sets"),
                     ({"model": "?0", "origin": "0 0 0", "angles": "0 90 0"}, "rotated"),
                     ({"model": "?0", "origin": "0 0 0", "angle": "90"}, "rotated")):
        try:
            _fake([(1, 1, 0)], [box], [], ents=[bad])
            check(False, f"refuses {why}")
        except Refused as x:
            check(why in str(x), f"refuses {why}: {x}")
    # Numeric keys parse like named ones.
    ents = parse_entities('{\n1668 "trigger_hurt"\n1669 "4 5 -384"\n1670 "?13"\n1676 "10000"\n}\n'
                          '{\n"classname" "trigger_hurt"\n"origin" "1 2 3"\n"model" "?1"\n"dmg" "5000"\n}\n')
    check(ents[0] == {"classname": "trigger_hurt", "origin": "4 5 -384", "model": "?13", "dmg": "10000"}
          and ents[1]["dmg"] == "5000", "entity keys by number and by name read alike")

    # Real data: Highrise's DUMP (job 20261104-navmeasure-accept1, kept in reference/).
    ref = HERE / "reference" / "highrise-navmeasure-dump1-v1" / "dump.zip"
    with tempfile.TemporaryDirectory() as d:
        zipfile.ZipFile(ref).extractall(d)
        hr = Triggers.from_dump(d)
        hurts = {x["name"]: x for x in hr.hurts()}
        check(sorted(hurts) == ["?10", "?29", "?7", "?9"], f"Highrise's trigger_hurt are ?7 ?9 ?10 ?29 (NOTES): {sorted(hurts)}")
        check(len(hr.ents) == 31 == len(hr.sets["A"]["models"]), "Highrise: 31 ?N entities over 31 models in set A")
        nine = hurts["?9"]
        lo, hi = world_box(nine, hr.hulls(nine)[0])
        check((lo[2], hi[2]) == (-3504.0, 2560.0) and nine["keys"].get("dmg") == "5000",
              f"?9 spans z -3504..2560 under the roofs, dmg 5000: {lo[2]}..{hi[2]}")
        roof = (-1596.31, 7288.73, 3002.12)          # NOTES: where fjm3's climb stood a real bot
        check(hr.touched(roof, classname="trigger_hurt") == [], "a body on the overlook roof touches no trigger_hurt (known good)")
        check(hr.touched((-1688.0, 6456.0, 2500.0), classname="trigger_hurt") == [nine],
              "a body at z 2500 between the buildings touches ?9 (known bad)")
        check(hr.touched((-1688.0, 6456.0, 2560.0), classname="trigger_hurt") == [],
              "feet exactly at ?9's top do not touch it")
    print(f"{'FAILED ' + str(len(fails)) if fails else 'ALL PASS'}")
    return 1 if fails else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dump", nargs="?")
    ap.add_argument("--feet", nargs="*", default=[], help="x,y,z feet points for a standing body")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.dump:
        ap.error("a DUMPDIR or --selftest")
    t = Triggers.from_dump(a.dump)
    print(f"set A {len(t.sets['A']['models'])} models, set B {len(t.sets['B']['models'])}; {len(t.ents)} ?N entities")
    for x in t.hurts():
        print(f"{x['name']} trigger_hurt origin {x['origin']} dmg {x['keys'].get('dmg')} spawnflags {x['keys'].get('spawnflags', x['keys'].get('1671'))}")
        for hull in t.hulls(x):
            lo, hi = world_box(x, hull)
            print(f"   hull {tuple(round(v, 2) for v in lo)} .. {tuple(round(v, 2) for v in hi)}  slabs {hull[3]}")
    for s in a.feet:
        p = tuple(float(v) for v in s.split(","))
        print(f"feet {p}: touches {[(x['name'], x['classname']) for x in t.touched(p)]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
