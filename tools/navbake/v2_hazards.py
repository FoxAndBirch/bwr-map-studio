"""Clean-Slate Plan v2 Component 0: Shared Deterministic Offline Hazard & IW5 Fall-Damage Wrapper.

Plan: docs/plans/navmesh-v2-wow-moves.md.
Shared by BOTH Layer 1 (0 HP fall damage, 0 trigger_hurt) and Layer 2 (<= 15 HP, 0 trigger_hurt).

Binary truth read to the end in iw5mp.exe (DB3, sha256 db3e87dc...):
  - Fall damage (`pm_landing` 0x41e6b0 -> 0x41e610 -> `client_event` 0x4f7c78 -> `G_Damage` 0x503a50):
    * `bg_fallDamageMinHeight` (0x418513) & `bg_fallDamageMaxHeight` (0x418546) are registered and NEVER read.
    * `0x41e6b0` loads compiled-in `128.0f` (0x7fc838) and `300.0f` (0x7e5828).
    * `h_eff = single_tick_dz + v0^2 / (2 * g)` (`v0 = pml+0x7c`, `g = ps+0x58 = 800`, `dz = pml+0x70 - ps+0x24`).
    * `0x41e610`: returns 0 unless `h_eff >= 128.0`, `(surfaceFlags & 0x1 SURF_NODAMAGE) == 0`, `pm_type < 8`.
      `max_pct = 10` if `(surfaceFlags & 0x1000 SURF_SOFT)` else `100`.
      If `h_eff >= 300.0`: `pct = max_pct`, else `pct = int(((h_eff - 128.0) / 172.0) * max_pct)` (`_ftol2_sse` 0x732f00).
    * Emits event `0x93 + surfType` (STRICT range `0x93..0xB1`, `ev - 0x93 <= 0x1e`, NOT `0xB3`!) with
      `parm = pct | (0x80 if SURF_SOFT else 0)`.
    * `0x4f7c78..0x4f7ccb` (`MOD_FALLING = 11`):
      `f = float32(float64(parm & 0x7f) * 0.01)`, if `f > 0`: `hp = int(float32(f * float(max_health)))` (`client+0x1a4 = 100`).
    * PRIMARY TRUTH: s1host's native `EV_FALL_DAMAGE` (`0x93..0xB1`, `parm & 0x7f`) drained every tick via
      `step_batch(..., return_all=True)`, so `SURF_NODAMAGE` (0x1) and `SURF_SOFT` (0x1000) never false-positive.
    * DIAGNOSTIC ONLY: per-tick kinematic `h_eff = single_tick_dz + prev_vz^2 / (2*g)` + `pm_flags & 0x80`
      cross-check (never overrides native `EV_FALL_DAMAGE` with `max()`).
  - Trigger volumes (`0x53b670`, `0x543290`, `0x543300`, `0x5433e0` via `tools/plugin/navmeasure_triggers.py`):
    * Exact `MapTriggers` `?N` hulls + slabs for `trigger_hurt` (dmg > 0), `radiation`, `*minefield*`,
      plus `trigger_underwater` (eye point test scaled by stance).
    * Stance-aware vertical capsule from `st["stance_bits"]` (`ps+0xf8`):
      - `stance_bits & 0x8` -> PRONE:  box `((-15,-15,0),(15,15,30))`, eye `11.0 u`
      - `stance_bits & 0x4` -> CROUCH: box `((-15,-15,0),(15,15,50))`, eye `40.0 u`
      - else                -> STAND:  box `((-15,-15,0),(15,15,70))`, eye `60.0 u`
    * Map kill-plane fallback: `kill_plane_z = min_floor_z - 512.0` (IW5 has no worldspawn `min_z` key).

Usage:
  python tools/navbake/v2_hazards.py --selftest
  python tools/navbake/v2_hazards.py --map mp_highrise
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import struct
import sys
import tempfile
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
PLUGIN_DIR = REPO / "tools" / "plugin"
if str(PLUGIN_DIR) not in sys.path:
    sys.path.insert(0, str(PLUGIN_DIR))

import navmeasure_triggers as nt  # noqa: E402

# Exact IW5 (DB3) fall-damage constants
FALL_EV_LO = 0x93
FALL_EV_HI = 0xB1  # strict: 0x4f7c78 add edi,-0x93; cmp edi,0x1e; ja -> 0x93..0xB1 (NOT 0xB3!)
FALL_MIN_H = 128.0  # 0x7fc838
FALL_MAX_H = 300.0  # 0x7e5828
FALL_SPAN_H = 172.0
GRAVITY = 800.0
STAT_MAX_HEALTH = 100

SURF_NODAMAGE = 0x1
SURF_SOFT = 0x1000
PMF_FALL_SLOWDOWN = 0x80
NONE_ENT = 2047

# Exact IW5 stance bounds (0x41f4d0 / docs/engine/body-and-traces.md)
STANCE_STAND = ((-15.0, -15.0, 0.0), (15.0, 15.0, 70.0))
STANCE_CROUCH = ((-15.0, -15.0, 0.0), (15.0, 15.0, 50.0))
STANCE_PRONE = ((-15.0, -15.0, 0.0), (15.0, 15.0, 30.0))

EYE_STAND = 60.0
EYE_CROUCH = 40.0
EYE_PRONE = 11.0

BODY_R = 15.0
MAX_BODY_H = 70.0
KILL_PLANE_OFFSET = 512.0

REFERENCE_ZIPS = {
    "mp_highrise": PLUGIN_DIR / "reference" / "highrise-navmeasure-dump1-v1" / "dump.zip",
}

_DUMP_DIR_CACHE: dict[str, Path] = {}
_TRIGGERS_CACHE: dict[str, tuple[nt.Triggers, list[dict], list[dict], str]] = {}


def _f32(x: float) -> float:
    return struct.unpack("<f", struct.pack("<f", float(x)))[0]


def stance_geometry(stance_bits: int) -> tuple[tuple[tuple[float, float, float], tuple[float, float, float]], float, str]:
    """Return (box, eye_height, stance_name) from IW5 ps+0xf8 stance_bits."""
    sb = int(stance_bits)
    if sb & 0x8:
        return STANCE_PRONE, EYE_PRONE, "prone"
    if sb & 0x4:
        return STANCE_CROUCH, EYE_CROUCH, "crouch"
    return STANCE_STAND, EYE_STAND, "stand"


def iw5_fall_damage_pct(h_eff: float, surface_flags: int = 0, pm_type: int = 0) -> int:
    """Exact IW5 0x41e610 fall-damage percentage (0..100)."""
    if int(pm_type) >= 8:
        return 0
    if int(surface_flags) & SURF_NODAMAGE:
        return 0
    if h_eff < FALL_MIN_H:
        return 0
    max_pct = 10 if (int(surface_flags) & SURF_SOFT) else 100
    if h_eff >= FALL_MAX_H:
        return max_pct
    return int(((float(h_eff) - FALL_MIN_H) / FALL_SPAN_H) * float(max_pct))


def iw5_pct_to_hp(dmg_pct: int, max_health: int = STAT_MAX_HEALTH) -> int:
    """Exact IW5 0x4f7c93..0x4f7ccb float32 HP conversion for MOD_FALLING."""
    pct = int(dmg_pct) & 0x7F
    if pct <= 0 or max_health <= 0:
        return 0
    frac = _f32(float(pct) * 0.01)
    if frac <= 0.0:
        return 0
    return int(_f32(frac * float(max_health)))


def iw5_fall_damage_hp(h_eff: float, surface_flags: int = 0, max_health: int = STAT_MAX_HEALTH, pm_type: int = 0) -> int:
    """Exact IW5 fall-damage HP loss from effective fall height `h_eff` and surface flags."""
    return iw5_pct_to_hp(iw5_fall_damage_pct(h_eff, surface_flags=surface_flags, pm_type=pm_type), max_health=max_health)


def step_fall_damage(step: dict, max_health: int = STAT_MAX_HEALTH) -> tuple[int, list[dict]]:
    """Extract native IW5 EV_FALL_DAMAGE (0x93..0xB1) HP loss from a single unpacked s1client step."""
    hp_total = 0
    ev_list: list[dict] = []
    for ev, parm in zip(step.get("events", ()), step.get("parms", ())):
        ev_i = int(ev)
        if FALL_EV_LO <= ev_i <= FALL_EV_HI:
            parm_i = int(parm)
            pct = parm_i & 0x7F
            is_soft = bool(parm_i & 0x80)
            hp = iw5_pct_to_hp(pct, max_health=max_health)
            hp_total += hp
            ev_list.append(
                dict(
                    ev=ev_i,
                    surf_type=ev_i - FALL_EV_LO,
                    dmg_pct=pct,
                    is_soft=is_soft,
                    hp=hp,
                )
            )
    return hp_total, ev_list


def _cache_root() -> Path:
    preferred = Path(os.environ.get("BWR_TRIGGER_DUMPS", "."))
    try:
        preferred.mkdir(parents=True, exist_ok=True)
        return preferred
    except OSError:
        fb = Path(tempfile.gettempdir()) / "codlab-trigger-dumps"
        fb.mkdir(parents=True, exist_ok=True)
        return fb


def cached_dump_dir(mapname: str) -> Path | None:
    """Return the map's navmeasure dump folder, extracting reference zips ONCE into a persistent cache."""
    if mapname in _DUMP_DIR_CACHE:
        p = _DUMP_DIR_CACHE[mapname]
        if p.exists():
            return p

    reg_path = HERE / "dumpmaps.json"
    if reg_path.exists():
        reg = json.loads(reg_path.read_text(encoding="utf-8"))
        if mapname in reg and reg[mapname].get("dump"):
            rel_folder = Path(reg[mapname]["dump"]["folder"])
            d = REPO / rel_folder
            if d.exists():
                _DUMP_DIR_CACHE[mapname] = d
                return d
            dumps_env = os.environ.get("BWR_DUMPS_DIR")
            if dumps_env:
                alt = Path(dumps_env) / rel_folder.parent.name / rel_folder.name
                if alt.exists():
                    _DUMP_DIR_CACHE[mapname] = alt
                    return alt
            _DUMP_DIR_CACHE[mapname] = d
            return d

    zpath = REFERENCE_ZIPS.get(mapname)
    if zpath is not None and zpath.exists():
        zsha = hashlib.sha256(zpath.read_bytes()).hexdigest()[:16]
        target = _cache_root() / f"{mapname}-{zsha}"
        stamp = target / ".extracted-ok"
        if not stamp.exists():
            tmp = target.parent / f".tmp-{mapname}-{zsha}-{os.getpid()}"
            if tmp.exists():
                shutil.rmtree(tmp, ignore_errors=True)
            tmp.mkdir(parents=True, exist_ok=True)
            with zipfile.ZipFile(zpath) as zf:
                zf.extractall(tmp)
            (tmp / ".extracted-ok").write_text(zsha + "\n", encoding="utf-8", newline="\n")
            try:
                if not target.exists():
                    tmp.rename(target)
                else:
                    shutil.rmtree(tmp, ignore_errors=True)
            except OSError:
                shutil.rmtree(tmp, ignore_errors=True)
                if not stamp.exists():
                    raise
        _DUMP_DIR_CACHE[mapname] = target
        return target

    return None


def _collect_hazard_triggers(T: nt.Triggers) -> tuple[list[dict], list[dict]]:
    """Collect all damaging trigger_hurt, radiation, minefield, and trigger_underwater entities."""
    hurts: list[dict] = []
    for t in T.hurts():
        try:
            dmg = float(t["keys"].get("dmg", "5"))
        except ValueError:
            dmg = 5.0
        if dmg > 0.0:
            hurts.append(t)

    water = [
        t
        for t in T.ents
        if t["classname"].startswith("trigger_multiple")
        and (t["keys"].get("targetname") or t["keys"].get("1673")) == "trigger_underwater"
    ]

    hurts += [
        t
        for t in T.ents
        if t["classname"].startswith("trigger_multiple")
        and (t["keys"].get("targetname") or t["keys"].get("1673")) == "radiation"
    ]

    seen = {id(t) for t in hurts}
    hurts += [
        t
        for t in T.ents
        if t["classname"].startswith("trigger")
        and id(t) not in seen
        and "minefield" in str(t["keys"].get("targetname") or t["keys"].get("1673") or "")
    ]
    return hurts, water


class HazardEvaluator:
    """Deterministic offline hazard evaluator: BSP triggers + stance capsules + kill-plane + IW5 fall damage."""

    def __init__(
        self,
        triggers: nt.Triggers,
        hurts: list[dict],
        water: list[dict],
        source: str,
        min_floor_z: float | None = None,
        kill_plane_offset: float = KILL_PLANE_OFFSET,
    ):
        self.T = triggers
        self.hurts = [t for t in hurts if len(triggers.hulls(t)) > 0]
        self.water = [t for t in water if len(triggers.hulls(t)) > 0]
        self.source = source
        self.min_floor_z = float(min_floor_z) if min_floor_z is not None else None
        self.kill_plane_z = (self.min_floor_z - float(kill_plane_offset)) if self.min_floor_z is not None else None

        # Conservative standing-height prefilter AABBs (strict superset for STAND 70 / CROUCH 50 / PRONE 30)
        self.hurt_boxes: list[tuple[float, float, float, float, float, float]] = []
        for t in self.hurts:
            lo, hi = zip(*(nt.world_box(t, h) for h in triggers.hulls(t)))
            lo3 = [min(v[i] for v in lo) for i in range(3)]
            hi3 = [max(v[i] for v in hi) for i in range(3)]
            self.hurt_boxes.append(
                (lo3[0] - BODY_R, lo3[1] - BODY_R, lo3[2] - MAX_BODY_H, hi3[0] + BODY_R, hi3[1] + BODY_R, hi3[2])
            )

        self.water_boxes: list[tuple[float, float, float, float, float, float]] = []
        for t in self.water:
            lo, hi = zip(*(nt.world_box(t, h) for h in triggers.hulls(t)))
            lo3 = [min(v[i] for v in lo) for i in range(3)]
            hi3 = [max(v[i] for v in hi) for i in range(3)]
            self.water_boxes.append(
                (lo3[0], lo3[1], lo3[2] - EYE_STAND, hi3[0], hi3[1], hi3[2] - EYE_PRONE)
            )

    @classmethod
    def for_map(cls, mapname: str, min_floor_z: float | None = None) -> "HazardEvaluator":
        """Load cached BSP MapTriggers for `mapname`. Raises FileNotFoundError if dump is missing."""
        cached = _TRIGGERS_CACHE.get(mapname)
        if cached is None:
            d = cached_dump_dir(mapname)
            if d is None:
                raise FileNotFoundError(f"{mapname}: no navmeasure dump or reference zip found")
            T = nt.Triggers.from_dump(d)
            hurts, water = _collect_hazard_triggers(T)
            cached = (T, hurts, water, str(d))
            _TRIGGERS_CACHE[mapname] = cached
        T, hurts, water, src = cached
        return cls(T, hurts, water, src, min_floor_z=min_floor_z)

    def _point_inside_trigger(self, t: dict, p: tuple[float, float, float]) -> bool:
        lp = (p[0] - t["origin"][0], p[1] - t["origin"][1], p[2] - t["origin"][2])
        for mid, half, _contents, ns, fs in self.T.hulls(t):
            if (
                abs(lp[0] - mid[0]) < half[0]
                and abs(lp[1] - mid[1]) < half[1]
                and abs(lp[2] - mid[2]) < half[2]
            ):
                if all(
                    abs(nt._dot(dr, lp) - sm) < sh
                    for dr, sm, sh in t["set"]["slabs"][fs : fs + ns]
                ):
                    return True
        return False

    def point_hazard(self, origin, stance_bits: int = 0) -> dict | None:
        """Check whether a body at feet `origin` with `stance_bits` hits a kill-plane, trigger_hurt, or underwater."""
        x, y, z = float(origin[0]), float(origin[1]), float(origin[2])
        box, eye_h, stance_name = stance_geometry(stance_bits)

        if self.kill_plane_z is not None and z < self.kill_plane_z:
            return dict(
                kind="kill_plane",
                trigger="kill_plane_z",
                dmg="lethal",
                stance=stance_name,
                origin=[round(x, 2), round(y, 2), round(z, 2)],
                kill_plane_z=round(self.kill_plane_z, 2),
            )

        for (x0, y0, z0, x1, y1, z1), t in zip(self.hurt_boxes, self.hurts):
            if x0 <= x <= x1 and y0 <= y <= y1 and z0 <= z <= z1:
                if self.T.body_touches(t, (x, y, z), box=box):
                    return dict(
                        kind=t["classname"] or "trigger_hurt",
                        trigger=t["name"],
                        dmg=t["keys"].get("dmg", "5"),
                        stance=stance_name,
                        origin=[round(x, 2), round(y, 2), round(z, 2)],
                    )

        for (x0, y0, z0, x1, y1, z1), t in zip(self.water_boxes, self.water):
            if x0 <= x <= x1 and y0 <= y <= y1 and z0 <= z <= z1:
                if self._point_inside_trigger(t, (x, y, z + eye_h)):
                    return dict(
                        kind="trigger_underwater",
                        trigger=t["name"],
                        dmg="drown",
                        stance=stance_name,
                        eye_h=eye_h,
                        origin=[round(x, 2), round(y, 2), round(z, 2)],
                    )

        return None

    def is_safe_point(self, origin, stance_bits: int = 0) -> bool:
        return self.point_hazard(origin, stance_bits=stance_bits) is None

    def evaluate_trajectory(
        self,
        steps: list[dict],
        start_idx: int = 0,
        end_idx: int | None = None,
        max_fall_hp: int = 0,
        max_health: int = STAT_MAX_HEALTH,
    ) -> dict:
        """Evaluate every tick in steps[start_idx : end_idx + 1] for BSP triggers, kill-plane, and native fall damage.

        - Native `EV_FALL_DAMAGE` (`0x93..0xB1`, `parm & 0x7f`) is PRIMARY fall-damage truth.
        - Per-tick kinematic `h_eff = single_tick_dz + prev_vz^2 / (2*g)` + `pm_flags & 0x80` is DIAGNOSTIC ONLY
          (never overrides native `EV_FALL_DAMAGE` with `max()`).
        """
        if not steps:
            return dict(
                ok=False,
                lethal_death=False,
                fail_reason="empty_steps",
                trigger_hits=0,
                first_hazard=None,
                fall_damage_hp=0,
                fall_events=[],
                kin_diag=dict(max_h_eff=0.0, max_kin_hp=0, saw_pmf_0x80=False, nodamage_or_soft_events=0),
            )

        hi = len(steps) - 1 if end_idx is None else min(len(steps) - 1, int(end_idx))
        lo = max(0, int(start_idx))

        trigger_hits = 0
        first_hazard = None
        fall_hp_total = 0
        all_fall_events: list[dict] = []

        max_h_eff = 0.0
        max_kin_hp = 0
        saw_pmf_0x80 = False
        nodamage_or_soft_events = 0

        for i in range(lo, hi + 1):
            cur = steps[i]
            hz = self.point_hazard(cur["origin"], stance_bits=cur.get("stance_bits", 0))
            if hz is not None:
                trigger_hits += 1
                if first_hazard is None:
                    first_hazard = dict(hz, tick=i)

            tick_hp, tick_evs = step_fall_damage(cur, max_health=max_health)
            if tick_evs:
                fall_hp_total += tick_hp
                for ev in tick_evs:
                    all_fall_events.append(dict(ev, tick=i))

            # Diagnostic-only per-tick kinematic check on air -> ground transitions (0x41e6b0)
            if i > lo:
                prev = steps[i - 1]
                prev_air = int(prev.get("ground_entity", NONE_ENT)) == NONE_ENT
                cur_gnd = int(cur.get("ground_entity", NONE_ENT)) != NONE_ENT and not (int(cur.get("pm_flags", 0)) & 12)
                if prev_air and cur_gnd:
                    single_tick_dz = max(0.0, float(prev["origin"][2]) - float(cur["origin"][2]))
                    prev_vz = float(prev.get("velocity", (0.0, 0.0, 0.0))[2])
                    if prev_vz < 0.0 or single_tick_dz > 0.0:
                        h_eff = single_tick_dz + (prev_vz * prev_vz) / (2.0 * GRAVITY)
                        kin_hp = iw5_fall_damage_hp(h_eff, surface_flags=0, max_health=max_health, pm_type=cur.get("pm_type", 0))
                        if h_eff > max_h_eff:
                            max_h_eff = h_eff
                        if kin_hp > max_kin_hp:
                            max_kin_hp = kin_hp
                        if kin_hp > 0 and tick_hp < kin_hp:
                            nodamage_or_soft_events += 1
                    if (int(cur.get("pm_flags", 0)) & PMF_FALL_SLOWDOWN) and not (int(prev.get("pm_flags", 0)) & PMF_FALL_SLOWDOWN):
                        saw_pmf_0x80 = True

        lethal_death = (trigger_hits > 0) or (fall_hp_total >= max_health)
        ok = (not lethal_death) and (fall_hp_total <= int(max_fall_hp))
        fail_reason = None
        if trigger_hits > 0:
            fail_reason = "LETHAL_DEATH"
        elif fall_hp_total >= max_health:
            fail_reason = "LETHAL_FALL"
        elif fall_hp_total > int(max_fall_hp):
            fail_reason = f"fall_damage_hp={fall_hp_total}>max={max_fall_hp}"

        return dict(
            ok=ok,
            lethal_death=lethal_death,
            fail_reason=fail_reason,
            trigger_hits=trigger_hits,
            first_hazard=first_hazard,
            fall_damage_hp=fall_hp_total,
            fall_events=all_fall_events,
            kin_diag=dict(
                max_h_eff=round(max_h_eff, 2),
                max_kin_hp=max_kin_hp,
                saw_pmf_0x80=saw_pmf_0x80,
                nodamage_or_soft_events=nodamage_or_soft_events,
            ),
        )

    def describe(self) -> dict:
        return dict(
            source=self.source,
            kill_plane_z=self.kill_plane_z,
            hurts=[
                dict(
                    name=t["name"],
                    classname=t["classname"],
                    dmg=t["keys"].get("dmg", "5"),
                    hulls=len(self.T.hulls(t)),
                    feet_z=[round(b[2], 1), round(b[5], 1)],
                )
                for t, b in zip(self.hurts, self.hurt_boxes)
            ],
            water=[
                dict(name=t["name"], hulls=len(self.T.hulls(t)))
                for t in self.water
            ],
        )


def _fake_triggers(models_a, hulls_a, slabs_a, ents):
    sets = {
        "A": {"models": list(models_a), "hulls": list(hulls_a), "slabs": list(slabs_a)},
        "B": {"models": [], "hulls": [], "slabs": []},
    }
    return nt.Triggers(sets, list(ents))


def selftest() -> int:
    """Fast offline both-way (KG + KB) unit selftest (0% heavy CPU, zero s1host launches)."""
    fails: list[str] = []

    def check(ok: bool, msg: str):
        if not ok:
            fails.append(msg)

    # 1. Exact IW5 fall-damage math (0x41e610 + 0x4f7c78)
    check(iw5_fall_damage_hp(127.99) == 0, "127.99u must be 0 HP")
    check(iw5_fall_damage_hp(128.0) == 0, "128.0u exact boundary -> int(0) = 0 HP")
    check(iw5_fall_damage_hp(129.73) == 1, "129.73u -> 1 HP")
    check(iw5_fall_damage_hp(214.0) == 50, "214.0u midpoint -> 50 HP")
    check(iw5_fall_damage_hp(300.0) == 100, "300.0u -> 100 HP")
    check(iw5_fall_damage_hp(450.0) == 100, "450.0u capped at 100 HP")
    check(iw5_fall_damage_hp(300.0, surface_flags=SURF_SOFT) == 10, "SURF_SOFT caps at 10 HP")
    check(iw5_fall_damage_hp(300.0, surface_flags=SURF_NODAMAGE) == 0, "SURF_NODAMAGE always 0 HP")
    check(iw5_fall_damage_hp(300.0, pm_type=8) == 0, "pm_type>=8 always 0 HP")

    # 2. Strict EV_FALL_DAMAGE range (0x93..0xB1, NOT 0xB3!) + primary vs diagnostic cross-check
    hp_lo, _ = step_fall_damage(dict(events=[0x93], parms=[15]))
    hp_hi, _ = step_fall_damage(dict(events=[0xB1], parms=[12]))
    hp_oob1, _ = step_fall_damage(dict(events=[0xB2], parms=[50]))
    hp_oob2, _ = step_fall_damage(dict(events=[0xB3], parms=[50]))
    hp_soft, evs_soft = step_fall_damage(dict(events=[0x95], parms=[0x80 | 10]))
    check(hp_lo == 15 and hp_hi == 12, f"0x93..0xB1 events parsed: {hp_lo}, {hp_hi}")
    check(hp_oob1 == 0 and hp_oob2 == 0, f"0xB2/0xB3 must NOT parse as fall damage: {hp_oob1}, {hp_oob2}")
    check(hp_soft == 10 and evs_soft[0]["is_soft"] is True, f"SURF_SOFT parm 0x80|10 -> 10 HP, soft=True: {hp_soft}")

    # Synthetic empty trigger world for trajectory fall-damage KG/KB tests
    t_empty = _fake_triggers([], [], [], [])
    hz_empty = HazardEvaluator(t_empty, [], [], "synthetic", min_floor_z=0.0)

    # KG: SURF_NODAMAGE landing with high prev_vz (-600 u/s -> h_eff=225 u) but NO EV_FALL_DAMAGE event!
    # Native EV_FALL_DAMAGE is primary -> MUST PASS (0 HP) with diagnostic flag set (no surface-blind max() false positive!)
    steps_nodmg = [
        dict(origin=(0.0, 0.0, 100.0), velocity=(0.0, 0.0, -600.0), ground_entity=NONE_ENT, pm_flags=0, stance_bits=0, events=[], parms=[]),
        dict(origin=(0.0, 0.0, 95.0), velocity=(0.0, 0.0, 0.0), ground_entity=2046, pm_flags=0, stance_bits=0, events=[], parms=[]),
    ]
    r_nodmg = hz_empty.evaluate_trajectory(steps_nodmg, max_fall_hp=0)
    check(r_nodmg["ok"] and r_nodmg["fall_damage_hp"] == 0 and r_nodmg["kin_diag"]["nodamage_or_soft_events"] == 1,
          f"KG SURF_NODAMAGE must pass without kinematic false-positive: {r_nodmg}")

    # KB (Layer 1) vs KG (Layer 2): SURF_SOFT 10 HP landing (prev_vz=-700, native ev=0x93 parm=0x80|10)
    steps_soft = [
        dict(origin=(0.0, 0.0, 100.0), velocity=(0.0, 0.0, -700.0), ground_entity=NONE_ENT, pm_flags=0, stance_bits=0, events=[], parms=[]),
        dict(origin=(0.0, 0.0, 95.0), velocity=(0.0, 0.0, 0.0), ground_entity=2046, pm_flags=0x80, stance_bits=0, events=[0x93], parms=[0x80 | 10]),
    ]
    r_soft_l1 = hz_empty.evaluate_trajectory(steps_soft, max_fall_hp=0)
    r_soft_l2 = hz_empty.evaluate_trajectory(steps_soft, max_fall_hp=15)
    check((not r_soft_l1["ok"]) and r_soft_l1["fall_damage_hp"] == 10, f"KB L1 must reject 10 HP soft fall: {r_soft_l1}")
    check(r_soft_l2["ok"] and r_soft_l2["fall_damage_hp"] == 10 and r_soft_l2["kin_diag"]["saw_pmf_0x80"],
          f"KG L2 must accept 10 HP soft fall (<=15 HP): {r_soft_l2}")

    # KB: Kill-plane fallback z < min_floor_z - 512.0
    steps_kp = [dict(origin=(0.0, 0.0, -513.0), velocity=(0.0, 0.0, -100.0), ground_entity=NONE_ENT, pm_flags=0, stance_bits=0, events=[], parms=[])]
    r_kp = hz_empty.evaluate_trajectory(steps_kp, max_fall_hp=15)
    check((not r_kp["ok"]) and r_kp["lethal_death"] and r_kp["first_hazard"]["kind"] == "kill_plane",
          f"KB kill_plane_z must trigger LETHAL_DEATH: {r_kp}")

    # 3. Stance-aware trigger capsules (STAND 70 / CROUCH 50 / PRONE 30) + water eyes (60 / 40 / 11)
    # Trigger hull spans z = 45..145 (mid=95, half=50), x/y = -100..100
    h_ceil = ((0.0, 0.0, 95.0), (100.0, 100.0, 50.0), 1, 0, 0)
    # Water hull spans z = 45..145
    t_st = _fake_triggers(
        [(1, 1, 0), (1, 1, 0)],
        [h_ceil, h_ceil],
        [],
        [
            {"classname": "trigger_hurt", "origin": "0 0 0", "model": "?0", "dmg": "100"},
            {"classname": "trigger_multiple", "origin": "300 0 0", "model": "?1", "targetname": "trigger_underwater"},
        ],
    )
    hz_st = HazardEvaluator(t_st, [t_st.ents[0]], [t_st.ents[1]], "synthetic_stance", min_floor_z=-100.0)
    # At feet z=0: STAND (0..70) touches z=45; CROUCH (0..50) touches z=45; PRONE (0..30) CLEARS z=45!
    check(hz_st.point_hazard((0.0, 0.0, 0.0), stance_bits=0) is not None, "KB STAND 70u must touch trigger at z=45")
    check(hz_st.point_hazard((0.0, 0.0, 0.0), stance_bits=4) is not None, "KB CROUCH 50u must touch trigger at z=45")
    check(hz_st.point_hazard((0.0, 0.0, 0.0), stance_bits=8) is None, "KG PRONE 30u must clear trigger at z=45")
    # At feet z=-10: STAND (-10..60) touches z=45; CROUCH (-10..40) CLEARS z=45!
    check(hz_st.point_hazard((0.0, 0.0, -10.0), stance_bits=0) is not None, "KB STAND at z=-10 touches z=45")
    check(hz_st.point_hazard((0.0, 0.0, -10.0), stance_bits=4) is None, "KG CROUCH at z=-10 clears z=45")
    # Underwater eye test at x=300, feet z=0 (water z=45..145): STAND eye=60 inside (KB), CROUCH eye=40 & PRONE eye=11 clear (KG)
    check(hz_st.point_hazard((300.0, 0.0, 0.0), stance_bits=0) is not None, "KB STAND eye 60u underwater at z=45")
    check(hz_st.point_hazard((300.0, 0.0, 0.0), stance_bits=4) is None, "KG CROUCH eye 40u clears water at z=45")
    check(hz_st.point_hazard((300.0, 0.0, 0.0), stance_bits=8) is None, "KG PRONE eye 11u clears water at z=45")

    # 3b. Defensive: empty-hull trigger entity must be filtered cleanly without ValueError
    t_zero = _fake_triggers([(1, 0, 0)], [], [], [{"classname": "trigger_hurt", "origin": "0 0 0", "model": "?0", "dmg": "100"}])
    hz_zero = HazardEvaluator(t_zero, t_zero.ents, [], "synthetic_zero_hull", min_floor_z=-100.0)
    check(len(hz_zero.hurts) == 0 and len(hz_zero.hurt_boxes) == 0 and hz_zero.is_safe_point((0.0, 0.0, 0.0)),
          "Empty-hull trigger entity must be skipped cleanly")

    # 4. Real map dumps: mp_dome (?14), mp_rust (?15), mp_highrise (?7/?9/?10/?29 + cached zip reuse)
    for mp, expected in (("mp_dome", ["?14"]), ("mp_rust", ["?15"]), ("mp_highrise", ["?10", "?29", "?7", "?9"])):
        ev = HazardEvaluator.for_map(mp, min_floor_z=0.0)
        got = sorted(t["name"] for t in ev.hurts if t["classname"] == "trigger_hurt")
        check(got == expected, f"{mp} trigger_hurt expected {expected}, got {got}")

    hr1 = HazardEvaluator.for_map("mp_highrise", min_floor_z=2400.0)
    hr2 = HazardEvaluator.for_map("mp_highrise", min_floor_z=2400.0)
    check(hr1.source == hr2.source and Path(hr1.source).exists(), "Highrise zip cache must reuse same dir cleanly")
    check(hr1.is_safe_point((-1596.31, 7288.73, 3002.12)), "KG Highrise overlook roof must be safe")
    pit = hr1.point_hazard((-1688.0, 6456.0, 2500.0))
    check(pit is not None and pit["trigger"] == "?9", f"KB Highrise crane pit z=2500 must hit ?9: {pit}")

    if fails:
        print("v2_hazards selftest FAIL:")
        for f in fails:
            print("  -", f)
        return 1
    print("v2_hazards selftest PASS: exact IW5 fall-dmg (0x93..0xB1 + SURF_NODAMAGE/SURF_SOFT KG/KB), stance capsules 70/50/30 + water eyes 60/40/11, kill_plane, Dome/Rust/Highrise cached triggers OK")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--map")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    if not a.map:
        ap.error("--map or --selftest required")
    hz = HazardEvaluator.for_map(a.map)
    print(json.dumps(dict(map=a.map, **hz.describe()), indent=2))


if __name__ == "__main__":
    main()
