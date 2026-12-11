"""The body's flight as bots ship with it: the Bot Tick Fix steps every bot command in 3 ms pieces.

Measured 2026-11-04 in the engine's own Pmove (navmeasure MOVE, DLL 71700c32, job ownerjumps2, row
"apex 3 ms"; fit residual 0.04 u over 248 steps): the takeoff's vertical speed is 248.5 u/s and it falls
by EXACTLY 2 u/s on every 3 ms command, the 2.4 that g_gravity 800 asks for being cut to a whole number
by the per-command velocity snap. So the flight is a parabola under an effective 666.67, apex 46.43 u,
744 ms back to the takeoff's height. At 50 ms commands (no tick fix) the step is 40 u/s, gravity 800,
apex 38.99 (row "apex 50 ms"; optimization's accept3 read 38.99 and 46.43 the same way).

A fall of H lands at the speed a fall of H * 666.67 / 800 has under 800, which is what the engine's
damage reads (NOTES "A landing's damage is taken from its speed": none below 128, lethal at 300), so
under the tick fix damage starts near 154 u and death near 360 u.
"""
import math
import struct

STEP_MS = 3
V0 = 248.5                      # takeoff vertical speed, u/s
G = 2.0 / (STEP_MS / 1000.0)    # 666.67: 2 u/s lost every 3 ms command
ARC_APEX = V0 * V0 / (2.0 * G)  # 46.3: this arc's own peak (the engine's 3 ms MOVE rows measured 46.43)
# APEX is the LIVE tick-fixed jump (11-10, spec): 18 of 18 free jumps in tick-fixed go and tour jobs peaked at exactly
# 45.55 u above takeoff (bots_step_ms 3; NAVGO/NAVTOUR body rows at 50 ms; run folders 20261110T001618-A (2 jumps),
# T041936-A (3), T041936-B (9), T054534-A (1), T064930-A (1), T065722-A (2)), where navmeasure's 3 ms rows give 46.43 and no tick
# fix gives 38.99. Highrise hop 501 (+46) landed in 14/14 engine rows and missed live at +45.55. Every rise ceiling reads
# APEX; the arc above (V0, G, feet_at) stays the engine's 3 ms stepping, 0.67 u over APEX at its peak.
# 11-10 (spec, optimization's 20261110js3-mp_derail-jumpstep, jumpstep_read.py exit 0): the live stepping (sixteen 3 ms
# pieces and a 2 ms one per 50 ms frame) tops at 45.637, and 45.550 at its highest frame end; pure 3 ms at 46.428. So APEX
# is the true top, 45.64, which collision sees per piece; 45.55 (8f8840903) was the frame-end sample the body rows read
APEX = 45.64
ENGINE_G = 800.0
DAMAGE_FROM, DAMAGE_LETHAL = 128.0, 300.0   # fall heights under ENGINE_G (NOTES)


def feet_at(t):
    """Feet height above the takeoff t seconds after the jump."""
    return V0 * t - 0.5 * G * t * t


def fall_damage(height):
    """Health lost by a fall of `height` (0 when none, 100 or more is death), at the shipping stepping:
    the landing speed of a fall under G read back as a fall under the engine's 800."""
    h = height * G / ENGINE_G
    if h <= DAMAGE_FROM:
        return 0
    return int((h - DAMAGE_FROM) / (DAMAGE_LETHAL - DAMAGE_FROM) * 100.0)


LETHAL_FALL = DAMAGE_LETHAL * ENGINE_G / G     # 360 u: the first fall that kills


# THE WALK, reconstructed analytically from the engine movement equations, then checked
# against live rows by tools/navbake/walk_check.py. In the walk's order on each piece of the LIVE stepping (sixteen 3 ms
# pieces and a 2 ms one per 50 ms frame, the stepping physics.APEX was learned on):
# - friction 0x41d7b0: drop = max(speed, 100) x 5.5 x T (550 u/s a second below 100), x the jump slowdown's factor
#   while it runs; the friction and stopspeed settings are never read (NOTES, 2026-10-22);
# - accelerate 0x41d950, Quake 3's WITH A FLOOR (NOTES "Acceleration: what each caller hands 0x41d950"): add = wish -
#   v.wishdir, nothing at or below 0; push = min(9.0 x T x max(wish, 100), add). Below a wish of 100 the push (2.7 u/s
#   a 3 ms piece) beats friction's floor (1.65), so a body holds its wish speed and rises to it from rest. ce3b5a80f
#   left the floor out; nav's hx202 rows showed 40 u/s held at stick 27;
# - the move, then the step's rounding of each velocity part to a whole number (ties to even).
# The wish is the command scale's (0x422120, NOTES 2026-10-11): 190 x the larger of |forward| (x 0.7 when backward)
# and 0.8 x |right|, over 127; x 1.5 while the body SPRINTS (pm_flags 0x4000: the state, not the button; on a landing
# piece the sprint button is held and the wish is 190, h202 rows); x the stance and the weapon's factors (1 for the
# bodies the rows measure: they hold 190 at 127). Reverse-input braking (the hop executor's and corner_brake's -127)
# is the same accelerate with the wish direction opposed, at the back key's 0.7: 133. Coasting is friction alone.
# THE JUMP SLOWDOWN, read in iw5mp.exe 2026-11-10 (polygon). The takeoff (0x4166de..0x4166f9) sets pm_flags 0x2000,
# zeroes pm_time (ps+8) and keeps the takeoff height (ps+0x80). The walk's first act (0x4225c0) is 0x4161e0 while
# 0x2000 holds: at pm_time 0, the first walking piece after the jump, the velocity is cut to 0.65 and pm_time set to
# 1800, or to 0.5 and 1200 when the body stands 18 u or more above the takeoff height (a hop UP onto a ledge). Then,
# while 0x2000 holds, friction's control is multiplied by 0x416270: 2.5 at pm_time 1700..1800, 1 + pm_time x 1.5 / 1700
# below it. pm_time falls by each piece's ms before that piece's friction. A walk off a ledge (no jump) sets none of it.
# NOT READ: what clears 0x2000 when pm_time runs out (above 1800 it is cleared, with a cut of 0.65).
LIVE_PIECES = [3] * 16 + [2]     # ms: bots_step_ms 3, one 50 ms frame
WALK_ACCEL, WALK_FRICTION, WALK_STOP = 9.0, 5.5, 100.0
RUN, SPRINT = 190.0, 285.0
LAND_CUT, LAND_MS = 0.65, 1800          # 0x4161e0: a landing under 18 u above the takeoff
LAND_CUT_UP, LAND_MS_UP = 0.5, 1200     # 18 u or more above it
LAND_UP = 18.0


def slow_factor(pm_time):
    """0x416270: friction's multiplier while the jump slowdown (pm_flags 0x2000) runs, at the piece's pm_time."""
    if pm_time > 1800:
        return 1.0
    if pm_time >= 1700:
        return 2.5
    return struct.unpack("<f", struct.pack("<f", pm_time * 1.5 * 0.0005882352706976235 + 1.0))[0]


BACK_SCALE, SIDE_SCALE = 0.7, 0.8      # 0x422120: a backward forward byte, and the right byte


def wish_of(forward, right=0, sprinting=False):
    """The wish speed of a command's forward and right bytes (-127..127), by 0x422120: the larger scaled axis over 127,
    the sprint's 1.5. A standing body with weapon factors 1. While sprinting the walk first scales the right byte by
    0.667 (0x4225d2, truncated): pass the byte the walk sees."""
    f = abs(forward) * (BACK_SCALE if forward < 0 else 1.0)
    return RUN * (1.5 if sprinting else 1.0) * max(f, abs(right) * SIDE_SCALE) / 127.0


def landing(v, up=False):
    """(speed, pm_time) after the landing cut on the first walking piece after a jump; up: the body stands 18 u or
    more above its takeoff height. Feed pm_time to walk(slow_ms=) to carry the slowdown on."""
    return (v * LAND_CUT_UP, LAND_MS_UP) if up else (v * LAND_CUT, LAND_MS)


def walk(v0, frames, wish=RUN, press=1, pieces=None, rnd=True, slow_ms=0):
    """(speed, distance) after `frames` 50 ms frames along one axis, starting at v0 u/s along it. press +1 drives
    forward at wish u/s, -1 brakes with the input reversed (wish x BACK_SCALE u/s opposed: the back key's 0.7), 0
    coasts. slow_ms: the jump slowdown's
    pm_time at the start (0: none running; landing() gives it). Exact along an axis; off an axis the per-component
    rounding makes a small heading error (stepround_heading.py). distance: u moved, signed."""
    pieces = LIVE_PIECES if pieces is None else pieces
    v, x, t = float(v0), 0.0, int(slow_ms)
    if press < 0:
        wish *= BACK_SCALE
    for _ in range(frames):
        for ms in pieces:
            dt = ms / 1000.0
            mult = 1.0
            if t > 0:
                t = max(t - ms, 0)
                mult = slow_factor(t)
            sp = abs(v)
            if sp > 0.0:
                drop = max(sp, WALK_STOP) * mult * WALK_FRICTION * dt
                v *= max(sp - drop, 0.0) / sp
            if press:
                cur = v * press
                add = wish - cur
                if add > 0.0:
                    v += min(WALK_ACCEL * dt * max(wish, WALK_STOP), add) * press
            x += v * dt
            if rnd:
                v = float(round(v))
    return v, x


def frames_to(v0, target, wish=RUN, press=1, limit=200, slow_ms=0):
    """The first frame count after which the speed has crossed `target` (rising with press +1, falling with -1 or 0),
    with the distance covered by then; (None, None) if not within `limit` frames."""
    for n in range(1, limit + 1):
        v, x = walk(v0, n, wish, press, slow_ms=slow_ms)
        if (press > 0 and v >= target) or (press <= 0 and v <= target):
            return n, x
    return None, None


# THE JUMP'S TAKEOFF AND RISE, read in iw5mp.exe (NOTES 2026-10-07 and 2026-11-10) and measured by nav's rj1
# (20261110rj1, case hop-mp_highrise-rj1, 4d124124c). The takeoff 0x416650 sets the vertical speed to the root of
# 2 x 800 x 39 (0x7e1aa0, the constant, not jump_height), DIVIDED by 0x416370's factor (slow_factor: 2.5 at pm_time
# 1700..1800, 1 + t x 1.5 / 1700 below) while pm_flags 0x2000 holds and 0x4164d0 answers 0 (that function NOT read; it
# answered 0 on every rj1 row). The rise is then flown on the stepping: each piece takes 800 x T, moves at the mean of
# its two speeds, and rounds the speed to a whole number, so gravity is effectively 2 u/s a 3 ms piece and a full jump
# tops at APEX (45.64) where the continuous 39 would. pm_time at the press: the landing's first walking piece sets
# 1800 (1200 for a landing 18 u or more above the takeoff) and is not counted down; every later piece counts its ms
# down BEFORE the jump check. So a press `since` ms after the first grounded state reads 1800 - since + 3. Once the
# timer has run out the flag is clear (rj1's 2000 ms row: pm_flags 0 before the press) and the jump is full.
# rj1, by the delay after touchdown: 17 and 67 ms rise 18.38; 267, 19.33; 567, 21.79; 867, 24.93; 1267, 30.94; 1667,
# 41.00; 1967, 45.64 (full). This model gives the same to 0.004 u, and the first air speed of every rj1 takeoff exactly.
JUMP_HEIGHT = 39.0


def jump_v0(pm_time=0):
    """The takeoff's vertical speed, u/s, at the pm_time the press piece reads (after its countdown); 0 for no
    slowdown running."""
    return math.sqrt(2.0 * ENGINE_G * JUMP_HEIGHT / (slow_factor(pm_time) if pm_time > 0 else 1.0))


def jump_rise(v0, pieces=None, phase=0):
    """The highest point above the takeoff of a jump at v0 on the stepping (pieces, starting at piece `phase` of them):
    800 x T a piece, the mean-speed move, the after-move clamp (a body that moved at under half its speed leaves at the
    speed it moved: at the apex of a straight-up jump), the rounding. LIVE_PIECES at phase 0 gives APEX for jump_v0()."""
    pieces = LIVE_PIECES if pieces is None else pieces
    v, z, top, k = float(struct.unpack("<f", struct.pack("<f", v0))[0]), 0.0, 0.0, phase
    while v > -1.0 or z > 0.0:
        t = pieces[k % len(pieces)] / 1000.0
        k += 1
        end = v - ENGINE_G * t
        mean = (v + end) / 2.0
        z += mean * t
        top = max(top, z)
        if abs(mean) < 0.5 * abs(end):      # the after-move clamp (0x424003): at the apex the speed becomes the move's
            end = mean
        v = float(round(end))
        if z < 0.0:
            break
    return top


def rejump_rise(since_ms, up=False, pieces=None, phase=0):
    """The rise of a jump pressed `since_ms` after the first grounded state of a landing from a jump (up: a landing 18 u
    or more above that jump's takeoff, whose timer starts at 1200)."""
    start = LAND_MS_UP if up else LAND_MS
    t = min(start, start - since_ms + 3)     # a press on the first walking piece itself reads the timer as set
    return jump_rise(jump_v0(t if t > 0 else 0), pieces, phase)


def rejump_wait(rise, up=False, step=1, limit=2500):
    """The least ms after a landing before a jump rises at least `rise` u; None if not even a full jump does."""
    for ms in range(0, limit + 1, step):
        if rejump_rise(ms, up) >= rise:
            return ms
    return None
