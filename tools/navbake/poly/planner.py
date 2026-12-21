"""A reference planner over an area file (format v2, areafile.py), routing from NOTHING but the .bna (v2, polygon
11-08: the floor is opened only by the checks below): the proof that the file holds what a planner needs, and the
reference for the DLL's answers. Kept for the DLL to match: the edge order (each area's portals in table order, then
link pairs in link-then-member insertion order), the heap order (f, g, area, at), the strict 1e-9 relax and skip tests.
  Q1 project(pos)        the floor cell under pos (its own address: ix, iy, nearest height within a step), then its area
  Q2 route(from, to)     (since design ruling (C), 11-08) A* over PORTAL NODES with fixed costs (build_nodes): the
                         span points and link members, every entry of an area to every exit of it at the straight
                         walk, a link at its time_s, the goal an exit of its area at the walk on; heap (f, g, node),
                         h the straight xy at VH. The answers no longer depend on the search order. BEFORE (C):
                         A* over areas and links: a walk edge per portal (cost the distance from the entry point to the
                         portal span's nearest point, at 190 u/s), a link edge per continuous link from each area its
                         members leave to each area they land in (cost the walk to the nearest member's takeoff point
                         at 190 u/s plus the link's time_s); heuristic the straight line at 285 u/s. THE GOAL IS A
                         NODE (11-08, draft 2a): an edge entering the goal area pushes it at g + the straight walk
                         from that edge's landing point to the goal point at 190 u/s, a start inside the goal area at
                         the direct walk; the route ends when it pops (heap order (f, g, area, at), the goal's area
                         -1 and its f = g), so the cost includes the last walk and the goal area's entry is chosen
                         by it
  Q4 dist(from, to)      (cost_s, length_u): the same graph by Dijkstra from the from-point, one tree per from-point
                         kept until a different one; equal to Q2's cost by construction
  Q3 steer(route)        the funnel (Mononen's simple stupid funnel) through the portal spans of each walk stretch; a
                         link stretch steers to its takeoff segment's nearest point, then its landing
  Q1 project(pos, r)     (nav 11-09) with r > 0, when the cell at pos's own address finds nothing: the nearest cell
                         centre within r in plan (r capped at 64) and one step (18 u) in height, ties nearer in
                         height, then the lower cell index; (2 * ceil(r / pitch) + 1)^2 addresses (the DLL's form)
  Q7 ports(what, area)   "out" / "in": [(other area, p, q, one_way)] in portal-table order, at most 16, and whether
                         there were more
  Q5 near(pos, ...)      (nav and polygon 11-09) rows [(area, rep point)] of the areas whose distance d lies in the
                         INCLUSIVE annulus rmin <= d <= rmax (double): d = (the cheapest entry of the area in Q4's
                         opts-0 tree + the walk on to its rep point) x 190, or the plan distance to the rep point with
                         filter bit 8; the start's own area by the direct walk; unreached areas never answer. Filter
                         bits 0-3 the support classes (0: any), bits 4-5 not read yet (the stance byte); at most 16
                         rows, ascending by d, then area index. With a seed: ONE (area, cell centre), the cell drawn
                         uniformly over the annulus areas' cells in (area, cell index) order by splitmix64's first
                         output from (uint64)(uint32)seed, modulo their count
  Q12 cost(layer, ...)   per-area seconds added on ENTERING an area (a walk portal's entry or a link's landing; the
                         start's own area is not entered), on layers 0-7 (polygon 11-10: layers 0-3 on opts bits
                         0-3, layers 4-7 on bits 16-19), read by Q2/Q4/Q13 only when opts names them
  Q13 shape(from, to, ...) (polygon 11-10, spec approved for design) no slot, any thread: the same A* as Q2 plus a
                         per-call extra "area:seconds|x,..." (<= 64; x bars the area; an area [0-9]{1,9}, a value "x" or
                         C %g: -?[0-9]+([.][0-9]+)?([eE][-+]?[0-9]+)?, finite and >= 0) added on entering; mode 0 the
                         targets Q3 hands out, in order (nav 11-10: the start, each walk stretch's funnel points
                         without its start, each link by its landing; a takeoff is its stretch's last point), 1 the area
                         ids in route order (start first), 2 both; [cost_s, length_u, n, the first min(n, 64) items]
                         (mode 2: [cost, length, n_points, n_areas, <= 32 points, <= 32 areas])
  v3/v4 (nav 11-10)      a v3 no-area cell is never a Q1 answer (r 0 skips it as if absent; the radius form never takes
                         it) and in no Q5 list. v4 links carry a speed window, a heading range, flags, margin and run-up:
                         Q3's link item adds the yaw (the approach heading, the stretch's last point to the takeoff,
                         clamped into [h0, h1]: the nearer end by angle, a tie to h1) and the row's run-up
  opts bits 6-7          (v4, nav and polygon 11-10) the bot's speed class v: 6 running 190, 7 sprinting 285 (both: 285).
                         RULE 1 ONLY: a (from area, to area) pair joined by a link with vmax >= v leaves out its links with
                         vmax < v; a link with vmin > v stays (the bot speeds up into it). Reachability never changes
  opts (Q2, Q4, Q13)     bits 0-3 and 16-19 the layers to add (valid mask 0x000FFFFF); bit 4 no crouch-only areas (stance class 2), bit 5 no prone-only
                         areas (class 3), FORBIDDEN as spec ruled 11-09 (every IW5 body can go low, so opts 0 keeps
                         every area: today's answers); an area is barred only when entered; bits 8-15 the largest
                         link damage taken (0: the owner's 99; a link counts by its damage_hi); avoid: link indices
                         this caller will not take
Selftest/report: N random cell pairs of the floor: routed or not, against the floor's own connectivity over walked
joins AND its FALL and glass joins (a BFS on the grid), and for routed pairs the steer path's length against the grid's
own shortest path over the same joins. Usage: planner.py <file.bna> <floor.nav> [pairs=200] [seed=1], or
planner.py selftest (the spec a DLL loader's answers must meet). Navmesh venv."""
import heapq
import math
import random
import re
import struct
import sys
from collections import defaultdict, deque
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import areafile as af  # noqa: E402
import polyareas  # noqa: E402

RUN, SPRINT = 190.0, 285.0
GOAL, START = -1, -2   # the goal and start points' own nodes
BODY_R = 15.0          # a span's end nodes are pulled in by the body radius
# Q12's eight layers (polygon 11-10): layer k is named by opts bit LAYER_BITS[k]; OPTS_VALID is every bit opts may carry
LAYER_BITS = (1 << 0, 1 << 1, 1 << 2, 1 << 3, 1 << 16, 1 << 17, 1 << 18, 1 << 19)
LAYER_MASK = 0x000F000F
OPTS_VALID = 0x000FFFFF   # bits 6-7 the bot's speed class (v4, nav and polygon 11-10); was 0x000FFF3F
SPEED_RUN, SPEED_SPRINT = 1 << 6, 1 << 7


def speed_of(opts):
    """opts bits 6/7: the bot's speed class v (190 running, 285 sprinting; both set: 285), or None for no speed rule."""
    return SPRINT if opts & SPEED_SPRINT else RUN if opts & SPEED_RUN else None


def link_yaw(h0, h1, approach):
    """Q3's link yaw (polygon 11-10): the approach heading (body to takeoff, degrees) clamped into the link's range
    [h0, h1] (h0 <= h1 < h0 + 360): itself when inside, else the nearer end by angle, a tie to h1. Degrees in [0, 360).
    No approach (the body on the takeoff): the range's midpoint, as the DLL answers (polygon 11-10: nothing to clamp, and
    the middle of the admitted range has the most margin both ways); [330, 390] gives 0."""
    if approach is None:
        return ((h0 + h1) / 2.0) % 360.0
    off = (approach - h0) % 360.0
    if off <= h1 - h0:
        return approach % 360.0
    d0 = min(off, 360.0 - off)                       # to h0
    e = (approach - h1) % 360.0
    d1 = min(e, 360.0 - e)                           # to h1
    return (h0 if d0 < d1 else h1) % 360.0
SHAPE_ITEMS, SHAPE_EACH, EXTRA_MAX, AVOID_MAX = 64, 32, 64, 8
# Q13 extra's grammar (nav 11-10, the same in the DLL): an area as the avoid parser reads one; a value "x" or C %g
EXTRA_CHARS = 2048     # the DLL reads extra whole up to this; longer is refused, never cut (polygon 11-10)
EXTRA_AREA = re.compile(r"[0-9]{1,9}")
EXTRA_VALUE = re.compile(r"x|-?[0-9]+([.][0-9]+)?([eE][-+]?[0-9]+)?")
SPACING = 64.0         # and long spans get a node every SPACING u between them (design (C), 11-08: with ends and
                       # middle only, Rust's worst steer was 1.253 of the grid's walk; at 64 it is 1.056)


def row_absent(blocked_by, needs, active):
    """The DLL's v5 rule (polygon 11-10): a row is absent under a gametype's active mask iff (blocked_by & active) != 0, or
    needs != 0 and (needs & active) == 0 (needs means ANY of its tags)."""
    return bool(blocked_by & active) or (needs != 0 and not needs & active)


class Planner:
    def __init__(self, bna, nav=None, active=0):
        """A v5 file (planner-reads-v5, nav 11-10) is read as the DLL reads it under one gametype's active mask (default 0,
        where it must answer as its v4 needs-0 subset does): every absent area's cells take no area, and every portal
        touching an absent area and every absent link, or link with a member cell in an absent area, is left out."""
        data = Path(bna).read_bytes()
        info = af.read(data, nav)
        self.version = int(struct.unpack_from("<I", data, 4)[0])
        HS = af.header_struct(self.version)
        h = HS.unpack_from(data)
        nt = 8 if self.version >= 5 else 6
        counts = h[7:7 + nt]
        self.pitch = float(h[6])
        LS, AS = af.link_struct(self.version), af.area_struct(self.version)
        pos = HS.size + 4
        sizes = [AS.size, af.VERT.size, af.PORTAL.size, LS.size, af.MEMBER.size, af.CELL.size, af.GROUP5.size,
                 af.GAMETYPE5.size][:nt]
        tabs = []
        for cnt, size in zip(counts, sizes):
            tabs.append(data[pos:pos + cnt * size]); pos += cnt * size
        rows5 = [AS.unpack_from(tabs[0], i * AS.size) for i in range(counts[0])]
        self.areas = [r[:11] for r in rows5]
        self.active = int(active)
        self.absent_areas = ({k for k, r in enumerate(rows5) if row_absent(r[11], r[12], self.active)}
                             if self.version >= 5 else set())
        verts = np.frombuffer(tabs[1], dtype="<f4").reshape(-1, 2)
        self.poly = [verts[a[1]:a[1] + a[2]] for a in self.areas]
        self.cent = np.array([p.mean(axis=0) for p in self.poly])
        portals = [af.PORTAL.unpack_from(tabs[2], i * af.PORTAL.size) for i in range(counts[2])]
        links = [LS.unpack_from(tabs[3], i * LS.size) for i in range(counts[3])]
        members = [af.MEMBER.unpack_from(tabs[4], i * af.MEMBER.size) for i in range(counts[4])]
        crows = np.frombuffer(tabs[5], dtype=np.dtype([("ix", "<i4"), ("iy", "<i4"), ("z", "<f4"), ("area", "<u4")])).copy()
        if self.absent_areas:
            gone = np.isin(crows["area"], np.fromiter(self.absent_areas, dtype=np.uint32))
            crows["area"][gone] = af.NO_AREA
        self.cells = crows["area"]
        self.cz = crows["z"]
        self.cix, self.ciy = crows["ix"], crows["iy"]
        # v3's no-area cells (pin 13): never a Q1 answer (r 0 skips one as if absent, the radius form never takes one) and
        # in no Q5 list; they keep their index, which link members name
        live = [k for k in range(len(crows)) if int(crows["area"][k]) != af.NO_AREA]
        self.area_cells = defaultdict(list)     # Q5: each area's cells in cell index order
        for k in live:
            self.area_cells[int(crows["area"][k])].append(k)
        self.F = polyareas.load(nav) if nav is not None else None      # the checks' grid only; routing never reads it
        self.addr = defaultdict(list)
        for k in live:
            self.addr[(int(crows["ix"][k]), int(crows["iy"][k]))].append(k)
        self.edges = defaultdict(list)          # area -> [(area, cost, ("walk", span) | ("link", link index))]
        self.span = {}
        self.portal_ow = {}
        self.portal_rows = []                   # Q7: (from, to, p, q, one_way) in table order
        for a, b, *pq, one in portals:
            if a in self.absent_areas or b in self.absent_areas:
                continue
            p, q = np.array(pq[:3]), np.array(pq[3:])
            self.span[(a, b)] = (p, q)
            self.portal_ow[(a, b)] = int(one)
            self.portal_rows.append((int(a), int(b), p, q, int(one)))
            self.edges[a].append((b, None, ("walk", (a, b))))
        self.links = []
        self.link_pairs = []
        for i, L in enumerate(links):
            f = af.link_fields(L, self.version)
            first, nm = f["first"], f["count"]
            ms = members[first:first + nm]
            absent = self.version >= 5 and (row_absent(f["blocked_by"], f["needs"], self.active) or
                                            any(int(self.cells[m[0]]) == af.NO_AREA or int(self.cells[m[1]]) == af.NO_AREA
                                                for m in ms))
            time_s = f["time_s"]
            tk = (np.array(f["takeoff"][0]), np.array(f["takeoff"][1]))
            ld = (np.array(f["landing"][0]), np.array(f["landing"][1]))
            # v4's speed window, heading range, flags, margin and run-up (a v2/v3 row: [heading, heading], the rest 0)
            self.links.append(dict(kind=f["kind"], d=f["d"], takeoff=tk, landing=ld, air=f["air"], time_s=time_s,
                                   damage=f["damage"], source=f["source"], record=f["record"], vmin=f["vmin"], vmax=f["vmax"],
                                   h0=f["h0"], h1=f["h1"], flags=f["flags"], margin=f["margin"], runup=f["runup"],
                                   absent=absent))
            if absent:
                continue                        # v5: kept in self.links (indices are the file's) but given no edge
            # one edge per (from area, to area) pair its MEMBERS make, with those members' own takeoff edge points and
            # landing cells (nav 11-08: a cross product of the link's areas let A* enter a landing area the landing point
            # is not in, and the next walk began outside its corridor)
            pairs = defaultdict(lambda: ([], []))
            for m in ms:
                c, t = m[0], m[1]
                take = np.array(m[3:6], dtype=float)          # the writer's f32 points, read as they are
                land = np.array(m[6:9], dtype=float)
                key = (int(self.cells[c]), int(self.cells[t]))
                pairs[key][0].append(take); pairs[key][1].append(land)
            for (a, b), (takes, lands) in pairs.items():
                if a != b:
                    self.link_pairs.append(dict(link=i, take=np.array(takes), land=np.array(lands), a=a, b=b))
                    self.edges[a].append((b, float(time_s), ("link", len(self.link_pairs) - 1)))
        # opts bits 6/7 (polygon's design, nav and polygon 11-10, rule 1 only): per (from area, to area) the fastest
        # link's vmax, so a pair joined by a link with vmax >= v leaves out its links with vmax < v
        self.pair_vmax = {}
        for lp in self.link_pairs:
            key = (lp["a"], lp["b"])
            self.pair_vmax[key] = max(self.pair_vmax.get(key, -math.inf), float(self.links[lp["link"]]["vmax"]))
        self.layers = [dict() for _ in range(8)]     # Q12: per layer {area: seconds added on entering it}
        self.layer_gen = 0                          # bumped by every Q12 write, so a kept Q4 tree is not reused
        self.build_nodes()

    def build_nodes(self):
        """PORTAL NODES (design ruling (C), 11-08). Numbered in this order: each directed portal in table order, its
        points along the span from p (the two ends pulled in by BODY_R, the middle, and a point every SPACING u between
        the ends; only the middle when the span is 2 x BODY_R or shorter): an EXIT of the area it leaves and an ENTRY
        of the area it enters. Then each link pair, each member: its takeoff (an exit of the pair's from-area, whose
        one edge is the link at its time_s) and its landing (an entry of the pair's to-area). Inside an area every
        entry reaches every exit at the straight walk (convex areas), in the exits' order; the start is an entry of
        its area, the goal an exit of its. VH, the heuristic's speed: the largest of 285 and every member's own plan
        speed, so h never overestimates."""
        self.node_pt, self.node_via, self.node_entry_area = [], [], {}
        self.entries, self.exits, self.link_to = defaultdict(list), defaultdict(list), {}
        for (a, b), (p, q) in self.span.items():
            L = float(np.linalg.norm(q[:2] - p[:2]))
            if L <= 2 * BODY_R:
                ts = [0.5]
            else:
                s0, s1 = BODY_R / L, 1.0 - BODY_R / L
                k = int((s1 - s0) * L // SPACING)
                ts = sorted({s0, 0.5, s1} | {s0 + (s1 - s0) * i / (k + 1) for i in range(1, k + 1)})
            for t in ts:
                n = len(self.node_pt)
                self.node_pt.append(p + (q - p) * t); self.node_via.append(("walk", (a, b)))
                self.exits[a].append(n); self.entries[b].append(n); self.node_entry_area[n] = b
        pair_areas = {via[1]: (a, b) for a, es in self.edges.items() for b, _c, via in es if via[0] == "link"}
        vh = SPRINT
        for i, lp in enumerate(self.link_pairs):
            if i not in pair_areas:          # a link pair whose edge was removed (agreement's drop_links control)
                continue
            a, b = pair_areas[i]
            ts_ = float(self.links[lp["link"]]["time_s"])
            for j in range(len(lp["take"])):
                t, l = np.asarray(lp["take"][j], dtype=float), np.asarray(lp["land"][j], dtype=float)
                nt = len(self.node_pt); self.node_pt.append(t); self.node_via.append(("link", i, j))
                nl = len(self.node_pt); self.node_pt.append(l); self.node_via.append(("landing", i, j))
                self.link_to[nt] = (nl, ts_)
                self.exits[a].append(nt); self.entries[b].append(nl); self.node_entry_area[nl] = b
                if ts_ > 1e-9:
                    vh = max(vh, float(np.linalg.norm(t[:2] - l[:2])) / ts_)
        self.VH = vh

    def counts(self):
        """(nodes, edges): the in-area all-pairs edges plus one edge per link member."""
        areas = set(self.entries) | set(self.exits)
        return len(self.node_pt), sum(len(self.entries.get(a, ())) * len(self.exits.get(a, ())) for a in areas) + len(self.link_to)

    def project(self, pos, radius=0.0):
        cell = self.pitch
        key = (int(round(pos[0] / cell)), int(round(pos[1] / cell)))
        best = None
        for k in self.addr.get(key, ()):
            dz = abs(float(self.cz[k]) - pos[2])
            if dz <= 18.0 and (best is None or dz < best[0]):
                best = (dz, k)
        if best is not None or not radius > 0.0:
            return None if best is None else (best[1], int(self.cells[best[1]]))
        # Q1 with a radius (botnav_poly.hpp project(pos, radius)): the nearest cell centre within radius in plan and one
        # step in height; ties nearer in height, then the lower cell index; radius capped at 64
        radius = min(float(radius), 64.0)
        k_ = int(math.ceil(radius / cell))
        found = None
        for ix in range(key[0] - k_, key[0] + k_ + 1):
            for iy in range(key[1] - k_, key[1] + k_ + 1):
                for k in self.addr.get((ix, iy), ()):
                    d = math.hypot(ix * cell - pos[0], iy * cell - pos[1])
                    dz = abs(float(self.cz[k]) - pos[2])
                    if d > radius or dz > 18.0:
                        continue
                    if found is None or (d, dz, k) < found:
                        found = (d, dz, k)
        return None if found is None else (found[2], int(self.cells[found[2]]))

    def ports(self, what, area):
        """Q7: botnav_poly_get( "out" | "in", area ): [(other area, p, q, one_way)] in portal-table order, at most 16,
        and whether there were more. "in" is the true in-degree (portals whose to-area is area)."""
        if what == "out":
            rows = [(b, p, q, one) for a, b, p, q, one in self.portal_rows if a == area]
        elif what == "in":
            rows = [(a, p, q, one) for a, b, p, q, one in self.portal_rows if b == area]
        else:
            raise ValueError("bad arguments")
        return rows[:16], len(rows) > 16

    def cost(self, layer, area=None, value=None):
        """Q12: botnav_poly_cost( layer, area, value ): seconds added on entering area, on layer 0-7; area None clears
        the layer. A negative or non-finite value is refused (A* needs costs it can never undercut)."""
        if not 0 <= int(layer) <= 7:
            raise ValueError("bad arguments")
        if area is None:
            self.layers[int(layer)] = {}
        else:
            v = float(value)
            if not (v >= 0.0 and math.isfinite(v)):
                raise ValueError("bad arguments")
            self.layers[int(layer)][int(area)] = v
        self.layer_gen += 1

    def barred(self, area, opts):
        """An area opts' bits 4-5 keep the caller out of: class 2 (crouch-only) under bit 4, class 3 (prone-only) under
        bit 5. The class is the area row's stance byte (areafile: the most restrictive walked step, apply.py --stance)."""
        st = self.areas[area][3]
        return bool((opts & 0x10 and st == 2) or (opts & 0x20 and st == 3))

    def enter_cost(self, area, opts):
        """The seconds opts' layers add on entering area (layers 0-3 on bits 0-3, 4-7 on bits 16-19)."""
        return sum(self.layers[k].get(area, 0.0) for k in range(8) if opts & LAYER_BITS[k])

    def link_barred(self, pair, opts, avoid):
        """A link pair the caller's opts or avoid list rule out: its link in avoid; its damage_hi over the largest
        damage opts allows (bits 8-15; 0 means the owner's 99); or (bits 6-7, rule 1) a slower link of a pair a link
        at the caller's speed joins. Reachability never changes under bits 6-7: a link is left out only where a link
        of the same (from area, to area) pair with vmax >= v stays, and a link with vmin > v stays (the bot speeds up
        into it; run-up only, flag bit 2, says the run-up exists)."""
        lp = self.link_pairs[pair]
        li = lp["link"]
        if li in avoid:
            return True
        cap = (opts >> 8) & 0xFF or 99
        if float(self.links[li]["damage"][1]) > cap:
            return True
        v = speed_of(opts)
        return v is not None and float(self.links[li]["vmax"]) < v and self.pair_vmax[(lp["a"], lp["b"])] >= v

    def cell_point(self, k):
        return np.array([float(self.cix[k]) * self.pitch, float(self.ciy[k]) * self.pitch, float(self.cz[k])])

    def near(self, pos, rmin, rmax, filt=0, seed=None):
        """Q5 (and Q6 with a seed): see the module docstring. Rows [(area, point)] or, seeded, one (area, point); None
        with self.why when pos is on no floor cell."""
        sp = np.asarray(pos, dtype=float)
        pa = self.project(sp)
        if pa is None:
            self.why = "a point is on no floor cell"
            return None
        sa = int(pa[1])
        key = (tuple(float(v) for v in sp), 0, (), 0)
        if getattr(self, "tree_key", None) != key:
            self.tree_key = key
            self.tree_dist, self.tree_prev = self.search(sp, sp, sa, sa, heuristic=False, target=False)
            self.searches = getattr(self, "searches", 0) + 1
        classes = filt & 0xF
        rows = []
        for a, row in enumerate(self.areas):
            if classes and not classes & (1 << (row[4] & 3)):
                continue
            if row[4] & af.AREA_NO_STAND:       # v4 (spec): routes may cross a no-stand area, no goal lands on one
                continue
            if row[10] == 0:                     # G1-D (owner 11-19): a cell-less area is a waypoint, never a Q5 answer
                continue
            rp = self.cell_point(row[5])
            if a == sa:
                walk = float(np.linalg.norm(sp[:2] - rp[:2]))
            else:
                best = None
                for n in self.entries.get(a, ()):
                    g = self.tree_dist.get(n)
                    if g is not None:
                        c = g + float(np.linalg.norm(self.node_pt[n][:2] - rp[:2])) / RUN
                        if best is None or c < best - 1e-9:
                            best = c
                if best is None:
                    continue                      # never reached: never answers
                walk = best * RUN
            d = float(np.linalg.norm(sp[:2] - rp[:2])) if filt & 0x100 else walk
            if rmin <= d <= rmax:
                rows.append((d, a, rp))
        if seed is None:
            rows.sort(key=lambda r: (r[0], r[1]))
            return [(a, rp) for _d, a, rp in rows[:16]]
        inside = sorted(a for _d, a, _rp in rows)
        total = sum(len(self.area_cells[a]) for a in inside)
        if not total:
            self.why = "nothing in the annulus"
            return None
        pick = splitmix64(int(seed) & 0xFFFFFFFF) % total
        for a in inside:
            cs = self.area_cells[a]
            if pick < len(cs):
                return a, self.cell_point(cs[pick])
            pick -= len(cs)

    @staticmethod
    def nearest_on(span, pt):
        p, q = span
        d = q[:2] - p[:2]
        L2 = float(d @ d)
        if L2 < 1e-9:
            return p
        s = max(0.0, min(1.0, float((pt[:2] - p[:2]) @ d) / L2))
        return p + (q - p) * s

    def route(self, sp, tp, opts=0, avoid=(), extra=None):
        """Q2: (path, cost_s) or (None, why); the path in Q3's shape [(area, ('walk', (a, b)) | ('link', pair) | None)],
        self.entry[area] = (exit point, entry point) of each area entered, self.length the plan length. extra (Q13
        only): {area: seconds | inf} added on entering, inf barring it."""
        sa, ta = self.project(sp), self.project(tp)
        if sa is None or ta is None:
            return None, "a point is on no floor cell"
        sa, ta = int(sa[1]), int(ta[1])
        sp, tp = np.asarray(sp, dtype=float), np.asarray(tp, dtype=float)
        dist, prev = self.search(sp, tp, sa, ta, opts=opts, avoid=tuple(avoid), extra=extra)
        if GOAL not in dist:
            return None, "no route"
        seq, n = [], prev[GOAL]
        while n is not None and n != START:
            seq.append(n); n = prev[n]
        seq.reverse()
        path, area, here, length = [], sa, sp, 0.0
        self.entry = {sa: (sp, sp)}
        for n in seq:
            via = self.node_via[n]
            length += float(np.linalg.norm(here[:2] - self.node_pt[n][:2])); here = self.node_pt[n]
            if via[0] == "walk":
                path.append((area, via)); area = via[1][1]
                self.entry[area] = (self.node_pt[n], self.node_pt[n])
            elif via[0] == "link":
                landing, _t = self.link_to[n]
                path.append((area, ("link", via[1])))
                area = self.node_entry_area[landing]
                self.entry[area] = (self.node_pt[n], self.node_pt[landing])
        self.length = length + float(np.linalg.norm(here[:2] - tp[:2]))
        path.append((area, None))
        return path, dist[GOAL]

    def parse_extra(self, extra):
        """Q13's extra: "area:seconds,area:seconds,..." (<= 64) -> {area: seconds | inf (x, barred)}, or (None, why).
        The grammar is the DLL's (nav 11-10): an area is EXTRA_AREA, a value EXTRA_VALUE ("x" or C %g, as GSC writes
        a float into a string), no spaces or signs beyond the value's own '-'. Refusals in order: more than 2,048
        characters (read whole, never cut: polygon 11-10); more than 64 parts;
        then per part the area grammar, a missing ':', a duplicate ("bad extra"), an area outside the file ("unknown
        area"), the value grammar or a value not finite and >= 0 ("bad extra"; "-0" passes as 0). None or "" is no
        extra."""
        if not extra:
            return {}, None
        out = {}
        if len(str(extra)) > EXTRA_CHARS:
            return None, "bad extra"
        parts = str(extra).split(",")
        if len(parts) > EXTRA_MAX:
            return None, "bad extra"
        for part in parts:
            a, sep, v = part.partition(":")
            if not EXTRA_AREA.fullmatch(a) or not sep:
                return None, "bad extra"
            a = int(a)
            if a in out:
                return None, "bad extra"
            if not 0 <= a < len(self.areas):
                return None, "unknown area"
            if not EXTRA_VALUE.fullmatch(v):
                return None, "bad extra"
            if v == "x":
                out[a] = math.inf
                continue
            f = float(v)
            if not (math.isfinite(f) and f >= 0.0):
                return None, "bad extra"
            out[a] = f + 0.0                    # -0 is 0
        return out, None

    def shape(self, sp, tp, opts=0, avoid=(), extra=None, mode=0):
        """Q13 botnav_poly_shape( from, to, opts, avoid, extra, mode ): [cost_s, length_u, n, items...] or (None, why). The
        same A* as Q2 (route()) with the per-call extra; nothing is kept. Items: mode 0 the targets Q3 hands out, in
        order (nav 11-10): the start, each walk stretch's funnel points without its start, each link by its landing (the
        takeoff is already its stretch's last point); every point 3D from its own source: a turn's portal corner, the
        given from and to, a link's landing node), mode 1 the area ids in route order (start area first), mode 2 [cost, length, n_points, n_areas,
        <= 32 points, <= 32 areas]. n is the full count; the first min(n, 64) items are returned."""
        if int(mode) not in (0, 1, 2) or int(opts) & ~OPTS_VALID:
            return None, "bad arguments"
        if len(tuple(avoid)) > AVOID_MAX:
            return None, "too many avoided links"
        ex, why = self.parse_extra(extra)
        if ex is None:
            return None, why
        path, cost = self.route(sp, tp, opts=opts, avoid=avoid, extra=ex)
        if path is None:
            return None, cost
        length = self.length
        pts = []
        for st in steer(self, path, np.asarray(sp, dtype=float), np.asarray(tp, dtype=float)):
            if st[0] == "link":
                pts.append(st[3])
            else:
                pts += list(st[1]) if not pts else list(st[1][1:])
        areas = [a for a, _v in path]
        if mode == 0:
            return [cost, length, len(pts)] + pts[:SHAPE_ITEMS]
        if mode == 1:
            return [cost, length, len(areas)] + areas[:SHAPE_ITEMS]
        return [cost, length, len(pts), len(areas)] + pts[:SHAPE_EACH] + areas[:SHAPE_EACH]

    def search(self, sp, tp, sa, ta, heuristic=True, target=True, opts=0, avoid=(), extra=None):
        """The search over portal nodes: A* (h the straight xy at VH) or, for Q4's tree, Dijkstra over the whole map.
        Heap order (f, g, node); a node is expanded once (the 1e-9 skip test); a takeoff's only edge is its link."""
        h = (lambda x: float(np.linalg.norm(x[:2] - tp[:2])) / self.VH) if heuristic else (lambda x: 0.0)
        dist, prev = {START: 0.0}, {START: None}
        pq = [(h(sp), 0.0, START)]
        while pq:
            f, g, n = heapq.heappop(pq)
            if g > dist.get(n, math.inf) + 1e-9:
                continue
            if n == GOAL:
                return dist, prev
            if n in self.link_to:
                if (opts & 0xFFC0 or avoid) and self.link_barred(self.node_via[n][1], opts, avoid):
                    continue
                landing, ts = self.link_to[n]
                if opts & 0x30 and self.barred(self.node_entry_area[landing], opts):
                    continue
                g2 = g + ts + (self.enter_cost(self.node_entry_area[landing], opts) if opts & LAYER_MASK else 0.0)
                if extra:
                    xa = extra.get(self.node_entry_area[landing], 0.0)
                    if xa == math.inf:
                        continue
                    g2 += xa
                if g2 < dist.get(landing, math.inf) - 1e-9:
                    dist[landing] = g2; prev[landing] = n
                    heapq.heappush(pq, (g2 + h(self.node_pt[landing]), g2, landing))
                continue
            here = sp if n == START else self.node_pt[n]
            area = sa if n == START else self.node_entry_area.get(n)
            if area is None:
                continue
            for x in self.exits.get(area, ()):
                g2 = g + float(np.linalg.norm(here[:2] - self.node_pt[x][:2])) / RUN
                if opts & 0x30 and x in self.node_entry_area and self.barred(self.node_entry_area[x], opts):
                    continue
                if opts & LAYER_MASK and x in self.node_entry_area:      # a walk portal's node: the entry of its to-area
                    g2 += self.enter_cost(self.node_entry_area[x], opts)
                if extra and x in self.node_entry_area:
                    xa = extra.get(self.node_entry_area[x], 0.0)
                    if xa == math.inf:
                        continue
                    g2 += xa
                if g2 < dist.get(x, math.inf) - 1e-9:
                    dist[x] = g2; prev[x] = n
                    heapq.heappush(pq, (g2 + h(self.node_pt[x]), g2, x))
            if target and area == ta:
                g2 = g + float(np.linalg.norm(here[:2] - tp[:2])) / RUN
                if g2 < dist.get(GOAL, math.inf) - 1e-9:
                    dist[GOAL] = g2; prev[GOAL] = n
                    heapq.heappush(pq, (g2, g2, GOAL))
        return dist, prev

    def dist(self, sp, tp, opts=0, avoid=()):
        """Q4: (cost_s, length_u) or None with self.why. One Dijkstra tree per from-point (self.searches counts them),
        kept until a different from-point; a target's answer is its area's cheapest entry node plus the walk on (the
        direct walk when from and to share an area). Equal to Q2's cost: both are the same graph's shortest path."""
        sp, tp = np.asarray(sp, dtype=float), np.asarray(tp, dtype=float)
        sa, ta = self.project(sp), self.project(tp)
        if sa is None or ta is None:
            self.why = "a point is on no floor cell"
            return None
        sa, ta = int(sa[1]), int(ta[1])
        key = (tuple(float(v) for v in sp), int(opts), tuple(avoid), self.layer_gen if opts & LAYER_MASK else 0)
        if getattr(self, "tree_key", None) != key:
            self.tree_key = key
            self.tree_dist, self.tree_prev = self.search(sp, tp, sa, ta, heuristic=False, target=False, opts=opts,
                                                         avoid=tuple(avoid))
            self.searches = getattr(self, "searches", 0) + 1
        best, via = None, None
        if sa == ta:
            best, via = float(np.linalg.norm(sp[:2] - tp[:2])) / RUN, START
        for n in self.entries.get(ta, ()):
            g = self.tree_dist.get(n)
            if g is not None:
                c = g + float(np.linalg.norm(self.node_pt[n][:2] - tp[:2])) / RUN
                if best is None or c < best - 1e-9:
                    best, via = c, n
        if best is None:
            self.why = "no route"
            return None
        length, here, n = float(np.linalg.norm((sp if via == START else self.node_pt[via])[:2] - tp[:2])), None, via
        while n is not None and n != START:
            q = self.tree_prev[n]
            a_ = sp if q == START else self.node_pt[q]
            length += float(np.linalg.norm(a_[:2] - self.node_pt[n][:2]))
            n = q
        return best, length


def splitmix64(x):
    """splitmix64's first output from state x (Q5's seeded draw; the DLL uses the same constants and steps)."""
    M = (1 << 64) - 1
    z = (x + 0x9E3779B97F4A7C15) & M
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & M
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & M
    return z ^ (z >> 31)


def funnel(start, end, spans, return_ports=False):
    """Mononen's simple stupid funnel through (left, right) spans, start and end as zero-width portals: the steer
    points of one walk stretch. Each non-degenerate portal span (plan length L > 1e-4) is inset inward by
    min(BODY_R, 0.45 * L) along (q - p) / L inside funnel() only (leaving the caller's spans raw for step_push),
    matching botnav_poly.hpp::funnel() 1-for-1 so bots clear wall corners and doorway jambs by a full capsule
    radius without inverting narrow portals. It decides in xy only; each point it returns is its own source's 3D point (polygon
    11-10): a turn is the inset portal corner, the start and end keep their own z. No point
    is the one before it (nav 11-10): a new apex at the last point's place (same(), the end point's own test) is
    not appended again, as Detour's appendVertex; two portals sharing a corner made the same turn twice. A portal
    whose segment holds the apex strictly inside it, while the funnel is a point at the apex, is passed without
    touching the funnel (polygon 11-10, the narrow form): a start on a portal's line opened the first wedge to 180
    degrees and the funnel ran straight through a wall (Rust dev4-shared-seams pair 15)."""
    def inset_span(p_, q_):
        L = math.hypot(float(q_[0]) - float(p_[0]), float(q_[1]) - float(p_[1]))
        if L <= 1e-4:
            return p_, q_
        t = min(BODY_R, 0.45 * L) / L
        p0 = np.asarray(p_, dtype=float)
        q0 = np.asarray(q_, dtype=float)
        return p0 + (q0 - p0) * t, q0 - (q0 - p0) * t

    ports = [(start, start)] + [inset_span(p_, q_) for p_, q_ in spans] + [(end, end)]
    tri2 = lambda a, b, c: (c[0] - a[0]) * (b[1] - a[1]) - (b[0] - a[0]) * (c[1] - a[1])
    same = lambda a, b: (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 < 1e-6

    def inside(a, p_, q_):
        """a lies on the segment p_-q_ strictly between its ends (collinear within 1e-6 of its length squared)"""
        L2 = (q_[0] - p_[0]) ** 2 + (q_[1] - p_[1]) ** 2
        if L2 < 1e-6 or abs(tri2(p_, q_, a)) > 1e-6 * max(1.0, L2):
            return False
        t = ((a[0] - p_[0]) * (q_[0] - p_[0]) + (a[1] - p_[1]) * (q_[1] - p_[1])) / L2
        return 0.0 < t < 1.0 and not same(a, p_) and not same(a, q_)
    apex, pl, pr = ports[0][0], ports[0][0], ports[0][1]
    ai = li = ri = 0
    out = [apex]
    at = [0]
    i = 1
    while i < len(ports):
        left, right = ports[i]
        if same(apex, pl) and same(apex, pr) and inside(apex, left, right):
            li = ri = i
            i += 1
            continue
        if tri2(apex, pr, right) <= 0.0:
            if same(apex, pr) or tri2(apex, pl, right) > 0.0:
                pr, ri = right, i
            else:
                apex, ai = pl, li
                if not same(out[-1], apex):
                    out.append(apex); at.append(ai)
                pl = pr = apex; li = ri = ai; i = ai + 1; continue
        if tri2(apex, pl, left) >= 0.0:
            if same(apex, pl) or tri2(apex, pr, left) < 0.0:
                pl, li = left, i
            else:
                apex, ai = pr, ri
                if not same(out[-1], apex):
                    out.append(apex); at.append(ai)
                pl = pr = apex; li = ri = ai; i = ai + 1; continue
        i += 1
    if not same(out[-1], end):
        out.append(end); at.append(len(ports) - 1)
    pts_out = [np.asarray(x, dtype=float) for x in out]
    return (pts_out, at) if return_ports else pts_out


def _ray_poly_interval(poly, ox, oy, dx, dy, eps=1e-6):
    """Exact mirror of botnav_poly.hpp::ray_poly_interval() on a CCW convex polygon."""
    s_enter, s_exit = -math.inf, math.inf
    nv = len(poly)
    for i in range(nv):
        x0, y0 = float(poly[i][0]), float(poly[i][1])
        x1, y1 = float(poly[(i + 1) % nv][0]), float(poly[(i + 1) % nv][1])
        ex, ey = x1 - x0, y1 - y0
        ln = math.hypot(ex, ey)
        if ln < 1e-12:
            continue
        num = (ex * (oy - y0) - ey * (ox - x0)) / ln
        den = (ey * dx - ex * dy) / ln
        if den > 1e-12:
            s_exit = min(s_exit, num / den)
        elif den < -1e-12:
            s_enter = max(s_enter, num / den)
        elif num < -eps:
            return False, 0.0, 0.0
    if s_enter > s_exit + eps or s_exit < 0.0:
        return False, 0.0, 0.0
    return True, max(0.0, s_enter), max(0.0, s_exit)


def _steer_walk(P, cur, target, spans, areas, ows):
    """2-pass narrow-portal lead-in matching botnav_poly.hpp::steer() 1-for-1 (with Guard D1):
    inserts centered lead-in {L_in, L_in} strictly inside convex from_area before narrow (L <= 36 u) flat two-way
    portals approached obliquely, keeping raw spans untouched."""
    pts, ports = funnel(cur, target, spans, return_ports=True)
    na = len(spans)
    if na == 0 or len(pts) <= 2:
        return pts
    triggers = {}
    for j in range(1, len(pts) - 1):
        b = ports[j]
        if b < 1 or b > na:
            continue
        k = b - 1
        if k in triggers or ows[k] != 0:
            continue
        p, q = spans[k]
        dx_pq, dy_pq = float(q[0]) - float(p[0]), float(q[1]) - float(p[1])
        L = math.hypot(dx_pq, dy_pq)
        if not (1e-4 < L <= 36.0):
            continue
        fa, ta = areas[k], areas[k + 1]
        M = np.array([(float(p[0]) + float(q[0])) * 0.5, (float(p[1]) + float(q[1])) * 0.5,
                      (float(p[2]) + float(q[2])) * 0.5], dtype=float)
        # Guard D1: exact step_push() :2300 fast-zero plane guard
        af_r, at_r = P.areas[fa], P.areas[ta]
        zf = af_r[6] * M[0] + af_r[7] * M[1] + af_r[8]
        zt = at_r[6] * M[0] + at_r[7] * M[1] + at_r[8]
        devs = max(0.0, float(af_r[9])) + max(0.0, float(at_r[9]))
        if abs(zt - zf) > 6.0 - devs:
            continue
        nin_x, nin_y = dy_pq / L, -dx_pq / L
        ok, _se, s_exit = _ray_poly_interval(P.poly[fa], M[0], M[1], nin_x, nin_y, 1e-4)
        if not ok or s_exit < 10.0:
            continue
        d = min(16.0, s_exit - 2.0)
        L_in = np.array([M[0] + d * nin_x, M[1] + d * nin_y, M[2]], dtype=float)
        prev = pts[j - 1]
        vx, vy = float(prev[0]) - M[0], float(prev[1]) - M[1]
        fwd = vx * nin_x + vy * nin_y
        lat = abs(vx * nin_y - vy * nin_x)
        if lat <= max(4.0, 0.35 * max(0.0, fwd)):
            continue
        if math.hypot(float(prev[0]) - L_in[0], float(prev[1]) - L_in[1]) <= 4.0:
            continue
        if j == 1 and fwd < d and lat <= 0.5 * L:
            continue
        triggers[k] = L_in
    if not triggers:
        return pts
    aug_spans = []
    for k, sp_ in enumerate(spans):
        if k in triggers:
            aug_spans.append((triggers[k], triggers[k]))
        aug_spans.append(sp_)
    return funnel(cur, target, aug_spans)


def steer(P, path, sp, tp):
    """Q3 over a whole route: [('walk', [xy...], [areas]) | ('link', id, takeoff, landing, yaw, runup)]. A walk stretch
    is funnelled through its portal spans (with 2-pass narrow-portal lead-in matching botnav_poly.hpp); a link steers
    to the takeoff point the route chose and resumes from its landing. yaw (v4, polygon 11-10): the approach heading,
    from the stretch's last point before the takeoff to the takeoff, clamped into the link's [h0, h1] (link_yaw);
    runup: the link row's own (0 before v4)."""
    out, cur, spans, ows, areas = [], np.asarray(sp, dtype=float), [], [], [path[0][0]]
    for i in range(len(path) - 1):
        a, via = path[i]
        bnext = path[i + 1][0]
        if via[0] == "walk":
            spans.append(P.span[via[1]]); ows.append(P.portal_ow.get(via[1], 0)); areas.append(bnext)
        else:
            m, nxt = P.entry[bnext]
            pts = _steer_walk(P, cur, m, spans, areas, ows)
            out.append(("walk", pts, areas))
            L = P.links[P.link_pairs[via[1]]["link"]]
            body = pts[-2] if len(pts) >= 2 else None
            approach = (None if body is None or float(np.linalg.norm(np.asarray(m[:2]) - np.asarray(body[:2]))) < 1e-6 else
                        math.degrees(math.atan2(float(m[1]) - float(body[1]), float(m[0]) - float(body[0]))))
            out.append(("link", via[1], m, nxt, link_yaw(float(L["h0"]), float(L["h1"]), approach), float(L["runup"])))
            cur, spans, ows, areas = nxt, [], [], [bnext]
    out.append(("walk", _steer_walk(P, cur, np.asarray(tp, dtype=float), spans, areas, ows), areas))
    return out


def grid_reach(F, s, t):
    """The floor's own shortest path over walked, FALL and glass joins (xy length), or None."""
    dist = {s: 0.0}; pq = [(0.0, s)]
    X, Y = F["ix"] * F["cell"], F["iy"] * F["cell"]
    while pq:
        dd, c = heapq.heappop(pq)
        if c == t:
            return dd
        if dd > dist.get(c, math.inf):
            continue
        for d in range(8):
            v = int(F["to"][c, d])
            if v >= 0 and F["code"][c, d] in (1, 4, 5, 6):
                w = dd + math.hypot(X[c] - X[v], Y[c] - Y[v])
                if w < dist.get(v, math.inf):
                    dist[v] = w; heapq.heappush(pq, (w, v))
    return None


def agreement(P, pairs, seed, drop_links=False):
    """(agree, disagree, links taken) over random cell pairs: routed by the planner vs reachable on the grid."""
    if drop_links:
        for a in list(P.edges):
            P.edges[a] = [e for e in P.edges[a] if e[2][0] != "link"]
        P.build_nodes()                      # the portal nodes follow the edges (design (C))
    F = P.F
    X, Y, Z = F["ix"] * F["cell"], F["iy"] * F["cell"], F["z"]
    rng = random.Random(seed)
    agree = disagree = used = 0
    for _ in range(pairs):
        s, t = rng.sample(range(F["n"]), 2)
        path, cost = P.route(np.array([X[s], Y[s], Z[s]], dtype=float), np.array([X[t], Y[t], Z[t]], dtype=float))
        g = grid_reach(F, s, t)
        if (path is not None) == (g is not None):
            agree += 1
        else:
            disagree += 1
        if path is not None:
            used += sum(1 for _a, via in path if via and via[0] == "link")
    return agree, disagree, used


def steer_check(P, pairs, seed, straight=False):
    """Q3's checks over random routed pairs: walk samples (every 4 u) outside the union of their stretch's areas
    (0.5 u tolerance), and the steer length (walks plus each link's takeoff-to-landing distance, xy) over the grid's
    own shortest path over walked, FALL and glass joins."""
    import shapely
    from shapely.geometry import Polygon
    F = P.F
    X, Y, Z = F["ix"] * F["cell"], F["iy"] * F["cell"], F["z"]
    rng = random.Random(seed)
    routed, off_routes, ratios = 0, 0, []
    for _ in range(pairs):
        s, t = rng.sample(range(F["n"]), 2)
        sp, tp = np.array([X[s], Y[s], Z[s]], dtype=float), np.array([X[t], Y[t], Z[t]], dtype=float)
        path, cost = P.route(sp, tp)
        if path is None:
            continue
        routed += 1
        steps = steer(P, path, sp, tp)
        if straight:   # the control: each walk stretch as one straight line, no funnel
            steps = [st if st[0] == "link" else ("walk", [st[1][0], st[1][-1]], st[2]) for st in steps]
        length, off = 0.0, 0
        for st in steps:
            if st[0] == "link":
                length += float(np.linalg.norm(st[2][:2] - st[3][:2])); continue
            pts, areas = st[1], st[2]
            corridor = shapely.unary_union([Polygon(P.poly[a]).buffer(0.5) for a in set(areas)])
            for a2, b2 in zip(pts, pts[1:]):
                d = float(np.linalg.norm(b2[:2] - a2[:2])); length += d
                k = max(1, int(d / 4.0))
                xs = np.array([a2[0] + (b2[0] - a2[0]) * u / k for u in range(k + 1)])
                ys = np.array([a2[1] + (b2[1] - a2[1]) * u / k for u in range(k + 1)])
                off += int(np.sum(~shapely.contains_xy(corridor, xs, ys)))
        if off:
            off_routes += 1
        g = grid_reach(F, s, t)
        if g and g > 1e-6:
            ratios.append(length / g)
    return routed, off_routes, ratios


def on_floor(P, x, y, areas):
    """'on', 'level' or 'off' for one steer sample (polygon 11-09; second form nav 11-09). Q1's rule without a radius: the
    grid key, a floor cell there within 18 u of the sample's level. The level is ANY of the stretch's areas' planes at
    (x, y), since a walk stretch may step off a ledge onto a lower area of its own; a point exactly on a cell edge
    belongs to both cells (Q1's half-to-even key, the DLL's std::nearbyint, puts an exact-edge funnel corner on one
    side only). 'level': the key holds floor only beyond 18 u of every plane (a border crossed onto another level);
    'off': the key holds no floor (a slit or a wall gap)."""
    def ks(v):
        q = v / P.pitch
        return {int(math.floor(q)), int(math.ceil(q))} if q - math.floor(q) == 0.5 else {int(round(q))}
    keys = [(kx, ky) for kx in ks(x) for ky in ks(y)]
    cells = [k for key in keys for k in P.addr.get(key, ())]
    if not cells:
        return "off"
    for a in areas:
        row = P.areas[a]
        zexp = float(row[6]) * x + float(row[7]) * y + float(row[8])
        if any(abs(float(P.cz[k]) - zexp) <= 18.0 for k in cells):
            return "on"
    return "level"


def steer_floor_check(P, pairs, seed):
    """Q3 on convex and shared files (polygon 11-09): every walk sample (each 4 u, as steer_check) of every routed pair is
    on floor at its stretch's level. Their borders are simplified inside the cells, so a sample may sit a little outside
    the polygons and still on a cell: that passes; a slit or a gap has no cell and fails. Returns (routed, samples,
    [(x, y, verdict)] of samples not 'on')."""
    F = P.F
    X, Y, Z = F["ix"] * F["cell"], F["iy"] * F["cell"], F["z"]
    rng = random.Random(seed)
    routed, samples, bad = 0, 0, []
    for _ in range(pairs):
        s, t = rng.sample(range(F["n"]), 2)
        sp, tp = np.array([X[s], Y[s], Z[s]], dtype=float), np.array([X[t], Y[t], Z[t]], dtype=float)
        path, cost = P.route(sp, tp)
        if path is None:
            continue
        routed += 1
        for st in steer(P, path, sp, tp):
            if st[0] == "link":
                continue
            pts, areas = st[1], sorted(set(st[2]))
            for a2, b2 in zip(pts, pts[1:]):
                k = max(1, int(float(np.linalg.norm(b2[:2] - a2[:2])) / 4.0))
                for u in range(k + 1):
                    x, y = float(a2[0] + (b2[0] - a2[0]) * u / k), float(a2[1] + (b2[1] - a2[1]) * u / k)
                    samples += 1
                    v = on_floor(P, x, y, areas)
                    if v != "on":
                        bad.append((round(x, 1), round(y, 1), v))
    return routed, samples, bad


def floor_control(P):
    """The floor test must fail and must pass (polygon 11-09): a floor cell whose +x neighbour key holds no cell at all; its
    centre is 'on', and the point pushed 8 u into that gap is 'off'. Returns (cell, the two verdicts)."""
    F = P.F
    for c in range(F["n"]):
        if P.cells[c] < 0:
            continue
        ix, iy = int(F["ix"][c]), int(F["iy"][c])
        if P.addr.get((ix + 1, iy)):
            continue
        x, y = ix * float(F["cell"]), iy * float(F["cell"])
        a = int(P.cells[c])
        return c, on_floor(P, x, y, [a]), on_floor(P, x + 8.0, y, [a])
    return None, None, None


def shape_check(P, seed, pairs=30):
    """Q13 and Q12's eight layers (polygon 11-10). On random routed pairs: shape with no extra equals Q2 (cost, length, the
    area list, and the turn points rebuilt from steer()); mode 2's counts and caps; a penalty of 1000 s on every area of
    the default route but the start must change at least one route over the sample (so extra can fail) and never lowers
    a cost; an area barred with x is never entered; a layer-5 write (opts bit 17) moves a cost only when opts names it,
    and Q4's kept tree is rebuilt by it. Mode 0 never repeats a point and lists each takeoff once, as the point before
    its landing (nav 11-10), with links seen so that can fail. Then every refusal by its why, and the accepted forms
    of extra (C %g, -0, x, leading zeros) answering the route's own cost. Returns the summary line."""
    F = P.F
    X, Y, Z = F["ix"] * F["cell"], F["iy"] * F["cell"], F["z"]
    rng = random.Random(seed + 40)
    same = moved = barred_ok = tried = layer_moved = links_seen = 0
    routed = None
    while tried < pairs:
        s_, t_ = rng.sample(range(F["n"]), 2)
        sp, tp = np.array([X[s_], Y[s_], Z[s_]], dtype=float), np.array([X[t_], Y[t_], Z[t_]], dtype=float)
        path, cost = P.route(sp, tp)
        if path is None or len(path) < 3:
            continue
        tried += 1
        length = P.length
        areas = [a for a, _v in path]
        pts = []
        for st in steer(P, path, sp, tp):
            if st[0] == "link":
                # the takeoff is the point before the landing: its stretch's last point (or that stretch's start, when
                # the stretch has no length)
                assert pts and np.allclose(pts[-1][:2], st[2][:2], atol=1e-3), "a link's takeoff is not listed"
                pts.append(st[3])
                links_seen += 1
            else:
                pts += list(st[1]) if not pts else list(st[1][1:])
        assert all(float(np.linalg.norm(np.asarray(u) - np.asarray(v))) > 1e-6 for u, v in zip(pts, pts[1:])), \
            "Q13 mode 0 repeats a point"
        if routed is None:
            routed = (sp, tp, cost, set(areas))
        a0 = P.shape(sp, tp, mode=0)
        a1 = P.shape(sp, tp, mode=1)
        a2 = P.shape(sp, tp, mode=2)
        assert a0[0] == cost and a0[1] == length and a0[2] == len(pts), "Q13 mode 0 differs from Q2"
        assert all(np.array_equal(u, v) for u, v in zip(a0[3:], pts[:SHAPE_ITEMS])) and len(a0) - 3 == min(len(pts), SHAPE_ITEMS)
        assert a1[:3] == [cost, length, len(areas)] and a1[3:] == areas[:SHAPE_ITEMS], "Q13 mode 1 differs from Q2's areas"
        assert a2[:4] == [cost, length, len(pts), len(areas)] and len(a2) == 4 + min(len(pts), SHAPE_EACH) + min(len(areas), SHAPE_EACH)
        same += 1
        pen = ",".join(f"{a}:1000" for a in sorted(set(areas[1:])))
        b = P.shape(sp, tp, extra=pen, mode=1)
        if b[0] is not None:
            assert b[0] >= cost - 1e-9, "an extra penalty lowered a cost"
            if b[3:] != areas[:SHAPE_ITEMS]:
                moved += 1
        mid = areas[len(areas) // 2]
        if mid != areas[0]:
            c = P.shape(sp, tp, extra=f"{mid}:x", mode=1)
            assert c[0] is None or mid not in c[3:], "a barred area was entered"
            barred_ok += 1
        P.cost(5)
        for a in set(areas[1:]):
            P.cost(5, a, 1000.0)
        d0, d5 = P.route(sp, tp)[1], P.route(sp, tp, opts=1 << 17)[1]
        assert d0 == cost, "a layer moved a route whose opts do not name it"
        if d5 is None or (not isinstance(d5, str) and d5 > cost + 1e-9):
            layer_moved += 1
        P.cost(5)
    assert moved > 0, f"penalties on the routes' own areas moved none of {tried}: extra cannot fail"
    assert layer_moved > 0, "a layer-5 write moved no route under opts bit 17"
    assert links_seen > 0, f"no link on {tried} routes: the repeated-takeoff check cannot fail"
    # Q4's kept tree is rebuilt by a layer write when opts names any layer (bit 17 too)
    sp, tp = np.array([X[0], Y[0], Z[0]], dtype=float), np.array([X[1], Y[1], Z[1]], dtype=float)
    P.dist(sp, tp, opts=1 << 17)
    before = P.searches
    P.cost(6, 0, 1.0)
    P.dist(sp, tp, opts=1 << 17)
    assert P.searches == before + 1, "a layer write did not rebuild Q4's tree for opts bit 17"
    P.cost(6)
    # refusals, each by its why
    probe = (sp, tp)
    refusals = {
        "unknown area": P.shape(*probe, extra=f"{len(P.areas)}:1"),
        "bad extra (duplicate)": P.shape(*probe, extra="0:1,0:2"),
        "bad extra (negative)": P.shape(*probe, extra="0:-1"),
        "bad extra (unparsable)": P.shape(*probe, extra="0:abc"),
        "bad extra (area -1)": P.shape(*probe, extra="-1:1"),
        "bad extra (space before the area)": P.shape(*probe, extra=" 3:1"),
        "bad extra (space before x)": P.shape(*probe, extra="3: x"),
        "bad extra (plus sign)": P.shape(*probe, extra="0:+5"),
        "bad extra (underscore)": P.shape(*probe, extra="0:1_0"),
        "bad extra (no colon)": P.shape(*probe, extra="3"),
        "bad extra (empty part)": P.shape(*probe, extra="0:1,"),
        "bad extra (not finite)": P.shape(*probe, extra="0:1e999"),
        "bad extra (ten digits)": P.shape(*probe, extra="0000000003:1"),
        "bad extra (2,049 characters)": P.shape(*probe, extra="0:0." + "0" * 2044 + "1"),
        "bad extra (65 entries)": P.shape(*probe, extra=",".join(f"{a}:1" for a in range(65))),
        "bad arguments (opts bit 20)": P.shape(*probe, opts=1 << 20),
        "bad arguments (mode 3)": P.shape(*probe, mode=3),
        "too many avoided links": P.shape(*probe, avoid=tuple(range(9))),
    }
    want = {"unknown area": "unknown area", "bad extra (duplicate)": "bad extra", "bad extra (negative)": "bad extra",
            "bad extra (unparsable)": "bad extra", "bad extra (65 entries)": "bad extra",
            "bad extra (area -1)": "bad extra", "bad extra (space before the area)": "bad extra",
            "bad extra (space before x)": "bad extra", "bad extra (plus sign)": "bad extra",
            "bad extra (underscore)": "bad extra", "bad extra (no colon)": "bad extra",
            "bad extra (empty part)": "bad extra", "bad extra (not finite)": "bad extra",
            "bad extra (ten digits)": "bad extra", "bad extra (2,049 characters)": "bad extra",
            "bad arguments (opts bit 20)": "bad arguments", "bad arguments (mode 3)": "bad arguments",
            "too many avoided links": "too many avoided links"}
    for k, r in refusals.items():
        assert r[0] is None and r[1] == want[k], f"refusal {k}: {r}"
    # accepted forms (C %g as GSC writes it, -0, x, leading zeros) on an area off a routed pair's route: the answer
    # is that route's own cost, since a cost or a bar off the best route cannot change it
    rsp, rtp, rcost, rareas = routed
    spare = next(a for a in range(len(P.areas)) if a not in rareas)
    accepted = [f"{spare}:1e-005", f"{spare}:-0", f"{spare}:5", f"{spare}:x", f"{spare}:8.08865e-005",
                f"{spare}:1.60085e+006", f"00{spare}:1", f"{spare}:0.5E3",
                f"{spare}:0." + "0" * (2048 - len(str(spare)) - 4) + "1"]    # exactly 2,048 characters
    for e in accepted:
        r = P.shape(rsp, rtp, extra=e, mode=1)
        assert r[0] == rcost, f"accepted extra {e!r}: {r[:2]}"
    assert math.copysign(1.0, P.parse_extra("0:-0")[0][0]) == 1.0, "-0 is not stored as 0"
    return (f"Q13: {same} routes equal to Q2 in modes 0-2; extra penalties moved {moved}, barred never entered "
            f"({barred_ok}); layer 5 on bit 17 moved {layer_moved}, Q4 tree rebuilt on a layer-6 write; "
            f"{len(refusals)} refusals by why, {len(accepted)} accepted forms; mode 0 never repeats a point, "
            f"{links_seen} takeoffs each listed once")


def stance_check(P, seed):
    """Q2/Q4 opts bits 4-5 FORBIDDEN (spec): with a bit set no route ENTERS an area of its class (2 crouch-only,
    3 prone-only; the start's own area may be one), no route gets cheaper, and at least one route over the sample
    changes, so the bits can fail. Returns (routes changed, routes tried)."""
    F = P.F
    X, Y, Z = F["ix"] * F["cell"], F["iy"] * F["cell"], F["z"]
    rng = random.Random(seed + 30)
    low_moved = low_tried = 0
    for _ in range(60):
        s_, t_ = rng.randrange(F["n"]), rng.randrange(F["n"])
        sp, tp = np.array([X[s_], Y[s_], Z[s_]], dtype=float), np.array([X[t_], Y[t_], Z[t_]], dtype=float)
        path, c0 = P.route(sp, tp)
        if path is None:
            continue
        low_tried += 1
        for bit, cls in ((0x10, 2), (0x20, 3)):
            pb, cb = P.route(sp, tp, opts=bit)
            if pb is None:
                low_moved += 1
                continue
            entered = [a for a, _v in pb[1:]]
            assert all(P.areas[a][3] != cls for a in entered), f"opts {bit:#x} entered a class-{cls} area"
            assert cb >= c0 - 1e-9, "a barred area made a route cheaper"
            if [a for a, _v in pb] != [a for a, _v in path]:
                low_moved += 1
    assert low_tried > 0 and low_moved > 0, f"bits 4-5 changed none of {low_tried} routes: the check cannot fail"
    return low_moved, low_tried


def questions_check(P, seed):
    """Q1 radius, Q7, Q12 and the opts/avoid against brute force and against controls that must move something
    (nav 11-09, the reference before polygon ports them). Returns one summary line; asserts on any failure."""
    F = P.F
    X, Y, Z = F["ix"] * F["cell"], F["iy"] * F["cell"], F["z"]
    rng = random.Random(seed + 20)
    # every cell's own address and height, by cell index, for the brute force
    ix_of = np.zeros(len(P.cells), dtype=np.int64); iy_of = np.zeros(len(P.cells), dtype=np.int64)
    for (ax, ay), ks in P.addr.items():
        for k in ks:
            ix_of[k], iy_of[k] = ax, ay
    gx, gy = ix_of * P.pitch, iy_of * P.pitch
    # Q1 with a radius: equal to the brute force on 400 points around random cells; and the radius must matter
    radius_only = 0
    for _ in range(400):
        c = rng.randrange(F["n"])
        q = (X[c] + rng.uniform(-24, 24), Y[c] + rng.uniform(-24, 24), Z[c] + rng.uniform(-10, 30))
        got = P.project(q, 24.0)
        base = P.project(q)
        if base is not None:
            want = base
        else:
            d = np.hypot(gx - q[0], gy - q[1]); dz = np.abs(P.cz.astype(float) - q[2])
            ok = np.flatnonzero((d <= 24.0) & (dz <= 18.0))
            want = None
            if len(ok):
                k = min(ok, key=lambda k: (float(d[k]), float(dz[k]), int(k)))
                want = (int(k), int(P.cells[k]))
            if want is not None:
                radius_only += 1
        assert got == want, f"Q1 radius at {q}: {got} against the brute force {want}"
    assert radius_only > 0, "no query needed the radius: the radius case cannot fail"
    # Q7: the out rows over every area are the portal table, and every in row is an out row of its from-area
    n_out = 0
    for a in range(len(P.areas)):
        rows_o = [r for r in P.portal_rows if r[0] == a]
        o, more = P.ports("out", a)
        assert len(o) == min(16, len(rows_o)) and more == (len(rows_o) > 16)
        n_out += len(rows_o)
        for b, pp, qq, one in P.ports("in", a)[0]:
            assert any(r[0] == b and r[1] == a for r in P.portal_rows), f"Q7: an in row of {a} from {b} is no portal"
    assert n_out == len(P.portal_rows)
    # Q12: a layer's entry cost moves routes only when opts names it; Q4 still equals Q2 under it
    moved = tried = 0
    for _ in range(40):
        s_, t_ = rng.randrange(F["n"]), rng.randrange(F["n"])
        sp, tp = np.array([X[s_], Y[s_], Z[s_]], dtype=float), np.array([X[t_], Y[t_], Z[t_]], dtype=float)
        path, c0 = P.route(sp, tp)
        if path is None or len(path) < 3:
            continue
        mid = path[len(path) // 2][0]
        P.cost(2, mid, 100.0)
        path1, c1 = P.route(sp, tp, opts=1 << 2)
        path0, c0b = P.route(sp, tp)
        q4 = P.dist(sp, tp, opts=1 << 2)
        P.cost(2)
        tried += 1
        assert abs(c0b - c0) < 1e-9, "a layer moved a route whose opts did not name it"
        assert c0 - 1e-9 <= c1 <= c0 + 100.0 + 1e-9, f"Q12: {c1} outside [{c0}, {c0 + 100}]"
        assert q4 is not None and abs(q4[0] - c1) < 1e-6, f"Q4 {q4} differs from Q2 {c1} under a layer"
        if [a for a, _v in path1] != [a for a, _v in path]:
            moved += 1
    assert tried > 0 and moved > 0, f"Q12: no route moved in {tried}: the layer check cannot fail"
    # avoid and the damage cap: a route that takes a link no longer takes it
    barred = 0
    for _ in range(300):
        s_, t_ = rng.randrange(F["n"]), rng.randrange(F["n"])
        sp, tp = np.array([X[s_], Y[s_], Z[s_]], dtype=float), np.array([X[t_], Y[t_], Z[t_]], dtype=float)
        path, c0 = P.route(sp, tp)
        used = [P.link_pairs[v[1]]["link"] for _a, v in (path or []) if v and v[0] == "link"]
        if not used:
            continue
        L = used[0]
        pa, _c = P.route(sp, tp, avoid=(L,))
        assert pa is None or L not in [P.link_pairs[v[1]]["link"] for _a, v in pa if v and v[0] == "link"], "avoid"
        hi = float(P.links[L]["damage"][1])
        if hi >= 1.0:
            cap = int(hi) - 1 if int(hi) - 1 >= 1 else 1
            if hi > cap:
                pd, _c = P.route(sp, tp, opts=cap << 8)
                taken = [P.link_pairs[v[1]]["link"] for _a, v in (pd or []) if v and v[0] == "link"]
                assert all(float(P.links[x]["damage"][1]) <= cap for x in taken), "the damage cap let a link through"
        barred += 1
        if barred >= 12:
            break
    # Q5: each row's d equals Q4's cost to its rep point x 190, rows ascending and inside the annulus, the 16 nearest by
    # Q4 over every area; seeded answers repeatable and inside the annulus; a class filter that matches no area answers
    # nothing (every area's flags are 0 today), so the filter can bar
    q5 = 0
    for _ in range(4):
        c = rng.randrange(F["n"])
        sp = np.array([X[c], Y[c], Z[c]], dtype=float)
        rows = P.near(sp, 0.0, 2000.0)
        want = []
        for a, row in enumerate(P.areas):
            if row[10] == 0:                     # G1-D: a cell-less area is never a Q5 answer (no representative cell)
                continue
            q = P.dist(sp, P.cell_point(row[5]))
            if q is not None and q[0] * RUN <= 2000.0:
                want.append((q[0] * RUN, a))
        want.sort()
        assert [a for a, _p in rows] == [a for _d, a in want[:16]], f"Q5 at {sp}: {[a for a, _p in rows]} against {want[:16]}"
        assert all(p_.shape == (3,) for _a, p_ in rows)
        s1, s2 = P.near(sp, 100.0, 1500.0, seed=7), P.near(sp, 100.0, 1500.0, seed=7)
        assert s1 is None or (s1[0] == s2[0] and np.allclose(s1[1], s2[1])), "a seed must repeat its answer"
        if s1 is not None:
            assert P.near(sp, 100.0, 1500.0, seed=-7) is not None
        assert P.near(sp, 0.0, 2000.0, filt=1 << 1) == [], "a class no area has must answer nothing"
        q5 += 1
    # bits 4-5: only where the file carries stance classes (a pre-stage-3 floor has none; stance_check is the case)
    if any(a[3] in (2, 3) for a in P.areas):
        low_moved, low_tried = stance_check(P, seed)
    else:
        low_moved = low_tried = 0
    low = (f"bits 4-5 moved {low_moved} routes of {low_tried} x 2; " if low_tried else "bits 4-5: no class-2/3 area in this file; ")
    return (f"Q1 radius = brute force on 400 points ({radius_only} needed the radius); Q7 {n_out} out rows = the table; "
            f"Q12 moved {moved} of {tried} routes; avoid/damage barred a used link on {barred} routes; " + low +
            f"Q5 = the 16 nearest by Q4 at {q5} points, seeds repeat, the class filter bars")


def synthetic_v4(path):
    """A hand-made v4 file (nav 11-10, the same case as polygon's host test): three square areas, no portals. A -> B is
    joined by a standing hop (kind 6, speed 0-60, 0.3 s, heading 80-100), a 190 flight (kind 7, 170-200, 0.4 s, heading
    0-10) and a 285 flight (kind 7, 250-290, 0.5 s, run-up only, runup 120, heading 85-95); A -> C by a 285 flight alone.
    Cell 3, at A's next address, is a no-area cell."""
    sq = lambda x0, y0: [(x0, y0), (x0 + 64.0, y0), (x0 + 64.0, y0 + 64.0), (x0, y0 + 64.0)]
    verts = sq(0.0, 0.0) + sq(0.0, 200.0) + sq(200.0, 0.0)
    cells = [(4, 4, 0.0, 0), (4, 29, 0.0, 1), (29, 4, 0.0, 2), (5, 4, 0.0, af.NO_AREA)]
    # C is a no-stand area (flags bit 2): routes reach it, Q5 never answers it
    areas = [(r, 4 * r, 4, 1, af.AREA_NO_STAND if r == 2 else 0, r, 0.0, 0.0, 0.0, 0.0, 1) for r in range(3)]
    take = (32.0, 40.0, 0.0)
    land = {1: (32.0, 232.0, 0.0), 2: (232.0, 32.0, 0.0)}
    links, members = [], []
    for kind, to, vmin, vmax, ts, h0, h1, flags, runup in ((6, 1, 0.0, 60.0, 0.3, 80.0, 100.0, 1, 0.0),
                                                          (7, 1, 170.0, 200.0, 0.4, 0.0, 10.0, 1, 0.0),
                                                          (7, 1, 250.0, 290.0, 0.5, 85.0, 95.0, 1 | 4, 120.0),
                                                          (7, 2, 250.0, 290.0, 0.5, 85.0, 95.0, 1 | 4, 120.0)):
        first = len(members)
        members.append((0, to, af.TYPED, *take, *land[to]))
        links.append((kind, 0, 0, 0, to, *take, *take, *land[to], *land[to], vmin, vmax, h0, h1, 0, 0, flags, 0.3, first, 1,
                      ts, 1, len(links), 0.9, runup))
    tables = [b"".join(af.AREA.pack(*a) for a in areas), b"".join(af.VERT.pack(*v) for v in verts), b"",
              b"".join(af.LINK4.pack(*L) for L in links), b"".join(af.MEMBER.pack(*m) for m in members),
              b"".join(af.CELL.pack(*c) for c in cells)]
    counts = (len(areas), len(verts), 0, len(links), len(members), len(cells))
    head = af.HEADER.pack(b"BNA1", 4, b"mp_synthetic".ljust(64, b"\0"), bytes(32), bytes(32), bytes([1]) * 32, 8.0,
                          *counts, *(af.fnv1a(t) for t in tables))
    Path(path).write_bytes(head + struct.pack("<I", af.fnv1a(head)) + b"".join(tables))


def speed_check(tmp):
    """v4's planning spec (nav and polygon 11-10): opts bits 6/7 rule 1, reachability unchanged, Q3's yaw clamp and
    run-up, and Q1 over a no-area cell; on synthetic_v4. Returns its summary line."""
    p = Path(tmp) / "synthetic-v4.bna"
    synthetic_v4(p)
    P = Planner(p)
    A, B, C = np.array([32.0, 32.0, 0.0]), np.array([32.0, 232.0, 0.0]), np.array([232.0, 32.0, 0.0])

    def taken(sp, tp, opts):
        path, cost = P.route(sp, tp, opts=opts)
        assert path is not None, f"opts {opts:#x}: no route ({cost})"
        ls = [P.link_pairs[via[1]]["link"] for _a, via in path if via and via[0] == "link"]
        assert len(ls) == 1, ls
        return ls[0], path
    picks = {opts: taken(A, B, opts)[0] for opts in (0, SPEED_RUN, SPEED_SPRINT, SPEED_RUN | SPEED_SPRINT)}
    assert picks == {0: 0, SPEED_RUN: 1, SPEED_SPRINT: 2, SPEED_RUN | SPEED_SPRINT: 2}, picks
    for opts in (0, SPEED_RUN, SPEED_SPRINT):
        assert taken(A, C, opts)[0] == 3, f"opts {opts:#x}: the 285-only pair lost its link"
    # Q4 agrees with Q2 under the bits (the kept tree is keyed by opts)
    for opts in (0, SPEED_RUN, SPEED_SPRINT):
        assert abs(P.dist(A, B, opts=opts)[0] - P.route(A, B, opts=opts)[1]) < 1e-9, opts
    # Q13 takes the bits now (OPTS_VALID): its cost is Q2's
    assert P.shape(A, B, opts=SPEED_RUN)[0] == P.route(A, B, opts=SPEED_RUN)[1]
    # Q3: yaw = the approach (A's point to the takeoff: 90) clamped into each link's range, run-up from the row
    for opts, yaw, runup in ((0, 90.0, 0.0), (SPEED_RUN, 10.0, 0.0), (SPEED_SPRINT, 90.0, 120.0)):
        _li, path = taken(A, B, opts)
        st = [s for s in steer(P, path, A, B) if s[0] == "link"][0]
        assert abs(st[4] - yaw) < 1e-9 and st[5] == runup, (opts, st[4], st[5])
    clamp = [((80, 100, 90), 90), ((80, 100, 120), 100), ((80, 100, 60), 80), ((80, 100, 270), 100), ((80, 100, None), 90),
             ((330, 390, None), 0), ((350, 370, 5), 5), ((350, 370, 20), 10), ((350, 370, 340), 350), ((0, 0, 180), 0),
             ((0, 0, 179), 0), ((0, 0, None), 0)]
    for (h0, h1, ap), want in clamp:
        got = link_yaw(float(h0), float(h1), None if ap is None else float(ap))
        assert abs(got - want) < 1e-9, ((h0, h1, ap), got, want)
    # Q1: the no-area cell at (40, 32) is skipped as if absent; the radius form finds A's cell 8 u off, never cell 3
    assert P.project(np.array([40.0, 32.0, 0.0])) is None
    assert P.project(np.array([40.0, 32.0, 0.0]), radius=16.0) == (0, 0)
    assert all(3 not in cs for cs in P.area_cells.values())
    # no-stand (area flags bit 2): Q2 routes onto C (above), Q5 answers B and never C; with the flag cleared C answers,
    # so the filter is what keeps it out
    rows = P.near(A, 0.0, 1e6)
    assert [a for a, _p in rows] == [0, 1], rows
    P.areas[2] = P.areas[2][:4] + (0,) + P.areas[2][5:]
    assert sorted(a for a, _p in P.near(A + 1e-3, 0.0, 1e6)) == [0, 1, 2], "with the flag cleared C must answer"
    return (f"v4 synthetic: no bit takes the hop, bit 6 the 190 flight, bit 7 (and 6+7) the 285 flight; the 285-only pair "
            f"routes under every bit; Q4 = Q2 and Q13 under the bits; Q3 yaw clamped (90, 10, 90) with run-up 0/0/120 and "
            f"{len(clamp)} clamp cases (no approach: the midpoint); Q1 skips the no-area cell; Q5 skips the no-stand area "
            f"that Q2 routes onto")


def selftest():
    """The spec a DLL loader's Q1/Q2 must meet (spec): on Rust's and Highrise's v7 floors, built here with
    areafile.write_floor_links and areafile.build (shared), the planner routes exactly the cell pairs the floor's own joins connect (Rust 200
    pairs seed 2, Highrise 100 pairs seed 1); and the same planner with its links removed must lose some Highrise
    pairs, so the agreement check can fail."""
    import tempfile
    import os
    root = os.environ.get("BWR_TEST_FIXTURES", ".")
    with tempfile.TemporaryDirectory() as tmp:
        out = [speed_check(tmp)]
        for mp, pairs, seed in (("mp_rust", 200, 2), ("mp_highrise", 100, 1)):
            nav = f"{root}/{mp}/{mp}-unbound8-v7.nav"
            lj = Path(tmp) / f"{mp}-links.json"
            af.write_floor_links(nav, lj)
            bna = Path(tmp) / f"{mp}.bna"
            bna.write_bytes(af.build(nav, str(lj)))
            a, d, u = agreement(Planner(bna, nav), pairs, seed)
            assert d == 0, f"{mp}: the planner and the floor disagree on {d} of {pairs} pairs"
            out.append(f"{mp} {a}/{pairs} (links taken {u})")
            # Q3: under builder="shared" (simplified cell borders), every walk sample stays on floor (zero "off"
            # samples via steer_floor_check), steer length stays within 1.2x of the grid's shortest path, and the
            # straight-line control leaves its areas.
            r, _off, ratios = steer_check(Planner(bna, nav), 60, 3)
            assert 0.9 <= float(np.median(ratios)) <= 1.1 and max(ratios) <= 1.2, f"{mp}: steer lengths {np.median(ratios)}, {max(ratios)}"
            rf, nf, badf = steer_floor_check(Planner(bna, nav), 60, 3)
            off_void = [b for b in badf if b[2] == "off"]
            assert not off_void and len(badf) <= max(1, nf // 1000), f"{mp}: {len(badf)} of {nf} walk samples off/level: {badf[:4]}"
            # Q4: the same cost as Q2 on every pair, and ten targets from one point cost one search
            P4 = Planner(bna, nav)
            F4 = P4.F
            X4, Y4, Z4 = F4["ix"] * F4["cell"], F4["iy"] * F4["cell"], F4["z"]
            rng4, worst, both = random.Random(seed + 10), 0.0, 0
            for _ in range(15):
                s4 = rng4.randrange(F4["n"])
                sp4 = np.array([X4[s4], Y4[s4], Z4[s4]], dtype=float)
                before = getattr(P4, "searches", 0)
                for _t in range(10):
                    t4 = rng4.randrange(F4["n"])
                    tp4 = np.array([X4[t4], Y4[t4], Z4[t4]], dtype=float)
                    q4 = P4.dist(sp4, tp4)
                    path4, c2 = P4.route(sp4, tp4)
                    assert (q4 is None) == (path4 is None), f"{mp}: Q4 and Q2 disagree on reachability"
                    if q4 is not None:
                        both += 1
                        worst = max(worst, abs(q4[0] - c2))
                assert P4.searches - before == 1, f"{mp}: ten targets from one point cost {P4.searches - before} searches"
            assert worst <= 1e-6, f"{mp}: Q4 differs from Q2 by up to {worst}"
            n4, e4 = P4.counts()
            out.append(f"Q4 = Q2 on {both} routed pairs, 1 search per 10 targets; {n4} nodes, {e4} edges")
            out.append(questions_check(P4, seed))
            out.append(shape_check(P4, seed))
            r2, off2, _ = steer_check(Planner(bna, nav), 60, 3, straight=True)
            assert off2 > 0, f"{mp}: straight lines never left the areas: the corridor check cannot fail"
            out.append(f"steer {r} routes inside their areas (length median {np.median(ratios):.2f}, max {max(ratios):.2f}); "
                       f"straight-line control: {off2} routes leave")
            if mp == "mp_highrise":
                a2, d2, _ = agreement(Planner(bna, nav), pairs, seed, drop_links=True)
                assert d2 > 0, "without its links the planner still agreed everywhere: the check cannot fail"
                out.append(f"control without links: {d2} pairs lost")
    # bits 4-5 need a floor that carries stance classes: Rust's stage-3 final floor (apply.py --stance; kept copies)
    fin = os.environ.get("BWR_TEST_FINAL_FLOORS", ".")
    PF = Planner(f"{fin}/mp_rust-final-v2.bna", f"{fin}/mp_rust-unbound8-v7s3.nav")
    lows = sum(1 for a in PF.areas if a[3] in (2, 3))
    lm, lt = stance_check(PF, 2)
    out.append(f"stance (Rust final floor, {lows} class-2/3 areas): bits 4-5 moved {lm} of {lt} x 2 routes")
    # the floor test on the capped shared builder (nav 11-10): polygon's seam fix (232dca021) and the funnel's on-portal
    # rule leave every walk sample on floor at its level; the pre-fix file of the same floor must fail, and the gap
    # control must read off, so the check can fail both ways. The files are kept copies, pinned by sha
    import hashlib
    seams = os.environ.get("BWR_TEST_SEAMS_BNA", "mp_rust-dev4-shared-seams.bna")
    prefix = os.environ.get("BWR_TEST_PREFIX_BNA", "mp_rust-dev4-shared.bna")
    # the shipped builder (11-11, 5f749c4aa): step seams bounded within half a cell, walk-off drops exact; on the same
    # floor it must pass as the exact file does, while the pre-fix file (every seam simplified, nav's 44 u case) fails
    half = os.environ.get("BWR_TEST_HALF_BNA", "mp_rust-dev4-shared-seams-half.bna")
    for path, want in ((seams, "f9f6071ed430"), (prefix, "21b0589ede81"), (half, "931b877d77cb")):
        got = hashlib.sha256(Path(path).read_bytes()).hexdigest()[:12]
        assert got == want, f"{path} is {got}, the test pinned {want}"
    navR = f"{fin}/mp_rust-unbound8-v7s3.nav"
    PS = Planner(seams, navR)
    r1, n1, bad1 = steer_floor_check(PS, 120, 7)
    assert not bad1, f"seam-fixed shared file: {len(bad1)} of {n1} walk samples not on floor at their level: {bad1[:4]}"
    rh, nh, badh = steer_floor_check(Planner(half, navR), 120, 7)
    assert not badh, f"bounded-seam file: {len(badh)} of {nh} walk samples not on floor at their level: {badh[:4]}"
    r0, n0, bad0 = steer_floor_check(Planner(prefix, navR), 120, 7)
    assert bad0, "the pre-fix shared file passed the floor test: the check cannot fail"
    fc = floor_control(PS)
    assert fc[1:] == ("on", "off"), f"the gap control read {fc}: on and off expected"
    out.append(f"floor test (Rust dev4 shared, seams f9f6071ed430): {n1} samples of {r1} routes on floor; bounded "
               f"seams 931b877d77cb: {nh} samples of {rh} routes on floor; pre-fix file "
               f"{len(bad0)} of {n0} not on (the check fails); gap control {fc}")
    out.append(v5_check())
    print("planner selftest: agree " + "; ".join(out))


V5_FINAL = ""   # Highrise (record mp_highrise-union-20261111): v5 c267b24d6d0d, v4sub 2ec565ab983c


def v5_check(pairs=300, seed=20261110):
    """planner-reads-v5 (spec, after the Viewer's IndexError): the final Highrise v5 loads, and under mask 0 its
    answers equal its v4 needs-0 subset's (the same cells, portals and link pairs, and Q2 the same path and cost on random
    cell pairs). The control: under koth's mask the hq tops come back, so the mask is read at all."""
    P5 = Planner(V5_FINAL + "mp_highrise-v5.bna", active=0)
    P4 = Planner(V5_FINAL + "mp_highrise-v4sub.bna")
    assert np.array_equal(P5.cells, P4.cells), "v5 at mask 0: its live cells are not the v4 subset's"
    assert len(P5.portal_rows) == len(P4.portal_rows) and len(P5.link_pairs) == len(P4.link_pairs), "v5 at mask 0: edges differ"
    live = [k for k in range(len(P4.cells)) if int(P4.cells[k]) != af.NO_AREA]
    rnd, same = random.Random(seed), 0
    for _ in range(pairs):
        a, b = rnd.sample(live, 2)
        sp, tp = P4.cell_point(a), P4.cell_point(b)
        p5, c5 = P5.route(sp, tp)
        p4, c4 = P4.route(sp, tp)
        assert p5 == p4 and (c5 == c4 or abs(c5 - c4) < 1e-9), f"v5 at mask 0 and v4sub answer {sp}->{tp} differently"
        same += 1
    koth = dict(af.read((Path(V5_FINAL) / "mp_highrise-v5.bna").read_bytes())["gametypes"])["koth"]
    Pk = Planner(V5_FINAL + "mp_highrise-v5.bna", active=koth)
    assert len(Pk.link_pairs) > len(P5.link_pairs) and len(Pk.absent_areas) < len(P5.absent_areas), "koth's mask changed nothing"
    return (f"v5 (Highrise final) at mask 0 = its v4 subset on {same} of {pairs} pairs, {len(P5.absent_areas)} areas absent; "
            f"koth (mask {koth}) brings back {len(P5.absent_areas) - len(Pk.absent_areas)} areas and "
            f"{len(Pk.link_pairs) - len(P5.link_pairs)} link pairs")


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "selftest":
    selftest()
    sys.exit(0)

if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "speedtest":
    import tempfile
    with tempfile.TemporaryDirectory() as _tmp:
        print("planner speedtest: " + speed_check(_tmp))
    sys.exit(0)

if __name__ == "__main__":
    bna, nav = sys.argv[1], sys.argv[2]
    pairs = int(sys.argv[3]) if len(sys.argv) > 3 else 200
    rng = random.Random(int(sys.argv[4]) if len(sys.argv) > 4 else 1)
    P = Planner(bna, nav)
    F = P.F
    X, Y, Z = F["ix"] * F["cell"], F["iy"] * F["cell"], F["z"]
    agree = disagree = links_used = 0
    examples = []
    for _ in range(pairs):
        s, t = rng.sample(range(F["n"]), 2)
        sp, tp = np.array([X[s], Y[s], Z[s]], dtype=float), np.array([X[t], Y[t], Z[t]], dtype=float)
        path, cost = P.route(sp, tp)
        g = grid_reach(F, s, t)
        if (path is not None) == (g is not None):
            agree += 1
        else:
            disagree += 1
            if len(examples) < 5:
                examples.append((s, t, "planner" if path is not None else "grid", cost if path is None else round(cost, 1)))
        if path is not None:
            links_used += sum(1 for _a, via in path if via and via[0] == "link")
    print(f"{Path(bna).name}: {pairs} random cell pairs: planner and grid agree on reachability {agree}, disagree "
          f"{disagree}; links taken {links_used}")
    for e in examples:
        print("   disagree:", e)
