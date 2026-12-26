"""
Progressive skew tuner for differential pairs  --  runs INSIDE KiCad (pcbnew Python API, KiCad 9).

Walks both traces of a pair outward from the SELECTED VIAS OR PADS and splits the skew into its causes:
every bend, pad / BGA breakout, via and jog becomes a signed step (+ = P longer). Opposite steps cancel
each other (a right bend and a left bend, for example), across the whole net. Only the UNMATCHED steps are
corrected, each as close as possible to where it arises, and a map shows what cancelled what.
Each correction is made with as few and as large waves as fit nearby (up to H_MAX), then smaller ones, then
farther away.
Signals run slower on inner layers (stripline) than on outer ones (microstrip), so the two kinds are matched
separately: skew made on the outer layers is cancelled or corrected on F.Cu / B.Cu, skew made on inner
layers on inner layers (MATCH_LAYERS).
Snakes sit on the side facing away from the partner. Both traces are thickened to offset lost coupling:
the partner widens as the snake swings away and narrows again as it comes back.

The ground beside the pair (coplanar wall) is protected: a wave that would squeeze a filled GND zone below
its minimum width is refused, so a smaller size or another place is used. Fill zones (B) before running.

USAGE (PCB editor > Tools > Scripting Console): select one via or pad of each pair, or a
whole footprint to tune every pair on it, then
    PARAMS = dict(APPLY=False)
    exec(open(r'D:/XG_Mobile_Station/plugins/diff_pair_progressive_tuner.py').read())
The walk covers every direction from the start point, through any further vias (via-in-pad included), to
the end pads. One pad or via per pair is enough; the partner's is found by itself.
Selecting only tracks also works: the walk then starts at RETIMER_REF's pad, or any end pad.
UNDO:  PARAMS = dict(ACTION="revert")  then exec again (history shared with the other two tuners).
Run before the via fence and pad tapers. Refill zones and run DRC afterwards.
"""
import math
import collections
import heapq
import json
import os

try:
    import pcbnew
except ImportError:
    raise SystemExit("Run this from KiCad's PCB editor Scripting Console (pcbnew not importable here).")

# ----------------------------------------------------------------------------- knobs (mm)
APPLY         = True
ACTION        = "tune"        # "tune" | "revert" (last step) | "revert_all" | "history"
RETIMER_REF   = "U1"          # start here when tracks, not vias, are selected

# what to correct
CANCEL_WITHIN = 1000.0        # opposite skew steps closer than this along the route cancel each other and are
                              #   left alone. 1000 = always; e.g. 5.0 also fixes bends whose match is >5 mm away
MATCH_LAYERS = "kind"         # "kind" = outer layers together, inner layers together, each group matched on its own
                              #   "each" = every layer on its own | "all" = only the total length
MIN_FIX     = 0.03            # smaller leftovers are added to the nearest bigger one
END_TOL     = 0.010           # skew allowed to remain
LASTING     = 3.0             # reporting only: skew counts as "lasting" when it persists this far

# wave size: one wave of exactly the needed size is tried first; if it does not fit, 2 smaller ones, then 3...
H_MAX       = 0.35            # tallest wave allowed (raise for bigger, fewer waves)
H_MIN       = 0.06            # smallest wave worth making when splitting
FLAT        = 0.10            # flat top on waves taller than 0.25
COMBINE     = 4.0             # unmatched bends within this distance share one bigger correction (0 = off)
REACH       = [3.0, 1000.0]   # first look this close to the mismatch with every size, then anywhere
PREFER_AFTER = 0.3            # treat a spot BEFORE the mismatch as this much farther away

# shape
SELF_GAP    = 0.1016          # copper gap between neighbouring legs
MIN_RADIUS  = 0.08            # smallest centre-line bend radius
MAX_ANGLE   = 90.0            # steepest leg angle in degrees
MARGIN      = 0.10            # straight left before a corner / via / pad
ARC_SPLIT   = 5               # width steps per bend

# thickening:  factor(extra gap) = 1 + (THICKEN_MAX - 1) * (1 - exp(-extra / THICKEN_SCALE))
THICKEN_MAX    = 1.40         # 1.0 = off
THICKEN_SCALE  = 0.09         # fit for 0.1135 mm trace, 0.1024 gap, 86 um prepreg (outer layers)
PARTNER_THICKEN = True
PARTNER_TAPER  = 0.12         # shortest distance over which the partner goes from normal to full width

# clearances
CLEAR       = 0.1016          # to other nets' tracks
VIA_CLEAR   = 0.15            # snake edge -> via copper
PARTNER_VIA_CLEAR = 0.1016    # partner swell edge -> via copper
HOLE_CLEAR  = None            # any new copper -> via hole; None = use the board's own hole clearance rule
PAD_CLEAR   = 0.20            # snake edge -> other nets' pads
BUMP_GAP    = 0.15            # to another pair's snake placed in the same run
CLR_MARGIN  = 0.005
PARTNER_TOL = 0.005

# coplanar ground wall (needs filled zones: press B first)
WALL_CHECK  = True            # never let a wave thin the ground beside the pair below the zone's minimum width
WALL_NET    = "GND"           # zones whose net name contains this count as the wall
WALL_MIN    = None            # width to keep; None = the zone's own minimum width. Larger = sturdier wall
WALL_GAP    = None            # trace-to-zone gap; None = from zone and netclass (set it if custom rules differ)
WALL_MARGIN = 0.01
COUPLED_MAX = 1.0             # farther apart than this = uncoupled; running skew is held until they rejoin
PAD_ANCHOR  = True
VERBOSE     = False           # list every wave with its coordinates
SLIDE       = 0.05            # position search step
EPS         = 1e-6
STEP        = 0.04

# ----------------------------------------------------------------------------- geometry helpers
def dist_seg(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay; L2 = dx * dx + dy * dy
    if L2 < 1e-15:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

def seg_seg_dist(p1, p2, p3, p4):
    def ccw(a, b, c):
        return (c[1] - a[1]) * (b[0] - a[0]) - (b[1] - a[1]) * (c[0] - a[0])
    if (ccw(p1, p3, p4) * ccw(p2, p3, p4) < 0) and (ccw(p1, p2, p3) * ccw(p1, p2, p4) < 0):
        return 0.0
    return min(dist_seg(p1, p3, p4), dist_seg(p2, p3, p4), dist_seg(p3, p1, p2), dist_seg(p4, p1, p2))

def circle_from_3(a, m, b):
    ax, ay = a; bx, by = m; cx, cy = b
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return None
    a2, b2, c2 = ax * ax + ay * ay, bx * bx + by * by, cx * cx + cy * cy
    ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d
    uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d
    return (ux, uy), math.hypot(ax - ux, ay - uy)

def build_arc(a, mid, b):
    cr = circle_from_3(a, mid, b)
    if cr is None:
        return None
    c, r = cr
    s = math.atan2(a[1] - c[1], a[0] - c[0])
    mm_ = math.atan2(mid[1] - c[1], mid[0] - c[0])
    e = math.atan2(b[1] - c[1], b[0] - c[0])
    ccwsm = (mm_ - s) % (2 * math.pi); ccwse = (e - s) % (2 * math.pi)
    ccw, extent = (True, ccwse) if ccwsm <= ccwse else (False, 2 * math.pi - ccwse)
    return dict(c=c, r=r, s=s, ccw=ccw, extent=extent, a=a, b=b)

def dist_arc(p, arc):
    c = arc["c"]; ang = math.atan2(p[1] - c[1], p[0] - c[0])
    d = (ang - arc["s"]) % (2 * math.pi) if arc["ccw"] else (arc["s"] - ang) % (2 * math.pi)
    if d <= arc["extent"] + 1e-9:
        return abs(math.hypot(p[0] - c[0], p[1] - c[1]) - arc["r"])
    return min(math.hypot(p[0] - arc["a"][0], p[1] - arc["a"][1]),
               math.hypot(p[0] - arc["b"][0], p[1] - arc["b"][1]))

def pad_dist(p, pad):
    cx, cy, sx, sy, ang = pad["cx"], pad["cy"], pad["sx"], pad["sy"], pad["ang"]
    dx, dy = p[0] - cx, p[1] - cy; ca, sa = math.cos(ang), math.sin(ang)
    u = dx * ca - dy * sa; v = dx * sa + dy * ca
    return math.hypot(max(abs(u) - sx / 2, 0.0), max(abs(v) - sy / 2, 0.0))

def sample_edge(p0, p1):
    L = math.hypot(p1[0] - p0[0], p1[1] - p0[1]); n = max(1, int(math.ceil(L / STEP)))
    return [(p0[0] + (k / n) * (p1[0] - p0[0]), p0[1] + (k / n) * (p1[1] - p0[1])) for k in range(n + 1)]

# ----------------------------------------------------------------------------- board readout
def to_mm(v):
    return pcbnew.ToMM(v)

def P2(vec):
    return (pcbnew.ToMM(vec.x), pcbnew.ToMM(vec.y))

def read_board(board):
    data = dict(segs=[], arcs=[], vias=[], pads=[], u1pads={}, netname={},
                seg_by_net=collections.defaultdict(list), arc_by_net=collections.defaultdict(list),
                length=collections.Counter())
    hole_clear = to_mm(board.GetDesignSettings().m_HoleClearance) if HOLE_CLEAR is None else HOLE_CLEAR
    for t in board.GetTracks():
        net = t.GetNetCode(); data["netname"][net] = t.GetNetname()
        if isinstance(t, pcbnew.PCB_VIA):
            data["vias"].append(dict(c=P2(t.GetPosition()), r=to_mm(t.GetWidth(t.TopLayer())) / 2.0, net=net,
                                     hole=to_mm(t.GetDrillValue()) / 2.0 + hole_clear))
            continue
        if isinstance(t, pcbnew.PCB_ARC):
            a, mid, b = P2(t.GetStart()), P2(t.GetMid()), P2(t.GetEnd())
            arc = build_arc(a, mid, b)
            if arc is None:
                continue
            d = dict(a=a, b=b, w=to_mm(t.GetWidth()), layer=t.GetLayer(), net=net, arc=arc, obj=t)
            data["arcs"].append(d); data["arc_by_net"][net].append(d)
        else:
            d = dict(a=P2(t.GetStart()), b=P2(t.GetEnd()), w=to_mm(t.GetWidth()),
                     layer=t.GetLayer(), net=net, obj=t)
            data["segs"].append(d); data["seg_by_net"][net].append(d)
        data["length"][net] += to_mm(t.GetLength())
    for fp in board.GetFootprints():
        is_u1 = (fp.GetReference() == RETIMER_REF)
        for pad in fp.Pads():
            pos = P2(pad.GetPosition()); sz = pad.GetSize()
            rec = dict(cx=pos[0], cy=pos[1], sx=to_mm(sz.x), sy=to_mm(sz.y),
                       ang=math.radians(pad.GetOrientationDegrees()), net=pad.GetNetCode(), obj=pad, fpobj=fp)
            data["pads"].append(rec)
            if is_u1:
                data["u1pads"][pad.GetNetCode()] = pos
    data["pad_stub"] = collections.Counter()          # net-end -> pad-anchor gap, so len == KiCad's
    if PAD_ANCHOR:
        verts = collections.defaultdict(list)
        for s in data["segs"]:
            verts[s["net"]].extend((s["a"], s["b"]))
        for a in data["arcs"]:
            verts[a["net"]].extend((a["a"], a["b"]))
        for pd in data["pads"]:
            vs = verts.get(pd["net"])
            if not vs:
                continue
            ax, ay = pd["cx"], pd["cy"]
            dmin = min(math.hypot(v[0] - ax, v[1] - ay) for v in vs)
            if dmin <= 0.5 * math.hypot(pd["sx"], pd["sy"]) + 0.05:   # a track end lands in this pad
                data["pad_stub"][pd["net"]] += dmin
    data["name2net"] = {v: k for k, v in data["netname"].items()}
    return data

# ----------------------------------------------------------------------------- spatial hash
CELL = 0.6
def cells(x0, y0, x1, y1, pad=0.7):
    for cx in range(int((x0 - pad) // CELL), int((x1 + pad) // CELL) + 1):
        for cy in range(int((y0 - pad) // CELL), int((y1 + pad) // CELL) + 1):
            yield (cx, cy)

class Oracle:
    """Clearance oracle over board copper (+ meanders added as we go)."""
    def __init__(self, data):
        self.grid = collections.defaultdict(list)
        for s in data["segs"]:
            self._add("seg", s, (min(s["a"][0], s["b"][0]), min(s["a"][1], s["b"][1]),
                                 max(s["a"][0], s["b"][0]), max(s["a"][1], s["b"][1])))
        for a in data["arcs"]:
            r = a["arc"]["r"]; c = a["arc"]["c"]
            self._add("arc", a, (c[0] - r, c[1] - r, c[0] + r, c[1] + r))
        for v in data["vias"]:
            self._add("via", v, (v["c"][0], v["c"][1], v["c"][0], v["c"][1]))
        for p in data["pads"]:
            rr = 0.5 * math.hypot(p["sx"], p["sy"])
            self._add("pad", p, (p["cx"] - rr, p["cy"] - rr, p["cx"] + rr, p["cy"] + rr))

    def _add(self, kind, obj, bb):
        for c in cells(*bb):
            self.grid[c].append((kind, obj))

    def add_bump(self, a, b, w, layer, net):
        o = dict(a=a, b=b, w=w, layer=layer, net=net)
        self._add("bump", o, (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1])))

    def edge_ok(self, p0, p1, layer, skip_nets, hb, via_clear=None):
        """min clearance slack of a new edge (>=0 means it meets every rule)."""
        vc = VIA_CLEAR if via_clear is None else via_clear
        worst = 1e9; seen = set()
        x0, y0 = min(p0[0], p1[0]), min(p0[1], p1[1]); x1, y1 = max(p0[0], p1[0]), max(p0[1], p1[1])
        for c in cells(x0, y0, x1, y1):
            for (kind, obj) in self.grid.get(c, ()):
                oid = id(obj)
                if oid in seen:
                    continue
                seen.add(oid)
                if kind == "seg":
                    if obj["net"] in skip_nets or obj["layer"] != layer:
                        continue
                    slack = seg_seg_dist(p0, p1, obj["a"], obj["b"]) - hb - obj["w"] / 2 - CLEAR
                elif kind == "bump":
                    if obj["net"] in skip_nets or obj["layer"] != layer:
                        continue
                    slack = seg_seg_dist(p0, p1, obj["a"], obj["b"]) - hb - obj["w"] / 2 - BUMP_GAP
                elif kind == "arc":
                    if obj["net"] in skip_nets or obj["layer"] != layer:
                        continue
                    slack = min(dist_arc(p, obj["arc"]) for p in sample_edge(p0, p1)) - hb - obj["w"] / 2 - CLEAR
                elif kind == "via":
                    if obj["net"] in skip_nets:
                        continue
                    slack = dist_seg(obj["c"], p0, p1) - hb - max(obj["r"] + vc, obj["hole"])
                else:  # pad
                    if obj["net"] in skip_nets or not obj["obj"].IsOnLayer(layer):
                        continue
                    slack = min(pad_dist(p, obj) for p in sample_edge(p0, p1)) - hb - PAD_CLEAR
                if slack < worst:
                    worst = slack
        return worst

# ----------------------------------------------------------------------------- path -> runs
def order_path(data, net):
    ss = []
    for s in data["seg_by_net"][net]:
        ss.append(dict(kind="seg", a=s["a"], b=s["b"], w=s["w"], layer=s["layer"], ref=s))
    for a in data["arc_by_net"][net]:
        ss.append(dict(kind="arc", a=a["a"], b=a["b"], w=a["w"], layer=a["layer"], ref=a))
    pad = data["u1pads"].get(net)
    if not pad:
        return ss
    cur = pad; path = []; used = [False] * len(ss)
    for _ in range(len(ss)):
        best = -1; flip = False; bd = 1e9
        for i, s in enumerate(ss):
            if used[i]:
                continue
            d1 = math.hypot(s["a"][0] - cur[0], s["a"][1] - cur[1])
            d2 = math.hypot(s["b"][0] - cur[0], s["b"][1] - cur[1])
            if d1 < bd:
                bd, best, flip = d1, i, False
            if d2 < bd:
                bd, best, flip = d2, i, True
        if best < 0 or bd > 0.25:
            break
        s = dict(ss[best]); used[best] = True
        if flip:
            s["a"], s["b"] = s["b"], s["a"]
        path.append(s); cur = s["b"]
    return path

def build_runs(data, path):
    def has_via_at(pt):
        return any(math.hypot(v["c"][0] - pt[0], v["c"][1] - pt[1]) < 0.06 for v in data["vias"])
    runs = []; cur = None
    for el in path:
        if el["kind"] != "seg":
            cur = None; continue
        d = math.hypot(el["b"][0] - el["a"][0], el["b"][1] - el["a"][1])
        if d < 1e-6:
            continue
        dv = ((el["b"][0] - el["a"][0]) / d, (el["b"][1] - el["a"][1]) / d)
        if cur is not None:
            dot = cur["dir"][0] * dv[0] + cur["dir"][1] * dv[1]
            cont = math.hypot(el["a"][0] - cur["b"][0], el["a"][1] - cur["b"][1]) < 1e-4
            if dot > 0.9999 and cont and abs(cur["w"] - el["w"]) < 5e-4 and not has_via_at(el["a"]):
                cur["b"] = el["b"]; cur["members"].append(el["ref"]); continue
        cur = dict(a=el["a"], b=el["b"], w=el["w"], layer=el["layer"], dir=dv, members=[el["ref"]])
        runs.append(cur)
    return runs

def _closest_point(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay; L2 = dx * dx + dy * dy
    if L2 < 1e-15:
        return (ax, ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return (ax + t * dx, ay + t * dy)

def partner_slack(p0, p1, hb, paired_path, layer):
    """Min clearance slack of an excursion edge vs the partner path (catches wrong-side placement)."""
    worst = 1e9
    for s in paired_path:
        if s.get("layer") != layer:
            continue
        sl = seg_seg_dist(p0, p1, s["a"], s["b"]) - hb - s["w"] / 2 - CLEAR
        if sl < worst:
            worst = sl
    return worst

def choose_outboard(seg, paired_path):
    A, B = seg["a"], seg["b"]; M = ((A[0] + B[0]) / 2, (A[1] + B[1]) / 2)
    ux, uy = B[0] - A[0], B[1] - A[1]; L = math.hypot(ux, uy)
    if L < 1e-9:
        return +1
    ux, uy = ux / L, uy / L; nx, ny = -uy, ux
    best = None; bd = 1e9                         # nearest POINT on the partner path to the run midpoint
    for s in paired_path:
        cp = _closest_point(M, s["a"], s["b"])
        d = math.hypot(cp[0] - M[0], cp[1] - M[1])
        if d < bd:
            bd, best = d, cp
    if best is None:
        return +1
    return -1 if ((best[0] - M[0]) * nx + (best[1] - M[1]) * ny) > 0 else +1

# ----------------------------------------------------------------------------- shared helpers
def _edge_check_segs(e):
    """Straight sub-segments used to clearance-check an edge; an arc (5-tuple) splits at its mid."""
    return [(e[0], e[4]), (e[4], e[1])] if len(e) > 4 else [(e[0], e[1])]

def run_len(r):
    return math.hypot(r["b"][0] - r["a"][0], r["b"][1] - r["a"][1])

def diff_partner(name):
    """The complementary net name of a diff pair, by suffix convention (P/N, +/-, _P/_N)."""
    if not name:
        return None
    for a, b in (("_P", "_N"), ("_N", "_P")):
        if name.endswith(a):
            return name[:-2] + b
    for a, b in (("P", "N"), ("N", "P"), ("+", "-"), ("-", "+")):
        if name.endswith(a):
            return name[:-1] + b
    return None

def order_chain(els):
    """Order/orient loose segments head-to-tail into chains (build_runs then merges collinear)."""
    Q = lambda p: (round(p[0], 4), round(p[1], 4))
    adj = collections.defaultdict(list)
    for i, e in enumerate(els):
        adj[Q(e["a"])].append((i, 0)); adj[Q(e["b"])].append((i, 1))
    used = [False] * len(els); out = []
    def walk(key):
        while True:
            nxt = next(((i, end) for (i, end) in adj[key] if not used[i]), None)
            if nxt is None:
                break
            i, end = nxt; used[i] = True; e = dict(els[i])
            if end == 1:
                e["a"], e["b"] = e["b"], e["a"]
            out.append(e); key = Q(e["b"])
    for key, lst in list(adj.items()):
        if sum(1 for (i, _) in lst if not used[i]) == 1:
            walk(key)
    for i in range(len(els)):
        if not used[i]:
            walk(Q(els[i]["a"]))
    return out

# ----------------------------------------------------------------------------- snake geometry
def width_factor(extra):
    """Width multiplier that offsets the coupling lost when the edge gap grows by `extra`."""
    if THICKEN_MAX <= 1.0 or extra <= 0.0:
        return 1.0
    return 1.0 + (THICKEN_MAX - 1.0) * (1.0 - math.exp(-extra / THICKEN_SCALE))

def leg_shape(h, w0):
    """(radius, angle, straight, dx, length) of one valley-to-crest leg of height h."""
    r = max(MIN_RADIUS, 0.5 * (w0 * width_factor(h) + SELF_GAP))
    lim = math.radians(max(20.0, min(90.0, MAX_ANGLE)))
    full = 2.0 * r * (1.0 - math.cos(lim))
    if h <= full:
        th = math.acos(max(-1.0, 1.0 - h / (2.0 * r))); st = 0.0
    else:
        th = lim; st = (h - full) / math.sin(lim)
    return r, th, st, 2.0 * r * math.sin(th) + st * math.cos(th), 2.0 * r * th + st

def cell_dx(h, w0):
    return 2.0 * leg_shape(h, w0)[3]

def cell_gain(h, w0):
    r, th, st, dx, ln = leg_shape(h, w0)
    return 2.0 * (ln - dx)

def solve_h(g, w0, hi):
    lo = 0.0
    for _ in range(60):
        m = 0.5 * (lo + hi)
        if cell_gain(m, w0) < g:
            lo = m
        else:
            hi = m
    return 0.5 * (lo + hi)

def cell_path(h, w0, flat=0.0):
    """One snake period in (t, o): list of (start, end, mid-or-None, width)."""
    r, th, st, dx, _ = leg_shape(h, w0); n = max(1, int(ARC_SPLIT)); up = []
    low = lambda f: (r * math.sin(f), r * (1.0 - math.cos(f)))
    top = lambda f: (dx - r * math.sin(f), h - r * (1.0 - math.cos(f)))
    for k in range(n):
        f0, f1 = th * k / n, th * (k + 1) / n
        up.append((low(f0), low(f1), low(0.5 * (f0 + f1))))
    if st > 1e-5:
        up.append((low(th), top(th), None))
    for k in range(n):
        f0, f1 = th * (n - k) / n, th * (n - k - 1) / n
        up.append((top(f0), top(f1), top(0.5 * (f0 + f1))))
    mir = lambda q: (2.0 * dx + flat - q[0], q[1])
    crest = [((dx, h), (dx + flat, h), None)] if flat > 1e-5 else []
    path = up + crest + [(mir(b), mir(a), mir(m) if m else None) for (a, b, m) in reversed(up)]
    # use the offset nearest the partner, so a piece never bulges into the pair gap
    return [(a, b, m, w0 * width_factor(min(a[1], b[1]))) for (a, b, m) in path]

def snake_factor(path, x):
    """Width factor opposite position x along one wave: follows the wave's local swing."""
    o = 0.0
    for a, b, m, w in path:
        for p, q in (((a, m), (m, b)) if m else ((a, b),)):
            lo, hi = min(p[0], q[0]), max(p[0], q[0])
            if lo - 1e-9 <= x <= hi + 1e-9:
                f = (x - p[0]) / (q[0] - p[0]) if hi - lo > 1e-9 else 1.0
                o = max(o, p[1] + (q[1] - p[1]) * f)
    return width_factor(o)

def frame(run, side):
    A, B = run["a"], run["b"]; L = run_len(run)
    ux, uy = (B[0] - A[0]) / L, (B[1] - A[1]) / L; nx, ny = -uy * side, ux * side
    return lambda t, o=0.0: (A[0] + ux * t + nx * o, A[1] + uy * t + ny * o)

def cell_edges(P, t0, path):
    out = []
    for a, b, m, w in path:
        e = (P(t0 + a[0], a[1]), P(t0 + b[0], b[1]), w, "exc")
        out.append(e + (P(t0 + m[0], m[1]),) if m else e)
    return out

def partner_gap_loss(q0, q1, w, run, paired_path):
    """How much closer an edge gets to the partner than the straight trace already is."""
    loss = 0.0
    for s in paired_path:
        if s["layer"] != run["layer"]:
            continue
        g = seg_seg_dist(q0, q1, s["a"], s["b"]) - w / 2 - s["w"] / 2
        if g < 0.5:
            base = seg_seg_dist(run["a"], run["b"], s["a"], s["b"]) - run["w"] / 2 - s["w"] / 2
            loss = max(loss, min(base, 0.5) - g)
    return loss

# ----------------------------------------------------------------------------- partner swell
def swell(oracle, R, spans, side, skip, net=None, tracks=()):
    """One-sided widening of straight piece R that follows the waves in `spans` [(from, to, wave start,
    wave shape)], growing to `side` (away from the snake) so the pair gap is untouched. -> edges or None"""
    L = run_len(R); w0 = R["w"]
    P = frame(dict(a=R["a"], b=R["b"]), side)
    cuts = set([0.0, L])
    for a, b, _, _ in spans:
        n = max(4, int(math.ceil((b - a) / 0.02)))
        cuts.update(a + (b - a) * i / n for i in range(n + 1))
    cuts = sorted(cuts); cuts = [c for i, c in enumerate(cuts) if i == 0 or c - cuts[i - 1] > 1e-4]
    cuts[-1] = L
    segs = list(zip(cuts, cuts[1:])); ws = []
    for a, b in segs:
        m = 0.5 * (a + b)
        f = max([snake_factor(path, m - at) for x, y, at, path in spans if x <= m <= y] or [1.0])
        w = w0 * f
        for _ in range(3):                    # growth is one-sided: the outer edge moves by the full amount
            if w <= w0 + 1e-6:
                break
            o = (w - w0) / 2
            sl = oracle.edge_ok(P(a, o), P(b, o), R["layer"], skip, w / 2, via_clear=PARTNER_VIA_CLEAR)
            if oracle.wall is not None and oracle.wall.need.get(R["layer"]):      # keep the wall on this side too
                c, d = P(m, 0.0), P(m, 1.0); ext = w - w0 / 2 + oracle.wall.clearance(net, R["layer"])
                sl = min(sl, oracle.wall.slack(c, (d[0] - c[0], d[1] - c[1]), R["layer"], net, ext) + CLR_MARGIN,
                         oracle.wall.neck(oracle, P(a, o), P(b, o), w, R["layer"], net, skip, tracks) + CLR_MARGIN)
            if sl >= CLR_MARGIN:
                break
            w = max(w0, w + sl - CLR_MARGIN)
        ws.append(w)
    slope = max(1e-6, max(ws) - w0) / max(0.03, PARTNER_TAPER)
    mids = [0.5 * (a + b) for a, b in segs]
    ws = [min(w, w0 + slope * min(x, L - y)) for w, (x, y) in zip(ws, segs)]      # normal width at both ends
    for order in (range(1, len(ws)), range(len(ws) - 2, -1, -1)):
        for i in order:
            j = i - 1 if order.step > 0 else i + 1
            ws[i] = min(ws[i], ws[j] + slope * abs(mids[i] - mids[j]))
    if max(ws) <= w0 + 0.002:
        return None
    off = [0.0] + [(max(ws[i], ws[i + 1]) - w0) / 2 for i in range(len(ws) - 1)] + [0.0]   # never bulge inward
    edges = []
    for i, (a, b) in enumerate(segs):
        last = edges[-1] if edges else None
        if last and abs(last[2] - ws[i]) < 1e-6 and max(abs(off[i] - off[i + 1]), abs(last[4] - off[i])) < 1e-6:
            edges[-1] = (last[0], P(b, off[i + 1]), ws[i], last[3], off[i])     # merge equal pieces
            continue
        edges.append((P(a, off[i]), P(b, off[i + 1]), ws[i],
                      "pexc" if ws[i] > w0 + 1e-6 else "pbase", off[i] if off[i] == off[i + 1] else 9.0))
    edges = [e[:4] for e in edges]
    return edges

# ----------------------------------------------------------------------------- layer groups
def group_of(layer):
    """Layers with the same group may cancel or correct each other's skew."""
    if MATCH_LAYERS == "all":
        return "all layers"
    if MATCH_LAYERS == "each":
        return pcbnew.GetBoard().GetLayerName(layer) if pcbnew.GetBoard() else "layer %d" % layer
    return "outer layers" if layer in (pcbnew.F_Cu, pcbnew.B_Cu) else "inner layers"

def sections(path):
    """[(group, position where it ends)] along a path. The change sits at the centre of the via."""
    out = []; jumps = []
    for p in path:
        if p["kind"] == "jump":
            jumps.append(p); continue
        g = group_of(p["layer"])
        if not out:
            out.append([g, 0.0])
        elif out[-1][0] != g:
            out[-1][1] = jumps[0]["s"] + jumps[0]["len"] if jumps else p["s"]
            out.append([g, 0.0])
        jumps = []
    out[-1][1] = path[-1]["s"] + path[-1]["len"]
    return [tuple(x) for x in out]

# ----------------------------------------------------------------------------- walking the net
def net_graph(data, net):
    """Graph of a net: track ends joined by copper, plus via centres and pad centres."""
    adj = collections.defaultdict(list); pts = {}
    def node(p, layer):
        k = (round(p[0], 3), round(p[1], 3), layer); pts.setdefault(k, p); return k
    def link(a, b, ln, el):
        adj[a].append((b, ln, el, False)); adj[b].append((a, ln, el, True))
    for t in data["seg_by_net"][net]:
        ln = math.hypot(t["b"][0] - t["a"][0], t["b"][1] - t["a"][1])
        if ln > 1e-6:
            link(node(t["a"], t["layer"]), node(t["b"], t["layer"]), ln, dict(kind="seg", ref=t))
    for t in data["arc_by_net"][net]:
        link(node(t["a"], t["layer"]), node(t["b"], t["layer"]), t["arc"]["r"] * t["arc"]["extent"],
             dict(kind="arc", ref=t))
    track_nodes = list(pts.items())
    for i, v in enumerate(data["vias"]):
        if v["net"] != net:
            continue
        k = ("via", i); pts[k] = v["c"]
        for n, p in track_nodes:
            d = math.hypot(p[0] - v["c"][0], p[1] - v["c"][1])
            if d <= v["r"] + 0.005:
                link(k, n, d, dict(kind="jump"))
    for i, pd in enumerate(data["pads"]):
        if pd["net"] != net:
            continue
        k = ("pad", i); pts[k] = (pd["cx"], pd["cy"])
        for n, p in track_nodes:
            if pad_dist(p, pd) <= 0.005 and pd["obj"].IsOnLayer(n[2]):
                link(k, n, math.hypot(p[0] - pd["cx"], p[1] - pd["cy"]) if PAD_ANCHOR else 0.0, dict(kind="jump"))
        for j, v in enumerate(data["vias"]):              # via-in-pad: the trace may leave on another layer
            if v["net"] == net and pad_dist(v["c"], pd) <= 0.005:
                link(k, ("via", j), math.hypot(v["c"][0] - pd["cx"], v["c"][1] - pd["cy"]) if PAD_ANCHOR else 0.0,
                     dict(kind="jump"))
    return adj, pts

def branches(adj, start):
    """Every route leaving `start`, each as the ordered path to its farthest pad (or loose end)."""
    out = []; taken = {start}
    for first in sorted(adj[start], key=lambda e: e[1]):
        if first[0] in taken:
            continue
        dist = {first[0]: first[1]}; prev = {first[0]: (start, first)}; heap = [(first[1], str(first[0]), first[0])]
        done = set()
        while heap:
            d, _, u = heapq.heappop(heap)
            if u in done:
                continue
            done.add(u)
            for e in adj[u]:
                if e[0] != start and d + e[1] < dist.get(e[0], 1e18) - 1e-12:
                    dist[e[0]] = d + e[1]; prev[e[0]] = (u, e); heapq.heappush(heap, (d + e[1], str(e[0]), e[0]))
        taken |= done
        ends = [n for n in done if n[0] == "pad"] or list(done)
        end = max(ends, key=lambda n: dist[n]); steps = []; n = end
        while n != start:
            n, e = prev[n]; steps.append(e)
        steps.reverse(); path = []; s = 0.0
        for (_, ln, el, back) in steps:
            t = el.get("ref"); p = dict(kind=el["kind"], s=s, len=ln, ref=t); s += ln
            if t:
                p.update(a=t["b"] if back else t["a"], b=t["a"] if back else t["b"], w=t["w"], layer=t["layer"])
            path.append(p)
        if any(p["kind"] != "jump" for p in path):
            out.append(dict(path=path, length=s, end=end))
    return out

def flatten(path, step):
    """[(s, point, layer)] along a path; arcs are sampled along the curve."""
    out = []
    for p in path:
        if p["kind"] == "jump":
            continue
        n = max(1, int(math.ceil(p["len"] / step)))
        if p["kind"] == "arc":
            g = p["ref"]["arc"]; back = p["a"] != p["ref"]["a"]; sg = 1.0 if g["ccw"] else -1.0
        for k in range(n + 1):
            f = k / n
            if p["kind"] == "arc":
                a = g["s"] + sg * g["extent"] * (1.0 - f if back else f)
                q = (g["c"][0] + g["r"] * math.cos(a), g["c"][1] + g["r"] * math.sin(a))
            else:
                q = (p["a"][0] + (p["b"][0] - p["a"][0]) * f, p["a"][1] + (p["b"][1] - p["a"][1]) * f)
            out.append((p["s"] + p["len"] * f, q, p["layer"]))
    return out

def skew_profile(bp, bn):
    """Running skew along the pair: rows [s on P, t on N, s - t, point], P and N matched side by side."""
    A = flatten(bp["path"], 0.05); B = flatten(bn["path"], 0.05); rows = [[0.0, 0.0, 0.0, A[0][1], A[0][2]]]
    j = 0; t = 0.0; r = 0.0
    for s, p, layer in A:
        best = None; i = j
        while i > 0 and B[i][0] > t - 0.3:
            i -= 1
        while i < len(B) - 1 and B[i][0] <= t + 2.0:
            (t0, q0, l0), (t1, q1, l1) = B[i], B[i + 1]
            if l0 == l1 == layer and t1 - t0 > 1e-9:
                dx, dy = q1[0] - q0[0], q1[1] - q0[1]; L2 = dx * dx + dy * dy
                f = max(0.0, min(1.0, ((p[0] - q0[0]) * dx + (p[1] - q0[1]) * dy) / L2)) if L2 > 1e-15 else 0.0
                d = math.hypot(p[0] - q0[0] - f * dx, p[1] - q0[1] - f * dy)
                if best is None or d < best[0] - 1e-6:
                    best = (d, t0 + f * (t1 - t0), i)
            i += 1
        if best and best[0] <= COUPLED_MAX:
            t = max(t, best[1]); j = best[2]; r = s - t
        rows.append([s, min(bn["length"], max(0.0, s - r)), r, p, layer])
    rows.append([bp["length"], bn["length"], bp["length"] - bn["length"], A[-1][1], A[-1][2]])
    return rows

def host_runs(branch, net):
    """Straight sections of a branch, with their position along it."""
    runs = []; cur = None
    for p in branch["path"]:
        if p["kind"] != "seg":
            cur = None; continue
        d = ((p["b"][0] - p["a"][0]) / p["len"], (p["b"][1] - p["a"][1]) / p["len"])
        if (cur and d[0] * cur["dir"][0] + d[1] * cur["dir"][1] > 0.99999 and cur["layer"] == p["layer"]
                and abs(cur["w"] - p["w"]) < 5e-4):
            cur["b"] = p["b"]; cur["members"].append(p["ref"])
        else:
            cur = dict(a=p["a"], b=p["b"], w=p["w"], layer=p["layer"], dir=d, members=[p["ref"]], s=p["s"],
                       cells=[], net=net)
            runs.append(cur)
    for r in runs:
        r["locked"] = any(m["obj"].IsLocked() for m in r["members"])
    return runs

# ----------------------------------------------------------------------------- coplanar ground wall
class Wall:
    """The filled ground beside the traces. A wave pushes that ground back by the zone clearance; if less
    than the zone's minimum width were left, KiCad would drop the fill there and open the side wall."""
    def __init__(self, board, data):
        self.grid = collections.defaultdict(list); self.need = {}; self.zone = {}; self.clear = {}; self.added = []
        self.unfilled = 0; self.hits = 0
        self.grounds = set(n for n, nm in data["netname"].items() if WALL_NET.upper() in (nm or "").upper())
        if not WALL_CHECK:
            return
        used = set(t["layer"] for t in data["segs"] + data["arcs"])
        rule = to_mm(board.GetDesignSettings().m_MinClearance)
        for t in data["segs"]:                             # netclass clearance per net, once
            if t["net"] not in self.clear:
                try:
                    self.clear[t["net"]] = max(rule, to_mm(t["obj"].GetOwnClearance(t["layer"])))
                except Exception:
                    self.clear[t["net"]] = max(rule, CLEAR)
        gaps = {}; biggest = {}
        for num, z in enumerate(board.Zones()):
            if z.GetIsRuleArea() or WALL_NET.upper() not in (z.GetNetname() or "").upper():
                continue
            for layer in used:
                if not z.IsOnLayer(layer):
                    continue
                if not z.HasFilledPolysForLayer(layer) or z.GetFilledPolysList(layer).OutlineCount() == 0:
                    self.unfilled += 1; continue
                polys = z.GetFilledPolysList(layer)
                for i in range(polys.OutlineCount()):
                    self._chain(polys.Outline(i), layer, num)
                    for k in range(polys.HoleCount(i)):
                        self._chain(polys.Hole(i, k), layer, num)
                try:
                    own = to_mm(z.GetLocalClearance() or 0)
                except Exception:
                    own = 0.0
                width = to_mm(z.GetMinThickness()) if WALL_MIN is None else WALL_MIN
                self.zone[num] = width; size = sum(abs(polys.Outline(i).Area()) for i in range(polys.OutlineCount()))
                if size > biggest.get(layer, 0.0):         # the main ground pour sets the clearance on this layer
                    biggest[layer] = size; self.need[layer] = (width, own)
                gaps[layer] = max(gaps.get(layer, 0.0), to_mm(z.GetThermalReliefGap()))
        for n, pd in enumerate(data["pads"]):              # ground pads are part of the wall, thermal gap included
            if WALL_NET.upper() not in (pd["obj"].GetNetname() or "").upper():
                continue
            for layer, gap in gaps.items():
                if pd["obj"].IsOnLayer(layer):
                    ca, sa = math.cos(pd["ang"]), math.sin(pd["ang"]); hx, hy = pd["sx"] / 2 + gap + 0.02, pd["sy"] / 2 + gap + 0.02
                    c = [(pd["cx"] + u * ca + v * sa, pd["cy"] - u * sa + v * ca) for u, v in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]
                    for a, b in zip(c, c[1:] + c[:1]):
                        self._edge(a, b, layer, ("pad", n))

    def _chain(self, line, layer, num):
        q = [P2(line.CPoint(i)) for i in range(line.PointCount())]
        for a, b in zip(q, q[1:] + q[:1]):
            self._edge(a, b, layer, num)

    def _edge(self, a, b, layer, num):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 2.0))        # long edges: hash them in pieces
        cs = set()
        for i in range(n):
            p = (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
            q = (a[0] + (b[0] - a[0]) * (i + 1) / n, a[1] + (b[1] - a[1]) * (i + 1) / n)
            cs.update(cells(min(p[0], q[0]), min(p[1], q[1]), max(p[0], q[0]), max(p[1], q[1]), 0.02))
        e = (a, b, num)
        for c in cs:
            self.grid[(layer,) + c].append(e)

    def clearance(self, net, layer):
        return max(self.clear.get(net, CLEAR), self.need[layer][1]) if WALL_GAP is None else WALL_GAP

    def ground(self, p, d, layer, reach):
        """First stretch of ground met going from p in direction d: (from, to, minimum width) or None."""
        # Look a little farther than reach so that a stretch starting near its end is measured correctly.
        far = reach + 0.6; q = (p[0] + d[0] * far, p[1] + d[1] * far); seen = set(); hits = collections.defaultdict(list)
        for c in cells(min(p[0], q[0]), min(p[1], q[1]), max(p[0], q[0]), max(p[1], q[1]), 0.02):
            for e in self.grid.get((layer,) + c, ()):
                if id(e) in seen:
                    continue
                seen.add(id(e)); (ax, ay), (bx, by), num = e
                sa = (ax - p[0]) * d[1] - (ay - p[1]) * d[0]; sb = (bx - p[0]) * d[1] - (by - p[1]) * d[0]
                if (sa > 0) == (sb > 0):
                    continue
                f = sa / (sa - sb); t = (ax + (bx - ax) * f - p[0]) * d[0] + (ay + (by - ay) * f - p[1]) * d[1]
                if 0 < t <= far:
                    hits[num].append(t)
        spans = []
        for num, ts in hits.items():                       # the start point is trace copper, so it is outside
            ts.sort(); ts += [far] if len(ts) % 2 else []
            spans += [(a, b, self.zone.get(num, 0.0)) for a, b in zip(ts[::2], ts[1::2])]
        spans.sort(); out = None
        for a, b, width in spans:
            if out is None:
                if b - a > 1e-5:
                    out = [a, b, width]
            elif a <= out[1] + 1e-4:
                out[1] = max(out[1], b); out[2] = max(out[2], width)
            else:
                break
        return out if out and out[0] <= reach else None

    def slack(self, p, d, layer, net, ext):
        """Spare wall width at one section once trace copper + clearance reaches `ext` from p."""
        g = self.ground(p, d, layer, ext); need = (g[2] if g else 0.0) + WALL_MARGIN
        if g is None or g[0] >= ext - 1e-6:                # no wall here, or the wave does not touch it
            return 1e9
        sl = g[1] - ext - need
        if sl >= 0:                                        # waves already placed on the other side of this wall
            q0 = (p[0] + d[0] * ext, p[1] + d[1] * ext); q1 = (q0[0] + d[0] * need, q0[1] + d[1] * need)
            for a, b, w, ly, n2 in self.added:
                if ly == layer and n2 != net and abs(a[0] - q0[0]) < 2 and abs(a[1] - q0[1]) < 2:
                    sl = min(sl, seg_seg_dist(q0, q1, a, b) - w / 2 - self.clearance(n2, layer))
        return sl

    def neck(self, oracle, q0, q1, w, layer, net, skip, tracks):
        """Spare width of the narrowest ground neck, in ANY direction, between this piece of copper and other
        nets. Only necks that carry ground today count. Returns 1e9 when nothing is at risk."""
        need = max(self.zone.values()) + WALL_MARGIN; mine = self.clearance(net, layer); worst = 1e9; seen = set()
        for c in cells(min(q0[0], q1[0]), min(q0[1], q1[1]), max(q0[0], q1[0]), max(q0[1], q1[1]), 0.9):
            for kind, o in oracle.grid.get(c, ()):
                if id(o) in seen:
                    continue
                seen.add(id(o))
                if o["net"] in skip:
                    continue
                if kind == "pad":
                    if not o["obj"].IsOnLayer(layer) or WALL_NET.upper() in (o["obj"].GetNetname() or "").upper():
                        continue
                    r = min(o["sx"], o["sy"]) / 2; h = (max(o["sx"], o["sy"]) / 2 - r); a = o["ang"] + (0 if o["sx"] >= o["sy"] else math.pi / 2)
                    parts = [((o["cx"] - h * math.cos(a), o["cy"] + h * math.sin(a)), (o["cx"] + h * math.cos(a), o["cy"] - h * math.sin(a)))]
                elif kind == "via":
                    if o["net"] in self.grounds:
                        continue
                    parts = [(o["c"], o["c"])]             # zones keep the hole clearance from drills, too
                    r = max(o["r"], o["hole"] - self.clearance(o["net"], layer))
                else:
                    if o["layer"] != layer or o["net"] in self.grounds:
                        continue
                    r = o["w"] / 2; parts = [(o["a"], o["b"])]
                    if kind == "arc":
                        g = o["arc"]; sg = 1.0 if g["ccw"] else -1.0; k = 6
                        z = [(g["c"][0] + g["r"] * math.cos(g["s"] + sg * g["extent"] * i / k),
                              g["c"][1] + g["r"] * math.sin(g["s"] + sg * g["extent"] * i / k)) for i in range(k + 1)]
                        parts = list(zip(z, z[1:]))
                gaps = mine + self.clearance(o["net"], layer)
                for a, b in parts:
                    left = seg_seg_dist(q0, q1, a, b) - w / 2 - r - gaps - need
                    if left >= min(worst, 0.0):
                        continue
                    best = None                             # what is there today, from our own original trace?
                    for t in tracks:
                        if t["layer"] == layer:
                            for x, y in ((a, _closest_point(a, t["a"], t["b"])), (b, _closest_point(b, t["a"], t["b"])),
                                         (_closest_point(t["a"], a, b), t["a"]), (_closest_point(t["b"], a, b), t["b"])):
                                d = math.hypot(x[0] - y[0], x[1] - y[1])
                                if best is None or d < best[0]:
                                    best = (d, x, y, t["w"])
                    if best is None or best[0] < 1e-6:
                        continue
                    d, x, y, tw = best
                    g = self.ground(y, ((x[0] - y[0]) / d, (x[1] - y[1]) / d), layer, d)
                    if g and g[1] - g[0] > 0.01 and g[0] < d - r:
                        worst = min(worst, left + need - (g[2] or self.need[layer][0]) - WALL_MARGIN)
        return worst

def reach_profile(path, dx, clr):
    """[(x, how far copper + clearance reaches outward)] along one wave."""
    pts = []
    for a, b, m, w in path:
        for p, q in (((a, m), (m, b)) if m else ((a, b),)):
            n = max(1, int(math.hypot(q[0] - p[0], q[1] - p[1]) / 0.02))
            pts += [(p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n, w / 2 + clr) for i in range(n + 1)]
    out = []; x = -0.2
    while x <= dx + 0.2:
        e = max([o + math.sqrt(r * r - (px - x) ** 2) for px, o, r in pts if abs(px - x) < r] or [0.0])
        if e > 0:
            out.append((x, e))
        x += 0.04
    return out

# ----------------------------------------------------------------------------- placing one wave
class Pair:
    def __init__(self, data, oracle, nets):
        self.data, self.oracle, self.nets = data, oracle, nets
        self.skip = set(nets); self.runs = {n: [] for n in nets}; self.bad = set()
        self.reaches = {}; self.wall_spots = []
        self.tracks = {n: [dict(a=t["a"], b=t["b"], w=t["w"], layer=t["layer"], id=id(t))
                           for src in ("seg_by_net", "arc_by_net") for t in data[src][n]] for n in nets}

    def other(self, net):
        return self.nets[0] if net == self.nets[1] else self.nets[1]

    def fits(self, run, side, t, h, flat, path, dx):
        P = frame(run, side); mid = P(t + dx / 2); w0 = run["w"]
        for c in run["cells"]:
            if t < c["t"] + c["dx"] - 1e-6 and t + dx > c["t"] + 1e-6:
                return False
            if c["side"] != side and min(abs(t - c["t"] - c["dx"]), abs(c["t"] - t - dx)) < 0.1:
                return False
        for r in self.runs[self.other(run["net"])]:       # no waves on both traces at the same spot
            for c in r["cells"]:
                if (r["layer"] == run["layer"] and math.hypot(mid[0] - c["mid"][0], mid[1] - c["mid"][1])
                        < (dx + c["dx"]) / 2 + 0.1):
                    return False
        key = (id(run), side, round(t, 4), round(h, 5), flat)
        if key in self.bad:
            return False
        members = set(id(m) for m in run["members"]); edges = cell_edges(P, t, path)
        for e, pc in zip(edges, path):
            for q0, q1 in _edge_check_segs(e):
                if (self.oracle.edge_ok(q0, q1, run["layer"], self.skip, e[2] / 2) < CLR_MARGIN
                        or partner_gap_loss(q0, q1, e[2], run, self.tracks[self.other(run["net"])]) > PARTNER_TOL
                        or (min(pc[0][1], pc[1][1]) > w0 and any(
                            seg_seg_dist(q0, q1, s["a"], s["b"]) < e[2] / 2 + s["w"] / 2 + SELF_GAP
                            for s in self.tracks[run["net"]] if s["id"] not in members and s["layer"] == run["layer"]))):
                    self.bad.add(key); return False
        wall = self.oracle.wall
        if wall.need.get(run["layer"]):
            sk = (id(path), run["net"], run["layer"])
            if sk not in self.reaches:
                self.reaches[sk] = (path, reach_profile(path, dx, wall.clearance(run["net"], run["layer"])))
            L = run_len(run); a = P(0.0); b = P(0.0, 1.0); d = (b[0] - a[0], b[1] - a[1])
            for x, ext in self.reaches[sk][1]:
                if 0.0 <= t + x <= L and wall.slack(P(t + x), d, run["layer"], run["net"], ext) < 0:
                    self.bad.add(key); wall.hits += 1; self.wall_spots.append((mid, h)); return False
            for e in edges:
                for q0, q1 in _edge_check_segs(e):
                    if wall.neck(self.oracle, q0, q1, e[2], run["layer"], run["net"], self.skip, self.tracks[run["net"]]) < 0:
                        self.bad.add(key); wall.hits += 1; self.wall_spots.append((mid, h)); return False
        for r in self.runs[run["net"]]:                    # waves on two sections meeting at a corner
            if r is run or r["layer"] != run["layer"]:
                continue
            for c in r["cells"]:
                if math.hypot(mid[0] - c["mid"][0], mid[1] - c["mid"][1]) > (dx + c["dx"]) / 2 + 2 * (h + c["h"]) + 0.5:
                    continue
                if any(seg_seg_dist(q0, q1, o[0], o[1]) < e[2] / 2 + o[2] / 2 + SELF_GAP
                       for e in edges for q0, q1 in _edge_check_segs(e) for o in c["edges"]):
                    return False
        return True

    def add(self, net, runs, at, h, flat, reach):
        """Put one wave of height h on `net`, as near as possible to route position `at`."""
        cands = []
        for run in runs:
            L = run_len(run); w0 = run["w"]; dx = cell_dx(h, w0) + flat
            if run["locked"] or L < dx + 2 * MARGIN:
                continue
            if at < run["s"] - reach or at > run["s"] + L + reach:
                continue
            n = int((L - 2 * MARGIN - dx) / SLIDE)
            spots = [(MARGIN + i * SLIDE, 0.0) for i in range(n + 1)] + [(L - MARGIN - dx, 0.0)]
            for c in run["cells"]:                         # snug against an existing wave is preferred
                spots += [(c["t"] + c["dx"], 0.06), (c["t"] - dx, 0.06)]
            for t, bonus in spots:
                if t < MARGIN - 1e-6 or t + dx > L - MARGIN + 1e-6:
                    continue
                d = run["s"] + t + dx / 2 - at
                d = d if d >= 0 else -d + PREFER_AFTER
                if d <= reach:
                    cands.append((d - bonus, t, run, dx))
        cands.sort(key=lambda c: (c[0], c[1])); shapes = {}
        for d, t, run, dx in cands:
            path = shapes.get(run["w"]) or shapes.setdefault(run["w"], cell_path(h, run["w"], flat))
            if "pref" not in run:
                run["pref"] = choose_outboard(run, self.tracks[self.other(net)])
            for side in (run["pref"], -run["pref"]):
                if self.fits(run, side, t, h, flat, path, dx):
                    P = frame(run, side); edges = cell_edges(P, t, path)
                    cell = dict(t=t, dx=dx, h=h, side=side, edges=edges, mid=P(t + dx / 2), gain=cell_gain(h, run["w"]),
                                pos=run["s"] + t + dx / 2,
                                path=path)
                    run["cells"].append(cell); run["cells"].sort(key=lambda c: c["t"])
                    return cell
        return None

# ----------------------------------------------------------------------------- the passes
def turn_name(rows, i, j):
    """Name the feature between rows i and j from the change in direction of the P trace."""
    def heading(k, lo, hi):
        a, b = rows[max(lo, min(k, hi))][3], rows[max(lo, min(k + 4, hi))][3]
        return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    d = (heading(j, 0, len(rows) - 2) - heading(i - 4, 0, len(rows) - 2) + 180.0) % 360.0 - 180.0
    return "%.0f deg %s bend" % (abs(d), "right" if d > 0 else "left") if abs(d) > 8.0 else "jog / meander"

def skew_steps(rows, branch, start_name, end_name, cuts=()):
    """Break the running skew into its causes: signed steps between stretches where it stays constant.
    cuts: [(group, skew at the end of that section)] when the route changes layer group; every section is
    then read on its own, so the steps of a group add up to exactly the skew made on its layers."""
    n = len(rows) - 1; out = []                           # last row is the end-to-end total
    def step(amount, row, name, group):
        if abs(amount) > 0.0005:
            out.append(dict(amt=amount, left=amount, row=row, s=rows[row][0], pt=rows[row][3], name=name,
                            branch=branch, notes=[], group=group))
    def section(i, stop, base, final, first, last, group):
        flat = []; begin = i
        while i < stop:
            j = i
            while j + 1 < stop and abs(rows[j + 1][2] - rows[i][2]) <= 0.004:
                j += 1
            if rows[j][0] - rows[i][0] >= 0.3:
                if flat and abs(flat[-1][2] - rows[i][2]) <= 0.004:
                    flat[-1][1] = j
                else:
                    flat.append([i, j, rows[(i + j) // 2][2]])
                i = j + 1
            else:
                i += 1
        if not flat:
            step(final - base, (begin + stop) // 2, "whole route" if len(cuts) < 2 else "short section", group); return
        step(flat[0][2] - base, flat[0][0], first, group)
        for a, b in zip(flat, flat[1:]):
            step(b[2] - a[2], (a[1] + b[0]) // 2, turn_name(rows, a[1], b[0]), group)
        step(final - flat[-1][2], flat[-1][1], last, group)
    if len(cuts) < 2:
        section(0, n, 0.0, rows[-1][2], start_name, end_name, cuts[0][0] if cuts else group_of(rows[0][4]))
        return out
    i = 0; base = 0.0
    for k, (group, r) in enumerate(cuts):
        stop = i
        while stop < n and group_of(rows[stop][4]) == group:
            stop += 1
        if k == len(cuts) - 1:
            stop = n
        section(i, max(stop, i + 1), base, r, start_name if k == 0 else "via fan-out", end_name if k == len(cuts) - 1
                else "via fan-out", group)
        i = min(stop, n - 1); base = r
    return out

def apart(a, b):
    return abs(a["s"] - b["s"]) if a["branch"] == b["branch"] else a["s"] + b["s"]

def cancel(steps, within, note=True, mixed=False):
    """Let opposite steps cancel, closest pairs first; only inside one layer group unless mixed."""
    while True:
        best = None
        for i, a in enumerate(steps):
            for b in steps[i + 1:]:
                if (mixed or a["group"] == b["group"]) and a["left"] * b["left"] < 0 and min(abs(a["left"]), abs(b["left"])) > 1e-6:
                    d = apart(a, b)
                    if d <= within and (best is None or d < best[0]):
                        best = (d, a, b)
        if not best:
            return
        d, a, b = best; m = min(abs(a["left"]), abs(b["left"]))
        for x, y in ((a, b), (b, a)):
            if a["group"] != b["group"]:                    # settled only in total; each group keeps its part
                x["kept"] = x.get("kept", 0.0) + math.copysign(m, x["left"])
            x["left"] -= math.copysign(m, x["left"])
            if note and m > 0.002:
                x["notes"].append((m, y, d))

def fold_small(steps):
    """Hand leftovers too small for a wave of their own to the nearest bigger leftover."""
    big = [q for q in steps if abs(q["left"]) >= MIN_FIX]
    for q in steps:
        if 0 < abs(q["left"]) < MIN_FIX:
            others = ([o for o in big if o["group"] == q["group"]] or
                      [o for o in steps if o is not q and o["group"] == q["group"] and abs(o["left"]) >= abs(q["left"])])
            if others:
                o = min(others, key=lambda o: apart(o, q)); o["left"] += q["left"]; q["left"] = 0.0

def lasting(rows):
    """Largest skew that persists for LASTING (or to the end); ignores fan-outs and self-cancelling bends."""
    worst = 0.0
    for i, a in enumerate(rows):
        if abs(a[2]) <= worst:
            continue
        sign = 1.0 if a[2] > 0 else -1.0; need = abs(a[2]); k = i
        while k < len(rows) and rows[k][0] <= a[0] + LASTING and need > worst:
            need = min(need, sign * rows[k][2]); k += 1
        worst = max(worst, need)
    return worst

def shift(rows, idx, pos, delta):
    for row in rows:
        if row[idx] >= pos - 1e-9:
            row[2] += delta

class _Clear:
    wall = None
    def edge_ok(self, *a, **k):
        return 1e9

_extra = {}
def partner_extra(h, w0, flat):
    """Tiny length the partner gains from following one wave (its centre line shifts as it widens)."""
    if not PARTNER_THICKEN or THICKEN_MAX <= 1.0:
        return 0.0
    key = (round(h, 4), round(w0, 4), flat, THICKEN_MAX, THICKEN_SCALE, PARTNER_TAPER)
    if key not in _extra:
        dx = cell_dx(h, w0) + flat; R = dict(a=(0.0, 0.0), b=(dx + 1.0, 0.0), w=w0, layer=0)
        ed = swell(_Clear(), R, [(0.5, 0.5 + dx, 0.5, cell_path(h, w0, flat))], 1, ())
        _extra[key] = sum(math.hypot(e[1][0] - e[0][0], e[1][1] - e[0][1]) for e in ed) - dx - 1.0 if ed else 0.0
    return _extra[key]

def combine(steps):
    """Bends close together whose leftovers point the same way share one, bigger correction."""
    for br in set(q["branch"] for q in steps):
        group = []
        for q in sorted((q for q in steps if q["branch"] == br and abs(q["left"]) >= MIN_FIX), key=lambda q: q["s"]) + [None]:
            if q and group and q["group"] == group[0]["group"] and q["left"] * group[0]["left"] > 0 and q["s"] - group[0]["s"] <= COMBINE:
                group.append(q); continue
            if len(group) > 1:
                mid = sum(abs(x["left"]) * x["s"] for x in group) / sum(abs(x["left"]) for x in group)
                main = min(group, key=lambda x: abs(x["s"] - mid))
                for x in group:
                    if x is not main:
                        main["left"] += x["left"]; main["todo"] += x["todo"]; x["left"] = x["todo"] = 0.0; x["with"] = main
            group = [q] if q else []

def size_name(h):
    return "large" if h >= 0.25 else "medium" if h >= 0.15 else "small" if h >= 0.10 else "tiny"

def group_totals(steps, what="amt"):
    out = {}
    for q in steps:
        out[q["group"]] = out.get(q["group"], 0.0) + q[what]
    return out

def tune_net(pair, routes, log):
    """Correct only the skew that no other feature of the same net pair cancels.
    routes: [dict(bp, bn, rp, rn, rows)], one per direction from the start point."""
    nets = pair.nets; steps = [q for r in routes for q in r["steps"]]
    cancel(steps, CANCEL_WITHIN); fold_small(steps)
    for q in steps:
        q["todo"] = q["left"]
    all_runs = [x for r in routes for x in r["rp"] + r["rn"]]
    if not all_runs:
        return steps
    before = (sum(r["rows"][-1][2] for r in routes), max(lasting(r["rows"]) for r in routes))
    combine(steps)
    lengths = {}                                            # the pair's real routing width, not a wide pad stub
    for run in all_runs:
        run["group"] = "all layers" if routes[0].get("single") else group_of(run["layer"])
        lengths.setdefault(run["group"], collections.Counter())[round(run["w"], 4)] += run_len(run)
    width = {g: c.most_common(1)[0][0] for g, c in lengths.items()}
    made = group_totals(steps); first = len(log); saved = [[list(x) for x in r["rows"]] for r in routes]
    rounds = [(far, reach, False) for far, reach in enumerate(REACH)]
    if len(width) > 1:                                      # last resort: a wave in the other layer group
        rounds.append((1, 1e9, True))
    for far, reach, mixed in rounds:
        if mixed and all(abs(v) < END_TOL for v in group_totals(steps, "left").values()):
            break
        if far:                                             # a distant wave only helps the total
            cancel(steps, 1e9, False, mixed); fold_small(steps)
        for q in steps:
            use = [g for g in width if g != q["group"]] if mixed else [q["group"]]
            if not use or use[0] not in width:
                continue
            w0 = width[use[0]]
            way = 1.0 if q["left"] > 0 else -1.0
            while way * q["left"] >= END_TOL:               # an overshoot is never 'fixed' on the opposite trace
                need = abs(q["left"]); sign = way; cell = None
                net, key, idx = (nets[1], "rn", 1) if sign > 0 else (nets[0], "rp", 0)      # lengthen the shorter one
                order = [q["branch"]] + ([b for b in range(len(routes)) if b != q["branch"]] if far else [])
                for count in range(1, 60):                  # one wave of exactly the right size, else 2, 3, ...
                    h = solve_h(need / count, w0, 1.5); flat = FLAT if h >= 0.25 else 0.0
                    h = solve_h(need / count + partner_extra(h, w0, flat), w0, 1.5)
                    if h > H_MAX:
                        continue
                    if h < H_MIN and count > 1:
                        break
                    for b in order:
                        at = routes[b]["rows"][q["row"]][idx] if b == q["branch"] else 0.0
                        cell = pair.add(net, [r for r in routes[b][key] if r["group"] in use and abs(r["w"] - w0) < 5e-4], at, h, flat, reach)
                        if cell:
                            break
                    if cell:
                        break
                if not cell:
                    break
                delta = -sign * (cell["gain"] - partner_extra(h, w0, flat)); q["left"] += delta
                if abs(q["left"]) < 1e-3:
                    q["left"] = 0.0
                if mixed:
                    q["moved"] = q.get("moved", 0.0) + delta
                shift(routes[b]["rows"], idx, cell["pos"], delta)
                log.append((size_name(h), net, q["pt"], cell, abs(cell["pos"] - at) + (0.0 if b == q["branch"] else q["s"]), reach))
    after = max(lasting(r["rows"]) for r in routes)
    if len(log) > first and all(abs(v) <= END_TOL for v in made.values()) and after > 0.8 * before[1]:
        for entry in log[first:]:                           # total was fine and nothing got better: undo
            for run in all_runs:
                run["cells"] = [c for c in run["cells"] if c is not entry[3]]
        del log[first:]
        for r, old in zip(routes, saved):
            r["rows"] = old
        for q in steps:
            q["left"] = q["todo"]
        print("  no room near the unmatched spots; the total already matches, so nothing was added")
    return steps

def print_map(steps, names):
    print("  where the skew comes from (+ = %s longer):" % names[0])
    for q in steps:
        if abs(q["amt"]) < 0.005:
            continue
        where = "(%.2f, %.2f)" % q["pt"]
        if q["notes"] and abs(q["todo"]) < 0.002 and not q.get("with"):
            m, o, d = max(q["notes"], key=lambda n: n[0])
            why = "cancelled by %s at (%.2f, %.2f), %.1f mm away" % (o["name"], o["pt"][0], o["pt"][1], d)
            if len(q["notes"]) > 1:
                why += " +%d more" % (len(q["notes"]) - 1)
        elif q.get("with"):
            o = q["with"]; why = "UNMATCHED -> %s together with the one at (%.2f, %.2f)" % (
                "corrected" if abs(o["left"]) < END_TOL else "left over", o["pt"][0], o["pt"][1])
        elif abs(q["todo"]) < END_TOL:
            why = "too small to matter"
        else:
            part = "UNMATCHED" if not q["notes"] else "%+.0f um UNMATCHED" % (q["todo"] * 1000)
            why = part + (" -> corrected on the other layer group, no room here" if q.get("moved") and abs(q["left"]) < END_TOL else
                          " -> corrected" if abs(q["left"]) < END_TOL else " -> NO ROOM, %+.0f um left" % (q["left"] * 1000))
        print("     %-22s %-18s %+5.0f um  %s" % (q["name"], where, q["amt"] * 1000, why))

# ----------------------------------------------------------------------------- output geometry
def render(pair):
    """Turn placed waves + partner swells into replacement copper. -> {net: [placement]}"""
    waves = [(run, c, net) for net in pair.nets for run in pair.runs[net] for c in run["cells"]]
    out = {}; stats = [0.0, sum(c["dx"] for _, c, _ in waves)]
    for net in pair.nets:
        for run in pair.runs[net]:
            L = run_len(run); P = frame(run, 1); ux, uy = run["dir"]
            free = []; cur = 0.0
            for c in run["cells"]:
                free.append((cur, c["t"], c)); cur = c["t"] + c["dx"]
            free.append((cur, L, None)); edges = []; touched = bool(run["cells"])
            for a, b, cell in free:
                piece = None
                if b - a > 0.1 and PARTNER_THICKEN and THICKEN_MAX > 1.0 and not run["locked"]:
                    R = dict(a=P(a), b=P(b), w=run["w"], layer=run["layer"]); spans = []; side = 1
                    for q, c, owner in waves:
                        if owner == net or q["layer"] != run["layer"] or abs(ux * q["dir"][1] - uy * q["dir"][0]) > 0.02:
                            continue
                        perp = (q["a"][0] - R["a"][0]) * -uy + (q["a"][1] - R["a"][1]) * ux
                        if not 0.05 < abs(perp) < COUPLED_MAX:
                            continue
                        x, y = sorted((q["a"][0] + q["dir"][0] * t - R["a"][0]) * ux
                                      + (q["a"][1] + q["dir"][1] * t - R["a"][1]) * uy for t in (c["t"], c["t"] + c["dx"]))
                        if min(y, b - a) - max(x, 0.0) > 0.03:
                            spans.append((max(x, 0.0), min(y, b - a), x, c["path"])); side = -1 if perp > 0 else 1
                    if spans:
                        piece = swell(pair.oracle, R, spans, side, pair.skip, net, pair.tracks[net])
                        if piece:
                            touched = True; stats[0] += sum(y - x for x, y, _, _ in spans)
                if piece:
                    edges += piece
                elif b - a > 1e-5:
                    edges.append((P(a), P(b), run["w"], "base"))
                if cell:
                    edges += cell["edges"]
            if touched:
                out.setdefault(net, []).append(dict(run=run, members=run["members"], edges=edges, layer=run["layer"],
                                                    N=len(run["cells"]), pair=pair.skip))
    return out, stats

# ----------------------------------------------------------------------------- choosing pairs and start points
def start_points(board, data):
    """{(P net, N net): ((node, node), description)} from selected vias, pads or footprints,
    else from selected tracks."""
    n2n = data["name2net"]; picked = {}; vias = {}
    def ordered(net):
        nm = data["netname"].get(net, ""); other = n2n.get(diff_partner(nm))
        if other is None:
            return None
        return (net, other) if nm.endswith(("P", "+")) else (other, net)
    objs = [t for t in board.GetTracks() if isinstance(t, pcbnew.PCB_VIA)]
    sel = [i for i, t in enumerate(objs) if t.IsSelected()]
    for i in sel:
        key = ordered(objs[i].GetNetCode())
        if key is None:
            print("  via on %s: no P/N partner net, skipped" % objs[i].GetNetname()); continue
        vias.setdefault(key, []).append(i)
    for key, ids in vias.items():
        first = ids[0]; net = data["vias"][first]["net"]; c = data["vias"][first]["c"]
        other = key[0] if net == key[1] else key[1]
        near = sorted((math.hypot(v["c"][0] - c[0], v["c"][1] - c[1]), i) for i, v in enumerate(data["vias"])
                      if v["net"] == other)
        if not near or near[0][0] > 3.0:
            print("  %s: no matching via on the partner within 3 mm, skipped" % data["netname"][net]); continue
        a, b = ("via", first), ("via", near[0][1])
        picked[key] = ((a, b) if net == key[0] else (b, a), "via at (%.2f, %.2f)" % c)
    chosen = []                                           # pads picked directly come before whole footprints
    for whole in (False, True):
        for i, pd in enumerate(data["pads"]):
            fp = pd["fpobj"]
            if fp.IsSelected() if whole else pd["obj"].IsSelected():
                chosen.append((i, fp))
    for i, fp in chosen:
        pd = data["pads"][i]; key = ordered(pd["net"])
        if key is None or key in picked:
            continue
        other = key[0] if pd["net"] == key[1] else key[1]
        near = sorted((math.hypot(q["cx"] - pd["cx"], q["cy"] - pd["cy"]), j) for j, q in enumerate(data["pads"])
                      if q["net"] == other)
        if not near or near[0][0] > 3.0:
            print("  %s: no matching pad on the partner within 3 mm, skipped" % data["netname"].get(pd["net"], "?")); continue
        a, b = ("pad", i), ("pad", near[0][1])
        picked[key] = ((a, b) if pd["net"] == key[0] else (b, a),
                       "%s pad %s at (%.2f, %.2f)" % (fp.GetReference(), pd["obj"].GetNumber(), pd["cx"], pd["cy"]))
    if not sel and not chosen:
        for net in dict.fromkeys(s["net"] for s in data["segs"] + data["arcs"] if s["obj"].IsSelected()):
            key = ordered(net)
            if key is None or key in picked:
                continue
            ends = [[i for i, p in enumerate(data["pads"]) if p["net"] == n] for n in key]
            pairs = [(math.hypot(data["pads"][i]["cx"] - data["pads"][j]["cx"], data["pads"][i]["cy"] - data["pads"][j]["cy"]), i, j)
                     for i in ends[0] for j in ends[1]]
            if not pairs:
                print("  %s: no pads to start from; select a via instead" % data["netname"][net]); continue
            u1 = [data["u1pads"].get(n) for n in key]
            if all(u1):
                hit = [q for q in pairs if (data["pads"][q[1]]["cx"], data["pads"][q[1]]["cy"]) == u1[0]
                       and (data["pads"][q[2]]["cx"], data["pads"][q[2]]["cy"]) == u1[1]]
                pairs = hit or pairs
            _, i, j = min(pairs)
            picked[key] = ((("pad", i), ("pad", j)), "pad at (%.2f, %.2f)" % (data["pads"][i]["cx"], data["pads"][i]["cy"]))
    return picked

def run_pairs(board, data, oracle):
    print("== PROGRESSIVE SKEW TUNER ==")
    picked = start_points(board, data); results = []
    old = len(_load_history(board))
    if old:
        print("NOTE: %d earlier tuning step(s) are still on this board, and their waves count as part of the routing.\n"
              "      To start clean:  PARAMS = dict(ACTION=\"revert_all\")" % old)
    oracle.wall = Wall(board, data)
    if WALL_CHECK:
        for layer, (width, own) in sorted(oracle.wall.need.items()):
            print("ground wall on %s: keep at least %.3f mm of %s" % (board.GetLayerName(layer), width, WALL_NET))
        if oracle.wall.unfilled:
            print("WARNING: %d %s zone layer(s) are not filled, so their walls cannot be checked. Press B, then run again."
                  % (oracle.wall.unfilled, WALL_NET))
        elif not oracle.wall.need:
            print("note: no filled %s zone beside the traces; ground-wall check has nothing to protect" % WALL_NET)
    if not picked:
        print("Nothing to tune. Select a via or pad of each differential pair, or a whole chip."); return results
    for key, (starts, where) in picked.items():
        names = [data["netname"][n].split("/")[-1] for n in key]
        br = []
        for net, st in zip(key, starts):
            adj, _ = net_graph(data, net); br.append(branches(adj, st))
        print("\n%s / %s, starting from %s" % (names[0], names[1], where))
        start_tag = "start (%s)" % where.split(" at ")[0]
        if not br[0] or not br[1]:
            print("  no routed track leaves this start point, skipped"); continue
        pair = Pair(data, oracle, key); log = []; left = list(br[1]); routes = []; single = False
        for bp in br[0]:
            la = [p["layer"] for p in bp["path"] if p["kind"] != "jump"][0]
            endp = [p for p in bp["path"] if p["kind"] != "jump"][-1]["b"]
            def cost(b):
                q = [p for p in b["path"] if p["kind"] != "jump"]
                return (q[0]["layer"] != la, math.hypot(q[-1]["b"][0] - endp[0], q[-1]["b"][1] - endp[1]))
            if not left:
                print("  one direction exists only on %s, skipped" % names[0]); continue
            bn = min(left, key=cost)
            if cost(bn)[0]:
                print("  directions leave the vias on different layers, skipped"); continue
            left.remove(bn)
            rp, rn = host_runs(bp, key[0]), host_runs(bn, key[1])
            pair.runs[key[0]] += rp; pair.runs[key[1]] += rn
            sp, sn = sections(bp["path"]), sections(bn["path"])
            if [x[0] for x in sp] == [x[0] for x in sn]:
                cuts = [(x[0], x[1] - y[1]) for x, y in zip(sp, sn)]
            else:
                cuts = [("all layers", bp["length"] - bn["length"])]
                single = True
            rows = skew_profile(bp, bn); k = len(routes); end = bp["end"]; tag = "end of trace"
            if end[0] == "pad":
                pd = data["pads"][end[1]]; tag = "pads at %s.%s" % (pd["fpobj"].GetReference(), pd["obj"].GetNumber())
            routes.append(dict(bp=bp, bn=bn, rp=rp, rn=rn, rows=rows, before=(rows[-1][2], lasting(rows)),
                               steps=skew_steps(rows, k, start_tag, tag, cuts)))
        if not routes:
            continue
        if single:
            print("  %s and %s do not use the same layers in the same order: only the total length is matched" % tuple(names))
            for r in routes:
                r["single"] = True
                for q in r["steps"]:
                    q["group"] = "all layers"
        if len(routes) == 2:                                # read the net from one end to the other
            for q in routes[0]["steps"]:
                q["name"] = q["name"] if "bend" not in q["name"] else (
                    q["name"].replace("left", "right") if "left" in q["name"] else q["name"].replace("right", "left"))
            routes[0]["steps"].reverse()
        first_rows = [[list(x) for x in r["rows"]] for r in routes]
        fresh = lambda: [[dict(q, notes=[]) for q in r["steps"]] for r in routes]
        first_steps = fresh()
        steps = tune_net(pair, routes, log)
        gap = abs(sum(r["rows"][-1][2] for r in routes))
        if gap > END_TOL and len(group_totals(steps)) > 1:  # blocked: matching each group cost the total match
            runs = [x for n in key for x in pair.runs[n]]; kept = [x["cells"] for x in runs]
            kept_rows = [r["rows"] for r in routes]; kept_log = list(log)
            for x in runs:
                x["cells"] = []
            del log[:]
            for r, rows, st in zip(routes, first_rows, first_steps):
                r["rows"], r["steps"], r["single"] = rows, st, True
                for q in st:
                    q["true"] = q["group"]; q["group"] = "all layers"
            again = tune_net(pair, routes, log)
            if abs(sum(r["rows"][-1][2] for r in routes)) < gap - 1e-4:
                steps = again
                print("  not enough room to match outer and inner layers separately: only the total length is matched")
            else:
                for x, c in zip(runs, kept):
                    x["cells"] = c
                for r, rows in zip(routes, kept_rows):
                    r["rows"] = rows
                log[:] = kept_log
        print_map(steps, names)
        total = [sum(r["before"][0] for r in routes), sum(r["rows"][-1][2] for r in routes)]
        print("  TOTAL %s - %s: %+.0f -> %+.0f um" % (names[0], names[1], total[0] * 1000, total[1] * 1000))
        made, rest = group_totals(steps), group_totals(steps, "left")
        for q in steps:
            rest[q["group"]] += q.get("kept", 0.0)
        for q in steps:                                     # waves put in the other group count there
            if q.get("moved"):
                rest[q["group"]] -= q["moved"]
                o = [g for g in rest if g != q["group"]]
                if o:
                    rest[o[0]] += q["moved"]
        if len(made) > 1:
            for g in sorted(made):
                print("     on the %-13s %+.0f -> %+.0f um" % (g + ":", made[g] * 1000, rest[g] * 1000))
        for r in routes:
            bp, rows, before = r["bp"], r["rows"], r["before"]
            print("  %s, %.1f mm: end skew %+.0f -> %+.0f um | worst lasting skew on the way %.0f -> %.0f um"
                  % (board.GetLayerName([p["layer"] for p in bp["path"] if p["kind"] != "jump"][0]), bp["length"],
                     before[0] * 1000, rows[-1][2] * 1000, before[1] * 1000, lasting(rows) * 1000))
        if abs(total[1]) > END_TOL + 1e-6:
            print("     NOT fully matched: " + ("the only spots left would break the ground wall; make space or accept this skew"
                  if pair.wall_spots else "no room left for more waves (loosen clearances or lower MARGIN)"))
        tally = collections.OrderedDict()
        for name, net, pt, cell, dist, reach in log:
            q = tally.setdefault((name, data["netname"][net].split("/")[-1]), []); q.append((dist, cell["h"]))
        for (name, nn), q in tally.items():
            print("     %-6s x%-2d on %-8s height %.3f, %.1f-%.1f mm from the mismatch"
                  % (name, len(q), nn, max(h for _, h in q), min(d for d, _ in q), max(d for d, _ in q)))
        if VERBOSE:
            for name, net, pt, cell, dist, reach in log:
                print("       %-6s %-8s wave at (%.2f, %.2f) for mismatch at (%.2f, %.2f)"
                      % ((name, data["netname"][net].split("/")[-1]) + cell["mid"] + pt))
        if pair.wall_spots:
            hs = sorted(set(round(h, 2) for _, h in pair.wall_spots), reverse=True)
            print("     ground wall: %d position(s) refused because the wall would become too thin (heights %s)"
                  % (len(pair.wall_spots), ", ".join("%.2f" % h for h in hs)))
        out, stats = render(pair)
        if stats[1]:
            print("     partner thickened beside %.0f%% of the waves" % (100 * stats[0] / stats[1]) if THICKEN_MAX > 1.0
                  and PARTNER_THICKEN else "     thickening off")
        for net, pls in out.items():
            results.append((net, pls, 0.0, 0.0))
            for p in pls:
                for e in p["edges"]:
                    if e[3] in ("exc", "pexc"):
                        for q0, q1 in _edge_check_segs(e):
                            oracle.add_bump(q0, q1, e[2], p["layer"], net)
                            oracle.wall.added.append((q0, q1, e[2], p["layer"], net))
    return results

def _apply_overrides(overrides):
    """Override any UPPERCASE knob at call time: run(..., PAD_CLEAR=0.6) or PARAMS=dict(PAD_CLEAR=0.6)."""
    if not overrides:
        return
    g = globals(); bad = []
    for k, v in overrides.items():
        if k.isupper() and k in g:
            g[k] = v
        else:
            bad.append(k)
    if bad:
        valid = ", ".join(sorted(n for n in g if n.isupper() and not n.startswith("_")))
        print("[params] ignored: %s\n[params] valid knobs: %s" % (", ".join(sorted(bad)), valid))

def _refresh(board):
    """Rebuild connectivity, then redraw. Both guarded so it's a no-op when run headless."""
    try:
        board.BuildConnectivity()      # stop the ratsnest engine dereferencing removed items -> crash
    except Exception:
        pass
    try:
        pcbnew.Refresh()
    except Exception:
        pass

# ----------------------------------------------------------------------------- undo history
def _history_path(board):
    f = board.GetFileName()
    return (f + ".skewtune_history.json") if f else None

def _load_history(board):
    p = _history_path(board)
    if p and os.path.exists(p):
        try:
            with open(p, "r") as fh:
                return json.load(fh)
        except Exception:
            return []
    return []

def _save_history(board, hist):
    p = _history_path(board)
    if not p:
        print("[history] board has no filename yet (save it once) -- undo history disabled.")
        return
    try:
        with open(p, "w") as fh:
            json.dump(hist, fh)
    except Exception as e:
        print("[history] could not write %s: %s" % (p, e))

def _track_data(t):
    d = dict(layer=t.GetLayer(), width=t.GetWidth(), net=t.GetNetname(),
             start=[t.GetStart().x, t.GetStart().y], end=[t.GetEnd().x, t.GetEnd().y])
    if isinstance(t, pcbnew.PCB_ARC):
        d["kind"] = "arc"; m = t.GetMid(); d["mid"] = [m.x, m.y]
    else:
        d["kind"] = "seg"
    return d

def _record_history(board, removed, added, results):
    if not (removed or added):
        return
    hist = _load_history(board)
    hist.append(dict(note="%d net(s) tuned, +%d / -%d tracks" % (len(results), len(added), len(removed)),
                     removed=removed, added=added))
    _save_history(board, hist)
    print("[history] saved undo step #%d (%s)" % (len(hist), os.path.basename(_history_path(board) or "")))

def _netcode(board, name):
    try:
        ni = board.FindNet(name)
        if ni is not None:
            return ni.GetNetCode()
    except Exception:
        pass
    for t in board.GetTracks():
        if t.GetNetname() == name:
            return t.GetNetCode()
    return 0

def _pt_near(v, xy, tol=2000):
    return abs(v.x - xy[0]) <= tol and abs(v.y - xy[1]) <= tol

def _find_track(tracks, d):
    want_arc = (d["kind"] == "arc")
    for t in tracks:
        if isinstance(t, pcbnew.PCB_VIA):
            continue
        if isinstance(t, pcbnew.PCB_ARC) != want_arc:
            continue
        if t.GetLayer() != d["layer"] or abs(t.GetWidth() - d["width"]) > 500:
            continue
        fwd = _pt_near(t.GetStart(), d["start"]) and _pt_near(t.GetEnd(), d["end"])
        rev = _pt_near(t.GetStart(), d["end"]) and _pt_near(t.GetEnd(), d["start"])
        if not (fwd or rev):
            continue
        if want_arc and not _pt_near(t.GetMid(), d.get("mid", [0, 0])):
            continue
        return t
    return None

def _make_track(board, d):
    if d["kind"] == "arc":
        t = pcbnew.PCB_ARC(board)
        t.SetStart(pcbnew.VECTOR2I(int(d["start"][0]), int(d["start"][1])))
        t.SetMid(pcbnew.VECTOR2I(int(d["mid"][0]), int(d["mid"][1])))
        t.SetEnd(pcbnew.VECTOR2I(int(d["end"][0]), int(d["end"][1])))
    else:
        t = pcbnew.PCB_TRACK(board)
        t.SetStart(pcbnew.VECTOR2I(int(d["start"][0]), int(d["start"][1])))
        t.SetEnd(pcbnew.VECTOR2I(int(d["end"][0]), int(d["end"][1])))
    t.SetWidth(int(d["width"])); t.SetLayer(d["layer"])
    t.SetNetCode(_netcode(board, d["net"]))
    return t

def revert(board=None, steps=1):
    """Undo the last apply(es), net by net: a net is only restored when every track that step added is
    still on the board. Anything else (already undone with Ctrl+Z, edited, ...) is left alone."""
    if board is None:
        board = pcbnew.GetBoard()
    hist = _load_history(board)
    if not hist:
        print("No skew-tune history to revert.")
        return []
    n = min(steps, len(hist)); done = 0; skipped = []
    by_net = {}
    for t in list(board.GetTracks()):
        if not isinstance(t, pcbnew.PCB_VIA):
            by_net.setdefault(t.GetNetname(), []).append((t, _track_data(t)))

    def same(a, b):
        if a["kind"] != b["kind"] or a["layer"] != b["layer"] or abs(a["width"] - b["width"]) > 500:
            return False
        near = lambda p, q: abs(p[0] - q[0]) <= 2000 and abs(p[1] - q[1]) <= 2000
        if not ((near(a["start"], b["start"]) and near(a["end"], b["end"])) or
                (near(a["start"], b["end"]) and near(a["end"], b["start"]))):
            return False
        return a["kind"] != "arc" or near(a["mid"], b["mid"])

    for _ in range(n):
        entry = hist.pop()
        nets = {}
        for key in ("added", "removed"):
            for d in entry.get(key, []):
                nets.setdefault(d["net"], {"added": [], "removed": []})[key].append(d)
        for net, e in nets.items():
            have = list(by_net.get(net, [])); gone = []
            for d in e["added"]:
                k = next((i for i, (_, h) in enumerate(have) if same(h, d)), None)
                if k is None:
                    gone = None
                    break
                gone.append(have.pop(k))
            if gone is None:
                skipped.append("step %d: %s" % (len(hist) + 1, net))
                continue
            for t, _ in gone:
                try: t.ClearSelected()
                except Exception: pass
                board.Remove(t)
            for d in e["removed"]:
                if not any(same(h, d) for _, h in have):
                    t = _make_track(board, d)
                    board.Add(t); have.append((t, _track_data(t)))     # later steps must see it
            by_net[net] = have; done += 1
    _save_history(board, hist)
    _refresh(board)
    print("Reverted %d step(s), %d net change(s) undone; %d step(s) left. Review, then save (Ctrl+S)."
          % (n, done, len(hist)))
    if skipped:
        print("LEFT ALONE, no longer match the board (undone or edited since): " + "; ".join(skipped))
    return hist

def history(board=None):
    """List the saved undo steps (most recent last)."""
    if board is None:
        board = pcbnew.GetBoard()
    hist = _load_history(board)
    if not hist:
        print("No skew-tune history.")
        return hist
    print("Skew-tune history (%s):" % os.path.basename(_history_path(board) or ""))
    for i, e in enumerate(hist, 1):
        print("  #%d  %s" % (i, e.get("note", "")))
    print("Undo the most recent with:  PARAMS=dict(ACTION='revert')  then re-exec.")
    return hist

def run(board=None, apply=None, **overrides):
    _apply_overrides(overrides)
    if board is None:
        board = pcbnew.GetBoard()
    if apply is None:
        apply = APPLY
    if ACTION == "revert":
        return revert(board)
    if ACTION == "revert_all":
        return revert(board, 10 ** 6)
    if ACTION == "history":
        return history(board)
    data = read_board(board)
    oracle = Oracle(data)
    results = run_pairs(board, data, oracle)

    total = sum(sum(p["N"] for p in pl) for _, pl, _, _ in results)
    minslack = 1e9; viol = 0
    for net, placements, skew, added in results:
        for p in placements:
            for e in p["edges"]:
                if e[3] not in ("exc", "pexc"):
                    continue
                for (q0, q1) in _edge_check_segs(e):
                    sl = oracle.edge_ok(q0, q1, p["layer"], p["pair"], e[2] / 2,
                                        via_clear=PARTNER_VIA_CLEAR if e[3] == "pexc" else None)
                    minslack = min(minslack, sl)
                    if sl < -1e-4:
                        viol += 1
            for (p0, p1, w, kind) in p.get("pedges", []):
                if kind != "pexc":
                    continue
                sl = oracle.edge_ok(p0, p1, p["layer"], p["pair"], w / 2, via_clear=PARTNER_VIA_CLEAR)
                minslack = min(minslack, sl)
                if sl < -1e-4:
                    viol += 1
    print("\n%d trace(s) lengthened, %d wave(s); spare clearance to other nets: %s; violations = %d"
          % (sum(1 for r in results if any(p["N"] for p in r[1])), total, ("%.1f um" % (minslack * 1000) if minslack < 1e3 else "nothing nearby"), viol))

    if apply and results and viol == 0:
        removed = set(); h_removed = []; h_added = []
        for short_net, placements, skew, added in results:
            for p in placements:
                for m in p["members"]:
                    obj = m["obj"]
                    if id(obj) in removed:        # one host seg can back several bumps
                        continue
                    removed.add(id(obj))
                    h_removed.append(_track_data(obj))
                    try: obj.ClearSelected()      # GUI: don't leave a removed item selected
                    except Exception: pass
                    board.Remove(obj)
                for e in p["edges"]:
                    p0, p1, w, kind = e[:4]
                    if len(e) > 4:
                        t = pcbnew.PCB_ARC(board)
                        t.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(p0[0]), pcbnew.FromMM(p0[1])))
                        t.SetMid(pcbnew.VECTOR2I(pcbnew.FromMM(e[4][0]), pcbnew.FromMM(e[4][1])))
                        t.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(p1[0]), pcbnew.FromMM(p1[1])))
                    else:
                        t = pcbnew.PCB_TRACK(board)
                        t.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(p0[0]), pcbnew.FromMM(p0[1])))
                        t.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(p1[0]), pcbnew.FromMM(p1[1])))
                    t.SetWidth(pcbnew.FromMM(w))
                    t.SetLayer(p["layer"])
                    t.SetNetCode(short_net)
                    board.Add(t); h_added.append(_track_data(t))
                for obj in p.get("premoves", []):        # partner segs replaced by the mirrored width
                    if id(obj) in removed:
                        continue
                    removed.add(id(obj))
                    h_removed.append(_track_data(obj))
                    try: obj.ClearSelected()
                    except Exception: pass
                    board.Remove(obj)
                for (p0, p1, w, kind) in p.get("pedges", []):
                    t = pcbnew.PCB_TRACK(board)
                    t.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(p0[0]), pcbnew.FromMM(p0[1])))
                    t.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(p1[0]), pcbnew.FromMM(p1[1])))
                    t.SetWidth(pcbnew.FromMM(w))
                    t.SetLayer(p["layer"])
                    t.SetNetCode(p["pnet"])
                    board.Add(t); h_added.append(_track_data(t))
        _record_history(board, h_removed, h_added, results)
        _refresh(board)
        print("APPLIED to the board -- review, then save (Ctrl+S).")
        print("Undo:  PARAMS=dict(ACTION='revert'); exec(open(...).read())   (to tune a different segment)")
    elif viol:
        print("NOT applied: self-check found violations.")
    else:
        print("DRY RUN: set APPLY = True (or call run(apply=True)) to modify the board.")
    return results


# Optional: expose as a Tools > External Plugins button when dropped in the plugins folder.
try:
    class DiffPairProgressiveTuner(pcbnew.ActionPlugin):
        def defaults(self):
            self.name = "Differential-pair progressive skew tuner"
            self.category = "Modify PCB"
            self.description = "Finds bends and pad breakouts whose P/N skew nothing cancels, and corrects only those."
            self.show_toolbar_button = True

        def Run(self):
            run(pcbnew.GetBoard(), apply=True)
except Exception:
    pass

if __name__ == "__main__":
    # exec'd in the Scripting Console: tune the open board now
    run(**globals().get("PARAMS", {}))
else:
    # imported from the plugins folder: register the toolbar button instead of running
    try:
        DiffPairProgressiveTuner().register()
    except Exception:
        pass
