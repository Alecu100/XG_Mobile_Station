"""
Compact SNAKE skew tuner for differential pairs  --  runs INSIDE KiCad (pcbnew Python API, KiCad 9).

Companion to diff_pair_skew_tuner.py for cramped / thin traces. Instead of separate trapezoid bumps it
turns the SHORTER trace into a continuous, tightly packed serpentine built from tangent arcs, always on
the side facing away from the partner. Both traces are thickened to offset the lost coupling:
  * snake   -- width follows the local distance from the partner (normal width at each valley,
               widest at each crest)
  * partner -- one smooth, constant swell alongside the snake with tapered ends. It grows only AWAY
               from the snake, so the pair gap is not reduced.

USAGE (PCB editor > Tools > Scripting Console): select segments of the SHORTER trace, then
    PARAMS = dict(APPLY=False)
    exec(open(r'D:/XG_Mobile_Station/plugins/diff_pair_snake_tuner.py').read())
With MODE="auto" it tunes all TARGET_GROUPS pairs. APPLY=False is a dry run.
UNDO:  PARAMS = dict(ACTION="revert")  then exec again (history is shared with diff_pair_skew_tuner.py).
Run it before the via fence and before pad tapers. Refill zones and run DRC afterwards.
"""
import math
import collections
import json
import os

try:
    import pcbnew
except ImportError:
    raise SystemExit("Run this from KiCad's PCB editor Scripting Console (pcbnew not importable here).")

# ----------------------------------------------------------------------------- knobs (mm)
APPLY         = True
ACTION        = "tune"        # "tune" | "revert" | "history"
MODE          = "auto-detect" # "auto-detect" = selection if any, else auto | "selection" | "auto"
TARGET_GROUPS = ("HSIT", "HSOL")
RETIMER_REF   = "U1"

# snake shape
H_TARGET    = 0.18            # preferred snake height (how far it swings away from the partner)
H_MAX       = 0.30            # tallest snake allowed when H_TARGET does not fit the full correction
SELF_GAP    = 0.1016          # copper gap between neighbouring legs of the snake (smaller = tighter)
MIN_RADIUS  = 0.08            # smallest centre-line bend radius
MAX_ANGLE   = 90.0            # steepest leg angle in degrees; 60-75 = softer wave, less dense
MARGIN      = 0.10            # straight left between the snake and a trace corner / via / pad end
ARC_SPLIT   = 5               # width steps per bend

# thickening:  factor(extra gap) = 1 + (THICKEN_MAX - 1) * (1 - exp(-extra / THICKEN_SCALE))
THICKEN_MAX    = 1.40         # width factor when the traces are fully separated (1.0 = off)
THICKEN_SCALE  = 0.09         # 1.40 / 0.09 fit a 2D solve: 0.1135 mm trace, 0.1024 gap, 86 um prepreg
PARTNER_THICKEN = True
PARTNER_TAPER  = 0.15         # length of the partner's taper at each end of the swell

# clearances
CLEAR       = 0.1016          # to other nets' tracks
VIA_CLEAR   = 0.15            # snake edge -> via copper
PARTNER_VIA_CLEAR = 0.1016    # partner swell edge -> via copper
PAD_CLEAR   = 0.20            # snake edge -> other nets' pads
BUMP_GAP    = 0.15            # to another pair's snake placed in the same run
CLR_MARGIN  = 0.005
PARTNER_TOL = 0.005           # numerical tolerance on the pair's own gap
SKEW_FLOOR  = 0.010           # skip pairs already within this
PAD_ANCHOR  = True            # measure to pad centres, like KiCad's routed length
SLIDE       = 0.05            # search step when moving past an obstacle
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
    for t in board.GetTracks():
        net = t.GetNetCode(); data["netname"][net] = t.GetNetname()
        if isinstance(t, pcbnew.PCB_VIA):
            data["vias"].append(dict(c=P2(t.GetPosition()), r=to_mm(t.GetWidth(t.TopLayer())) / 2.0, net=net))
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
                       ang=math.radians(pad.GetOrientationDegrees()), net=pad.GetNetCode(), obj=pad)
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
                    slack = dist_seg(obj["c"], p0, p1) - hb - obj["r"] - vc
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

def cell_path(h, w0):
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
    mir = lambda q: (2.0 * dx - q[0], q[1])
    path = up + [(mir(b), mir(a), mir(m) if m else None) for (a, b, m) in reversed(up)]
    # use the offset nearest the partner, so a piece never bulges into the pair gap
    return [(a, b, m, w0 * width_factor(min(a[1], b[1]))) for (a, b, m) in path]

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

# ----------------------------------------------------------------------------- snake placement
def fill_run(oracle, run, side, h, need, skip, paired_path, own):
    """Pack up to `need` periods of height h into the run, sliding past anything in the way."""
    w0 = run["w"]; L = run_len(run); dx = cell_dx(h, w0); path = cell_path(h, w0); P = frame(run, side)
    members = set(id(m) for m in run["members"])
    cells = []; t = MARGIN
    while len(cells) < need and t + dx <= L - MARGIN + 1e-9:
        ok = True
        for e, pc in zip(cell_edges(P, t, path), path):
            for q0, q1 in _edge_check_segs(e):
                if (oracle.edge_ok(q0, q1, run["layer"], skip, e[2] / 2) < CLR_MARGIN
                        or partner_gap_loss(q0, q1, e[2], run, paired_path) > PARTNER_TOL):
                    ok = False; break
                if min(pc[0][1], pc[1][1]) > w0 and any(      # crest must not fold onto its own net
                        seg_seg_dist(q0, q1, s["a"], s["b"]) < e[2] / 2 + s["w"] / 2 + SELF_GAP
                        for s in own if id(s) not in members and s["layer"] == run["layer"]):
                    ok = False; break
            if not ok:
                break
        if ok:
            cells.append(t); t += dx
        else:
            t += SLIDE
    return cells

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

def place_at(oracle, runs, h, amount, skip, paired_path, own):
    """Snake height h over the runs, then shrink the height so the total is exact. -> (plan, added)"""
    def sweep(hh, limit):
        plan = []; left = limit
        for run_ in runs:
            if left <= 0:
                break
            pref = choose_outboard(run_, paired_path)
            cells = fill_run(oracle, run_, pref, hh, left, skip, paired_path, own); side = pref
            if cells:
                plan.append((run_, side, hh, cells)); left -= len(cells)
        return plan, limit - left
    w0 = runs[0]["w"]
    need = int(math.ceil(amount / cell_gain(h, w0) - 1e-9))
    plan, n = sweep(h, need)
    if n < need:
        return plan, n * cell_gain(h, w0)
    hx = solve_h(amount / need, w0, h)
    exact, m = sweep(hx, need)
    if m < need:                               # keep the known-good positions, just lower the snake
        exact = [(r, sd, hx, c) for (r, sd, _, c) in plan]
    return exact, amount

def plan_snake(oracle, runs, amount, skip, paired_path, own):
    """Best plan: H_TARGET first, then flatter, then taller up to H_MAX; exact fit wins."""
    heights = [H_TARGET, 0.75 * H_TARGET, 0.55 * H_TARGET]; h = H_TARGET + 0.02
    while h < H_MAX - 1e-9:
        heights.append(h); h += 0.02
    if H_MAX > H_TARGET + 1e-9:
        heights.append(H_MAX)
    best = ([], 0.0)
    by_w = collections.OrderedDict()           # one width per plan (gain depends on trace width)
    for r in runs:
        by_w.setdefault(round(r["w"], 4), []).append(r)
    for group in by_w.values():
        for h in heights:
            plan, added = place_at(oracle, group, h, amount, skip, paired_path, own)
            if added >= amount - 1e-6:
                return plan, added
            if added > best[1] + 1e-6:
                best = (plan, added)
    return best

def build_placements(plan, skip):
    out = []
    for run_, side, h, cells in plan:
        w0 = run_["w"]; P = frame(run_, side); path = cell_path(h, w0); dx = cell_dx(h, w0)
        edges = []; cur = 0.0
        for t in cells:
            if t - cur > 1e-5:
                edges.append((P(cur), P(t), w0, "base"))
            edges += cell_edges(P, t, path); cur = t + dx
        edges.append((P(cur), run_["b"], w0, "base"))
        span = [(t, t + dx) for t in cells]; merged = [list(span[0])]
        for a, b in span[1:]:
            if a - merged[-1][1] < 2.0 * PARTNER_TAPER:
                merged[-1][1] = b
            else:
                merged.append([a, b])
        mean = sum((b[0] - a[0]) * w for a, b, m, w in path) / dx / w0     # average width factor
        out.append(dict(run=run_, members=run_["members"], edges=edges, layer=run_["layer"], N=len(cells),
                        h=h, side=side, pair=skip, spans=merged, factor=mean))
    return out

# ----------------------------------------------------------------------------- partner swell
def plan_partner(data, oracle, placements, partner_net, skip):
    """One-sided swell of the partner beside each snake. Returns [(run, edges)], extra length, coverage."""
    if not PARTNER_THICKEN or THICKEN_MAX <= 1.0 or not placements:
        return [], 0.0, None
    els = [dict(kind=k, a=t["a"], b=t["b"], w=t["w"], layer=t["layer"], ref=t)
           for k, src in (("seg", "seg_by_net"), ("arc", "arc_by_net")) for t in data[src][partner_net]]
    out = []; extra = 0.0; got = 0.0; want = 0.0; full = 0.0
    for p in placements:
        want += sum(b - a for a, b in p["spans"])
    for R in build_runs(data, order_chain(els)):
        L = run_len(R); w0 = R["w"]
        if L < 0.1:
            continue
        ux, uy = (R["b"][0] - R["a"][0]) / L, (R["b"][1] - R["a"][1]) / L
        spans = []; side = 0
        for p in placements:
            A, B = p["run"]["a"], p["run"]["b"]; Lh = run_len(p["run"])
            hx, hy = (B[0] - A[0]) / Lh, (B[1] - A[1]) / Lh
            perp = (A[0] - R["a"][0]) * -uy + (A[1] - R["a"][1]) * ux
            if p["layer"] != R["layer"] or abs(ux * hy - uy * hx) > 0.02 or not 0.05 < abs(perp) < 1.0:
                continue
            for a, b in p["spans"]:
                ta, tb = sorted(((A[0] + hx * t - R["a"][0]) * ux + (A[1] + hy * t - R["a"][1]) * uy) for t in (a, b))
                ta, tb = max(ta, 0.0), min(tb, L)
                if tb - ta > 0.08:
                    spans.append((ta, tb, p["factor"])); side = -1 if perp > 0 else 1
        if not spans:
            continue
        P = frame(dict(a=R["a"], b=R["b"]), side)
        cuts = set([0.0, L])
        for a, b, _ in spans:                     # tapers sit just outside the snake where there is room
            lo, hi = max(0.0, a - PARTNER_TAPER), min(L, b + PARTNER_TAPER)
            n = max(4, int(math.ceil((hi - lo) / 0.03)))
            cuts.update(lo + (hi - lo) * i / n for i in range(n + 1))
        cuts = sorted(cuts); cuts = [c for i, c in enumerate(cuts) if i == 0 or c - cuts[i - 1] > 1e-4]
        cuts[-1] = L
        segs = list(zip(cuts, cuts[1:])); ws = []
        for a, b in segs:
            m = 0.5 * (a + b)
            f = max([fc for (x, y, fc) in spans if x - PARTNER_TAPER - 1e-6 <= m <= y + PARTNER_TAPER + 1e-6] or [1.0])
            w = w0 * f
            for _ in range(3):                    # growth is one-sided: the outer edge moves by the full amount
                if w <= w0 + 1e-6:
                    break
                o = (w - w0) / 2
                sl = oracle.edge_ok(P(a, o), P(b, o), R["layer"], skip, w / 2, via_clear=PARTNER_VIA_CLEAR)
                if sl >= CLR_MARGIN:
                    break
                w = max(w0, w + sl - CLR_MARGIN)
            ws.append(w)
        slope = max(1e-6, max(ws) - w0) / max(0.03, PARTNER_TAPER)
        mids = [0.5 * (a + b) for a, b in segs]
        zones = []                                # taper from normal width at both ends of every swell
        for a, b, _ in sorted(spans):
            lo, hi = max(0.0, a - PARTNER_TAPER), min(L, b + PARTNER_TAPER)
            if zones and lo <= zones[-1][1]:
                zones[-1][1] = max(zones[-1][1], hi)
            else:
                zones.append([lo, hi])
        ws = [min(w, w0 + slope * max(0.0, max(min(x - lo, hi - y) for lo, hi in zones))) for w, (x, y) in zip(ws, segs)]
        for order in (range(1, len(ws)), range(len(ws) - 2, -1, -1)):
            for i in order:
                j = i - 1 if order.step > 0 else i + 1
                ws[i] = min(ws[i], ws[j] + slope * abs(mids[i] - mids[j]))
        if max(ws) <= w0 + 0.002:
            continue
        for (a, b), w in zip(segs, ws):
            m = 0.5 * (a + b)
            if any(x <= m <= y for x, y, _ in spans) and w > w0 + 0.002:
                got += b - a; full = max(full, w / w0)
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
        extra += sum(math.hypot(e[1][0] - e[0][0], e[1][1] - e[0][1]) for e in edges) - L
        out.append((R, edges))
    return out, extra, (got / want if want else 0.0, full)

# ----------------------------------------------------------------------------- tune one pair
def tune_pair(data, oracle, short, other, host_path, skew):
    skip = {short, other}
    other_path = [dict(a=t["a"], b=t["b"], w=t["w"], layer=t["layer"])
                  for src in ("seg_by_net", "arc_by_net") for t in data[src][other]]
    own = data["seg_by_net"][short] + data["arc_by_net"][short]
    runs = [r for r in build_runs(data, host_path) if run_len(r) >= 2 * MARGIN + 0.1]
    if not runs:
        return [], 0.0, None, None
    amount = skew; partners = []; extra = 0.0; cov = None; pl = []; added = 0.0
    for _ in range(3):                            # the partner's swell adds ~1 um; fold it into the target
        plan, added = plan_snake(oracle, runs, amount, skip, other_path, own)
        pl = build_placements(plan, skip)
        partners, extra, cov = plan_partner(data, oracle, pl, other, skip)
        if abs(amount - skew - extra) < 2e-4:
            break
        amount = skew + extra
    gap = None
    if pl:
        near = [(e[0], e[1], e[2]) for R, ed in partners for e in ed] or [(s["a"], s["b"], s["w"]) for s in other_path]
        gap = min(seg_seg_dist(q0, q1, a, b) - e[2] / 2 - w / 2
                  for p in pl for e in p["edges"] for q0, q1 in _edge_check_segs(e) for a, b, w in near)
        pl[0]["pnet"] = other
        pl[0]["premoves"] = [m["obj"] for R, _ in partners for m in R["members"]]
        pl[0]["pedges"] = [e for _, ed in partners for e in ed]
        for p in pl:
            for e in p["edges"]:
                for q0, q1 in _edge_check_segs(e):
                    oracle.add_bump(q0, q1, e[2], p["layer"], short)
        for R, ed in partners:
            for e in ed:
                oracle.add_bump(e[0], e[1], e[2], R["layer"], other)
    return pl, added - extra, cov, gap

def report(data, short, pl, skew, added, cov, gap):
    name = data["netname"][short].split("/")[-1]; resid = skew - added
    n = sum(p["N"] for p in pl)
    if not n:
        print("  %-9s skew %4.0f um  NO ROOM for a snake here" % (name, skew * 1000)); return
    print("  %-9s skew %4.0f um  corrected %4.0f  left %4.0f | %d wave(s), height %.3f, snake width up to %.3f mm | %s"
          % (name, skew * 1000, added * 1000, resid * 1000, n, max(p["h"] for p in pl),
             max(e[2] for p in pl for e in p["edges"]),
             "OK" if resid < 0.005 else "PARTIAL: select more length, or raise H_MAX"))
    if cov:
        print("            partner thickened beside %.0f%% of the snake, up to x%.2f; tightest pair gap %.4f mm"
              % (min(1.0, cov[0]) * 100, cov[1] or 1.0, gap))
    else:
        print("            partner thickening off")

def run_auto(data, oracle):
    n2n = data["name2net"]; results = []
    print("== SNAKE AUTO: %s ==" % "/".join(TARGET_GROUPS))
    for grp in TARGET_GROUPS:
        for lane in range(16):
            nP = n2n.get("/%s%dP" % (grp, lane)); nN = n2n.get("/%s%dN" % (grp, lane))
            if nP is None or nN is None:
                continue
            lP, lN = (data["length"][n] + data["pad_stub"][n] for n in (nP, nN)); skew = abs(lP - lN)
            if skew < SKEW_FLOOR:
                print("  %s%d skew %.0f um, below floor" % (grp, lane, skew * 1000)); continue
            short, other = (nP, nN) if lP < lN else (nN, nP)
            pl, added, cov, gap = tune_pair(data, oracle, short, other, order_path(data, short), skew)
            report(data, short, pl, skew, added, cov, gap)
            if pl:
                results.append((short, pl, skew, added))
    return results

def run_selection(data, oracle, sel):
    n2n = data["name2net"]; results = []; by_net = collections.defaultdict(list); done = set()
    for s in sel:
        by_net[s["net"]].append(s)
    print("== SNAKE SELECTION: %d segment(s) on %d net(s) ==" % (len(sel), len(by_net)))
    for net in list(by_net):
        if net in done:
            continue
        nm = data["netname"].get(net, ""); other = n2n.get(diff_partner(nm))
        if other is None:
            print("  %s has no P/N partner, skipped" % nm.split("/")[-1]); continue
        done.update((net, other))
        la, lb = (data["length"][n] + data["pad_stub"][n] for n in (net, other)); skew = abs(la - lb)
        short, long_ = (net, other) if la < lb else (other, net)
        if skew < SKEW_FLOOR:
            print("  %s skew %.0f um, below floor" % (nm.split("/")[-1], skew * 1000)); continue
        if not by_net.get(short):
            print("  %s is the LONGER trace: select segments of %s instead"
                  % (nm.split("/")[-1], data["netname"][short].split("/")[-1])); continue
        path = order_chain([dict(kind="seg", a=s["a"], b=s["b"], w=s["w"], layer=s["layer"], ref=s)
                            for s in by_net[short]])
        pl, added, cov, gap = tune_pair(data, oracle, short, long_, path, skew)
        report(data, short, pl, skew, added, cov, gap)
        if pl:
            results.append((short, pl, skew, added))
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
    """Undo the last apply(es): delete the tracks it added, restore the ones it replaced."""
    if board is None:
        board = pcbnew.GetBoard()
    hist = _load_history(board)
    if not hist:
        print("No skew-tune history to revert.")
        return []
    n = min(steps, len(hist)); missing = 0
    tracks = list(board.GetTracks())          # snapshot once (repeated GetTracks can choke swig)
    for _ in range(n):
        entry = hist.pop()
        for d in entry.get("added", []):
            t = _find_track(tracks, d)
            if t is not None:
                try: t.ClearSelected()
                except Exception: pass
                board.Remove(t)
            else:
                missing += 1
        for d in entry.get("removed", []):
            board.Add(_make_track(board, d))
    _save_history(board, hist)
    _refresh(board)
    print("Reverted %d step(s)%s; %d left. Review, then save (Ctrl+S)."
          % (n, (" (%d added track(s) not found)" % missing) if missing else "", len(hist)))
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
    if ACTION == "history":
        return history(board)
    data = read_board(board)
    oracle = Oracle(data)
    sel = [s for s in data["segs"] if s["obj"].IsSelected()]
    use_sel = (MODE == "selection") or (MODE == "auto-detect" and sel)
    if use_sel and not sel:
        print("MODE wants a selection but no track segments are selected."); return []
    if use_sel:
        results = run_selection(data, oracle, sel)
    else:
        if not data["u1pads"]:
            print("WARNING: no pads for RETIMER_REF=%r -- AUTO placement won't be U1-ordered." % RETIMER_REF)
        results = run_auto(data, oracle)

    total = sum(sum(p["N"] for p in pl) for _, pl, _, _ in results)
    minslack = 1e9; viol = 0
    for net, placements, skew, added in results:
        for p in placements:
            for e in p["edges"]:
                if e[3] != "exc":
                    continue
                for (q0, q1) in _edge_check_segs(e):
                    sl = oracle.edge_ok(q0, q1, p["layer"], p["pair"], e[2] / 2)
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
    print("\n%d trace(s), %d wave(s); spare clearance to other nets: %s; violations = %d"
          % (len(results), total, ("%.1f um" % (minslack * 1000) if minslack < 1e3 else "nothing nearby"), viol))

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
    class DiffPairSnakeTuner(pcbnew.ActionPlugin):
        def defaults(self):
            self.name = "Differential-pair snake tuner"
            self.category = "Modify PCB"
            self.description = "Compact serpentine that nulls intra-pair skew, thickening both traces."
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
        DiffPairSnakeTuner().register()
    except Exception:
        pass
