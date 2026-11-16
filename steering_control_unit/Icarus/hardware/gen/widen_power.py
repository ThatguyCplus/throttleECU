"""Widen power traces toward a width set by their current, as far as the clearance allows, and report what each net can
carry (IPC-2221, 20 C rise; outer 1.4 mil finished, inner 0.6 mil at JLC's default 0.5 oz, 1.2 mil at 1 oz). Run after routing, then refill the pours
(`make_pcb.py keepouts`) in a fresh process and run DRC.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen/widen_power.py [report]      (from hardware/)

NET: (design amps, worst-case amps until a fuse opens, outer width, inner width). Amps are estimates from the part list:
docs/10 has the budget.
"""
import collections
import math
import re
import sys

import pcbnew

CLR, TORQUE_CLR, EDGE = 0.16, 0.31, 0.32
STEP = 0.05
TORQUE = re.compile(r"^VT[36]_(SNS|EPS)$")
INNER = (pcbnew.In1_Cu, pcbnew.In2_Cu)
to = pcbnew.ToMM

NETS = {
    "VBAT_IN": (1.1, 3.0, 1.8, 1.8),            # blade fuse holds 3 A
    "/power/VBAT_F": (1.1, 3.0, 1.8, 1.8),
    "VBAT_FP": (1.1, 2.2, 1.2, 1.5),            # 1.1 A PTC: 2.2 A trip
    "VBAT_P": (1.1, 2.2, 1.2, 1.5),
    "VBAT_A": (0.5, 1.5, 0.8, 1.0),             # 0.75 A PTC: 1.5 A trip
    "VBAT_B": (0.5, 1.5, 0.8, 1.0),
    "/power/SW_A": (0.8, 1.5, 0.8, 0.8),
    "/power/SW_B": (0.8, 1.5, 0.8, 0.8),
    "+5V0_A_SRC": (0.8, 1.5, 0.8, 1.0),
    "+5V0_A": (0.6, 1.5, 0.8, 1.0),
    "+5V0_B": (0.6, 1.5, 0.8, 1.0),
    "+3V3_A": (0.3, 0.3, 0.5, 0.8),             # LDO limit
    "+3V3_B": (0.3, 0.3, 0.5, 0.8),
    "VDD12_A": (0.15, 0.15, 0.4, 0.5),
    "VCC1V2_B": (0.15, 0.15, 0.4, 0.5),
    "/power/VCC1V2_IN": (0.15, 0.15, 0.4, 0.5),
    "VDDA_A": (0.05, 0.05, 0.3, 0.3),
    "VDDA_B": (0.05, 0.05, 0.3, 0.3),
    "/backup/BAT_P_IN": (1.1, 2.2, 1.0, 1.2),   # 1.1 A PTC
    "/backup/BAT_PF": (1.1, 2.2, 1.0, 1.2),
    "VLI": (1.1, 2.2, 1.0, 1.2),
    "/backup/SWB": (1.1, 2.0, 1.0, 1.0),
    "VBK5": (0.5, 1.0, 0.8, 1.0),
    "COIL1_HI": (0.1, 0.1, 0.3, 0.3),
    "COIL2_HI": (0.1, 0.1, 0.3, 0.3),
}


def amps(w_mm, inner, rise=20.0, inner_oz=0.5):
    """IPC-2221: I = k * dT^0.44 * A^0.725, A in square mils."""
    mils = w_mm / 0.0254 * (1.2 * inner_oz if inner else 1.4)
    return (0.024 if inner else 0.048) * rise ** 0.44 * mils ** 0.725


def seg_point(ax, ay, bx, by, px, py):
    dx, dy = bx - ax, by - ay
    q = dx * dx + dy * dy
    t = 0 if q == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / q))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)


def seg_seg(a, c):
    ax, ay, bx, by = a
    cx, cy, dx, dy = c
    d1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    d2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax)
    d3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx)
    d4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx)
    if d1 * d2 < 0 and d3 * d4 < 0:
        return 0.0
    return min(seg_point(*a, cx, cy), seg_point(*a, dx, dy), seg_point(*c, ax, ay), seg_point(*c, bx, by))


def seg_rect(a, r):
    x0, y0, x1, y1 = r
    ax, ay, bx, by = a
    if x0 <= ax <= x1 and y0 <= ay <= y1:
        return 0.0
    return min(seg_seg(a, e) for e in ((x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)))


def report(board):
    seg = collections.defaultdict(list)
    for t in board.GetTracks():
        if not isinstance(t, pcbnew.PCB_VIA) and t.GetNetname() in NETS:
            seg[t.GetNetname()].append((round(to(t.GetWidth()), 2), t.GetLayer() in INNER, to(t.GetLength())))
    print(f"{'net':18} {'need A':>6} {'fault A':>7} {'outer min mm':>12} {'carries A':>9} {'inner min mm':>12} {'0.5 oz A':>9} {'1 oz A':>7}")
    rows = []
    for n, (i, f, _, _) in NETS.items():
        cells = []
        for inner in (False, True):
            # shortest stretches at a pad don't set temperature: look at widths with more than 1.5 mm of length
            by = collections.Counter()
            for w, inn, l in seg[n]:
                if inn == inner:
                    by[w] += l
            ws = sorted(w for w, l in by.items() if l > 1.5)
            cells.append((ws[0], amps(ws[0], inner)) if ws else None)
        fmt = lambda c: f"{c[0]:12.2f} {c[1]:9.2f}" if c else f"{'-':>12} {'-':>9}"
        oz1 = f"{amps(cells[1][0], True, inner_oz=1.0):7.2f}" if cells[1] else f"{'-':>7}"
        print(f"{n:18} {i:6.2f} {f:7.2f} {fmt(cells[0])} {fmt(cells[1])} {oz1}")
        rows.append((n, i, f, cells))
    return rows


def main():
    board = pcbnew.LoadBoard("icarus.kicad_pcb")
    if len(sys.argv) > 1:
        report(board)
        return
    eb = board.GetBoardEdgesBoundingBox()
    ex0, ey0, ex1, ey1 = to(eb.GetLeft()), to(eb.GetTop()), to(eb.GetRight()), to(eb.GetBottom())
    items = []                  # (kind, layer or None, net, geom, half width)
    tracks = []
    for t in board.GetTracks():
        if isinstance(t, pcbnew.PCB_VIA):
            q = t.GetPosition()
            items.append(("c", None, t.GetNetname(), (to(q.x), to(q.y)), to(t.GetWidth(pcbnew.F_Cu)) / 2))
        else:
            s, e = t.GetStart(), t.GetEnd()
            g = (to(s.x), to(s.y), to(e.x), to(e.y))
            it = ["s", t.GetLayer(), t.GetNetname(), g, to(t.GetWidth()) / 2]
            items.append(it)
            tracks.append((t, it))
    own_pads = collections.defaultdict(list)
    for f in board.GetFootprints():
        for p in f.Pads():
            bb = p.GetBoundingBox()
            r = (to(bb.GetLeft()), to(bb.GetTop()), to(bb.GetRight()), to(bb.GetBottom()))
            layers = None if p.GetDrillSize().x else (pcbnew.B_Cu if f.IsFlipped() else pcbnew.F_Cu)
            items.append(("r", layers, p.GetNetname(), r, 0.0))
            own_pads[p.GetNetname()].append(r)
    for z in board.Zones():
        if not z.GetIsRuleArea() and z.GetNetname() != "GND":
            bb = z.GetBoundingBox()
            items.append(("r", z.GetFirstLayer(), z.GetNetname(),
                          (to(bb.GetLeft()), to(bb.GetTop()), to(bb.GetRight()), to(bb.GetBottom())), 0.0))
    CELL = 3.0
    grid = collections.defaultdict(list)

    def cells(it):
        k, _, _, g, hw = it
        if k == "c":
            x0, y0, x1, y1 = g[0], g[1], g[0], g[1]
        elif k == "s":
            x0, y0, x1, y1 = min(g[0], g[2]), min(g[1], g[3]), max(g[0], g[2]), max(g[1], g[3])
        else:
            x0, y0, x1, y1 = g
        for i in range(int((x0 - hw) // CELL), int((x1 + hw) // CELL) + 1):
            for j in range(int((y0 - hw) // CELL), int((y1 + hw) // CELL) + 1):
                yield i, j

    for it in items:
        for c in cells(it):
            grid[c].append(it)

    def fits(net, layer, g, w):
        hw = w / 2
        if min(g[0], g[2]) - hw < ex0 + EDGE or max(g[0], g[2]) + hw > ex1 - EDGE:
            return False
        if min(g[1], g[3]) - hw < ey0 + EDGE or max(g[1], g[3]) + hw > ey1 - EDGE:
            return False
        reach = hw + TORQUE_CLR + 0.1
        seen = set()
        for i in range(int((min(g[0], g[2]) - reach) // CELL), int((max(g[0], g[2]) + reach) // CELL) + 1):
            for j in range(int((min(g[1], g[3]) - reach) // CELL), int((max(g[1], g[3]) + reach) // CELL) + 1):
                for it in grid.get((i, j), ()):
                    if id(it) in seen:
                        continue
                    seen.add(id(it))
                    k, l, n, ig, ihw = it
                    if n == net or (l is not None and l != layer):
                        continue
                    clr = TORQUE_CLR if TORQUE.match(n.split("/")[-1]) else CLR
                    if k == "c":
                        d = seg_point(*g, ig[0], ig[1])
                    elif k == "s":
                        d = seg_seg(g, ig)
                    else:
                        d = seg_rect(g, ig)
                    if d - hw - ihw < clr:
                        return False
        return True

    def pad_cap(net, g):
        """A track entering a small SMD pad stays no wider than the pad, or the joint loses its solder to the track."""
        cap = 9.0
        for r in own_pads.get(net, ()):
            for x, y in ((g[0], g[1]), (g[2], g[3])):
                if r[0] <= x <= r[2] and r[1] <= y <= r[3]:
                    cap = min(cap, max(r[2] - r[0], r[3] - r[1]) if min(r[2] - r[0], r[3] - r[1]) > 1.0
                              else min(r[2] - r[0], r[3] - r[1]))
        return cap

    changed = 0
    for net, (_, _, outer, inner) in NETS.items():
        for t, it in tracks:
            if t.GetNetname() != net or t.GetLayer() == pcbnew.In1_Cu:
                continue
            target = min(inner if t.GetLayer() in INNER else outer, pad_cap(net, it[3]))
            now = to(t.GetWidth())
            w = target
            while w > now + 0.001:
                if fits(net, t.GetLayer(), it[3], w):
                    t.SetWidth(pcbnew.FromMM(round(w, 3)))
                    for c in cells(it):
                        if it in grid[c]:
                            grid[c].remove(it)
                    it[4] = w / 2
                    for c in cells(it):
                        grid[c].append(it)
                    changed += 1
                    break
                w -= STEP
    print(f"{changed} segments widened")
    report(board)
    pcbnew.SaveBoard("icarus.kicad_pcb", board)


if __name__ == "__main__":
    main()
