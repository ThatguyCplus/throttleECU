"""DFM clean-up of a routed board after JLC's report (docs/10). Run from hardware/, then refill and run DRC.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen/dfm_fix.py vias     # move GND vias out of small SMD pads
    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen/dfm_fix.py silk     # silk 0.15 mm wide, cut clear of holes and pads
"""
import collections
import math
import sys

import pcbnew

from widen_power import seg_point, seg_rect, seg_seg

to = pcbnew.ToMM
fm = pcbnew.FromMM
PCB = "icarus.kicad_pcb"
SIG = (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)
VIA_D, DRILL, CLR, HOLE_CC, STUB = 0.5, 0.25, 0.17, 0.75, 0.25
SILK_W, SILK_GAP, SILK_MIN = 0.15, 0.16, 0.25


def pad_rect(p):
    bb = p.GetBoundingBox()
    return to(bb.GetLeft()), to(bb.GetTop()), to(bb.GetRight()), to(bb.GetBottom())


def rect_gap(r, x, y):
    return math.hypot(max(r[0] - x, x - r[2], 0), max(r[1] - y, y - r[3], 0))


def vias():
    b = pcbnew.LoadBoard(PCB)
    tracks, allvias, pads, holes = [], [], [], []
    for t in b.GetTracks():
        if isinstance(t, pcbnew.PCB_VIA):
            q = t.GetPosition()
            allvias.append((t, to(q.x), to(q.y), to(t.GetWidth(pcbnew.F_Cu)) / 2))
            holes.append((to(q.x), to(q.y), to(t.GetDrill()) / 2))
        else:
            s, e = t.GetStart(), t.GetEnd()
            tracks.append((t, t.GetLayer(), (to(s.x), to(s.y), to(e.x), to(e.y)), to(t.GetWidth()) / 2))
    for f in b.GetFootprints():
        for p in f.Pads():
            on = None if p.GetDrillSize().x else (pcbnew.B_Cu if f.IsFlipped() else pcbnew.F_Cu)
            pads.append((f, p, on, pad_rect(p)))
            if p.GetDrillSize().x:
                q = p.GetPosition()
                holes.append((to(q.x), to(q.y), to(p.GetDrillSize().x) / 2))
    eb = b.GetBoardEdgesBoundingBox()
    box = (to(eb.GetLeft()) + 0.6, to(eb.GetTop()) + 0.6, to(eb.GetRight()) - 0.6, to(eb.GetBottom()) - 0.6)
    torque = lambda n: n.split("/")[-1] in ("VT3_SNS", "VT3_EPS", "VT6_SNS", "VT6_EPS")

    def clr(a, c):
        return 0.31 if torque(a) or torque(c) else CLR

    def via_ok(net, x, y, skip):
        if not (box[0] < x < box[2] and box[1] < y < box[3]):
            return False
        r = VIA_D / 2
        for t, _, g, hw in tracks:
            if t.GetNetname() != net and seg_point(*g, x, y) - hw - r < clr(net, t.GetNetname()):
                return False
        for t, vx, vy, vr in allvias:
            if t is skip:
                continue
            d = math.hypot(vx - x, vy - y)
            if d < HOLE_CC or (t.GetNetname() != net and d - vr - r < clr(net, t.GetNetname())):
                return False
        for hx, hy, hr in holes:
            if math.hypot(hx - x, hy - y) - hr - DRILL / 2 < 0.25:
                return False
        for _, p, _, rr in pads:          # stays off every pad on both sides: not just a different net, no via in a pad
            if rect_gap(rr, x, y) - r < clr(net, p.GetNetname()):
                return False
        return True

    def seg_ok(net, seg, layer, w):
        for t, l, g, hw in tracks:
            if l == layer and t.GetNetname() != net and seg_seg(seg, g) - hw - w / 2 < clr(net, t.GetNetname()):
                return False
        for t, vx, vy, vr in allvias:
            if t.GetNetname() != net and seg_point(*seg, vx, vy) - vr - w / 2 < clr(net, t.GetNetname()):
                return False
        for f, p, on, rr in pads:
            if p.GetNetname() == net or (on is not None and on != layer):
                continue
            if seg_rect(seg, rr) - w / 2 < clr(net, p.GetNetname()):
                return False
        return True

    def ends_at(x, y):
        return [(t, l, g, hw) for t, l, g, hw in tracks
                if math.hypot(g[0] - x, g[1] - y) < 0.01 or math.hypot(g[2] - x, g[3] - y) < 0.01]

    moved, stuck, dropped = [], [], []
    gone = []
    for t, x, y, vr in list(allvias):
        net = t.GetNetname()
        # A via inside a through-hole pad of its own net: the pad already joins every layer
        own_pth = [rr for f, p, on, rr in pads if on is None and p.GetNetname() == net and rr[0] < x < rr[2] and rr[1] < y < rr[3]]
        if own_pth:
            rr = own_pth[0]
            for s, l, g, hw in ends_at(x, y):
                far = (g[2], g[3]) if math.hypot(g[0] - x, g[1] - y) < 0.01 else (g[0], g[1])
                if rr[0] < far[0] < rr[2] and rr[1] < far[1] < rr[3]:
                    gone.append(s)                # a stub from the via to the pad centre, nothing else
            gone.append(t)
            dropped.append(f"{net} at {x - 100:.1f}, {y - 50:.1f}")
            continue
        # small pads only: an exposed pad keeps its thermal vias
        hit = [(f, p, on, rr) for f, p, on, rr in pads if on is not None and p.GetNetname() == net and
               rr[0] < x < rr[2] and rr[1] < y < rr[3] and p.GetNumber() and
               ((rr[2] - rr[0]) * (rr[3] - rr[1]) < 1.3 or not f.GetFPIDAsString().startswith(("Package_", "icarus:")))]
        if not hit:
            continue
        name = "+".join(f"{f.GetReference()}.{p.GetNumber()}" for f, p, _, _ in hit)
        attached = ends_at(x, y)
        layers = {l for _s, l, _g, _hw in attached} | {h[2] for h in hit}
        w = max([hw * 2 for _s, _l, _g, hw in attached] + [STUB])
        best = None
        for rad10 in range(6, 41):
            rad = rad10 / 10
            for k in range(24):
                nx, ny = x + rad * math.cos(k * math.pi / 12), y + rad * math.sin(k * math.pi / 12)
                if via_ok(net, nx, ny, t) and all(seg_ok(net, (x, y, nx, ny), l, w) for l in layers):
                    best = (nx, ny)
                    break
            if best:
                break
        if not best:
            stuck.append(name)
            continue
        nx, ny = best
        v = pcbnew.PCB_VIA(b)
        v.SetPosition(pcbnew.VECTOR2I(fm(nx), fm(ny)))
        v.SetWidth(pcbnew.F_Cu, fm(VIA_D))
        v.SetDrill(fm(DRILL))
        v.SetNet(t.GetNet())
        b.Add(v)
        allvias.append((v, nx, ny, VIA_D / 2))
        holes.append((nx, ny, DRILL / 2))
        for l in layers:
            s = pcbnew.PCB_TRACK(b)
            s.SetStart(pcbnew.VECTOR2I(fm(x), fm(y)))
            s.SetEnd(pcbnew.VECTOR2I(fm(nx), fm(ny)))
            s.SetWidth(fm(w))
            s.SetLayer(l)
            s.SetNet(t.GetNet())
            b.Add(s)
            tracks.append((s, l, (x, y, nx, ny), w / 2))
        moved.append(f"{name} -> {math.hypot(nx - x, ny - y):.1f} mm")
        gone.append(t)
    print("moved:", moved)
    print("no room:", stuck)
    print("dropped, inside their own through-hole pad:", dropped)
    for t in gone:
        b.Remove(t)
    pcbnew.SaveBoard(PCB, b)


def silk():
    b = pcbnew.LoadBoard(PCB)
    keep_out = collections.defaultdict(list)     # layer side -> circles and rects silk must stay off
    circles, rects = [], []
    for t in b.GetTracks():
        if isinstance(t, pcbnew.PCB_VIA):
            q = t.GetPosition()
            circles.append((to(q.x), to(q.y), to(t.GetDrill()) / 2))        # tented: only the hole matters
    for f in b.GetFootprints():
        side = "B" if f.IsFlipped() else "F"
        for p in f.Pads():
            r = pad_rect(p)
            if p.GetDrillSize().x:
                rects.append(("*", r))
            else:
                rects.append((side, r))
    for f in b.GetFootprints():
        for p in f.Pads():
            pass

    def cut(g, side, w):
        """The stretches of segment g that stay clear of holes and pads."""
        ax, ay, bx, by = g
        n = max(2, int(math.hypot(bx - ax, by - ay) / 0.02))
        ok = []
        for i in range(n + 1):
            u = i / n
            x, y = ax + (bx - ax) * u, ay + (by - ay) * u
            good = True
            for cx, cy, cr in near_c(x, y):
                if math.hypot(cx - x, cy - y) - cr - w / 2 < SILK_GAP:
                    good = False
                    break
            if good:
                for sd, r in near_r(x, y):
                    if sd in ("*", side) and rect_gap(r, x, y) - w / 2 < SILK_GAP:
                        good = False
                        break
            ok.append(good)
        out, start = [], None
        for i, good in enumerate(ok + [False]):
            if good and start is None:
                start = i
            if not good and start is not None:
                s, e = start / n, (i - 1) / n
                if (e - s) * math.hypot(bx - ax, by - ay) >= SILK_MIN:
                    out.append((ax + (bx - ax) * s, ay + (by - ay) * s, ax + (bx - ax) * e, ay + (by - ay) * e))
                start = None
        return out

    CELL = 2.0
    gc, gr = collections.defaultdict(list), collections.defaultdict(list)
    for c in circles:
        gc[(int(c[0] // CELL), int(c[1] // CELL))].append(c)
    for sd, r in rects:
        for i in range(int(r[0] // CELL) - 1, int(r[2] // CELL) + 2):
            for j in range(int(r[1] // CELL) - 1, int(r[3] // CELL) + 2):
                gr[(i, j)].append((sd, r))

    def near_c(x, y):
        i, j = int(x // CELL), int(y // CELL)
        return [c for a in (-1, 0, 1) for d in (-1, 0, 1) for c in gc.get((i + a, j + d), ())]

    def near_r(x, y):
        return gr.get((int(x // CELL), int(y // CELL)), ())

    stats = collections.Counter()
    layers = {pcbnew.F_SilkS: "F", pcbnew.B_SilkS: "B"}
    gone = []

    def redo(shape, parent, in_fp):
        layer = shape.GetLayer()
        if layer not in layers:
            return
        side = layers[layer]
        w = max(to(shape.GetWidth()), SILK_W)
        if to(shape.GetWidth()) < SILK_W:
            shape.SetWidth(fm(SILK_W))
            stats["widened"] += 1
        if shape.GetShape() != pcbnew.SHAPE_T_SEGMENT:
            return
        s, e = shape.GetStart(), shape.GetEnd()
        g = (to(s.x), to(s.y), to(e.x), to(e.y))
        kept = cut(g, side, w)
        if len(kept) == 1 and math.hypot(kept[0][0] - g[0], kept[0][1] - g[1]) < 0.001 and math.hypot(kept[0][2] - g[2], kept[0][3] - g[3]) < 0.001:
            return
        stats["cut"] += 1
        stats["pieces"] += len(kept)
        for k in kept:
            n = pcbnew.PCB_SHAPE(parent)
            n.SetShape(pcbnew.SHAPE_T_SEGMENT)
            n.SetLayer(layer)
            n.SetWidth(fm(w))
            n.SetStart(pcbnew.VECTOR2I(fm(k[0]), fm(k[1])))
            n.SetEnd(pcbnew.VECTOR2I(fm(k[2]), fm(k[3])))
            parent.Add(n)
        gone.append((parent, shape))

    for f in b.GetFootprints():
        for d in list(f.GraphicalItems()):
            if d.GetClass() == "PCB_SHAPE":
                redo(d, f, True)
    for d in list(b.GetDrawings()):
        if d.GetClass() == "PCB_SHAPE":
            redo(d, b, False)
    for parent, shape in gone:
        parent.Remove(shape)
    print(dict(stats))
    # What's left: text on a hole can't be cut, report it
    over = []
    for f in b.GetFootprints():
        for t in (f.Reference(),):
            if t.IsVisible() and t.GetLayer() in layers:
                bb = t.GetBoundingBox()
                r = (to(bb.GetLeft()), to(bb.GetTop()), to(bb.GetRight()), to(bb.GetBottom()))
                for c in circles:
                    if rect_gap(r, c[0], c[1]) < c[2]:
                        over.append(f.GetReference())
                        break
    for d in b.GetDrawings():
        if d.GetClass() == "PCB_TEXT" and d.GetLayer() in layers:
            bb = d.GetBoundingBox()
            r = (to(bb.GetLeft()), to(bb.GetTop()), to(bb.GetRight()), to(bb.GetBottom()))
            for c in circles:
                if rect_gap(r, c[0], c[1]) < c[2]:
                    over.append(d.GetText())
                    break
    print(len(over), "text labels over a via hole:", over[:60])
    pcbnew.SaveBoard(PCB, b)


if __name__ == "__main__":
    {"vias": vias, "silk": silk}[sys.argv[1]]()
