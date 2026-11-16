"""JLC-style design-for-manufacture self-check of the board file. Rules are JLC's published 4-layer limits as read
for docs/10; this does not replace their own DFM review after upload.

    "C:\Program Files\KiCad\10.0\bin\python.exe" gen/dfm_check.py      (from hardware/)
"""
import math
import pcbnew

MIN_TRACK, MIN_GAP_EDGE, MIN_VIA_D, MIN_VIA_DRILL, MIN_RING, MIN_HOLE_GAP = 0.09, 0.2, 0.45, 0.2, 0.1, 0.25
MIN_SILK_W, MIN_SILK_H = 0.15, 0.8
to = pcbnew.ToMM
P = lambda v: (to(v.x), to(v.y))
b = pcbnew.LoadBoard("icarus.kicad_pcb")
eb = b.GetBoardEdgesBoundingBox()
ex0, ey0, ex1, ey1 = to(eb.GetLeft()), to(eb.GetTop()), to(eb.GetRight()), to(eb.GetBottom())
print(f"outline {ex1 - ex0:.2f} x {ey1 - ey0:.2f} mm, {b.GetCopperLayerCount()} layers")
bad = []
tracks = [t for t in b.GetTracks() if not isinstance(t, pcbnew.PCB_VIA)]
vias = [t for t in b.GetTracks() if isinstance(t, pcbnew.PCB_VIA)]
w = sorted({round(to(t.GetWidth()), 3) for t in tracks})
print(f"tracks: {len(tracks)}, widths {w}; vias: {len(vias)}")
if w[0] < MIN_TRACK:
    bad.append(f"track {w[0]} mm under {MIN_TRACK}")
for v in vias:
    d, h = to(v.GetWidth(pcbnew.F_Cu)), to(v.GetDrill())
    if d < MIN_VIA_D or h < MIN_VIA_DRILL or (d - h) / 2 < MIN_RING:
        bad.append(f"via {d}/{h} at {P(v.GetPosition())}")
    x, y = P(v.GetPosition())
    if min(x - ex0, ex1 - x, y - ey0, ey1 - y) - d / 2 < MIN_GAP_EDGE:
        bad.append(f"via near edge at {x, y}")
pads = [(f, p) for f in b.GetFootprints() for p in f.Pads()]
smd = [(f, p) for f, p in pads if p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD]
n = 0
for v in vias:
    q = v.GetPosition()
    for f, p in smd:
        bb = p.GetBoundingBox()
        if bb.Contains(q):
            layer = pcbnew.B_Cu if f.IsFlipped() else pcbnew.F_Cu
            if p.HitTest(q):
                n += 1
                bad.append(f"via in SMD pad {f.GetReference()}.{p.GetNumber()} at {P(q)} ({v.GetNetname()})")
print("vias in SMD pads:", n)
holes = [(*P(v.GetPosition()), to(v.GetDrill()), v.GetNetname()) for v in vias]
holes += [(*P(p.GetPosition()), to(p.GetDrillSize().x), p.GetNetname()) for f, p in pads if p.GetDrillSize().x > 0]
holes.sort()
gap = 9e9
for i, a in enumerate(holes):
    for c in holes[i + 1:]:
        if c[0] - a[0] > 8:
            break
        g = math.hypot(a[0] - c[0], a[1] - c[1]) - (a[2] + c[2]) / 2
        gap = min(gap, g)
        if g < MIN_HOLE_GAP:
            bad.append(f"holes {g:.3f} apart at {a[:2]} and {c[:2]}")
print(f"holes: {len(holes)}, tightest edge to edge {gap:.3f} mm")
silk = 0
for layer, name in ((pcbnew.F_SilkS, "F"), (pcbnew.B_SilkS, "B")):
    for d in b.GetDrawings():
        if d.GetLayer() == layer and d.GetClass() == "PCB_TEXT" and to(d.GetTextHeight()) < MIN_SILK_H:
            silk += 1
print("silk texts under", MIN_SILK_H, "mm:", silk)
if silk:
    bad.append(f"{silk} silk texts too small")
over = 0
for f in b.GetFootprints():
    bb = f.GetBoundingBox(False)
    if to(bb.GetLeft()) < ex0 or to(bb.GetRight()) > ex1 or to(bb.GetTop()) < ey0 or to(bb.GetBottom()) > ey1:
        if f.GetReference() != "J4":
            over += 1
            bad.append(f"{f.GetReference()} over the edge")
print("parts over the edge other than J4:", over)
print(f"\n{len(bad)} problem(s)")
for x in bad[:40]:
    print(" ", x)
