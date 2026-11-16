"""Quote files for NextPCB in ../fab/nextpcb: BOM by manufacturer part number and a zipped centroid with KiCad's own angles
(export_fab's rotations are converted for JLC's library and would be wrong elsewhere). Run export_fab.py first.

    python gen/export_nextpcb.py      (from hardware/)

"full" fits everything JLC would, plus the SiT2024B oscillator JLC can't supply. "nobackup" leaves off the LiPo backup's
active parts for a bench build: passives stay, so the MCU inputs keep their pull-ups and dividers.
"""
import collections
import csv
import io
import os
import subprocess
import zipfile

import design
import export_fab as F

OUT = os.path.join(F.FAB, "nextpcb")
OSC = ("U11", "SiT2024B 10MHz")
NO_BACKUP = {p["ref"] for p in design.PARTS if p["sheet"] == "backup" and
             (p["lib"].startswith(("icarus:", "Battery_Management:", "Power_Supervisor:", "Power_Management:", "Transistor_FET:",
                                   "Device:D_Schottky", "Device:L", "Device:Polyfuse")))}   # U2 stays: it's on the power sheet
MAKER = (("0402WGF", "UNI-ROYAL"), ("0603WAF", "UNI-ROYAL"), ("1206W4F", "UNI-ROYAL"), ("RT0402", "YAGEO"), ("RC0603", "YAGEO"),
         ("CC0603", "YAGEO"), ("CL", "Samsung"), ("0402B", "FH"), ("0402CG", "FH"), ("KT-0603", "Hubei KENTO"),
         ("BLM18", "Murata"), ("SRP7028", "Bourns"), ("G6K", "Omron"), ("SQJ", "Vishay"), ("BSS138BK", "Nexperia"),
         ("DMG", "Diodes Inc"), ("1N4148WSQ", "Diodes Inc"), ("BAT54WSQ", "Diodes Inc"), ("BAS21W", "Diodes Inc"),
         ("1N4148WS", "CJ"), ("BZX84C18LT1G", "onsemi"), ("MCP73833", "Microchip"), ("SiT", "SiTime"),
         ("5.0SMDJ24CA", "DOWO"), ("X1E", "Epson"))
TI = ("F280049", "TMS570", "TLV", "TPS", "TCAN", "LMR", "LM", "SN74", "ESD2CAN", "TS5A", "TPD4E")


def maker(mpn):
    for prefix, name in MAKER:
        if mpn.startswith(prefix):
            return name
    return "Texas Instruments" if mpn.startswith(TI) else ""


def bom_lines():
    """{mpn: dict(value, footprint, refs)}, merged by part number."""
    lines = collections.OrderedDict()
    with open(os.path.join(F.FAB, design.PROJECT + "_bom_jlc.csv"), newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            line = lines.setdefault(row["Manufacturer Part"], dict(value=row["Comment"], fp=row["Footprint"], refs=[]))
            line["refs"] += [r.strip() for r in row["Designator"].split(",")]
    osc = next(p for p in design.PARTS if p["ref"] == OSC[0])
    lines[osc["mpn"]] = dict(value=OSC[1], fp=osc["fp"].split(":")[-1], refs=[OSC[0]])
    return lines


def centroid():
    """{ref: row} with KiCad's angles, on the same origin as the Gerbers."""
    raw = os.path.join(OUT, "pos_kicad.csv")
    F.cli("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "--smd-only", "--exclude-dnp",
          "--use-drill-file-origin", "-o", raw, F.PCB)
    with open(raw, newline="", encoding="utf-8") as f:
        rows = {r["Ref"]: r for r in csv.DictReader(f)}
    os.remove(raw)
    return rows


def write(name, lines, pos, drop=frozenset(), swap=None):
    swap = swap or {}
    placed = []
    with open(os.path.join(OUT, f"icarus_bom_{name}.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Item", "Qty", "Designator", "Value", "Footprint", "Manufacturer", "Manufacturer Part Number"])
        item = 0
        for mpn, line in lines.items():
            refs = [r for r in line["refs"] if r not in drop]
            if not refs:
                continue
            new, value = swap.get(mpn, (mpn, line["value"]))
            item += 1
            w.writerow([item, len(refs), ",".join(refs), value, line["fp"], maker(new), new])
            placed += refs
    buf = io.StringIO(newline="")
    w = csv.writer(buf)
    w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
    for ref in sorted(placed, key=lambda r: (r.rstrip("0123456789"), int(r[len(r.rstrip("0123456789")):]))):
        r = pos[ref]
        w.writerow([ref, r["PosX"] + "mm", r["PosY"] + "mm", "Top" if r["Side"] == "top" else "Bottom", "%g" % (float(r["Rot"]) % 360)])
    with zipfile.ZipFile(os.path.join(OUT, f"icarus_centroid_{name}.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr(f"icarus_centroid_{name}.csv", buf.getvalue())
    print(f"{name}: {item} lines, {len(placed)} placements")


def main():
    os.makedirs(OUT, exist_ok=True)
    lines, pos = bom_lines(), centroid()
    write("full", lines, pos)
    write("nobackup", lines, pos, NO_BACKUP)


if __name__ == "__main__":
    main()
