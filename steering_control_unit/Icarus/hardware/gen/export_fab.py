"""Export fab outputs to ../fab: 4-layer Gerbers + drill (zipped), BOM and CPL in JLCPCB's format.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen/export_fab.py      (from hardware/)
Only meaningful once the board is routed and DRC-clean (make_pcb.py finish).
"""
import csv
import os
import shutil
import subprocess
import zipfile

import design
import jlc_parts

KICAD_CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
PRJ = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
FAB = os.path.join(PRJ, "fab")
PCB = os.path.join(PRJ, design.PROJECT + ".kicad_pcb")
SCH = os.path.join(PRJ, design.PROJECT + ".kicad_sch")
# JLC's library models sit rotated relative to KiCad's. Offsets from JLCKicadTools cpl_rotations_db.csv where it has
# the package. Custom and unlisted footprints (marked *) have pin 1 top-left like the listed IC packages, so they get
# the same 270; PowerPAK's pin 1 is already bottom-left, JLC's zero. Prefix match, longest first. Other parts: 0.
# Check every IC in JLC's placement preview anyway.
JLC_ROTATION_OFFSET = {
    "SOT-23": 270, "SOT-363": 180, "HTSSOP-": 270, "TSSOP-": 270, "SSOP-": 270, "VSSOP-8": 180, "LQFP-": 270,
    "Relay_DPDT_Omron_G6K-2F-Y": 270,
    "HVSSOP-8": 270, "MSOP-10": 270, "VSON-10": 270, "DDA0008E": 270, "PWP0014F": 270, "PZ0100A": 270, "SOIC8_D": 270,   # *
}
LAYERS = "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts"
if '"In4.Cu"' in open(PCB, encoding="utf-8").read(5000):          # 6-layer board
    LAYERS = LAYERS.replace("In2.Cu,", "In2.Cu,In3.Cu,In4.Cu,")
HAND_FITTED = ("Conn_", "PinHeader", "TE_AMPSEAL", "CP_Radial", "Fuseholder", "JST_", "TestPoint_",
               "SolderJumper") + jlc_parts.HAND_FIT_SMD                   # + bare test pads


def cli(*args):
    subprocess.run([KICAD_CLI, *args], check=True, stdout=subprocess.DEVNULL)


def main():
    os.makedirs(FAB, exist_ok=True)
    gerb = os.path.join(FAB, "gerber")
    shutil.rmtree(gerb, ignore_errors=True)
    os.makedirs(gerb)
    cli("pcb", "export", "gerbers", "--layers", LAYERS, "--use-drill-file-origin", "--subtract-soldermask",
        "-o", gerb + os.sep, PCB)
    cli("pcb", "export", "drill", "--drill-origin", "plot", "--excellon-separate-th", "--generate-map",
        "--map-format", "pdf", "-o", gerb + os.sep, PCB)
    with zipfile.ZipFile(os.path.join(FAB, design.PROJECT + "_gerbers.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        for name in sorted(os.listdir(gerb)):
            z.write(os.path.join(gerb, name), name)
    # Hand assembly (rev 1.0): every part's outline, pads and reference on one page, all parts are on top
    cli("pcb", "export", "pdf", "--mode-single", "--layers", "F.Fab,Edge.Cuts", "--sp", "--ibt",
        "-o", os.path.join(FAB, design.PROJECT + "_assembly_top.pdf"), PCB)

    raw_bom = os.path.join(FAB, "bom_kicad.csv")
    cli("sch", "export", "bom", "--fields", "Reference,Value,Footprint,MPN,QUANTITY",
        "--labels", "Refs,Value,Footprint,MPN,Qty", "--group-by", "Value,Footprint,MPN",
        "--ref-range-delimiter", "", "-o", raw_bom, SCH)
    with open(raw_bom, newline="", encoding="utf-8") as f, \
            open(os.path.join(FAB, design.PROJECT + "_bom_jlc.csv"), "w", newline="", encoding="utf-8") as out:
        w = csv.writer(out)
        w.writerow(["Comment", "Designator", "Footprint", "Manufacturer Part", "JLCPCB Part #", "Quantity"])
        missing = []
        for row in csv.DictReader(f):
            fp = row["Footprint"].split(":")[-1]
            if fp.startswith(HAND_FITTED):
                continue                    # connectors, THT caps, fuse holder: fitted by hand
            part = jlc_parts.lookup(row["Value"], fp, row["MPN"])
            if part is None:
                missing.append(row["Value"] + " " + fp)
                continue
            w.writerow([row["Value"], row["Refs"], fp, part[0], part[1], row["Qty"]])
    os.remove(raw_bom)
    if missing:
        raise SystemExit(f"no JLC part for: {missing}")

    raw_pos = os.path.join(FAB, "pos_kicad.csv")
    cli("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "--smd-only",
        "--exclude-dnp", "--use-drill-file-origin", "-o", raw_pos, PCB)
    with open(raw_pos, newline="", encoding="utf-8") as f, \
            open(os.path.join(FAB, design.PROJECT + "_cpl_jlc.csv"), "w", newline="", encoding="utf-8") as out:
        w = csv.writer(out)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for row in csv.DictReader(f):
            if row["Ref"].startswith(("H", "TP")):     # mounting holes, bare test pads
                continue
            pkg = row["Package"]
            if pkg.startswith(HAND_FITTED):
                continue
            off = next((JLC_ROTATION_OFFSET[k] for k in sorted(JLC_ROTATION_OFFSET, key=len, reverse=True)
                        if pkg.startswith(k)), 0)
            rot = float(row["Rot"])
            if row["Side"] != "top":
                rot = 180 - rot                 # JLC views the bottom mirrored on Y (as kicad-jlcpcb-tools)
            w.writerow([row["Ref"], row["PosX"] + "mm", row["PosY"] + "mm",
                        "Top" if row["Side"] == "top" else "Bottom", "%g" % ((rot + off) % 360)])
    os.remove(raw_pos)
    print("fab outputs in", FAB)


if __name__ == "__main__":
    main()
