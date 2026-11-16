"""DigiKey order list for one Icarus board, from design.py plus a live stock check.

    python digikey_list.py check            query DigiKey for every part (and the alternatives) -> digikey_stock.json
    python digikey_list.py write            write ../../../digikey_lists/icarus_rev<REV>.csv from that cache

"check" runs through the local DigiKey MCP tool (~/tools/digikey_mcp, with its own venv and .env). If that
venv's Python isn't the one running, the script re-launches itself under it. The cache is keyed by
manufacturer part number and keeps stock, status, price and the DigiKey part number of the cut-tape option.

Rules when writing:
  1. the design part is used when DigiKey has it in stock;
  2. otherwise the alternative in SUB, when in stock, with a note saying what it replaces and why it's equivalent;
  3. TI parts on backorder (TI_DIRECT) stay as designed, with a note to buy from TI.com or Mouser;
  4. anything else keeps the design part and a "0 at DigiKey, no substitute chosen" note for a human to settle.
Cheap passives are ordered with 20 % spare (10 minimum); everything else exactly per board.
"""
import collections
import csv
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import design  # noqa: E402
import jlc_parts  # noqa: E402

CACHE = os.path.join(HERE, "digikey_stock.json")
OUT_DIR = os.path.normpath(os.path.join(HERE, "..", "..", "..", "digikey_lists"))
DK_TOOL = os.path.expanduser("~/tools/digikey_mcp")

# ---- design value -> manufacturer part number ------------------------------------------------------
RV = {"100k": "100K", "64.9k": "64K9", "24.9k": "24K9", "10k": "10K", "1k": "1K", "100": "100R", "2.2k": "2K2",
      "470": "470R", "1M": "1M", "20k": "20K", "2M": "2M", "82k": "82K", "28k": "28K", "3k": "3K", "4.02k": "4K02",
      "150k": "150K", "22k": "22K", "60.4": "60R4", "4.7k": "4K7", "33k": "33K"}
CAP = {"100nF": "CL21B104KBCNNNC", "2.2uF": "CL21B225KAFNNNE", "10uF": "CL21A106KAYNNNE", "1uF": "CL21B105KBFNNNE",
       "10nF": "CL21B103KBANNNC", "12pF": "CL21C120JBANNNC", "100pF": "CL21C101JBANNNC", "1nF": "CL21B102KBANNNC",
       "4.7nF": "CL21B472KBANNNC", "4.7uF": "CL21A475KAQNNNE", "10uF 50V": "CL32A106KBJNNNE",
       "22uF 16V": "CL31A226KAHNNNE"}
LED = {"LED green": "LTST-C170GKT", "LED red": "LTST-C170KRKT", "LED yellow": "LTST-C170KSKT",
       "LED blue": "LTST-C170TBKT"}
FIX = {   # design value or MPN -> [(MPN, note)], several lines where one part needs mates
    "3A mini blade": [("3568", "Keystone mini blade fuse holder"), ("0297003.WXNV", "3 A mini blade fuse (ATM)")],
    "470uF 50V": [("EEU-FR1H471B", "470uF 50V radial, check 10 mm / 5 mm pitch")],
    "SMDH1812B110TF/33": [("SMDH1812B110TF/33", "Design part (Yageo AEC-Q200 33 V)")],
    "0.75A PTC": [("1210L075/16PR", "0.75 A PTC 1210")],
    "BSS138": [("BSS138Q-7-F", "AEC-Q101 BSS138")],
    "SN74LVC1G11-Q1": [("SN74LVC1G11QDBVRQ1", "")],
    "SN74LVC1G74-Q1": [("SN74LVC1G74QDCURQ1", "")],
    "SiT2024B 10MHz": [("SIT2024BA-S2-33E-10.000000E", "10 MHz 3.3 V; check suffix against design")],
    "16MHz": [("X1E000021037500", "16 MHz 3225 crystal")],
    "0.1A PTC": [("1206L010/60WR", "0.1 A PTC 1206")],
    "BAS21": [("SBAS21LT1G", "")],
    "BZX84C18": [("BZX84C18LT1G", "")],
    "G6K-2F-Y 12VDC": [("G6K-2F-Y DC12", "")],
    "BAT54WS-Q": [("BAT54WSQ-7-F", "")], "1N4148WS-Q": [("1N4148WSQ-7-F", "")],
    "1.1A PTC#F3": [("1812L110/16DR", "1.1 A PTC 1812 16 V")],
    "16": [("RC1210FR-0716RL", "16 ohm 1210 dropper")], "47": [("RC1206FR-0747RL", "47 ohm 1206")],
    "10k 0.1%": [("RT0805BRD0710KL", "")], "90.9k 0.1%": [("PTFR0805B90K9P9", "")],
    "1.1k 0.1%": [("PTFR0805B1K10P9", "")],
    "AMPSEAL 23P": [("1-776087-1", "AMPSEAL 23-pin header"), ("770680-1", "mating plug housing (harness)"),
                    ("770854-3", "contacts for the plug, loose (need 23)")],
    "1S LiPo (JST PH)": [("S3B-PH-SM4-TB(LF)(SN)", "JST PH 3-pin SMD header"), ("PHR-3", "mating housing"),
                         ("SPH-002T-P0.5S", "contacts (need 3)")],
    "JTAG A": [("FTSH-105-01-L-DV-K", "1.27 mm 2x5 SMD header (keyed)")],
    "JTAG B (TI cTI-20)": [("FTSH-110-01-L-DV-K", "1.27 mm 2x10 SMD header (keyed)")],
    "UART A": [("PRPC003SAAN-RC", "2.54 mm 1x3 header")],
    "Spare CH-A": [("PRPC011DAAN-RC", "2.54 mm 2x11 header (optional, spare I/O)")],
    "CAN term": None,
}
# ---- alternatives when the design part is out of stock: design MPN -> (alternative MPN, why it's equivalent)
SUB = {
    "1210L075/16PR": ("1210L075/24PR", "0.75 A 24 V PTC 1210"),
    "SQJ486EP-T1_GE3": ("SQJ486EP-T1_BE3", "Same FET, BE3 packing suffix"),
    "EEU-FR1H471B": ("EEU-FC1H471L", "10 mm can, 5 mm pitch, AEC-Q200, 32 mm tall: lay it over if it's in the way"),
    "CL32A106KBJNNNE": ("CL32B106KBJNNNE", "10uF 50V 1210, X7R instead of X5R"),
    "CL31A226KAHNNNE": ("EMK316BJ226ML-T", "22uF 16V 1206 X5R, Taiyo Yuden"),
    "CL21A106KAYNNNE": ("TMK212BBJ106KD-T", "10uF 25V 0805 X5R, Taiyo Yuden"),
    "BSS138Q-7-F": ("BSS138BK,215", "Nexperia BSS138BK, AEC-Q101, same SOT-23 pinout"),
    "CL21B105KBFNNNE": ("C0805C105K5RACTU", "1uF 50V 0805 X7R, KEMET"),
    "TPS3702CX12QDDCRQ1": ("TPS3702CX12DDCR", "Same die, commercial grade: swap to the Q1 for a vehicle build"),
    "RC0805FR-07470RL": ("RMCF0805FT470R", "470 ohm 0805 1%, Stackpole"),
    "RC0805FR-07100RL": ("RMCF0805FT100R", "100 ohm 0805 1%, Stackpole"),
    "RC0805FR-0720KL": ("RMCF0805FT20K0", "20k 0805 1%, Stackpole"),
    "RC0805FR-0782KL": ("RMCF0805FT82K0", "82k 0805 1%, Stackpole"),
    "RC0805FR-074K02L": ("RMCF0805FT4K02", "4.02k 0805 1%, Stackpole"),
    "CL21C120JBANNNC": ("C0805C120J5GACTU", "12pF 50V 0805 C0G, KEMET"),
    "BAT54WSQ-7-F": ("BAT54WS-E3-18", "Vishay BAT54WS, SOD-323, not AEC-Q101"),
    "TLV9064QPWRQ1": ("TLV9064IPWR", "Same pinout, industrial grade (the Q1 is for the vehicle build)"),
    "TS5A3159QDBVRQ1": ("TS5A3159MDBVREP", "TI enhanced-product TS5A3159, same SOT-23-6 pinout"),
    "1N4148WSQ-7-F": ("1N4148WS-7-F", "Non-Q version, same SOD-323"),
    "DMG2305UXQ-7": ("DMG2305UX-13", "Same FET, non-Q, 13 packing suffix (the Q and the -7 are both 0)"),
    "CL21A475KAQNNNE": ("C2012X5R1E475K125AB", "4.7uF 25V 0805 X5R, TDK"),
    "SIT2024BA-S2-33E-10.000000E": ("SIT2024BM-S2-33E-10.000000",
                                    "10 MHz 3.3 V SOT-23-5 with enable; check the temperature-grade letter"),
    "X1E000021037500": ("ABM8AIG-16.000MHZ-8-2Z-T", "16 MHz 3225, AEC-Q200, 8 pF load: suits the 12 pF caps"),
    "SN74LVC1G11QDBVRQ1": ("SN74LVC1G11DBVR", "Commercial grade, same DBV pinout"),
    "SN74LVC1G74QDCURQ1": ("SN74LVC1G74DCUR", "Commercial grade, same DCU pinout"),
    "PTFR0805B90K9P9": ("RG2012P-9092-B-T5", "90.9k 0.1% 0805, Susumu"),
    "PTFR0805B1K10P9": ("RG2012P-112-B-T5", "1.1k 0.1% 0805, Susumu"),
    "S3B-PH-SM4-TB(LF)(SN)": ("S3B-PH-SM4-TB", "Same part, DigiKey's spelling"),
    "ESD2CAN24DBZRQ1": ("SZNUP2105LT1G", "onsemi CAN ESD, AEC-Q101, same SOT-23 pinout (lines on 1 and 2, common on 3)"),
}
TI_DIRECT = {"LM74700QDBVRQ1", "LMR38020FSQDDARQ1", "TPS7B8233QDGNRQ1", "TPS3850G33QDRCRQ1", "TCAN3404DRQ1",
             "TPS1H100BQPWPRQ1"}
CHEAP = ("RC", "RMCF", "CL", "CC", "C0805", "C2012", "LTST", "BSS", "BAT", "1N4", "SBAS", "BZX", "RT0805", "RG2012",
         "TMK", "EMK", "MFR", "CF14")
PACKS = {"770854-3": 25, "0297003.WXNV": 2, "SPH-002T-P0.5S": 1}     # order quantity when it isn't "per board"

# ---- bench rig for the EPS DAC injection tests (docs/14 section 5.3): one network per torque line ----
BENCH = [("MFR-25FBF52-10K", 2, "R1, R2", "10k series, DAC pin to EPS input, one per line (1/4 W 1 % metal film)"),
         ("MFR-25FBF52-4K02", 2, "R3, R4", "4.02k pull-up, EPS input to Vcc2 (B2, 5 V)"),
         ("RNF14FTD4K75", 2, "R5, R6", "4.75k pull-down, EPS input to T/S GND (B9); Stackpole 1/4 W 1 % (Yageo's 4K75 is out)"),
         ("MFR-25FBF52-1K", 1, "R7", "1k for the bench EPS lamp LED from 12 V to B13"),
         ("WP7113ID", 1, "D1", "5 mm red LED, bench EPS lamp (blinks the DTCs)")]


def rows_from_design():
    rows = collections.OrderedDict()

    def add(mpn, refs, qty, note=""):
        r = rows.setdefault(mpn, dict(refs=[], qty=0, note=note))
        r["refs"] += refs
        r["qty"] += qty

    groups = collections.OrderedDict()
    for p in design.PARTS:
        if p["ref"].startswith(("TP", "JP", "H")):
            continue
        key = p["value"] + ("#F3" if p["ref"] == "F3" else "")
        if p["value"] == "Spare CH-B":
            key = "Spare CH-A"
        groups.setdefault((key, p["fp"].split(":")[-1], p["mpn"]), []).append(p["ref"])
    for (v, fp, mpn), refs in groups.items():
        n = len(refs)
        if v in FIX or mpn in FIX:
            for m, note in (FIX.get(v) or FIX.get(mpn)) or []:
                add(m, refs, 23 if m == "770854-3" else 3 if m == "SPH-002T-P0.5S" else n, note)
        elif fp.startswith("R_") and v in RV:
            add(f"RC0805FR-07{RV[v]}L", refs, n)
        elif fp.startswith("C_") and v in CAP:
            add(CAP[v], refs, n)
        elif v in LED:
            add(LED[v], refs, n)
        elif mpn:
            add(mpn.split(" ")[0] if "(" in mpn else mpn, refs, n)
        else:
            part = jlc_parts.lookup(v, fp, mpn)
            add(part[0] if part else "??" + v, refs, n, "jlc map")
    return rows


# ---- stock check through the local DigiKey tool ---------------------------------------------------------
def look(search, mpn):
    norm = lambda s: "".join(c for c in s.upper() if c.isalnum())
    try:
        r = search(mpn, limit=10)
    except Exception as e:                                   # noqa: BLE001  (the tool raises plain exceptions)
        return dict(mpn=mpn, error=str(e)[:80])
    cands = (r.get("ExactMatches") or []) + (r.get("Products") or [])
    hit = next((p for p in cands if norm(p.get("ManufacturerProductNumber", "")) == norm(mpn)), None)
    if not hit:
        return dict(mpn=mpn, found=False, alts=[p.get("ManufacturerProductNumber") for p in cands[:3]])
    vars_ = hit.get("ProductVariations") or []
    stock = hit.get("QuantityAvailable") or sum((v.get("QuantityAvailableforPackageType") or 0) for v in vars_)
    cut = next((v for v in vars_ if "Cut" in str((v.get("PackageType") or {}).get("Name", ""))),
               vars_[0] if vars_ else {})
    return dict(mpn=mpn, found=True, mfr=(hit.get("Manufacturer") or {}).get("Name"), stock=stock,
                status=(hit.get("ProductStatus") or {}).get("Status"), price=hit.get("UnitPrice"),
                dk=cut.get("DigiKeyProductNumber"), moq=cut.get("MinimumOrderQuantity"),
                lead=hit.get("ManufacturerLeadWeeks"), desc=(hit.get("Description") or {}).get("ProductDescription"))


def check():
    try:
        import fastmcp  # noqa: F401
    except ImportError:
        venv = os.path.join(DK_TOOL, ".venv", "Scripts", "python.exe")
        if not os.path.exists(venv):
            sys.exit(f"DigiKey tool not found at {DK_TOOL}")
        sys.exit(subprocess.call([venv, os.path.abspath(__file__), "check"]))
    import logging
    sys.path.insert(0, DK_TOOL)
    logging.disable(logging.INFO)
    import digikey_mcp_server as m
    search = getattr(m.keyword_search, "fn", m.keyword_search)
    mpns = list(rows_from_design()) + [alt for alt, _ in SUB.values()] + [b[0] for b in BENCH]
    out = {}
    for mpn in dict.fromkeys(mpns):
        out[mpn] = look(search, mpn)
        o = out[mpn]
        print(f'{o.get("stock", "-"):>8}  {o.get("status") or "NOT FOUND":<12} {mpn}')
    json.dump(out, open(CACHE, "w"), indent=1)
    print(f"{len(out)} parts -> {CACHE}")


# ---- write the lists --------------------------------------------------------------------------------------
def choose(mpn, stock):
    """-> (mpn to order, DigiKey number, note prefix)"""
    o = stock.get(mpn, {})
    if o.get("found") and o.get("stock"):
        return mpn, o.get("dk", ""), ""
    if mpn in SUB:
        alt, why = SUB[mpn]
        a = stock.get(alt, {})
        if a.get("found") and a.get("stock"):
            was = "0 at DigiKey" if o.get("found") else "not at DigiKey"
            return alt, a.get("dk", ""), f"Replaces {mpn} ({was}). {why}"
    if mpn in TI_DIRECT:
        return mpn, o.get("dk", ""), "0 at DigiKey (backorder, ~26 wk): buy from TI.com or Mouser instead."
    return mpn, o.get("dk", ""), "0 at DigiKey, no substitute chosen: settle before ordering."


def write():
    stock = json.load(open(CACHE)) if os.path.exists(CACHE) else {}
    if not stock:
        print("no digikey_stock.json: run 'check' first; writing the list without DigiKey numbers")
    rows = rows_from_design()
    out = []
    for mpn, r in rows.items():
        n = r["qty"]
        order_mpn, dk, prefix = choose(mpn, stock)
        note = prefix or r["note"]          # a substitute's note replaces the design part's note
        cheap = order_mpn.startswith(CHEAP)
        q = PACKS.get(order_mpn, max(10, math.ceil(n * 1.2)) if cheap else n)
        out.append([dk, order_mpn, q, n, " ".join(r["refs"])[:120], note])
    os.makedirs(OUT_DIR, exist_ok=True)
    name = f"icarus_rev{design.REV.replace('.', '')}.csv"
    with open(os.path.join(OUT_DIR, name), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Digi-Key Part Number", "Manufacturer Part Number", "Quantity", "Qty per board",
                    "Customer Reference", "Note"])
        w.writerows(out)
    bench = []
    for mpn, n, refs, note in BENCH:
        o = stock.get(mpn, {})
        bench.append([o.get("dk", ""), mpn, max(10, n) if mpn.startswith(CHEAP) else n, n, refs,
                      note + ("" if o.get("stock") else " (check stock)")])
    with open(os.path.join(OUT_DIR, "eps_bench_dac_rig.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Digi-Key Part Number", "Manufacturer Part Number", "Quantity", "Qty needed",
                    "Customer Reference", "Note"])
        w.writerows(bench)
    print(f"{len(out)} Icarus lines -> {name}; {len(bench)} bench-rig lines -> eps_bench_dac_rig.csv")
    for x in out:
        if not x[0] or "0 at DigiKey" in x[5]:
            print("  ", x[1], "|", x[5][:100])


if __name__ == "__main__":
    {"check": check, "write": write}.get(sys.argv[1] if len(sys.argv) > 1 else "", lambda: sys.exit(__doc__))()
