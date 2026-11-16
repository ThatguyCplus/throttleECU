"""JLC part numbers for the Icarus BOM, read from jlcpcb.com/parts on 2026-11-06.

PART: (value, footprint prefix) -> (manufacturer part, JLCPCB number).
Stock and the parts that differ from design.py's part numbers are in docs/10_MANUFACTURING.md.
HAND_FIT_SMD: SMD parts JLC can't supply as drawn; they stay off the BOM and CPL and go on by hand.
"""

R0805 = "R_0805"
C0805 = "C_0805"

PART = {
    # Resistors, 1 % thick film, 0.1 % thin film where marked
    ("100", R0805): ("0805W8F1000T5E", "C17408"),
    ("470", R0805): ("0805W8F4700T5E", "C17710"),
    ("1k", R0805): ("0805W8F1001T5E", "C17513"),
    ("2.2k", R0805): ("0805W8F2201T5E", "C17520"),
    ("3k", R0805): ("0805W8F3001T5E", "C17661"),
    ("4.02k", R0805): ("0805W8F4021T5E", "C17663"),
    ("4.7k", R0805): ("0805W8F4701T5E", "C17673"),
    ("10k", R0805): ("0805W8F1002T5E", "C17414"),
    ("20k", R0805): ("0805W8F2002T5E", "C4328"),
    ("22k", R0805): ("0805W8F2202T5E", "C17560"),
    ("24.9k", R0805): ("0805W8F2492T5E", "C17571"),
    ("28k", R0805): ("0805W8F2802T5E", "C17600"),
    ("33k", R0805): ("0805W8F3302T5E", "C17633"),
    ("64.9k", R0805): ("0805W8F6492T5E", "C17788"),
    ("82k", R0805): ("0805W8F8202T5E", "C17840"),
    ("100k", R0805): ("0805W8F1003T5E", "C149504"),
    ("150k", R0805): ("0805W8F1503T5E", "C17470"),
    ("1M", R0805): ("0805W8F1004T5E", "C17514"),
    ("2M", R0805): ("0805W8F2004T5E", "C26112"),
    ("60.4", R0805): ("RC0805FR-0760R4L", "C273897"),
    ("1.1k 0.1%", R0805): ("PTFR0805B1K10P9", "C479090"),
    ("10k 0.1%", R0805): ("RT0805BRD0710KL", "C110775"),
    ("90.9k 0.1%", R0805): ("PTFR0805B90K9P9", "C2849380"),
    ("47", "R_1206"): ("1206W4F470JT5E", "C17969"),
    ("16", "R_1210"): ("1210W2F160JT5E", "C407209"),
    # Capacitors
    ("12pF", C0805): ("0805CG120J500NT", "C1792"),
    ("100pF", C0805): ("CL21C101JBANNNC", "C1790"),
    ("1nF", C0805): ("CL21B102KBCNNNC", "C46653"),
    ("4.7nF", C0805): ("0805B472K500NT", "C1744"),
    ("10nF", C0805): ("CL21B103KBANNNC", "C1710"),
    ("100nF", C0805): ("CC0805KRX7R9BB104", "C49678"),
    ("1uF", C0805): ("CL21B105KBFNNNE", "C28323"),
    ("2.2uF", C0805): ("CL21B225KAFNNNE", "C19110"),
    ("4.7uF", C0805): ("CL21A475KAQNNNE", "C1779"),
    ("10uF", C0805): ("CL21A106KAYNNNE", "C15850"),
    ("22uF 16V", "C_1206"): ("CL31A226KAHNNNE", "C12891"),
    ("10uF 50V", "C_1210"): ("CL32A106KBJNNNE", "C380537"),
    # Inductors and beads
    ("10uH", "L_Bourns_SRP7028A"): ("SRP7028A-100M", "C2687402"),
    ("6.8uH", "L_Bourns_SRP7028A"): ("SRP7028A-6R8M", "C1331994"),
    ("60R@100MHz", "L_0805"): ("BLM21PG600SN1D", "C18305"),
    # Fuses
    ("0.1A PTC", "Fuse_1206"): ("1206L010/60WR", "C2153714"),
    ("0.75A PTC", "Fuse_1210"): ("1210L075/24PR", "C207045"),
    # Diodes and LEDs
    ("1N4148WS-Q", "D_SOD-323"): ("1N4148WSQ-7-F", "C176908"),
    ("BAT54WS-Q", "D_SOD-323"): ("BAT54WSQ-7-F", "C171824"),
    ("BAS21", "SOT-23"): ("SBAS21LT1G", "C118472"),
    ("BZX84C18", "SOT-23"): ("BZX84C18LT1G", "C82474"),
    ("LED red", "LED_0805"): ("KT-0805R", "C2295"),
    ("LED yellow", "LED_0805"): ("KT-0805Y", "C2296"),
    ("LED blue", "LED_0805"): ("KT-0805B", "C2293"),
    ("LED green", "LED_0805"): ("KT-0805G", "C2297"),
    # Transistors and clock
    ("BSS138", "SOT-23"): ("BSS138BK,215", "C282529"),
    ("DMG2305UXQ", "SOT-23"): ("DMG2305UXQ-7", "C508197"),
    ("16MHz", "Crystal_SMD_3225"): ("X1E0000210375", "C89379"),
    # Named by part number in design.py
    ("LMR38020-Q1", "DDA0008E"): ("LMR38020FSQDDARQ1", "C20345530"),
    ("MCP73833", "MSOP-10"): ("MCP73833T-AMI/UN", "C627668"),
    ("SMBJ24A-Q", "D_SMB"): ("SMBJ24A-Q", "C3715014"),
    ("5.0SMDJ24CA", "D_SMC"): ("5.0SMDJ24CA", "C284072"),
    ("SMF5.0A", "D_SOD-123F"): ("SMF5.0A", "C151296"),
    ("TMS570LS0432-Q1", "LQFP-100"): ("TMS5700432BPZQQ1", "C1337398"),
    ("TPS1H100-Q1", "PWP0014F"): ("TPS1H100BQPWPRQ1", "C475505"),
    ("F280049CPZQR", "PZ0100A"): ("F280049CPZQR", "C1880111"),
    ("SQJ486EP-T1_GE3", "PowerPAK"): ("SQJ486EP-T1_GE3", "C727780"),
    ("G6K-2F-Y 12VDC", "Relay_DPDT"): ("G6K-2F-Y DC12", "C397194"),
    ("TCAN3404-Q1", "SOIC8"): ("TCAN3404DRQ1", "C34021147"),
    ("ESD2CAN24-Q1", "SOT-23"): ("ESD2CAN24DBZRQ1", "C5736151"),
    ("SN74LVC1G08-Q1", "SOT-23-5"): ("SN74LVC1G08QDBVRQ1", "C840098"),
    ("LM74700-Q1", "SOT-23-6"): ("LM74700QDBVRQ1", "C2941042"),
    ("SN74LVC1G11-Q1", "SOT-23-6"): ("SN74LVC1G11DBVR", "C22046"),
    ("TPS3702CX12-Q1", "SOT-23-6"): ("TPS3702CX12QDDCRQ1", "C702150"),
    ("TPS3702CX50", "SOT-23-6"): ("TPS3702CX50QDDCRQ1", "C2877178"),
    ("TS5A3159-Q1", "SOT-23-6"): ("TS5A3159QDBVRQ1", "C2651905"),
    ("LM66100-Q1", "SOT-363"): ("LM66100QDCKRQ1", "C5219211"),
    ("SN74LVC1G123", "SSOP-8"): ("SN74LVC1G123DCTR", "C123302"),
    ("LM2901AV-Q1", "TSSOP-14"): ("LM2901AVQPWRQ1", "C133810"),
    ("TLV9064-Q1", "TSSOP-14"): ("TLV9064QPWRQ1", "C2866123"),
    ("TPS61032", "HTSSOP-16"): ("TPS61032PWPR", "C88716"),
    ("TPS3850G33-Q1", "VSON-10"): ("TPS3850G33QDRCRQ1", "C2067041"),
    ("SN74LVC1G74-Q1", "VSSOP-8"): ("SN74LVC1G74DCUR", "C70285"),
    ("TLV73312P-Q1", "SOT-23-5"): ("TLV73312PQDBVRQ1", "C2867797"),
    ("TPS7B8233-Q1", "HVSSOP-8"): ("TPS7B8233QDGNRQ1", "C5220182"),
    ("1.1A PTC 33V", "Fuse_1812"): ("1812L110/33V", "C49318446"),
    ("1.1A PTC 16V", "Fuse_1812"): ("1812L110/16DR", "C142746"),
}

# Footprints fitted by hand on top of export_fab.HAND_FITTED: the SiT2024B 10 MHz has no orderable JLC code
HAND_FIT_SMD = ("SOT_SiT",)


def lookup(value, footprint, mpn=""):
    """(manufacturer part, JLC number) for a BOM row, or None. The 1812 PTCs share a value, so mpn tells them apart."""
    if value == "1.1A PTC":
        value = "1.1A PTC 16V" if "/16" in mpn else "1.1A PTC 33V"
    for (v, fp), part in PART.items():
        if v == value and footprint.startswith(fp):
            return part
    return None
