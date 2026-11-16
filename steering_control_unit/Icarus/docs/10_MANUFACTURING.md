# 10: Manufacturing at JLCPCB (rev 0.9)

Stock and prices were read from jlcpcb.com on 2026-11-05 and change daily. Nothing has been uploaded or ordered.

## Files

All in `hardware/fab/`, made by `gen/export_fab.py`.

| File | What it is |
|---|---|
| `icarus_gerbers.zip` | 4-layer Gerbers, drill files, drill maps, job file |
| `icarus_bom_jlc.csv` | 91 lines, 592 placements, each with a JLC part number |
| `icarus_cpl_jlc.csv` | 592 placements: 375 top, 217 bottom. Matches the BOM one to one |

**Order settings:** 4 layers, 100 x 100 mm, 1.6 mm, double-sided assembly (Standard PCBA), edge rails and fiducials added by JLC. The board has no fiducials of its own. **Choose 1 oz inner copper** (see Trace sizing). JLC lists it for 4-layer boards; its price was not checked.

## Checks

| Check | Result |
|---|---|
| DRC | 0 errors, 0 unconnected, 0 parity issues (`gen/route/drc.rpt`) |
| DRC warnings | 199 `lib_footprint_mismatch`: the silk of those footprints was cut clear of holes and pads, on purpose. About 13 silk overlaps (cosmetic, 2 are J4 lines clipped by the edge). 1 dangling via, the pin 18 access point, on purpose |
| ERC | 2 warnings, both the unconnected PGA1I spare (`docs/09`) |
| DFM (`gen/dfm_check.py`) | Tracks 0.15 mm and up, vias 0.5/0.25 mm, closest holes 0.40 mm, no part other than J4 over the edge |
| Vias in pads | None in small pads. Exposed-pad thermal vias on U3, U6, U12, U16 and U33 are intended |

## JLC DFM report on rev 0.8 (2026-11-05)

The report is one image with counts capped at 100, one sample per check and no coordinates. Each row below was traced on the board where the sample allows it.

| JLC check | JLC count | What it was | Rev 0.9 |
|---|---|---|---|
| Pin without pad, pin edges, lead overlap | 100+, 8, 6, 6, 18, 63 | **A real export error.** The CPL used KiCad's angles: most IC packages were 90 or 180 degrees off JLC's library zero, and back-side parts weren't mirrored | `export_fab.py` mirrors the bottom side and applies per-package offsets. **Not proven until the report is re-run** |
| Lead to hole | 68 | Part of the same rotation error, plus the real via in U10.73's pad | Rotation fixed, via moved |
| Via to pad | 12 | 8 small-pad GND vias (a real wicking risk), the rest exposed-pad thermal vias | Small-pad vias moved. Expect the thermal vias to stay flagged |
| Pad spacing 0.03 mm | 2 | Same-net via beside its own pad. Different nets are at least 0.15 mm apart (DRC) | Not a short. May stay flagged |
| Mask opening exposing trace 0.03 mm | 5 | Same-net track beside its own pad, as far as the one sample shows | May stay flagged |
| Silk to hole, silk to pad | 100+, 100+ | Silk lines across vias and close to pads. Cosmetic: JLC clips them | Lines cut 0.16 mm clear. **194 reference labels still cross a via hole** and will stay flagged |
| Silk line width 0.12 mm | 100+ | Library silk | All 0.15 mm |
| Annular ring 0.12 mm, trace spacing 0.15 mm, mask bridge 0.15 mm | Warnings | Within JLC's limits as read for this doc | Unchanged |
| Unconnected via | 1 | Pin 18 access point | Intended |
| Missing PTH, sharp corner, THT to SMD, multi-segment mask | Warnings | Samples only, not traced | Unchanged |

**Next check:** upload the new Gerbers, BOM and CPL to JLCDFM again. The pin and lead counts should drop sharply. If some package still shows pins off its pads, its offset in `JLC_ROTATION_OFFSET` is wrong.

## Trace sizing

IPC-2221, 20 C rise. Outer 1 oz (1.4 mil finished). Inner 0.6 mil at JLC's default 0.5 oz, 1.2 mil at 1 oz. `gen/widen_power.py` widened 758 segments as far as clearance allowed; `gen/widen_power.py report` prints this table for every net. Currents are estimates from the part list, not measurements.

| Path | Needs | Narrowest on the path | Carries |
|---|---|---|---|
| VBAT_IN, J4 to fuse | 1.1 A, 3 A to the fuse | In2 1.8 mm plus 2.4 mm B.Cu copper | Over 3 A |
| VBAT_F, fuse to PTC | 1.1 A, 3 A to the fuse | 0.6 mm outer, 3 vias in parallel | 2.3 A; about 40 C rise at 3 A |
| VBAT_FP, PTC to ideal diode | 1.1 A, 2.2 A at PTC trip | 0.6 mm outer | 2.3 A |
| **VBAT_P trunk to the two chains** | **about 0.35 A each, 0.75 A at PTC hold** | **0.3 mm on In2, tens of mm** | **0.37 A at 0.5 oz, 0.61 A at 1 oz** |
| VBAT_A, VBAT_B | 0.5 A, 1.5 A at PTC trip | 0.3 mm outer, short | 1.4 A |
| +5V0 rails | 0.6 to 0.8 A | 0.3 mm outer; 0.3 mm on In2 for a short hop | 1.4 A outer; 0.37 / 0.61 A inner |
| VLI, pack to boost | 1.1 A at PTC hold | 0.3 mm outer for about 3 mm at U33 | 1.4 A |
| **VBK5, boost to both rails** | **0.5 A during a dip** | **0.3 mm on In2 for 6 mm** | **0.37 A at 0.5 oz, 0.61 A at 1 oz** |
| +3V3, VDD12, VCC1V2 | 0.3 A or less | 0.2 mm; inner 0.28 / 0.46 A | Enough at 1 oz; marginal for +3V3 at 0.5 oz |

**Why 1 oz inner:** the two bold rows have no room to widen on 4 layers. At JLC's default 0.5 oz they run at or over the 20 C line. A shorted load draws up to the PTC trip current on those traces until it opens, which takes seconds and runs them far hotter than 20 C rise either way. IPC-2221's inner-layer curve is known to be conservative, but nothing here has been measured.

## Battery connector

J5 moved from the back of the board, facing J4's solder pins 18 mm in from the edge, where a plug could not be fitted. It is now on the **bottom edge, back side, opening outward**, with F3 and Q901 beside it.

**The pack must be a 3-wire 1S LiPo:** J5 pin 1 = +, pin 2 = -, pin 3 = 10k NTC on the cell, with its own PCM, on a JST-PH 3-way plug. Pin order on bought packs varies, so check it against the silk. With nothing on pin 3 the charger stays off (MCP73833 thermistor input, from memory; check DS20005049), and the backup still works from whatever charge the cell has.

## Connector

**J4 is a TE AMPSEAL 1-776087-1, 23-way, sealed, automotive** (JLC C590311, 32 in stock, $8.44). It mates with plug 770680-1, which is not in the BOM.

- It overhangs the left edge by about 22 mm. The board outline stays 100 x 100 mm.
- **It is hand-soldered after delivery**, so the overhang does not affect JLC's panel, rails, assembly or price. JLC never handles the fitted part.
- I found no published JLC rule on overhanging parts. This approach avoids needing one.
- The other docs and the schematic notes call this connector J1. On the board it is J4.

## Hand-fitted parts

Not in the JLC assembly order, about 111 solder joints: J4, F1 blade fuse holder and a **3 A** mini blade fuse, C1, JST PH 3-way battery connector (S3B-PH-SM4-TB), SMD pin headers (spare, debug, link), solder jumper, and the **SiT2024B 10 MHz oscillator**, which has no orderable JLC code and has to be bought elsewhere.

## Stock problems

Quantities are for 5 boards, with no spares. **An order cannot complete until these parts are in JLC stock.** Decision (2026-11-05): pre-order these exact parts. Stock was read for rev 0.8, so check it again before ordering. Rev 0.9 adds DMG2305UXQ-7 (below) and one more BAT54WSQ-7-F per board; their stock was not read.

| Part | JLC | Stock | Need |
|---|---|---|---|
| LMR38020FSQDDARQ1 | C20345530 | **0** | 10 |
| TCAN3404DRQ1 | C34021147 | **0** | 10 |
| TPS3850G33QDRCRQ1 | C2067041 | **0** | 10 |
| TPS7B8233QDRVRQ1 | C2869742 | **0** | 10 |
| TPS61092RSAR | C2878944 | **0** | 5 |
| SRP7028A-6R8M | C1331994 | **0** | 5 |
| TPS3702CX50QDDCRQ1 | C2877178 | **2** | 15 |
| BAS21WQ-7-F | C5248572 | **5** | 10 |
| DMG2305UXQ-7 (new, rev 0.9) | C508197 (LCSC page; JLC stock not read) | ? | 5 |

Enough for 5 boards, with little spare: F280049CPZQR C1880111 (8), TMS5700432BPZQQ1 C1337398 (6), TPS3702CX12 C702150 (9).

## Swaps made for JLC stock

| Was | Now | Note |
|---|---|---|
| BSS138Q-7-F | BSS138BK,215 C282529 | Only 5 of the old part. AEC-Q101 rating from memory |
| SN74LVC1G11-Q1, SN74LVC1G74-Q1 | SN74LVC1G11DBVR C22046, SN74LVC1G74DCUR C70285 | Commercial grade, no -Q1 at JLC (docs/06 F24) |
| BLM18AG600SN1D | BLM18PG600SN1D C85834 | Old part not listed |
| 16 MHz crystal | X1E0000210375 C89379 | 9 pF, -40..+85 °C, not AEC |

## Cost estimate

For 5 boards, all assembled, from JLC's fee page (updated 2026-10-22). **JLC's real quote comes after upload.**

| Item | USD |
|---|---|
| PCB (quote page, default options) | 8 |
| Setup, double-sided | 51 |
| Stencil | 16 |
| Fixtures, 2 | 16 |
| Stencil and fixture storage | 10 |
| Feeder loading, 90 lines at $1.53 | 138 |
| SMT, 1,783 joints per board at $0.0016 | 14 |
| X-ray, 21 leadless parts per board, 105 total at $0.49 | 51 |
| Placement check and packing | 1 |
| **Fees subtotal** | **about 305** |
| Parts, about $100-150 per board (estimate) | 500-750 |
| **Total before shipping and tax** | **about 800-1,050** |

The parts figure uses known prices for the main ICs and a rough allowance for the rest. Not included: edge rails, a "pre-reflow soldering" fee of $0.016 per joint if it applies to this order (up to about $140 for 5), via filling, pre-order fees, the hand-fitted parts, and the mating harness.

## Placement check

Rotation is now converted for JLC (`JLC_ROTATION_OFFSET` in `export_fab.py`): bottom-side angles are mirrored (`180 - rot`, as kicad-jlcpcb-tools does), then a per-package offset from JLCKicadTools' table is added. WSON, VSON and the custom footprints aren't in that table: they get 270 because their pin 1 sits where the table's IC packages do. PowerPAK gets 0. **None of this is proven until JLC's preview shows it: check every IC before paying.** Pin 1 below is in mm from the board's top-left corner.

| Ref | Package | Side | Rot | Part | Pin 1 x, y |
|---|---|---|---|---|---|
| D813 | USON-10_2.5x1.0mm_P0.5mm | B | 0 | TPD4E05U06QDQARQ1 | 77.43, 7.83 |
| D814 | USON-10_2.5x1.0mm_P0.5mm | B | 270 | TPD4E05U06QDQARQ1 | 70.78, 12.12 |
| D815 | USON-10_2.5x1.0mm_P0.5mm | B | 90 | TPD4E05U06QDQARQ1 | 82.28, 15.41 |
| D816 | USON-10_2.5x1.0mm_P0.5mm | B | 180 | TPD4E05U06QDQARQ1 | 76.78, 27.18 |
| D817 | USON-10_2.5x1.0mm_P0.5mm | B | 180 | TPD4E05U06QDQARQ1 | 80.18, 27.22 |
| D818 | USON-10_2.5x1.0mm_P0.5mm | B | 270 | TPD4E05U06QDQARQ1 | 69.54, 63.8 |
| D819 | USON-10_2.5x1.0mm_P0.5mm | B | 180 | TPD4E05U06QDQARQ1 | 72.58, 71.14 |
| D820 | USON-10_2.5x1.0mm_P0.5mm | B | 90 | TPD4E05U06QDQARQ1 | 86.35, 62.05 |
| D821 | USON-10_2.5x1.0mm_P0.5mm | B | 90 | TPD4E05U06QDQARQ1 | 86.41, 67.89 |
| K1 | Relay_DPDT_Omron_G6K-2F-Y | T | 270 | G6K-2F-Y DC12 | 31.09, 38.61 |
| K2 | Relay_DPDT_Omron_G6K-2F-Y | T | 0 | G6K-2F-Y DC12 | 19.5, 46.52 |
| Q1 | PowerPAK_SO-8L_3_VIS | T | 180 | SQJ486EP-T1_GE3 | 23.41, 12.15 |
| U1 | DDA0008E-IPC_A | T | 270 | LMR38020FSQDDARQ1 | 57.18, 45.33 |
| U2 | SOT-363_SC-70-6 | T | 180 | LM66100QDCKRQ1 | 62.51, 57.53 |
| U3 | WSON-6-1EP_2x2mm_P0.65mm_EP1x1.6mm | T | 90 | TPS7B8233QDRVRQ1 | 60.94, 60.53 |
| U4 | SOT-23-6 | T | 270 | TPS3702CX50QDDCRQ1 | 52.16, 56.14 |
| U5 | DDA0008E-IPC_A | T | 270 | LMR38020FSQDDARQ1 | 55.88, 70.25 |
| U6 | WSON-6-1EP_2x2mm_P0.65mm_EP1x1.6mm | T | 270 | TPS7B8233QDRVRQ1 | 61.21, 82.7 |
| U7 | SOT-23-6 | T | 270 | TPS3702CX50QDDCRQ1 | 51.69, 81.3 |
| U8 | WSON-6-1EP_2x2mm_P0.65mm_EP1x1.6mm | T | 0 | TLV73312PQDRVRQ1 | 48.79, 90.6 |
| U9 | SOT-23-6 | T | 180 | TPS3702CX12QDDCRQ1 | 53.94, 89.6 |
| U10 | PZ0100A_M | B | 0 | F280049CPZQR | 57.41, 23.51 |
| U12 | VSON-10-1EP_3x3mm_P0.5mm_EP1.65x2. | B | 270 | TPS3850G33QDRCRQ1 | 47.88, 35.15 |
| U13 | SOT-23-6 | B | 0 | SN74LVC1G11DBVR | 40.94, 38.93 |
| U14 | SOIC8_D_TEX-M | B | 0 | TCAN3404DRQ1 | 84.82, 47.9 |
| U15 | LQFP-100_14x14mm_P0.5mm | B | 90 | TMS5700432BPZQQ1 | 45.94, 75.76 |
| U16 | VSON-10-1EP_3x3mm_P0.5mm_EP1.65x2. | B | 270 | TPS3850G33QDRCRQ1 | 50.19, 86.5 |
| U17 | SOT-23-6 | B | 0 | SN74LVC1G11DBVR | 43.24, 90.27 |
| U18 | SOIC8_D_TEX-M | B | 0 | TCAN3404DRQ1 | 81.8, 84.24 |
| U19 | TSSOP-14_4.4x5mm_P0.65mm | T | 270 | TLV9064QPWRQ1 | 50.78, 16.01 |
| U20 | TSSOP-14_4.4x5mm_P0.65mm | T | 270 | TLV9064QPWRQ1 | 58.06, 7.14 |
| U21 | SOT-23-6 | T | 0 | TS5A3159QDBVRQ1 | 51.66, 11.14 |
| U22 | TSSOP-14_4.4x5mm_P0.65mm | T | 0 | TLV9064QPWRQ1 | 66.48, 23.29 |
| U23 | TSSOP-14_4.4x5mm_P0.65mm | T | 270 | TLV9064QPWRQ1 | 81.54, 54.79 |
| U24 | TSSOP-14_4.4x5mm_P0.65mm | T | 270 | TLV9064QPWRQ1 | 81.53, 81.51 |
| U25 | TSSOP-14_4.4x5mm_P0.65mm | T | 270 | TLV9064QPWRQ1 | 80.97, 28.27 |
| U26 | TSSOP-14_4.4x5mm_P0.65mm | T | 0 | TLV1704AQPWRQ1 | 86.72, 20.53 |
| U27 | TSSOP-14_4.4x5mm_P0.65mm | T | 180 | TLV1704AQPWRQ1 | 82.22, 15.03 |
| U28 | SSOP-8_2.95x2.8mm_P0.65mm | T | 270 | SN74LVC1G123DCTR | 83.03, 44.24 |
| U29 | VSSOP-8_2.3x2mm_P0.5mm | T | 270 | SN74LVC1G74DCUR | 80.72, 70.66 |
| U30 | SOT-23-5 | T | 90 | SN74LVC1G08QDBVRQ1 | 81.8, 74.89 |
| U31 | PWP0014F_M | B | 270 | TPS1H100BQPWPRQ1 | 30.34, 18.53 |
| U32 | PWP0014F_M | B | 270 | TPS1H100BQPWPRQ1 | 30.34, 31.88 |
| U33 | DFN-10-1EP_3x3mm_P0.5mm_EP1.58x2.3 | B | 270 | MCP73833T-AMI/MF | 23.91, 70.44 |
| U34 | Texas_RSA_VQFN-16-1EP_4x4mm_P0.65m | B | 270 | TPS61092RSAR | 31.09, 61.63 |
| U35 | SOT-23-6 | B | 270 | TPS3702CX50QDDCRQ1 | 23.31, 82.37 |
| U36 | SOT-363_SC-70-6 | B | 270 | LM66100QDCKRQ1 | 33.38, 71.69 |
| U37 | SOT-363_SC-70-6 | B | 90 | LM66100QDCKRQ1 | 29.28, 71.19 |
| U801 | SOT-23-6 | T | 270 | LM74700QDBVRQ1 | 20.58, 7.45 |

## 3D models

JLC's preview uses its own library, so none of this affects the order.

- **Named in the footprint but missing locally:** J4 AMPSEAL, the 1812 PTC fuses, SRP7028A, DFN-10 and JST PH. Downloading them needs permission, so J4's shroud does not appear in renders.
- **No model at all:** the custom footprints (DDA0008E, PowerPAK SO-8L, SiT1630, SOIC8_D, PWP0014F, PZ0100A), test pads, mounting holes and the solder jumper.

## Not verified

- Nothing has been built, powered or tested. The firmware doesn't exist.
- Rotations (above), JLC's DFM on rev 0.9, and the final quote.
- Current figures are IPC-2221 estimates; no trace has been measured. Whether JLC's 1 oz inner stack costs more was not checked.
- The JLC SMT check may have matched models by its own guess, so some flagged pins may not be real.
- AEC-Q101 for BSS138BK, SQJ486EP Ciss against the LM74700 rule (VCAP at least 10 x Ciss; 100 nF is at the datasheet minimum), and the F280049C FLT1/FLT2 and X2 pin handling come from memory or partial data (`docs/06`, `docs/09`).
- Failure rates in the FMEDA are placeholders.
- Signal integrity and EMC with the extra In1 routing (`docs/06` F25). Nothing has been simulated or measured.
