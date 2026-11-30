# 98: Which EPS unit is on the bench, which is in the car, and where connector-B halves come from

Research, 2026-11-20 (research loop; queue empty). Two practical gaps: (1) the repo **doesn't record the part number** of the bench EPS unit, so there's no way to say the bench assist curve (docs/14) applies to the car's unit (docs/77 G2); (2) docs/33 and 68 call for a **plug-in Y-harness from genuine connector-B halves**, but no doc names where those halves come from. **Item 1 bears on carrying the bench Δmax to the car: user's review.** No design value changed. Partly a negative result: the connector part numbers weren't found in public sources.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| N1 | Honda parts catalogues (hondapartsconnection, oempartsonline) | The 2000–06 Insight EPS unit is listed as **39980-S3Y-003** ("EPS unit", "power steering control module") for all years 2000–2006 |
| N2 | Megazip parts diagrams (ZE1, frame codes S3YZ2 and S3YV2, "control unit, cabin, RH") | The same 39980-S3Y-003 appears across trims in the cabin, right-hand control-unit diagram, consistent with connector B being behind the right kick panel (docs/68 P1) |
| N3 | eBay listings (remanufactured 2000–06 Insight EPS units) | Remanufactured units are sold with the note **"part number must match"**: spares exist for a second bench unit |
| N4 | Honda parts listings for later Insights (39980-TM8-A01/A21) | The 2nd-gen Insight uses a different EPS; don't mix data from those |
| N5 | docs/33 W4 (I-CAR; Honda workshop pages) | Honda dealers sell **terminal repair kits** (terminals, seals) per connector family, ordered by showing the connector |
| N6 | (gap) | No public source gave the **housing part numbers** of the 14P green connector B (searches for Sumitomo HW/6098 numbers returned only other makes' connectors) |

## 2. What to do

**Record the identity of both units (needed before any bench number goes to the car):**
- Read and photograph the labels of the **bench** EPS unit and the **car's** unit: Honda part number (39980-S3Y-xxx), any supplier number and date code. Store them in `data_capture/EPS_PINOUT.md` and with every bench session's metadata (docs/65).
- If the numbers match, the bench assist curve is a reasonable starting point; if they don't, or a later revision appears, treat the car as unknown until the V0 log characterises it (docs/77 §3 item 2). **That's the condition for carrying the bench Δmax to the car: user's review.**

**Connector-B halves for the Y-harness (docs/33, 68):**
- The Y needs a **harness-side plug** (mates with the EPS unit) and an **ECU-side header shape** (mates with the car's harness plug).
- Sources, in order of preference: (a) a **salvage pigtail** of connector B cut from a scrapped Insight dash harness, with a generous wire length; (b) the **connector from a junk or spare EPS unit** for the other half (a reman or salvage 39980-S3Y-003 also gives a second bench unit, N3); (c) a Honda dealer: show them connector B and ask for the housing and terminal kit (N5). Record the part numbers found on the housings once in hand, so the gap in N6 closes.
- Whatever the source: genuine housings and terminals only, crimped, no splices in the sensor-side run, as docs/68 §3 and docs/75 §3 require.

## Sources

- Honda parts: [39980-S3Y-003 (hondapartsconnection)](https://www.hondapartsconnection.com/oem-parts/honda-2000-2006-honda-insight-eps-unit-39980s3y003), [39980-S3Y-003 (oempartsonline)](https://honda.oempartsonline.com/oem-parts/honda-control-module-39980s3y003); Megazip diagrams: [S3YZ2](https://www.megazip.net/zapchasti-dlya-avtomobilej/honda/insight-8557/ze1-17645/s3yz2-e4-531358/control-unit-7034746), [S3YV2](https://www.megazip.net/zapchasti-dlya-avtomobilej/honda/insight-8557/ze1-17645/s3yv2-e4-531366/control-unit-7034746); later Insight EPS: [39980-TM8-A21](https://hondapartsnow.com/genuine/honda~eps~unit~39980-tm8-a21.html), [39980-TM8-A01](https://www.autopartsprime.com/honda/eps-unit/oe-39980tm8a01)
- Listings: [eBay, Insight EPS units](https://www.ebay.com/itm/156675016943), [eBay, Insight wiring and connectors](https://py.ebay.com/b/Wiring-Harnesses-Cables-Connectors-for-Honda-Insight/179847/bn_19631331)
- Connector search (no Honda hit): example Sumitomo housing documentation format, [Tesla electrical reference, Sumitomo 6098 housings](https://service.tesla.com/docs/ModelX/ElectricalReference2015/x-lhd-sop5/x080/)
- Repo: `data_capture/EPS_PINOUT.md`; docs/14, 33, 65, 68, 75, 77
