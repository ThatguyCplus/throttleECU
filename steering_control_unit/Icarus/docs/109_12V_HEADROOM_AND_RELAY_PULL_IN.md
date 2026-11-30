# 109: The Insight's 12 V headroom, and whether the relays will pull in when hot

Research plus arithmetic, 2026-11-20 (research loop; queue empty). docs/23 covers 12 V **transients** (no alternator; an ECM-controlled DC-DC converter). This doc looks at the **steady level**: what the 12 V rail does under heavy load, and whether the G6K relays (docs/94: must-operate **9.6 V** at room temperature) still pull in **hot**. **Doesn't change Δmax or the FTTI. The failure direction is benign (no engagement), but the engage-window rule in §3 is for the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| V1 | Insight owner's manual, *DC-DC converter* (p. 65); Honda R&D Review 17-1 (IMA converters) | The 144 V IMA pack feeds a **DC-DC converter**; the **PGM-FI ECM controls its output** to match the 12 V load |
| V2 | AutoSpeed Insight write-up; EcoModder forum | The converter is rated about **75 A** (second-hand figure); owners found only about **30 A of spare capacity** for add-ons. If the converter doesn't run, the 12 V falls to **~11.x V** with dim headlights and warning lamps |
| V3 | Owner reports (Express & Star, CarComplaints 2000 Insight electrical) | The Insight's **12 V battery is small**; low voltage makes **electric power steering heavier or uneven** |
| V4 | Insight EPS manual (docs/96 index) | EPS has its own low-battery code (DTC 64) and a **40 A** EPS fuse (No. 15) |
| V5 | TE relay notes (*temperature considerations for DC relays*, *coil voltage temperature compensation*); general relay application guide | **Pick-up current is roughly constant**, so **pick-up voltage scales with coil resistance**, and copper rises **~0.39 %/°C** (k = 234.5). A hot coil needs proportionally more voltage; TE's example: 6.8 V cold becomes about 10.0 V hot |

## 2. The arithmetic

G6K-2F-Y DC12 must-operate is 9.6 V at about 23 °C. The coil-resistance factor is (234.5 + T_coil) / (234.5 + 23):

| Coil temperature | Factor | Must-operate |
|---|---|---|
| 23 °C | 1.00 | 9.6 V |
| 60 °C (warm cabin + self-heating) | 1.14 | **11.0 V** |
| 80 °C | 1.22 | **11.7 V** |
| 95 °C (85 °C ambient + ~10 K self-heating) | 1.28 | **12.3 V** |

Voltage at the coil ≈ VBAT minus about 0.2 V (fuse, reverse FET, TPS1H100, BSS138, guard FET at ~9 mA).

- With the converter running (≈ 13.5–14.5 V) there's margin even hot.
- With the converter **off or overloaded** (V2: ~11.x V), or during heavy EPS assist plus headlights and blower (V2, V3), a **hot** relay may **not pull in**, or pull in slowly.
- **Once closed, a relay holds down to ~1.2 V** (must-release), so a sag while engaged doesn't drop it. The risk is **at engagement**, not during it.

**Failure direction:** the relays need both coils energised to apply the overlay (SM-14), so a weak pull-in means **no overlay**: safe. The key-on proof test (SM-09) or the engage-time readback would flag it. The real cost is availability. A **marginal, slow make** also gives longer contact bounce at the moment of engagement (docs/24, 94).

## 3. Proposals (for the user's review)

1. **Engage window on VBAT:** refuse to engage (SW-02) below about **12.8 V** measured at the board, and log the reason; that covers a hot coil with margin. No action needed while engaged (hold voltage is far lower).
2. **Check the relay closed** before applying Δ: the readback (SM-08) already sees the K1 COM / EPS-side change; require it within a time limit after energising (docs/94 operate ≤ 3 ms), else drop and retry later.
3. **If engagement failures show up in hot weather:** consider a **9 V-coil** relay variant, or a regulated coil supply. Either keeps the "no power → NC" fail-safe (SM-01).
4. **V0 logging:** record VBAT (already monitored, VBATM) during parking and full-lock manoeuvres with lights and blower on, to see the real minimum on this car.

## Sources

- Insight: owner's manual [DC-DC converter (ManualsLib p. 65)](https://www.manualslib.com/manual/69227/Honda-Insight.html?page=65), [ManualsDir](https://www.manualsdir.com/manuals/93585/honda-insight.html?page=65); Honda R&D Review 17-1 ([EN](https://global.honda/en/technical-review/PDF/017-1/017-1_25e.pdf), [JP](https://global.honda/jp/technical-review/PDF/017-1/017-1_25.pdf)); AutoSpeed ([1](https://autospeed.com.au/cms/a_113114/article), [2](https://autospeed.com.au/cms/a_113139/article)); EcoModder ([1](https://ecomodder.com/forum/147077-post12.html), [2](https://ecomodder.com/forum/278395-post10.html), [3](https://ecomodder.com/forum/450557-post8.html)); electricvehicleforums, [DC/DC converter current](https://electricvehicleforums.com/forums/honda-civic-hybrid-12/how-much-current-can-dc-dc-converter-handle-6476/); Vehicle Service Pros, [DC-DC converters: the solid-state alternator](https://vehicleservicepros.com/service-repair/article/53083261/dc-dc-converters-the-solid-state-alternator); [CarComplaints, 2000 Insight electrical](https://www.carcomplaints.com/Honda/Insight/2000/electrical/electrical_system.shtml); [Express & Star, weak-battery faults](https://www.expressandstar.com/news/the-10-surprising-car-faults-that-can-be-caused-by-a-weak-battery-5714525)
- Relays: TE, [temperature considerations for DC relays](https://www.te.com/en/products/relays-and-contactors/electromechanical-relays/intersection/temperature-considerations-dc-relays.html), [coil voltage temperature compensation](https://www.te.com/en/products/relays-and-contactors/electromechanical-relays/intersection/coil-voltage-temperature-compensation.html), [application notes](https://te.com/en/products/relays-and-contactors/relays/intersection/application-notes.html); [general relay application guide (DigiKey)](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/2421/General%20Relay%20Application.pdf)
- Repo: docs/04 (SM-01, SM-08, SM-09, SM-14), 23, 24, 94, 96; `hardware/gen/design.py` (VBATM, coil drive)
