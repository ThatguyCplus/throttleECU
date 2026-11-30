# 59: Second opinion on "VT3 and VT6 move in phase"

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Looks for independent support for the docs/14 finding that rev 1.1 is built on. **Doesn't change Δmax or the FTTI.** No user decision needed; one confirmation step is suggested.

## 1. Findings

| # | Source | Finding | Supports in-phase? |
|---|---|---|---|
| P1 | Honda Insight New Model / owner technical manual, *Electronic construction, torque sensor* (ManualsLib p. 31) | The Insight torque sensor is **"identical in construction to the unit on the S2000"**: **two coils and a core (slider)** on the pinion, moved up or down by a pin in a slanted groove; the coils detect amount and direction. No output voltages given | Same physical design as the Showa patent below |
| P2 | Showa EP 1167939 (2000–2001), docs/19 | Two coils with opposite inductance change → two differential amplifiers → **two main outputs that both rise with right torque**; the ECU checks their difference | **Yes**, same maker, same era, same two-coil slider design |
| P3 | Suzuki KQ750 service manual (EPS on an ATV) | A Hall-type dual-output sensor: both outputs 2.5 V at neutral, the main and sub read in **opposite** senses | No, but a different sensor type and maker: shows that "opposite" designs exist, which is why A1 was a fair first guess |
| P4 | Mazda EPS document | Two signals improve reliability and fault detection; no polarity given | Neutral |
| P5 | Honda DTC list (later models) | "31-01: torque sensor neutral position" exists on later Honda EPS | Neutral |
| P6 | (gap) | No public capture from another Insight or S2000 showing both lines | — |

## 2. Assessment

- **Two independent lines of evidence agree:** the bench data (four sessions, r ≥ 0.996, same gain, docs/14) and the Showa patent describing the same two-coil slider design that Honda says the Insight shares with the S2000 (P1, P2). The opposite-sense design exists elsewhere (P3) but on different hardware.
- **Residual doubt is small but not zero:** the bench unit could be a replacement or differ from the car's. **Suggested confirmation:** at vehicle stage V0 (logger only, docs/14 §5.6), record VT3 and VT6 on the car itself for one minute of slow steering. If the car also shows in-phase signals, A1's correction is closed for good; if not, stop and re-plan before any injection on the car.

## Sources

- Honda Insight manual, [Electronic construction: torque sensor (ManualsLib)](https://www.manualslib.com/manual/69227/Honda-Insight.html?page=31), [ManualsDir copy](https://www.manualsdir.com/manuals/93585/honda-insight.html?page=31)
- Showa, [EP 1167939](https://data.epo.org/publication-server/rest/v1.2/patents/EP1167939NWA2/document.html) (docs/19)
- Suzuki KQ750, [power assisted steering system (ManualsLib)](https://www.manualslib.com/manual/786283/Suzuki-Kq750.html?page=649)
- Mazda, [EPS torque document (Mazdas247)](https://mazdas247.com/forum/attachments/eps-torque-pdf.221283/)
- Vehicle Service Pros, [Honda electric power steering](https://vehicleservicepros.com/industry-news/article/53089920/honda-electric-power-steering-2015-10-28); S2Ki threads: [EPS failure](https://www.s2ki.com/forums/s2000-under-hood-22/eps-failure-1004521/), [S2K torque sensor](https://www.s2ki.com/forums/s2000-under-hood-22/s2k-torque-sensor-1073554/); [NSXPrime torque sensor thread](https://nsxprime.com/threads/torque-sensor.219371)
- Bench data: docs/14 §2.1
