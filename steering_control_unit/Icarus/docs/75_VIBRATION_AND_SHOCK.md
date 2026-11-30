# 75: Vibration and shock: relay chatter, solder and connector fatigue (ISO 16750-3)

Desk research plus arithmetic, 2026-11-19 (research loop; queue empty; no doc covered mechanical loads). **Doesn't change Δmax or the FTTI.** The relay-chatter estimate in §2 relies on the unmeasured EPS input resistance (docs/24), as before.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| V1 | ISO 16750-3:2023 contents (iTeh, DIN preview); Intertek / Cristal summaries | Mechanical loads are graded by **mounting location**. Body and passenger-compartment mounting gets the **mildest** random-vibration profiles; powertrain and unsprung locations the harshest. 2023 adds **Test IV**: passenger-car sprung mass (body) for small, light devices. Shock: **Shock I** for doors and flaps (slam), **Shock II** for rigid body and frame points; half-sine pulses. Random vibration per IEC 60068-2-64. Exact PSD levels weren't in the free material |
| V2 | Panasonic automotive relay glossary; ACTE datasheets | **Functional** shock and vibration mean the closed contacts don't open for **more than 10 µs** during the event (some vendors use 100 µs). Example automotive relay: functional shock 100 m/s², functional vibration 44 m/s² at 10–100 Hz |
| V3 | Panasonic TX / TX2 datasheets (K2 family) | **Functional shock 750 m/s²** (6 ms half-sine, 10 µs detection), destructive 1000 m/s²; functional vibration 10–55 Hz at 3.3 mm double amplitude (older sheet: 196 m/s²) |
| V4 | TE Axicom P2 (K1) | Shock and vibration figures not found in search results; read them from the P2 datasheet for the exact V23079 part before signing off |

## 2. What chatter would do to the EPS input

A chattering contact opens for **≤ 10 µs** per event inside its rating (V2, V3).

- **Pass-through (NC contact chatters):** the EPS input is held by the 4.7 nF hold cap (SM-11) and fed through R4 (100 kΩ). Even if the EPS input pulled to ground through 100 kΩ (the docs/24 pessimistic case), τ ≈ 100 kΩ × 4.7 nF = 470 µs, so 10 µs droops the line by about **2 %, ~50 mV**: inside the ±0.2 V dead band and far too short for the EPS's 1–10 Hz filtering (docs/24 G3).
- **Engaged (NO contact chatters):** the line drifts from OVL toward VT_SNS through R4 for 10 µs: about **2 % of Δ**, negligible. SM-08's readback at 1 kHz may occasionally catch a glitch sample; its ≤ 5 ms debounce keeps that from causing a spurious disengage.
- So the hold cap and R4, chosen for the changeover gap, **also cover chatter**, provided the EPS input resistance isn't far lower than 100 kΩ (still to measure, docs/14 phase 2e).

Chatter is a **functional**, not a safety, problem at these levels. The mechanical risks that matter are fatigue failures that turn into **open wires**, the worst single fault (docs/54 F5, docs/69).

## 3. Fatigue and fretting: where an open line would come from

| Place | Risk | Practice |
|---|---|---|
| Relay and other heavy THT/SMD parts on the PCB (K1, K2, fuse holder, bulk caps, AMPSEAL header) | Solder-joint fatigue under long-term vibration | Mount the board on 4 points with no overhang near relays; **staking adhesive** on tall or heavy parts; conformal coat (docs/47) adds a little support |
| Board-to-harness connector | **Fretting** of µA gold contacts, which gives intermittent opens (docs/33) | Locking, sealed automotive connector (AMPSEAL); strain relief within ~100 mm; harness clipped so it can't move against the connector |
| Y-harness at connector B | Splice or crimp cracking | Genuine connector halves, no in-line splices (docs/68 harness rule) |
| **Bench-style wiring in the car (V0, first drive)** | Jumper / Dupont wires and breadboards **work loose** under vibration: an open sensor-side wire is exactly the docs/69 runaway case | **No Dupont or breadboard connections on any torque-sensor line in the car**; crimped, locked, strain-relieved only. Logging-only taps (V0) are safer but the same rule applies to anything in series with B10/B8 |

## 4. Suggested checks (for review)

1. Pull the P2 datasheet's functional shock and vibration figures (V4) into docs/05.
2. Measure the EPS input resistance (docs/14 phase 2e); it decides both the changeover gap (docs/24) and the chatter margin above.
3. A simple shaker-free check before driving: tap and flex test the assembled board and harness while engaged on the bench (Δ = 0, then a small Δ), logging SM-08 flags and the EPS lamp. Any flag means a mechanical problem, not chatter.
4. Treat the in-car wiring rule in §3 as a first-drive gate (docs/36).

## Sources

- ISO 16750-3: [ISO 16750-3:2023 (iTeh)](https://iteh.es/catalog/standards/iso/948d0715-7e28-448b-82f1-d0d5f31bac0c/iso-16750-3-2023), [ISO 16750-3:2012 (iTeh)](https://iteh.es/catalog/standards/iso/8212a66e-d554-4024-856f-642188f5c9af/iso-16750-3-2012), [DIN preview (German)](https://www.din.de/de/mitwirken/normenausschuesse/naautomobil/veroeffentlichungen/wdc-beuth:din21:371419212/toc-3483971/download), [BSI preview](https://webstore.ansi.org/preview-pages/BSI/preview_30240687.pdf), [Intertek summary](https://w3inte.intertek.fi/automotive/standards/iso-16750-3/), [Cristal Standards summary](https://w3inte.cristalstandards.com/automotive/standards/iso-16750-3/), [vibration and mechanical shock testing](https://w3inte.cristalstandards.com/automotive/vibration-testing-mechanical-shock/)
- Relays: [Panasonic automotive relay terms](https://industry.panasonic.com/global/en/products/control/relay/vehicle/term), [ACTE2CH2](https://industry.panasonic.com/global/en/products/control/relay/vehicle/number/acte2ch2), [ACTE2R2](https://industry.panasonic.com/global/en/products/control/relay/vehicle/number/acte2r2); Panasonic TX datasheets: [Mouser](https://www.mouser.com/datasheet/2/315/mech_eng_tx-1075670.pdf), [NAIS TX2 (dtsheet)](https://dtsheet.com/doc/126776/nais-tx2-12v), [TX2SA (Conrad)](https://asset.conrad.com/media10/add/160267/c1/-/en/000504839DS01/tehnicni-podatki-504839-smd-rele-12-vdc-2-a-2-x-preklopni-panasonic-tx2sa12-smd-1-st.pdf); [SRMA datasheet (Farnell)](https://www.farnell.com/datasheets/3213248.pdf)
- Repo: docs/05, 14, 24, 33, 36, 47, 54, 68, 69; SM-08, SM-11, R4
