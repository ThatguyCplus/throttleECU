# 24: Relay changeover gap against the EPS input (assumption A2)

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). It bears on SG3 (no latching DTC caused by Icarus) and on FSR-13 / SM-11 (hold capacitor, 100 kΩ bypass). **Doesn't change Δmax; it touches the fault-reaction time** (relay release is part of the ≤ 20 ms budget in docs/04 §4), **so the user should review the timing line.**

## 1. Findings

| # | Source | Finding |
|---|---|---|
| G1 | TE Axicom P2 / V23079 datasheets (K1) | Operate typ. 2 ms, max 4 ms. Release **without** a coil diode typ. 2 / max 4 ms, **with** a plain diode typ. 4 / max 6 ms. **Bounce at the closing contact typ. 1 ms, max 3 ms** |
| G2 | Panasonic TX2 datasheet and automotive relay guide (K2) | Operate and release max 4 ms at nominal coil voltage, **excluding bounce**; no separate bounce figure found. Times shift with coil voltage and temperature |
| G3 | EPS control patents (USPTO 10202145, 9499196 and others) | EPS torque-signal filtering is done digitally, often with cutoffs of **about 1–10 Hz** (switched or speed-dependent), plus ~50 Hz anti-noise filters. No input RC or sample-rate values for an EPS ECU were found |
| G4 | Owner observation (Priuschat) | Some EPS ECUs have an input impedance low enough to pull an open torque line down. Anecdotal |

## 2. What this means

- **The gap the EPS can see at each changeover:** contact transfer (break before make) plus bounce, so roughly **1 to 5 ms** per relay at room temperature. Two cascaded relays switch one after the other, so plan for one gap per relay.
- **A 1–10 Hz digital filter (G3) won't notice a millisecond-scale step if the line stays near its value.** What would set a code is the line **collapsing** during the gap. That depends on two unmeasured things:
  1. the EPS input resistance and where an open input floats (G4 suggests it may pull low);
  2. the 100 kΩ sensor-to-EPS bypass (R4) and the 4.7 nF hold cap (SM-11). With the bypass, an open contact leaves the EPS input fed from the sensor through 100 kΩ. If the EPS input is, say, 100 kΩ to ground, the line drops to half its value, about 1.27 V, a likely DTC. If it's 1 MΩ or more, the drop is ≤ 10 %.
- **So the EPS input resistance (docs/14 phase 2e) decides whether the bypass value is right.** Measure it before freezing R4 and the hold cap.
- **Release timing:** the P2's plain-diode release (max 6 ms) is why Icarus uses a diode + Zener clamp (SM-12): that brings release back toward the no-diode figure (≤ 4 ms). Add up to 3 ms of bounce on the NC contact closing back to the sensor, so the pass-through settles in **≤ ~7 ms** per relay in the worst case. Still inside the 20 ms budget, but the "≤ 5 ms" relay line in docs/04 §4 should allow for bounce. **User review.**

## 3. Bench test (adds to docs/14 phase 5)

1. Measure the EPS input resistance on B10 and B8 (EPS on, sensor unplugged, a known source through 100 kΩ: the drop gives the input resistance). Also where an open input floats.
2. With the planned 100 kΩ bypass and 4.7 nF hold cap on a breadboard relay, cycle the changeover 100 times with Δ = 0 and log the EPS lamp; scope the line during each gap.
3. Repeat at 9 V and 16 V coil supply, and warm (relay times shift, G2).

## Sources

- TE Axicom P2 V23079 datasheets: [Farnell](https://www.farnell.com/datasheets/1728718.pdf), [datasheetq V23079-D1008-B301](https://ru.datasheetq.com/pdf-html/681087/TYCO/10page/V23079-D1008-B301.html), [TE via pccomponents](https://ipv4.pccomponents.com/datasheets/TE_CO-613937889.pdf)
- Panasonic: [TX2 series datasheet (DigiKey)](https://www.digikey.ch/it/htmldatasheets/production/3038224/0/0/1/tx2-series-relay-datasheet.html), [automotive relay user's guide](https://industry.panasonic.com/global/en/products/control/relay/vehicle/usersguide)
- EPS filtering patents: [USPTO 10202145](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10202145), [USPTO 9499196](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9499196)
- Input pull-down observation: [Priuschat](https://priuschat.com/goto/post?id=2159145)
