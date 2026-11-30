# 32: Torque-sensor zero drift with temperature

Desk research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Bears on the zero reference and the override threshold (docs/14 R3, R4; SW-03) and on the hands-on threshold (docs/25). **Doesn't change Δmax**, but a drifting zero moves where the driver-override threshold sits relative to it. **User review of §3.**

## 1. Findings

| # | Source | Finding |
|---|---|---|
| Z1 | EPS supplier note (Melexis, via Electronic Design) | "The key feature of the steering torque sensor is the **stability of its offset** (output with no torque) over temperature and lifetime" |
| Z2 | Showa EP 1167939 (docs/19 T2) | The Insight-era inductive sensor already has a **temperature-compensating resistor circuit** in its coil bridge. Compensation is built in; the residual drift isn't published |
| Z3 | Scitepress 2009 inductive torque-sensor paper | The zero drifts with temperature when the two coils' **air gaps aren't perfectly matched** (an unbalanced bridge) |
| Z4 | US 7051601 (EPS torque sensor) | Coil impedance changes with temperature shift the phase and amplitude of the output, which distorts the torque signal |
| Z5 | US 7937236 (adaptive drift compensation) | Production trick: **learn the offset during unloaded moments** and model it against temperature; a zero reset is only valid at the temperature it was taken |
| Z6 | **Bench, 2026-11-15** (docs/14 §2.1) | At room temperature, over about 40 minutes, the hands-off rest level already wandered **2.533–2.584 V (≈ 50 mV)** across 31 still segments, with the two lines tracking each other within ±13 mV |

## 2. What this means for Icarus

- **Drift is common to both lines** (Z2, Z6): it shifts the mean, not the difference. So it doesn't threaten the VT3/VT6 difference check (SDIF, ε_diff); it does threaten anything that reads absolute torque (override, hands-on, the stored zero).
- **A 50 mV band at room temperature is already ~0.3–0.4 N·m** on the docs/20 scale estimate. Over −40 to +85 °C it could be several times wider (unmeasured).
- **Z5's approach fits Icarus:** take a fresh zero at every key-on with the wheel still (W1 window, docs/12) and again whenever the car is straight and the driver's torque is near zero for a while; track it slowly; never adjust the zero while engaged. Log the zero with the board NTC temperature (docs/12 M6) to learn the drift over seasons.
- **Override threshold (SW-03) must sit outside the zero uncertainty.** With a ±25 mV rest band budgeted (docs/14 R3) the threshold is already ≥ 0.05 V; if the measured hot/cold drift is larger, the threshold has to grow, which narrows the window below Δmax (docs/14 R4). **User review once measured.**

## 3. Bench test to measure it (adds to docs/14 phase 1)

With the EPS key-on (engine off: no assist) and the wheel untouched: log VT3, VT6 and Vcc2 for 10 minutes each with the gearbox sensor housing (a) at room temperature, (b) warmed with a hot-air gun to about 60 °C, (c) cooled with freezer spray or ice packs to about 0 °C. Measure the housing with a thermocouple. The slope of rest level against temperature gives the drift per °C; extrapolate with care.

## Sources

- Electronic Design (Melexis), [Triaxis Hall solutions for EPS](https://www.electronicdesign.com/markets/automotive/article/21798114/triaxis-hall-solutions-for-electrical-power-steering-applications)
- Showa, [EP 1167939](https://data.epo.org/publication-server/rest/v1.2/patents/EP1167939NWA2/document.html)
- [Scitepress 2009 inductive torque sensor paper](https://www.scitepress.org/Papers/2009/22083/22083.pdf)
- [US 7051601](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7051601), [US 7937236](https://patents.google.com/patent/US7937236), [EP 0984256](https://data.epo.org/publication-server/rest/v1.2/patents/EP0984256NWA2/document.pdf)
- Bench data: `data_capture/bench_data/2026-11-15`, numbers in docs/14 §2.1
