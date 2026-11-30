# 20: Torque-sensor scale and Insight steering geometry

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Needs the user's review: the volts-per-N·m estimate below feeds Δmax (docs/17 target of ≤ ~3 N·m) and the vehicle numbers feed the FTTI model (next queue item).** It is an estimate only; gate G1 (spring scale on the bench) replaces it.

## 1. Vehicle numbers

| Quantity | Value | Source | Cross-check |
|---|---|---|---|
| Overall steering ratio | **16.4 : 1** | Autobytel spec page | — |
| Lock to lock | **3.32 turns = 1,195°** | Autobytel | Bench SAS measured **1,212°** lock to lock (docs/14 §2.1): within 1.5 % |
| Wheelbase | 94.5 in = **2,400 mm** | Honda spec sheet, Edmunds, KBB | — |
| Curb weight | **1,847–1,878 lb ≈ 838–852 kg** (by trim / transmission) | Honda 2001 spec sheet, KBB | — |
| Turning circle | 31.4 ft curb to curb | Edmunds and others | — |
| Steering-wheel rim radius | **not published**: measure (docs/17 §4) | — | — |
| Rim force to start turning, engine idling, parked on a dry floor | **≤ 29 N** (3.0 kgf) | Insight manual, *Power Steering*, power assist check, p. 5 | At an assumed 0.18 m rim radius that is **≤ about 5.2 N·m** at the column with full parking assist |

## 2. Torsion-bar scale (no Insight data found; industry reference)

| # | Source | Finding |
|---|---|---|
| S1 | Bosch torque sensor product data sheet (column EPS) | Torsion-bar stiffness **2.0–2.5 N·m/°**, measuring range **±10 N·m**, a mechanical angle limiter protects the bar above that |
| S2 | EPS torque-detecting patents (USPTO 9702774 and others) | Stoppers commonly limit twist to about **±5°**; a stiffer bar raises the stop torque but lowers sensor output per degree |

**What that suggests for the Insight sensor (inference):** the bench signal flattened at about ±1.3 V around 2.505 V, which looks like the mechanical stop (docs/14 §2.1). If the stop sits at 8–10 N·m, as S1/S2 suggest for this class, then:

| | Low estimate (stop at 10 N·m) | High estimate (stop at 8 N·m) |
|---|---|---|
| Sensor scale | 0.13 V per N·m | 0.16 V per N·m |
| Assist dead band, ±0.2 V | ±1.5 N·m | ±1.2 N·m |
| docs/17 target, 3 N·m | 0.39 V | 0.49 V |
| Present Icarus limit, 0.18 V | 1.4 N·m | 1.1 N·m |

The manual's 29 N parking check (≤ ~5 N·m with assist) sits just under the saturation point of the bench assist curve (0.7 V ≈ 4.4–5.4 N·m on this scale), which is consistent.

## 3. What this changes, pending review

- Nothing in the design. It supports docs/17's reading that a 3 N·m limit would land around **0.4–0.5 V**, clear of the dead band and short of saturation, **if** the stop torque is 8–10 N·m.
- The ratio, wheelbase and mass are now in hand for the FTTI lateral model (queue item "FTTI from vehicle dynamics").
- Still needed: rim radius (tape) and V per N·m (spring scale, docs/14 phase 1b). Use 29 N as a sanity check on the car.

## Sources

- Autobytel, [2000 Insight specs](https://autobytel.com/honda/insight/2000) and [2001](https://autobytel.com/honda/insight/2001) (steering ratio, turns)
- Honda, [2001 Insight specifications](https://hondanews.com/en-US/releases/release-01826e314fcb7fe314b204004c34c892-2001-honda-insight-specifications); [Edmunds](https://www.edmunds.com/honda/insight/2000/features-specs); [KBB](https://www.kbb.com/honda/insight/2000/specs)
- Honda, *2000–06 Insight Power Steering* (service manual), power assist check p. 5: local copy `Desktop/Honda-Insight-2000-2006/power_steering.pdf`
- Bosch, [torque sensor product data sheet](https://www.bosch-mobility.com/media/global/solutions/passenger-cars-and-light-commercial-vehicles/steering-systems/torque-sensor-steering/torque-sensor_product-data-sheet.pdf)
- USPTO 9702774, [Torque detecting device](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9702774)
