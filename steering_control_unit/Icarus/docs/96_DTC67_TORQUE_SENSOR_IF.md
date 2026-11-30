# 96: DTC 67 "torque sensor I/F circuit": the latching code nobody has looked at

Research from the Insight EPS manual (local copy) plus patents, 2026-11-20 (research loop; queue empty). docs/19 covers DTC 11/15/16 (the sensor lines) and docs/67 lists 67 among the latching codes, but no doc asks what **DTC 67** checks or whether Icarus could set it. **It bears on SG3 (no latching DTC caused by Icarus), not on Δmax or the FTTI; the bench rule in §3 is for the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| I1 | Honda, *2000–06 Insight EPS*, DTC table and index (local copy) | **DTC 67 = "a problem with the torque sensor I/F circuit"**, i.e. the EPS control unit's own **interface circuit** for the torque sensor, not the sensor or its wiring. It's one of the codes that keep the lamp on **until erased** (with 11, 15, 16, 17, 18) |
| I2 | Same manual, DTC 67 procedure | To reproduce: clear the DTC, start the engine, **turn the wheel lock to lock several times and wait ≥ 10 s**; if the lamp comes on and 67 is stored, check connections, then **substitute a known-good EPS control unit** |
| I3 | Honda Civic EPS manual (ManualsLib p. 513, 519) | The same DTC 67 wording on another Honda EPS of the era, alongside DTC 12 (T/SIG voltage) and 16 (average of the torque signals): a family-wide interface self-check. Code meanings vary by generation |
| I4 | US 7474070 (EPS apparatus, main/sub torque lines) | One interface check from the literature: if the **main and sub torque signals are equal**, the monitor concludes the two lines are **shorted together** |
| I5 | US 6704665 (torque-sensor abnormality detection); JP 2015114113A; US 6386052 | Other interface checks: compare the **DC components** of the two coil outputs (equal when healthy), compare the **excitation waveform** with the bridge output, or test the circuit during sample-and-hold when no torque is being read |
| I6 | Honda US 7640815 (magnetostrictive sensor, coil excitation) | Honda describes **excitation-side failure** states (DC current through a detection coil, intermediate potential at a node) that an interface check would catch |

The Insight manual doesn't say what 67's check is. The procedure (I2) shows it needs the **wheel moving through its range** and some seconds: a **dynamic plausibility check** across the steering range, not a simple range limit.

## 2. Ways Icarus could set it (hypotheses to test)

| # | Mechanism | Rev 1.1 | Risk |
|---|---|---|---|
| H1 | Making VT3 and VT6 **identical** (I4: "equal = shorted") | Each summer passes its own RAW line, so the natural VT6 − VT3 difference is preserved; Δ is added equally | Low, **provided** nothing ever drives both EPS inputs from one node (keep that as a design rule; it also rules out a "common Δ source" shortcut) |
| H2 | Changing the **relationship between the signal and the steering range** that the dynamic check expects (e.g. torque read while the wheel isn't moving, or a signal that doesn't follow lock-to-lock motion) | A held Δ during lock-to-lock adds an offset across the whole sweep | Unknown: the check's logic isn't published |
| H3 | Disturbing the **DC level or loading** of the lines (I5) | 1 MΩ taps, 100 Ω outputs, hold cap, R4 | Low, if the EPS input resistance is high (docs/24) |
| H4 | The **relay changeover** gap (docs/24) seen as an interface glitch | Few-ms gaps with the hold cap | Unknown; the docs/24 bench test covers it if 67 is checked too |

## 3. Proposals (for the user's review)

1. **Add the manual's DTC 67 check to every bench session** that touches the lines: after the run, do the lock-to-lock sweep, wait ≥ 10 s, then read codes with the WLP decoder (docs/67). A 67 that appears **only after an Icarus test** points to H2–H4.
2. **Design rule:** the two EPS inputs are never driven from a shared node; each line keeps its own path from its own sensor output (H1, and consistent with R1, docs/85).
3. **First-drive gate:** no stored 67 before fitting Icarus (docs/77 pre-fit inspection), so a later 67 can be attributed.
4. **Note for anyone servicing the car:** the manual's fix for 67 is to **replace the EPS control unit**. If Icarus ever causes it, a mechanic would replace a good EPS unit. Keep the bypass plug (docs/11 §6) and a note in the car.

## Sources

- Honda, *2000–06 Insight Electrical Power Steering*, DTC table, index and DTC 67 procedure (local copy; also at [laboratoryb.org](https://downloads.laboratoryb.org/insight/electrical_power_steering.pdf))
- Honda Civic EPS manual, [EPS components / DTC index (ManualsLib p. 513)](https://www.manualslib.com/manual/813630/Honda-Civic.html?page=513), [p. 519](https://www.manualslib.com/manual/813630/Honda-Civic.html?page=519); Honda S2000, [EPS components (p. 551)](https://www.manualslib.com/manual/466755/Honda-S2000.html?page=551); Vehicle Service Pros, [Honda electric power steering](https://vehicleservicepros.com/industry-news/article/53089920/honda-electric-power-steering-2015-10-28)
- Patents: [US 7474070](https://patents.google.com/patent/US7474070), [US 6704665](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6704665), [JP 2015114113A](https://patents.google.com/patent/JP2015114113A/en), [US 6386052](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6386052), [US 7640815 (Honda)](https://patents.google.com/patent/US7640815), [EP 2559985](https://patentimages.storage.googleapis.com/61/23/46/ac7f7b74c90056/EP2559985B1.pdf)
- NHTSA TSBs: [SB-10039384](https://static.nhtsa.gov/odi/tsbs/2014/SB-10039384-3097.pdf), [SB-10107094](https://static.nhtsa.gov/odi/tsbs/2015/SB-10107094-9340.pdf)
- Repo: docs/11 §6, 19, 24, 67, 77, 85
