# 50: Cross-check of research docs 17–49, and every decision waiting on the user

Internal review, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). No new web research: this reads docs 14 and 17–49 against each other. **Several items bear on Δmax and the FTTI; all are for the user's review.** No design value changed.

## 1. Conflicts and gaps found

| # | Where | Conflict | Suggested resolution |
|---|---|---|---|
| X1 | docs/14 §4–5 vs docs/17 §3, docs/20 | The bench DAC rig is **hardware-bounded to ±0.30 V** around centre, but the literature target (≤ ~3 N·m) estimates to **0.4–0.5 V**. Phase 2 can't test the value most likely to be chosen | Add a second, deliberately fitted network for one controlled sweep to ±0.5 V (like phase 4b's "into a stop" network), only after G1 has measured V/N·m. Until then ±0.30 V is right |
| X2 | docs/04 §4 vs docs/24, docs/46 | docs/04 budgets relay release at **≤ 5 ms**; the datasheets with bounce give **≤ ~7 ms**. docs/46 already uses 7 ms (total ≈ 13 ms, still inside 20 ms) | Update docs/04 §4 to ≤ 7 ms when CR-02 is written |
| X3 | docs/21 P5 vs docs/45, docs/48 | Firmware slew from zero to full: **≥ 1.5 s** (openpilot copy) vs **≥ 1.0 s** (Toyota code); docs/48 uses 1 s | Pick one. 1.5 s is the conservative choice for a fault-tolerant item; 1 s matches production. Bench rig can use 1 s |
| X4 | docs/25 vs docs/32 | Hands-on threshold ~0.5 N·m ≈ **65–80 mV**, but the room-temperature zero already wanders **~50 mV** and more over temperature | Re-zero at key-on and when straight (docs/32); size the threshold after the hot/cold bench test, not before |
| X5 | docs/17 §3 vs docs/18 | docs/17 says run the hands-off check "at the VSP-lost assist gain if the EPS falls back"; docs/18 finds the EPS most likely **stops** assist on a sudden VSP loss | Consistent once docs/18 is bench-confirmed; until then keep the docs/17 wording |
| X6 | docs/22 vs docs/02 | Lateral drift alone would allow an FTTI near **350 ms**; docs/02 keeps **100 ms** (NHTSA-typical, docs/17) | No conflict: 100 ms is the conservative choice; record that drift isn't the limiting factor |
| X7 | docs/11 §4.1 vs docs/40, docs/22 | The speed stage was cut on the assumption that assist falls with speed; docs/40 agrees in general, but docs/22 shows the handwheel gets more sensitive with speed | Keep the cut **provisional** until phase 3 (already the docs/14 gate G2) |
| X8 | `EPS_PINOUT.md` | VSS pulses per revolution: "4" in one table, "5 per tyre rev / ~4,450 per mile" in another (docs/30) | Settle with a GPS run, then fix the file |
| X9 | docs/41 vs docs/42 | docs/41 raised a stored-neutral risk; docs/42 found no neutral learn in the 1st-gen manual | Already reconciled (note in docs/41) |

No contradictions were found among the hands-off criteria (docs/17, 21, 22, 45): they agree within a factor of about 1.3, and docs/22's ≤ 2 m/s² for a stuck fault is the strictest.

## 2. Decisions waiting on the user (one list)

| # | Decision | From |
|---|---|---|
| U1 | Commit `docs/17` and its fold-in (HARA, TSC, HANDOFF, docs/14) | parent session |
| U2 | Hands-on monitor: a requirement (ASIL B, firmware only) or an operating rule | docs/25, 39 |
| U3 | Add an acoustic warning (piezo buzzer, ~$1) | docs/35 |
| U4 | Add a passenger-side disengage in series with M1 | docs/36 |
| U5 | Load dump (D1): series limiting before the TVS (a) or measure the car first (b) | docs/23 |
| U6 | Request TI's C2000 safety package and TMS570LS04x safety manual + FMEDA (condition C1) | docs/34 |
| U7 | Choose the independent reviewer for gate G4 | docs/29 |
| U8 | Firmware slew: 1.0 s or 1.5 s from zero to full (X3) | docs/21, 45 |
| U9 | Command protocol: 100 Hz, 50 ms timeout, Δ unit after G1 | docs/44 |
| U10 | Speed-disagreement debounce while engaged (proposed ≤ 100 ms) and the VSS pulse-count GPS run | docs/30 |
| U11 | Engage precondition: EPS lamp off and RT+ on for a settle time | docs/41 |
| U12 | Bench rules: erase codes only in pass-through; DAC-rig firmware requirements R1–R9 | docs/42, 48 |
| U13 | Overlay layout rules: driven guard rings, tap-net creepage, clean-then-coat | docs/47 |
| U14 | Buy a DC clamp probe (≥ 50 A, battery-powered, BNC) | docs/49 |
| U15 | A wider, temporary DAC-rig network for one ±0.5 V sweep after G1 (X1) | this doc |

## 3. Measurements that would settle most of the open numbers

1. **V per N·m** (spring scale, phase 1b): settles Δmax in volts, the hands-on threshold, the command unit.
2. **Assist vs Δ at 0–75 mph and with VSP removed** (phase 3, with a clamp probe): settles the speed stage, the hands-off a_y and docs/18.
3. **EPS input resistance and mismatch limits** (phases 2e, 5): settle the bypass resistor, the hold cap and ε_diff.
4. **Zero drift hot and cold** (docs/32): settles the override and hands-on thresholds.
5. **VSS pulse count** (GPS run): settles every speed threshold.

## Sources

- docs/14 and docs/17–49 in this folder; no external sources added in this round
