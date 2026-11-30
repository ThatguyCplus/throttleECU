# 93: Cross-check of research docs 51–92, and the decisions now waiting on the user

Internal review plus a short method search, 2026-11-20 (research loop; queue empty). Continues docs/50 (which covered 17–49 and listed U1–U15). **Many items bear on Δmax, R1 or the FTTI; all are for the user's review.** No design value changed.

## 1. Method

ISO 26262-8 handles design changes through **change requests with an impact analysis** before the safety case is revised (clause 8 contents: plan, request, analyse, evaluate). Research on safety-case maintenance recommends **modular arguments** and **traceability from each change to the claims it touches**, so a change reopens only the affected part of the argument (M1–M3 below). So the list in §3 is grouped by the **safety-case claim** each decision reopens (docs/64 skeleton), not by doc number.

## 2. Conflicts and corrections found

| # | Where | Conflict | Resolution |
|---|---|---|---|
| X5 | docs/04 §4 vs docs/89 | "Enable removal ≤ 1 ms" vs **6–17 ms** for CH-B's charge-pumped gate (τ = 10 ms on a BSS138) | Rewrite §4 per path (docs/89 E4) |
| X6 | docs/24 (P2/TX2 timing) and docs/66 (K2 alternatives to TX2SA) vs `design.py` rev 1.1 | The schematic now fits **Omron G6K-2F-Y** for **both** K1 and K2 (release ≤ 3 ms) | Confirm the relay choice; redo the docs/24 gap numbers for the G6K; docs/66 applies only if TX2 returns |
| X7 | docs/85 C4 | Claimed DAC and VMID ratiometric | Already corrected by docs/86 |
| X8 | docs/04 §6 (guard covers a common firmware defect) vs docs/87, 88 | Guard can't see Δ ≤ Δmax (window 0.25 V), and a held 2oo2 clear disables it | Either fix (docs/87 option 1, docs/88 L1/L2) or drop the credit |
| X9 | docs/08 and the `design.py` note vs docs/91 | TPUL1G313-Q1 starts at **10 ms**, can't make the speed stage's 2.2 ms | Use TPUL1G123-Q1 or 74LVC1G123DP-Q100H |
| X10 | Guard sheet text vs docs/04 SM-15 vs docs/88 | "Latches until key-off" isn't true through a +5V0_B dropout | Reword (docs/88 §4) |
| X11 | docs/54 option 1 | Tap-node pull-down | Already withdrawn by docs/69 |
| X12 | E02, E22 in `safety/element_model.py` vs docs/82, 83, 90 | Missing both-line modes (rail collapse, lost ground) and the VSP-input loss mode | Add rows; re-run the FMEDA |

## 3. Decisions waiting on the user (continuing docs/50's numbering)

### A. R1: one fault must not move both lines the same way beyond Δmax (claim G2.1, docs/64)

| # | Decision | Docs |
|---|---|---|
| U16 | Open sensor wire runaway: pull-down on VT_SNS (F1) and/or switch R4 only in pass-through (F3) | 54, 69 |
| U17 | Overlay rail collapse: per-quad hold-up and/or per-line LDOs; FMEDA split | 82 |
| U18 | Lost ground: two independent ground wires, hard lost-ground disengage, EPS-input current limit | 83 |
| U19 | **PhotoMOS fast cut-off** per line ahead of K1 (closes U17/U18 exposure from ~7 ms to ≤ 0.5 ms), tied to R4 and the EPS input resistance | 84, 24 |
| U20 | Add a **line-to-line DFA table** next to docs/04 §6, plus the layout rule on rails near EPS-side nodes | 85 |

### B. Detection and reaction time (FTTI chain, claim G3)

| # | Decision | Docs |
|---|---|---|
| U21 | Guard D3/D6 window: tighten to ~±0.10 V, or remove the common-firmware credit; match CH-B's attenuator (0.1087) to k (0.110) | 87 |
| U22 | Trip-latch fixes: clear only when no trip (or edge-triggered clear), POR gating, "trip beats clear" self-test | 88 |
| U23 | CH-B gate RC (10 nF) or an active discharge FET; key-on timing test; rewrite docs/04 §4 | 89 |
| U24 | ADC oversample-and-accumulate per 1 ms tick, after measuring the 20 kHz ripple at full assist | 81 |
| U25 | Overlay bandwidth: firmware 3–5 Hz band limit, oscillation monitor, hardware τ | 74 |

### C. Δmax and its zero (claim G1)

| # | Decision | Docs |
|---|---|---|
| U26 | Δmax argument uses the **steepest** assist slope; Δ limited near the cliff by driver torque | 73 |
| U27 | DAC zero: key-on software trim now, DACREF = VDAC tied to 3V3_A next revision | 86 |
| U28 | Key-on zero plausibility limit against the car's own centre (e.g. ±0.1 V) | 77 |
| U29 | Speed stage: cut it (size Δmax for top speed) or keep it with a missing-pulse default to half authority | 90, 40, 52 |
| U30 | Controllability stays a literature argument: no Δmax beyond tested values; scaled drive plan | 78 |
| U31 | Rim radius by tape measure (shifts every N·m figure) | 63 |

### D. Override, attention and operation (claims G2.3, G4)

| # | Decision | Docs |
|---|---|---|
| U32 | Override thresholds T_on / T_soft / T_off and the kickback discriminator, set from V0 rough-road logs | 70, 92 |
| U33 | Attention bit in the command; DMS in the planner, not credited in the ASIL argument | 79 |
| U34 | Calibration block with CRC, cross-checked by both channels; every change re-runs the replay | 76, 71 |
| U35 | Cybersecurity: private bus, physical engage button, debug lock, short TARA | 72 |
| U36 | Firmware toolchain: MISRA target, cppcheck, gcov branch coverage, back-to-back on target | 80 |

### E. Bench and parts

| # | Decision | Docs |
|---|---|---|
| U37 | Build the time-limited pulse fixture (tests outside the rig's bound) | 91 |
| U38 | Relay choice and timing (X6); K2 alternative only if TX2 returns | 24, 66 |
| U39 | No Dupont/breadboard wiring on torque lines in the car (first-drive gate) | 75 |
| U40 | Load-dump front end (LTC4380 grade) — U5 from docs/50, still open | 56, 57 |

## 4. Suggested order

1. **Schematic rev 1.2 batch (one change request):** U16–U19, U21–U23, U27, X9, X10, then re-run the FMEDA with X12. They share the overlay, guard and relay sheets, so one CR (like docs/53's CR-02) keeps the impact analysis in one place.
2. **Measurements that unblock values:** G1 V per N·m (docs/51), EPS input resistance (docs/24), 20 kHz ripple (docs/81), rim radius (U31); then U26, U28, U32.
3. **Process items** (U33–U36) can run in parallel with hardware.

## Sources

- Method: DIN, [ISO 26262-8:2018 contents (change management)](https://www.din.de/de/mitwirken/normenausschuesse/naautomobil/veroeffentlichungen/wdc-beuth:din21:300423989/toc-3032793/download); Synopsys / SemiEngineering, [change management with impact analysis](https://semiengineering.com/change-management-with-impact-analysis-during-safety-critical-ip-and-soc-development) ([white paper](https://www.synopsys.com/dw/doc.php/wp/Change_Management_with_Impact_Analysis_During_Safety-Critical_IP_and_SoC_Development.pdf)); M1 Jaradat & Kelly, York ([2015](https://cs.york.ac.uk/rts/static/papers/Jaradat2015a.pdf), [2014](https://cs.york.ac.uk/rts/static/papers/R:Jaradat:2014.pdf)); M2 [arXiv 1404.6846, maintaining safety-case evidence after change](https://arxiv.org/pdf/1404.6846); M3 [McMaster SAFECOMP 2017](https://www.cas.mcmaster.ca/~lawford/papers/SAFECOMP2017.pdf), [arXiv 2105.00041](https://arxiv.org/pdf/2105.00041), [arXiv 1710.03129 (traceability)](https://arxiv.org/pdf/1710.03129), [Salford repository paper](https://salford-repository.worktribe.com/OutputFile/1489555)
- Repo: docs/04, 08, 24, 40, 50, 51–92, 64; `hardware/gen/design.py` rev 1.1; `safety/element_model.py`
