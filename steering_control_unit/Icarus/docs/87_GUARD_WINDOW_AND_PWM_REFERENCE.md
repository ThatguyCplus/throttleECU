# 87: CH-B's PWM reference and the guard's window against Δmax

Schematic review plus research, 2026-11-20 (research loop; queue empty). The CH-C guard (SM-15, SM-20) is the one check with **no software**. It compares the applied overlay with CH-B's **expected** Δ, which CH-B makes from an N2HET PWM through an RC filter (the TMS570 has no DAC). This doc checks that reference and the guard's thresholds. **Main finding: the guard's D3/D6 window (±0.25 V) is wider than Δmax (0.18 V), so the guard cannot see an uncommanded overlay of up to Δmax. That's a question about what the guard is credited for, and about Δmax: user's review.** No design value changed.

## 1. The circuit (`design.py` rev 1.1, guard sheet)

- **Reference:** N2HET[6] PWM at ~100 kHz, 3.3 V → 10 k / 1 µF (τ = 10 ms, the same slew filter as CH-A, SM-07) → 82 k / 10 k attenuator to VMID_B: **REF3 = VMID_B + 0.1087 · (DACF_B − VMID_B)**.
- **Difference amps:** D3 = EPS3 − RAW3 + REF3, D6 likewise; SDIF = (EPS3 − RAW3) − (EPS6 − RAW6) + VMID.
- **Windows (ladder from +3V3_B):** D3 and D6 trip outside **VMID ± 0.25 V** (TH_HD / TH_LD); SDIF trips outside **VMID ± 0.10 V** (TH_HS / TH_LS). All TBD-DATA.
- CH-A's summer gain is **k = 0.110**; CH-B's attenuator is **0.1087**: a 1.2 % scale difference that CH-B's firmware has to absorb.

## 2. What the sources say about the PWM reference

| # | Source | Finding |
|---|---|---|
| P1 | TI SPRABA0 (NHET getting started); SPNA225 (HALCoGen N2HET PWM) | N2HET's **high-resolution** timing runs at VCLK2 (~11–12.5 ns per step at 80–90 MHz); the compare value carries a 7-bit HR field. HALCoGen's default driver doesn't use the HR instructions, so it's coarser unless configured |
| P2 | TMS570LS0432 data sheet (SPNS186C), N2HET section | 7-bit hardware counters per pin combined with 25-bit virtual counters; timing specifications in the data sheet |
| P3 | (gap) | No TI application note found on PWM-as-DAC accuracy for Hercules parts |

**Arithmetic:** at 100 kHz (10 µs) and ~12 ns resolution, ~830 steps: **≈ 4 mV per step** at DACF, **≈ 0.43 mV** after the attenuator. Ripple through τ = 10 ms at 50 % duty ≈ 3.3 V · 0.25 · 10 µs / 10 ms ≈ **0.8 mV p-p**, ×0.109 ≈ 0.1 mV. The PWM's high level is the TMS570's I/O supply, and VMID_B and the ladder are both on +3V3_B, so the reference is **ratiometric on the CH-B side**. The PWM reference itself is fine.

## 3. The window against Δmax

The applied Δ is bounded to **±0.18 V** in hardware (SM-05); so is Δexp (same-k attenuator). The guard trips when |Δapplied − Δexp| > 0.25 V. Consequences:

| Fault | Δapplied | Δexp | |difference| | Guard trips? |
|---|---|---|---|---|
| CH-A DAC or command-stage buffer railed (docs/58 I2, I3), CH-B expects 0 | up to ±0.18 | 0 | ≤ 0.18 | **No** |
| CH-A applies Δmax the wrong way while CH-B expects +Δmax | −0.18 | +0.18 | 0.36 | Yes |
| A summer railed (I1): line at 0 or 5 V | ≫ 0.18 | any | large | Yes |
| One line only shifted | different per line | — | SDIF > 0.10 | Yes (SDIF) |

So in rev 1.1 the D3/D6 windows **catch only gross analog faults** (a railed summer, a broken line, opposite-sign errors). An **uncommanded Δ of up to Δmax on both lines** (the main SG1 hazard) is **bounded** by k but **detected only by software** (SM-08A/B in CH-A and CH-B). docs/06 already says the guard "bounds |Δ − Δexp| ≤ 0.25 V", so this is consistent with the documents. But docs/04 §6 credits the guard against "the same firmware defect in CH-A and CH-B", and the table here shows it can't deliver that for the Δmax-sized case. (If both firmwares wrongly command Δmax, the guard compares against the same wrong Δexp anyway: no window can catch that one, only the k bound and controllability.)

## 4. Error budget for a tighter window

| Term | Size (at Δmax) |
|---|---|
| k mismatch 0.110 vs 0.1087 (if not trimmed in firmware) | ~2 mV |
| DAC zero vs VMID_A on CH-A (docs/86) | ~4–5 mV |
| 0.1 % resistors in difference amps, LM2901 offset (2 mV) | ~3–4 mV |
| PWM step and ripple | < 0.5 mV |
| Slew-filter τ mismatch during a U8 ramp (C tolerance and DC bias) | < 1 mV |
| **Total, worst case added** | **≈ 10–13 mV** |

A window of **±0.10 V** (as SDIF already uses), or even ±0.05 V, sits well clear of that budget.

## 5. Options (user's review)

1. **Tighten D3/D6 to about ±0.10 V** (a ladder change): the guard then catches any uncommanded Δ larger than about half Δmax with no software in the loop. Confirm against the docs/43 budget and the transient behaviour during ramps.
2. **Or keep ±0.25 V** and **remove the credit** in docs/04 §6 and the FMEDA: the guard covers gross analog faults; the Δmax-sized case rests on SM-08A/B plus controllability.
3. Either way, **match the scale**: make CH-B's attenuator 0.110 (e.g. 81 k / 10 k with 0.1 % parts) or trim it in firmware, and record it.

## Sources

- TI: [SPRABA0 NHET getting started](https://ti.com/lit/pdf/spraba0), [SPNA225 N2HET PWM with HALCoGen](https://edgeworker.ti.com/lit/pdf/spna225), [TMS570LS0432 data sheet, N2HET](https://www.ti.com/document-viewer/lit/html/SPNS186C/high-end-timer-transfer-unit-n2het-spns1609284), [features](https://www.ti.com/document-viewer/TMS570LS0432/datasheet/features-spns1609902), [input timing](https://www.ti.com/document-viewer/lit/html/SPNS186C/input-timing-specifications-spns1605033); E2E, [HET vs PWM on TMS570LS0432](https://e2e.ti.com/support/microcontrollers/arm-based-microcontrollers-group/arm-based-microcontrollers/f/arm-based-microcontrollers-forum/600353/tms570ls0432-difference-between-het-and-pwm), [HET PWM configuration](https://e2e.ti.com/support/microcontrollers/arm-based-microcontrollers-group/arm-based-microcontrollers/f/arm-based-microcontrollers-forum/572062/ccs-tms570ls0432-tms570ls0432-het-pwm-module-configuration); element14, [Hercules HET getting started](https://community.element14.com/technologies/automotive/b/blog/posts/create-and-measure-signals-with-hercules-high-end-timer-het---4-getting-started); [N2HET PWM and capture note](https://www.electronicsdatasheets.com/manufacturers/texas-instruments/application-notes/pwm-generation-and-input-capture-using-halcogen-n2het-module)
- Repo: `hardware/gen/design.py` rev 1.1 (guard sheet: REFPWM_B, attenuator, difference amps, ladder, LM2901); docs/04 §6 and SM-15/SM-20, 06 (F3, §bound), 43, 58, 86
