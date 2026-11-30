# 85: Dependent-failure sweep between the two torque lines (rule R1)

Research plus a structured review of `design.py` rev 1.1, 2026-11-20 (research loop; queue empty). docs/04 §6 holds an **initial DFA between the channels** (CH-A, CH-B, CH-C). Since the 2026-11-15 bench data, the top rule is **R1: no single fault may move VT3 and VT6 the same way by more than Δmax** (docs/14). That needs a DFA **between the two lines**, and docs/82 (shared op-amp rail) and docs/83 (lost ground) each found an item the channel-level table didn't list. This doc sweeps the whole list. **Two open rows are R1 gaps: user's review.** No design value changed.

## 1. Method (from the sources)

| # | Source | Finding |
|---|---|---|
| D1 | DVCon paper and presentation, *ISO 26262 DFA using PSS*; Synopsys and SemiEngineering DFA white papers | DFA looks for a **dependent failure initiator** (one root cause) and the **coupling factors** that let it hit several elements: **shared resources** (supply, ground, clock, reference, shared circuit blocks), **shared information inputs**, **environmental** coupling (thermal, EMC, humidity), and **systematic** ones (same part, same design, same process). ISO 26262-9:2018 groups initiators into seven classes (names in the paid text; also detailed for semiconductors in ISO 26262-11) |
| D2 | USPTO 11755802 (detecting shared resources and coupling factors) | Automating the search: list every net and block that two supposedly independent paths both touch, then judge each |

Applied here: for each element both lines touch, ask **"can one fault in it move both lines the same way?"** and **"what bounds or catches it?"**

## 2. The sweep (rev 1.1)

| # | Coupling factor | Shared by VT3 and VT6? | Same-direction failure | Bound / detection today | Status |
|---|---|---|---|---|---|
| C1 | **Overlay rail +5V0_A** (both line quads) | Yes | Fast collapse drags both outputs low for the relay release time | UV supervisor, then ~7 ms relay release | **Gap: docs/82** (options R1a–R1d; docs/84 PhotoMOS) |
| C2 | **Board ground** (six J1 GND pins, one harness) | Yes | Total loss drags both lines up, current into the EPS inputs | Ground-offset monitor, relay release | **Gap: docs/83** (two independent ground wires, hard disengage) |
| C3 | Command stage (DAC, DCMD, DCMD_SEL, VMID_A) | Yes, by design (in-phase overlay, SM-06) | A railed buffer shifts both lines | **Bounded by k = 0.110** in each summer (SM-05): at most Δmax | Covered (docs/04 §6, R2) |
| C4 | 3V3_A as VMID and DAC reference | Yes | Reference error scales Δ | **Correction (docs/86):** in rev 1.1 they are **not** ratiometric: VMID follows 3V3_A, the DAC uses the MCU's internal VREFHI. A few-mV in-phase Δ offset at zero command | **Open: docs/86** (software trim Z2, then VDAC = 3V3_A at the next revision) |
| C5 | Relays K1, K2 (each DPDT carries both lines) | Yes, by design | Stuck in the NO position passes the overlay on both lines | Only matters with Δ ≠ 0; key-on proof test (SM-09), two relays in series | Covered |
| C6 | Op-amp type and package (same TLV9064 part on both lines, one quad per line) | Systematic only | Same offset drift with temperature on both summers | Offset and drift are mV-class, inside the docs/43 budget | Covered (budget) |
| C7 | PCB contamination / leakage (docs/47) | Possible | A leakage path from a rail to both EPS-side nodes | Conformal coat; **routing** decides: keep VT3 and VT6 EPS-side traces apart from each other's rails and from +5V0_A | **Check at layout:** add a rule "no rail trace runs between or alongside both EPS-side nodes" |
| C8 | EMC pick-up (docs/27, 81) | Yes, both lines run together | Common-mode pick-up **is** in phase, so it reads as torque | 1 MΩ/100 pF taps, harness twisting, ADC oversampling (docs/81) | Partly covered; measure at full assist (docs/81 A3) |
| C9 | J1 pin adjacency (19 VT3_EPS, 20 VT3_SNS, 21 GND, 22 VT6_SNS, 23 VT6_EPS) | No line-to-line neighbours; GND separates the lines | A short or water bridge stays within one line or goes to GND | Pin order (R1 note in `design.py`) | Covered |
| C10 | Torque-line ESD diodes | No: one series pair per line (F18) | — | — | Covered |
| C11 | Hold caps and R4 bypass | No: one per line | Open wire runaway is per line (docs/69) | docs/69 F1–F3 | Separate item, not a line-to-line coupling |
| C12 | Shared information: key-on zero, SAS, VSP, CAN command | Yes | A wrong zero or a wrong command moves the **expected** value for both | Zero plausibility (docs/77), E2E (docs/44), speed plausibility (docs/30); the k bound still caps Δ | Covered by C3's bound |
| C13 | Same firmware in both channels' Δ calculation | Yes (systematic) | Both channels accept the same wrong Δ | CH-C guard has no software (SM-15); diverse MCUs and compilers | Covered |
| C14 | The sensor itself and Vcc2 (OEM) | Yes | Stock behaviour (docs/77 recall case) | Outside Icarus; zero plausibility | Outside the element |

## 3. Result and proposal (user's review)

- **Two R1 gaps** (C1, C2), both found in the last two rounds; both have the same exposure: the relay release time. docs/84's PhotoMOS cut-off would close both.
- **One layout rule** to add (C7).
- Suggest replacing docs/04 §6's channel table with **two tables**, channel-to-channel and **line-to-line**, carrying C1–C14, and re-running the FMEDA with C1 and C2 as direct, both-line modes (docs/82 R1a).

## Sources

- DVCon, [ISO 26262 DFA using PSS (paper)](https://dvcon-proceedings.org/wp-content/uploads/iso-26262-dependent-failure-analysis-using-pss.pdf), [presentation](https://dvcon-proceedings.org/wp-content/uploads/iso-26262-dependent-failure-analysis-using-pss-presentation.pdf); SemiEngineering, [DFA for safety-critical IP and SoCs](https://semiengineering.com/dependent-failure-analysis-for-safety-critical-ip-and-socs); Synopsys, [importance of DFA (white paper)](https://www.synopsys.com/resources/importance-of-dependent-failure-analysis-for-safety-critical-ip-and-socs-white-paper.html); [Springer chapter (via Unpaywall)](https://unpaywall.org/10.1007%2F978-3-319-97925-0_27); TÜV SÜD, [functional safety course outline](https://www.tuvsud.com/en-us/store/academy-us/cad/transportation-industry/safety/36-34-23-0012)
- USPTO, [11755802 detecting shared resources and coupling factors](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11755802)
- Repo: `hardware/gen/design.py` rev 1.1 (J1 pin order, torque ESD, relays, hold caps, R4, summers, supplies); docs/04 §6, 06, 14 (R1, R2), 27, 30, 43, 44, 47, 69, 77, 81, 82, 83, 84
