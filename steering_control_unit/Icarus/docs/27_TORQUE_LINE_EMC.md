# 27: EMC on the torque-sensor lines

Desk research, 2026-11-18 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Doesn't affect Δmax or the FTTI.** It feeds the overlay layout (gate G3) and a later EMC test plan; nothing here changes a design value.

## 1. Findings

| # | Source | Finding |
|---|---|---|
| E1 | ISO 11452-4 (bulk current injection) via In Compliance, ATEC, EMC Directory | BCI injects RF current into the whole harness through a clamp; closed-loop runs to a target current (commonly cited as up to 100 mA in OEM specs; the standard's table wasn't readable) or 4× the calibration power |
| E2 | Coenen (EMCMCC), *Automotive RF immunity test set-up analysis* | A **floating, high-impedance sensor input** picks up the largest induced voltages under BCI, e.g. 100 mA into a 20 pF sensor at 3 MHz: these are the inputs that need filtering |
| E3 | Politecnico di Torino paper on current-sensor immunity | A galvanically isolated sensor still failed BCI through electric-field coupling from the injected harness current; fixed with an **RC filter between the sense element and the amplifier input** |
| E4 | EPS motor-drive patents (US 7463006, US 7339346, US 10608622, US 11511795) | EPS motors are PWM-driven at about **20 kHz** (lower is audible, higher costs heat and radiated noise). Harmonics and hard edges dominate emissions; spread-spectrum PWM is a mitigation |
| E5 | HBM torque-measurement note | Analog torque signals are "extremely prone to noise in a PWM environment" |

## 2. What this means for Icarus

- **The Insight's VT3/VT6 are analog lines run next to a 20 kHz, tens-of-amps motor bridge** (EPS connector A sits beside B). Icarus taps them through 1 MΩ, which makes its taps the **high-impedance inputs E2 warns about.** The 100 pF after each 1 MΩ (τ = 100 µs, about 1.6 kHz) attenuates 20 kHz by ~12× and RF by far more: a sensible first filter. Keep the 100 pF at the op-amp pin, not at the connector, so the 1 MΩ is the series element (E3's placement).
- **The overlay output (100 Ω into the EPS) is low-impedance and much less sensitive.** The risk there is the opposite: Icarus radiating its own switching (the safety PMIC's buck) onto lines that run into the EPS. Keep the 6 V buck loop away from the summer outputs (layout rule for G3).
- **Bench check already possible:** the 2026-11-15 captures showed under 1 mV of NEP crosstalk and 5–6 mV rms noise at rest (docs/14 §2.1). Repeat at full assist (motor current flowing) to see the 20 kHz pick-up; the Hantek at 800 Sa/s can't see 20 kHz, so use a faster scope setting or a short burst capture.
- **Formal EMC tests** (BCI, ISO 11452-4; conducted transients, ISO 7637-2; emissions, CISPR 25) belong to the release plan, not the bench phase. Add them to docs/10's verification list when the rev 2.0 board exists.

## Sources

- ISO 11452-4: [ISO 11452-4:2020 (iTeh)](https://iteh.es/catalog/standards/iso/1ec56edc-dfb1-4c55-b4ba-d88bfd293a56/iso-11452-4-2020), [ATEC overview](https://atecorp.com/compliance-standards/iso/iso-11452-4-2020), [In Compliance, BCI methods](https://incompliancemag.com/bulk-current-injection-bci-substitution-method-and-closed-loop-method-with-power-limitation/), [EMC Directory](https://emc-directory.com/community/what-is-the-bulk-current-injection-bci-test-how-is-it-performed-emc-standards-related-to-the-bci-test)
- Coenen, [Automotive RF immunity test set-up analysis](https://interferencetechnology.com/automotive-rf-immunity-test-set-up-analysis-why-test-results-cant-compare/)
- [Politecnico di Torino, current-sensor RF immunity](https://iris.polito.it/retrieve/handle/11583/3003260/933520)
- EPS PWM patents: [US 7463006](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7463006), [US 7339346](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7339346), [US 10608622](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10608622), [US 11511795](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11511795)
- HBM, [Measuring torque ripple in electric machines](https://www.hbm.com/9708/measuring-torque-ripple-in-electric-machines/)
