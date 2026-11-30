# 43: Overlay accuracy budget: can the two lines stay matched?

Desk research and a calculation, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Checks whether the rev 1.1 overlay (docs/06 R9) can meet the provisional ε_diff = 15 mV (docs/14 R5, FSR-03). **Doesn't change Δmax or the FTTI**; it bears on the readback thresholds, so the user should review §3.

## 1. Inputs

| # | Source | Value |
|---|---|---|
| B1 | TI SBOS966H, TLV9064-Q1 | Input offset **±0.3 mV typ, ±1.85 mV max at 25 °C, about ±2 mV over −40 to 125 °C**; drift about 0.5 µV/°C. TI's E2E note: drift plots aren't guaranteed limits, guard-band them |
| B2 | rev 1.1 overlay (`hardware/gen/design.py`) | Per line: 1 MΩ tap → follower (one op-amp), then a summer (one op-amp) with 10 k / 90.9 k / 10 k / 1.1 k, all **0.1 %** |
| B3 | F28004x errata (SPRZ439H) | The buffered DAC's offset spec only holds if the DACTRIM register is loaded; left at zero, offset error is degraded. **Firmware must load the trim** |
| B4 | Bench (docs/14) | The healthy sensor pair stays within **±13 mV** of its own mean difference |

## 2. Calculation (rev 1.1 circuit, zero command, 2.55 V input)

| Case | Per-line error | VT6 − VT3 difference |
|---|---|---|
| Worst case: both op-amps at ±1.85 mV, all four resistors at their 0.1 % corners | **4.3 mV** | **8.5 mV** (lines at opposite corners) |
| Monte Carlo, 100,000 boards (resistors uniform in 0.1 %, offsets normal, 3σ = 1.85 mV) | — | **0.9 mV median, 3.4 mV at 99 %, 5.0 mV at 99.99 %** |
| Same worst case with 0.05 % resistors | 4.1 mV | 8.2 mV |
| Same worst case with 0.02 % resistors | 4.0 mV | 8.0 mV |

- **The op-amp offsets dominate**, not the resistors: the summer's ratios make the raw-signal gain almost exactly 1, so 0.1 % parts are already enough; tighter resistors buy almost nothing.
- **Shared parts cancel:** VMID, DCMD and DCMD_HALF feed both summers identically (rev 1.1), so their errors move both lines together and don't appear in the difference. That's a side benefit of the in-phase design.
- **Temperature adds about 0.07 mV** per op-amp over the full range (B1): negligible.

## 3. What it means

- **The budget closes:** worst-case 8.5 mV of added VT6 − VT3 mismatch, against the 15 mV provisional ε_diff and the EPS's own unknown limit (docs/19). Typical boards add about 1 mV.
- **But Icarus adds its mismatch on top of the sensor's own** (±13 mV, B4): a check that compares the EPS-side difference with the sensor-side difference (SDIF does exactly this) sees only Icarus's 8.5 mV worst case. A check against an absolute difference threshold would see up to ~21 mV. **Keep SDIF relative to the sensor side**, as designed.
- **Not in this budget:** the 100 Ω output resistors against the EPS input resistance (docs/24, unmeasured: if the two EPS inputs differ, the drop differs); and the EPS-side readback buffers' own offsets, which set how small a mismatch the readback can *detect* (also ~±2 mV each). Both are measured at bench phase 2.
- **Firmware note:** load the DAC trim (B3), and store each board's measured SDIF at Δ = 0 at end-of-line as a reference.

## Sources

- TI, [TLV9064-Q1 datasheet SBOS966H](https://www.ti.com/lit/gpn/tlv9064-q1) ([electrical characteristics](https://www.ti.com/document-viewer/lit/html/SBOS966H/GUID-84E19297-96F8-4032-9624-777B8BA48D26)); TI E2E, [TLV9064 maximum Vos drift](https://e2e.ti.com/support/amplifiers-group/amplifiers/f/amplifiers-forum/1374226/tlv9064-the-maximum-vos-dt-and-the-auto-vos-zero-tech)
- TI, [F28004x errata SPRZ439H, buffered DAC trim](https://www.ti.com/document-viewer/lit/html/SPRZ439H/GUID-EFF5713E-DB00-4719-A136-ED30F59A30C7)
- Analog Devices, [Calculating the error budget in precision DAC applications](https://www.analog.com/en/resources/technical-articles/calculating-the-error-budget-in-precision-dac-apps.html)
- Circuit: `hardware/gen/design.py` (rev 1.1 overlay sheet); bench numbers: docs/14 §2.1
