# 53: CR-02 draft: document changes the research supports

Draft change request, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). **Nothing below is applied.** Each line is a proposed edit to a controlled document; the user approves or rejects it line by line. Items that touch Δmax or the FTTI are marked ⚠ and need the user's review in any case.

## 1. Proposed edits

| # | Document | Change | Basis | Needs |
|---|---|---|---|---|
| C1 | `04` §4 timing table | Relay release "≤ 5 ms" → **"≤ 7 ms incl. contact bounce"**; total reaction ≈ 13 ms | docs/24, 46 | Approval |
| C2 | `03` FSR-05, `04` SW-01/SM-07 | Add a **firmware slew limit: ≥ 1.0 s (or 1.5 s) from zero to Δmax**; the RC (SM-07) stays the hardware backstop for a stuck fast path | docs/21, 45 | ⚠ choose 1.0 or 1.5 s |
| C3 | `03` new FSR | **Hands-on monitor** (ASIL B, for HE8): torque below a threshold for 15 s → warning; 60 s → ramp-out, no re-engage until hands are back. Threshold set after G1 and the drift test | docs/25, 32, 39 | ⚠ decision U2 |
| C4 | `04` SW-02 | Add engage preconditions: **EPS lamp (WLP) off and RT+ on for a settle time**; VSP and CAN speed agree within 10 % with a **≤ 100 ms** debounce while engaged; SAS valid (checksum, 40 ms timeout, range, frozen check) as plausibility only | docs/30, 31, 41 | Approval |
| C5 | `03` FSR-15, `05` | Driver warning: **lamp + piezo buzzer**, both channels can sound it; fault disengage = lamp + chime | docs/35 | Decision U3 |
| C6 | `12` §5 | Add **M11: passenger-side disengage** in series with M1 in the coil return | docs/36 | Decision U4 |
| C7 | `04` SW-01 | Command frame: **E2E Profile 11 style** (CRC-8 0x1D over a hidden Data ID, 4-bit counter), 100 Hz, ramp-out at 50 ms without a valid frame, disengage at 200 ms | docs/44 | ⚠ decision U9 (timeout feeds the FTTI budget) |
| C8 | `02` §4 notes | Record: lateral drift alone allows an FTTI near 350 ms; 100 ms is kept on the NHTSA basis; normal-operation envelope ISO 11270 (3 m/s², 5 m/s³); stuck-fault hands-off target ≤ 2 m/s² | docs/22, 45 | ⚠ review |
| C9 | `14` §5 | Add bench rules: **erase codes only with the real sensor straight through**; DAC-rig firmware requirements R1–R9; optional wider network (±0.5 V) for one sweep after G1 | docs/42, 48, 50 X1 | Decision U12, U15 |
| C10 | `11` §4.1 | Mark the speed-stage cut **provisional until phase 3** (assist vs speed and VSP loss) | docs/40, 52 | ⚠ review |
| C11 | `hardware/README.md` layout rules | Driven guard rings on 1 MΩ taps; creepage netclass for tap nets; clean, check SIR, then coat | docs/47 | Decision U13 |
| C12 | `data_capture/EPS_PINOUT.md` | Fix the VSS pulse count after the GPS run (currently contradictory) | docs/30 | After measurement |
| C13 | `10` or a new verification plan | Add formal EMC tests for release (ISO 11452-4 BCI, ISO 7637-2, CISPR 25) | docs/27 | Approval |
| C14 | Firmware notes (`12`, future HSI) | Load the F28004x DAC trim; store per-board SDIF at Δ = 0; never adjust the zero while engaged; re-zero at key-on and when straight | docs/32, 43 | Approval |

## 2. Not in CR-02 (wait for measurements)

Δmax and the summer values (G1, G2), ε_diff (phase 5), hold capacitor and bypass resistor (phase 2e), override and hands-on thresholds (G1 + drift test), the load-dump design (decision U5).

## 3. How to apply

Once the user marks each line approved, apply them in one commit titled "CR-02", update `docs/06` with a finding and recommendation pair, re-run `safety/analyze.py` if any mechanism changed, and update `HANDOFF.md`.
