# 69: Open sensor wire while engaged, in depth (follow-up to docs/54 F5)

Circuit analysis plus research, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). **This corrects docs/54 and finds a worse mechanism: SG1-relevant, needs the user's review before the overlay schematic is frozen.** No design value changed.

## 1. Research

| # | Source | Finding |
|---|---|---|
| O1 | TI PGA302 sensor-interface data sheet, open-wire diagnostics table | The standard method: a **pull-up or pull-down on the sensor output line** drives an open wire into an error band the ECU recognises; the data sheet gives the maximum pull values that still allow detection |
| O2 | USPTO 6208043 (fault error generation in sensors) | Same idea: an output loading resistor pulls an open connection into the error band |
| O3 | HP Academy, Link ECU forum | Every pull costs accuracy: "the stronger you pull … the larger the effect on accuracy"; a weak internal pull-down takes ~2 s to show an open input |

## 2. Correction to docs/54 option 1

docs/54 suggested a 10–22 MΩ pull-down **on the tap node after the 1 MΩ**. That node feeds the overlay path (follower → summer → EPS), so the pull-down would form a divider with the 1 MΩ and scale every torque signal the EPS sees: 1 MΩ against 10 MΩ is a **9 % gain error, about 230 mV at 2.5 V**, far past the assist dead band. **That option is wrong; withdraw it.**

## 3. The worse mechanism: positive feedback through the 100 kΩ bypass (R4)

When engaged, the EPS input is driven by the summer (OVL, through 100 Ω and K1/K2 NO), and the 100 kΩ bypass R4 connects **VT_SNS to VT_EPS** (`design.py`, relays sheet, R4, kept so a relay contact opening doesn't float the EPS input). If the sensor-side wire opens:

- VT_SNS is then held only by R4, so **VT_SNS ≈ VT_EPS = OVL**;
- the tap reads VT_SNS: **RAW ≈ OVL**;
- the summer outputs **OVL = RAW + kΔ**.

That is a loop with **gain ≈ 1 that adds kΔ every pass**: no finite steady state for Δ ≠ 0. The node ramps (time constant set by the 1 MΩ / 100 pF tap and R4, sub-millisecond to milliseconds) until the summer hits a rail. On the way the EPS sees a fast sweep **through the whole assist range** (the cliff is 0.6–0.7 V from centre), then likely an out-of-range code. Icarus's own checks don't see it: EPS − RAW stays equal to kΔ, so **SM-08A/B and the SDIF guard read "correct"**. With Δ = 0 the loop is neutrally stable and wanders.

*This is analysis on the rev 1.1 schematic, not a measurement.* It should be reproduced on the bench with the overlay board (docs/58 test I4).

## 4. Options (for the user's review)

| # | Fix | Effect | Cost |
|---|---|---|---|
| F1 | **Pull-down on VT_SNS itself** (sensor side of the 1 MΩ, same place the EPS's own pull-down would be in pass-through), e.g. 47 kΩ | Loop gain becomes Rp / (Rp + R4) = 0.32 for 47 k: stable. An open wire settles near 0 V (≈ 0.47 · kΔ), out of range at the EPS **and** at Icarus's RAW range check. Matches the O1/O2 practice | Loads the sensor by ~50 µA; acceptable only if the sensor's output impedance is low (measure, docs/14 phase 2e). Value to match the EPS's own input load once measured |
| F2 | **RAW range and rate checks** in both channels (docs/54 option 2) | Catches the runaway as it leaves 1.0–4.0 V or exceeds a physical slew (bench peak 24 V/s, docs/14) | Firmware only; reacts after the EPS has seen part of the sweep, so it's a second layer, not the fix |
| F3 | Rethink R4: connect it **only in pass-through** (switched by the relay itself, e.g. through spare contacts), or replace it by a pull to the measured centre | Removes the loop path while engaged | Uses relay contacts or a redesign of the R4 idea (docs/06 R4) |

**Suggested:** F1 + F2, with F3 evaluated at the schematic stage. Add the mechanism to `docs/06` as a finding and to the FMEDA (the tap/R4 elements' "open sensor line" mode becomes a direct fault).

## Sources

- TI, [PGA302 data sheet, open-wire diagnostics](https://www.ti.com/document-viewer/lit/html/SLDS216B/GUID-8BC59712-9897-4152-A8CF-DB71847D92FD)
- [USPTO 6208043, fault error generation in electronic sensors](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6208043)
- HP Academy, [pull-up resistors explained](https://www.hpacademy.com/technical-articles/simple-but-crucial-pull-up-resistors-explained/); [Link ECU forum, fault detection](https://forums.linkecu.com/topic/16134-fault-detection-system/); [Analog sensors (Automotive Tech Info)](https://automotivetechinfo.com/wp-content/uploads/1991/02/Analog-Sensors.pdf)
- Repo: `hardware/gen/design.py` rev 1.1 (1 MΩ taps, summers, R4 100 kΩ bypass); docs/14, 54, 58
