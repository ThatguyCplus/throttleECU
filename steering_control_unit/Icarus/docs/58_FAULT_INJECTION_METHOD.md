# 58: Fault-injection method for the Icarus bench (docs/14 phase 6)

Desk research plus a test list, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`). Turns the FMEDA's diagnostic-coverage claims into bench tests. **Doesn't change Δmax; it's how the FTTI and reaction-time claims get verified**, so the test list and pass criteria are for the user's review. Layout items in §3 feed gate G3.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| J1 | ISO 26262-4 as summarised by an E3S 2024 paper and Pickering/NI material | Part 4 expects faults to be verified at hardware/software integration and system level; **fault injection is the way to demonstrate diagnostic coverage** |
| J2 | NI white paper, *Using fault insertion units* | The minimum fault set: **open circuit at each connection, short pin-to-pin, short to ground or power, and resistive faults**; shorts can be adjacent-pin or any-pin to mimic harness damage |
| J3 | Pickering (SAE 2017 article, PXI paper) | Fault-insertion units sit between the tester and the ECU: a relay per line opens it (or cycles it for an intermittent), fault buses short lines to power, ground or each other, and resistors give partial faults; automated switching beats patch cables |
| J4 | USPTO 10467363 (fault simulation system) | Same structure in patent form |

## 2. Test list for Icarus (top FMEDA faults, rev 1.1)

Pass criterion for every direct fault: **pass-through (both relays released) within the reaction budget (≈ 13 ms, docs/46), applied overlay never beyond Δmax + tolerance, no EPS DTC that wouldn't have occurred without Icarus**. Measure with the Hantek on VT3/VT6 EPS-side, a coil node, and the guard trip line, triggered on the injection.

| # | Fault | How to inject | Expected detection |
|---|---|---|---|
| I1 | VT3 summer output railed high / low | Short OVL3 test pad to +5V0_A / GND through 10 Ω | SM-08A/B, SDIF guard; relays drop |
| I2 | Shared VMID or DCMD buffer railed | Short VMID_A / DCMD_A pad to +3V3_A or GND | Both lines shift ≤ Δmax (R2); readbacks see an uncommanded Δ |
| I3 | DAC stuck at full scale | Firmware forces DAC to max while commanding 0 | CH-B's expected Δ disagrees (SM-08B, SM-20) |
| I4 | **Open sensor-side wire** (docs/54 F5) | Relay or switch in VT3_SNS on the breakout, open while engaged | Today: may not be detected. With the docs/54 fixes: range, rate or noise-floor check |
| I5 | Sensor wire resistive (fretting) | 1 kΩ, 10 kΩ, 100 kΩ in series in VT3_SNS | SDIF trips when the one-line shift exceeds ε |
| I6 | One relay coil switch shorted | Jumper across the high-side FET | Key-on test T13 flags it; while engaged, the other switch still drops the coil |
| I7 | Relay contact stuck (simulated) | Hold K1 mechanically or wire NO to COM | T14 blocks engagement; while engaged, K2 still restores pass-through |
| I8 | CAN command corrupted, frozen, missing | Bench CAN tool: bad CRC, repeated counter, stop sending | Ignore / ramp-out at 50 ms / disengage at 200 ms (docs/44) |
| I9 | MCU hang | Debug halt on CH-A, then CH-B | PMIC Q&A watchdog drops ENDRV; the other channel drops its switch |
| I10 | Supply out of range | Pull +5V0_A down via a resistor; lift VBAT to 17 V | PMIC monitors drop ENDRV; VBAT window ends engagement |
| I11 | Driver override | Spring-scale torque on the lever (docs/51) above T_override | Ramp-out within 200 ms (FSR-06) |

## 3. Layout needs (gate G3)

- **A test pad on every node in the list** (OVL3/6, VMID_A, DCMD_A, coil nodes, SDIF, GTRIP), 10 Ω-friendly, away from the 1 MΩ guard rings (docs/47).
- **Zero-ohm series links** in VT3_SNS and VT6_SNS on the board, so I4/I5 can be injected without cutting the harness.
- A **trigger output** from each MCU (spare GPIO) toggled when the safety ISR detects a fault, to time the reaction on the scope.
- A small **fault-insertion breakout** on the bench (relays on the four torque lines, J3) rather than patch cables; the bench stim wing's relays (`bench_stim_wing`) could do part of it.

## Sources

- NI, [Using fault insertion units (FIUs) for electronic testing](https://www.ni.com/en-us/innovations/white-papers/09/using-fault-insertion-units--fius--for-electronic-testing.html)
- Pickering: [Automating ECU testing (SAE 2017)](https://pickering.evance.me/portal/web/256/content/pdf/Articles/automating-ecu-testing-sae-may17.pdf), [PXI fault insertion and sensor simulation](https://pxisa.org/wp-content/uploads/2022/10/pxi-based-fault-insertion-and-sensor-simulation-in-electronic-test-mar22.pdf), [automated fault insertion in HIL](https://www.pickeringtest.com/en-us/resources/videos-webinars/automated-fault-insertion-hardware-in-the-loop-simulation), [automating fault insertion tests](https://pickeringtest.com/resources/success-stories/automating-fault-insertion-tests-to-improve-software-quality)
- [E3S 2024 paper on fault injection](https://www.e3s-conferences.org/articles/e3sconf/pdf/2024/58/e3sconf_net-lc2024_02014.pdf); [USPTO 10467363](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10467363)
- Icarus: docs/12 (self-tests), 44, 46, 47, 51, 54; `safety/element_model.py`
