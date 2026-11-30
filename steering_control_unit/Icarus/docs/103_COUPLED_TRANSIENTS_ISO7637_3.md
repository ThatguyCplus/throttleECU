# 103: Transients coupled into the torque lines from neighbouring wires (ISO 7637-3)

Research plus reasoning on the rev 1.1 schematic, 2026-11-20 (research loop; queue empty). The EPS connectors sit **on the wiper sub-harness** (`EPS_PINOUT.md`). docs/23 and 56 cover transients on the **supply**, and docs/27 covers RF pick-up from the EPS motor. No doc covers **switching transients coupled from neighbouring wires** into the signal lines, which is what ISO 7637-3 tests. **Doesn't change Δmax or the FTTI.** The main effect is spurious, latching guard trips (availability). The routing and test proposals in §3 are for the user's review.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| T1 | ISO 7637-3:2016 (ISO page; confirmed 2022), DIN contents, ANSI preview of the 2007 edition | Electrical transient transmission by **capacitive and inductive coupling via lines other than supply lines**. Three bench methods: capacitive coupling clamp, direct capacitive coupling, inductive coupling clamp. A **slow** pulse (2a, from inductive loads) and **fast** pulses (3a/3b, from relay contact bounce and switching arcs). Severity levels sit in the informative Annex B. 12 V and 24 V systems in the 2016 edition |
| T2 | SAE 962147 (wiper systems); USPTO 9623841 (wiper motor control) | Wiper motors release energy at switch-off. A **turn-off transient** occurs when the blade parks and the motor is stopped while energised; it damages parts on the same supply |
| T3 | SAE 2011-01-1009 (motor capacitance and transients) | A relay-switched motor's **contact bounce** produces sizeable current pulses on the vehicle bus; RFI capacitors contribute to the conducted energy |
| T4 | Hella service bulletin (Ford Galaxy wiper failure) | A wiper module failed from voltage spikes when the A/C clutch switched; the fix added a diode cable on the clutch, a reminder that an unsuppressed inductive load nearby is a real source |
| T5 | TI SLYP697 (motor-drive EMC) | **Separation** reduces capacitive crosstalk (PCB context, same physics in a harness) |

## 2. What it does to Icarus (rev 1.1)

| Node | Filtering | Fast pulses (3a/3b, ns–µs) | Slow pulse (2a, ~50 µs) |
|---|---|---|---|
| Sensor-side taps → MCUs and guard | 1 MΩ + 100 pF (τ = 100 µs) | Heavily attenuated | **Partly passes** (comparable time constant) |
| EPS-side line (summer output) | 100 Ω, 4.7 nF hold cap, op-amp output | Mostly absorbed | The op-amp recovers within µs |
| Torque-line ESD | Two 24 V diodes in series per line | Clamps large spikes | Same |
| MCU readbacks (SM-08) | Oversampled 1 ms ticks, 5 ms debounce (docs/81, 46) | Ignored | A single tick at most: ignored |
| **CH-C guard** (LM2901, 1.3 µs; trip latch) | Only the tap RC | Attenuated | **A coupled 2a pulse on both a sensor and an EPS line could cross a window for tens of µs and set the latch**, which holds until key-off (docs/88) |

- Through the summer, the EPS sees the same coupled pulse on the sensor line that it sees in the stock car; Icarus doesn't make that worse.
- The real exposure is the **guard**: it has no debounce, and its latch turns a 50 µs glitch into a disengage for the rest of the drive. That's safe, but repeated wiper or A/C-clutch-triggered trips would make Icarus unusable in rain.

## 3. Proposals (for the user's review)

1. **Routing:** run the Icarus Y-harness torque lines (VT3, VT6 with T/S GND) as a **twisted group, away from the wiper sub-harness power and motor wires**, and away from the blower and A/C clutch wiring, as far as the kick-panel space allows (T5).
2. **Guard filtering (next revision, design decision):** a small RC or a short digital-style **qualification time** (e.g. 100–200 µs) on the guard's trip input, well under the reaction budget, so a single coupled pulse can't set the latch. Weigh it against docs/87's window and docs/89's timing.
3. **Bench test, ISO 7637-3 style:** wrap a simple capacitive coupling (a foil sleeve or parallel wire run of known length) around the torque lines and drive it from a real wiper relay switching a wiper motor or a relay coil without suppression; log guard trips, SM-08 flags and EPS codes. Then repeat in the car with the wipers and A/C clutch cycling (V0 stage, pass-through and logging only).
4. **Note** in the safety case: a coupled-transient guard trip is a **safe, availability** event; count it in the field-trip log.

## Sources

- ISO 7637-3: [ISO 7637-3:2016](https://www.iso.org/standard/59603.html), [ISO committee page](https://committee.iso.org/standard/59603.html), [2007 edition](https://www.iso.org/standard/40581.html), [ANSI preview 2007](https://webstore.ansi.org/preview-pages/ISO/preview_ISO+7637-3-2007.pdf), [ANSI 2016 listing](https://webstore.ansi.org/Standards/ISO/ISO76372016), DIN contents ([1](https://www.din.de/de/mitwirken/normenausschuesse/naautomobil/veroeffentlichungen/wdc-beuth:din21:257603876/toc-2542013/download), [2](https://www.din.de/de/mitwirken/normenausschuesse/naautomobil/veroeffentlichungen/wdc-beuth:din21:101510539/toc-1378744/download))
- Wiper and motor transients: [SAE 962147](https://saemobilus.sae.org/papers/innovative-approach-increasing-life-reliability-functionality-safety-windshield-wiper-systems-962147), [USPTO 9623841](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9623841), [SAE 2011-01-1009](https://saemobilus.sae.org/papers/impact-motor-capacitance-vehicle-electrical-system-transients-2011-01-1009), [SAE 2006-01-0297](https://saemobilus.sae.org/content/2006-01-0297), [Hella bulletin](https://hella.com/tibi/bi/en/electrics/bi_en_electrics_ford_galaxy_failure_wiper_motor1.pdf), [TI SLYP697](https://ti.com/lit/SLYP697)
- Repo: `data_capture/EPS_PINOUT.md`; `hardware/gen/design.py` rev 1.1 (taps, ESD pairs, hold caps, guard); docs/23, 27, 46, 56, 81, 87, 88, 89
