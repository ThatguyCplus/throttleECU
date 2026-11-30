# 83: Ground offset and lost ground

Circuit analysis plus research, 2026-11-20 (research loop; queue empty). docs/14 R3 reads the torque lines against the T/S GND tap, and `design.py` has a ground-offset monitor (TSGND tap, 10 k + 1 MΩ to mid-rail, E17 in the FMEDA). No doc analyses what a **ground offset** does to the overlay itself, or what happens if Icarus **loses its ground while engaged**. **§3 finds a lost-ground case that drives both lines the same way until the relays release: an R1 / SG1 question for the user's review.** *Analysis on the rev 1.1 schematic, not a measurement.* No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| G1 | ISO 16750-2:2023 contents (iTeh, DIN); Intertek summary | The electrical-loads part has a **ground reference and supply offset** test (4.8) and **open-circuit tests** (4.9), now split into a single static interruption and **bursts** of interruptions. The intent: a lost or shifted ground mustn't drive the device into an unsafe state or a wrong output. Test levels are in the paid text |
| G2 | ST AN6592 (48 V CAN ESD) | A **ground loss can drag signal lines toward the supply voltage**, so protection on those lines must tolerate more than the nominal signal voltage |
| G3 | USPTO 9678135, 10794947, 11762036 | Production ECUs **detect loss of ground** (comparing currents in redundant ground wires, or watching a module's ground against a reference) and **block reverse current** paths that would otherwise flow out through other pins |
| G4 | TI TPS1HC100-Q1 data sheet | Smart high-side switches turn their output **off on loss of ground**, device or module |
| G5 | `EPS_PINOUT.md` | T/S GND (B9) and SG (B7) are tied to the EPS ECU's ground internally |

## 2. Static ground offset: the overlay cancels it

The summer's weights (`design.py`: RAW through 10 k, DCMD through 90.9 k, VMID through 10 k, feedback 1.1 k) give exactly

  OVL = RAW + 0.110 · (DCMD − VMID)

RAW is a follower of the sensor-side line, so it's an absolute voltage whatever Icarus's ground is. DCMD and VMID are **both** referred to Icarus's ground, so an offset Vg between Icarus ground and the EPS ground **cancels in the difference**. **A steady ground offset doesn't move the applied Δ.** It does shift what the MCUs **read** (RAW, EPS, the zero), which is why SW-03 subtracts the TSGND reading (R3).

**One refinement (dynamic offset):** EPS motor current (tens of amps) returns through the car's grounds, so the offset can move with assist and carry the 20 kHz ripple of docs/81. Sample TSGND **in the same ADC burst** as VT3/VT6 (docs/81 A1) and subtract per sample, not from a slow average. SM-08's EPS − RAW difference already cancels it, since both are read against the same ground.

## 3. Lost ground while engaged

Icarus's ground reaches the car through **six GND pins** on the AMPSEAL (2, 11, 13, 14, 18, 21) in the Y-harness. Losing **one** is harmless. Losing **all of them** (harness ground wire or its eyelet, connector partly unmated, a broken splice) while engaged would play out like this:

1. **Coil current has no return**, so K1 and K2 start to release (good). The board's 5 V and 3.3 V rails are still made relative to the floating ground, so the circuits keep working. The ground floats **up** toward VBAT as the board's ~100 mA load looks for a way home.
2. The paths home are the car-facing pins: the summer outputs through **100 Ω and the still-closed NO contacts into the EPS inputs**, the CAN transceivers, and the 10 k protected inputs. The summer outputs sit a few volts above the floating ground, so **both EPS lines are dragged up together**, toward or past the top of the range (> 3.8 V), for up to the ~7 ms relay release (docs/24, docs/82).
3. Much of the board current may flow **into the EPS ECU's torque inputs** during that window: a possible stress on the EPS input (G2), not only a signal error.
4. After release, only the 1 MΩ taps connect Icarus to the torque lines: ≤ ~12 µA into a low-impedance sensor output, harmless.

So a total ground loss is another **in-phase, both-lines** fault for a few milliseconds, like the rail collapse in docs/82, but upward. Its likelihood is low with six pins, but the harness and connector are the parts most exposed to vibration (docs/75).

## 4. Options (for the user's review)

| # | Option | Effect |
|---|---|---|
| L1 | **Two independent ground wires** from the Icarus harness, to two separate ground points (e.g. the EPS ECU ground at connector B and a nearby body ground), not one wire split into six pins | Makes a total loss need two independent failures |
| L2 | **Lost-ground detection** (G3): the ground-offset monitor already sees the TSGND tap fall far below the board ground; make a large offset (e.g. > 0.5 V) an **immediate disengage** in both channels, and check it in hardware (CH-C) too | Cuts the exposure to the relay release time; it can't make release faster |
| L3 | **Limit current into the EPS inputs** during a fault: clamp diodes from each OVL output to the TSGND reference or a series resistor larger than 100 Ω | Protects the EPS input; a larger series resistor costs accuracy into the EPS input load (measure the EPS input resistance first, docs/24) |
| L4 | Add **ISO 16750-2 style tests** to the bench plan (docs/58): ±1 V ground offset (level to confirm in the standard) and a ground-wire interruption while engaged, with the EPS lines scoped | Checks §2 and §3 on the real board; the interruption test needs the same approval as docs/82 R1d, because it moves the lines outside the DAC rig's bound |

## Sources

- ISO 16750-2: [2023 (iTeh)](https://iteh.es/catalog/standards/iso/6ba3ffbe-bac2-4715-bdae-3e78e92681e5/iso-16750-2-2023), [2012 (iTeh)](https://iteh.es/catalog/standards/iso/c358b22d-1e13-434e-b255-c206671dcbae/iso-16750-2-2012), [DIN 2023 contents](https://www.din.de/de/mitwirken/normenausschuesse/naautomobil/veroeffentlichungen/wdc-beuth:din21:370900184/toc-3481378/download), [Accuris preview](https://store.accuristech.com/aga/products/preview/2569259), [Intertek summary](https://w3inte.intertek.ch/automotive/standards/iso-16750-2/), [EMC Shop test equipment](https://theemcshop.com/iso-16750-2-test-equipment)
- ST, [AN6592 48 V CAN ESD protection](https://www.st.com/resource/en/application_note/an6592-48-v-can-data-lines-enhanced-esd-protection-stmicroelectronics.pdf); TI, [TPS1HC100-Q1 loss of GND](https://ti.com/document-viewer/lit/html/SLVSFI1A/GUID-60818A4A-AA48-4A82-BCB4-1BBF030E0BD0)
- Patents: [USPTO 9678135](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9678135), [10794947](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10794947), [11762036](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11762036)
- Repo: `hardware/gen/design.py` rev 1.1 (J1 pinout, summer weights, TSGND monitor); `data_capture/EPS_PINOUT.md`; docs/14, 24, 58, 75, 81, 82
