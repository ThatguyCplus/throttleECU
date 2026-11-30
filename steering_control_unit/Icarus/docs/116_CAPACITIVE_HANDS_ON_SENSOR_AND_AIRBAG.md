# 116: A capacitive hands-on sensor on the Insight's metal-cored wheel, and the airbag risk

Research, 2026-11-22 (user question). docs/25 covers hands-on detection from the torque sensor only, and found it weak on smooth straight roads. This doc looks at adding a **rim capacitive sensor**: which chips exist, how to deal with the wheel's metal core, and how to do it without endangering the driver's airbag. **It doesn't change Δmax or the FTTI. A hands-on sensor would support assumption A6 and the HE8 controllability argument (docs/02, 25), so it is for the user's review.** Nothing ordered.

## 1. Chips you can buy (DigiKey, checked 2026-11-22)

| Part | What it is | Shield / metal core | Price, stock |
|---|---|---|---|
| **Infineon (ex-ams) AS8579** | Purpose-built steering-wheel **hands-on detection** IC, AEC-Q100 Grade 1, 5 V, SPI, SSOP24 | Measures **impedance and separates resistive from capacitive parts** (I/Q), which ams says works with **gloves and humidity**; supports shielding of cable and PCB | $5.18 (1 off), 500 in stock, Infineon part `AS8579-ASSM-SSOP24`. **MikroE HOD CAP Click (MIKROE-5719)** dev board $63, 1 in stock |
| **TI FDC1004-Q1** | 4-channel capacitance-to-digital converter, AEC-Q100, 3.3 V, I²C, 16-bit, VSSOP-10 | Two **active shield drivers (SHLD1/2)**; TI says to shield the CIN traces and any cable with SHLD. The shield focuses sensing to one side and rejects what's behind it | $5.26 (1 off), 3,864 in stock. FDC1004QEVM exists |
| **Renesas RAA2S4704** | Multi-channel impedance IC for hands-off detection, AEC-Q100, QFN24 | One channel measures, up to two drive a shield; Renesas' diagram ties the sensor's ground side to the **wheel skeleton** | Not checked on DigiKey |
| **Microchip HOD** (MCU with on-chip touch) | Uses the **heating wire of a heated wheel as the electrode** | — | Through Microchip sales; the Insight wheel isn't heated, so of little use here |

**Recommendation:** start with the **AS8579 Click board** for bench trials (it is the only part designed for exactly this job, and the I/Q measurement handles sweaty hands and gloves). The FDC1004-Q1 is the fallback: cheaper to integrate at 3.3 V on I²C, but you'd have to write the glove/humidity handling yourself.

## 2. The metal core

- The Insight's rim has a metal armature, bonded to the hub and so to the steering shaft and the car's ground. An electrode laid directly on it sees a **large, fixed capacitance to ground** and small change from a hand, and picks up noise through the core.
- The production fix (patents US 11299191, US 12700862; Renesas, TI notes) is a **three-layer wrap**: metal core (ground) → insulating layer → **shield electrode, driven at the sense signal** → thin insulator → **sense electrode** → cover. Because the shield follows the sense electrode, the core's capacitance cancels out and only the outer side (the hand) is sensed.
- Practical build for a test: copper or conductive fabric tape in two layers with Kapton between, under a stitched leather wheel cover; split the rim into 2–4 zones (left, right, top) so one hand is distinguished from two.
- Keep the chip **on the wheel**, close to the electrodes (TI's advice), so only power and data have to cross to the column.

## 3. The airbag (SRS): what the Insight manual says and what follows

From the Insight factory SRS and horn sections (local copy):

- **The driver airbag is fed through the cable reel (clockspring)**, by a 2P connector at the wheel and a 2P connector to the floor harness. The horn uses a separate **4P connector (dashboard harness B) on the same cable reel**. A misaligned reel "could cause an open in the wiring, making the SRS system and the horns inoperative." The reel must not be disassembled or greased.
- Before any work on the wheel: **ignition off, battery negative off, wait at least 3 minutes**, disconnect the driver's airbag 2P connector first, store the airbag **pad side up**.
- Testers: **digital multimeter only, ≤ 10 mA on the lowest ohms range**; never put a probe on SRS connector terminals or bridge them with a jumper. "A tester with a higher output could … cause accidental airbag deployment."
- Don't bump the SRS unit while the ignition is on or within 3 minutes of switching off.

What this means for a hands-on sensor:

1. **Never share a conductor with the airbag circuit**, not even the airbag's ground. The yellow 2P connectors and their wires are off limits.
2. **Getting signals off the wheel** is the real problem. Options, safest first:
   - **(a) Battery on the wheel, wireless out** (BLE or a 2.4 GHz link to Icarus's AUX node). Nothing goes through the cable reel. Cost: battery changes; wireless isn't acceptable as an ASIL path, but fine as a supporting signal.
   - **(b) Use a spare cable-reel track, if one exists.** The 4P horn connector may carry unused or cruise tracks; check by continuity at the column side with the **airbag disconnected**, never at the airbag connector. A spare track gives power and a 1-wire/LIN-style signal.
   - **(c) A cable reel with more tracks** from another Honda of the same era. Fitment unverified; it must be the right part for the SRS track's resistance, and replaced only per the manual's alignment procedure.
   - **Not:** your own slip ring or loose wire coiled in the column. It can snag the airbag reel and isn't tested for it.
3. **Nothing hard or heavy on the hub cover.** The airbag deploys through the centre pad's tear seam. Electrodes go **only on the rim**; electronics in the spoke trim or behind the wheel, never on the pad, where they'd become projectiles.
4. **Electrical coupling is a small risk, not zero.** The sense signal is a few volts at microamps, far below what fires a squib, but keep the sensor wiring away from the airbag wires in the hub and don't run it alongside them.
5. **Light check:** with the work done and the airbag reconnected, the SRS light must go off after the self-test. If it stays on, stop and read the code.

## 4. How it fits Icarus (for the user's review)

- A rim sensor gives an **independent** hands-on signal where docs/25's torque-only method is weak (straight, smooth roads, low torque). Use it as an **engagement permissive and a hands-off warning** (docs/25 §2: warn at 15 s, ramp out at 60 s), combined with the torque method, not as a replacement.
- Via option (a) it reaches Icarus as a non-safety AUX input; it can strengthen A6 but shouldn't carry an ASIL on its own.
- **Bench plan:** an AS8579 Click on an Arduino, a test wrap on a spare Insight wheel (not the car's), then measure baseline, one hand, two hands, gloved, and wet hands.

## Sources

- ams/Infineon AS8579: [ams product page](https://ams-osram.com/products/sensor-solutions/capacitive-sensors/ams-as8579-capacitive-sensor), [Infineon datasheet](https://www.infineon.com/assets/row/public/documents/24/49/infineon-as8579-datasheet-en.pdf), [DigiKey AS8579-ASSM-SSOP24](https://www.digikey.com/en/products/detail/infineon-technologies/AS8579-ASSM-SSOP24/29758329), [MikroE HOD CAP Click](https://www.digikey.com/en/products/detail/mikroelektronika/MIKROE-5719/20841256), [Electronics For You article](https://www.electronicsforu.com/tech-zone/tech-sensors/accurate-presence-detection-using-automotive-capacitive-sensor)
- TI FDC1004-Q1: [datasheet SNOSCZ4A](https://ti.com/document-viewer/lit/html/SNOSCZ4A), [active shielding note SNOA926](https://ti.com/lit/pdf/SNOA926), [door-handle note SNOAAA5](https://www.ti.com/document-viewer/lit/html/SNOAAA5/GUID-0DD822B1-9AC9-4A1F-AF18-61DAFB6A1054), [DigiKey FDC1004QDGSRQ1](https://www.digikey.com/en/products/detail/texas-instruments/FDC1004QDGSRQ1/5343524)
- Renesas: [RAA2S4704 short-form datasheet](https://www.renesas.com/ja/document/sds/raa2s4704-short-form-datasheet?r=25567407), [hands-detection blog](https://renesas.com/en/blogs/intuitive-human-machine-interface-hmi-and-enhanced-safety-hands-detection)
- Microchip: [hands-off detection](https://www.microchip.com/en-us/products/sensors-touch/mcus-on-chip-touch/hands-off-detection), [blog 2025](https://www.microchip.com/en-us/about/media-center/blog/2025/smart-steering-hands-off-detection-technology)
- Patents: [US 11299191 (shielding a hand sensor in a steering wheel)](https://patents.google.com/patent/US11299191), [US 12700862 (grip detection, core metal as shield)](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12700862), [US 9346480 (heater as sensor)](https://patents.google.com/patent/US9346480), [US 11378420 (guard diagnostics)](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11378420); [Chalmers thesis on HOD](https://odr.chalmers.se/bitstreams/d42a1450-6cc7-43f8-a3e2-9d4a5842550b/download)
- Insight manual (local, `Desktop/Honda-Insight-2000-2006/airbags.pdf`, `horns.pdf`); online copy [laboratoryb.org airbags.pdf](https://downloads.laboratoryb.org/insight/airbags.pdf)
- Repo: docs/01, 02, 25
