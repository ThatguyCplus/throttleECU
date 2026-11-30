# 84: A fast solid-state cut-off ahead of the relays

Desk research plus circuit reasoning, 2026-11-20 (research loop; queue empty). docs/82 (rail collapse) and docs/83 (lost ground) both end the same way: the fault is detected in microseconds, but **K1/K2 take up to ~7 ms** to give the sensor back (docs/24), and during that window both EPS lines can be driven the same way. This doc looks at adding a **fast, normally-open solid-state switch in series with each overlay output**, ahead of the relays. **It changes the reaction-time chain that the FTTI argument uses, so it's for the user's review.** No design value changed.

## 1. What the sources say

| # | Source | Finding |
|---|---|---|
| S1 | Panasonic automotive PhotoMOS overview and application note | AEC-Q101-tested PhotoMOS (optically driven MOSFET relays): **turn-off typ 0.03–0.1 ms, max 0.2–0.5 ms** depending on type; off-state leakage **max 1–10 µA** at rated voltage (typ < 1 nA). High-voltage types (AQV219HAX 900 V, AQV258HAX 1500 V) have high on-resistance |
| S2 | Panasonic PhotoMOS catalogue (e.g. AQV251: 40 V, 500 mA, ~1 Ω) | **Low-voltage signal types** have on-resistance near 1 Ω; the output is two back-to-back MOSFETs, so it blocks both polarities and needs **no supply on the switched side** |
| S3 | TI TMUX7219-Q1 data sheet (SCDS438) | AEC-Q100, ~2.1 Ω, 44 V single supply, latch-up immune; **fail-safe logic** (control pins tolerate 44 V unpowered), but no statement of **signal-path** protection when the switch itself is unpowered. A CMOS analog switch **needs its own supply** to stay predictable |

## 2. Why an optically driven switch fits this fault class

| Fault (doc) | Relays alone | With a PhotoMOS per line, LED fed from the enable chain |
|---|---|---|
| Overlay rail collapse (82) | Lines dragged low for up to ~7 ms | The LED current comes from the enable chain (SUP_OK AND watchdog AND channel enables); UV drops it in ~20 µs, the switch opens in ≤ 0.5 ms. **The switch needs no overlay rail to open** (S2) |
| Lost ground (83) | Lines dragged up; board current flows into the EPS inputs | The LED loses its return and goes dark; the open MOSFET pair **blocks the current path** into the EPS inputs too |
| Railed summer, DAC stuck (58 I1–I3) | Detected by SM-08 / guard, then ~7 ms release | Same detection, then ≤ 0.5 ms cut-off |

A TMUX-type switch (S3) is the wrong choice here: it shares the failure it should protect against (it needs a healthy supply and ground).

## 3. What happens on the EPS side when the switch opens first

With the PhotoMOS open and K1/K2 still closed for a few milliseconds, the EPS input is fed only through **R4 (100 kΩ) from the sensor**, with the 4.7 nF hold cap (SM-11). That's exactly the relay-gap condition of docs/24: fine if the EPS input resistance is high (≥ 1 MΩ: ≤ 10 % sag), a likely DTC if it's ~100 kΩ. **So the fast cut-off and the R4 value are one decision**, and both wait for the EPS input-resistance measurement (docs/14 phase 2e). The τ of 100 kΩ × 4.7 nF ≈ 0.5 ms also means the line heads back toward the sensor value about as fast as the switch opens.

## 4. Costs and checks

- **Leakage when off** (S1): at the few volts here, real leakage is far below the 1–10 µA maximums (those are at hundreds of volts). Even so, 1 µA into 100 kΩ would be 0.1 V. Choose a **low-voltage** type with a nA-class leakage spec and check it hot.
- **On-resistance and the accuracy budget (docs/43):** ~1 Ω in series with 100 Ω into a high-impedance EPS input is negligible; check temperature drift.
- **New failure modes for the FMEDA:** switch stuck closed (latent; relays still work, so it only loses the speed-up), stuck open (no overlay: safe, availability). Add a key-on proof test: with Δ = 0 and relays closed, toggle the LED and check SM-08's readback changes.
- **Diversity:** optical MOSFET plus electromechanical relay are different technologies, which helps the DFA of the shutdown path (docs/04 §8).

## 5. For the user's review

Option: **one low-voltage automotive PhotoMOS per line between `OVL{n}_OUT` and the K1 NO contact**, LED driven from the same AND of enables that drives the coils. It would cut the both-lines exposure in docs/82 and 83 from **~7 ms to ≤ 0.5 ms**, and the FTTI budget (docs/46) would then use the faster number for those faults. It requires the R4 / EPS-input decision (docs/24). Nothing here is adopted.

## Sources

- Panasonic: [automotive-qualified PhotoMOS](https://industry.panasonic.eu/products/components/relays/photomos-relays/automotive-qualified-photomos), [automotive PhotoMOS brochure](https://fs-ep-eu-p-industry-pim.wd.pisceu.panasonic.eu/storage/custom-upload/Components/Relays/PhotoMOS/automotive_photomos_relays_1195en.pdf), [automotive application leaflet](https://industry.panasonic.com/ac/e_download/control/application/leaflet/application_automotive_eng_photomos.pdf?via=ok), [PhotoMOS lineup example](https://na.industrial.panasonic.com/products/relays-contactors/semiconductor-relays/lineup/photomos-relays/series/151824/model/12805); [AQV251 listing](https://novapart.co/products/AQV251/mosfet-relay-40-v-500-ma-1-ohm-spst-no/)
- TI, [TMUX7219-Q1 product page](https://www.ti.com/product/TMUX7219-Q1), [TMUX7219-Q1 data sheet](https://www.ti.com/document-viewer/lit/html/SCDS438C/GUID-3132CBD7-45E3-497E-9E95-A8C0DB4CC959)
- Repo: docs/04, 14, 24, 43, 46, 58, 82, 83; `hardware/gen/design.py` (OVL outputs, R4, hold caps)
